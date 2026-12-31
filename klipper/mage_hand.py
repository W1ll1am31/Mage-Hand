# Mage Hand - chessboard moves for a two-link SCARA arm driven by two
# [manual_stepper]s.
#
# G-code commands:
#   MOVE_PIECE FROM=e2 TO=e4 [ROUTE=auto|direct]
#   MOVE_TO_SQUARE SQUARE=e4
#   MOVE_TO_XY X=<mm> Y=<mm>
#   MOVE_JOINTS J1=<deg> J2=<deg>
#   MAGE_HAND_PARK                 move to the rest pose (both motors at 0)
#   MAGE_HAND_SET_ZERO             the arm is at the rest pose: set both motors to 0
#   MAGE_HAND_MAGNET STATE=on|off   switch the magnet by hand (auto-off after magnet_timeout)
#   SET_BOARD POSITION=start|empty  /  SET_BOARD FEN=<placement>
#   SET_SQUARE SQUARE=e4 [PIECE=N]  (no PIECE = empty the square)
#   SET_MAGE_HAND [BOARD_SIZE=] [BOARD_CENTRE_X=] [BOARD_CENTRE_Y=] [BOARD_ROTATION=]
#   CHESS_MOVE MOVE=e2e4 [GAME=<id> PLY=<n>]   a chess move in UCI: handles captures
#                    (taken pieces go to capture slots beside the board), castling,
#                    en passant and promotion
#   CHESS_NEW_GAME GAME=<id> [PLY=0] [FEN=<placement>]   track a game (e.g. on Lichess)
#   MAGE_HAND_SENSORS [SCAN=on|off] [RATE=<per s>]   read the reed switches under the
#                    board (once, printing a map; or continuously for the web page)
#   MAGE_HAND_STATUS
# Move commands also accept MODE=line|joint, ELBOW=auto|positive|negative,
# TIP_SPEED, TIP_ACCEL, JOINT_SPEED and JOINT_ACCEL to override the config.
#
# Straight-line moves cut the path into short segments, solve each with
# inverse kinematics and stream them as G1 moves with the two steppers
# registered as extra G-code axes; Klipper's look-ahead blends the segments
# so the tip travels at a constant speed. X/Y carry the tip position (they
# drive no motors with kinematics: none) so F is the tip speed in mm/s * 60.
#
# Piece moves track where the pieces are. When the straight path would pass
# too close to another piece, the piece is routed along the lines between
# squares instead.
#
# Joint angles: joint 1 is measured anticlockwise from +X, joint 2 relative to
# link 1 (0 = straight). zero_joint1/zero_joint2 give the joint angles when
# both motors are at 0 - the rest pose - so motor = joint angle - zero.
#
# Requires Klipper with MANUAL_STEPPER ... GCODE_AXIS support (v0.13+, May
# 2025) and [printer] kinematics: none.
#
# Copyright (C) 2026  Will
# This file may be distributed under the terms of the GNU GPLv3 license.
import errno
import fcntl
import heapq
import json
import logging
import math
import os
import struct
import time

FILES = "abcdefgh"
SQUARES = 8
START_FEN = "rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR"
PIECE_CHARS = "pnbrqkPNBRQK?"


def wrap_degrees(a):
    return (a + 180.) % 360. - 180.


def unwrap_near(a, ref):
    return ref + wrap_degrees(a - ref)


def unwrap_joint1(a, ref, cross_dir):
    """Like unwrap_near, except when the path crosses the base axis (the only
    place joint 1 jumps by more than 90 deg in one segment). There either way
    round is valid, so cross_dir (+1/-1) picks the direction of the swing."""
    d = wrap_degrees(a - ref)
    if abs(d) > 90.:
        if cross_dir > 0 and d < 0:
            d += 360.
        elif cross_dir < 0 and d > 0:
            d -= 360.
    return ref + d


class PlanError(Exception):
    pass


class WindingError(PlanError):
    """The move is possible, but not as a straight line without over-winding joint 1."""
    pass


# ---------------------------------------------------------------------------
# Arm kinematics
# ---------------------------------------------------------------------------
class ScaraKinematics:
    """Two-link arm maths in degrees and millimetres."""

    def __init__(self, link1, link2, zero1=0., zero2=0.):
        self.l1, self.l2 = link1, link2
        self.zero1, self.zero2 = zero1, zero2
        self.reach_max = link1 + link2
        self.reach_min = abs(link1 - link2)

    def forward(self, t1, t2):
        a1, a12 = math.radians(t1), math.radians(t1 + t2)
        ex, ey = self.l1 * math.cos(a1), self.l1 * math.sin(a1)
        return (ex, ey), (ex + self.l2 * math.cos(a12), ey + self.l2 * math.sin(a12))

    def tip(self, t1, t2):
        return self.forward(t1, t2)[1]

    def inverse(self, x, y, sign):
        """Raw IK: theta1 in [-180, 180), theta2 = sign * acos(...)."""
        c2 = ((x * x + y * y - self.l1 ** 2 - self.l2 ** 2)
              / (2. * self.l1 * self.l2))
        if c2 > 1. + 1e-9 or c2 < -1. - 1e-9:
            return None
        c2 = max(-1., min(1., c2))
        t2 = sign * math.acos(c2)
        t1 = (math.atan2(y, x)
              - math.atan2(self.l2 * math.sin(t2), self.l1 + self.l2 * math.cos(t2)))
        return wrap_degrees(math.degrees(t1)), math.degrees(t2)

    def canon(self, t1, t2):
        """The representation within +-180 deg of the rest pose (motors within
        +-180 of 0). For joint 2 that keeps it from passing the far side."""
        return (self.zero1 + wrap_degrees(t1 - self.zero1),
                self.zero2 + wrap_degrees(t2 - self.zero2))

    def wind(self, t1):
        """How far joint 1 is wound from its rest position."""
        return abs(t1 - self.zero1)

    @staticmethod
    def elbow_branch(t2, tolerance=0.5):
        """+1 / -1 for which way the elbow bends, 0 if (nearly) straight."""
        w = wrap_degrees(t2)
        if abs(abs(w) - 180.) < 1e-9:
            return 1 if t2 > 0 else -1
        if w > tolerance:
            return 1
        if w < -tolerance:
            return -1
        return 0

    def solve(self, x, y, elbow, current):
        """IK for a joint move. elbow: 0 = auto (least joint travel), +1/-1."""
        options = []
        for sign in ([elbow] if elbow else [1, -1]):
            s = self.inverse(x, y, sign)
            if s is not None:
                options.append(self.canon(*s))
        if not options:
            return None
        return min(options, key=lambda s: max(abs(s[0] - current[0]),
                                               abs(s[1] - current[1])))

    def _ik_continuous(self, x, y, branch, prev, cross_dir):
        if math.hypot(x, y) < 1e-6:     # on the base axis: joint 1 is free
            return prev[0], unwrap_near(branch * 180., prev[1])
        s = self.inverse(x, y, branch)
        if s is None:
            return None
        return unwrap_joint1(s[0], prev[0], cross_dir), unwrap_near(s[1], prev[1])

    def line_branch(self, start, preferred):
        current = self.elbow_branch(start[1])
        if current and preferred and preferred != current:
            raise PlanError("A straight-line move can't flip the elbow. Use"
                            " MODE=joint to change elbow direction, or ELBOW=auto.")
        return current or preferred or 1

    def line_options(self, start, target, branch, segment):
        """Straight-line plans from the pose `start` to `target`: one plan, or two
        if the line crosses the base axis (joint 1 can swing either way there).
        Each plan is a list of (x, y, theta1, theta2) segment end points."""
        x0, y0 = self.tip(*start)
        x1, y1 = target
        if math.hypot(x1, y1) > self.reach_max + 1e-6:
            raise PlanError("Target X%.1f Y%.1f is out of reach" % (x1, y1))
        n = max(1, int(math.ceil(math.hypot(x1 - x0, y1 - y0) / segment - 1e-9)))
        options = []
        for cross_dir in (1, -1):
            prev, points, crossed = start, [], False
            for i in range(1, n + 1):
                t = float(i) / n
                x, y = x0 + (x1 - x0) * t, y0 + (y1 - y0) * t
                s = self._ik_continuous(x, y, branch, prev, cross_dir)
                if s is None:
                    raise PlanError("Path leaves the arm's reach at X%.1f Y%.1f" % (x, y))
                crossed = crossed or abs(s[0] - prev[0]) > 90.
                points.append((x, y, s[0], s[1]))
                prev = s
            options.append(points)
            if not crossed:
                break
        return options

    def line_combos(self, start, waypoints, branch, segment):
        """Every combination of base-crossing directions for lines through
        each waypoint in turn. Each combination is a list of legs."""
        if not waypoints:
            return [[]]
        combos = []
        for pts in self.line_options(start, waypoints[0], branch, segment):
            for rest in self.line_combos((pts[-1][2], pts[-1][3]), waypoints[1:],
                                         branch, segment):
                combos.append([pts] + rest)
        return combos

    def worst_wind(self, legs):
        return max(self.wind(p[2]) for leg in legs for p in leg)

    def plan_lines(self, start, waypoints, branch, segment, joint1_limit):
        """Straight lines through each waypoint, choosing base-crossing
        directions so joint 1 ends least wound. Returns a list of legs."""
        def score(legs):
            worst = self.worst_wind(legs)
            return (worst > joint1_limit, self.wind(legs[-1][-1][2]), worst)
        best = min(self.line_combos(start, waypoints, branch, segment), key=score)
        worst = self.worst_wind(best)
        if worst > joint1_limit:
            raise WindingError("Straight line would wind joint 1 to %.0f deg;"
                               " run MAGE_HAND_PARK (or Park in the web page) to unwind it first"
                               % (worst,))
        return best


def _joint_travel(a, b):
    return max(abs(a[0] - b[0]), abs(a[1] - b[1]))


def plan_piece_joint_travel(kin, start, pick_xy, carry_waypoints, elbow, segment,
                            joint1_limit):
    """Piece move whose travel leg (empty, to the pick-up square) is a joint move
    and whose carry is straight lines through carry_waypoints. The travel leg can
    arrive in any pose, so try both elbow directions and windings of joint 1 and
    keep the one whose carry stays least wound (then the shortest travel).
    Returns [("joint", pick_angles), ("line", carry_points)]."""
    best = None
    for branch in ([elbow] if elbow else [1, -1]):
        s = kin.inverse(pick_xy[0], pick_xy[1], branch)
        if s is None:
            raise PlanError("Target X%.1f Y%.1f is out of reach" % pick_xy)
        s = kin.canon(*s)
        for shift in (-360., 0., 360.):
            pick = (s[0] + shift, s[1])
            for legs in kin.line_combos(pick, carry_waypoints, branch, segment):
                worst = max(kin.wind(pick[0]), kin.worst_wind(legs))
                score = (worst > joint1_limit, max(0., worst - 180.),
                         _joint_travel(start, pick))
                if best is None or score < best[0]:
                    best = (score, pick, [p for leg in legs for p in leg])
    if best[0][0]:
        raise WindingError("No unwound way to make this move; run MAGE_HAND_PARK first")
    return [("joint", best[1]), ("line", best[2])]


# ---------------------------------------------------------------------------
# Board geometry, pieces and routing
# ---------------------------------------------------------------------------
class Board:
    def __init__(self, size, centre_x, centre_y, rotation):
        self.set_geometry(size, centre_x, centre_y, rotation)

    def set_geometry(self, size, centre_x, centre_y, rotation):
        self.size, self.cx, self.cy, self.rotation = size, centre_x, centre_y, rotation
        self.square = size / SQUARES

    def local_to_robot(self, lx, ly):
        a = math.radians(self.rotation)
        return (self.cx + lx * math.cos(a) - ly * math.sin(a),
                self.cy + lx * math.sin(a) + ly * math.cos(a))

    def robot_to_local(self, x, y):
        a = math.radians(self.rotation)
        dx, dy = x - self.cx, y - self.cy
        return dx * math.cos(a) + dy * math.sin(a), -dx * math.sin(a) + dy * math.cos(a)

    def centre(self, sq):
        f, r = sq
        return self.local_to_robot((f - (SQUARES - 1) / 2.) * self.square,
                                   (r - (SQUARES - 1) / 2.) * self.square)

    def lattice_to_robot(self, p):
        """Route lattice point (half-square units from the a1 corner) to mm."""
        return self.local_to_robot(p[0] * self.square / 2. - self.size / 2.,
                                   p[1] * self.square / 2. - self.size / 2.)

    def square_at(self, x, y):
        lx, ly = self.robot_to_local(x, y)
        f = int(math.floor((lx + self.size / 2.) / self.square))
        r = int(math.floor((ly + self.size / 2.) / self.square))
        if 0 <= f < SQUARES and 0 <= r < SQUARES:
            return f, r
        return None

    @staticmethod
    def parse(text):
        t = (text or "").strip().lower()
        if len(t) != 2 or t[0] not in FILES or t[1] not in "12345678":
            return None
        return FILES.index(t[0]), int(t[1]) - 1

    @staticmethod
    def name(sq):
        return "%s%d" % (FILES[sq[0]], sq[1] + 1)


def parse_fen(fen):
    """FEN piece placement (the first field) -> {(file, rank): piece}."""
    placement = (fen or "").strip().split(" ")[0]
    ranks = placement.split("/")
    if len(ranks) != SQUARES:
        raise ValueError("a FEN placement needs 8 ranks separated by /")
    pieces = {}
    for i, row in enumerate(ranks):
        rank, f = SQUARES - 1 - i, 0
        for ch in row:
            if ch.isdigit():
                f += int(ch)
            elif ch in PIECE_CHARS:
                if f >= SQUARES:
                    break
                pieces[(f, rank)] = ch
                f += 1
            else:
                raise ValueError("unexpected '%s' in FEN" % (ch,))
        if f != SQUARES:
            raise ValueError("rank %d of the FEN doesn't have 8 squares" % (rank + 1,))
    return pieces


def to_fen(pieces):
    rows = []
    for rank in range(SQUARES - 1, -1, -1):
        row, empty = "", 0
        for f in range(SQUARES):
            ch = pieces.get((f, rank))
            if ch:
                if empty:
                    row += str(empty)
                    empty = 0
                row += ch
            else:
                empty += 1
        rows.append(row + (str(empty) if empty else ""))
    return "/".join(rows)


# Route lattice: points every half square, (0, 0) = a1's outer corner and
# (16, 16) = h8's. Square (f, r) has its centre at (2f+1, 2r+1). A moving piece
# must keep at least half a square from every other piece's centre, which is
# exactly what travelling along the lines between squares gives.
ROUTE_STEPS = ((1, 0, 100), (0, 1, 100), (-1, 0, 100), (0, -1, 100),
               (1, 1, 141), (-1, 1, 141), (-1, -1, 141), (1, -1, 141))
CLEARANCE = 1. - 1e-9      # half a square, in lattice units


def _segment_clear(a, b, obstacles):
    ax, ay = a
    dx, dy = b[0] - ax, b[1] - ay
    length2 = dx * dx + dy * dy
    for ox, oy in obstacles:
        t = ((ox - ax) * dx + (oy - ay) * dy) / length2 if length2 else 0.
        t = max(0., min(1., t))
        px, py = ax + t * dx - ox, ay + t * dy - oy
        if math.sqrt(px * px + py * py) < CLEARANCE:
            return False
    return True


def route_points(start, goal, obstacles, point_ok=None, lo=0, hi=2 * SQUARES):
    """Lattice path from `start` to `goal` keeping clear of the `obstacles`
    (lattice points of other pieces): [start, goal] when the straight line is
    clear, otherwise a path along the lines between squares, simplified to as
    few straight runs as possible. Nodes stay within lo..hi. None if blocked."""
    start, goal = tuple(start), tuple(goal)
    obstacles = [tuple(o) for o in obstacles]
    if _segment_clear(start, goal, obstacles):
        return [start, goal]

    def node_ok(p):
        if p == start or p == goal:
            return True
        if not (lo <= p[0] <= hi and lo <= p[1] <= hi):
            return False
        if point_ok is not None and not point_ok(p):
            return False
        for ox, oy in obstacles:
            if math.sqrt((p[0] - ox) ** 2 + (p[1] - oy) ** 2) < CLEARANCE:
                return False
        return True

    dist, prev, heap, seq = {start: 0}, {}, [(0, 0, start)], 0
    while heap:
        cost, _, p = heapq.heappop(heap)
        if p == goal:
            break
        if cost > dist[p]:
            continue
        for dx, dy, w in ROUTE_STEPS:
            q = (p[0] + dx, p[1] + dy)
            if not node_ok(q) or not _segment_clear(p, q, obstacles):
                continue
            nc = cost + w
            if q not in dist or nc < dist[q]:
                dist[q] = nc
                prev[q] = p
                seq += 1
                heapq.heappush(heap, (nc, seq, q))
    if goal not in dist:
        return None
    path = [goal]
    while path[-1] != start:
        path.append(prev[path[-1]])
    path.reverse()
    # Simplify: from each point jump to the furthest point with a clear line.
    out, i = [path[0]], 0
    while i < len(path) - 1:
        j = len(path) - 1
        while j > i + 1 and not _segment_clear(path[i], path[j], obstacles):
            j -= 1
        out.append(path[j])
        i = j
    return out


def square_point(sq):
    return (2 * sq[0] + 1, 2 * sq[1] + 1)


def find_route(frm, to, occupied, point_ok=None, extra_obstacles=()):
    """Route a piece between two squares around the pieces on `occupied`
    squares (and any extra lattice-point obstacles). Raises PlanError."""
    obstacles = [square_point(sq) for sq in sorted(occupied)] + list(extra_obstacles)
    route = route_points(square_point(frm), square_point(to), obstacles, point_ok)
    if route is None:
        raise PlanError("No clear path from %s to %s around the other pieces"
                        % (Board.name(frm), Board.name(to)))
    return route


def capture_slots(white):
    """Lattice points of the capture slots - the ring of squares just outside
    the board - in the order they fill: white's taken pieces beside the h-file
    then below rank 1, black's beside the a-file then above rank 8."""
    if white:
        return ([(2 * SQUARES + 1, 2 * r + 1) for r in range(SQUARES)]
                + [(2 * f + 1, -1) for f in range(SQUARES - 1, -1, -1)])
    return ([(-1, 2 * r + 1) for r in range(SQUARES - 1, -1, -1)]
            + [(2 * f + 1, 2 * SQUARES + 1) for f in range(SQUARES)])


# ---------------------------------------------------------------------------
# Klipper object
# ---------------------------------------------------------------------------

# --- Pi GPIO --------------------------------------------------------------
# The reed-switch multiplexers hang off the Pi's own GPIO header. Klipper runs
# on the Pi, so the module drives those pins directly through the Linux GPIO
# character device (/dev/gpiochipN), using the same "v1" calls as Klipper's own
# Linux MCU. No extra service or library is needed.
GPIO_GET_CHIPINFO_IOCTL = 0x8044B401
GPIO_GET_LINEHANDLE_IOCTL = 0xC16CB403
GPIOHANDLE_GET_LINE_VALUES_IOCTL = 0xC040B408
GPIOHANDLE_SET_LINE_VALUES_IOCTL = 0xC040B409
GPIOHANDLE_REQUEST_INPUT = 1 << 0
GPIOHANDLE_REQUEST_OUTPUT = 1 << 1
GPIOHANDLE_REQUEST_BIAS_PULL_UP = 1 << 5
GPIOHANDLE_REQUEST_BIAS_PULL_DOWN = 1 << 6
GPIOHANDLE_REQUEST_SIZE = 364      # struct gpiohandle_request
GPIOHANDLES_MAX = 64


class GpioError(Exception):
    pass


def _cstr(buf):
    return bytes(buf).split(b"\0", 1)[0].decode("ascii", "replace")


def gpio_chip_info(path):
    fd = os.open(path, os.O_RDWR | getattr(os, "O_CLOEXEC", 0))
    try:
        buf = bytearray(68)                     # struct gpiochip_info
        fcntl.ioctl(fd, GPIO_GET_CHIPINFO_IOCTL, buf, True)
        return _cstr(buf[0:32]), _cstr(buf[32:64]), struct.unpack_from("=I", buf, 64)[0]
    finally:
        os.close(fd)


def find_gpio_chip(name):
    """/dev path of the GPIO chip. 'auto' = the SoC's own GPIO (label pinctrl-...)."""
    if name and name != "auto":
        return name if name.startswith("/") else "/dev/" + name
    for i in range(16):
        path = "/dev/gpiochip%d" % (i,)
        if not os.path.exists(path):
            continue
        try:
            if gpio_chip_info(path)[1].startswith("pinctrl-"):
                return path
        except (IOError, OSError):
            continue
    return "/dev/gpiochip0"


class GpioLines:
    """A group of GPIO lines requested together (all inputs or all outputs)."""

    def __init__(self, chip, offsets, output, bias="", label="mage_hand"):
        self.n = len(offsets)
        req = bytearray(GPIOHANDLE_REQUEST_SIZE)
        struct.pack_into("=%dI" % (self.n,), req, 0, *offsets)
        flags = GPIOHANDLE_REQUEST_OUTPUT if output else GPIOHANDLE_REQUEST_INPUT
        if not output and bias == "up":
            flags |= GPIOHANDLE_REQUEST_BIAS_PULL_UP
        elif not output and bias == "down":
            flags |= GPIOHANDLE_REQUEST_BIAS_PULL_DOWN
        struct.pack_into("=I", req, 256, flags)
        req[324:324 + len(label[:31])] = bytearray(label[:31].encode("ascii"))
        struct.pack_into("=I", req, 356, self.n)
        try:
            chip_fd = os.open(chip, os.O_RDWR | getattr(os, "O_CLOEXEC", 0))
        except (IOError, OSError) as e:
            hint = (" - add Klipper's user to the gpio group (sudo usermod -aG gpio $USER)"
                    " and reboot" if e.errno == errno.EACCES else "")
            raise GpioError("can't open %s: %s%s" % (chip, e.strerror or e, hint))
        try:
            fcntl.ioctl(chip_fd, GPIO_GET_LINEHANDLE_IOCTL, req, True)
        except (IOError, OSError) as e:
            hint = (" - another program or overlay is using one of them"
                    if e.errno == errno.EBUSY else "")
            raise GpioError("can't claim GPIO %s on %s: %s%s"
                            % (", ".join(str(o) for o in offsets), chip, e.strerror or e, hint))
        finally:
            os.close(chip_fd)
        self.fd = struct.unpack_from("=i", req, 360)[0]
        self.buf = bytearray(GPIOHANDLES_MAX)    # struct gpiohandle_data

    def set(self, values):
        for i, v in enumerate(values):
            self.buf[i] = 1 if v else 0
        fcntl.ioctl(self.fd, GPIOHANDLE_SET_LINE_VALUES_IOCTL, self.buf, True)

    def get(self):
        fcntl.ioctl(self.fd, GPIOHANDLE_GET_LINE_VALUES_IOCTL, self.buf, True)
        return list(self.buf[:self.n])

    def close(self):
        if self.fd is not None and self.fd >= 0:
            os.close(self.fd)
        self.fd = None


# --- reed switches --------------------------------------------------------
MUX_CHANNELS = 16          # CD74HC4067: 16 channels, select lines S0..S3


def default_sensor_map(muxes, layout):
    """Square index (rank * 8 + file) for each mux channel, mux-major.
    Mux m reads files 2m and 2m+1: C0-C7 = the first file, ranks 1-8; C8-C15 =
    the second file, ranks 1-8 ('up') or 8-1 ('snake')."""
    out = []
    for m in range(muxes):
        for c in range(MUX_CHANNELS):
            f = 2 * m + (c // 8)
            r = c % 8
            if c >= 8 and layout == "snake":
                r = 7 - r
            out.append(r * SQUARES + f if f < SQUARES else None)
    return out


class ReedSensors:
    """64 reed switches on CD74HC4067 multiplexers: S0-S3 shared by every mux,
    one SIG input per mux. Scanning sets the select lines to each channel in
    turn and reads every mux's SIG at once."""

    def __init__(self, config):
        self.select_pins = list(config.getintlist("sensor_select_pins", (), count=None))
        self.signal_pins = list(config.getintlist("sensor_signal_pins", (), count=None))
        self.configured = bool(self.select_pins or self.signal_pins)
        self.select = self.signal = None
        self.chip = ""
        self.error = ""
        self.raw = []
        self.closed = None              # 64 x '0'/'1' (index rank * 8 + file) once read
        self.scanning = False
        self.scan_until = 0.
        self.map = []
        if not self.configured:
            return
        if len(self.select_pins) != 4:
            raise config.error("[mage_hand] sensor_select_pins needs 4 GPIO numbers"
                               " (S0, S1, S2, S3)")
        if not 1 <= len(self.signal_pins) <= 4:
            raise config.error("[mage_hand] sensor_signal_pins needs 1 to 4 GPIO numbers"
                               " (SIG of mux 1, 2, 3, 4)")
        pins = self.select_pins + self.signal_pins
        if len(set(pins)) != len(pins):
            raise config.error("[mage_hand] sensor pins: each GPIO can only be used once")
        if set(pins) & {14, 15}:
            raise config.error("[mage_hand] sensor pins: GPIO 14 and 15 are the Pi's UART"
                               " (the serial link to the SKR) - pick other pins")
        self.chip_name = config.get("sensor_chip", "auto")
        self.pull = config.getchoice("sensor_pull", {"up": "up", "down": "down",
                                                     "none": ""}, "up")
        # A closed switch pulls SIG to the opposite of the pull resistor.
        closed_low = self.pull != "down"
        if config.getboolean("sensor_invert", False):
            closed_low = not closed_low
        self.closed_value = 0 if closed_low else 1
        self.settle = config.getfloat("sensor_settle_us", 100., minval=0.) / 1e6
        self.rate = config.getfloat("sensor_rate", 10., minval=0.5, maxval=50.)
        self.scan_timeout = config.getfloat("sensor_scan_timeout", 300., minval=0.)
        muxes = len(self.signal_pins)
        layout = config.getchoice("sensor_layout", {"up": "up", "snake": "snake"}, "up")
        text = config.get("sensor_map", "").replace(",", " ").split()
        if text:
            if len(text) != muxes * MUX_CHANNELS:
                raise config.error("[mage_hand] sensor_map needs %d entries (mux 1 C0..C15,"
                                   " then mux 2 ...), got %d" % (muxes * MUX_CHANNELS,
                                                                  len(text)))
            self.map = []
            for t in text:
                if t == "-":
                    self.map.append(None)
                    continue
                sq = Board.parse(t)
                if sq is None:
                    raise config.error("[mage_hand] sensor_map: '%s' isn't a square"
                                       " (use - for an unused channel)" % (t,))
                self.map.append(sq[1] * SQUARES + sq[0])
            used = [i for i in self.map if i is not None]
            if len(set(used)) != len(used):
                raise config.error("[mage_hand] sensor_map: a square is listed twice")
        else:
            self.map = default_sensor_map(muxes, layout)
        self.raw = [0] * muxes

    def open(self):
        if self.signal is not None:
            return
        self.chip = find_gpio_chip(self.chip_name)
        select = GpioLines(self.chip, self.select_pins, True, label="mage_hand select")
        try:
            self.signal = GpioLines(self.chip, self.signal_pins, False, self.pull,
                                    label="mage_hand sensors")
        except GpioError:
            select.close()
            raise
        self.select = select
        self.error = ""

    def close(self):
        for lines in (self.select, self.signal):
            if lines is not None:
                lines.close()
        self.select = self.signal = None

    def scan(self):
        """Read every channel. Returns per-mux bitmasks (bit c = channel c closed)."""
        self.open()
        raw = [0] * len(self.signal_pins)
        try:
            for c in range(MUX_CHANNELS):
                self.select.set([(c >> b) & 1 for b in range(4)])
                if self.settle:
                    time.sleep(self.settle)
                for m, v in enumerate(self.signal.get()):
                    if v == self.closed_value:
                        raw[m] |= 1 << c
        except (IOError, OSError) as e:
            self.close()
            raise GpioError("reading the sensors failed: %s" % (e.strerror or e,))
        closed = ["0"] * (SQUARES * SQUARES)
        for i, sq in enumerate(self.map):
            if sq is not None and raw[i // MUX_CHANNELS] >> (i % MUX_CHANNELS) & 1:
                closed[sq] = "1"
        self.raw = raw
        self.closed = "".join(closed)
        return raw

    def map_names(self):
        return [Board.name((sq % SQUARES, sq // SQUARES)) if sq is not None else ""
                for sq in self.map]


class MageHand:
    MODES = ("line", "joint")
    ELBOWS = {"auto": 0, "positive": 1, "negative": -1, "1": 1, "-1": -1, "0": 0}

    def __init__(self, config):
        self.printer = config.get_printer()
        self.name1 = config.get("stepper1", "arm1")
        self.name2 = config.get("stepper2", "arm2")
        self.axis1 = config.get("axis1", "A").upper()
        self.axis2 = config.get("axis2", "B").upper()
        self.kin = ScaraKinematics(config.getfloat("link1_length", 150., above=0.),
                                   config.getfloat("link2_length", 150., above=0.),
                                   config.getfloat("zero_joint1", 0.),
                                   config.getfloat("zero_joint2", 180.))
        self.board = Board(config.getfloat("board_size", 400., above=0.),
                           config.getfloat("board_centre_x", 0.),
                           config.getfloat("board_centre_y", 0.),
                           config.getfloat("board_rotation", 0.))
        self.mode = config.getchoice("mode", {m: m for m in self.MODES}, "line")
        self.elbow = config.getchoice("elbow", {"auto": 0, "positive": 1, "negative": -1},
                                      "auto")
        self.tip_speed = config.getfloat("tip_speed", 50., above=0.)
        self.tip_accel = config.getfloat("tip_accel", 500., above=0.)
        self.joint_speed = config.getfloat("joint_speed", 90., above=0.)
        self.joint_accel = config.getfloat("joint_accel", 180., above=0.)
        self.travel_mode = config.getchoice("travel_mode", {"joint": "joint", "line": "line"},
                                            "joint")
        self.route = config.getchoice("route", {"auto": "auto", "direct": "direct"}, "auto")
        self.auto_unwind = config.getboolean("auto_unwind", True)
        self.segment = config.getfloat("segment_length", 1., above=0.1)
        self.corner_v = config.getfloat("corner_velocity", 2., above=0.)
        self.joint1_limit = config.getfloat("joint1_limit", 270., above=0.)
        gcode_macro = self.printer.load_object(config, "gcode_macro")
        self.pick_template = gcode_macro.load_template(config, "pick_gcode", "")
        self.drop_template = gcode_macro.load_template(config, "drop_gcode", "")
        self.pick_dwell = config.getfloat("pick_dwell", 0.5, minval=0.)
        self.drop_dwell = config.getfloat("drop_dwell", 0.3, minval=0.)
        self.has_pick = bool(config.get("pick_gcode", "").strip())
        self.has_drop = bool(config.get("drop_gcode", "").strip())
        # Electromagnet on an [output_pin] (e.g. a fan header): on while carrying a piece.
        self.magnet_pin = config.get("magnet_pin", "").strip()
        self.magnet_power = config.getfloat("magnet_power", 1., above=0., maxval=1.)
        self.magnet_timeout = config.getfloat("magnet_timeout", 30., minval=0.)
        self.magnet = None
        self.reactor = self.printer.get_reactor()
        self.magnet_timer = self.reactor.register_timer(self._magnet_timeout_cb)
        # Reed switches under the board (optional).
        self.sensors = ReedSensors(config)
        self.sensor_timer = self.reactor.register_timer(self._sensor_scan_cb)
        self.sensor_names = self.sensors.map_names() if self.sensors.configured else []
        # Board position: saved to a small JSON file so it survives restarts.
        config_file = self.printer.get_start_args().get("config_file", "")
        default_state = os.path.join(os.path.dirname(os.path.abspath(config_file)),
                                     "mage_hand_board.json") if config_file else ""
        self.state_file = os.path.expanduser(config.get("state_file", default_state))
        self.captured = {}          # capture-slot lattice point -> piece
        self.game_id, self.game_ply = "", 0
        self.pieces = self._load_pieces(config.get("start_position", "empty"))
        self.stepper1 = self.stepper2 = None
        self.last_move = self.last_move_how = ""
        self.gcode = self.printer.lookup_object("gcode")
        self.printer.register_event_handler("klippy:connect", self._handle_connect)
        self.printer.register_event_handler("klippy:disconnect", self._handle_disconnect)
        for cmd, desc in (
                ("MOVE_TO_SQUARE", "Move the arm tip to a chessboard square"),
                ("MOVE_PIECE", "Move a piece: FROM square to TO square"),
                ("MOVE_TO_XY", "Move the arm tip to X/Y (mm, base frame)"),
                ("MOVE_JOINTS", "Move the arm to joint angles J1/J2 (deg)"),
                ("MAGE_HAND_PARK", "Move the arm to its rest pose (both motors at 0)"),
                ("MAGE_HAND_SET_ZERO", "The arm is at its rest pose: set both motors to 0"),
                ("MAGE_HAND_MAGNET", "Switch the magnet: STATE=on|off"),
                ("SET_BOARD", "Set the board position: POSITION=start|empty or FEN="),
                ("SET_SQUARE", "Put PIECE on SQUARE, or empty it"),
                ("SET_MAGE_HAND", "Change board size/placement until the next restart"),
                ("CHESS_MOVE", "Play a chess move (UCI, e.g. e2e4) on the board"),
                ("CHESS_NEW_GAME", "Track a new game: GAME=<id> [PLY=] [FEN=]"),
                ("MAGE_HAND_SENSORS", "Read the reed switches: [SCAN=on|off] [RATE=]"),
                ("MAGE_HAND_STATUS", "Report the arm position")):
            self.gcode.register_command(cmd, getattr(self, "cmd_" + cmd), desc=desc)

    def _handle_connect(self):
        self.stepper1 = self._lookup_stepper(self.name1)
        self.stepper2 = self._lookup_stepper(self.name2)
        if self.magnet_pin:
            self.magnet = self.printer.lookup_object("output_pin " + self.magnet_pin, None)
            if self.magnet is None:
                raise self.printer.config_error(
                    "[mage_hand] magnet_pin: can't find [output_pin %s]" % (self.magnet_pin,))
        if self.sensors.configured:
            try:
                self.sensors.open()
            except GpioError as e:
                # Not fatal: the arm still works, the page shows the error.
                self.sensors.error = str(e)
                logging.warning("mage_hand: sensors: %s", e)
        if not hasattr(self.stepper1, "command_with_gcode_axis"):
            raise self.printer.config_error(
                "[mage_hand] needs a Klipper with MANUAL_STEPPER GCODE_AXIS support"
                " (v0.13 or later). Please update Klipper.")

    def _handle_disconnect(self):
        # Klipper restarts reuse this process: release the GPIO lines so the next
        # instance can claim them.
        self.reactor.update_timer(self.sensor_timer, self.reactor.NEVER)
        if self.sensors.configured:
            self.sensors.close()

    def _lookup_stepper(self, name):
        obj = self.printer.lookup_object("manual_stepper " + name, None)
        if obj is None:
            raise self.printer.config_error(
                "[mage_hand] can't find [manual_stepper %s]" % (name,))
        return obj

    # --- magnet -----------------------------------------------------------
    def _magnet_value(self, on):
        if not on:
            return 0
        # A PWM pin can run at reduced power; an on/off pin is just on.
        return self.magnet_power if getattr(self.magnet, "is_pwm", False) else 1

    def _magnet_gcode(self, on):
        return "SET_PIN PIN=%s VALUE=%s" % (self.magnet_pin, ("%.3f" % self._magnet_value(on))
                                            if on else "0")

    def _magnet_is_on(self):
        if self.magnet is None:
            return False
        return self.magnet.get_status(self.reactor.monotonic()).get("value", 0.) > 0.

    def _magnet_timeout_cb(self, eventtime):
        try:
            self.gcode.run_script(self._magnet_gcode(False) + "\nM400")
            self.gcode.respond_info("Mage Hand: magnet switched off after %.0f s"
                                    % (self.magnet_timeout,))
        except Exception:
            logging.exception("mage_hand: magnet timeout")
        return self.reactor.NEVER

    def _cancel_magnet_timer(self):
        self.reactor.update_timer(self.magnet_timer, self.reactor.NEVER)

    def _pick_drop_actions(self):
        """G-code run at the pick-up and drop points of a piece move."""
        if self.has_pick:
            pick = self.pick_template.render().strip()
        elif self.magnet is not None:
            pick = self._magnet_gcode(True)
        else:
            pick = ""
        if self.pick_dwell > 0:
            pick = (pick + "\nG4 P%d" % (round(self.pick_dwell * 1000),)).strip()
        if self.has_drop:
            drop = self.drop_template.render().strip()
        elif self.magnet is not None:
            drop = self._magnet_gcode(False)
        else:
            drop = ""
        if drop and self.drop_dwell > 0:
            drop += "\nG4 P%d" % (round(self.drop_dwell * 1000),)
        return pick, drop

    def cmd_MAGE_HAND_MAGNET(self, gcmd):
        if self.magnet is None:
            raise gcmd.error("No magnet configured: set magnet_pin in [mage_hand]")
        state = gcmd.get("STATE").strip().lower()
        if state not in ("on", "off", "1", "0"):
            raise gcmd.error("STATE must be on or off")
        on = state in ("on", "1")
        # SET_PIN is scheduled on the motion timeline: M400 makes it happen now.
        self._run(self._magnet_gcode(on) + "\nM400")
        if on and self.magnet_timeout > 0:
            self.reactor.update_timer(self.magnet_timer,
                                      self.reactor.monotonic() + self.magnet_timeout)
        else:
            self._cancel_magnet_timer()
        gcmd.respond_info("Mage Hand: magnet %s%s" % (
            "on" if on else "off",
            " (auto-off in %.0f s)" % (self.magnet_timeout,) if on and self.magnet_timeout else ""))

    # --- reed switches ----------------------------------------------------
    def _sensor_scan_cb(self, eventtime):
        s = self.sensors
        if not s.scanning:
            return self.reactor.NEVER
        if s.scan_until and eventtime > s.scan_until:
            s.scanning = False
            return self.reactor.NEVER
        try:
            s.scan()
            s.error = ""
        except GpioError as e:
            s.error = str(e)
            # Keep trying, slowly, so a loose connection shows up and recovers.
            return eventtime + 2.
        return eventtime + 1. / s.rate

    def _sensor_report(self):
        s = self.sensors
        lines = ["Mage Hand sensors (# = switch closed, files a-h left to right):"]
        for r in range(SQUARES - 1, -1, -1):
            lines.append("%d | %s" % (r + 1, " ".join(
                "#" if s.closed[r * SQUARES + f] == "1" else "." for f in range(SQUARES))))
        for m, bits in enumerate(s.raw):
            names = self.sensor_names[m * MUX_CHANNELS:(m + 1) * MUX_CHANNELS]
            on = ["C%d%s" % (c, "=" + names[c] if names[c] else "")
                  for c in range(MUX_CHANNELS) if bits >> c & 1]
            lines.append("mux %d (GPIO %d): %s" % (m + 1, s.signal_pins[m],
                                                   " ".join(on) if on else "none closed"))
        return "\n".join(lines)

    def cmd_MAGE_HAND_SENSORS(self, gcmd):
        s = self.sensors
        if not s.configured:
            raise gcmd.error("No sensors configured: set sensor_select_pins and"
                             " sensor_signal_pins in [mage_hand]")
        rate = gcmd.get_float("RATE", None, minval=0.5, maxval=50.)
        if rate is not None:
            s.rate = rate
        scan = gcmd.get("SCAN", None)
        if scan is None:
            try:
                s.scan()
                s.error = ""
            except GpioError as e:
                s.error = str(e)
                raise gcmd.error("Mage Hand sensors: %s" % (e,))
            gcmd.respond_info(self._sensor_report())
            return
        scan = scan.strip().lower()
        if scan not in ("on", "off", "1", "0"):
            raise gcmd.error("SCAN must be on or off")
        if scan in ("on", "1"):
            now = self.reactor.monotonic()
            s.scanning = True
            s.scan_until = now + s.scan_timeout if s.scan_timeout else 0.
            self.reactor.update_timer(self.sensor_timer, self.reactor.NOW)
            gcmd.respond_info("Mage Hand: scanning the sensors %.0f times a second%s" % (
                s.rate, " for %.0f s" % (s.scan_timeout,) if s.scan_timeout else ""))
        else:
            s.scanning = False
            self.reactor.update_timer(self.sensor_timer, self.reactor.NEVER)
            gcmd.respond_info("Mage Hand: sensor scanning stopped")

    # --- board state ------------------------------------------------------
    def _load_pieces(self, start_position):
        if self.state_file and os.path.exists(self.state_file):
            try:
                with open(self.state_file) as f:
                    saved = json.load(f)
                pieces = parse_fen(saved["board"])
                self.captured = dict((tuple(int(v) for v in k.split(",")), ch)
                                     for k, ch in saved.get("captured", {}).items())
                game = saved.get("game") or {}
                self.game_id, self.game_ply = game.get("id", ""), int(game.get("ply", 0))
                return pieces
            except Exception:
                logging.exception("mage_hand: couldn't read %s; using start_position",
                                  self.state_file)
        if start_position.strip().lower() == "start":
            return parse_fen(START_FEN)
        if start_position.strip().lower() in ("", "empty"):
            return {}
        return parse_fen(start_position)

    def _save_pieces(self):
        if not self.state_file:
            return
        tmp = self.state_file + ".tmp"
        try:
            with open(tmp, "w") as f:
                json.dump({"board": to_fen(self.pieces),
                           "captured": dict(("%d,%d" % k, ch) for k, ch in self.captured.items()),
                           "game": {"id": self.game_id, "ply": self.game_ply}}, f)
            os.rename(tmp, self.state_file)
        except Exception:
            logging.exception("mage_hand: couldn't save the board to %s", self.state_file)

    # --- helpers ----------------------------------------------------------
    def _joints(self):
        """Joint angles (deg) from the motor positions."""
        return (self.stepper1.get_position()[0] + self.kin.zero1,
                self.stepper2.get_position()[0] + self.kin.zero2)

    def _run(self, script):
        self.gcode.run_script_from_command(script)

    def _move_params(self, gcmd):
        mode = gcmd.get("MODE", self.mode).lower()
        if mode not in self.MODES:
            raise gcmd.error("MODE must be line or joint")
        elbow_txt = gcmd.get("ELBOW", None)
        if elbow_txt is None:
            elbow = self.elbow
        else:
            elbow = self.ELBOWS.get(elbow_txt.lower())
            if elbow is None:
                raise gcmd.error("ELBOW must be auto, positive or negative")
        return {
            "mode": mode, "elbow": elbow, "elbow_given": elbow_txt is not None,
            "tip_speed": gcmd.get_float("TIP_SPEED", self.tip_speed, above=0.),
            "tip_accel": gcmd.get_float("TIP_ACCEL", self.tip_accel, above=0.),
            "joint_speed": gcmd.get_float("JOINT_SPEED", self.joint_speed, above=0.),
            "joint_accel": gcmd.get_float("JOINT_ACCEL", self.joint_accel, above=0.),
        }

    def _square(self, gcmd, param):
        text = gcmd.get(param)
        sq = Board.parse(text)
        if sq is None:
            raise gcmd.error("%s=%s is not a square (use a1..h8)" % (param, text))
        return sq

    def _folded(self, angles):
        """The arm is folded up near the base (e.g. at the rest pose), where a
        straight line would start with a slow swing of joint 1."""
        return math.hypot(*self.kin.tip(*angles)) < self.board.square / 4.

    def _route_point_ok(self, p):
        r = math.hypot(*self.board.lattice_to_robot(p))
        return self.kin.reach_min <= r <= self.kin.reach_max

    def _plan_legs(self, start, waypoints, p):
        """List of legs: ("joint", (t1, t2)) or ("line", [(x, y, t1, t2), ...]).
        For a piece move waypoints = [pick-up, carry point..., drop]."""
        piece = p.get("piece")
        if p["mode"] == "line":
            try:
                if piece and (self.travel_mode == "joint" or self._folded(start)):
                    return plan_piece_joint_travel(self.kin, start, waypoints[0], waypoints[1:],
                                                   p["elbow"], self.segment, self.joint1_limit)
                if not piece and self._folded(start):
                    p["from_rest"] = True      # a joint move gets out of the fold directly
                else:
                    branch = self.kin.line_branch(start, p["elbow"] or None)
                    legs = self.kin.plan_lines(start, waypoints, branch, self.segment,
                                               self.joint1_limit)
                    if piece:                  # travel line, then one continuous carry
                        return [("line", legs[0]), ("line", [q for l in legs[1:] for q in l])]
                    return [("line", pts) for pts in legs]
            except WindingError:
                if not self.auto_unwind:
                    raise
                # Auto-unwind: a joint move goes straight to the target angle,
                # so it turns joint 1 back towards rest on the way.
                p["unwound"] = True
                if piece:       # keep the carried piece on its route: unwind on the travel
                    return plan_piece_joint_travel(self.kin, start, waypoints[0], waypoints[1:],
                                                   p["elbow"], self.segment, self.joint1_limit)
        if piece and p["mode"] == "joint":
            waypoints = [waypoints[0], waypoints[-1]]   # joint moves can't follow a route
        legs, prev = [], start
        for x, y in waypoints:
            s = (p.get("exact_joints") or p.get("target_joints")
                 or self.kin.solve(x, y, p["elbow"], prev))
            if s is None:
                raise PlanError("Target X%.1f Y%.1f is out of reach" % (x, y))
            legs.append(("joint", s))
            prev = s
        return legs

    def _motor(self, angles):
        return angles[0] - self.kin.zero1, angles[1] - self.kin.zero2

    def _plan(self, start, waypoints, p):
        """Returns (gcode_moves_script, finals, line_distance_mm). Raises PlanError."""
        legs = self._plan_legs(start, waypoints, p)
        p["leg_kinds"] = [kind for kind, _ in legs]
        actions = p.get("actions") or [""] * len(legs)
        body, finals, prev, dist = ["G90"], [], start, 0.
        tip_feed, joint_feed = p["tip_speed"] * 60., p["joint_speed"] * 60.
        for (kind, leg), action in zip(legs, actions):
            if kind == "joint":
                m1, m2 = self._motor(leg)
                body.append("G1 %s%.4f %s%.4f F%.1f"
                            % (self.axis1, m1, self.axis2, m2, joint_feed))
                prev = leg
            else:
                x0, y0 = self.kin.tip(*prev)
                # X/Y carry the tip position so F is the tip speed (kinematics: none)
                body += ["SET_VELOCITY_LIMIT VELOCITY=%.3f ACCEL=%.3f"
                         % (p["tip_speed"], p["tip_accel"]),
                         "G92 X%.4f Y%.4f" % (x0, y0)]
                lx, ly = x0, y0
                for x, y, a1, a2 in leg:
                    m1, m2 = self._motor((a1, a2))
                    body.append("G1 X%.4f Y%.4f %s%.4f %s%.4f F%.1f"
                                % (x, y, self.axis1, m1, self.axis2, m2, tip_feed))
                    dist += math.hypot(x - lx, y - ly)
                    lx, ly = x, y
                prev = (leg[-1][2], leg[-1][3])
            body.append("M400")
            if action:
                body.append(action)
            finals.append(prev)
        has_line = any(kind == "line" for kind, _ in legs)
        return "\n".join(body), finals, (dist if has_line else None)

    def _execute(self, gcmd, waypoints, p, label):
        self._run("M400")                 # settle so the stepper positions are final
        start = self._joints()
        try:
            moves, finals, dist = self._plan(start, waypoints, p)
        except PlanError as e:
            raise gcmd.error(str(e))
        toolhead = self.printer.lookup_object("toolhead")
        old_v, old_a = toolhead.get_max_velocity()
        limits = ("LIMIT_VELOCITY=%.3f LIMIT_ACCEL=%.3f INSTANTANEOUS_CORNER_VELOCITY=%.3f"
                  % (p["joint_speed"], p["joint_accel"], self.corner_v))
        self._run("\n".join([
            self._unregister_script(),
            "MANUAL_STEPPER STEPPER=%s ENABLE=1" % (self.name1,),
            "MANUAL_STEPPER STEPPER=%s ENABLE=1" % (self.name2,),
            "MANUAL_STEPPER STEPPER=%s GCODE_AXIS=%s %s" % (self.name1, self.axis1, limits),
            "MANUAL_STEPPER STEPPER=%s GCODE_AXIS=%s %s" % (self.name2, self.axis2, limits)]))
        try:
            self._run(moves)
        finally:
            # Always hand the steppers back, even after an error mid-move.
            for script in (self._unregister_script(),
                           "SET_VELOCITY_LIMIT VELOCITY=%.3f ACCEL=%.3f" % (old_v, old_a)):
                try:
                    self._run(script)
                except Exception:
                    logging.exception("mage_hand: cleanup failed")
        kinds = p.get("leg_kinds", [])
        if "line" not in kinds:
            how = "joint move"
        elif "joint" in kinds:
            how = "joint travel, straight-line carry"
        else:
            how = "straight line"
        if p.get("routed"):
            how += ", routed along the square edges"
        if p.get("unwound"):
            how += ", unwinding joint 1"
        if p.get("from_rest"):
            how += " out of the rest pose"
        extra = ", %.1f mm" % (dist,) if dist is not None else ""
        self.last_move, self.last_move_how = label, how
        gcmd.respond_info("Mage Hand: %s done (%s%s). J1 %.2f, J2 %.2f"
                          % (label, how, extra, finals[-1][0], finals[-1][1]))

    def _unregister_script(self):
        return ("MANUAL_STEPPER STEPPER=%s GCODE_AXIS=\nMANUAL_STEPPER STEPPER=%s GCODE_AXIS="
                % (self.name1, self.name2))

    def _check_reach(self, gcmd, sq):
        x, y = self.board.centre(sq)
        if math.hypot(x, y) > self.kin.reach_max:
            raise gcmd.error("%s is out of reach (%.1f mm from the base, max %.0f mm)"
                             % (Board.name(sq), math.hypot(x, y), self.kin.reach_max))
        return x, y

    # --- move commands ----------------------------------------------------
    def cmd_MOVE_TO_SQUARE(self, gcmd):
        sq = self._square(gcmd, "SQUARE")
        p = self._move_params(gcmd)
        self._execute(gcmd, [self._check_reach(gcmd, sq)], p, "move to " + Board.name(sq))

    def _obstacles(self, moving):
        """Lattice points of every piece except the one being moved (on the board
        or in the capture slots)."""
        return ([square_point(sq) for sq in sorted(self.pieces) if square_point(sq) != moving]
                + [pt for pt in sorted(self.captured) if pt != moving])

    def _point_xy(self, gcmd, pt, name):
        xy = self.board.lattice_to_robot(pt)
        if math.hypot(*xy) > self.kin.reach_max:
            raise gcmd.error("%s is out of reach (%.1f mm from the base, max %.0f mm)"
                             % (name, math.hypot(*xy), self.kin.reach_max))
        return xy

    def _carry(self, gcmd, base_p, start_pt, goal_pt, label, route_mode, lo=0, hi=2 * SQUARES):
        """Pick a piece up at lattice point start_pt and put it down at goal_pt,
        routed around the other pieces when route_mode is auto."""
        p = dict(base_p)
        pick_xy = self._point_xy(gcmd, start_pt, label.split(" ")[0])
        drop_xy = self._point_xy(gcmd, goal_pt, label.split(" ")[-1])
        carry = [drop_xy]
        if route_mode == "auto" and p["mode"] == "line":
            route = route_points(start_pt, goal_pt, self._obstacles(start_pt),
                                 self._route_point_ok, lo, hi)
            if route is None:
                raise gcmd.error("No clear path for %s around the other pieces" % (label,))
            if len(route) > 2:
                carry = [self.board.lattice_to_robot(q) for q in route[1:-1]] + [drop_xy]
                p["routed"] = True
        pick, drop = self._pick_drop_actions()
        p["actions"] = [pick, drop]
        p["piece"] = True
        self._cancel_magnet_timer()        # the move switches the magnet itself
        try:
            self._execute(gcmd, [pick_xy] + carry, p, label)
        except Exception:
            if self.magnet is not None:      # never leave the magnet on after a failed move
                try:
                    self._run(self._magnet_gcode(False) + "\nM400")
                except Exception:
                    logging.exception("mage_hand: couldn't switch the magnet off")
            raise

    def _route_mode(self, gcmd):
        route_mode = gcmd.get("ROUTE", self.route).lower()
        if route_mode not in ("auto", "direct"):
            raise gcmd.error("ROUTE must be auto or direct")
        return route_mode

    def cmd_MOVE_PIECE(self, gcmd):
        frm, to = self._square(gcmd, "FROM"), self._square(gcmd, "TO")
        if frm == to:
            raise gcmd.error("FROM and TO are the same square")
        if to in self.pieces:
            raise gcmd.error("%s is occupied. Use CHESS_MOVE for captures, or move or remove"
                             " that piece first (e.g. SET_SQUARE SQUARE=%s)"
                             % (Board.name(to), Board.name(to)))
        p = self._move_params(gcmd)
        self._carry(gcmd, p, square_point(frm), square_point(to),
                    "%s -> %s" % (Board.name(frm), Board.name(to)), self._route_mode(gcmd))
        self.pieces[to] = self.pieces.pop(frm, "?")
        self._save_pieces()

    # --- chess ------------------------------------------------------------
    def _capture(self, gcmd, p, sq, route_mode):
        """Move the piece on `sq` to the next free capture slot."""
        piece = self.pieces[sq]
        white = piece.isupper()
        for slot in capture_slots(white):
            if slot in self.captured:
                continue
            if math.hypot(*self.board.lattice_to_robot(slot)) > self.kin.reach_max:
                continue
            self._carry(gcmd, p, square_point(sq), slot,
                        "%s -> capture slot" % (Board.name(sq),), route_mode,
                        lo=-2, hi=2 * SQUARES + 2)
            del self.pieces[sq]
            self.captured[slot] = piece
            self._save_pieces()
            return
        raise gcmd.error("No free capture slot within reach for the piece on %s - "
                         "clear some captured pieces and run SET_BOARD" % (Board.name(sq),))

    def cmd_CHESS_MOVE(self, gcmd):
        uci = gcmd.get("MOVE").strip().lower()
        frm, to = Board.parse(uci[0:2]), Board.parse(uci[2:4])
        promo = uci[4:5]
        if frm is None or to is None or len(uci) not in (4, 5) or (promo and promo not in "qrbn"):
            raise gcmd.error("MOVE=%s is not a UCI move (e.g. e2e4, e7e8q)" % (uci,))
        game = gcmd.get("GAME", None)
        ply = gcmd.get_int("PLY", None)
        if game is not None:
            if game != self.game_id:
                raise gcmd.error("The board is tracking game '%s', not '%s' - run CHESS_NEW_GAME"
                                 % (self.game_id or "none", game))
            if ply is not None and ply <= self.game_ply:
                gcmd.respond_info("Mage Hand: move %d of %s is already on the board" % (ply, game))
                return
            if ply is not None and ply != self.game_ply + 1:
                raise gcmd.error("Out of sync: the board has %d moves of %s, this is move %d"
                                 % (self.game_ply, game, ply))
        piece = self.pieces.get(frm)
        if piece is None:
            raise gcmd.error("There's no piece on %s in the board position - is it out of sync?"
                             % (Board.name(frm),))
        p = self._move_params(gcmd)
        route_mode = self._route_mode(gcmd)
        notes = []
        # Captures: the taken piece leaves first (en passant takes the pawn beside).
        captured_sq = None
        if to in self.pieces:
            captured_sq = to
        elif piece in "Pp" and frm[0] != to[0]:
            captured_sq = (to[0], frm[1])
            if captured_sq not in self.pieces:
                captured_sq = None
            else:
                notes.append("en passant")
        if captured_sq is not None:
            notes.append("took %s on %s" % (self.pieces[captured_sq], Board.name(captured_sq)))
            self._capture(gcmd, p, captured_sq, route_mode)
        self._carry(gcmd, p, square_point(frm), square_point(to),
                    "%s -> %s" % (Board.name(frm), Board.name(to)), route_mode)
        self.pieces[to] = self.pieces.pop(frm)
        self._save_pieces()
        # Castling: the king moved two files, so bring the rook round.
        if piece in "Kk" and abs(to[0] - frm[0]) == 2:
            rook_from = (7 if to[0] > frm[0] else 0, frm[1])
            rook_to = ((frm[0] + to[0]) // 2, frm[1])
            if rook_from in self.pieces:
                self._carry(gcmd, p, square_point(rook_from), square_point(rook_to),
                            "%s -> %s" % (Board.name(rook_from), Board.name(rook_to)), route_mode)
                self.pieces[rook_to] = self.pieces.pop(rook_from)
                notes.append("castled")
        # Promotion: the pawn stays on the board but now counts as the new piece.
        if promo:
            new = promo.upper() if piece.isupper() else promo
            self.pieces[to] = new
            notes.append("promoted to %s - swap the pawn on %s by hand if you like"
                         % (new, Board.name(to)))
        if game is not None:
            self.game_ply = ply if ply is not None else self.game_ply + 1
        self._save_pieces()
        gcmd.respond_info("Mage Hand: played %s%s" % (uci, (" (" + ", ".join(notes) + ")")
                                                       if notes else ""))

    def cmd_CHESS_NEW_GAME(self, gcmd):
        game = gcmd.get("GAME")
        ply = gcmd.get_int("PLY", 0, minval=0)
        fen = gcmd.get("FEN", None)
        if fen is not None:
            try:
                self.pieces = parse_fen(fen)
            except ValueError as e:
                raise gcmd.error("Bad FEN: %s" % (e,))
            self.captured = {}
        elif ply == 0 and to_fen(self.pieces) != START_FEN:
            raise gcmd.error("Set the pieces up in the start position (SET_BOARD POSITION=start)"
                             " before starting a game")
        self.game_id, self.game_ply = game, ply
        self._save_pieces()
        gcmd.respond_info("Mage Hand: tracking game %s from move %d" % (game, ply))

    def cmd_MOVE_TO_XY(self, gcmd):
        x, y = gcmd.get_float("X"), gcmd.get_float("Y")
        p = self._move_params(gcmd)
        self._execute(gcmd, [(x, y)], p, "move to X%.1f Y%.1f" % (x, y))

    def cmd_MOVE_JOINTS(self, gcmd):
        j1 = gcmd.get_float("J1")
        j2 = gcmd.get_float("J2", minval=-360., maxval=360.)
        j2 = self.kin.canon(j1, j2)[1]     # the equivalent angle nearest the rest pose
        p = self._move_params(gcmd)
        if p["mode"] == "joint":
            p["exact_joints"] = (j1, j2)       # go to these angles exactly, no IK
        else:
            p["target_joints"] = (j1, j2)      # used if the move becomes a joint move
        if p["mode"] == "line" and not p["elbow_given"]:
            p["elbow"] = self.kin.elbow_branch(j2) or p["elbow"]
        self._execute(gcmd, [self.kin.tip(j1, j2)], p, "move to J1 %.2f J2 %.2f" % (j1, j2))

    def cmd_MAGE_HAND_PARK(self, gcmd):
        p = self._move_params(gcmd)
        p["mode"] = "joint"
        p["exact_joints"] = (self.kin.zero1, self.kin.zero2)
        self._execute(gcmd, [self.kin.tip(self.kin.zero1, self.kin.zero2)], p, "park")

    def cmd_MAGE_HAND_SET_ZERO(self, gcmd):
        self._run("\n".join([self._unregister_script(),
                             "MANUAL_STEPPER STEPPER=%s SET_POSITION=0" % (self.name1,),
                             "MANUAL_STEPPER STEPPER=%s SET_POSITION=0" % (self.name2,)]))
        gcmd.respond_info("Mage Hand: rest pose set (J1 %.1f, J2 %.1f)"
                          % (self.kin.zero1, self.kin.zero2))

    # --- board commands ---------------------------------------------------
    def cmd_SET_BOARD(self, gcmd):
        position = gcmd.get("POSITION", None)
        fen = gcmd.get("FEN", None)
        if position is not None:
            position = position.lower()
            if position not in ("start", "empty"):
                raise gcmd.error("POSITION must be start or empty")
            fen = START_FEN if position == "start" else "8/8/8/8/8/8/8/8"
        if fen is None:
            raise gcmd.error("SET_BOARD needs POSITION=start|empty or FEN=<placement>")
        try:
            self.pieces = parse_fen(fen)
        except ValueError as e:
            raise gcmd.error("Bad FEN: %s" % (e,))
        self.captured = {}          # the board was set up by hand: capture slots cleared
        self._save_pieces()
        gcmd.respond_info("Mage Hand: board set to %s" % (to_fen(self.pieces),))

    def cmd_SET_SQUARE(self, gcmd):
        sq = self._square(gcmd, "SQUARE")
        piece = gcmd.get("PIECE", "").strip()
        if piece in ("", ".", "-", "empty"):
            self.pieces.pop(sq, None)
        elif len(piece) == 1 and piece in PIECE_CHARS:
            self.pieces[sq] = piece
        else:
            raise gcmd.error("PIECE must be one of %s (or nothing to empty the square)"
                             % (PIECE_CHARS,))
        self._save_pieces()

    def cmd_SET_MAGE_HAND(self, gcmd):
        b = self.board
        size = gcmd.get_float("BOARD_SIZE", b.size, above=0.)
        cx = gcmd.get_float("BOARD_CENTRE_X", b.cx)
        cy = gcmd.get_float("BOARD_CENTRE_Y", b.cy)
        rot = gcmd.get_float("BOARD_ROTATION", b.rotation)
        b.set_geometry(size, cx, cy, rot)
        gcmd.respond_info(
            "Mage Hand: board %.1f mm (%.2f mm squares), centre X%.2f Y%.2f, rotation %.2f.\n"
            "Until Klipper restarts - to keep it, set in [mage_hand]:\n"
            "board_size: %.2f\nboard_centre_x: %.2f\nboard_centre_y: %.2f\nboard_rotation: %.2f"
            % (size, b.square, cx, cy, rot, size, cx, cy, rot))

    def cmd_MAGE_HAND_STATUS(self, gcmd):
        st = self.get_status(None)
        gcmd.respond_info("Mage Hand: J1 %.2f J2 %.2f | tip X%.1f Y%.1f | square %s | board %s"
                          % (st["joints"][0], st["joints"][1], st["tip"][0], st["tip"][1],
                             st["square"] or "none", st["board"]))

    def get_status(self, eventtime):
        joints = self._joints() if self.stepper1 is not None else (self.kin.zero1,
                                                                   self.kin.zero2)
        tip = self.kin.tip(*joints)
        sq = None if self._folded(joints) else self.board.square_at(*tip)
        return {
            "joints": list(joints), "tip": list(tip),
            "square": Board.name(sq) if sq else None,
            "board": to_fen(self.pieces),
            "captured": [[pt[0], pt[1], ch] for pt, ch in sorted(self.captured.items())],
            "game_id": self.game_id, "game_ply": self.game_ply,
            "link1_length": self.kin.l1, "link2_length": self.kin.l2,
            "zero_joint1": self.kin.zero1, "zero_joint2": self.kin.zero2,
            "board_size": self.board.size,
            "board_centre": [self.board.cx, self.board.cy],
            "board_rotation": self.board.rotation,
            "mode": self.mode, "elbow": {0: "auto", 1: "positive", -1: "negative"}[self.elbow],
            "tip_speed": self.tip_speed, "tip_accel": self.tip_accel,
            "joint_speed": self.joint_speed, "joint_accel": self.joint_accel,
            "pick_gcode": self.has_pick, "drop_gcode": self.has_drop,
            "pick_dwell": self.pick_dwell, "drop_dwell": self.drop_dwell,
            "magnet_pin": self.magnet_pin, "magnet": self._magnet_is_on(),
            "magnet_power": self.magnet_power, "magnet_timeout": self.magnet_timeout,
            "stepper1": self.name1, "stepper2": self.name2,
            "travel_mode": self.travel_mode, "route": self.route,
            "segment_length": self.segment, "joint1_limit": self.joint1_limit,
            "auto_unwind": self.auto_unwind,
            "last_move": self.last_move, "last_move_how": self.last_move_how,
            "sensors_configured": self.sensors.configured,
            "sensors": self.sensors.closed if self.sensors.configured else None,
            "sensor_raw": list(self.sensors.raw) if self.sensors.configured else [],
            "sensor_map": self.sensor_names,
            "sensor_pins": ({"select": self.sensors.select_pins,
                             "signal": self.sensors.signal_pins}
                            if self.sensors.configured else None),
            "sensor_scanning": self.sensors.configured and self.sensors.scanning,
            "sensor_error": self.sensors.error if self.sensors.configured else "",
        }


def load_config(config):
    return MageHand(config)
