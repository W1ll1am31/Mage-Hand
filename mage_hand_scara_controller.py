#!/usr/bin/env python3
"""Mage Hand - SCARA chessboard controller.

Pick a square on a standard 400 x 400 mm board (click it, or type e.g. "e4"),
the two joint angles are solved with two-link inverse kinematics, and
"Send to motors" pushes the move to Klipper through Moonraker.

Two move types:
  * Straight line - the end effector travels in a straight line from where the
    arm is now to the target. The line is cut into short segments, each
    solved with inverse kinematics, and streamed to Klipper as G1 moves with
    the two manual steppers registered as extra G-code axes (A and B).
    Klipper's look-ahead planner blends the segments, so the tip moves at a
    constant speed (mm/s), slowing automatically wherever a joint would
    exceed its speed limit. Requires Klipper from May 2025 or later
    (MANUAL_STEPPER ... GCODE_AXIS) and [printer] kinematics: none.
  * Joint (direct) - both motors move straight to their target angles
    (MANUAL_STEPPER MOVE); fastest, but the tip follows a curved path.

Coordinate frame (robot frame, millimetres):
    origin  = centre of the arm's base (joint 1 axis)
    +X      = the arm's zero direction (straight right on screen)
    +Y      = 90 deg anticlockwise from +X (up on screen)
Joint 1 is measured anticlockwise from +X; joint 2 is relative to link 1.

The board is positioned by the "Board offset" (where the board CENTRE sits
relative to the arm base) and "Board rotation". With rotation 0, White sits
at the bottom of the screen and a1 is the bottom-left square.

Run:
    MOONRAKER_URL=http://<pi-address>:7125 python3 mage_hand_scara_controller.py
"""
import json
import math
import os
import re
import urllib.error
import urllib.parse
import urllib.request

from PySide6.QtCore import Qt, QObject, QPointF, QThread, QTimer, Signal
from PySide6.QtGui import QBrush, QColor, QFont, QPainter, QPen, QPolygonF
from PySide6.QtWidgets import (
    QApplication, QComboBox, QDoubleSpinBox, QFormLayout, QFrame, QGroupBox,
    QHBoxLayout, QLabel, QLineEdit, QMainWindow, QMessageBox, QPushButton,
    QScrollArea, QVBoxLayout, QWidget,
)

# --- Machine geometry -------------------------------------------------------
LINK1_MM = 150.0          # base -> elbow
LINK2_MM = 150.0          # elbow -> end effector
REACH_MAX_MM = LINK1_MM + LINK2_MM
REACH_MIN_MM = abs(LINK1_MM - LINK2_MM)

# --- Board geometry ---------------------------------------------------------
BOARD_MM = 400.0
SQUARES = 8
SQUARE_MM = BOARD_MM / SQUARES   # 50 mm
FILES = "abcdefgh"

# --- Klipper / motion -------------------------------------------------------
MOONRAKER_URL = os.getenv("MOONRAKER_URL", "http://127.0.0.1:7125").rstrip("/")
STEPPER1, STEPPER2 = "arm1", "arm2"     # [manual_stepper arm1] / [manual_stepper arm2]
AXIS1, AXIS2 = "A", "B"                 # G-code letters used during straight-line moves

LINE_SEGMENT_MM = 2.0          # tip stays within ~0.03 mm of the ideal line
CORNER_VELOCITY_DEG_S = 5.0    # max joint speed change allowed between segments
JOINT1_SOFT_LIMIT_DEG = 270.0  # refuse straight lines that wind joint 1 past this

ELBOW_AUTO = "auto"
ELBOW_POS = 1
ELBOW_NEG = -1

MOVE_LINE = "line"
MOVE_JOINT = "joint"


# --- Kinematics -------------------------------------------------------------
def wrap_degrees(value):
    return (value + 180.0) % 360.0 - 180.0


def unwrap_near(angle, reference):
    """Equivalent angle (mod 360) closest to reference - keeps joints continuous."""
    return reference + wrap_degrees(angle - reference)


def forward_kinematics(theta1, theta2):
    """Joint angles (deg) -> (elbow_xy, tip_xy) in the robot frame (mm)."""
    a1 = math.radians(theta1)
    a12 = math.radians(theta1 + theta2)
    elbow = (LINK1_MM * math.cos(a1), LINK1_MM * math.sin(a1))
    tip = (elbow[0] + LINK2_MM * math.cos(a12), elbow[1] + LINK2_MM * math.sin(a12))
    return elbow, tip


def tip_position(theta1, theta2):
    return forward_kinematics(theta1, theta2)[1]


def inverse_kinematics(x, y, elbow_sign):
    """Target (x, y) mm -> (theta1, theta2) degrees, or None if unreachable.

    elbow_sign=+1 gives theta2 > 0 (link 2 bends anticlockwise from link 1),
    elbow_sign=-1 gives theta2 < 0.
    """
    r2 = x * x + y * y
    c2 = (r2 - LINK1_MM ** 2 - LINK2_MM ** 2) / (2.0 * LINK1_MM * LINK2_MM)
    if c2 > 1.0 + 1e-9 or c2 < -1.0 - 1e-9:
        return None
    c2 = max(-1.0, min(1.0, c2))
    t2 = elbow_sign * math.acos(c2)
    k1 = LINK1_MM + LINK2_MM * math.cos(t2)
    k2 = LINK2_MM * math.sin(t2)
    t1 = math.atan2(y, x) - math.atan2(k2, k1)
    return wrap_degrees(math.degrees(t1)), math.degrees(t2)


def elbow_branch(theta2, tolerance=0.5):
    """+1 / -1 for which way the elbow is bent, 0 if the arm is (nearly) straight."""
    t2 = wrap_degrees(theta2)
    if abs(abs(t2) - 180.0) < 1e-9:
        return 1 if theta2 > 0 else -1
    if t2 > tolerance:
        return 1
    if t2 < -tolerance:
        return -1
    return 0


def solve_for_target(x, y, elbow_mode, current):
    """Pick an IK solution. In auto mode choose the one needing least joint travel."""
    if elbow_mode == ELBOW_AUTO:
        options = [s for s in (inverse_kinematics(x, y, ELBOW_POS),
                               inverse_kinematics(x, y, ELBOW_NEG)) if s]
        if not options:
            return None
        return min(options, key=lambda s: max(abs(s[0] - current[0]),
                                               abs(s[1] - current[1])))
    return inverse_kinematics(x, y, elbow_mode)


def ik_continuous(x, y, branch, previous):
    """IK on a fixed elbow branch, unwrapped so both joints stay continuous."""
    if math.hypot(x, y) < 1e-6:     # tip on the base axis: joint 1 is free
        return previous[0], unwrap_near(branch * 180.0, previous[1])
    sol = inverse_kinematics(x, y, branch)
    if sol is None:
        return None
    return unwrap_near(sol[0], previous[0]), unwrap_near(sol[1], previous[1])


class PlanError(Exception):
    pass


def resolve_line_branch(start_angles, preferred_branch):
    """Straight lines keep the current elbow bend; it can't flip mid-line."""
    current = elbow_branch(start_angles[1])
    if current and preferred_branch and preferred_branch != current:
        raise PlanError("A straight-line move can't flip the elbow. Use a Joint move "
                        "to change elbow direction, or pick Auto.")
    return current or preferred_branch or ELBOW_POS


def plan_line(start_angles, target_xy, branch, segment_mm=LINE_SEGMENT_MM):
    """Plan a straight tip path from the pose start_angles to target_xy.

    Returns (start_xy, [(x, y, theta1, theta2), ...]) with one entry per
    segment end; the last entry is the target.
    """
    x0, y0 = tip_position(*start_angles)
    x1, y1 = target_xy
    if math.hypot(x1, y1) > REACH_MAX_MM + 1e-6:
        raise PlanError("Target is out of reach.")
    dist = math.hypot(x1 - x0, y1 - y0)
    n = max(1, math.ceil(dist / segment_mm))
    prev = start_angles
    points = []
    for i in range(1, n + 1):
        t = i / n
        x, y = x0 + (x1 - x0) * t, y0 + (y1 - y0) * t
        sol = ik_continuous(x, y, branch, prev)
        if sol is None:
            raise PlanError(f"Path leaves the arm's reach at X {x:.1f}, Y {y:.1f}.")
        if abs(sol[0]) > JOINT1_SOFT_LIMIT_DEG:
            raise PlanError(f"Straight line would wind joint 1 to {sol[0]:.0f}°. "
                            "Use a Joint move to unwind it first.")
        points.append((x, y, sol[0], sol[1]))
        prev = sol
    return (x0, y0), points


# --- Klipper scripts --------------------------------------------------------
def gcode_unregister_axes():
    # Harmless if not registered (and ignored by older Klipper versions).
    return (f"MANUAL_STEPPER STEPPER={STEPPER1} GCODE_AXIS=\n"
            f"MANUAL_STEPPER STEPPER={STEPPER2} GCODE_AXIS=")


def gcode_enable(on=True):
    v = 1 if on else 0
    return (f"MANUAL_STEPPER STEPPER={STEPPER1} ENABLE={v}\n"
            f"MANUAL_STEPPER STEPPER={STEPPER2} ENABLE={v}")


def gcode_register_axes(joint_speed, joint_accel):
    common = (f"LIMIT_VELOCITY={joint_speed:.3f} LIMIT_ACCEL={joint_accel:.3f} "
              f"INSTANTANEOUS_CORNER_VELOCITY={CORNER_VELOCITY_DEG_S:.3f}")
    return (f"MANUAL_STEPPER STEPPER={STEPPER1} GCODE_AXIS={AXIS1} {common}\n"
            f"MANUAL_STEPPER STEPPER={STEPPER2} GCODE_AXIS={AXIS2} {common}")


def gcode_line_route(start_xy, legs, tip_speed, tip_accel, actions=None):
    """G-code for one or more planned straight lines, run back to back.

    legs    - list of point lists from plan_line(), each continuing from the last
    actions - optional G-code to run after each leg (e.g. pick up / drop); the
              arm comes to a full stop (M400) before an action runs.

    With kinematics: none, X/Y drive no motors; they carry the tip position so
    the planner works in tip millimetres (F = tip speed) and blends segments.
    """
    actions = actions or [""] * len(legs)
    feed = tip_speed * 60.0
    lines = [
        f"SET_VELOCITY_LIMIT VELOCITY={tip_speed:.3f} ACCEL={tip_accel:.3f}",
        "G90",
        f"G92 X{start_xy[0]:.4f} Y{start_xy[1]:.4f}",
    ]
    for points, action in zip(legs, actions):
        for x, y, a1, a2 in points:
            lines.append(f"G1 X{x:.4f} Y{y:.4f} {AXIS1}{a1:.4f} {AXIS2}{a2:.4f} F{feed:.1f}")
        lines.append("M400")
        if action:
            lines.append(action)
    return "\n".join(lines)


def gcode_line_moves(start_xy, points, tip_speed, tip_accel):
    """G-code for a single planned straight line."""
    return gcode_line_route(start_xy, [points], tip_speed, tip_accel)


def gcode_joint_route(angle_list, speed, accel, actions=None):
    """Direct joint moves through each (theta1, theta2), stopping at each one."""
    actions = actions or [""] * len(angle_list)
    lines = [gcode_unregister_axes(), gcode_enable(True)]
    for (a1, a2), action in zip(angle_list, actions):
        # Queue both steppers without waiting between them so both start together.
        lines += [
            f"MANUAL_STEPPER STEPPER={STEPPER1} MOVE={a1:.4f} "
            f"SPEED={speed:.3f} ACCEL={accel:.3f} SYNC=0",
            f"MANUAL_STEPPER STEPPER={STEPPER2} MOVE={a2:.4f} "
            f"SPEED={speed:.3f} ACCEL={accel:.3f} SYNC=0",
            # M400 alone doesn't wait for SYNC=0 manual moves; SYNC=1 makes the
            # toolhead wait until each stepper has actually finished.
            f"MANUAL_STEPPER STEPPER={STEPPER1} SYNC=1",
            f"MANUAL_STEPPER STEPPER={STEPPER2} SYNC=1",
            "M400",
        ]
        if action:
            lines.append(action)
    return "\n".join(lines)


def gcode_joint_move(a1, a2, speed, accel):
    return gcode_joint_route([(a1, a2)], speed, accel)


def gcode_action(command, pause_s=0.0):
    """User G-code to run at a square, plus an optional dwell."""
    parts = [command.strip()] if command and command.strip() else []
    if pause_s > 0:
        parts.append(f"G4 P{int(round(pause_s * 1000))}")
    return "\n".join(parts)


# --- Board ------------------------------------------------------------------
def parse_square(text):
    text = text.strip().lower()
    if len(text) != 2 or text[0] not in FILES or text[1] not in "12345678":
        return None
    return FILES.index(text[0]), int(text[1]) - 1


def square_name(file_idx, rank_idx):
    return f"{FILES[file_idx]}{rank_idx + 1}"


class BoardGeometry:
    """Maps chess squares to robot-frame millimetres and back."""

    def __init__(self, offset_x=0.0, offset_y=0.0, rotation_deg=0.0):
        self.offset_x = offset_x
        self.offset_y = offset_y
        self.rotation_deg = rotation_deg

    # board-local frame: origin at board centre, +x towards the h-file,
    # +y towards rank 8
    def local_to_robot(self, lx, ly):
        a = math.radians(self.rotation_deg)
        return (self.offset_x + lx * math.cos(a) - ly * math.sin(a),
                self.offset_y + lx * math.sin(a) + ly * math.cos(a))

    def robot_to_local(self, x, y):
        a = math.radians(self.rotation_deg)
        dx, dy = x - self.offset_x, y - self.offset_y
        return (dx * math.cos(a) + dy * math.sin(a),
                -dx * math.sin(a) + dy * math.cos(a))

    def square_centre(self, file_idx, rank_idx):
        lx = (file_idx - (SQUARES - 1) / 2.0) * SQUARE_MM
        ly = (rank_idx - (SQUARES - 1) / 2.0) * SQUARE_MM
        return self.local_to_robot(lx, ly)

    def square_corners(self, file_idx, rank_idx):
        x0 = -BOARD_MM / 2.0 + file_idx * SQUARE_MM
        y0 = -BOARD_MM / 2.0 + rank_idx * SQUARE_MM
        return [self.local_to_robot(px, py) for px, py in (
            (x0, y0), (x0 + SQUARE_MM, y0),
            (x0 + SQUARE_MM, y0 + SQUARE_MM), (x0, y0 + SQUARE_MM))]

    def board_corners(self):
        h = BOARD_MM / 2.0
        return [self.local_to_robot(px, py)
                for px, py in ((-h, -h), (h, -h), (h, h), (-h, h))]

    def square_at(self, x, y):
        lx, ly = self.robot_to_local(x, y)
        f = math.floor((lx + BOARD_MM / 2.0) / SQUARE_MM)
        r = math.floor((ly + BOARD_MM / 2.0) / SQUARE_MM)
        if 0 <= f < SQUARES and 0 <= r < SQUARES:
            return f, r
        return None

    def is_reachable(self, file_idx, rank_idx):
        x, y = self.square_centre(file_idx, rank_idx)
        return REACH_MIN_MM <= math.hypot(x, y) <= REACH_MAX_MM


# --- Canvas -----------------------------------------------------------------
class ScaraCanvas(QWidget):
    anglesChanged = Signal(float, float)      # emitted on manual drag only
    squareClicked = Signal(int, int)

    HANDLE_PX = 18
    DRAG_START_PX = 4

    def __init__(self, board, parent=None):
        super().__init__(parent)
        self.setMinimumSize(620, 560)
        self.setMouseTracking(True)
        self.board = board
        self.theta1 = 0.0
        self.theta2 = 0.0
        self.motor_pose = None        # where Klipper says the arm is
        self.show_path = True
        self.selected = None
        self.piece_from = None
        self.piece_to = None
        self.route = []               # waypoints (x, y) for the path preview
        self.hover = None
        self.scale = 1.0
        self.origin = (0.0, 0.0)
        self.press_pos = None
        self.press_joint = 0
        self.dragging = False

    # world <-> screen
    def update_view(self):
        pts = list(self.board.board_corners()) + [
            (-REACH_MAX_MM, -REACH_MAX_MM), (REACH_MAX_MM, REACH_MAX_MM)]
        min_x = min(p[0] for p in pts) - 25
        max_x = max(p[0] for p in pts) + 25
        min_y = min(p[1] for p in pts) - 25
        max_y = max(p[1] for p in pts) + 25
        top, bottom, side = 40, 30, 16
        avail_w = self.width() - 2 * side
        avail_h = self.height() - top - bottom
        self.scale = min(avail_w / (max_x - min_x), avail_h / (max_y - min_y))
        slack_x = (avail_w - (max_x - min_x) * self.scale) / 2.0
        slack_y = (avail_h - (max_y - min_y) * self.scale) / 2.0
        self.origin = (side + slack_x - min_x * self.scale,
                       top + slack_y + max_y * self.scale)

    def to_screen(self, x, y):
        return QPointF(self.origin[0] + x * self.scale, self.origin[1] - y * self.scale)

    def to_world(self, pos):
        return ((pos.x() - self.origin[0]) / self.scale,
                (self.origin[1] - pos.y()) / self.scale)

    def set_angles(self, theta1, theta2, emit=True):
        self.theta1 = float(theta1)
        self.theta2 = float(theta2)
        self.update()
        if emit:
            self.anglesChanged.emit(self.theta1, self.theta2)

    def set_motor_pose(self, pose):
        self.motor_pose = pose
        self.update()

    def set_show_path(self, show):
        self.show_path = show
        self.update()

    def set_selected(self, square):
        self.selected = square
        self.update()

    def set_piece(self, from_sq, to_sq):
        self.piece_from, self.piece_to = from_sq, to_sq
        self.update()

    def set_route(self, waypoints):
        self.route = list(waypoints)
        self.update()

    def joint_points(self, theta1=None, theta2=None):
        t1 = self.theta1 if theta1 is None else theta1
        t2 = self.theta2 if theta2 is None else theta2
        elbow, tip = forward_kinematics(t1, t2)
        return self.to_screen(0, 0), self.to_screen(*elbow), self.to_screen(*tip)

    # painting
    def paintEvent(self, event):
        self.update_view()
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        p.fillRect(self.rect(), QColor("#f7f8fa"))

        light, dark = QColor("#f0d9b5"), QColor("#b58863")
        unreachable = QColor(214, 69, 65, 120)

        # Squares
        p.setPen(Qt.PenStyle.NoPen)
        for f in range(SQUARES):
            for r in range(SQUARES):
                poly = QPolygonF([self.to_screen(*c) for c in self.board.square_corners(f, r)])
                p.setBrush(QBrush(dark if (f + r) % 2 == 0 else light))
                p.drawPolygon(poly)
                if not self.board.is_reachable(f, r):
                    p.setBrush(QBrush(unreachable))
                    p.drawPolygon(poly)

        # Board outline
        p.setPen(QPen(QColor("#5d4037"), 2))
        p.setBrush(Qt.BrushStyle.NoBrush)
        p.drawPolygon(QPolygonF([self.to_screen(*c) for c in self.board.board_corners()]))

        # Hover and selection
        if self.hover and self.hover != self.selected:
            p.setPen(QPen(QColor("#3c6eaa"), 2, Qt.PenStyle.DashLine))
            p.drawPolygon(QPolygonF([self.to_screen(*c)
                                     for c in self.board.square_corners(*self.hover)]))
        if self.selected:
            p.setPen(QPen(QColor("#2e7d32"), 4))
            p.drawPolygon(QPolygonF([self.to_screen(*c)
                                     for c in self.board.square_corners(*self.selected)]))
        for sq, colour, tag in ((self.piece_from, "#1565c0", "FROM"),
                                (self.piece_to, "#2e7d32", "TO")):
            if sq is None:
                continue
            p.setPen(QPen(QColor(colour), 4))
            p.setBrush(Qt.BrushStyle.NoBrush)
            p.drawPolygon(QPolygonF([self.to_screen(*c)
                                     for c in self.board.square_corners(*sq)]))
            c = self.to_screen(*self.board.square_centre(*sq))
            p.setFont(QFont("Sans Serif", 8, QFont.Weight.Bold))
            p.setPen(QColor(colour))
            p.drawText(int(c.x() - 14), int(c.y() - SQUARE_MM * self.scale / 2 + 13), tag)

        # File and rank labels (follow board rotation)
        p.setPen(QColor("#5d4037"))
        p.setFont(QFont("Sans Serif", 9, QFont.Weight.DemiBold))
        edge = BOARD_MM / 2.0 + 11
        for i in range(SQUARES):
            c = (i - (SQUARES - 1) / 2.0) * SQUARE_MM
            for label, (lx, ly) in ((FILES[i], (c, -edge)), (str(i + 1), (-edge, c))):
                pt = self.to_screen(*self.board.local_to_robot(lx, ly))
                p.drawText(int(pt.x() - 4), int(pt.y() + 4), label)

        # Reach envelope
        base, elbow, tip = self.joint_points()
        rad = REACH_MAX_MM * self.scale
        p.setPen(QPen(QColor("#8a97a8"), 1, Qt.PenStyle.DashLine))
        p.setBrush(Qt.BrushStyle.NoBrush)
        p.drawEllipse(base, rad, rad)

        # Current (actual) arm pose as a ghost, plus the straight-line path
        if self.motor_pose is not None:
            _, g_elbow, g_tip = self.joint_points(*self.motor_pose)
            ghost = QPen(QColor(90, 100, 115, 90), 11, Qt.PenStyle.SolidLine,
                         Qt.PenCapStyle.RoundCap)
            p.setPen(ghost)
            p.drawLine(base, g_elbow)
            p.drawLine(g_elbow, g_tip)
            if self.show_path:
                stops = [self.to_screen(*xy) for xy in self.route] or [tip]
                p.setPen(QPen(QColor("#2e7d32"), 2, Qt.PenStyle.DashLine))
                p.drawPolyline(QPolygonF([g_tip] + stops))
            p.setPen(QPen(QColor("#ffffff"), 2))
            p.setBrush(QBrush(QColor(90, 100, 115, 140)))
            p.drawEllipse(g_tip, 7, 7)

        # Target arm pose (slightly transparent so the board shows through)
        p.setPen(QPen(QColor(60, 110, 170, 210), 13, Qt.PenStyle.SolidLine,
                      Qt.PenCapStyle.RoundCap))
        p.drawLine(base, elbow)
        p.setPen(QPen(QColor(209, 123, 53, 210), 13, Qt.PenStyle.SolidLine,
                      Qt.PenCapStyle.RoundCap))
        p.drawLine(elbow, tip)

        p.setPen(QPen(QColor("#ffffff"), 3))
        p.setBrush(QBrush(QColor("#283747")))
        p.drawEllipse(base, 11, 11)
        p.setBrush(QBrush(QColor("#3c6eaa")))
        p.drawEllipse(elbow, 12, 12)
        p.setBrush(QBrush(QColor("#d17b35")))
        p.drawEllipse(tip, 12, 12)

        # Target crosshairs on the waypoint square centres
        p.setPen(QPen(QColor("#2e7d32"), 2))
        for xy in self.route:
            c = self.to_screen(*xy)
            p.drawLine(QPointF(c.x() - 7, c.y()), QPointF(c.x() + 7, c.y()))
            p.drawLine(QPointF(c.x(), c.y() - 7), QPointF(c.x(), c.y() + 7))

        p.setPen(QColor("#596575"))
        p.setFont(QFont("Sans Serif", 9))
        p.drawText(16, 22, "Click squares to target them. Drag the blue elbow / orange end "
                           "for manual moves. Grey arm = current position.")
        p.drawText(16, self.height() - 12,
                   f"Links: {LINK1_MM:.0f} + {LINK2_MM:.0f} mm   |   Board: "
                   f"{BOARD_MM:.0f} mm, {SQUARE_MM:.0f} mm squares   |   "
                   "Red tint = out of reach")

    # mouse
    def mousePressEvent(self, event):
        if event.button() != Qt.MouseButton.LeftButton:
            return
        _, elbow, tip = self.joint_points()
        pos = event.position()
        self.press_pos = pos
        self.dragging = False
        if math.hypot(pos.x() - tip.x(), pos.y() - tip.y()) <= self.HANDLE_PX:
            self.press_joint = 2
        elif math.hypot(pos.x() - elbow.x(), pos.y() - elbow.y()) <= self.HANDLE_PX:
            self.press_joint = 1
        else:
            self.press_joint = 0

    def mouseMoveEvent(self, event):
        pos = event.position()
        if not (event.buttons() & Qt.MouseButton.LeftButton):
            hover = self.board.square_at(*self.to_world(pos))
            if hover != self.hover:
                self.hover = hover
                self.update()
            return
        if self.press_joint == 0 or self.press_pos is None:
            return
        if not self.dragging:
            if math.hypot(pos.x() - self.press_pos.x(),
                          pos.y() - self.press_pos.y()) < self.DRAG_START_PX:
                return
            self.dragging = True
        base, elbow, _ = self.joint_points()
        if self.press_joint == 1:
            self.theta1 = wrap_degrees(math.degrees(math.atan2(base.y() - pos.y(),
                                                               pos.x() - base.x())))
        else:
            abs_angle = math.degrees(math.atan2(elbow.y() - pos.y(), pos.x() - elbow.x()))
            self.theta2 = wrap_degrees(abs_angle - self.theta1)
        self.update()
        self.anglesChanged.emit(self.theta1, self.theta2)

    def mouseReleaseEvent(self, event):
        if event.button() != Qt.MouseButton.LeftButton:
            return
        if not self.dragging and self.press_pos is not None:
            sq = self.board.square_at(*self.to_world(event.position()))
            if sq is not None:
                self.squareClicked.emit(*sq)
        self.press_pos = None
        self.press_joint = 0
        self.dragging = False

    def leaveEvent(self, event):
        self.hover = None
        self.update()


# --- Moonraker --------------------------------------------------------------
class MoonrakerError(Exception):
    pass


class LineMovesUnsupported(MoonrakerError):
    pass


class MoonrakerClient:
    def __init__(self, url):
        self.url = url

    def _request(self, path, payload=None, timeout=30):
        data = None if payload is None else json.dumps(payload).encode("utf-8")
        req = urllib.request.Request(
            self.url + path, data=data,
            headers={"Content-Type": "application/json"},
            method="GET" if payload is None else "POST")
        try:
            with urllib.request.urlopen(req, timeout=timeout) as response:
                body = response.read().decode("utf-8", errors="replace")
        except urllib.error.HTTPError as exc:
            try:
                detail = exc.read().decode("utf-8", errors="replace")
                detail = json.loads(detail).get("error", {}).get("message", detail)
            except Exception:
                detail = str(exc)
            raise MoonrakerError(f"HTTP {exc.code}: {detail}") from None
        except Exception as exc:
            raise MoonrakerError(str(exc)) from None
        return json.loads(body) if body else {}

    def script(self, text, timeout=30):
        return self._request("/printer/gcode/script", {"script": text}, timeout)

    def query_gcode_move(self):
        q = urllib.parse.urlencode({"gcode_move": "axis_map,position"})
        res = self._request(f"/printer/objects/query?{q}")
        return res["result"]["status"]["gcode_move"]


def _read_registered_angles(client):
    """Joint angles from Klipper while the steppers are registered as A/B."""
    status = client.query_gcode_move()
    amap, pos = status.get("axis_map", {}), status.get("position", [])
    if AXIS1 not in amap or AXIS2 not in amap:
        raise LineMovesUnsupported(
            "This Klipper doesn't support MANUAL_STEPPER GCODE_AXIS (added May 2025). "
            "Update Klipper for straight-line moves; Joint moves still work.")
    return pos[amap[AXIS1]], pos[amap[AXIS2]]


def _safe_unregister(client):
    try:
        client.script(gcode_unregister_axes())
    except MoonrakerError:
        pass


def job_read_position(client):
    client.script(gcode_unregister_axes() + "\n" + gcode_register_axes(90, 180))
    try:
        angles = _read_registered_angles(client)
    finally:
        _safe_unregister(client)
    return f"Read position: joint 1 {angles[0]:.2f}°, joint 2 {angles[1]:.2f}°.", angles


def job_line_route(client, waypoints, preferred_branch, tip_speed, tip_accel,
                   joint_speed, joint_accel, actions, label):
    """Straight lines from the arm's actual position through each waypoint."""
    client.script("\n".join([gcode_unregister_axes(), gcode_enable(True),
                             gcode_register_axes(joint_speed, joint_accel)]))
    try:
        start = _read_registered_angles(client)
        try:
            branch = resolve_line_branch(start, preferred_branch)
            legs, prev, start_xy = [], start, None
            for xy in waypoints:
                leg_start_xy, points = plan_line(prev, xy, branch)
                start_xy = start_xy or leg_start_xy
                legs.append(points)
                prev = points[-1][2], points[-1][3]
        except PlanError as exc:
            raise MoonrakerError(str(exc)) from None
        dist = 0.0
        last = start_xy
        for xy in waypoints:
            dist += math.hypot(xy[0] - last[0], xy[1] - last[1])
            last = xy
        timeout = 30 + 10 * dist / max(tip_speed, 1.0)
        client.script(gcode_line_route(start_xy, legs, tip_speed, tip_accel, actions), timeout)
    finally:
        _safe_unregister(client)
    segments = sum(len(leg) for leg in legs)
    return (f"Straight-line move{label} done: {dist:.1f} mm in {segments} segments."), prev


def job_joint_route(client, angle_list, speed, accel, actions, label):
    span = sum(max(abs(a1), abs(a2), 1.0) for a1, a2 in angle_list)
    client.script(gcode_joint_route(angle_list, speed, accel, actions),
                  timeout=30 + 4 * span / speed)
    return f"Joint move{label} done.", tuple(angle_list[-1])


def job_set_zero(client):
    client.script("\n".join([
        gcode_unregister_axes(),
        f"MANUAL_STEPPER STEPPER={STEPPER1} SET_POSITION=0",
        f"MANUAL_STEPPER STEPPER={STEPPER2} SET_POSITION=0"]))
    return "Both motor positions set to zero.", (0.0, 0.0)


def job_disable(client):
    client.script(gcode_unregister_axes() + "\n" + gcode_enable(False))
    return "Motors disabled. If the arm is moved by hand, zero it or read its position.", None


class JobWorker(QObject):
    finished = Signal(bool, str, object)   # ok, message, joint angles or None

    def __init__(self, url, fn, *args):
        super().__init__()
        self.url = url
        self.fn = fn
        self.args = args

    def run(self):
        try:
            message, result = self.fn(MoonrakerClient(self.url), *self.args)
            self.finished.emit(True, message, result)
        except LineMovesUnsupported as exc:
            self.finished.emit(False, str(exc), "unsupported")
        except MoonrakerError as exc:
            self.finished.emit(False, str(exc), None)
        except Exception as exc:   # never leave the UI stuck in "busy"
            self.finished.emit(False, f"{type(exc).__name__}: {exc}", None)


# --- Main window ------------------------------------------------------------
class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Mage Hand - SCARA Chessboard Controller")
        self.resize(1120, 880)
        self.thread = None
        self.worker = None
        self.board = BoardGeometry()
        self.selected = None            # single-square target
        self.piece_from = None          # piece move: pick-up square
        self.piece_to = None            # piece move: drop square
        self.planned_angles = []        # joint angles at each waypoint (preview)
        self.motor_pose = (0.0, 0.0)    # last known Klipper joint angles
        self.pose_known = False

        root = QWidget()
        self.setCentralWidget(root)
        main = QHBoxLayout(root)

        self.canvas = ScaraCanvas(self.board)
        main.addWidget(self.canvas, 1)

        panel_widget = QWidget()
        panel = QVBoxLayout(panel_widget)
        panel.setContentsMargins(0, 0, 8, 0)
        scroll = QScrollArea()
        scroll.setWidget(panel_widget)
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.Shape.NoFrame)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        right = QWidget()
        right.setFixedWidth(360)
        right_layout = QVBoxLayout(right)
        right_layout.setContentsMargins(0, 0, 0, 0)
        right_layout.addWidget(scroll, 1)
        actions = QVBoxLayout()
        right_layout.addLayout(actions)
        main.addWidget(right)

        # Connection / current position
        host_box = QGroupBox("Arm")
        host_layout = QVBoxLayout(host_box)
        self.url_label = QLabel(f"Moonraker: {MOONRAKER_URL}")
        self.url_label.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        host_layout.addWidget(self.url_label)
        self.pose_label = QLabel()
        self.pose_label.setWordWrap(True)
        host_layout.addWidget(self.pose_label)
        self.read_button = QPushButton("Read position from Klipper")
        self.read_button.clicked.connect(self.read_position)
        host_layout.addWidget(self.read_button)
        panel.addWidget(host_box)

        # Square selection
        square_box = QGroupBox("Target")
        square_layout = QVBoxLayout(square_box)
        self.select_mode = QComboBox()
        self.select_mode.addItem("Single square", "single")
        self.select_mode.addItem("Piece move (from → to)", "piece")
        self.select_mode.currentIndexChanged.connect(self.select_mode_changed)
        square_layout.addWidget(self.select_mode)
        row = QHBoxLayout()
        self.square_input = QLineEdit()
        self.square_input.setPlaceholderText("e.g. e4")
        self.square_input.setMaxLength(8)
        self.square_input.returnPressed.connect(self.select_from_text)
        go = QPushButton("Select")
        go.clicked.connect(self.select_from_text)
        row.addWidget(self.square_input, 1)
        row.addWidget(go)
        square_layout.addLayout(row)
        form = QFormLayout()
        self.elbow_mode = QComboBox()
        self.elbow_mode.addItem("Auto", ELBOW_AUTO)
        self.elbow_mode.addItem("Joint 2 positive", ELBOW_POS)
        self.elbow_mode.addItem("Joint 2 negative", ELBOW_NEG)
        self.elbow_mode.setToolTip(
            "Auto: straight lines keep the current elbow bend; joint moves pick "
            "the bend needing least travel.")
        self.elbow_mode.currentIndexChanged.connect(self.resolve_selected)
        form.addRow("Elbow:", self.elbow_mode)
        square_layout.addLayout(form)
        self.target_label = QLabel("No square selected.")
        self.target_label.setWordWrap(True)
        square_layout.addWidget(self.target_label)
        panel.addWidget(square_box)

        # Piece handling (used by piece moves)
        self.piece_box = QGroupBox("Piece handling")
        piece_form = QFormLayout(self.piece_box)
        self.pick_gcode = QLineEdit()
        self.pick_gcode.setPlaceholderText("optional, e.g. MAGNET_ON")
        self.drop_gcode = QLineEdit()
        self.drop_gcode.setPlaceholderText("optional, e.g. MAGNET_OFF")
        self.pick_pause = self._spin(0.0, 10.0, 0.5, " s", 1)
        self.pick_pause.setSingleStep(0.1)
        piece_form.addRow("Pick-up G-code:", self.pick_gcode)
        piece_form.addRow("Pause at pick-up:", self.pick_pause)
        piece_form.addRow("Drop G-code:", self.drop_gcode)
        self.piece_box.setVisible(False)
        panel.addWidget(self.piece_box)

        # Board placement
        board_box = QGroupBox("Board placement (relative to arm base)")
        board_form = QFormLayout(board_box)
        self.off_x = self._spin(-300, 300, 0.0, " mm", 1)
        self.off_y = self._spin(-300, 300, 0.0, " mm", 1)
        self.rotation = QComboBox()
        for deg, label in ((0, "0° (White at bottom)"), (90, "90°"),
                           (180, "180° (White at top)"), (270, "270°")):
            self.rotation.addItem(label, deg)
        board_form.addRow("Centre X:", self.off_x)
        board_form.addRow("Centre Y:", self.off_y)
        board_form.addRow("Rotation:", self.rotation)
        self.off_x.valueChanged.connect(self.board_changed)
        self.off_y.valueChanged.connect(self.board_changed)
        self.rotation.currentIndexChanged.connect(self.board_changed)
        panel.addWidget(board_box)

        # Joint targets
        angle_box = QGroupBox("Joint targets")
        angle_form = QFormLayout(angle_box)
        self.j1 = self._spin(-360.0, 360.0, 0.0, "°", 2)
        self.j2 = self._spin(-180.0, 180.0, 0.0, "°", 2)
        angle_form.addRow("Joint 1 (base):", self.j1)
        angle_form.addRow("Joint 2 (relative):", self.j2)
        panel.addWidget(angle_box)

        # Motion
        motion_box = QGroupBox("Motion")
        motion_form = QFormLayout(motion_box)
        self.move_type = QComboBox()
        self.move_type.addItem("Straight line", MOVE_LINE)
        self.move_type.addItem("Joint (direct)", MOVE_JOINT)
        self.move_type.currentIndexChanged.connect(self.move_type_changed)
        self.tip_speed = self._spin(1.0, 500.0, 50.0, " mm/s", 1)
        self.tip_accel = self._spin(10.0, 10000.0, 500.0, " mm/s²", 0)
        self.speed = self._spin(1.0, 720.0, 90.0, " °/s", 1)
        self.accel = self._spin(1.0, 5000.0, 180.0, " °/s²", 0)
        motion_form.addRow("Tip speed:", self.tip_speed)
        motion_form.addRow("Tip accel:", self.tip_accel)
        motion_form.addRow("Joint max speed:", self.speed)
        motion_form.addRow("Joint accel:", self.accel)
        panel.addWidget(motion_box)

        panel.addStretch(1)
        note = QLabel(
            "Straight lines start from Klipper's reported position, keep the "
            "current elbow bend, and slow down near the base axis.")
        note.setWordWrap(True)
        note.setFrameStyle(QFrame.Shape.StyledPanel | QFrame.Shadow.Sunken)
        note.setMargin(8)
        panel.addWidget(note)

        # Always-visible actions (outside the scrolling area)
        type_row = QHBoxLayout()
        type_row.addWidget(QLabel("<b>Move type:</b>"))
        type_row.addWidget(self.move_type, 1)
        actions.addLayout(type_row)

        self.status = QLabel("Click a square, then Send to motors.")
        self.status.setWordWrap(True)
        self.status.setMinimumHeight(40)
        actions.addWidget(self.status)

        self.send_button = QPushButton("Send to motors")
        self.send_button.setMinimumHeight(44)
        self.send_button.setShortcut("Ctrl+Return")
        self.send_button.setToolTip("Ctrl+Return")
        self.send_button.clicked.connect(self.send_to_motors)
        actions.addWidget(self.send_button)

        self.zero_button = QPushButton("Set current motor position as zero")
        self.zero_button.setToolTip(
            "Sets Klipper's reported positions to zero without physically moving the arms.")
        self.zero_button.clicked.connect(self.set_zero)
        actions.addWidget(self.zero_button)

        self.disable_button = QPushButton("Disable motors")
        self.disable_button.clicked.connect(self.disable_motors)
        actions.addWidget(self.disable_button)

        self.canvas.anglesChanged.connect(self.on_manual_drag)
        self.canvas.squareClicked.connect(self.select_square)
        self.j1.valueChanged.connect(self.on_spinbox_edit)
        self.j2.valueChanged.connect(self.on_spinbox_edit)

        self.update_pose_display()
        self.move_type_changed()
        QTimer.singleShot(300, self.read_position)

    # widget helpers
    @staticmethod
    def _spin(lo, hi, value, suffix, decimals):
        s = QDoubleSpinBox()
        s.setRange(lo, hi)
        s.setDecimals(decimals)
        s.setSuffix(suffix)
        s.setValue(value)
        return s

    def set_spinboxes(self, a1, a2):
        self.j1.blockSignals(True)
        self.j2.blockSignals(True)
        self.j1.setValue(a1)
        self.j2.setValue(wrap_degrees(a2) if abs(a2) > 180 else a2)
        self.j1.blockSignals(False)
        self.j2.blockSignals(False)

    def is_line_mode(self):
        return self.move_type.currentData() == MOVE_LINE

    def busy(self):
        return self.thread is not None and self.thread.isRunning()

    def update_pose_display(self):
        a1, a2 = self.motor_pose
        x, y = tip_position(a1, a2)
        sq = self.board.square_at(x, y)
        where = f" (over {square_name(*sq)})" if sq else ""
        known = "" if self.pose_known else " <i>(assumed - not read from Klipper)</i>"
        self.pose_label.setText(
            f"Joint 1 {a1:.2f}°, Joint 2 {a2:.2f}°<br>"
            f"Tip X {x:.1f}, Y {y:.1f} mm{where}{known}")
        self.canvas.set_motor_pose(self.motor_pose)

    # square selection
    def is_piece_mode(self):
        return self.select_mode.currentData() == "piece"

    def has_selection(self):
        return self.selected is not None or self.piece_from is not None

    def select_mode_changed(self):
        piece = self.is_piece_mode()
        self.piece_box.setVisible(piece)
        self.square_input.setPlaceholderText("e.g. e2e4" if piece else "e.g. e4")
        self.square_input.clear()
        self.clear_selection()
        self.status.setText("Click the square to pick up from, then the square to move to."
                            if piece else "Click a square, then Send to motors.")

    def select_from_text(self):
        found = re.findall(r"[a-h][1-8]", self.square_input.text().lower())
        squares = [parse_square(f) for f in found]
        if not squares:
            example = "e2e4" if self.is_piece_mode() else "e4"
            self.status.setText(f"Enter squares like {example} (files a–h, ranks 1–8).")
            return
        if self.is_piece_mode() and len(squares) >= 2:
            self.piece_from, self.piece_to = squares[0], squares[1]
            self.resolve_selected()
        else:
            self.select_square(*squares[0])

    def select_square(self, file_idx, rank_idx):
        sq = (file_idx, rank_idx)
        if self.is_piece_mode():
            if self.piece_from is None or self.piece_to is not None:
                self.piece_from, self.piece_to = sq, None      # start a new move
            elif sq != self.piece_from:
                self.piece_to = sq
            text = square_name(*self.piece_from)
            if self.piece_to:
                text += square_name(*self.piece_to)
            self.square_input.setText(text)
        else:
            self.selected = sq
            self.square_input.setText(square_name(*sq))
        self.resolve_selected()

    def selected_squares(self):
        if self.is_piece_mode():
            return [s for s in (self.piece_from, self.piece_to) if s is not None]
        return [self.selected] if self.selected is not None else []

    def plan_waypoint_angles(self, waypoints):
        """Joint angles at each waypoint, consistent with the chosen move type."""
        mode = self.elbow_mode.currentData()
        prev, out = self.motor_pose, []
        if self.is_line_mode():
            preferred = None if mode == ELBOW_AUTO else mode
            branch = resolve_line_branch(prev, preferred)        # may raise PlanError
            for xy in waypoints:
                _, points = plan_line(prev, xy, branch)
                prev = points[-1][2], points[-1][3]
                out.append(prev)
        else:
            for xy in waypoints:
                sol = solve_for_target(xy[0], xy[1], mode, prev)
                if sol is None:
                    raise PlanError("Target is out of reach.")
                prev = sol
                out.append(prev)
        return out

    def _block_send(self, header, message):
        self.target_label.setText(f"{header}<br><span style='color:#c62828'>{message}</span>")
        self.status.setText(message)
        self.planned_angles = []
        self.send_button.setEnabled(False)

    def resolve_selected(self):
        """(Re)compute joint angles for the selection and preview them."""
        squares = self.selected_squares()
        piece = self.is_piece_mode()
        self.canvas.set_selected(None if piece else self.selected)
        self.canvas.set_piece(self.piece_from, self.piece_to)
        self.update_send_button_text()
        if not squares:
            self.canvas.set_route([])
            self.planned_angles = []
            return
        names = [square_name(*sq) for sq in squares]
        waypoints = [self.board.square_centre(*sq) for sq in squares]
        self.canvas.set_route(waypoints)
        header = " → ".join(f"<b>{n}</b>" for n in names)
        for n, (x, y) in zip(names, waypoints):
            if math.hypot(x, y) > REACH_MAX_MM:
                return self._block_send(header, f"{n} is out of reach - adjust the board placement.")
        try:
            angles = self.plan_waypoint_angles(waypoints)
        except PlanError as exc:
            return self._block_send(header, str(exc))
        self.planned_angles = angles
        t1, t2 = angles[-1]
        self.set_spinboxes(t1, t2)
        self.canvas.set_angles(t1, t2, emit=False)
        rows = [f"<b>{n}</b>: X {x:.1f}, Y {y:.1f} mm → J1 {a1:.1f}°, J2 {a2:.1f}°"
                for n, (x, y), (a1, a2) in zip(names, waypoints, angles)]
        kind = "straight lines" if self.is_line_mode() else "joint moves"
        if piece and self.piece_to is None:
            self.target_label.setText(rows[0] + "<br>Now click the square to move to.")
            self.status.setText(f"Pick-up square {names[0]} selected - click the destination.")
            self.send_button.setEnabled(False)
            return
        self.target_label.setText("<br>".join(rows))
        what = f"move piece {names[0]} → {names[1]}" if piece else f"move to {names[0]}"
        self.status.setText(f"Ready: {what} ({kind}). Click Send to motors.")
        self.send_button.setEnabled(not self.busy())

    def update_send_button_text(self):
        if self.is_piece_mode() and self.piece_from and self.piece_to:
            self.send_button.setText(f"Move piece {square_name(*self.piece_from)} → "
                                     f"{square_name(*self.piece_to)}")
        else:
            self.send_button.setText("Send to motors")

    def clear_selection(self):
        had = self.has_selection()
        self.selected = self.piece_from = self.piece_to = None
        self.planned_angles = []
        self.canvas.set_selected(None)
        self.canvas.set_piece(None, None)
        self.canvas.set_route([])
        self.update_send_button_text()
        if had:
            self.target_label.setText("Manual pose (no square selected).")
        self.send_button.setEnabled(not self.busy())

    def board_changed(self):
        self.board.offset_x = self.off_x.value()
        self.board.offset_y = self.off_y.value()
        self.board.rotation_deg = self.rotation.currentData()
        self.canvas.update()
        self.update_pose_display()
        self.resolve_selected()

    def move_type_changed(self):
        line = self.is_line_mode()
        self.tip_speed.setEnabled(line)
        self.tip_accel.setEnabled(line)
        self.canvas.set_show_path(line)
        self.resolve_selected()

    # manual control
    def on_manual_drag(self, a1, a2):
        self.set_spinboxes(a1, a2)
        self.clear_selection()

    def on_spinbox_edit(self):
        self.canvas.set_angles(self.j1.value(), self.j2.value(), emit=False)
        self.clear_selection()

    # Moonraker jobs
    def run_job(self, status_text, fn, *args):
        if self.busy():
            QMessageBox.information(self, "Busy", "A Moonraker command is already running.")
            return
        for b in (self.send_button, self.zero_button, self.disable_button, self.read_button):
            b.setEnabled(False)
        self.status.setText(status_text)
        self.thread = QThread(self)
        self.worker = JobWorker(MOONRAKER_URL, fn, *args)
        self.worker.moveToThread(self.thread)
        self.thread.started.connect(self.worker.run)
        self.worker.finished.connect(self.on_job_finished)
        self.worker.finished.connect(self.thread.quit)
        self.worker.finished.connect(self.worker.deleteLater)
        self.thread.start()

    def read_position(self):
        self.run_job("Reading arm position from Klipper…", job_read_position)

    def send_to_motors(self):
        squares = self.selected_squares()
        piece = self.is_piece_mode()
        if piece and len(squares) < 2:
            self.status.setText("Select both the pick-up and destination squares first.")
            return
        a1, a2 = self.j1.value(), self.j2.value()
        if squares:
            names = [square_name(*sq) for sq in squares]
            waypoints = [self.board.square_centre(*sq) for sq in squares]
            label = f" {names[0]} → {names[1]}" if piece else f" to {names[0]}"
        else:                           # manual pose from the spin boxes / dragging
            waypoints, label = [tip_position(a1, a2)], ""
        if piece:
            actions = [gcode_action(self.pick_gcode.text(), self.pick_pause.value()),
                       gcode_action(self.drop_gcode.text())]
        else:
            actions = [""]
        if self.is_line_mode():
            mode = self.elbow_mode.currentData()
            preferred = None if mode == ELBOW_AUTO else mode
            if not squares:             # manual pose: honour the dragged elbow bend
                preferred = elbow_branch(a2) or preferred
            self.run_job(f"Moving{label} in straight lines…", job_line_route,
                         waypoints, preferred, self.tip_speed.value(), self.tip_accel.value(),
                         self.speed.value(), self.accel.value(), actions, label)
        else:
            angles = self.planned_angles if squares else [(a1, a2)]
            if not angles:
                self.status.setText("Nothing to send - the target can't be reached.")
                return
            self.run_job(f"Joint move{label}…", job_joint_route,
                         angles, self.speed.value(), self.accel.value(), actions, label)

    def set_zero(self):
        answer = QMessageBox.warning(
            self,
            "Set motor zero",
            "This does not move the motors. It tells Klipper the current physical "
            "positions are 0° for both joints.\n\n"
            "Only do this when the arms are physically aligned with the UI's "
            "straight-right zero pose. Continue?",
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.Cancel,
            QMessageBox.StandardButton.Cancel,
        )
        if answer != QMessageBox.StandardButton.Yes:
            return
        self.run_job("Setting both motor positions to zero…", job_set_zero)

    def disable_motors(self):
        self.run_job("Disabling both motors…", job_disable)

    def on_job_finished(self, ok, message, result):
        for b in (self.zero_button, self.disable_button, self.read_button, self.send_button):
            b.setEnabled(True)
        if result == "unsupported":
            # Old Klipper: no straight lines, and we can't read the position.
            self.move_type.setCurrentIndex(self.move_type.findData(MOVE_JOINT))
            self.move_type.model().item(0).setEnabled(False)
        elif ok and isinstance(result, tuple):
            self.motor_pose = result
            self.pose_known = True
            if self.is_piece_mode() and self.piece_to is not None:
                self.clear_selection()          # move done - next click starts a new one
                self.target_label.setText("Click the next square to pick up from.")
            if not self.has_selection():
                self.set_spinboxes(*result)
                self.canvas.set_angles(*result, emit=False)
        self.update_pose_display()
        self.resolve_selected()
        self.status.setText(("" if ok else "Failed: ") + message[:500])


if __name__ == "__main__":
    app = QApplication([])
    window = MainWindow()
    window.show()
    app.exec()
