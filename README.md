# Mage Hand

A self-moving chessboard. A two-link SCARA arm under (or over) a 400 × 400 mm board moves the
pieces with a magnet. Klipper drives the arm. A web page served from the Pi lets you move it
by hand, move pieces, and play games against the Lichess bot. Every move, yours and the
bot's, is played on the real board.

This README explains how everything fits together, so the project can be picked up again
later.

---

## Contents

1. [Status at a glance](#status-at-a-glance)
2. [Hardware and software stack](#hardware-and-software-stack)
3. [Repository layout](#repository-layout)
4. [Architecture](#architecture)
5. [Conventions: angles, frames, squares](#conventions-angles-frames-squares)
6. [First-time setup](#first-time-setup)
7. [Deploying updates (`deploy.sh`)](#deploying-updates-deploysh)
8. [Configuration reference (`[mage_hand]`)](#configuration-reference-mage_hand)
9. [G-code command reference](#g-code-command-reference)
10. [The web page](#the-web-page)
11. [Lichess integration](#lichess-integration)
12. [How the motion works](#how-the-motion-works)
13. [State and persistence](#state-and-persistence)
14. [Calibration](#calibration)
15. [Troubleshooting](#troubleshooting)
16. [How it was tested](#how-it-was-tested)
17. [Maintenance notes (read before changing code)](#maintenance-notes-read-before-changing-code)
18. [Known limitations and ideas](#known-limitations-and-ideas)
19. [Design decisions and history](#design-decisions-and-history)

---

## Status at a glance

| Area | State |
|---|---|
| Arm control (joint moves, straight lines, constant tip speed) | Working |
| Squares → joint angles (inverse kinematics), board size and placement | Working, configurable, and adjustable live from the web page |
| Piece moves with routing around other pieces | Working |
| Board position tracking (FEN), saved across restarts | Working |
| Chess moves: captures to capture slots, castling, en passant, promotion | Working (promotion leaves the pawn on the board) |
| Lichess games against the bot, synced to the physical board | Working against a mock Lichess built from the API spec; check the first real game |
| Homing / endstops | **Not implemented.** Positions come from the motors being at the rest pose when Klipper starts |
| Resetting the board after a game | **Not implemented.** You set the pieces up by hand |
| Electromagnet (24 V, on the SKR Pico FAN1 header) | Switched by the module during piece moves; manual on/off button on the page. Tested in simulation, check on the real board |
| Reed-switch sensors (64, on 4 × CD74HC4067 muxes, read by the Pi) | Read by the module; **Sensors** mode on the page for wiring tests. Not used for play yet. Tested against simulated GPIO only |

---

## Hardware and software stack

- **Controller:** Raspberry Pi Zero running **Klipper**, **Moonraker** and **Fluidd** (installed with KIAUH).
- **Motor board:** BTT SKR Pico V1.0, connected to the Pi by UART serial (`/dev/serial0`, `restart_method: command`).
- **Electromagnet:** 24 V, on the SKR's FAN1 header (gpio17).
- **Piece sensing:** a reed switch under every square, read through four CD74HC4067 16-channel multiplexers wired to the **Pi's** GPIO header (not the SKR).
- **Arm:** two-link SCARA. Both links are **150 mm**: base axis to elbow axis, and elbow axis to end effector.
  - Each joint is a Klipper `[manual_stepper]` named `arm1` (base) and `arm2` (elbow). Positions are in **degrees**.
  - Maximum reach is 300 mm. The board's corners are about 283 mm from its centre, so **the base sits under the middle of the board**.
- **Board:** 8 × 8, default 400 mm (50 mm squares). Captured pieces go in the ring of squares just outside the board, so keep that space clear.
- **Klipper version:** **v0.13 or later** (May 2025). The module relies on `MANUAL_STEPPER … GCODE_AXIS=`.
- **Web page:** one static HTML file, served by nginx (already installed for Fluidd) on port **8090**.
- **Lichess:** reached directly from the browser. Lichess allows cross-origin requests.

---

## Repository layout

```
mage-hand/
├── README.md                      ← this file
├── deploy.sh                      ← copies everything to the Pi and restarts Klipper safely
├── docs/
│   ├── WIRING.md                  ← full wiring guide: power, UART, motors, magnet, muxes and reed switches
│   └── wiring.svg                 ← wiring overview diagram
├── klipper/
│   ├── mage_hand.py               ← the Klipper module ("extra"): kinematics, routing, chess, G-code commands
│   └── mage_hand.cfg              ← example [mage_hand] config + PARK_ARM macro (installed once, then yours)
├── web/
│   ├── index.html                 ← the whole web app (HTML + CSS + JS, no build step, no dependencies)
│   └── mage-hand.nginx.conf       ← nginx site: serves the page on :8090 and proxies Moonraker
├── mage_hand_scara_controller.py  ← LEGACY desktop app (PySide6), superseded by the web page
├── mage_hand_scara_controller.manual-backup.py ← LEGACY: the original manual-only desktop app
├── scara_motor_controller.py      ← LEGACY: original motor test app
└── .venv/                         ← Python venv for the legacy desktop apps (PySide6)
```

The legacy desktop apps don't know about the rest pose, board tracking or the Klipper module,
and would fight with it. **Don't use them with the current setup.** They're kept only for
reference.

On the Pi, `deploy.sh` produces this layout:

```
~/mage-hand/klipper/mage_hand.py          ← copy of the module
~/mage-hand/web/index.html                ← the page nginx serves
~/mage-hand/.loaded-module.sha256         ← which module version Klipper was last restarted with
~/klipper/klippy/extras/mage_hand.py      ← the module, copied in (not a symlink)
~/printer_data/config/mage_hand.cfg       ← your [mage_hand] config (never overwritten by deploy)
~/printer_data/config/mage_hand_board.json← board position, captured pieces and game sync state
/etc/nginx/sites-available/mage-hand      ← nginx site (installed with deploy.sh --nginx)
```

---

## Architecture

```
 Browser (Mac / phone)                         Raspberry Pi Zero
┌──────────────────────────┐   HTTP + WS   ┌──────────────┐   ┌───────────┐   unix   ┌───────────────────────┐  UART  ┌─────┐
│ web/index.html           │──────────────▶│ nginx :8090  │──▶│ Moonraker │─────────▶│ Klipper (klippy)       │───────▶│ SKR │──▶ 2 steppers
│ • board view + preview   │  /printer/*   │ static page +│   │  :7125    │  socket  │  + extras/mage_hand.py │        └─────┘
│ • move planner (mirror)  │  /server/*    │ API proxy    │   └───────────┘          └───────────────────────┘
│ • Lichess client         │  /websocket   └──────────────┘
└───────────┬──────────────┘
            │ HTTPS (CORS), bearer token from the browser's localStorage
            ▼
       lichess.org  (POST /api/challenge/ai, GET /api/board/game/stream/{id}, POST …/move/{uci})
```

Where each piece of work happens:

- **The Klipper module is the source of truth.** It holds the geometry, plans every move,
  runs every move, tracks the board position and records which game the board is following.
  Anything that can send G-code can drive the arm: Fluidd's console, macros, the page, or a
  future engine.
- **The web page is a front end.** It sends G-code through Moonraker and shows status from
  Moonraker's websocket. It contains a **mirror of the module's planner and router**, but
  only to draw an accurate preview of the path. Execution always happens in Klipper.
- **The Lichess client runs in the browser.** The token never touches the Pi. The page
  streams the game, sends your moves, and plays every new move on the board with
  `CHESS_MOVE`.
- **No extra services on the Pi.** The page is a static file and nginx was already running.
  The module runs inside Klipper's existing process. This keeps the Pi Zero's load low.

---

## Conventions: angles, frames, squares

**Robot frame (mm):**
- The origin is the **base joint axis**.
- **+X** is the direction link 1 points in its rest pose ("3 o'clock" when looking down).
- **+Y** is 90° anticlockwise from +X.

**Joint angles (degrees):**
- **Joint 1 (`J1`)** is link 1's angle from +X, anticlockwise.
- **Joint 2 (`J2`)** is link 2's angle *relative to link 1*: 0 = straight out, ±180 = folded back.

**Rest pose:** `J1 = 0`, `J2 = 180`. Link 1 points at 3 o'clock, and link 2 is folded back so
its end sits directly over the base pivot.

**The rest pose is the motors' zero.**
- `zero_joint1` / `zero_joint2` (default 0 / 180) give the joint angles when both motors are at 0.
- So `motor position = joint angle − zero`. Klipper's `manual_stepper` positions, and the A/B
  values in G-code, are **motor** positions. Everything else (status, `MOVE_JOINTS`, the page)
  uses **joint angles**.
- Klipper resets the manual steppers to 0 on every restart. With zero = rest pose, a parked arm
  is always where Klipper thinks it is after a restart.

**Joint 2's range is kept within ±180° of rest.** So J2 runs from 0 to 360, and 260 is the
same pose as −100. This stops link 2 swinging the long way round.

**Elbow direction:**
- The elbow is "positive" when J2 is between 0 and 180, and "negative" when it's between 180 and 360 (−180 to 0).
- A straight line can't flip the elbow. Only a joint move can.

**Winding** is how far joint 1 has turned from rest: |J1 − zero_joint1|. Straight lines keep
joint 1 continuous, so it can build up past ±180°. `joint1_limit` (270°) is the ceiling.

**Board frame:**
- `board_centre_x/y` is where the middle of the board sits in the robot frame.
- `board_rotation` turns the board about its centre.
- At rotation 0, **White is on the −Y side and a1 is at the bottom-left** of the page's view.
- Squares are `(file, rank)` with 0-based indices: a1 = (0, 0), h8 = (7, 7).

**Route lattice:**
- A grid of points every **half square** in board coordinates. (0, 0) is a1's outer corner and (16, 16) is h8's.
- Square `(f, r)` has its centre at lattice point `(2f+1, 2r+1)`. Lines between squares are at even coordinates.
- The capture slots are at lattice −1 and 17 (just outside the board). Routes to them may use −2 to 18.

---

## First-time setup

### 1. Klipper config prerequisites (`printer.cfg`)

```ini
[printer]
kinematics: none          # required: X/Y drive no motors (the module uses them to carry the tip position)
max_velocity: 100         # the module sets its own limits per move and restores these afterwards
max_accel: 1000

[manual_stepper arm1]      # base joint
step_pin: ...              # your SKR pins
dir_pin: ...
enable_pin: ...
microsteps: 16             # 32/64 with interpolation is smoother - see Troubleshooting
rotation_distance: 360     # units must be DEGREES OF THE JOINT
#gear_ratio: 60:20         # if there's a belt reduction
velocity: 90
accel: 180

[manual_stepper arm2]      # elbow joint
...same idea...

[include mage_hand.cfg]
```

The names `arm1` / `arm2` are set by `stepper1` / `stepper2` in `[mage_hand]`.

### 2. Install

From the Mac, in this folder:

```bash
./deploy.sh <pi-address> --nginx      # first time: also installs the nginx site
```

This:
- copies `klipper/` and `web/` to `~/mage-hand/`
- copies the module into `~/klipper/klippy/extras/`
- installs `mage_hand.cfg` into the config folder **if there isn't one**
- installs the nginx site
- restarts Klipper if needed

Then:

1. Add `[include mage_hand.cfg]` to `printer.cfg`. The script warns if it's missing.
2. Open `mage_hand.cfg` in Fluidd and check `stepper1/2`, the link lengths and the board placement.
3. **Put the arm in the rest pose** and press **Set zero** on the page (or run `MAGE_HAND_SET_ZERO`).
4. Open **`http://<pi-address>:8090/`**.

If your Pi user isn't `pi`, `deploy.sh --nginx` sets the nginx `root` to the right home
folder. If you install the nginx config by hand, change `root` yourself.

### 3. Electromagnet

The magnet is a 24 V electromagnet on the **FAN1** header of the BTT SKR Pico V1.0 (**gpio17**).
Klipper drives it as an `[output_pin]`, and `[mage_hand]` switches it by name.

Add to `mage_hand.cfg` (or `printer.cfg`):

```ini
[output_pin magnet]
pin: gpio17                # FAN1 (FAN2 = gpio18, FAN3 = gpio20)
value: 0                   # off at start-up
shutdown_value: 0          # off on E-stop / MCU shutdown
#pwm: True                 # only if you want magnet_power below 1
#cycle_time: 0.01

[mage_hand]
...
magnet_pin: magnet
```

Then:
- **Remove any other section using gpio17.** The Klipper SKR Pico example config puts `[fan]` there.
- **Remove any old `pick_gcode` / `drop_gcode`.** They override the built-in magnet switching.
- Restart Klipper (or `./deploy.sh`) and test with the page's **Magnet on / off** button.

**Electrical notes:**
- The fan headers switch the **negative** side. The + pin is VIN (24 V) all the time, so the
  magnet's two wires go one to each header pin, and neither should touch ground. A plain
  electromagnet coil isn't polarised, so either way round works (it only matters for the diode,
  and for magnets in the pieces rather than steel).
- Keep the magnet's current within what the fan MOSFET can take. BTT doesn't publish a per-port
  figure for the Pico (similar boards are about 1 A). Above that, use the header to drive an
  external MOSFET module.
- A coil kicks back when switched off. Fit a flyback diode (1N4007 / 1N5819) across the magnet,
  cathode (stripe) to +, unless you know the board already has one on that header.

**What the module does:**
- **Pick-up:** magnet on, pause `pick_dwell` (0.5 s), then carry.
- **Drop:** magnet off, pause `drop_dwell` (0.3 s) so the piece lets go, then move on.
- The switching is queued on Klipper's motion timeline, so it happens exactly when the arm
  arrives, not when the command is sent.
- If a move fails part-way, the magnet is switched off before the error is reported.
- E-stop and MCU shutdown switch it off (`shutdown_value: 0`).
- `MAGE_HAND_MAGNET STATE=on` (the page's button) switches it off again after `magnet_timeout`
  seconds (30), so a test can't leave the coil cooking. Set 0 to disable the timeout.

### 4. Reed-switch sensors (optional)

Full wiring, including the channel → square table and mechanical notes, is in
[docs/WIRING.md](docs/WIRING.md).

There's a reed switch under every square. They're read through four **CD74HC4067** 16-channel
multiplexers wired to the **Pi Zero's GPIO header**. The Klipper module reads them directly through
the Linux GPIO device (`/dev/gpiochip0`), so no extra service or library is needed.

**Wiring** (BCM GPIO numbers, with the physical header pin in brackets; these are the defaults in
the example config, and you can change them):

| Multiplexer pin | Connect to |
|---|---|
| VCC | **3.3 V** (pin 1 or 17). Not 5 V: the Pi's pins are 3.3 V only |
| GND, and **EN** | GND (pins 30, 34, 39…). EN low = always enabled |
| S0, S1, S2, S3 (all four muxes in parallel) | GPIO 5 (29), 6 (31), 13 (33), 19 (35) |
| SIG of mux 1 (files a + b) | GPIO 26 (37) |
| SIG of mux 2 (files c + d) | GPIO 16 (36) |
| SIG of mux 3 (files e + f) | GPIO 20 (38) |
| SIG of mux 4 (files g + h) | GPIO 21 (40) |
| C0–C15 | One side of a reed switch each. The other side of every switch goes to GND |

- **Default channel order (`sensor_layout: up`):** C0–C7 are the first file, ranks 1–8 (C0 = a1,
  C7 = a8). C8–C15 are the second file, ranks 1–8 (C8 = b1). `snake` runs the second file from 8
  down to 1. `sensor_map` lists any other order in full.
- The Pi's internal pull-ups hold each SIG high, so a closed switch (a piece) reads low.
- Fit a 100 nF capacitor across VCC/GND at each mux. On long runs, 10 kΩ pull-ups from each SIG to
  3.3 V make the readings steadier than the Pi's weak internal ones.
- **Avoid GPIO 14/15** (the UART to the SKR). The module refuses them. Avoid pins used by anything
  you've enabled in `config.txt` (I²C, SPI, 1-Wire).

**Config** (in `[mage_hand]`):

```ini
sensor_select_pins: 5, 6, 13, 19     # S0, S1, S2, S3
sensor_signal_pins: 26, 16, 20, 21   # SIG of mux 1, 2, 3, 4
```

Restart Klipper (or `./deploy.sh`), then:
- In the console, `MAGE_HAND_SENSORS` prints a map of closed switches and the raw channels per mux.
- On the page, use **Sensors** mode (see [The web page](#the-web-page)).

If the GPIO can't be opened (wrong pin, permissions), Klipper still starts and the arm still
works. The error shows on the page's Sensors card and in the console.

### 5. Lichess (optional)

1. Create a personal API token at lichess.org (account → API access tokens) with the scopes
   **`board:play`** and **`challenge:write`**. The link in the page's Lichess card opens that
   page and asks for those scopes. Tick them yourself if they aren't already selected.
2. Paste it into the **Lichess** card and press Save. It's stored in that browser only.

---

## Deploying updates (`deploy.sh`)

```
./deploy.sh <[user@]host> [--no-restart] [--nginx]
```

| Option / variable | Meaning |
|---|---|
| `--no-restart` | Copy files but don't restart Klipper even if the module changed |
| `--nginx` | (Re)install the nginx site (uses sudo) |
| `MAGE_HAND_PI` | Default target if none is given |
| `KLIPPER_DIR` | Klipper checkout on the Pi (default `~/klipper`) |
| `CONFIG_DIR` | Klipper config folder (default `~/printer_data/config`) |
| `MOONRAKER_PORT` | Default 7125 |

What it does, in order:

1. Opens **one SSH connection** for the whole run (at most one password prompt).
2. Copies files to `~/mage-hand/` and fixes permissions. The `chmod 644` / `o+x ~` steps prevent nginx 403 errors.
3. Copies the module into `klippy/extras/` (replacing an old symlink if there is one) and adds it to `~/klipper/.git/info/exclude` so Klipper updates stay clean.
4. **Never overwrites your `mage_hand.cfg`.** It only installs one if it's missing. It has one targeted fix: an old `PARK_ARM` macro using `MOVE_JOINTS J1=0 J2=0` (which is now "fully extended") becomes `MAGE_HAND_PARK`, with a timestamped backup.
5. Restarts Klipper **only if the module changed** since Klipper was last restarted. It tracks this in `~/mage-hand/.loaded-module.sha256`, so a skipped restart is offered again next time.
6. **Before restarting, it parks the arm.** The restart resets the motors to 0, which means "rest pose":
   - If the running module supports the rest pose, it uses `MAGE_HAND_PARK`.
   - With an older module, it uses `MOVE_JOINTS J1=<zero_joint1> J2=±<zero_joint2>`, taking whichever of +180 / −180 is nearer, so link 2 doesn't swing the long way.
   - If Klipper isn't ready and can't park, it asks before restarting.
7. Restarts Klipper **through Moonraker** (no sudo) and waits for `[mage_hand]` to load.

It doesn't need a newer bash (it works with macOS's 3.2) and it passes `shellcheck`.

---

## Configuration reference (`[mage_hand]`)

`klipper/mage_hand.cfg` documents every option inline. A summary:

| Option | Default | Meaning |
|---|---|---|
| `stepper1`, `stepper2` | `arm1`, `arm2` | Names of the `[manual_stepper]` sections (base, elbow) |
| `link1_length`, `link2_length` | 150, 150 | mm: base axis → elbow axis, elbow axis → effector (e.g. the magnet centre) |
| `zero_joint1`, `zero_joint2` | 0, 180 | Joint angles when both motors are at 0 (the rest pose) |
| `board_size` | 400 | mm, the 8 × 8 playing area (square = size / 8) |
| `board_centre_x`, `board_centre_y` | 0, 0 | mm, board centre in the robot frame |
| `board_rotation` | 0 | degrees, about the board centre (decimals allowed) |
| `mode` | `line` | Default move type: `line` (straight tip path) or `joint` (direct joint move) |
| `elbow` | `auto` | `auto`, `positive` or `negative` |
| `tip_speed`, `tip_accel` | 50, 500 | mm/s and mm/s² along straight lines |
| `joint_speed`, `joint_accel` | 90, 180 | °/s and °/s². Speed for joint moves, and a cap on each joint during lines |
| `travel_mode` | `joint` | Piece moves: how the empty arm reaches the pick-up square (`joint` also prevents winding; `line` keeps it straight) |
| `route` | `auto` | Piece moves: `auto` routes along square edges when needed, `direct` always goes straight |
| `auto_unwind` | `True` | Turn a straight line that would over-wind joint 1 into an unwinding joint move instead of an error |
| `start_position` | `empty` | Board position used when there's no saved state: `empty`, `start`, or a FEN placement |
| `state_file` | next to `printer.cfg` | Where the board position, captured pieces and game sync state are saved (`mage_hand_board.json`) |
| `magnet_pin` | empty | Name of the `[output_pin]` for the electromagnet (e.g. `magnet`). Switched on at the pick-up square, off at the drop square |
| `magnet_power` | 1.0 | 0–1. Only used when the output pin has `pwm: True`; lowers holding force and heat |
| `magnet_timeout` | 30 | Seconds before a manual `MAGE_HAND_MAGNET STATE=on` switches itself off. 0 = never |
| `pick_dwell` | 0.5 | Seconds to wait after switching on, before carrying |
| `drop_dwell` | 0.3 | Seconds to wait after switching off, before moving away |
| `pick_gcode`, `drop_gcode` | empty | Run your own G-code/macros instead of the magnet switching (Jinja templates work). If set, they **replace** the `magnet_pin` switching |
| `sensor_select_pins` | none | 4 Pi GPIO (BCM) numbers for S0–S3, shared by every mux. Leave out for no sensors |
| `sensor_signal_pins` | none | 1–4 Pi GPIO numbers: SIG of mux 1 (files a + b), mux 2 (c + d), mux 3 (e + f), mux 4 (g + h) |
| `sensor_layout` | `up` | Channel order within a mux: `up` (C0–C7 = first file 1–8, C8–C15 = second file 1–8) or `snake` (second file 8–1) |
| `sensor_map` | none | Explicit square for every channel: mux 1 C0…C15, then mux 2…; `-` = unused. Overrides `sensor_layout` |
| `sensor_pull` | `up` | Pull resistor on the SIG inputs: `up` (switches to GND, closed = low), `down` (switches to 3.3 V) or `none` |
| `sensor_invert` | False | Swap closed and open |
| `sensor_chip` | `auto` | GPIO chip (`auto` = the SoC's own, `gpiochip0` on a Pi Zero) |
| `sensor_settle_us` | 100 | µs to wait after changing channel before reading |
| `sensor_rate` | 10 | Scans per second while scanning continuously |
| `sensor_scan_timeout` | 300 | Seconds before continuous scanning stops by itself (the page keeps it going). 0 = never |
| `segment_length` | 1 | mm per straight-line segment (about 0.01 mm path error). Raise to 2 if the host struggles |
| `corner_velocity` | 2 | °/s joint speed change allowed between segments. Lower is smoother |
| `joint1_limit` | 270 | Maximum joint 1 winding, in degrees from rest |
| `axis1`, `axis2` | `A`, `B` | G-code letters used for the joints while a move runs |

The example file also defines a **`PARK_ARM`** macro that calls `MAGE_HAND_PARK`.

---

## G-code command reference

**Move commands** accept these overrides:

| Parameter | Values |
|---|---|
| `MODE` | `line` or `joint` |
| `ELBOW` | `auto`, `positive` or `negative` |
| `TIP_SPEED`, `TIP_ACCEL` | mm/s, mm/s² |
| `JOINT_SPEED`, `JOINT_ACCEL` | °/s, °/s² |

| Command | What it does |
|---|---|
| `MOVE_TO_SQUARE SQUARE=e4` | Move the tip to a square centre |
| `MOVE_TO_XY X=.. Y=..` | Move the tip to robot-frame mm |
| `MOVE_JOINTS J1=.. J2=..` | Move to joint angles (`MODE=joint`: exactly those angles; `line`: a straight line to that tip position) |
| `MOVE_PIECE FROM=g1 TO=f3 [ROUTE=auto\|direct]` | Pick up, carry and drop a piece (routed around others). TO must be empty. Updates the board position |
| `CHESS_MOVE MOVE=e7e8q [GAME=<id> PLY=<n>]` | Play a chess move in UCI: captures go to capture slots, castling moves the rook, en passant removes the right pawn, promotion relabels the pawn. With `GAME`/`PLY` it's idempotent: a move already on the board is skipped, and a gap is an error |
| `CHESS_NEW_GAME GAME=<id> [PLY=0] [FEN=..]` | Start following a game. With no FEN the board must be in the start position. `PLY` + `FEN` adopt a game part-way through |
| `MAGE_HAND_PARK` | Joint move to the rest pose (both motors at 0). Also unwinds joint 1 |
| `MAGE_HAND_SET_ZERO` | "The arm is at the rest pose": sets both motors to 0. Doesn't move |
| `SET_BOARD POSITION=start\|empty` / `SET_BOARD FEN=..` | Set the tracked board position. **Also clears the capture slots** |
| `SET_SQUARE SQUARE=e4 [PIECE=N]` | Put a piece on a square, or empty it (`PNBRQK` white, `pnbrqk` black, `?` unknown) |
| `SET_MAGE_HAND [BOARD_SIZE=] [BOARD_CENTRE_X=] [BOARD_CENTRE_Y=] [BOARD_ROTATION=]` | Change the board geometry until Klipper restarts. The page's "Save to mage_hand.cfg" makes it permanent |
| `MAGE_HAND_SENSORS` | Read the reed switches once and print the map and raw channels |
| `MAGE_HAND_SENSORS SCAN=on\|off [RATE=n]` | Scan continuously (for the page). Stops by itself after `sensor_scan_timeout` |
| `MAGE_HAND_MAGNET STATE=on\|off` | Switch the magnet by hand (testing and calibration). `on` switches itself off after `magnet_timeout`. Piece moves leave it off |
| `MAGE_HAND_STATUS` | Print joints, tip, square and board FEN |
| `PARK_ARM` | Macro from `mage_hand.cfg` → `MAGE_HAND_PARK` |

**Status object** (`printer.mage_hand`, as Moonraker reports it):

| Group | Fields |
|---|---|
| Position | `joints`, `tip`, `square` |
| Board and game | `board` (FEN placement), `captured` (`[[x, y, piece], …]` lattice points), `game_id`, `game_ply` |
| Geometry | `link1_length`, `link2_length`, `zero_joint1`, `zero_joint2`, `board_size`, `board_centre`, `board_rotation` |
| Motion settings | `mode`, `elbow`, `tip_speed`, `tip_accel`, `joint_speed`, `joint_accel`, `travel_mode`, `route`, `segment_length`, `joint1_limit`, `auto_unwind` |
| Pieces, magnet and steppers | `magnet_pin`, `magnet` (true while on), `magnet_power`, `magnet_timeout`, `pick_gcode`, `drop_gcode`, `pick_dwell`, `drop_dwell`, `stepper1`, `stepper2` |
| Sensors | `sensors_configured`, `sensors` (64 × `0`/`1`, index rank × 8 + file, so a1 = 0, h1 = 7, a2 = 8; `null` before the first read), `sensor_raw` (per-mux bitmask, bit n = channel Cn closed), `sensor_map` (square name per channel, mux-major), `sensor_pins`, `sensor_scanning`, `sensor_error` |
| Last move | `last_move`, `last_move_how` |

---

## The web page

Open `http://<pi-address>:8090/`.

**Optional URL parameters (for development):**
- `?moonraker=http://<pi>:7125` points the page at a different Moonraker. That Moonraker needs `cors_domains`.
- `?lichess=http://…` points the page at a different Lichess (used for the mock server in testing).

**Board view:**
- the board and the capture-slot ring
- pieces, including captured pieces in their slots
- squares out of reach, tinted red
- the reach circle
- the **grey arm**, which shows the actual position and animates live during moves
- the **coloured arm**, which shows the target
- the **dashed green path**, which shows exactly what the module will do: straight segments, curves for joint moves, and routes along square edges

**Side panel cards:**

- **Arm:** connection state, joint angles and tip position, and a warning when joint 1 is wound past 180°.
  The magnet row shows **Magnet ON** (red dot) / **Magnet off** with a toggle button for testing.
  It reads "No magnet configured" without `magnet_pin`. While the magnet is on, the board view
  draws a red ring at the tip, including during piece moves.
- **Lichess:** token, bot level and colour, start game, move list, sync status and resign. See below.
- **Target:**
  - Modes:
    - **Square:** move the tip to a square.
    - **Piece move:** click FROM, then TO.
    - **Edit:** click squares to place or remove the piece chosen under *Pieces*.
    - **Game:** make your moves in a Lichess game.
    - **Sensors:** test the reed-switch wiring. See the Sensors card below.
  - The elbow choice and the "route around other pieces" checkbox.
- **Sensors** (only in Sensors mode). Entering the mode starts continuous scanning and leaving it stops it.
  - **Board:** squares with a closed switch turn green. Each square shows its mux and channel (`3·C4` = mux 3, channel C4).
    A square that just changed flashes blue.
  - **Compare with the board position:** compares the switches with the tracked pieces. A closed switch
    with no piece shows amber, and a piece over an open switch gets a red dashed outline. The card lists both.
  - **Mux grid:** a cell per channel, lit when closed. Hover for its square and the S3–S0 select pattern.
  - **Square details:** click a square or a cell to see its wiring.
  - **Changes log:** shows every switch that opened or closed, newest first.
  - **Testing tip:** walk a magnet across the board square by square. Each step should light the
    square under it, and nothing else. A square that lights the wrong square, or none, points to a
    swapped channel wire or a wrong `sensor_map`.
- **Pieces:** Start position, Clear board, set a FEN, and the piece to place in Edit mode.
- **Motion:** tip and joint speed and acceleration. These are saved per browser and sent with every command.
- **Board:** size, centre and rotation are applied **live** (`SET_MAGE_HAND`). **Save to mage_hand.cfg** writes those four lines into the config file through Moonraker's file API, keeping the rest of the file.
- **Manual joint angles:** type exact angles. Dragging the blue elbow or orange end on the board does the same.

**Bottom bar:**
- Move type (**Straight line** / **Joint (direct)**)
- Status, and **Send to motors** (Ctrl/⌘+Enter)
- **Park** (turns amber and reads **Unwind** when joint 1 is wound)
- **Set zero**, **Disable** and **E-stop**. After an E-stop, restart the firmware in Fluidd.

The page needs the Klipper module. Without `[mage_hand]` it shows an error and disables moves.

---

## Lichess integration

**Starting a game:**
1. The page checks the tracked board is in the start position with the capture slots empty. If it isn't, it asks you to set it up and runs `SET_BOARD POSITION=start`.
2. It calls `POST /api/challenge/ai` with the chosen level (1–8) and colour, and **no clock**. That makes it a correspondence game, so the robot's moving time doesn't count against you. Correspondence is one of the time controls the Board API allows against the AI.
3. It runs `CHESS_NEW_GAME GAME=<id>`, so Klipper follows that game.
4. It opens `GET /api/board/game/stream/<id>` (NDJSON). The first line is `gameFull`, followed by `gameState` updates carrying the full UCI move list.

**Playing:**
- In **Game** mode, click your piece, then its destination. The page sends
  `POST /api/board/game/<id>/move/<uci>`.
- Lichess checks the move is legal. Rejections are shown in the status line.
- Pawns reaching the last rank use the "Promote to" choice.
- Input is blocked until it's your turn **and** the robot has caught up.

**Sync:**
- Whenever the move list is longer than the number of moves Klipper has played (`game_ply`),
  the page plays the missing moves one at a time with `CHESS_MOVE MOVE=<uci> GAME=<id> PLY=<n>`.
  This covers your moves, the bot's moves, and moves made on lichess.org itself.
- Because `PLY` makes the command idempotent, two open tabs can't play a move twice.
- **The robot only moves while a page is open.** Reopen the page and it re-attaches to the game
  Klipper is following (`game_id`) and catches up.
- If Lichess's position and the physical board ever differ, the card says so and offers
  **Use the game position**. Arrange the pieces to match first, then press it.

**Token:**
- Kept in `localStorage` (`mage_hand_lichess_token`) in that browser only. **Forget token** removes it.
- Scopes needed: `board:play` and `challenge:write`.
- The Board API forbids engine assistance, which isn't an issue here: you're the one playing.

**API endpoints used:**

| Purpose | Endpoint |
|---|---|
| Account | `GET /api/account` |
| Start a game vs the AI | `POST /api/challenge/ai` |
| Game stream | `GET /api/board/game/stream/{id}` |
| Make a move | `POST /api/board/game/{id}/move/{uci}` |
| Resign / abort | `POST /api/board/game/{id}/resign` and `/abort` |

Reference: <https://lichess.org/api>

---

## How the motion works

### Straight lines: kinematics none plus extra G-code axes

1. The line is cut into `segment_length` (1 mm) pieces, and each point is solved with inverse kinematics.
2. Both manual steppers are registered as extra G-code axes for the duration of the move (`MANUAL_STEPPER … GCODE_AXIS=A/B`, with `LIMIT_VELOCITY`, `LIMIT_ACCEL` and `INSTANTANEOUS_CORNER_VELOCITY` set from the joint limits).
3. Each segment is sent as `G1 X.. Y.. A.. B.. F..`.

**Why X and Y are included:**
- With `kinematics: none`, X and Y drive no motors. They carry the **tip position**, so Klipper's look-ahead planner works in tip millimetres. F is the tip speed, and the segments blend without stopping.
- Moves that use *only* extra axes stop dead at every segment, which is why the X/Y trick is needed.
- Wherever a joint would exceed its limits, Klipper slows the tip automatically (near the base, for example).

Afterwards the module **always** unregisters the axes and restores `SET_VELOCITY_LIMIT`, even
after an error.

**Joint moves** are `G1 A.. B.. F..` with no X/Y. Both joints start and finish together.

**Measured accuracy (simulated step output):** the tip stays within about 0.4 mm of the ideal
line (one microstep at 16 microsteps) and about 1 mm when the path passes over the base axis.
The magnet switches within 0.1 mm of square centres.

### Winding, unwinding and crossing the base

- Straight lines keep joint 1 continuous, so repeated moves round the base wind it up, like walking round a pole.
- **Crossing the base axis:** where a line passes over the base, joint 1 can swing either way. The planner tries both directions for every leg of a move and keeps the combination that leaves joint 1 least wound.
- **Joint travel for piece moves:** the empty "travel" leg to the pick-up square is a joint move. It arrives in whichever pose (elbow direction and winding) keeps the straight carry least wound. Over 2,000 random piece moves, joint 1 never went past ±196°.
- **Auto-unwind:** a single-square line that would exceed `joint1_limit` becomes a joint move instead. A joint move goes straight to the target angle, so it unwinds.
- **Park / Unwind** does a joint move to the rest pose.
- **Starting from the rest pose:** the arm is folded, with the tip over the pivot. A straight line from there would begin with a slow swing of joint 1, so single-square moves from the fold use a joint move.

### Routing around pieces

- A moving piece must stay **at least half a square** from every other piece's centre. Travelling along the lines between squares gives exactly that.
- If the straight path breaks that rule, the module runs Dijkstra on the half-square lattice:
  - 8-connected
  - integer costs 100 and 141
  - fixed tie-breaking, so the page's mirror produces identical routes
- The result is then simplified to as few straight runs as possible, and the carry runs as one continuous move (no stops at the corners).
- Captured pieces in the slots count as obstacles too. Joint-mode piece moves are never routed.

### Chess moves (`CHESS_MOVE`)

1. **Capture first.** The taken piece goes to the next free reachable **capture slot**:
   - White's pieces fill the column beside the h-file (rank 1 → 8), then the row below rank 1 (h → a).
   - Black's fill the column beside the a-file (8 → 1), then the row above rank 8 (a → h).
   - En passant takes the pawn beside, not on the TO square.
2. Then the moving piece.
3. **Castling:** if the king moved two files, the rook moves too.
4. **Promotion:** the pawn stays on the board but is relabelled as the new piece.
5. With `GAME`/`PLY`, the move count is updated.

---

## State and persistence

| What | Where | Notes |
|---|---|---|
| Board position, captured pieces, followed game and move count | `mage_hand_board.json` next to `printer.cfg` | Written after every change. Survives restarts. `SET_BOARD` clears the capture slots |
| Board geometry and machine settings | `mage_hand.cfg` | The source of truth. The page can write the four board lines |
| Page preferences (speeds, move type, elbow, routing, bot level and colour) | Moonraker database, namespace `mage_hand`, key `settings` | Shared by every browser |
| Lichess token | Browser `localStorage` | Per browser, never on the Pi |
| Arm position | Klipper's manual stepper positions | **Reset to 0 (= rest pose) on every Klipper restart.** Park before restarting |

---

## Calibration

1. **Repeatability first.** Send the arm to a marked square and back several times.
   - If it lands differently each time, the cause is mechanical: binding rails, loose pulleys, backlash, or missed steps.
   - Try lower speeds. If that fixes it, raise `run_current` or lower the acceleration.
2. **Degrees per step.** From rest, `MOVE_JOINTS J1=180 J2=180 MODE=joint` should point link 1 exactly the opposite way. If it turned 180 + e degrees:
   `new rotation_distance = old × (180 + e) / 180`. Repeat for joint 2.
3. **Zero (rest pose).** Disable the motors. Put link 1 exactly along +X (3 o'clock) and fold link 2 so the end is over the pivot. Press **Set zero**. One degree out on joint 1 moves the tip about 5 mm at the board's edge.
4. **Link lengths.** Measure axis centre to axis centre, and for link 2 measure to the point that should sit over the square (the magnet centre).
5. **Board placement.** `MOVE_TO_XY X=<board_centre_x> Y=<board_centre_y>` should land exactly where d4, e4, d5 and e5 meet. Then a straight a1 → h1 line should follow the rank. Adjust `board_rotation` by `atan(drift / 350 mm)`. Do this live in the page's Board card, then **Save to mage_hand.cfg**.

**Diagnostic table:**

| What you see | Likely cause |
|---|---|
| One square lands in different spots with `ELBOW=positive` vs `ELBOW=negative` | Joint 2 zero, or link lengths |
| A straight a1 → h1 line traces a curve | Joint 2 zero, link lengths, or degrees per step |
| a1 → h1 is straight but drifts across the rank | Board rotation (or joint 1 zero) |
| The same offset on every square | Board centre |
| Errors that grow over many moves | Missed steps |

---

## Troubleshooting

| Symptom | Cause / fix |
|---|---|
| nginx **403** | nginx can't read the files. `chmod 644` the files, `chmod 755` the folders and `chmod o+x ~`. `deploy.sh` does this. Check `/var/log/nginx/error.log` |
| `Section 'mage_hand' is not a valid config section` | Klipper can't find `klippy/extras/mage_hand.py` (for example a broken symlink). `deploy.sh` copies the file in. Check `ls -l ~/klipper/klippy/extras/mage_hand.py` |
| `needs a Klipper with MANUAL_STEPPER GCODE_AXIS support` | Update Klipper to v0.13 or later |
| **MCU shutdown: Stepper too far in past** | Klipper's host fell behind feeding the MCU. Seen in testing on an overloaded machine at 4× speed. On the Zero, set `segment_length: 2` (half the moves per second) and/or lower the tip speed. Restart the firmware afterwards |
| Arm in the wrong place after a restart | It wasn't at the rest pose when Klipper started. Put it there by hand (motors disabled) and press Set zero. Always park before restarting |
| "Straight line would wind joint 1…" | Only with `auto_unwind: False`. Press **Unwind** / run `MAGE_HAND_PARK` |
| "A straight-line move can't flip the elbow" | Forced `ELBOW` disagrees with the current bend. Use a joint move or `ELBOW=auto` |
| Jittery joint 1 | Check whether it also happens in a slow pure joint move (`MOVE_JOINTS … MODE=joint JOINT_SPEED=10`). If so, it's mechanical or the driver: binding (stick-slip), low microstepping, or no `interpolate` / stealthChop on the TMC driver. A belt reduction on joint 1 is the biggest improvement |
| Sensors card: "No sensors configured" | Add `sensor_select_pins` and `sensor_signal_pins` to `[mage_hand]` and restart |
| Sensors: `can't open /dev/gpiochip0: Permission denied` | Klipper's user isn't in the `gpio` group: `sudo usermod -aG gpio $USER`, then reboot |
| Sensors: `can't claim GPIO …: Device or resource busy` | Something else is using a pin (an overlay in `config.txt`, another program). Pick other pins or free them |
| A whole mux reads nothing (or everything) | Its SIG wire, or its VCC/GND/EN. EN must be tied to GND |
| Squares light in the wrong place, in a pattern | Select lines swapped (e.g. S0/S1 swapped mixes up C1/C2): check the order matches `sensor_select_pins`. Reversed files: try `sensor_layout: snake` or set `sensor_map` |
| One square never lights | That switch or its wire. Check the switch with a meter and a magnet |
| Squares flicker | Add 10 kΩ pull-ups to 3.3 V on the SIG lines, or raise `sensor_settle_us` |
| Every switch reads closed with no pieces | The pull is the wrong way round for your wiring: check `sensor_pull`, or set `sensor_invert: True` |
| Magnet button says "No magnet configured" | Add `magnet_pin: magnet` to `[mage_hand]` and the `[output_pin magnet]` section, then restart |
| `magnet_pin: can't find [output_pin …]` | The names don't match. `magnet_pin` takes the part after `output_pin ` |
| `Pin 'gpio17' used multiple times` (or similar) | Another section (usually `[fan]`) uses FAN1. Remove it |
| Magnet button works but piece moves don't use the magnet | `pick_gcode` / `drop_gcode` are set and override it. Remove them |
| Magnet never switches on, or is always on | Check both wires are on the FAN1 header pins. Always on with the header off means − is wired to ground |
| Piece drags or drops early | Raise `pick_dwell` / lower the tip speed. Piece sticks after drop: raise `drop_dwell`, or fit a small steel washer under the felt rather than a magnet in the piece |
| Lichess "token rejected" | The token needs `board:play` and `challenge:write` |
| Lichess card says the board isn't following / differs from the game | Arrange the pieces to match the game, then use the button offered (it runs `CHESS_NEW_GAME` with the game's position) |
| `X is occupied` on MOVE_PIECE | MOVE_PIECE never captures. Use `CHESS_MOVE`, or clear the square with `SET_SQUARE` |

---

## How it was tested

Development testing was done in simulation, as described below. The hardware has run the
earlier stages: manual moves, squares, straight lines, piece moves and the Klipper module. As
of December 2026, the newest features haven't been run on the real arm yet:
- the folded rest pose
- routing around real pieces
- `CHESS_MOVE` with captures
- Lichess games
- the electromagnet
- the reed-switch sensors

Watch the first runs of those closely.

- **Klipper simulation (batch mode).**
  - Built Klipper's Linux MCU target to get `out/klipper.dict`.
  - Ran `klippy.py printer.cfg -i test.gcode -o out.serial -d out/klipper.dict` with the module linked into `klippy/extras/`.
  - Decoded `out.serial` with `klippy/parsedump.py` and rebuilt the actual step timings, so the real tip path, the magnet pin timing and the clearance to other pieces could be measured.
- **Chess logic.** Twelve random python-chess games, 1,911 moves including 14 en passants, 12 castlings and 18 promotions, were played through `CHESS_MOVE`. The tracked board matched python-chess after every move.
- **Full stack.**
  - The Klipper Linux MCU process, with GPIO calls stubbed out (the container had no GPIO).
  - Real Klipper, real Moonraker, nginx with `mage-hand.nginx.conf`, and Playwright driving the page.
  - Covered: moves, routing, live updates, saving the board settings, restarts and the board position surviving them.
- **Planner parity.** 800 random cases were planned by both the Python module and the page's JavaScript. Routes, legs, end angles and unwinding flags matched exactly.
- **Lichess.** A stand-in server built from the published API spec:
  - CORS, bearer tokens, NDJSON streaming
  - python-chess legality checks
  - a scripted bot
  - Covered: sign-in, a full opening with captures and castling, illegal-move errors, catching up after reopening the page, and resigning. **Not yet tried against real lichess.org.**
- **Electromagnet.**
  - Batch simulation: through a game with a capture, every pin switch landed within 0.1 mm of its square or capture slot, with the arm still for the dwell after each switch. A failing `pick_gcode` left the magnet off. A misspelt `magnet_pin` gave a clear config error.
  - Full stack with a 4 s timeout: the page button switched the pin on and off, the timeout switched it off after about 4 s, and the page indicator and the pin were both on during a routed piece move and off afterwards.
- **Reed-switch sensors.**
  - No Pi in the test setup, so an `LD_PRELOAD` library faked `/dev/gpiochip0`: four muxes whose
    SIG output follows the select lines, reading a simulated set of switches (built against the real
    kernel `linux/gpio.h`, so the module's ioctl numbers and struct layout were checked too).
  - 200 random boards read back exactly, as did `snake` layout and an explicit `sensor_map`. Config errors were checked, and so were
    a second claim of the same pins (refused while held) and pins released and re-claimed across `RESTART` / `FIRMWARE_RESTART`.
  - Full stack with Playwright: Sensors mode starts and stops scanning, and the board, summary, mux grid,
    picked-square details and change log were checked. "No sensors configured", a bad pin (Klipper stays ready, error shown) and the scan timeout were also tested.
  - Two `CHESS_MOVE`s while scanning at 20 Hz: no timing errors.
- **`deploy.sh`.** Run against a mock Pi over SSH (a `pi` user plus a stand-in Moonraker) for first install, upgrades, skipped restarts, `--nginx` and bad hosts. Passes `shellcheck`.

The test harnesses lived in the development environment and aren't in this repo. The
recipes above are enough to rebuild them.

---

## Maintenance notes (read before changing code)

- **The planner exists twice.** `klipper/mage_hand.py` runs moves, and `web/index.html` mirrors it for the preview. Mirrored pieces:
  - IK and the joint representation (`canon`)
  - line planning and base-crossing options
  - `planPieceJointTravel`, auto-unwind and the start-from-rest case
  - the router (`route_points` / `findRoute`)
  - capture-slot order
  - the chess move effects (`applyUci` ↔ `cmd_CHESS_MOVE`)

  **Change both, then re-run a parity check.** Plan the same random cases in Python and in the page (with Playwright) and compare.
- **Klipper may run Python 2 on old installs.** The module avoids f-strings and other Python 3-only syntax.
- **The module only uses public G-code to drive motion.** `MANUAL_STEPPER`, `G1`, `G92` and `SET_VELOCITY_LIMIT` go through `run_script_from_command`. Exceptions:
  - It reads the stepper positions through `manual_stepper.get_position()`.
  - It checks `hasattr(stepper, "command_with_gcode_axis")` as a version check.

  Watch these on Klipper upgrades.
- **The sensor GPIO code uses the Linux GPIO "v1" ioctls** (the ones Klipper's own Linux MCU uses), with hand-packed structs (`GpioLines`). The line handles are released on `klippy:disconnect`, because Klipper's restarts reuse the process and would otherwise find the pins busy.
- **Python code changes need a full Klipper service restart.** `RESTART` doesn't reload Python. Use `deploy.sh`, which parks first.
- **`M400` doesn't wait for `MANUAL_STEPPER … SYNC=0` moves.** If you ever go back to manual-stepper moves, add `MANUAL_STEPPER STEPPER=x SYNC=1` before anything that must wait. The module's current G1-based moves don't need it.

---

## Known limitations and ideas

**Known limitations:**
- **No homing.** The position depends on parking before every restart. Endstops (or sensorless homing) plus a homing routine would remove that.
- **No automatic board reset.** A new game needs the start position set up by hand. The capture slots and routing are most of what an automatic reset would need.
- **Promotion** leaves the pawn on the board (relabelled). The robot could swap in a captured queen from the slots if one is there.
- **Capture slot capacity** depends on reach: all 32 fit on a 400 mm board with 150 + 150 mm links. Bigger boards lose the corner slots.
- **Squeezing between pieces:** routing assumes a piece can pass along the line between two occupied squares. With bases wider than half a square, pieces would touch.
- **Lichess sync needs an open page.** A small service on the Pi (or the module talking to Lichess) would let games run with no browser open, at the cost of a token stored on the Pi.
- **UCI move list:** the page shows moves in UCI (e2e4), not standard notation (e4).

- **Sensors aren't used for play yet.** They're only shown in Sensors mode. Next steps could be: check that the board matches before each move, detect the player's move from the sensors (instead of clicking on the page), and spot a dropped or missed piece after the arm moves it.

**Ideas:**
- Calibration mode: visit 8–10 squares, nudge to exact, fit link lengths, zeros and placement, then write the config.
- Animate the carried piece in the page during moves.
- Play against a friend (`/api/challenge/{username}`) or seek games, not just the AI.

---

## Design decisions and history

| When | Decision | Why |
|---|---|---|
| Nov 2026 | Klipper with `[manual_stepper]`s and `kinematics: none` | Klipper has no SCARA kinematics. Manual steppers in degrees keep it simple |
| | Straight lines via `GCODE_AXIS` plus dummy X/Y carrying the tip position | Blended, constant tip speed through Klipper's look-ahead (extra-axis-only moves stop at every segment) |
| | Base under the board centre | The only placement where 150 + 150 mm links reach every square |
| | Desktop PySide6 app, then a static web page on the Pi | Lowest load on the Pi Zero: no new service, nginx already there, and the browser does the heavy work |
| | Logic moved into a Klipper module | One source of truth that any G-code client can drive |
| | Joint-move travel for piece moves, plus base-crossing direction search | Pure straight lines wound joint 1 up over a game (521 of 2,000 random moves hit the limit) |
| | Auto-unwind | Turn the remaining over-winding cases into joint moves instead of errors |
| Dec 2026 | Rest pose (0°, 180°) is the motor zero (`zero_joint1/2`) | Neater rest pose, and Klipper's restart reset to 0 then matches a parked arm |
| | Board position tracking and routing along square edges | Moving pieces round other pieces needs to know where they are |
| | Live board geometry plus "Save to mage_hand.cfg" | Easier calibration without editing files and restarting |
| | `CHESS_MOVE` in the module with idempotent `GAME`/`PLY` | Captures, castling, en passant and promotion in one place. Safe with several tabs |
| | Lichess client in the browser | Lichess allows cross-origin calls, the token stays off the Pi, and no new service is needed |
| | Reed-switch muxes on the Pi's GPIO, read by the module through `/dev/gpiochip0` | Plenty of free 3.3 V pins on the Pi (the SKR has few). Reading from the host is fast (one full scan takes a few ms) and needs no extra service. Shared select lines plus one SIG per mux reads four squares at once with 8 pins |
| | Electromagnet as a Klipper `[output_pin]` switched by the module (`magnet_pin`) | Switching is timed on the motion queue; the module can force it off on failure; `shutdown_value` covers E-stop. A manual-on timeout protects the coil |
