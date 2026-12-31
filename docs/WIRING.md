# Mage Hand - wiring

Everything that gets connected, from the power supply to the 64 reed switches. The software side
(config options, commands, the web page) is in the [README](../README.md).

![Wiring overview](wiring.svg)

**Pin numbers:** SKR Pico pins are RP2040 `gpioN` numbers, as Klipper names them. Pi pins are
**BCM GPIO numbers**, with the **physical header pin** in brackets. For example, GPIO26 (37) is
BCM 26, which is header pin 37.

**Contents**

1. [Power](#1-power)
2. [Pi Zero ↔ SKR Pico (UART and 5 V)](#2-pi-zero--skr-pico-uart-and-5-v)
3. [Stepper motors](#3-stepper-motors)
4. [Electromagnet](#4-electromagnet)
5. [Reed-switch sensors](#5-reed-switch-sensors)
6. [Pin summary](#6-pin-summary)
7. [Mechanical notes](#7-mechanical-notes)
8. [Bring-up checklist](#8-bring-up-checklist)

---

## 1. Power

| From | To | Notes |
|---|---|---|
| 24 V PSU **V+** | SKR Pico **power input +** | Feeds the motors (through the drivers) and the magnet (FAN1 +) |
| 24 V PSU **V−** | SKR Pico **power input −** | |
| SKR Pico **5 V** | Pi **5 V** (pin 2 or 4) | The SKR's on-board regulator powers the Pi, through the same cable as the UART (section 2) |
| Pi **GND** | SKR **GND** | Through the UART cable (section 2). The two boards **must** share ground |

- **One supply runs everything.** The 24 V supply feeds the SKR, and the SKR's 5 V feeds the Pi. So
  switching off the 24 V also kills the Pi. **Shut the Pi down first** (Fluidd → power menu →
  Shutdown), then switch off, or the SD card can get corrupted.
- **Leave the Pi's USB power port empty.** Two 5 V sources would fight each other.
- **The sensors barely load the 5 V.** The muxes run from the Pi's own 3.3 V regulator and draw
  almost nothing.
- Turn the power off before plugging or unplugging motors. Pulling a stepper while the driver is
  powered can kill the driver.
- Use wire rated for the current. For 24 V this is mostly the motors, under 1 A each at the
  current `run_current: 0.65`, plus the magnet.
- **Nothing on the Pi's GPIO may see more than 3.3 V.** Never connect 5 V or 24 V to a GPIO pin.

---

## 2. Pi Zero ↔ SKR Pico (UART and 5 V)

This is already working (`serial: /dev/serial0`, `restart_method: command` in `[mcu]`). The
table is here for completeness.

| Pi Zero | | SKR Pico (Pi UART header) |
|---|---|---|
| GPIO14 TXD (8) | → | RX (gpio1) |
| GPIO15 RXD (10) | ← | TX (gpio0) |
| GND (6) | ↔ | GND |
| 5 V (2 or 4) | ← | 5 V |

- It's one 4-wire cable: 5 V, GND, TX, RX.
- TX goes to RX both ways (the wires cross). 5 V goes only to a 5 V pin (2 or 4), never a GPIO.
- On the Pi, the serial console must be off and the UART on (`enable_uart=1`; on a Zero W,
  `dtoverlay=disable-bt` gives the good UART to GPIO14/15).
- GPIO14/15 are reserved for this link. The module refuses them as sensor pins.

---

## 3. Stepper motors

The SKR Pico has its TMC2209 drivers built in, and their UART (gpio8/gpio9) is on the board, so
only the motors need connecting.

| Motor | SKR Pico socket | Klipper section | Pins (already in printer.cfg) |
|---|---|---|---|
| arm1 (base joint) | **X** | `[manual_stepper arm1]` | step gpio11, dir !gpio10, enable !gpio12; TMC UART address 0 |
| arm2 (elbow joint) | **Y** | `[manual_stepper arm2]` | step gpio6, dir !gpio5, enable !gpio7; TMC UART address 2 |

- **Coil pairs:** a 4-wire stepper has two coils. The socket's 2B 2A 1A 1B (or A+ A− B+ B−)
  pins take one coil on the first two pins and the other coil on the last two. To find a pair,
  check which two wires have low resistance between them (a few ohms), or short them and see if
  the shaft gets harder to turn.
- **Wrong direction:** if a joint turns the wrong way, swap the `!` on its `dir_pin`, or reverse one
  coil's two wires.
- **Free sockets:** Z and E are unused. Leave their endstop and heater connectors alone too.

---

## 4. Electromagnet

| From | To |
|---|---|
| Magnet wire 1 | SKR **FAN1 +** (VIN, 24 V all the time) |
| Magnet wire 2 | SKR **FAN1 −** (switched to ground by gpio17) |
| **Flyback diode** (1N5819 or 1N4007) | Across the magnet: **stripe (cathode) to FAN1 +**, other end to FAN1 − |

Config (already set up): `[output_pin magnet] pin: gpio17`, `shutdown_value: 0`, and
`magnet_pin: magnet` in `[mage_hand]`.

- **The diode** soaks up the coil's voltage spike at switch-off. Backwards, it shorts the port as
  soon as the magnet switches on. Solder it at the magnet end and sleeve it.
- **Current:** at 24 V, the current is 24 ÷ coil resistance. Over about 1 A, drive an external
  MOSFET module from FAN1 instead of the magnet directly.
- **FAN1 − is not ground.** Don't join it to any GND, including the reed switches' GND bus.
- **The cable flexes with the arm.** Use stranded silicone wire, leave a service loop at each joint,
  and strain-relieve it at both ends.
- **Polarity:** the coil itself isn't polarised. It only matters if the pieces carry permanent
  magnets, which they will for the reed switches (section 7). If the electromagnet pushes pieces
  away, swap its two wires and refit the diode the right way round.

---

## 5. Reed-switch sensors

Four **CD74HC4067** 16-channel multiplexers read the 64 reed switches. They're connected to the
**Pi's GPIO header** (not the SKR), and the Klipper module reads them directly.

### Power and control (each mux board)

| Mux pin | Connect to | Notes |
|---|---|---|
| **VCC** | Pi **3.3 V** (1 or 17) | Not 5 V. At 5 V the mux won't reliably see the Pi's 3.3 V select signals, and any pull-ups to its VCC would put 5 V on the Pi |
| **GND** | Pi **GND** (30, 34 or 39) | |
| **EN** (or E, active low) | **GND** | Always enabled |
| **S0** | Pi **GPIO5 (29)** | S0–S3 of all four muxes are joined, a shared bus |
| **S1** | Pi **GPIO6 (31)** | |
| **S2** | Pi **GPIO13 (33)** | |
| **S3** | Pi **GPIO19 (35)** | |
| **SIG** (or Z, COM) | Its own Pi pin, below | |

| Mux | Files | SIG goes to |
|---|---|---|
| Mux 1 | a + b | Pi **GPIO26 (37)** |
| Mux 2 | c + d | Pi **GPIO16 (36)** |
| Mux 3 | e + f | Pi **GPIO20 (38)** |
| Mux 4 | g + h | Pi **GPIO21 (40)** |

- **Decoupling:** a **100 nF** capacitor across VCC and GND, close to each mux.
- **Pull-ups:** the Pi's internal pull-ups (about 50 kΩ) hold each SIG high, and the module turns them on.
  Those are weak, so with long wires add a **10 kΩ resistor from each SIG line to 3.3 V** for steadier
  readings (4 resistors in all).
- **The Pi Zero often comes without its header.** Solder in a 2×20 header, or solder the wires
  straight to the holes.
- **Pin choice:** all eight GPIOs sit at the bottom of the header (pins 29–40), next to the GND
  pins 30, 34 and 39. If you've enabled SPI1, I²C or 1-Wire in `config.txt`, check none of them uses these pins.

### Reed switches

Each switch has **two wires**:
- **One end** goes to its mux channel (C0–C15), per the table below.
- **The other end** goes to a **common GND bus**: one wire run along each file, joined
  together and taken back to a Pi GND pin.

A closed switch connects the channel to GND. The mux passes that to SIG, and the Pi reads **low**
(piece present). Reed switches aren't polarised.

### Channel → square table

This is the default order (`sensor_layout: up`). C0–C7 run up the first file, C8–C15 up the second.
The S3–S0 column is the select code the Pi sets to read that channel, which helps when testing with a meter.

| Channel | S3 S2 S1 S0 | Mux 1 | Mux 2 | Mux 3 | Mux 4 |
|---|---|---|---|---|---|
| C0 | 0 0 0 0 | a1 | c1 | e1 | g1 |
| C1 | 0 0 0 1 | a2 | c2 | e2 | g2 |
| C2 | 0 0 1 0 | a3 | c3 | e3 | g3 |
| C3 | 0 0 1 1 | a4 | c4 | e4 | g4 |
| C4 | 0 1 0 0 | a5 | c5 | e5 | g5 |
| C5 | 0 1 0 1 | a6 | c6 | e6 | g6 |
| C6 | 0 1 1 0 | a7 | c7 | e7 | g7 |
| C7 | 0 1 1 1 | a8 | c8 | e8 | g8 |
| C8 | 1 0 0 0 | b1 | d1 | f1 | h1 |
| C9 | 1 0 0 1 | b2 | d2 | f2 | h2 |
| C10 | 1 0 1 0 | b3 | d3 | f3 | h3 |
| C11 | 1 0 1 1 | b4 | d4 | f4 | h4 |
| C12 | 1 1 0 0 | b5 | d5 | f5 | h5 |
| C13 | 1 1 0 1 | b6 | d6 | f6 | h6 |
| C14 | 1 1 1 0 | b7 | d7 | f7 | h7 |
| C15 | 1 1 1 1 | b8 | d8 | f8 | h8 |

- **Different order:** if you'd rather wire the second file downwards (C8 = b8 … C15 = b1, which
  is shorter if the wire snakes), set `sensor_layout: snake`. For any other order, list it in
  `sensor_map`.
- **Testing:** the page's **Sensors** mode labels every square with its mux and channel (for
  example `3·C4`) while you test.

---

## 6. Pin summary

### Pi Zero header

| Pin | Use | | Pin | Use |
|---|---|---|---|---|
| 1 | 3.3 V → mux VCC | | 2 | 5 V ← SKR 5 V (powers the Pi) |
| 6 | GND → SKR GND | | 4 | 5 V (same as pin 2; spare) |
| 8 | GPIO14 TXD → SKR RX | | 10 | GPIO15 RXD ← SKR TX |
| 17 | 3.3 V (spare 3.3 V pin) | | | |
| 29 | GPIO5 → S0 (all muxes) | | 30 | GND → muxes / switch bus |
| 31 | GPIO6 → S1 (all muxes) | | 34 | GND |
| 33 | GPIO13 → S2 (all muxes) | | 36 | GPIO16 ← SIG mux 2 (c, d) |
| 35 | GPIO19 → S3 (all muxes) | | 38 | GPIO20 ← SIG mux 3 (e, f) |
| 37 | GPIO26 ← SIG mux 1 (a, b) | | 40 | GPIO21 ← SIG mux 4 (g, h) |
| 39 | GND | | | |

### SKR Pico

| Connector | gpio | Use |
|---|---|---|
| Power input | | 24 V from the PSU |
| X motor | step 11, dir 10, enable 12 | arm1 (base) |
| Y motor | step 6, dir 5, enable 7 | arm2 (elbow) |
| TMC UART | 8 / 9 | On board (addresses: X = 0, Y = 2) |
| FAN1 | 17 | Electromagnet (`[output_pin magnet]`) |
| Pi UART header | 0 (TX), 1 (RX), 5 V, GND | Serial link to the Pi, and the Pi's power |
| Unused | Z / E motors, endstops (4, 3, 25, 16), FAN2 (18), FAN3 (20), heaters (21, 23), thermistors (26, 27) | Free for later (for example, endstops for homing) |

---

## 7. Mechanical notes

- **The pieces need permanent magnets.** A reed switch only closes for a magnet, so a steel washer
  won't trigger it. Use a small neodymium disc in each base, and test that it closes the switch
  through the board without closing the neighbouring squares' switches. At 50 mm squares that's rarely
  a problem.
- **Magnets also stick to the electromagnet's iron core when it's off**, which can drag pieces. Test with
  the real board thickness. If it happens, use a smaller piece magnet, a thicker board, or a non-magnetic spacer
  on the magnet face.
- **The electromagnet closes reed switches as it passes underneath** when it's on, and possibly even
  when it's off. Expect switches near the arm to flicker during moves. Only trust sensor readings
  with the arm parked or away from the squares you're checking.
- **Keep the switches clear of the magnet head.** Recess them in the underside of the board (a
  routed groove per file works well, with the GND bus in the same groove), so the magnet head runs
  as close as possible.
- **Reed switches are glass.** Bend the leads with pliers holding the lead next to the glass, never
  at the glass.
- **Mount the mux boards** near the board edge, one per pair of files, so the 16 channel wires are short. Run
  the 8 control wires (S0–S3, 3.3 V, GND, SIG) to the Pi. Ribbon cable is fine for that run.
- **Keep the sensor wiring away from the 24 V magnet and motor cables** where you can, or cross them at
  right angles.

---

## 8. Bring-up checklist

1. **Power off.** Wire one mux and one file's switches first, not all 64.
2. **Meter checks before power:**
   - mux VCC to GND is not a short
   - no GPIO wire touches 5 V or 24 V
   - the magnet diode stripe is on FAN1 +
3. **Power on.** Check that Klipper starts. If the sensor pins can't be read, Klipper still starts and the
   Sensors card shows the error.
4. **First reading:** in Fluidd's console, `MAGE_HAND_SENSORS` prints the map. With no magnets
   nearby, nothing should read closed.
5. **Walk a magnet across the board:** open the page's **Sensors** mode and move a magnet up the wired file. Each square should
   light on its own, with its label matching the table above.
6. **Then:**
   - Add the other muxes one at a time and repeat.
   - Finally, put a full set of pieces in the start position. **Compare with the board position**
     should read "Matches the board position".

If something's off, the README's Troubleshooting section has a table of sensor symptoms (wrong
pattern, whole mux dead, flicker, all closed).
