# DDM: direct drive telescope mount

The goal is a telescope mount for visual astronomy and astrophotography with no
gears, belts or worm drives. Each axis, right ascension (RA) and declination
(Dec), is one brushless motor (BLDC) turning the axis directly, with a
high-resolution absolute encoder on the same shaft. The mount is controlled by
[OnStepX](https://github.com/hjd1964/OnStepX), so it works with ordinary
planetarium and imaging software.

Without gears there is no backlash and no periodic error. In exchange, the
motors have to hold position by themselves, all the time, using the encoders.
The sky moves 15 arcseconds per second, and a sharp long exposure needs an
error of about one arcsecond. That makes motor and encoder calibration the
foundation of the project, and it is what this repository covers so far.

## How it fits together

```mermaid
flowchart LR
  PC[Planetarium or imaging software] --> OSX[OnStepX controller<br>ESP32-S3]
  OSX -- "serial: target angles" --> DUO[Dual motor board<br>SimpleFOC firmware]
  DUO -- phase current --> RA[RA motor]
  DUO -- phase current --> DEC[Dec motor]
  RA --- E1[AR49 encoder]
  DEC --- E2[AR49 encoder]
  E1 -- RS-485 --> DUO
  E2 -- RS-485 --> DUO
  CAL[Calibrator<br>MKS ODrive Mini + GUI] -. mount_axes.h .-> DUO
```

- **OnStepX** knows the sky. It works out where each axis should point and sends
  those angles to the motor board.
- **The dual motor board** knows the motors. It reads both encoders and drives
  both motors to the requested angles.
- **The calibrator** is a separate bench tool. It measures each motor and encoder
  pair and exports the numbers the dual board needs.

## Where things stand

| Part | Status |
|---|---|
| Calibrator firmware | Runs on the MKS ODrive Mini. Encoder calibration, alignment and star-speed tracking worked on the first motor, driven from the serial port. |
| Calibrator GUI | Built, and tested against a simulated board. First run on a real motor on 2026-12-21: every step has run on the first motor, but encoder saving and the restart check were skipped. Star tracking with safe gains is not good enough yet. |
| Dual-board firmware | An early sketch exists outside this repository. It must be reworked before driving these motors, see [below](#dual-board-firmware). |
| OnStepX | Configured for two SimpleFOC axes in a local copy. Not yet tried with the new firmware. |
| Second motor, telescope load, star test | Not started |

## Hardware

| Part | Used for |
|---|---|
| Turnigy 9017, 105 KV motor | axis motor; 28 magnets (14 pole pairs), about 0.06 Ω per phase |
| Broadcom AR49-M25S-K12H | absolute encoder, RS-485 at 2.5 Mb/s, used in its 24-bit format: 16,777,216 counts per turn, 0.077″ each |
| MAX485-type transceiver | connects the encoder to the board |
| MKS ODrive Mini | one-motor board, for calibration |
| ODrive v3.6-type dual board ("DUO") | two-motor board, for the mount |
| ESP32-S3 Feather | runs OnStepX |
| 18.5 V DC supply | motor power |

> [!WARNING]
> At about 0.06 Ω per phase, this motor draws tens of amps from a couple of
> volts. Always drive it by measured current, never by a fixed voltage, and
> keep the over-current shutoff working. The motor's listing suggests 20 Ω,
> which is wrong.

## The calibrator

### What it finds out, and why

| Result | Why the mount needs it |
|---|---|
| Encoder self-calibration | The encoder corrects its own errors after being spun at a steady speed. The result is saved inside the encoder. |
| Phase resistance and inductance | Set the current control and show what voltage is safe. |
| Pole pairs | Convert shaft angle to magnetic angle. Checked against the encoder. |
| Sensor direction and zero electrical angle | Tell the controller where the magnets are relative to the encoder. If these are wrong the motor loses torque or runs away. |
| Drive current, friction and magnet pull | Show how much current each axis needs around the turn. |
| Control gains and tracking error | A tested starting point for the mount's own tuning. |

### How it works

**Current control and safety.** The board measures the current in phases B and C
through 0.5 mΩ resistors, 25,000 times a second, and works out phase A. SimpleFOC
regulates that current. If any phase exceeds the limit, an interrupt switches the
motor driver off within about 30 µs. After every power-up the motor will not run
until the current sensors have been zeroed, the shutoff has been triggered on
purpose, and the resistance test has shown sensible currents.

**Encoder calibration.** The motor spins open loop at a steady speed while the
encoder runs its built-in calibration. The firmware first checks that the shaft
really turns at the right speed and in the right direction.

**Alignment.** The firmware sweeps the magnetic field through one full shaft turn
each way, twice, and averages the offset between field and encoder. Magnet pull
averages out over the turn, and friction lag cancels between the two directions.
SimpleFOC's own single-point alignment gave wrong results on this motor because
of that lag.

**Control gains.** The speed and position loops are tried at 1 rpm with stiffer and
stiffer gains until the motor starts to vibrate, then set well below that point.
Tuning at star speed alone is misleading, because friction steadies a shaft that
barely moves: gains chosen that way vibrated heavily in the first full-turn map. In
every closed-loop test the firmware now switches the motor off if it vibrates.

**Closed-loop tests.** The firmware holds the shaft still, tracks at star speed
(15.041″/s) and turns once each way at 1 rpm. The target is computed on the board
in encoder counts, so the test isn't limited by the serial link.

### Using it

1. **Wire it up.** Encoder pin 5 (DATA+) goes to A (pin 6) on the MAX485, encoder
   pin 6 (DATA−) to B (pin 7), and the encoder gets 5 V. Label the motor wires A,
   B and C. The board side is in [Calibrator/README.md](Calibrator/README.md#wiring).
2. **Flash the firmware.** Build the `Calibrator` sketch with
   [these settings](Calibrator/README.md#build-settings). To put the board in boot
   mode, switch DC on, connect USB, hold BOOT, tap RESET, release BOOT.
3. **Clamp the motor**, with nothing on the shaft.
4. **Start the GUI.** It needs Python 3 on Linux and nothing else:

   ```bash
   python3 Calibrator/gui/ddm_calibrator.py
   ```

   Add `--simulate` to look around with a pretend board.
5. **Work through the 13 steps** for one axis, then connect the other motor and
   its encoder and repeat for the other axis:

   | Step | Motor moves |
   |---|---|
   | Motor details | no |
   | Encoder link | no |
   | Hand turn | by hand |
   | Current sensors and shutoff | no |
   | Resistance and inductance | may twitch |
   | Drive current | yes, 90 rpm |
   | Encoder self-calibration | yes, 90 rpm |
   | Save to the encoder (permanent) | no |
   | Restart check | yes, 90 rpm |
   | Motor alignment | yes, slowly |
   | Control gains | yes, 1 rpm; may buzz briefly |
   | Hold and star tracking | barely |
   | Full-turn map | yes, 1 rpm |

   **Stop motor**, or Esc, works at any time.
6. **Export.** This writes `mount_axes.h` (C++ constants), `mount_report.md` and
   `mount_calibration.json` to `Calibrator/gui/results/`.

Run the alignment again whenever a motor or encoder is moved, or motor wires are
swapped. The zero angle and direction only hold for that exact arrangement.

### Results so far

First motor, bare shaft, 2026-12-21:

| Measurement | Result |
|---|---|
| Pole pairs | 13.99 measured, so 14 |
| Phase resistance | 0.051 to 0.055 Ω, including the driver's transistors |
| Alignment | `Direction::CW`, zero angle 0.0422 rad; two runs agreed to 0.013° electrical |
| Current for an open-loop sweep | 6 A (4 A was not enough) |
| Holding still | about 0.15 to 0.4″ rms |
| Star-speed tracking, 10 minutes, unstable gains | 0.77″ rms, within 3″ after the first minute |
| Star-speed tracking, 60 seconds, gains with margin | 14.9″ rms, worst 85″ |
| Speed gain | vibrates at 4 to 6, set to 2 |
| Full-turn map | friction about 2.6 A, magnet pull ±0.8 A, at most 3.7 A |

These compare the shaft with its own encoder. They don't show encoder errors, the
effect of a telescope's weight and balance, or real pointing. The 10 minutes also
covered only 2.5° of the turn. The good tracking figure needs gains that vibrate at
higher speed. With safe gains, friction and magnet pull still throw the shaft off, so
better tracking without vibration is an open problem.
A telescope has far more inertia than a bare shaft, so the mount needs its own tuning.

## Dual-board firmware

This is the next big piece: SimpleFOC firmware that drives both motors with the
values from `mount_axes.h` and takes its targets from OnStepX. The pins for both
motors are listed in the exported header.

The calibrator's current sensing, shutoff and encoder code should be carried over.
The early dual-board sketch must not drive these motors as it is:

- It assumes 20 Ω per phase. Its 2 V alignment could push roughly 25 A.
- Its current-sensor resistance is 10 times too high (5 mΩ instead of 0.5 mΩ), and
  the sensors are assigned to phases A and B instead of B and C.
- Motor 1 is linked to motor 0's encoder and driver.
- It assumes 25-bit positions, but the encoder is set to 24-bit.

## OnStepX link

OnStepX runs on the ESP32-S3 with both axes set to the `SIMPLE_FOC` motor type, a
driver added in a local copy of OnStepX. It talks to the dual board over a serial
line at 115,200 baud, with 46,603.38 steps per degree: one step per encoder count.

Each command starts with the motor's letter: `M` for axis 1 (RA) and `N` for
axis 2 (Dec).

| Command | Meaning |
|---|---|
| `MS<radians>` | go to this shaft angle; sent every 100 ms |
| `ME1` / `ME0` | motor on / off |
| `MG` | reply with the current shaft angle, 8 decimals |

To settle when the dual-board firmware is written:

- **Smoothness.** At star speed, an update every 100 ms moves the target in 1.5″
  steps. The motor board should interpolate between updates or follow a rate.
- **Reading the position back.** OnStepX waits for exactly 12 characters, which only
  fits angles from 0 to 9.99999999. A negative or larger angle times out and is read
  as 0. The reply needs a proper end-of-line check.
- **Loss of contact.** Decide what the motors do if OnStepX stops sending.

## Next steps

1. Run the GUI on the first motor from start to finish.
2. Calibrate the second motor and encoder.
3. Write the dual-board firmware and test both axes with bare shafts.
4. Connect OnStepX and test tracking, slewing and stopping.
5. Mount the telescope, balance it, and retune with the real load.
6. Measure tracking and pointing on real stars, then try guided exposures.

## What's in this folder

| Path | What it is |
|---|---|
| [`Calibrator/`](Calibrator/README.md) | calibrator firmware, with wiring, serial commands and build settings |
| [`Calibrator/gui/`](Calibrator/gui/README.md) | the guided calibration GUI and its tests |
| `OnStepX/` | local copy of OnStepX with the SimpleFOC driver; a separate git repository |
| `archive/` | the first calibration sketch, replaced by `Calibrator` |
| `firmware_backup/` | the MKS ODrive Mini's original firmware |
| `AR49-*.pdf` | Broadcom encoder datasheet (DS101) and programming guide (AN102) |
| `MKS ODRIVE MINI…pdf`, `ODrive_schematic…pdf` | board schematics |

`OnStepX/Config.h` holds Wi-Fi credentials, so don't commit it to a public repository.
