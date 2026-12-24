# DualAxis: both motors on the dual board

First version of the mount's motor firmware for an ODrive v3.6 style board
(STM32F405). It drives two motors with SimpleFOC current control, reads both
AR49 encoders in the background and speaks the serial commands of the OnStepX
SimpleFOC driver.

**It compiles, but none of it has run on the board yet.** Keep the motors
disconnected until the first two checks below pass.

## Wiring

Encoders: one MAX485 each, as in `DualEncoderTest`.

| MAX485 pin | RA module | Dec module |
|---|---|---|
| DI | GPIO3 | M1 A |
| RO | GPIO4 | M1 B |
| RE | M0 A | GPIO5 |
| DE | M0 B | M0 Z |

OnStepX (FeatherS3): GPIO1 (TX) to Feather RX 44, GPIO2 (RX) to Feather TX 43,
and GND to GND. 115,200 baud, no level shifter.

Motors: RA on M0, Dec on M1, each with wires A, B and C on the same letters as
during calibration.

## Build

The Calibrator's [board settings](../Calibrator/README.md#build-settings):
STM32duino 2.12.0, Simple FOC 2.4.0, Generic F405RGTx, USB CDC. Upload over DFU.

## Calibration values

`mount_axes.h` holds them. It currently has RA only, copied by hand from the
calibrator's `ra.json`, with soft default gains. Dec has no entry, so the
firmware never drives it. When the GUI has finished both axes, replace the file
with its export.

## Commands

USB serial and the OnStepX link both take `M...` for RA and `N...` for Dec.

| Command | What it does |
|---|---|
| `MS<radians>` | follow this axis angle |
| `MG` | reply with the angle, 8 decimals |
| `ME0` / `ME1` | axis off / allow it again |
| `I` | USB only: test the shutoff, set up the gate drivers, zero the sensors |
| `S` | USB only: status of both axes and encoder read counts |
| `X` | USB only: everything off |

An axis engages on an `MS` command, and only when the power stage is armed (`I`),
the axis is calibrated, its encoder answers, and the commanded angle is within
2 degrees of where it already is. It then follows at no more than 1 rpm. If
commands stop, it holds the last one.

It switches off, and stays off until `ME1`, if it falls 3 degrees behind,
vibrates, gets a target 5 degrees away from the last one, needs more voltage at standstill than a connected motor would, or
loses its encoder. Any phase current above the limit switches off both gate
drivers from the ADC interrupt.

## First tests, in order

1. **Motors disconnected.** Power up and open USB serial. Both encoders should
   show in the status. Send `I`. Both shutoff self-tests must say PASS.
2. Send `S` twice, a minute apart, and compare the "no reply" and "corrupted"
   counts with "good".
3. **RA motor only, clamped, nothing on the shaft.** Send `I`, then `S`, and
   send `MS` with the angle shown for RA. It should engage and hold still.
4. Add 0.005 to that angle and send it again. The shaft should move 0.3 degrees
   and settle. `X` stops everything.

## OnStepX needs a fix before it is connected

The local `SimpleFoc.cpp` sends `(target / stepsPerMeasure) * TWO_PI`.
`stepsPerMeasure` is steps per radian, so that is 2 pi times the angle, and the
axis would move about 6.3 times too far. This firmware takes plain radians. The
driver needs to:

- send `target / stepsPerMeasure`,
- read the position back as `getPosition() * stepsPerMeasure`,
- read the `MG` reply up to the newline instead of waiting for exactly 12 bytes,
  so negative angles and angles of 10 or more work.

## Not done yet

- Arming is by hand (`I` on USB). It should become automatic once the bench
  tests pass.
- No alignment check on this board. The RA zero angle was measured on the Mini.
- No home offset: the angle is the encoder's own, 0 to 2 pi at power-up.
- Gains are for a bare shaft. The telescope needs its own tuning.
