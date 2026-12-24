# DDM motor calibrator

Firmware for an **MKS ODrive Mini** (ODrive v3.6 clone, STM32F405RG, DRV8301)
that uses **SimpleFOC** to drive one BLDC and a **Broadcom AR49-M25S** absolute
encoder over **RS-485**.

It does two jobs, in order:

1. **AR49 self-calibration** (`C`). SimpleFOC spins the motor open loop at a
   constant speed while the encoder runs its built-in "ST auto-calibration
   without accuracy correction" (AN102, Figure 12). The encoder is read during
   the spin to prove the rotor really turns at the commanded speed and in the
   right direction before calibration starts.
2. **FOC alignment** (`F`). Sweeps the rotor one full turn forward and back,
   twice (about a minute), and averages the offset over the turn and
   over both directions, so cogging and friction lag cancel. SimpleFOC's own
   single-point alignment was off here because the rotor lags the field. It
   checks the pole-pair count, prints the sensor direction and zero electrical
   angle in a form you can paste into the dual-motor firmware, and leaves the
   motor off. `ME` then enables closed-loop velocity mode.

The easiest way through all of it is the guided GUI in [`gui/`](gui/README.md):

```bash
python3 gui/ddm_calibrator.py
```

## Build settings

| Setting | Value |
|---|---|
| Core | STM32duino **2.x** (built against 2.12.0). 3.x does not build SimpleFOC 2.4.0 yet. |
| Library | Simple FOC **2.4.0** |
| Board | Generic STM32F4 series |
| Board part number | **Generic F405RGTx** |
| U(S)ART support | Enabled (no generic 'Serial') |
| USB support | **CDC (generic 'Serial' supersede U(S)ART)** |
| Upload method | STM32CubeProgrammer (SWD) |

For the VS Code Arduino extension, `.vscode/arduino.json`:

```json
{
    "configuration": "pnum=GENERIC_F405RGTX,upload_method=swdMethod,xserial=none,usb=CDCgen,xusb=FS,opt=osstd,dbg=none,rtlib=nano",
    "board": "STMicroelectronics:stm32:GenF4",
    "sketch": "Calibrator.ino"
}
```

Why not `BLACK_F407VE` like the old sketch: on that variant `Serial` is USART1
on **PA9/PA10**, which are the **M0_BH / M0_CH** gate signals on this board. As
soon as `driver.init()` runs those pins become PWM, so serial output and the
Commander input stop working. This sketch uses the ODrive's USB port instead.
`mks_odrive_mini.cpp` overrides the clock to run from the 8 MHz crystal so USB
gets an accurate 48 MHz.

## Wiring

| Signal | MCU pin | ODrive label | Goes to |
|---|---|---|---|
| RS-485 TX | PA2 | GPIO3 | transceiver DI |
| RS-485 RX | PA3 | GPIO4 | transceiver RO |
| /RE | PB4 | M0 ENC_A | transceiver /RE |
| DE | PB5 | M0 ENC_B | transceiver DE |
| Motor | M0 phases | A/B/C | BLDC |

/RE and DE must stay on the same GPIO port: they are switched together in one
register write so the bus turns around before the AR49 answers (about 3 us).

Full diagram, with power, encoder pins and motor:
[wiring.png](wiring.png) ([editable SVG](wiring.svg)).

![Calibrator wiring diagram](wiring.png)

## Commands (USB serial, 115200, newline)

| Command | What it does |
|---|---|
| `E` / `EP` | read the position once |
| `EW` | toggle a 10 Hz position stream |
| `ES` / `ER` | RS-485 error counters / reset them |
| `EC` | dump AR49 config and status registers (motor stopped) |
| `ED` | RS-485 wiring check: RO level, transceiver loopback, raw replies (motor stopped) |
| `ET` | switch TX, DE and /RE together every 2 s for 24 s, to follow with a multimeter |
| `EF` | pin finder: drive PA3, then PA2, and list the pins that follow (DI and RO unplugged) |
| `EL` | link test: show the request as it appears on the bus and any reply, then try every address at 2.5 and 5 Mb/s (read only) |
| `C` / `CS` | run the AR49 self-calibration |
| `CT` | spin test: prints measured speed and ripple each second, no calibration |
| `CA` | abort calibration or spin test |
| `CR<rpm>` | set calibration speed, e.g. `CR300` |
| `CD` | flip the required encoder count direction |
| `CP` | program AR49 memory (see below) |
| `I` | check the current sensors and the over-current shutoff, without driving the motor |
| `IR` | measure the motor resistance with up to 3 A; needed before `C`, `CT`, `F` and `ME` |
| `IA<amps>` | set the drive current (2 A at power-up, 10 A at most); the shutoff level follows |
| `F` | alignment sweep (about 1 minute, `X` stops it); motor is off afterwards |
| `TH<s>` | hold still for s seconds and measure (needs `F`) |
| `TT<rate>,<s>` | track at rate arcsec/s for s seconds and measure, e.g. `TT15.041,60` |
| `TM` | one turn each way at 1 rpm, current needed in every 5 degree section |
| `SP<n>` / `SV<volts>` | motor pole pairs / supply voltage until the next restart |
| `SG<P>,<I>,<Tf>,<AP>` | speed loop P and I, speed filter (s) and position P, until the next restart |
| `J` / `EJ` | board state / encoder reading as JSON, for the GUI |
| `M...` | standard SimpleFOC motor commands, e.g. `M2` (2 rad/s), `ME`, `MD` |
| `X` | stop everything |
| `H` | help |

## Procedure

After every power-up run `I`, then `IR`. The motor will not drive until both
pass. The motor is far below 0.1 ohm, so it is driven by measured current, and
any phase sample above the shutoff level turns the gates off in the ADC interrupt.

1. Power up, open the USB serial port. The banner prints the AR49 RS-485
   config and one position. If it says the AR49 did not answer, fix that
   first (`ES` shows timeouts vs CRC errors).
2. `CT` and try a few speeds with `CR<rpm>` between 60 and 1000 rpm. Pick the
   one with the lowest ripple; AN102 asks for "the speed with lowest ripple".
   `CA` to stop.
3. `C`. The motor ramps up, the speed and direction are checked, then up to 10
   attempts run. A report with the status registers prints at the end.
4. `F` for the FOC alignment. Write down `sensor_direction` and
   `zero_electric_angle`.

Tuning lives in `config.h`: supply voltage, pole pairs (14), spin current
(2 A), over-current shutoff, calibration speed (120 rpm), settle time, tolerances.

## Fixes compared with the old `AR49_Calibration.ino`

Checked against AN102 Table 2 (page 8):

* **Calibration mode bit.** The old sketch wrote `0x04 = 0x01`, which is
  `AutoCal_Full_En`: the full calibration *with* accuracy correction. AN102
  says only to use that with a servo held to about 1000 rpm +/-0.2% and with
  the ST offset cleared first. An open-loop drive does not meet that. This
  sketch writes `0x04 = 0x02` (`AutoCal_NoAcc_En`), the mode AN102 recommends.
* **Status bits were swapped.** `0x28` bit 0 is `Auto_Cal_Done` and bit 1 is
  `AutoCal_Error`. The old code treated `0x02` as success and `0x01` as
  failure, so a real success was retried and a real error was reported as
  success.
* `ParsePosition()` had `buf[1] & 0x10 > 0`, which C parses as `buf[1] & 1`,
  so the counting-error check looked at the wrong bit.
* When it ran out of attempts, `START_CALIBRATION` set the state to stop but
  still sent another start command in the same pass.

## Open questions

* **Which way is "clockwise".** AN102 wants the calibration spin clockwise.
  The AR49 counts up CCW seen from its PCB side, and the CMA section defines
  CW looking at the shaft end, so the default here is "encoder counts
  increasing". If calibration keeps failing, try `CD` and run `C` again.
* **Does the result need `CP`?** The AN102 flowchart for this mode ends after
  clearing `0x04` and has no memory-program step. `CP` is there in case the
  calibration turns out not to survive a power cycle.

## Measured results

2026-12-21, motor and encoder as mounted and wired that day, 6 A sweep, two runs:

- `motor.sensor_direction = Direction::CW; motor.zero_electric_angle = 0.0422f;`
  (0.042316 and 0.042084)
- pole pairs 13.99 (14), friction lag 35.6 electrical degrees at 6 A
- phase resistance about 0.051 to 0.055 ohm including the FETs (corrected: the
  test ran with the supply set to 20 V, and it is 18.5 V)

Run `F` again if the motor or encoder is moved, or any motor wire is swapped.
