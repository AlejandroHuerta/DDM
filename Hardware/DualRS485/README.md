# DDM Dual RS-485 Transceiver (v1.0)

Compact standalone 2-layer KiCad 8 PCB (`46 × 36 mm`) providing **two independent
half-duplex RS-485 channels** for both Broadcom **AR49-M25S-K** absolute
encoders on the DDM telescope mount. Works with both the **ODrive v3.6 ("DUO")**
and the **MKS ODrive Mini** (single channel).

## Circuit Architecture & Verified Calculations

| Design Choice | Part / Value | Engineering Rationale |
|---|---|---|
| **3.3 V High-Speed Transceiver** | 2× TI **THVD1450DR** (`SOIC-8`, `C2671361`) | On ODrive v3.6, `PA2`/`PA3` (`GPIO_3`/`GPIO_4`, `USART2`) are `TTa` (**not 5 V tolerant**). Powering from `+3V3` keeps `R` (`RX0`/`RX1`) safely at 3.3 V while remaining fully TIA-485 compatible with the 5 V AR49 (`V_OD ≥ 1.5 V` into 54 Ω; ~2.5 V into AR49's 110 Ω net load). Rated **50 Mb/s** (5× margin over 10 Mb/s max, 20× over 2.5 Mb/s default) with ±15 kV HBM ESD and true failsafe receiver. |
| **Reset-Safe RX Default** | `DE` tied to `/RE` + **680 Ω ±1%** pull-down (`R7`, `R8`) | ODrive v3.6 `J4` encoder pins (`PB4`, `PB5`, `PC9`, `PC15`) have on-board 3.3 kΩ pull-ups to 3.3 V. During STM32 reset (Hi-Z), `3.3 V × 680 / (3300 + 680) = 0.564 V < 0.8 V` (`V_IL(max)`), keeping both RS-485 drivers safely **High-Z (RX)**. Driven HIGH, a standard STM32 GPIO sources ~4.85 mA (`V_OH ≈ 3.12 V > 2.0 V`). |
| **AR49 Termination & Bias** | **220 Ω** (`R1`, `R2`) + **1.2 kΩ** PU to `+3V3` (`R3`, `R5`) & PD to `GND` (`R4`, `R6`) | Matches Broadcom `AR49-M49M-M25S-DS101.pdf` Fig. 9. Verified polarity: **`A` (pin 6) → `DATA+` (AR49 pin 5)**, **`B` (pin 7) → `DATA-` (AR49 pin 6)**. Idle differential voltage: `+277 mV` open, `+348 mV` with AR49 connected (`V_CM = 2.08 V`), zero back-feed into `+3V3`. |
| **ESD / Surge Protection** | 2× **SM712** (`SOT-23`, `C521963`) | Asymmetric −7 V / +12 V RS-485 TVS array placed directly behind `J2`/`J3` (`1=A`, `2=B`, `3=GND`). |
| **Encoder 5 V Protection** | 2× **SMD1206P050TF/15** (`500 mA` hold, `1.0 A` trip, `15 V`, `C106264`) | Each AR49-M25S-K draws 68 mA typ / 100 mA max at 4.5–5.5 V. Low DC resistance keeps drop `< 0.1 V` at 100 mA while isolating faults per channel from ODrive's 1.5 A 5 V buck. Bypassed with `10 µF` + `100 nF` right at each connector. |
| **Shield / Frame Ground** | `TP1`/`TP2` + **0 Ω** `0603` link (`R9`, `R10`) | Ties twisted-pair cable shields to `GND` by default; swap to RC/AC coupling or leave open if breaking a ground loop. |
| **Night-Vision Power LED** | Red `0603` `KT-0603R` (`C2286`) + `1 kΩ` (`R11`) | ~1.4 mA red glow preserves dark adaptation for visual astronomy and astrophotography. |
| **Mounting Holes** | 4× isolated M3 NPTH (`H1`–`H4`, `3.2 mm` drill, `6.0 mm` keepout) | Prevents chassis ground loops on the aluminum telescope mount. |

---

## Host Header Pinout (`J1`, 1×10, 2.54 mm THT — hand-solder)

`1:TX0  2:DIR0  3:RX0  4:GND  5:3V3  6:5V  7:GND  8:TX1  9:DIR1  10:RX1`

### Wiring — ODrive v3.6 ("DUO")

| `J1` Pin | Signal | ODrive v3.6 Header | STM32 Pin | Notes |
|---|---|---|---|---|
| `1` | `TX0` | `J3` pin 12 (`GPIO_3`) | `PA2` (`USART2_TX`) | Direct, no RC filter (`TTa`, **3.3 V only**) |
| `2` | `DIR0` | `J4` pin 9 (`M0_ENC_A`) or `J3` pin 14 (`GPIO_5`) | `PB4` or `PC4` | Full-strength GPIO (680 Ω PD overrides ODrive's 3.3 kΩ PU at reset) |
| `3` | `RX0` | `J3` pin 13 (`GPIO_4`) | `PA3` (`USART2_RX`) | Direct, no RC filter (`TTa`, **3.3 V only**) |
| `4` | `GND` | `J4` pin 6 or `J3` pin 19 | `GND` | Digital ground |
| `5` | `+3V3` | `J4` pin 7 (`VCC`) or `J3` pin 1 | `+3.3 V` | Logic supply for `U1`, `U2`, bias, `LED1` |
| `6` | `+5V` | `J4` pin 2 or `J4` pin 8 (`5V`) | `+5 V` | Encoder supply (200 mA max combined) |
| `7` | `GND` | `J4` pin 12 (`GND`) | `GND` | Encoder return ground |
| `8` | `TX1` | `J4` pin 3 (`M1_ENC_A`) | `PB6` (`USART1_TX`) | Direct (has 3.3 kΩ PU on ODrive) |
| `9` | `DIR1` | `J4` pin 10 (`M0_ENC_B`) or `J3` pin 14 (`GPIO_5`) | `PB5` or `PC4` | Full-strength GPIO — **do NOT use `PC15`** (`M1_ENC_Z`, low-drive 3 mA pin!) |
| `10` | `RX1` | `J4` pin 4 (`M1_ENC_B`) | `PB7` (`USART1_RX`) | Direct (has 3.3 kΩ PU on ODrive) |

> **Warning on `PC15` (`M1_ENC_Z`):** On STM32F405, `PC13`/`PC14`/`PC15` are
> backup-domain pins limited to ~3 mA output current. Do not assign `DIR0` or
> `DIR1` to `PC15` — it cannot cleanly drive the 680 Ω reset-safe pull-down
> (~4.85 mA at 3.3 V). Use `PB4`, `PB5`, `PC4`, or `PC9`.

> **Firmware note (single `DIR` pin):** Because `DE` and `/RE` are tied
> together on this board, update the dual-board firmware's `AR49` driver to
> toggle a single `DIR` pin per channel (`HIGH` = TX, `LOW` = RX) instead of
> separate `rePin`/`dePin` masks.

### Wiring — MKS ODrive Mini (Bench Calibrator, CH0 only)

| `J1` Pin | Signal | MKS ODrive Mini | STM32 Pin | Notes |
|---|---|---|---|---|
| `1` | `TX0` | `GPIO3` | `PA2` (`USART2_TX`) | Same UART as `Calibrator` |
| `2` | `DIR0` | `M0_ENC_A` (or `M0_ENC_B`) | `PB4` (or `PB5`) | Tie `DE`+`/RE` to one pin |
| `3` | `RX0` | `GPIO4` | `PA3` (`USART2_RX`) | Safe 3.3 V output |
| `4` | `GND` | `GND` | `GND` | |
| `5` | `+3V3` | `3.3V` | `+3.3 V` | |
| `6` | `+5V` | `5V` | `+5 V` | |
| `7` | `GND` | `GND` | `GND` | |
| `8–10` | `CH1` | Leave unconnected | — | Pull-down `R8` keeps `U2` parked in RX |

---

## Encoder Connectors (`J2` = CH0/RA, `J3` = CH1/Dec)

Exact 1:1 match to the AR49-M25S-K **JST SH 8-pin** header (`SM08B-SRSS-TB(LF)(SN)`, mating plug `SHR-08V-S`):

| Pin | Net | AR49-M25S-K Function |
|---|---|---|
| `1` | `+5V_ENCx` | `+5 V` supply (fused at 500 mA) |
| `2` | `GND` | `0 V` return |
| `3` | NC | Not connected |
| `4` | NC | Not connected |
| `5` | `RS485_Ax` | `DATA+` (non-inverting `A`) |
| `6` | `RS485_Bx` | `DATA-` (inverting `B`) |
| `7` | NC | Not connected |
| `8` | NC | Not connected |
| `MP` | `GND` | Mechanical hold-down tabs |

---

## JLCPCB SMT Bill of Materials (`production/bom_jlcpcb.csv`)

Only **4 Extended parts** (rest are JLCPCB Basic parts with zero feeder fees):

| Qty | RefDes | Value / MPN | Footprint | LCSC | JLCPCB Type |
|---|---|---|---|---|---|
| 2 | `U1, U2` | `THVD1450DR` | `SOIC-8_3.9x4.9mm_P1.27mm` | `C2671361` | Extended |
| 2 | `D1, D2` | `SM712` | `SOT-23` | `C521963` | Extended |
| 2 | `J2, J3` | `SM08B-SRSS-TB(LF)(SN)` | `JST_SH_SM08B-SRSS-TB_1x08-1MP_P1.00mm_Horizontal` | `C160407` | Extended |
| 2 | `F1, F2` | `SMD1206P050TF/15` (500 mA) | `Fuse_1206_3216Metric` | `C106264` | Extended |
| 2 | `R1, R2` | `220R` (`0603WAF2200T5E`) | `R_0603_1608Metric` | `C22962` | Basic |
| 4 | `R3, R4, R5, R6` | `1.2k` (`0603WAF1201T5E`) | `R_0603_1608Metric` | `C22977` | Basic |
| 2 | `R7, R8` | `680R` (`0603WAF6800T5E`) | `R_0603_1608Metric` | `C23228` | Basic |
| 2 | `R9, R10` | `0R` (`0603WAF0000T5E`) | `R_0603_1608Metric` | `C21189` | Basic |
| 1 | `R11` | `1k` (`0603WAF1001T5E`) | `R_0603_1608Metric` | `C21190` | Basic |
| 4 | `C1, C2, C3, C4` | `100nF` (`CC0603KRX7R9BB104`) | `C_0603_1608Metric` | `C14663` | Basic |
| 3 | `C5, C6, C7` | `10uF` (`CL10A106KP8NNNC`) | `C_0603_1608Metric` | `C19702` | Basic |
| 1 | `LED1` | `RED` (`KT-0603R`) | `LED_0603_1608Metric` | `C2286` | Basic |
| 1 | `J1` | 1×10 2.54 mm pin header | `PinHeader_1x10_P2.54mm_Vertical` | — | Hand-solder (excluded) |
| 2 | `TP1, TP2` | Shield solder pad | `TestPoint_THTPad_D2.2mm_Drill1.2mm` | — | PCB pad (excluded) |
| 4 | `H1–H4` | M3 NPTH mounting hole | `MountingHole_3.2mm_M3` | — | Mechanical (excluded) |

---

## Verification Status & Fab Outputs

### Official KiCad 10.0.9 ERC / DRC (Verified)
- **`kicad-cli sch erc`:** **0 errors** (73 standalone library-table warnings only; no global sym/fp tables configured in headless environment). `PWR_FLAG` symbols cover `GND`, `+3V3`, `+5V`, `+5V_ENC0`, and `+5V_ENC1`.
- **`kicad-cli pcb drc --refill-zones --schematic-parity`:**
  - **0 DRC errors**, **0 unconnected items**, **0 `silk_overlap`**, **0 `silk_over_copper`**
  - Warnings: 51 `text_height` (compact `0.50–0.78 mm` labels vs KiCad's `0.80 mm` default rule; within JLCPCB silkscreen capability), 34 `lib_footprint_issues` (library-table notices)
  - Schematic ↔ PCB parity: **0 real net mismatches** (8 `NC` pad notices on `J2`/`J3` pins 3, 4, 7, 8 left intentionally `<no net>`)
- **Manufacturing Pack (exported after `pcbnew.ZONE_FILLER` filled the `B.Cu` GND zone — `B_Cu` Gerber `41,004` bytes, verified `G36*` polygon fill):**
  - JLCPCB Gerber + Excellon drill ZIP: `production/DualRS485_gerbers.zip` (individual layers in `production/gerbers/`)
  - 3D STEP model: `production/DualRS485.step` (`39,146` bytes, ISO-10303-21)
  - KiCad 10.0.9 raytraced renders: `preview/kicad_pcb_3d_top.png` and `preview/kicad_pcb_3d_bottom.png`

### Local Automated Verification (`verify_board.py`)
Run after any edit to `generate_dual_rs485.py` (note: re-fill the `B.Cu` GND zone via KiCad or `pcbnew.ZONE_FILLER` before re-exporting Gerbers!):

```bash
python3 Hardware/DualRS485/generate_dual_rs485.py
python3 Hardware/DualRS485/verify_board.py
```

Latest verified results:
- **Schematic ↔ PCB parity:** 0 mismatches (34 footprints, 27 SMT BOM/CPL)
- **Connectivity:** 0 unconnected nets (full solid `B.Cu` GND plane)
- **Min copper-to-copper clearance:** `0.250 mm` (limit `≥ 0.150 mm`)
- **Edge / NPTH drill / courtyard clearances:** 0 violations
- **Differential pairs:** `F.Cu`-only, unbroken solid `B.Cu` GND underneath; CH0 & CH1 skew `0.875 mm < 1.000 mm`
- **BOM/CPL parity:** 0 mismatches

> **Note:** `generate_dual_rs485.py` outputs an unfilled `B.Cu` zone polygon. If
> you regenerate the `.kicad_pcb`, always run `pcbnew.ZONE_FILLER` (or press
> `B` in KiCad PCB Editor and save) before running `kicad-cli pcb export gerbers`.

### Pre-Order & Pre-Power-On Checklist
1. **JLCPCB 3D SMT preview:** Confirm Pin-1 / cathode rotation for **`U1`/`U2` (`THVD1450DR`)**, **`D1`/`D2` (`SM712`)**, **`J2`/`J3` (`SM08B-SRSS-TB`)**, and **`LED1` (`KT-0603R`)** in JLCPCB's placement viewer (CPL rotation offsets depend on reel orientation).
2. **Pre-made JST-SH cable check:** Before plugging in an AR49, buzz out the cable with a multimeter to verify **straight 1:1 pinout** (Pin 1 → Pin 1 for `+5 V`, Pin 2 → Pin 2 for `GND`, Pin 5 → Pin 5 for `DATA+`, Pin 6 → Pin 6 for `DATA-`). Many off-the-shelf JST-SH cables are *crossover* (1 → 8)!
3. **First power-on (no encoders attached):** Power `J1` with `+3V3` and `+5V` only; confirm red `LED1` glows, `+5V_ENC0`/`+5V_ENC1` measure ~`5.0 V`, `DIR0`/`DIR1` measure `0 V` (or `< 0.6 V` on ODrive `J4`), and `A - B` idles near `+0.28 V` on both channels.
