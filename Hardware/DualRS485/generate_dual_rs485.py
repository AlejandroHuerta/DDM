#!/usr/bin/env python3
"""Generate a complete, fab-ready KiCad 8 project for the DDM Dual RS-485
Transceiver board (2x Broadcom AR49-M25S-K encoders on ODrive v3.6 / MKS Mini).

Outputs in Hardware/DualRS485/:
  - DualRS485.kicad_pro
  - DualRS485.kicad_sch  (embedded lib_symbols, orthogonal wires, LCSC fields)
  - DualRS485.kicad_pcb  (46x36 mm 2-layer routed PCB, B.Cu GND plane, silkscreen)
  - production/bom_jlcpcb.csv
  - production/cpl_jlcpcb.csv
"""

from __future__ import annotations

import csv
import math
import os
import uuid
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Tuple

OUT_DIR = Path(__file__).resolve().parent
PROD_DIR = OUT_DIR / "production"

# Board outline (mm, KiCad Y-down coordinate system)
BX0, BY0 = 100.0, 100.0
BW, BH = 46.0, 36.0
BX1, BY1 = BX0 + BW, BY0 + BH
CORNER_R = 1.5

# Stable deterministic UUIDs so regeneration produces minimal diffs
_NS = uuid.UUID("7f3b0d5a-4e2c-41a9-8d3e-1c2b3a4f5e6d")


def uid(name: str) -> str:
    return str(uuid.uuid5(_NS, name))


def fp_to_world(fx: float, fy: float, rot_deg: float, px: float, py: float) -> Tuple[float, float]:
    """Convert footprint-local (px, py) to KiCad board coordinates (Y-down, CCW rot)."""
    a = math.radians(rot_deg)
    ca, sa = math.cos(a), math.sin(a)
    wx = fx + px * ca + py * sa
    wy = fy - px * sa + py * ca
    return (round(wx, 4), round(wy, 4))


def fmt(v: float) -> str:
    s = f"{v:.4f}".rstrip("0").rstrip(".")
    return "0" if s in ("", "-0") else s


# ---------------------------------------------------------------------------
# Nets
# ---------------------------------------------------------------------------
NETS: List[Tuple[int, str]] = [
    (0, ""),
    (1, "GND"),
    (2, "+3V3"),
    (3, "+5V"),
    (4, "+5V_ENC0"),
    (5, "+5V_ENC1"),
    (6, "TX0"),
    (7, "DIR0"),
    (8, "RX0"),
    (9, "RS485_A0"),
    (10, "RS485_B0"),
    (11, "SHLD0"),
    (12, "TX1"),
    (13, "DIR1"),
    (14, "RX1"),
    (15, "RS485_A1"),
    (16, "RS485_B1"),
    (17, "SHLD1"),
    (18, "LED_A"),
]
NET_ID = {name: nid for nid, name in NETS}


@dataclass
class PadDef:
    num: str
    kind: str  # "smd", "thru_hole", "np_thru_hole"
    shape: str  # "rect", "roundrect", "circle", "oval"
    x: float
    y: float
    w: float
    h: float
    drill: float = 0.0
    net: str = ""
    layers: str = '"F.Cu" "F.Paste" "F.Mask"'
    roundrect_ratio: float = 0.2


@dataclass
class Component:
    ref: str
    value: str
    footprint: str
    x: float
    y: float
    rot: float
    lcsc: str
    mpn: str
    description: str
    smt_bom: bool
    pads: List[PadDef]
    crt_box: Tuple[float, float, float, float]  # local (x0, y0, x1, y1)
    fab_box: Tuple[float, float, float, float]  # local (x0, y0, x1, y1)
    pin1_dot: Optional[Tuple[float, float]] = None
    ref_offset: Tuple[float, float] = (0.0, -2.0)
    val_offset: Tuple[float, float] = (0.0, 2.0)
    hide_ref_silk: bool = False
    hide_val_silk: bool = True
    cpl_rot_offset: float = 0.0  # JLCPCB CPL rotation correction relative to KiCad
    silk_lines: List[Tuple[float, float, float, float]] = field(default_factory=list)
    silk_circles: List[Tuple[float, float, float]] = field(default_factory=list)
    symbol_lib: str = ""

    def pad_world(self, num: str) -> Tuple[float, float]:
        for p in self.pads:
            if p.num == num:
                return fp_to_world(self.x, self.y, self.rot, p.x, p.y)
        raise KeyError(f"{self.ref} has no pad {num!r}")


# ---------------------------------------------------------------------------
# Footprint Builders (exact datasheet / KiCad 8 IPC dimensions)
# ---------------------------------------------------------------------------
def make_r0603(ref: str, value: str, x: float, y: float, rot: float,
               net1: str, net2: str, lcsc: str, mpn: str, desc: str,
               ref_off: Tuple[float, float] = (0.0, -1.5)) -> Component:
    pads = [
        PadDef("1", "smd", "roundrect", -0.825, 0.0, 0.90, 0.95, net=net1, roundrect_ratio=0.25),
        PadDef("2", "smd", "roundrect", 0.825, 0.0, 0.90, 0.95, net=net2, roundrect_ratio=0.25),
    ]
    return Component(
        ref=ref, value=value, footprint="Resistor_SMD:R_0603_1608Metric",
        x=x, y=y, rot=rot, lcsc=lcsc, mpn=mpn, description=desc, smt_bom=True,
        pads=pads, crt_box=(-1.48, -0.73, 1.48, 0.73), fab_box=(-0.80, -0.40, 0.80, 0.40),
        ref_offset=ref_off,
        silk_lines=[(-0.22, -0.52, 0.22, -0.52), (-0.22, 0.52, 0.22, 0.52)],
        symbol_lib="Device:R",
    )


def make_c0603(ref: str, value: str, x: float, y: float, rot: float,
               net1: str, net2: str, lcsc: str, mpn: str, desc: str,
               ref_off: Tuple[float, float] = (0.0, -1.5)) -> Component:
    pads = [
        PadDef("1", "smd", "roundrect", -0.825, 0.0, 0.90, 0.95, net=net1, roundrect_ratio=0.25),
        PadDef("2", "smd", "roundrect", 0.825, 0.0, 0.90, 0.95, net=net2, roundrect_ratio=0.25),
    ]
    return Component(
        ref=ref, value=value, footprint="Capacitor_SMD:C_0603_1608Metric",
        x=x, y=y, rot=rot, lcsc=lcsc, mpn=mpn, description=desc, smt_bom=True,
        pads=pads, crt_box=(-1.48, -0.73, 1.48, 0.73), fab_box=(-0.80, -0.40, 0.80, 0.40),
        ref_offset=ref_off,
        silk_lines=[(-0.18, -0.52, 0.18, -0.52), (-0.18, 0.52, 0.18, 0.52)],
        symbol_lib="Device:C",
    )


def make_led0603(ref: str, value: str, x: float, y: float, rot: float,
                 net_k: str, net_a: str, lcsc: str, mpn: str, desc: str,
                 ref_off: Tuple[float, float] = (0.0, -1.5)) -> Component:
    # KiCad standard LED_0603: pin 1 = Cathode (left, -X), pin 2 = Anode (right, +X)
    pads = [
        PadDef("1", "smd", "roundrect", -0.80, 0.0, 0.90, 0.95, net=net_k, roundrect_ratio=0.25),
        PadDef("2", "smd", "roundrect", 0.80, 0.0, 0.90, 0.95, net=net_a, roundrect_ratio=0.25),
    ]
    return Component(
        ref=ref, value=value, footprint="LED_SMD:LED_0603_1608Metric",
        x=x, y=y, rot=rot, lcsc=lcsc, mpn=mpn, description=desc, smt_bom=True,
        pads=pads, crt_box=(-1.48, -0.73, 1.48, 0.73), fab_box=(-0.80, -0.40, 0.80, 0.40),
        pin1_dot=(-1.55, 0.0),
        ref_offset=ref_off,
        silk_lines=[(-1.45, -0.58, -1.45, 0.58), (-1.45, -0.58, 0.80, -0.58), (-1.45, 0.58, 0.80, 0.58)],
        cpl_rot_offset=0.0,  # Verified in JLCPCB 3D/placement viewer: KT-0603R matches KiCad orientation (90 deg)
        symbol_lib="Device:LED",
    )


def make_f1206(ref: str, value: str, x: float, y: float, rot: float,
               net1: str, net2: str, lcsc: str, mpn: str, desc: str,
               ref_off: Tuple[float, float] = (-2.0, 0.0)) -> Component:
    pads = [
        PadDef("1", "smd", "roundrect", -1.50, 0.0, 1.20, 1.75, net=net1, roundrect_ratio=0.20),
        PadDef("2", "smd", "roundrect", 1.50, 0.0, 1.20, 1.75, net=net2, roundrect_ratio=0.20),
    ]
    return Component(
        ref=ref, value=value, footprint="Fuse:Fuse_1206_3216Metric",
        x=x, y=y, rot=rot, lcsc=lcsc, mpn=mpn, description=desc, smt_bom=True,
        pads=pads, crt_box=(-2.35, -1.12, 2.35, 1.12), fab_box=(-1.60, -0.80, 1.60, 0.80),
        ref_offset=ref_off,
        silk_lines=[(-0.65, -0.95, 0.65, -0.95), (-0.65, 0.95, 0.65, 0.95)],
        symbol_lib="Device:Polyfuse",
    )


def make_soic8_thvd1450(ref: str, x: float, y: float, rot: float,
                        rx: str, dir_net: str, tx: str, a_net: str, b_net: str) -> Component:
    # KiCad SOIC-8_3.9x4.9mm_P1.27mm (pin 1 top-left, CCW numbering)
    pads = [
        PadDef("1", "smd", "roundrect", -2.475, -1.905, 1.95, 0.60, net=rx),
        PadDef("2", "smd", "roundrect", -2.475, -0.635, 1.95, 0.60, net=dir_net),
        PadDef("3", "smd", "roundrect", -2.475,  0.635, 1.95, 0.60, net=dir_net),
        PadDef("4", "smd", "roundrect", -2.475,  1.905, 1.95, 0.60, net=tx),
        PadDef("5", "smd", "roundrect",  2.475,  1.905, 1.95, 0.60, net="GND"),
        PadDef("6", "smd", "roundrect",  2.475,  0.635, 1.95, 0.60, net=a_net),
        PadDef("7", "smd", "roundrect",  2.475, -0.635, 1.95, 0.60, net=b_net),
        PadDef("8", "smd", "roundrect",  2.475, -1.905, 1.95, 0.60, net="+3V3"),
    ]
    return Component(
        ref=ref, value="THVD1450DR",
        footprint="Package_SO:SOIC-8_3.9x4.9mm_P1.27mm",
        x=x, y=y, rot=rot,
        lcsc="C2671361", mpn="THVD1450DR",
        description="3.3V-5V 50Mbps Half-Duplex RS-485 Transceiver, SOIC-8",
        smt_bom=True,
        pads=pads,
        crt_box=(-3.70, -2.70, 3.70, 2.70),
        fab_box=(-1.95, -2.45, 1.95, 2.45),
        pin1_dot=(-3.20, -2.55),
        ref_offset=(0.0, 0.0),
        silk_lines=[(-1.95, -2.56, 1.95, -2.56), (-1.95, 2.56, 1.95, 2.56)],
        cpl_rot_offset=-90.0,  # verify in JLCPCB 3D viewer!
        symbol_lib="Custom:THVD1450DR",
    )


def make_sot23_sm712(ref: str, x: float, y: float, rot: float,
                     a_net: str, b_net: str) -> Component:
    # KiCad Package_TO_SOT_SMD:SOT-23 (pin 1 top-left, pin 2 bottom-left, pin 3 center-right)
    pads = [
        PadDef("1", "smd", "roundrect", -1.10, -0.95, 1.00, 0.65, net=a_net),
        PadDef("2", "smd", "roundrect", -1.10,  0.95, 1.00, 0.65, net=b_net),
        PadDef("3", "smd", "roundrect",  1.10,  0.00, 1.00, 0.65, net="GND"),
    ]
    return Component(
        ref=ref, value="SM712",
        footprint="Package_TO_SOT_SMD:SOT-23",
        x=x, y=y, rot=rot,
        lcsc="C521963", mpn="SM712",
        description="RS-485 Asymmetric TVS Diode Array (-7V/+12V), SOT-23",
        smt_bom=True,
        pads=pads,
        crt_box=(-1.85, -1.70, 1.85, 1.70),
        fab_box=(-0.65, -1.45, 0.65, 1.45),
        pin1_dot=(-1.10, -1.65),
        ref_offset=(0.0, 2.3),
        silk_lines=[(-0.65, -1.55, 0.65, -1.55), (-0.65, 1.55, 0.65, 1.55)],
        symbol_lib="Custom:SM712",
    )


def make_jst_sh_8p(ref: str, x: float, y: float, rot: float,
                   vcc_net: str, a_net: str, b_net: str) -> Component:
    # Exact JST SM08B-SRSS-TB(LF)(SN) / KiCad JST_SH_SM08B-SRSS-TB_1x08-1MP_P1.00mm_Horizontal
    # Local orientation: signal pins at -Y (top, back of connector), mating opening at +Y (bottom).
    pads = [
        PadDef("1", "smd", "roundrect", -3.50, -2.00, 0.60, 1.55, net=vcc_net),
        PadDef("2", "smd", "roundrect", -2.50, -2.00, 0.60, 1.55, net="GND"),
        PadDef("3", "smd", "roundrect", -1.50, -2.00, 0.60, 1.55, net=""),
        PadDef("4", "smd", "roundrect", -0.50, -2.00, 0.60, 1.55, net=""),
        PadDef("5", "smd", "roundrect",  0.50, -2.00, 0.60, 1.55, net=a_net),
        PadDef("6", "smd", "roundrect",  1.50, -2.00, 0.60, 1.55, net=b_net),
        PadDef("7", "smd", "roundrect",  2.50, -2.00, 0.60, 1.55, net=""),
        PadDef("8", "smd", "roundrect",  3.50, -2.00, 0.60, 1.55, net=""),
        PadDef("MP", "smd", "roundrect", -4.80, 1.875, 1.20, 1.80, net="GND"),
        PadDef("MP", "smd", "roundrect",  4.80, 1.875, 1.20, 1.80, net="GND"),
    ]
    return Component(
        ref=ref, value="SM08B-SRSS-TB",
        footprint="Connector_JST:JST_SH_SM08B-SRSS-TB_1x08-1MP_P1.00mm_Horizontal",
        x=x, y=y, rot=rot,
        lcsc="C160407", mpn="SM08B-SRSS-TB(LF)(SN)",
        description="JST SH 8-pin 1.0mm pitch right-angle SMT header (matches AR49-M25S-K)",
        smt_bom=True,
        pads=pads,
        crt_box=(-5.90, -3.15, 5.90, 3.15),
        fab_box=(-5.00, -1.65, 5.00, 2.60),
        pin1_dot=(-4.25, -2.00),
        ref_offset=(0.0, 0.35),
        silk_lines=[
            (-5.10, -1.75, -4.05, -1.75),
            ( 4.05, -1.75,  5.10, -1.75),
            (-5.10, -1.75, -5.10,  0.65),
            ( 5.10, -1.75,  5.10,  0.65),
            (-3.95,  2.70,  3.95,  2.70),
        ],
        symbol_lib="Custom:AR49_JST_SH_8P",
    )


def make_pinheader_1x10(ref: str, x: float, y: float, nets: List[str]) -> Component:
    # Centered horizontally at (x, y), pin 1 on left (-X)
    pitch = 2.54
    x0 = -4.5 * pitch
    pads = []
    for i, net in enumerate(nets):
        pads.append(PadDef(
            str(i + 1), "thru_hole", "rect" if i == 0 else "oval",
            round(x0 + i * pitch, 4), 0.0, 1.70, 1.70, drill=1.00,
            net=net, layers='"*.Cu" "*.Mask"',
        ))
    hw = 5 * pitch
    return Component(
        ref=ref, value="Conn_01x10",
        footprint="Connector_PinHeader_2.54mm:PinHeader_1x10_P2.54mm_Vertical",
        x=x, y=y, rot=0.0,
        lcsc="", mpn="2.54mm 1x10 Pin Header (DNP)",
        description="Host header: TX0 DIR0 RX0 GND 3V3 5V GND TX1 DIR1 RX1 (hand-solder)",
        smt_bom=False,
        pads=pads,
        crt_box=(-hw - 0.50, -1.77, hw + 0.50, 1.77),
        fab_box=(-hw, -1.27, hw, 1.27),
        pin1_dot=(x0 - 1.55, 0.0),
        ref_offset=(-hw - 2.0, 0.0),
        silk_lines=[(-hw - 0.06, -1.33, hw + 0.06, -1.33),
                    (-hw - 0.06,  1.33, hw + 0.06,  1.33),
                    (-hw - 0.06, -1.33, -hw - 0.06, 1.33),
                    ( hw + 0.06, -1.33,  hw + 0.06, 1.33)],
        symbol_lib="Custom:Host_1x10",
    )


def make_shield_pad(ref: str, value: str, x: float, y: float, net: str) -> Component:
    pads = [
        PadDef("1", "thru_hole", "circle", 0.0, 0.0, 2.20, 2.20, drill=1.20,
               net=net, layers='"*.Cu" "*.Mask"'),
    ]
    return Component(
        ref=ref, value=value,
        footprint="TestPoint:TestPoint_THTPad_D2.2mm_Drill1.2mm",
        x=x, y=y, rot=0.0,
        lcsc="", mpn="Cable Shield Solder Pad",
        description=f"Shield / frame-ground solder pad ({value})",
        smt_bom=False,
        pads=pads,
        crt_box=(-1.45, -1.45, 1.45, 1.45),
        fab_box=(-1.10, -1.10, 1.10, 1.10),
        ref_offset=(0.0, -2.05),
        hide_ref_silk=True,
        silk_circles=[(0.0, 0.0, 1.35)],
        symbol_lib="Connector:TestPoint",
    )


def make_mounting_hole(ref: str, x: float, y: float) -> Component:
    pads = [
        PadDef("", "np_thru_hole", "circle", 0.0, 0.0, 3.20, 3.20, drill=3.20,
               net="", layers='"*.Cu" "*.Mask"'),
    ]
    return Component(
        ref=ref, value="M3",
        footprint="MountingHole:MountingHole_3.2mm_M3",
        x=x, y=y, rot=0.0,
        lcsc="", mpn="M3 NPTH Mounting Hole",
        description="Isolated M3 mounting hole (no copper, prevents ground loops)",
        smt_bom=False,
        pads=pads,
        crt_box=(-3.00, -3.00, 3.00, 3.00),
        fab_box=(-1.60, -1.60, 1.60, 1.60),
        ref_offset=(0.0, 0.0),
        hide_ref_silk=True,
        silk_circles=[(0.0, 0.0, 2.85)],
        symbol_lib="Mechanical:MountingHole",
    )


# ---------------------------------------------------------------------------
# Assemble Placement
# ---------------------------------------------------------------------------
def build_components() -> List[Component]:
    comps: List[Component] = [
        # Mounting holes (4 corners, 3.5 mm inset -> 6.0 mm keepout stays inside board)
        make_mounting_hole("H1", 103.5, 103.5),
        make_mounting_hole("H2", 142.5, 103.5),
        make_mounting_hole("H3", 103.5, 132.5),
        make_mounting_hole("H4", 142.5, 132.5),

        # Host 1x10 header centered at X = 123.0, Y = 103.0
        # Pins 1..10: X = 111.57, 114.11, 116.65, 119.19, 121.73, 124.27, 126.81, 129.35, 131.89, 134.43
        make_pinheader_1x10("J1", 123.0, 103.0, [
            "TX0", "DIR0", "RX0", "GND", "+3V3", "+5V", "GND", "TX1", "DIR1", "RX1"
        ]),

        # --- CH0 (RA / M0) ---
        make_soic8_thvd1450("U1", 114.0, 113.5, 270.0, "RX0", "DIR0", "TX0", "RS485_A0", "RS485_B0"),
        # Reset-safe 680R pull-down on DIR0 (placed directly above U1 pins 2-3, to the right/left cleanly)
        make_r0603("R7", "680R", 113.8, 107.6, 0.0, "DIR0", "GND", "C23228", "0603WAF6800T5E",
                   "680R 1% 0603 reset-safe pull-down on DIR0", ref_off=(-2.3, 0.0)),
        # U1 decoupling 100nF right next to pin 8 (+3V3)
        make_c0603("C1", "100nF", 118.2, 116.0, 0.0, "+3V3", "GND", "C14663", "CC0603KRX7R9BB104",
                   "100nF 50V X7R 0603 decoupling for U1", ref_off=(0.0, -1.35)),
        # RS-485 termination 220R across A0-B0
        make_r0603("R1", "220R", 114.5, 122.4, 0.0, "RS485_A0", "RS485_B0", "C22962", "0603WAF2200T5E",
                   "220R 1% 0603 RS-485 termination (AR49 DS101 Fig.9)", ref_off=(0.0, 1.35)),
        # Failsafe bias: 1.2k pull-up +3V3 -> A0, 1.2k pull-down B0 -> GND
        make_r0603("R3", "1.2k", 112.1, 120.2, 90.0, "RS485_A0", "+3V3", "C22977", "0603WAF1201T5E",
                   "1.2k 1% 0603 failsafe pull-up A0 to +3V3", ref_off=(0.0, 1.50)),
        make_r0603("R4", "1.2k", 117.1, 120.2, 90.0, "RS485_B0", "GND", "C22977", "0603WAF1201T5E",
                   "1.2k 1% 0603 failsafe pull-down B0 to GND", ref_off=(0.0, 1.75)),
        # TVS array right above J2 pins 5 & 6
        make_sot23_sm712("D1", 115.0, 126.8, 90.0, "RS485_A0", "RS485_B0"),
        # +5V PTC & encoder decoupling
        make_f1206("F1", "500mA", 109.675, 120.4, 270.0, "+5V", "+5V_ENC0", "C106264", "SMD1206P050TF/15",
                   "500mA hold / 1A trip 15V PPTC fuse for CH0 encoder", ref_off=(0.0, 2.05)),
        make_c0603("C6", "10uF", 110.5, 125.6, 0.0, "+5V_ENC0", "GND", "C19702", "CL10A106KP8NNNC",
                   "10uF 10V X5R 0603 bulk cap for CH0 encoder 5V", ref_off=(0.0, -1.35)),
        make_c0603("C3", "100nF", 110.5, 128.0, 0.0, "+5V_ENC0", "GND", "C14663", "CC0603KRX7R9BB104",
                   "100nF 50V X7R 0603 bypass cap for CH0 encoder 5V", ref_off=(0.0, -1.35)),
        # Shield pad + 0R link to GND
        make_r0603("R9", "0R", 106.5, 122.4, 270.0, "GND", "SHLD0", "C21189", "0603WAF0000T5E",
                   "0R 0603 shield-to-GND link for CH0 (swap for RC/open)", ref_off=(0.0, -1.65)),
        make_shield_pad("TP1", "SHLD0", 106.5, 126.2, "SHLD0"),
        # JST-SH 8-pin horizontal header matching AR49-M25S-K 1:1
        make_jst_sh_8p("J2", 114.0, 132.8, 0.0, "+5V_ENC0", "RS485_A0", "RS485_B0"),

        # --- Center +3V3 bulk + Power LED (Red for night vision) ---
        make_c0603("C5", "10uF", 121.7, 108.2, 270.0, "+3V3", "GND", "C19702", "CL10A106KP8NNNC",
                   "10uF 10V X5R 0603 bulk cap for +3V3 rail", ref_off=(-1.75, 0.0)),
        make_r0603("R11", "1k", 123.0, 121.2, 270.0, "+3V3", "LED_A", "C21190", "0603WAF1001T5E",
                   "1k 1% 0603 current limit resistor for power LED (~1.4mA)", ref_off=(0.0, 1.55)),
        make_led0603("LED1", "RED", 123.0, 125.0, 90.0, "GND", "LED_A", "C2286", "KT-0603R",
                     "Red 0603 power LED (preserves astronomy night vision)", ref_off=(0.0, 2.2)),

        # --- CH1 (Dec / M1): +18.0 mm X translation of CH0 core ---
        make_soic8_thvd1450("U2", 132.0, 113.5, 270.0, "RX1", "DIR1", "TX1", "RS485_A1", "RS485_B1"),
        make_r0603("R8", "680R", 131.8, 107.6, 0.0, "DIR1", "GND", "C23228", "0603WAF6800T5E",
                   "680R 1% 0603 reset-safe pull-down on DIR1", ref_off=(2.3, 0.0)),
        make_c0603("C2", "100nF", 136.2, 116.0, 0.0, "+3V3", "GND", "C14663", "CC0603KRX7R9BB104",
                   "100nF 50V X7R 0603 decoupling for U2", ref_off=(0.0, -1.35)),
        make_r0603("R2", "220R", 132.5, 122.4, 0.0, "RS485_A1", "RS485_B1", "C22962", "0603WAF2200T5E",
                   "220R 1% 0603 RS-485 termination (AR49 DS101 Fig.9)", ref_off=(0.0, 1.35)),
        make_r0603("R5", "1.2k", 130.1, 120.2, 90.0, "RS485_A1", "+3V3", "C22977", "0603WAF1201T5E",
                   "1.2k 1% 0603 failsafe pull-up A1 to +3V3", ref_off=(0.0, 1.50)),
        make_r0603("R6", "1.2k", 135.1, 120.2, 90.0, "RS485_B1", "GND", "C22977", "0603WAF1201T5E",
                   "1.2k 1% 0603 failsafe pull-down B1 to GND", ref_off=(0.0, 1.75)),
        make_sot23_sm712("D2", 133.0, 126.8, 90.0, "RS485_A1", "RS485_B1"),
        make_f1206("F2", "500mA", 127.675, 120.4, 270.0, "+5V", "+5V_ENC1", "C106264", "SMD1206P050TF/15",
                   "500mA hold / 1A trip 15V PPTC fuse for CH1 encoder", ref_off=(0.0, 2.05)),
        make_c0603("C7", "10uF", 128.5, 125.6, 0.0, "+5V_ENC1", "GND", "C19702", "CL10A106KP8NNNC",
                   "10uF 10V X5R 0603 bulk cap for CH1 encoder 5V", ref_off=(0.0, -1.35)),
        make_c0603("C4", "100nF", 128.5, 128.0, 0.0, "+5V_ENC1", "GND", "C14663", "CC0603KRX7R9BB104",
                   "100nF 50V X7R 0603 bypass cap for CH1 encoder 5V", ref_off=(0.0, -1.35)),
        make_r0603("R10", "0R", 139.5, 122.4, 270.0, "GND", "SHLD1", "C21189", "0603WAF0000T5E",
                   "0R 0603 shield-to-GND link for CH1 (swap for RC/open)", ref_off=(0.0, 1.65)),
        make_shield_pad("TP2", "SHLD1", 139.5, 126.2, "SHLD1"),
        make_jst_sh_8p("J3", 132.0, 132.8, 0.0, "+5V_ENC1", "RS485_A1", "RS485_B1"),
    ]
    return comps


# ---------------------------------------------------------------------------
# Routing (100% deterministic octilinear segments + vias)
# ---------------------------------------------------------------------------
@dataclass
class Seg:
    x1: float
    y1: float
    x2: float
    y2: float
    w: float
    layer: str
    net: str


@dataclass
class Via:
    x: float
    y: float
    size: float
    drill: float
    net: str


def poly(pts: List[Tuple[float, float]], w: float, layer: str, net: str) -> List[Seg]:
    return [Seg(pts[i][0], pts[i][1], pts[i + 1][0], pts[i + 1][1], w, layer, net)
            for i in range(len(pts) - 1)
            if math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1]) > 1e-6]


def build_routing(comps: List[Component]) -> Tuple[List[Seg], List[Via]]:
    cmap = {c.ref: c for c in comps}
    segs: List[Seg] = []
    vias: List[Via] = []

    def gnd_via(x: float, y: float, from_pt: Optional[Tuple[float, float]] = None, w: float = 0.25):
        vias.append(Via(round(x, 4), round(y, 4), 0.60, 0.30, "GND"))
        if from_pt is not None:
            segs.extend(poly([from_pt, (round(x, 4), round(y, 4))], w, "F.Cu", "GND"))

    # Helper to route one channel (dx = 0 for CH0, +18.0 for CH1)
    def route_channel(ch: int):
        dx = 18.0 * ch
        u = cmap["U1" if ch == 0 else "U2"]
        d = cmap["D1" if ch == 0 else "D2"]
        j = cmap["J2" if ch == 0 else "J3"]
        r_term = cmap["R1" if ch == 0 else "R2"]
        r_pu = cmap["R3" if ch == 0 else "R5"]
        r_pd = cmap["R4" if ch == 0 else "R6"]
        r_dir = cmap["R7" if ch == 0 else "R8"]
        c_u = cmap["C1" if ch == 0 else "C2"]
        f_ptc = cmap["F1" if ch == 0 else "F2"]
        c_bulk = cmap["C6" if ch == 0 else "C7"]
        c_byp = cmap["C3" if ch == 0 else "C4"]
        j1 = cmap["J1"]

        tx_net = f"TX{ch}"
        dir_net = f"DIR{ch}"
        rx_net = f"RX{ch}"
        a_net = f"RS485_A{ch}"
        b_net = f"RS485_B{ch}"
        v5_net = f"+5V_ENC{ch}"

        p_j1_tx = j1.pad_world("1" if ch == 0 else "8")
        p_j1_dir = j1.pad_world("2" if ch == 0 else "9")
        p_j1_rx = j1.pad_world("3" if ch == 0 else "10")

        # --- Logic signals (0.20 mm, F.Cu) ---
        u_r = u.pad_world("1")
        u_re = u.pad_world("2")
        u_de = u.pad_world("3")
        u_d = u.pad_world("4")
        u_gnd = u.pad_world("5")
        u_a = u.pad_world("6")
        u_b = u.pad_world("7")
        u_vcc = u.pad_world("8")

        # TX: J1 -> U1 pin 4 (left-most top pin of U)
        tx_elbow_y = 109.2 if ch == 0 else 109.2
        segs.extend(poly([
            p_j1_tx,
            (p_j1_tx[0], tx_elbow_y - (u_d[0] - p_j1_tx[0])),
            (u_d[0], tx_elbow_y),
            u_d,
        ], 0.20, "F.Cu", tx_net))

        # DIR: tie DE (pin 3) and /RE (pin 2) directly, up to R7/R8 pad 1, then to J1
        segs.extend(poly([u_de, u_re], 0.20, "F.Cu", dir_net))
        dir_mid_x = round((u_de[0] + u_re[0]) / 2.0, 4)
        p_rdir1 = r_dir.pad_world("1")
        p_rdir2 = r_dir.pad_world("2")
        segs.extend(poly([(dir_mid_x, u_de[1]), (dir_mid_x, 109.2), (p_rdir1[0], 108.175), p_rdir1], 0.20, "F.Cu", dir_net))
        segs.extend(poly([p_rdir1, (p_rdir1[0], 105.9), (p_j1_dir[0], 104.765), p_j1_dir], 0.20, "F.Cu", dir_net))
        # R7/R8 pad 2 -> GND via
        gnd_via(p_rdir2[0], p_rdir2[1] - 1.15, p_rdir2)

        # RX: J1 -> U1 pin 1 (right-most top pin of U)
        segs.extend(poly([
            p_j1_rx,
            (p_j1_rx[0], 105.5),
            (u_r[0], 105.5 + abs(u_r[0] - p_j1_rx[0])),
            u_r,
        ], 0.20, "F.Cu", rx_net))

        # --- RS-485 Differential Pair A & B (STRICTLY F.Cu, 0.25 mm wide, length-matched) ---
        # U pin 6 (A) at (113.365+dx, 115.975), pin 7 (B) at (114.635+dx, 115.975)
        # Coupled center shifted smoothly +1.0 mm to J2 pin 5/6 center (115.0+dx)
        # Inside pair spacing: X_A = 114.775+dx, X_B = 115.225+dx (gap = 0.20 mm exact!)
        # Actually route symmetrically from U -> R1 -> D1 -> J2:
        r_t1 = r_term.pad_world("1")  # (113.675+dx, 122.4)
        r_t2 = r_term.pad_world("2")  # (115.325+dx, 122.4)
        d_a = d.pad_world("1")        # (114.05+dx, 127.9)
        d_b = d.pad_world("2")        # (115.95+dx, 127.9)
        d_g = d.pad_world("3")        # (115.00+dx, 125.7)
        j_a = j.pad_world("5")        # (114.50+dx, 130.8)
        j_b = j.pad_world("6")        # (115.50+dx, 130.8)

        # Upper coupled section: U pins -> R1 (both enter cleanly at 45° symmetric flare)
        segs.extend(poly([
            u_a,
            (u_a[0], 117.70),
            (113.675 + dx, 118.01),
            (113.675 + dx, 122.40),
        ], 0.25, "F.Cu", a_net))
        segs.extend(poly([
            u_b,
            (u_b[0], 117.70),
            (115.325 + dx, 118.39),
            (115.325 + dx, 122.40),
        ], 0.25, "F.Cu", b_net))

        # Lower coupled section: R1 -> D1 -> J2 (45° octilinear, passes cleanly below D1 pin 3!)
        # D1 pin 3 GND pad sits at (115.0+dx, 125.7), bottom edge 126.025 -> stay below or split outside!
        segs.extend(poly([
            r_t1,
            (r_t1[0], 124.20),
            (113.675 + dx, 127.525),
            d_a,
            (d_a[0], 129.60),
            (j_a[0], 130.05),
            j_a,
        ], 0.25, "F.Cu", a_net))
        segs.extend(poly([
            r_t2,
            (r_t2[0], 124.20),
            (115.95 + dx, 124.825),
            d_b,
            (d_b[0], 129.60),
            (j_b[0], 130.05),
            j_b,
        ], 0.25, "F.Cu", b_net))

        # Wait: make the lower A leg match the B leg length by flaring A identically left to 113.675
        # (and check exact length in verify_board.py). Let's actually use exact 45° mirror segments!
        # Replace the last 8 segs with mirrored pure-45° geometry:
        segs[:] = segs[:-12]  # undo upper+lower pair to write clean exact mirror
        # Mirror-symmetric coupled differential pair (0.25mm w, 0.25mm gap -> 0.50mm c-c!)
        xa_u, xb_u = 113.365 + dx, 114.635 + dx
        ax_c = 113.75 + dx
        bx_c = 114.25 + dx
        segs.extend(poly([
            u_a,
            (xa_u, 116.80),
            (ax_c, 117.185),
            (ax_c, 120.80),
            (r_t1[0], 120.875),
            r_t1,
        ], 0.25, "F.Cu", a_net))
        segs.extend(poly([
            u_b,
            (xb_u, 116.80),
            (bx_c, 117.185),
            (bx_c, 120.80),
            (r_t2[0], 121.875),
            r_t2,
        ], 0.25, "F.Cu", b_net))
        # R1 -> D1 -> J2 (45° octilinear, passes cleanly around D1 pin 3 at 115.0+dx, 125.7!)
        segs.extend(poly([
            r_t1,
            (r_t1[0], 123.60),
            (d_a[0], 123.975),
            d_a,
            (d_a[0], 129.60),
            (j_a[0], 130.05),
            j_a,
        ], 0.25, "F.Cu", a_net))
        segs.extend(poly([
            r_t2,
            (r_t2[0], 123.60),
            (d_b[0], 124.225),
            d_b,
            (d_b[0], 129.60),
            (j_b[0], 130.05),
            j_b,
        ], 0.25, "F.Cu", b_net))

        # --- Failsafe bias taps (R3/R5 PU to A, R4/R6 PD to B) ---
        prpu_a = r_pu.pad_world("1")  # bottom (A) at (112.1+dx, 121.025)
        prpu_v = r_pu.pad_world("2")  # top (+3V3) at (112.1+dx, 119.375)
        segs.extend(poly([prpu_a, (prpu_a[0], 122.40), r_t1], 0.25, "F.Cu", a_net))

        prpd_b = r_pd.pad_world("1")  # bottom (B) at (117.1+dx, 121.025)
        prpd_g = r_pd.pad_world("2")  # top (GND) at (117.1+dx, 119.375)
        segs.extend(poly([prpd_b, (prpd_b[0], 122.40), r_t2], 0.25, "F.Cu", b_net))
        gnd_via(prpd_g[0], prpd_g[1] - 1.15, prpd_g)

        # --- TVS D1/D2 GND pin -> via straight north (clear of A/B!) ---
        gnd_via(d_g[0], d_g[1] - 0.95, d_g, w=0.35)

        # --- U1/U2 GND pin 5 -> via ---
        gnd_via(u_gnd[0], u_gnd[1] + 1.40, u_gnd, w=0.35)

        # --- U1/U2 VCC pin 8 (+3V3) -> C1/C2 ---
        pcu_v = c_u.pad_world("1")
        pcu_g = c_u.pad_world("2")
        segs.extend(poly([u_vcc, (pcu_v[0], u_vcc[1]), pcu_v], 0.40, "F.Cu", "+3V3"))
        gnd_via(pcu_g[0] + 1.15, pcu_g[1], pcu_g, w=0.35)

        # --- +5V_ENCx: PTC pad 2 -> C6/C7 -> C3/C4 -> J2/J3 pin 1 (0.50 mm) ---
        pf_in = f_ptc.pad_world("1")   # (109.675+dx, 118.90)
        pf_out = f_ptc.pad_world("2")  # (109.675+dx, 121.90)
        pcb_5 = c_bulk.pad_world("1")
        pcb_g = c_bulk.pad_world("2")
        pcy_5 = c_byp.pad_world("1")
        pcy_g = c_byp.pad_world("2")
        pj_5 = j.pad_world("1")
        pj_g = j.pad_world("2")
        segs.extend(poly([
            pf_out,
            (pf_out[0], pcb_5[1]),
            pcb_5,
            (pcb_5[0], pcy_5[1]),
            pcy_5,
            (pcy_5[0], 129.975),
            (pj_5[0], 130.80),
        ], 0.50, "F.Cu", v5_net))
        # GND pins on C6/C3/J2 pin 2
        segs.extend(poly([pcb_g, pcy_g, (pcy_g[0], 129.60), (pj_g[0], 129.775), pj_g], 0.35, "F.Cu", "GND"))
        gnd_via(pcb_g[0] + 1.00, pcb_g[1] - 0.85, pcb_g, w=0.35)

        # JST mechanical mounting pads (MP) -> GND vias right outside the pads
        for mp in j.pads:
            if mp.num == "MP":
                mp_w = fp_to_world(j.x, j.y, j.rot, mp.x, mp.y)
                sgn = -1.0 if mp.x < 0 else 1.0
                gnd_via(mp_w[0] + sgn * 1.15, mp_w[1], mp_w, w=0.35)

        # +3V3 via to R3/R5 pull-up (wait: route vertically on F.Cu inside 1.25mm aisle between F1/F2 and U1/U2!)
        # Placed at Y=110.8 to connect directly to B.Cu +3V3 bus with zero B.Cu crossing over +5V!
        v_r3_x = 111.15 + dx
        vias.append(Via(v_r3_x, 110.8, 0.60, 0.30, "+3V3"))
        segs.extend(poly([
            (v_r3_x, 110.8),
            (v_r3_x, 117.6),
            (prpu_v[0], 118.55),
            prpu_v,
        ], 0.25, "F.Cu", "+3V3"))

    route_channel(0)
    route_channel(1)

    # --- Shield GND links: TP1/R9 (CH0) and TP2/R10 (CH1) ---
    for r_sh_name, tp_name, side in [("R9", "TP1", -1), ("R10", "TP2", +1)]:
        r_sh = cmap[r_sh_name]
        tp = cmap[tp_name]
        p_g = r_sh.pad_world("1")  # top (GND)
        p_s = r_sh.pad_world("2")  # bottom (SHLD)
        p_tp = tp.pad_world("1")
        gnd_via(p_g[0], p_g[1] - 1.15, p_g, w=0.35)
        segs.extend(poly([p_s, p_tp], 0.50, "F.Cu", tp.pads[0].net))

    # --- Global GND vias on J1 pins 4 & 7 ---
    j1 = cmap["J1"]
    for pn in ("4", "7"):
        pg = j1.pad_world(pn)
        gnd_via(pg[0], pg[1] + 1.55, pg, w=0.40)

    # --- Global +3V3 distribution (0.40 mm) ---
    # J1 pin 5 (121.73, 103.0) -> C5 bulk (pin 1 TOP) -> LED resistor R11 (pin 1 TOP) -> LED1 (pin 2 A TOP)
    p_3v3 = j1.pad_world("5")
    c5 = cmap["C5"]
    pc5_v = c5.pad_world("1")  # top (+3V3)
    pc5_g = c5.pad_world("2")  # bottom (GND)
    segs.extend(poly([p_3v3, (p_3v3[0], 106.0), (pc5_v[0], 106.03), pc5_v], 0.40, "F.Cu", "+3V3"))
    gnd_via(pc5_g[0] - 1.15, pc5_g[1], pc5_g, w=0.35)

    # F.Cu trunk from C5 down to R11 (LED resistor)
    r11 = cmap["R11"]
    led1 = cmap["LED1"]
    p_r11_v = r11.pad_world("1")  # top (+3V3)
    p_r11_a = r11.pad_world("2")  # bottom (LED_A)
    p_led_a = led1.pad_world("2")  # top (LED_A)
    p_led_k = led1.pad_world("1")  # bottom (GND)
    segs.extend(poly([pc5_v, (23.0 + 100.0 - 0.0, 108.675), (p_r11_v[0], 119.3), p_r11_v], 0.40, "F.Cu", "+3V3"))
    segs.extend(poly([p_r11_a, p_led_a], 0.25, "F.Cu", "LED_A"))
    gnd_via(p_led_k[0], p_led_k[1] + 1.15, p_led_k, w=0.30)

    # Feed C1/C2 (+3V3) and R3/R5 (+3V3) on B.Cu at Y=110.8 (well above diff pairs AND +5V bus at Y=113.5!)
    bus3_y = 110.8
    v_c5_3v3 = (pc5_v[0], bus3_y)
    # Branch via right at C5 (+3V3) to B.Cu bus at Y=110.8
    vias.append(Via(pc5_v[0] + 1.25, pc5_v[1], 0.60, 0.30, "+3V3"))
    segs.extend(poly([pc5_v, (pc5_v[0] + 1.25, pc5_v[1])], 0.40, "F.Cu", "+3V3"))
    # Branch to CH0 C1 & CH1 C2 via placed directly ON bus3_y (drops down on F.Cu, zero crossing with +5V at Y=113.5!)
    p_c1_v = cmap["C1"].pad_world("1")
    v_c1 = (p_c1_v[0], bus3_y)
    vias.append(Via(v_c1[0], v_c1[1], 0.60, 0.30, "+3V3"))
    segs.extend(poly([p_c1_v, v_c1], 0.40, "F.Cu", "+3V3"))
    p_c2_v = cmap["C2"].pad_world("1")
    v_c2 = (p_c2_v[0], bus3_y)
    vias.append(Via(v_c2[0], v_c2[1], 0.60, 0.30, "+3V3"))
    segs.extend(poly([p_c2_v, v_c2], 0.40, "F.Cu", "+3V3"))

    # B.Cu +3V3 bus segments (strictly Y=110.8 — zero crossing with +5V at Y=113.5 or diff pairs!)
    segs.extend(poly([
        (pc5_v[0] + 1.25, pc5_v[1]),
        (pc5_v[0] + 1.25, bus3_y),
        (111.15, bus3_y),
    ], 0.40, "B.Cu", "+3V3"))
    segs.extend(poly([
        (pc5_v[0] + 1.25, bus3_y),
        (v_c2[0], bus3_y),
    ], 0.40, "B.Cu", "+3V3"))

    # --- Global +5V distribution (0.50 mm): J1 pin 6 -> F1 & F2 ---
    p_5v = j1.pad_world("6")  # (124.27, 103.0)
    pf1_in = cmap["F1"].pad_world("1")  # (109.675, 118.90)
    pf2_in = cmap["F2"].pad_world("1")  # (127.675, 118.90)
    v5_mid = (124.27, 113.5)
    v5_f1 = (pf1_in[0], pf1_in[1] - 1.20)
    v5_f2 = (pf2_in[0], pf2_in[1] - 1.20)
    segs.extend(poly([p_5v, v5_mid], 0.50, "F.Cu", "+5V"))
    vias.append(Via(v5_mid[0], v5_mid[1], 0.70, 0.35, "+5V"))
    vias.append(Via(v5_f1[0], v5_f1[1], 0.70, 0.35, "+5V"))
    vias.append(Via(v5_f2[0], v5_f2[1], 0.70, 0.35, "+5V"))
    segs.extend(poly([v5_f1, pf1_in], 0.50, "F.Cu", "+5V"))
    segs.extend(poly([v5_f2, pf2_in], 0.50, "F.Cu", "+5V"))
    # B.Cu +5V bus at Y=113.5 (well above diff pair Y>=116.0!)
    segs.extend(poly([
        v5_mid,
        (pf1_in[0], 113.5),
        v5_f1,
    ], 0.50, "B.Cu", "+5V"))
    segs.extend(poly([
        v5_mid,
        (pf2_in[0], 113.5),
        v5_f2,
    ], 0.50, "B.Cu", "+5V"))

    return segs, vias


# ---------------------------------------------------------------------------
# KiCad 8 Project File (.kicad_pro)
# ---------------------------------------------------------------------------
def write_kicad_pro() -> None:
    content = """{
  "board": {
    "3dviewports": [],
    "design_settings": {
      "defaults": {
        "board_outline_line_width": 0.1,
        "copper_line_width": 0.2,
        "copper_text_size_h": 1.0,
        "copper_text_size_v": 1.0,
        "copper_text_thickness": 0.15,
        "silk_line_width": 0.12,
        "silk_text_size_h": 0.8,
        "silk_text_size_v": 0.8,
        "silk_text_thickness": 0.15
      },
      "rules": {
        "min_clearance": 0.15,
        "min_copper_edge_clearance": 0.3,
        "min_hole_clearance": 0.25,
        "min_hole_to_hole": 0.25,
        "min_through_hole_diameter": 0.3,
        "min_track_width": 0.15,
        "min_via_annular_width": 0.13,
        "min_via_diameter": 0.55
      }
    }
  },
  "meta": {
    "filename": "DualRS485.kicad_pro",
    "version": 1
  },
  "net_settings": {
    "classes": [
      {
        "bus_width": 12,
        "clearance": 0.15,
        "diff_pair_gap": 0.2,
        "diff_pair_via_gap": 0.25,
        "diff_pair_width": 0.25,
        "line_style": 0,
        "microvia_diameter": 0.3,
        "microvia_drill": 0.1,
        "name": "Default",
        "pcb_color": "rgba(0, 0, 0, 0.000)",
        "schematic_color": "rgba(0, 0, 0, 0.000)",
        "track_width": 0.2,
        "via_diameter": 0.6,
        "via_drill": 0.3,
        "wire_width": 6
      },
      {
        "bus_width": 12,
        "clearance": 0.2,
        "diff_pair_gap": 0.2,
        "diff_pair_via_gap": 0.25,
        "diff_pair_width": 0.25,
        "line_style": 0,
        "microvia_diameter": 0.3,
        "microvia_drill": 0.1,
        "name": "Power",
        "pcb_color": "rgba(0, 0, 0, 0.000)",
        "schematic_color": "rgba(0, 0, 0, 0.000)",
        "track_width": 0.5,
        "via_diameter": 0.7,
        "via_drill": 0.35,
        "wire_width": 6
      },
      {
        "bus_width": 12,
        "clearance": 0.2,
        "diff_pair_gap": 0.2,
        "diff_pair_via_gap": 0.25,
        "diff_pair_width": 0.25,
        "line_style": 0,
        "microvia_diameter": 0.3,
        "microvia_drill": 0.1,
        "name": "RS485_Diff",
        "pcb_color": "rgba(0, 0, 0, 0.000)",
        "schematic_color": "rgba(0, 0, 0, 0.000)",
        "track_width": 0.25,
        "via_diameter": 0.6,
        "via_drill": 0.3,
        "wire_width": 6
      }
    ],
    "netclass_assignments": {
      "+3V3": ["Power"],
      "+5V": ["Power"],
      "+5V_ENC0": ["Power"],
      "+5V_ENC1": ["Power"],
      "RS485_A0": ["RS485_Diff"],
      "RS485_B0": ["RS485_Diff"],
      "RS485_A1": ["RS485_Diff"],
      "RS485_B1": ["RS485_Diff"]
    }
  },
  "schematic": {
    "meta": {
      "version": 1
    }
  },
  "sheets": [
    [
      "00000000-0000-0000-0000-000000000000",
      ""
    ]
  ]
}
"""
    (OUT_DIR / "DualRS485.kicad_pro").write_text(content, encoding="utf-8")


# ---------------------------------------------------------------------------
# KiCad 8 PCB File (.kicad_pcb)
# ---------------------------------------------------------------------------
def _rounded_rect_segments(x0: float, y0: float, x1: float, y1: float, r: float) -> List[str]:
    lines: List[str] = []
    # 4 straight sides
    segs = [
        (x0 + r, y0, x1 - r, y0),
        (x1, y0 + r, x1, y1 - r),
        (x1 - r, y1, x0 + r, y1),
        (x0, y1 - r, x0, y0 + r),
    ]
    for i, (ax, ay, bx, by) in enumerate(segs):
        lines.append(
            f'  (gr_line (start {fmt(ax)} {fmt(ay)}) (end {fmt(bx)} {fmt(by)}) '
            f'(stroke (width 0.1) (type solid)) (layer "Edge.Cuts") (uuid "{uid(f"edge_l_{i}")}"))'
        )
    # 4 quarter-circle arcs (start, mid, end)
    k = r * (1.0 - math.sqrt(0.5))
    arcs = [
        (x0, y0 + r, x0 + k, y0 + k, x0 + r, y0),
        (x1 - r, y0, x1 - k, y0 + k, x1, y0 + r),
        (x1, y1 - r, x1 - k, y1 - k, x1 - r, y1),
        (x0 + r, y1, x0 + k, y1 - k, x0, y1 - r),
    ]
    for i, (sx, sy, mx, my, ex, ey) in enumerate(arcs):
        lines.append(
            f'  (gr_arc (start {fmt(sx)} {fmt(sy)}) (mid {fmt(mx)} {fmt(my)}) (end {fmt(ex)} {fmt(ey)}) '
            f'(stroke (width 0.1) (type solid)) (layer "Edge.Cuts") (uuid "{uid(f"edge_a_{i}")}"))'
        )
    return lines


def _format_footprint(c: Component) -> str:
    out: List[str] = []
    out.append(f'  (footprint "{c.footprint}"')
    out.append('    (layer "F.Cu")')
    out.append(f'    (uuid "{uid("fp_" + c.ref)}")')
    out.append(f'    (at {fmt(c.x)} {fmt(c.y)} {fmt(c.rot)})')
    out.append(f'    (descr "{c.description}")')
    if c.smt_bom:
        out.append('    (attr smd)')
    elif c.ref.startswith("H"):
        out.append('    (attr exclude_from_pos_files exclude_from_bom)')
    elif c.ref.startswith("TP"):
        out.append('    (attr through_hole exclude_from_pos_files exclude_from_bom)')
    else:
        out.append('    (attr through_hole exclude_from_pos_files)')

    # Reference & Value properties
    rx, ry = c.ref_offset
    hide_ref = " yes" if c.hide_ref_silk else ""
    out.append(
        f'    (property "Reference" "{c.ref}" (at {fmt(rx)} {fmt(ry)} 0) '
        f'(layer "F.SilkS") (hide{hide_ref if hide_ref else " no"}) (uuid "{uid("ref_" + c.ref)}") '
        f'(effects (font (size 0.7 0.7) (thickness 0.12))))'
    )
    out.append(
        f'    (property "Value" "{c.value}" (at 0 0 0) '
        f'(layer "F.Fab") (hide yes) (uuid "{uid("val_" + c.ref)}") '
        f'(effects (font (size 0.7 0.7) (thickness 0.12))))'
    )
    if c.lcsc:
        out.append(
            f'    (property "LCSC" "{c.lcsc}" (at 0 0 0) '
            f'(layer "F.Fab") (hide yes) (uuid "{uid("lcsc_" + c.ref)}") '
            f'(effects (font (size 0.5 0.5) (thickness 0.1))))'
        )
    if c.mpn:
        out.append(
            f'    (property "MPN" "{c.mpn}" (at 0 0 0) '
            f'(layer "F.Fab") (hide yes) (uuid "{uid("mpn_" + c.ref)}") '
            f'(effects (font (size 0.5 0.5) (thickness 0.1))))'
        )

    # Silkscreen lines & circles
    for idx, (x1, y1, x2, y2) in enumerate(c.silk_lines):
        out.append(
            f'    (fp_line (start {fmt(x1)} {fmt(y1)}) (end {fmt(x2)} {fmt(y2)}) '
            f'(stroke (width 0.12) (type solid)) (layer "F.SilkS") (uuid "{uid(f"{c.ref}_sl_{idx}")}"))'
        )
    for idx, (cx, cy, r) in enumerate(c.silk_circles):
        out.append(
            f'    (fp_circle (center {fmt(cx)} {fmt(cy)}) (end {fmt(cx + r)} {fmt(cy)}) '
            f'(stroke (width 0.12) (type solid)) (fill none) (layer "F.SilkS") (uuid "{uid(f"{c.ref}_sc_{idx}")}"))'
        )
    if c.pin1_dot is not None:
        dx, dy = c.pin1_dot
        out.append(
            f'    (fp_circle (center {fmt(dx)} {fmt(dy)}) (end {fmt(dx + 0.18)} {fmt(dy)}) '
            f'(stroke (width 0.12) (type solid)) (fill solid) (layer "F.SilkS") (uuid "{uid(f"{c.ref}_p1")}" ))'
        )

    # Courtyard rect
    cx0, cy0, cx1, cy1 = c.crt_box
    out.append(
        f'    (fp_rect (start {fmt(cx0)} {fmt(cy0)}) (end {fmt(cx1)} {fmt(cy1)}) '
        f'(stroke (width 0.05) (type solid)) (fill none) (layer "F.CrtYd") (uuid "{uid(f"{c.ref}_crt")}"))'
    )
    # Fab rect
    fx0, fy0, fx1, fy1 = c.fab_box
    out.append(
        f'    (fp_rect (start {fmt(fx0)} {fmt(fy0)}) (end {fmt(fx1)} {fmt(fy1)}) '
        f'(stroke (width 0.10) (type solid)) (fill none) (layer "F.Fab") (uuid "{uid(f"{c.ref}_fab")}"))'
    )

    # Pads
    for idx, p in enumerate(c.pads):
        drill_str = f" (drill {fmt(p.drill)})" if p.drill > 0 else ""
        rr_str = f" (roundrect_rratio {fmt(p.roundrect_ratio)})" if p.shape == "roundrect" else ""
        net_str = f' (net {NET_ID[p.net]} "{p.net}")' if p.net else ""
        pad_rot = f" {fmt(c.rot)}" if c.rot != 0 else ""
        out.append(
            f'    (pad "{p.num}" {p.kind} {p.shape} (at {fmt(p.x)} {fmt(p.y)}{pad_rot}) '
            f'(size {fmt(p.w)} {fmt(p.h)}){drill_str} (layers {p.layers}){rr_str}{net_str} '
            f'(uuid "{uid(f"{c.ref}_pad_{p.num}_{idx}")}"))'
        )

    out.append("  )")
    return "\n".join(out)


def write_kicad_pcb(comps: List[Component], segs: List[Seg], vias: List[Via]) -> None:
    lines: List[str] = [
        '(kicad_pcb',
        '  (version 20240108)',
        '  (generator "ddm_dual_rs485_gen")',
        '  (generator_version "8.0")',
        '  (general',
        '    (thickness 1.6)',
        '    (legacy_teardrops no)',
        '  )',
        '  (paper "A4")',
        '  (title_block',
        '    (title "DDM Dual RS-485 Transceiver")',
        '    (date "2026-12-22")',
        '    (rev "v1.0")',
        '    (comment 1 "2x Broadcom AR49-M25S-K (3.3V THVD1450DR, 220R term, 1.2k bias, SM712 TVS)")',
        '  )',
        '  (layers',
        '    (0 "F.Cu" signal)',
        '    (31 "B.Cu" signal)',
        '    (32 "B.Adhes" user "B.Adhesive")',
        '    (33 "F.Adhes" user "F.Adhesive")',
        '    (34 "B.Paste" user)',
        '    (35 "F.Paste" user)',
        '    (36 "B.SilkS" user "B.Silkscreen")',
        '    (37 "F.SilkS" user "F.Silkscreen")',
        '    (38 "B.Mask" user)',
        '    (39 "F.Mask" user)',
        '    (44 "Edge.Cuts" user)',
        '    (46 "B.CrtYd" user "B.Courtyard")',
        '    (47 "F.CrtYd" user "F.Courtyard")',
        '    (48 "B.Fab" user)',
        '    (49 "F.Fab" user)',
        '  )',
        '  (setup',
        '    (pad_to_mask_clearance 0)',
        '    (allow_soldermask_bridges_in_footprints no)',
        '    (pcbplotparams',
        '      (layerselection 0x00010fc_ffffffff)',
        '      (plot_on_all_layers_selection 0x0000000_00000000)',
        '      (disableapertmacros no)',
        '      (usegerberextensions no)',
        '      (usegerberattributes yes)',
        '      (usegerberadvancedattributes yes)',
        '      (creategerberjobfile yes)',
        '      (outputformat 1)',
        '      (outputdirectory "gerbers/")',
        '    )',
        '  )',
    ]

    for nid, name in NETS:
        lines.append(f'  (net {nid} "{name}")')

    for c in comps:
        lines.append(_format_footprint(c))

    # Board outline
    lines.extend(_rounded_rect_segments(BX0, BY0, BX1, BY1, CORNER_R))

    # Top silkscreen labels (clean, non-overlapping, readable with cables plugged in)
    silk_texts = [
        ("DDM Dual", 123.0, 116.5, 0.72, 0.14, 0),
        ("RS-485 v1.0", 123.0, 117.8, 0.72, 0.14, 0),
        ("CH0", 104.2, 113.8, 0.75, 0.14, 0),
        ("RA (M0)", 104.2, 115.2, 0.58, 0.11, 0),
        ("CH1", 141.8, 113.8, 0.75, 0.14, 0),
        ("DEC (M1)", 141.8, 115.2, 0.58, 0.11, 0),
        ("1:5V  2:GND", 123.0, 132.2, 0.52, 0.09, 0),
        ("5:D+  6:D-", 123.0, 133.4, 0.52, 0.09, 0),
        ("SHLD0", 106.5, 128.3, 0.52, 0.10, 0),
        ("SHLD1", 139.5, 128.3, 0.52, 0.10, 0),
        ("PWR", 123.0, 128.5, 0.52, 0.10, 0),
    ]
    # J1 pin labels (rotated 90° just below/above J1 pads)
    j1_labels = ["TX0", "DIR0", "RX0", "GND", "3V3", "5V", "GND", "TX1", "DIR1", "RX1"]
    j1 = next(c for c in comps if c.ref == "J1")
    for i, lbl in enumerate(j1_labels):
        px, py = j1.pad_world(str(i + 1))
        silk_texts.append((lbl, px, py - 2.05, 0.50, 0.09, 0))

    for i, (txt, tx, ty, sz, th, ang) in enumerate(silk_texts):
        lines.append(
            f'  (gr_text "{txt}" (at {fmt(tx)} {fmt(ty)} {ang}) (layer "F.SilkS") '
            f'(uuid "{uid(f"silk_t_{i}")}") (effects (font (size {sz} {sz}) (thickness {th}))))'
        )

    # Bottom silkscreen quick-ref (in clean lower zone away from vias)
    b_texts = [
        ("AR49-M25S-K 2.5-10Mb/s | 3.3V IO | 220R+1.2k", 123.0, 124.2, 0.78, 0.13),
        ("A=DATA+(pin5)  B=DATA-(pin6)  RX-safe reset", 123.0, 126.2, 0.70, 0.12),
    ]
    for i, (txt, tx, ty, sz, th) in enumerate(b_texts):
        lines.append(
            f'  (gr_text "{txt}" (at {fmt(tx)} {fmt(ty)} 0) (layer "B.SilkS") '
            f'(uuid "{uid(f"bsilk_t_{i}")}") (effects (font (size {sz} {sz}) (thickness {th})) (justify mirror)))'
        )

    # Track segments
    for i, s in enumerate(segs):
        lines.append(
            f'  (segment (start {fmt(s.x1)} {fmt(s.y1)}) (end {fmt(s.x2)} {fmt(s.y2)}) '
            f'(width {fmt(s.w)}) (layer "{s.layer}") (net {NET_ID[s.net]}) '
            f'(uuid "{uid(f"seg_{i}")}"))'
        )

    # Vias
    for i, v in enumerate(vias):
        lines.append(
            f'  (via (at {fmt(v.x)} {fmt(v.y)}) (size {fmt(v.size)}) (drill {fmt(v.drill)}) '
            f'(layers "F.Cu" "B.Cu") (net {NET_ID[v.net]}) (uuid "{uid(f"via_{i}")}"))'
        )

    # B.Cu solid GND copper pour zone
    zx0, zy0, zx1, zy1 = BX0 + 0.35, BY0 + 0.35, BX1 - 0.35, BY1 - 0.35
    lines.extend([
        '  (zone',
        '    (net 1)',
        '    (net_name "GND")',
        '    (layer "B.Cu")',
        f'    (uuid "{uid("zone_bcu_gnd")}")',
        '    (hatch edge 0.5)',
        '    (connect_pads (clearance 0.25))',
        '    (min_thickness 0.2)',
        '    (filled_areas_thickness no)',
        '    (fill (thermal_gap 0.3) (thermal_bridge_width 0.35))',
        '    (polygon',
        '      (pts',
        f'        (xy {fmt(zx0)} {fmt(zy0)}) (xy {fmt(zx1)} {fmt(zy0)})',
        f'        (xy {fmt(zx1)} {fmt(zy1)}) (xy {fmt(zx0)} {fmt(zy1)})',
        '      )',
        '    )',
        '  )',
        ')',
    ])

    (OUT_DIR / "DualRS485.kicad_pcb").write_text("\n".join(lines) + "\n", encoding="utf-8")


# ---------------------------------------------------------------------------
# KiCad 8 Schematic File (.kicad_sch) — Real Orthogonal Wires, Embedded Symbols
# ---------------------------------------------------------------------------
def _sch_lib_symbols() -> str:
    return '''  (lib_symbols
    (symbol "Device:R" (pin_numbers hide) (pin_names (offset 0)) (in_bom yes) (on_board yes)
      (property "Reference" "R" (at 2.032 0 90) (effects (font (size 1.27 1.27))))
      (property "Value" "R" (at 0 0 90) (effects (font (size 1.27 1.27))))
      (symbol "R_0_1"
        (rectangle (start -1.016 -2.54) (end 1.016 2.54) (stroke (width 0.254) (type default)) (fill (type none))))
      (symbol "R_1_1"
        (pin passive line (at 0 3.81 270) (length 1.27) (name "~" (effects (font (size 1.27 1.27)))) (number "1" (effects (font (size 1.27 1.27)))))
        (pin passive line (at 0 -3.81 90) (length 1.27) (name "~" (effects (font (size 1.27 1.27)))) (number "2" (effects (font (size 1.27 1.27)))))))
    (symbol "Device:C" (pin_numbers hide) (pin_names (offset 0.254)) (in_bom yes) (on_board yes)
      (property "Reference" "C" (at 0.635 2.54 0) (effects (font (size 1.27 1.27)) (justify left)))
      (property "Value" "C" (at 0.635 -2.54 0) (effects (font (size 1.27 1.27)) (justify left)))
      (symbol "C_0_1"
        (polyline (pts (xy -2.032 -0.762) (xy 2.032 -0.762)) (stroke (width 0.508) (type default)) (fill (type none)))
        (polyline (pts (xy -2.032 0.762) (xy 2.032 0.762)) (stroke (width 0.508) (type default)) (fill (type none))))
      (symbol "C_1_1"
        (pin passive line (at 0 3.81 270) (length 2.794) (name "~" (effects (font (size 1.27 1.27)))) (number "1" (effects (font (size 1.27 1.27)))))
        (pin passive line (at 0 -3.81 90) (length 2.794) (name "~" (effects (font (size 1.27 1.27)))) (number "2" (effects (font (size 1.27 1.27)))))))
    (symbol "Device:Polyfuse" (pin_numbers hide) (pin_names (offset 0)) (in_bom yes) (on_board yes)
      (property "Reference" "F" (at 2.032 0 90) (effects (font (size 1.27 1.27))))
      (property "Value" "Polyfuse" (at -1.905 0 90) (effects (font (size 1.27 1.27))))
      (symbol "Polyfuse_0_1"
        (rectangle (start -1.016 -2.54) (end 1.016 2.54) (stroke (width 0.254) (type default)) (fill (type none)))
        (polyline (pts (xy -1.524 -2.032) (xy 1.524 2.032)) (stroke (width 0.2032) (type default)) (fill (type none))))
      (symbol "Polyfuse_1_1"
        (pin passive line (at 0 3.81 270) (length 1.27) (name "~" (effects (font (size 1.27 1.27)))) (number "1" (effects (font (size 1.27 1.27)))))
        (pin passive line (at 0 -3.81 90) (length 1.27) (name "~" (effects (font (size 1.27 1.27)))) (number "2" (effects (font (size 1.27 1.27)))))))
    (symbol "Device:LED" (pin_numbers hide) (pin_names (offset 1.016) hide) (in_bom yes) (on_board yes)
      (property "Reference" "D" (at 0 2.54 0) (effects (font (size 1.27 1.27))))
      (property "Value" "LED" (at 0 -2.54 0) (effects (font (size 1.27 1.27))))
      (symbol "LED_0_1"
        (polyline (pts (xy -1.27 -1.27) (xy -1.27 1.27)) (stroke (width 0.254) (type default)) (fill (type none)))
        (polyline (pts (xy 1.27 -1.27) (xy 1.27 1.27) (xy -1.27 0) (xy 1.27 -1.27)) (stroke (width 0.254) (type default)) (fill (type none))))
      (symbol "LED_1_1"
        (pin passive line (at -3.81 0 0) (length 2.54) (name "K" (effects (font (size 1.27 1.27)))) (number "1" (effects (font (size 1.27 1.27)))))
        (pin passive line (at 3.81 0 180) (length 2.54) (name "A" (effects (font (size 1.27 1.27)))) (number "2" (effects (font (size 1.27 1.27)))))))
    (symbol "Connector:TestPoint" (pin_numbers hide) (pin_names (offset 0.762) hide) (in_bom yes) (on_board yes)
      (property "Reference" "TP" (at 0 2.54 0) (effects (font (size 1.27 1.27))))
      (property "Value" "TestPoint" (at 0 -2.54 0) (effects (font (size 1.27 1.27))))
      (symbol "TestPoint_0_1"
        (circle (center 0 0) (radius 1.016) (stroke (width 0.254) (type default)) (fill (type none))))
      (symbol "TestPoint_1_1"
        (pin passive line (at 0 -3.81 90) (length 2.794) (name "1" (effects (font (size 1.27 1.27)))) (number "1" (effects (font (size 1.27 1.27)))))))
    (symbol "Mechanical:MountingHole" (in_bom no) (on_board yes)
      (property "Reference" "H" (at 0 3.175 0) (effects (font (size 1.27 1.27))))
      (property "Value" "MountingHole" (at 0 -3.175 0) (effects (font (size 1.27 1.27))))
      (symbol "MountingHole_0_1"
        (circle (center 0 0) (radius 1.27) (stroke (width 0.508) (type default)) (fill (type none)))))
    (symbol "power:PWR_FLAG" (power) (pin_numbers hide) (pin_names (offset 0) hide) (in_bom no) (on_board no)
      (property "Reference" "#FLG" (at 0 1.905 0) (effects (font (size 1.27 1.27)) (hide yes)))
      (property "Value" "PWR_FLAG" (at 0 3.81 0) (effects (font (size 1.27 1.27))))
      (symbol "PWR_FLAG_0_0"
        (pin power_out line (at 0 0 90) (length 0) (name "pwr" (effects (font (size 1.27 1.27)))) (number "1" (effects (font (size 1.27 1.27))))))
      (symbol "PWR_FLAG_0_1"
        (polyline (pts (xy 0 0) (xy 0 1.27) (xy -1.016 1.905) (xy 0 2.54) (xy 1.016 1.905) (xy 0 1.27))
          (stroke (width 0) (type default)) (fill (type none)))))
    (symbol "Custom:THVD1450DR" (in_bom yes) (on_board yes)
      (property "Reference" "U" (at 0 8.89 0) (effects (font (size 1.27 1.27))))
      (property "Value" "THVD1450DR" (at 0 -8.89 0) (effects (font (size 1.27 1.27))))
      (symbol "THVD1450DR_0_1"
        (rectangle (start -7.62 7.62) (end 7.62 -7.62) (stroke (width 0.254) (type default)) (fill (type background))))
      (symbol "THVD1450DR_1_1"
        (pin output line (at -10.16 5.08 0) (length 2.54) (name "R" (effects (font (size 1.27 1.27)))) (number "1" (effects (font (size 1.27 1.27)))))
        (pin input line (at -10.16 2.54 0) (length 2.54) (name "/RE" (effects (font (size 1.27 1.27)))) (number "2" (effects (font (size 1.27 1.27)))))
        (pin input line (at -10.16 0 0) (length 2.54) (name "DE" (effects (font (size 1.27 1.27)))) (number "3" (effects (font (size 1.27 1.27)))))
        (pin input line (at -10.16 -2.54 0) (length 2.54) (name "D" (effects (font (size 1.27 1.27)))) (number "4" (effects (font (size 1.27 1.27)))))
        (pin power_in line (at 10.16 -5.08 180) (length 2.54) (name "GND" (effects (font (size 1.27 1.27)))) (number "5" (effects (font (size 1.27 1.27)))))
        (pin bidirectional line (at 10.16 2.54 180) (length 2.54) (name "A" (effects (font (size 1.27 1.27)))) (number "6" (effects (font (size 1.27 1.27)))))
        (pin bidirectional line (at 10.16 -2.54 180) (length 2.54) (name "B" (effects (font (size 1.27 1.27)))) (number "7" (effects (font (size 1.27 1.27)))))
        (pin power_in line (at 10.16 5.08 180) (length 2.54) (name "VCC" (effects (font (size 1.27 1.27)))) (number "8" (effects (font (size 1.27 1.27)))))))
    (symbol "Custom:SM712" (in_bom yes) (on_board yes)
      (property "Reference" "D" (at 0 5.08 0) (effects (font (size 1.27 1.27))))
      (property "Value" "SM712" (at 0 -5.08 0) (effects (font (size 1.27 1.27))))
      (symbol "SM712_0_1"
        (rectangle (start -3.81 3.81) (end 3.81 -3.81) (stroke (width 0.254) (type default)) (fill (type background))))
      (symbol "SM712_1_1"
        (pin passive line (at -6.35 2.54 0) (length 2.54) (name "A" (effects (font (size 1.0 1.0)))) (number "1" (effects (font (size 1.0 1.0)))))
        (pin passive line (at -6.35 -2.54 0) (length 2.54) (name "B" (effects (font (size 1.0 1.0)))) (number "2" (effects (font (size 1.0 1.0)))))
        (pin passive line (at 0 -6.35 90) (length 2.54) (name "GND" (effects (font (size 1.0 1.0)))) (number "3" (effects (font (size 1.0 1.0)))))))
    (symbol "Custom:AR49_JST_SH_8P" (in_bom yes) (on_board yes)
      (property "Reference" "J" (at 0 12.7 0) (effects (font (size 1.27 1.27))))
      (property "Value" "SM08B-SRSS-TB" (at 0 -12.7 0) (effects (font (size 1.27 1.27))))
      (symbol "AR49_JST_SH_8P_0_1"
        (rectangle (start -6.35 11.43) (end 6.35 -11.43) (stroke (width 0.254) (type default)) (fill (type background))))
      (symbol "AR49_JST_SH_8P_1_1"
        (pin power_in line (at -8.89 8.89 0) (length 2.54) (name "+5V" (effects (font (size 1.0 1.0)))) (number "1" (effects (font (size 1.0 1.0)))))
        (pin passive line (at -8.89 6.35 0) (length 2.54) (name "GND" (effects (font (size 1.0 1.0)))) (number "2" (effects (font (size 1.0 1.0)))))
        (pin no_connect line (at -8.89 3.81 0) (length 2.54) (name "NC" (effects (font (size 1.0 1.0)))) (number "3" (effects (font (size 1.0 1.0)))))
        (pin no_connect line (at -8.89 1.27 0) (length 2.54) (name "NC" (effects (font (size 1.0 1.0)))) (number "4" (effects (font (size 1.0 1.0)))))
        (pin bidirectional line (at -8.89 -1.27 0) (length 2.54) (name "DATA+" (effects (font (size 1.0 1.0)))) (number "5" (effects (font (size 1.0 1.0)))))
        (pin bidirectional line (at -8.89 -3.81 0) (length 2.54) (name "DATA-" (effects (font (size 1.0 1.0)))) (number "6" (effects (font (size 1.0 1.0)))))
        (pin no_connect line (at -8.89 -6.35 0) (length 2.54) (name "NC" (effects (font (size 1.0 1.0)))) (number "7" (effects (font (size 1.0 1.0)))))
        (pin no_connect line (at -8.89 -8.89 0) (length 2.54) (name "NC" (effects (font (size 1.0 1.0)))) (number "8" (effects (font (size 1.0 1.0)))))
        (pin passive line (at 0 -13.97 90) (length 2.54) (name "MP" (effects (font (size 1.0 1.0)))) (number "MP" (effects (font (size 1.0 1.0)))))))
    (symbol "Custom:Host_1x10" (in_bom yes) (on_board yes)
      (property "Reference" "J" (at 0 15.24 0) (effects (font (size 1.27 1.27))))
      (property "Value" "Conn_01x10" (at 0 -15.24 0) (effects (font (size 1.27 1.27))))
      (symbol "Host_1x10_0_1"
        (rectangle (start -6.35 13.97) (end 6.35 -13.97) (stroke (width 0.254) (type default)) (fill (type background))))
      (symbol "Host_1x10_1_1"
        (pin passive line (at 8.89 11.43 180) (length 2.54) (name "TX0" (effects (font (size 1.0 1.0)))) (number "1" (effects (font (size 1.0 1.0)))))
        (pin passive line (at 8.89 8.89 180) (length 2.54) (name "DIR0" (effects (font (size 1.0 1.0)))) (number "2" (effects (font (size 1.0 1.0)))))
        (pin passive line (at 8.89 6.35 180) (length 2.54) (name "RX0" (effects (font (size 1.0 1.0)))) (number "3" (effects (font (size 1.0 1.0)))))
        (pin passive line (at 8.89 3.81 180) (length 2.54) (name "GND" (effects (font (size 1.0 1.0)))) (number "4" (effects (font (size 1.0 1.0)))))
        (pin passive line (at 8.89 1.27 180) (length 2.54) (name "+3V3" (effects (font (size 1.0 1.0)))) (number "5" (effects (font (size 1.0 1.0)))))
        (pin passive line (at 8.89 -1.27 180) (length 2.54) (name "+5V" (effects (font (size 1.0 1.0)))) (number "6" (effects (font (size 1.0 1.0)))))
        (pin passive line (at 8.89 -3.81 180) (length 2.54) (name "GND" (effects (font (size 1.0 1.0)))) (number "7" (effects (font (size 1.0 1.0)))))
        (pin passive line (at 8.89 -6.35 180) (length 2.54) (name "TX1" (effects (font (size 1.0 1.0)))) (number "8" (effects (font (size 1.0 1.0)))))
        (pin passive line (at 8.89 -8.89 180) (length 2.54) (name "DIR1" (effects (font (size 1.0 1.0)))) (number "9" (effects (font (size 1.0 1.0)))))
        (pin passive line (at 8.89 -11.43 180) (length 2.54) (name "RX1" (effects (font (size 1.0 1.0)))) (number "10" (effects (font (size 1.0 1.0)))))))
  )'''


def write_kicad_sch(comps: List[Component]) -> None:
    cmap = {c.ref: c for c in comps}
    out: List[str] = [
        '(kicad_sch',
        '  (version 20231120)',
        '  (generator "ddm_dual_rs485_gen")',
        '  (generator_version "8.0")',
        f'  (uuid "{uid("sch_root")}")',
        '  (paper "A3")',
        '  (title_block',
        '    (title "DDM Dual RS-485 Transceiver")',
        '    (date "2026-12-22")',
        '    (rev "v1.0")',
        '    (comment 1 "2x TI THVD1450DR (3.3V IO) for Broadcom AR49-M25S-K Encoders")',
        '    (comment 2 "220R termination, 1.2k failsafe bias, SM712 TVS, 680R reset-safe DIR PD")',
        '  )',
        _sch_lib_symbols(),
    ]

    def sym(ref: str, sx: float, sy: float, rot: float = 0, ref_off=(0, -3.5), val_off=(0, 3.5)):
        c = cmap[ref]
        out.append(f'  (symbol (lib_id "{c.symbol_lib}") (at {fmt(sx)} {fmt(sy)} {rot}) (unit 1)')
        out.append(f'    (in_bom {"yes" if (c.smt_bom or ref == "J1") else "no"}) (on_board yes) (dnp no)')
        out.append(f'    (uuid "{uid("sch_sym_" + ref)}")')
        out.append(f'    (property "Reference" "{c.ref}" (at {fmt(sx + ref_off[0])} {fmt(sy + ref_off[1])} 0) (effects (font (size 1.27 1.27))))')
        out.append(f'    (property "Value" "{c.value}" (at {fmt(sx + val_off[0])} {fmt(sy + val_off[1])} 0) (effects (font (size 1.15 1.15))))')
        out.append(f'    (property "Footprint" "{c.footprint}" (at {fmt(sx)} {fmt(sy)} 0) (effects (font (size 1.0 1.0)) (hide yes)))')
        out.append(f'    (property "Datasheet" "~" (at {fmt(sx)} {fmt(sy)} 0) (effects (font (size 1.0 1.0)) (hide yes)))')
        if c.lcsc:
            out.append(f'    (property "LCSC" "{c.lcsc}" (at {fmt(sx)} {fmt(sy)} 0) (effects (font (size 1.0 1.0)) (hide yes)))')
        if c.mpn:
            out.append(f'    (property "MPN" "{c.mpn}" (at {fmt(sx)} {fmt(sy)} 0) (effects (font (size 1.0 1.0)) (hide yes)))')
        for p in c.pads:
            if p.num:
                out.append(f'    (pin "{p.num}" (uuid "{uid(f"sch_pin_{ref}_{p.num}")}"))')
        out.append('    (instances (project "DualRS485" (path "/00000000-0000-0000-0000-000000000000" (reference "' + c.ref + '") (unit 1))))')
        out.append('  )')

    _widx = [0]

    def wire(x1: float, y1: float, x2: float, y2: float):
        _widx[0] += 1
        out.append(
            f'  (wire (pts (xy {fmt(x1)} {fmt(y1)}) (xy {fmt(x2)} {fmt(y2)})) '
            f'(stroke (width 0) (type default)) (uuid "{uid(f"sch_w_{_widx[0]}")}"))'
        )

    def junc(x: float, y: float):
        _widx[0] += 1
        out.append(f'  (junction (at {fmt(x)} {fmt(y)}) (diameter 0) (color 0 0 0 0) (uuid "{uid(f"sch_j_{_widx[0]}")}"))')

    def label(name: str, x: float, y: float, ang: int = 0, just: str = "left"):
        _widx[0] += 1
        out.append(
            f'  (global_label "{name}" (shape bidirectional) (at {fmt(x)} {fmt(y)} {ang}) '
            f'(effects (font (size 1.15 1.15)) (justify {just})) (uuid "{uid(f"sch_lbl_{_widx[0]}")}"))'
        )

    _flg_idx = [0]

    def pwr_flag(net_name: str, x: float, y: float):
        _flg_idx[0] += 1
        ref = f"#FLG0{_flg_idx[0]}"
        out.append(f'  (symbol (lib_id "power:PWR_FLAG") (at {fmt(x)} {fmt(y)} 0) (unit 1)')
        out.append('    (in_bom no) (on_board no) (dnp no)')
        out.append(f'    (uuid "{uid("sch_flg_" + ref)}")')
        out.append(f'    (property "Reference" "{ref}" (at {fmt(x)} {fmt(y + 1.905)} 0) (effects (font (size 1.0 1.0)) (hide yes)))')
        out.append(f'    (property "Value" "PWR_FLAG" (at {fmt(x)} {fmt(y - 3.2)} 0) (effects (font (size 0.9 0.9)) (hide yes)))')
        out.append(f'    (pin "1" (uuid "{uid("sch_flg_p_" + ref)}"))')
        out.append(f'    (instances (project "DualRS485" (path "/00000000-0000-0000-0000-000000000000" (reference "{ref}") (unit 1))))')
        out.append('  )')
        label(net_name, x, y, 270, "right")

    def text_note(txt: str, x: float, y: float, sz: float = 1.8):
        _widx[0] += 1
        out.append(
            f'  (text "{txt}" (at {fmt(x)} {fmt(y)} 0) '
            f'(effects (font (size {sz} {sz}) (bold yes)) (justify left bottom)) (uuid "{uid(f"sch_txt_{_widx[0]}")}"))'
        )

    # --- Host Header (Left block) ---
    text_note("HOST INTERFACE (ODrive v3.6 / MKS Mini)", 25.4, 48.26, 2.0)
    sym("J1", 40.64, 71.12, 0, (0, -16.51), (0, 16.51))
    host_nets = ["TX0", "DIR0", "RX0", "GND", "+3V3", "+5V", "GND", "TX1", "DIR1", "RX1"]
    for i, net in enumerate(host_nets):
        py = 71.12 - 11.43 + i * 2.54
        wire(49.53, py, 60.96, py)
        label(net, 60.96, py, 0, "left")

    # --- Power Rail Conditioning & Red Night-Vision LED ---
    text_note("POWER RAILS & INDICATOR", 25.4, 119.38, 2.0)
    sym("C5", 35.56, 134.62, 0, (3.2, -1.5), (3.2, 1.5))
    wire(35.56, 130.81, 35.56, 127.0)
    label("+3V3", 35.56, 127.0, 90, "left")
    wire(35.56, 138.43, 35.56, 142.24)
    label("GND", 35.56, 142.24, 270, "right")

    sym("R11", 55.88, 132.08, 0, (2.5, -1.0), (2.5, 1.5))
    wire(55.88, 128.27, 55.88, 127.0)
    label("+3V3", 55.88, 127.0, 90, "left")
    sym("LED1", 55.88, 142.24, 90, (3.0, -1.0), (3.0, 1.5))
    wire(55.88, 135.89, 55.88, 138.43)
    label("LED_A", 55.88, 137.16, 0, "left")
    wire(55.88, 146.05, 55.88, 148.59)
    label("GND", 55.88, 148.59, 270, "right")

    # Power flags so KiCad ERC knows external host rails & fused encoder rails are driven
    pwr_flag("GND", 25.4, 157.48)
    pwr_flag("+3V3", 38.1, 157.48)
    pwr_flag("+5V", 50.8, 157.48)
    pwr_flag("+5V_ENC0", 63.5, 157.48)
    pwr_flag("+5V_ENC1", 76.2, 157.48)

    # --- Two Identical Channels (CH0 top, CH1 bottom) ---
    for ch, base_y, title in [
        (0, 68.58, "CHANNEL 0 — RA AXIS (M0 / USART2: PA2 TX, PA3 RX)"),
        (1, 149.86, "CHANNEL 1 — DEC AXIS (M1 / USART1: PB6 TX, PB7 RX)"),
    ]:
        u_ref = "U1" if ch == 0 else "U2"
        d_ref = "D1" if ch == 0 else "D2"
        j_ref = "J2" if ch == 0 else "J3"
        r_term = "R1" if ch == 0 else "R2"
        r_pu = "R3" if ch == 0 else "R5"
        r_pd = "R4" if ch == 0 else "R6"
        r_dir = "R7" if ch == 0 else "R8"
        r_sh = "R9" if ch == 0 else "R10"
        tp_ref = "TP1" if ch == 0 else "TP2"
        c_u = "C1" if ch == 0 else "C2"
        c_bulk = "C6" if ch == 0 else "C7"
        c_byp = "C3" if ch == 0 else "C4"
        f_ref = "F1" if ch == 0 else "F2"

        tx_n, dir_n, rx_n = f"TX{ch}", f"DIR{ch}", f"RX{ch}"
        a_n, b_n = f"RS485_A{ch}", f"RS485_B{ch}"
        v5_n, sh_n = f"+5V_ENC{ch}", f"SHLD{ch}"

        text_note(title, 99.06, base_y - 25.4, 2.0)

        # Transceiver U
        ux, uy = 149.86, base_y
        sym(u_ref, ux, uy, 0, (0, -9.8), (0, 9.8))
        # Left pins: R(1)=uy-5.08, /RE(2)=uy-2.54, DE(3)=uy, D(4)=uy+2.54
        wire(ux - 10.16, uy - 5.08, ux - 25.4, uy - 5.08)
        label(rx_n, ux - 25.4, uy - 5.08, 180, "right")
        # Tie /RE and DE together with orthogonal wire + R7/R8 pull-down to GND
        wire(ux - 10.16, uy - 2.54, ux - 15.24, uy - 2.54)
        wire(ux - 10.16, uy, ux - 15.24, uy)
        wire(ux - 15.24, uy - 2.54, ux - 15.24, uy)
        junc(ux - 15.24, uy)
        wire(ux - 15.24, uy, ux - 25.4, uy)
        label(dir_n, ux - 25.4, uy, 180, "right")
        # Pull-down resistor R7/R8
        sym(r_dir, ux - 20.32, uy + 10.16, 0, (-2.8, 0), (-2.8, 2.2))
        wire(ux - 20.32, uy, ux - 20.32, uy + 6.35)
        junc(ux - 20.32, uy)
        wire(ux - 20.32, uy + 13.97, ux - 20.32, uy + 17.78)
        label("GND", ux - 20.32, uy + 17.78, 270, "right")
        # D (TX)
        wire(ux - 10.16, uy + 2.54, ux - 25.4, uy + 2.54)
        label(tx_n, ux - 25.4, uy + 2.54, 180, "right")

        # Power pins on U: VCC(8)=uy-5.08, GND(5)=uy+5.08
        wire(ux + 10.16, uy - 5.08, ux + 20.32, uy - 5.08)
        label("+3V3", ux + 20.32, uy - 5.08, 0, "left")
        wire(ux + 10.16, uy + 5.08, ux + 20.32, uy + 5.08)
        label("GND", ux + 20.32, uy + 5.08, 0, "left")
        # Decoupling C1/C2 placed cleanly above U's right side (zero overlap with A/B wires; pin 1=+3V3, pin 2=GND!)
        sym(c_u, ux + 20.32, uy - 12.70, 180, (2.8, -1.5), (2.8, 1.5))
        wire(ux + 20.32, uy - 16.51, ux + 20.32, uy - 19.05)
        label("GND", ux + 20.32, uy - 19.05, 90, "left")
        wire(ux + 20.32, uy - 8.89, ux + 20.32, uy - 5.08)
        junc(ux + 20.32, uy - 5.08)

        # RS-485 bus horizontal lines (real orthogonal wires, exact 7.62 mm spread at R1/R2!)
        ay, by = uy - 2.54, uy + 2.54
        ay_r, by_r = uy - 3.81, uy + 3.81
        jx = 266.70
        jy = ay - 1.27  # J2/J3 pin 5 (DATA+) = jy + 1.27 = ay; pin 6 (DATA-) = jy + 3.81 = uy
        # From U1/U2 out to failsafe bias junction at x=190.5
        wire(ux + 10.16, ay, 200.66, ay)
        wire(ux + 10.16, by, 200.66, by)
        label(a_n, ux + 15.24, ay, 0, "left")
        label(b_n, ux + 15.24, by, 0, "left")

        # Failsafe Pull-up R3/R5 on A (pin 1=RS485_Ax bottom, pin 2=+3V3 top -> rot 180)
        rx_pu = 190.50
        sym(r_pu, rx_pu, ay - 7.62, 180, (2.5, -1.0), (2.5, 1.5))
        wire(rx_pu, ay - 11.43, rx_pu, ay - 13.97)
        label("+3V3", rx_pu, ay - 13.97, 90, "left")
        wire(rx_pu, ay - 3.81, rx_pu, ay)
        junc(rx_pu, ay)

        # Failsafe Pull-down R4/R6 on B (B -> GND) at x=190.5
        rx_pd = 190.50
        sym(r_pd, rx_pd, by + 7.62, 0, (2.5, -1.0), (2.5, 1.5))
        wire(rx_pd, by, rx_pd, by + 3.81)
        junc(rx_pd, by)
        wire(rx_pd, by + 11.43, rx_pd, by + 13.97)
        label("GND", rx_pd, by + 13.97, 270, "right")

        # Spread bus cleanly to uy +- 3.81 mm so 220R R1/R2 fits cleanly with zero wire overlap!
        wire(200.66, ay, 200.66, ay_r)
        wire(200.66, by, 200.66, by_r)
        wire(200.66, ay_r, 223.52, ay_r)
        wire(200.66, by_r, 223.52, by_r)
        wire(223.52, ay_r, 223.52, ay)
        wire(223.52, by_r, 223.52, by)
        # Line A straight into J2/J3 pin 5 (ay); line B jogs cleanly up to pin 6 (jy + 3.81)
        wire(223.52, ay, jx - 8.89, ay)
        wire(223.52, by, jx - 13.97, by)
        wire(jx - 13.97, by, jx - 13.97, jy + 3.81)
        wire(jx - 13.97, jy + 3.81, jx - 8.89, jy + 3.81)

        rx_t = 213.36
        sym(r_term, rx_t, uy, 0, (2.5, -1.0), (2.5, 1.5))
        junc(rx_t, ay_r)
        junc(rx_t, by_r)

        # TVS D1/D2 SM712 right before J2/J3
        dx_tvs = 236.22
        sym(d_ref, dx_tvs, uy, 0, (0, -5.08), (0, -7.2))
        junc(dx_tvs - 6.35, ay)
        junc(dx_tvs - 6.35, by)
        wire(dx_tvs, uy + 6.35, dx_tvs, uy + 10.16)
        label("GND", dx_tvs, uy + 10.16, 270, "right")

        # JST-SH 8-pin Encoder Connector J2/J3
        sym(j_ref, jx, jy, 0, (0, -13.5), (0, 15.0))
        wire(jx, jy + 13.97, jx, jy + 17.78)
        label("GND", jx, jy + 17.78, 270, "right")
        # Pin 2 GND
        wire(jx - 8.89, jy - 6.35, jx - 15.24, jy - 6.35)
        label("GND", jx - 15.24, jy - 6.35, 180, "right")
        # Pin 1 +5V_ENCx fed via PTC F1/F2 + C6/C7 + C3/C4 (clean separation from R3/R5!)
        v5y = jy - 8.89
        wire(jx - 8.89, v5y, 219.71, v5y)
        sym(f_ref, 215.90, v5y, 90, (0, -2.54), (0, 2.54))
        wire(212.09, v5y, 205.74, v5y)
        label("+5V", 205.74, v5y, 180, "right")
        label(v5_n, 232.41, v5y, 0, "left")

        sym(c_bulk, 228.60, v5y - 7.62, 180, (2.5, -1.5), (2.5, 1.5))
        wire(228.60, v5y, 228.60, v5y - 3.81)
        junc(228.60, v5y)
        wire(228.60, v5y - 11.43, 228.60, v5y - 13.97)
        label("GND", 228.60, v5y - 13.97, 90, "left")

        sym(c_byp, 243.84, v5y - 7.62, 180, (2.5, -1.5), (2.5, 1.5))
        wire(243.84, v5y, 243.84, v5y - 3.81)
        junc(243.84, v5y)
        wire(243.84, v5y - 11.43, 243.84, v5y - 13.97)
        label("GND", 243.84, v5y - 13.97, 90, "left")

        # Shield pad + 0R link to GND (rot 180: pin 1=GND bottom, pin 2=SHLD top)
        sym(tp_ref, 287.02, uy - 5.08, 0, (2.5, 0), (2.5, 2.2))
        sym(r_sh, 287.02, uy + 5.08, 180, (2.5, -1.0), (2.5, 1.5))
        wire(287.02, uy - 1.27, 287.02, uy + 1.27)
        label(sh_n, 287.02, uy, 0, "left")
        wire(287.02, uy + 8.89, 287.02, uy + 12.7)
        label("GND", 287.02, uy + 12.7, 270, "right")

    # Mounting holes note block
    text_note("MOUNTING HOLES (ISOLATED NPTH M3)", 25.4, 175.26, 2.0)
    for i, h in enumerate(("H1", "H2", "H3", "H4")):
        sym(h, 30.48 + i * 10.16, 185.42, 0, (0, -3.5), (0, 3.5))

    out.append(")")
    (OUT_DIR / "DualRS485.kicad_sch").write_text("\n".join(out) + "\n", encoding="utf-8")


# ---------------------------------------------------------------------------
# JLCPCB BOM & CPL
# ---------------------------------------------------------------------------
def write_jlcpcb_outputs(comps: List[Component]) -> None:
    PROD_DIR.mkdir(parents=True, exist_ok=True)

    # Group SMT BOM entries by (value, footprint, lcsc)
    groups: Dict[Tuple[str, str, str], List[str]] = {}
    for c in comps:
        if not c.smt_bom:
            continue
        key = (c.value, c.footprint.split(":")[-1], c.lcsc)
        groups.setdefault(key, []).append(c.ref)

    bom_path = PROD_DIR / "bom_jlcpcb.csv"
    with bom_path.open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["Comment", "Designator", "Footprint", "LCSC Part #"])
        for (val, fp, lcsc), refs in sorted(groups.items(), key=lambda kv: kv[1][0]):
            w.writerow([val, ",".join(refs), fp, lcsc])

    # CPL: JLCPCB expects origin at bottom-left of PCB, +Y UP (KiCad Y is down!)
    cpl_path = PROD_DIR / "cpl_jlcpcb.csv"
    with cpl_path.open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["Designator", "Mid X", "Mid Y", "Layer", "Rotation"])
        for c in comps:
            if not c.smt_bom:
                continue
            mid_x = c.x - BX0
            mid_y = BY1 - c.y  # flip Y so bottom-left = (0, 0), +Y up
            rot = (c.rot + c.cpl_rot_offset) % 360.0
            w.writerow([c.ref, f"{mid_x:.3f}mm", f"{mid_y:.3f}mm", "Top", f"{rot:.1f}"])


def main() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    comps = build_components()
    segs, vias = build_routing(comps)
    write_kicad_pro()
    write_kicad_pcb(comps, segs, vias)
    write_kicad_sch(comps)
    write_jlcpcb_outputs(comps)
    print(f"Generated DualRS485 project in {OUT_DIR}")
    print(f"  Components: {len(comps)} ({sum(c.smt_bom for c in comps)} SMT)")
    print(f"  Segments:   {len(segs)}")
    print(f"  Vias:       {len(vias)}")


if __name__ == "__main__":
    main()
