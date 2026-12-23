#!/usr/bin/env python3
"""Independent S-expression verifier & PNG renderer for Hardware/DualRS485.

Does NOT import generate_dual_rs485.py. Parses:
  - DualRS485.kicad_pcb
  - DualRS485.kicad_sch
  - production/bom_jlcpcb.csv
  - production/cpl_jlcpcb.csv
and checks:
  1. Schematic <-> PCB parity (RefDes, Value, Footprint)
  2. Full electrical connectivity (every net with >=2 pads is 1 component)
  3. Copper-to-copper clearance >= 0.15 mm (pads, segments, vias)
  4. Board-edge clearance >= 0.30 mm and NPTH drill clearance >= 0.50 mm
  5. Courtyard non-overlap for every pair of footprints
  6. RS-485 differential pairs: F.Cu-only, length mismatch < 1.0 mm,
     no B.Cu traces crossing underneath
  7. BOM / CPL completeness vs PCB SMT footprints
  8. Renders preview_pcb_top_bottom.png & preview_schematic.png
"""

from __future__ import annotations

import csv
import math
import sys
from collections import defaultdict
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import matplotlib
matplotlib.use("Agg")
import matplotlib.patches as patches
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection

ROOT = Path(__file__).resolve().parent
PREVIEW_DIR = ROOT / "preview"


# ---------------------------------------------------------------------------
# Minimal KiCad S-expression parser
# ---------------------------------------------------------------------------
def parse_sexpr(text: str) -> Any:
    tokens: List[str] = []
    i, n = 0, len(text)
    while i < n:
        c = text[i]
        if c.isspace():
            i += 1
        elif c == "(" or c == ")":
            tokens.append(c)
            i += 1
        elif c == '"':
            j = i + 1
            buf = []
            while j < n and text[j] != '"':
                if text[j] == "\\" and j + 1 < n:
                    buf.append(text[j + 1])
                    j += 2
                else:
                    buf.append(text[j])
                    j += 1
            tokens.append('"' + "".join(buf) + '"')
            i = j + 1
        else:
            j = i
            while j < n and not text[j].isspace() and text[j] not in "()":
                j += 1
            tokens.append(text[i:j])
            i = j

    idx = 0

    def read() -> Any:
        nonlocal idx
        tok = tokens[idx]
        idx += 1
        if tok == "(":
            lst = []
            while tokens[idx] != ")":
                lst.append(read())
            idx += 1
            return lst
        if tok.startswith('"') and tok.endswith('"'):
            return tok[1:-1]
        return tok

    return read()


def find_children(node: list, tag: str) -> List[list]:
    return [x for x in node if isinstance(x, list) and x and x[0] == tag]


def find_child(node: list, tag: str) -> Optional[list]:
    for x in node:
        if isinstance(x, list) and x and x[0] == tag:
            return x
    return None


def fp_to_world(fx: float, fy: float, rot_deg: float, px: float, py: float) -> Tuple[float, float]:
    a = math.radians(rot_deg)
    ca, sa = math.cos(a), math.sin(a)
    return (fx + px * ca + py * sa, fy - px * sa + py * ca)


def _rot_rect_aabb(cx: float, cy: float, w: float, h: float, rot_deg: float) -> Tuple[float, float, float, float]:
    a = math.radians(rot_deg)
    ca, sa = abs(math.cos(a)), abs(math.sin(a))
    hw = 0.5 * (w * ca + h * sa)
    hh = 0.5 * (w * sa + h * ca)
    return (cx - hw, cy - hh, cx + hw, cy + hh)


# ---------------------------------------------------------------------------
# Data models
# ---------------------------------------------------------------------------
@dataclass
class Pad:
    ref: str
    num: str
    kind: str
    shape: str
    wx: float
    wy: float
    w: float
    h: float
    rot: float
    drill: float
    net_id: int
    net_name: str
    layers: List[str]

    def on_layer(self, layer: str) -> bool:
        return layer in self.layers or "*.Cu" in self.layers

    def aabb(self) -> Tuple[float, float, float, float]:
        return _rot_rect_aabb(self.wx, self.wy, self.w, self.h, self.rot)


@dataclass
class Footprint:
    ref: str
    value: str
    fp_name: str
    x: float
    y: float
    rot: float
    is_smd: bool
    exclude_bom: bool
    exclude_pos: bool
    lcsc: str
    pads: List[Pad] = field(default_factory=list)
    crt_aabb: Optional[Tuple[float, float, float, float]] = None
    fab_aabb: Optional[Tuple[float, float, float, float]] = None
    silk_lines: List[Tuple[float, float, float, float]] = field(default_factory=list)
    silk_circles: List[Tuple[float, float, float, bool]] = field(default_factory=list)


@dataclass
class Seg:
    x1: float
    y1: float
    x2: float
    y2: float
    w: float
    layer: str
    net_id: int
    net_name: str


@dataclass
class Via:
    x: float
    y: float
    size: float
    drill: float
    net_id: int
    net_name: str


# ---------------------------------------------------------------------------
# Geometry distance helpers
# ---------------------------------------------------------------------------
def pt_to_seg_dist(px: float, py: float, x1: float, y1: float, x2: float, y2: float) -> float:
    dx, dy = x2 - x1, y2 - y1
    l2 = dx * dx + dy * dy
    if l2 < 1e-12:
        return math.hypot(px - x1, py - y1)
    t = max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / l2))
    return math.hypot(px - (x1 + t * dx), py - (y1 + t * dy))


def seg_to_seg_dist(a1: Tuple[float, float], a2: Tuple[float, float],
                    b1: Tuple[float, float], b2: Tuple[float, float]) -> float:
    def orient(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])

    def on_seg(p, q, r):
        return (min(p[0], r[0]) - 1e-9 <= q[0] <= max(p[0], r[0]) + 1e-9 and
                min(p[1], r[1]) - 1e-9 <= q[1] <= max(p[1], r[1]) + 1e-9)

    o1, o2 = orient(a1, a2, b1), orient(a1, a2, b2)
    o3, o4 = orient(b1, b2, a1), orient(b1, b2, a2)
    if (o1 * o2 < 0) and (o3 * o4 < 0):
        return 0.0
    if abs(o1) < 1e-12 and on_seg(a1, b1, a2): return 0.0
    if abs(o2) < 1e-12 and on_seg(a1, b2, a2): return 0.0
    if abs(o3) < 1e-12 and on_seg(b1, a1, b2): return 0.0
    if abs(o4) < 1e-12 and on_seg(b1, a2, b2): return 0.0
    return min(
        pt_to_seg_dist(a1[0], a1[1], b1[0], b1[1], b2[0], b2[1]),
        pt_to_seg_dist(a2[0], a2[1], b1[0], b1[1], b2[0], b2[1]),
        pt_to_seg_dist(b1[0], b1[1], a1[0], a1[1], a2[0], a2[1]),
        pt_to_seg_dist(b2[0], b2[1], a1[0], a1[1], a2[0], a2[1]),
    )


def pt_to_aabb_dist(px: float, py: float, box: Tuple[float, float, float, float]) -> float:
    x0, y0, x1, y1 = box
    dx = max(x0 - px, 0.0, px - x1)
    dy = max(y0 - py, 0.0, py - y1)
    return math.hypot(dx, dy)


def aabb_to_aabb_dist(a: Tuple[float, float, float, float], b: Tuple[float, float, float, float]) -> float:
    dx = max(a[0] - b[2], b[0] - a[2], 0.0)
    dy = max(a[1] - b[3], b[1] - a[3], 0.0)
    return math.hypot(dx, dy)


def seg_to_aabb_dist(x1: float, y1: float, x2: float, y2: float,
                     box: Tuple[float, float, float, float]) -> float:
    x0, y0, bx1, by1 = box
    if (x0 <= x1 <= bx1 and y0 <= y1 <= by1) or (x0 <= x2 <= bx1 and y0 <= y2 <= by1):
        return 0.0
    edges = [
        ((x0, y0), (bx1, y0)),
        ((bx1, y0), (bx1, by1)),
        ((bx1, by1), (x0, by1)),
        ((x0, by1), (x0, y0)),
    ]
    return min(seg_to_seg_dist((x1, y1), (x2, y2), e1, e2) for e1, e2 in edges)


def pad_to_pad_clearance(p1: Pad, p2: Pad) -> float:
    if p1.shape == "circle" and p2.shape == "circle":
        return math.hypot(p1.wx - p2.wx, p1.wy - p2.wy) - 0.5 * (p1.w + p2.w)
    if p1.shape == "circle":
        return pt_to_aabb_dist(p1.wx, p1.wy, p2.aabb()) - 0.5 * p1.w
    if p2.shape == "circle":
        return pt_to_aabb_dist(p2.wx, p2.wy, p1.aabb()) - 0.5 * p2.w
    return aabb_to_aabb_dist(p1.aabb(), p2.aabb())


def pad_to_seg_clearance(p: Pad, s: Seg) -> float:
    if p.shape == "circle":
        return pt_to_seg_dist(p.wx, p.wy, s.x1, s.y1, s.x2, s.y2) - 0.5 * p.w - 0.5 * s.w
    return seg_to_aabb_dist(s.x1, s.y1, s.x2, s.y2, p.aabb()) - 0.5 * s.w


def pad_to_via_clearance(p: Pad, v: Via) -> float:
    if p.shape == "circle":
        return math.hypot(p.wx - v.x, p.wy - v.y) - 0.5 * (p.w + v.size)
    return pt_to_aabb_dist(v.x, v.y, p.aabb()) - 0.5 * v.size


def seg_to_via_clearance(s: Seg, v: Via) -> float:
    return pt_to_seg_dist(v.x, v.y, s.x1, s.y1, s.x2, s.y2) - 0.5 * (s.w + v.size)


# ---------------------------------------------------------------------------
# Loaders
# ---------------------------------------------------------------------------
def load_pcb(path: Path):
    tree = parse_sexpr(path.read_text(encoding="utf-8"))
    nets: Dict[int, str] = {}
    for n in find_children(tree, "net"):
        nets[int(n[1])] = n[2]

    fps: List[Footprint] = []
    for fnode in find_children(tree, "footprint"):
        fp_name = fnode[1]
        at = find_child(fnode, "at")
        fx, fy = float(at[1]), float(at[2])
        frot = float(at[3]) if len(at) > 3 else 0.0
        attr = find_child(fnode, "attr")
        attrs = set(attr[1:]) if attr else set()

        ref = value = lcsc = ""
        for prop in find_children(fnode, "property"):
            if prop[1] == "Reference":
                ref = prop[2]
            elif prop[1] == "Value":
                value = prop[2]
            elif prop[1] == "LCSC":
                lcsc = prop[2]

        fp = Footprint(
            ref=ref, value=value, fp_name=fp_name, x=fx, y=fy, rot=frot,
            is_smd=("smd" in attrs),
            exclude_bom=("exclude_from_bom" in attrs),
            exclude_pos=("exclude_from_pos_files" in attrs),
            lcsc=lcsc,
        )

        for rnode in find_children(fnode, "fp_rect"):
            layer = find_child(rnode, "layer")[1]
            st = find_child(rnode, "start")
            en = find_child(rnode, "end")
            p1 = fp_to_world(fx, fy, frot, float(st[1]), float(st[2]))
            p2 = fp_to_world(fx, fy, frot, float(en[1]), float(en[2]))
            box = (min(p1[0], p2[0]), min(p1[1], p2[1]), max(p1[0], p2[0]), max(p1[1], p2[1]))
            if layer == "F.CrtYd":
                fp.crt_aabb = box
            elif layer == "F.Fab":
                fp.fab_aabb = box

        for lnode in find_children(fnode, "fp_line"):
            if find_child(lnode, "layer")[1] == "F.SilkS":
                st, en = find_child(lnode, "start"), find_child(lnode, "end")
                a = fp_to_world(fx, fy, frot, float(st[1]), float(st[2]))
                b = fp_to_world(fx, fy, frot, float(en[1]), float(en[2]))
                fp.silk_lines.append((a[0], a[1], b[0], b[1]))

        for cnode in find_children(fnode, "fp_circle"):
            if find_child(cnode, "layer")[1] == "F.SilkS":
                ct, en = find_child(cnode, "center"), find_child(cnode, "end")
                cw = fp_to_world(fx, fy, frot, float(ct[1]), float(ct[2]))
                ew = fp_to_world(fx, fy, frot, float(en[1]), float(en[2]))
                fill = find_child(cnode, "fill")
                is_solid = (fill is not None and len(fill) > 1 and fill[1] == "solid")
                fp.silk_circles.append((cw[0], cw[1], math.hypot(ew[0] - cw[0], ew[1] - cw[1]), is_solid))

        for pnode in find_children(fnode, "pad"):
            pnum, pkind, pshape = pnode[1], pnode[2], pnode[3]
            pat = find_child(pnode, "at")
            px, py = float(pat[1]), float(pat[2])
            prot = float(pat[3]) if len(pat) > 3 else 0.0
            wx, wy = fp_to_world(fx, fy, frot, px, py)
            psz = find_child(pnode, "size")
            pw, ph = float(psz[1]), float(psz[2])
            dnode = find_child(pnode, "drill")
            drill = float(dnode[1]) if dnode else 0.0
            nnode = find_child(pnode, "net")
            nid = int(nnode[1]) if nnode else 0
            nname = nnode[2] if nnode and len(nnode) > 2 else nets.get(nid, "")
            lnode = find_child(pnode, "layers")
            layers = lnode[1:] if lnode else []
            fp.pads.append(Pad(ref, pnum, pkind, pshape, wx, wy, pw, ph, prot, drill, nid, nname, layers))

        fps.append(fp)

    segs: List[Seg] = []
    for snode in find_children(tree, "segment"):
        st, en = find_child(snode, "start"), find_child(snode, "end")
        w = float(find_child(snode, "width")[1])
        layer = find_child(snode, "layer")[1]
        nid = int(find_child(snode, "net")[1])
        segs.append(Seg(float(st[1]), float(st[2]), float(en[1]), float(en[2]), w, layer, nid, nets.get(nid, "")))

    vias: List[Via] = []
    for vnode in find_children(tree, "via"):
        at = find_child(vnode, "at")
        sz = float(find_child(vnode, "size")[1])
        dr = float(find_child(vnode, "drill")[1])
        nid = int(find_child(vnode, "net")[1])
        vias.append(Via(float(at[1]), float(at[2]), sz, dr, nid, nets.get(nid, "")))

    # Board outline bbox from Edge.Cuts
    ex_vals, ey_vals = [], []
    edge_segs = []
    for g in find_children(tree, "gr_line"):
        if find_child(g, "layer")[1] == "Edge.Cuts":
            st, en = find_child(g, "start"), find_child(g, "end")
            ax, ay, bx, by = float(st[1]), float(st[2]), float(en[1]), float(en[2])
            ex_vals.extend([ax, bx])
            ey_vals.extend([ay, by])
            edge_segs.append((ax, ay, bx, by))
    for g in find_children(tree, "gr_arc"):
        if find_child(g, "layer")[1] == "Edge.Cuts":
            for k in ("start", "mid", "end"):
                n = find_child(g, k)
                ex_vals.append(float(n[1]))
                ey_vals.append(float(n[2]))
    bbox = (min(ex_vals), min(ey_vals), max(ex_vals), max(ey_vals))

    texts = []
    for t in find_children(tree, "gr_text"):
        layer = find_child(t, "layer")[1]
        at = find_child(t, "at")
        eff = find_child(t, "effects")
        font = find_child(eff, "font") if eff else None
        sz = float(find_child(font, "size")[1]) if font else 0.7
        texts.append((t[1], float(at[1]), float(at[2]), layer, sz))

    has_bcu_gnd_zone = any(
        find_child(z, "layer")[1] == "B.Cu" and find_child(z, "net_name")[1] == "GND"
        for z in find_children(tree, "zone")
    )
    return nets, fps, segs, vias, bbox, edge_segs, texts, has_bcu_gnd_zone


def load_sch(path: Path):
    tree = parse_sexpr(path.read_text(encoding="utf-8"))
    syms = {}
    for snode in find_children(tree, "symbol"):
        props = {}
        for p in find_children(snode, "property"):
            props[p[1]] = p[2]
        ref = props.get("Reference", "")
        if ref and not ref.startswith("#FLG"):
            syms[ref] = (props.get("Value", ""), props.get("Footprint", ""), props.get("LCSC", ""))
    return tree, syms


# ---------------------------------------------------------------------------
# Checks
# ---------------------------------------------------------------------------
def run_checks() -> Tuple[bool, Dict[str, Any]]:
    nets, fps, segs, vias, bbox, edge_segs, texts, has_bcu_gnd_zone = load_pcb(ROOT / "DualRS485.kicad_pcb")
    sch_tree, sch_syms = load_sch(ROOT / "DualRS485.kicad_sch")

    errors: List[str] = []
    warnings: List[str] = []

    # 1. Schematic <-> PCB parity
    pcb_syms = {fp.ref: (fp.value, fp.fp_name, fp.lcsc) for fp in fps}
    for ref in sorted(set(sch_syms) | set(pcb_syms)):
        if ref not in sch_syms:
            errors.append(f"PARITY: {ref} on PCB but missing in schematic")
        elif ref not in pcb_syms:
            errors.append(f"PARITY: {ref} in schematic but missing on PCB")
        else:
            sv, sf, sl = sch_syms[ref]
            pv, pf, pl = pcb_syms[ref]
            if (sv, sf, sl) != (pv, pf, pl):
                errors.append(f"PARITY: {ref} mismatch SCH={(sv, sf, sl)} vs PCB={(pv, pf, pl)}")

    # 2. Connectivity (Union-Find per net)
    # Build nodes: pads, seg endpoints, vias. Treat B.Cu GND zone as a single global node for GND.
    all_pads = [p for fp in fps for p in fp.pads if p.net_id > 0]
    nets_with_pads = defaultdict(list)
    for p in all_pads:
        nets_with_pads[p.net_id].append(p)

    unconnected: List[str] = []
    for nid, plist in sorted(nets_with_pads.items()):
        nname = nets.get(nid, str(nid))
        if len(plist) < 2:
            continue
        nsegs = [s for s in segs if s.net_id == nid]
        nvias = [v for v in vias if v.net_id == nid]

        # Nodes: 0..len(plist)-1 are pads; next are segments; next are vias; optional GND plane node
        parent = {}
        def find(a):
            while parent.get(a, a) != a:
                parent[a] = parent.get(parent[a], parent[a])
                a = parent[a]
            return a
        def union(a, b):
            ra, rb = find(a), find(b)
            if ra != rb:
                parent[ra] = rb

        for i in range(len(plist)):
            parent[("p", i)] = ("p", i)
        for i in range(len(nsegs)):
            parent[("s", i)] = ("s", i)
        for i in range(len(nvias)):
            parent[("v", i)] = ("v", i)
        if nname == "GND" and has_bcu_gnd_zone:
            parent[("z", 0)] = ("z", 0)
            for i, p in enumerate(plist):
                if p.on_layer("B.Cu"):
                    union(("p", i), ("z", 0))
            for i, v in enumerate(nvias):
                union(("v", i), ("z", 0))
            for i, s in enumerate(nsegs):
                if s.layer == "B.Cu":
                    union(("s", i), ("z", 0))

        # Connect pads to touching segments & vias
        for i, p in enumerate(plist):
            for j, s in enumerate(nsegs):
                if p.on_layer(s.layer) and pad_to_seg_clearance(p, s) <= 0.02:
                    union(("p", i), ("s", j))
            for j, v in enumerate(nvias):
                if pad_to_via_clearance(p, v) <= 0.02:
                    union(("p", i), ("v", j))

        # Connect intersecting segments on same layer
        for i in range(len(nsegs)):
            for j in range(i + 1, len(nsegs)):
                if nsegs[i].layer == nsegs[j].layer:
                    d = seg_to_seg_dist(
                        (nsegs[i].x1, nsegs[i].y1), (nsegs[i].x2, nsegs[i].y2),
                        (nsegs[j].x1, nsegs[j].y1), (nsegs[j].x2, nsegs[j].y2),
                    )
                    if d <= 0.5 * (nsegs[i].w + nsegs[j].w) + 0.02:
                        union(("s", i), ("s", j))

        # Connect segments to touching vias
        for i, s in enumerate(nsegs):
            for j, v in enumerate(nvias):
                if seg_to_via_clearance(s, v) <= 0.02:
                    union(("s", i), ("v", j))

        roots = {find(("p", i)) for i in range(len(plist))}
        if len(roots) > 1:
            comp_map = defaultdict(list)
            for i, p in enumerate(plist):
                comp_map[find(("p", i))].append(f"{p.ref}.{p.num}")
            unconnected.append(f"{nname}: {list(comp_map.values())}")
            errors.append(f"UNCONNECTED: {nname} split into {list(comp_map.values())}")

    # 3. Copper-to-copper clearance (>= 0.15 mm across different nets)
    min_clr = 0.15
    clr_violations: List[str] = []
    worst_clr = 999.0

    # Pad vs Pad
    copper_pads = [p for fp in fps for p in fp.pads if p.kind != "np_thru_hole"]
    for i in range(len(copper_pads)):
        for j in range(i + 1, len(copper_pads)):
            a, b = copper_pads[i], copper_pads[j]
            if a.net_id == b.net_id and a.net_id != 0:
                continue
            if a.net_id == 0 and b.net_id == 0 and a.ref == b.ref:
                # NC pins on same connector
                pass
            shared = any(a.on_layer(L) and b.on_layer(L) for L in ("F.Cu", "B.Cu"))
            if not shared:
                continue
            c = pad_to_pad_clearance(a, b)
            if c < worst_clr:
                worst_clr = c
            if c < min_clr - 1e-4:
                clr_violations.append(f"pad {a.ref}.{a.num}({a.net_name}) <-> {b.ref}.{b.num}({b.net_name}): {c:.3f} mm")

    # Pad vs Segment
    for p in copper_pads:
        for s in segs:
            if p.net_id == s.net_id and p.net_id != 0:
                continue
            if not p.on_layer(s.layer):
                continue
            c = pad_to_seg_clearance(p, s)
            if c < worst_clr:
                worst_clr = c
            if c < min_clr - 1e-4:
                clr_violations.append(f"pad {p.ref}.{p.num}({p.net_name}) <-> seg({s.net_name},{s.layer}): {c:.3f} mm")

    # Pad vs Via
    for p in copper_pads:
        for v in vias:
            if p.net_id == v.net_id and p.net_id != 0:
                continue
            c = pad_to_via_clearance(p, v)
            if c < worst_clr:
                worst_clr = c
            if c < min_clr - 1e-4:
                clr_violations.append(f"pad {p.ref}.{p.num}({p.net_name}) <-> via({v.net_name}@{v.x:.2f},{v.y:.2f}): {c:.3f} mm")

    # Segment vs Segment
    for i in range(len(segs)):
        for j in range(i + 1, len(segs)):
            a, b = segs[i], segs[j]
            if a.layer != b.layer or (a.net_id == b.net_id and a.net_id != 0):
                continue
            c = seg_to_seg_dist((a.x1, a.y1), (a.x2, a.y2), (b.x1, b.y1), (b.x2, b.y2)) - 0.5 * (a.w + b.w)
            if c < worst_clr:
                worst_clr = c
            if c < min_clr - 1e-4:
                clr_violations.append(f"seg({a.net_name},{a.layer}) <-> seg({b.net_name},{b.layer}): {c:.3f} mm")

    # Segment vs Via
    for s in segs:
        for v in vias:
            if s.net_id == v.net_id and s.net_id != 0:
                continue
            c = seg_to_via_clearance(s, v)
            if c < worst_clr:
                worst_clr = c
            if c < min_clr - 1e-4:
                clr_violations.append(f"seg({s.net_name},{s.layer}) <-> via({v.net_name}@{v.x:.2f},{v.y:.2f}): {c:.3f} mm")

    # Via vs Via
    for i in range(len(vias)):
        for j in range(i + 1, len(vias)):
            a, b = vias[i], vias[j]
            if a.net_id == b.net_id and a.net_id != 0:
                continue
            c = math.hypot(a.x - b.x, a.y - b.y) - 0.5 * (a.size + b.size)
            if c < worst_clr:
                worst_clr = c
            if c < min_clr - 1e-4:
                clr_violations.append(f"via({a.net_name}@{a.x:.2f},{a.y:.2f}) <-> via({b.net_name}@{b.x:.2f},{b.y:.2f}): {c:.3f} mm")

    for cv in clr_violations:
        errors.append(f"CLEARANCE: {cv}")

    # 4. Edge clearance & NPTH drill clearance
    bx0, by0, bx1, by1 = bbox
    for p in copper_pads:
        ax0, ay0, ax1, ay1 = p.aabb()
        edge_c = min(ax0 - bx0, ay0 - by0, bx1 - ax1, by1 - ay1)
        if edge_c < 0.30:
            # Intentional flush JST-SH mating face / MP pads on bottom edge
            if p.ref in ("J2", "J3") and p.num == "MP" and edge_c >= 0.0:
                warnings.append(f"EDGE: {p.ref}.{p.num} is {edge_c:.3f} mm from bottom edge (flush right-angle JST-SH)")
            else:
                errors.append(f"EDGE: {p.ref}.{p.num} clearance {edge_c:.3f} mm < 0.30 mm")

    npth = [p for fp in fps for p in fp.pads if p.kind == "np_thru_hole"]
    for h in npth:
        r = 0.5 * h.drill
        for p in copper_pads:
            c = pt_to_aabb_dist(h.wx, h.wy, p.aabb()) - r
            if c < 0.50:
                errors.append(f"DRILL: {p.ref}.{p.num} only {c:.3f} mm from NPTH {h.ref}")
        for s in segs:
            c = pt_to_seg_dist(h.wx, h.wy, s.x1, s.y1, s.x2, s.y2) - 0.5 * s.w - r
            if c < 0.50:
                errors.append(f"DRILL: seg({s.net_name}) only {c:.3f} mm from NPTH {h.ref}")
        for v in vias:
            c = math.hypot(h.wx - v.x, h.wy - v.y) - 0.5 * v.size - r
            if c < 0.50:
                errors.append(f"DRILL: via({v.net_name}) only {c:.3f} mm from NPTH {h.ref}")

    # 5. Courtyard non-overlap
    for i in range(len(fps)):
        for j in range(i + 1, len(fps)):
            a, b = fps[i], fps[j]
            if not a.crt_aabb or not b.crt_aabb:
                continue
            ovx = min(a.crt_aabb[2], b.crt_aabb[2]) - max(a.crt_aabb[0], b.crt_aabb[0])
            ovy = min(a.crt_aabb[3], b.crt_aabb[3]) - max(a.crt_aabb[1], b.crt_aabb[1])
            if ovx > 0.01 and ovy > 0.01:
                errors.append(f"COURTYARD: {a.ref} overlaps {b.ref} by {ovx:.2f} x {ovy:.2f} mm")

    # 6. Differential pair checks
    diff_info = {}
    for ch in (0, 1):
        na, nb = f"RS485_A{ch}", f"RS485_B{ch}"
        sa = [s for s in segs if s.net_name == na]
        sb = [s for s in segs if s.net_name == nb]
        for s in sa + sb:
            if s.layer != "F.Cu":
                errors.append(f"DIFFPAIR: {s.net_name} has segment on {s.layer} (must be F.Cu-only)")
        la = sum(math.hypot(s.x2 - s.x1, s.y2 - s.y1) for s in sa)
        lb = sum(math.hypot(s.x2 - s.x1, s.y2 - s.y1) for s in sb)
        skew = abs(la - lb)
        diff_info[f"CH{ch}"] = {"A_mm": round(la, 3), "B_mm": round(lb, 3), "skew_mm": round(skew, 3)}
        if skew >= 1.0:
            errors.append(f"DIFFPAIR: CH{ch} length mismatch {skew:.3f} mm >= 1.0 mm")
        # Check no B.Cu trace crosses under the diff pair bounding box (U pin 6/7 -> J pin 5/6)
        dx = 18.0 * ch
        corridor = (113.0 + dx, 116.0, 116.2 + dx, 131.2)
        for s in segs:
            if s.layer == "B.Cu":
                if seg_to_aabb_dist(s.x1, s.y1, s.x2, s.y2, corridor) <= 0.5 * s.w:
                    errors.append(f"GND_PLANE: B.Cu trace {s.net_name} crosses under CH{ch} diff pair corridor!")

    # 7. BOM & CPL parity
    smt_refs = {fp.ref for fp in fps if fp.is_smd and not fp.exclude_bom}
    bom_refs = set()
    with (ROOT / "production" / "bom_jlcpcb.csv").open(encoding="utf-8") as f:
        for row in csv.DictReader(f):
            if not row["LCSC Part #"].startswith("C"):
                errors.append(f"BOM: invalid LCSC part for {row['Designator']}: {row['LCSC Part #']!r}")
            for r in row["Designator"].split(","):
                bom_refs.add(r.strip())
    cpl_refs = set()
    with (ROOT / "production" / "cpl_jlcpcb.csv").open(encoding="utf-8") as f:
        for row in csv.DictReader(f):
            cpl_refs.add(row["Designator"].strip())
    if bom_refs != smt_refs:
        errors.append(f"BOM: mismatch vs SMT footprints: extra={bom_refs - smt_refs} missing={smt_refs - bom_refs}")
    if cpl_refs != smt_refs:
        errors.append(f"CPL: mismatch vs SMT footprints: extra={cpl_refs - smt_refs} missing={smt_refs - cpl_refs}")

    # Render PNGs
    PREVIEW_DIR.mkdir(parents=True, exist_ok=True)
    render_pcb(fps, segs, vias, bbox, texts, PREVIEW_DIR / "preview_pcb_top_bottom.png")
    render_schematic(sch_tree, PREVIEW_DIR / "preview_schematic.png")

    summary = {
        "footprints": len(fps),
        "smt_parts": len(smt_refs),
        "segments": len(segs),
        "vias": len(vias),
        "board_mm": (round(bx1 - bx0, 2), round(by1 - by0, 2)),
        "min_copper_clearance_mm": round(worst_clr, 3),
        "diff_pairs": diff_info,
        "unconnected": unconnected,
        "errors": errors,
        "warnings": warnings,
    }
    return len(errors) == 0, summary


# ---------------------------------------------------------------------------
# Renderers
# ---------------------------------------------------------------------------
def render_pcb(fps: List[Footprint], segs: List[Seg], vias: List[Via],
               bbox: Tuple[float, float, float, float], texts, out_path: Path) -> None:
    bx0, by0, bx1, by1 = bbox
    fig, axes = plt.subplots(1, 2, figsize=(16, 7.2), facecolor="#11161d")
    fig.subplots_adjust(left=0.04, right=0.96, top=0.88, bottom=0.06, wspace=0.10)

    for ax, mode, title in [
        (axes[0], "top", "Top Side — F.Cu + Silkscreen + Courtyards (46 × 36 mm)"),
        (axes[1], "bottom", "Bottom Side — B.Cu Tracks + Solid GND Pour (Mirrored View)"),
    ]:
        ax.set_facecolor("#161d26")
        ax.set_title(title, color="#e6edf3", fontsize=12, fontweight="bold", pad=10)
        # FR-4 board background
        board_color = "#1f5a38" if mode == "top" else "#164830"
        ax.add_patch(patches.FancyBboxPatch(
            (bx0, by0), bx1 - bx0, by1 - by0,
            boxstyle="round,pad=0,rounding_size=1.5",
            facecolor=board_color, edgecolor="#f0c674", linewidth=1.6, zorder=1
        ))

        if mode == "bottom":
            # Subtle GND pour hatch indicator
            ax.add_patch(patches.Rectangle(
                (bx0 + 0.4, by0 + 0.4), bx1 - bx0 - 0.8, by1 - by0 - 0.8,
                facecolor="#1b6b8f", alpha=0.35, edgecolor="#4fb0dc",
                linewidth=0.8, linestyle="--", zorder=2
            ))
            # Diff-pair keepout overlay (confirm no B.Cu crossing)
            for ch in (0, 1):
                dx = 18.0 * ch
                ax.add_patch(patches.Rectangle(
                    (113.0 + dx, 116.0), 3.2, 15.2,
                    facecolor="none", edgecolor="#7ee787", linewidth=1.0,
                    linestyle=":", zorder=3
                ))
                ax.text(114.6 + dx, 123.6, f"CH{ch}\nSolid\nGND", color="#7ee787",
                        fontsize=6.5, ha="center", va="center", zorder=4)

        # Tracks
        for s in segs:
            if mode == "top" and s.layer == "F.Cu":
                col = "#e05a47"
                if "RS485_A" in s.net_name:
                    col = "#ffaa33"
                elif "RS485_B" in s.net_name:
                    col = "#ffd54f"
                elif s.net_name in ("+5V", "+5V_ENC0", "+5V_ENC1"):
                    col = "#ff6b9d"
                elif s.net_name == "+3V3":
                    col = "#64b5f6"
                elif s.net_name == "GND":
                    col = "#4dd0e1"
                ax.plot([s.x1, s.x2], [s.y1, s.y2], color=col, linewidth=s.w * 11,
                        solid_capstyle="round", zorder=5, alpha=0.95)
            elif mode == "bottom" and s.layer == "B.Cu":
                col = "#ff6b9d" if "+5V" in s.net_name else "#64b5f6"
                ax.plot([s.x1, s.x2], [s.y1, s.y2], color=col, linewidth=s.w * 11,
                        solid_capstyle="round", zorder=5)

        # Pads
        for fp in fps:
            if mode == "top" and fp.crt_aabb:
                x0, y0, x1, y1 = fp.crt_aabb
                ax.add_patch(patches.Rectangle(
                    (x0, y0), x1 - x0, y1 - y0,
                    facecolor="none", edgecolor="#9e9e9e", linewidth=0.5, linestyle="--", alpha=0.65, zorder=4
                ))
            for p in fp.pads:
                if p.kind == "np_thru_hole":
                    ax.add_patch(patches.Circle((p.wx, p.wy), p.drill * 0.5,
                                                facecolor="#11161d", edgecolor="#f0c674", linewidth=1.0, zorder=7))
                    continue
                show = (mode == "top" and p.on_layer("F.Cu")) or (mode == "bottom" and p.on_layer("B.Cu"))
                if not show:
                    continue
                ax0, ay0, ax1, ay1 = p.aabb()
                if p.shape == "circle":
                    ax.add_patch(patches.Circle((p.wx, p.wy), p.w * 0.5,
                                                facecolor="#d4af37", edgecolor="#8b6f1a", linewidth=0.5, zorder=6))
                else:
                    ax.add_patch(patches.Rectangle((ax0, ay0), ax1 - ax0, ay1 - ay0,
                                                   facecolor="#d4af37", edgecolor="#8b6f1a", linewidth=0.5, zorder=6))
                if p.drill > 0:
                    ax.add_patch(patches.Circle((p.wx, p.wy), p.drill * 0.5,
                                                facecolor="#11161d", edgecolor="none", zorder=7))

            if mode == "top":
                for x1, y1, x2, y2 in fp.silk_lines:
                    ax.plot([x1, x2], [y1, y2], color="#ffffff", linewidth=0.9, alpha=0.85, zorder=8)
                for cx, cy, r, solid in fp.silk_circles:
                    ax.add_patch(patches.Circle(
                        (cx, cy), r,
                        facecolor="#ffffff" if solid else "none",
                        edgecolor="#ffffff", linewidth=0.8, alpha=0.9, zorder=8
                    ))
                if fp.ref and not fp.ref.startswith("H") and not fp.ref.startswith("TP"):
                    ax.text(fp.x, fp.y, fp.ref, color="#ffffff", fontsize=6.0,
                            ha="center", va="center", fontweight="bold",
                            bbox=dict(boxstyle="round,pad=0.08", facecolor="#1f5a38", edgecolor="none", alpha=0.72),
                            zorder=10)

        # Vias
        for v in vias:
            ax.add_patch(patches.Circle((v.x, v.y), v.size * 0.5,
                                        facecolor="#c0c8d0", edgecolor="#505860", linewidth=0.5, zorder=9))
            ax.add_patch(patches.Circle((v.x, v.y), v.drill * 0.5,
                                        facecolor="#11161d", edgecolor="none", zorder=10))

        # Silkscreen texts
        for txt, tx, ty, layer, sz in texts:
            if mode == "top" and layer == "F.SilkS":
                ax.text(tx, ty, txt, color="#f0f6fc", fontsize=max(5.0, sz * 8.2),
                        ha="center", va="center", zorder=11)
            elif mode == "bottom" and layer == "B.SilkS":
                ax.text(tx, ty, txt, color="#d0e8f2", fontsize=max(5.5, sz * 8.5),
                        ha="center", va="center", zorder=11)

        ax.set_xlim(bx0 - 2.0, bx1 + 2.0)
        ax.set_ylim(by1 + 2.0, by0 - 2.0)  # KiCad Y-down!
        ax.set_aspect("equal")
        ax.tick_params(colors="#8b949e", labelsize=7.5)
        ax.set_xlabel("X (mm)", color="#8b949e", fontsize=8)
        ax.set_ylabel("Y (mm, KiCad Y-down)", color="#8b949e", fontsize=8)

    # Legend
    legend_items = [
        patches.Patch(color="#ffaa33", label="RS485 A (DATA+)"),
        patches.Patch(color="#ffd54f", label="RS485 B (DATA-)"),
        patches.Patch(color="#ff6b9d", label="+5V / +5V_ENCx"),
        patches.Patch(color="#64b5f6", label="+3V3"),
        patches.Patch(color="#4dd0e1", label="GND traces / B.Cu pour"),
        patches.Patch(color="#e05a47", label="Logic (TX/RX/DIR/SHLD)"),
        patches.Patch(color="#d4af37", label="Copper pads"),
    ]
    fig.legend(handles=legend_items, loc="upper center", ncol=7, frameon=False,
               labelcolor="#e6edf3", fontsize=8.5, bbox_to_anchor=(0.5, 0.965))
    fig.savefig(out_path, dpi=200, facecolor="#11161d")
    plt.close(fig)


def render_schematic(sch_tree: list, out_path: Path) -> None:
    fig, ax = plt.subplots(figsize=(16, 10), facecolor="#fffdf7")
    ax.set_facecolor("#fffdf7")
    ax.set_title("DDM Dual RS-485 Transceiver — KiCad 8 Schematic Preview", fontsize=14, fontweight="bold", color="#1b2a4a", pad=12)

    # Wires
    segs = []
    for w in find_children(sch_tree, "wire"):
        pts = find_child(w, "pts")
        xys = find_children(pts, "xy")
        segs.append([(float(xys[0][1]), float(xys[0][2])), (float(xys[1][1]), float(xys[1][2]))])
    ax.add_collection(LineCollection(segs, colors="#0b6e4f", linewidths=1.3, zorder=2))

    # Junctions
    for j in find_children(sch_tree, "junction"):
        at = find_child(j, "at")
        ax.add_patch(patches.Circle((float(at[1]), float(at[2])), 0.75, color="#0b6e4f", zorder=4))

    # Symbol boxes (compact visual representation from lib_id)
    box_dims = {
        "Custom:Host_1x10": (12.7, 27.94, "#fef3c7"),
        "Custom:THVD1450DR": (15.24, 15.24, "#dbeafe"),
        "Custom:SM712": (7.62, 7.62, "#fee2e2"),
        "Custom:AR49_JST_SH_8P": (12.7, 22.86, "#e0e7ff"),
        "Device:R": (2.03, 5.08, "#ffffff"),
        "Device:C": (4.0, 2.0, "#ffffff"),
        "Device:Polyfuse": (2.03, 5.08, "#fef9c3"),
        "Device:LED": (3.0, 3.0, "#fecaca"),
        "Connector:TestPoint": (2.5, 2.5, "#e5e7eb"),
        "Mechanical:MountingHole": (3.0, 3.0, "#f3f4f6"),
    }
    for s in find_children(sch_tree, "symbol"):
        lib_id = find_child(s, "lib_id")[1]
        at = find_child(s, "at")
        sx, sy = float(at[1]), float(at[2])
        rot = float(at[3]) if len(at) > 3 else 0.0
        bw, bh, col = box_dims.get(lib_id, (4.0, 4.0, "#ffffff"))
        if abs(rot % 180.0 - 90.0) < 1.0:
            bw, bh = bh, bw
        props = {p[1]: p[2] for p in find_children(s, "property")}
        ref, val = props.get("Reference", ""), props.get("Value", "")
        if lib_id == "Mechanical:MountingHole":
            ax.add_patch(patches.Circle((sx, sy), 1.8, facecolor=col, edgecolor="#374151", linewidth=1.2, zorder=3))
            ax.text(sx, sy - 3.0, ref, ha="center", va="center", fontsize=6.5, fontweight="bold", color="#111827", zorder=5)
        elif lib_id == "Connector:TestPoint":
            ax.add_patch(patches.Circle((sx, sy), 1.4, facecolor=col, edgecolor="#7f1d1d", linewidth=1.2, zorder=3))
            ax.text(sx + 2.8, sy, f"{ref} ({val})", ha="left", va="center", fontsize=5.8, fontweight="bold", color="#111827", zorder=5)
        else:
            ax.add_patch(patches.Rectangle((sx - bw / 2, sy - bh / 2), bw, bh,
                                           facecolor=col, edgecolor="#7f1d1d", linewidth=1.3, zorder=3))
            if bw >= 7.0:
                ax.text(sx, sy - 1.0, ref, ha="center", va="center", fontsize=7.5, fontweight="bold", color="#111827", zorder=5)
                ax.text(sx, sy + 1.5, val, ha="center", va="center", fontsize=5.8, color="#374151", zorder=5)
            else:
                ax.text(sx + bw / 2 + 0.8, sy - 0.9, ref, ha="left", va="center", fontsize=6.2, fontweight="bold", color="#111827", zorder=5)
                ax.text(sx + bw / 2 + 0.8, sy + 1.2, val, ha="left", va="center", fontsize=5.4, color="#374151", zorder=5)

    # Labels (local + global)
    for lbl in find_children(sch_tree, "label") + find_children(sch_tree, "global_label"):
        txt = lbl[1]
        at = find_child(lbl, "at")
        lx, ly = float(at[1]), float(at[2])
        ax.text(lx, ly - 0.6, txt, fontsize=5.8, color="#1d4ed8", ha="center", va="bottom",
                fontweight="bold", zorder=6)

    # Section headings
    for t in find_children(sch_tree, "text"):
        txt = t[1]
        at = find_child(t, "at")
        ax.text(float(at[1]), float(at[2]), txt, fontsize=8.5, fontweight="bold", color="#1e3a8a", zorder=6)

    ax.set_xlim(18, 305)
    ax.set_ylim(200, 35)  # KiCad schematic Y-down!
    ax.set_aspect("equal")
    ax.grid(True, linestyle=":", linewidth=0.4, color="#cbd5e1")
    ax.tick_params(colors="#64748b", labelsize=7)
    fig.savefig(out_path, dpi=180, facecolor="#fffdf7", bbox_inches="tight")
    plt.close(fig)


def main() -> int:
    ok, summary = run_checks()
    print("=== DualRS485 Verification Report ===")
    print(f"  Board size:            {summary['board_mm'][0]} x {summary['board_mm'][1]} mm")
    print(f"  Footprints:            {summary['footprints']} ({summary['smt_parts']} SMT BOM/CPL)")
    print(f"  Segments / Vias:       {summary['segments']} / {summary['vias']}")
    print(f"  Min copper clearance:  {summary['min_copper_clearance_mm']} mm (limit >= 0.150 mm)")
    for ch, d in summary["diff_pairs"].items():
        print(f"  Diff pair {ch}:         A={d['A_mm']} mm, B={d['B_mm']} mm, skew={d['skew_mm']} mm (limit < 1.000 mm)")
    if summary["warnings"]:
        print(f"  Warnings ({len(summary['warnings'])}):")
        for w in summary["warnings"]:
            print(f"    - {w}")
    if summary["errors"]:
        print(f"  ERRORS ({len(summary['errors'])}):")
        for e in summary["errors"]:
            print(f"    ! {e}")
        return 1
    print("  RESULT: ALL LOCAL CHECKS PASSED (0 errors)")
    print(f"  Previews: {PREVIEW_DIR / 'preview_pcb_top_bottom.png'}")
    print(f"            {PREVIEW_DIR / 'preview_schematic.png'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
