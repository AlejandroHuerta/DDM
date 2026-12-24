"""Saves each axis' results and writes the files the mount firmware needs."""
import json
import os
import threading

from steps import NEEDS, STEPS, now

AXES = {"ra": "RA (axis 1, motor M0)", "dec": "Dec (axis 2, motor M1)"}
FOR_EXPORT = ["details", "resist", "spin", "align"]


class Store:
    def __init__(self, folder):
        self.folder = folder
        self.lock = threading.RLock()
        os.makedirs(folder, exist_ok=True)
        self.axes = {}
        for a in AXES:
            try:
                with open(self._path(a)) as f:
                    self.axes[a] = json.load(f)
            except FileNotFoundError:
                self.axes[a] = {"axis": a, "steps": {}}
            self._drop_outdated(a)

    def _drop_outdated(self, a):
        """Results from before a step they now depend on existed don't count."""
        steps = self.axes[a]["steps"]
        for s, *_ in STEPS:
            if s in steps and any(steps.get(n, {}).get("status") not in ("passed", "skipped") for n in NEEDS.get(s, [])):
                self.axes[a].setdefault("outdated", {})[s] = steps.pop(s)

    def _path(self, a):
        return os.path.join(self.folder, a + ".json")

    def _write(self, path, text):
        tmp = path + ".tmp"
        with open(tmp, "w") as f:
            f.write(text)
        os.replace(tmp, path)

    def axis(self, a):
        return self.axes[a]

    def data(self, a, step):
        s = self.axes[a]["steps"].get(step)
        return s["data"] if s and s["status"] == "passed" else None

    def set_step(self, a, step, status, data, note):
        with self.lock:
            old = self.axes[a]["steps"].get(step)
            entry = {"status": status, "at": now(), "data": data, "note": note}
            # A failed repeat does not throw away a result that was good.
            if status in ("failed", "stopped") and old and old["status"] == "passed":
                entry = dict(old, last_try={"status": status, "at": entry["at"], "note": note})
            self.axes[a]["steps"][step] = entry
            self._write(self._path(a), json.dumps(self.axes[a], indent=1))

    def clear_step(self, a, step):
        with self.lock:
            self.axes[a]["steps"].pop(step, None)
            self._write(self._path(a), json.dumps(self.axes[a], indent=1))

    def missing(self, a):
        titles = {s[0]: s[1] for s in STEPS}
        return [titles[s] for s in FOR_EXPORT if not self.data(a, s)]

    def export(self):
        with self.lock:
            ready = [a for a in AXES if not self.missing(a)]
            files = {
                "mount_axes.h": header(self, ready),
                "mount_calibration.json": json.dumps({"made": now(), "axes": {a: summary(self, a) for a in ready}}, indent=1),
                "mount_report.md": report(self, ready),
            }
            for name, text in files.items():
                self._write(os.path.join(self.folder, name), text)
            return ready, files


def summary(store, a):
    d = {s: store.data(a, s) for s, *_ in STEPS}
    det, res, spin, al = d["details"], d["resist"], d["spin"], d["align"]
    amps = max(spin["amps"], al["amps"])
    out = {
        "name": AXES[a], "motor": det["motor"], "pole_pairs": det["pole_pairs"], "kv": det["kv"], "supply": det["supply"],
        "resistance_ohm": res["ohm"], "inductance_uh": res["uh"], "torque_nm_per_a": round(8.27 / det["kv"], 4),
        "sensor_direction": al["dir"], "zero_electric_angle": al["zero"], "drive_current": amps,
        "encoder_bits": (d["encoder"] or {}).get("bits", 24),
        "encoder_calibration": {s: store.axis(a)["steps"].get(s, {}).get("status", "not done") for s in ("encal", "save", "restart")},
        "steps_per_degree": round(2 ** (d["encoder"] or {}).get("bits", 24) / 360, 3),
    }
    if d["track"]:
        out["tracking"] = {k: d["track"][k] for k in ("hold_rms", "rms", "mean", "worst", "iq_lo", "iq_hi")}
        out["gains"] = d["track"]["gains"]
    if d["map"]:
        out["map"] = d["map"]
    return out


def header(store, ready):
    o = ["// Written by the DDM calibrator GUI on " + now() + ". Do not edit; export it again.",
         "// Each zero angle and direction only fits the motor wires on the same outputs",
         "// (A, B, C) as during calibration, and the encoder as mounted then.",
         "#pragma once", "#include <SimpleFOC.h>", "",
         "struct MountAxis {",
         "  const char* name;", "  int   pole_pairs;", "  float phase_resistance;     // ohm, including the FETs",
         "  float phase_inductance;     // H, 0 = not measured", "  float kv;                   // rpm/V, from the listing",
         "  Direction sensor_direction;", "  float zero_electric_angle;", "  float drive_current;        // A, turned a bare shaft",
         "  int   encoder_bits;",
         "  float cur_p, cur_i, cur_tf; // current loop [V/A]", "  float vel_p, vel_i, vel_tf; // speed loop [A per rad/s]",
         "  float angle_p;              // position loop [1/s]", "};", ""]
    for a in AXES:
        if a not in ready:
            o += [f"// {AXES[a]}: not finished. Missing: " + ", ".join(store.missing(a)), ""]
            continue
        s = summary(store, a)
        g = s.get("gains")
        def f(v):
            t = f"{v:.7g}"
            return (t if "." in t or "e" in t else t + ".0") + "f"
        gains = [f(g[k]) for k in ("cur_p", "cur_i", "cur_tf", "vel_p", "vel_i", "vel_tf", "angle_p")] if g else ["0.0f"] * 7
        o += [f"#define MOUNT_HAS_{a.upper()} 1",      # DualAxis drives only these
              f"constexpr MountAxis AXIS_{a.upper()} = {{",
              f"  \"{a.upper()}\", {s['pole_pairs']}, {f(s['resistance_ohm'])}, {f((s['inductance_uh'] or 0) * 1e-6)}, {f(s['kv'])},",
              f"  Direction::{s['sensor_direction']}, {f(s['zero_electric_angle'])}, {f(s['drive_current'])}, {s['encoder_bits']},",
              "  " + ", ".join(gains[:3]) + ",", "  " + ", ".join(gains[3:6]) + ", " + gains[6] + ("" if g else "  // not tested"), "};", ""]
    o += PINS.splitlines()
    return "\n".join(o) + "\n"


PINS = """// Dual board pins, from the ODrive v3.6 schematic.
//            M0 (RA)          M1 (Dec)
// PWM high   PA8 PA9 PA10     PC6 PC7 PC8      A B C
// PWM low    PB13 PB14 PB15   PA7 PB0 PB1      A B C
// Current    B PC0, C PC1     B PC3, C PC2     phase A = -(B + C)
// Encoder    TX PA2, RX PA3   TX PB6, RX PB7   as in your DUO sketch
// Shared     EN_GATE PB12, nFAULT PD2, SPI PC10 PC11 PC12, supply sense PA6
constexpr float MOUNT_SHUNT_OHMS = 0.0005f;
constexpr float MOUNT_SHUNT_GAIN = 80.0f;   // only after setting the DRV8301 over SPI; its power-up gain is 10
"""


def report(store, ready):
    o = ["# DDM mount calibration", "", "Made " + now() + ".", ""]
    for a in AXES:
        o += [f"## {AXES[a]}", ""]
        if a not in ready:
            o += ["Not finished. Still missing: " + ", ".join(store.missing(a)) + ".", ""]
            continue
        s = summary(store, a)
        r = s["resistance_ohm"]
        amps_at_2v = max(0.0, (2 - 0.5) / r)
        rows = [("Motor", s["motor"] or "not given"), ("Pole pairs", s["pole_pairs"]), ("KV (listed)", f"{s['kv']:g} rpm/V"),
                ("Resistance per phase", f"{r:.4f} ohm"),
                ("Inductance per phase", f"{s['inductance_uh']:.0f} uH" if s["inductance_uh"] else "not measured"),
                ("Torque, from KV", f"about {s['torque_nm_per_a']:.3f} Nm per amp"),
                ("Encoder direction", s["sensor_direction"]), ("Zero electrical angle", f"{s['zero_electric_angle']:.6f} rad"),
                ("Current to turn a bare shaft open loop", f"{s['drive_current']:g} A"),
                ("Encoder calibration", ", ".join(f"{t}: {s['encoder_calibration'][k]}" for k, t in (("encal", "run"), ("save", "saved"), ("restart", "checked after restart")))),
                ("OnStepX AXISn_STEPS_PER_DEGREE", s["steps_per_degree"])]
        if "tracking" in s:
            t = s["tracking"]
            rows += [("Holding still", f"{t['hold_rms']:.2f} arcsec rms"), ("Star tracking, 60 s", f"{t['rms']:.2f} arcsec rms, worst {abs(t['worst']):.1f}")]
        if "map" in s:
            m = s["map"]
            rows += [("Friction", f"about {m['friction']} A"), ("Magnet pull", f"+/-{m['pull']} A"), ("Most current needed in a 5 degree section", f"{m['peak']} A")]
        o += ["| | |", "|---|---|"] + [f"| {k} | {v} |" for k, v in rows] + [""]
        o += [f"Drive this motor by current, not voltage: 2 V at standstill would push roughly {amps_at_2v:.0f} A through it. Set `voltage_sensor_align` accordingly.", ""]
    o += ["## Using this on the dual board", "",
          "- `mount_axes.h` holds the same values as C++ constants.",
          "- Connect each motor's wires to the same letters (A, B, C) as during calibration. Swapping two wires, or moving the motor or encoder, means running the alignment again.",
          "- The gains were tuned with a bare shaft. Retune with the telescope on the mount.",
          "- These results compare the motor with its own encoder. Only a star test shows the real pointing error.", ""]
    return "\n".join(o)
