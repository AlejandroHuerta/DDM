"""The calibration steps, in order, and what each one checks."""
import datetime
import math
import threading
import time

from board import BoardError, FIRMWARE_VERSION, Stopped

SIDEREAL = 15.041           # arcsec/s
SPIN_RPM = 90
CURRENT_STEPS = (4, 6, 8, 10)
MOVE_RATE = 21600           # arcsec/s, 1 rpm
# Speed loop P, I, filter and position P, softest first.
GAINS = [(1.5, 34, 0.001, 45), (2, 60, 0.001, 60), (3, 135, 0.001, 90), (4, 240, 0.001, 100), (6, 300, 0.001, 100), (8, 300, 0.001, 100)]
MARGIN = 1.5                # keep P this far below the first gain that vibrates

# id, title, moves the motor, what it does, what to do first
STEPS = [
    ("details", "Motor details", False,
     "Describe this axis. The magnet count sets the pole pairs, so count the magnets on the rotor rather than trusting the listing.",
     ""),
    ("encoder", "Encoder link", False,
     "Reads the encoder a few hundred times with the motor off and checks for lost, damaged or flagged readings.",
     "Leave the shaft still."),
    ("turn", "Hand turn", False,
     "Follows the encoder while you turn the shaft by hand, to show it tracks smoothly with no jumps.",
     "The motor is off. After pressing Start, turn the shaft slowly at least half a turn."),
    ("sense", "Current sensors and shutoff", False,
     "Zeroes the current sensors and triggers the over-current shutoff on purpose, to prove it cuts the motor off.",
     "Leave the shaft still. The motor is not driven."),
    ("resist", "Resistance and inductance", True,
     "Pushes 1, 2 and 3 A through the motor for a few seconds and measures the voltage it needs.",
     "Connect all three motor wires and label them A, B and C. The shaft may jump slightly."),
    ("spin", "Drive current", True,
     "Spins at 90 rpm with 4 A, then 6, 8 and 10 A if needed, and keeps the lowest current that turns the motor properly.",
     "Clamp the motor, with nothing on the shaft."),
    ("encal", "Encoder self-calibration", True,
     "Spins at 90 rpm while the encoder calibrates itself. It retries up to 10 times, so this can take three minutes.",
     "Clamp the motor, with nothing on the shaft."),
    ("save", "Save to the encoder", False,
     "Writes the new calibration to the encoder's permanent memory, so it survives a power-off.",
     "This overwrites the calibration stored in the encoder now, and that cannot be undone."),
    ("restart", "Restart check", True,
     "Checks after a restart that the calibration was kept: repeats the sensor and resistance checks, then spins at 90 rpm looking for encoder error flags.",
     "Switch the DC supply off, wait 10 seconds and switch it on again. Then press Start."),
    ("align", "Motor alignment", True,
     "Turns the motor slowly, one turn each way, twice, then repeats it all to confirm. This finds how the encoder lines up with the motor.",
     "Clamp the motor, with nothing on the shaft. This takes about two and a half minutes."),
    ("tune", "Control gains", True,
     "Turns at 1 rpm for a few seconds with stiffer and stiffer control, until the motor starts to vibrate or the list ends. It then steps back to a gain with room to spare.",
     "Clamp the motor, with nothing on the shaft. Expect a short buzz at the limit: the board cuts it off within about half a second."),
    ("track", "Hold and star tracking", True,
     "Holds still for 10 seconds, then tracks at star speed for 60 seconds, using the encoder to steer.",
     "Stay clear of the shaft. It barely moves."),
    ("map", "Full-turn map", True,
     "Turns once each way at 1 rpm and records the current needed every 5 degrees, to show friction and magnet pull.",
     "Clamp the motor, with nothing on the shaft. This takes about two minutes."),
]
STEP_IDS = [s[0] for s in STEPS]
# Steps that must have passed (or been skipped) first.
NEEDS = {
    "encoder": ["details"], "turn": ["encoder"], "sense": ["details"], "resist": ["sense", "encoder"],
    "spin": ["resist", "turn"], "encal": ["spin"], "save": ["encal"], "restart": ["save"],
    "align": ["restart"], "tune": ["align"], "track": ["tune"], "map": ["tune"],
}
SKIPPABLE = {"turn", "encal", "save", "restart", "map"}
# Redoing a step makes these out of date.
CLEARS = {
    "details": ["resist", "spin", "align", "tune", "track", "map"],
    "resist": [], "spin": [], "encal": ["save", "restart", "align", "tune", "track", "map"],
    "save": ["restart"], "align": ["tune", "track", "map"], "tune": ["track", "map"],
}


def now():
    return datetime.datetime.now().isoformat(timespec="seconds")


class Runner:
    """Runs one step at a time on a worker thread."""

    def __init__(self, board, store):
        self.board = board
        self.store = store
        self.lock = threading.Lock()
        self.running = None           # (axis, step)
        self.progress = ""
        self.live = {}                # latest readings for the page
        self.board_info = None

    # -- control ----------------------------------------------------------
    def start(self, axis, step, params):
        with self.lock:
            if self.running:
                raise BoardError("Another step is still running.")
            if step not in STEP_IDS:
                raise BoardError("Unknown step.")
            done = self.store.axis(axis)["steps"]
            titles = {s[0]: s[1] for s in STEPS}
            missing = [titles[n] for n in NEEDS.get(step, []) if done.get(n, {}).get("status") not in ("passed", "skipped")]
            if missing:
                raise BoardError("Do this first: " + ", ".join(missing) + ".")
            if step == "save" and not params.get("confirm"):
                raise BoardError("Saving needs your confirmation.")
            if step == "save" and done["encal"]["status"] != "passed":
                raise BoardError("There is no new calibration to save.")
            self.running = (axis, step)
            self.progress = "Starting"
            self.live = {"series": []}
            self.board.stop_flag.clear()
        threading.Thread(target=self._run, args=(axis, step, params), daemon=True).start()

    def stop(self):
        """Always sends the stop command, whether or not a step is running."""
        self.board.stop_flag.set()
        self.board.send("X")

    def skip(self, axis, step):
        with self.lock:
            if self.running:
                raise BoardError("A step is still running.")
            if step not in SKIPPABLE:
                raise BoardError("This step cannot be skipped.")
            self.store.set_step(axis, step, "skipped", {}, "Skipped by you.")

    def _run(self, axis, step, params):
        try:
            data, note = getattr(self, "do_" + step)(axis, params)
            for later in CLEARS.get(step, []):
                self.store.clear_step(axis, later)
            self.store.set_step(axis, step, "passed", data, note)
        except BoardError as e:
            self._safe_stop()
            self.store.set_step(axis, step, "stopped" if isinstance(e, Stopped) else "failed", {}, str(e))
        except Exception as e:  # a bug here must still switch the motor off
            self._safe_stop()
            self.store.set_step(axis, step, "failed", {}, f"Internal error: {e!r}")
        finally:
            with self.lock:
                self.running = None
                self.progress = ""

    def _safe_stop(self):
        try:
            self.board.send("X")
        except BoardError:
            pass

    # -- shared pieces ----------------------------------------------------
    def _event(self, e):
        if e["t"] == "event":
            raise BoardError(f"The board stopped the motor: {e['what']}.")
        if e["t"] == "spin":
            self.live["spin"] = e
        if e["t"] == "motion":
            self.live["motion"] = e
            self.live["series"].append([e["s"], e["mean"], e["rms"], e["worst"], e["leg"]])
        if e["t"] == "cal_attempt":
            self.progress = f"Calibration attempt {e['n']} of {e['of']}"

    def _last_log(self):
        for line in reversed(self.board.log):
            if not line.startswith("["):
                return line
        return ""

    def _settle(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if self.board.stop_flag.wait(0.05):
                raise Stopped("Stopped.")

    def refresh(self):
        i = self.board.info()
        self.board_info = i
        return i

    def _firmware(self):
        i = self.refresh()
        if i["fw"] != FIRMWARE_VERSION:
            raise BoardError(f"The board runs firmware version {i['fw']}, but this program needs {FIRMWARE_VERSION}. Flash the current Calibrator sketch.")
        if i["busy"]:
            raise BoardError("The motor is still switched on. Press Stop, then try again.")
        return i

    def _setup(self, axis, drive=False):
        """Give the board this axis' settings; redo its safety checks if it restarted."""
        i = self._firmware()
        d = self.store.data(axis, "details")
        if i["pp"] != d["pole_pairs"] and not self.board.command(f"SP{d['pole_pairs']}", "S", 2):
            raise BoardError("The board refused the pole pairs.")
        if abs(i["supply"] - d["supply"]) > 0.01 and not self.board.command(f"SV{d['supply']:g}", "S", 2):
            raise BoardError("The board refused the supply voltage.")
        if drive:
            if not i["shutoff_ok"]:
                self._sense()
            if not i["current_ok"]:
                self._resist()
            amps = [d["amps"] for d in (self.store.data(axis, "spin"), self.store.data(axis, "align")) if d]
            if amps:
                self._amps(max(amps))
        return self.refresh()

    def _amps(self, a):
        if not self.board.command(f"IA{a:g}", "IA", 2):
            raise BoardError("The board refused the drive current.")

    def _collect(self, cmd, name, timeout):
        got = {}

        def on(e):
            self._event(e)
            got.setdefault(e["t"], []).append(e)
        ok = self.board.command(cmd, name, timeout, on)
        return ok, got

    def _sense(self):
        self.progress = "Checking the current sensors and shutoff"
        ok, got = self._collect("I", "I", 8)
        if not ok:
            raise BoardError("The current sensor check failed: " + self._last_log())
        return got["sense"][0]

    def _resist(self):
        self.progress = "Measuring resistance"
        ok, got = self._collect("IR", "IR", 15)
        if not ok:
            raise BoardError("The resistance test failed: " + self._last_log())
        return got["resist"][0]

    def _spin(self, seconds):
        """Open-loop spin; returns the readings after the first second."""
        rows = []
        limit = time.monotonic() + seconds + 10

        def on(e):
            self._event(e)
            if e["t"] == "spin":
                rows.append(e)

        def enough(e):
            return (e["t"] == "done" and e["cmd"] == "CT") or len(rows) >= seconds or time.monotonic() > limit
        e = self.board.ask(f"CR{SPIN_RPM}\nCT", enough, seconds + 15, on)
        if e["t"] == "done":
            raise BoardError("The spin stopped early: " + self._last_log())
        self.board.command("CA", "CT", 10, self._event)
        rows = rows[1:]
        n = len(rows)
        return {
            "rpm": round(sum(r["rpm"] for r in rows) / n, 2),
            "ripple": round(sum(r["ripple"] for r in rows) / n, 2),
            "flagged": sum(r["flagged"] for r in rows),
            "readings": sum(r["n"] for r in rows),
        }

    # -- steps ------------------------------------------------------------
    def do_details(self, axis, p):
        try:
            magnets, supply, kv = int(p["magnets"]), float(p["supply"]), float(p["kv"])
        except (KeyError, TypeError, ValueError):
            raise BoardError("Fill in the magnets, supply voltage and KV as numbers.")
        if not (2 <= magnets <= 120) or magnets % 2:
            raise BoardError("The magnet count must be an even number from 2 to 120.")
        if not 12 <= supply <= 30:
            raise BoardError("The supply must be between 12 and 30 V for this test.")
        if not 1 <= kv <= 5000:
            raise BoardError("KV must be between 1 and 5000.")
        d = {"motor": str(p.get("motor", ""))[:80], "magnets": magnets, "pole_pairs": magnets // 2, "supply": supply, "kv": kv}
        note = f"{magnets // 2} pole pairs."
        if self.board.connected:
            v = self._firmware().get("vbus")
            if v:
                d["measured_supply"] = v
                if abs(v - supply) > 0.1 * supply:
                    raise BoardError(f"The board measures {v:.1f} V on the supply, not {supply:g} V. Correct the number or the supply.")
                note += f" The board measures {v:.1f} V on the supply."
        return d, note

    def do_encoder(self, axis, p):
        i = self._setup(axis)
        first = self.board.encoder()
        start, positions, flags = first["bad"], [], 0
        n = 300
        for k in range(n):
            e = self.board.encoder()
            if e["ok"]:
                positions.append(e["pos"])
                flags += bool(e["sf"])
            self.live["encoder"] = e
            self.progress = f"Reading {k + 1} of {n}"
        bad = e["bad"] - start
        lost = n - len(positions)
        if lost > 3:
            raise BoardError(f"{lost} of {n} encoder readings failed. Check the encoder wiring: DATA+ goes to A (pin 6) and DATA− to B (pin 7) on the MAX485, and the encoder needs 5 V.")
        rel = [(x - positions[0] + 2**31) % 2**32 - 2**31 for x in positions]
        spread = (max(rel) - min(rel)) / 2**32 * 1296000
        if spread > 3600:
            raise BoardError("The position moved by more than a degree. Leave the shaft still and try again.")
        note = f"{n} readings, {lost} lost, steady to {spread:.1f} arcseconds."
        if flags:
            note += f" {flags} readings carried an error flag, which calibration should clear."
        return {"bits": i["bits"], "readings": n, "lost": lost, "bad": bad, "flagged": flags, "spread_arcsec": round(spread, 2)}, note

    def do_turn(self, axis, p):
        self._firmware()
        last = self.board.encoder()
        total = lo = hi = 0.0
        jumps = 0
        end = time.monotonic() + 60
        while time.monotonic() < end:
            e = self.board.encoder()
            if e["ok"] and last["ok"]:
                d = ((e["pos"] - last["pos"] + 2**31) % 2**32 - 2**31) / 2**32 * 360
                jumps += abs(d) > 30
                total += d
                lo, hi = min(lo, total), max(hi, total)
            if e["ok"]:
                last = e
            self.live["encoder"] = e
            self.progress = f"Turned {hi - lo:.0f}° of 180°"
            if jumps:
                raise BoardError("The position jumped by more than 30° at once. Turn more slowly; if it happens again, check the encoder mounting.")
            if hi - lo >= 180:
                return {"turned_deg": round(hi - lo, 1)}, "Followed half a turn with no jumps."
            self._settle(0.01)
        raise BoardError(f"Only {hi - lo:.0f}° of movement in a minute. Turn the shaft at least half a turn.")

    def do_sense(self, axis, p):
        self._setup(axis)
        s = self._sense()
        return s, f"Shutoff works. Sensor noise {s['noise']:.2f} A."

    def do_resist(self, axis, p):
        i = self._setup(axis)
        if not i["shutoff_ok"]:
            self._sense()
        r = self._resist()
        note = f"{r['ohm']:.3f} Ω per phase"
        note += f", {r['uh']:.0f} µH." if r["uh"] else ". Inductance could not be measured."
        return r, note

    def do_spin(self, axis, p):
        self._setup(axis, drive=True)
        for amps in CURRENT_STEPS:
            self._amps(amps)
            self.progress = f"Spinning at {amps} A"
            s = self._spin(5)
            if abs(abs(s["rpm"]) - SPIN_RPM) < 0.03 * SPIN_RPM and s["ripple"] < 30:
                s["amps"] = amps
                note = f"{amps} A turns it at {abs(s['rpm']):.1f} rpm with {s['ripple']:.1f}% ripple."
                if s["flagged"]:
                    note += " The encoder flags errors, so it needs calibrating."
                else:
                    note += " The encoder flags no errors, so if it was calibrated before you can skip the next three steps."
                return s, note
            self._settle(0.5)
        raise BoardError(f"The motor did not follow at {CURRENT_STEPS[-1]} A. Check that it turns freely and that all three wires are connected.")

    def do_encal(self, axis, p):
        self._setup(axis, drive=True)
        self.progress = "Getting up to speed"
        ok, got = self._collect(f"CR{SPIN_RPM}\nCS", "CS", 240)
        c = got.get("cal", [{}])[0]
        if not ok:
            raise BoardError("The encoder did not calibrate: " + self._last_log())
        return c, f"Succeeded on attempt {c['attempts']}. Not saved yet, so keep the power on."

    def do_save(self, axis, p):
        self._firmware()
        self.progress = "Writing to the encoder"
        if not self.board.command("CP", "CP", 5):
            raise BoardError("The encoder did not accept the save command.")
        return {}, "Saved. Now restart the board: DC supply off, wait 10 seconds, on again."

    def do_restart(self, axis, p):
        i = self._firmware()
        if i["shutoff_ok"] or i["current_ok"]:
            raise BoardError("The board has not restarted yet. Switch the DC supply off, wait 10 seconds, switch it on again, then press Start.")
        self._setup(axis, drive=True)
        self.progress = "Spinning to look for error flags"
        s = self._spin(8)
        if s["flagged"]:
            raise BoardError(f"The encoder flagged {s['flagged']} of {s['readings']} readings after the restart, so the calibration may not have been kept. Run the self-calibration again.")
        return s, f"No error flags in {s['readings']} readings after the restart."

    def do_align(self, axis, p):
        self._setup(axis, drive=True)
        amps = (self.store.data(axis, "spin") or {"amps": CURRENT_STEPS[0]})["amps"]
        runs = []
        while len(runs) < 2:
            self._amps(amps)
            self.progress = f"Alignment {len(runs) + 1} of 2 at {amps} A"
            ok, got = self._collect("F", "F", 100)
            if ok:
                runs.append(got["align"][0])
                continue
            follow = got.get("follow")
            weak = (follow and min(abs(follow[0]["fwd"]), abs(follow[0]["back"])) < 344) or (got.get("align") and got["align"][0]["lag"] >= 45)
            if weak and amps + 2 <= CURRENT_STEPS[-1]:
                amps += 2
                runs = []
                continue
            raise BoardError("The alignment failed: " + self._last_log())
        a, b = runs
        diff = (b["zero"] - a["zero"] + math.pi) % (2 * math.pi) - math.pi
        if a["dir"] != b["dir"] or abs(diff) > math.radians(2):
            raise BoardError(f"The two alignments disagree by {abs(math.degrees(diff)):.1f}° electrical. Check that the motor and encoder are fixed firmly.")
        zero = (a["zero"] + diff / 2) % (2 * math.pi)
        d = {"dir": a["dir"], "zero": round(zero, 6), "pp": round((a["pp"] + b["pp"]) / 2, 3), "lag": round((a["lag"] + b["lag"]) / 2, 2),
             "amps": amps, "board_zero": b["zero"], "repeat_deg": round(abs(math.degrees(diff)), 3)}
        return d, f"{d['dir']}, zero angle {d['zero']:.4f}. The two runs agree to {d['repeat_deg']:.2f}° electrical."

    def _aligned(self, axis):
        """The board must hold this axis' own alignment: with another one (the
        other axis was aligned since) the motor could run away."""
        i, a = self._setup(axis, drive=True), self.store.data(axis, "align")
        if not i["aligned"] or i["dir"] != a["dir"] or abs(i["zero"] - a["board_zero"]) > 1e-5:
            raise BoardError("The board no longer holds this axis' alignment, because it restarted or the other axis was aligned since. Run the motor alignment again first.")

        g = self.store.data(axis, "tune")
        if g:
            self._gains(g["gains"])

    def _gains(self, g):
        if not self.board.command("SG" + ",".join(f"{x:g}" for x in g), "S", 2):
            raise BoardError("The board refused the control gains.")

    def _move(self, cmd, timeout):
        """A closed-loop test. Returns the result; "ok" is false if it vibrated."""
        ok, got = self._collect(cmd, "T", timeout)
        end = got.get("motion_end", [None])[0]
        if end is None or (not ok and "vibrating" not in end["why"]):
            raise BoardError("The test stopped: " + (end["why"] if end else self._last_log()) + ".")
        return end, got

    def do_tune(self, axis, p):
        self._aligned(axis)
        tried, limit = [], None
        for k, g in enumerate(GAINS):
            self._gains(g)
            self.progress = f"Trying gain {k + 1} of {len(GAINS)}"
            row = {"gains": g, "ok": True, "shake": 0, "rms": None}
            for rate in (MOVE_RATE, -MOVE_RATE):
                end, _ = self._move(f"TT{rate},4", 12)
                row["shake"] = max(row["shake"], end["shake"])
                if not end["ok"]:
                    row["ok"] = False
                    break
                row["rms"] = max(row["rms"] or 0, end["rms"])
                self._settle(0.3)
            tried.append(row)
            # Too soft a loop can also jerk from magnet to magnet, so only a
            # vibration above a gain that worked marks the limit.
            if not row["ok"] and any(r["ok"] for r in tried):
                limit = g[0]
                break
            self._settle(0.5)
        good = [r for r in tried if r["ok"]]
        if not good:
            raise BoardError("The motor vibrated at every gain. Check that the motor and encoder are clamped firmly.")
        room = [r for r in good if r["gains"][0] * MARGIN <= (limit or GAINS[-1][0] * MARGIN)]
        if not room:
            raise BoardError(f"Only gain {good[-1]['gains'][0]:g} ran smoothly and {limit:g} vibrated, which leaves too little room. Tell Claude, so the list can be changed.")
        # The limit shifts a little from run to run, so the longer check may
        # still vibrate. That makes this gain the new limit: step down from it.
        while room:
            best = room[-1]["gains"]
            self._gains(best)
            self.progress = f"Checking gain {best[0]:g}"
            for rate in (MOVE_RATE, -MOVE_RATE):
                end, _ = self._move(f"TT{rate},10", 20)
                if not end["ok"]:
                    break
                self._settle(0.3)
            if end["ok"]:
                break
            limit = best[0]
            room = [r for r in room if r["gains"][0] * MARGIN <= limit]
            self._settle(0.5)
        else:
            raise BoardError("The motor vibrated in the longer check at every gain with enough room. Check that the motor and encoder are clamped firmly.")
        note = f"Speed gain {best[0]:g} runs smoothly. "
        note += f"It started to vibrate at {limit:g}." if limit else "Nothing on the list vibrated."
        return {"gains": best, "limit": limit, "tried": tried, "move_rms": end["rms"]}, note

    def do_track(self, axis, p):
        self._aligned(axis)
        self.progress = "Holding still"
        h, _ = self._move("TH10", 20)
        if not h["ok"]:
            raise BoardError("The motor vibrated while holding still. Run the control gains step again.")
        self.live["series"] = []
        self.progress = "Tracking at star speed"
        t, _ = self._move(f"TT{SIDEREAL},60", 75)
        if not t["ok"]:
            raise BoardError("The motor vibrated while tracking. Run the control gains step again.")
        i = self.refresh()
        d = {"hold_rms": h["rms"], "rms": t["rms"], "mean": t["mean"], "worst": t["worst"], "iq_lo": t["iq_lo"], "iq_hi": t["iq_hi"],
             "gains": {k: i[k] for k in ("cur_p", "cur_i", "cur_tf", "vel_p", "vel_i", "vel_tf", "angle_p")}, "series": self.live["series"]}
        note = f"Holds to {h['rms']:.2f}″ and tracks to {t['rms']:.2f}″ rms, worst {abs(t['worst']):.1f}″."
        if t["rms"] > 3 or abs(t["worst"]) > 20:
            note += " That is rough for a telescope, so expect to retune."
        return d, note

    def do_map(self, axis, p):
        self._aligned(axis)
        self.progress = "Turning once each way"
        end, got = self._move("TM", 150)
        if not end["ok"]:
            raise BoardError("The motor vibrated, so the board stopped it. Run the control gains step again.")
        rows = [[m["deg"], m["up"], m["down"]] for m in got["map"] if m["up"] is not None and m["down"] is not None]
        if len(rows) < 60:
            raise BoardError("Too much of the turn was missed. Run it again.")
        friction = [abs(u - d) / 2 for _, u, d in rows]
        pull = [(u + d) / 2 for _, u, d in rows]
        peak = max(max(abs(u), abs(d)) for _, u, d in rows)
        d = {"rows": rows, "friction": round(sum(friction) / len(friction), 2), "pull": round((max(pull) - min(pull)) / 2, 2), "peak": round(peak, 2), "rms": end["rms"], "shake": end["shake"]}
        return d, f"Friction takes about {d['friction']:.1f} A, magnet pull ±{d['pull']:.1f} A, at most {d['peak']:.1f} A in any 5° section."
