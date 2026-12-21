"""A pretend board that speaks the firmware's protocol, for trying the GUI and
for tests. It is much faster than the real one and proves nothing about it."""
import json
import math
import queue
import random
import threading
import time


class SimPort:
    def __init__(self, sim):
        self.sim = sim
        self.q = queue.Queue()

    def read(self):
        try:
            d = self.q.get(timeout=0.02)
        except queue.Empty:
            return b""
        if d is None:
            raise OSError("unplugged")
        return d

    def write(self, data):
        for c in data.decode().split("\n"):
            if c:
                self.sim.commands.put(c)

    def close(self):
        pass


class SimBoard:
    def __init__(self, speed=50, breakaway=6, hand_turn=True):
        self.speed, self.breakaway, self.hand_turn = speed, breakaway, hand_turn
        self.saved = self.calibrated = False
        self.shaky_long = 99           # the same in the 10 second check
        self.shaky = 6.0               # vibrates from this speed gain up
        self.fail = {}                 # tests: {"I": True, ...}
        self.sent = []
        self.powered = True
        self.commands = queue.Queue()
        self.port = None
        self.reset()
        threading.Thread(target=self.run, daemon=True).start()

    def reset(self):
        self.shutoff = self.current = self.aligned = False
        self.pp, self.supply, self.amps = 14, 20.0, 2.0
        self.gains = [1.5, 34.0, .001, 45.0]
        self.calibrated = self.saved
        self.pos = getattr(self, "pos", 12345678 << 8)
        self.reads = 0

    def open(self):
        if not self.powered:
            return None
        self.port = SimPort(self)
        return self.port

    def power_cycle(self, off=0.3):
        self.powered = False
        p, self.port = self.port, None
        if p:
            p.q.put(None)
        time.sleep(off)
        self.reset()
        self.powered = True

    # -- output
    def text(self, s):
        if self.port:
            self.port.q.put((s + "\r\n").encode())

    def ev(self, t, **k):
        self.text("@" + json.dumps(dict(t=t, **k)))

    def done(self, cmd, ok):
        self.ev("done", cmd=cmd, ok=ok)

    def wait(self, s):
        """Sleep; True if the person sent X or CA meanwhile."""
        end = time.monotonic() + s / self.speed
        while time.monotonic() < end:
            try:
                c = self.commands.get(timeout=0.002)
            except queue.Empty:
                continue
            self.sent.append(c)
            if c in ("X", "CA"):
                self.pending = c
                return True
        return False

    def run(self):
        while True:
            c = self.commands.get()
            self.sent.append(c)
            self.pending = None
            self.handle(c)
            if self.pending == "X":
                self.done("X", True)

    def spin_row(self, slip=False):
        self.ev("spin", rpm=round(20 if slip else -90 + random.gauss(0, .1), 2), ripple=150 if slip else 3.3, min=-97, max=-83,
                flagged=0 if self.calibrated else 100, n=100)

    def handle(self, c):
        ready = self.shutoff and self.current
        if c == "J":
            self.ev("info", fw=4, pp=self.pp, supply=self.supply, vbus=19.9, amps=self.amps, trip=5.0, amps_max=10.0, shutoff_ok=self.shutoff,
                    current_ok=self.current, aligned=self.aligned, zero=self.zero if self.aligned else None, dir="CW", busy=False, bits=24, cal_rpm=90, cur_p=.03, cur_i=30.0, cur_tf=.0005,
                    vel_p=self.gains[0], vel_i=self.gains[1], vel_tf=self.gains[2], angle_p=self.gains[3])
        elif c == "EJ":
            self.reads += 1
            if self.hand_turn and self.reads > 302:
                self.pos = (self.pos + (2 << 24)) % 2**32
            self.ev("enc", ok=not self.fail.get("EJ"), pos=(self.pos + random.randrange(3) * 256) % 2**32, sf=0, reads=self.reads, bad=0, timeouts=0, crc=0)
        elif c == "I":
            self.wait(.5)
            self.shutoff = not self.fail.get("I")
            self.ev("sense", shutoff=self.shutoff, zero_b=1.63, zero_c=1.627, bias_b=-1.0, bias_c=-.99, noise=.2, vbus=19.9)
            self.text("Current sensing OK, motor off." if self.shutoff else "Current sensing FAILED, motor off.")
            self.done("I", self.shutoff)
        elif c == "IR":
            ok = self.shutoff and not self.wait(3) and not self.fail.get("IR")
            if ok:
                self.ev("resist", ohm=.0587, uh=61.2, v1=.54, v2=.64, v3=.7)
            else:
                self.text("Resistance test failed, motor off.")
            self.current = ok
            self.done("IR", ok)
        elif c.startswith("IA"):
            self.amps = float(c[2:])
            self.done("IA", True)
        elif c[:2] == "SG":
            self.gains = [float(x) for x in c[2:].split(",")]
            self.done("S", True)
        elif c[:2] in ("SP", "SV"):
            if c[1] == "P":
                self.pp = int(c[2:])
            else:
                self.supply = float(c[2:])
            self.aligned = False
            self.done("S", True)
        elif c == "CT":
            if not ready:
                return self.done("CT", False)
            for k in range(60):
                if self.wait(1):
                    break
                if self.fail.get("trip"):
                    self.ev("event", what="over-current shutoff")
                    break
                self.spin_row(self.amps < self.breakaway)
            self.done("CT", True)
        elif c == "CS":
            if not ready:
                return self.done("CS", False)
            for n in (1, 2):
                self.ev("cal_attempt", n=n, of=10)
                if self.wait(8):
                    return self.done("CS", False)
                self.spin_row()
            self.calibrated = True
            self.ev("cal", success=True, attempts=2, motor_dir=-1, regs_ok=True, r28=0, r29=0, r22=0, r23=0)
            self.done("CS", True)
        elif c == "CP":
            self.saved = self.calibrated
            self.done("CP", True)
        elif c == "F":
            if not ready or self.wait(30):
                return self.done("F", False)
            if self.amps < self.breakaway:
                self.ev("follow", fwd=230.3, back=-360.5)
                self.text("Alignment failed.")
                return self.done("F", False)
            self.wait(30)
            self.ev("follow", fwd=359.8, back=-360.4)
            self.zero = round(.0422 + random.gauss(0, .0002), 6)
            self.ev("align", good=True, dir="CW", zero=self.zero, pp=13.995, lag=35.6, q_fwd=.98, q_back=.964, amps=self.amps)
            self.aligned = True
            self.done("F", True)
        elif c[0] == "T":
            if not (ready and self.aligned):
                return self.done("T", False)
            of = 124 if c == "TM" else float(c.split(",")[1]) if c[1] == "T" else float(c[2:])
            shaky = self.shaky_long if c.endswith(",10") else self.shaky
            if self.gains[0] >= shaky and (c == "TM" or c.startswith(("TT21600", "TT-21600"))):
                self.wait(.5)
                self.ev("motion_end", ok=False, why="the motor was vibrating", shake=1.2)
                return self.done("T", False)
            for s in range(1, int(of)):
                if self.wait(1):
                    self.ev("motion_end", ok=False, why="stopped", shake=0)
                    return self.done("T", False)
                self.ev("motion", s=s, of=of, leg=0 if s < of / 2 or c != "TM" else 1, rms=.7 + random.random() * .2, mean=-.9, worst=-2.5 - random.random(), iq_lo=2.5, iq_hi=3.9, deg=90.0)
            if c == "TM":
                for k in range(72):
                    a = k * 5 + 2.5
                    pull = 1.1 * math.sin(math.radians(a * 7))
                    self.ev("map", deg=a, up=round(pull + 2.9, 3), down=round(pull - 2.9, 3))
            self.ev("motion_end", ok=True, why="", rms=.17 if c[1] == "H" else .77, mean=-.92, worst=-5.7, iq_lo=2.5, iq_hi=4.0, shake=.02, bad=0)
            self.done("T", True)
        elif c == "X":
            self.done("X", True)
