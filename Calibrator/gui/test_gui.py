"""python3 -m unittest, from this folder. Uses the pretend board only."""
import json
import os
import tempfile
import threading
import time
import unittest
import urllib.error
import urllib.request

from ddm_calibrator import App, make_server
from sim import SimBoard
from steps import STEP_IDS

DETAILS = {"motor": "Turnigy 9017", "magnets": 28, "supply": 18.5, "kv": 105}


class Gui(unittest.TestCase):
    def make(self, **k):
        self.sim = SimBoard(speed=400, **k)
        self.dir = tempfile.mkdtemp()
        self.app = App(self.dir, self.sim.open, self.sim)
        self.addCleanup(self.app.board.close)
        self.wait(lambda: self.app.board.connected)

    def wait(self, ok, t=20):
        end = time.time() + t
        while not ok():
            self.assertLess(time.time(), end, "timed out")
            time.sleep(.005)

    def step(self, s, axis="ra", **params):
        self.app.runner.start(axis, s, params)
        self.wait(lambda: self.app.runner.running is None)
        return self.app.store.axis(axis)["steps"][s]

    def go(self, upto, axis="ra"):
        for s in STEP_IDS[:STEP_IDS.index(upto) + 1]:
            if s == "restart":
                self.sim.power_cycle(.05)
                self.wait(lambda: self.app.board.connected)
            r = self.step(s, axis, **(DETAILS if s == "details" else {"confirm": True}))
            self.assertEqual(r["status"], "passed", (s, r["note"]))

    def test_whole_run_and_export(self):
        self.make()
        self.go("map")
        steps = self.app.store.axis("ra")["steps"]
        self.assertEqual(steps["spin"]["data"]["amps"], 6)
        ready, files = self.app.store.export()
        self.assertEqual(ready, ["ra"])
        h = files["mount_axes.h"]
        self.assertIn("Direction::CW, 0.04", h)
        self.assertIn("Dec (axis 2, motor M1): not finished", h)
        self.assertEqual(json.loads(files["mount_calibration.json"])["axes"]["ra"]["steps_per_degree"], 46603.378)
        self.assertTrue(os.path.exists(os.path.join(self.dir, "mount_report.md")))
        self.assertIsNotNone(App(self.dir, lambda: None).store.data("ra", "align"))

    def test_order_is_enforced(self):
        self.make()
        for s in ("spin", "align", "save"):
            with self.assertRaises(Exception):
                self.app.runner.start("ra", s, {"confirm": True})
        self.assertNotIn("CT", self.sim.sent)

    def test_save_needs_confirmation(self):
        self.make()
        self.go("encal")
        with self.assertRaises(Exception):
            self.app.runner.start("ra", "save", {})
        self.assertNotIn("CP", self.sim.sent)

    def test_restart_check_needs_a_restart(self):
        self.make()
        self.go("save")
        self.assertIn("has not restarted", self.step("restart")["note"])

    def test_failed_sensor_check_blocks_driving(self):
        self.make()
        self.go("turn")
        self.sim.fail["I"] = True
        self.assertEqual(self.step("sense")["status"], "failed")
        with self.assertRaises(Exception):
            self.app.runner.start("ra", "resist", {})
        self.assertNotIn("IR", self.sim.sent)

    def test_trip_and_too_weak(self):
        self.make(breakaway=99)
        self.go("resist")
        self.assertIn("did not follow at 10 A", self.step("spin")["note"])
        self.sim.fail["trip"] = True
        r = self.step("spin")
        self.assertIn("over-current", r["note"])
        self.assertEqual(self.sim.sent[-1], "X")

    def test_stop_and_unplug_while_moving(self):
        self.make()
        self.go("tune")
        self.sim.speed = 5
        self.app.runner.start("ra", "track", {})
        self.wait(lambda: self.app.runner.live.get("motion"))
        self.app.runner.stop()
        self.wait(lambda: self.app.runner.running is None)
        self.assertEqual(self.app.store.axis("ra")["steps"]["track"]["status"], "stopped")
        self.wait(lambda: "X" in self.sim.sent)
        self.app.runner.start("ra", "track", {})
        time.sleep(.3)
        self.sim.power_cycle(.05)
        self.wait(lambda: self.app.runner.running is None)
        self.assertIn("lost power", self.app.store.axis("ra")["steps"]["track"]["note"])
        self.sim.speed = 400
        self.wait(lambda: self.app.board.connected)
        self.assertIn("Run the motor alignment again", self.step("track")["note"])

    def test_tuning_keeps_a_margin(self):
        self.make()
        self.go("tune")
        d = self.app.store.data("ra", "tune")
        self.assertEqual((d["gains"][0], d["limit"]), (4, 6))
        self.sim.shaky_long = 4         # the longer check is stricter: step down
        d = self.step("tune")["data"]
        self.assertEqual((d["gains"][0], d["limit"]), (2, 4))
        self.sim.shaky = self.sim.shaky_long = 99
        self.assertEqual(self.step("tune")["data"]["gains"][0], 8)
        self.sim.shaky = 0
        self.assertEqual(self.step("tune")["last_try"]["status"], "failed")

    def test_vibration_fails_the_map(self):
        self.make()
        self.go("track")
        self.sim.shaky = 0
        r = self.step("map")
        self.assertEqual(r["status"], "failed")
        self.assertIn("vibrated", r["note"])

    def test_results_from_before_tuning_are_dropped(self):
        self.make()
        self.go("map")
        p = os.path.join(self.dir, "ra.json")
        d = json.load(open(p))
        del d["steps"]["tune"]
        json.dump(d, open(p, "w"))
        old = App(self.dir, lambda: None).store
        self.assertIsNone(old.data("ra", "map"))
        self.assertIsNone(old.data("ra", "track"))
        self.assertIsNotNone(old.data("ra", "align"))

    def test_other_axis_alignment_is_not_used(self):
        self.make()
        self.go("tune")
        self.go("align", "dec")
        n = self.sim.sent.count("TH10")
        self.assertIn("other axis was aligned", self.step("track")["note"])
        self.assertEqual(self.sim.sent.count("TH10"), n)

    def test_redoing_details_clears_later_results(self):
        self.make()
        self.go("align")
        self.step("details", **dict(DETAILS, magnets=22))
        self.assertIsNone(self.app.store.data("ra", "align"))

    def test_other_pages_cannot_reach_the_motor(self):
        self.make()
        s = make_server(self.app, 0)
        threading.Thread(target=s.serve_forever, daemon=True).start()
        self.addCleanup(s.server_close)
        self.addCleanup(s.shutdown)
        url = f"http://127.0.0.1:{s.server_port}"

        def code(path, headers=None, data=None):
            try:
                return urllib.request.urlopen(urllib.request.Request(url + path, data, headers or {})).status
            except urllib.error.HTTPError as e:
                return e.code
        self.assertEqual(code("/"), 200)
        self.assertEqual(code("/api/stop", data=b"{}"), 403)
        self.assertEqual(code("/", {"Host": "evil.example"}), 404)
        self.assertEqual(code("/api/stop", {"X-Token": self.app.token}, b"{}"), 200)


if __name__ == "__main__":
    unittest.main()
