#!/usr/bin/env python3
"""gnss imu-check on made-up recordings: 10 s at rest, 30 s with motors, 10 s at rest."""

import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
HEADER = "GPS TOW (s),GPS Week,Acc X (m/s^2),Acc Y (m/s^2),Acc Z (m/s^2),Ang Rate X (deg/s),Ang Rate Y (deg/s),Ang Rate Z (deg/s)"


def recording(shake=25.0, means=True):
    """Times, accelerometer, gyro and where the motors run; the blades pass 150 to 250 times a second."""
    rng = np.random.default_rng(3)
    fine = np.arange(50 * 4000) / 4000
    on = (fine >= 10) & (fine < 40)
    phase = 2 * np.pi * np.cumsum(np.interp(fine, [10, 40], [150, 250])) / 4000
    push = (on * shake * np.sqrt(2) * np.sin(phase)).reshape(-1, 20)
    n = len(push)
    force = rng.normal(0, 0.3, (n, 3)) + [0.1, 0.0, 9.8]
    force[:, 2] += push.mean(1) if means else push[:, 0]
    return 1000 + np.arange(n) / 200, force, rng.normal(0, 1.0, (n, 3)) + [0.2, -0.1, 0.1], on[::20]


class ImuCheckTest(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.dir = Path(folder.name)

    def check(self, time, force, rate, *options, header=HEADER):
        path = self.dir / "imu.csv"
        np.savetxt(path, np.column_stack([time, np.full(len(time), 2400), force, rate]), fmt="%.4f,%d" + ",%.6f" * 6, header=header, comments="")
        done = self.run_tool(path, "--json", self.dir / "out.json", *options)
        items = {x["name"]: x for x in json.loads((self.dir / "out.json").read_text())["items"]}
        self.assertEqual(done.returncode, int(any(x["verdict"] == "bad" for x in items.values())), done.stderr)
        return items

    def run_tool(self, path, *options):
        return subprocess.run([sys.executable, ROOT / "apps" / "gnss.py", "imu-check", "--imu", path, *options], capture_output=True, text=True, timeout=60)

    def verdicts(self, items):
        return [items[k]["verdict"] for k in ("times", "units and axes", "vibration", "gyro with motors", "vibration as slow turns")]

    def test_means_pass_and_moments_do_not(self):
        time, force, rate, _ = recording()
        self.assertEqual(self.verdicts(self.check(time, force, rate, "--tied")), ["good"] * 5)
        time, force, rate, _ = recording(means=False)
        items = self.check(time, force, rate, "--tied")
        self.assertEqual(self.verdicts(items), ["good"] * 4 + ["bad"])
        self.assertAlmostEqual(items["vibration"]["values"]["level_ms2"], 27.0, delta=3.0)  # 25 on average; 95 % is more

    def test_what_a_moving_vehicle_cannot_tell(self):
        time, force, rate, _ = recording(means=False)
        self.assertEqual(self.verdicts(self.check(time, force, rate)), ["good"] * 3 + ["unknown"] * 2)

    def test_shifted_gyro(self):
        time, force, rate, on = recording()
        for shift, verdict in ((1.0, "care"), (3.0, "bad")):
            items = self.check(time, force, rate + np.outer(on, [0, shift, 0]), "--tied")
            self.assertEqual(self.verdicts(items), ["good"] * 3 + [verdict, "good"])
            self.assertAlmostEqual(items["gyro with motors"]["values"]["shift_dps"], shift, delta=0.2)
        # It really turned: gravity went along.
        lean = np.radians(np.clip((time - 1012) * 1.0, 0, 20))
        turned = np.column_stack([-9.8 * np.sin(lean), 0 * lean, 9.8 * np.cos(lean)]) + force - [0.1, 0, 9.8]
        self.assertEqual(self.check(time, turned, rate + np.outer(on, [0, 0.7, 0]), "--tied")["gyro with motors"]["verdict"], "unknown")

    def test_motors_that_hardly_shake_have_to_be_named(self):
        time, force, rate, on = recording(shake=0.0)
        rate = rate + np.outer(on, [3.0, 0, 0])
        self.assertEqual(self.verdicts(self.check(time, force, rate, "--tied"))[3:], ["unknown"] * 2)
        self.assertEqual(self.verdicts(self.check(time, force, rate, "--tied", "--motors", "10,40"))[3:], ["bad", "unknown"])

    def test_strong_vibration_and_range(self):
        for shake, verdict in ((40.0, "care"), (80.0, "bad")):
            self.assertEqual(self.check(*recording(shake, means=False)[:3])["vibration"]["verdict"], verdict)
        time, force, rate, _ = recording(means=False)
        self.assertIn("range", self.check(time, np.clip(force, -30, 30), rate)["vibration"]["text"])

    def test_times(self):
        time, force, rate, _ = recording()
        keep = np.ones(len(time), bool)
        keep[3000:3004] = False
        items = self.check(time[keep], force[keep], rate[keep])
        self.assertEqual((items["times"]["verdict"], items["times"]["values"]["missing"]), ("care", 4))
        keep[3000:3100] = False
        self.assertEqual(self.check(time[keep], force[keep], rate[keep])["times"]["verdict"], "bad")
        late = time + np.random.default_rng(1).uniform(0, 0.0024, len(time))
        self.assertIn("arrival", self.check(late, force, rate)["times"]["text"])
        swapped = time.copy()
        swapped[[500, 501]] = swapped[[501, 500]]
        self.assertEqual(self.check(swapped, force, rate)["times"]["verdict"], "bad")

    def test_units_and_axes(self):
        time, force, rate, _ = recording()
        for wrong, word in ((force / 9.80665, "in g"), (force * [1, -1, -1], "down"), (force[:, [2, 1, 0]], "axes")):
            item = self.check(time, wrong, rate)["units and axes"]
            self.assertEqual(item["verdict"], "bad")
            self.assertIn(word, item["text"])

    def test_files_that_cannot_be_read(self):
        path = self.dir / "x.csv"
        for text in ("", "a,b\n1,2\n", HEADER + "\n1,2,3,4,5,6,7,8\n", HEADER + "\n" + "1,2,x,4,5,6,7,8\n" * 200):
            path.write_text(text)
            done = self.run_tool(path)
            self.assertEqual(done.returncode, 2, done.stderr)
            self.assertIn("Error:", done.stderr)
        self.assertEqual(self.run_tool(self.dir / "none.csv").returncode, 2)
        self.assertEqual(self.run_tool(path, "--motors", "5").returncode, 2)


if __name__ == "__main__":
    unittest.main()
