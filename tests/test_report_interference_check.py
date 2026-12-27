#!/usr/bin/env python3
"""interference_check.py and its use in log_diagnosis.py, on made-up logs."""

import json
from pathlib import Path
import random
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts" / "report"))

import interference_check as ic  # noqa: E402
import log_diagnosis  # noqa: E402

SATS = [f"G{i:02d}" for i in range(1, 9)] + [f"E{i:02d}" for i in range(1, 5)]


def log(seconds=400, change=None):
    """1 Hz epochs with consistent code and Doppler; change(t, i, [code, doppler, cn0, cn0 L2]) edits them."""
    rng = random.Random(1)
    epochs = {}
    for t in range(seconds):
        epoch = {}
        for i, sat in enumerate(SATS):
            rate = 100.0 * i - 500.0
            v = [2.2e7 + 1e5 * i + rate * t + rng.gauss(0, 0.5), -rate / ic.WAVELENGTH[sat[0]],
                 40.0 + i % 5 + rng.gauss(0, 0.3), 36.0 + i % 4]
            if change:
                change(t, i, v)
            epoch[sat] = tuple(v)
        epochs[1000.0 + t] = epoch
    return epochs


def attack(t):
    return 200 <= t < 260


class InterferenceCheckTest(unittest.TestCase):
    def kinds(self, epochs, **kw):
        return [e["suspicion"] for e in ic.check(epochs, **kw)["episodes"]]

    def test_quiet_log(self):
        self.assertEqual(self.kinds(log()), [])

    def test_phone_logs(self):
        folder = ROOT / "tests" / "fixtures" / "interference"
        epochs, phone = ic.read_log(folder / "pixel5a_spoof.txt")
        self.assertTrue(phone)
        report = ic.check(epochs, phone=phone)
        self.assertEqual([e["suspicion"] for e in report["episodes"]], ["false_signals"])
        self.assertLessEqual(abs(report["episodes"][0]["start_s"] - 94), 2)
        self.assertGreaterEqual(len(report["episodes"][0]["signs"]["takeover_satellites"]), 5)
        epochs, phone = ic.read_log(folder / "bus_normal.txt")
        self.assertGreater(len(epochs), 140)
        self.assertEqual(ic.check(epochs, phone=phone)["episodes"], [])

    def test_phone_jump_without_stronger_signals_is_not_a_takeover(self):
        def change(rise):
            def edit(t, i, v):
                if t >= 200 + i % 5:
                    v[0] += 1000.0 * (i % 3)
                    v[2] += rise
            return edit

        self.assertEqual(self.kinds(log(change=change(0)), phone=True), [])
        self.assertEqual(self.kinds(log(change=change(15)), phone=True), ["false_signals"])

    def test_ranges_scattered_by_jamming(self):
        rng = random.Random(2)

        def change(t, i, v):
            if attack(t) and i % 2:
                v[0] += rng.uniform(-200, 200)

        episodes = ic.check(log(change=change))["episodes"]
        self.assertEqual([e["suspicion"] for e in episodes], ["interference"])
        self.assertLessEqual(abs(episodes[0]["start_s"] - 200), 2)
        self.assertLessEqual(abs(episodes[0]["end_s"] - 260), 2)

    def test_multipath_on_two_satellites_is_not_enough(self):
        rng = random.Random(3)

        def change(t, i, v):
            if attack(t) and i < 2:
                v[0] += rng.uniform(-80, 80)

        self.assertEqual(self.kinds(log(change=change)), [])

    def test_common_drop_alone_is_only_weak_signals(self):
        def change(t, i, v):
            if attack(t):
                v[2] -= 10
                v[3] -= 10

        self.assertEqual(self.kinds(log(change=change)), ["weak_signals"])

    def test_buildings_take_satellites_unevenly(self):
        def change(t, i, v):
            if attack(t):
                v[2] -= 15 * (i % 2)
                v[3] -= 15 * (i % 2)

        self.assertEqual(self.kinds(log(change=change)), [])

    def test_satellites_changing_to_other_copies(self):
        def step(offset):
            def change(t, i, v):
                if attack(t) and i % 2 and t % 4 < 2:
                    v[0] += offset + 40 * i
            return change

        self.assertEqual(self.kinds(log(change=step(0.4 * ic.MS))), ["false_signals"])
        # a whole millisecond is how a weak genuine signal goes wrong
        self.assertEqual(self.kinds(log(change=step(ic.MS))), ["interference"])

    def test_clock_step(self):
        def step(ms):
            def change(t, i, v):
                if t >= 200:
                    v[0] += ms * ic.MS
            return change

        self.assertEqual(self.kinds(log(change=step(2000))), ["false_signals"])
        self.assertEqual(self.kinds(log(change=step(1))), [])  # an ordinary receiver clock reset

    def test_track_moves_while_the_wheels_stand(self):
        wheel = [(1000 + k / 20, 0.0) for k in range(400 * 20)]
        still = [(1000.0 + t, 35.0, 139.0) for t in range(400)]
        carried_off = [(t, 35.0 + max(0.0, t - 1200) * 1e-5 * (t < 1300), 139.0) for t, _, _ in still]
        self.assertEqual(self.kinds(log(), track=still, wheel=wheel), [])
        self.assertEqual(self.kinds(log(), track=carried_off, wheel=wheel), ["false_signals"])

    def test_rinex_reader_and_command_line(self):
        rng = random.Random(4)

        def change(t, i, v):
            if attack(t):
                v[0] += rng.uniform(-200, 200)

        lines = ["G    4 C1C D1C S1C S2L".ljust(60) + "SYS / # / OBS TYPES", "E    4 C1C D1C S1C S7Q".ljust(60)
                 + "SYS / # / OBS TYPES", "".ljust(60) + "END OF HEADER"]
        for tow, epoch in log(change=change).items():
            s = tow - 1000
            lines.append(f"> 2018 12 16  0 {int(s) // 60:2d} {s % 60:10.7f}  0 {len(epoch):2d}")
            lines += [sat + "".join(f"{x:14.3f}  " for x in v) for sat, v in epoch.items()]
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            (folder / "rover.obs").write_text("\n".join(lines) + "\n")
            subprocess.run([sys.executable, str(ROOT / "scripts/report/interference_check.py"), "--rover-obs",
                            str(folder / "rover.obs"), "--out", str(folder / "i.json")], check=True, capture_output=True)
            result = json.loads((folder / "i.json").read_text())
        self.assertEqual(result["duration_s"], 400)
        self.assertEqual([e["suspicion"] for e in result["episodes"]], ["interference"])

    def test_diagnosis_does_not_use_epochs_on_false_signals(self):
        grades = {float(t): "A" for t in range(10)}
        out = log_diagnosis.distrust(grades, [(2.0, 4.0, "false_signals"), (6.0, 8.0, "interference")])
        self.assertEqual("".join(out[float(t)] for t in range(10)), "AACCAAAAAA")


if __name__ == "__main__":
    unittest.main()
