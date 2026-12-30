#!/usr/bin/env python3
"""Is the attitude from real receivers right, and does an antenna map help? Judges one recording made on the ground.

    gnss antenna-field-test --out result --ubx ant1.ubx --antenna 0.2,0.2,0 --ubx ant2.ubx --antenna 0.2,-0.2,0 ...

No reference is needed.  The board lies on marks on the ground in four directions a quarter turn apart, always turned to the
right, is then tilted and turned by hand, and lies in the four directions again (docs/antenna_field_test.md).  On the same
ground it can only have one slope, and each turn is 90 degrees: what differs from that is error.  The map comes from the part
in the hands, which leaves a constant lean open; that comes from the four directions.  The lean found in one round is judged on the
other.  The error is that of roll and pitch.  The heading is held against the marks, and an error of it that is the same in all
four directions stays unseen.
"""

from __future__ import annotations

import argparse
import datetime
import json
import subprocess
import sys
from pathlib import Path
from typing import Any

import numpy as np

from support.gnss_runtime import application_root, load_python_module, resolve_gnss_command

ROOT_DIR = application_root(__file__)
WINDOW_S = 4.0  # looked at on each side to tell rest from motion
STILL_DEG, POSE_S, EDGE_S, LEVEL_DEG = 4.0, 20.0, 5.0, 15.0
HAND_S = 40.0
QUARTER_DEG = 15.0  # a turn may differ this much from a quarter
HELPS, HURTS = 0.8, 1.25  # error with the map over that without
MATTERS_DEG = 0.1  # smaller differences are none
TURN_DEG = 2.0  # what simulated boards stay below, with room
APART_DEG = 0.25
NO_MAP = "no antenna map from this recording"
GPS_EPOCH = datetime.datetime(1980, 1, 6)


def mean_rotation(turns: np.ndarray, weights: np.ndarray | None = None) -> np.ndarray:
    u, _, vt = np.linalg.svd(np.average(turns, axis=0, weights=weights))
    return u @ np.diag([1.0, 1.0, np.linalg.det(u @ vt)]) @ vt


def angle_deg(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Between rotations, or arrays of them."""
    cosine = (np.einsum("...ij,...ij->...", a, b) - 1.0) / 2.0
    return np.degrees(np.arccos(np.clip(cosine, -1.0, 1.0)))


def quarter_turn(k: int) -> np.ndarray:
    """k quarters to the right, in north, east, down."""
    c, s = [(1, 0), (0, 1), (-1, 0), (0, -1)][k % 4]
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def read_attitude(path: Path, rotation: Any) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Times, rotations (forward, right, down to north, east, down) and satellites."""
    rows = np.atleast_1d(np.genfromtxt(path, delimiter=",", names=True))
    if rows.size == 0:
        return np.zeros(0), np.zeros((0, 3, 3)), np.zeros(0)
    return rows["tow"], rotation(rows["roll_deg"], rows["pitch_deg"], rows["heading_deg"]), rows["satellites"]


def find_poses(tow: np.ndarray, turns: np.ndarray) -> list[tuple[float, float]]:
    """Where the board lay still and about level: (begin, end), the edges taken off."""
    if len(tow) < 10:
        return []
    grid = np.arange(tow[0], tow[-1] + 1.0)
    still, middle = np.zeros(len(grid), bool), np.zeros((len(grid), 3, 3))
    for i, t in enumerate(grid):
        a, b, c = np.searchsorted(tow, [t - WINDOW_S, t, t + WINDOW_S])
        if b - a < 3 or c - b < 3:
            continue
        before, after, middle[i] = mean_rotation(turns[a:b]), mean_rotation(turns[b:c]), mean_rotation(turns[a:c])
        level = np.degrees(np.arccos(np.clip(middle[i][2, 2], -1.0, 1.0)))
        still[i] = angle_deg(before, after) < STILL_DEG and np.median(angle_deg(turns[a:c], middle[i])) < STILL_DEG and level < LEVEL_DEG
    runs: list[list[int]] = []
    for i in np.flatnonzero(still):
        if runs and i - runs[-1][1] <= 6 and angle_deg(middle[i], middle[runs[-1][1]]) < 2 * STILL_DEG:
            runs[-1][1] = i
        else:
            runs.append([i, i])
    poses = [(grid[a] - WINDOW_S + EDGE_S, grid[b] + WINDOW_S - EDGE_S) for a, b in runs]
    return [(float(a), float(b)) for a, b in poses if b - a >= POSE_S - 2 * EDGE_S + 2 * WINDOW_S]


def epoch_tow(line: str) -> float:
    fields = line[1:].split()
    whole = datetime.datetime(*(int(f) for f in fields[:5])) - GPS_EPOCH
    return (whole.days * 86400 + whole.seconds) % 604800 + float(fields[5])


def cut(source: Path, begin: float, end: float, out: Path) -> None:
    keep = True
    with source.open() as lines, out.open("w") as part:
        for line in lines:
            if line.startswith(">"):
                keep = begin <= epoch_tow(line) <= end
            if keep:
                part.write(line)


def strengths(path: Path) -> dict[str, float]:
    """Median C/N0 of each satellite's first signal."""
    column: dict[str, int] = {}
    seen: dict[str, list[float]] = {}
    header = True
    for line in path.open():
        if header:
            if "SYS / # / OBS TYPES" in line and line[0] != " ":
                names = line[7:60].split()
                strength = [i for i, name in enumerate(names) if name.startswith("S1")]
                if strength:
                    column[line[0]] = strength[0]
            header = "END OF HEADER" not in line
        elif line[0] in column:
            text = line[3 + 16 * column[line[0]]:][:14].strip()
            if text:
                seen.setdefault(line[:3], []).append(float(text))
    return {name: float(np.median(values)) for name, values in seen.items()}


def silences(path: Path, times: np.ndarray) -> np.ndarray:
    """At which of these times (0.1 s) this antenna has fewer than four satellites."""
    heard, tow, count = set(), None, 0
    header = True
    for line in path.open():
        if header:
            header = "END OF HEADER" not in line
        elif line.startswith(">"):
            tow, count = round(10 * epoch_tow(line)), 0
        elif line.strip():
            count += 1
            if count == 4:
                heard.add(tow)
    return np.array([t not in heard for t in times])


class Judge:
    """The poses against one slope and quarter turns."""

    def __init__(self, poses: list[tuple[float, float]], tow: np.ndarray, turns: np.ndarray) -> None:
        means = [mean_rotation(turns[(tow >= a) & (tow <= b)]) for a, b in poses]
        heading = [float(np.degrees(np.arctan2(m[1, 0], m[0, 0]))) for m in means]
        self.poses, self.quarters, self.odd, self.steps = [], [], [], []
        for pose, h in zip(poses, heading):
            away = (h - heading[0]) % 360.0
            k = round(away / 90.0)
            if abs(away - 90.0 * k) > QUARTER_DEG:
                self.odd.append(pose)
                continue
            self.poses.append(pose)
            self.quarters.append(k % 4)
        self.complete = len(set(self.quarters)) == 4
        self.to_the_right = [(b - a) % 4 for a, b in zip(self.quarters, self.quarters[1:])]

    def rounds(self) -> list[list[int]]:
        """Poses of the first and of the second time through all four directions, or fewer."""
        out: list[list[int]] = [[]]
        for i, k in enumerate(self.quarters):
            if len({self.quarters[n] for n in out[-1]}) == 4 and k != self.quarters[i - 1]:
                out.append([])
            out[-1].append(i)
        return [part for part in out if len({self.quarters[n] for n in part}) == 4]


class Laid:
    """The attitudes of some poses against one slope and quarter turns.

    Roll and pitch count for the error, for they need the ground alone; the turns are only as good as the board lay on its marks.
    """

    def __init__(self, judge: Judge, which: list[int], tow: np.ndarray, turns: np.ndarray, keep: np.ndarray) -> None:
        self.quarters = [judge.quarters[i] for i in which]
        self.turns = [turns[keep & (tow >= judge.poses[i][0]) & (tow <= judge.poses[i][1])] for i in which]
        share = np.array([1.0 / self.quarters.count(k) for k in self.quarters])  # every direction counts the same
        self.share = share / share.sum()
        self.means = [mean_rotation(t) for t in self.turns]
        down = np.average([m[:, 2] for m in self.means], axis=0, weights=self.share)
        self.down = down / np.linalg.norm(down)  # of the ground: what turns with the board cancels over the four directions

    def lean(self) -> np.ndarray:
        """The error that turns with the board (rad about its front and right); one about its vertical is not to be told from the marks."""
        seen = np.average([m.T @ self.down for m in self.means], axis=0, weights=self.share)
        return np.array([seen[1], -seen[0], 0.0])

    def errors(self, lean: np.ndarray) -> tuple[list[float], list[np.ndarray]]:
        """Degrees of roll and pitch together, without that lean: of the mean of every pose, and at every epoch."""
        axis = small_turn(-lean)[:, 2]
        off = [np.degrees(np.arccos(np.clip(np.vstack([t @ axis, [m @ axis]]) @ self.down, -1.0, 1.0))) for t, m in zip(self.turns, self.means)]
        return [float(e[-1]) for e in off], [e[:-1] for e in off]

    def turned(self) -> list[float]:
        """Degrees that each heading is off the quarter turns that fit all of them best."""
        away = [(np.degrees(np.arctan2(m[1, 0], m[0, 0])) - 90.0 * k + 180.0) % 360.0 for m, k in zip(self.means, self.quarters)]
        away = [(a - away[0] + 180.0) % 360.0 - 180.0 for a in away]
        return [float(a - np.average(away, weights=self.share)) for a in away]


def small_turn(v: np.ndarray) -> np.ndarray:
    cross = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return mean_rotation((np.eye(3) + cross + cross @ cross / 2.0)[None])


def add_lean(path: Path, lean: np.ndarray, places: list[list[float]]) -> None:
    """Into the map file: a board that seems to lean by this is one whose antennas add -u.(lean x place) from the direction u."""
    turn = lean * (1, -1, -1)  # forward, left, up
    rows = [[0.0] * len(places) for _ in range(3)]
    degree = 1
    if path.is_file():
        lines = [line for line in path.read_text().splitlines() if line and not line.startswith("#")]
        degree, rows = int(lines[0].split(",")[0]), [[float(v) for v in line.split(",")] for line in lines[1:]]
    for k, at in enumerate(places):
        x, y, z = -np.cross(turn, at) / np.sqrt(3.0)
        for row, value in zip(rows, (z, x, y)):  # the order of the harmonics of degree 1
            row[k] += value
    path.write_text("# antenna phase map: degree, antennas; then metres, one spherical harmonic per line\n" + f"{degree},{len(places)}\n"
                    + "".join(",".join(f"{v:.7f}" for v in row) + "\n" for row in rows))


def rms(values: Any) -> float:
    return float(np.sqrt(np.mean(np.square(values))))


def compare_map(before: list[float], after: list[float]) -> dict[str, Any]:
    better = sum(b < a for a, b in zip(before, after))
    ratio, n = rms(after) / rms(before), len(before)
    matters = abs(rms(after) - rms(before)) >= MATTERS_DEG
    verdict = "helps" if matters and ratio < HELPS and better >= n - 1 else "hurts" if matters and ratio > HURTS and better <= 1 else "unclear"
    return {"verdict": verdict, "ratio": ratio, "better_poses": better, "poses": n, "deg_without": before, "deg_with": after}


class Test:
    def __init__(self, args: argparse.Namespace) -> None:
        self.args, self.out = args, args.out
        self.gnss = resolve_gnss_command(ROOT_DIR)
        self.rotation = load_python_module("gnssplusplus_compare_drone_attitude", ROOT_DIR / "scripts" / "analysis" / "compare_drone_attitude.py").rotation
        self.checks: list[tuple[str, str, str, str]] = []

    def say(self, level: str, name: str, found: str, advice: str = "") -> None:
        self.checks.append((level, name, found, "" if level == "ok" else advice))

    def run(self, *command: Any) -> subprocess.CompletedProcess:
        done = subprocess.run([*self.gnss, *map(str, command)], capture_output=True, text=True)
        if done.returncode and NO_MAP not in done.stderr:
            raise RuntimeError(f"gnss {command[0]}: {(done.stderr or done.stdout).strip()[-600:]}")
        return done

    def solve(self, observations: list[Path], out: Path, *more: Any) -> subprocess.CompletedProcess:
        given = [x for obs, place in zip(observations, self.args.antenna) for x in ("--obs", obs, "--antenna", ",".join(f"{v:.6g}" for v in place))]
        return self.run("multi-antenna", "--nav", self.nav, "--out", out, "--quiet", *given, *more)

    def prepare(self) -> list[Path]:
        self.nav = self.args.nav
        if self.args.obs:
            return self.args.obs
        observations = []
        for k, ubx in enumerate(self.args.ubx, 1):
            obs, nav = self.out / f"ant{k}.obs", self.out / f"ant{k}.nav"
            self.run("convert", "--format", "ubx", "--input", ubx, "--obs-out", obs, "--nav-rinex-out", nav, "--quiet")
            if self.nav is None and nav.is_file() and sum(line[:1] in "GE" for line in nav.read_text().partition("END OF HEADER")[2].splitlines()[1:] if line) >= 4:
                self.nav = nav
            observations.append(obs)
        if self.nav is None:
            raise RuntimeError("no orbits: switch RXM-SFRBX on at one receiver at least, or give --nav")
        return observations

    def signals(self, observations: list[Path]) -> None:
        each = [strengths(path) for path in observations]
        gaps = []
        for k, mine in enumerate(each):
            others = [np.median([e[s] for i, e in enumerate(each) if i != k and s in e]) - mine[s] for s in mine if any(s in e for i, e in enumerate(each) if i != k)]
            gaps.append(float(np.median(others)) if others else float("nan"))
        worst = int(np.nanargmax(gaps)) if np.isfinite(gaps).any() else 0
        self.say("bad" if not np.isfinite(gaps).all() or gaps[worst] >= 6 else "look" if gaps[worst] >= 3 else "ok", "Signal strength",
                 ("all alike" if gaps[worst] < 3 else f"antenna {worst + 1} is {gaps[worst]:.0f} dB below the others") if np.isfinite(gaps[worst]) else "an antenna shares no satellite with the others",
                 f"check the cable and place of antenna {worst + 1}, and electronics nearby")

    def complete(self, observations: list[Path]) -> None:
        """Did every receiver record all the time?"""
        times = np.array(sorted({round(10 * epoch_tow(line)) for path in observations for line in path.open() if line.startswith(">")}))
        missing = [silences(path, times) for path in observations]
        worst = int(np.argmax([m.mean() for m in missing]))
        share = 100 * float(missing[worst].mean())
        gone = (times[missing[worst]] - times[0]) / 600 if len(times) else np.zeros(0)
        self.say("ok" if share < 1 else "look" if share < 5 else "bad", "Recordings",
                 "all complete" if share < 1 else f"antenna {worst + 1} is without signals {share:.0f} % of the time, between minute {gone[0]:.1f} and {gone[-1]:.1f}",
                 f"check cable, plug and power of antenna {worst + 1}")

    def go(self) -> dict[str, Any]:
        self.out.mkdir(parents=True, exist_ok=True)
        observations = self.prepare()
        self.complete(observations)
        self.signals(observations)
        result: dict[str, Any] = {"antennas": self.args.antenna, "map": None}
        plain = self.out / "attitude_without_map.csv"
        self.solve(observations, plain)
        tow, turns, satellites = read_attitude(plain, self.rotation)
        poses = find_poses(tow, turns)
        result["poses"] = poses
        if len(poses) < 4:
            self.say("bad", "Attitude", f"{len(tow)} attitudes, {len(poses)} times at rest found, 4 needed",
                     "check the order and places of the antennas (gnss attitude-view names swapped ones), then the protocol")
            return result
        judge = Judge(poses, tow, turns)
        times = np.array(sorted({round(epoch_tow(line), 1) for line in observations[0].open() if line.startswith(">")}))
        due = sum(int(((times >= a) & (times <= b)).sum()) for a, b in poses)
        there = sum(int(((tow >= a) & (tow <= b)).sum()) for a, b in poses)
        share = min(1.0, there / max(due, 1))
        used = float(np.median(satellites))
        self.say("ok" if used >= 7 else "look" if used >= 6 else "bad", "Satellites used", f"{used:.0f} in the median", "find a more open sky, or another hour")
        self.say("ok" if share >= 0.95 else "look" if share >= 0.8 else "bad", "Attitude while at rest", f"{100 * share:.0f} % of the epochs",
                 "a wall nearby, wrong places, or too few satellites")
        if judge.odd:
            self.say("look", "Marks", f"{len(judge.odd)} of {len(poses)} times at rest were not a quarter turn from the first and are left out", "turn the board along the marks")
        turned = judge.to_the_right
        if turned and sum(k == 3 for k in turned) > sum(k == 1 for k in turned):
            self.say("bad", "Turns to the right", "the heading went to the left", "y is left on the board, not right; or it was turned to the left")
        if not judge.complete:
            self.say("bad", "Four directions", f"{len(set(judge.quarters))} found", "lay the board in all four; if you did, the attitude was too unsteady there: more open sky, away from walls")
            return result
        laid = Laid(judge, list(range(len(judge.poses))), tow, turns, np.ones(len(tow), bool))
        means, errors = laid.errors(np.zeros(3))
        turned = laid.turned()
        p95 = float(np.percentile(np.concatenate(errors), 95))
        result.update(quarters=judge.quarters, p95=p95, pose_deg=means, turned_deg=turned)
        size = max(np.linalg.norm(np.subtract(a, b)) for a in self.args.antenna for b in self.args.antenna)
        limit = 3.5 * 0.566 / size  # what simulated boards of 0.4 m stay below, with room
        self.say("ok" if p95 < limit else "look" if p95 < 2 * limit else "bad", "Attitude error", f"roll and pitch 95 % within {p95:.1f}° over {len(errors)} times at rest",
                 f"less than {limit:.1f}° is expected with antennas this far apart: measure the places again, look for walls and loose antennas")
        off = max(map(abs, turned))
        self.say("ok" if off < TURN_DEG else "look", "Quarter turns", f"heading within {off:.1f}° of them", "the board lay off its marks, or the heading is wrong: check the marks and the places")
        self.map(observations, judge, tow, turns, result)
        return result

    def map(self, observations: list[Path], judge: Judge, tow: np.ndarray, turns: np.ndarray, result: dict[str, Any]) -> None:
        rounds = judge.rounds()
        if len(rounds) < 2:
            self.say("look", "Antenna map", "not judged: that needs all four directions before the hands and after", "record the whole protocol")
            return
        between = max(((a[1], b[0]) for a, b in zip(judge.poses, judge.poses[1:])), key=lambda gap: gap[1] - gap[0])
        begin, end = between[0] + EDGE_S, between[1] - EDGE_S
        mine = turns[(tow >= begin) & (tow <= end)]
        lean_seen = float(np.degrees(np.percentile(np.arccos(np.clip(mine[:, 2, 2], -1, 1)), 90))) if len(mine) else 0.0
        if end - begin < HAND_S or lean_seen < 10.0:
            self.say("look", "Antenna map", "not judged: no time in the hands found", f"between the two rounds tilt and turn the board for some minutes ({end - begin:.0f} s and up to {lean_seen:.0f}° found)")
            return
        parts = []
        for k, obs in enumerate(observations, 1):
            parts.append(self.out / f"hand{k}.obs")
            cut(obs, begin, end, parts[-1])
        found = self.out / "map.csv"
        found.unlink(missing_ok=True)
        done = self.solve(parts, self.out / "hand.csv", "--antenna-map-out", found)
        for path in (*parts, self.out / "hand.csv"):
            path.unlink(missing_ok=True)
        mapped = self.out / "attitude_with_map.csv"
        self.solve(observations, mapped, *([] if done.returncode else ["--antenna-map", found]))
        tow_b, turns_b, _ = read_attitude(mapped, self.rotation)
        both = np.intersect1d(np.round(tow, 3), np.round(tow_b, 3))
        keep, keep_b = np.isin(np.round(tow, 3), both), np.isin(np.round(tow_b, 3), both)
        old, new = [Laid(judge, part, tow, turns, keep) for part in rounds], [Laid(judge, part, tow_b, turns_b, keep_b) for part in rounds]

        def crossed(laid: list[Laid]) -> tuple[list[float], np.ndarray]:
            """Each round without the lean that the others found."""
            tried = [one.errors(np.mean([other.lean() for other in laid if other is not one], axis=0)) for one in laid]
            return [v for means, _ in tried for v in means], np.concatenate([e for _, every in tried for e in every])

        raw = [one.errors(np.zeros(3)) for one in old]
        before, (after, epochs) = [v for means, _ in raw for v in means], crossed(new)
        judged = compare_map(before, after)
        judged.update(p95_without=float(np.percentile(np.concatenate([e for _, every in raw for e in every]), 95)), p95_with=float(np.percentile(epochs, 95)),
                      ratio_lean_alone=rms(crossed(old)[0]) / rms(before), harmonics=not done.returncode)
        lean = np.mean([one.lean() for one in new], axis=0)
        apart = float(np.degrees(max(np.linalg.norm(a.lean() - b.lean()) for a in new for b in new)))
        judged["lean_apart_deg"] = apart
        self.say("ok" if apart < APART_DEG else "look", "Both rounds alike", f"the board leans {apart:.1f}° differently in the second", "an antenna moved in between, a wall is near, or the ground is uneven: look, and repeat the test before relying on the map")
        judged["lean_deg"] = np.degrees(lean[:2]).tolist()
        add_lean(found, lean, self.args.antenna)
        self.solve(observations, mapped, "--antenna-map", found)
        result["map"] = judged
        words = f"95 % within {judged['p95_without']:.1f}° without, {judged['p95_with']:.1f}° with; closer at {judged['better_poses']} of {judged['poses']} times at rest"
        self.say({"helps": "ok", "unclear": "look", "hurts": "bad"}[judged["verdict"]], "Antenna map", f"{judged['verdict']}: {words}",
                 "do not use the map" if judged["verdict"] == "hurts" else "no difference that this test can tell from chance")
        if done.returncode:
            self.say("look", "Time in the hands", f"{end - begin:.0f} s and up to {lean_seen:.0f}° gave no pattern, so the map has the constant lean only", "tilt to 20 or 30° to every side while turning, for longer")


def place(text: str) -> list[float]:
    try:
        values = [float(part) for part in text.split(",")]
    except ValueError:
        values = []
    if len(values) != 3 or not np.isfinite(values).all():
        raise argparse.ArgumentTypeError("x,y,z in metres")
    return values


def parse(argv: list[str] | None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(prog="gnss antenna-field-test", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--ubx", type=Path, action="append", default=[], help="what a u-blox receiver sent (RXM-RAWX, RXM-SFRBX); once per antenna")
    parser.add_argument("--obs", type=Path, action="append", default=[], help="or its RINEX observations; needs --nav")
    parser.add_argument("--antenna", type=place, action="append", default=[], metavar="X,Y,Z", help="its place on the board (m; x forward, y left, z up); once per antenna")
    parser.add_argument("--nav", type=Path, help="RINEX orbits (default: those in the u-blox files)")
    parser.add_argument("--out", type=Path, default=Path("field_test"), help="folder for the report, the attitudes and the map (default: field_test)")
    given = list(sys.argv[1:] if argv is None else argv)
    joined, k = [], 0
    while k < len(given):  # a place may begin with a minus, which argparse takes for an option
        pair = given[k] == "--antenna" and k + 1 < len(given)
        joined.append(f"--antenna={given[k + 1]}" if pair else given[k])
        k += 1 + pair
    args = parser.parse_args(joined)
    files = args.ubx or args.obs
    if bool(args.ubx) == bool(args.obs):
        parser.error("give the recordings with --ubx, or with --obs")
    if len(files) != len(args.antenna) or len(files) < 3:
        parser.error("one --antenna per recording, three or more")
    if args.obs and not args.nav:
        parser.error("--obs needs --nav")
    for path in (*files, *([args.nav] if args.nav else [])):
        if not path.is_file():
            parser.error(f"no file {path}")
    return args


def main(argv: list[str] | None = None) -> int:
    args = parse(argv)
    test = Test(args)
    try:
        result = test.go()
    except (RuntimeError, OSError) as error:
        print(f"Error: {error}", file=sys.stderr)
        return 1
    marks = {"ok": "good ", "look": "LOOK ", "bad": "WRONG"}
    lines = []
    for level, name, found, advice in test.checks:
        lines.append(f"{marks[level]}  {name + ':':24}{found}")
        if advice:
            lines.append(f"{'':31}-> {advice}")
    text = "\n".join(lines) + "\n"
    print(text, end="")
    result["checks"] = [dict(zip(("level", "name", "found", "advice"), check)) for check in test.checks]
    (args.out / "report.txt").write_text(text)
    (args.out / "report.json").write_text(json.dumps(result, indent=1) + "\n")
    print(f"-> {args.out}/report.txt, report.json and the attitudes")
    return 1 if any(level == "bad" for level, *_ in test.checks) else 0


if __name__ == "__main__":
    raise SystemExit(main())
