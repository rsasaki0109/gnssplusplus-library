"""Regression tests for gnss_fuse's concise help and TOML config surface."""

from __future__ import annotations

import os
import re
import subprocess
import tempfile
import unittest
from pathlib import Path


def write_without_doppler(source: Path, target: Path) -> None:
    """Copy a RINEX 3 observation file with its Doppler values blanked."""
    codes: dict[str, list[str]] = {}
    system, header, out = "", True, []
    for line in source.read_text(encoding="latin-1").splitlines():
        if header:
            if "SYS / # / OBS TYPES" in line:
                system = line[0] if line[0] != " " else system
                codes.setdefault(system, []).extend(line[6:58].split())
            header = "END OF HEADER" not in line
        elif line[0] != ">":
            row = line.ljust(3 + 16 * len(codes[line[0]]))
            for i, code in enumerate(codes[line[0]]):
                if code[0] == "D":
                    row = row[:3 + 16 * i] + " " * 16 + row[19 + 16 * i:]
            line = row.rstrip()
        out.append(line)
    target.write_text("\n".join(out) + "\n", encoding="latin-1")


def swap_bands(source: Path, target: Path, satellites: tuple[str, ...]) -> None:
    """Exchange the columns of the first two bands of the satellites (prefixes) under an unchanged header."""
    codes: dict[str, list[str]] = {}
    current, header, out = "", True, []
    for line in source.read_text(encoding="latin-1").splitlines():
        if header:
            if "SYS / # / OBS TYPES" in line:
                current = line[0] if line[0] != " " else current
                codes.setdefault(current, []).extend(line[6:58].split())
            header = "END OF HEADER" not in line
        elif line.startswith(satellites):
            system = line[0]
            row = line.ljust(3 + 16 * len(codes[system]))
            cells = {code: row[3 + 16 * i:19 + 16 * i] for i, code in enumerate(codes[system])}
            first, second = list(dict.fromkeys(code[1:] for code in codes[system]))[:2]
            other = {first: second, second: first}
            row = system + line[1:3] + "".join(
                cells[code[0] + other[code[1:]]] if code[1:] in other else cells[code] for code in codes[system])
            line = row.rstrip()
        out.append(line)
    target.write_text("\n".join(out) + "\n", encoding="latin-1")


class GnssFuseCliTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        binary_dir = Path(os.environ["GNSSPP_BINARY_DIR"])
        executable_name = "gnss_fuse.exe" if os.name == "nt" else "gnss_fuse"
        candidates = [
            binary_dir / "apps" / executable_name,
            *(binary_dir / "apps" / config / executable_name
              for config in ("Release", "RelWithDebInfo", "Debug")),
        ]
        cls.executable = next(
            (candidate for candidate in candidates if candidate.is_file()),
            None,
        )
        if cls.executable is None:
            rendered = ", ".join(str(candidate) for candidate in candidates)
            raise RuntimeError(f"gnss_fuse executable not found; checked: {rendered}")

    @classmethod
    def run_fuse(cls, *options: str) -> subprocess.CompletedProcess[str]:
        return subprocess.run(
            [str(cls.executable), *options],
            check=False,
            capture_output=True,
            text=True,
            encoding="utf-8",
            errors="replace",
        )

    def test_default_help_keeps_the_supported_path_concise(self) -> None:
        result = self.run_fuse("--help")

        self.assertEqual(result.returncode, 0, msg=result.stderr)
        self.assertIn("--data-dir <dir>", result.stdout)
        self.assertIn("--config <path>", result.stdout)
        self.assertIn("--navi776-tc", result.stdout)
        self.assertIn("--help-advanced", result.stdout)
        self.assertNotIn("--tc-doppler-sigma", result.stdout)
        self.assertNotIn("--rtk-ins-prior-inflation", result.stdout)
        self.assertLess(len(result.stdout), 5000)

    def test_config_supplies_defaults_and_cli_always_overrides_them(self) -> None:
        with tempfile.TemporaryDirectory(prefix="gnss_fuse_config_") as temp_dir:
            config_path = Path(temp_dir) / "fuse.toml"
            config_path.write_text(
                "\n".join(
                    [
                        "[gnss_fuse]",
                        'gnss_pos = "missing-solution.pos"',
                        'imu = "missing-imu.csv"',
                        "lever_arm = [0.31, 0.0, 0.55]",
                        "navi776_tc = false",
                        "zupt_gnss_speed_gate = false",
                        "base_interp = true",
                        "max_epochs = -1",
                    ]
                ),
                encoding="utf-8",
            )

            result = self.run_fuse(
                "--max-epochs",
                "0",
                "--config",
                str(config_path),
            )

        self.assertEqual(result.returncode, 1)
        self.assertIn("failed to load IMU CSV", result.stderr)
        self.assertNotIn("--max-epochs must be non-negative", result.stderr)

    def test_unknown_config_key_is_rejected_by_the_existing_option_parser(self) -> None:
        with tempfile.TemporaryDirectory(prefix="gnss_fuse_config_") as temp_dir:
            config_path = Path(temp_dir) / "fuse.toml"
            config_path.write_text(
                "[gnss_fuse]\nthis_option_does_not_exist = 1\n",
                encoding="utf-8",
            )

            result = self.run_fuse("--config", str(config_path))

        self.assertEqual(result.returncode, 1)
        self.assertIn("unknown or incomplete argument: --this-option-does-not-exist",
                      result.stderr)

    def test_advanced_help_retains_research_option_discoverability(self) -> None:
        result = self.run_fuse("--help-advanced")

        self.assertEqual(result.returncode, 0, msg=result.stderr)
        self.assertIn("--navi776-tc", result.stdout)
        self.assertIn("--zupt-gnss-speed-gate", result.stdout)
        self.assertIn("--tc-doppler-sigma", result.stdout)
        self.assertIn("--rtk-ins-prior-inflation", result.stdout)
        self.assertIn("--help-advanced", result.stdout)

    def test_zupt_speed_threshold_rejects_non_finite_or_negative_values(self) -> None:
        result = self.run_fuse(
            "--imu", "missing-imu.csv",
            "--gnss-pos", "missing-solution.pos",
            "--zupt-gnss-speed-threshold-mps", "-1",
        )
        self.assertEqual(result.returncode, 1)
        self.assertIn(
            "--zupt-gnss-speed-threshold-mps must be finite and non-negative",
            result.stderr,
        )
        # Non-finite values are refused by the number parser itself.
        result = self.run_fuse(
            "--imu", "missing-imu.csv",
            "--gnss-pos", "missing-solution.pos",
            "--zupt-gnss-speed-threshold-mps", "nan",
        )
        self.assertEqual(result.returncode, 1)
        self.assertIn("invalid number for --zupt-gnss-speed-threshold-mps: nan", result.stderr)

    def test_velocity_reanchor_options_reject_invalid_values(self) -> None:
        result = self.run_fuse(
            "--imu", "missing-imu.csv",
            "--gnss-pos", "missing-solution.pos",
            "--max-consecutive-velocity-gate-rejections", "-1",
        )
        self.assertEqual(result.returncode, 1)
        self.assertIn(
            "--max-consecutive-velocity-gate-rejections must be non-negative",
            result.stderr,
        )

        result = self.run_fuse(
            "--imu", "missing-imu.csv",
            "--gnss-pos", "missing-solution.pos",
            "--max-gnss-velocity-reanchor-mps", "-1",
        )
        self.assertEqual(result.returncode, 1)
        self.assertIn(
            "--max-gnss-velocity-reanchor-mps must be finite and non-negative",
            result.stderr,
        )
        result = self.run_fuse(
            "--imu", "missing-imu.csv",
            "--gnss-pos", "missing-solution.pos",
            "--max-gnss-velocity-reanchor-mps", "nan",
        )
        self.assertEqual(result.returncode, 1)
        self.assertIn("invalid number for --max-gnss-velocity-reanchor-mps: nan", result.stderr)

    def test_rtk_hold_and_fix_satellite_options_mirror_gnss_solve(self) -> None:
        result = self.run_fuse("--help-advanced")
        self.assertEqual(result.returncode, 0)
        self.assertIn("--hold-kalman-update", result.stdout)
        self.assertIn("--min-fix-satellites <k>", result.stdout)

        result = self.run_fuse(
            "--imu", "missing-imu.csv",
            "--gnss-pos", "missing-solution.pos",
            "--min-fix-satellites", "-1",
        )
        self.assertEqual(result.returncode, 1)
        self.assertIn("--min-fix-satellites must be >= 0", result.stderr)

        result = self.run_fuse(
            "--max-epochs", "0",
            "--imu", "missing-imu.csv",
            "--gnss-pos", "missing-solution.pos",
            "--hold-kalman-update",
            "--hold-kalman-update-validated-only",
            "--min-fix-satellites", "4",
        )
        self.assertEqual(result.returncode, 1)
        self.assertIn("failed to load IMU CSV", result.stderr)

    def test_validated_only_kalman_hold_requires_the_kalman_hold(self) -> None:
        result = self.run_fuse("--help-advanced")
        self.assertIn("--hold-kalman-update-validated-only", result.stdout)

        result = self.run_fuse(
            "--imu", "missing-imu.csv",
            "--gnss-pos", "missing-solution.pos",
            "--hold-kalman-update-validated-only",
        )
        self.assertEqual(result.returncode, 1)
        self.assertIn(
            "--hold-kalman-update-validated-only requires --hold-kalman-update",
            result.stderr,
        )

    def test_consider_before_heading_latch_is_an_advanced_opt_in(self) -> None:
        result = self.run_fuse("--help")
        self.assertNotIn("--consider-before-heading-latch", result.stdout)
        result = self.run_fuse("--help-advanced")
        self.assertIn("--consider-before-heading-latch", result.stdout)

        # Parsed as a plain flag, so the run reaches the input loader.
        result = self.run_fuse(
            "--imu", "missing-imu.csv",
            "--gnss-pos", "missing-solution.pos",
            "--consider-before-heading-latch",
        )
        self.assertEqual(result.returncode, 1)
        self.assertIn("failed to load IMU CSV", result.stderr)

        # A TOML true maps to the flag; false is rejected like other default-off flags.
        with tempfile.TemporaryDirectory(prefix="gnss_fuse_config_") as temp_dir:
            config_path = Path(temp_dir) / "fuse.toml"
            config_path.write_text(
                "[gnss_fuse]\n"
                'gnss_pos = "missing-solution.pos"\n'
                'imu = "missing-imu.csv"\n'
                "consider_before_heading_latch = true\n",
                encoding="utf-8",
            )
            result = self.run_fuse("--config", str(config_path))
            self.assertEqual(result.returncode, 1)
            self.assertIn("failed to load IMU CSV", result.stderr)

            config_path.write_text(
                "[gnss_fuse]\nconsider_before_heading_latch = false\n",
                encoding="utf-8",
            )
            result = self.run_fuse("--config", str(config_path))
            self.assertEqual(result.returncode, 1)
            self.assertIn("boolean false is not supported", result.stderr)

    def test_vehicle_attitude_preset_is_its_options(self) -> None:
        listed = self.run_fuse("--help-advanced").stdout.split("replaces them all:\n")[1]
        expanded = listed.split("\n  --ratio <value>")[0].split()
        # The options arm of docs/output_options_holdout_v2.md, whose flags are in the first version.
        contract = Path(__file__).resolve().parents[1] / "docs" / "output_options_holdout.md"
        text = contract.read_text(encoding="utf-8")
        flags = text.split("```text\n")[1].split("```")[0].split()
        flags += text.split("- **options:** adds `")[1].split("`")[0].split()
        self.assertEqual(expanded, flags)

        inputs = ("--imu", "missing-imu.csv", "--rover", "missing-rover.obs", "--nav", "missing.nav")
        base = ("--base", "missing-base.obs")
        preset = ("--preset", "vehicle-attitude")
        for arguments, message in (
            ((*inputs, *base, *preset), "failed to load"),
            ((*inputs, *preset), "--preset vehicle-attitude requires --base"),
            # The last --preset counts, and options win from either side.
            ((*inputs, *preset, "--preset", "low-cost"), "failed to load"),
            ((*inputs, *base, "--min-fix-satellites", "-1", *preset), "--min-fix-satellites must be >= 0"),
            ((*inputs, *base, "--no-independent-output-filter", *preset), "needs the independent output filter"),
        ):
            result = self.run_fuse(*arguments)
            self.assertEqual(result.returncode, 1, msg=arguments)
            self.assertIn(message, result.stderr, msg=arguments)

        with tempfile.TemporaryDirectory(prefix="gnss_fuse_config_") as temp_dir:
            config_path = Path(temp_dir) / "fuse.toml"
            config_path.write_text('[gnss_fuse]\npreset = "vehicle-attitude"\n', encoding="utf-8")
            result = self.run_fuse("--config", str(config_path), *inputs)
            self.assertIn("--preset vehicle-attitude requires --base", result.stderr)

    def test_vehicle_attitude_outage_preset_adds_its_options(self) -> None:
        listed = self.run_fuse("--help-advanced").stdout.split("tunnels these as well:\n")[1]
        added = listed.split("\n  --preset vehicle-attitude ")[0].split()
        # docs/navi776_techniques.md: "a sixth option", "A stand-still the filter does not believe",
        # "Gyros noisier than the table says" and "A wrong Doppler velocity at the heading latch".
        self.assertEqual(added, ["--output-outage-return", "10", "--output-rest-by-vibration",
                                 "--output-rest-overrides-speed", "--rtk-reseed-after-spp-gate", "--output-reseed-settle", "10",
                                 "--output-rest-level-covariance", "--output-heading-hold-steady-rate",
                                 "--output-gyro-noise-from-rest", "--output-doppler-robust"])
        inputs = ("--imu", "missing-imu.csv", "--rover", "missing-rover.obs", "--nav", "missing.nav")
        base = ("--base", "missing-base.obs")
        preset = ("--preset", "vehicle-attitude-outage")
        for arguments, message in (
            ((*inputs, *base, *preset), "failed to load"),
            ((*inputs, *preset), "--preset vehicle-attitude-outage requires --base"),
            ((*inputs, *preset, "--preset", "low-cost"), "failed to load"),
            ((*inputs, *preset, "--preset", "vehicle-attitude"), "--preset vehicle-attitude requires --base"),
            ((*inputs, *base, "--output-outage-return", "4", *preset), "--output-outage-return must be from 5"),
        ):
            result = self.run_fuse(*arguments)
            self.assertEqual(result.returncode, 1, msg=arguments)
            self.assertIn(message, result.stderr, msg=arguments)

    def test_independent_output_filter_comes_with_navi776_tc_and_has_an_opt_out(self) -> None:
        result = self.run_fuse("--help")
        self.assertNotIn("--independent-output-filter", result.stdout)
        result = self.run_fuse("--help-advanced")
        self.assertIn("--independent-output-filter", result.stdout)
        self.assertIn("--no-independent-output-filter", result.stdout)
        self.assertIn("and --independent-output-filter with --base", result.stdout)

        # The explicit flag still needs the epoch SPP velocity of the RTK path.
        result = self.run_fuse(
            "--imu", "missing-imu.csv",
            "--gnss-pos", "missing-solution.pos",
            "--independent-output-filter",
        )
        self.assertEqual(result.returncode, 1)
        self.assertIn("--independent-output-filter requires --base", result.stderr)

        rtk_inputs = ("--imu", "missing-imu.csv", "--rover", "missing-rover.obs",
                      "--base", "missing-base.obs", "--nav", "missing.nav")

        # The preset only asks for it: without --base it stays off instead of
        # failing, so those runs still reach the input loader.
        for arguments in (
            ("--imu", "missing-imu.csv", "--gnss-pos", "missing-solution.pos", "--navi776-tc"),
            (*rtk_inputs, "--navi776-tc"),
            (*rtk_inputs, "--no-independent-output-filter", "--navi776-tc"),
            (*rtk_inputs, "--independent-output-filter", "--no-independent-output-filter"),
        ):
            result = self.run_fuse(*arguments)
            self.assertEqual(result.returncode, 1, msg=arguments)
            self.assertIn("failed to load", result.stderr, msg=arguments)
            self.assertNotIn("independent-output-filter", result.stderr, msg=arguments)

        with tempfile.TemporaryDirectory(prefix="gnss_fuse_config_") as temp_dir:
            config_path = Path(temp_dir) / "fuse.toml"
            for value in ("true", "false"):
                config_path.write_text(
                    "[gnss_fuse]\n"
                    'imu = "missing-imu.csv"\n'
                    'rover = "missing-rover.obs"\n'
                    'base = "missing-base.obs"\n'
                    'nav = "missing.nav"\n'
                    "navi776_tc = true\n"
                    f"independent_output_filter = {value}\n",
                    encoding="utf-8",
                )
                result = self.run_fuse("--config", str(config_path))
                self.assertEqual(result.returncode, 1, msg=value)
                self.assertNotIn("unknown or incomplete argument", result.stderr, msg=value)
                self.assertNotIn("boolean false is not supported", result.stderr, msg=value)
                self.assertNotIn("requires --base", result.stderr, msg=value)

            # A config false is overridden by the command line, as for every option.
            config_path.write_text(
                "[gnss_fuse]\n"
                'imu = "missing-imu.csv"\n'
                'gnss_pos = "missing-solution.pos"\n'
                "independent_output_filter = false\n",
                encoding="utf-8",
            )
            result = self.run_fuse("--config", str(config_path), "--independent-output-filter")
            self.assertEqual(result.returncode, 1)
            self.assertIn("--independent-output-filter requires --base", result.stderr)

    def test_attitude_csv_sigma_columns_and_boresight(self) -> None:
        """40 s PPC Tokyo fixture: sigma columns, identity and 1-degree boresight."""
        fixture = Path(__file__).resolve().parent / "fixtures" / "realtime_stress"
        convert = self.executable.with_name(self.executable.name.replace("gnss_fuse", "gnss_convert"))
        with tempfile.TemporaryDirectory(prefix="gnss_fuse_attitude_") as temp:
            work = Path(temp)
            for args in (("rover.rtcm", "--obs-out", "rover.obs"),
                         ("base.rtcm", "--obs-out", "base.obs", "--nav-out", "base.nav")):
                subprocess.run([str(convert), "--input", str(fixture / args[0]), "--format", "rtcm",
                                "--gps-week", "2324", "--quiet",
                                *(str(work / a) if a.endswith((".obs", ".nav")) else a for a in args[1:])],
                               check=True, capture_output=True)

            def fuse(tag: str, *extra: str) -> list[list[float]]:
                result = self.run_fuse(
                    "--rover", str(work / "rover.obs"), "--base", str(work / "base.obs"),
                    "--nav", str(work / "base.nav"), "--imu", str(fixture / "imu.csv"),
                    "--lever-arm", "0.31,0,0.55", "--navi776-tc", "--quiet",
                    "--out", str(work / f"{tag}.pos"), "--attitude-csv", str(work / f"{tag}.csv"), *extra)
                self.assertEqual(result.returncode, 0, result.stderr)
                lines = (work / f"{tag}.csv").read_text(encoding="utf-8").splitlines()
                mounting = ",mounting_yaw_deg,mounting_yaw_sigma_deg" if "--output-mounting-yaw" in extra else ""
                if "--attitude-mounting-pitch" in extra:
                    mounting += ",mounting_pitch_deg,mounting_pitch_sigma_deg"
                self.assertEqual(lines[0], "gps_week,tow,roll_deg,pitch_deg,yaw_deg,"
                                           "roll_sigma_deg,pitch_sigma_deg,yaw_sigma_deg" + mounting)
                return [[float(v) for v in line.split(",")] for line in lines[1:]]

            plain = fuse("plain")
            self.assertGreater(len(plain), 150)
            # Unknown heading before the latch, a few degrees after it.
            self.assertGreater(plain[0][7], 90.0)
            self.assertLess(plain[-1][7], 10.0)
            identity = fuse("identity", "--imu-boresight-rpy-deg", "0,0,0")
            self.assertEqual((work / "plain.pos").read_bytes(), (work / "identity.pos").read_bytes())
            self.assertEqual(plain, identity)
            # Without Doppler the heading cannot latch; that must not be silent.
            command = ("--base", str(work / "base.obs"), "--nav", str(work / "base.nav"),
                       "--imu", str(fixture / "imu.csv"), "--navi776-tc", "--quiet",
                       "--out", str(work / "x.pos"), "--attitude-csv", str(work / "x.csv"))
            self.assertNotIn("Doppler", self.run_fuse("--rover", str(work / "rover.obs"), *command).stderr)
            write_without_doppler(work / "rover.obs", work / "nodoppler.obs")
            result = self.run_fuse("--rover", str(work / "nodoppler.obs"), *command)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn("no epoch has a Doppler velocity", result.stderr)
            self.assertGreater(float((work / "x.csv").read_text(encoding="utf-8").splitlines()[-1].split(",")[7]), 90.0)
            # The course between RTK positions can stand in for it, but not in this clip, which
            # reaches 3 m/s for a few seconds only; the unit test and the docs have the effect.
            loud = [a for a in command if a != "--quiet"] + ["--output-heading-from-positions"]
            for name, source in (("nodoppler.obs", "nothing"), ("rover.obs", "Doppler velocity")):
                result = self.run_fuse("--rover", str(work / name), *loud)
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertIn(f"Heading latched from: {source}\n", result.stdout)
                self.assertIn("Returns to the RTK position before the heading latch", result.stdout)
                self.assertEqual("never aligned" in result.stderr, source == "nothing")
            # The closed-loop INS restarts from the Doppler velocity only where the two differ by more
            # than the limit, and both options change nothing else.
            rtk = {}
            for limit in ("0", "1000", "0.01"):
                extra = [a for a in command if a != "--quiet"] + ["--rtk-pos-out", str(work / "x.rtk")]
                result = self.run_fuse("--rover", str(work / "rover.obs"), *extra, "--tc-velocity-check", limit)
                self.assertEqual(result.returncode, 0, result.stderr)
                rtk[limit] = (work / "x.rtk").read_bytes()
                found = re.search(r"restarted from the Doppler velocity: (\d+) epochs", result.stdout)
                self.assertEqual(found is None, limit == "0")
                if found:
                    self.assertEqual(int(found.group(1)) > 0, limit == "0.01")
            self.assertEqual(rtk["0"], rtk["1000"])
            self.assertNotEqual(rtk["0"], rtk["0.01"])
            result = self.run_fuse("--rover", "r", "--nav", "n", "--imu", "i", "--base", "b", "--out", "o",
                                   "--tc-velocity-check", "2")
            self.assertIn("--tc-velocity-check requires --tc-closed-loop", result.stderr)
            # The RTK options taken over from `gnss solve` reach the solver, and 0 is off.
            for option, value in (("--phase-motion-slip-threshold", "0.05"),
                                  ("--low-ratio-guard-threshold", "1e9")):
                for given in ("0", value):
                    extra = [a for a in command if a != "--quiet"] + ["--rtk-pos-out", str(work / "x.rtk")]
                    result = self.run_fuse("--rover", str(work / "rover.obs"), *extra, option, given,
                                           "--low-ratio-min-fixed-ambiguities", "99")
                    self.assertEqual(result.returncode, 0, result.stderr)
                    self.assertEqual((work / "x.rtk").read_bytes() == rtk["0"], given == "0", option)
            # The estimated error of the FLOAT positions reaches the output filter only.
            streams = []
            for extra in ((), ("--output-float-covariance",)):
                loud = [a for a in command if a != "--quiet"] + ["--rtk-pos-out", str(work / "x.rtk"),
                                                                 "--ratio", "1e9", *extra]  # FLOAT only
                result = self.run_fuse("--rover", str(work / "rover.obs"), *loud)
                self.assertEqual(result.returncode, 0, result.stderr)
                streams.append(((work / "x.rtk").read_bytes(), (work / "x.pos").read_bytes()))
                found = re.search(r"FLOAT positions with an estimated error: (\d+) epochs", result.stdout)
                self.assertEqual(found is not None, bool(extra))
            self.assertGreater(int(found.group(1)), 100)
            self.assertEqual(streams[0][0], streams[1][0])
            self.assertNotEqual(streams[0][1], streams[1][1])
            self.assertIn("--output-float-covariance needs", self.run_fuse("--output-float-covariance").stderr)
            # So does the lowered sigma of the Doppler velocity.
            loud = [a for a in command if a != "--quiet"] + ["--rtk-pos-out", str(work / "x.rtk"), "--ratio", "1e9"]
            result = self.run_fuse("--rover", str(work / "rover.obs"), *loud, "--output-doppler-sigma-from-imu")
            self.assertEqual(result.returncode, 0, result.stderr)
            found = re.search(r"Doppler velocities with a lowered sigma: (\d+) epochs", result.stdout)
            self.assertGreater(int(found.group(1)), 10)
            self.assertEqual(streams[0][0], (work / "x.rtk").read_bytes())
            self.assertNotEqual(streams[0][1], (work / "x.pos").read_bytes())
            self.assertIn("--output-doppler-sigma-from-imu needs",
                          self.run_fuse("--output-doppler-sigma-from-imu").stderr)
            # Signals under the wrong label: a warning if it is the header, and an
            # option that leaves them out when enough others remain.
            swapped = ("--rover", str(work / "swapped.obs"), *command)
            swap_bands(work / "rover.obs", work / "swapped.obs", ("G",))
            result = self.run_fuse(*swapped)
            self.assertIn("G signal at 1575.42 MHz does not match its code range", result.stderr)
            self.assertIn("the heading was never aligned", result.stderr)
            # The guard reaches the output filter and leaves the RTK stream alone. (The clip is
            # too short to drift far; the unit test and the docs have the effect.)
            streams = []
            for extra in ((), ("--output-prelatch-guard",)):
                self.run_fuse(*swapped, "--rtk-pos-out", str(work / "x.rtk"), *extra)
                streams.append(((work / "x.rtk").read_bytes(), (work / "x.pos").read_bytes()))
            self.assertEqual(streams[0][0], streams[1][0])
            self.assertNotEqual(streams[0][1], streams[1][1])
            result = self.run_fuse("--output-prelatch-guard")
            self.assertIn("--output-prelatch-guard needs", result.stderr)
            swap_bands(work / "rover.obs", work / "swapped.obs", ("G05", "G13"))
            self.assertIn("the heading was never aligned", self.run_fuse(*swapped).stderr)
            result = self.run_fuse(*swapped, "--output-doppler-label-check")
            self.assertNotIn("Warning", result.stderr)
            self.assertLess(float((work / "x.csv").read_text(encoding="utf-8").splitlines()[-1].split(",")[7]), 10.0)
            # On correctly labelled signals the option changes nothing.
            fuse("checked", "--output-doppler-label-check")
            for name in ("plain.pos", "plain.csv"):
                self.assertEqual((work / name).read_bytes(), (work / name.replace("plain", "checked")).read_bytes())
            # Another Doppler velocity moves the output but not the RTK stream.
            fuse("robust", "--output-doppler-robust", "--rtk-pos-out", str(work / "robust.rtk"))
            fuse("again", "--rtk-pos-out", str(work / "again.rtk"))
            self.assertEqual((work / "robust.rtk").read_bytes(), (work / "again.rtk").read_bytes())
            self.assertNotEqual((work / "robust.pos").read_bytes(), (work / "plain.pos").read_bytes())
            # The limit at the latch: 3 deg is the short form, and a tighter one is another output.
            for name, extra in (("limit", ("--output-latch-tilt-limit",)), ("three", ("--output-latch-tilt-sigma", "3")),
                                ("tight", ("--output-latch-tilt-sigma", "0.01")),
                                ("order", ("--output-latch-tilt-sigma", "0.01", "--output-latch-tilt-limit")),
                                ("keep", ("--output-latch-tilt-sigma", "0.01", "--output-latch-tilt-keep-correlations"))):
                fuse(name, *extra)
            read = {name: (work / f"{name}.csv").read_bytes() for name in ("limit", "three", "tight", "order", "keep")}
            self.assertEqual(read["limit"], read["three"])
            self.assertNotEqual(read["tight"], read["three"])
            self.assertEqual(read["tight"], read["order"])
            self.assertNotEqual(read["tight"], read["keep"])
            fuse("rest", "--output-rest-level-covariance", "--rtk-pos-out", str(work / "rest.rtk"))
            self.assertEqual((work / "rest.rtk").read_bytes(), (work / "again.rtk").read_bytes())
            fuse("turn", "--output-latch-turn-covariance", "--rtk-pos-out", str(work / "turn.rtk"))
            self.assertEqual((work / "turn.rtk").read_bytes(), (work / "again.rtk").read_bytes())
            fuse("course", "--output-latch-course-sigma", "5", "--rtk-pos-out", str(work / "course.rtk"))
            self.assertEqual((work / "course.rtk").read_bytes(), (work / "again.rtk").read_bytes())
            for bad in ("0", "-1", "31", "nan"):
                self.assertIn("must be above 0 and at most 30", self.run_fuse("--output-latch-course-sigma", bad).stderr)
            fuse("vibration", "--output-rest-by-vibration", "--rtk-pos-out", str(work / "vibration.rtk"))
            self.assertEqual((work / "vibration.rtk").read_bytes(), (work / "again.rtk").read_bytes())
            self.assertIn("needs the independent output filter", self.run_fuse("--output-rest-by-vibration").stderr)
            fuse("overrides", "--output-rest-by-vibration", "--output-rest-overrides-speed", "--rtk-pos-out", str(work / "overrides.rtk"))
            self.assertEqual((work / "overrides.rtk").read_bytes(), (work / "again.rtk").read_bytes())
            self.assertIn("needs --output-rest-by-vibration", self.run_fuse("--output-rest-overrides-speed").stderr)
            fuse("noise", "--output-gyro-noise-from-rest", "--rtk-pos-out", str(work / "noise.rtk"))
            self.assertEqual((work / "noise.rtk").read_bytes(), (work / "again.rtk").read_bytes())
            self.assertIn("needs the independent output filter", self.run_fuse("--output-gyro-noise-from-rest").stderr)
            # --outage-output writes only where epochs are missing: here none are.
            fuse("carried", "--outage-output", "0.2", "--rtk-pos-out", str(work / "carried.rtk"))
            for kind in ("rtk", "pos"):
                self.assertEqual((work / f"carried.{kind}").read_bytes(), (work / f"plain.{kind}" if kind == "pos" else work / "again.rtk").read_bytes())
            # The same drive with 6 s of rover epochs taken out.
            text = (work / "rover.obs").read_text(encoding="ascii")
            header, _, body = text.partition("END OF HEADER")
            epochs = body.split("\n> ")
            seconds = [float(e.split()[3]) * 3600 + float(e.split()[4]) * 60 + float(e.split()[5]) for e in epochs[1:]]
            hole = (seconds[0] + 20.0, seconds[0] + 26.0)
            kept = [e for e, t in zip(epochs[1:], seconds) if not hole[0] < t < hole[1]]
            (work / "hole.obs").write_text(header + "END OF HEADER" + "\n> ".join([epochs[0], *kept]), encoding="ascii")
            bare = fuse("bare", "--rover", str(work / "hole.obs"))
            carried = fuse("filled", "--rover", str(work / "hole.obs"), "--outage-output", "0.2")
            self.assertGreater(max(b[1] - a[1] for a, b in zip(bare, bare[1:])), 5.5)
            self.assertLess(max(b[1] - a[1] for a, b in zip(carried, carried[1:])), 0.41)
            self.assertGreater(min(b[1] - a[1] for a, b in zip(carried, carried[1:])), 0.05)
            self.assertEqual([row for row in carried if row in bare], bare)
            rows = {k: (work / f"{k}.pos").read_text(encoding="utf-8").splitlines() for k in ("bare", "filled")}
            self.assertEqual(len(rows["filled"]) - len(rows["bare"]), len(carried) - len(bare))
            self.assertLessEqual(set(rows["bare"]), set(rows["filled"]))
            for bad in ("0", "0.04", "1.1", "nan"):
                self.assertIn("must be from 0.05 to 1", self.run_fuse("--outage-output", bad).stderr)
            self.assertIn("needs --base", self.run_fuse("--outage-output", "0.2").stderr)
            fuse("return", "--output-lateral-constraint", "--output-outage-return", "10", "--rtk-pos-out", str(work / "return.rtk"))
            self.assertEqual((work / "return.rtk").read_bytes(), (work / "again.rtk").read_bytes())
            for bad in ("0", "4", "601", "nan"):
                self.assertIn("must be from 5 to 600", self.run_fuse("--output-outage-return", bad).stderr)
            self.assertIn("needs --output-lateral-constraint",
                          self.run_fuse("--output-outage-return", "10").stderr)
            # Without an outage there is no restart: nothing changes.
            fuse("settle", "--rtk-reseed-after-spp-gate", "--output-reseed-settle", "10", "--rtk-pos-out", str(work / "settle.rtk"))
            self.assertEqual((work / "settle.rtk").read_bytes(), (work / "again.rtk").read_bytes())
            self.assertEqual((work / "settle.pos").read_bytes(), (work / "plain.pos").read_bytes())
            for bad in ("0", "-1", "61", "nan"):
                self.assertIn("must be above 0 and at most 60", self.run_fuse("--output-reseed-settle", bad).stderr)
            self.assertIn("needs --rtk-reseed-after-spp-gate", self.run_fuse("--output-reseed-settle", "10").stderr)
            for option in (("--output-rest-level-covariance",), ("--output-latch-turn-covariance",),
                           ("--output-latch-course-sigma", "5")):
                self.assertIn("need the independent output filter", self.run_fuse(*option).stderr)
            for bad in ("0", "-1", "91", "nan"):
                self.assertIn("must be above 0 and at most 90", self.run_fuse("--output-latch-tilt-sigma", bad).stderr)
            self.assertIn("--output-latch-tilt-sigma need", self.run_fuse("--output-latch-tilt-sigma", "10").stderr)
            # A +1 degree pitch mount: the vehicle-frame pitch reads about 1 degree lower.
            tilted = fuse("tilted", "--imu-boresight-rpy-deg", "0,1,0")
            shift = [t[3] - p[3] for t, p in zip(tilted[:40], plain[:40])]  # parked
            self.assertAlmostEqual(sum(shift) / len(shift), -1.0, delta=0.05)
            # The sigma floor changes the reported sigma only, in quadrature.
            floored = fuse("floored", "--attitude-sigma-floor-deg", "0.2,0.3,1.5")
            self.assertEqual((work / "plain.pos").read_bytes(), (work / "floored.pos").read_bytes())
            for f, p in zip(floored, plain):
                self.assertEqual(f[:5], p[:5])
                for k, floor in zip((5, 6, 7), (0.2, 0.3, 1.5)):
                    self.assertAlmostEqual(f[k], (p[k] ** 2 + floor ** 2) ** 0.5, delta=2e-4)
            # The scaling only raises the yaw sigma, from the heading latch on.
            scaled = fuse("scaled", "--attitude-yaw-sigma-scaling")
            self.assertEqual((work / "plain.pos").read_bytes(), (work / "scaled.pos").read_bytes())
            self.assertEqual([row[:7] for row in scaled], [row[:7] for row in plain])
            self.assertTrue(all(s[7] >= p[7] for s, p in zip(scaled, plain)))
            self.assertEqual(scaled[0], plain[0])
            self.assertGreater(scaled[-1][7], plain[-1][7])
            # The same option for roll and pitch leaves the yaw sigma alone.
            level = fuse("level", "--attitude-tilt-sigma-scaling")
            self.assertEqual((work / "plain.pos").read_bytes(), (work / "level.pos").read_bytes())
            self.assertEqual([row[:5] + row[7:] for row in level], [row[:5] + row[7:] for row in plain])
            self.assertTrue(all(s[k] >= p[k] for s, p in zip(level, plain) for k in (5, 6)))
            self.assertGreater(level[-1][5], plain[-1][5])
            # The mounting pitch is two more columns. This drive stays below the 5 m/s it
            # needs, so they keep the prior (FusionProcessorSyntheticTest covers the angle).
            pitched = fuse("pitched", "--attitude-mounting-pitch")
            self.assertEqual((work / "plain.pos").read_bytes(), (work / "pitched.pos").read_bytes())
            self.assertEqual([row[:8] for row in pitched], plain)
            self.assertTrue(all(row[8:] == [0.0, 3.0] for row in pitched))
            # The sideways constraint acts after the heading latch only, on the
            # output filter only (same RTK stream), and tightens the heading.
            fuse("rtk_plain", "--rtk-pos-out", str(work / "plain.rtk"))
            held = fuse("held", "--output-lateral-constraint", "--rtk-pos-out", str(work / "held.rtk"))
            self.assertEqual((work / "plain.rtk").read_bytes(), (work / "held.rtk").read_bytes())
            latch = next(i for i, row in enumerate(plain) if row[7] < 30.0)
            self.assertEqual(held[:latch], plain[:latch])
            self.assertNotEqual(held[latch + 5:], plain[latch + 5:])
            self.assertLess(held[-1][7], plain[-1][7])
            result = self.run_fuse(
                "--rover", str(work / "rover.obs"), "--nav", str(work / "base.nav"),
                "--imu", str(fixture / "imu.csv"), "--output-lateral-constraint")
            self.assertNotEqual(result.returncode, 0)
            self.assertIn("--output-lateral-constraint needs", result.stderr)
            # The mounting angle needs that constraint and leaves the RTK stream alone.
            mounted = fuse("mounted", "--output-lateral-constraint", "--output-mounting-yaw",
                           "--rtk-pos-out", str(work / "mounted.rtk"))
            self.assertEqual((work / "plain.rtk").read_bytes(), (work / "mounted.rtk").read_bytes())
            self.assertEqual([row[:8] for row in mounted[:latch]], plain[:latch])
            self.assertEqual(mounted[0][8:], [0.0, 3.0])
            self.assertLess(mounted[-1][9], 3.0)
            # The fixture never goes 5 m/s, so the direction of travel stays unknown and nothing changes.
            self.assertEqual(fuse("vertical", "--output-lateral-constraint", "--output-outage-vertical"),
                             fuse("sideways", "--output-lateral-constraint"))
            result = self.run_fuse("--output-outage-vertical")
            self.assertNotEqual(result.returncode, 0)
            self.assertIn("--output-outage-vertical needs", result.stderr)
            result = self.run_fuse("--output-mounting-yaw")
            self.assertNotEqual(result.returncode, 0)
            self.assertIn("--output-mounting-yaw needs", result.stderr)
            # The heading hold acts after the latch only, on the output filter only.
            parked = fuse("parked", "--output-heading-hold", "--rtk-pos-out", str(work / "parked.rtk"))
            self.assertEqual((work / "plain.rtk").read_bytes(), (work / "parked.rtk").read_bytes())
            self.assertEqual(parked[:latch], plain[:latch])
            result = self.run_fuse(
                "--rover", str(work / "rover.obs"), "--nav", str(work / "base.nav"),
                "--imu", str(fixture / "imu.csv"), "--output-heading-hold")
            self.assertNotEqual(result.returncode, 0)
            self.assertIn("--output-heading-hold needs", result.stderr)
            result = self.run_fuse("--attitude-sigma-floor-deg", "0.1,-1,0")
            self.assertNotEqual(result.returncode, 0)
            self.assertIn("--attitude-sigma-floor-deg", result.stderr)

    def test_heading_latch_direction_check_is_an_advanced_opt_in(self) -> None:
        result = self.run_fuse("--help")
        self.assertNotIn("--heading-latch-direction-check", result.stdout)
        result = self.run_fuse("--help-advanced")
        self.assertIn("--heading-latch-direction-check", result.stdout)

        # A plain flag in every mode: the run reaches the input loader.
        for extra in ((), ("--navi776-tc",), ("--independent-output-filter",)):
            result = self.run_fuse(
                "--imu", "missing-imu.csv",
                "--rover", "missing-rover.obs", "--base", "missing-base.obs", "--nav", "missing.nav",
                "--heading-latch-direction-check", *extra,
            )
            self.assertEqual(result.returncode, 1, msg=extra)
            self.assertIn("failed to load IMU CSV", result.stderr, msg=extra)
        result = self.run_fuse(
            "--imu", "missing-imu.csv", "--gnss-pos", "missing-solution.pos",
            "--heading-latch-direction-check",
        )
        self.assertEqual(result.returncode, 1)
        self.assertIn("failed to load IMU CSV", result.stderr)

        with tempfile.TemporaryDirectory(prefix="gnss_fuse_config_") as temp_dir:
            config_path = Path(temp_dir) / "fuse.toml"
            config_path.write_text(
                "[gnss_fuse]\n"
                'gnss_pos = "missing-solution.pos"\n'
                'imu = "missing-imu.csv"\n'
                "heading_latch_direction_check = true\n",
                encoding="utf-8",
            )
            result = self.run_fuse("--config", str(config_path))
            self.assertEqual(result.returncode, 1)
            self.assertIn("failed to load IMU CSV", result.stderr)

            config_path.write_text(
                "[gnss_fuse]\nheading_latch_direction_check = false\n",
                encoding="utf-8",
            )
            result = self.run_fuse("--config", str(config_path))
            self.assertEqual(result.returncode, 1)
            self.assertIn("boolean false is not supported", result.stderr)

if __name__ == "__main__":
    unittest.main()
