#!/usr/bin/env python3
"""Assemble the browser GUI (web/) with the WebAssembly tools into a static site.

    python3 wasm/assemble_site.py --dist build-wasm/wasm/dist --out site/app

Layout of --out:

    index.html, css/, js/      the GUI (web/, without its tests)
    wasm/<tool>.js|.wasm       the Emscripten build (wasm/CMakeLists.txt)
    wasm/build-info.json       version / commit shown in the status bar
    samples/                   demo inputs copied from tracked fixtures
    licenses/                  terms of the data inside the wasm tools
    vendor/three/              three.js with its licence (attitude.html, antennas.html, drone.html)

The result needs no server-side support: any static host (GitHub Pages,
``python3 -m http.server``) can serve it.
"""

from __future__ import annotations

import argparse
import json
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
WEB_DIR = ROOT / "web"
TOOLS = ("gnss_convert", "gnss_rinex_info", "gnss_visibility", "gnss_spp", "gnss_solve", "gnss_fuse", "gnss_ppp", "gnss_fgo",
         "gnss_signal_sim", "gnss_signal_rx", "gnss_city_visibility", "gnss_multi_antenna")
# Sample inputs offered by the GUI ("Load files" / "Run demo pipeline").
SAMPLES = {
    "rover.rtcm": "tests/fixtures/realtime_stress/rover.rtcm",
    "base.rtcm": "tests/fixtures/realtime_stress/base.rtcm",
    "reference.csv": "tests/fixtures/realtime_stress/reference.csv",
    "imu.csv": "tests/fixtures/realtime_stress/imu.csv",
    "synthetic_ppp.obs": "demo/fixtures/synthetic_ppp.obs",
    "synthetic_ppp.sp3": "demo/fixtures/synthetic_ppp.sp3",
    "synthetic_ppp.clk": "demo/fixtures/synthetic_ppp.clk",
    "signal_sim.nav": "tests/fixtures/signal_sim/base.nav",
    "sky_2024205.nav": "tests/fixtures/sky_forecast/brdc_2024205_thin.nav",
    "phone_spoofed.txt": "tests/fixtures/interference/pixel5a_spoof.txt",
    "phone_bus.txt": "tests/fixtures/interference/bus_normal.txt",
    "tokyo_run1.att.csv": "tests/fixtures/attitude_view/tokyo_run1.att.csv",
    "tokyo_run1.pos": "tests/fixtures/attitude_view/tokyo_run1.pos",
    "outage_reference.att.csv": "tests/fixtures/attitude_view/outage_reference.att.csv",
    "outage_reference.pos": "tests/fixtures/attitude_view/outage_reference.pos",
    "outage_plain.att.csv": "tests/fixtures/attitude_view/outage_plain.att.csv",
    "outage_plain.pos": "tests/fixtures/attitude_view/outage_plain.pos",
    "outage_preset.att.csv": "tests/fixtures/attitude_view/outage_preset.att.csv",
    "outage_preset.pos": "tests/fixtures/attitude_view/outage_preset.pos",
    **{f"drone_{name}": f"tests/fixtures/multi_antenna_flight/{name}"
       for name in ("ant1.obs", "ant2.obs", "ant3.obs", "ant4.obs", "imu.csv", "truth.csv")},
    **{f"turntable_{name}": f"tests/fixtures/multi_antenna_turntable/{name}"
       for name in ("ant1.obs", "ant2.obs", "ant3.obs", "ant4.obs", "ant5.obs", "igs.nav")},
    **{f"city_{name}": f"tests/fixtures/multi_antenna_city/{name}"
       for name in ("ant1.obs", "ant2.obs", "ant3.obs", "ant4.obs", "imu.csv", "sky.nav", "scene.json")},
    **{f"imu_{name}": f"tests/fixtures/imu_check/{name}" for name in ("moments.csv", "means.csv")},
    "city_marunouchi.gml": "tests/fixtures/plateau/marunouchi_lod1.gml",
    "city_shibuya.gml": "tests/fixtures/plateau/shibuya_lod1.gml",
    "city_nishishinjuku.gml": "tests/fixtures/plateau/nishishinjuku_lod1.gml",
    "city_umeda.gml": "tests/fixtures/plateau/umeda_lod1.gml",
    "city_midtown.gml": "tests/fixtures/osm/midtown_lod1.gml",
    "city_cityoflondon.gml": "tests/fixtures/osm/cityoflondon_lod1.gml",
    "city_central.gml": "tests/fixtures/osm/central_lod1.gml",
    "city_rafflesplace.gml": "tests/fixtures/osm/rafflesplace_lod1.gml",
}
SAMPLE_NOTES = """Sample inputs for the libgnss++ browser GUI.

rover.rtcm / base.rtcm / reference.csv / imu.csv: a 40 s excerpt (GPS only,
5 Hz rover, 1 Hz base) of the Precise Positioning Challenge dataset, Tokyo
run1 (MIT licence, (c) 2025 Taro Suzuki), as RTCM3 MSM7 + 1005 + 1019, with
the matching reference trajectory and 100 Hz IMU samples. See
tests/fixtures/realtime_stress/README.md.

synthetic_ppp.*: the project-authored deterministic PPP fixture from
demo/fixtures/ (synthetic; not an accuracy benchmark).

tokyo_run1.att.csv / tokyo_run1.pos: attitude and positions that gnss fuse
worked out for 68 s of the same drive, Tokyo run1 of the Precise Positioning
Challenge dataset (MIT licence, (c) 2025 Taro Suzuki). See
tests/fixtures/attitude_view/README.md.
outage_*.att.csv / .pos: three gnss fuse results of 54 s of that drive, two of
them with 60 s of GNSS observations left out (same README).

signal_sim.nav: GPS broadcast ephemerides of 2024-07-23 (GPS week 2324) that
the Canyon and Spoofing demos simulate signals from
(tests/fixtures/signal_sim/base.nav).

drone_*: a simulated 40 s flight of a drone with four GPS antennas and an IMU
(tests/fixtures/multi_antenna_flight/README.md); no real drone.

city_ant*.obs, city_imu.csv, city_sky.nav, city_scene.json: a simulated flight
of the same kind of drone between the towers of Nishi-Shinjuku, buildings from
Project PLATEAU (MLIT), CC BY 4.0, modified
(tests/fixtures/multi_antenna_city/README.md); no real drone.

imu_moments.csv / imu_means.csv: simulated recordings of an IMU on a drone that is
tied down while its rotors run up (tests/fixtures/imu_check/README.md); no real drone.

turntable_*: 40 s of a real recording of five antennas on a turning platform, from
the supplement of F. Kapralov, A. Kozlov, Sensors 2025, 25(21):6761,
doi:10.3390/s25216761, CC BY 4.0, changed: cut, thinned out, GPS and Galileo
L1/E1 only; ephemerides from the IGS
(tests/fixtures/multi_antenna_turntable/README.md).

sky_2024205.nav: multi-GNSS broadcast ephemerides of 2024-07-23 from the IGS
(thinned; tests/fixtures/sky_forecast/README.md), the satellites of the
visibility map.

city_marunouchi/shibuya/nishishinjuku/umeda.gml: LOD1 buildings within 250 m of Tokyo Station (Marunouchi),
Shibuya Crossing, Nishi-Shinjuku and Osaka Umeda, from Project PLATEAU
(MLIT), CC BY 4.0, modified (tests/fixtures/plateau/README.md).
出典：国土交通省 Project PLATEAU を加工して作成。
city_midtown.gml, city_cityoflondon.gml, city_central.gml,
city_rafflesplace.gml: buildings within 250 m of New York Midtown, the City
of London, Hong Kong Central and Singapore Raffles Place, extruded from
OpenStreetMap outlines and heights, (c) OpenStreetMap contributors, ODbL 1.0
(tests/fixtures/osm/README.md).

phone_spoofed.txt / phone_bus.txt: shortened Android GnssLogger logs, a phone
taken over by false GPS signals in an anechoic chamber (Argo and Closas,
doi:10.5281/zenodo.22289148) and one on a bus (Medina and Lohan,
doi:10.5281/zenodo.14712684), both CC BY 4.0
(tests/fixtures/interference/README.md).
"""


def project_version() -> str:
    text = (ROOT / "CMakeLists.txt").read_text(encoding="utf-8")
    match = re.search(r"project\(\s*gnss_lib\s+VERSION\s+([0-9.]+)", text)
    return match.group(1) if match else "unknown"


def git_commit() -> str:
    sha = os.environ.get("GITHUB_SHA", "")
    if sha:
        return sha[:12]
    try:
        return subprocess.run(
            ["git", "rev-parse", "--short=12", "HEAD"],
            cwd=ROOT, capture_output=True, text=True, check=True,
        ).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return "unknown"


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--dist", type=Path, help="Emscripten output directory (build-wasm/wasm/dist)")
    parser.add_argument("--out", type=Path, required=True, help="destination directory (replaced)")
    parser.add_argument(
        "--allow-missing-wasm", action="store_true",
        help="assemble the GUI without wasm tools (Plot works; tools show a banner)",
    )
    args = parser.parse_args()

    missing = []
    if args.dist is None:
        missing = list(TOOLS)
    else:
        for tool in TOOLS:
            for suffix in (".js", ".wasm"):
                if not (args.dist / f"{tool}{suffix}").is_file():
                    missing.append(f"{tool}{suffix}")
    if missing and not args.allow_missing_wasm:
        where = f"in {args.dist}" if args.dist else "(no --dist given)"
        print(f"error: missing wasm outputs {where}: {', '.join(missing)}", file=sys.stderr)
        return 1

    out = args.out
    if out.exists():
        shutil.rmtree(out)
    shutil.copytree(WEB_DIR, out, ignore=shutil.ignore_patterns("test", "README.md", "live.html", "live_*.js"))

    wasm_out = out / "wasm"
    wasm_out.mkdir()
    if not missing:
        for tool in TOOLS:
            for suffix in (".js", ".wasm"):
                shutil.copy2(args.dist / f"{tool}{suffix}", wasm_out / f"{tool}{suffix}")
        (wasm_out / "build-info.json").write_text(
            json.dumps({"version": project_version(), "commit": git_commit(), "tools": list(TOOLS)}, indent=2) + "\n",
            encoding="utf-8",
        )

    samples_out = out / "samples"
    samples_out.mkdir()
    for name, source in SAMPLES.items():
        shutil.copy2(ROOT / source, samples_out / name)
    (samples_out / "README.txt").write_text(SAMPLE_NOTES, encoding="utf-8")

    # The Galileo codes in gnss_signal_sim / gnss_signal_rx go with their terms.
    codes = ROOT / "third_party" / "galileo-e1-codes"
    licenses_out = out / "licenses" / codes.name
    licenses_out.mkdir(parents=True)
    for name in ("README.md", "TERMS.txt"):
        shutil.copy2(codes / name, licenses_out / name)

    size = sum(p.stat().st_size for p in out.rglob("*") if p.is_file())
    print(f"assembled {out} ({size / 1e6:.1f} MB){' without wasm tools' if missing else ''}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
