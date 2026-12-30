#!/usr/bin/env bash
# The flight shown in the film: seed 275 of the flights in docs/multi_antenna_attitude.md (one antenna, IMU silent for 3 s
# every 20 s), computed by two versions of gnss_multi_antenna_live. The one from before the change is commit 99ac7aa3.
#   bash make_data.sh OUT_DIR BIN_DIR OLD_GNSS_MULTI_ANTENNA_LIVE
set -euo pipefail
root=$(cd "$(dirname "$0")/../../.." && pwd)
mkdir -p "$1"
out=$(cd "$1" && pwd) bin=$(cd "$2" && pwd) old=$(realpath "$3")
nav=$root/tests/fixtures/signal_sim/base.nav
python3 "$root/scripts/analysis/simulate_drone_flight.py" --out "$out" --seconds 120 --agility 2.0 --seed 275 \
    --gyro-bias-walk 0.01 --accel-bias-walk 0.002 > /dev/null
PYTHONPATH=$root/scripts/analysis python3 - "$out" "$bin" "$nav" <<'PY'
import json, sys
from pathlib import Path
from types import SimpleNamespace
from compare_drone_attitude import receive
out, bin, nav = map(Path, sys.argv[1:])
info = json.loads((out / "flight.json").read_text())
receive(SimpleNamespace(bin=bin, nav=nav), out, info, 0, 275, 16, 10).rename(out / "antenna.obs")
names, *lines = (out / "imu.csv").read_text().splitlines(keepends=True)
since = lambda line: float(line.split(",", 1)[0]) - info["tow"]
(out / "imu.csv").write_text(names + "".join(x for x in lines if not any(g <= since(x) < g + 3 for g in range(20, 101, 20))))
PY
"$bin/gnss_rtcm_encode" --obs "$out/antenna.obs" --nav "$nav" --out "$out/antenna.rtcm" > /dev/null
heading=$(sed -n 2p "$out/truth.csv" | cut -d, -f4)
cd "$out"
for version in before after; do
    program=$bin/gnss_multi_antenna_live
    [ $version = before ] && program=$old
    "$program" --nav "$nav" --quiet --imu imu.csv --rate 100 --initial-heading "$heading" --out $version.csv \
        --obs antenna.rtcm --antenna 0.2,0.2,0
done
