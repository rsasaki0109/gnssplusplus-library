#!/usr/bin/env bash
# The run shown in the film: the simulated flight sent over TCP in real time, its antennas and its IMU switched off on
# the way (seconds after the first epoch, as in film.js), computed by gnss multi-antenna-live.
#   bash make_data.sh OUT_DIR
set -euo pipefail
out=$1
root=$(cd "$(dirname "$0")/../../.." && pwd)
gnss() { python3 "$root/apps/gnss.py" "$@"; }
nav=$root/tests/fixtures/signal_sim/base.nav
flight=$root/tests/fixtures/multi_antenna_flight
mkdir -p "$out"
for k in 1 2 3 4; do
    gnss rtcm-encode --obs "$flight/ant$k.obs" --nav "$nav" --out "$out/ant$k.rtcm" --index "$out/ant$k.idx" > /dev/null
done
python3 "$root/scripts/analysis/replay_rtcm_streams.py" "$out"/ant{1,2,3,4}.rtcm --imu "$flight/imu.csv" --port 5301 \
    --silent 1:15.0:27.6 --silent 3:16.8:27.6 --silent 2:18.6:27.6 --silent 4:20.4:27.6 --silent 5:25.4:28.8 > /dev/null &
sleep 1
gnss multi-antenna-live --nav "$nav" --imu tcp://127.0.0.1:5305 --rate 100 --out "$out/live.csv" \
    --obs tcp://127.0.0.1:5301 --antenna 0.2,0.2,0 --obs tcp://127.0.0.1:5302 --antenna 0.2,-0.2,0 \
    --obs tcp://127.0.0.1:5303 --antenna -0.2,-0.2,0 --obs tcp://127.0.0.1:5304 --antenna -0.2,0.2,0
wait
