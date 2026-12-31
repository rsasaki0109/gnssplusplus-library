#!/usr/bin/env bash
# Data for film.js: the runs of the overview film.
#   bash make_data.sh OUT_DIR [BIN_DIR]
# live.csv: the simulated flight over TCP in real time (40 s), its antennas switched off one after another (seconds as in film.js).
# turn.csv: the first real turn of the recording of Kapralov and Kozlov in tests/fixtures/multi_antenna_turntable.
# bench/: the run of scripts/promo/attitude_check (cables 1 and 2 swapped, then put right).
set -euo pipefail
root=$(cd "$(dirname "$0")/../../.." && pwd)
mkdir -p "$1"
out=$(cd "$1" && pwd) bin=$(cd "${2:-$root/build/apps}" && pwd)
gnss() { python3 "$root/apps/gnss.py" "$@"; }
nav=$root/tests/fixtures/signal_sim/base.nav flight=$root/tests/fixtures/multi_antenna_flight turn=$root/tests/fixtures/multi_antenna_turntable
"$bin/gnss_multi_antenna" --nav "$turn/igs.nav" --out "$out/turn.csv" --quiet \
    --obs "$turn/ant1.obs" --antenna 0,0,0 --obs "$turn/ant2.obs" --antenna 0.8754,0,0.004 --obs "$turn/ant3.obs" --antenna 0.8777,-0.315,0.0023 \
    --obs "$turn/ant4.obs" --antenna 0.0007,-0.315,0.0063 --obs "$turn/ant5.obs" --antenna 0.2892,-0.157,0.0985
python3 "$root/scripts/promo/attitude_check/make_data.py" "$out/bench" &
for k in 1 2 3 4; do
    gnss rtcm-encode --obs "$flight/ant$k.obs" --nav "$nav" --out "$out/ant$k.rtcm" --index "$out/ant$k.idx" > /dev/null
done
python3 "$root/scripts/analysis/replay_rtcm_streams.py" "$out"/ant{1,2,3,4}.rtcm --imu "$flight/imu.csv" --port 5311 \
    --silent 1:15.2:30 --silent 3:16.2:30 --silent 2:17.2:30 --silent 4:18.2:30 > /dev/null &
sleep 1
gnss multi-antenna-live --nav "$nav" --imu tcp://127.0.0.1:5315 --rate 100 --out "$out/live.csv" \
    --obs tcp://127.0.0.1:5311 --antenna 0.2,0.2,0 --obs tcp://127.0.0.1:5312 --antenna 0.2,-0.2,0 \
    --obs tcp://127.0.0.1:5313 --antenna -0.2,-0.2,0 --obs tcp://127.0.0.1:5314 --antenna -0.2,0.2,0
wait
