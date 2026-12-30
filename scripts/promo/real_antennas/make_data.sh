#!/usr/bin/env bash
# Data for film.js: bash make_data.sh OUT_DIR NAV_FILE A1.obs A2.obs A3.obs A4.obs A5.obs [BIN_DIR]
# The five files are those of the supplement of Kapralov and Kozlov (docs/multi_antenna_attitude.md) after crx2rnx, at 10 Hz or more;
# the ephemerides the IGS broadcast file of 2023-08-02. Writes t0.csv ... t5.csv (10 Hz around the turns) and all.csv (1 Hz).
# Then: FILM=real_antennas node scripts/promo/attitude_live/render.cjs OUT_DIR OUT.mp4 ja|en
set -euo pipefail
out=$1 nav=$2; obs=("${@:3:5}"); bin=${8:-build/apps}; here=$(cd "$(dirname "$0")" && pwd)
places=(0,0,0 0.8754,0,0.004 0.8777,-0.315,0.0023 0.0007,-0.315,0.0063 0.2892,-0.157,0.0985)
solve() { # name, first and last second of the GPS week, step
  local work args=(); work=$(mktemp -d)
  python3 -I "$here/../../analysis/cut_turntable_sample.py" --obs "${obs[@]}" --nav "$nav" --start "$2" --end "$3" --step "$4" --output "$work"
  for i in 1 2 3 4 5; do args+=(--obs "$work/ant$i.obs" --antenna "${places[i - 1]}"); done
  "$bin/gnss_multi_antenna" --nav "$work/igs.nav" "${args[@]}" --out "$out/$1.csv" --quiet
  rm -r "$work"
}
mkdir -p "$out"
solve t0 330420 330605 0.1 & solve t1 331580 331640 0.1 & solve t2 332785 332842 0.1 & wait
solve t3 334460 334508 0.1 & solve t4 335528 335574 0.1 & solve t5 336512 336570 0.1 & wait
solve all 328870 337560 1
