#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
case_dir=$PWD
export PYTHON="${PYTHON:-python3}" PYTHONDONTWRITEBYTECODE=1
unset PYTHONOPTIMIZE
export FFMPEG="${FFMPEG:-ffmpeg}"
export PATH="$case_dir/../../node_modules/.bin:$PATH"
export FONT_DIR="${FONT_DIR:-${DV_FONTS:-/usr/share/fonts/truetype/dejavu}}"
export DV_FONTS="$FONT_DIR"

compute_grasp() (
  "$PYTHON" loads/prepare.py
  (
    cd loads
    unset NO_PINCH
    "$PYTHON" launch.py 1.04 274.61 .29 2607.67 chosen
    "$PYTHON" export.py chosen.csv
    NO_PINCH=1 ./loads chosen.txt miss.csv 1440 .29 .338 .0191 1 274.61 2607.67
    "$PYTHON" check_grasp.py chosen.csv miss.csv
  )
)

solve_grasp() (
  cd soft
  : "${PX_LIB:?Set PX_LIB to the PhysX 5.6.1 release library directory}"
  export LD_LIBRARY_PATH="$PX_LIB${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
  bash compile.sh loads/bags.cpp loads/loads
  compute_grasp
)

solve_soft() (
  cd soft
  : "${PX_LIB:?Set PX_LIB to the PhysX 5.6.1 release library directory}"
  export LD_LIBRARY_PATH="$PX_LIB${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
  bash compile.sh loads/bags.cpp loads/loads
  bash compile.sh pour/full.cpp pour/full
  mkdir -p raw
  "$PYTHON" data.py
  "$PYTHON" connector.py
  "$PYTHON" zippers.py
  compute_grasp
  (
    cd pour
    unset TEST N HZ IT SIDES DX MOUTH FLOOR FRIC DAMP ADH VISC VORT TENS COH REST
    "$PYTHON" full.py u1
    ./full u1.bin u1.dat > u1.log
    sha256sum u1.dat > u1.sha256
  )
  "$PYTHON" surface.py "$(cut -d' ' -f1 pour/u1.sha256)" < pour/u1.dat
  "$PYTHON" audit.py
)

solve_workcell() (
  cd assembly
  "$PYTHON" prepare.py > active.next.json
  "$PYTHON" verify.py active.next.json
  mv active.next.json active.json
)

render() (
  export LIQUID_DIR="${LIQUID_DIR:-$case_dir/soft}" WORKCELL_CACHE="${WORKCELL_CACHE:-$case_dir/assembly/active.json}"
  export OUT_DIR="$case_dir/build" WORKCELL_OUT="$case_dir/build/workcell.mp4"
  for input in "$LIQUID_DIR/liquid.bin" "$LIQUID_DIR/drops.bin" "$WORKCELL_CACHE"; do
    [[ -s "$input" ]] || { echo "Missing $input. Run the physics stage first." >&2; exit 1; }
  done
  mkdir -p "$OUT_DIR"
  node soft/check_bottle.js
  node soft/render.cjs film
  node assembly/render.cjs
  (
    cd "$OUT_DIR"
    cat > parts.ffconcat <<'EOF'
ffconcat version 1.0
file early.mp4
duration 53.866666667
file workcell.mp4
duration 25.233333333
file late.mp4
duration 14.433333333
EOF
    "$FFMPEG" -v error -y -f concat -safe 1 -i parts.ffconcat -c:v copy -an -map_metadata -1 -video_track_timescale 60000 -movflags +faststart 01_manipulation.mp4
  )
  "$PYTHON" verify_video.py "$OUT_DIR"
)

case "${1:-smoke}" in
  smoke) "$PYTHON" smoke.py ;;
  grasp) solve_grasp ;;
  workcell) solve_workcell ;;
  soft) solve_soft ;;
  physics) solve_soft; solve_workcell ;;
  render) render ;;
  all) solve_soft; solve_workcell; render ;;
  *) echo "Usage: bash run.sh [smoke|grasp|workcell|soft|physics|render|all]" >&2; exit 2 ;;
esac
