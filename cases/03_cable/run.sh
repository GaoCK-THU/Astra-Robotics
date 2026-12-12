#!/bin/sh
set -eu
cd "$(dirname "$0")"
python="${PYTHON:-python3}"
case "${1:-render}" in
  smoke)
    "$python" check.py
    "$python" film.py 0 725 1649
    ;;
  render)
    "$python" check.py
    "$python" film.py
    "$python" check.py --video 03.mp4
    ;;
  simulate)
    sh dynamics/build.sh
    (cd dynamics && "$python" simulate.py)
    "$python" check.py
    ;;
  *) echo 'Usage: sh run.sh [smoke|render|simulate]' >&2; exit 2 ;;
esac
