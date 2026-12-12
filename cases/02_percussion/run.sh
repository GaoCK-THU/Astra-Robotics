#!/bin/sh
set -eu
cd "$(dirname "$0")"
export PYTHONDONTWRITEBYTECODE=1
unset PYTHONOPTIMIZE
python="${PYTHON:-python3}"
simulate() {
    "$python" perform.py
    "$python" signals.py
}
verify() {
    "$python" verify.py
    "$python" audit.py
    "$python" ride_audit.py
}
case "${1:-all}" in
    smoke) "$python" smoke.py ;;
    simulate) simulate ;;
    render) sh render.sh ;;
    verify) verify ;;
    all) simulate; sh render.sh; verify ;;
    *) echo 'Run sh run.sh [smoke|simulate|render|verify|all]' >&2; exit 2 ;;
esac
