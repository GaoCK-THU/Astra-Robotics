#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
unset PYTHONOPTIMIZE
export PYTHONDONTWRITEBYTECODE=1
export PYTHON="${PYTHON:-python3}"
bash cases/01_manipulation/run.sh smoke
sh cases/02_percussion/run.sh smoke
# The cable preview also builds a native module and three images.
temp="$(mktemp -d)"
trap 'rm -rf "$temp"' EXIT
cp -R cases/03_cable "$temp/"
sh "$temp/03_cable/run.sh" smoke
echo "All three CPU checks passed."
