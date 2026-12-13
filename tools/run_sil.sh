#!/usr/bin/env bash
# Build the SIL suite with CSV logging, run it on native_sim, and regenerate
# everything under results/ (CSV logs, metrics, plots, GIF).
#
# usage: tools/run_sil.sh            (needs west + ZEPHYR_BASE in the environment)
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD="${BUILD:-$ROOT/build/sil_csv}"
RAW="$ROOT/results/raw"

west build -p auto -b native_sim "$ROOT/tests/sil" -d "$BUILD" -- -DCONFIG_SIL_CSV=y

mkdir -p "$RAW"
set +e
"$BUILD/zephyr/zephyr.exe" > "$RAW/sil_stdout.txt" 2>&1
status=$?
set -e
grep -E "PASS|FAIL|SUITE|PROJECT" "$RAW/sil_stdout.txt" | tail -20
if [ $status -ne 0 ] || ! grep -q "PROJECT EXECUTION SUCCESSFUL" "$RAW/sil_stdout.txt"; then
  echo "SIL suite failed (exit $status)" >&2
  exit 1
fi

python3 "$ROOT/tools/analyze_sil.py" "$RAW/sil_stdout.txt" "$ROOT/results" "$@"
