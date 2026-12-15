#!/usr/bin/env bash
# Build and run the FOC Ztest suites on native_sim and regenerate
# results/foc/ (metrics, requirements table, CSV logs, plots).
#
# usage: tools/run_foc_sil.sh [--no-plots]   (needs west + ZEPHYR_BASE)
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD="${BUILD:-$ROOT/build}"
OUT="$ROOT/results/foc"
mkdir -p "$OUT/raw"

# unit tests of the transforms, SVPWM, observer, controller and plant
west build -p auto -b native_sim "$ROOT/tests/foc_unit" -d "$BUILD/foc_unit"
"$BUILD/foc_unit/zephyr/zephyr.exe" > "$OUT/raw/foc_unit_log.txt" 2>&1 || true
grep -E "^SUITE|PROJECT" "$OUT/raw/foc_unit_log.txt"
grep -q "PROJECT EXECUTION SUCCESSFUL" "$OUT/raw/foc_unit_log.txt"

# SIL scenarios with CSV logging; the full log stays in the build directory
west build -p auto -b native_sim "$ROOT/tests/foc_sil" -d "$BUILD/foc_sil_csv" -- -DCONFIG_FOC_SIL_CSV=y
LOG="$BUILD/foc_sil_csv/foc_sil_stdout.txt"
set +e
"$BUILD/foc_sil_csv/zephyr/zephyr.exe" > "$LOG" 2>&1
status=$?
set -e
grep -E "^SUITE|PROJECT" "$LOG"
if [ $status -ne 0 ] || ! grep -q "PROJECT EXECUTION SUCCESSFUL" "$LOG"; then
  echo "FOC SIL suite failed (exit $status)" >&2
  exit 1
fi

python3 "$ROOT/tools/analyze_foc.py" "$LOG" "$OUT" "$@"
