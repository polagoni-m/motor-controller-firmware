#!/usr/bin/env bash
# Line, branch and function coverage (gcov + lcov) of the Ztest suites that
# run on native_sim:
#   tests/unit       lib/motorctl (control, protection, CAN packing)
#   tests/uds        lib/uds (UDS server state machine)
#   tests/uds_isotp  app/src/uds_if.c, app/src/uds_flash.c (ISO-TP transport,
#                    flash backend) and lib/uds again, over Zephyr's ISO-TP
#   tests/storage    lib/evlog, app/src/storage.c, app/src/evlog_fa.c (event
#                    log, power-cut injection, settings/NVS parameter store)
#
# Writes results/coverage/summary.md and summary.json (committed) and an
# HTML report under build/coverage/html (not committed).
# MC/DC is not measured: gcov reports line and branch (decision outcome)
# coverage only.
#
# usage: tools/coverage.sh     (needs west, ZEPHYR_BASE, lcov >= 2.0)
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT="${COV_BUILD:-$ROOT/build/coverage}"
BOARD="${COV_BOARD:-native_sim}"
RES="$ROOT/results/coverage"
SUITES=(unit uds uds_isotp storage)
LCOV_RC=(--rc branch_coverage=1 --ignore-errors unused,inconsistent,mismatch)

mkdir -p "$OUT" "$RES"
infos=()
for t in "${SUITES[@]}"; do
  b="$OUT/$t"
  west build -p always -b "$BOARD" "$ROOT/tests/$t" -d "$b" -- -DCONFIG_COVERAGE=y >"$OUT/$t.build.log" 2>&1 \
    || { tail -30 "$OUT/$t.build.log"; exit 1; }
  find "$b" -name '*.gcda' -delete
  args=()
  # the suites with a flash device: keep the simulated flash in RAM
  { [ "$t" = uds_isotp ] || [ "$t" = storage ]; } && args=(-flash_in_ram)
  (cd "$b" && ./zephyr/zephyr.exe "${args[@]}" >"$OUT/$t.run.log" 2>&1) || true
  if ! grep -q "PROJECT EXECUTION SUCCESSFUL" "$OUT/$t.run.log"; then
    echo "suite $t failed:" >&2
    tail -30 "$OUT/$t.run.log" >&2
    exit 1
  fi
  grep -E "^SUITE (PASS|FAIL)" "$OUT/$t.run.log"
  lcov --quiet --capture --directory "$b" --output-file "$OUT/$t.raw.info" "${LCOV_RC[@]}"
  lcov --quiet --extract "$OUT/$t.raw.info" "$ROOT/lib/*" "$ROOT/app/src/*" \
    --output-file "$OUT/$t.info" "${LCOV_RC[@]}"
  infos+=(--add-tracefile "$OUT/$t.info")
done

lcov --quiet "${infos[@]}" --output-file "$OUT/total.info" "${LCOV_RC[@]}"
lcov --summary "$OUT/total.info" "${LCOV_RC[@]}" | tee "$OUT/total.summary.txt"
genhtml --quiet --branch-coverage --output-directory "$OUT/html" "$OUT/total.info" \
  --ignore-errors unused,inconsistent,category >/dev/null 2>&1 || true

python3 "$ROOT/tools/coverage_summary.py" "$OUT/total.info" "$RES" \
  --suites "${SUITES[@]}" --logs "$OUT"
echo "summary: $RES/summary.md   html: $OUT/html/index.html"
