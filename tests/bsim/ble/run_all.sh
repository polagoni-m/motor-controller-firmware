#!/usr/bin/env bash
# Runs every BabbleSim scenario of the BLE build (simulated with BabbleSim,
# nrf52_bsim boards, no radio hardware). Device 0 = firmware (app_ble),
# device 1 = tester (tests/bsim/ble/tester). Then tools/ble_report.py
# turns the logs into results/ble/.
#
#   tests/bsim/ble/run_all.sh [scenario ...]
#   scenarios: connect_pair params unauth persist telemetry throughput
#              write_disc linkloss loss   (default: all)
#
# Needs BSIM_OUT_PATH and the two executables (see docs/ble.md).
#
# Copyright (c) 2026 polagoni-m
# SPDX-License-Identifier: MIT
set -u
source "$(dirname "${BASH_SOURCE[0]}")/_common.sh"

PASS=0
FAIL=0
FAILED=""
SUMMARY="$LOGS/summary.txt"

record() { # name rc
  if [ "$2" -eq 0 ]; then PASS=$((PASS + 1)); else FAIL=$((FAIL + 1)); FAILED="$FAILED $1"; fi
  echo "$1 $([ "$2" -eq 0 ] && echo PASS || echo FAIL)" >> "$SUMMARY"
}

sim() { # same arguments as run_sim
  local name=$1
  run_sim "$@"
  record "$name" $?
}

connect_pair() { sim connect_pair 6e6 "" "" connect_pair; }
params() { sim params 15e6 "" "" params; }
unauth() { sim unauth 20e6 "" "" unauth; }

# Parameters and bond across a reset: two simulations sharing the flash
# images of both devices (the second boot is the "reset").
persist() {
  local ffw="$LOGS/persist_fw_flash.bin" ft="$LOGS/persist_tester_flash.bin"
  rm -f "$ffw" "$ft"
  TESTER_BSIM_ARGS="-flash_file=$ft" sim persist_a 8e6 "" "-flash_file=$ffw" persist round=a
  TESTER_BSIM_ARGS="-flash_file=$ft" sim persist_b 8e6 "" "-flash_file=$ffw" persist round=b
}

# Telemetry rate and latency against the connection interval
# (ci in 1.25 ms units), 1M PHY, ATT MTU 23, ideal channel.
telemetry() {
  sim telemetry_ci7p5_p20 16e6 "" "" telemetry ci=6 dur=10000 print=1
  sim telemetry_ci15_p20 16e6 "" "" telemetry ci=12 dur=10000
  sim telemetry_ci30_p20 16e6 "" "" telemetry ci=24 dur=10000
  sim telemetry_ci50_p20 25e6 "" "" telemetry ci=40 dur=10000
  sim telemetry_ci15_p10 16e6 "" "" telemetry ci=12 period=10 dur=10000
  sim telemetry_ci50_p10 25e6 "" "" telemetry ci=40 period=10 dur=10000
}

# Stream throughput: PHY x LL data length x ATT MTU x connection interval.
throughput() {
  local phy dle mtu ci
  for cfg in "1 0 23 6" "1 0 23 12" "1 0 23 24" "1 0 247 12" "1 1 247 12" "1 1 247 24" \
             "2 1 247 6" "2 1 247 12" "2 1 247 24" "2 1 247 40"; do
    read -r phy dle mtu ci <<< "$cfg"
    sim "throughput_phy${phy}_dle${dle}_mtu${mtu}_ci${ci}" 12e6 "" "" throughput \
      phy="$phy" dle="$dle" mtu="$mtu" ci="$ci" dur=5000
  done
}

write_disc() { sim write_disc 20e6 "" "" write_disc; }

# Link loss: the channel attenuation of both paths jumps from 60 dB to
# 150 dB (nothing gets through) and back. 3 s outage with a 1 s and a 4 s
# supervision timeout (the second must hold the link), and a 6 s outage
# with the 4 s timeout.
att_file() { # file loss_us restore_us
  printf '0 60\n%d 60\n%d 150\n%d 150\n%d 60\n' $(($2 - 1)) "$2" $(($3 - 1)) "$3" > "$1"
}
linkloss() {
  local a1="$LOGS/linkloss_att_3s.txt" a2="$LOGS/linkloss_att_6s.txt"
  att_file "$a1" 6000000 9000000
  att_file "$a2" 6000000 12000000
  printf '0 1 : "%s"\n1 0 : "%s"\n' "$a1" "$a1" > "$LOGS/linkloss_paths_3s.txt"
  printf '0 1 : "%s"\n1 0 : "%s"\n' "$a2" "$a2" > "$LOGS/linkloss_paths_6s.txt"
  local phy="-defmodem=BLE_simple -channel=multiatt -argschannel -at=60 -file="
  sim linkloss_to1000 25e6 "$phy$LOGS/linkloss_paths_3s.txt" "" linkloss timeout=100 \
    loss=6000 restore=9000
  sim linkloss_hold_to4000 16e6 "$phy$LOGS/linkloss_paths_3s.txt" "" linkloss timeout=400 \
    loss=6000 restore=9000 survive=1
  sim linkloss_to4000 30e6 "$phy$LOGS/linkloss_paths_6s.txt" "" linkloss timeout=400 \
    loss=6000 restore=12000
}

# Telemetry under packet loss: BLE_simple modem, constant attenuation.
# The phy dumps (-dump) give the packet error rate (tools/ble_report.py).
loss() {
  local a
  for a in 60 98 98.5 99 99.5; do
    sim "loss_att$a" 40e6 "-dump $(att_phy_args "$a")" "" telemetry ci=12 dur=10000 \
      strict=0 att="$a"
  done
}

ALL="connect_pair params unauth persist telemetry throughput write_disc linkloss loss"
: > "$SUMMARY"
for s in ${@:-$ALL}; do
  "$s"
done
echo "simulations: $PASS passed, $FAIL failed${FAILED:+ (}${FAILED# }${FAILED:+)}" | tee -a "$SUMMARY"
[ "$FAIL" -eq 0 ]
