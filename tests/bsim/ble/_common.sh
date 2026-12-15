# Shared helpers for the BabbleSim test scripts (sourced).
#
# Device 0 is the firmware (app_ble on nrf52_bsim), device 1 the tester
# (tests/bsim/ble/tester). Logs go to $MCF_BLE_LOGS/<name>.{fw,tester,phy}.log.
#
# Copyright (c) 2026 polagoni-m
# SPDX-License-Identifier: MIT

: "${BSIM_OUT_PATH:?BSIM_OUT_PATH must point at the BabbleSim build}"

MCF_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
FW="${MCF_BLE_FW:-$MCF_ROOT/build/ble_app/zephyr/zephyr.exe}"
TESTER="${MCF_BLE_TESTER:-$MCF_ROOT/build/ble_tester/zephyr/zephyr.exe}"
LOGS="${MCF_BLE_LOGS:-$MCF_ROOT/build/ble_logs}"
PHY="$BSIM_OUT_PATH/bin/bs_2G4_phy_v1"
SIM_TIMEOUT="${SIM_TIMEOUT:-300}"
mkdir -p "$LOGS"
# libCryptov1 (built with BabbleSim) gives the radio model real AES-CCM
# link-layer encryption; without it the HW models skip encryption.
export LD_LIBRARY_PATH="$BSIM_OUT_PATH/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"

for f in "$FW" "$TESTER" "$PHY"; do
  [ -x "$f" ] || { echo "missing $f (build it first, see docs/ble.md)"; exit 1; }
done

# run_sim <name> <sim_length_us> "<phy args>" "<fw args>" <testid> [tester key=value ...]
# $TESTER_BSIM_ARGS: extra simulator options for the tester (e.g. a flash file).
# Returns non-zero if the tester failed (any CHECK failed) or the firmware or
# the phy did not exit cleanly.
run_sim() {
  local name=$1 len=$2 phy_args=$3 fw_args=$4 testid=$5
  shift 5
  local sim="mcf_${name}_$$"
  echo "== $name: $testid $*"
  echo "$sim" > "$LOGS/$name.simid"
  timeout --kill-after=5 "$SIM_TIMEOUT" "$FW" -s="$sim" -d=0 -RealEncryption=1 $fw_args \
    > "$LOGS/$name.fw.log" 2>&1 &
  local p_fw=$!
  timeout --kill-after=5 "$SIM_TIMEOUT" "$TESTER" -s="$sim" -d=1 -RealEncryption=1 \
    ${TESTER_BSIM_ARGS:-} -testid="$testid" -argstest "$@" > "$LOGS/$name.tester.log" 2>&1 &
  local p_t=$!
  ( cd "$BSIM_OUT_PATH/bin" && timeout --kill-after=5 "$SIM_TIMEOUT" ./bs_2G4_phy_v1 \
      -s="$sim" -D=2 -sim_length="$len" $phy_args > "$LOGS/$name.phy.log" 2>&1 ) &
  local p_phy=$!
  local rc_t=0 rc_fw=0 rc_phy=0
  wait $p_phy || rc_phy=$?
  if [ $rc_phy -ne 0 ]; then
    # the devices cannot finish without the phy
    kill $p_t $p_fw 2>/dev/null
  fi
  wait $p_t || rc_t=$?
  wait $p_fw || rc_fw=$?
  grep -h "RESULT\|CHECK" "$LOGS/$name.tester.log" | sed 's/^d_01: @[^ ]*  //'
  if [ $rc_t -ne 0 ] || [ $rc_fw -ne 0 ] || [ $rc_phy -ne 0 ]; then
    echo "!! $name FAILED (tester $rc_t, firmware $rc_fw, phy $rc_phy)"
    return 1
  fi
  echo "ok $name"
}

# Attenuation-based channel: BLE_simple modem (packet errors from SNR) and
# the multiatt channel with the same attenuation on both paths.
att_phy_args() {
  echo "-defmodem=BLE_simple -channel=multiatt -argschannel -at=$1"
}
