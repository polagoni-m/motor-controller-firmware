#!/usr/bin/env bash
# Fetch and build what the BLE / BabbleSim build needs on top of the
# project's west workspace (whose manifest only pulls the STM32 modules):
#
#   - hal_nordic, nrf_hw_models, tf-psa-crypto as extra Zephyr modules
#   - BabbleSim (base + 2.4 GHz phy, channels and modems), built with make
#
# Revisions are the ones the pinned Zephyr revision lists in its west.yml
# (zephyr 1b0463223f6), fetched shallow. About 470 MB on disk.
#
#   scripts/ble_deps.sh [DEST]          (default: ~/ble-deps)
#   source <(scripts/ble_deps.sh --env [DEST])
#
# Copyright (c) 2026 polagoni-m
# SPDX-License-Identifier: MIT
set -euo pipefail

if [ "${1:-}" = "--env" ]; then
  D="${2:-$HOME/ble-deps}"
  echo "export BSIM_OUT_PATH=$D/bsim"
  echo "export BSIM_COMPONENTS_PATH=$D/bsim/components"
  echo "export ZEPHYR_EXTRA_MODULES=\"$D/modules/hal/nordic;$D/modules/bsim_hw_models/nrf_hw_models;$D/modules/crypto/tf-psa-crypto\""
  exit 0
fi

D="${1:-$HOME/ble-deps}"
mkdir -p "$D"
cd "$D"

fetch() { # url path revision
  local url=$1 p=$2 rev=$3
  if [ -d "$p/.git" ]; then
    echo "have $p"
    return
  fi
  mkdir -p "$p"
  git -C "$p" init -q
  git -C "$p" remote add origin "$url"
  git -C "$p" fetch -q --depth 1 origin "$rev"
  git -C "$p" checkout -q FETCH_HEAD
  du -sh "$p"
}

Z=https://github.com/zephyrproject-rtos
B=https://github.com/BabbleSim
fetch $Z/hal_nordic modules/hal/nordic c1bfb432aceee01ca29f6f4993ed37e16e6be066
fetch $Z/nrf_hw_models modules/bsim_hw_models/nrf_hw_models 0569cfac3d8dd9c69f959dbc877f386139ebffcf
fetch $Z/tf-psa-crypto modules/crypto/tf-psa-crypto 06810b5a216a48371c9b404653902ac28b32cc0a
fetch $Z/babblesim-manifest bsim 5793402979b984dd81dc699780ae314f0e728ca0
C=bsim/components
fetch $B/base $C b40fdb2f98409a3c3b596f1595e50e39b78491d9
fetch $B/ext_2G4_channel_NtNcable $C/ext_2G4_channel_NtNcable 20a38c997f507b0aa53817aab3d73a462fff7af1
fetch $B/ext_2G4_channel_multiatt $C/ext_2G4_channel_multiatt bde72a57384dde7a4310bcf3843469401be93074
fetch $B/ext_2G4_device_WLAN_actmod $C/ext_2G4_device_WLAN_actmod 9cb6d8e72695f6b785e57443f0629a18069d6ce4
fetch $B/ext_2G4_device_burst_interferer $C/ext_2G4_device_burst_interferer 5b5339351d6e6a2368c686c734dc8b2fc65698fc
fetch $B/ext_2G4_device_playback $C/ext_2G4_device_playback abb48cd71ddd4e2a9022f4bf49b2712524c483e8
fetch $B/ext_2G4_libPhyComv1 $C/ext_2G4_libPhyComv1 c8e8089a0a67c4da4bfc74ab348d6888fac81962
fetch $B/ext_2G4_modem_BLE_simple $C/ext_2G4_modem_BLE_simple 6fdae81d5b5e348bd130c038d049b233ce983a74
fetch $B/ext_2G4_modem_magic $C/ext_2G4_modem_magic d8281acb634895c8a769489c27146bdfe1a54938
fetch $B/ext_2G4_phy_v1 $C/ext_2G4_phy_v1 b0e49ae3dd4d6d0f2286fd1392cee1b5206f5bbc
fetch $B/ext_libCryptov1 $C/ext_libCryptov1 da246018ebe031e4fe4a8228187fb459e9f3b2fa

# BabbleSim needs 32-bit host headers (gcc-multilib).
export BSIM_OUT_PATH="$D/bsim" BSIM_COMPONENTS_PATH="$D/bsim/components"
make -C "$D/bsim" everything -j"${JOBS:-4}"
ls "$D/bsim/bin/bs_2G4_phy_v1"
echo "done; environment: source <($0 --env $D)"
