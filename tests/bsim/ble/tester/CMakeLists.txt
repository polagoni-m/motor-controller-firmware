# SPDX-License-Identifier: MIT
#
# BabbleSim tester (BLE central) for the motor controller's Motor Service.
# Runs on nrf52_bsim next to the firmware build in app_ble/.
cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(mcf_ble_tester LANGUAGES C)

set(MCF_ROOT ${CMAKE_CURRENT_LIST_DIR}/../../../..)

add_subdirectory(${ZEPHYR_BASE}/tests/bsim/babblekit babblekit)
target_link_libraries(app PRIVATE babblekit)

target_include_directories(app PRIVATE ${MCF_ROOT}/app/src)
target_sources(app PRIVATE
  src/main.c
  ${MCF_ROOT}/app/src/ble_codec.c
)
zephyr_include_directories(
  ${BSIM_COMPONENTS_PATH}/libUtilv1/src/
  ${BSIM_COMPONENTS_PATH}/libPhyComv1/src/
)
# simulated-time helper on the runner side (shared with app_ble)
target_sources(native_simulator INTERFACE ${MCF_ROOT}/app_ble/src/sim_time_runner.c)
