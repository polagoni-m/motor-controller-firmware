# SPDX-License-Identifier: MIT
#
# Bluetooth LE build of the firmware for the nrf52_bsim board (BabbleSim).
# Same main.c, controller threads, plant backend and storage as app/; CAN,
# UDS and J1939 drop out because the board has no CAN controller, and the
# Motor Service (app/src/ble_svc.c) is added. See docs/ble.md.
cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(motor_controller_ble LANGUAGES C)

set(APP_SRC ${CMAKE_CURRENT_LIST_DIR}/../app/src)

include(${CMAKE_CURRENT_LIST_DIR}/../cmake/motorctl.cmake)
motorctl_add_lib()
motorctl_add_evlog()
motorctl_add_plant()

target_include_directories(app PRIVATE ${APP_SRC})
target_sources(app PRIVATE
  ${APP_SRC}/main.c
  ${APP_SRC}/motor.c
  ${APP_SRC}/hal_sim.c
  ${APP_SRC}/storage.c
  ${APP_SRC}/evlog_fa.c
  ${APP_SRC}/ble_codec.c
  ${APP_SRC}/ble_svc.c
)

# BabbleSim boards: a runner-side helper that reads the simulated time.
if(CONFIG_SOC_SERIES_BSIM_NRFXX)
  target_sources(native_simulator INTERFACE ${CMAKE_CURRENT_LIST_DIR}/src/sim_time_runner.c)
endif()
