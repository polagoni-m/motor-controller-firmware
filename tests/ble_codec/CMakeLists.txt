# SPDX-License-Identifier: MIT
cmake_minimum_required(VERSION 3.20.0)
# same flash layout as the application on native_sim (storage_params_*)
set(DTC_OVERLAY_FILE ${CMAKE_CURRENT_LIST_DIR}/../../app/boards/native_sim.overlay)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(motorctl_ble_codec_tests)

set(APP_SRC ${CMAKE_CURRENT_LIST_DIR}/../../app/src)

include(${CMAKE_CURRENT_LIST_DIR}/../../cmake/motorctl.cmake)
motorctl_add_lib()
motorctl_add_evlog()

target_include_directories(app PRIVATE ${APP_SRC})
target_sources(app PRIVATE
  ${APP_SRC}/ble_codec.c
  ${APP_SRC}/storage.c
  ${APP_SRC}/evlog_fa.c
  src/test_codec.c
)
