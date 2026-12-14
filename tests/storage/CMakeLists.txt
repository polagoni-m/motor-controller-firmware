# SPDX-License-Identifier: MIT
cmake_minimum_required(VERSION 3.20.0)
# same flash geometry and partitions as the application on native_sim
set(DTC_OVERLAY_FILE ${CMAKE_CURRENT_LIST_DIR}/../../app/boards/native_sim.overlay)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(motorctl_storage_tests)

set(APP_SRC ${CMAKE_CURRENT_LIST_DIR}/../../app/src)

include(${CMAKE_CURRENT_LIST_DIR}/../../cmake/motorctl.cmake)
motorctl_add_lib()
motorctl_add_evlog()

target_include_directories(app PRIVATE ${APP_SRC})
target_sources(app PRIVATE
  ${APP_SRC}/evlog_fa.c
  ${APP_SRC}/storage.c
  src/flash_fault.c
  src/common.c
  src/test_evlog.c
  src/test_power_loss.c
  src/test_params.c
  src/test_metrics.c
)
