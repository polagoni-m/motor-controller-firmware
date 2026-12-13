# SPDX-License-Identifier: MIT
cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(motorctl_unit_tests)

include(${CMAKE_CURRENT_LIST_DIR}/../../cmake/motorctl.cmake)
motorctl_add_lib()
motorctl_add_plant()

target_sources(app PRIVATE
  src/test_pi.c
  src/test_drv8871.c
  src/test_isense.c
  src/test_encoder.c
  src/test_canproto.c
  src/test_fault.c
  src/test_iobserver.c
  src/test_ctrl.c
  src/test_plant.c
)
