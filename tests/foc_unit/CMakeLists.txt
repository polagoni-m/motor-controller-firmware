# SPDX-License-Identifier: MIT
cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(motorctl_foc_unit_tests)

include(${CMAKE_CURRENT_LIST_DIR}/../../cmake/motorctl.cmake)
motorctl_add_foc()
motorctl_add_pmsm_plant()

target_sources(app PRIVATE
  src/test_foc_math.c
  src/test_foc_observer.c
  src/test_foc_ctrl.c
  src/test_pmsm.c
)
