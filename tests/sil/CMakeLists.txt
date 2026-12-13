# SPDX-License-Identifier: MIT
cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(motorctl_sil_tests)

set(APP_SRC ${CMAKE_CURRENT_LIST_DIR}/../../app/src)

include(${CMAKE_CURRENT_LIST_DIR}/../../cmake/motorctl.cmake)
motorctl_add_lib()
motorctl_add_plant()

target_include_directories(app PRIVATE ${APP_SRC})
target_sources(app PRIVATE
  ${APP_SRC}/motor.c
  ${APP_SRC}/can_if.c
  ${APP_SRC}/hal_sim.c
  src/sil_common.c
  src/test_sil.c
)
