# SPDX-License-Identifier: MIT
cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(motorctl_uds_isotp_tests)

set(APP_SRC ${CMAKE_CURRENT_LIST_DIR}/../../app/src)

include(${CMAKE_CURRENT_LIST_DIR}/../../cmake/motorctl.cmake)
motorctl_add_uds()

target_include_directories(app PRIVATE ${APP_SRC})
target_sources(app PRIVATE
  ${APP_SRC}/uds_if.c
  ${APP_SRC}/uds_flash.c
  src/uds_stub.c
  src/test_uds_isotp.c
)
