# SPDX-License-Identifier: MIT
cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(motorctl_uds_tests)

include(${CMAKE_CURRENT_LIST_DIR}/../../cmake/motorctl.cmake)
motorctl_add_uds()

target_sources(app PRIVATE src/test_uds_server.c)
