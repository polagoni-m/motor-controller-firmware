# SPDX-License-Identifier: MIT
cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(motorctl_j1939_tests)

include(${CMAKE_CURRENT_LIST_DIR}/../../cmake/motorctl.cmake)
motorctl_add_j1939()

target_sources(app PRIVATE src/test_j1939_codec.c src/test_j1939_tp.c src/test_j1939_diag.c)
