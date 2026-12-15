# SPDX-License-Identifier: MIT
cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(motor_controller_firmware LANGUAGES C)

include(${CMAKE_CURRENT_LIST_DIR}/../cmake/motorctl.cmake)

if(CONFIG_MOTOR_FOC)
  # FOC configuration (prj_foc.conf, -DFILE_SUFFIX=foc)
  motorctl_add_foc()
  target_sources(app PRIVATE src/foc_main.c src/foc_motor.c)
  target_sources_ifdef(CONFIG_SHELL app PRIVATE src/foc_shell.c)
  target_sources_ifdef(CONFIG_MOTOR_HAL_STM32 app PRIVATE src/foc_hal_stm32.c)
  if(CONFIG_MOTOR_HAL_SIM)
    target_sources(app PRIVATE src/foc_hal_sim.c)
    motorctl_add_pmsm_plant()
  endif()
  return()
endif()

# Brushed-DC configuration (prj.conf)
motorctl_add_lib()
if(CONFIG_MOTOR_STORAGE)
  motorctl_add_evlog()
endif()

target_sources(app PRIVATE
  src/main.c
  src/motor.c
)
target_sources_ifdef(CONFIG_MOTOR_CAN app PRIVATE src/can_if.c)
if(CONFIG_MOTOR_UDS)
  motorctl_add_uds()
  target_sources(app PRIVATE src/uds_if.c src/uds_app.c src/uds_flash.c)
endif()
if(CONFIG_MOTOR_J1939)
  motorctl_add_j1939()
  target_sources(app PRIVATE src/j1939_if.c)
endif()
target_sources_ifdef(CONFIG_SHELL app PRIVATE src/shell_cmds.c)
target_sources_ifdef(CONFIG_MOTOR_STORAGE app PRIVATE src/storage.c src/evlog_fa.c)
target_sources_ifdef(CONFIG_MOTOR_HAL_STM32 app PRIVATE src/hal_stm32.c)

if(CONFIG_MOTOR_HAL_SIM)
  target_sources(app PRIVATE src/hal_sim.c)
  motorctl_add_plant()
endif()
