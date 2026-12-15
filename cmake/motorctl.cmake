# Adds the portable motor-control library (and optionally the plant model)
# to the Zephyr "app" target. Include after find_package(Zephyr).
#
#   include(${CMAKE_CURRENT_LIST_DIR}/../cmake/motorctl.cmake)
#   motorctl_add_lib()
#   motorctl_add_plant()   # native_sim / host-side simulation only
#   motorctl_add_uds()     # UDS server core (lib/uds)
#   motorctl_add_evlog()   # flash event log library
#   motorctl_add_j1939()   # SAE J1939 identifier, DM1, transport sender
#   motorctl_add_foc()     # field-oriented control (lib/foc + the PI)
#   motorctl_add_pmsm_plant()  # 3-phase PMSM + inverter model (host only)

get_filename_component(MOTORCTL_ROOT ${CMAKE_CURRENT_LIST_DIR}/.. ABSOLUTE)

function(motorctl_add_lib)
  target_include_directories(app PRIVATE ${MOTORCTL_ROOT}/lib/motorctl/include)
  target_sources(app PRIVATE
    ${MOTORCTL_ROOT}/lib/motorctl/src/pi.c
    ${MOTORCTL_ROOT}/lib/motorctl/src/drv8871.c
    ${MOTORCTL_ROOT}/lib/motorctl/src/isense.c
    ${MOTORCTL_ROOT}/lib/motorctl/src/iobserver.c
    ${MOTORCTL_ROOT}/lib/motorctl/src/encoder.c
    ${MOTORCTL_ROOT}/lib/motorctl/src/fault.c
    ${MOTORCTL_ROOT}/lib/motorctl/src/canproto.c
    ${MOTORCTL_ROOT}/lib/motorctl/src/ctrl.c
  )
endfunction()

function(motorctl_add_plant)
  target_include_directories(app PRIVATE ${MOTORCTL_ROOT}/sim/plant/include)
  target_sources(app PRIVATE ${MOTORCTL_ROOT}/sim/plant/src/dc_motor.c)
endfunction()

function(motorctl_add_uds)
  target_include_directories(app PRIVATE ${MOTORCTL_ROOT}/lib/uds/include)
  target_sources(app PRIVATE ${MOTORCTL_ROOT}/lib/uds/src/uds_server.c)
endfunction()

# SAE J1939 building blocks (portable, used by app/src/j1939_if.c).
function(motorctl_add_j1939)
  target_include_directories(app PRIVATE ${MOTORCTL_ROOT}/lib/j1939/include)
  target_sources(app PRIVATE
    ${MOTORCTL_ROOT}/lib/j1939/src/j1939.c
    ${MOTORCTL_ROOT}/lib/j1939/src/j1939_diag.c
  )
endfunction()

# Log-structured flash event log (portable, used by app/src/storage.c).
function(motorctl_add_evlog)
  target_include_directories(app PRIVATE ${MOTORCTL_ROOT}/lib/evlog/include)
  target_sources(app PRIVATE ${MOTORCTL_ROOT}/lib/evlog/src/evlog.c)
endfunction()

# Field-oriented control of a 3-phase PMSM (portable, float). Uses the PI
# controller of lib/motorctl.
function(motorctl_add_foc)
  target_include_directories(app PRIVATE
    ${MOTORCTL_ROOT}/lib/motorctl/include
    ${MOTORCTL_ROOT}/lib/foc/include
  )
  target_sources(app PRIVATE
    ${MOTORCTL_ROOT}/lib/motorctl/src/pi.c
    ${MOTORCTL_ROOT}/lib/foc/src/foc_math.c
    ${MOTORCTL_ROOT}/lib/foc/src/foc_observer.c
    ${MOTORCTL_ROOT}/lib/foc/src/foc_ctrl.c
  )
endfunction()

# PMSM + inverter + sense-chain model for native_sim.
function(motorctl_add_pmsm_plant)
  target_include_directories(app PRIVATE ${MOTORCTL_ROOT}/sim/plant/include)
  target_sources(app PRIVATE ${MOTORCTL_ROOT}/sim/plant/src/pmsm.c)
endfunction()
