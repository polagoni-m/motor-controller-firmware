# Adds the portable motor-control library (and optionally the plant model)
# to the Zephyr "app" target. Include after find_package(Zephyr).
#
#   include(${CMAKE_CURRENT_LIST_DIR}/../cmake/motorctl.cmake)
#   motorctl_add_lib()
#   motorctl_add_plant()   # native_sim / host-side simulation only
#   motorctl_add_uds()     # UDS server core (lib/uds)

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
