set(VC_HOST_CONFIG "${VC_BOARD_DIR}/board.h")

# The portable control, estimation, protection, driver, parameter and node code, built for the
# host exactly as listed for the firmware.
list(TRANSFORM VC_CORE_SOURCES PREPEND "${VC_ROOT}/" OUTPUT_VARIABLE VC_CORE_HOST_SOURCES)
# The generated DroneCAN code, as the firmware builds it (no board header, its own warnings).
add_library(vc_dronecan_host STATIC "${VC_ROOT}/app/dronecan/dronecan.c")
target_include_directories(vc_dronecan_host PUBLIC "${VC_ROOT}/app/dronecan")
target_compile_options(vc_dronecan_host PRIVATE ${VC_HOST_SANITIZERS})

add_library(vc_core_host STATIC ${VC_CORE_HOST_SOURCES} host_support.cpp)
target_include_directories(vc_core_host PUBLIC "${VC_ROOT}/app/include")
target_compile_options(vc_core_host PUBLIC -include "${VC_HOST_CONFIG}"
                       PRIVATE ${VC_WARNINGS} ${VC_HOST_SANITIZERS})
target_link_libraries(vc_core_host PUBLIC vc_dronecan_host)

function(vc_test name)
    add_executable(${name} ${ARGN})
    # The repository root too, so a test can include a board's portable settings
    # (boards/<board>/drv8305_settings.h).
    target_include_directories(${name} PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}" "${VC_ROOT}")
    target_compile_options(${name} PRIVATE ${VC_WARNINGS} ${VC_HOST_SANITIZERS})
    target_link_options(${name} PRIVATE ${VC_HOST_SANITIZERS})
    target_link_libraries(${name} PRIVATE vc_core_host)
    add_test(NAME ${name} COMMAND ${name})
endfunction()

vc_test(test_svm test_svm.cpp)
vc_test(test_estimator test_estimator.cpp)
vc_test(test_command test_command.cpp)
vc_test(test_protection test_protection.cpp)
vc_test(test_control test_control.cpp)
vc_test(test_stopped_windmill test_stopped_windmill.cpp)
vc_test(test_drv8305 test_drv8305.cpp)

vc_test(test_configuration test_configuration.cpp)
vc_test(test_node test_node.cpp)
