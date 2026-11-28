find_package(Python3 COMPONENTS Interpreter REQUIRED)

set(VC_HOST_CONFIG "${VC_BOARD_DIR}/board.h")

# The portable control, estimation, protection and driver code, built for the host exactly as
# listed for the firmware.
list(TRANSFORM VC_CORE_SOURCES PREPEND "${VC_ROOT}/" OUTPUT_VARIABLE VC_CORE_HOST_SOURCES)
add_library(vc_core_host STATIC ${VC_CORE_HOST_SOURCES} host_support.cpp)
target_include_directories(vc_core_host PUBLIC "${VC_ROOT}/app/include")
target_compile_options(vc_core_host PUBLIC -include "${VC_HOST_CONFIG}"
                       PRIVATE ${VC_WARNINGS} ${VC_HOST_SANITIZERS})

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

# Firmware image descriptor: the image tool's CRC must be the one the bootloader checks.
add_executable(boot_descriptor_check boot_descriptor_check.c "${VC_ROOT}/bootloader/src/crc.c")
target_include_directories(boot_descriptor_check PRIVATE "${VC_ROOT}/bootloader/include")
target_compile_definitions(boot_descriptor_check PRIVATE __EXPORT=)
target_compile_options(boot_descriptor_check PRIVATE ${VC_HOST_SANITIZERS})
target_link_options(boot_descriptor_check PRIVATE ${VC_HOST_SANITIZERS})
add_test(NAME test_boot_descriptor
         COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/test_boot_descriptor.py"
                 --tool "${VC_ROOT}/tools/make_can_boot_descriptor.py"
                 --checker $<TARGET_FILE:boot_descriptor_check>
                 --workdir "${CMAKE_CURRENT_BINARY_DIR}")
