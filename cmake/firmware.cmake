# Firmware for one board: the UAVCAN bootloader, the application, and the bootloader-flashable
# application image with its descriptor CRC stamped.
#
# Outputs in the build directory:
#   <board>-bootloader.elf/.bin     bootloader, flashed over SWD at 0x08000000
#   <board>-app.elf/.bin            application at 0x08002000
#   <uavcan name>-<hw>-<sw>.<crc>.bin  application image for UAVCAN firmware update

find_package(Python3 COMPONENTS Interpreter REQUIRED)

# The optimisation level is set per target below. Keep CMake's build-type flags from adding
# -DNDEBUG: that would compile out esc_assert, which stops the bridge on a failed check.
foreach(_lang C CXX ASM)
    string(REPLACE "-DNDEBUG" "" CMAKE_${_lang}_FLAGS_MINSIZEREL "${CMAKE_${_lang}_FLAGS_MINSIZEREL}")
    string(REPLACE "-DNDEBUG" "" CMAKE_${_lang}_FLAGS_RELEASE "${CMAKE_${_lang}_FLAGS_RELEASE}")
    string(REPLACE "-DNDEBUG" "" CMAKE_${_lang}_FLAGS_RELWITHDEBINFO "${CMAKE_${_lang}_FLAGS_RELWITHDEBINFO}")
endforeach()

execute_process(COMMAND git rev-parse --short=8 HEAD
                WORKING_DIRECTORY "${VC_ROOT}"
                OUTPUT_VARIABLE VC_GIT_SHORT
                OUTPUT_STRIP_TRAILING_WHITESPACE
                ERROR_QUIET)
if(NOT VC_GIT_SHORT MATCHES "^[0-9a-fA-F]+$")
    set(VC_GIT_SHORT ffffffff)
endif()

# The board directory holds everything board-specific: board.h (the configuration header),
# board.cpp (the board's half of the HAL, compiled as part of app/src/hal.cpp), app.ld (the
# application's linker script), and the board's debug files. The bootloader's linker script is
# shared by every board.
set(VC_CONFIG_HEADER "${VC_BOARD_DIR}/board.h")
set(VC_APP_LINKER_SCRIPT "${VC_BOARD_DIR}/app.ld")
set(VC_BOOTLOADER_LINKER_SCRIPT "${VC_ROOT}/bootloader/bootloader.ld")

set(VC_ARCH_INCLUDES "${VC_ROOT}/arch/include" "${VC_ROOT}/arch/src" "${VC_ROOT}/arch/src/chip")
set(VC_UAVCAN_INCLUDES "${VC_ROOT}/libuavcan/include" "${VC_ROOT}/libuavcan/include/dsdlc_generated")

# Flags shared by every firmware object. The board configuration header is force-included,
# as the makefile did, because the NuttX-derived arch layer reads CONFIG_* from it.
set(VC_FW_FLAGS ${VC_CPU_FLAGS} -fno-common -fmessage-length=0 -ffunction-sections -fdata-sections
    -include "${VC_CONFIG_HEADER}")
# CMSIS 4 headers use "register", which C++17 deprecates.
set(VC_FW_CXX_FLAGS -fno-exceptions -fno-rtti -fno-threadsafe-statics -fno-use-cxa-atexit -Wno-register)
set(VC_APP_OPT -Os -ffast-math)
set(VC_BL_OPT -Os -flto)

set(VC_APP_DEFINES
    HW_UAVCAN_NAME="${VC_UAVCAN_NAME}"
    HW_VERSION_MAJOR=${VC_HW_VERSION_MAJOR}
    HW_VERSION_MINOR=${VC_HW_VERSION_MINOR}
    SW_VERSION_MAJOR=${VC_SW_VERSION_MAJOR}
    SW_VERSION_MINOR=${VC_SW_VERSION_MINOR}
    NODEBUG
    TOOLCHAIN_GCC_ARM
    NO_RELOC=0
)
set(VC_UAVCAN_DEFINES
    UAVCAN_TINY=1
    UAVCAN_CPP_VERSION=UAVCAN_CPP11
    UAVCAN_DEBUG=0
    UAVCAN_GENERAL_PURPOSE_PLATFORM=0
    UAVCAN_NOEXCEPT=1
    UAVCAN_TOSTRING=0
    UAVCAN_USE_EXTERNAL_SNPRINTF=1
    UAVCAN_NO_ASSERTIONS=1
    UAVCAN_NO_GLOBAL_DATA_TYPE_REGISTRY=1
    UAVCAN_USE_EXTERNAL_FLOAT16_CONVERSION=1
)

# NuttX-derived startup, clock, GPIO, flash and interrupt code, shared by app and bootloader.
set(VC_ARCH_SOURCES
    arch/src/stm32_vectors.S
    arch/src/stm32_start.c
    arch/src/up_systemreset.c
    arch/src/stm32_flash.c
    arch/src/up_modifyreg32.c
    arch/src/stm32_rcc.c
    arch/src/stm32_irq.c
    arch/src/stm32_gpio.c
    arch/src/stm32_timerisr.c
    arch/src/irq_attach.c
    arch/src/irq_dispatch.c
    arch/src/irq_initialize.c
    arch/src/irq_unexpectedisr.c
    arch/src/up_doirq.c
    arch/src/up_cxxinitialize.c
    arch/src/up_fpu.S
    arch/src/libc.c
)
set_source_files_properties(arch/src/stm32_vectors.S arch/src/up_fpu.S
                            PROPERTIES COMPILE_DEFINITIONS __ASSEMBLY__)

function(vc_firmware_target target opt)
    target_include_directories(${target} PRIVATE ${VC_ARCH_INCLUDES})
    target_compile_options(${target} PRIVATE ${VC_FW_FLAGS} ${opt}
                           $<$<COMPILE_LANGUAGE:CXX>:${VC_FW_CXX_FLAGS}>)
endfunction()

# --- Application -------------------------------------------------------------------------------

add_library(vc_uavcan STATIC
    libuavcan/src/marshal/uc_bit_array_copy.cpp
    libuavcan/src/marshal/uc_bit_stream.cpp
    libuavcan/src/marshal/uc_float_spec.cpp
    libuavcan/src/marshal/uc_scalar_codec.cpp
    libuavcan/src/node/uc_global_data_type_registry.cpp
    libuavcan/src/node/uc_timer.cpp
    libuavcan/src/transport/uc_crc.cpp
    libuavcan/src/transport/uc_transfer_buffer.cpp
    libuavcan/src/uc_data_type.cpp
    libuavcan/src/uc_error.cpp
)
vc_firmware_target(vc_uavcan "${VC_APP_OPT}")
target_include_directories(vc_uavcan PUBLIC ${VC_UAVCAN_INCLUDES})
target_compile_definitions(vc_uavcan PUBLIC ${VC_UAVCAN_DEFINES} PRIVATE ${VC_APP_DEFINES})

add_library(vc_core STATIC ${VC_CORE_SOURCES})
vc_firmware_target(vc_core "${VC_APP_OPT}")
target_include_directories(vc_core PUBLIC "${VC_ROOT}/app/include")
target_compile_definitions(vc_core PRIVATE ${VC_APP_DEFINES})
# The board configuration header is force-included, so -Wextra would mostly report it.
target_compile_options(vc_core PRIVATE -Wall -Wdouble-promotion)

add_executable(app
    ${VC_ARCH_SOURCES}
    app/src/_cxx.cpp
    app/src/app_vectors.c
    app/src/can.cpp
    app/src/configuration.cpp
    app/src/hal.cpp
    app/src/m4f_float_spec.cpp
    app/src/main.cpp
    app/src/perf.cpp
    app/src/shared.cpp
)
set(VC_APP_NAME "${VECTORCONTROL_BOARD}-app")
set_target_properties(app PROPERTIES OUTPUT_NAME "${VC_APP_NAME}" SUFFIX .elf)
vc_firmware_target(app "${VC_APP_OPT}")
target_include_directories(app PRIVATE "${VC_ROOT}/app/include" "${VC_BOARD_DIR}")
target_compile_definitions(app PRIVATE ${VC_APP_DEFINES})
target_link_libraries(app PRIVATE vc_core vc_uavcan)
target_link_options(app PRIVATE ${VC_CPU_FLAGS} ${VC_APP_OPT} -T${VC_APP_LINKER_SCRIPT} -nostartfiles
                    --specs=nano.specs -Wl,--gc-sections -Wl,-Map=${CMAKE_BINARY_DIR}/${VC_APP_NAME}.map)
set_target_properties(app PROPERTIES LINK_DEPENDS ${VC_APP_LINKER_SCRIPT})

set(VC_APP_BIN "${CMAKE_BINARY_DIR}/${VC_APP_NAME}.bin")
set(VC_IMAGE "${CMAKE_BINARY_DIR}/${VC_UAVCAN_NAME}-${VC_HW_VERSION_MAJOR}.${VC_HW_VERSION_MINOR}-${VC_SW_VERSION_MAJOR}.${VC_SW_VERSION_MINOR}.${VC_GIT_SHORT}.bin")
add_custom_command(TARGET app POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:app> ${VC_APP_BIN}
    COMMAND ${CMAKE_SIZE} $<TARGET_FILE:app>
    # The firmware is single-precision only: fail if a double-precision instruction or helper links in.
    COMMAND ${Python3_EXECUTABLE} ${VC_ROOT}/tools/check_float_only.py --objdump ${CMAKE_OBJDUMP}
            $<TARGET_FILE:app>
    # Every fault and unused interrupt vector must reach the handler that stops the bridge.
    COMMAND ${Python3_EXECUTABLE} ${VC_ROOT}/tools/check_fault_vectors.py --objdump ${CMAKE_OBJDUMP}
            --nm ${CMAKE_NM} $<TARGET_FILE:app>
    COMMAND ${Python3_EXECUTABLE} ${VC_ROOT}/tools/make_can_boot_descriptor.py
            --vcs-commit ${VC_GIT_SHORT} ${VC_APP_BIN} ${VC_IMAGE}
    BYPRODUCTS ${VC_APP_BIN}
    COMMENT "${VC_APP_NAME}.bin, checks, and the UAVCAN update image"
    VERBATIM)

# --- Bootloader --------------------------------------------------------------------------------

add_executable(bootloader
    ${VC_ARCH_SOURCES}
    arch/src/up_exit.c
    bootloader/src/main.c
    bootloader/src/can.c
    bootloader/src/crc.c
    bootloader/src/flash.c
    bootloader/src/random.c
    bootloader/src/shared.c
    bootloader/src/timer.c
    bootloader/src/uavcan.c
)
set(VC_BL_NAME "${VECTORCONTROL_BOARD}-bootloader")
set_target_properties(bootloader PROPERTIES OUTPUT_NAME "${VC_BL_NAME}" SUFFIX .elf)
vc_firmware_target(bootloader "${VC_BL_OPT}")
target_include_directories(bootloader PRIVATE "${VC_ROOT}/bootloader/include")
target_compile_definitions(bootloader PRIVATE
    HW_UAVCAN_NAME="${VC_UAVCAN_NAME}"
    HW_VERSION_MAJOR=${VC_HW_VERSION_MAJOR}
    HW_VERSION_MINOR=${VC_HW_VERSION_MINOR}
    NODEBUG TOOLCHAIN_GCC_ARM NO_RELOC=0)
target_link_options(bootloader PRIVATE ${VC_CPU_FLAGS} ${VC_BL_OPT} -T${VC_BOOTLOADER_LINKER_SCRIPT}
                    -nostartfiles -nostdlib -nodefaultlibs -Wl,--gc-sections
                    -Wl,-Map=${CMAKE_BINARY_DIR}/${VC_BL_NAME}.map)
set_target_properties(bootloader PROPERTIES LINK_DEPENDS ${VC_BOOTLOADER_LINKER_SCRIPT})
add_custom_command(TARGET bootloader POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:bootloader> ${CMAKE_BINARY_DIR}/${VC_BL_NAME}.bin
    COMMAND ${CMAKE_SIZE} $<TARGET_FILE:bootloader>
    BYPRODUCTS ${CMAKE_BINARY_DIR}/${VC_BL_NAME}.bin
    COMMENT "${VC_BL_NAME}.bin"
    VERBATIM)
