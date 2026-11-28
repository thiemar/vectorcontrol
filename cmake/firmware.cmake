# Firmware for one board: the µBL bootloader (third_party/mubl, built with the board's
# boards/<board>/mubl board file), the application, and the application image with its
# descriptor stamped for µBL.
#
# Outputs in the build directory:
#   <board>-bootloader.elf/.bin/.hex   µBL, flashed over SWD at 0x08000000
#   <board>-app.elf                    application, at MUBL_APP_BASE
#   <board>-app.bin                    the application image, descriptor stamped (SWD or DroneCAN)
#   <board>-app.apj                    the same for uploader.py, QGroundControl, Mission Planner
#   <name>-<hw>-<sw>.<commit>.bin      a copy of <board>-app.bin named for a DroneCAN file server

find_package(Python3 COMPONENTS Interpreter REQUIRED)

# The optimisation level is set per target below. Keep CMake's build-type flags from adding
# -DNDEBUG, so the build type never changes the firmware's code.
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

# The board directory holds everything board-specific: board.h (the configuration header,
# with the power stage's constants), board.cpp (board_init and the gate driver hooks,
# app/include/power_stage.h), app.ld (the application's linker script), mubl/ (the µBL board
# file), and the board's debug files. app/chip/<chip>/ holds the chip's drive (TIM1, ADC and
# the control interrupt, app/include/drive.h).
set(VC_CONFIG_HEADER "${VC_BOARD_DIR}/board.h")
set(VC_APP_LINKER_SCRIPT "${VC_BOARD_DIR}/app.ld")
set(VC_MUBL_DIR "${VC_ROOT}/third_party/mubl")
set(VC_MUBL_BOARD_DIR "${VC_BOARD_DIR}/mubl")

if(NOT EXISTS "${VC_MUBL_DIR}/Makefile")
    message(FATAL_ERROR "third_party/mubl is empty: run git submodule update --init")
endif()

# The board's name, board ID and hardware version, from its µBL board file: the image name and
# the .apj need them here, and the application reads them from the same file (app/src/boot.cpp).
file(STRINGS "${VC_MUBL_BOARD_DIR}/board.h" _vc_mubl_lines
     REGEX "^#define MUBL_(BOARD_NAME|BOARD_ID|HW_VERSION_MAJOR|HW_VERSION_MINOR) ")
foreach(_line IN LISTS _vc_mubl_lines)
    if(_line MATCHES "^#define (MUBL_[A-Z_]+) +\"?([^\" ]+)\"?")
        set(VC_${CMAKE_MATCH_1} "${CMAKE_MATCH_2}")
    endif()
endforeach()
foreach(_name MUBL_BOARD_NAME MUBL_BOARD_ID MUBL_HW_VERSION_MAJOR MUBL_HW_VERSION_MINOR)
    if(NOT DEFINED VC_${_name})
        message(FATAL_ERROR "${VC_MUBL_BOARD_DIR}/board.h does not define ${_name}")
    endif()
endforeach()

set(VC_ARCH_INCLUDES "${VC_ROOT}/arch/include" "${VC_ROOT}/arch/src" "${VC_ROOT}/arch/src/chip")

# Flags shared by every firmware object. The board configuration header is force-included,
# as the makefile did, because the NuttX-derived arch layer reads CONFIG_* from it.
set(VC_FW_FLAGS ${VC_CPU_FLAGS} -fno-common -fmessage-length=0 -ffunction-sections -fdata-sections
    -include "${VC_CONFIG_HEADER}")
# CMSIS 4 headers use "register", which C++17 deprecates.
set(VC_FW_CXX_FLAGS -fno-exceptions -fno-rtti -fno-threadsafe-statics -fno-use-cxa-atexit -Wno-register)
# -Os, and -O2 for the control interrupt's path (the core and the chip drive). No -ffast-math:
# the parameter checks rely on NaN comparing false (erased flash reads as NaN), and
# -fno-math-errno is all the control code needs from it (sqrtf as one instruction).
set(VC_APP_OPT -Os -fno-math-errno)
set(VC_FAST_OPT -O2 -fno-math-errno)

set(VC_APP_DEFINES
    SW_VERSION_MAJOR=${VC_SW_VERSION_MAJOR}
    SW_VERSION_MINOR=${VC_SW_VERSION_MINOR}
    VC_GIT_HASH=0x${VC_GIT_SHORT}u
    NODEBUG
    TOOLCHAIN_GCC_ARM
    NO_RELOC=0
)

# NuttX-derived startup, clock, GPIO, flash and interrupt code.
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

# DroneCAN types, transport and node services (app/dronecan, generated by tools/gen_dronecan.sh
# from sfwa-dronecan). C, without -ffast-math or the board header: it works on bit patterns.
add_library(vc_dronecan STATIC app/dronecan/dronecan.c)
target_include_directories(vc_dronecan PUBLIC "${VC_ROOT}/app/dronecan")
target_compile_options(vc_dronecan PRIVATE ${VC_CPU_FLAGS} -Os -fno-common -ffunction-sections
                       -fdata-sections)

add_library(vc_core STATIC ${VC_CORE_SOURCES})
vc_firmware_target(vc_core "${VC_APP_OPT}")
set_source_files_properties(app/src/motor_control.cpp app/src/identifier.cpp
                            PROPERTIES COMPILE_OPTIONS "${VC_FAST_OPT}")
target_include_directories(vc_core PUBLIC "${VC_ROOT}/app/include")
target_compile_definitions(vc_core PRIVATE ${VC_APP_DEFINES})
target_link_libraries(vc_core PUBLIC vc_dronecan)
# The board configuration header is force-included, so -Wextra would mostly report it.
target_compile_options(vc_core PRIVATE -Wall -Wdouble-promotion)

# The application's flash and RAM regions, from the µBL board file (cmake/memory.ld.S, included
# by boards/<board>/app.ld).
set(VC_MEMORY_LD "${CMAKE_BINARY_DIR}/memory.ld")
add_custom_command(OUTPUT ${VC_MEMORY_LD}
    COMMAND ${CMAKE_C_COMPILER} -E -P -x c -I${VC_MUBL_BOARD_DIR} -I${VC_MUBL_DIR}/src
            ${VC_ROOT}/cmake/memory.ld.S -o ${VC_MEMORY_LD}
    DEPENDS ${VC_ROOT}/cmake/memory.ld.S ${VC_MUBL_BOARD_DIR}/board.h ${VC_MUBL_DIR}/src/mubl_config.h
    COMMENT "memory.ld from mubl/board.h"
    VERBATIM)
add_custom_target(vc_memory_ld DEPENDS ${VC_MEMORY_LD})

# The chip drive, the board's file, and the board's extra sources (VC_BOARD_SOURCES in
# board.cmake: the DRV8305's SPI on the boards that have one)
set(VC_CHIP_DIR "${VC_ROOT}/app/chip/${VC_CHIP}")
add_executable(app
    ${VC_ARCH_SOURCES}
    app/chip/${VC_CHIP}/drive.cpp
    ${VC_BOARD_SOURCES}
    boards/${VECTORCONTROL_BOARD}/board.cpp
    app/src/_cxx.cpp
    app/src/app_vectors.c
    app/src/boot.cpp
    app/src/can.cpp
    app/src/hal.cpp
    app/src/main.cpp
    app/src/memory.c
)
set_source_files_properties(app/chip/${VC_CHIP}/drive.cpp PROPERTIES COMPILE_OPTIONS
                            "${VC_FAST_OPT}")
# memcpy and memset in place of newlib-nano's byte loops, which must not become calls to
# themselves
set_source_files_properties(app/src/memory.c PROPERTIES COMPILE_OPTIONS
                            "-O2;-fno-tree-loop-distribute-patterns")
# boot.cpp reads the µBL board file and µBL's application interface.
set_source_files_properties(app/src/boot.cpp PROPERTIES
    INCLUDE_DIRECTORIES "${VC_MUBL_DIR}/src;${VC_MUBL_DIR}/app")
set(VC_APP_NAME "${VECTORCONTROL_BOARD}-app")
set_target_properties(app PROPERTIES OUTPUT_NAME "${VC_APP_NAME}" SUFFIX .elf)
vc_firmware_target(app "${VC_APP_OPT}")
target_include_directories(app PRIVATE "${VC_ROOT}/app/include" "${VC_ROOT}/app/chip"
                           "${VC_CHIP_DIR}" "${VC_BOARD_DIR}")
target_compile_definitions(app PRIVATE ${VC_APP_DEFINES})
target_link_libraries(app PRIVATE vc_core)
target_link_options(app PRIVATE ${VC_CPU_FLAGS} ${VC_APP_OPT} -T${VC_APP_LINKER_SCRIPT}
                    -L${CMAKE_BINARY_DIR} -nostartfiles --specs=nano.specs -Wl,--gc-sections
                    -Wl,-Map=${CMAKE_BINARY_DIR}/${VC_APP_NAME}.map)
set_target_properties(app PROPERTIES LINK_DEPENDS "${VC_APP_LINKER_SCRIPT};${VC_MEMORY_LD}")
add_dependencies(app vc_memory_ld)

set(VC_MUBL_IMAGE "${VC_MUBL_DIR}/tools/mubl_image.py")
set(VC_APP_BIN "${CMAKE_BINARY_DIR}/${VC_APP_NAME}.bin")
set(VC_APP_APJ "${CMAKE_BINARY_DIR}/${VC_APP_NAME}.apj")
set(VC_IMAGE "${CMAKE_BINARY_DIR}/${VC_MUBL_BOARD_NAME}-${VC_MUBL_HW_VERSION_MAJOR}.${VC_MUBL_HW_VERSION_MINOR}-${VC_SW_VERSION_MAJOR}.${VC_SW_VERSION_MINOR}.${VC_GIT_SHORT}.bin")
add_custom_command(TARGET app POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:app> ${VC_APP_BIN}
    COMMAND ${CMAKE_SIZE} $<TARGET_FILE:app>
    # The firmware is single-precision only: fail if a double-precision instruction or helper links in.
    COMMAND ${Python3_EXECUTABLE} ${VC_ROOT}/tools/check_float_only.py --objdump ${CMAKE_OBJDUMP}
            $<TARGET_FILE:app>
    # Every fault and unused interrupt vector must reach the handler that stops the bridge.
    COMMAND ${Python3_EXECUTABLE} ${VC_ROOT}/tools/check_fault_vectors.py --objdump ${CMAKE_OBJDUMP}
            --nm ${CMAKE_NM} $<TARGET_FILE:app>
    # The descriptor's size and CRCs; µBL boots only an image whose CRCs and board ID match.
    COMMAND ${Python3_EXECUTABLE} ${VC_MUBL_IMAGE} stamp ${VC_APP_BIN}
    COMMAND ${Python3_EXECUTABLE} ${VC_MUBL_IMAGE} apj ${VC_APP_BIN} --board-id ${VC_MUBL_BOARD_ID}
            -o ${VC_APP_APJ}
    COMMAND ${CMAKE_COMMAND} -E copy ${VC_APP_BIN} ${VC_IMAGE}
    BYPRODUCTS ${VC_APP_BIN} ${VC_APP_APJ}
    COMMENT "${VC_APP_NAME}.bin (stamped for mubl), .apj, checks"
    VERBATIM)

# --- Bootloader --------------------------------------------------------------------------------

# µBL's own makefile, with the board file in boards/<board>/mubl and this build's toolchain.
find_program(VC_MAKE NAMES gmake make REQUIRED)
string(REGEX REPLACE "gcc(\\.exe)?$" "" VC_CROSS "${CMAKE_C_COMPILER}")
set(VC_MUBL_BUILD "${CMAKE_BINARY_DIR}/mubl")
set(VC_BL_NAME "${VECTORCONTROL_BOARD}-bootloader")
if(NOT DEFINED VC_BOOTLOADER_MAX_SIZE)
    set(VC_BOOTLOADER_MAX_SIZE 0)
endif()
add_custom_target(bootloader ALL
    COMMAND ${VC_MAKE} --no-print-directory -C ${VC_MUBL_DIR} BOARD=${VECTORCONTROL_BOARD}
            BOARD_DIR=${VC_MUBL_BOARD_DIR} BUILD=${VC_MUBL_BUILD} CROSS=${VC_CROSS}
    COMMAND ${CMAKE_COMMAND} -E copy ${VC_MUBL_BUILD}/mubl.elf ${CMAKE_BINARY_DIR}/${VC_BL_NAME}.elf
    COMMAND ${CMAKE_COMMAND} -E copy ${VC_MUBL_BUILD}/mubl.bin ${CMAKE_BINARY_DIR}/${VC_BL_NAME}.bin
    COMMAND ${CMAKE_COMMAND} -E copy ${VC_MUBL_BUILD}/mubl.hex ${CMAKE_BINARY_DIR}/${VC_BL_NAME}.hex
    COMMAND ${CMAKE_COMMAND} -DFILE=${CMAKE_BINARY_DIR}/${VC_BL_NAME}.bin
            -DMAX_SIZE=${VC_BOOTLOADER_MAX_SIZE} -P ${VC_ROOT}/cmake/check_size.cmake
    BYPRODUCTS ${CMAKE_BINARY_DIR}/${VC_BL_NAME}.elf ${CMAKE_BINARY_DIR}/${VC_BL_NAME}.bin
               ${CMAKE_BINARY_DIR}/${VC_BL_NAME}.hex
    COMMENT "${VC_BL_NAME} (mubl)"
    VERBATIM)
