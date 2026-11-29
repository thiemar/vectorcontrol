# Firmware for one board via µcore's mucore_add_firmware():
# builds the µBL bootloader, application, post-build float/fault/ELF checks,
# stamped .bin, .apj, and DroneCAN-named image.

# Keep CMake's build-type flags from adding -DNDEBUG so build types never change firmware behavior.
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

set(VC_CONFIG_HEADER "${VC_BOARD_DIR}/board.h")
set(VC_CHIP_DIR "${VC_ROOT}/app/chip/${VC_DRIVE_CHIP}")

# -Os overall, -O2 for the hot FOC interrupt path (control core + chip drive).
# Never use -ffast-math: parameter checks rely on NaN comparing false for erased flash.
set(VC_FAST_OPT -O2 -fno-math-errno)

# Generated DroneCAN types, transport, and node services (no board header).
add_library(vc_dronecan STATIC app/dronecan/dronecan.c)
target_include_directories(vc_dronecan PUBLIC "${VC_ROOT}/app/dronecan")
target_compile_options(vc_dronecan PRIVATE -Os -Wall -Wextra -Wno-unused-function -Wno-unused-parameter)

# Portable control core, supervisor, configuration, DroneCAN node, and DRV8305 policy.
add_library(vc_core STATIC ${VC_CORE_SOURCES})
set_source_files_properties(app/src/motor_control.cpp app/src/identifier.cpp
                            PROPERTIES COMPILE_OPTIONS "${VC_FAST_OPT}")
target_include_directories(vc_core PUBLIC
    "${VC_ROOT}/app/include"
    "${MUCORE_THIRD_PARTY}/CMSIS_6/CMSIS/Core/Include"
    "${MUCORE_ROOT}/src/mucore/chip/${VC_CHIP}"
)
if(VC_CHIP STREQUAL "stm32f3")
    target_include_directories(vc_core PUBLIC "${MUCORE_THIRD_PARTY}/cmsis-device-f3/Include")
elseif(VC_CHIP STREQUAL "stm32f4")
    target_include_directories(vc_core PUBLIC "${MUCORE_THIRD_PARTY}/cmsis-device-f4/Include")
endif()
target_compile_definitions(vc_core PUBLIC ${VC_DEVICE})
target_compile_options(vc_core PRIVATE -Os -Wall -Wdouble-promotion -include "${VC_CONFIG_HEADER}")
target_link_libraries(vc_core PUBLIC vc_dronecan mucore::core)

# Board, chip drive, and system glue sources (only these force-include board.h).
set(_vc_app_sources
    "app/chip/${VC_DRIVE_CHIP}/drive.cpp"
    ${VC_BOARD_SOURCES}
    "${VC_BOARD_DIR}/board.cpp"
    app/src/hal.cpp
    app/src/main.cpp
    app/src/memory.c
)
set_source_files_properties(${_vc_app_sources} PROPERTIES
    COMPILE_OPTIONS "-include;${VC_CONFIG_HEADER}")
set_source_files_properties("app/chip/${VC_DRIVE_CHIP}/drive.cpp" PROPERTIES
    COMPILE_OPTIONS "-include;${VC_CONFIG_HEADER};${VC_FAST_OPT}")
set_source_files_properties(app/src/memory.c PROPERTIES
    COMPILE_OPTIONS "-O2;-fno-tree-loop-distribute-patterns")

set(_extra_fw_args "")
if(DEFINED VC_CONFIG_SIZE)
    list(APPEND _extra_fw_args CONFIG_SIZE "${VC_CONFIG_SIZE}")
endif()
if(DEFINED VC_FLASH_ORIGIN)
    list(APPEND _extra_fw_args FLASH_ORIGIN "${VC_FLASH_ORIGIN}")
endif()
if(DEFINED VC_FLASH_SIZE)
    list(APPEND _extra_fw_args FLASH_SIZE "${VC_FLASH_SIZE}")
endif()
if(DEFINED VC_FLASH_SIZE_NO_BL)
    list(APPEND _extra_fw_args FLASH_SIZE_NO_BL "${VC_FLASH_SIZE_NO_BL}")
endif()
if(DEFINED VC_RAM_SIZE)
    list(APPEND _extra_fw_args RAM_SIZE "${VC_RAM_SIZE}")
endif()
if(DEFINED VC_RAM_RESERVED)
    list(APPEND _extra_fw_args RAM_RESERVED "${VC_RAM_RESERVED}")
endif()
if(DEFINED VC_MIN_STACK)
    list(APPEND _extra_fw_args MIN_STACK "${VC_MIN_STACK}")
endif()
if(DEFINED VC_BOOTLOADER_MAX_SIZE)
    list(APPEND _extra_fw_args BOOTLOADER_MAX_SIZE "${VC_BOOTLOADER_MAX_SIZE}")
endif()

mucore_add_firmware(
    TARGET app
    OUTPUT_NAME "${VECTORCONTROL_BOARD}-app"
    BOOTLOADER_NAME "${VECTORCONTROL_BOARD}-bootloader"
    BOARD "${VECTORCONTROL_BOARD}"
    BOARD_DIR "${VC_BOARD_DIR}"
    BOOTLOADER "${VC_BOOTLOADER}"
    CHIP "${VC_CHIP}"
    DEVICE "${VC_DEVICE}"
    VERSION_MAJOR ${VC_SW_VERSION_MAJOR}
    VERSION_MINOR ${VC_SW_VERSION_MINOR}
    GIT_SHORT "${VC_GIT_SHORT}"
    DRONECAN_IMAGE
    SOURCES ${_vc_app_sources}
    LIBRARIES vc_core vc_dronecan
    INCLUDE_DIRS
        "${VC_ROOT}/app/include"
        "${VC_ROOT}/app/chip"
        "${VC_CHIP_DIR}"
        "${VC_BOARD_DIR}"
    ${_extra_fw_args}
)
