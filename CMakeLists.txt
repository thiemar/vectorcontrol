cmake_minimum_required(VERSION 3.22)

set(VECTORCONTROL_BOARD host CACHE STRING "Target board: host, or a directory under boards/")
set(VC_BOARD_DIR "${CMAKE_CURRENT_LIST_DIR}/boards/${VECTORCONTROL_BOARD}")
if(NOT EXISTS "${VC_BOARD_DIR}/board.cmake")
    message(FATAL_ERROR "Unknown VECTORCONTROL_BOARD '${VECTORCONTROL_BOARD}': no ${VC_BOARD_DIR}/board.cmake")
endif()
if(NOT VECTORCONTROL_BOARD STREQUAL "host" AND NOT CMAKE_TOOLCHAIN_FILE)
    set(CMAKE_TOOLCHAIN_FILE "${CMAKE_CURRENT_LIST_DIR}/third_party/mucore/cmake/arm-none-eabi.cmake")
endif()

project(vectorcontrol VERSION 1.0.0 LANGUAGES C CXX ASM)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

set(VC_BOOTLOADER mubl CACHE STRING "Bootloader layout: mubl (default) or none (SWD)")
set_property(CACHE VC_BOOTLOADER PROPERTY STRINGS mubl none)
if(NOT VC_BOOTLOADER STREQUAL "mubl" AND NOT VC_BOOTLOADER STREQUAL "none")
    message(FATAL_ERROR "VC_BOOTLOADER must be mubl or none (got '${VC_BOOTLOADER}')")
endif()

set(VC_ROOT "${CMAKE_CURRENT_LIST_DIR}")
add_subdirectory(third_party/mucore EXCLUDE_FROM_ALL)
include("${VC_BOARD_DIR}/board.cmake")

set(VC_SW_VERSION_MAJOR ${PROJECT_VERSION_MAJOR})
set(VC_SW_VERSION_MINOR ${PROJECT_VERSION_MINOR})

set(VC_WARNINGS -Wall -Wextra -Wshadow -Wdouble-promotion)
set(VC_HOST_SANITIZERS -fsanitize=address,undefined -fno-omit-frame-pointer)

# Portable code: control core, supervisor, parameters, DroneCAN node, and DRV8305 policy.
set(VC_CORE_SOURCES
    app/src/command.cpp
    app/src/configuration.cpp
    app/src/drv8305.cpp
    app/src/identifier.cpp
    app/src/motor_control.cpp
    app/src/node.cpp
    app/src/protection.cpp
    app/src/supervisor.cpp
)

if(VC_CHIP STREQUAL "host")
    enable_testing()
    add_subdirectory(tests)
else()
    include("${VC_ROOT}/cmake/firmware.cmake")
endif()
