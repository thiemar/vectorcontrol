cmake_minimum_required(VERSION 3.22)
project(vectorcontrol VERSION 1.0.0 LANGUAGES C CXX ASM)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS ON)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)

set(VECTORCONTROL_BOARD host CACHE STRING "Target board: host, or a directory under boards/")
set(VC_ROOT "${CMAKE_CURRENT_SOURCE_DIR}")

set(VC_BOARD_DIR "${VC_ROOT}/boards/${VECTORCONTROL_BOARD}")
if(NOT EXISTS "${VC_BOARD_DIR}/board.cmake")
    message(FATAL_ERROR "Unknown VECTORCONTROL_BOARD '${VECTORCONTROL_BOARD}': no ${VC_BOARD_DIR}/board.cmake")
endif()
include("${VC_BOARD_DIR}/board.cmake")

# Software version reported over DroneCAN, in the image descriptor and in the image name.
set(VC_SW_VERSION_MAJOR ${PROJECT_VERSION_MAJOR})
set(VC_SW_VERSION_MINOR ${PROJECT_VERSION_MINOR})

# Warnings for the portable code, the chip support and the host tests. The generated DroneCAN
# code and the board HALs keep the warning level they were written for.
set(VC_WARNINGS -Wall -Wextra -Wshadow -Wdouble-promotion)
set(VC_HOST_SANITIZERS -fsanitize=address,undefined -fno-omit-frame-pointer)

# Portable code: the control core, the supervisor, the parameters, the DroneCAN node and the
# gate driver protocol, built identically for the host tests and every board. Nothing here
# touches registers.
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
    include("${VC_ROOT}/app/chip/${VC_CHIP}/chip.cmake")
    include("${VC_ROOT}/cmake/firmware.cmake")
endif()
