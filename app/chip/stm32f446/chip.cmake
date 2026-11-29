# STM32F446 (Cortex-M4F with FPv4-SP): compiler flags, the CMSIS headers (Arm's
# core, ST's device header for the board's VC_DEVICE) and the chip layer.
set(VC_CPU_FLAGS -mthumb -mcpu=cortex-m4 -mfloat-abi=hard -mfpu=fpv4-sp-d16)

set(VC_CHIP_INCLUDES
    "${VC_ROOT}/third_party/CMSIS_6/CMSIS/Core/Include"
    "${VC_ROOT}/third_party/cmsis-device-f4/Include"
    "${VC_ROOT}/app/chip"
    "${VC_ROOT}/app/chip/stm32f446"
)
set(VC_CHIP_DEFINES ${VC_DEVICE})

# Vector table and reset handler, GPIO, SysTick, and the family's clocks and flash
# (app/chip/stm32.h). The drive (app/chip/stm32f446/drive.cpp) is added by cmake/firmware.cmake.
set(VC_CHIP_SOURCES
    app/chip/startup.c
    app/chip/stm32.c
    app/chip/stm32f446/system.c
)
