# Thiemar miniquad ESC 1.0 (STM32F302, DRV8305 with EN_GATE)
set(VC_CHIP stm32f302)
set(VC_CPU_FLAGS -mthumb -mcpu=cortex-m4 -mfloat-abi=hard -mfpu=fpv4-sp-d16)
# Name, board ID, hardware version and the flash layout: mubl/board.h (the µBL board file)
# The DRV8305 on SPI3
set(VC_BOARD_SOURCES app/chip/stm32f302/drv8305_spi.cpp)
