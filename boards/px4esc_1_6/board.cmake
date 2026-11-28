# Pixhawk ESC 1.6 (STM32F446, DRV8302)
set(VC_CHIP stm32f446)
set(VC_CPU_FLAGS -mthumb -mcpu=cortex-m4 -mfloat-abi=hard -mfpu=fpv4-sp-d16)
# Name, board ID, hardware version and the flash layout: mubl/board.h (the µBL board file)
# µBL's region (MUBL_BL_SIZE) runs up to the application and so covers the parameter sectors;
# µBL itself must stay in sector 0.
set(VC_BOOTLOADER_MAX_SIZE 16384)
