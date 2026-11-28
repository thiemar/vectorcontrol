/*
 * µBL bootloader board file for the PX4ESC 1.6 (STM32F446RE: 512 KiB flash in 16/64/128 KiB
 * sectors, 128 KiB RAM, 8 MHz crystal, DRV8302 gate driver).  Built by the firmware build from
 * third_party/mubl; the application's flash and RAM layout (cmake/memory.ld.S) and its
 * descriptor's board ID come from here too.
 *
 * Flash: bootloader 0x08000000 (sector 0, 16 KiB), parameters 0x08004000 (sectors 1-2, 32 KiB,
 * FLASH_PARAM_ADDRESS in ../board.h), application 0x0800C000 (sectors 3-7, 464 KiB), as before.
 * µBL needs the application straight after its own region, so that region (MUBL_BL_SIZE) is
 * sectors 0-2: µBL itself is in sector 0 (the firmware build fails if it outgrows it, see
 * VC_BOOTLOADER_MAX_SIZE in ../board.cmake), and it never writes below the application, so an
 * update keeps the parameters.  RAM: the application uses SRAM1 (112 KiB), and so does µBL.
 *
 * DroneCAN on CAN1, PB8/PB9 (AF9).  While the bootloader runs, the DRV8302's EN_GATE (PA5),
 * DC_CAL (PA6) and GAIN (PB2) are held low, as the previous bootloader did.
 */
#define MUBL_FAMILY MUBL_FAMILY_F4
#define MUBL_BOARD_NAME "org.pixhawk.px4esc-v1"
#define MUBL_BOARD_ID 4461
#define MUBL_HW_VERSION_MAJOR 1
#define MUBL_HW_VERSION_MINOR 6

#define MUBL_BL_SIZE (48 * 1024)
#define MUBL_APP_SIZE (512 * 1024 - MUBL_BL_SIZE)
#define MUBL_RAM_BASE 0x20000000
#define MUBL_RAM_SIZE (112 * 1024)
#define MUBL_HSE_HZ 8000000

#define MUBL_DRONECAN 1
#define MUBL_LINK_PRIORITY MUBL_LINK_DRONECAN
/* Stay in the bootloader after three boots the application did not confirm (crash loops). */
#define MUBL_MAX_BOOT_ATTEMPTS 3
/*
 * The application takes its node ID only from the handoff and allocates none itself: start it
 * only once DroneCAN has a node ID (allocated here, unless handed off).
 */
#define MUBL_DC_WAIT_ALLOC 1

#define MUBL_CAN_RX_PIN MUBL_PIN('B', 8, 9)
#define MUBL_CAN_TX_PIN MUBL_PIN('B', 9, 9)
#define MUBL_OUTPUT_PINS {MUBL_PIN('A', 5, 0), 0}, {MUBL_PIN('A', 6, 0), 0}, {MUBL_PIN('B', 2, 0), 0}
