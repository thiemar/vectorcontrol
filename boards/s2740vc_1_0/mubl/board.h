/*
 * µBL bootloader board file for the Thiemar S2740VC 1.0 (STM32F302K8: 64 KiB flash in 2 KiB
 * pages, 16 KiB RAM, 8 MHz crystal).  Built by the firmware build from third_party/mubl; the
 * application's flash and RAM layout (cmake/memory.ld.S) and its descriptor's board ID come
 * from here too.
 *
 * Flash: bootloader 0x08000000 (10 KiB), application 0x08002800 (50 KiB), parameters
 * 0x0800F000 (4 KiB, FLASH_PARAM_ADDRESS in ../board.h; outside the application region, so an
 * update keeps them).
 *
 * DroneCAN on PA11/PA12 (AF9).  PB6 is the transceiver's silent input, held low.  PA8-10 (the
 * gate driver inputs) stay inputs, as after reset.
 */
#define MUBL_FAMILY MUBL_FAMILY_F3
#define MUBL_BOARD_NAME "com.thiemar.s2740vc-v1"
#define MUBL_BOARD_ID 3021
#define MUBL_HW_VERSION_MAJOR 1
#define MUBL_HW_VERSION_MINOR 0

#define MUBL_BL_SIZE (10 * 1024)       /* µBL is about 8 KiB: room to grow */
#define MUBL_APP_SIZE (64 * 1024 - MUBL_BL_SIZE - 4 * 1024)
#define MUBL_RAM_BASE 0x20000000
#define MUBL_RAM_SIZE (16 * 1024)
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

#define MUBL_CAN_RX_PIN MUBL_PIN('A', 11, 9)
#define MUBL_CAN_TX_PIN MUBL_PIN('A', 12, 9)
#define MUBL_CAN_STANDBY_PIN MUBL_PIN('B', 6, 0)
