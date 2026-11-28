/*
Copyright (C) 2014-2015 Thiemar Pty Ltd

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in
all copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
*/

#include <cstdint>

#include "boot.h"

/*
The board's µBL board file (boards/<board>/mubl/board.h) and µBL's derived
settings: the handoff address, board ID, name and hardware version are the
ones the bootloader was built with.
*/
#include "mubl/board.h"
#include "mubl_config.h"
#include "mubl_app.h"


#if MUBL_COMPAT_AP_PERIPH || MUBL_FAMILY == MUBL_FAMILY_F0
#error "the application's linker script reserves only the handoff block at the start of RAM"
#endif


/*
ArduPilot/PX4 image descriptor, right after the vector table (boards/<board>/
app.ld). The build fills in the CRCs and the size (tools/mubl_image.py stamp in
third_party/mubl); the bootloader boots the image only if they and the board
ID match. Read through a volatile pointer: the stamped values are not the ones
the compiler sees.
*/
struct app_descriptor_t {
    uint8_t signature[8];
    uint32_t image_crc1;
    uint32_t image_crc2;
    uint32_t image_size;
    uint32_t git_hash;
    uint8_t version_major;
    uint8_t version_minor;
    uint16_t board_id;
    uint8_t reserved[8];
};
static_assert(sizeof(app_descriptor_t) == 36u, "the AP descriptor is 36 bytes");


__attribute__((section(".app_descriptor"), used))
const volatile struct app_descriptor_t app_descriptor = {
    {0x40u, 0xA2u, 0xE4u, 0xF1u, 0x64u, 0x68u, 0x91u, 0x06u},
    0u, 0u, 0u,
    VC_GIT_HASH,
    SW_VERSION_MAJOR,
    SW_VERSION_MINOR,
    MUBL_BOARD_ID,
    {0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u}
};


const char boot_board_name[] = MUBL_BOARD_NAME;
const uint8_t boot_hw_version_major = MUBL_HW_VERSION_MAJOR;
const uint8_t boot_hw_version_minor = MUBL_HW_VERSION_MINOR;


void boot_read_handoff(struct boot_info_t& out) {
    mubl_info_t info;

    out.can_bitrate = BOOT_DEFAULT_CAN_BITRATE;
    out.can_node_id = 0u;
    out.handoff_valid = mubl_app_info(&info);

    if (out.handoff_valid) {
        if (info.can_bitrate == 1000000u || info.can_bitrate == 500000u ||
                info.can_bitrate == 250000u || info.can_bitrate == 125000u) {
            out.can_bitrate = info.can_bitrate;
        }
        if (info.can_node_id <= 127u) {
            out.can_node_id = info.can_node_id;
        }
    }
}


void boot_confirm(void) {
    mubl_app_confirm();
}


void boot_request_update(uint8_t node_id, uint32_t bitrate, uint8_t server,
                         const char* path) {
    mubl_app_request(MUBL_LINK_DRONECAN, node_id, bitrate, server, path, 0u,
                     0u);
}


uint8_t boot_version_major(void) {
    return app_descriptor.version_major;
}


uint8_t boot_version_minor(void) {
    return app_descriptor.version_minor;
}


uint32_t boot_git_hash(void) {
    return app_descriptor.git_hash;
}


uint64_t boot_image_crc(void) {
    return (uint64_t(app_descriptor.image_crc2) << 32u) |
           app_descriptor.image_crc1;
}
