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

#pragma once

#include <cstdint>


/*
The application's side of the µBL bootloader (third_party/mubl, board files in
boards/<board>/mubl): the handoff block at the start of RAM, and the image
descriptor that the build stamps with tools/mubl_image.py.
*/

/* CAN bit rate when the bootloader did not detect one */
#define BOOT_DEFAULT_CAN_BITRATE 1000000u


struct boot_info_t {
    uint32_t can_bitrate;   /* detected by the bootloader, else the default */
    uint8_t can_node_id;    /* from the bootloader (handed off or allocated), else 0 */
    bool handoff_valid;     /* the bootloader's handoff block was valid */
};


/* Read the bootloader's handoff; call before anything can overwrite it. */
void boot_read_handoff(struct boot_info_t& out);

/* This boot is good: the bootloader stops counting it as a failed attempt. */
void boot_confirm(void);

/*
Ask the bootloader to fetch a new image over DroneCAN from `server` at once,
after the next reset; the caller then resets.
*/
void boot_request_update(uint8_t node_id, uint32_t bitrate, uint8_t server,
                         const char* path);

/* From the image descriptor */
uint8_t boot_version_major(void);
uint8_t boot_version_minor(void);
uint32_t boot_git_hash(void);
uint64_t boot_image_crc(void);   /* image_crc2 << 32 | image_crc1, as AP_Periph reports it */

/* Hardware identity, from the board's µBL board file */
extern const char boot_board_name[];
extern const uint8_t boot_hw_version_major;
extern const uint8_t boot_hw_version_minor;
