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

#include "drv8305.h"


uint8_t drv8305_write_settings(
    const struct drv8305_settings_t& settings,
    drv8305_read_t read,
    drv8305_write_t write
) {
    const struct {
        uint8_t addr;
        uint16_t value;
    } regs[] = {
        {DRV8305_HS_DRV_CTL_ADDR, settings.hs_drv_ctl},
        {DRV8305_LS_DRV_CTL_ADDR, settings.ls_drv_ctl},
        {DRV8305_DRV_CTL_ADDR, settings.drv_ctl},
        {DRV8305_IC_OP_ADDR, settings.ic_op},
        {DRV8305_SHUNT_CTL_ADDR, settings.shunt_ctl},
        {DRV8305_VDS_CTL_ADDR, settings.vds_ctl}
    };
    const uint32_t count = sizeof(regs) / sizeof(regs[0]);
    uint32_t i;

    for (i = 0; i < count; i++) {
        write(regs[i].addr, uint16_t(regs[i].value & 0x7FFu));
    }

    /*
    Read every register back, not just the last one written: each write
    lands in a different register, and the VDS threshold in particular must
    be checked where it actually lives (0xC).
    */
    for (i = 0; i < count; i++) {
        if ((read(regs[i].addr) & 0x7FFu) != (regs[i].value & 0x7FFu)) {
            return regs[i].addr;
        }
    }

    return 0u;
}


struct drv8305_status_t drv8305_read_status(drv8305_read_t read) {
    struct drv8305_status_t status;
    uint16_t value;

    const uint16_t warning = uint16_t(read(DRV8305_WARN_ADDR) & 0x7FFu);
    status.warning = (warning & DRV8305_WARN_MASK) ?
                     0x4000u | (warning & DRV8305_WARN_MASK) : 0u;

    status.fault = 0u;
    if ((value = uint16_t(read(DRV8305_OV_VDS_FAULT_ADDR) & 0x7FFu)) != 0u) {
        status.fault = 0x1000u | value;
    } else if ((value = uint16_t(read(DRV8305_IC_FAULT_ADDR) & 0x7FFu)) != 0u) {
        status.fault = 0x2000u | value;
    } else if ((value = uint16_t(read(DRV8305_DRV_FAULT_ADDR) & 0x7FFu)) != 0u) {
        status.fault = 0x3000u | value;
    } else if (warning & DRV8305_WARN_FAULT) {
        status.fault = DRV8305_STATUS_FAULT_ONLY;
    }

    return status;
}


struct drv8305_status_t drv8305_clear_faults(
    const struct drv8305_settings_t& settings,
    drv8305_read_t read,
    drv8305_write_t write
) {
    write(DRV8305_IC_OP_ADDR,
          uint16_t((settings.ic_op | DRV8305_CLR_FLTS) & 0x7FFu));
    return drv8305_read_status(read);
}
