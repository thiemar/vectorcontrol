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


#define FLASH_PARAM_VERSION 5u


#define PARAM_NAME_MAX_LEN 92u


#include <cstddef>
#include <cstdint>
#include <limits>
#include "fixed.h"
#include "motor_control.h"


/*
Parameter storage, provided by the HAL (the flash at FLASH_PARAM_ADDRESS in
the board's board.h) or by the host tests: the stored block, read in place,
and a write that erases the storage and programs `size` bytes.
*/
const void* configuration_storage(void);
void configuration_storage_write(const void* data, size_t size);


/* Up to */
enum param_index_t {
    PARAM_UAVCAN_ESC_INDEX = 0,
    PARAM_UAVCAN_ESCSTATUS_INTERVAL,
    PARAM_THIEMAR_STATUS_INTERVAL,
    PARAM_THIEMAR_STATUS_ID,
    PARAM_MOTOR_NUM_POLES,
    PARAM_MOTOR_I_MAX,
    PARAM_MOTOR_V_MAX,
    PARAM_MOTOR_V_ACCEL,
    PARAM_MOTOR_RS,
    PARAM_MOTOR_LS,
    PARAM_MOTOR_KV,
    PARAM_CONTROL_BANDWIDTH,
    PARAM_CONTROL_GAIN,
    PARAM_CONTROL_DIRECTION,
    PARAM_CONTROL_BRAKING,
    PARAM_MOTOR_IDENTIFY,
    PARAM_CONTROL_FLIGHT_OVERRIDE,
    PARAM_CONTROL_TAKEOFF_S,
    NUM_PARAMS
};


enum param_type_t {
    PARAM_TYPE_INT = 0,
    PARAM_TYPE_FLOAT
};


struct param_t {
    uint8_t index;
    uint8_t public_type;
    const char* name;
    float default_value;
    float min_value;
    float max_value;
};


/*
The parameters, in RAM, loaded from flash at start-up. A GetSet changes the
value at once: the node's own parameters (esc_index, the status intervals
and data type ID) take effect straight away, and the motor and control
parameters (mot_*, ctl_*) the next time the motor is armed, so a running
motor never changes character mid-flight. revision() counts the changes;
the supervisor passes it to the control core with the values, and the core
reports the revision it is using.
*/
class Configuration {
private:
    float params_[NUM_PARAMS];
    uint32_t revision_;

public:
    Configuration(void);

    /* The motor and control parameters, as the control core takes them */
    void read_control_params(struct control_params_t& params) const;
    uint32_t revision(void) const { return revision_; }

    bool get_param_by_name(struct param_t& out_param, const char* name);
    bool get_param_by_index(struct param_t& out_param, uint8_t index);

    bool set_param_value_by_name(const char* name, float value);
    bool set_param_value_by_index(uint8_t index, float value);

    float get_param_value_by_index(uint8_t index) const {
        if (index >= NUM_PARAMS) {
            return std::numeric_limits<float>::signaling_NaN();
        } else {
            return params_[index];
        }
    }

    void reset_params(void);
    void write_params(void);
};
