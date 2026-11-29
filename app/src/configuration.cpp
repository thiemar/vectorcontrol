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

#include <cstdlib>
#include <cstring>

#include "configuration.h"


struct flash_param_values_t {
    uint64_t crc;
    uint32_t version;
    float values[64];
};


/*
CRC-64-WE (polynomial 0x42F0E1EBA9EA3693, initial value and final XOR all
ones), the CRC libuavcan's DataTypeSignatureCRC computes, so parameters saved
by earlier firmware still load.
*/
static uint64_t crc64_we_(const uint8_t* data, size_t length) {
    uint64_t crc = 0xFFFFFFFFFFFFFFFFull;
    while (length--) {
        crc ^= uint64_t(*data++) << 56u;
        for (size_t i = 0; i < 8u; i++) {
            crc = (crc & (1ull << 63u)) ? (crc << 1u) ^ 0x42F0E1EBA9EA3693ull
                                         : crc << 1u;
        }
    }
    return crc ^ 0xFFFFFFFFFFFFFFFFull;
}


static uint64_t flash_param_crc_(const struct flash_param_values_t& values) {
    return crc64_we_((const uint8_t*)&values.version,
                     sizeof(values) - sizeof(values.crc));
}


const static struct param_t param_config_[NUM_PARAMS] = {
    /*
    Index, type, name,
        default value, min value, max value
    */

    /* Index of this ESC in throttle command messages. */
    {PARAM_UAVCAN_ESC_INDEX, PARAM_TYPE_INT, "esc_index",
        0.0f, 0.0f, 15.0f},

    /*
    Interval between publication of UAVCAN standard ESC status messages, in
    microseconds. Zero disables publication.
    */
    {PARAM_UAVCAN_ESCSTATUS_INTERVAL, PARAM_TYPE_INT, "int_status",
        50e3f, 0, 1e6f},

    /*
    Interval between publication of extended ESC status messages, in
    microseconds. Zero disables publication.
    */
    {PARAM_THIEMAR_STATUS_INTERVAL, PARAM_TYPE_INT, "int_ext_status",
        50e3, 0, 1e6f},

    /* Data type ID of extended ESC status message. */
    {PARAM_THIEMAR_STATUS_ID, PARAM_TYPE_INT, "id_ext_status",
        20034, 1, 65535},

    /*
    Number of motor poles. Used to convert mechanical speeds to electrical
    speeds.
    */
    {PARAM_MOTOR_NUM_POLES, PARAM_TYPE_INT, "mot_num_poles",
        14.0f, 2.0f, 40.0f},

    /*
    Motor current limit in amps. This determines the maximum current
    controller setpoint, as well as the maximum allowable current setpoint
    slew rate.
    */
    {PARAM_MOTOR_I_MAX, PARAM_TYPE_FLOAT, "mot_i_max",
        40.0f, 1.0f, 60.0f},

    /*
    Motor voltage limit in volts. The current controller's commanded voltage
    will never exceed this value.

    Note that this may safely be above the nominal voltage of the motor; to
    determine the actual motor voltage limit, divide the motor's rated maximum
    power by the motor current limit.
    */
    {PARAM_MOTOR_V_MAX, PARAM_TYPE_FLOAT, "mot_v_max",
        14.8f, 0.5f, 27.0f},

    /*
    Acceleration voltage limit in volts. In conjunction with the motor's
    resistance, determines the maximum acceleration torque.
    */
    {PARAM_MOTOR_V_ACCEL, PARAM_TYPE_FLOAT, "mot_v_accel",
        1.0f, 0.1f, 2.0f},

    /* Motor resistance in ohms. This is estimated on start-up. */
    {PARAM_MOTOR_RS, PARAM_TYPE_FLOAT, "mot_rs",
        1e-3f, 1e-3f, 20.0f},

    /* Motor inductance in henries. This is estimated on start-up. */
    {PARAM_MOTOR_LS, PARAM_TYPE_FLOAT, "mot_ls",
        1e-3f, 1e-6f, 1e-2f},

    /*
    Motor KV in RPM per volt. This can be taken from the motor's spec sheet;
    accuracy will help control performance but a 20% error is fine.
    */
    {PARAM_MOTOR_KV, PARAM_TYPE_FLOAT, "mot_kv",
        1000.0f, 20.0f, 8000.0f},

    /*
    Control bandwidth in hertz. Sets the input low-pass filter corner
    frequency and influences inner loop and estimator bandwidth.
    */
    {PARAM_CONTROL_BANDWIDTH, PARAM_TYPE_FLOAT, "ctl_bw",
        100.0f, 50.0f, 500.0f},

    /*
    Dimensionless control gain, used to scale the motor's measured resistance
    when determining acceleration torque.
    */
    {PARAM_CONTROL_GAIN, PARAM_TYPE_FLOAT, "ctl_gain",
        1.0f, 0.01f, 100.0f},

    /*
    Rotation direction of the motor: 0 is normal, 1 is reverse.
    */
    {PARAM_CONTROL_DIRECTION, PARAM_TYPE_INT, "ctl_dir",
        0.0f, 0.0f, 1.0f},

    /*
    Braking limit, expressed as a fraction of maximum motor current to be
    applied in negative torque. A value of 1.0 will permit symmetric
    acceleration and deceleration; a value of 0.1 will minimize active
    deceleration during normal operating modes.
    */
    {PARAM_CONTROL_BRAKING, PARAM_TYPE_FLOAT, "ctl_braking",
        1.0f, 0.1f, 1.0f},

    /*
    1 to measure mot_rs and mot_ls the next time the motor is armed (with the
    rotor at rest; a turning rotor is refused with a fault). A successful
    measurement writes both, sets this to 0 and saves the parameters. After
    the parameters of earlier firmware, so their blocks still load (with
    this at 1); new parameters go after it the same way.
    */
    {PARAM_MOTOR_IDENTIFY, PARAM_TYPE_INT, "mot_ident",
        1.0f, 0.0f, 1.0f},

    /*
    1 for an aircraft: once the motor has run locked for ctl_takeoff_s, no
    limit stops it until a zero throttle or the command timeout. Bus
    overvoltage and the phase overcurrent trip are reported and ignored; a
    stall or a gate driver fault (cleared at once) starts the motor again
    from a probe, below the minimum bus voltage too; there is no
    temperature derating. Each shows in NodeStatus as health ERROR, with
    its code, until the next arm. Applies from the next arm.
    */
    {PARAM_CONTROL_FLIGHT_OVERRIDE, PARAM_TYPE_INT, "ctl_flight_override",
        0.0f, 0.0f, 1.0f},

    /*
    Takeoff for ctl_flight_override, in seconds: running locked for this
    long without a break.
    */
    {PARAM_CONTROL_TAKEOFF_S, PARAM_TYPE_FLOAT, "ctl_takeoff_s",
        1.0f, 0.1f, 60.0f}
};


Configuration::Configuration(void) {
    size_t i;
    struct flash_param_values_t stored;
    memcpy(&stored, configuration_storage(), sizeof(stored));

    static_assert(NUM_PARAMS <= sizeof(stored.values) / sizeof(float),
                  "The stored block holds 64 values");

    revision_ = 1u;
    if (flash_param_crc_(stored) == stored.crc &&
            stored.version == FLASH_PARAM_VERSION) {
        for (i = 0; i < NUM_PARAMS; i++) {
            /* Values past the end of an older block are erased flash (NaN) */
            if (param_config_[i].min_value <= stored.values[i] &&
                stored.values[i] <= param_config_[i].max_value) {
                params_[i] = stored.values[i];
            } else {
                params_[i] = param_config_[i].default_value;
            }
        }
    } else {
        reset_params();
    }
}


void Configuration::read_control_params(
    struct control_params_t& params
) const {
    params.rs_r = params_[PARAM_MOTOR_RS];
    params.ls_h = params_[PARAM_MOTOR_LS];
    params.kv_rpm_per_v = params_[PARAM_MOTOR_KV];
    params.num_poles = uint32_t(params_[PARAM_MOTOR_NUM_POLES]);
    params.max_current_a = params_[PARAM_MOTOR_I_MAX];
    params.max_voltage_v = params_[PARAM_MOTOR_V_MAX];
    params.accel_voltage_v = params_[PARAM_MOTOR_V_ACCEL];
    params.bandwidth_hz = params_[PARAM_CONTROL_BANDWIDTH];
    params.gain = params_[PARAM_CONTROL_GAIN];
    params.braking_frac = params_[PARAM_CONTROL_BRAKING];
    params.reverse = params_[PARAM_CONTROL_DIRECTION] != 0.0f;
    params.identify = params_[PARAM_MOTOR_IDENTIFY] != 0.0f;
    params.flight_override = params_[PARAM_CONTROL_FLIGHT_OVERRIDE] != 0.0f;
    params.takeoff_s = params_[PARAM_CONTROL_TAKEOFF_S];
}


static size_t _find_param_index_by_name(
    const char* name,
    const struct param_t params[]
) {
    size_t i, j;

    for (i = 0; i < NUM_PARAMS; i++) {
        for (j = 0; j < PARAM_NAME_MAX_LEN &&
                    params[i].name[j] == name[j]; j++) {
            if (name[j] == 0) {
                return i;
            }
        }
    }

    return NUM_PARAMS;
}


bool Configuration::get_param_by_name(
    struct param_t& out_param,
    const char* name
) {
    size_t idx;

    idx = _find_param_index_by_name(name, param_config_);
    return get_param_by_index(out_param, (uint8_t)idx);
}


bool Configuration::get_param_by_index(
    struct param_t& out_param,
    uint8_t index
) {
    if (index >= NUM_PARAMS) {
        return false;
    }

    out_param = param_config_[index];
    return true;
}


bool Configuration::set_param_value_by_name(const char* name, float value) {
    size_t idx;

    idx = _find_param_index_by_name(name, param_config_);
    return set_param_value_by_index((uint8_t)idx, value);
}


bool Configuration::set_param_value_by_index(uint8_t index, float value) {
    if (index >= NUM_PARAMS) {
        return false;
    }

    if (param_config_[index].min_value <= value &&
            value <= param_config_[index].max_value) {
        if (param_config_[index].public_type == PARAM_TYPE_INT) {
            /* Whole numbers only (the stored value is a float) */
            value = float(int32_t(value + (value < 0.0f ? -0.5f : 0.5f)));
        }
        if (params_[index] != value) {
            params_[index] = value;
            revision_++;
        }
        return true;
    } else {
        return false;
    }
}


void Configuration::reset_params(void) {
    size_t i;
    for (i = 0; i < NUM_PARAMS; i++) {
        params_[i] = param_config_[i].default_value;
    }
    revision_++;
}


void Configuration::write_params(void) {
    static_assert(!(sizeof(params_) & 0x3u),
                  "Size of params_ must be a multiple of 4");

    struct flash_param_values_t new_flash_param_values;

    memset(&new_flash_param_values, 0xFFu,
           sizeof(struct flash_param_values_t));
    memcpy(new_flash_param_values.values, params_, sizeof(params_));
    new_flash_param_values.version = FLASH_PARAM_VERSION;
    new_flash_param_values.crc = flash_param_crc_(new_flash_param_values);

    configuration_storage_write(&new_flash_param_values,
                                sizeof(new_flash_param_values));
}
