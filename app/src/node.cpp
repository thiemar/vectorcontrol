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
#include <cstring>

#include "node.h"


/* Payloads are decoded with tail array optimisation: this is classic CAN */
#define NODE_TAO true


/*
True for a finite float. The firmware is built with -ffast-math, which lets
the compiler assume there are no NaNs or infinities, so a value received from
the bus is checked on its bits.
*/
static bool node_is_finite_(float x) {
    uint32_t bits;
    std::memcpy(&bits, &x, sizeof(bits));
    return (bits & 0x7F800000u) != 0x7F800000u;
}


/* NUL-terminated copy of a DroneCAN byte array of at most `capacity - 1` bytes */
static void node_copy_string_(char* out, size_t capacity, const uint8_t* data,
                              size_t length) {
    if (length > capacity - 1u) {
        length = capacity - 1u;
    }
    std::memcpy(out, data, length);
    out[length] = '\0';
}


static void node_set_string_(uint8_t* data, uint8_t& length, size_t capacity,
                             const char* text) {
    size_t n = std::strlen(text);
    if (n > capacity) {
        n = capacity;
    }
    std::memcpy(data, text, n);
    length = (uint8_t)n;
}


bool EscNode::init(Configuration& configuration,
                   const struct node_identity_t& identity, uint8_t node_id,
                   uint32_t random_seed, uint64_t now_us) {
    configuration_ = &configuration;

    std::memset(&esc_, 0, sizeof(esc_));
    esc_.state = CONTROL_OFF;
    now_us_ = last_tick_us_ = now_us;
    status_time_us_ = extended_status_time_us_ = now_us;
    throttle_pending_ = beep_pending_ = false;
    throttle_raw_ = 0;
    beep_frequency_hz_ = beep_duration_s_ = 0.0f;
    enumeration_active_ = false;
    enumeration_deadline_us_ = 0u;
    restart_ = NODE_RESTART_NONE;
    param_write_ = SUPERVISOR_FLASH_NONE;
    std::memset(&param_write_transfer_, 0, sizeof(param_write_transfer_));
    update_server_ = 0u;
    update_path_[0] = '\0';

    /* xorshift32 needs a nonzero state; mix in the unique ID */
    random_state_ = random_seed;
    for (size_t i = 0; i < sizeof(identity.unique_id); i++) {
        random_state_ = random_state_ * 31u + identity.unique_id[i];
    }
    if (random_state_ == 0u) {
        random_state_ = 0x6D756231u;
    }

    std::memset(&services_, 0, sizeof(services_));
    struct uavcan_protocol_GetNodeInfoResponse& info = services_.info;
    info.status.health = UAVCAN_PROTOCOL_NODESTATUS_HEALTH_OK;
    info.status.mode = UAVCAN_PROTOCOL_NODESTATUS_MODE_OPERATIONAL;
    info.software_version.major = identity.sw_version_major;
    info.software_version.minor = identity.sw_version_minor;
    info.software_version.optional_field_flags =
        UAVCAN_PROTOCOL_SOFTWAREVERSION_OPTIONAL_FIELD_FLAG_VCS_COMMIT |
        UAVCAN_PROTOCOL_SOFTWAREVERSION_OPTIONAL_FIELD_FLAG_IMAGE_CRC;
    info.software_version.vcs_commit = identity.vcs_commit;
    info.software_version.image_crc = identity.image_crc;
    info.hardware_version.major = identity.hw_version_major;
    info.hardware_version.minor = identity.hw_version_minor;
    std::memcpy(info.hardware_version.unique_id, identity.unique_id,
                sizeof(info.hardware_version.unique_id));
    node_set_string_(info.name.data, info.name.len, sizeof(info.name.data),
                     identity.name);
    /* Within the 1 s the message allows, with margin */
    services_.status_period_ms = 900u;
    services_.random = random_;
    services_.random_user = this;

    const dc_subscription_t subscriptions[] = {
        DC_SERVICES_SUBSCRIPTIONS(&services_),
        {DC_TRANSFER_MESSAGE, UAVCAN_EQUIPMENT_ESC_RAWCOMMAND_ID,
         UAVCAN_EQUIPMENT_ESC_RAWCOMMAND_CRC_SEED,
         UAVCAN_EQUIPMENT_ESC_RAWCOMMAND_MAX_SIZE, 1u, on_raw_command_, this},
        {DC_TRANSFER_MESSAGE, UAVCAN_EQUIPMENT_INDICATION_BEEPCOMMAND_ID,
         UAVCAN_EQUIPMENT_INDICATION_BEEPCOMMAND_CRC_SEED,
         UAVCAN_EQUIPMENT_INDICATION_BEEPCOMMAND_MAX_SIZE, 1u,
         on_beep_command_, this},
        {DC_TRANSFER_REQUEST, UAVCAN_PROTOCOL_PARAM_GETSET_REQUEST_ID,
         UAVCAN_PROTOCOL_PARAM_GETSET_REQUEST_CRC_SEED,
         UAVCAN_PROTOCOL_PARAM_GETSET_REQUEST_MAX_SIZE, 2u, on_get_set_, this},
        {DC_TRANSFER_REQUEST, UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_ID,
         UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_CRC_SEED,
         UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_MAX_SIZE, 1u,
         on_execute_opcode_, this},
        {DC_TRANSFER_REQUEST,
         UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_REQUEST_ID,
         UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_REQUEST_CRC_SEED,
         UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_REQUEST_MAX_SIZE, 1u,
         on_begin_firmware_update_, this},
        {DC_TRANSFER_REQUEST, UAVCAN_PROTOCOL_RESTARTNODE_REQUEST_ID,
         UAVCAN_PROTOCOL_RESTARTNODE_REQUEST_CRC_SEED,
         UAVCAN_PROTOCOL_RESTARTNODE_REQUEST_MAX_SIZE, 1u, on_restart_node_,
         this},
        {DC_TRANSFER_REQUEST, UAVCAN_PROTOCOL_ENUMERATION_BEGIN_REQUEST_ID,
         UAVCAN_PROTOCOL_ENUMERATION_BEGIN_REQUEST_CRC_SEED,
         UAVCAN_PROTOCOL_ENUMERATION_BEGIN_REQUEST_MAX_SIZE, 1u,
         on_enumeration_begin_, this},
    };
    static_assert(sizeof(subscriptions) == sizeof(subscriptions_),
                  "subscriptions_ holds every subscription");
    std::memcpy(subscriptions_, subscriptions, sizeof(subscriptions_));

    dc_node_config_t config;
    std::memset(&config, 0, sizeof(config));
    config.subscriptions = subscriptions_;
    config.subscription_count =
        (uint16_t)(sizeof(subscriptions_) / sizeof(subscriptions_[0]));
    config.node_id = node_id <= 127u ? node_id : 0u;
    config.interfaces = 1u;
    config.tx_capacity = NODE_TX_CAPACITY;
    /* NodeStatus, both ESC statuses, Indication, Allocation, and spares */
    config.tid_slots = 8u;

    if (dc_node_arena_size(&config) > sizeof(arena_) ||
            dc_node_init(&node_, &config, arena_, sizeof(arena_)) != 0) {
        return false;
    }
    dc_services_init(&services_, &node_, now_us);
    return true;
}


uint32_t EscNode::random_(void* user) {
    EscNode* self = static_cast<EscNode*>(user);
    uint32_t x = self->random_state_;
    x ^= x << 13u;
    x ^= x >> 17u;
    x ^= x << 5u;
    self->random_state_ = x;
    return x;
}


void EscNode::receive(uint32_t can_id, const uint8_t* data, size_t length,
                      uint64_t now_us) {
    dc_frame_t frame;
    std::memset(&frame, 0, sizeof(frame));

    if (length > sizeof(frame.data)) {
        return;
    }
    frame.id = can_id & 0x1FFFFFFFu;
    frame.len = (uint8_t)length;
    std::memcpy(frame.data, data, length);

    now_us_ = now_us;
    dc_rx_frame(&node_, &frame, now_us);
}


const dc_frame_t* EscNode::peek(uint64_t now_us) {
    return dc_tx_peek(&node_, 0u, now_us);
}


void EscNode::pop(void) {
    dc_tx_pop(&node_, 0u);
}


bool EscNode::tx_empty(void) {
    /* A time of 0 drops nothing */
    return dc_tx_peek(&node_, 0u, 0u) == NULL;
}


bool EscNode::take_throttle(int16_t& raw) {
    if (!throttle_pending_) {
        return false;
    }
    throttle_pending_ = false;
    raw = throttle_raw_;
    return true;
}


bool EscNode::take_beep(float& frequency_hz, float& duration_s) {
    if (!beep_pending_) {
        return false;
    }
    beep_pending_ = false;
    frequency_hz = beep_frequency_hz_;
    duration_s = beep_duration_s_;
    return true;
}


uint8_t EscNode::esc_index_(void) {
    return (uint8_t)configuration_->get_param_value_by_index(
        PARAM_UAVCAN_ESC_INDEX);
}


void EscNode::update(const struct esc_state_t& esc, uint64_t now_us) {
    esc_ = esc;
    now_us_ = now_us;

    /*
    Health: a latched fault is CRITICAL (the motor will not run until it is
    cleared and the ESC disarmed); a limit the flight override ignored since
    the arm is ERROR (the motor carried on); a gate driver warning or
    temperature derating is WARNING. The vendor code is the fault, else the
    overridden limit, else the warning, else the control state
    (motor_control.h).
    */
    struct uavcan_protocol_NodeStatus& status = services_.info.status;
    status.health = esc.fault ? UAVCAN_PROTOCOL_NODESTATUS_HEALTH_CRITICAL :
                    esc.overridden ? UAVCAN_PROTOCOL_NODESTATUS_HEALTH_ERROR :
                    esc.warning ? UAVCAN_PROTOCOL_NODESTATUS_HEALTH_WARNING :
                                  UAVCAN_PROTOCOL_NODESTATUS_HEALTH_OK;
    status.mode = UAVCAN_PROTOCOL_NODESTATUS_MODE_OPERATIONAL;
    status.sub_mode = 0u;
    status.vendor_specific_status_code =
        esc.fault ? (uint16_t)esc.fault :
        esc.overridden ? (uint16_t)esc.overridden :
        esc.warning ? (uint16_t)esc.warning : (uint16_t)esc.state;

    /* The transport's and the services' timers have millisecond granularity */
    if (now_us - last_tick_us_ >= 1000u) {
        last_tick_us_ = now_us;
        dc_node_tick(&node_, now_us);
        dc_services_tick(&services_, now_us);
    }

    if (node_.node_id != 0u) {
        publish_extended_status_(now_us);
        publish_status_(now_us);
    }
    update_enumeration_(now_us);
}


void EscNode::publish_extended_status_(uint64_t now_us) {
    /* Integer parameters fit 32 bits; a 64-bit conversion would pull in double helpers */
    const uint32_t interval_us = (uint32_t)configuration_->
        get_param_value_by_index(PARAM_THIEMAR_STATUS_INTERVAL);
    if (interval_us == 0u || now_us - extended_status_time_us_ < interval_us) {
        return;
    }
    extended_status_time_us_ = now_us;

    struct thiemar_equipment_esc_Status msg;
    msg.i_dq[0] = esc_.i_dq_a[0];
    msg.i_dq[1] = esc_.i_dq_a[1];
    msg.i_setpoint = esc_.current_setpoint_a;
    msg.v_dq[0] = esc_.v_dq_v[0];
    msg.v_dq[1] = esc_.v_dq_v[1];
    msg.angle = esc_.angle_rad;
    msg.esc_index = esc_index_();

    uint8_t buffer[THIEMAR_EQUIPMENT_ESC_STATUS_MAX_SIZE];
    const int32_t length =
        dc_encode_thiemar_equipment_esc_Status(&msg, buffer, NODE_TAO);
    const uint16_t dtid = (uint16_t)configuration_->get_param_value_by_index(
        PARAM_THIEMAR_STATUS_ID);
    if (length >= 0) {
        /* A full queue drops this one; the next interval sends again */
        (void)dc_publish(&node_, dtid, THIEMAR_EQUIPMENT_ESC_STATUS_CRC_SEED,
                         NODE_STATUS_PRIORITY, buffer, (uint16_t)length,
                         now_us);
    }
}


void EscNode::publish_status_(uint64_t now_us) {
    /* Integer parameters fit 32 bits; a 64-bit conversion would pull in double helpers */
    const uint32_t interval_us = (uint32_t)configuration_->
        get_param_value_by_index(PARAM_UAVCAN_ESCSTATUS_INTERVAL);
    if (interval_us == 0u || now_us - status_time_us_ < interval_us) {
        return;
    }
    status_time_us_ = now_us;

    struct uavcan_equipment_esc_Status msg;
    std::memset(&msg, 0, sizeof(msg));

    /*
    The bus current from the real power the motor takes, so negative while
    regenerating (review issue 15: this used to be the apparent power |v||i|
    in line-to-line units, about 15 % high before the power factor).
    */
    msg.voltage = esc_.vbus_v;
    if (esc_.vbus_v > 1.0f) {
        msg.current = esc_.power_w / esc_.vbus_v;
    }
    msg.temperature = 273.15f + esc_.temperature_degc;

    /* Electrical rad/s to mechanical RPM */
    const float poles = configuration_->get_param_value_by_index(
        PARAM_MOTOR_NUM_POLES);
    msg.rpm = int32_t(esc_.angular_velocity_rad_per_s *
                      (float(60.0 / M_PI) / poles));

    /*
    Against the most the motor can take, (sqrt(3) / 2) mot_i_max mot_v_max in
    the firmware's units; the field is 7 bits (it overflowed a uint8 before)
    */
    const float max_power_w = 0.866025404f *
        configuration_->get_param_value_by_index(PARAM_MOTOR_I_MAX) *
        configuration_->get_param_value_by_index(PARAM_MOTOR_V_MAX);
    float rating_pct = max_power_w > 0.0f ?
        100.0f * std::fabs(esc_.power_w) / max_power_w : 0.0f;
    if (!(rating_pct >= 0.0f)) {
        rating_pct = 0.0f;
    } else if (rating_pct > 127.0f) {
        rating_pct = 127.0f;
    }
    msg.power_rating_pct = (uint8_t)rating_pct;
    msg.esc_index = esc_index_();

    uint8_t buffer[UAVCAN_EQUIPMENT_ESC_STATUS_MAX_SIZE];
    const int32_t length =
        dc_encode_uavcan_equipment_esc_Status(&msg, buffer, NODE_TAO);
    if (length >= 0) {
        (void)dc_publish(&node_, UAVCAN_EQUIPMENT_ESC_STATUS_ID,
                         UAVCAN_EQUIPMENT_ESC_STATUS_CRC_SEED,
                         NODE_STATUS_PRIORITY, buffer, (uint16_t)length,
                         now_us);
    }
}


void EscNode::update_enumeration_(uint64_t now_us) {
    if (!enumeration_active_) {
        return;
    }

    if (node_.node_id != 0u &&
            std::fabs(esc_.enumeration_velocity_rad_per_s) >
                NODE_ENUMERATION_VELOCITY_THRESHOLD_RAD_PER_S) {
        /* Turned backwards: that is the direction the user wants forward */
        if (esc_.enumeration_velocity_rad_per_s < 0.0f) {
            const float direction = configuration_->get_param_value_by_index(
                PARAM_CONTROL_DIRECTION);
            configuration_->set_param_value_by_index(
                PARAM_CONTROL_DIRECTION, direction == 0.0f ? 1.0f : 0.0f);
        }

        struct uavcan_protocol_enumeration_Indication msg;
        std::memset(&msg, 0, sizeof(msg));
        msg.value.union_tag = UAVCAN_PROTOCOL_PARAM_NUMERICVALUE_EMPTY;
        node_set_string_(msg.parameter_name.data, msg.parameter_name.len,
                         sizeof(msg.parameter_name.data), "esc_index");

        uint8_t buffer[UAVCAN_PROTOCOL_ENUMERATION_INDICATION_MAX_SIZE];
        const int32_t length =
            dc_encode_uavcan_protocol_enumeration_Indication(&msg, buffer,
                                                             NODE_TAO);
        if (length >= 0) {
            (void)dc_publish(&node_, UAVCAN_PROTOCOL_ENUMERATION_INDICATION_ID,
                             UAVCAN_PROTOCOL_ENUMERATION_INDICATION_CRC_SEED,
                             NODE_STATUS_PRIORITY, buffer, (uint16_t)length,
                             now_us);
        }

        /* One indication per enumeration */
        enumeration_active_ = false;
    } else if (now_us >= enumeration_deadline_us_) {
        enumeration_active_ = false;
    }
}


void EscNode::on_raw_command_(dc_node_t* node, const dc_transfer_t* t,
                              void* user) {
    EscNode* self = static_cast<EscNode*>(user);
    struct uavcan_equipment_esc_RawCommand cmd;

    /* An ESC the bus cannot see (no node ID yet) does not run */
    if (node->node_id == 0u ||
            dc_decode_uavcan_equipment_esc_RawCommand(t->payload, t->length,
                                                      &cmd, NODE_TAO) < 0) {
        return;
    }

    const uint8_t index = self->esc_index_();
    if (index < cmd.cmd.len) {
        /* Zero is a command too: it means stop (see command.cpp) */
        self->throttle_raw_ = cmd.cmd.data[index];
        self->throttle_pending_ = true;
    }
}


void EscNode::on_beep_command_(dc_node_t* node, const dc_transfer_t* t,
                               void* user) {
    EscNode* self = static_cast<EscNode*>(user);
    struct uavcan_equipment_indication_BeepCommand cmd;

    if (node->node_id == 0u ||
            dc_decode_uavcan_equipment_indication_BeepCommand(
                t->payload, t->length, &cmd, NODE_TAO) < 0 ||
            !node_is_finite_(cmd.frequency) || !node_is_finite_(cmd.duration)) {
        return;
    }

    self->beep_frequency_hz_ = cmd.frequency;
    self->beep_duration_s_ = cmd.duration;
    self->beep_pending_ = true;
}


void EscNode::on_get_set_(dc_node_t* node, const dc_transfer_t* t,
                          void* user) {
    EscNode* self = static_cast<EscNode*>(user);
    Configuration& configuration = *self->configuration_;
    struct uavcan_protocol_param_GetSetRequest req;
    struct uavcan_protocol_param_GetSetResponse resp;
    struct param_t param;
    bool valid;

    if (dc_decode_uavcan_protocol_param_GetSetRequest(t->payload, t->length,
                                                      &req, NODE_TAO) < 0) {
        return;
    }

    /* By name if there is one, else by index (spec: param.GetSet) */
    if (req.name.len != 0u) {
        char name[PARAM_NAME_MAX_LEN + 1u];
        node_copy_string_(name, sizeof(name), req.name.data, req.name.len);
        valid = configuration.get_param_by_name(param, name);
    } else {
        valid = req.index < NUM_PARAMS &&
                configuration.get_param_by_index(param, (uint8_t)req.index);
    }

    /* An unknown parameter is answered with an empty response */
    std::memset(&resp, 0, sizeof(resp));
    if (valid) {
        /* Set if the request carries a value of the parameter's type */
        if (param.public_type == PARAM_TYPE_FLOAT &&
                req.value.union_tag == UAVCAN_PROTOCOL_PARAM_VALUE_REAL_VALUE &&
                node_is_finite_(req.value.real_value)) {
            configuration.set_param_value_by_index(param.index,
                                                   req.value.real_value);
        } else if (param.public_type == PARAM_TYPE_INT &&
                   req.value.union_tag ==
                       UAVCAN_PROTOCOL_PARAM_VALUE_INTEGER_VALUE) {
            /*
            Every integer parameter is within 32 bits, so a value outside
            them is out of range and refused; clamping first keeps the
            conversion 32-bit (a 64-bit one pulls in soft-float helpers).
            */
            const int64_t requested = req.value.integer_value;
            const int32_t clamped =
                requested > INT32_MAX ? INT32_MAX :
                requested < INT32_MIN ? INT32_MIN : (int32_t)requested;
            configuration.set_param_value_by_index(param.index,
                                                   (float)clamped);
        }

        const float value = configuration.get_param_value_by_index(param.index);
        node_set_string_(resp.name.data, resp.name.len, sizeof(resp.name.data),
                         param.name);
        if (param.public_type == PARAM_TYPE_FLOAT) {
            resp.value.union_tag = UAVCAN_PROTOCOL_PARAM_VALUE_REAL_VALUE;
            resp.value.real_value = value;
            resp.default_value.union_tag =
                UAVCAN_PROTOCOL_PARAM_VALUE_REAL_VALUE;
            resp.default_value.real_value = param.default_value;
            resp.min_value.union_tag =
                UAVCAN_PROTOCOL_PARAM_NUMERICVALUE_REAL_VALUE;
            resp.min_value.real_value = param.min_value;
            resp.max_value.union_tag =
                UAVCAN_PROTOCOL_PARAM_NUMERICVALUE_REAL_VALUE;
            resp.max_value.real_value = param.max_value;
        } else {
            /* Integer parameters are within 32 bits (see configuration.cpp) */
            resp.value.union_tag = UAVCAN_PROTOCOL_PARAM_VALUE_INTEGER_VALUE;
            resp.value.integer_value = (int32_t)value;
            resp.default_value.union_tag =
                UAVCAN_PROTOCOL_PARAM_VALUE_INTEGER_VALUE;
            resp.default_value.integer_value = (int32_t)param.default_value;
            resp.min_value.union_tag =
                UAVCAN_PROTOCOL_PARAM_NUMERICVALUE_INTEGER_VALUE;
            resp.min_value.integer_value = (int32_t)param.min_value;
            resp.max_value.union_tag =
                UAVCAN_PROTOCOL_PARAM_NUMERICVALUE_INTEGER_VALUE;
            resp.max_value.integer_value = (int32_t)param.max_value;
        }
    }

    uint8_t buffer[UAVCAN_PROTOCOL_PARAM_GETSET_RESPONSE_MAX_SIZE];
    const int32_t length =
        dc_encode_uavcan_protocol_param_GetSetResponse(&resp, buffer, NODE_TAO);
    if (length >= 0) {
        (void)dc_respond(node, t, UAVCAN_PROTOCOL_PARAM_GETSET_RESPONSE_CRC_SEED,
                         buffer, (uint16_t)length, self->now_us_);
    }
}


void EscNode::on_execute_opcode_(dc_node_t* node, const dc_transfer_t* t,
                                 void* user) {
    EscNode* self = static_cast<EscNode*>(user);
    struct uavcan_protocol_param_ExecuteOpcodeRequest req;
    struct uavcan_protocol_param_ExecuteOpcodeResponse resp;

    if (dc_decode_uavcan_protocol_param_ExecuteOpcodeRequest(
            t->payload, t->length, &req, NODE_TAO) < 0) {
        return;
    }

    /*
    SAVE and ERASE: answered once the supervisor has written the flash with
    the bridge off (finish_param_write), or at once if the motor is armed or
    another write is waiting.
    */
    resp.argument = 0;
    resp.ok = false;
    if (self->stopped_() && self->param_write_ == SUPERVISOR_FLASH_NONE &&
            (req.opcode ==
                 UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_OPCODE_SAVE ||
             req.opcode ==
                 UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_OPCODE_ERASE)) {
        self->param_write_ =
            req.opcode == UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_OPCODE_SAVE ?
            SUPERVISOR_FLASH_SAVE : SUPERVISOR_FLASH_ERASE;
        self->param_write_transfer_ = *t;
        self->param_write_transfer_.payload = NULL;
        self->param_write_transfer_.length = 0u;
        return;
    }

    uint8_t buffer[UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_RESPONSE_MAX_SIZE];
    const int32_t length = dc_encode_uavcan_protocol_param_ExecuteOpcodeResponse(
        &resp, buffer, NODE_TAO);
    if (length >= 0) {
        (void)dc_respond(node, t,
                         UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_RESPONSE_CRC_SEED,
                         buffer, (uint16_t)length, self->now_us_);
    }
}


void EscNode::finish_param_write(bool ok) {
    struct uavcan_protocol_param_ExecuteOpcodeResponse resp;

    if (param_write_ == SUPERVISOR_FLASH_NONE) {
        return;
    }
    param_write_ = SUPERVISOR_FLASH_NONE;
    resp.argument = 0;
    resp.ok = ok;

    uint8_t buffer[UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_RESPONSE_MAX_SIZE];
    const int32_t length = dc_encode_uavcan_protocol_param_ExecuteOpcodeResponse(
        &resp, buffer, NODE_TAO);
    if (length >= 0) {
        (void)dc_respond(&node_, &param_write_transfer_,
                         UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_RESPONSE_CRC_SEED,
                         buffer, (uint16_t)length, now_us_);
    }
}


void EscNode::on_begin_firmware_update_(dc_node_t* node,
                                        const dc_transfer_t* t, void* user) {
    EscNode* self = static_cast<EscNode*>(user);
    struct uavcan_protocol_file_BeginFirmwareUpdateRequest req;
    struct uavcan_protocol_file_BeginFirmwareUpdateResponse resp;

    if (dc_decode_uavcan_protocol_file_BeginFirmwareUpdateRequest(
            t->payload, t->length, &req, NODE_TAO) < 0) {
        return;
    }

    std::memset(&resp, 0, sizeof(resp));
    if (self->stopped_()) {
        resp.error = UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_ERROR_OK;
        /* A source of 0 means the node that sent the request */
        self->update_server_ =
            req.source_node_id != 0u ? req.source_node_id : t->source;
        node_copy_string_(self->update_path_, sizeof(self->update_path_),
                          req.image_file_remote_path.path.data,
                          req.image_file_remote_path.path.len);
        self->restart_ = NODE_RESTART_FIRMWARE_UPDATE;
    } else {
        resp.error =
            UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_ERROR_INVALID_MODE;
    }

    uint8_t buffer[UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_MAX_SIZE];
    const int32_t length =
        dc_encode_uavcan_protocol_file_BeginFirmwareUpdateResponse(&resp, buffer,
                                                                   NODE_TAO);
    if (length >= 0) {
        (void)dc_respond(
            node, t, UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_CRC_SEED,
            buffer, (uint16_t)length, self->now_us_);
    }
}


void EscNode::on_restart_node_(dc_node_t* node, const dc_transfer_t* t,
                               void* user) {
    EscNode* self = static_cast<EscNode*>(user);
    struct uavcan_protocol_RestartNodeRequest req;
    struct uavcan_protocol_RestartNodeResponse resp;

    if (dc_decode_uavcan_protocol_RestartNodeRequest(t->payload, t->length,
                                                     &req, NODE_TAO) < 0) {
        return;
    }

    resp.ok = self->stopped_() &&
              req.magic_number ==
                  UAVCAN_PROTOCOL_RESTARTNODE_REQUEST_MAGIC_NUMBER;
    if (resp.ok && self->restart_ == NODE_RESTART_NONE) {
        self->restart_ = NODE_RESTART_REBOOT;
    }

    uint8_t buffer[UAVCAN_PROTOCOL_RESTARTNODE_RESPONSE_MAX_SIZE];
    const int32_t length =
        dc_encode_uavcan_protocol_RestartNodeResponse(&resp, buffer, NODE_TAO);
    if (length >= 0) {
        (void)dc_respond(node, t, UAVCAN_PROTOCOL_RESTARTNODE_RESPONSE_CRC_SEED,
                         buffer, (uint16_t)length, self->now_us_);
    }
}


void EscNode::on_enumeration_begin_(dc_node_t* node, const dc_transfer_t* t,
                                    void* user) {
    EscNode* self = static_cast<EscNode*>(user);
    struct uavcan_protocol_enumeration_BeginRequest req;
    struct uavcan_protocol_enumeration_BeginResponse resp;
    static const char esc_index_name[] = "esc_index";

    if (dc_decode_uavcan_protocol_enumeration_BeginRequest(t->payload,
                                                           t->length, &req,
                                                           NODE_TAO) < 0) {
        return;
    }

    /* Only esc_index can be enumerated, and only while stopped */
    if (!self->stopped_()) {
        resp.error =
            UAVCAN_PROTOCOL_ENUMERATION_BEGIN_RESPONSE_ERROR_INVALID_MODE;
    } else if (req.parameter_name.len != sizeof(esc_index_name) - 1u ||
               std::memcmp(req.parameter_name.data, esc_index_name,
                           sizeof(esc_index_name) - 1u) != 0) {
        resp.error =
            UAVCAN_PROTOCOL_ENUMERATION_BEGIN_RESPONSE_ERROR_INVALID_PARAMETER;
    } else {
        /* A timeout of 0 cancels; 65535 s is as good as infinite */
        resp.error = UAVCAN_PROTOCOL_ENUMERATION_BEGIN_RESPONSE_ERROR_OK;
        self->enumeration_deadline_us_ =
            self->now_us_ + uint64_t(req.timeout_sec) * 1000000u;
        self->enumeration_active_ = req.timeout_sec != 0u;
    }

    uint8_t buffer[UAVCAN_PROTOCOL_ENUMERATION_BEGIN_RESPONSE_MAX_SIZE];
    const int32_t length = dc_encode_uavcan_protocol_enumeration_BeginResponse(
        &resp, buffer, NODE_TAO);
    if (length >= 0) {
        (void)dc_respond(node, t,
                         UAVCAN_PROTOCOL_ENUMERATION_BEGIN_RESPONSE_CRC_SEED,
                         buffer, (uint16_t)length, self->now_us_);
    }
}
