// The ESC's DroneCAN node (node.cpp) on a simulated bus, against a second sfwa-dronecan node
// playing the flight controller and the configuration tool: commands, parameters, restarts,
// firmware update hand-over, enumeration, status messages and dynamic node ID allocation.
#include <cstring>
#include <vector>

#include "check.hpp"
#include "configuration.h"
#include "host_support.h"
#include "node.h"

using namespace vectorcontrol::test;

namespace {

constexpr uint8_t kEscId = 42;
constexpr uint8_t kPeerId = 10;
constexpr uint8_t kUniqueId[16] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88,
                                   0x99, 0xAA, 0xBB, 0xCC, 0, 0, 0, 0};

// What the peer received, latest of each
struct Received {
    int get_set = 0;
    uavcan_protocol_param_GetSetResponse get_set_resp{};
    int execute_opcode = 0;
    uavcan_protocol_param_ExecuteOpcodeResponse execute_opcode_resp{};
    int begin_update = 0;
    uavcan_protocol_file_BeginFirmwareUpdateResponse begin_update_resp{};
    int restart = 0;
    uavcan_protocol_RestartNodeResponse restart_resp{};
    int enumeration_begin = 0;
    uavcan_protocol_enumeration_BeginResponse enumeration_begin_resp{};
    int node_info = 0;
    uavcan_protocol_GetNodeInfoResponse node_info_resp{};
    int node_status = 0;
    uint8_t node_status_source = 0;
    uavcan_protocol_NodeStatus node_status_msg{};
    int esc_status = 0;
    uavcan_equipment_esc_Status esc_status_msg{};
    int ext_status = 0;
    uint16_t ext_status_dtid = 0;
    thiemar_equipment_esc_Status ext_status_msg{};
    int indication = 0;
    uavcan_protocol_enumeration_Indication indication_msg{};
    int allocation_requests = 0;
};

template <typename T>
using Decoder = int32_t (*)(const uint8_t*, size_t, T*, bool);

template <typename T, Decoder<T> decode>
void record(const dc_transfer_t* t, int& count, T& out)
{
    if (decode(t->payload, t->length, &out, true) >= 0) {
        count++;
    }
}

class Bus {
public:
    Bus(uint8_t esc_node_id, uint16_t ext_status_dtid = THIEMAR_EQUIPMENT_ESC_STATUS_ID)
    {
        erase_param_storage();
        configuration_ = new Configuration();

        node_identity_t identity;
        identity.name = "com.thiemar.s2740vc-v1";
        identity.hw_version_major = 1;
        identity.hw_version_minor = 0;
        identity.sw_version_major = 1;
        identity.sw_version_minor = 0;
        identity.vcs_commit = 0x1234abcdu;
        identity.image_crc = 0x0102030405060708ull;
        std::memcpy(identity.unique_id, kUniqueId, sizeof(kUniqueId));

        esc_ = new EscNode();
        CHECK(esc_->init(*configuration_, identity, esc_node_id, 1234u, now_us));

        std::memset(&state, 0, sizeof(state));
        state.state = CONTROL_OFF;
        state.vbus_v = 16.0f;
        state.temperature_degc = 30.0f;

        const dc_subscription_t subscriptions[] = {
            {DC_TRANSFER_RESPONSE, UAVCAN_PROTOCOL_PARAM_GETSET_RESPONSE_ID,
             UAVCAN_PROTOCOL_PARAM_GETSET_RESPONSE_CRC_SEED,
             UAVCAN_PROTOCOL_PARAM_GETSET_RESPONSE_MAX_SIZE, 1, on_get_set, this},
            {DC_TRANSFER_RESPONSE, UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_RESPONSE_ID,
             UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_RESPONSE_CRC_SEED,
             UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_RESPONSE_MAX_SIZE, 1, on_execute_opcode, this},
            {DC_TRANSFER_RESPONSE, UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_ID,
             UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_CRC_SEED,
             UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_MAX_SIZE, 1, on_begin_update, this},
            {DC_TRANSFER_RESPONSE, UAVCAN_PROTOCOL_RESTARTNODE_RESPONSE_ID,
             UAVCAN_PROTOCOL_RESTARTNODE_RESPONSE_CRC_SEED,
             UAVCAN_PROTOCOL_RESTARTNODE_RESPONSE_MAX_SIZE, 1, on_restart, this},
            {DC_TRANSFER_RESPONSE, UAVCAN_PROTOCOL_ENUMERATION_BEGIN_RESPONSE_ID,
             UAVCAN_PROTOCOL_ENUMERATION_BEGIN_RESPONSE_CRC_SEED,
             UAVCAN_PROTOCOL_ENUMERATION_BEGIN_RESPONSE_MAX_SIZE, 1, on_enumeration_begin, this},
            {DC_TRANSFER_RESPONSE, UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_ID,
             UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_CRC_SEED,
             UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_MAX_SIZE, 1, on_node_info, this},
            {DC_TRANSFER_MESSAGE, UAVCAN_PROTOCOL_NODESTATUS_ID,
             UAVCAN_PROTOCOL_NODESTATUS_CRC_SEED, UAVCAN_PROTOCOL_NODESTATUS_MAX_SIZE, 1,
             on_node_status, this},
            {DC_TRANSFER_MESSAGE, UAVCAN_EQUIPMENT_ESC_STATUS_ID,
             UAVCAN_EQUIPMENT_ESC_STATUS_CRC_SEED, UAVCAN_EQUIPMENT_ESC_STATUS_MAX_SIZE, 1,
             on_esc_status, this},
            {DC_TRANSFER_MESSAGE, ext_status_dtid, THIEMAR_EQUIPMENT_ESC_STATUS_CRC_SEED,
             THIEMAR_EQUIPMENT_ESC_STATUS_MAX_SIZE, 1, on_ext_status, this},
            {DC_TRANSFER_MESSAGE, UAVCAN_PROTOCOL_ENUMERATION_INDICATION_ID,
             UAVCAN_PROTOCOL_ENUMERATION_INDICATION_CRC_SEED,
             UAVCAN_PROTOCOL_ENUMERATION_INDICATION_MAX_SIZE, 1, on_indication, this},
            {DC_TRANSFER_MESSAGE, UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_ID,
             UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_CRC_SEED,
             UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MAX_SIZE, 1, on_allocation, this},
        };
        std::memcpy(peer_subscriptions_, subscriptions, sizeof(subscriptions));
        dc_node_config_t config{};
        config.subscriptions = peer_subscriptions_;
        config.subscription_count = sizeof(subscriptions) / sizeof(subscriptions[0]);
        config.node_id = kPeerId;
        config.tx_capacity = 64;
        config.tid_slots = 8;
        config.pending_requests = 8;
        peer_arena_.resize(dc_node_arena_size(&config) + 8);
        CHECK(dc_node_init(&peer_, &config, peer_arena_.data(), peer_arena_.size()) == 0);
    }

    ~Bus()
    {
        delete esc_;
        delete configuration_;
    }

    EscNode& esc() { return *esc_; }
    Configuration& configuration() { return *configuration_; }

    // One main loop pass of the ESC, then every frame across the bus both ways.
    void step(uint64_t advance_us = 1000)
    {
        now_us += advance_us;
        esc_->update(state, now_us);
        flush();
    }

    // What main.cpp does with the supervisor's answer to a SAVE or ERASE: the write (the
    // bridge is off by then), then the response
    void service_param_write(bool ok = true)
    {
        const supervisor_flash_t request = esc_->param_write_request();
        if (request == SUPERVISOR_FLASH_NONE) {
            return;
        }
        if (ok) {
            if (request == SUPERVISOR_FLASH_ERASE) {
                configuration_->reset_params();
            }
            configuration_->write_params();
        }
        esc_->finish_param_write(ok);
        flush();
    }

    void set_armed(bool armed)
    {
        state.armed = armed;
        state.state = armed ? CONTROL_RUN : CONTROL_OFF;
    }

    void flush()
    {
        for (int rounds = 0; rounds < 100; rounds++) {
            bool moved = false;
            while (const dc_frame_t* f = esc_->peek(now_us)) {
                dc_frame_t copy = *f;
                copy.iface = 0;
                esc_->pop();
                dc_rx_frame(&peer_, &copy, now_us);
                moved = true;
            }
            while (const dc_frame_t* f = dc_tx_peek(&peer_, 0, now_us)) {
                dc_frame_t copy = *f;
                dc_tx_pop(&peer_, 0);
                esc_->receive(copy.id, copy.data, copy.len, now_us);
                moved = true;
            }
            if (!moved) {
                return;
            }
        }
        CHECK(!"the bus did not go quiet");
    }

    template <typename T, typename Encode>
    void request(uint16_t dtid, uint16_t crc_seed, const T& req, Encode encode, size_t max_size)
    {
        std::vector<uint8_t> buffer(max_size + 1);
        const int32_t length = encode(&req, buffer.data(), true);
        CHECK(length >= 0);
        CHECK(dc_request(&peer_, kEscId, dtid, crc_seed, 16, buffer.data(), (uint16_t)length,
                         now_us, nullptr, nullptr) >= 0);
        flush();
        step();
    }

    template <typename T, typename Encode>
    void publish(uint16_t dtid, uint16_t crc_seed, const T& msg, Encode encode, size_t max_size)
    {
        std::vector<uint8_t> buffer(max_size + 1);
        const int32_t length = encode(&msg, buffer.data(), true);
        CHECK(length >= 0);
        CHECK(dc_publish(&peer_, dtid, crc_seed, 8, buffer.data(), (uint16_t)length, now_us) > 0);
        flush();
    }

    void get_set(const char* name, uint16_t index, const uavcan_protocol_param_Value& value)
    {
        uavcan_protocol_param_GetSetRequest req{};
        req.index = index;
        req.value = value;
        req.name.len = (uint8_t)std::strlen(name);
        std::memcpy(req.name.data, name, req.name.len);
        request(UAVCAN_PROTOCOL_PARAM_GETSET_REQUEST_ID,
                UAVCAN_PROTOCOL_PARAM_GETSET_REQUEST_CRC_SEED, req,
                dc_encode_uavcan_protocol_param_GetSetRequest,
                UAVCAN_PROTOCOL_PARAM_GETSET_REQUEST_MAX_SIZE);
    }

    void raw_command(std::initializer_list<int16_t> values)
    {
        uavcan_equipment_esc_RawCommand cmd{};
        for (int16_t v : values) {
            cmd.cmd.data[cmd.cmd.len++] = v;
        }
        publish(UAVCAN_EQUIPMENT_ESC_RAWCOMMAND_ID, UAVCAN_EQUIPMENT_ESC_RAWCOMMAND_CRC_SEED, cmd,
                dc_encode_uavcan_equipment_esc_RawCommand,
                UAVCAN_EQUIPMENT_ESC_RAWCOMMAND_MAX_SIZE);
    }

    void begin_enumeration(const char* name, uint16_t timeout_sec)
    {
        uavcan_protocol_enumeration_BeginRequest req{};
        req.timeout_sec = timeout_sec;
        req.parameter_name.len = (uint8_t)std::strlen(name);
        std::memcpy(req.parameter_name.data, name, req.parameter_name.len);
        request(UAVCAN_PROTOCOL_ENUMERATION_BEGIN_REQUEST_ID,
                UAVCAN_PROTOCOL_ENUMERATION_BEGIN_REQUEST_CRC_SEED, req,
                dc_encode_uavcan_protocol_enumeration_BeginRequest,
                UAVCAN_PROTOCOL_ENUMERATION_BEGIN_REQUEST_MAX_SIZE);
    }

    uint64_t now_us = 1000000;
    esc_state_t state;
    Received rx;

private:
    static Received& of(void* user) { return static_cast<Bus*>(user)->rx; }

    static void on_get_set(dc_node_t*, const dc_transfer_t* t, void* u)
    {
        record<uavcan_protocol_param_GetSetResponse,
               dc_decode_uavcan_protocol_param_GetSetResponse>(t, of(u).get_set,
                                                               of(u).get_set_resp);
    }
    static void on_execute_opcode(dc_node_t*, const dc_transfer_t* t, void* u)
    {
        record<uavcan_protocol_param_ExecuteOpcodeResponse,
               dc_decode_uavcan_protocol_param_ExecuteOpcodeResponse>(
            t, of(u).execute_opcode, of(u).execute_opcode_resp);
    }
    static void on_begin_update(dc_node_t*, const dc_transfer_t* t, void* u)
    {
        record<uavcan_protocol_file_BeginFirmwareUpdateResponse,
               dc_decode_uavcan_protocol_file_BeginFirmwareUpdateResponse>(
            t, of(u).begin_update, of(u).begin_update_resp);
    }
    static void on_restart(dc_node_t*, const dc_transfer_t* t, void* u)
    {
        record<uavcan_protocol_RestartNodeResponse,
               dc_decode_uavcan_protocol_RestartNodeResponse>(t, of(u).restart,
                                                              of(u).restart_resp);
    }
    static void on_enumeration_begin(dc_node_t*, const dc_transfer_t* t, void* u)
    {
        record<uavcan_protocol_enumeration_BeginResponse,
               dc_decode_uavcan_protocol_enumeration_BeginResponse>(
            t, of(u).enumeration_begin, of(u).enumeration_begin_resp);
    }
    static void on_node_info(dc_node_t*, const dc_transfer_t* t, void* u)
    {
        record<uavcan_protocol_GetNodeInfoResponse,
               dc_decode_uavcan_protocol_GetNodeInfoResponse>(t, of(u).node_info,
                                                              of(u).node_info_resp);
    }
    static void on_node_status(dc_node_t*, const dc_transfer_t* t, void* u)
    {
        record<uavcan_protocol_NodeStatus, dc_decode_uavcan_protocol_NodeStatus>(
            t, of(u).node_status, of(u).node_status_msg);
        of(u).node_status_source = t->source;
    }
    static void on_esc_status(dc_node_t*, const dc_transfer_t* t, void* u)
    {
        record<uavcan_equipment_esc_Status, dc_decode_uavcan_equipment_esc_Status>(
            t, of(u).esc_status, of(u).esc_status_msg);
    }
    static void on_ext_status(dc_node_t*, const dc_transfer_t* t, void* u)
    {
        record<thiemar_equipment_esc_Status, dc_decode_thiemar_equipment_esc_Status>(
            t, of(u).ext_status, of(u).ext_status_msg);
        of(u).ext_status_dtid = t->data_type_id;
    }
    static void on_indication(dc_node_t*, const dc_transfer_t* t, void* u)
    {
        record<uavcan_protocol_enumeration_Indication,
               dc_decode_uavcan_protocol_enumeration_Indication>(t, of(u).indication,
                                                                 of(u).indication_msg);
    }
    static void on_allocation(dc_node_t*, const dc_transfer_t* t, void* u)
    {
        if (t->source == 0) {
            of(u).allocation_requests++;
        }
    }

    Configuration* configuration_;
    EscNode* esc_;
    dc_node_t peer_;
    dc_subscription_t peer_subscriptions_[11];
    std::vector<uint8_t> peer_arena_;
};

uavcan_protocol_param_Value empty_value()
{
    uavcan_protocol_param_Value v{};
    v.union_tag = UAVCAN_PROTOCOL_PARAM_VALUE_EMPTY;
    return v;
}

uavcan_protocol_param_Value integer_value(int64_t x)
{
    uavcan_protocol_param_Value v{};
    v.union_tag = UAVCAN_PROTOCOL_PARAM_VALUE_INTEGER_VALUE;
    v.integer_value = x;
    return v;
}

uavcan_protocol_param_Value real_value(float x)
{
    uavcan_protocol_param_Value v{};
    v.union_tag = UAVCAN_PROTOCOL_PARAM_VALUE_REAL_VALUE;
    v.real_value = x;
    return v;
}

bool name_is(const uavcan_protocol_param_GetSetResponse& r, const char* name)
{
    return r.name.len == std::strlen(name) && std::memcmp(r.name.data, name, r.name.len) == 0;
}

void node_status_reports_health_and_mode()
{
    Bus bus(kEscId);
    bus.step();
    CHECK(bus.rx.node_status >= 1);
    CHECK(bus.rx.node_status_source == kEscId);
    CHECK(bus.rx.node_status_msg.health == UAVCAN_PROTOCOL_NODESTATUS_HEALTH_OK);
    CHECK(bus.rx.node_status_msg.mode == UAVCAN_PROTOCOL_NODESTATUS_MODE_OPERATIONAL);
    CHECK(bus.rx.node_status_msg.vendor_specific_status_code == CONTROL_OFF);

    // Every 900 ms
    const int before = bus.rx.node_status;
    for (int i = 0; i < 1800; i++) bus.step();
    CHECK(bus.rx.node_status - before == 2);

    // A gate driver warning: WARNING, with the warning as the vendor code (review issue 18)
    bus.state.warning = 0x4008u;
    for (int i = 0; i < 901; i++) bus.step();
    CHECK(bus.rx.node_status_msg.health == UAVCAN_PROTOCOL_NODESTATUS_HEALTH_WARNING);
    CHECK(bus.rx.node_status_msg.vendor_specific_status_code == 0x4008u);

    // A limit the flight override ignored: ERROR, with its code, over the warning
    bus.state.overridden = 0x5003u;
    for (int i = 0; i < 901; i++) bus.step();
    CHECK(bus.rx.node_status_msg.health == UAVCAN_PROTOCOL_NODESTATUS_HEALTH_ERROR);
    CHECK(bus.rx.node_status_msg.vendor_specific_status_code == 0x5003u);

    // A fault: critical, with the fault code as the vendor code, over any warning
    bus.state.fault = 0x5001u;
    bus.state.state = CONTROL_FAULT;
    for (int i = 0; i < 901; i++) bus.step();
    CHECK(bus.rx.node_status_msg.health == UAVCAN_PROTOCOL_NODESTATUS_HEALTH_CRITICAL);
    CHECK(bus.rx.node_status_msg.vendor_specific_status_code == 0x5001u);
}

void raw_command_follows_esc_index()
{
    Bus bus(kEscId);
    int16_t raw = 0;
    CHECK(!bus.esc().take_throttle(raw));

    bus.raw_command({100, 200, 300});
    CHECK(bus.esc().take_throttle(raw));
    CHECK(raw == 100);
    CHECK(!bus.esc().take_throttle(raw));   // taken

    // A zero command is a command (it stops the motor)
    bus.raw_command({0, 200, 300});
    CHECK(bus.esc().take_throttle(raw));
    CHECK(raw == 0);

    bus.get_set("esc_index", 0, integer_value(2));
    CHECK(bus.configuration().get_param_value_by_index(PARAM_UAVCAN_ESC_INDEX) == 2.0f);
    bus.raw_command({100, 200, -300});
    CHECK(bus.esc().take_throttle(raw));
    CHECK(raw == -300);

    // No value for this ESC's index: nothing
    bus.raw_command({100, 200});
    CHECK(!bus.esc().take_throttle(raw));

    // Eight ESCs: a multi-frame transfer
    bus.get_set("esc_index", 0, integer_value(7));
    bus.raw_command({1, 2, 3, 4, 5, 6, 7, 8});
    CHECK(bus.esc().take_throttle(raw));
    CHECK(raw == 8);
}

void beep_command()
{
    Bus bus(kEscId);
    uavcan_equipment_indication_BeepCommand beep{};
    beep.frequency = 440.0f;
    beep.duration = 0.25f;
    bus.publish(UAVCAN_EQUIPMENT_INDICATION_BEEPCOMMAND_ID,
                UAVCAN_EQUIPMENT_INDICATION_BEEPCOMMAND_CRC_SEED, beep,
                dc_encode_uavcan_equipment_indication_BeepCommand,
                UAVCAN_EQUIPMENT_INDICATION_BEEPCOMMAND_MAX_SIZE);
    float frequency = 0.0f, duration = 0.0f;
    CHECK(bus.esc().take_beep(frequency, duration));
    CHECK(frequency == 440.0f);
    CHECK(duration == 0.25f);
    CHECK(!bus.esc().take_beep(frequency, duration));
}

void get_set_parameters()
{
    Bus bus(kEscId);

    // Get by index
    bus.get_set("", PARAM_UAVCAN_ESC_INDEX, empty_value());
    CHECK(bus.rx.get_set == 1);
    CHECK(name_is(bus.rx.get_set_resp, "esc_index"));
    CHECK(bus.rx.get_set_resp.value.union_tag == UAVCAN_PROTOCOL_PARAM_VALUE_INTEGER_VALUE);
    CHECK(bus.rx.get_set_resp.value.integer_value == 0);
    CHECK(bus.rx.get_set_resp.max_value.union_tag ==
          UAVCAN_PROTOCOL_PARAM_NUMERICVALUE_INTEGER_VALUE);
    CHECK(bus.rx.get_set_resp.max_value.integer_value == 15);

    // Set a float by name
    bus.get_set("mot_i_max", 0, real_value(30.0f));
    CHECK(name_is(bus.rx.get_set_resp, "mot_i_max"));
    CHECK(bus.rx.get_set_resp.value.union_tag == UAVCAN_PROTOCOL_PARAM_VALUE_REAL_VALUE);
    CHECK(bus.rx.get_set_resp.value.real_value == 30.0f);
    CHECK(bus.rx.get_set_resp.default_value.real_value == 40.0f);
    CHECK(bus.configuration().get_param_value_by_index(PARAM_MOTOR_I_MAX) == 30.0f);

    // Set by index (empty name), as the specification allows
    bus.get_set("", PARAM_CONTROL_BRAKING, real_value(0.5f));
    CHECK(name_is(bus.rx.get_set_resp, "ctl_braking"));
    CHECK(bus.configuration().get_param_value_by_index(PARAM_CONTROL_BRAKING) == 0.5f);

    // Out of range, NaN, infinity and the wrong type are refused: the value stays
    bus.get_set("mot_i_max", 0, real_value(1000.0f));
    CHECK(bus.rx.get_set_resp.value.real_value == 30.0f);
    bus.get_set("mot_i_max", 0, real_value(std::numeric_limits<float>::quiet_NaN()));
    CHECK(bus.rx.get_set_resp.value.real_value == 30.0f);
    bus.get_set("mot_i_max", 0, real_value(std::numeric_limits<float>::infinity()));
    CHECK(bus.rx.get_set_resp.value.real_value == 30.0f);
    bus.get_set("mot_i_max", 0, integer_value(20));
    CHECK(bus.rx.get_set_resp.value.real_value == 30.0f);
    bus.get_set("esc_index", 0, integer_value(16));
    CHECK(bus.rx.get_set_resp.value.integer_value == 0);
    // 2^32 + 3 must not wrap to 3
    bus.get_set("esc_index", 0, integer_value((int64_t(1) << 32) + 3));
    CHECK(bus.rx.get_set_resp.value.integer_value == 0);

    // Unknown names and indices get an empty response; index 256 is not index 0
    const int responses = bus.rx.get_set;
    bus.get_set("no_such_param", 0, empty_value());
    CHECK(bus.rx.get_set == responses + 1);
    CHECK(bus.rx.get_set_resp.name.len == 0);
    CHECK(bus.rx.get_set_resp.value.union_tag == UAVCAN_PROTOCOL_PARAM_VALUE_EMPTY);
    bus.get_set("", 256 + PARAM_UAVCAN_ESC_INDEX, empty_value());
    CHECK(bus.rx.get_set_resp.name.len == 0);
    bus.get_set("", NUM_PARAMS, empty_value());
    CHECK(bus.rx.get_set_resp.name.len == 0);
}

void execute_opcode_saves_only_when_stopped()
{
    Bus bus(kEscId);
    uavcan_protocol_param_ExecuteOpcodeRequest req{};
    req.opcode = UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_OPCODE_SAVE;
    const auto send = [&]() {
        bus.request(UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_ID,
                    UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_CRC_SEED, req,
                    dc_encode_uavcan_protocol_param_ExecuteOpcodeRequest,
                    UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_MAX_SIZE);
    };

    // Disarmed: the request waits for the supervisor's write (review issue 19), then is
    // answered
    bus.get_set("esc_index", 0, integer_value(4));
    send();
    CHECK(bus.rx.execute_opcode == 0);
    CHECK(bus.esc().param_write_request() == SUPERVISOR_FLASH_SAVE);
    CHECK(param_storage_writes == 0);
    bus.service_param_write();
    CHECK(bus.esc().param_write_request() == SUPERVISOR_FLASH_NONE);
    CHECK(bus.rx.execute_opcode == 1);
    CHECK(bus.rx.execute_opcode_resp.ok);
    CHECK(param_storage_writes == 1);
    {
        Configuration reloaded;
        CHECK(reloaded.get_param_value_by_index(PARAM_UAVCAN_ESC_INDEX) == 4.0f);
    }

    // Armed: refused at once, nothing written
    bus.set_armed(true);
    bus.step();
    send();
    CHECK(bus.rx.execute_opcode == 2);
    CHECK(!bus.rx.execute_opcode_resp.ok);
    CHECK(bus.esc().param_write_request() == SUPERVISOR_FLASH_NONE);
    CHECK(param_storage_writes == 1);

    // The supervisor refusing (the motor armed while it waited): answered not ok
    bus.set_armed(false);
    bus.step();
    send();
    CHECK(bus.esc().param_write_request() == SUPERVISOR_FLASH_SAVE);
    bus.service_param_write(false);
    CHECK(bus.rx.execute_opcode == 3);
    CHECK(!bus.rx.execute_opcode_resp.ok);
    CHECK(param_storage_writes == 1);

    // Erase: defaults, saved
    req.opcode = UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_OPCODE_ERASE;
    send();
    CHECK(bus.esc().param_write_request() == SUPERVISOR_FLASH_ERASE);
    bus.service_param_write();
    CHECK(bus.rx.execute_opcode == 4);
    CHECK(bus.rx.execute_opcode_resp.ok);
    CHECK(bus.configuration().get_param_value_by_index(PARAM_UAVCAN_ESC_INDEX) == 0.0f);
    CHECK(param_storage_writes == 2);
}

void begin_firmware_update_hands_over_when_stopped()
{
    Bus bus(kEscId);
    uavcan_protocol_file_BeginFirmwareUpdateRequest req{};
    req.source_node_id = 0;   // the requester
    const char path[] = "fw/com.thiemar.s2740vc-v1.bin";
    req.image_file_remote_path.path.len = sizeof(path) - 1;
    std::memcpy(req.image_file_remote_path.path.data, path, sizeof(path) - 1);

    // Running: refused
    bus.set_armed(true);
    bus.step();
    bus.request(UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_REQUEST_ID,
                UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_REQUEST_CRC_SEED, req,
                dc_encode_uavcan_protocol_file_BeginFirmwareUpdateRequest,
                UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_REQUEST_MAX_SIZE);
    CHECK(bus.rx.begin_update == 1);
    CHECK(bus.rx.begin_update_resp.error ==
          UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_ERROR_INVALID_MODE);
    CHECK(bus.esc().restart_request() == NODE_RESTART_NONE);

    bus.set_armed(false);
    bus.step();
    bus.request(UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_REQUEST_ID,
                UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_REQUEST_CRC_SEED, req,
                dc_encode_uavcan_protocol_file_BeginFirmwareUpdateRequest,
                UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_REQUEST_MAX_SIZE);
    CHECK(bus.rx.begin_update == 2);
    CHECK(bus.rx.begin_update_resp.error ==
          UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_ERROR_OK);
    CHECK(bus.esc().restart_request() == NODE_RESTART_FIRMWARE_UPDATE);
    CHECK(bus.esc().update_server() == kPeerId);
    CHECK(std::strcmp(bus.esc().update_path(), path) == 0);
    // The response is out: the main loop may reset now
    CHECK(bus.esc().tx_empty());

    // A named file server
    req.source_node_id = 99;
    bus.request(UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_REQUEST_ID,
                UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_REQUEST_CRC_SEED, req,
                dc_encode_uavcan_protocol_file_BeginFirmwareUpdateRequest,
                UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_REQUEST_MAX_SIZE);
    CHECK(bus.esc().update_server() == 99);
}

void restart_node_needs_the_magic_number()
{
    Bus bus(kEscId);
    uavcan_protocol_RestartNodeRequest req{};
    req.magic_number = 12345;
    bus.request(UAVCAN_PROTOCOL_RESTARTNODE_REQUEST_ID,
                UAVCAN_PROTOCOL_RESTARTNODE_REQUEST_CRC_SEED, req,
                dc_encode_uavcan_protocol_RestartNodeRequest,
                UAVCAN_PROTOCOL_RESTARTNODE_REQUEST_MAX_SIZE);
    CHECK(bus.rx.restart == 1);
    CHECK(!bus.rx.restart_resp.ok);
    CHECK(bus.esc().restart_request() == NODE_RESTART_NONE);

    req.magic_number = UAVCAN_PROTOCOL_RESTARTNODE_REQUEST_MAGIC_NUMBER;
    bus.request(UAVCAN_PROTOCOL_RESTARTNODE_REQUEST_ID,
                UAVCAN_PROTOCOL_RESTARTNODE_REQUEST_CRC_SEED, req,
                dc_encode_uavcan_protocol_RestartNodeRequest,
                UAVCAN_PROTOCOL_RESTARTNODE_REQUEST_MAX_SIZE);
    CHECK(bus.rx.restart == 2);
    CHECK(bus.rx.restart_resp.ok);
    CHECK(bus.esc().restart_request() == NODE_RESTART_REBOOT);
}

void get_node_info()
{
    Bus bus(kEscId);
    uavcan_protocol_GetNodeInfoRequest req{};
    bus.request(UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_ID,
                UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_CRC_SEED, req,
                dc_encode_uavcan_protocol_GetNodeInfoRequest, 1);
    CHECK(bus.rx.node_info == 1);
    const auto& info = bus.rx.node_info_resp;
    const char name[] = "com.thiemar.s2740vc-v1";
    CHECK(info.name.len == sizeof(name) - 1);
    CHECK(std::memcmp(info.name.data, name, sizeof(name) - 1) == 0);
    CHECK(std::memcmp(info.hardware_version.unique_id, kUniqueId, 16) == 0);
    CHECK(info.hardware_version.major == 1);
    CHECK(info.software_version.vcs_commit == 0x1234abcdu);
    CHECK(info.software_version.image_crc == 0x0102030405060708ull);
    CHECK(info.software_version.optional_field_flags ==
          (UAVCAN_PROTOCOL_SOFTWAREVERSION_OPTIONAL_FIELD_FLAG_VCS_COMMIT |
           UAVCAN_PROTOCOL_SOFTWAREVERSION_OPTIONAL_FIELD_FLAG_IMAGE_CRC));
}

void enumeration()
{
    Bus bus(kEscId);

    bus.begin_enumeration("other", 10);
    CHECK(bus.rx.enumeration_begin_resp.error ==
          UAVCAN_PROTOCOL_ENUMERATION_BEGIN_RESPONSE_ERROR_INVALID_PARAMETER);
    CHECK(!bus.esc().enumeration_active());

    bus.set_armed(true);
    bus.step();
    bus.begin_enumeration("esc_index", 10);
    CHECK(bus.rx.enumeration_begin_resp.error ==
          UAVCAN_PROTOCOL_ENUMERATION_BEGIN_RESPONSE_ERROR_INVALID_MODE);
    CHECK(!bus.esc().enumeration_active());

    bus.set_armed(false);
    bus.step();
    bus.begin_enumeration("esc_index", 10);
    CHECK(bus.rx.enumeration_begin_resp.error ==
          UAVCAN_PROTOCOL_ENUMERATION_BEGIN_RESPONSE_ERROR_OK);
    CHECK(bus.esc().enumeration_active());

    // Turned slowly: nothing yet; turned backwards fast enough: indication, direction flipped
    bus.state.enumeration_velocity_rad_per_s = -5.0f;
    bus.step();
    CHECK(bus.rx.indication == 0);
    bus.state.enumeration_velocity_rad_per_s = -20.0f;
    bus.step();
    CHECK(bus.rx.indication == 1);
    CHECK(bus.rx.indication_msg.parameter_name.len == 9);
    CHECK(std::memcmp(bus.rx.indication_msg.parameter_name.data, "esc_index", 9) == 0);
    CHECK(bus.configuration().get_param_value_by_index(PARAM_CONTROL_DIRECTION) == 1.0f);
    CHECK(!bus.esc().enumeration_active());
    bus.step();
    CHECK(bus.rx.indication == 1);

    // Forwards: direction kept (main.cpp zeroes the filtered velocity while enumeration is off)
    bus.state.enumeration_velocity_rad_per_s = 0.0f;
    bus.begin_enumeration("esc_index", 10);
    bus.state.enumeration_velocity_rad_per_s = 20.0f;
    bus.step();
    CHECK(bus.rx.indication == 2);
    CHECK(bus.configuration().get_param_value_by_index(PARAM_CONTROL_DIRECTION) == 1.0f);

    // The deadline ends it; a timeout of 0 cancels
    bus.state.enumeration_velocity_rad_per_s = 0.0f;
    bus.begin_enumeration("esc_index", 2);
    CHECK(bus.esc().enumeration_active());
    for (int i = 0; i < 1990; i++) bus.step();
    CHECK(bus.esc().enumeration_active());
    for (int i = 0; i < 20; i++) bus.step();
    CHECK(!bus.esc().enumeration_active());
    bus.begin_enumeration("esc_index", 10);
    CHECK(bus.esc().enumeration_active());
    bus.begin_enumeration("esc_index", 0);
    CHECK(!bus.esc().enumeration_active());
}

void esc_status_messages()
{
    Bus bus(kEscId);
    bus.set_armed(true);
    bus.state.vbus_v = 16.0f;
    bus.state.temperature_degc = 40.0f;
    bus.state.i_dq_a[0] = 0.0f;
    bus.state.i_dq_a[1] = 10.0f;
    bus.state.v_dq_v[0] = 0.0f;
    bus.state.v_dq_v[1] = 8.0f;
    bus.state.angular_velocity_rad_per_s = 1000.0f;
    bus.state.current_setpoint_a = 9.0f;
    // Real power, (sqrt(3) / 2) (v_d i_d + v_q i_q) in the firmware's units (review issue 15)
    bus.state.power_w = float(0.8660254037844386 * 80.0);
    bus.state.angle_rad = 1.5f;

    // 50 ms intervals by default (int_status, int_ext_status)
    for (int i = 0; i < 1000; i++) bus.step();
    CHECK(bus.rx.esc_status >= 19 && bus.rx.esc_status <= 21);
    CHECK(bus.rx.ext_status >= 19 && bus.rx.ext_status <= 21);

    const auto& s = bus.rx.esc_status_msg;
    CHECK_NEAR(s.voltage, 16.0, 0.01);
    CHECK_NEAR(s.current, 0.8660254037844386 * 80.0 / 16.0, 0.01);
    // Against (sqrt(3) / 2) mot_i_max mot_v_max = 0.866 * 40 * 14.8 W
    CHECK(s.power_rating_pct == uint8_t(100.0 * 80.0 / (40.0 * 14.8)));
    CHECK_NEAR(s.temperature, 313.15, 0.126);  // float16 steps are 0.25 K here
    // 14 poles: electrical rad/s * 60 / (pi * 14)
    CHECK(s.rpm == int32_t(1000.0f * float(60.0 / M_PI) / 14.0f));
    CHECK(s.esc_index == 0);

    const auto& x = bus.rx.ext_status_msg;
    CHECK_NEAR(x.i_dq[1], 10.0, 0.01);
    CHECK_NEAR(x.v_dq[1], 8.0, 0.01);
    CHECK_NEAR(x.i_setpoint, 9.0, 0.01);
    CHECK_NEAR(x.angle, 1.5, 0.002);
    CHECK(bus.rx.ext_status_dtid == THIEMAR_EQUIPMENT_ESC_STATUS_ID);

    // Regenerative braking: current flows back, negative
    bus.state.i_dq_a[1] = -10.0f;
    bus.state.power_w = -bus.state.power_w;
    for (int i = 0; i < 60; i++) bus.step();
    CHECK(bus.rx.esc_status_msg.current < 0.0f);

    // No bus voltage: no division by zero
    bus.state.vbus_v = 0.0f;
    for (int i = 0; i < 60; i++) bus.step();
    CHECK(bus.rx.esc_status_msg.current == 0.0f);

    // An interval of 0 stops a message
    bus.get_set("int_status", 0, integer_value(0));
    const int count = bus.rx.esc_status;
    for (int i = 0; i < 200; i++) bus.step();
    CHECK(bus.rx.esc_status == count);
}

void extended_status_data_type_id_is_a_parameter()
{
    Bus bus(kEscId, 20100);
    bus.get_set("id_ext_status", 0, integer_value(20100));
    for (int i = 0; i < 100; i++) bus.step();
    CHECK(bus.rx.ext_status >= 1);
    CHECK(bus.rx.ext_status_dtid == 20100);
}

void anonymous_node_allocates_and_ignores_commands_until_then()
{
    Bus bus(0);
    CHECK(bus.esc().node_id() == 0);

    // No ID: commands ignored, no status, allocation requests sent
    bus.raw_command({500});
    int16_t raw = 0;
    CHECK(!bus.esc().take_throttle(raw));
    for (int i = 0; i < 2000; i++) bus.step();
    CHECK(bus.rx.node_status == 0);
    CHECK(bus.rx.esc_status == 0);
    CHECK(bus.rx.allocation_requests >= 2);

    // The allocator's answer with the whole unique ID: allocated
    uavcan_protocol_dynamic_node_id_Allocation a{};
    a.node_id = 55;
    a.unique_id.len = 16;
    std::memcpy(a.unique_id.data, kUniqueId, 16);
    bus.publish(UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_ID,
                UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_CRC_SEED, a,
                dc_encode_uavcan_protocol_dynamic_node_id_Allocation,
                UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MAX_SIZE);
    CHECK(bus.esc().node_id() == 55);
    bus.step();
    CHECK(bus.rx.node_status >= 1);
    CHECK(bus.rx.node_status_source == 55);

    bus.raw_command({500});
    CHECK(bus.esc().take_throttle(raw));
    CHECK(raw == 500);
}

}  // namespace

TEST_MAIN({
    node_status_reports_health_and_mode();
    raw_command_follows_esc_index();
    beep_command();
    get_set_parameters();
    execute_opcode_saves_only_when_stopped();
    begin_firmware_update_hands_over_when_stopped();
    restart_node_needs_the_magic_number();
    get_node_info();
    enumeration();
    esc_status_messages();
    extended_status_data_type_id_is_a_parameter();
    anonymous_node_allocates_and_ignores_commands_until_then();
})
