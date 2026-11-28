// The parameter store (configuration.cpp) on host storage: defaults on erased flash, values
// written and read back, and blocks saved by earlier firmware, whose CRC libuavcan's
// DataTypeSignatureCRC computed, still load.
#include <cstring>

#include "check.hpp"
#include "configuration.h"
#include "host_support.h"

using namespace vectorcontrol::test;

namespace {

// The stored block as earlier firmware wrote it: CRC, version, then 64 float slots, the struct
// padded to 8 bytes (the CRC covers the padding, which is 0xFF).
struct StoredBlock {
    uint64_t crc;
    uint32_t version;
    float values[64];
};
static_assert(sizeof(StoredBlock) == 272, "the layout earlier firmware stored");

// CRC-64-WE, table-driven (the firmware's is bitwise), as a separate reference.
uint64_t reference_crc64_we(const uint8_t* data, size_t length)
{
    static uint64_t table[256];
    static bool ready = false;
    if (!ready) {
        for (int i = 0; i < 256; i++) {
            uint64_t crc = uint64_t(i) << 56;
            for (int bit = 0; bit < 8; bit++) {
                crc = (crc & (1ull << 63)) ? (crc << 1) ^ 0x42F0E1EBA9EA3693ull : crc << 1;
            }
            table[i] = crc;
        }
        ready = true;
    }
    uint64_t crc = ~0ull;
    for (size_t i = 0; i < length; i++) {
        crc = (crc << 8) ^ table[(crc >> 56) ^ data[i]];
    }
    return ~crc;
}

void store(const StoredBlock& block)
{
    erase_param_storage();
    std::memcpy(param_storage, &block, sizeof(block));
}

StoredBlock valid_block()
{
    StoredBlock block;
    std::memset(&block, 0xFF, sizeof(block));
    block.version = FLASH_PARAM_VERSION;
    Configuration defaults;
    for (int i = 0; i < NUM_PARAMS; i++) {
        block.values[i] = defaults.get_param_value_by_index((uint8_t)i);
    }
    return block;
}

void seal(StoredBlock& block)
{
    block.crc = reference_crc64_we(reinterpret_cast<const uint8_t*>(&block.version),
                                   sizeof(block) - sizeof(block.crc));
}

void reference_crc_check_value()
{
    CHECK(reference_crc64_we(reinterpret_cast<const uint8_t*>("123456789"), 9) ==
          0x62EC59E3F1A4F00Aull);
}

void erased_storage_gives_defaults()
{
    erase_param_storage();
    Configuration configuration;
    param_t param;
    CHECK(configuration.get_param_by_name(param, "mot_i_max"));
    CHECK(configuration.get_param_value_by_index(PARAM_MOTOR_I_MAX) == param.default_value);
    CHECK(configuration.get_param_value_by_index(PARAM_UAVCAN_ESC_INDEX) == 0.0f);
    CHECK(configuration.get_param_value_by_index(PARAM_THIEMAR_STATUS_ID) == 20034.0f);
}

void written_values_read_back()
{
    erase_param_storage();
    {
        Configuration configuration;
        CHECK(configuration.set_param_value_by_index(PARAM_UAVCAN_ESC_INDEX, 3.0f));
        CHECK(configuration.set_param_value_by_index(PARAM_MOTOR_I_MAX, 22.5f));
        // Out of range: refused, the value stays
        CHECK(!configuration.set_param_value_by_index(PARAM_MOTOR_I_MAX, 1000.0f));
        configuration.write_params();
    }
    CHECK(param_storage_writes == 1);

    Configuration reloaded;
    CHECK(reloaded.get_param_value_by_index(PARAM_UAVCAN_ESC_INDEX) == 3.0f);
    CHECK(reloaded.get_param_value_by_index(PARAM_MOTOR_I_MAX) == 22.5f);
}

void block_from_earlier_firmware_loads()
{
    StoredBlock block = valid_block();
    block.values[PARAM_UAVCAN_ESC_INDEX] = 7.0f;
    block.values[PARAM_MOTOR_KV] = 920.0f;
    seal(block);
    store(block);

    Configuration configuration;
    CHECK(configuration.get_param_value_by_index(PARAM_UAVCAN_ESC_INDEX) == 7.0f);
    CHECK(configuration.get_param_value_by_index(PARAM_MOTOR_KV) == 920.0f);

    // And what this firmware writes, the reference CRC accepts
    configuration.write_params();
    StoredBlock written;
    std::memcpy(&written, param_storage, sizeof(written));
    CHECK(written.crc == reference_crc64_we(reinterpret_cast<const uint8_t*>(&written.version),
                                            sizeof(written) - sizeof(written.crc)));
}

void bad_crc_or_version_gives_defaults()
{
    StoredBlock block = valid_block();
    block.values[PARAM_UAVCAN_ESC_INDEX] = 7.0f;
    seal(block);
    block.crc ^= 1u;
    store(block);
    {
        Configuration configuration;
        CHECK(configuration.get_param_value_by_index(PARAM_UAVCAN_ESC_INDEX) == 0.0f);
    }

    block = valid_block();
    block.values[PARAM_UAVCAN_ESC_INDEX] = 7.0f;
    block.version = FLASH_PARAM_VERSION + 1u;
    seal(block);
    store(block);
    {
        Configuration configuration;
        CHECK(configuration.get_param_value_by_index(PARAM_UAVCAN_ESC_INDEX) == 0.0f);
    }
}

void out_of_range_stored_value_gives_its_default()
{
    StoredBlock block = valid_block();
    block.values[PARAM_UAVCAN_ESC_INDEX] = 5.0f;
    block.values[PARAM_MOTOR_I_MAX] = 500.0f;
    seal(block);
    store(block);

    Configuration configuration;
    param_t param;
    CHECK(configuration.get_param_by_index(param, PARAM_MOTOR_I_MAX));
    CHECK(configuration.get_param_value_by_index(PARAM_MOTOR_I_MAX) == param.default_value);
    CHECK(configuration.get_param_value_by_index(PARAM_UAVCAN_ESC_INDEX) == 5.0f);
}

// Online updates: every change bumps the revision the supervisor hands the core with the values
// (taken at the next arm); a write of the same value does not
void changes_bump_the_revision()
{
    erase_param_storage();
    Configuration configuration;
    const uint32_t r0 = configuration.revision();
    CHECK(configuration.set_param_value_by_name("mot_i_max", 30.0f));
    CHECK(configuration.revision() == r0 + 1u);
    CHECK(configuration.set_param_value_by_name("mot_i_max", 30.0f));
    CHECK(configuration.revision() == r0 + 1u);
    CHECK(!configuration.set_param_value_by_name("mot_i_max", 100.0f));
    CHECK(configuration.revision() == r0 + 1u);
    configuration.reset_params();
    CHECK(configuration.revision() == r0 + 2u);
    // Saving changes nothing the core uses
    configuration.write_params();
    CHECK(configuration.revision() == r0 + 2u);
}

void integers_are_whole_numbers()
{
    erase_param_storage();
    Configuration configuration;
    CHECK(configuration.set_param_value_by_name("mot_num_poles", 13.6f));
    CHECK(configuration.get_param_value_by_index(PARAM_MOTOR_NUM_POLES) == 14.0f);
    CHECK(configuration.set_param_value_by_name("esc_index", 2.4f));
    CHECK(configuration.get_param_value_by_index(PARAM_UAVCAN_ESC_INDEX) == 2.0f);
}

void control_params_follow_the_values()
{
    erase_param_storage();
    Configuration configuration;
    control_params_t p{};
    configuration.read_control_params(p);
    // Defaults: identify at the first arm, normal direction
    CHECK(p.identify);
    CHECK(!p.reverse);
    CHECK(p.num_poles == 14u);
    CHECK(configuration.set_param_value_by_name("ctl_dir", 1.0f));
    CHECK(configuration.set_param_value_by_name("mot_ident", 0.0f));
    CHECK(configuration.set_param_value_by_name("mot_rs", 0.05f));
    CHECK(configuration.set_param_value_by_name("mot_ls", 2e-5f));
    CHECK(configuration.set_param_value_by_name("mot_kv", 920.0f));
    CHECK(configuration.set_param_value_by_name("ctl_braking", 0.5f));
    configuration.read_control_params(p);
    CHECK(p.reverse);
    CHECK(!p.identify);
    CHECK(p.rs_r == 0.05f);
    CHECK(p.ls_h == 2e-5f);
    CHECK(p.kv_rpm_per_v == 920.0f);
    CHECK(p.braking_frac == 0.5f);
    CHECK(p.max_current_a == configuration.get_param_value_by_index(PARAM_MOTOR_I_MAX));
}

void block_without_mot_ident_identifies_at_the_first_arm()
{
    // Firmware before mot_ident stored 15 values; the 16th slot is erased flash (NaN)
    StoredBlock block = valid_block();
    std::memset(&block.values[PARAM_MOTOR_IDENTIFY], 0xFF, sizeof(float));
    seal(block);
    store(block);
    Configuration configuration;
    CHECK(configuration.get_param_value_by_index(PARAM_MOTOR_IDENTIFY) == 1.0f);
}

}  // namespace

TEST_MAIN({
    reference_crc_check_value();
    erased_storage_gives_defaults();
    written_values_read_back();
    block_from_earlier_firmware_loads();
    bad_crc_or_version_gives_defaults();
    out_of_range_stored_value_gives_its_default();
    changes_bump_the_revision();
    integers_are_whole_numbers();
    control_params_follow_the_values();
    block_without_mot_ident_identifies_at_the_first_arm();
})
