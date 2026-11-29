// Review issue 1: the VDS overcurrent threshold was written to IC_OP (0x9) instead of VDS_CTL
// (0xC), and read back from the same wrong register. On the miniquad that set SNS_OCP_DIS
// (shunt overcurrent protection off) and left the VDS threshold at its default; on the JC-ESC
// it enabled the DRV8305's SPI watchdog. Clearing faults wrote CLR_FLTS on its own, which also
// cleared SNS_CLAMP_EN. Review issue 18: warnings are reported apart from faults.
#include <cstdint>
#include <initializer_list>

#include "check.hpp"
#include "drv8305.h"
#include "boards/jcesc_1_0/drv8305_settings.h"
#include "boards/miniquad_1_0/drv8305_settings.h"

namespace {

// DRV8305 register file: 11-bit registers, CLR_FLTS self-clears and clears the status
// registers unless a fault is held active.
struct FakeDrv8305 {
    uint16_t regs[16] = {};
    uint16_t held_warning = 0;      // re-asserted after every CLR_FLTS
    uint8_t ignore_writes_to = 0;   // simulate a register that does not take a write
    int clear_count = 0;

    void reset()
    {
        *this = FakeDrv8305();
        regs[DRV8305_IC_OP_ADDR] = DRV8305_WD_DLY_20ms;  // power-on default
        regs[DRV8305_VDS_CTL_ADDR] = DRV8305_VDS_THRES_1175mV;
    }
};

FakeDrv8305 g_drv;

uint16_t fake_read(uint8_t addr) { return uint16_t(g_drv.regs[addr & 0xFu] & 0x7FFu); }

void fake_write(uint8_t addr, uint16_t value)
{
    addr &= 0xFu;
    value &= 0x7FFu;
    if (addr == g_drv.ignore_writes_to) {
        return;
    }
    if (addr == DRV8305_IC_OP_ADDR && (value & DRV8305_CLR_FLTS)) {
        g_drv.clear_count++;
        for (uint8_t a = DRV8305_WARN_ADDR; a <= DRV8305_DRV_FAULT_ADDR; a++) {
            g_drv.regs[a] = 0;
        }
        g_drv.regs[DRV8305_WARN_ADDR] = g_drv.held_warning;
        value &= uint16_t(~DRV8305_CLR_FLTS);
    }
    g_drv.regs[addr] = value;
}

void miniquad_vds_threshold_lands_in_vds_ctl()
{
    g_drv.reset();
    CHECK(drv8305_write_settings(drv8305_miniquad_1_0_settings, fake_read, fake_write) == 0u);
    // 511 mV, latched shutdown, in 0xC
    CHECK(g_drv.regs[DRV8305_VDS_CTL_ADDR] == (DRV8305_VDS_THRES_511mV | DRV8305_VDS_MODE_SHDN));
    CHECK(g_drv.regs[DRV8305_VDS_CTL_ADDR] == 0x90u);
    // IC_OP holds only the sense clamp: shunt overcurrent protection stays on, no watchdog
    CHECK(g_drv.regs[DRV8305_IC_OP_ADDR] == DRV8305_SNS_CLAMP_EN);
    CHECK(!(g_drv.regs[DRV8305_IC_OP_ADDR] & DRV8305_SNS_OCP_DIS));
    CHECK(!(g_drv.regs[DRV8305_IC_OP_ADDR] & DRV8305_WD_EN));
    // The rest as before
    CHECK(g_drv.regs[DRV8305_DRV_CTL_ADDR] ==
          (DRV8305_PWM_3IN | DRV8305_DEADTIME_52ns | DRV8305_TBLANK_1p75us | DRV8305_TVDS_1p75us));
    CHECK(g_drv.regs[DRV8305_SHUNT_CTL_ADDR] ==
          (DRV8305_GAIN_CS3_20VpV | DRV8305_GAIN_CS2_20VpV | DRV8305_GAIN_CS1_20VpV));
}

void jcesc_does_not_enable_the_spi_watchdog()
{
    g_drv.reset();
    CHECK(drv8305_write_settings(drv8305_jcesc_1_0_settings, fake_read, fake_write) == 0u);
    CHECK(g_drv.regs[DRV8305_VDS_CTL_ADDR] == (DRV8305_VDS_THRES_1175mV | DRV8305_VDS_MODE_SHDN));
    CHECK(g_drv.regs[DRV8305_IC_OP_ADDR] == DRV8305_SNS_CLAMP_EN);
    CHECK(!(g_drv.regs[DRV8305_IC_OP_ADDR] & DRV8305_WD_EN));
    CHECK(!(g_drv.regs[DRV8305_IC_OP_ADDR] & DRV8305_SNS_OCP_DIS));
    CHECK(g_drv.regs[DRV8305_HS_DRV_CTL_ADDR] ==
          (DRV8305_TDRIVE_880ns | DRV8305_IDRIVEN_1250mA | DRV8305_IDRIVEP_1000mA));
}

void settings_never_set_protection_disable_bits()
{
    for (const drv8305_settings_t* s : {&drv8305_miniquad_1_0_settings, &drv8305_jcesc_1_0_settings}) {
        CHECK(!(s->ic_op & (DRV8305_SNS_OCP_DIS | DRV8305_WD_EN | DRV8305_GDRV_FAULT_DIS |
                             DRV8305_VPVDD_UVLO2_DIS | DRV8305_SLEEP | DRV8305_CLR_FLTS)));
        CHECK((s->vds_ctl & 0x7u) == DRV8305_VDS_MODE_SHDN);
        CHECK(s->vds_ctl <= 0xFFu);
    }
}

void readback_finds_a_register_that_did_not_take()
{
    g_drv.reset();
    g_drv.ignore_writes_to = DRV8305_VDS_CTL_ADDR;
    CHECK(drv8305_write_settings(drv8305_miniquad_1_0_settings, fake_read, fake_write) ==
          DRV8305_VDS_CTL_ADDR);
    g_drv.reset();
    g_drv.ignore_writes_to = DRV8305_SHUNT_CTL_ADDR;
    CHECK(drv8305_write_settings(drv8305_miniquad_1_0_settings, fake_read, fake_write) ==
          DRV8305_SHUNT_CTL_ADDR);
}

void clearing_faults_keeps_the_ic_op_settings()
{
    g_drv.reset();
    drv8305_write_settings(drv8305_miniquad_1_0_settings, fake_read, fake_write);
    g_drv.regs[DRV8305_WARN_ADDR] = DRV8305_WARN_FAULT | 0x0010u;
    g_drv.regs[DRV8305_OV_VDS_FAULT_ADDR] = 0x0400u;
    const drv8305_status_t before = drv8305_read_status(fake_read);
    CHECK(before.fault == (0x1000u | 0x0400u));
    CHECK(before.warning == (0x4000u | 0x0010u));
    const drv8305_status_t after =
        drv8305_clear_faults(drv8305_miniquad_1_0_settings, fake_read, fake_write);
    CHECK(after.fault == 0u && after.warning == 0u);
    CHECK(g_drv.clear_count == 1);
    CHECK(g_drv.regs[DRV8305_IC_OP_ADDR] == DRV8305_SNS_CLAMP_EN);
}

void persistent_warning_is_not_a_fault()
{
    // Review issue 18: an over-temperature warning that will not clear used to latch a fault
    // and spin the clear loop forever. It is a warning now, and one clear is one write.
    g_drv.reset();
    drv8305_write_settings(drv8305_miniquad_1_0_settings, fake_read, fake_write);
    g_drv.held_warning = 0x0002u;
    g_drv.regs[DRV8305_WARN_ADDR] = 0x0002u;
    drv8305_status_t s = drv8305_read_status(fake_read);
    CHECK(s.fault == 0u);
    CHECK(s.warning == (0x4000u | 0x0002u));
    s = drv8305_clear_faults(drv8305_miniquad_1_0_settings, fake_read, fake_write);
    CHECK(g_drv.clear_count == 1);
    CHECK(s.fault == 0u);
    CHECK(s.warning == (0x4000u | 0x0002u));
}

void fault_status_priority_and_encoding()
{
    g_drv.reset();
    drv8305_status_t s = drv8305_read_status(fake_read);
    CHECK(s.fault == 0u && s.warning == 0u);
    g_drv.regs[DRV8305_WARN_ADDR] = 0x0001u;
    s = drv8305_read_status(fake_read);
    CHECK(s.fault == 0u && s.warning == 0x4001u);
    // The FAULT bit with no fault register set is still a fault
    g_drv.regs[DRV8305_WARN_ADDR] = DRV8305_WARN_FAULT;
    s = drv8305_read_status(fake_read);
    CHECK(s.fault == DRV8305_STATUS_FAULT_ONLY && s.warning == 0u);
    g_drv.regs[DRV8305_DRV_FAULT_ADDR] = 0x0004u;
    CHECK(drv8305_read_status(fake_read).fault == 0x3004u);
    g_drv.regs[DRV8305_IC_FAULT_ADDR] = 0x0020u;
    CHECK(drv8305_read_status(fake_read).fault == 0x2020u);
    g_drv.regs[DRV8305_OV_VDS_FAULT_ADDR] = 0x0001u;
    CHECK(drv8305_read_status(fake_read).fault == 0x1001u);
}

// The board-level policy (Drv8305Gate): EN_GATE, as the drive reports it, and a DRV8305
// whose registers go back to their power-on values while it is disabled
uint32_t g_awake = 1u;
uint32_t fake_awake() { return g_awake; }

void lose_settings()
{
    const int clears = g_drv.clear_count;
    g_drv.reset();
    g_drv.clear_count = clears;
}

void gate_latches_faults_until_a_clear()
{
    g_drv.reset();
    g_awake = 1u;
    Drv8305Gate gate(drv8305_miniquad_1_0_settings, fake_read, fake_write, fake_awake);
    gate.configure();
    gate_status_t st{};
    gate.poll(st);
    CHECK(st.fault == 0u && st.warning == 0u);

    // A VDS fault, gone again from the register: still latched
    g_drv.regs[DRV8305_OV_VDS_FAULT_ADDR] = 0x0400u;
    gate.poll(st);
    CHECK(st.fault == 0x1400u);
    g_drv.regs[DRV8305_OV_VDS_FAULT_ADDR] = 0u;
    gate.poll(st);
    CHECK(st.fault == 0x1400u);

    // A warning is passed on, not latched
    g_drv.regs[DRV8305_WARN_ADDR] = 0x0002u;
    gate.poll(st);
    CHECK(st.warning == 0x4002u && st.fault == 0x1400u);
    g_drv.regs[DRV8305_WARN_ADDR] = 0u;
    gate.poll(st);
    CHECK(st.warning == 0u);

    const int clears = g_drv.clear_count;
    gate.clear();
    CHECK(g_drv.clear_count == clears + 1);
    gate.poll(st);
    CHECK(st.fault == 0u);
}

void gate_rewrites_its_settings_after_each_wake()
{
    g_drv.reset();
    g_awake = 1u;
    Drv8305Gate gate(drv8305_miniquad_1_0_settings, fake_read, fake_write, fake_awake);
    gate.configure();
    gate_status_t st{};

    // Disabled (bridge off to coast): nothing is read, and EN_GATE low lost the settings
    g_awake = 0u;
    lose_settings();
    g_drv.regs[DRV8305_IC_FAULT_ADDR] = 0x0080u;   // latched while it started up again
    gate.poll(st);
    CHECK(g_drv.regs[DRV8305_DRV_CTL_ADDR] == 0u);
    CHECK(st.fault == 0u);

    // Awake again: written and checked, the start-up latch cleared
    g_awake = 2u;
    gate.poll(st);
    CHECK(g_drv.regs[DRV8305_DRV_CTL_ADDR] == drv8305_miniquad_1_0_settings.drv_ctl);
    CHECK(g_drv.regs[DRV8305_VDS_CTL_ADDR] == drv8305_miniquad_1_0_settings.vds_ctl);
    CHECK(st.fault == 0u);
    gate.poll(st);
    CHECK(st.fault == 0u);
}

void gate_config_failure_is_a_fault_until_it_takes()
{
    g_drv.reset();
    g_awake = 1u;
    g_drv.ignore_writes_to = DRV8305_VDS_CTL_ADDR;
    Drv8305Gate gate(drv8305_miniquad_1_0_settings, fake_read, fake_write, fake_awake);
    gate.configure();
    gate_status_t st{};
    gate.poll(st);
    CHECK(st.fault == BOARD_FAULT_GATE_CONFIG);
    gate.clear();
    gate.poll(st);
    CHECK(st.fault == BOARD_FAULT_GATE_CONFIG);
    g_drv.ignore_writes_to = 0u;
    gate.clear();
    gate.poll(st);
    CHECK(st.fault == 0u);
    CHECK(g_drv.regs[DRV8305_VDS_CTL_ADDR] == drv8305_miniquad_1_0_settings.vds_ctl);
}

// A reading that the drive's gate disable cut through is dropped: from the second frame on,
// the DRV8305 is disabled and answers all ones
int g_cut_at = 0;
uint16_t cutting_read(uint8_t addr)
{
    if (g_cut_at && --g_cut_at == 0) {
        g_awake = 0u;
    }
    return g_awake ? fake_read(addr) : 0x7FFu;
}

void gate_drops_a_reading_cut_by_a_disable()
{
    g_drv.reset();
    g_awake = 1u;
    g_cut_at = 0;
    Drv8305Gate gate(drv8305_miniquad_1_0_settings, cutting_read, fake_write, fake_awake);
    gate.configure();
    gate_status_t st{};
    gate.poll(st);
    CHECK(st.fault == 0u);
    g_cut_at = 2;
    gate.poll(st);
    CHECK(g_awake == 0u);
    CHECK(st.fault == 0u && st.warning == 0u);
}

// Without EN_GATE the DRV8305 never sleeps, and a clear always reaches it
uint32_t always_awake() { return 1u; }

void gate_without_enable_line_clears_with_clr_flts()
{
    g_drv.reset();
    Drv8305Gate gate(drv8305_jcesc_1_0_settings, fake_read, fake_write, always_awake);
    gate.configure();
    g_drv.regs[DRV8305_DRV_FAULT_ADDR] = 0x0004u;
    gate_status_t st{};
    gate.poll(st);
    CHECK(st.fault == 0x3004u);
    const int clears = g_drv.clear_count;
    gate.clear();
    CHECK(g_drv.clear_count == clears + 1);
    gate.poll(st);
    CHECK(st.fault == 0u);
    CHECK(g_drv.regs[DRV8305_IC_OP_ADDR] == DRV8305_SNS_CLAMP_EN);
}

}  // namespace

TEST_MAIN({
    miniquad_vds_threshold_lands_in_vds_ctl();
    jcesc_does_not_enable_the_spi_watchdog();
    settings_never_set_protection_disable_bits();
    readback_finds_a_register_that_did_not_take();
    clearing_faults_keeps_the_ic_op_settings();
    persistent_warning_is_not_a_fault();
    fault_status_priority_and_encoding();
    gate_latches_faults_until_a_clear();
    gate_rewrites_its_settings_after_each_wake();
    gate_config_failure_is_a_fault_until_it_takes();
    gate_drops_a_reading_cut_by_a_disable();
    gate_without_enable_line_clears_with_clr_flts();
})
