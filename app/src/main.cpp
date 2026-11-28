/*
Copyright (C) 2014-2026 Thiemar Pty Ltd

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

/*
The application: start-up, then the main loop. The control core runs in
the drive's interrupt (drive.h); everything else runs here, around the
supervisor (supervisor.h), which owns the decisions:

  CAN frames (received by interrupt, can.h) -> DroneCAN node -> supervisor
  -> core's command; core's telemetry -> supervisor -> node -> CAN.

Each millisecond the gate driver's status and the MCU temperature are read
for the supervisor. What it asks for (a parameter write with the bridge
off, a gate driver fault clear) is carried out here, as are restarts.
*/

#include <cstdint>
#include <cstddef>
#include "hal.h"
#include "can.h"
#include "boot.h"
#include "configuration.h"
#include "motor_control.h"
#include "drive.h"
#include "power_stage.h"
#include "protection.h"
#include "supervisor.h"
#include "node.h"


extern "C" int main(void);


static struct boot_info_t g_boot;
static MotorControl g_core;
static Supervisor g_supervisor;
static EscNode g_node;


/*
bxCAN filter banks: the messages the node subscribes to go to FIFO 0, and
service requests addressed to the node to FIFO 1 (none while it has no node
ID). The node checks everything again; the filters only keep other traffic
off the CPU.
*/
#define MAIN_MESSAGE_MASK 0x00FFFF80u   /* data type ID, service flag */
#define MAIN_SERVICE_MASK 0x0000FF80u   /* request flag, destination, service flag */

static void main_set_filters_(uint8_t node_id) {
    can_set_filter(0u, 0u, uint32_t(UAVCAN_EQUIPMENT_ESC_RAWCOMMAND_ID) << 8u,
                   MAIN_MESSAGE_MASK);
    can_set_filter(0u, 1u,
                   uint32_t(UAVCAN_EQUIPMENT_INDICATION_BEEPCOMMAND_ID) << 8u,
                   MAIN_MESSAGE_MASK);
    can_set_filter(0u, 2u,
                   uint32_t(UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_ID) << 8u,
                   MAIN_MESSAGE_MASK);
    if (node_id != 0u) {
        can_set_filter(1u, 3u, 0x8000u | (uint32_t(node_id) << 8u) | 0x80u,
                       MAIN_SERVICE_MASK);
    } else {
        can_clear_filter(3u);
    }
}


/* Microseconds since start, from the millisecond clock */
static uint64_t main_time_us_(void) {
    static uint32_t last_ms;
    static uint64_t time_us;
    const uint32_t now_ms = hal_time_ms();

    time_us += uint64_t(uint32_t(now_ms - last_ms)) * 1000u;
    last_ms = now_ms;
    return time_us;
}


/* Longest wait for the last response to go out before a restart */
#define MAIN_RESTART_TIMEOUT_MS 1000u
/* The bootloader counts a boot as good once the node has run this long */
#define MAIN_CONFIRM_BOOT_MS 1000u


int main(void) {
    /* First, before anything can overwrite it: what the bootloader found */
    boot_read_handoff(g_boot);

    hal_init(g_boot.can_bitrate);

    /* From here on a stalled main loop or a fault resets the chip */
    hal_watchdog_start();

    Configuration configuration;

    struct control_limits_t limits;
    drive_limits(limits);
    g_core.init(limits);

    const struct protection_limits_t protection = PROTECTION_LIMITS_FROM_BOARD;
    g_supervisor.init(configuration, g_core, limits, protection, hal_time_ms());

    /* Offsets measured with the bridge off; the core runs from here on */
    drive_start(g_core);
    hal_watchdog_kick();

    struct node_identity_t identity;
    identity.name = boot_board_name;
    identity.hw_version_major = boot_hw_version_major;
    identity.hw_version_minor = boot_hw_version_minor;
    identity.sw_version_major = boot_version_major();
    identity.sw_version_minor = boot_version_minor();
    identity.vcs_commit = boot_git_hash();
    identity.image_crc = boot_image_crc();
    hal_unique_id(identity.unique_id);

    /* A seed for allocation's random delays: this chip, this start */
    uint32_t seed = hal_cycles();
    for (size_t i = 0; i < 16u; i++) {
        seed = (seed ^ identity.unique_id[i]) * 16777619u;
    }

    uint64_t now_us = main_time_us_();
    if (!g_node.init(configuration, identity, g_boot.can_node_id, seed,
                     now_us)) {
        /* The arena is sized for the subscriptions: this is a build error */
        hal_fault_stop();
    }
    uint8_t filter_node_id = g_node.node_id();
    main_set_filters_(filter_node_id);

    struct supervisor_input_t in = {};
    in.temperature_degc = drive_temperature_degc();
    const uint32_t start_ms = hal_time_ms();
    uint32_t last_ms = start_ms, restart_ms = 0u;
    bool boot_confirmed = false, restart_pending = false;

    while (true) {
        hal_watchdog_kick();
        const uint32_t now_ms = hal_time_ms();
        now_us = main_time_us_();

        /* Received frames, in arrival order */
        uint32_t id;
        size_t length;
        uint8_t data[8];
        while (can_rx(&id, &length, data)) {
            g_node.receive(id, data, length, now_us);
        }

        /* The slow measurements, each millisecond */
        if (now_ms != last_ms) {
            last_ms = now_ms;
            board_gate_poll(in.gate);
            in.temperature_degc = drive_temperature_degc();
        }

        in.now_ms = now_ms;
        in.throttle_received = g_node.take_throttle(in.throttle_raw);
        in.beep_received = g_node.take_beep(in.beep_frequency_hz,
                                            in.beep_duration_s);
        in.enumeration_active = g_node.enumeration_active();
        in.flash_request = g_node.param_write_request();

        const struct supervisor_output_t out = g_supervisor.update(in);
        if (out.control_stalled) {
            /* The control interrupt has stopped: bridge off, then reset */
            hal_fault_stop();
        }
        if (out.clear_gate_faults) {
            board_gate_clear();
        }
        if (out.write_params) {
            /* The supervisor has the bridge off: the erase stalls the core */
            if (out.erase_params) {
                configuration.reset_params();
            }
            configuration.write_params();
        }
        if (out.flash_reply != SUPERVISOR_REPLY_NONE) {
            g_node.finish_param_write(out.flash_reply == SUPERVISOR_REPLY_OK);
        }

        g_node.update(g_supervisor.esc_state(), now_us);

        /* The service filter follows the node ID once allocation gives one */
        if (g_node.node_id() != filter_node_id) {
            filter_node_id = g_node.node_id();
            main_set_filters_(filter_node_id);
        }

        /*
        Frames to send, in queue order: the mailboxes are sent in the order
        they were filled (TXFP), so a multi-frame transfer stays in order
        */
        int mailbox;
        const dc_frame_t* frame;
        while ((mailbox = can_free_mailbox()) >= 0 &&
               (frame = g_node.peek(now_us)) != NULL) {
            can_tx(uint8_t(mailbox), frame->id, frame->len, frame->data);
            g_node.pop();
        }

        /* The application runs: the bootloader stops counting failed boots */
        if (!boot_confirmed && now_ms - start_ms >= MAIN_CONFIRM_BOOT_MS) {
            boot_confirm();
            boot_confirmed = true;
        }

        /*
        RestartNode and BeginFirmwareUpdate: once disarmed and the response
        is out (or could not be sent in time), bridge off and reset; for an
        update, the bootloader fetches the image from the server at once
        */
        const enum node_restart_t restart = g_node.restart_request();
        if (restart != NODE_RESTART_NONE && !g_supervisor.esc_state().armed) {
            if (!restart_pending) {
                restart_pending = true;
                restart_ms = now_ms;
            }
            if ((g_node.tx_empty() && can_tx_idle()) ||
                    now_ms - restart_ms >= MAIN_RESTART_TIMEOUT_MS) {
                if (restart == NODE_RESTART_FIRMWARE_UPDATE) {
                    boot_request_update(g_node.node_id(), g_boot.can_bitrate,
                                        g_node.update_server(),
                                        g_node.update_path());
                }
                hal_restart();
            }
        }
    }
}
