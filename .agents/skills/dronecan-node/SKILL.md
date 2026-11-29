---
name: dronecan-node
description: Implement a DroneCAN node on µcore and sfwa/dronecan with bootloader-only dynamic node ID allocation, hardware CAN filters, non-latching CAN health, and flash parameter persistence.
---

# DroneCAN Node Conventions on µcore

1. **Code generation (`sfwa/dronecan`):**
   - Keep a `tools/gen_dronecan.sh` script listing every required DSDL type with `=both` (linker `--gc-sections` drops unused firmware code while host tests use the reverse codecs to simulate peers).
   - Use `--frame classic --no-reflective --services node` for classic bxCAN nodes (add `,allocator` only for allocator-capable master boards).
2. **Identity & `GetNodeInfo`:**
   - Populate `NodeIdentity` from `mucore::mubl::{board_name, hw_version_major/minor, sw_version_major/minor, git_hash, image_crc}` and `mucore::platform::unique_id`.
   - `mucore::mubl::image_crc()` uses `mubl_app_image_crc()` (`const volatile`) so post-link CRCs are always read from flash.
3. **Bootloader-only dynamic node ID allocation:**
   - Set `#define MUBL_DC_WAIT_ALLOC 1` in `mubl/board.h` for CAN-only nodes.
   - Node ID precedence in app: persistent `can_node_id` param (1..127) → µBL handoff `can_node_id`. On µBL builds, if neither yields a valid ID, return to µBL (`mucore::mubl::request_wait_alloc()` + `platform::reset()`).
4. **Hardware acceptance filters & non-latching CAN health:**
   - Call `can.set_filters(filters, n)` using `CanFilter::dronecan_service_request(node_id, 1)` (FIFO 1) and `CanFilter::dronecan_message(DTID, 0)` (FIFO 0) for each subscribed broadcast.
   - Report CAN errors via `mucore::hal::CanErrorTracker` (live `CAN->ESR` warning/passive/bus-off + 2 s decaying drop window) so transient drops or bus disconnects never permanently latch `NodeStatus.health = WARNING`.
5. **Parameters & OTA handoff:**
   - Store config via `mucore::flash_store::{load, save, erase}` on a trivially copyable struct with magic, version, `seq`, `clamp()`, `valid()`, and `mucore::crc32`.
   - On `RestartNode` or `BeginFirmwareUpdate`, transition `NodeStatus.mode = OFFLINE`, flush `node.tx_empty() && can.tx_idle()` (with a ~200–250 ms timeout), call `mucore::mubl::request_firmware_update(...)` for OTA, then call `mucore::platform::reset()`.
6. **Confirm healthy boot:**
   - After 2–3 s of stable operation (with `!sched::scheduler().hard_overrun()`), call `mucore::mubl::confirm()` so µBL resets `boot_attempts`.
