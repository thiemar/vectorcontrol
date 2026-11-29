---
name: firmware-bringup
description: Flash µBL over SWD, upload stamped µcore application firmware over DroneCAN/USB, and verify node health, image CRC, parameter persistence, and CAN error recovery on hardware.
---

# Firmware Bring-Up Checklist

1. **Pre-flight build checks (must all pass before touching hardware):**
   - Host unit tests (`ctest --test-dir build/host --output-on-failure`)
   - ARM target build with `check_float_only.py`, `check_fault_vectors.py`, `check_firmware.py`, and µBL size check.
2. **Flash µBL bootloader via SWD (blank board or bootloader update):**
   - Flash `build/<board>/<bootloader>.bin` at `0x08000000` (or the combined factory image if bringing up without CAN).
   - Never alter MCU option bytes / RDP without explicit user approval.
3. **Upload stamped application via µBL over DroneCAN (`muCAN` / `uavcan.protocol.file.BeginFirmwareUpdate`):**
   - Serve `build/<board>/<app>.bin` (post-`mubl_image.py stamp`).
   - Confirm µBL validates both CRC-32 halves and `board_id` and boots the application.
4. **Hardware verification on the bus:**
   - `GetNodeInfo`: verify `name`, `hardware_version`, `software_version`, `vcs_commit`, and non-zero `image_crc` matching `mubl_image.py` output.
   - `NodeStatus`: verify `mode == OPERATIONAL`, `health == OK` once sensors/GNSS initialize, and `uptime_sec` advances.
   - Transient CAN test: close/disconnect the adapter briefly, reconnect, and verify `NodeStatus.health` returns to `OK` (no latched error).
   - Persistence test: modify a parameter via `param.GetSet`, run `param.ExecuteOpcode(SAVE)`, reboot via `RestartNode`, and verify the saved value persists; restore defaults with `ERASE` if needed.
   - OTA round-trip: trigger `BeginFirmwareUpdate` from the running app and confirm clean handoff back to µBL and re-boot.
