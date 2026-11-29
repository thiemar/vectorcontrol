# Bring-Up and Flashing Guardrails

- **Build checks before flashing:** Never flash an image that has not passed host unit tests, `check_float_only.py`, `check_fault_vectors.py`, and `check_firmware.py`.
- **Irreversible MCU state requires explicit confirmation:** Never modify STM32 option bytes, readout protection (RDP), write protection, or OTP fuses without explicit user approval.
- **Bootloader vs. application updates:**
  - Use SWD (J-Link / OpenOCD) to flash µBL (`mubl.bin` at `0x08000000`) or a combined factory image on blank boards.
  - Prefer DroneCAN/USB OTA upload of the stamped application `.bin` via µBL for routine bring-up so descriptor CRC verification and handoff are exercised end-to-end.
- **Post-flash verification checklist:**
  1. Confirm `GetNodeInfo` returns expected `name`, `hardware_version`, `software_version`, `vcs_commit`, and non-zero `image_crc` matching the stamped `.bin`.
  2. Confirm `NodeStatus.health` reaches `OK` and recovers cleanly after a transient CAN bus disconnect / reconnect.
  3. Confirm `param.GetSet` + `param.ExecuteOpcode(SAVE)` persists across `RestartNode`.
  4. Confirm `BeginFirmwareUpdate` cleanly transitions back to µBL and re-flashes.
