<!-- Auto-synced from AGENTS.md via `mucore.py sync-agents`. Edit AGENTS.md instead. -->

# vectorcontrol — Firmware Agent Rules

`thiemar/vectorcontrol` is a bare-metal sensorless FOC DroneCAN ESC firmware built on `third_party/mucore` (**µcore**).

## Project Structure

- `third_party/mucore/` — shared Cortex-M startup/IRQ/fault capture (with `mucore_on_fault()` bridge safe-off hook), `mucore::hal` interfaces, STM32F3/F4 chip drivers (including shared bxCAN core), µBL integration, and post-build ELF/float/fault verification tools.
- `boards/<board>/` — board configurations (`s2740vc_1_0`, `jcesc_1_0`, `miniquad_1_0` on STM32F302; `px4esc_1_6` on STM32F446) including µBL board files (`mubl/board.h`).
- `app/include/` & `app/src/` — portable FOC control core, observer, current loop, parameter identification, protection, supervisor, configuration, DRV8305 policy, DroneCAN node, plus `hal.cpp` / `main.cpp` / `memory.c`.
- `app/chip/` — motor-control-specific TIM1/ADC drive implementations (`stm32f302/drive.cpp`, `stm32f446/drive.cpp`, `stm32f302/drv8305_spi.cpp`, `drive_board.h`).
- `tests/` — host unit tests and closed-loop motor simulation (ASan + UBSan).

## Safety & Verification Invariants

- Every Cortex-M fault or unhandled core exception invokes `mucore_on_fault()` (`TIM1->BDTR = 0` + `drive_emergency_off()`) before reset.
- Control interrupt (`ADC1_IRQn` / `ADC_IRQn`) runs at NVIC priority 0, strictly preempting CAN RX and timebase interrupts; never introduce blocking waits, dynamic allocation, or double-precision math.

```bash
# Host unit tests (ASan + UBSan)
cmake --preset host && cmake --build --preset host -j4 && ctest --preset host

# Target firmware + µBL bootloader builds
for b in s2740vc_1_0 jcesc_1_0 miniquad_1_0 px4esc_1_6; do
  cmake --preset "$b" && cmake --build --preset "$b" -j4
done

# Sync shared agent rules & skills from µcore
python3 third_party/mucore/tools/mucore.py sync-agents --target .
```

All µcore engineering invariants (single-precision float only, zero dynamic allocation, deterministic fault capture, Google C++ style via `.clang-format` / `.clang-tidy`) apply; see `.agents/rules/firmware-invariants.md`.
