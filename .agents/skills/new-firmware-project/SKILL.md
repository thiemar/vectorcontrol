---
name: new-firmware-project
description: Initialize and verify a new bare-metal Cortex-M firmware repository wired to thiemar/mucore (µcore). Use when starting firmware for a new board or sensor node.
---

# Initialize a New µcore Firmware Project

## Inputs to Confirm Upfront

Before scaffolding, confirm with the user:
1. **Project name** (e.g. `barometer`, `powermon`) and repository location.
2. **Board slug** (e.g. `baro001-r1`), **MCU family & CMSIS define** (`stm32f3` / `STM32F302x8`, `stm32f4` / `STM32F446xx`, `stm32g4` / `STM32G431xx`, or `stm32h7` / `STM32H743xx`), and clock source (HSE crystal vs. active oscillator bypass, frequency).
3. **DroneCAN / µBL identity**: `MUBL_BOARD_NAME` (e.g. `com.thiemar.baro-v1`), numeric `MUBL_BOARD_ID`, and flash map (bootloader size, app size, config pages).
4. **Peripherals & pinout** directly from the schematic/BOM (never guess pin assignments).

## Procedure

1. **Check host tools and µcore submodules:**
   ```bash
   python3 tools/mucore.py doctor
   ```
2. **Scaffold the project repository:**
   ```bash
   python3 tools/mucore.py init ../<project> \
       --name <project> \
       --board <board-slug> \
       --chip stm32f3 \
       --mcu STM32F302x8 \
       --board-name com.thiemar.<name>-v1 \
       --board-id <id> \
       --submodule
   ```
3. **Update pinouts & clock config** in:
   - `boards/<board-slug>/mubl/board.h` (single source of truth for board ID, flash map, CAN pins, standby pin, safe boot-time pin states)
   - `boards/<board-slug>/board.cpp` (clocks, HAL peripheral instances, schematic comments)
   - `boards/<board-slug>/board.cmake` (MCU define, SWD fallback sizes, bootloader max size)
4. **Verify host tests immediately:**
   ```bash
   cmake -B build/host
   cmake --build build/host
   ctest --test-dir build/host --output-on-failure
   ```
5. **Verify ARM firmware + µBL bootloader + static checks:**
   ```bash
   cmake -B build/<board-slug> \
       -DCMAKE_TOOLCHAIN_FILE=third_party/mucore/cmake/arm-none-eabi.cmake \
       -D<PROJECT_UPPER>_BOARD=<board-slug>
   cmake --build build/<board-slug>
   ```
   Confirm `check_float_only.py`, `check_fault_vectors.py`, `check_firmware.py`, and µBL size limits all pass.
6. **Add domain logic** using the `add-board-and-driver` and `dronecan-node` skills.
