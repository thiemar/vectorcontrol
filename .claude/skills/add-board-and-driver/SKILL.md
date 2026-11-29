---
name: add-board-and-driver
description: Add a board support package (board.cmake, board.cpp, mubl/board.h) and portable HAL-backed sensor or actuator driver in a µcore firmware project.
---

# Add a Board & Portable Driver in µcore

## Board Definition Checklist

1. **Verify every pin against the schematic/BOM:**
   - Record MCU part number, flash/SRAM sizes, oscillator type (crystal vs. active XO bypass), CAN transceiver pins (including silent/standby polarity), debug pins, and switched power rails in a header comment in both `boards/<board>/board.cpp` and `boards/<board>/mubl/board.h`.
   - Note any PCB-tied pins (e.g. timer taps on CAN_RX) that must stay floating inputs.
   - Configure `MUBL_OUTPUT_PINS` in `mubl/board.h` so unpowered sensors or actuators are held in a safe state while the bootloader runs.
2. **Keep flash/RAM layout defined once in `mubl/board.h`:**
   - Set `MUBL_BL_SIZE`, `MUBL_APP_SIZE`, `MUBL_RAM_BASE`, `MUBL_RAM_SIZE`, `MUBL_HSE_HZ`, `MUBL_HSE_BYPASS`.
   - Reserve persistent config pages at the top of flash (excluded from `MUBL_APP_SIZE`) so OTA updates never erase saved parameters.
3. **Wire peripherals using `mucore::stm32f3::*`:**
   - Pass `mucore::hal::*` pointers via `board::describe()` so `src/app/` stays board-independent.

## Portable Driver Rules

1. **Depend only on `mucore/hal/interfaces.hpp` and `mucore/hal/platform.hpp`** (`SpiDevice`, `UartPort`, `GpioOut`, `PpsCapture`, `FlashStorage`, `platform::time_us`).
2. **Prevent back-powering:** When powering down a slave rail, call `spi.set_bus_powered(false)` before/while cutting power, and restore `set_bus_powered(true)` only after power-up settling.
3. **Single-precision math only:** Use `float` with `f`-suffixed literals and check finite bounds before publishing.
4. **Write deterministic host unit tests** under `tests/` using fake `SpiDevice`/`UartPort`/`mucore::host::MemoryFlash` and run under ASan + UBSan (`ctest`).
