# vectorcontrol

Sensorless vector control (FOC) firmware for UAVCAN ESCs, with a UAVCAN bootloader.

## Supported Boards

| Board | MCU | Gate drive | Hardware overcurrent protection |
| --- | --- | --- | --- |
| `s2740vc_1_0` | STM32F302K8 (72 MHz), 62.5 kHz PWM | single-input drivers | none: per-sample software trip in the ADC interrupt |
| `jcesc_1_0` | STM32F302 (72 MHz), 31.25 kHz PWM | DRV8305 (3-input), no EN_GATE | DRV8305 VDS |
| `miniquad_1_0` | STM32F302 (72 MHz), 31.25 kHz PWM | DRV8305 (3-input), EN_GATE | DRV8305 VDS and shunt |
| `px4esc_1_6` | STM32F446 (180 MHz), 22.5 kHz PWM | DRV8302, EN_GATE | DRV8302 VDS (OC_ADJ) |

Everything specific to a board is in `boards/<board>/`:

| File | Contents |
| --- | --- |
| `board.cmake` | chip, CPU flags, UAVCAN name and hardware version |
| `board.h` | configuration header, force-included into every firmware source: chip and clock settings, bootloader options, pins, motor defaults and the protection limits |
| `board.cpp` | the board's half of the HAL (timers, ADC, gate driver), compiled as part of `app/src/hal.cpp` |
| `app.ld` | the application's linker script |
| `drv8305_settings.h` | DRV8305 register settings (JC-ESC and miniquad), also used by the host tests |
| `openocd.cfg`, `<board>.launch` | OpenOCD configuration and, where there was one, an Eclipse debug launch |
| `S2740VC.html` | the S2740VC's documentation, with its ratings |

The bootloader's linker script (`bootloader/bootloader.ld`) is shared by every board, and
`boards/host/` holds the configuration the host tests build against. To add a board, copy the
directory of the closest one and add a configure and build preset to `CMakePresets.json`.

## Building & Testing

Needs CMake 3.22 or later and, for the firmware, the Arm GNU toolchain (tested with
arm-none-eabi-gcc 13.2, as packaged by Ubuntu 24.04). The toolchain file uses the newest
`../../toolchains/arm-gnu-toolchain-*-arm-none-eabi` if there is one, otherwise
`arm-none-eabi-*` on the `PATH`; set `VECTORCONTROL_TOOLCHAIN_DIR` to pick another.

```bash
# Host unit tests (AddressSanitizer + UBSan), including a simulated motor
cmake --preset host
cmake --build --preset host
ctest --preset host

# Firmware for one board: s2740vc_1_0, jcesc_1_0, miniquad_1_0 or px4esc_1_6
cmake --preset s2740vc_1_0
cmake --build --preset s2740vc_1_0
```

A firmware build writes to `build/<board>/`:

- `<board>-bootloader.elf/.bin`: the UAVCAN bootloader, flashed over SWD at `0x08000000`
- `<board>-app.elf/.bin`: the application at `0x08002000`
- `<uavcan name>-<hw>-<sw>.<commit>.bin`: the application with its image descriptor CRC
  stamped, for a UAVCAN firmware update (`tools/make_can_boot_descriptor.py`)

After linking, the build fails if the application uses double-precision arithmetic
(`tools/check_float_only.py`) or if a fault vector does not reach the handler that switches
the bridge off (`tools/check_fault_vectors.py`).

The portable code (`app/src/{command,control,controller,drv8305,estimator,protection}.cpp`)
builds unchanged for the host tests and every board. The tests are in `tests/`, one
executable each, using the small harness in `tests/check.hpp`; `tests/motor_sim.hpp` runs the
firmware's control step against a permanent-magnet motor model with the HAL's one-period
output delay.

## Behaviour worth knowing

- **Units.** Firmware voltages are line-to-line amplitudes: an alpha-beta voltage of `v` gives
  a phase voltage amplitude of `v / sqrt(3)` (see `tests/test_svm.cpp`). The identified R, L
  and phi are in the same units.
- **Zero throttle stops.** A RawCommand value of 0 spins the motor down at once. A missing
  command does the same after 500 ms.
- **Stopped.** With no fault, the current loop keeps regulating the motor current to zero, so a
  windmilling or hand-spun rotor is not short-circuited through the FETs.
- **Faults.** A latched fault (driver fault, S2740VC phase overcurrent, bus overvoltage)
  switches the bridge off and keeps it off until reset. A HardFault or any other unhandled
  exception clears TIM1 MOE, drops EN_GATE where the board has it, and waits for the
  independent watchdog (about 0.5 s), which the main loop kicks.
- **Derating.** Braking current derates from the lower of the boot bus voltage and the board's
  `BOARD_VBUS_REGEN_MAX_V`, reaching zero 10 % higher, in VOLTAGE mode and while stopping.
  The current limits derate with the MCU temperature between `BOARD_TEMP_DERATE_START_DEGC`
  and `BOARD_TEMP_DERATE_END_DEGC`.

## License

MIT; see `LICENSE`.
