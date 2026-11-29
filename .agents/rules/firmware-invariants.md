# µcore Firmware Invariants

- **Single-precision only:** Use `float` and `f`-suffixed literals across all embedded targets. Never introduce `double` arithmetic or soft-double helpers (`check_float_only.py` enforces this on every ELF).
- **Zero dynamic allocation:** No `new`, `malloc`, `std::vector`, or `std::string` in firmware targets (`_sbrk` returns `-1`). Use fixed-capacity `mucore::SpscRing` / `mucore::ByteRing` and static buffers.
- **Deterministic fault recovery:** Fault vectors must capture registers into `.noinit` (`mucore::fault`) and reset — never spin in a `b .` loop (`check_fault_vectors.py` enforces this).
- **Single source of truth for board metadata:** Keep `MUBL_BOARD_NAME`, `MUBL_BOARD_ID`, `MUBL_HW_VERSION_*`, and flash/RAM sizes solely in `boards/<board>/mubl/board.h`.
- **Safe post-link descriptor reads:** Always use `mucore::mubl` (backed by `MUBL_DEFINE_APP_DESCRIPTOR` and `const volatile` `mubl_app_image_crc()`). Never duplicate `AppDescriptor` without `volatile`.
- **Non-latching CAN health:** Report CAN health via `mucore::hal::CanErrorTracker` (live `CAN->ESR` error flags + decaying drop window) and install hardware acceptance filters via `CanBus::set_filters(...)`.
- **Host-first verification:** Core logic, config persistence, protocol codecs, and sensor drivers must compile and pass host tests under ASan + UBSan (`ctest`) with zero compiler warnings.
- **Formatting & static analysis:** Format all hand-written C/C++ files with `clang-format` 18 (Google style, `.clang-format`) and keep `clang-tidy` 18 (`.clang-tidy`: `bugprone-*`, `performance-*`, `clang-analyzer-*` as errors) completely clean. Wrap order-sensitive include blocks in `// clang-format off` / `// clang-format on` with a comment.
- **Pin safety & schematic citations:** Document every GPIO, AF, pull, and power-sequencing constraint against the board schematic. Park bus pins low/input whenever a switched sensor rail is off.
