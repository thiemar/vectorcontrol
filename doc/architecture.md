# Architecture

The firmware has three execution contexts: the control interrupt (the ADC's end of conversion,
at the highest priority), the CAN receive interrupt, and the main loop. Everything that decides
how the motor is driven runs in the control interrupt; everything that talks to the bus, the
flash or the gate driver's SPI runs in the main loop. They share state only through
`app/include/seqlock.h`, and neither ever waits for the other.

## Layers

| Layer | Files | Hardware access |
| --- | --- | --- |
| Control core | `app/include/motor_control.h`, `app/include/motor_control_step.h` (the control step, inline), `app/src/motor_control.cpp` (the rare paths and the main loop's), with `observer.h` (rotor angle and speed), `current_loop.h` (d-q current controller), `identifier.h`/`identifier.cpp` (R and L), `svm.h` (modulator), `park.h`, `fixed.h` | none |
| Supervisor | `supervisor.h`/`supervisor.cpp`, with `command.h` (throttle), `protection.h` (limits and derating), `configuration.h` (parameters) | none |
| DroneCAN node | `node.h`/`node.cpp`, `app/dronecan/` (generated) | none |
| Gate driver policy | `drv8305.h`/`drv8305.cpp`: the DRV8305's registers and `Drv8305Gate` (configure, poll, clear) over a read/write function pair | none |
| Chip drive | `app/chip/<chip>/drive.cpp` (STM32F302, STM32F446) and `app/chip/drive_board.h` (shared by both): TIM1, the ADC, the control interrupt, the bridge and gate wake state | TIM1, ADC |
| Board | `boards/<board>/board.h` (constants: crystal, pins, ratings, timing), `boards/<board>/board.cpp` (clocks and pins, and the gate driver hooks of `power_stage.h`) | GPIO, DAC, SPI |
| Chip support | CMSIS (`third_party/CMSIS_6`, `third_party/cmsis-device-f3`, `third_party/cmsis-device-f4`: registers, interrupt numbers, NVIC and reset), `app/chip/<chip>/chip.h` (the device header, the family's clocks, interrupt lines and flash) and `chip.cmake` (compiler flags, include paths), `app/chip/stm32.h` (pin encoding, chip functions), `app/chip/startup.c` (vector table, reset handler), `app/chip/stm32.c` (GPIO, SysTick, bounded wait), `app/chip/<chip>/system.c` (clocks, flash erase and write), `app/chip/app.ld` | clocks, flash, GPIO, NVIC, SysTick |
| System services | `hal.h`/`hal.cpp` (clock, cycle counter, watchdog, unique ID, parameter flash, fault stop), `can.h`/`can.cpp` (bxCAN, receive queue filled by interrupt), `boot.h`/`boot.cpp` (the µBL handoff) | the rest |
| Start-up and main loop | `app/src/main.cpp` | none directly |

Everything above the chip drive builds unchanged for the host tests, which run the core, the
supervisor, the node and the gate driver policy against a simulated motor, bus and DRV8305
(`tests/`). The chip drive is the only code that touches TIM1 or the ADC, and a board file only
sets up pins and implements the gate driver hooks. No source file includes another `.cpp`.

`power_stage.h` lists what a board provides: the constants the chip drive and core read (PWM
frequency and control divider, shunt gain, ADC channels, dead time and its compensation, gate
driver wake time, coast capability, probe and identification limits, protection limits) and
four hooks: `board_gate_init`, `board_gate_enable`, `board_gate_poll` and `board_gate_clear`.

## The control interrupt

TIM1 counts centre-aligned. Its update event (UEV) comes every `BOARD_CONTROL_DIV` PWM periods,
at the trough, and loads the compare values written in the last control step. The shunts are
sampled once every PWM period near the peak, in the middle of the low-side window, at a point the
last step chose from its duties. The sample point's compare registers are preloaded like the
duties, so a sample always matches the duties in force (on the F302, OC4 and OC6 in PWM mode 2
drive TRGO2, and one of the two is parked out of range: no polarity bit is flipped).

Each interrupt:

1. reads the phase currents (offset-corrected in hardware) and the bus voltage, and rebuilds the
   phase whose low side had the shortest window from the other two (three shunts);
2. checks the phase overcurrent trip where the board defines one, every sample, and switches
   the bridge off at once if it trips;
3. only if TIM1's update flag is set, so once per control period whatever the interrupt's run
   time: runs `MotorControl::step`, applies its bridge request, runs the modulator with the
   per-phase dead-time correction, and writes the duties and the next sample point;
4. checks for an overrun (the update flag set again: the duties load a period late);
5. runs `MotorControl::finish`, then works out the modulator's 1 / Vbus for the next step.

`step` and `finish` are inline (`motor_control_step.h`, which the chip drive includes), so the
whole control step compiles into the interrupt handler: no calls, and nothing passed through
memory between its parts that the compiler can keep in registers. The members the step uses
come first in `MotorControl`, within reach of a single load from its address.

### Constant time

The interrupt takes about the same time whatever the motor is doing, so the CPU left to the main
loop does not depend on the state:

- Every step runs the same pipeline: the current loop (`step`), then the observer update, the
  lock test, the outer loop's current for RUN and the braking current for STOP, and one word of
  telemetry (`finish`). Where a state has nothing to feed it, the inputs are zero rather than
  the work skipped: with the bridge off the current loop and the observer run on zero current
  and voltage and hold still. PROBE, IDENTIFY and BEEP put their own output in place of the
  current loop's, which costs no more.
- What each state does is a row of one table (`kModes`: bridge, whether its samples feed the
  observer, forced angle, phi adaptation, beeps), not a chain of tests.
- The choices inside the pipeline are selects, not branches: the observer's direction, forced
  step, speed limit and phi adaptation; the beep (a square wave on the bits of a float, zero
  between beeps); the outer loop's limits. The observer's angle is a 32-bit fraction of a turn,
  so it wraps by itself and turns into the sine's argument in one instruction.
- A change of state is a few assignments; the rare work (the end of a probe, an identification
  test, a reversal, taking new parameters, the end of a telemetry period) is in functions kept
  out of line, called only when it happens.
- New parameters are derived (with their divisions) in the main loop into the bank the core is
  not using; the core takes them by switching a pointer.
- Telemetry is one word per step: the currents, voltages and power are summed every step and
  the main loop divides the sums by their count, so nothing in the interrupt waits for, or is
  sized by, a whole telemetry record.

### The deadline path

The duties must be written before the next UEV, `T - P/2` after the sample (`T` the control
period, `P` the PWM period), less the conversion time. With one step per PWM period at
31.25 kHz (JC-ESC, miniquad) that is about 14 µs, about 1000 cycles at 72 MHz. So the core's
step is split:

- `step` (before the duties): the fault checks, the state machine's output for this period,
  and in RUN, TRACK and STOP the current loop at the observer's predicted angle for this sample,
  with the output placed at the angle of the middle of the period it applies over
  (`3T/2 - P/2` ahead).
- `finish` (after the duties): the supervisor's command, the observer update with this sample,
  the lock and stall checks, the outer loop's current for the next step, the state changes they
  lead to, and the telemetry.

The only difference from updating the observer first is that the output leaves out this
sample's angle correction, a small fraction of the angle error. The outer loop reads the same
observer state either way. A fault the drive reports, a bus overvoltage or an external fault in
the command is acted on in the same step; a stall or any other command change is acted on from
the next one.

Measured per control step (QEMU, MPS2-AN386 Cortex-M4F, the firmware's compiler flags, a
simulated motor with current noise, taken through probe, TRACK, RUN to about 3000 rad/s, STOP,
an overvoltage FAULT and back to OFF). Instructions are counted in the guest:

| Board | OFF | TRACK | PROBE (longest) | RUN | STOP | FAULT |
| --- | --- | --- | --- | --- | --- | --- |
| S2740VC | 697 | 796 | 734 (919) | 804 | 784 | 689 |
| JC-ESC | 765 | 824 | 763 (972) | 823 | 802 | 682 |
| miniquad | 691 | 815 | 732 (938) | 823 | 802 | 680 |
| PX4ESC | 674 | 801 | 719 (929) | 809 | 788 | 665 |

JC-ESC's OFF runs the FOC path, since it tracks the rotor at zero current while disarmed. On the
S2740VC an interrupt without a step (it samples at 62.5 kHz and steps every second period) is
44 instructions.

Cycles come from QEMU's instruction trace through a Cortex-M4 timing model with the F302's flash
(two wait states, 64-bit prefetch, a refill on each taken branch, literal loads from flash), so
they are an estimate; they include 60 cycles of exception entry and exit. The old firmware's
interrupt (`a179425`, voltage mode at 3200 rad/s, 651 instructions) went through the same model.
The F446's flash sits behind the ART cache, which this model does not cover.

| Board | Old interrupt | RUN | TRACK | PROBE (longest) | Duties written after |
| --- | --- | --- | --- | --- | --- |
| JC-ESC (31.25 kHz, a step every period) | 1195 | 1283 (1269-1322) | 1304 | 1242 (1579) | 654 cycles, 9.1 µs |
| S2740VC (a step every 32 µs) | | 1262 (1249-1306) | 1264 | 1195 (1526) | 631 cycles, 8.8 µs |

At 72 MHz with a step every 32 µs (2304 cycles), the interrupt takes about 56 % of the CPU on
the JC-ESC in RUN and TRACK, and the duties are out about 9 µs after it starts, well inside the
deadline. The spread within a state (about 50 cycles in RUN) is the telemetry: the publish and
the restart of the period, each on one step in a period. The new step does more than the old one (per-phase
dead time, decoupling and back-EMF feed-forward, the stationary-frame back-EMF model and flux
adaptation, the overcurrent trip, telemetry averages, the same work in every state). The drive
counts overruns and the longest interrupt (`drive_overruns`, `drive_cycles_max`); read them on
a board.

Outside RUN, TRACK and STOP the duties are the zero vector or the identifier's test voltage,
and a few steps there can run past the deadline (the end of a probe or of an identification
test, taking parameters at an arm): the last period's duties then stay for one more period,
which those states allow for.

## State between contexts

| From | To | What | How |
| --- | --- | --- | --- |
| main loop | core | throttle, run, beeps, derating, external fault, tracking, park | `MotorControl::set_command` (`Mailbox`: the main loop writes the back of two buffers and flips the front; the core reads the front in place, from the start of each step) |
| main loop | core | motor and control parameters with their revision | `MotorControl::set_params`: derived into the bank the core is not using and offered; the core takes the offer by switching a pointer, at the next arm (at once while the bridge is off) |
| core | main loop | state, fault, speed, angle, d-q current and voltage, power, phi, identification results | `MotorControl::read_telemetry` (`WordPublisher`): every 10 ms, and within 22 steps of a state or fault change, one word per step from `finish` into the back of two buffers, then a swap; the currents, voltages and power as sums over the period with their count, divided by the main loop |
| control interrupt | main loop | gate driver awake (a number per enable, 0 while off or waking) | `drive_gate_awake` |
| CAN interrupt | main loop | received frames | the queue in `can.cpp` |

Only the control interrupt writes the core's state, and the core owns its state machine (review
issue 17): the main loop asks, through the command, and the core decides.

Nothing here waits. The interrupt cannot wait for the main loop, and the main loop must not wait
for the interrupt: an earlier version had the main loop retry a 76-byte telemetry copy, a byte at
a time, which the interrupt rewrote every step; in RUN, with the interrupt taking about 90 % of
the CPU, no copy ever finished, the main loop stopped kicking the watchdog, and the ESC reset as
it started to run. Now the supervisor copies the telemetry only when a new one is out, keeps its
last good copy if a swap lands in the copy, and if none comes for 50 ms (outside a flash write)
takes the control interrupt for stopped, switches the bridge off and lets the watchdog reset the
MCU. `memcpy` and `memset` go a word at a time (`app/src/memory.c`; newlib-nano's go a byte
at a time).

A flash write waits for a telemetry that echoes the serial of the command that asked the core to
park, with the bridge off, and the park holds through the update that orders the write.

## The bridge and the gate driver

The core asks for the bridge `OFF`, `ON` or `SHUTDOWN` (a fault) each step. The chip drive
(`drive_board.h`) switches TIM1's main output enable, and enables the gate driver when the bridge
first comes on, counting `BOARD_GATE_WAKE_US` before a sample is marked `bridge_ready`.
`SHUTDOWN` also disables the gate driver, and so does `OFF` on boards where that is what lets the
motor coast (`BOARD_GATE_OFF_TO_COAST`). A board that cannot coast (the JC-ESC: no EN_GATE, and
three-input drivers that pull the low sides on) tracks the rotor at zero current while disarmed
instead of switching off.

The gate driver's status is polled by the main loop each millisecond (`board_gate_poll`), never
from an interrupt, and only while the driver is awake. Faults latch and reach the core as an
external fault; warnings only set the node's health to WARNING. The DRV8305 is configured again
after every wake, in case it lost its settings while EN_GATE was low, and a configuration that
does not read back is reported as a fault (and written again when the fault is cleared, or at
the next wake) rather than retried in a loop at boot (review issue 18). Once the core has held its fault for `CONTROL_FAULT_HOLD_S` and the motor is
disarmed, the supervisor asks the gate driver to clear its latched faults, at most every 100 ms.

### In flight

For an aircraft, `ctl_flight_override = 1` stops the limits from ever stopping the motor once it
is flying. Takeoff is RUN locked for `ctl_takeoff_s` (1 s by default) without a break; the flight
lasts until `run` goes false, which is a zero throttle or the command timeout. Before takeoff,
and after the flight, every limit stops the motor as usual, so a prop blocked on the ground
still faults. In flight:

| Limit | Instead of a fault |
| --- | --- |
| Bus overvoltage | ignored (the core's trip is set out of reach) |
| Phase overcurrent trip (S2740VC) | the drive switches the outputs off; the core's output for that step switches them on again |
| Gate driver fault | the bridge shuts down (dropping EN_GATE clears a DRV8302), the supervisor clears the fault at once, and the motor starts again |
| Stall, or a probe over its current | the motor starts again |
| Minimum bus voltage | not checked at a restart |
| Temperature derating | not applied |

A restart is an arm without new parameters: a probe, then tracking a turning rotor for
`CONTROL_SETTLE_S` or a forced start from rest. Each limit the override ignores goes in the
core's telemetry (`flight_fault`: the last code and a count) and the supervisor's
`esc_state_t.overridden`, which stays until the next arm; the node reports it as health ERROR
with the code as `vendor_specific_status_code`. The zero throttle and the command timeout still
stop the motor: they are commands, not limits.

## Parameters

Parameter changes over DroneCAN (`param.GetSet`, by name or index) apply without a restart:

- `esc_index`, `int_status`, `int_ext_status`, `id_ext_status`: at once (the node reads them
  as it sends).
- The motor and control parameters (`mot_*`, `ctl_*`), which change how the motor is
  characterised or how it responds: the supervisor passes each new revision to the core, which
  takes it at the next arm, so a running motor keeps the parameters it was armed with. While
  disarmed with the bridge off it takes them at once, so the disarmed behaviour (tracking on a
  board that cannot coast, beeps) follows them too.
- `mot_ident = 1`: R and L are measured at the next arm, if the rotor is at rest (a turning
  rotor is refused with a fault), then written to `mot_rs` and `mot_ls`, `mot_ident` is cleared
  and the parameters are saved.
- The flux linkage the observer settles on becomes `mot_kv` at disarm, after at least a second
  of running locked; it applies from the next arm and is saved with the next save.
- `ctl_flight_override` and `ctl_takeoff_s`: see [In flight](#in-flight).

A save or erase (`param.ExecuteOpcode`) waits until the motor is disarmed and the bridge is off,
parking a board that cannot coast, because erasing a flash page stalls the flash-resident
control interrupt (review issue 19).

## Review issues

| Issue | Where it is resolved |
| --- | --- |
| 1, 2, 3, 4, 5, 6 | fixed before this rework (PR #24's earlier commits), and kept |
| 7. Reverse | the core carries the throttle's sign as a direction: forced starts, the observer's speed limit and the angle error's sign follow it, and a reversal brakes through zero (`run_reference_`, `RotorObserver::update`) |
| 8. Kv | `mot_kv` sets the initial phi; the learned phi becomes `mot_kv` at disarm |
| 9. Identification | only on request (`mot_ident`), results persisted, refused while the rotor turns, drive and gate faults stop it like any other state; the current sense offsets are measured at start-up with the bridge off |
| 10. Delay compensation | the observer's back-EMF model uses the mean voltage applied between samples, transformed at the angle of the middle of the interval; the output is placed `3T/2 - P/2` ahead |
| 11. Rate depends on run time; CC4P | one step per update event (update flag), the sample point through preloaded compare registers (TRGO2 on the F302), no polarity flips |
| 12. CAN receive | sfwa-dronecan replaced the old stack (PR #24); the receive FIFO is drained by interrupt into a queue (`can.cpp`) |
| 13. Decoupling, feed-forward, audio | `current_loop.h` |
| 14. Dead time | per phase, from the expected phase current, ramped through zero (`svm.h`) |
| 15. Power and rating | telemetry reports real power; the rating percentage is clamped to its field |
| 16. phi | adapted from the stationary-frame model, which includes the omega L i_d term |
| 17. ISR/main races | the core owns the state machine; a mailbox and word publishers between contexts (`seqlock.h`) |
| 18. DRV8305 | warnings separate from faults, a defined clear path, polling in the main loop, no boot loop |
| 19. Flash writes | only with the bridge off; GetSet by index too |
| 20. Comments, calibration | 4096 offset samples per channel (the accumulator has room), comments rewritten with the code |
| Architecture | one chip drive per chip family, a DRV8305 driver, per-board constants and hooks, no included `.cpp`, host tests for the core, supervisor, node and gate driver policy |

## Not verified on hardware

Nothing in this rework has run on a board, and the cycle counts above are a model's. In particular: the F302's TRGO2 trigger from OC4/OC6
with their outputs disabled, the F446's temperature conversion alongside the triple injected
mode, the DRV8305's settings surviving EN_GATE (they are rewritten after each wake regardless),
the gate driver wake times assumed for the miniquad and the PX4ESC, the S2740VC's dead time, and
the cycle counts above (`drive_cycles_max` gives the real ones).
