# Runtime checks and USB disappearance, 8 December 2026

**Superseded retention/storage behavior:** the later
[automatic flash journal](CRASH_JOURNAL.md) now persists crash records before
the watchdog boot latch, retains them across further resets/power cycles, and
updates the resource figures below. This report describes the earlier SRAM-only
diagnostic image and the original incident, whose initiating cause remains unknown.

## What is established

USB COM4 disappeared during the earlier powered-board investigation. The user
confirmed the board had stopped responding and restored it with a manual reset.
The SRAM upload taken around that event contained the startup 16 MHz clock and
zero application state. It is **not a valid running-task or stack snapshot**.

The existing `main()` checks IWDG reset flags and deliberately hangs before HAL,
clock, GPIO and USB initialization after a watchdog reset. This behavior was
already present in the committed firmware. It explains a watchdog failure
remaining unavailable over USB until manual recovery. It does not establish
what initially triggered the watchdog. The old image cleared the reset flags
and had no retained fault record, so the manual reset lost that evidence.

The software supervisor requires ADC, control and telemetry progress within
30 ms; the hardware watchdog is nominally about 50 ms (399 reload, divide by 4,
assuming a 32 kHz LSI). A 32 KiB SWD Hot Plug upload took about 212 ms around
the incident. ST documents Hot Plug as connecting without halting or resetting;
elapsed upload time is not proof that the CPU was stopped for that interval.
Debugger interference is a hypothesis, not an established cause.

After the user turned off the DC bus, the same upload did not reproduce the
failure on the first diagnostic image. Three further uploads on the final
diagnostic image also completed without a reset or recorded failure. These
UVLO tests do not reproduce powered switching conditions.

## Installed changes

The final MinSizeRel image was programmed and verified with DC bus off, UVLO
active and actual SWEN off. A full pre-update flash backup, including EEPROM
emulation, is `build/diagnostics/pre-diagnostics-flash.bin` (ignored locally).
Programming erased application sectors 0–47; the reserved EEPROM region was
preserved. Checkpoint 12 and all four learned values were verified unchanged.

- `diag runtime` reads reset flags, task stack watermarks, ADC ISR timing,
  control-task timing, learner validity and excitation, and a previous fault.
- A 44-byte checksummed `.noinit` record stores watchdog/exception evidence in
  SRAM without flash writes. Exceptions force SWEN off and capture PC/LR and
  SCB fault flags when the stack pointer is within RAM.
- Watchdog shutdown and the pre-USB watchdog boot latch remain in place.
  The first subsequent normal/manual boot makes retained evidence available
  through `diag runtime` and rearms the slot. Power loss, reprogramming, or
  another manual reset can lose it. This is diagnostic retention, not a
  replacement for the learned map's flash persistence.
- The existing 1 kHz control task now has AboveNormal priority, above telemetry
  and CLI work. It previously ran at Low priority alongside CLI and below
  telemetry. No new task was added and the 50 kHz controller was unchanged by
  this diagnostic/scheduling update.

## Measured resource and scheduling results

These are sampled wall-cycle intervals under interrupts, not WCET or total CPU
utilization measurements. The board remained in UVLO with a charged capacitor.

| Measurement | Result |
|---|---:|
| Core clock | 95,999,976 Hz |
| Final link RAM allocation, including linker heap/stack reservations | 30,816 / 32,768 bytes |
| Application flash | 97,976 / 122,880 bytes |
| Fixed C learner state | 312 bytes |
| Stack unused minima: watchdog / USB TX / telemetry | 324 / 856 / 360 bytes |
| Stack unused minima: control / CLI / UART RX | 660 / 4,600 / 912 bytes |
| ADC ISR sampled maximum, UVLO | 947 cycles, 9.86 us |
| Control work mean / maximum after priority change | about 6,494 / 10,910 cycles, 68 / 114 us |
| Control start-to-start maximum before / after priority change | 317,524 / 99,311 cycles, 3.31 / 1.03 ms |
| Control gaps over 2 ms through 488,999 post-change iterations | 0 |
| Isolated complete learner fixtures / numerical fits | 120 / 64, both PASS |

Control work timing includes preemption and excludes persistence/CAN servicing;
start-to-start gaps include those operations. The numerical fixture runs in
the CLI and does not exercise the operational learning call's entire stack
path. Loaded switching, CAN traffic, flash cleanup and actual learning need
further observation. The previous powered trace reported an ISR maximum of
1,255 cycles (13.1 us); that was a different, earlier image and operating state.

Memory is fixed and RTOS dynamic allocation is disabled. The remaining linker
space is only 1,952 bytes: adding large buffers needs care. Telemetry's measured
360-byte stack margin is positive but modest; sampled watermarks do not prove
all possible paths safe. No observed memory exhaustion explains this incident.

The retained-record mechanism was also checked directly on the MCU with bus
off: a synthetic reason-254 SRAM fixture survived reset and appeared in
`diag runtime`; a second fixture with an incorrect checksum was rejected.
The test left no synthetic record and preserved checkpoint 12. This validates
retention/validation/readout, not the execution of a real exception handler.

## Learned evidence

Checkpoint 12 restored gains/offsets of `1.000000, 0.034579 A, 1.049923,
0.732691 A`, with 178 charge windows, 135 discharge windows and 294 accepted
observations. Idle/UVLO checks did not change the map or accepted count.
Weighted current standard deviations were approximately 0.131 A charging and
1.733 A discharging. Charge gain staying exactly 1 is consistent with limited
charge-side excitation; counting windows alone does not demonstrate complete
gain identification.

## Physical run exported earlier

The user's original 20,258-row measurement export spans about 282 host seconds.
Its minimum reported referee buffer was 8 J, with about 1.04 s below 20 J.
The early roughly 270 W demand at 11.65 V capacitor voltage required about
190 W assistance against an 80 W budget, while 15 A allows about 175 W at that
voltage. The trace is consistent with a current-capability shortfall. Calibration
alone cannot supply the difference. The critical dip had no telemetry sequence
gaps; later idle reception gaps cannot explain it. Later improvement has
different load/capacitor conditions and does not isolate a learning benefit.

That export contained derived measurements and the 24 T2 extensions, not the
complete raw telemetry. The dashboard update now automatically records ingress
and exports all 93 T2 fields. A physical USB check exported 2,081 records with
zero sequence gaps, decode errors or recorder drops while capture continued.
An additional stopped-session check retained all 2,310 records with the same
zero-gap/drop result, including the interval when export stalled UI drawing.
ADC/DAC snapshots are preserved; T2 is not a 50 kHz ADC stream and does not
contain every integrated regression observation needed for exact learning replay.

## Next unexpected failure

Leave power-stage outputs alone, recover with one manual reset, then read
`diag runtime` before resetting again. Reason 1 is the progress/refresh failure
path, 2 a Cortex exception, and 3 an IWDG reset without an earlier valid record.
Progress mask bits 0/1/2 identify telemetry/control/ADC. A zero mask can indicate
a refresh failure or incomplete initial progress. Decode a fault PC against the
exact installed ELF recorded in `build/diagnostics/installed-runtime-diagnostics.json`.

The initiating cause of the original incident remains unresolved. The scheduling
defect is measured and corrected; it has not been established as its cause.

References: [ST CubeProgrammer connection modes](https://dev.st.com/stm32cube-docs/prog/2.23.0/en/docs/markup/CubeProg_UserManual/Main_window.html),
[Arm Cortex-M4 exception stack frames](https://documentation-service.arm.com/static/5f2ac4ab60a93e65927bbdbf).
