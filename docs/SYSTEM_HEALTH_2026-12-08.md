# Powered-board health check, 8 December 2026

**Follow-up implemented:** [task stack guard and larger control stack](STACK_GUARD.md).
The remaining measurements below describe the preceding image before that change.

Read-only USB inspection of installed image tag `0xF5590F0D`. No SWD access,
reset, reflash, fault injection or power-stage command was used. USB telemetry
was enabled for a 15-second receive check and restored off afterward. The board
was powered: about 23.62 V bus, 26.21 V capacitor, fresh CAN 80 W / 60 J, with
actual SWEN off and no latched protection fault. Core clock: 95,999,976 Hz.

## Resource assessment

No current memory overflow or accumulating data queue was observed. The
**control task stack is the smallest absolute margin and merits more reserve**:

- Control: 252 of 1,280 allocated bytes unused minimum; 1,028 bytes exercised.
- Telemetry: 360 of 2,560 bytes unused minimum.
- Watchdog/default: 328 of 512 bytes unused minimum.
- USB TX: 848 of 1,024 bytes unused minimum.
- CLI: 4,552 of 6,144 bytes unused minimum.
- UART RX: 912 of 1,024 bytes unused minimum.

These are lifetime watermarks for the current boot, including the recent loaded
run, not just idle instantaneous stack pointers. They stayed unchanged during
the follow-up checks. They do not prove every possible path safe. FreeRTOS
automatic stack-overflow checking currently defaults to disabled; the exposed
watermarks are monitoring, not an enabled fatal overflow guard. The MSP/interrupt
stack does not have a runtime watermark in the current interface.

The linker accounts for 30,864 of 32,768 RAM bytes, including its heap/stack
reservations: 1,904 bytes remain beyond those reservations. RTOS dynamic
allocation is disabled and learner/history buffers are fixed-size. Increasing
the control stack by 256 bytes would leave 1,648 linker bytes and raise its
currently measured margin to about 508 bytes for the same exercised paths.
That is the first resource improvement recommended; no firmware change was
made during this inspection of the powered board.

Application flash is 100,724 of 118,784 bytes, leaving 18,060 bytes. The separate
4 KiB crash journal has 2 valid, 0 invalid and 62 empty slots. Both reports are
the earlier deliberate tests; there is no new crash record. EEPROM checkpoint
19 is saved, without pending/dirty/save-failed flags. Fixed journal and EEPROM
rotation prevent storage from growing into the application region.

## Timing

- ADC ISR observed maximum: 1,250 cycles, about 13.02 us against the nominal
  20 us interval. Entry/exit overhead and absolute worst-case timing are not
  fully established by this in-handler measurement.
- Control work observed maximum: 82,200 cycles, 0.856 ms; mean elapsed work at
  the follow-up read: 10,069 cycles, 104.9 us. These intervals include interrupt
  preemption and are not a measurement of total CPU utilization.
- Largest control start-to-start gap: 536,860 cycles, 5.592 ms. Seven gaps over
  2 ms occurred earlier in the current boot; neither the count nor maximum
  increased during this inspection. Thus not every control interval was 1 ms.

The recording contains seven learned-checkpoint generation changes (12 to 19).
The 1 kHz task performs these flash transactions after its measured control
work. Their count matches the seven scheduling gaps, making flash checkpoint
stalls a plausible explanation. Per-gap timestamps are not exposed, so this
is an inference, not a demonstrated event-by-event correlation. Persistence
requires both requested and actual SWEN off at entry. A telemetry sample after
a completed checkpoint can already show switching resumed; it does not identify
the pin state during the write. The worst sampled gap is below the software
watchdog's 30 ms progress threshold, but that alone is not a WCET guarantee.

## Streaming and learning

The complete dashboard session `sessions/scv2-20261208-193517-960900` contains
60,873 decoded T2 records with zero sequence gaps, sequence resets, decode
errors or recorder drops. Its sampled peak load was 331.63 W. The additional
15-second USB check received 1,152 complete records with zero sequence gaps or
malformed records. USB and USART1 TX drop counts and CAN TX enqueue failures
were all zero. Queue occupancy/high-water marks and UART RX DMA lap counts
are not exposed, so those paths cannot be certified under arbitrary input load.

The CLI's `bytes queued`/`records queued` fields are cumulative enqueue totals,
not current FIFO occupancy. Large totals therefore do not mean buffers are
overflowing. TX buffers are bounded and telemetry drops rather than writing
past them. The 32-bit cumulative diagnostic counters can eventually wrap; they
are not close to their range limits in this check.

The learner validates successfully: 588 accepted and 72 rejected observations,
with accepted/rejected counts and map stable during the idle follow-up. Latest
rejection code 4 denotes insufficient signal relative to estimated uncertainty,
not memory corruption. The information update checks finiteness before mutation.
Charge/discharge gains are 1.000000/1.067861 and offsets 0.036721/0.837366 A,
inside the 0.8..1.2 / +/-1.5 A bounds. The fixed evidence state does not grow in
memory as observations accumulate. Charge current excitation std is only
0.150 A against the 0.6 A gain-release threshold, so charge gain identification
still has limited coverage; discharge std is 2.193 A.

## Separate energy-headroom finding

Among 51,878 samples with selected, fresh and valid CAN energy, the minimum
reported referee buffer was **3 J**, with no zero samples and 430 samples below
20 J. Invalid/unselected CAN values were excluded. This is reduced control
headroom during the recorded run, not MCU memory overflow. Its cause is not
established by the minimum-energy snapshot. The current fresh report is 60 J.

The local capacitor energy integrator was around 1,937 J (1.94 million mJ),
far below its signed 32-bit positive limit of roughly 2.147 billion mJ. Its
signed accumulation is not explicitly saturated, so it is a long-duration
code-hardening concern, not a nearing limit in this run. It is distinct from
the referee buffer used by the PI controller.

Evidence is saved locally in ignored `build/diagnostics/health-check-latest.json`
and `health-recording-analysis.json`. The dashboard/serial port was disconnected
by the user for this USB check and is available to reconnect afterward.
