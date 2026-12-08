# Unplanned watchdog reset, 8 December 2026

The user reported another apparent crash after the periodic telemetry update.
COM4 was absent before any debugger connection in this investigation. The MCU
was still powered at the later ST-LINK reading (3.26 V target supply).
Before recovery, no reset, halt, reflash, fault injection or power-stage command
was performed. Read-only Hot Plug access preserved flash, the retained record
and EEPROM. The later bus-off replay and repair are recorded below.

## Journal result

The flash journal contains a new CRC-valid **sequence 4, reason 3** record,
for installed image **`0x8BFE3ACB`**. This is an unplanned hardware-watchdog reset
without a valid preceding RAM fault report, distinct from the three deliberate
tests. SWEN's GPIO output read low. The retained SRAM envelope is acknowledged,
consistent with automatic boot persistence completing before manual recovery.

The record's reset flags are `0x24000000` (IWDG/PIN flags); source/task mask,
PC/LR and fault flags are zero. Its 16 MHz clock value belongs to the fresh-boot
fallback record, not a measurement of the application's clock at failure.
The earlier telemetry still reported normal ISR operation on the nominal 96 MHz
application. The logger did not capture an offending instruction or task.

This proves automatic **journal persistence worked**. It does not establish
whether the original execution stalled in an interrupt, critical section,
flash operation, scheduler starvation or another path. A missing RAM record
means no valid report was available after reset; it cannot conclusively exclude
RAM corruption or a failure before the software hooks could execute.

## Telemetry before the stop

The complete session `scv2-20261208-202603-172197` contains 13,538 decoded samples,
zero sequence gaps, zero decode errors and zero recorder drops. It starts at
controller time 332,548 ms and ends at **469,342 ms**, sequence **46,445**.

The final record shows approximately 23.431 V bus, 8.911 V capacitor, 203.73 W
load, -12.774 A reported converter output current, 80 W setpoint, SWEN on,
fresh CAN energy 30 J, and no latched protection fault. Its cumulative ISR
maximum is 1,263 cycles, about 13.16 us. This describes the last successful
sample, not the exact instantaneous electrical state at the reset.

Learning advanced from 699 to 700 accepted observations about 41 ms before
the last sample, with several telemetry records afterward. The last reported
completed EEPROM generation was 22, first seen at 385,320 ms. A lack of packet
gaps before the stop does not exclude an abrupt subsequent CPU stall.

## Interrupted EEPROM rollover: a concrete lead

The independent EEPROM snapshot taken before recovery shows:

- Page 60 is active and contains 78 CRC16-valid variable records, with no
  invalid variable records in that active page.
- The generation-22 checkpoint has matching beginning/end sequence, valid
  payload CRC32 and its final `ADP1` commit marker.
- The alternate slot has **generation 23 begun, end sequence still 21, commit
  marker zero and a nonmatching payload CRC32**. It is incomplete and should be
  rejected by the two-slot loader.
- Previous page 63 is full and marked **ERASING**. Page 62 is erased. Page 63
  contains six CRC16-invalid obsolete entries; their origin is not established
  by this snapshot. Current checkpoint validation uses the valid active page.

These facts place an interrupted generation-23 save at an EEPROM page rollover,
and establish that the previous committed checkpoint survived. They make flash
transfer/cleanup and watchdog-refresh timing the leading investigation target.
They do not identify the precise instruction where execution stopped or prove
the timeout mechanism. The last telemetry generation 22 alone would have missed
this in-progress save.

The 1 kHz control task runs above the watchdog supervisor's priority and executes
`ScapAdaptive_ServicePersistence` synchronously. The EEPROM driver refreshes the
watchdog after individual erases, but transfer/copy work and time before an erase
also matter. A bounded timing/progress review of the complete rollover path is
needed before declaring this cause fixed. The subsequent candidate change is
described below; the captured incident evidence remains unchanged.

## Repair and validation

The nominal IWDG interval is 50 ms (prescaler 4, reload 399 at nominal 32 kHz
LSI). Previously the higher-priority control owner could synchronously copy
EEPROM variables and enter an erase before the lower-priority supervisor or
the port's post-erase watchdog refresh ran. Replaying expired 1 ms control
deadlines after maintenance could also delay supervision. This is a concrete
starvation path consistent with the interrupted rollover, not an instruction
trace proving the precise origin of this reset.

The repair makes the existing transaction cooperate with the RTOS before flash
steps when at least 2 ms of DWT cycles have elapsed. Only a control-owned
transaction supplies the paused control owner's maintenance heartbeat; CLI
transactions cannot supply it. The normal supervisor still checks telemetry
and ADC progress independently. Each erase receives a pre-erase as well as a
post-erase refresh, permitted only for the bounded, current transaction owner
with actual SWEN off and no watchdog failure. The watchdog timeout is unchanged.

Transactions require both the actual SWEN pin and published switching request
off. The 1 kHz owner holds its output command off if another task owns flash
maintenance. A 250 ms DWT deadline, unexpected SWEN-on state or watchdog failure
aborts further maintenance progress and requests the normal watchdog shutdown.
Reason 1 mask bit 3 (`0x08`) identifies that maintenance failure; reason 4 uses
a different mask definition, where `0x08` identifies the control task's stack.

The control task skips expired slots after maintenance instead of running a
catch-up loop. No task or priority was added, and the 50 kHz ISR was untouched.
Flash program/erase can still stall instruction fetch and interrupts on this
device: this is SWEN-off maintenance, not a claim of uninterrupted 1 kHz or
50 kHz service during an erase. A truly stuck flash operation is still subject
to the independent watchdog; the software deadline is checked between steps.

`diag runtime` now reports transaction/yield/failure counts and maximum total
transaction, individual program and individual erase cycles. Those measurements
are required during the hardware rollover test to establish actual margins.

The MinSizeRel repair builds using 31,168/32,768 bytes RAM and
102,516/118,784 bytes application flash. All 82 host tests pass. Eight new tests
execute production `nvm_eeprom.c` against deterministic clock/RTOS/flash stubs,
covering safe entry, ownership, cooperative intervals, CLI/control heartbeat
separation, deadline expiry, DWT wrap, unsafe output/watchdog abort and boot
behavior. These do not measure hardware erase timing or reproduce this crash.
Build the host fixture with `simulation/build-nvm-test.ps1` before running the
test suite.

### Hardware replay after bus-off confirmation

The user confirmed the DC bus was off with USB/ST-LINK powered. A full flash
backup taken before recovery matched the previously captured EEPROM and journal
byte for byte. Only the EEPROM region was replaced with the earlier
generation-21 fixture; the existing application and crash journal were retained.

On the old `0x8BFE3ACB` image, an explicit unchanged-state save to generation 22
succeeded. The next save rolled over and crashed, without a debugger attached
during execution. Read-only Hot Plug access afterward found a new CRC-valid
**sequence 5, reason 3, tag `0x8BFE3ACB`** record and the same active/erasing page
pattern as the original incident. Sequence 5 is this deliberate reproduction;
sequence 4 remains the original unplanned reset.

The repaired image **`0xB8ACF679`** was then installed, preserving journal pages
58/59, and started with the identical generation-21 EEPROM fixture. The same
saves to generations 22 and 23 succeeded. A total of **40 consecutive explicit
saves**, ending at generation 61, completed without reset or NVM failure. USB
telemetry ran during the final 37 saves. The map, both window counts and accepted
observation count stayed unchanged. The complete journal after the stress test
was byte-identical to the journal after the old-image reproduction.

Measured maxima during this SWEN-off test:

| Measurement | Result |
| --- | ---: |
| Complete checkpoint transaction | 85.33 ms |
| Individual flash erase | 22.00 ms |
| Individual doubleword program | 0.137 ms |
| Control interval including maintenance | 85.99 ms |
| ADC ISR elapsed duration | 968 cycles / 10.08 us |
| Transaction / cooperative yield / failure counts | 40 / 154 / 0 |
| Minimum unused control stack | 776 bytes of 1,536 |
| Minimum unused telemetry stack | 352 bytes of 2,560 |
| Minimum unused supervisor stack | 356 bytes of 512 |

The old firmware's rollover failure and the repaired image's same-layout pass
strongly identify watchdog starvation during synchronous EEPROM maintenance as
the reproduced defect. The maintenance pause exceeds one nominal IWDG period,
so waiting until after erase to make progress is insufficient. This does not
identify a precise pre-reset PC for the original incident or rule out unrelated
future faults.

Seven telemetry periods were skipped across the 40-save boot; flash stalls also
inflate elapsed telemetry-work maxima. They are not measurements of compute-only
CPU cost. Control intervals deliberately include the SWEN-off maintenance pause;
this test does not demonstrate continuous switching through flash operations.
No DC-bus-powered load test was performed in this repair session.

### Restored operational state

After stress testing, the original captured EEPROM region was restored and
verified, then the MCU was restarted. Early initialization recovered its valid
**generation 22**, rejecting the interrupted generation 23. The real map is
`[1.000000, 0.038988 A, 1.067961, 0.836997 A]`, with charge/discharge windows
`374/280` and **617 accepted observations**. The original stored information
matrix and other fit evidence were restored with the EEPROM bytes; no
`learn set` was used. Observations accepted after the last committed checkpoint
were already lost in the original crash and were not reconstructible from it.

At completion of that repair phase the board ran image `0xB8ACF679`, UVLO active, SWEN off, USB CLI
available on COM4, and USB telemetry mirror off for dashboard use. Live data
captured after restoration passed the actual dashboard parser: **800 T2 records,
93 fields each, 99.99 Hz host rate, no sequence gaps, no decode errors and no
USB drops**. Every record showed SWEN off, UVLO active, generation 22 and 617
accepted observations. Both installed numerical diagnostics passed (120 full
learner fixtures and 64 numerical fits). The journal still ends at sequence 5.

Installed ELF SHA-256:
`a4afd36fd8bd479cc21b211de27d6a4e13f299a8195f42a3f3e966228201be32`.
The build retains 1,600 bytes of unallocated RAM and 16,268 bytes of application
flash; reserved crash/EEPROM regions are separate. Stack minima are measured
under these exercised bus-off paths, not guarantees for every powered workload.

Local evidence: `old-rollover-before.json`, `old-rollover-replay.json`,
`old-rollover-reproduced-{journal,eeprom}.bin`,
`old-rollover-reproduced-decoded.json`, `fixed-rollover-replay.json`,
`fixed-rollover-stress.json`, its complete `.serial.txt` stream,
`fixed-rollover-stress-{journal,eeprom}.bin`, `nvm-repair-restored-board.json`,
`nvm-repair-final-telemetry{.txt,-stats.json}` and `installed-nvm-watchdog.elf`.
All are under ignored `build/diagnostics/`. The reusable UVLO-only save stress
tool is `simulation/board_nvm_rollover_test.py`; it does not restore EEPROM
fixtures, reset the MCU or use SWD. Do not repeat it routinely: it deliberately
consumes flash endurance.

### Follow-up: qualify low load for three seconds

At the user's request, subsequent image **`0x910ABF22`** tightens every learned
checkpoint save (automatic or requested, including under UVLO) to require
`abs(p_chassis) < 10 W` for at least 3 s. `p_chassis` is the existing 2 ms
moving-average local load measurement. The slow task observes it on every tick,
even without a pending save. Any excursion to ±10 W or beyond, a nonfinite
sample, or a gap longer than 5 ms restarts qualification. The timer uses the
1 kHz RTOS clock, independent of the known HAL timebase rounding issue. Existing
SWEN-off, feedback/energy and checkpoint-rate conditions remain in force.
This qualifies past idle behavior; it cannot guarantee the load will remain low
after a flash operation has begun. Learning in RAM is unaffected by this gate.

All **85 host tests** pass, including tests executing the exact production
quiet-load policy for the 3 s boundary, signed threshold/spike resets, invalid
values, observation gaps and tick wrap. The image builds with 31,184/32,768 bytes
RAM and 102,660/118,784 bytes application flash.

With the bus still confirmed off and measured near 0.15 V, the image was
installed while preserving EEPROM/journal. A startup `learn save` was observed
queued at HAL controller time 452 ms, stayed uncommitted through the first
3,000 ms and first reported completion at 3,049 ms. The slight HAL clock bias
and 10 ms telemetry quantization apply to those timestamps. SWEN remained off,
UVLO active and all 617 accepted observations unchanged in all 449 captured
records. Another eleven requested saves exercised rollover on this image:
12 total transactions, 44 cooperative yields, zero failures, maximum transaction
8,062,334 cycles (83.98 ms), maximum erase 2,113,830 cycles (22.02 ms).
Journal contents remained byte-identical with latest sequence 5.

The pre-test EEPROM bytes were then restored/verified. Final live USB checks
confirm **image `0x910ABF22`, original generation 22, 617 accepted observations,
SWEN off, UVLO active, no watchdog failure and USB telemetry mirror off**.
Installed ELF SHA-256:
`b05c0cc2a7836228e48f9bcd8ff1d5f8cc9b5a8cd8ef1a18ae22eba99ed235bb`.
Evidence is under `build/diagnostics/`: `installed-quiet-save.{elf,json}`,
`pre-quiet-save-full-flash.bin`, `quiet-save-startup{.json,-telemetry.txt}`,
`quiet-save-rollover-test.json`, `quiet-save-rollover-continuation.json` and
their complete serial streams, and `quiet-save-final-journal.bin`.

## Evidence and recovery state

All captures are saved under ignored `build/diagnostics/`:
`reported-crash-latest.json`, `reported-crash-journal.bin`,
`reported-crash-decoded.json`, `reported-crash-retained-ram.bin`,
`reported-crash-preceding-telemetry.json`, `reported-crash-eeprom.bin`,
`reported-crash-eeprom-layout.json` and `reported-crash-eeprom-validation.json`.
The exact application image remains `installed-periodic-telemetry.elf`.

At the end of the initial inspection the board remained in its watchdog shutdown
latch with SWEN observed low. Subsequent recovery, the deliberate reproduction
and installation were performed only after bus-off confirmation, as described
above. Early EEPROM initialization can perform cleanup, which is why the
pre-recovery contents were preserved first.
