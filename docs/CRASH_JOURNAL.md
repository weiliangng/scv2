# Automatic flash crash journal

Latest firmware also enables the [task stack guard](STACK_GUARD.md), records
boundary failures as reason 4 with a task mask, and increases control-stack RAM
by 256 bytes. That page contains the latest build/resource figures and the
deliberate third journal test entry; the figures and first two tests below
describe the preceding journal-only image.

The STM32 captures watchdog/Cortex-exception evidence in retained SRAM, then
automatically saves it to a dedicated flash journal on the next reset. A PC,
dashboard connection and manual recovery are not required for saving.

Saving runs before HAL initialization, EEPROM initialization, ADC triggers,
control tasks or RTOS startup. This boot owner configures **only SWEN, low**,
then scans/writes the journal. The existing watchdog boot latch still runs
afterward: recording a crash does not permit switching to resume automatically.
The exception handler also starts the independent watchdog if it was not yet
running, so an exception before normal watchdog initialization can reset.

## Strict storage bounds

| Region | Address range | Size |
|---|---|---:|
| Application, including flash initializers | `0x08000000..0x0801CFFF` | 116 KiB |
| Crash journal, physical pages 58 and 59 | `0x0801D000..0x0801DFFF` | 4 KiB |
| Existing EEPROM emulation, pages 60–63 | `0x0801E000..0x0801FFFF` | 8 KiB |

The linker excludes the journal from application space and asserts partition
boundaries. The driver derives addresses from linker symbols and bounds every
read/program/erase to the two pages. Runtime controller/CLI code cannot enable
the boot-only write owner. Learned checkpoints and base calibration keep their
existing EEPROM keys and region.

There are exactly **64 slots of 64 bytes**. Each record contains sequence,
reset flags, a 32-bit firmware build tag, reason, stalled-source mask, tick,
ADC sequence, PC/LR, CFSR/HFSR, core clock, reserved words, CRC32 and a format/
commit marker. CRC and commit occupy the last programmed doubleword.

Records append without erasing until a page rotation. Rotation erases the older
page in one operation, dropping its oldest 32 slots. The newest committed page
is never erased when preparing its replacement. Normal retained history ranges
from 33 to 64 records after filling; interrupted operations can reduce usable
history. It is not an unbounded log or a full RAM/stack dump.

The retained SRAM envelope is now a fixed 60 bytes. It carries event identity,
build tag and retry count as well as the fault, with its own integrity check.
There is no dynamic allocation or additional RTOS task. No journal operation
runs in the 50 kHz control loop or periodic 1 kHz work.

## Interrupted saves and repeated resets

- CRC/commit validation rejects torn or corrupt records. Reads detecting ECC
  failure in the journal are rejected; the NMI handler distinguishes these
  diagnostic reads from the existing EEPROM handler.
- An apparently blank doubleword with previously programmed ECC is skipped if
  the first program operation fails while it still reads blank.
- Retained sequence/metadata are established before programming. If a commit
  succeeded but reset interrupted its acknowledgement, retry recognizes the
  identical committed event and performs no additional writes.
- A successful save marks the retained envelope acknowledged. Repeated resets
  in the watchdog boot latch do not append duplicate records or rotate pages.
- Save failures are limited to three boot attempts per retained incident. Each
  append has a bounded page/slot search. Exhaustion leaves the RAM report
  available; a newly captured incident starts its own retry allowance.
- A fault while saving preserves the pending incident and its retry counter.

The early driver uses the reset clock/DWT for bounded busy polling and reloads
the IWDG around operations while outputs remain disabled. It does not depend on
the RTOS or HAL millisecond tick. Flash erases/programs can stall this single-bank
MCU, which is why they occur before control starts, never during switching.

Once committed, reports survive resets and power removal. If supply disappears
before the reset/save completes, the pending SRAM record can still be lost.
Severe faults preventing SRAM capture, watchdog reset or executable boot code
can also prevent a useful report. A hardware watchdog reset without a valid
RAM record produces reason 3 with limited context. Early HAL error loops before
watchdog initialization are not Cortex exceptions and are not instrumented by
this change. Repeated crashes/erasures still consume finite flash endurance;
the bounded journal limits storage, not the number of possible lifetime crashes.

## Readout

Use the dashboard **USB CLI** tab or another USB terminal:

```text
diag runtime
diag crashes
```

`diag runtime` shows current build tag, valid/invalid/empty slot counts, latest
sequence and this boot's save result. Results: 0 saved, 1 already saved,
2 I/O/verification failure, 3 sequence conflict, 4 no save attempted,
5 retry limit exhausted. Attempts reports the current retained envelope's
counter; a recovered/cleared envelope reports zero.

`diag crashes` prints a CSV header and all valid entries, newest first, without
writing/erasing flash. Reason 1 is application progress/refresh failure, 2 a
Cortex exception, 3 a hardware watchdog reset without earlier context. Mask
bits 0/1/2 mean telemetry/control/ADC. PC/LR are populated for exception frames
when the stack address is valid. A software-pended exception may have CFSR zero.
There is deliberately no runtime erase/clear command.

The build tag is the first 32-bit little-endian word of the ELF GNU SHA-1
build-id. Match it to the correct ELF before interpreting PC/LR; an old record
need not match the currently running image. A 32-bit tag is a lookup aid, not a
collision-proof identity. Flashing only application sectors preserves reports;
mass erase or explicitly erasing pages 58/59 removes them.

## Validation on 8 December 2026

The final image was programmed/verified with bus about 0.17 V, UVLO active and
SWEN off. It uses **100,724/118,784 application-flash bytes**, leaving **18,060
bytes**, plus the separate 4 KiB journal and 8 KiB EEPROM reservations. RAM link
allocation, including linker heap/stack reservations, is **30,864/32,768 bytes**.

All **71 host controller tests** pass, including 11 journal/boot tests executing
the actual C implementation: every doubleword interruption with torn prefixes,
CRC/commit/ECC rejection, hidden programmed ECC, partial page erases, bounded
rotation, sequence wrap, lost commit acknowledgement, three-attempt limit,
cold-SRAM simulation and duplicate-free watchdog boot loops.

Two deliberate hardware tests were performed under UVLO, not under load:

1. Stopping TIM2 ADC triggering caused the supervisor to detect stalled ADC
   progress. **Sequence 1, reason 1, mask 4** was read directly from flash before
   recovery. Its CRC was valid, and later reads during repeated watchdog-latched
   resets were byte-for-byte identical. SWEN read low. The build tag was
   `0x3E16E89B`; that ELF is retained locally.
2. After the final image update (which preserved sequence 1), a software-pended
   UsageFault exercised the real exception handler. **Sequence 2, reason 2**
   was saved before recovery, with build tag `0xF5590F0D`, PC `0x08008066` and LR
   `0x08008CA9`. The PC maps to the interrupted `prvIdleTask`; this was an
   injected exception, not evidence of a defect there. CFSR/HFSR were zero as
   expected for a software-pended test. CubeProgrammer reported failure to verify
   the fault-triggering register write as the target reset; the committed flash
   record independently confirmed that the exception ran.

Both records remain after subsequent software resets, including after the RAM
report cleared. A physical power-cycle and physical interruption midway through
flash programming/erase were not performed; those interruptions are modeled by
the host tests. The installed numerical learner fixtures also passed, and
checkpoint 12's map and 294 accepted observations stayed unchanged. The two
current journal entries are the deliberate tests above, not unexplained crashes.

Local evidence: `build/diagnostics/automatic-journal-test.json`, journal `.bin`
snapshots, `journal-final-board-state.json`, `installed-journal-image.json`,
`installed-journal.elf`, and `journal-3e16e89b.elf` (all ignored build artifacts).
The pre-install full flash backup is `pre-journal-flash.bin` in that directory.

For host reproduction, run `simulation/build-crash-journal-test.ps1`, then
`python -m unittest discover -s simulation -p test_crash_journal.py`.
The firmware build uses the project's MinSizeRel preset.

Hardware reference: [ST RM0440, category-2 flash](https://www.st.com/resource/en/reference_manual/dm00355726.pdf).
