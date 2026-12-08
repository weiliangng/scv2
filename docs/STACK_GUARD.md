# Task stack boundary guard

The later [telemetry scheduling update](TELEMETRY_TIMING.md) preserves this guard
and control-stack size, with updated build/resource figures. Its pre-flash
inspection also measured the predicted 508-byte margin after a powered run.

The installed firmware enables `configCHECK_FOR_STACK_OVERFLOW=2` and increases
the control stack from 320 to 384 words: **1,280 to 1,536 bytes**. This adds
256 bytes of RAM reserve without changing controller algorithms or adding tasks.

## What is checked

In this repository's FreeRTOS V10.3.1 Cortex-M4F port, each context switch checks
four `0xA5A5A5A5` words at the bottom of the outgoing task's downward-growing
stack. These 16 bytes were already filled by task creation. If any word differs,
the kernel calls `vApplicationStackOverflowHook` before selecting another task.
The compiled kernel was inspected to confirm the call and comparisons.

This is a boundary-damage detector, not memory protection or a guarantee that
overflow is caught before it causes damage. This version's downward-stack
method-2 macro specifically checks the canaries; it does not also perform the
separate method-1 stack-pointer comparison. A stack pointer can jump past the
marker, arbitrary writes can damage it, or a fault can occur before checking.
The main/interrupt MSP stack has no equivalent guard in this change.

## Failure path

The hook runs on MSP in PendSV on this port, rather than the affected task's PSP.
It masks interrupts, atomically forces SWEN low, sets the existing watchdog-failed
interlock, ensures IWDG is running, records reason 4 in retained RAM, and waits
for the independent watchdog reset. It does not print, allocate, block on queues,
invoke RTOS APIs, write flash or attempt to continue the affected task.

Task identity is determined by comparing the supplied handle against fixed
static control-block addresses. The supplied task name and TCB are not
dereferenced by the hook because they may be damaged. Unknown identity is
recorded as mask zero. The kernel must still be able to reach the hook; severe
TCB corruption can instead take the existing exception/watchdog path.

Early boot saves the retained record to the existing flash journal with SWEN
low, then retains the watchdog shutdown latch. Manual recovery is still required
before the application can run again. Repeated watchdog-latched resets do not
append duplicates. The journal layout, retention policy and EEPROM region are
unchanged; see [crash journal](CRASH_JOURNAL.md).

For **reason 4 only**, the existing `stalled_mask` CSV column means the affected
task: `0x01` default/watchdog, `0x02` USB TX, `0x04` telemetry, `0x08` control,
`0x10` CLI, `0x20` UART RX, `0x40` idle, zero unknown. The reason-1 watchdog
progress mask still has its original interpretation. PC/LR remain zero for
reason 4; the hook identifies boundary damage, not the instruction that caused it.

`diag runtime` reports guard method, control-stack allocation and, for a latest
reason-4 report, the decoded task name. `diag crashes` reads the stored CSV.
The T1/T2 telemetry field order and flash journal record size did not change.

## Validation on 8 December 2026

- **74 host tests pass**, including 14 journal/guard tests. The guard fixture
  executes the actual vendor macro and application hook, tests each of four
  boundary words for all seven task identities, checks intact markers, and
  supplies an unreadable name to verify the hook does not dereference it.
  It verifies IRQ masking, SWEN-off/interlock/watchdog actions, no flash write
  from the hook, and journal persistence through simulated reset/cold SRAM.
- The final MinSizeRel image was programmed and verified with DC bus about
  0.18 V, UVLO active and SWEN low. Build tag is **`0x02A0FC57`**.
- Under UVLO, a deliberate 32-bit write damaged only a control-stack canary
  word at `0x20003FD8`. The real scheduler detected it and the automatic reset/
  boot-save path produced **sequence 3, reason 4, mask `0x08`**. The flash CRC
  and entry were checked before manual recovery; SWEN read low. No actual
  out-of-bounds stack growth was induced.
- After recovery, `diag runtime` decoded **control**, and the checkpoint-19
  map, 588 accepted observations and both previous journal entries remained
  intact. The isolated on-board learner/numerical fixtures also passed.
  The third journal entry is this intentional guard test, not a spontaneous
  overflow of the larger stack.
- RAM link allocation is **31,120/32,768 bytes**, leaving **1,648 bytes** beyond
  the existing linker reservations. Application flash is **101,244/118,784
  bytes**, leaving **17,540 bytes**, plus the separate journal/EEPROM regions.
- Initial UVLO control-stack unused minimum is **916 bytes**. The prior loaded
  run had 252 bytes remaining with the smaller allocation; equivalent stack
  use would leave about 508 bytes now. That loaded workload has not been
  repeated on this image. Sampled margins are not a worst-case guarantee.

The added recurring work is four boundary-word comparisons per task switch;
no extra work was inserted in the 50 kHz control ISR. Its total CPU cost and
worst-case timing have not been separately benchmarked.

Local evidence is in ignored `build/diagnostics/`: `pre-stack-guard-flash.bin`,
`installed-stack-guard-image.json`, `installed-stack-guard.elf`,
`stack-guard-injection.json`, `stack-guard-journal-before-recovery.bin`,
`stack-guard-hardware-test.json`, and `stack-guard-final-state.json`.
The shared host controller DLL/hash manifest was rebuilt after the stack-size
header change. No dashboard executable was rebuilt.

Reference: [FreeRTOS stack checking](https://www.freertos.org/Documentation/02-Kernel/02-Kernel-features/09-Memory-management/02-Stack-usage-and-stack-overflow-checking).
