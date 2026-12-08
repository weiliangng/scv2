# STM32 adaptive controller validation

The latest installed firmware adds the [automatic flash crash journal](CRASH_JOURNAL.md),
validated with deliberate watchdog and exception events under UVLO. Its current
flash/RAM figures supersede earlier diagnostic-image measurements below.

**Latest update:** see [8 December runtime checks](RUNTIME_DIAGNOSTICS_2026-12-08.md)
for the currently installed diagnostic image, trained checkpoint 12, control-task
priority correction and unresolved initiating cause of a USB-disappearance event.
The initial programming and generation-4 fixture below are historical results.

The MinSizeRel firmware with the C PI/weighted learner is programmed and
verified on the connected STM32G43x/G44x. Bus power stayed down (approximately
0.16 V), UVLO stayed active and SWEN stayed off. Capacitor voltage was about
18.8 V. No bus-powered switching, loaded robot run or second-node CAN test was
performed. Adaptive is the default algorithm in the installed firmware.

## Host and simulator checks

- 60 SCV2 tests pass: numerical kernels, native/reference PI/fit comparison,
  startup 50 W, last-budget-minus-5 W holdover, frozen learned map/integral,
  bumpless recovery including energy rails, explicit disable and bus-down.
- CRC dual-slot checkpoint tests cover interruption before each of 40 writes,
  retention of the old valid slot, nonidentity roundtrip and seed mismatch.
- The simulator defaults to the same HAL-free C PI and weighted learner as the
  MCU. Plant, fast ISR, packet timing and hardware wrappers remain models.
- 48 dashboard tests pass, including old T1/new T2/wireless parsing, reported map,
  checkpoint state, held-budget HUD/graphs and measurement export fields.
- Actual Lab controls completed the 210 s online/frozen comparison: both 21,000-row
  trajectories match CLI results, full-rate buffer metrics match the audit, and
  exported plots/data match the displayed run. The UI and 1280/1360 layouts were
  rendered and inspected.
- The packaged EXE runs native C learning through its controller IPC entrypoint:
  a 5 s fixture returned 500 rows, seven accepted charge windows and a nonzero
  learned offset. Source/packaged self-tests and headless startup pass.

## On-board result

`diag adaptive` runs isolated synthetic fixtures without publishing their map.
The final image passed 120 complete weighted-learner observations and 64
information/solve/inverse fixtures. These are numerical tests, not measurements
of the real converter's gain/offset.

| Quantity | Final diagnostic result |
|---|---:|
| SystemCoreClock | 95,999,976 Hz |
| Complete C learner state | 312 bytes |
| Complete learner fixture, largest sampled wall-cycle interval | 39,560 cycles (412 us) |
| Information/solve/inverse min / mean / max | 9,766 / 10,023 / 15,338 cycles |
| Isolated on-state observer arithmetic min / mean / max | 88 / 245 / 3,499 cycles |
| CLI / slow-task stack unused minimum in UVLO | 4,656 / 584 bytes |
| ADC ISR observed maximum in final UVLO status | 951 cycles |
| Static RAM used / device RAM | 30,688 / 32,768 bytes |
| Application flash / region | 95,840 / 122,880 bytes |
| Slow-task / CLI / telemetry stack allocation | 320 / 1536 / 640 words |

IRQs and other tasks remain enabled. A prior diagnostic invocation saw 253,063
wall cycles for a learner call due to scheduling/preemption; these sampled
numbers are not WCET guarantees. The synthetic observer runs in the CLI context
and excludes ADC/register/ISR call overhead. The inactive operational ISR was
measured under UVLO; a loaded on-state ISR still needs hardware timing checks.
The solver compiler frame is 144 bytes and the learner observation frame 288
bytes. Observer history uses 1152 fixed bytes (12 cumulative double snapshots).
No dynamic allocation is used in the controller.

## EEPROM/reboot result

A pre-change NVM backup is saved under `build/diagnostics/`. Under UVLO/SWEN-off,
`learn set 1.02 0.1 0.98 -0.1`, followed by `learn save`, committed a nonidentity
map. After software reset the same map and checkpoint generation were restored,
with the boot-restored flag set. The initial identity map was then staged,
saved, rebooted and verified again. It remains the applied map, generation 4.
The subsequent final firmware reflash preserved that checkpoint.

The ordinary base-calibration keys are separate from learned slots; the new
checkpoint format includes its own CRC, generation and commit marker. The last
committed evidence survives reboots, while the latest unsaved RAM observations
can be lost if power disappears before an eligible save window.

`simulation/board_adaptive_diagnostic.py --port COM4 --persistence-test` reproduces
the reversible map fixture on an **untrained**, UVLO/SWEN-off board; it refuses
trained evidence rather than discard it. Omit `--persistence-test` for status,
isolated math/observer checks and telemetry capture without changing the map.

166 consecutive T2 records were decoded with all 93 fields, zero sequence gaps
and zero USB drops. The dashboard Board calibration view rendered those actual
records at 1280x800, and measurement CSV retained all 24 extension fields. It
showed restored identity gains, saved generation 4, link unavailable and SWEN off.
The ESP bridge input filter accepts T2 and its source build passes; no ESP was
flashed. Older T1-only bridge firmware needs updating for wireless T2.

Raw diagnostics, checkpoint/reboot responses, final ELF, flash/NVM backups and
telemetry capture are in ignored `build/diagnostics/`. The original full flash
backup remains `build/diagnostics/original-flash.bin`.

## Full-rate energy audit

The final C-backend audit covers 27 waveforms plus the 210 s retention sequence,
checking ideal and referee energy at every 100 us physics step. **22/28 stay
strictly above zero.** Startup reversals have a minimum of **14.7551 J**.
Healthy-link energy-only and combined packet-dropout waveforms both pass, with
20.1854 J minima. The deliberate electrical CAN-down waveform follows shutdown
and depletes, as requested.

The five other failing cases are continuous motion, broadband, low capacitor,
empty capacitor and retention. Their first depletion states show current/storage
limits or capacitor-voltage lockout, rather than packet-loss shutdown. Retention
first depletes at 149.0063 s, with fresh feedback, 269.44 W load, 105.11 W source
and 10.955 V capacitor voltage. About 164 W converter assistance is then
insufficient to keep source draw within the 80 W budget. Calibration cannot
supply unavailable power. Results are in
`simulation/results/holdover_final/audit.json`; no plot floor hides zeros.

The one-minute calibration map error on the evaluator's +/-2..8 A grid was
0.01123 A RMS; after subsequent waveforms it was 0.00529 A. Largest parameter
excursions after calibration were 0.001813 in gain and 0.01501 A in offset.
These are injected-plant simulation results, not a physical calibration claim.
