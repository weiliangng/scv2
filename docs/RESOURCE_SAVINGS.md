# Main resource-only port — 2026-12-14

Flashed build `4BAA8B7A` from the current main checkout. Dashboard source and protocol are unchanged. Changes remain uncommitted.

## Resource result (MinSizeRel)

| Resource | Original main | Candidate | Reclaimed |
|---|---:|---:|---:|
| Static RAM | 31,840 B | 27,680 B | 4,160 B |
| RAM remaining | 928 B | 5,088 B | |
| Application flash | 103,860 B | 103,432 B | 428 B |

RAM remaining is linker headroom, not a measurement of runtime stack availability.

## Changes

- Disable the 1,000-byte CLI command history; retain command parsing and editing.
- Merge the USB transmit pump into the telemetry task, removing its separate 1,024-byte stack and task state. Combined task stack is 2,688 B (formerly telemetry 2,560 B plus separate USB stack).
- Reduce USB endpoint RX staging from 1,024 B to one 64-byte packet; remove unused 1,024-byte TX staging. Retain the 256-byte CLI RX stream and use USB NAK backpressure until a whole packet can be admitted.
- Use bounded integer formatting for T2 instead of snprintf. Fields, order, units and bytes remain compatible. D1 retains its existing bounded formatting.
- Keep T2 at 100 Hz and D1 at 1 Hz. Payload bandwidth is unchanged; no compression or additional telemetry types were introduced. USB servicing uses task notifications and preserves complete record boundaries. Overdue telemetry snapshots are skipped instead of emitted in a catch-up burst.

## Timing and algorithm compatibility

| Item | Main | Candidate | Intended physical timing |
|---|---:|---:|---|
| ADC trigger / TIM2 ARR | 50 kHz / 1919 | 25 kHz / 3839 | ISR period 20 -> 40 us |
| Chassis averaging samples | 100 | 50 | 2 ms retained |
| Capacitor energy block samples | 50 | 25 | 1 ms retained |
| Direction hold ticks | 10 | 5 | 200 us retained |
| LED sample dividers | Original | Halved | Existing blink rates retained |

Nominal sample interval changes to 40 us; simulation and the diagnostic fixture use that shared constant. Production observer integration already uses measured DWT elapsed time. Its existing 100 us invalid-gap threshold is unchanged. Control remains nominally 1 kHz; learner observation history cadence, model parameters, PI gains, calibration persistence, timeouts and interrupt priorities are unchanged.

The original adaptive core, maths, checkpoint implementation, power policy, IO owner, CAN protocol, capacitor monitor and HAL timebase sources are unchanged from main. No experimental HCM estimator, CAN-freshness patch or replacement learner is included. The original learner and PI continue to own their original roles.

Sampling-dependent protection now has 40 us rather than 20 us resolution. Averaging windows retain their duration but contain half as many samples; physical noise rejection is therefore not guaranteed identical.

### Existing HAL timebase discrepancy

Main's TIM1 prescaler rounds down to PSC=94 for SystemCoreClock=95,999,976, making HAL time approximately 1.05% fast. Consequently telemetry reports approximately 24,724–24,752 ADC samples per HAL second. Live TIM2 registers confirm PSC=0, ARR=3839, consistent with nominal 25 kHz hardware triggering. This pre-existing timebase code was deliberately left unchanged; existing HAL-based windows retain its bias.

## Validation

- MinSizeRel configure/build passed; 100 host tests passed, including original learner/PI regressions and communication/timing checks.
- 30,000 randomized 93-field T2 records matched main's snprintf output byte-for-byte, including truncation admission behavior.
- Local flashing script backed up full flash, verified application programming and reset successfully. Crash journal was unchanged; EEPROM emulation appended one zero initialization record.
- Powered passive capture: 6,001 consecutive T2 records over 60.0001 seconds, zero sequence gaps, zero USB-drop increase, zero parser errors and zero current fault bits.
- 60 pipelined help commands (300 input bytes, exceeding the RX stream capacity) produced all 32,040 expected reply bytes; normal editing passed.
- Runtime: no watchdog failures, no control gaps over 2 ms; control mean about 63.5 us, maximum about 112 us. ADC ISR maximum about 11.5 us. Combined telemetry/USB stack minimum unused space was 1,308 B.
- On-board adaptive diagnostic refused execution because its existing UVLO/SWEN guard was unsatisfied; that guard was not bypassed. Host diagnostic/regression tests passed.

These are passive powered checks, with maximum observed load 0.95 W, not loaded converter validation. No automated load test was performed.

The standalone flash helper no longer requires a load/DC-bus-off confirmation, per owner instruction. Firmware startup protections and watchdog latching remain intact. Dashboard files, including its separate programming profile, were not changed. An unrelated existing `.gitignore` change for `Core.zip` was preserved.
