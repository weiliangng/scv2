> Superseded for the local-only T4/D2 candidate: see [LOCAL_ONLY_IDENTIFIER.md](LOCAL_ONLY_IDENTIFIER.md). The T3 material below documents the previous combined candidate.

# LT8708 estimator replacement (local candidate, not hardware verified)

The old referee-to-DAC correction has been replaced. The original energy PI,
source arbitration, safety policy, direct mode, SWEN ownership, current/CV
limits and EEPROM maintenance guards remain. No task or task stack was added.

## Power chain and coordinates

Positive capacitor current/power means charging. The independent referee target
over an aligned window is integral(P_limit - Vbus*Iload) dt - delta(E_ref).
The existing four-parameter information learner now fits

    q_adc = Vcap * Icap_signed / Vbus
    P_converter_bus = Vbus * (g_direction*q_adc + b_direction)

from measured ADC current, not nominal DAC current or the local prediction.
Its priors, bounds, energy-rail/uncertainty gates, excitation qualification and
600 ms windows are retained. The first-order reference correction has four
weights; this port does not add the older summary's I^2 loss coefficient.
The complete model has 14 local weights + 4 referee weights, plus knee geometry.

For a requested signed bus current, invert q=(Ibus-b)/g, then
Icap_target=abs(q)*Vbus/Vcap, and invert the v5 local model. Old make_map() and
publication of learned A_INP/B_INP/A_INN/B_INN have been removed. Those coefficients
now stay as the calibrated static fallback. Referee map updates retain the PI
tracking adjustment. The fast ISR still owns direction and all physical writes.

Local direction is discharge=0/charge=1; the reference core uses charge=0/
discharge=1. The adapter explicitly translates them. The actual v5 source uses
DAC midpoint 2048 and normalization 1024, unlike the /1000 older text summary.

## Execution and bounded fallback

The existing low-priority USB CLI task waits at most one RTOS tick for input and
services the estimator every 10 ms using the 1 kHz RTOS clock. It runs without
USB connected. There is no additional task and no enlargement of any task stack.
Local fitting is excluded in direct mode, where DAC/MODE ownership can differ; this increments the local swen admission gate. CLI commands and commissioning search can delay this nominal 100 Hz service;
there is no catch-up replay. Gaps over 20 ms reset the local transition/slew
guard and increment missed_ticks. Commissioning remains a synchronous low-
priority search, so 100 Hz is not a hard deadline during those searches.

The fast ISR reads only a short, interrupt-protected float publication. It never
calls the sigmoid, discovery, information update or Cholesky solver. It falls
back when data are older than 30 ms, algorithm!=adaptive, the local model is
unlocked, that leg has fewer than five accepted referee windows, fewer than six
total accepted windows, inputs/inversion are invalid, the requested direction
does not match, or the live ratio differs from the cached ratio by >0.005.
It also stays within the learned ratio hull (+/-0.03), the active low-r floor,
0..4095 DAC, and a 13 A modeled capacitor-current ceiling. Initial learned DAC
authority is bounded to +/-256 counts around the static fallback. Local limiting
joins the existing PI anti-windup gate. Direct mode/UVLO/fault paths bypass it.

Delay history now stores eleven short float-increment blocks instead of twelve
double cumulative snapshots. Long-lived accumulation remains double, avoiding
large-uptime float subtraction. The existing 100 ms reference alignment is
preserved; the supplied text's 40 ms must be measured on the actual pipeline,
not substituted without evidence. Source or calibration changes flush pending
history so no regression window spans incompatible epochs.

## Fit, precision and stack

MinSizeRel uses GNU size optimization (-Oz), LTO and the original -O2 settings
for the latency-critical ISR/energy helper. Assembly-only fault and PendSV
targets are explicitly retained. Final link temporaries/.su files are kept in
build/MinSizeRel for review. The original task allocations are unchanged:
CLI 6144 B, control 1536 B, telemetry 2688 B, plus the original remaining tasks.

The double-precision fitting matrices/Cholesky are retained. Two 84-double
temporary bin-metadata arrays have been replaced by recomputation of the same
expressions. Only exp() inside sigmoid uses expf() now; the supplied real-session
and synthetic C/Python parity suites pass with their original checks/tolerances.
No fast-math option or weakened numerical test is used.

Final SRAM/flash occupancy and the final LTO stack sums are recorded in the
validation report. They are linker/static evidence, not hardware watermarks.
CPU load and worst-case IRQ/service timing still require the target board.
L1 exposes maximum local-service cycles, missed intervals and sample time;
existing T3 fields retain ADC ISR cycle measurements. The service maximum excludes
deferred EEPROM writes. Low priority prevents a search from blocking the existing
above-normal control task or normal telemetry/watchdog supervisor by scheduling.

## Persistence and migration

The new combined LTA3 checkpoint uses two alternating 48-word slots at virtual
addresses 32..127, within the existing 128-variable EEPROM emulation. It stores
the v5 CRC calibration, four reference weights, calibration fingerprint,
generation and outer CRC, with a final commit marker. No flash region, EEPROM
capacity, crash journal or hardware option byte layout changed.

ADP1 records are not imported: their constants include local DAC error and would
double-correct the new input coordinates. Cold start uses static fallback and PI.
Combined local/reference calibration restores only with matching ADC/DAC base
calibration and valid CRCs. New referee information/windows start fresh after
boot. Saving stays deferred until the existing quiet-load/SWEN-off/energy/UVLO
guards permit an EEPROM transaction. The low-priority owner saves the local
model and a coherent reference-weight snapshot. Interrupted writes leave the
previous slot usable. learn save saves the combined model; dashboard JSON map
files contain only the reference correction and are guarded against old/new
power-model interchange, not complete backups of local knee geometry.

## T3 and L1 wire protocol

T1 and T2 remain unchanged and accepted by the dashboard. New firmware emits
T3 with the same 93 integer positions as T2, but gain/offset fields now mean
measured capacitor power -> effective bus power. learn_flags bit 10 identifies
this model. The A/B fields mean static fallback calibration. Other fields and
units retain their meanings. T3 is normally about 98 Hz: two 10 ms telemetry
slots per second carry local diagnostics instead. Those slots do not increment
the measurement sequence, so they do not masquerade as transport loss.

L1 snapshots alternate legs every 500 ms (one per leg per second). Each frame
has exactly 50 integers after L1, in this order:

```
controller_ms, direction, status, locked, wall_mask, p1_samples, p2_samples, lock_fail, r1_ppm, r2_ppm, sigma_uA, bias_uA, huber_rate_ppm, solve_rejects, collapse_rejects, r_min_ppm, envelope_count, relock_active, relock_done, relock_count, dac_std_mcount, n_eff_milli, fit_rmse_uA, dbic1_milli, dbic2_milli, r_lock_lo_ppm, r_lock_hi_ppm, y_pred_uA, innovation_uA, huber_weight_ppm, slope_ratio_ppm, dac_ff_mcount, ff_trim_mcount, ff_used, work_max_cycles, missed_ticks, sample_ms, gate_guard, gate_swen, gate_slew, gate_rail, gate_current, gate_cv, theta0_u, theta1_u, theta2_u, theta3_u, theta4_u, theta5_u, theta6_u
```

_ppm values are times 1e6; currents _uA times 1e6 A; DAC values _mcount times
1000 counts; _milli times 1000. theta*_u are coefficient values times 1e6, with
the v5 feature-dependent units. INT32_MIN denotes unavailable/nonfinite data.
Gate counters, FF/trim, missed ticks, sample_ms and maximum cycles describe
the active/global converter service even when the other leg's model is shown.
ff_used means the fast path selected learned feedforward, not proof of SWEN on.
p2_samples includes the original port's initial-lock/import acceptance baseline;
look at increments. Scratchpad p1_samples/dac_std reset when the lock releases
scratch memory; zero after lock does not imply a failed excitation test.

Diagnostics never count as measurement Hz or keep HUD measurements fresh.
L1 is retained in raw ingress recordings; T3 CSV exports explicitly include
power_model_revision. The dashboard's LT8708 debug tab shows all fields and
residual/noise/outlier histories. T1/T2 sources still work, with no invented L1.
The shared Test Lab continues to model the older controller and is explicitly
labelled as such for this candidate. Setup's published bundle is unchanged;
use the matching local candidate images, not the published bundle, for this port.

Wi-Fi requires the accompanying ESP bridge prefix-whitelist update (T3/L1).
It changes no pins, radio policy or network command ownership. Bridge host tests
still verify that network input cannot become a UART control command.

## Reproducible checks

    cmake --preset MinSizeRel
    cmake --build --preset MinSizeRel
    ./simulation/build-lt8708-test.ps1
    python -m unittest simulation.test_lt8708_integration -v

Dashboard: install its existing requirements-build.txt against the sibling scv2
checkout, run --self-test, tests/, the offscreen UI smoke test, package build and
packaged --self-test. No source/binary was committed, published or flashed.

## Board validation still needed

Use a controlled bench and the real wiring/calibration. Exercise a qualified
ratio/DAC sweep in each direction (shared scratchpad commissions sequentially).
Verify Iop positive charge/Ion negative discharge, actual DAC polarity, lock
gates, reference delay, PI transitions, current/CV clamps, stale fallback and
bumpless-enough transfer under the +/-256-count authority limit. Measure actual
ISR/service peaks and CLI/control/MSP stack watermarks before treating this as a
hardware-validated image. Capture the first commissioning cycle and a warm boot.
The supplied one-board traces do not validate another PCB or deep-boost power.
