# Historical experiment notes

Superseded by ../README.md and docs/ADAPTIVE_CONTROL_INTEGRATION.md.
The 30 J threshold gate, separate continuous activation option, UI instructions
and numeric validation below describe earlier experiments, not the current model.

# SCV2 control and online calibration simulation

## One-minute startup reversals

Select `startup_reversals` (dashboard: **60 s startup: accelerate, brake, reverse / both noise**) for the proposed startup drive. `continuous_motion` is the older, simpler alternating-power stress profile. The new case repeats six forward/back cycles in 60 s. Each five-second leg requests:

| Leg time | Phase | Electrical demand target |
|---|---|---:|
| 0-1.4 s | Accelerate to speed | 300 W |
| 1.4-2.2 s | Cruise | 120 W forward / 160 W backward |
| 2.2-4.0 s | Regenerative braking | -100 W |
| 4.0-5.0 s | Stopped | 25 W |

These targets pass through the existing 10 Hz filter and 2000 W/s slew limiter. Independent physical and measurement noise are each enabled up to 50 W, 100-1000 Hz, throughout the run, including stopped phases. This is a prescribed electrical demand surrogate, not a speed/torque model: backward acceleration consumes positive power, while braking supplies negative power. Cruise differences provide two assumed steady-load levels. CSV columns `motion_phase` (1/2/3/4 above) and `motion_direction` (intended leg +1/-1, not measured speed) annotate the schedule and do not affect controller inputs.

The case retains the 5 F plant, starts Vcap at 20 V and referee buffer at 30 J, and places dropouts outside the 60 s run. Energy depletion is recorded without stopping the run; no HP damage model is implemented. There is no relaxation of the 0.6 s learning window, saturation/clipping rejection, or threshold/burst policy. A minute of movement is not a guarantee of calibration; inspect accepted windows and parameter trajectories.

```powershell
python simulation/matrix.py --cases startup_reversals --modes pi adaptive --save-traces --output simulation/results/startup_reversals
python simulation/matrix.py --cases startup_reversals --modes adaptive --overrides simulation/continuous_activation.json --save-traces --output simulation/results/startup_reversals_continuous
python simulation/startup_diagnostics.py
python simulation/startup_report.py
```

The second run is an explicitly labeled continuous-policy comparison, not a change to the default controller. `startup_diagnostics.py` adds read-only rejection counters while repeating the default adaptive run. All plots are generated after simulations finish. The report keeps failed/no-learning outcomes visible.

A reproducible **synthetic averaged electrical model**, grounded in the current SCV2 firmware and the dashboard's telemetry contract. Nothing here changes firmware, saved calibration, or dashboard code. There is no serial/hardware connection. This is an experiment harness, not a validated board model or a firmware-ready controller.

The prototype evaluates the revised approach discussed alongside `OL.pdf`: keep the fast command algebra, seed from the existing affine calibration, and learn a bounded residual slowly. It does **not** implement the PDF's proposed spline or claim its stability arguments are proven.

## Run

From the SCV2 repository root (Python 3.10+):

```powershell
python -m pip install -r simulation/requirements.txt
python -m unittest discover -s simulation -v
python simulation/run.py --output simulation/results/default
python simulation/suite.py
```

## Applied-DAC weighted learner experiment

Set `learning_observer:"weighted"` in simulator JSON, or select a load case in
Test Lab and click **Applied DAC learner**. The existing strict observer remains
the default (`"strict"`) for comparison. Both use the same fast path and
threshold/burst policy. Physical firmware is unchanged.

The weighted observer uses the DAC code actually applied, latched DIR and SWEN.
While SWEN is on it accumulates, separately for each direction,
`U[d]=integral(Vbus*u_DAC)` and `W[d]=integral(Vbus)`. Off-time contributes zero
commanded converter transfer, but its load/budget energy remains in the same
observation. With aligned, non-railed referee endpoints:

```
y = integral(Pbudget - Vbus*Iload_measured) - delta(Eref)
y = g_charge*U_charge + b_charge*W_charge
  + g_discharge*U_discharge + b_discharge*W_discharge
```

Mixed DIR and brief off-time therefore do not automatically discard the whole
window. The fit uses applied DAC after software clamping, not requested current.
It never receives actual input current, hidden hardware-limiting flags, injected
gains/offsets, or ideal buffer energy. Those values are available only to the
plant and post-run evaluator.

Each observation is weighted by inverse estimated energy-error variance:
endpoint quantization, an assumed correlated measurement-noise integral,
estimated delay uncertainty, switching-edge uncertainty, and proximity to
current/zero-crossing/voltage limits. A software current clamp is not itself a
hard rejection. Possible analog limiting is assigned uncertainty using measured
Vbus/Vcap, the applied command and a configurable current margin. These are
heuristic uncertainty estimates, not certified physical bounds. Unknown power
input, ADC rails and railed/missing referee readings remain hard boundaries;
unknown intervals are never silently deleted from an endpoint energy balance.

The fit retains a bounded-size, non-forgetting 4x4 information matrix and RHS.
Gains remain fixed until accepted command means have sufficient spread; optional
gain fitting still requires `learn_gain:true`. Updates retain the existing gain,
offset and per-update bounds. Pure idle adds no information and causes no
forgetting. This favors retention of static component calibration; genuine
long-term hardware drift will adapt more slowly as evidence accumulates.

`observer_*` settings in `Config` are independent uncertainty assumptions, not
reads of the simulator's hidden noise realization or plant parameters. Defaults
include 20 W assumed sensor RMS, 2 ms noise correlation, 2 ms delay uncertainty,
200 us switching uncertainty, and a 1 A current-margin estimate. The 0.6 s
window is retained. `observer_max_sigma_A` and `observer_min_on_s` reject poorly
informative windows. Inverse-variance weights are not a confidence guarantee.

Saved weighted controller state includes its information matrix, RHS,
excitation statistics and counters. Reloading retains that evidence and clears
only the in-progress time anchor; a fresh aligned observation is required.
Copying only gain/offset coefficients is not equivalent to retaining learning
confidence. The dashboard remains a passive state transport and viewer.

Run the continuous calibration-and-retention validation:

```powershell
python simulation/validate_weighted.py --seed 7
python simulation/validate_weighted.py --seed 7 --freeze
python simulation/validate_weighted.py --seed 17
python simulation/validate_weighted.py --seed 7 --larger-tolerance
python simulation/weighted_report.py
```

Each run is one 210 s simulation: 60 s startup calibration, 40 s mostly idle,
15 s near-budget demand, 20 s random motion, 20 s accelerate/brake, 15 s full-noise
idle, 10 s energy dropout, 10 s combined dropout, then 20 s return to calibration
motion. Plant, PI, switching and learner state continue across stages. Plant
intrinsics remain constant; noise/load patterns change. Stage boundaries retain
the 2000 W/s envelope slew. The frozen comparator has identical calibration and
exogenous signals but stops parameter updates at 60 s; it keeps PI active.

The larger-tolerance stress uses gains 1.12/0.88 and offsets +0.8/-0.7 A; nominal
runs use 1.06/0.94 and +0.45/-0.35 A. Evaluation reports parameter displacement,
affine-map RMS error over +/-2..8 A, learning coverage and overall energy error.
Truth is used only in that evaluator. The 26-case short catalog sweep checks
execution, not convergence. Timing/reference bias and sensor-calibration bias
remain potential sources of effective-map bias, and need separate hardware
validation. No 50 kHz ISR implementation or cycle-budget claim is made here.

Open `simulation/results/index.html` after running the suite; the usual robot profile is `simulation/results/idle_spikes/report.html`. Each scenario contains a PNG/SVG comparison, full 100 Hz CSVs, learning-event CSV, config, metrics, and source hashes. `results/` is ignored by git. `run.py --help` lists overrides, including `--dt 0.00002` for a short run at the nominal 50 kHz fast-loop interval. The default 1 ms electrical step is for long exploratory runs; it cannot resolve the 200 us direction guard. The suite also writes a short, noise-free 1 ms versus 20 us comparison. That comparison is a discretization check, not evidence of hardware fidelity.

## Context and signal ownership

| Quantity | Repository meaning | Use in this model |
|---|---|---|
| Vbus, Vcap | Local ADC voltages with affine calibration | Fast path, current limits, voltage locks; Vbus may have injected sensor gain error |
| Iload | Local chassis/load current from differential ADC | Immediate load cancellation; injected gain/offset and quantization are possible |
| IMONOP / IMONON | **Capacitor-side** current monitors | Synthetic ADCs and the firmware's selection rule for T1/cap energy; not an independent input-power reference |
| Iconv | Computed input-side current command, not measured input current | Fast-path output; must not be treated as plant truth |
| Pbudget | Fresh external power allowance | 80 W scenario input; independently available during the default energy-only outage |
| Eref | External referee buffer energy | Delayed, quantized 0–60 J feedback; unavailable during configured dropouts |
| Pset | Policy output including margins/PI correction | Drives the existing `Pset / Vbus - Iload` computation |
| DIR, SWEN, DAC1 | Actuator direction, enable, affine DAC code | Explicit state, dwell times, limits and DAC truncation |
| Integrated cap energy | Local integral of Vcap × selected Iout, with the 23 V / 5 F re-anchor | Exported separately; never substituted for referee energy |
| Runtime Vcap limit | Firmware health monitor can lower this | Fixed 26.3 V here; health derating and NVM are outside this model |
| Actual input power, actual buffer, injected errors | Not directly available to the controller | Hidden plant and scoring only; never estimator inputs |

Firmware references: [fast ISR](../Core/Src/stm32g4xx_it.c), [policy owner](../Core/Src/scap_io_owner.c), [constants](../Core/Inc/app_constants.h), [default calibration](../Core/Src/app_constants.c), [capacitor monitor](../Core/Src/capacitor_monitor.c), and [referee UART](../Core/Src/referee_uart.c). Dashboard references: `../../scv2-dashboard/src/scv2_dashboard.py` and `../../scv2-dashboard/docs/PROTOCOL.md`.

The model reads numeric firmware defaults on every run and records hashes. It ports the external UART branch of the resolver: 300 ms freshness; charge/discharge continuous margins (+10/-20 W and -10/+20 W); 25/30 W burst entry/exit; ±50 W burst transfer; 10/20/50/60 J burst thresholds; voltage hysteresis; 50/1 ms SWEN dwell; and current/DAC/direction limiting. The nominal 100-sample fast chassis average is represented by a 2 ms moving average at the selected step.

This is Python code cross-checked against source equations/state transitions, **not execution of the C binary**. CAN priority and sentinel 777, manual/direct modes, pushbuttons, watchdog behavior, ADC scheduling, ISR timing, transport queues, and capacitor health derating are not reproduced. Fault/UVLO support is simplified; this suite does not validate those hardware protections. Default calibration is read from source, not a particular board's EEPROM.

## Three controllers on the same inputs

1. `legacy`: existing external-UART hysteresis and burst policy, with fixed calibration.
2. `pi`: proposed energy PI outer loop with fixed calibration, now gated at the target with a low-power burst branch. `activation_policy:"continuous"` restores the previous continuous-PI experiment.
3. `adaptive`: the same PI plus integrated energy identification. It starts at exactly the existing calibration. Changes are computed outside the fast path and folded into its existing coefficients.

The PI uses `error = received_energy - target` and adds a bounded power trim to Pbudget. A positive error requests more source power to consume excess buffer. The PI integral is transient controller state; it is **not learned calibration**.

The default learner estimates only two effective current offsets: one per direction. Optional `--learn-gain` enables two gains, gated on variation of accepted window-mean commands. A steady idle point cannot identify both a gain and offset independently. No gain update occurs without sufficient spread; an unseen direction stays at its seed. Window counts and recent command ranges are reported, rather than claiming confidence from the number of ISR samples.

## Identification model and unchanged fast algebra

Let `u = (DAC - A0[d]) / B0[d]` denote the actually applied DAC in nominal current units. The assumed forward actuator model in direction d is:

```
Iinput = g[d] * u + b[d]
```

The hypothesized referee dynamics, away from its clipping rails, give an integrated observation:

```
y = integral(Pbudget - Vbus * Iload_measured) - (Eend - Estart)
y = g[d] * integral(Vbus * u) + b[d] * integral(Vbus)
```

Measured chassis load is integrated, so a changing load is accounted for explicitly. An energy slope alone would confound load changes with calibration. Accepted windows contain one direction only; switching, disabled operation, known limits, voltage-lock proximity, and reported clipped energy reject learning. Default windows are 0.6 s, with 100 ms referee updates and 1 J quantization. At 24 V, 1 J endpoint-difference uncertainty over 0.6 s is about 0.069 A: the 50 kHz local sample count does not remove this reference quantization.

Offset updates use a normalized residual, a 0.05 A per-window step limit, and ±1.5 A projection. Optional slopes use a 32-window centered regression, at least six windows and 0.6 A standard deviation, with small bounded steps and gains in [0.8, 1.2]. These bounds are experiment settings, not proven safe tolerance bounds. Regression windows are contiguous and can be correlated; they are not independent confidence samples.

The inverse map is folded into existing coefficients:

```
Anew[d] = A0[d] - B0[d] * b[d] / g[d]
Bnew[d] = B0[d] / g[d]

Icommand = Pset / Vbus - Iload        # unchanged form
DAC = Anew[d] + Bnew[d] * Icommand    # unchanged form
```

At initialization `g = 1, b = 0`, so Anew/Bnew equal the firmware defaults exactly. The prototype transfers the correction into PI state at an update to preserve the current operating point before integer quantization, unless the PI bound prevents the transfer. It does not continuously add another learner calculation to the ISR. A future firmware implementation still needs atomic coefficient publication and cycle-budget checks; those are not implemented here. The Python history stores physics-step snapshots for experimentation. Do not copy that allocation strategy to the STM32: a bounded slow-task history of cumulative integrals and a small per-direction window ring would be the implementation to assess. Sampling/aliasing error from a slow-task observer must be measured before claiming the ISR can remain entirely untouched.

The simulated actuator also supports gain errors, curvature, lag and physical limits. Load-sensor error and bus-voltage error are separate parameters. The learner estimates an **effective map relative to these measurements**, not the unique physical resistor/ADC/actuator errors. In particular, load-sensor offset can be absorbed into actuator offset; load-sensor gain error cannot generally be removed by one actuator offset across all loads.

## Dropouts, idle time and failure boundaries

The controller sees arrival time only, then aligns local cumulative integrals using a configurable assumed delay. The simulator knows the true delay but does not expose generation timestamps to the learner. Delay/jitter mismatch is deliberately tested. This is not an automatic delay estimator.

After 300 ms without energy feedback, both proposed controllers freeze learning and discard the in-progress window. PI feedback integration stops. If the power allowance is still trustworthy, the command uses the retained map and `Pbudget - 5 W`, recomputing load cancellation from local ADCs. Recovery waits for a new complete learning window; it does not fit a window across the missing interval. PI state is reconciled to the retained trim on recovery, subject to its bounds.

If power allowance is also lost, the candidate requests SWEN off under the existing dwell rules. This is a separate scenario. Neither disabling the converter nor a guessed 5 W margin guarantees compliance with the referee limit: a large chassis load, empty capacitor, current limit, or under-compensated actuator can defeat it. The assumed source can supply the requested power; the model does not simulate bus collapse. Firmware deployment needs a stated uncertainty envelope and a robot-side load-reduction action when available energy/power is insufficient. This harness makes such failures visible instead of asserting safety from stale buffer values.

Idle time is not counted as useful independent training data. Unobserved discharge coefficients remain seeded, and slope learning requires excitation. At full capacitor voltage, actuation is restricted; reported buffer clipping and disabled intervals stop learning. The algorithm does not inject deliberate training pulses. A capacitor-side energy estimate is not an independent replacement for the missing referee reference.

## Scenarios and plant assumptions

| File | What it probes |
|---|---|
| `idle_spikes.json` | Mostly 25 W idle, 3 s at 220 W and 1 s at 110 W every 25 s; energy dropout at 70–72 s; 5 F capacitor; +0.45/-0.35 A actuator offsets |
| `identification.json` | Deliberately varied load with 50 F synthetic storage and gain errors; tests whether four parameters become observable. This is not the normal idle robot. |
| `model_mismatch.json` | Sensor errors, actuator curvature/gain, 180 ms delay and jitter versus a 100 ms assumed delay; shows sensitivity to incorrect assumptions |
| `both_inputs_lost.json` | Power and energy become unavailable during a load spike; shutdown cannot enforce a chassis power limit |
| `empty_capacitor.json` | Starts at 5.27 V with an immediate 220 W load and energy loss at 0.5?7 s; storage cannot support demand |

All omitted settings are in `Config` in `model.py`; every result saves the expanded config. Referee period, delay and bucket dynamics are hypotheses, not inferred from the UART parser. The electrical plant is an averaged bidirectional current source with an assumed 150 us first-order response, 95% efficiency, 5 F nominal storage, and hard current/voltage boundaries. No switching ripple, analog inner-loop instability, temperature, leakage, thermal behavior, wiring resistance, or source impedance is modeled. Parameters are adjustable for measurements later.

The 100 Hz CSV/plot is a sampled view; integration and scores run every physics step. Excess-input energy is `integral(max(Psource-Pbudget,0))`, not a competition penalty score. Tracking RMSE excludes disabled and physically saturated samples, so it must be read alongside buffer depletion and accepted-window coverage. The existing policy aims at hysteresis bands, while PI targets 30 J; target RMSE is therefore not an objective-neutral ranking. A better fit does not automatically mean better buffer control. Single-seed figures have no statistical confidence bands.

## Dashboard compatibility

Only the baseline emits `legacy.t1`: its field order is extracted from the actual dashboard's 69-field `FIELDS` declaration. Tests execute the dashboard's actual `parse_t1` and `graph_values` functions without starting Qt, verifying both schema acceptance and stale-energy masking. Synthetic current monitors are quantized through the existing ADC maps. MCU timing/health counters not simulated are placeholders, not measurements.

Learning parameters and true plant quantities stay in CSV sidecars; they are not inserted into T1 or given an existing field's meaning. Candidate PI modes have no firmware decision enum, so they are not exported as misleading UART-policy T1 streams. Inspect their plots/CSVs instead.

Optional local baseline replay (not run automatically):

```powershell
# From the parent GitHub folder, launch the existing dashboard with its environment:
python scv2-dashboard/src/scv2_dashboard.py --transport udp --udp-port 14551
# In a second terminal:
python scv2/simulation/replay.py scv2/simulation/results/idle_spikes/legacy.t1
```

Replay sends only to loopback UDP. It opens no serial port and sends no CLI command. Label the dashboard session as synthetic. Firmware and dashboard builds are unnecessary for these Python-only additions; no changes were made to either production code path.

## Initial validation

The behavioral suite checks seeded DAC identity, clamp and direction timing, continuous/burst boundaries, voltage hysteresis, dwell/fault behavior, PI recovery, analytical offset/gain recovery, inverse-map algebra, rejection of invalid windows, outage freezing, deterministic runs, and the actual dashboard parser. These checks constrain the software model; they do not validate the assumed analog plant. The five scenario reports are intentionally retained even when the proposed controller performs worse on a metric.

## Dashboard Test Lab

The dashboard records and replays robot telemetry passively and controls this simulator in a separate process. PI and learning run inside the simulated STM32 controller model. Recorded load/budget can drive a new simulated plant trajectory; actual recorded energy never trains a dashboard learner. Saved simulator state can initialize another simulation. See [the dashboard test loop](../../scv2-dashboard/docs/TEST_LAB.md). Refresh the dashboard's packaged engine using `scv2-dashboard/scripts/sync-simulation.py` after engine changes. Physical STM32 learning is not yet implemented; firmware fast-path code is unchanged.

## Noisy linear hardware/load assumptions

`scenarios/noisy_linear.json` implements the supplied predominantly linear model. Its slower load envelope ranges from -100 W (regeneration) to 300 W, with a maximum slew of 2000 W/s (400 W / 0.2 s). A first-order 10 Hz corner filter acts on the target before the slew limiter. That corner is not a strict band limit: a hard slew limit/held target cannot simultaneously guarantee a brick-wall 10 Hz spectrum and exact 0.2 s endpoint settling.

Two independent seeded, bounded multisine signals span 100?1000 Hz: physical load noise and local load-measurement noise, each with a 50 W peak upper bound during activity. The physical noise changes true current/power and energy; measurement noise changes the ADC-derived current used by the controller, without changing the true chassis demand. They are separate signals, not two names for the same noise. Total physical power can leave -100..300 W by up to 50 W; measured power can depart further because it includes a separate noise source. Those ranges apply to the envelope and noise separately, rather than silently clipping the total waveform and adding harmonics.

The earlier mostly-idle use case is retained: 16 s idle at 25 W, then 4 s activity, repeating; activity alternates held -100/300 W targets. Idle noise is one tenth of active noise (up to 5 W in each path). `idle_seconds`, `active_seconds`, `noise_idle_scale` and `manual_load` are editable. Set `idle_seconds:0` for continuous activity or `noise_idle_scale:1` for full noise even while idle. Each tone has an independent random phase in the two paths. These are reproducible periodic multisine stress signals, not a claim of white Gaussian robot noise. Noise peaks are bounded using a reference-grid maximum plus an intersample derivative bound.

The actuator is affine per direction, with injected gains 1.06/0.94 and offsets +0.45/-0.35 A. Curvature is zero. Quantization, lag, directional gating, current/voltage clamps, delays, finite storage and losses still apply. Gain learning remains gated by accepted excitation; simulated time and noisy ADC sample counts alone do not identify the slopes.

Power mismatch must be **integrated**, not differentiated, to obtain energy. The setpoint in the energy balance is the external budget/allowance, rather than the PI-adjusted internal converter setpoint:

```
Psource = Pchassis_true + Vbus_true * Iconverter_actual
Eideal[k+1] = clip(Eideal[k] + (Pbudget - Psource) * dt)

Preferee = referee_power_gain * Psource + referee_power_offset_W
Ereferee[k+1] = clip(Ereferee[k] + (Pbudget - Preferee) * dt)
Epacket = quantize(clip(referee_energy_gain * Ereferee + referee_energy_offset_J))
```

Packets then undergo the existing delay, jitter and dropout model. With all reporting gains one and offsets zero, the referee and ideal buckets agree. `noisy_linear_referee_bias.json` independently injects a 1.02 referee power gain, +2 W power offset, 0.99 energy-reporting gain and +0.5 J reporting offset. These are explicit illustrative tolerances, not measured board specifications. They can bias the learner's effective map; physical actuator and reporting errors are not uniquely separable from the energy residual alone.

The profiles use a 100 us physics step (10 kHz), with at least ten samples per 1 kHz period enforced when noise is enabled. The normal CSV/T1/overview is 100 Hz and cannot resolve that noise. The runner separately exports a full-rate one-second window at 17?18 s (the first full upward load transition) to `*_highrate.csv`, and a `disturbance.png`/SVG figure shows the slew, separate noise signals and Hann-window periodograms. Finite-window spectra have leakage. For custom idle timing, the full-rate window follows `idle_seconds + 1` to `+2` seconds; short runs may finish before it.

```powershell
python simulation/run.py --config simulation/scenarios/noisy_linear.json --output simulation/results/noisy_linear
python simulation/run.py --config simulation/scenarios/noisy_linear_referee_bias.json --output simulation/results/noisy_linear_referee_bias
```

A recorded-load simulation already includes fluctuations present in the measured trace. Enabling additional configured noise on that trace intentionally adds another disturbance; avoid treating that as a faithful reconstruction without checking for double counting. Learning remains inside the controller simulator; live/replayed robot energy does not train a dashboard model.

Dashboard simulation runs now calculate without wall-clock pacing or live graph streaming. The dashboard displays the entire result after completion; timing inside the simulated controller is unchanged. Live robot telemetry still displays normally.

## Load/noise combination catalog

`load_cases.json` defines **26 combined-noise cases** sharing the nominal -100..300 W envelope, 2000 W/s slew, 10 Hz target-filter corner and 100 us physics step. The envelope is filtered and slew-limited for every pattern; requested high-frequency/full-amplitude targets may therefore be attenuated. Actual achieved extrema and slew are reported rather than assumed.

The eight primary cases use these demand patterns, all with independent physical and measurement noise (up to 50 W in each active path):

- Alternating full-range reversals.
- Triangular ramps.
- A 1 Hz sine.
- A 10 Hz, 25 W amplitude small-signal sine; full-range motion at 10 Hz would conflict with the slew limit.
- A 0.2?10 Hz chirp, subject to the same filter and slew limit.
- Random held demand with +/-50% dwell-time jitter.
- Acceleration, cruise, braking/regeneration and recovery phases.
- Demand oscillating within 20 W of the power allowance, exercising the existing burst/continuous boundary.

The additional 17 combined-noise cases probe continuous versus rare motion, full noise during idle, non-one-second-periodic broadband noise, 100/500/1000 Hz tones, 1000/4000 W/s sensitivity, delayed/biased referee reports, energy-only and combined input loss, low capacitor voltage, and larger affine component tolerances. These are named perturbations, not a claim to exhaust all joint failures. JSON overrides allow any selected cases to be combined with additional settings.

`load_noise_kind` and `measurement_noise_kind` independently select `multisine`, `bandlimited` or `tone`. The broadband realization is generated by FFT-filtering independent seeded Gaussian draws into the configured 100?1000 Hz band, then scaling the finite-run sample peak to 50 W. It repeats only over the full generated duration, not every second. A tone uses `noise_tone_Hz`; two same-frequency signals with independently drawn phases need not have low sample correlation. Idle/activity amplitude gating can add spectral sidebands around the carrier band. Physical and sensor noise remain separate, with their own random streams.

Use the matrix runner from the SCV2 repository:

```powershell
# Inspect all case IDs.
python simulation/matrix.py --list
# Validate actual load range/slew/noise over every full configured signal.
python simulation/matrix.py --signals-only --output simulation/results/load_signals
# Exercise every case/controller quickly. Explicitly a smoke test, not convergence evidence.
python simulation/matrix.py --smoke --output simulation/results/load_matrix_smoke
# Compare representative profiles, keeping full CSVs.
python simulation/matrix.py --cases random_steps_both acceleration_brake_both continuous_motion --duration 20 --save-traces --output simulation/results/load_matrix_examples
# Multiple realizations of selected combinations; omit --duration to use the case duration.
python simulation/matrix.py --cases '*both' --modes pi adaptive --seeds 7 17 29 --output simulation/results/load_matrix_seeds
# Add your own shared combination of deviations using a JSON file.
python simulation/matrix.py --cases triangle_both --overrides extra-settings.json --output simulation/results/custom_matrix
```

Every output directory contains `report.html`, `summary.csv`, a manifest and the exact expanded per-case configuration. Controller runs additionally save per-mode summaries, and `--save-traces` saves the complete logged trajectories. Matching cases/seeds supply identical exogenous waveforms across controllers. Reports show tracking error together with depletion and accepted charge/discharge windows: disabled/saturated samples are excluded from tracking RMSE, and a low error with no accepted learning windows is not evidence of successful calibration. Multiple seeds are separate realizations, not fabricated confidence intervals.

The smoke suite forces a 0.5 s run with idle disabled and moves explicitly configured dropout cases to 0.05?0.5 s. It checks branch execution only. The full signal check retains each case's original duration and duty cycle, including the 56 s idle case. Duration overrides can intentionally miss rare events, so check `active_s`, the saved configuration and stated duration before interpreting results.

In the dashboard, choose a named **Load scenario**, click **Load selected scenario**, then **Start simulation**. Controls and case selection are fixed during the batch; complete graphs appear only afterwards. The presets and their generators execute inside the controller/plant simulator, and live robot telemetry remains passive.

## 30 J regulation with directional storage availability

The default referee-buffer target and starting buffer are **30 J**. PI and adaptive modes default to `activation_policy:"threshold_burst"`; `"continuous"` restores the previous experiment. The legacy comparison mode keeps its original policy. Only combined physical-and-measurement-noise examples remain in the public load catalog (eight demand patterns, 17 stress/headroom cases and the startup reversal profile).

Outside low-power burst mode, positive converter current is eligible only when received energy exceeds the target, and negative current only when it is below the target. Equality requests idle. This is a level gate, not an edge detector: startup already above/below the target works without waiting for a crossing. Eligibility uses the would-be command even while disabled, avoiding a neutral-command lockout.

The existing 2 ms load average feeds the reused 25/30 W low-power entry/exit hysteresis. In low-power mode, charge pulses start at 50 J and discharge pulses at 20 J, both requesting 50 W of transfer relative to filtered load. The experimental change is that either pulse stops at 30 J, rather than traversing the original legacy energy band. A new pulse requires another start-bound crossing. PI correction/integration pauses during burst mode; learned DAC calibration still applies, and identification accepts only complete valid windows. This is deliberate low-load energy hysteresis, not exact 30 J regulation. Minimum 50 ms on-time, feedback delay and quantization permit overshoot; an energy stop commands neutral while waiting for the ordinary dwell to expire. Voltage/fault/power protection still overrides dwell.

The threshold policy turns switching off once energy feedback becomes stale: a last-known energy hemisphere cannot authorize blind transfer. It resets the burst state and learner anchor. The continuous comparison retains its earlier budget-minus-margin energy-only dropout fallback. Both turn off on lost power input. Short pulses may provide no clean 0.6 s identification windows; no synthetic samples or relaxed validation are used to force learning.

Threshold/burst targets must lie strictly between the fixed 20/50 J burst-start bounds. Use `activation_policy:"continuous"` for other targets, or explicitly redesign those start bounds. Reproduce the matched near-budget idle comparison with:

```powershell
python simulation/matrix.py --cases near_budget_both --modes pi adaptive --duration 10 --save-traces --overrides simulation/threshold_lowload.json --output simulation/results/threshold_lowload
python simulation/matrix.py --cases near_budget_both --modes pi adaptive --duration 10 --save-traces --overrides simulation/continuous_lowload.json --output simulation/results/continuous_lowload
python simulation/matrix.py --cases full_capacitor empty_capacitor random_steps_both acceleration_brake_both --modes adaptive --duration 20 --save-traces --output simulation/results/threshold_burst
python simulation/threshold_report.py
```

`threshold_report.py` also reads the retained continuous 30 J comparison traces produced by the commands below. It creates all plots after simulation completion and reports overall target error, switching duty and accepted windows together.

Compare overall buffer RMSE, switching time and accepted windows, not just PI-active RMSE (which excludes burst and idle operation). Saved traces include `energy_allowed`, `burst`, and `load_filtered_W`; summaries include `energy_wait_s`, `burst_s`, and switching edge count. The fast path and physical firmware are unchanged.

A full capacitor cannot absorb more power, but it can still discharge. An empty capacitor cannot supply power, but it can still charge. Consequently eligibility is evaluated from the **requested current direction**, computed from the would-be PI setpoint and measured load; it is not simply `can_charge && can_discharge`, nor is the controller globally disabled whenever either voltage lock is set.

For PI/adaptive modes, the simulated supervisor reserves a configurable 0.05 V voltage guard against ADC quantization and the modeled analog ceiling. Charge locks at 26.25 V and resumes at or below 26.15 V. Discharge locks at 5.31 V and resumes at or above 5.41 V. This retains the 0.1 V voltage hysteresis. These guard values are simulator assumptions, not a new board calibration.

When the requested direction is voltage-blocked, the controller requests a neutral fast-path current and forces SWEN off, bypassing minimum-on dwell for this voltage/power gate. PI integral and held trim are frozen, and the learner discards its incomplete window. Its current-error preview can still be evaluated to detect a feasible opposite-direction request. When headroom/load makes transfer possible, control resumes automatically. Minimum-off timing, current limits, direction timing and fault/UVLO checks still apply. Known current saturation freezes integration/learning while retaining useful limited transfer; it does not unnecessarily turn off a converter that can still help.

The learner still requires valid, enabled, unsaturated, single-direction windows with usable referee endpoints. It never fits the flat/clipped energy signal as evidence of actuator gain while the converter is unavailable. Feedback outages continue to freeze identification and use the configured fallback policy.

A 30 J target is physically unreachable when, for example, the capacitor is full and chassis consumption is below the budget: with switching off, referee energy rises toward its upper rail. It becomes regulatable again when demand rises enough to discharge the capacitor. The opposite applies to an empty capacitor with excessive load. This is why results report both overall buffer behavior and target error during active, controllable operation.

New CSV fields include `pi_active`, `pi_z_W`, `voltage_blocked`, `charge_allowed` and `discharge_allowed`. Summaries include switching time, voltage-blocked time, PI-active time, any switching while voltage-blocked, and `controllable_energy_rmse_J` (null if regulation never became active). The matrix HTML prioritizes active target error and availability; raw tracking/depletion/window metrics remain in CSV/JSON. Do not interpret active-only target RMSE without its active duration.

The catalog includes `full_capacitor` (idle at full voltage, then demand) and `empty_capacitor` (initial high demand, then regeneration). To repeat the matched 30/40 J experiment with the same initial energy, loads, seeds and availability rules:

```powershell
python simulation/matrix.py --cases full_capacitor empty_capacitor random_steps_both acceleration_brake_both --modes pi adaptive --duration 20 --overrides simulation/continuous_activation.json --save-traces --output simulation/results/target30_trial
python simulation/matrix.py --cases full_capacitor empty_capacitor random_steps_both acceleration_brake_both --modes pi adaptive --duration 20 --overrides simulation/target40_comparison.json --save-traces --output simulation/results/target40_trial
```

The 40 J run changes only the target, not the new directional eligibility rules. It therefore compares targets, rather than claiming a before/after comparison against the earlier controller implementation. Physical STM32 firmware and the original fast-path source remain unchanged.
