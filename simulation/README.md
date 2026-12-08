# SCV2 control and calibration simulator

All algorithms share SCV2's slow supervisor. High-power PI/adaptive regulation
uses 30 J as a target; low-power operation retains the original hysteretic burst
cycle. There is no 30 J direction-permission gate.

## Controller choices

| Algorithm | Continuous-mode Pset | DAC map | Low-power policy |
|---|---|---|---|
| `legacy` | Existing direction-dependent +10/-20 or -10/+20 W margins | Firmware seed | Common SCV2 burst |
| `pi` | Budget + bounded energy PI trim | Firmware seed | Common SCV2 burst |
| `adaptive`, strict observer | Same PI | Bounded learned affine inverse | Common SCV2 burst |
| `adaptive`, weighted observer | Same PI | Applied-DAC/DIR/SWEN weighted fit | Common SCV2 burst |

Mode selection uses the existing 2 ms chassis-power average and the **untrimmed**
budget: enter burst at <=25 W difference, leave at >=30 W. Burst retains the
10/20/50/60 J state machine and +/-50 W pulses relative to filtered chassis
power. PI integration holds during bursts. Continuous mode permits transfer
on either side of 30 J when capacitor headroom and applied direction allow it.
A perfectly calibrated feedforward map can therefore follow a load step without
waiting for the delayed energy report to cross 30 J.

All modes share voltage locks, 50 ms ON / 1 ms OFF dwell and fault/UVLO
protection. Healthy CAN command gaps use startup 50 W or last received budget
minus 5 W, retaining the map and freezing PI integration/learning. Electrical
bus-down is a separate input and retains shutdown. See
[packet holdover](../docs/PACKET_HOLDOVER.md). Fresh UART P+E retain firmware priority.

`activation_policy` is now always `"scv2"`. Old `threshold_burst` and `continuous`
values fail with a migration message. Older override filenames are retained for
script compatibility, but their contents now select the common SCV2 policy.
Earlier results in `results/weighted_learning` and threshold/continuous reports
are historical. Current C-backend holdover results use `results/holdover_final`.

## Ownership and implementation

- `Core/Src/scap_power_policy.c`: HAL-free burst/continuous power policy, extracted
  from `ScapIo_Resolve1kHz`; the packet policy is also shared C.
- `Core/Src/scap_adaptive_core.c`: the MCU PI and weighted learner, executed by
  the simulator through the host DLL in `simulation/scv2_sim/native.py`.
- `simulation/scv2_sim/model.py`: modeled fast path, supervisor, disturbances
  and Python reference learners. The whole MCU image is not emulated.
- `simulation/scv2_sim/run.py`: closed-loop physics, packet timing, observation integration
  and batch results. Learning runs here in the controller simulator.
- `simulation/scv2_sim/experiments.py`: one continuous calibration/retention sequence shared
  by CLI and dashboard child process.
- `scv2-dashboard`: imports the installable `scv2-simulator` dependency directly.
  It contains no simulator source copy and no sync script. PyInstaller bundles
  that installed dependency into the standalone application.

The fast control algebra is preserved; a bounded observer accumulator is added
after applied outputs. PI/weighted learning now run on the MCU under the existing
1 kHz slow-task owner. The dashboard imports one shared SCV2 package with its
native controller library; it owns no duplicate simulator. Build the host DLL
with `simulation/build-policy-test.ps1` before using the default native backend.
The package rejects a stale DLL when firmware C/header hashes differ.

## Run and verify

From the SCV2 repository root:

```powershell
python -m pip install -e .
python -m pip install -r simulation/requirements.txt
powershell -NoProfile -ExecutionPolicy Bypass -File simulation/build-policy-test.ps1
powershell -NoProfile -ExecutionPolicy Bypass -File simulation/build-crash-journal-test.ps1
python -m unittest discover -s simulation -v
python simulation/matrix.py --cases startup_reversals --modes pi adaptive --save-traces --output simulation/results/scv2_startup
python simulation/validate_weighted.py --seed 7
python simulation/validate_weighted.py --seed 7 --freeze
python simulation/validate_weighted.py --seed 17
python simulation/validate_weighted.py --seed 7 --larger-tolerance
python simulation/weighted_report.py
python simulation/diagnose_control_path.py
```

The host-only policy DLL needs MSVC and is written under ignored `build/`.
Native parity tests compare the compiled C policy and Python port over more than
40,000 stateful cases, including mode boundaries, energy thresholds, voltage
permissions, source resets, DIR and PI trim. The default native simulator requires this DLL. Use
`controller_backend="python"` only for explicit reference studies (the shared
packet policy still requires its host library). Firmware build verification uses only
`cmake --preset MinSizeRel` and `cmake --build --preset MinSizeRel`.

To list/run the combined physical-and-measurement-noise load catalog:

```powershell
python simulation/matrix.py --list
python simulation/matrix.py --smoke --modes legacy pi adaptive --output simulation/results/scv2_policy/catalog_smoke
```

In Test Lab select **Calibration + retention - 210 s**, choose
**Adaptive - applied-DAC weighted**, keep **Compare: freeze calibration at 60 s**,
and click **Run experiment**. Only progress updates during calculation. The
complete trajectory, calibration and retention plots appear afterward; export
writes those exact plot/data results. Changing experiments preserves algorithm
and imported calibration. Robot-session capture/replay is passive and does not
run learning against physical hardware.

## Learning and validation

`learning_observer:"weighted"` estimates four effective parameters: charge and
discharge gain/offset. It integrates the actual applied DAC, DIR and SWEN, then
compares predicted converter input energy with the observed referee energy
balance over non-overlapping windows of at least 0.6 s. It does not copy the PI
integral. Off time has zero actuator features but remains in the energy balance;
known transitions and brief bounded disturbances reduce observation weight.
Unknown inputs, ADC rails and clipped referee endpoints still reject windows.

The starting A0/B0 map is immutable. Learned gains invert into existing A/B
coefficients, so firmware seeding gives the existing fast map exactly at startup.
Offsets are bounded to +/-1.5 A with <=0.05 A updates; gains stay within 0.8..1.2
with <=0.005 updates and require accepted excitation. No-forgetting information
preserves evidence during idle; insufficient actuation adds no information.
`initial_observer_state` resumes information/excitation along with coefficients;
a new independent run always establishes a new timing anchor.

**Startup reversals** repeat six forward/back cycles in 60 s. Each five-second
leg requests 1.4 s acceleration at 300 W, 0.8 s cruise at 120/160 W, 1.8 s
regeneration at -100 W and 1 s stopped at 25 W. Reverse acceleration still draws
positive electrical power. This is an electrical load surrogate, not a motor
speed/torque simulation. The demand envelope passes through a 10 Hz first-order
filter and a 2000 W/s slew limiter. Independent physical and sensor noise can each
reach +/-50 W from 100 Hz to 1 kHz; noise is added after the envelope limiter.

The retention sequence keeps plant and controller state continuous: 60 s
calibration, 40 s mostly idle, 15 s near budget, 20 s random motion, 20 s
acceleration/braking, 15 s noisy idle, 10 s energy dropout, 10 s combined dropout,
and 20 s repeated calibration. The matched comparator freezes learning at 60 s
and keeps PI active. Actual noise arrays and demand match; component intrinsics
remain constant. Check map error as well as movement: further learning can
improve an incompletely calibrated map. A minute of driving is not a guarantee
of useful excitation or of an identifiable physical component calibration.

## Plant and input/output boundaries

The synthetic plant has a 5 F capacitor, 95% efficiency, a 150 us averaged
current response, current clamps and physical cap-voltage limits. Per-direction
actuator gain/offset are mainly linear; optional curvature tests mismatch.
Nominal stress uses gains 1.06/0.94 and offsets +0.45/-0.35 A. Larger tolerance
uses 1.12/0.88 and +0.8/-0.7 A. Sensor gains/offsets, ADC quantization/noise and
independent referee power/energy reporting errors can also be injected.

```
Psource = Pload_actual + Vbus_actual * Iconverter_actual
dEreferee/dt = Pbudget - Preferee_reported
Ereferee is clipped to [0, 60] J
Pcap = efficiency * Pconverter when charging, Pconverter / efficiency otherwise
dEcap/dt = Pcap; Vcap = sqrt(2 * Ecap / C)
```

Energy is the **time integral** of power imbalance, not its derivative. The
referee buffer and physical capacitor stored energy are distinct states.
Referee packets default to 10 Hz, 1 J quantization and 100 ms delay. The controller
knows the assumed delay, never hidden packet-generation timestamps or true
plant current. Applied DAC/DIR/SWEN are observations; `g_latest.i_conv` is a
command, not a current measurement. IMONOP/IMONON measure capacitor-side current
and are not an independent bus-power reference.

`cap_voltage_guard_V` defaults to zero for firmware parity and applies equally
to every algorithm if explicitly configured. Original minimum-ON timing and
latched-DIR gating can briefly retain SWEN at a voltage lock. ADC rounding can
also place an exact physical limit just below its measured threshold. These
semantics are exposed rather than hidden with adaptive-only protections.

The model does not reproduce switching waveforms, motor mechanics, CAN source
fallback, manual/direct/measure operation, capacitor-health derating, arbitrary
sensor/timing bias or real hardware stability. A smaller simulation step improves
sampling fidelity but is not MCU timing validation. Good calibration cannot
regulate 30 J while the required direction is physically unavailable. Numeric
reports include configuration/source fingerprints and describe synthetic runs,
not measured robot performance.

## Full-rate buffer audit and STM32 diagnostic

Run `python simulation/audit_buffer.py --workers 3` for the complete weighted
adaptive catalog plus the 210 s retention sequence. `results/buffer_audit` stores
the minimum of both ideal and referee energy at every integration step, depletion
duration and the first depletion operating state. `buffer_never_zero` requires
both to stay strictly positive, including at initialization. Plot sampling is
100 Hz; the check still uses the full 100 us physics step. Test Lab displays
these same metrics and a PASS/FAIL banner, and exports them without recomputing.

The global no-depletion requirement still fails on physically insufficient
current/storage cases and deliberate electrical bus-down. Healthy-bus packet
holdover removes the previous stale-source shutdown class. Startup reversal
calibration stays above zero. No plot floor conceals failures. Final metrics
and failure states are in `results/holdover_final/audit.json` and the dashboard
PASS/FAIL banner; hardware scope is in `docs/ON_BOARD_DIAGNOSTICS.md`.
