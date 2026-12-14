# Shared control policy and STM32 integration

The intended controller preserves the existing fast current-command path and
low-power burst policy. In continuous mode, PI regulates the referee buffer
toward 30 J. Adaptive calibration improves the affine DAC feedforward used by
that fast path. A 30 J charge/discharge permission gate is not part of this design.

## What runs where today

| Component | Firmware | Simulator |
|---|---|---|
| Source/mode arbitration and local safety | Existing IO owner / fast safety, with separate CAN link and packet policy | Modeled source/packet/safety handling |
| Burst / continuous selection | `ScapPowerPolicy_Step` | C parity-checked policy |
| Fast current/DIR/DAC algebra | Existing ADC ISR; observer accumulator added after outputs | Python `FastPath` model |
| PI and weighted four-parameter learner | `scap_adaptive_core.c`, slow-task owner | Same C via host DLL by default |
| Checkpoint and hardware observation | `scap_adaptive.c`, EEPROM dual-slot store | Modeled observations; checkpoint host tests |
| Plots, capture and replay | No desktop control ownership | Dashboard UI outside controller child process |

Adaptive is the default MCU algorithm. `learn mode legacy|pi|adaptive` changes
it through the slow owner. The simulator's strict observer remains a reference
comparison, not a second MCU algorithm. See [packet and storage behavior](PACKET_HOLDOVER.md).

## Common supervisor

```mermaid
flowchart LR
    Inputs[Fresh budget and energy, measured load and voltages] --> Owner[1 kHz IO owner and mode selection]
    Owner --> Burst[Original low-power burst state machine]
    Owner --> PI[Continuous PI toward 30 J]
    Burst --> Pset[Selected Pset and SWEN permission]
    PI --> Pset
    Pset --> Dwell[Shared locks, safety and SWEN dwell]
    Dwell --> Fast[Existing fast current, DIR and DAC path]
    Map[Seeded affine A/B map] --> Fast
    Fast --> Applied[Applied DAC, DIR and SWEN]
    Applied --> Plant[Converter and robot load]
    Plant --> Referee[Delayed, quantized referee energy]
    Referee --> PI
    Applied --> Observer[Integrated weighted observer]
    Inputs --> Observer
    Referee --> Observer
    Observer --> Fit[Bounded gain and offset update]
    Fit --> Map
```

PI and the weighted learner run on the MCU and through the same C in the default simulator backend. The legacy choice replaces
the continuous PI block with the existing energy-dependent power margins.

Every simulated algorithm uses the same policy and ownership order:

1. Resolve source and local safety. Fresh UART power+energy have priority;
   healthy CAN can use startup 50 W or last-budget-minus-5 W holdover after
   command freshness expires. Explicit disable remains authoritative. Complete
   link loss follows existing source arbitration/shutdown. Hold PI integration,
   preserve the learned map and invalidate partial windows during gaps.
2. Apply capacitor charge/discharge locks, using SCV2's voltage hysteresis.
3. Select burst from `abs(Pbudget - Pchassis_filtered)`: enter at <=25 W, leave
   at >=30 W. Use the untrimmed budget so PI trim cannot move this boundary.
4. In burst, use the original state machine and +/-50 W relative to filtered
   chassis power. All algorithms have identical burst behavior. Hold PI state.
5. In continuous mode, select the algorithm's power correction. SWEN permission
   uses capacitor headroom and latched DIR; there is no referee-energy sign gate.
6. Apply the existing 50 ms minimum ON / 1 ms minimum OFF. Fault/UVLO override
   this dwell immediately. Publish the fast command through the existing owner.

The original burst states remain: unseeded idle starts charge at >=50 J or
discharge at <=20 J; charge stops at <=20 J; discharge stops at >=50 J. Idle
after charge can reverse at <=10 J, and idle after discharge at >=60 J. Burst
state persists when leaving burst and resets on loss of the active source.
Consequently the 30 J PI target does not imply a tight 30 J band during bursts.
The existing 2 ms filter and 5 W mode hysteresis reduce mode chatter but do not
guarantee immunity to the specified noise near the boundary. This revision adds
no separate adaptive-mode selector or hidden mode dwell.

Keep a meaningful candidate Pset while voltage-blocked. The ISR must be able to
reverse DIR while SWEN is off, allowing transfer in the available direction on a
subsequent slow tick. Replacing Pset with an instantaneous neutral command here
can trap the controller behind its own direction permission.

SCV2's intentional CAN energy sentinel 777 bypasses energy feedback while
retaining the common capacitor-voltage locks. Manual/direct/measure remain
outside learning. Capacitor-health derating and complete hardware source
arbitration are not a complete firmware emulation in the simulator.

## High-power control and learning

For PI/adaptive, with received referee energy E and target E*=30 J:

```
error = E - E*
trim = clamp(Kp * error + integral, -25 W, +25 W)
Pset_continuous = Pbudget + trim
integral_next = integral + Ki * error * dt_observation
```

Integration is conditional on actual actuation being available, continuous mode
owning the output, and absence of current/output saturation. Repeated 1 kHz
reads of one referee frame are not independent observations. Use the elapsed
time between new frames. Hold PI during bursts, source loss and blocked
transfer. Recovery sets integral = held_trim - Kp * error and skips integration on
the first eligible frame. Output remains bounded to +/-25 W, including at an
energy rail; the tracking integral can extend beyond +/-25 W. Calibration publication has its own bounded bumpless adjustment.

The legacy algorithm instead supplies its existing direction-dependent
+10/-20 W or -10/+20 W margins. Nothing else about its supervisor differs.

The unchanged fast algebra is:

```
Icmd = clamp(Pset / Vbus_measured - Iload_measured, -Ilimit, +Ilimit)
Ilimit = min(10 A, 15 A * Vcap_measured / Vbus_measured)
DAC = clamp_u12(A[latched_DIR] + B[latched_DIR] * Icmd)
```

The firmware's reciprocal calculation, cast/truncation and 200 us DIR change
gate remain in place. Adaptive learns an effective forward map per direction:

```
u = (applied_DAC - A0[DIR]) / B0[DIR]
Iactual ~= gain[DIR] * u + offset[DIR]
A[DIR] = A0[DIR] - B0[DIR] * offset[DIR] / gain[DIR]
B[DIR] = B0[DIR] / gain[DIR]
```

A0/B0 are an immutable copy of the starting firmware/NVM calibration. They must
not move with the learned coefficients. The learner fits integrated energy
balance, not the PI integral:

```
y = integral(Pbudget - Vbus_measured * Iload_measured) dt - delta(E_received)
phi = [integral(Vbus*u*SWEN*DIR_charge), integral(Vbus*SWEN*DIR_charge),
       integral(Vbus*u*SWEN*DIR_discharge), integral(Vbus*SWEN*DIR_discharge)]
y ~= phi * [gain_charge, offset_charge, gain_discharge, offset_discharge]
```

Integrate full wall time. SWEN-off intervals have zero actuator features, not
zero energy-balance duration. The weighted observer can use mixed directions
and off time within a qualified window. It weights quantization, sensor,
switching, limit and timing uncertainty; truly unknown inputs and clipped
referee endpoints still reject a window. Pure SWEN-off idle adds no information and
does not forget previous evidence. Gain updates additionally need excitation.
No hidden plant current or injected coefficients enter the learner.

## Firmware scheduling

The existing `TelemetrySlowAdcTask_Run` already calls
`CapacitorMonitor_Update1kHz` and then `ScapIo_Resolve1kHz`. Keep one IO owner.
Do not create a competing task that writes Pset, DIR, SWEN or DAC independently.

| Rate / trigger | Work | Owner |
|---|---|---|
| ADC ISR, 50 kHz | Existing control plus applied-output observation accumulator | Existing ISR |
| 1 kHz slow task | Resolve inputs/locks/mode, select continuous trim or burst output, enforce SWEN dwell, publish command | `ScapIo_Resolve1kHz` |
| New energy frame, typically 10 Hz | Check source identity/sequence and timestamp, update PI once, select aligned observer endpoint | Slow-task controller module |
| Qualified non-overlapping window, >=0.6 s | Update bounded four-parameter estimate, validate conditioning/excitation and candidate map | Slow-task learner module |
| Eligible quiet SWEN-off window | Auto/explicit versioned checkpoint with rate limiting | Slow owner + NVM transaction guard |

Referee input snapshots need an update sequence or reliable receive timestamp
so identical energy values in distinct frames count once each. Source changes,
stale feedback, command mode changes, changed nominal calibration and reset
must invalidate the observation anchor and suspend integration. Preserve the
last accepted map across ordinary dropouts. Manual/direct/measure modes must
not train the adaptive controller.

Compute candidate coefficients outside the critical section. If the existing
global A/B interface is retained, publish all four coefficients and the matching
bumpless Pset command in one short interrupt-protected transaction, serialized
with CLI calibration writes. Four individually atomic floats are not a coherent
map. An invalid/nonfinite/out-of-bounds candidate retains the last accepted map.
Saving uses separate alternating CRC/commit records in existing EEPROM
emulation; T2 extends rather than reorders T1. See PACKET_HOLDOVER.md for the
exact states, keys, autosave intervals and power-cut limitations.

## Resource and timing constraints

The MinSizeRel image uses 30,688 / 32,768 RAM bytes and 95,840 / 122,880 flash
bytes. Slow-task stack is 320 words, CLI 1536 words and telemetry 640 words.
The learner is 312 bytes. Twelve snapshots of 11 doubles and a timestamp use
1152 bytes; ISR block sums remain small floats, drained into double cumulative
sums to avoid losing 20 us increments after long runs. The 10 ms snapshot
spacing contributes to the 12 ms endpoint timing uncertainty.

The MCU passed complete C learner fixtures and checkpoint save/reboot tests
under UVLO/SWEN-off. Synthetic on-state observer timing includes arithmetic
only, not a loaded physical run. IRQ/task preemption affects sampled wall-cycle
maxima; this is not WCET proof. See ON_BOARD_DIAGNOSTICS.md. A bus-powered robot
run and a second ACKing CAN node are still needed for end-to-end hardware
validation. The simulator executes the C PI/fit, not the entire MCU binary.

The current policy also retains the ordinary minimum-ON dwell at a voltage
lock. A latched-DIR reversal at startup can therefore briefly retain SWEN for up
to 50 ms. Exact physical rail detection also depends on ADC calibration and
quantization. The simulator does not hide these existing firmware semantics
behind an adaptive-only immediate-off rule or voltage guard.

The simulator is now one installable package in `simulation/scv2_sim`; the
dashboard depends on it directly. There is no generated simulator source copy.

## Runtime PI switch

`learn pi on|off` queues a control-task-owned transition; `learn pi` reports
the applied state. Default is on after reset; the setting is not persisted.
Off suppresses proportional/integral correction and PI calibration compensation;
learning and feedforward remain independent. Existing burst control, safety gates
and the fixed missing-feedback budget reduction remain unchanged.
Transitions clear trim/integral. Re-enable starts with zero integral.
T2 field order and rates are unchanged. `learn_flags` bit 8 advertises switch
support; bit 9 reports applied PI enabled state. Bit 6 still means currently
active, and is clear when disabled. Older firmware lacks bit 8; dashboard
control is unavailable. The dashboard waits for telemetry to show applied state.
