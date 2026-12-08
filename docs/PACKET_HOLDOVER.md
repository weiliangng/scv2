# CAN link health, packet holdover and learned checkpoints

The CAN 0x067 command contains enable, budget and referee energy together.
Missing these commands is distinct from losing the CAN link. Fresh UART power
and energy retain their existing source priority. Manual/direct/measure modes
retain their existing ownership and do not train the learner.

| CAN state | Budget / continuous setpoint | PI and learner | Switching |
|---|---|---|---|
| Healthy, no command received since boot | 50 W | Held | Local fast compensation and protections |
| Healthy, valid enabled command, fresh energy | Received budget + PI trim | Active when eligible | Existing continuous/burst policy |
| Healthy, enabled command older than 300 ms | Last budget minus 5 W; 70 becomes 65 W | Hold PI integral; reset observation anchor; retain map | Continue local fast compensation |
| Healthy, explicit disable received | Disabled, including after freshness expires | Held | Existing shutdown/dwell |
| Healthy, fresh energy sentinel 777 | Received budget, feedback intentionally disabled | Held | Local fast compensation and protections |
| Bus-off or no recent RX / acknowledged TX | Existing source arbitration / no-source shutdown | Held; retain map | Existing shutdown and safety chain |

The -5 W trim is applied once to the last received budget. It is not repeatedly
subtracted, and it does not accumulate the old PI correction. It is an explicit
fixed conservative policy; it cannot guarantee energy survival for unlimited
time. Held operation bypasses energy-based burst decisions because their input
would be stale. Fresh feedback resumes the normal original low-power burst
policy. Continuous PI tracks the held trim on its first eligible returning
frame, skips integration on that frame, and then integrates new frames only.
A changed received budget can still change the requested setpoint immediately.

All cases preserve local fault/UVLO, current limits, capacitor-voltage locks,
latched DIR permission and ordinary 50 ms ON / 1 ms OFF dwell. Fault/UVLO retain
their immediate override. No high-power 30 J permission gate was added.

## What healthy means

`CanProtocol_IsLinkHealthy` requires a recent received frame **or a successful,
ACKed transmission** within 200 ms, with no controller bus-off condition.
SCV2 periodically transmits status, so an otherwise silent peer can prove its
presence by ACKing it. TX enqueue success is not an ACK. The new TX-complete
interrupt records successful transmissions; bus-off invalidates that evidence.

A silent cable without another ACKing node cannot be distinguished electrically
from an unplugged cable by software alone. Such a link is down/unproven and
does not authorize startup/holdover. RX activity still has its old `can_bus`
telemetry meaning; `can_link` is the separate new health decision.

## Learning and storage

The real C PI/weighted learner runs under the existing 1 kHz slow-task owner.
The fast current/DIR/DAC algebra is preserved, with a bounded observer accumulator
added after applied output writes. Its features use actual DAC, DIR and SWEN.
New energy frames select approximately 100 ms delayed cumulative endpoints;
12 snapshots at 10 ms spacing bound storage. Endpoint timing uncertainty is
explicitly weighted. Changing this assumed reporting delay requires validation.

Four gain/offset parameters update only from qualified windows of at least
600 ms; gains additionally require excitation. Missing feedback freezes the PI
integral and learned evidence and invalidates the partial observation window.
The retained map continues to feed the fast ISR during holdover.

The existing EEPROM-emulation layer is reused. Learned checkpoints use virtual
addresses 32..109, separate from base-calibration keys 1..21. Two alternating
versioned CRC32 records store the map, prior, information matrix/RHS, excitation
and counters. A commit marker is written last. An interrupted newest record
leaves the other valid record available. A base-calibration mismatch rejects
the checkpoint. PI integral and partial observation windows restart on boot.

Every learned checkpoint save requires the measured 2 ms moving-average load
magnitude to remain strictly below 10 W continuously for at least 3 s, including
under UVLO and for explicit `learn save` requests. A sample at or above +10 W or
at or below -10 W, a nonfinite value, or a slow-task observation gap longer than
5 ms restarts qualification. The timer uses the 1 kHz RTOS clock.
Saving also waits for both requested and actual SWEN off, plus either UVLO or
fresh feedback with reported energy at least 25 J. Auto-save starts after six accepted
observations; material map changes can checkpoint after 5 s and other accumulated
evidence after 60 s, with a final eligible UVLO save after low-load qualification. Flash-error retries are
rate limited. Explicit `learn save` also queues until a safe window. This avoids
flash operations while switching, but means the latest unsaved RAM changes can
be lost on an instantaneous power cut. The last committed map survives.

## Telemetry and dashboard

Firmware emits `T2`: the original 69 T1 integer fields, unchanged and in order,
followed by the 24 fields defined in
`simulation/scv2_sim/t2_fields.json`. Dashboard supports old T1 and new T2 and
does not invent missing learned data for old firmware.

The **Board calibration** tab shows reported gains/offsets, applied A/B, map
version, feedback state, PI trim/integral, observation counts/uncertainty and
saved/dirty/queued/failed checkpoint state. History plots use board time. Raw
robot recordings retain the full T2 record; measurement exports add
`reported_<field>` columns in original T2 integer units. Graphs/HUD show 50 W
startup or the derated held budget during gaps. They leave stale energy blank.

The ESP bridge's T1 filter has been extended to accept T2; older bridge firmware
which accepts only T1 must be updated for wireless T2. Its source builds, but
no ESP board was flashed as part of the STM32 diagnostic.

The simulator defaults to a host build of the exact HAL-free C PI, weighted
learner and packet policy. Its electrical plant, packet timing, fast ISR model
and hardware wrappers remain models. It does not emulate a complete STM32 image.
