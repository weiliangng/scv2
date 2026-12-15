# SCV2 CAN command and telemetry guide

SCV2 receives referee power/energy commands on `0x067` and sends electrical telemetry and fault status on `0x077`. Both use standard 11-bit identifiers and Classic CAN data frames at 1 Mbit/s (not CAN FD or remote frames).

| Direction | Identifier | DLC | Purpose | Send trigger |
|---|---|---:|---|---|
| Referee bridge → SCV2 | `0x067` | 5 | Cached referee power limit + latest buffer energy | Each valid energy packet; about 10 Hz with 10 Hz energy input |
| SCV2 → receiver | `0x077` | 8 | Electrical telemetry and status | Nominally 500 Hz |

## Command to SCV2: `0x067`

Send exactly five payload bytes, with no struct padding or trailing bytes:

| Byte(s) | Field | Raw type | Required value / meaning |
|---|---|---|---|
| 0 | Enable request | `uint8_t` | `1` for normal referee forwarding; `0` requests disable. Other values are rejected. |
| 1 | Legacy reset / reserved | `uint8_t` | Send `0`. The current SCV2 receiver ignores this byte; it does not reset SCV2. |
| 2 | Referee chassis power limit | `uint8_t` | Whole watts, accepted range **50–120 W** inclusive. Source: referee `0x0201.chassis_power_limit`. |
| 3–4 | Referee buffer energy | `uint16_t`, little-endian | Whole joules, accepted range **0–60 J** inclusive. Source: referee `0x0202.buffer_energy`. |

Energy `777` (`09 03` on the wire) is also accepted as a special value that disables the energy/Vcap policy and energy-based power adjustment. It does **not** bypass command freshness, the enable request, or fault/UVLO protections. A referee bridge should forward actual buffer energy; do not substitute `777` for missing data.

For example, forwarding a **50 W** power limit and **60 J** buffer energy with enable requested produces:

```text
Standard ID: 0x067   DLC: 5   Data: 01 00 32 3C 00
```

The power byte has no scaling; energy is not a percentage or SCV2's own capacitor energy. Check the range before narrowing a wider referee power field to one byte; do not wrap or silently clamp unsupported values. The current receiver rejects the entire command if enable, power, energy, or payload length is invalid, leaving the previous accepted command and its timestamp unchanged. These ranges apply even to a disable request.

An accepted command is fresh for **300 ms** from reception. Invalid packets do not refresh it. In external control, fresh UART power+energy take precedence over CAN; when neither source is fresh, SCV2 selects no source and requests zero power and SWEN off. An enable request is permission for SCV2's controller, not a guarantee that the physical SWEN output is high. Telemetry `0x077` status bit 2 reports CAN command freshness, independently of which source controls the output.

### Simple referee bridge: cache power, forward on energy

Keep the bridge responsible for collecting and forwarding referee data. Leave power adjustment, capacitor policy, and converter control to SCV2.

1. Validate and decode the referee UART frame, including its CRC and the required payload length.
2. On robot-status `0x0201`, cache `chassis_power_limit` only. Do not send CAN.
3. On power/heat `0x0202`, combine the new `buffer_energy` with the cached power limit and immediately attempt to enqueue one `0x067` frame on each configured destination bus. Do not wait for the next power packet, timer tick, or periodic transmit task.
4. Until power has been received, suppress transmission. On referee receive timeout, invalidate the cache and stop forwarding; wait for power and then a new energy packet before resuming. Do not periodically resend old energy to keep SCV2's command fresh.
5. Use a nonblocking CAN enqueue. Count busy/error drops for diagnosis; avoid a backlog of old energy commands. The next energy packet supplies the next current command.

The command rate follows the energy input rate: 10 Hz energy gives about 10 frames/s **per destination bus**, not 10 Hz plus extra power-triggered frames. There is no fixed 10 Hz rate limiter. Do not add a periodic disable packet when the referee stream stops; SCV2 expires the command itself.

This minimal task-context example shows the forwarding policy. The platform must provide `Can_TrySendStandard()`: configure a Classic CAN standard data frame, copy the payload into the hardware mailbox before returning, and return immediately with success/failure. Serialize these callbacks in the UART parser task; a shared ISR/task implementation needs its normal synchronization.

```c
#include <stdbool.h>
#include <stdint.h>

extern bool Can_TrySendStandard(uint16_t id, const uint8_t *data,
                                uint8_t length);

static uint16_t cached_power_w;
static bool have_power;

void Bridge_OnRobotStatus(uint16_t chassis_power_limit_w)
{
  cached_power_w = chassis_power_limit_w;
  have_power = true;  /* Cache only; energy is the send trigger. */
}

void Bridge_OnPowerHeat(uint16_t buffer_energy_j)
{
  if (!have_power || cached_power_w < 50u || cached_power_w > 120u ||
      buffer_energy_j > 60u)
  {
    return;  /* Do not invent a replacement for unsupported referee data. */
  }

  const uint8_t data[5] = {
    1u, 0u, (uint8_t)cached_power_w,
    (uint8_t)(buffer_energy_j & 0xffu),
    (uint8_t)(buffer_energy_j >> 8)
  };
  /* No wait, retry loop, periodic sender, or floating-point calculation. */
  (void)Can_TrySendStandard(0x067u, data, sizeof(data));
}

void Bridge_OnRefereeTimeout(void)
{
  have_power = false;
}
```

For low energy-message latency, keep the UART/DMA callback bounded, wake the parser promptly, and enqueue CAN directly after validating/decoding `0x0202`. Give the parser enough scheduling priority to avoid delays behind display/background work while respecting other real-time tasks. DMA reception/IDLE detection, scheduling, parsing, mailbox availability, and CAN arbitration still contribute to end-to-end latency; a direct enqueue alone does not establish a measured latency bound.

### Working STM32F407 bridge reference

The [DevC bridge implementation](https://github.com/nuscaliburrobotics/robot_firmware/blob/65ce14ec16f90c415335a2d7d0ea9d67d77b3261/Core/Tasks/Src/referee_supercap_bridge.c) and [integration notes](https://github.com/nuscaliburrobotics/robot_firmware/blob/65ce14ec16f90c415335a2d7d0ea9d67d77b3261/docs/REFEREE_SUPERCAP_BRIDGE.md) provide a working HAL example. Relevant commits are:

- [`65ce14ec`: reduce latency, reduce spam](https://github.com/nuscaliburrobotics/robot_firmware/commit/65ce14ec16f90c415335a2d7d0ea9d67d77b3261): power-only caching, energy-triggered forwarding to CAN1 and CAN2, referee task priority 6, and DMA half-transfer interrupt handling after re-arm.
- [`92a18bd3`: remove the periodic disable packet](https://github.com/nuscaliburrobotics/robot_firmware/commit/92a18bd3c113159d4772a24eee4f4ada3e5fa3c6): let SCV2 handle missing commands.

That implementation forwards the low byte of cached power without range validation; the small example above checks SCV2's accepted range before narrowing. Its existing 1 s no-UART-notification timeout invalidates both cached fields; it has no separate power-packet age timeout while other UART packets continue arriving. This bridge timeout is distinct from SCV2's 300 ms command freshness window. Forwarding is attempted on both buses independently; a busy/disconnected bus must not block the other bus.

The receiver's authoritative contract is implemented in [can_protocol.c](Core/Src/can_protocol.c), with field definitions in [can_protocol.h](Core/Inc/can_protocol.h) and accepted ranges in [command_inputs.h](Core/Inc/command_inputs.h).

## Telemetry from SCV2: `0x077`

The frame has eight payload bytes, but five logical items: three 16-bit measurements, one reserved byte, and one status byte.

### Frame contract

- Format: Classic CAN data frame (not CAN FD and not a remote frame)
- Identifier: standard 11-bit ID `0x077`
- DLC: 8 bytes
- Nominal bus rate: 1 Mbit/s
- Nominal update rate: 500 Hz
- Multi-byte order: little-endian (least-significant byte first)

The update rate is task-scheduled and best effort. A receiver must tolerate jitter and missing frames rather than assuming that a frame arrives at every exact two-millisecond interval.

| Byte(s) | Logical field | Raw type | Scale | Conversion |
|---|---|---|---|---|
| 0–1 | Load power | `uint16_t` | 0.1 W/count | `p_load_W = raw / 10.0` |
| 2–3 | Capacitor voltage | `uint16_t` | 0.1 V/count | `v_cap_V = raw / 10.0` |
| 4–5 | Measured converter output current | signed 16-bit two's complement | 0.1 A/count | `i_out_A = signed_raw / 10.0` |
| 6 | Reserved | `uint8_t` | — | Ignore; currently transmitted as zero |
| 7 | Status | `uint8_t` bitmask | — | Decode the status bits below |

The unsigned fields represent `0` through `6553.5` W/V. Negative load power or capacitor voltage is transmitted as zero, and larger values saturate at `6553.5`. Measured output current represents `-3276.8` through `3276.7` A. Positive current charges the capacitor and negative current discharges it. SCV2 reports `g_latest.i_out`, and reports zero while SWEN is low because the monitor signal is not considered valid while the converter is disabled.

#### Status byte

| Bit | Mask | Meaning when set |
|---:|---:|---|
| 0 | `0x01` | Vbus over-voltage fault latched |
| 1 | `0x02` | Vcap over-voltage fault latched |
| 2 | `0x04` | A valid CAN command was accepted within the last 300 ms |
| 3–7 | — | Reserved; ignore unknown bits |

The fault flags stay latched during the configured recovery interval. Downstream code should test masks rather than compare the complete status byte to a fixed value, so future status bits remain compatible.

### Portable C decoder

The example keeps the measurements in fixed-point deci-units. This avoids floating-point work in an interrupt and preserves the exact transmitted values. Convert to `float` later if the application needs engineering units.

```c
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum
{
  SCV2_TELEMETRY_CAN_ID = 0x077u,
  SCV2_STATUS_VBUS_OVP = 1u << 0,
  SCV2_STATUS_VCAP_OVP = 1u << 1,
  SCV2_STATUS_COMMAND_FRESH = 1u << 2,
};

typedef struct
{
  uint16_t p_load_dW;  /* 0.1 W/count */
  uint16_t v_cap_dV;   /* 0.1 V/count */
  int32_t i_out_dA;    /* 0.1 A/count; positive charges the capacitor */
  uint8_t status;
  bool vbus_ovp;
  bool vcap_ovp;
  bool command_fresh;
} scv2_telemetry_t;

static uint16_t read_u16_le(const uint8_t *bytes)
{
  return (uint16_t)bytes[0] | ((uint16_t)bytes[1] << 8);
}

static int32_t read_i16_le(const uint8_t *bytes)
{
  const uint16_t raw = read_u16_le(bytes);
  return ((raw & 0x8000u) != 0u) ? ((int32_t)raw - 65536L) : (int32_t)raw;
}

bool Scv2Telemetry_Decode(uint32_t identifier,
                          bool is_extended_id,
                          bool is_remote_frame,
                          uint8_t dlc_bytes,
                          const uint8_t *data,
                          scv2_telemetry_t *telemetry)
{
  if ((identifier != SCV2_TELEMETRY_CAN_ID) || is_extended_id ||
      is_remote_frame || (dlc_bytes != 8u) ||
      (data == NULL) || (telemetry == NULL))
  {
    return false;
  }

  telemetry->p_load_dW = read_u16_le(&data[0]);
  telemetry->v_cap_dV = read_u16_le(&data[2]);
  telemetry->i_out_dA = read_i16_le(&data[4]);
  /* data[6] is reserved and deliberately ignored. */
  telemetry->status = data[7];
  telemetry->vbus_ovp = (data[7] & SCV2_STATUS_VBUS_OVP) != 0u;
  telemetry->vcap_ovp = (data[7] & SCV2_STATUS_VCAP_OVP) != 0u;
  telemetry->command_fresh = (data[7] & SCV2_STATUS_COMMAND_FRESH) != 0u;
  return true;
}
```

After decoding, engineering-unit access is straightforward:

```c
const float p_load_w = (float)telemetry.p_load_dW * 0.1f;
const float v_cap_v = (float)telemetry.v_cap_dV * 0.1f;
const float i_out_a = (float)telemetry.i_out_dA * 0.1f;
```

Do not cast the eight-byte payload directly to a packed C struct. Explicit byte decoding works regardless of the downstream MCU's alignment rules and makes the wire endianness unambiguous.

### Worked frame

Given this payload:

```text
88 13 2C 01 9C FF 00 03
```

- Load power raw: `0x1388 = 5000`, therefore `500.0 W`
- Capacitor voltage raw: `0x012C = 300`, therefore `30.0 V`
- Measured output current raw: `0xFF9C = -100`, therefore `-10.0 A` (discharging)
- Reserved byte: `0x00`
- Status: `0x03`, so both Vbus and Vcap over-voltage flags are set

### Receiver integration guidance

1. Configure the downstream CAN peripheral for 1 Mbit/s Classic CAN and accept standard identifier `0x077` with DLC 8.
2. Reject extended, remote, and wrong-DLC frames before decoding.
3. In the receive ISR/callback, copy or decode the complete frame and record its arrival timestamp. Publish the result to task code using the downstream firmware's normal mailbox, critical-section, or double-buffer mechanism.
4. Keep the fixed-point values when possible; divide by ten only at display or control boundaries.
5. Ignore byte 6 and unrecognized status bits for forward compatibility.
6. Detect stale telemetry using the recorded arrival timestamp and a timeout selected for the downstream application's safety requirements. The SCV2 wire protocol does not impose a universal receiver timeout.
