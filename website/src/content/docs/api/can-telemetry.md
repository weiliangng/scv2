---
title: CAN telemetry
description: Classic CAN 0x077 fast electrical telemetry and fault-status frame specification.
sidebar:
  order: 2
---

SCV2 transmits one Classic CAN frame (`0x077`) with load power, capacitor voltage, output current, and latched fault flags.

## Frame contract

| Property | Value |
|---|---|
| Format | Classic CAN data frame (not CAN FD, not remote) |
| Identifier | Standard 11-bit ID `0x077` |
| DLC | 8 bytes |
| Bus rate | 1 Mbit/s |
| Update rate | 500 Hz nominal (task-scheduled) |
| Byte order | Little-endian |

Receivers must tolerate frame jitter and dropped frames instead of assuming a strict 2 ms period.

## Payload

| Bytes | Field | Type | Scale | Formula |
|---|---|---|---|---|
| 0–1 | Load power | `uint16_t` | 0.1 W/count | `p_load_W = raw / 10.0` |
| 2–3 | Capacitor voltage | `uint16_t` | 0.1 V/count | `v_cap_V = raw / 10.0` |
| 4–5 | Output current | `int16_t` (two's complement) | 0.1 A/count | `i_out_A = signed_raw / 10.0` |
| 6 | Reserved | `uint8_t` | — | `0x00`; ignore |
| 7 | Status | `uint8_t` bitmask | — | Bitmask below |

Unsigned fields saturate at `0–6553.5` W/V. Positive output current charges the capacitor; negative current discharges it. Output current reads `0` while `SWEN` is low.

## Status byte

| Bit | Mask | Meaning when set |
|---:|---:|---|
| 0 | `0x01` | Vbus overvoltage fault latched |
| 1 | `0x02` | Vcap overvoltage fault latched |
| 2 | `0x04` | Valid CAN command accepted within the last 300 ms |
| 3–7 | — | Reserved; ignore |

Mask individual bits (`status & mask`) instead of comparing the full byte.

## C decoder

```c
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum {
  SCV2_TELEMETRY_CAN_ID = 0x077u,
  SCV2_STATUS_VBUS_OVP = 1u << 0,
  SCV2_STATUS_VCAP_OVP = 1u << 1,
  SCV2_STATUS_COMMAND_FRESH = 1u << 2,
};

typedef struct {
  uint16_t p_load_dW;
  uint16_t v_cap_dV;
  int32_t i_out_dA;
  uint8_t status;
  bool vbus_ovp;
  bool vcap_ovp;
  bool command_fresh;
} scv2_telemetry_t;

static uint16_t read_u16_le(const uint8_t *bytes) {
  return (uint16_t)bytes[0] | ((uint16_t)bytes[1] << 8);
}

static int32_t read_i16_le(const uint8_t *bytes) {
  const uint16_t raw = read_u16_le(bytes);
  return ((raw & 0x8000u) != 0u) ? ((int32_t)raw - 65536L) : (int32_t)raw;
}

bool Scv2Telemetry_Decode(uint32_t identifier,
                          bool is_extended_id,
                          bool is_remote_frame,
                          uint8_t dlc_bytes,
                          const uint8_t *data,
                          scv2_telemetry_t *telemetry) {
  if ((identifier != SCV2_TELEMETRY_CAN_ID) || is_extended_id ||
      is_remote_frame || (dlc_bytes != 8u) ||
      (data == NULL) || (telemetry == NULL)) {
    return false;
  }

  telemetry->p_load_dW = read_u16_le(&data[0]);
  telemetry->v_cap_dV = read_u16_le(&data[2]);
  telemetry->i_out_dA = read_i16_le(&data[4]);
  telemetry->status = data[7];
  telemetry->vbus_ovp = (data[7] & SCV2_STATUS_VBUS_OVP) != 0u;
  telemetry->vcap_ovp = (data[7] & SCV2_STATUS_VCAP_OVP) != 0u;
  telemetry->command_fresh = (data[7] & SCV2_STATUS_COMMAND_FRESH) != 0u;
  return true;
}
```

## Example frame

```text
88 13 2C 01 9C FF 00 03
```

- Load power: `0x1388 = 5000` → `500.0 W`
- Capacitor voltage: `0x012C = 300` → `30.0 V`
- Output current: `0xFF9C = -100` → `-10.0 A` (discharging)
- Reserved: `0x00`
- Status: `0x03` → `vbus_ovp` and `vcap_ovp` set
