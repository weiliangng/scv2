---
title: Telemetry transports
description: Stream T1, T2, and D1 telemetry over USB CDC, USART1, or ESP-Serial-Bridge Wi-Fi TCP.
sidebar:
  order: 4
---

SCV2 emits three comma-separated telemetry records:

- **`T1`** (69 fields, ~100 Hz): power, voltage, current, energy, mode, and fault state.
- **`T2`** (93 fields, ~100 Hz): learned calibration parameters, DAC coefficients, observation counts, PI state, and persistence flags.
- **`D1`** (21 fields, ~1 Hz): 8-hex build tag, 24-hex STM32 UID, reset flags, and calibration excitation evidence.

## Transport matrix

| Transport | Endpoint / Port | Format | Notes |
|---|---|---|---|
| **Board USB CDC** | `COMx` (115200 convention) | Raw `T1`/`T2`/`D1` | Controlled by `telemetry on\|off\|toggle`; supports CLI & Board calibration |
| **External USART1** | `PA9` (`U13` pin 4), 921600 8-N-1, 3.3 V | Raw `T1`/`T2`/`D1` | Always-on TX; receive-only (no CLI) |
| **ESP32 Wi-Fi TCP** | `192.168.4.1:8881` | `W1` envelopes (100 ms batch) | `ESP-Serial-Bridge` `2.2.0-readonly-rc2`; one receive-only viewer |
| **Legacy ESP UDP** | Port `14551` | Raw `T1` | Un-timestamped, un-retransmitted |

## USB CDC (`scv2-dashboard`)

Connect via USB data cable. `SCV2-Dashboard` sends `telemetry on` when **Enable USB telemetry while connected** is checked. Only one application can own a COM port at a time; close serial terminals before connecting the dashboard.

## External USART1 (`PA9`)

1. Connect a 3.3 V USB-to-UART adapter RX to `PA9` (`U13` pin 4) and `GND` to `U13` pin 1 (`AGND`).
2. Do not drive `PA9` or apply 5 V logic.
3. Open at `921600` baud, 8-N-1.

## ESP32 Wi-Fi TCP (`ESP-Serial-Bridge`)

[`ESP-Serial-Bridge`](https://github.com/weiliangng/ESP-Serial-Bridge) (`2.2.0-readonly-rc2`, `espressif32@7.0.1`) reads `USART1` on `GPIO16` at `921600` baud and wraps each line in a `W1` envelope:

```text
W1,<boot_id>,<capture_us>,<prepared_us>,<bridge_drops>,<T1|T2|D1 record>\n
```

- **AP SSID**: `SCV2-Bridge-<last 3 AP MAC bytes>` (default password `33013401`).
- **Stream**: Connect **Wi-Fi TCP (100 ms)** in `SCV2-Dashboard` to `192.168.4.1:8881`.
- **Timing**: `SCV2-Dashboard` plots sample spacing from `capture_us` (64-bit ESP monotonic microseconds), preserving 10 ms sample spacing across 100 ms TCP batches.
- **Diagnostics**: `http://192.168.4.1/status` returns JSON with firmware `source_id`, MAC, `boot_id`, uptime, `rx_bytes`, `uart_errors`, `bridge_drops`, `max_capture_us`, and `rx_stack_free_bytes` (250 ms HTTP deadline).
- **Read-only boundary**: No TCP input is forwarded to the STM32.

See [`scv2-dashboard/docs/SETUP.md`](https://github.com/weiliangng/scv2-dashboard/blob/main/docs/SETUP.md) for dashboard connection setup.
