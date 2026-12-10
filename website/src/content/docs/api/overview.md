---
title: Interfaces overview
description: Referee UART, Classic CAN, telemetry UART, and USB CDC interfaces on SCV2.
sidebar:
  order: 1
---

SCV2 separates robot control, telemetry streaming, and bench diagnostics across four hardware interfaces.

## Interface matrix

| Interface | Configuration | Direction | Function |
|---|---|---|---|
| **Referee UART** | `USART3`, 115200 8-N-1 | Receive | Referee power limit and buffer energy |
| **CAN** | Classic CAN, 1 Mbit/s | Bidirectional | Robot commands and 500 Hz `0x077` telemetry |
| **Telemetry UART** | `USART1` TX on `PA9` (`U13` pin 4), 921600 8-N-1 | Transmit | Always-on `T1` (69 fields), `T2` (93 fields), `D1` (21 fields) |
| **USB CDC** | Virtual COM port | Bidirectional | Interactive CLI and optional `T1`/`T2`/`D1` mirror |

## External control-source priority

In `external` mode, SCV2 selects the active command source in strict order:

1. Fresh referee UART command
2. Fresh CAN command
3. No-source state when neither input is fresh

Protection interlocks (faults, UVLO, capacitor-voltage lockout, direction rules, and minimum switching timers) override command acceptance and hold `SWEN` low.

## Interface selection

- **Robot control**: Use **CAN** for robot commands and 500 Hz `0x077` telemetry. Use **referee UART** (`USART3`) to ingest referee power and buffer energy directly.
- **Continuous telemetry**: Use **USART1 (`PA9`)** at 921600 baud (3.3 V logic) to feed a direct UART adapter or `ESP-Serial-Bridge` (`GPIO16`).
- **Bench & pit CLI**: Use **USB CDC** for `status`, `ctrl`, `cal`, and `SCV2-Dashboard` board calibration. Only one host application can own a COM port at a time.

## Next

- [CAN telemetry](../can-telemetry/)
- [USB CLI](../usb-cli/)
- [Telemetry transports](../telemetry/)
