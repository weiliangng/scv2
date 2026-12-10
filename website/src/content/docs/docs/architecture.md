---
title: System architecture
description: Repositories, firmware targets, telemetry streams, and tooling across the SCV2 stack.
sidebar:
  order: 2
---

SCV2 spans three repositories coordinated by shared wire formats and a pinned firmware bundle manifest.

## Repositories

| Repository | Target | Role |
|---|---|---|
| [`scv2`](https://github.com/weiliangng/scv2) | STM32G431xB | Converter firmware, CAN/UART/USB interfaces, host `simulation/`, `provisioning/`, and `releases/` |
| [`scv2-dashboard`](https://github.com/weiliangng/scv2-dashboard) | Windows x64 / Python 3.14 | Desktop PyQt6/PyQtGraph client: `Setup`, `HUD`, `Graphs`, `Test Lab`, and `Board calibration` |
| [`ESP-Serial-Bridge`](https://github.com/weiliangng/ESP-Serial-Bridge) | ESP32 (`esp32dev`) | Read-only Wi-Fi TCP bridge (`2.2.0-readonly-rc2`) forwarding USART1 `T1`/`T2`/`D1` over `W1` envelopes |

## Signal and telemetry flow

![SCV2 bench and robot wiring topology linking the controller, supercapacitor bank, power distribution, referee system, and telemetry interfaces.](/scv2/assets/scv2-harness-diagram.jpg)

```text
Referee / Robot ──(USART3 115200 / CAN 1 Mbit/s)──▶ SCV2 (STM32G431xB)
                                                       │
       ┌───────────────────────────────────────────────┴──────────────────────┐
       ▼ (USB CDC CLI + optional mirror)                                      ▼ (USART1 TX PA9, 921600 8-N-1)
  SCV2-Dashboard (USB)                                                ESP-Serial-Bridge (GPIO16 RX)
                                                                              │ (Wi-Fi TCP 192.168.4.1:8881, 100 ms W1 batches)
                                                                              ▼
                                                                      SCV2-Dashboard (Wi-Fi TCP)
```

## Subsystems in `scv2`

- **Firmware (`Core/`)**: 50 kHz control loop, protection interlocks, crash journal (flash pages 58–59), and alternating calibration EEPROM checkpoints (flash pages 60–63).
- **Provisioning (`provisioning/stm32g431xb.json`)**: Target flash layout (`128 KiB` flash, `116 KiB` max application at `0x08000000`), preserved pages `58–63`, and option-byte policy (`nSWBOOT0=0`, `nBOOT0=1`, `nBOOT1=1`).
- **Host simulation (`simulation/`)**: Python and native C parity tests for adaptive control math, packet holdover, buffer safety, crash journal, and NVM maintenance.
- **Releases (`releases/bringup-2026-12-09/`)**: Directly committed `SCV2_Firmware.bin` (`103,860` bytes), ELF/HEX, `manifest.json`, and `SHA256SUMS`.

## Subsystems in `scv2-dashboard`

- **Setup**: Downloads pinned STM32 and ESP32 binaries from `firmware/bundle.json`, verifies SHA-256 checksums, flashes with DC bus off, and checks `D1` identity.
- **HUD & Graphs**: Displays capacitor energy, bus/cap gauges, and a 30 s oscilloscope sweep at up to 15 Hz.
- **Test Lab**: Runs the 60 s startup drive and 210 s calibration/retention sequence, plus real robot recording playback.
- **Board calibration**: Saves, loads, resets, and checkpoints the four learned calibration parameters over USB CDC.

## Subsystems in `ESP-Serial-Bridge`

- **Wireless TCP (`SCV2_WIRELESS_TCP`)**: Captures `T1`, `T2`, and `D1` on `GPIO16` at `921600` baud, timestamps each line with ESP monotonic microseconds, and sends 100 ms `W1` batches on `192.168.4.1:8881` (AP `SCV2-Bridge-<MAC>`, password `33013401`).
- **HTTP status**: `http://192.168.4.1/status` returns JSON version, MAC, boot ID, uptime, capture/drop counts, and stack/CPU diagnostics with a 250 ms service deadline.
- **Legacy UDP**: Port `14551` raw broadcast mode (no timestamps or retransmission).
