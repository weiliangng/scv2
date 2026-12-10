---
title: Frequently asked questions
description: Direct answers on SCV2 hardware, interfaces, firmware flashing, and telemetry.
sidebar:
  order: 1
---

## Why is `SWEN` off after an `ok` command?

`ok` means firmware parsed the command. Faults, UVLO, stale inputs, capacitor-voltage lockout, direction rules, or minimum switching timers hold the physical `SWEN` pin low. Run `status` to see the blocking condition.

## Can `SCV2-Dashboard` and a serial terminal share one COM port?

No. Windows allows one owner per COM port. Disconnect the dashboard before opening PuTTY or another terminal.

## Does USB baud rate affect transfer speed?

No. USB CDC ignores the terminal baud setting; `115200` is the host convention. `USART1` (`PA9`) physically operates at `921600` baud, 8-N-1.

## Why does `external` mode report no source?

`external` mode requires a fresh referee UART (`USART3`) or CAN command. It selects fresh referee UART first, then fresh CAN, and enters no-source state when both expire.

## Why does ESP32 Wi-Fi TCP show `ESP: ... Hz` without absolute latency?

`ESP-Serial-Bridge` timestamps each `USART1` line with 64-bit ESP monotonic microseconds (`capture_us`). Without clock synchronization between the ESP32 and PC, absolute delivery age is unknown; the dashboard uses `capture_us` for sample spacing and `T1.seq` for end-to-end continuity.

## Does flashing firmware erase calibration?

No, when programmed with the `bringup-2026-12-09` profile (`mass_erase: false`, preserving STM32 flash pages `58–63`). Never run a full-chip mass erase on a calibrated board.

## Can hot-plugging be used as the power switch?

No. The hardware tolerates hot-plug events, but normal operation requires a rated fuse and dedicated hardware disconnect.
