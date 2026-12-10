---
title: USB CLI
description: Connect to SCV2 over USB CDC and run diagnostic, control, and calibration commands.
sidebar:
  order: 3
---

The USB CDC command-line interface exposes live measurements, controller state, mode overrides, and calibration commands.

:::danger[Power hardware]
`ctrl`, `pset`, and `swen` alter power-stage behavior. `gpio`, `dac`, and `cal` write hardware outputs or calibration directly. Run them only with a current-limited supply, a known load, and an accessible disconnect.
:::

## Serial settings

SCV2 enumerates on Windows 10/11 as `STM32 Virtual ComPort (COMx)` or `USB Serial Device (COMx)`.

| Setting | Value |
|---|---|
| Speed | 115200 (host convention; USB CDC ignores physical baud) |
| Format | 8-N-1, no flow control |

## First-session sequence

```text
telemetry off
help
status
```

`status` averages 1,000 samples (~1 s) and prints mode, physical `SWEN` pin state, faults, lockouts, voltages, currents, energy, power setpoint, active source, and peripheral diagnostics.

![SCV2-Dashboard USB CLI tab showing full averaged status output from a connected board.](/scv2/assets/dashboard-cli.png)

## Commands

| Command | Action | Scope |
|---|---|---|
| `help` | List commands | Read-only |
| `status` | Print averaged controller and diagnostic state | Read-only |
| `telemetry on\|off\|toggle` | Toggle USB `T1`/`T2`/`D1` mirror | Diagnostic |
| `ctrl external\|manual\|measure\|direct` | Select controller mode | Control |
| `pset <watts>` | Set manual power (`−240` to `+240` W) | Control |
| `swen 0\|1` | Publish manual switch-enable request | Control |
| `gpio write <PIN> <0\|1>` | Write MCU GPIO | Expert |
| `gpio toggle <PIN>` | Toggle MCU GPIO | Expert |
| `dac set <1\|3> <1\|2> <0..4095>` | Write raw DAC value | Expert |
| `cal set <NAME> <VALUE>` | Update active calibration in RAM | Calibration |
| `cal load` | Reload saved calibration from flash | Calibration |
| `cal save` | Persist active calibration to flash | Calibration |

## Controller modes

| Mode | Behavior |
|---|---|
| `external` | Referee UART first, then CAN, then no source (boot default) |
| `manual` | Uses `pset` and `swen` with physical pushbutton |
| `measure` | Measurements active; `SWEN` forced off |
| `direct` | Enables guarded power-stage GPIOs and DAC1 for bench testing |

Switching modes resets the pushbutton `SWEN` request to off. Faults and UVLO override all modes, including `direct`.

## Manual-test pattern

```text
swen 0
pset 80
ctrl manual
status
swen 1
status
swen 0
ctrl external
status
```

Always set `swen 0` before returning to `external` mode, then verify `SWEN` state in `status`.

## Input rules

- Commands and arguments are lowercase and case-sensitive; calibration names are uppercase; GPIO names are case-insensitive (`PB4` = `b4`).
- Up/Down browse command history; `Ctrl+C` clears the current line.
- Line limit: 119 characters, 15 tokens.

Full calibration keys and GPIO guards are documented in [`CLI_GUIDE.md`](https://github.com/weiliangng/scv2/blob/main/CLI_GUIDE.md).
