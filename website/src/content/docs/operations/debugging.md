---
title: Debugging & testing
description: Firmware flashing, dashboard Setup and Test Lab, board calibration, and fault diagnosis.
sidebar:
  order: 1
---

Start diagnosis with observation. Record `status` and telemetry before changing control modes or calibration.

## First response

1. Close other programs holding the SCV2 COM port.
2. Open the [USB CLI](../../api/usb-cli/) and run:

   ```text
   telemetry off
   status
   ```

3. Inspect faults, UVLO, stale inputs, capacitor-voltage lockout, power direction, and switching timers.

## Flashing verified firmware (`bringup-2026-12-09`)

`SCV2-Dashboard` **Setup** downloads and verifies the pinned firmware pair from `firmware/bundle.json`:

| Target | Image | Address | Preserved / Policy |
|---|---|---|---|
| **STM32G431xB** (`scv2`) | `SCV2_Firmware.bin` (`103,860` B) | `0x08000000` | Preserve pages `58–63` (crash journal + calibration); no mass erase; `nSWBOOT0=0, nBOOT0=1, nBOOT1=1`; **DC bus off** |
| **ESP32** (`ESP-Serial-Bridge`) | `ESP_Bridge_Full.bin` | `0x00000000` | Full image (`4 MB` flash, `dio`, `40m`); overwrites NVS |

Verify `D1` build tag (`2DF9BBF6`), board UID, fresh `T2`, UVLO active, and `SWEN` off after programming.

## `SCV2-Dashboard` workflows

- **HUD & Graphs**: `HUD` renders capacitor energy, potential-power overlay, output current, gauges, and protection lights. `Graphs` runs a 30 s oscilloscope sweep at up to 15 Hz across fixed axes (`0–70 J`, `0–30 V`, `−50–400 W`, `−260–260 W`).

![SCV2-Dashboard Graphs tab showing live 30 s oscilloscope traces for virtual energy buffer, V_Cap, P_Chassis/P_Limit, and P_Cap/P_Req.](/scv2/assets/dashboard-graphs.png)

- **Readouts**: Displays raw ADC counts, DAC values, capacitor health metrics, CAN/UART freshness, and learned calibration constants.

![SCV2-Dashboard Readouts tab showing live ADC/DAC values, physical I/O, control/safety flags, CAN/UART freshness, and learned constants.](/scv2/assets/dashboard-readouts.png)

- **Test Lab**: Runs the 60 s startup drive and 210 s calibration/retention sequence against adaptive algorithms, plus real robot recording playback.

![SCV2-Dashboard Test Lab tab showing a 60 s startup simulation and passive robot telemetry playback.](/scv2/assets/dashboard-testlab.png)

- **Board calibration**: Requires USB CDC with fresh `T2`, **DC bus off (UVLO active)**, and **`SWEN` off**. Supports saving/loading JSON calibration maps (`calibrations/`), resetting learned gains/offsets to `(1, 0)` across both flash checkpoints, and triggering a durable checkpoint (waits for `|P_load| < 10 W` for 3 s).

## `SWEN` remains low

An `ok` CLI response does not override protection. Confirm all seven conditions in `status`:

1. Selected mode consumes the active command source.
2. `Safety flag (is_safe)` is `1`.
3. No fault is latched.
4. Input undervoltage lockout (UVLO) is clear.
5. Capacitor voltage allows the requested power direction.
6. Pushbutton has not latched an off request.
7. Minimum on/off switching timers have elapsed.

## Host simulation and parity suite

Run host-side C/Python parity, crash-journal, holdover, and NVM tests from `scv2/simulation/`:

- [`scv2/simulation/README.md`](https://github.com/weiliangng/scv2/blob/main/simulation/README.md)
- [`scv2-dashboard/docs/TEST_LAB.md`](https://github.com/weiliangng/scv2-dashboard/blob/main/docs/TEST_LAB.md)
- [`scv2/CLI_GUIDE.md`](https://github.com/weiliangng/scv2/blob/main/CLI_GUIDE.md)
