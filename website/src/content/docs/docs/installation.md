---
title: Installation
description: Mount, wire, and commission an SCV2 controller and supercapacitor bank.
sidebar:
  order: 3
---

:::caution[Verify hardware drawings]
Confirm mounting dimensions, connector pinouts, fuse ratings, and polarity against the released schematic and PCB files (`ProPrj_supercap v0.1_2026-02-15.epro`) before applying power.
:::

## Prerequisites

- SCV2 controller flashed with verified firmware (`bringup-2026-12-09` or later)
- 5–30 V supercapacitor bank
- 12–28 V chassis bus or current-limited bench supply
- Rated wiring, connectors, fuse, and accessible hardware shutdown switch
- CAN (1 Mbit/s) and/or referee UART (115200 8-N-1) harness
- USB data cable for CLI diagnostics

## Mechanical checklist

![3D render of the SCV2 controller PCB showing the inductor, power MOSFETs, electrolytic bulk capacitors, XT30/XT60 power ports, USB-C, and signal headers.](/scv2/assets/scv2-controller-3d.jpg)

![3D render of the SCV2 10-cell supercapacitor bank with XT60 connector and mounting holes.](/scv2/assets/scv2-capbank-3d.jpg)

1. Bolt the controller and capacitor bank rigidly to withstand chassis impact.
2. Add strain relief at every connector.
3. Maintain clearance between exposed conductors and conductive chassis parts.
4. Route CAN, UART, and USB leads away from high-current switching paths.
5. Keep the primary power disconnect accessible during bench testing.

## Electrical checklist

![SCV2 top-view board layout in SCV2-Dashboard HUD showing CAP, LOAD, BUS, UART, CAN, USB, and ESP RX connectors alongside live gauges and link indicators.](/scv2/assets/hud-demo.png)

1. Verify chassis bus voltage is within **12–28 V**.
2. Verify capacitor bank voltage is within **5–30 V**.
3. Confirm polarity on both IN and OUT ports before mating connectors.
4. Confirm fuse rating and shutdown path.
5. Connect CAN at **1 Mbit/s** and/or referee UART at **115200 8-N-1**.
6. For wireless telemetry, connect `U13` pin 1 (`AGND`) to ESP `GND` and `U13` pin 4 (`PA9` / `USART1_TX`) to ESP `GPIO16`; leave `3V3D` disconnected while powering the ESP over USB.

See [Technical specifications](../specifications/) for full electrical limits.

## First power-up

1. Power the IN port from a current-limited supply with a known load.
2. Keep the switch-enable (`SWEN`) request off.
3. Open the [USB CLI](../../api/usb-cli/) and run:

   ```text
   telemetry off
   help
   status
   ```

4. Confirm bus voltage, capacitor voltage, safety flag, faults, and physical `SWEN` pin state.
5. Confirm the active control source matches your robot configuration.
6. Enable the power stage only after `status` and physical measurements agree.

:::danger[Command acceptance is not output confirmation]
An `ok` CLI response confirms only that firmware parsed the command. Faults, UVLO, capacitor-voltage lockout, and switching timers still hold `SWEN` low. Verify physical state with `status`.
:::

## Competition sign-off

- Controller and bank mounted with connector strain relief
- Polarity, fuse, and shutdown path verified
- CAN and referee UART links verified
- Zero unexpected faults in `status`
- Robot firmware handles stale or missing CAN telemetry frames
