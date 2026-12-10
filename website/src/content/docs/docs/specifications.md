---
title: Technical specifications
description: Electrical limits, sign conventions, control modes, and protection interlocks.
sidebar:
  order: 1
---

## Electrical limits

| Port / Metric | Parameter | Specification |
|---|---|---|
| **IN — chassis bus** | Voltage | 12–28 V |
| | Current limit | −10 to +10 A (programmable in debug mode) |
| | Power setpoint | −240 to +240 W in 1 W steps |
| | Reverse-flow clamp | 26.2 V if battery disconnects during reverse power |
| **OUT — supercapacitor** | Voltage | 5–30 V (digitally programmable) |
| | Current limit | −15 to +15 A (fixed) |
| **Response** | Load-step settling | &lt;1 ms; 150 μs typical |
| **Efficiency** | Peak conversion efficiency | 97% |
| **Energy** | Supported bank | Up to 2,000 J stored |
| | Usable energy | 1,200–1,400 J |

## Sign convention

- **Positive power / current**: flows from IN to OUT (charges the supercapacitor bank).
- **Negative power / current**: flows from OUT to IN (supports the chassis bus).

## Control modes

- Constant input-power regulation
- Constant-current / constant-voltage (CC/CV) charging
- Digitally programmable capacitor target voltage
- External control via referee UART (`USART3`) or Classic CAN
- `manual` and `measure` modes for bench commissioning
- `direct` mode for guarded GPIO and DAC bench control

## Protection interlocks

- Short-circuit current limiting
- Overvoltage shutdown on IN and OUT ports (latched status)
- IN-port undervoltage lockout (UVLO)
- Capacitor degradation detection and charge-voltage foldback
- Reverse-backfeed ("zombie power") prevention

:::caution
The power stage tolerates hot-plugging the source or capacitor bank, but hot-plugging is not a normal operating or shutdown procedure.
:::

## Related reference

## PCB layout and drill tables

![SCV2 controller PCB copper layout and drill schedule.](/scv2/assets/scv2-controller-layout.jpg)

![SCV2 supercapacitor bank PCB copper layout and drill schedule.](/scv2/assets/scv2-capbank-layout.jpg)

- [Operating envelope](../operating-envelope/)
- [Interfaces overview](../../api/overview/)
- [CAN telemetry status bits](../../api/can-telemetry/#status-byte)
