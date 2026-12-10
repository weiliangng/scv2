---
title: Introduction
description: What SCV2 does, how the energy buffer works, and where to start.
sidebar:
  order: 1
---

SCV2 is a bidirectional switching converter that manages a physical supercapacitor energy buffer for power-limited robot chassis motors.

## The energy problem

The RoboMaster referee system caps chassis motor power at **50–120 W** across robot levels 1–10 and provides a **60 J** virtual buffer for short bursts:

```text
60 W excess × 1 s = 60 J
```

When chassis demand drops below the limit, surplus allowance refills the virtual buffer. Depleting the virtual buffer triggers a 5 s chassis power cut.

## What SCV2 adds

SCV2 measures chassis voltage and current. Below the referee power limit, surplus allowance charges a 5–30 V supercapacitor bank. Above the limit, SCV2 discharges the bank to supply the difference.

A 2,000 J bank yields **1,200–1,400 J** of usable energy after conversion losses and operating voltage bounds.

## Integration paths

| Goal | Document |
|---|---|
| Understand repositories and data flow | [System architecture](../architecture/) |
| Mount and commission hardware | [Installation](../installation/) |
| Confirm electrical limits | [Technical specifications](../specifications/) |
| Integrate CAN, UART, or USB CLI | [Interfaces overview](../../api/overview/) |
| Connect USB, UART, or Wi-Fi telemetry | [Telemetry transports](../../api/telemetry/) |
| Flash, calibrate, or diagnose faults | [Debugging & testing](../../operations/debugging/) |

:::note[Port convention]
**IN** is the chassis-bus port (12–28 V). **OUT** is the supercapacitor port (5–30 V). Power flow is bidirectional: positive power charges OUT from IN; negative power supports IN from OUT.
:::
