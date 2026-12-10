---
title: Operating envelope
description: Input-current, output-current, and power limits across the operating voltage range.
sidebar:
  order: 2
---

SCV2 power transfer is bounded by the lowest magnitude of three limits:

1. **±10 A** chassis-bus current (`IN`)
2. **±15 A** supercapacitor current (`OUT`)
3. **±240 W** programmed power limit

## 24 V chassis bus

![SCV2 power transfer envelope at a 24 V chassis bus. Transfer is limited by 15 A supercapacitor current below 16 V and by 240 W above 16 V.](/scv2/assets/power-envelope-24v.png)

Below 16 V at the supercapacitor port, the ±15 A OUT-port current limit bounds transferable power. Above 16 V, the ±240 W power limit dominates.

## Full voltage range

![Maximum SCV2 power transfer by chassis-bus voltage and supercapacitor voltage, showing input-current, output-current, and 240 W limits.](/scv2/assets/maximum-power-transfer.png)

:::note
Actual power transfer is further constrained by control policy, voltage limits, active protection faults, thermal state, and capacitor degradation foldback.
:::
