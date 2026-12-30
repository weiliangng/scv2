# Technical documentation

## Required SCV2 boot option bytes (STM32G431xB)

| Option | Required value |
| --- | --- |
| **nSWBOOT0** | **0 (unchecked)** |
| **nBOOT0** | **1 (checked)** |
| **nBOOT1** | **1 (checked)** |

These select application flash at reset independently of PB8/BOOT0, which SCV2
uses for CAN RX. In particular, **uncheck nSWBOOT0 on a new MCU**. Apply only
these three fields; preserve all other option bytes, including protection.
The machine-readable settings are in [the provisioning profile](provisioning/stm32g431xb.json).
See [building, programming and wireless SWD instructions](docs/FLASHING.md),
including flash regions that must be preserved. Do not mass erase.

- [Wireless SWD, full RTT CLI + telemetry to the dashboard, and measured memory use](docs/WIRELESS_DEBUG.md)

- [VS Code build, guarded flash/debug, Watch, peripherals and FreeRTOS setup](docs/WIRELESS_DEBUG.md#vs-code-alongside-the-dashboard)

- [Tested STM32 firmware, hashes and flash profile](releases/bringup-2026-12-09/README.md)
  (directly committed binaries; DC-bus-off bench qualification).

- [SCV2 website source](website/README.md)
- [USB CLI setup and usage guide](CLI_GUIDE.md)
- [CAN command and telemetry protocol](CAN_PROTOCOL.md)
- [SCV2 technical documentation](https://merciful-iguanodon-c69.notion.site/RM8708A-Supercapacitor-controller-307fa7e594d880509271ff5a7605a5f0)
