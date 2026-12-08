# ESP32 WROOM development-board telemetry wiring

This maps the RM8708A hardware project `ProPrj_supercap v0.1_2026-02-15.epro`
to the installed bridge configuration. Both PCB variants in that archive agree.
Confirm the physical board revision and connector pin numbering before soldering;
do not infer a connector's viewing direction or pin order from wire colours.

## Recommended first connection: USB power, two signal wires

| SCV2 U13 (connector labelled I2C) | ESP32 development board |
| --- | --- |
| Pin 1, AGND | GND |
| Pin 4, PA9 / I2C2_SCL, used as USART1_TX by this firmware | GPIO16, often labelled RX2 / IO16 / 16 |
| Pin 2, 3V3D | Leave disconnected while powering ESP through USB |
| Pin 3, PA8 / I2C2_SDA | Leave disconnected |

Leave ESP GPIO17/TX2 disconnected. This is a one-way monitoring link; only a
ground return and SCV2 TX -> ESP RX are needed. These are GPIO identifiers,
not ordinal pin positions along the ESP header. The header pin merely labelled
RX on a typical development board is GPIO3/UART0, not this firmware's GPIO16.

The SCV2 connector labelled UART is the external-command interface on
PB10/PB11 (USART3). The telemetry transmitter is PA9 (USART1), exposed on the
I2C-labelled connector instead. Do not connect an RS-232-level signal.

Firmware is configured for 921600 baud, 8-N-1. USART1 currently uses a half-duplex,
open-drain TX configuration; the hardware has R49, 7.68 kOhm, pulling PA9 to
3V3D. Keep the data and ground leads short; long-wire signal integrity has not
been tested. The initial wired-to-wireless bus-off bench trial passed with the
ESP bridge 2.2.0-readonly-rc2: zero UART errors or active-stream sequence gaps,
including dashboard reception and TCP reconnection.

## Power for a later standalone installation

For the USB-equipped ESP32 development board, the alternatives are USB power,
regulated 5 V into its verified 5V/VIN input, or a qualified regulated 3.3 V
supply into 3V3. A bare WROOM module takes 3.3 V, not 5 V. The exact clone's
input markings/power circuit must be identified before selecting its power pin.
Use only one power source; do not assume clone boards prevent USB backfeeding.

U13 pin 2 is SCV2's shared MCU 3V3D rail through U17 (ME6216A33XG). It has not
been qualified to supply ESP Wi-Fi transients, so it is not the recommended
transmitter power source. The SCV2 project also exposes a +5V test point fed by
U23/L3, but this is a shared 600 mA buck supply, not an unlimited accessory rail.
Its total current/transient/thermal margin must be measured before powering the
ESP from it. Never connect the bus/capacitor voltage directly to an ESP power pin.

Espressif recommends a supply capable of at least 500 mA for the ESP32. For now,
separate USB power avoids adding radio load to the controller's supply.

## Sources

- Hardware archive: PCB `a492320b97ae4508a8fe62d8f0131ee6` and
  `641ce040986642b296385110a6132f4b`, U13 pad nets and R49/U17/U23 device data.
- `Core/Src/stm32g4xx_hal_msp.c`: PA9 / USART1 configuration;
  `Core/Src/main.c`: always-on telemetry sender on huart1.
- ESP bridge `config.h`: SERIAL1_RXPIN 16, baud 921600; `scv2_wireless.h`.
- [Espressif DevKitC power options and header functions](https://docs.espressif.com/projects/esp-dev-kits/en/latest/esp32/esp32-devkitc/user_guide.html).
- [Espressif ESP32 supply guidance](https://docs.espressif.com/projects/esp-hardware-design-guidelines/en/latest/esp32/schematic-checklist.html).
- [Legend-Si LGS5148 product](https://www.legend-si.com/productinfo/990829.html).
