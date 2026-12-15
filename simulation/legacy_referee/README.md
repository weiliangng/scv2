# Offline historical simulator only

These sources preserve the existing Test Lab's historical simulations and old
recording tests. They are excluded from the STM32 target and cannot command the
board. This simulator does not model the LT8708 local identifier under test.
Firmware referee gain/offset regression, ISR accumulation, history and CLI map
commands have been removed. The active firmware uses scap_referee + scap_energy_pi.
