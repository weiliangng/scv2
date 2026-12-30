# Run from the SCV2 root: arm-none-eabi-gdb -q -nx -x tools/stream-rtt.gdb
# Keep this GDB session connected while the dashboard reads TCP 19021.
set pagination off
set confirm off
set remotetimeout 30
set mem inaccessible-by-default off
file build/MinSizeRel/test.elf
target extended-remote 192.168.4.1:2345
# Keep attachment/probing pauses short for the running target's watchdog.
monitor frequency 4000000
monitor swd_scan
attach 1
if ((*(unsigned int*)0xe0042000 & 0xfff) != 0x468 || *(unsigned short*)0x1fff75e0 != 128)
  echo ERROR: Expected an SCV2 STM32G431/441 with 128 KiB flash.\n
  detach
  quit 1
end
monitor frequency 4000000
monitor frequency
# The G43 driver does not set this by default (G47 does). G431 SRAM supports
# live AHB-AP access; without this override every RTT poll halts the controller.
monitor mem_nohalt enable
monitor mem_nohalt
# RTT monitoring should let the physical reset button restart the application.
# Leave HardFault catching enabled; manual debug can re-enable reset catching.
monitor vector_catch disable reset
monitor rtt ram 0x20000000 0x20008000
monitor rtt channel 0 1 2
monitor rtt poll 1 1 100
monitor rtt enable
continue
