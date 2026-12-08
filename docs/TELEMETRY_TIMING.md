# Periodic telemetry scheduling, 8 December 2026

Telemetry now uses `osDelayUntil` on an absolute 10 ms RTOS tick grid. Its
priority remains `osPriorityNormal` (FreeRTOS priority 3), below the existing
controller at `osPriorityAboveNormal` (priority 4). The fast ADC ISR, control
algorithm, other task priorities and T1/T2 field order are unchanged.

Previously the task formatted/enqueued each record and then called
`osDelay(10)`. Work, preemption and wake-up latency were added to that sleep,
so the displayed rate was about 77 Hz when powered. The recording check found
76.9 host Hz with zero sequence gaps or USB drops. It was a generation-rate
issue rather than lost records. An immediate pre-flash UVLO baseline measured
83.33 host Hz and a 12 ms median MCU timestamp interval in that lighter state.

If work or preemption has already consumed one or more periods, the new loop
advances past those expired deadlines before waiting. It does not immediately
replay old slots in a catch-up loop. This preserves the tick grid and blocks
the task until a future deadline. It does not guarantee perfectly uniform
spacing under arbitrary preemption, nor does it raise the task's priority.

`diag runtime` now reports telemetry period, actual telemetry/controller task
priorities, last/maximum elapsed work cycles, skipped periods and iteration
count. Work timing includes interrupt/task preemption and excludes the final
sleep; it is not pure CPU utilization. The counters use 16 fixed RAM bytes.
The UART/USB output functions remain nonblocking for telemetry; drops are
counted if a transport cannot accept a record.

## Installed-image validation

The image was programmed and verified with DC bus off (about 0.19 V), UVLO
active and SWEN off. Build tag is **`0x8BFE3ACB`**. The learned map and 603
accepted observations were retained; the journal still contained only the
three earlier deliberate diagnostic events. The stack guard remains enabled.

A 20-second direct USB receive check captured 1,999 complete records:

- **100.0 Hz by host monotonic receipt time**, zero sequence gaps, zero malformed
  records, USB drop counter zero throughout. UART TX drops also remained zero.
- Telemetry/controller priorities reported **3/4**. There were **zero skipped
  telemetry periods**, including after the isolated numerical learner fixtures.
- Telemetry elapsed work maximum was 245,773 cycles, about **2.56 ms**.
- Control start-to-start maximum was 99,458 cycles, about **1.036 ms**, with no
  gaps over 2 ms. ADC ISR maximum was 961 cycles, about 10.01 us.
- Unused stack minima: control **916 bytes**, telemetry **352 bytes** under
  UVLO. Before flashing, the preceding image had already exercised a powered
  workload with **508 control-stack bytes** remaining, confirming the larger
  allocation's expected reserve. That is historical loaded evidence, not a
  loaded validation of the new telemetry schedule.
- RAM allocation is **31,136/32,768 bytes** (1,632 beyond linker reservations).
  Application flash is **101,548/118,784 bytes** (17,236 free), separate from
  journal and EEPROM reservations. All **74 host controller tests** passed;
  on-board numerical fixtures also passed.

The MCU `controller_ms` intervals were mostly 10 or 11 ms, giving 98.96 Hz
when calculated from HAL timestamps, despite 100 Hz by the PC clock. The
existing TIM1 HAL timebase truncates its reported 95,999,976 Hz clock during
`clock / 1,000,000 - 1`, choosing prescaler 94 rather than 95. That predicts
about a 1.05% fast HAL millisecond count, matching the observed clock ratio.
RTOS scheduling uses SysTick independently. This pre-existing global HAL
timebase rounding issue was identified but not changed in this telemetry-only
update, because changing it would also affect control/freshness timing.

These are bus-off checks. Powered/loaded operation should be observed using
the same counters; control retains priority if CPU demand increases.

Evidence is in ignored `build/diagnostics/periodic-telemetry-before.json`,
`installed-periodic-telemetry.json`, `installed-periodic-telemetry.elf` and
`pre-periodic-telemetry-flash.bin`. The prior guard image was retained as
`journal-02a0fc57.elf` for decoding historical records. No dashboard executable
was rebuilt. USB mirror was restored off and COM4 released after checking.
