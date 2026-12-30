# SCV2 wireless SWD and RTT

SCV2 uses STM32G431xB (128 KiB flash, 32 KiB RAM). The ESP32 probe runs the
[wireless-debug firmware](https://github.com/weiliangng/wireless-debug).
An ST-LINK is not required for this path.

## Hardware and connection

- Classic ESP32-WROOM development board, powered by USB, with the Black Magic
  + RTT firmware installed. A data cable is needed to reflash the ESP32 itself.
- SCV2 powered normally, with accessible SWDIO, SWCLK and GND pads.
- Soldered wires: ESP32 **D14/GPIO14 → SWDIO/PA13**, **D13/GPIO13 → SWCLK/PA14**,
  **GND → GND**. Both sides use 3.3 V logic. Do not connect two powered 3.3 V
  supply outputs together. This probe has no target-voltage sensing or NRST drive.
- A Wi-Fi adapter for the probe network. This bench uses the Realtek USB adapter
  **Wi-Fi 5**, address `192.168.4.2`; internal **Wi-Fi** stays on the home network.

Join **WirelessDebug-95D759**, password **33013401**. Probe GDB is
`192.168.4.1:2345`; raw RTT telemetry is `192.168.4.1:19021`, CLI is `:19022`,
and receive-only ownership/CPU status is `:19023`.

**Current policy: GDB has priority. CLI is allowed only after the GDB TCP
connection fully closes, including after target detach.** Telemetry runs while
GDB observes the CPU running and pauses during stops/debug operations. The
dashboard never controls the CPU automatically. With recover1 there is one
explicit **Reset & Run target** button, only in Wi-Fi RTT (SWD) mode and only
while GDB is fully disconnected. It uses separate TCP 19024 to revalidate/rescan,
reset and detach/run, then rediscover RTT. It does not depend on the target CLI
executing and never retries automatically. Without GDB the CPU is deliberately
reported as unobserved; autonomous RTT does not take execution ownership.

## Boot option bytes — apply on a new MCU

| Field | Required value |
| --- | --- |
| **nSWBOOT0** | **0 / unchecked** |
| **nBOOT0** | **1 / checked** |
| **nBOOT1** | **1 / checked** |

PB8 is CAN RX, so its reset level must not select the ROM bootloader. These
settings select application flash independently of that pin. See
[ST RM0440](https://www.st.com/resource/en/reference_manual/dm00355726-stm32g4-series-advanced-armbased-32bit-mcus-stmicroelectronics.pdf)
and [the provisioning profile](../provisioning/stm32g431xb.json).

For this **G431** driver, `monitor option` reads six option words. Its syntax is
`monitor option write <OPTR> [remaining words...]`; omitted words retain their
current values. Do not use the STM32F4 OPTCR layout or `monitor option erase`.
Read OPTR first and change only these bits:

```text
new_OPTR = (old_OPTR & ~0x0C800000) | 0x08800000
```

On the connected board, UID `003A000435354B1332303432`, the verified change was
`0xFFEFF8AA → 0xFBEFF8AA` (only nSWBOOT0 changed). All five remaining option
words were unchanged. **Do not copy this full OPTR value to a different board**;
derive it from that board's current value, preserving protection and other fields.
Option reload resets the target and can report `Protocol error with Rcmd: FF`;
scan/attach again and verify every option word before proceeding. That transport
error alone is not evidence of successful programming.

## Build and application flashing

```powershell
cmake --preset MinSizeRel
cmake --build --preset MinSizeRel
```

The ELF is `build/MinSizeRel/test.elf`. Before flashing, identify the chip and
flash capacity, record its UID, and back up all 128 KiB. The final 12 KiB is
reserved: pages 58–59 hold the crash journal; pages 60–63 hold calibration.
Application size must be at most 118,784 bytes. Never mass erase.

In GDB, connect with `target extended-remote 192.168.4.1:2345`, run
`monitor swd_scan`, `attach 1`, then `load` and `compare-sections`. Load only
the current application ELF. Verify preserved pages before normal firmware
startup. `starti` performs a normal system reset and stops at Reset_Handler;
`continue` starts the application. The firmware's normal output protection and
watchdog remain active. [Backup storage details](FLASHING.md) apply equally to
wireless sessions. Close a polling GDB session before starting another debugger.

## Telemetry to the dashboard

### VS Code alongside the dashboard

The workspace now includes two Cortex-Debug profiles and explicit MinSizeRel
tasks. Install the recommendations in `.vscode/extensions.json` (already present
on this PC). Tool paths in `.vscode/settings.json` target STM32CubeCLT 1.22.0.
Python 3.10+ on PATH is used for the flash backup/verification guard; GDB itself
does not need Python support. No USB/COM connection to the ESP32 is used.

| Action | Behavior |
| --- | --- |
| **Ctrl+Shift+B** | Configure/build MinSizeRel only; no target access |
| **F5 → SCV2: wireless attach (dashboard RTT stays connected)** | Connect through USB Wi-Fi 5, attach and halt using the existing matching ELF; no build, download or reset |
| **F5 → SCV2: flash + debug (MinSizeRel)** | Build, connect, back up, flash, verify, reset and stop at `Reset_Handler` |
| **Continue / F5 during a session** | Run the MCU; dashboard telemetry resumes |
| **Pause / F6 / breakpoint** | Halt the MCU for inspection; dashboard telemetry pauses |
| **Restart / Ctrl+Shift+F5** | Reset and halt at `Reset_Handler`; Continue starts normal initialization |
| **F10 / F11 / Shift+F11 while paused** | Step over / into / out; optimized code can skip source lines |
| **Stop debugging** | Normal Black Magic detach/run; closes GDB and unlocks dashboard CLI/recovery |

The connection task checks the route to `192.168.4.1` through **Wi-Fi 5** and
uses receive-only status port **19023** for readiness. It does not open a second
GDB socket, disconnect an existing debugger or alter the internal Wi-Fi adapter.
It refuses to start when another GDB client or manual recovery owns the probe.
A stale Windows Wi-Fi association may still need a manual rejoin; this task
does not force a network disconnect while another session might be active.

The flash profile performs identity, size/region, image hash and boot-option
checks, then saves a full 128 KiB backup through the existing deduplicated store.
Backup, programming and complete readback verification happen **while halted in
one GDB session**. Every ELF load section, all 12 KiB reserved pages and all six
option words must match before reset. Flashing never changes option bytes or
mass-erases. Logs/manifests are in `build/MinSizeRel/flash-backups/*-vscode/`.
If a guard fails the launch aborts; after an interrupted/failed flash, reconnect
and repair the application before relying on normal startup. Probe disconnect
cleanup can resume a core, so a failed debug launch is not a safety interlock.
Flash startup and explicit IDE Reset/Restart use
[`tools/wireless-reset.gdb`](../tools/wireless-reset.gdb). It temporarily enables
reset-vector catching, sends Black Magic's synchronous `vRun;` restart packet,
flushes GDB's register/frame and memory caches, checks the PC against the flash
reset vector, then disables that catch again. GDB stays asynchronous for normal
Pause/Continue. This avoids the observed `starti` event-ordering problem inside
Cortex-Debug startup. The sequence is specific to this Black Magic probe.
Physical reset remains free-running after Continue; HardFault catching stays on.
The [VS Code validation record](evidence/scv2-vscode-2026-12-30.json) includes
verified programming runs, successful typed reads, the failed startup trials
and their corrections. Six host flash-guard tests pass. Actual VS Code checks
passed for initial stop at `0x08014F50`, all 14 watches, Reset/Restart,
instruction stepping to `0x08014F52`, and Continue followed by six initialized
FreeRTOS tasks. DEMCR was `0x01000400` after Restart: reset catching off,
HardFault catching on. Dashboard telemetry resumed on Continue.
With GDB connected, the dashboard rejected its Send command action and disabled
Reset & Run. Closing GDB unlocked both controls; the actual dashboard CLI then
displayed a complete 507-character `help` response while telemetry continued.

The USB Wi-Fi adapter stopped scanning during setup even though internal Wi-Fi
could see the ESP32. Moving it to a laptop USB port restored the connection
without a driver change or laptop reboot. The earlier port/path is suspect;
these observations do not isolate an electrical or driver root cause.

Open **Run and Debug** for Variables, Watch, Call Stack and Breakpoints. The
STM32G431 SVD from CubeCLT supplies **Peripherals**; CPU registers use the normal
debugger view. The **xRTOS** panel is provided by RTOS Views. Flash launch first
stops at `Reset_Handler`, before FreeRTOS initialization: Continue, then Pause to inspect
the live task list. Stack-peak scanning is disabled to reduce SWD traffic; some
stack-size/limit fields are unavailable with this firmware's FreeRTOS options.
Expand hardware register groups deliberately: read-sensitive peripheral
registers can consume data or clear flags. Ordinary watches update while paused.

Recommended Watch expressions (also in `.vscode/wireless-debug-ui.json`):

```text
SystemCoreClock
xTickCount
uxCurrentNumberOfTasks
g_telemetry_rtt_stats.records_dropped
((TCB_t *)pxCurrentTCB)->pcTaskName
g_telemetry_seq
g_adc_seq_count
g_telemetry_rtt_stats
g_rtt_cli_commands
g_rtt_cli_bad_frames
g_rtt_cli_output_timeouts
$pc
$sp
$lr
```

On this PC the existing **Wireless Debug: Set Up Basic Panels and Watches**
command can seed these through VS Code's API. `tools/install-vscode-panels.ps1`
installs the SCV2 operation module into the owner's existing local helper and
keeps its original robot workspace module. The helper is optional: the standard
profiles, tasks and manual watches work without it. Its explicit setup command
can briefly pause for watch evaluation, then resumes a session it started.
It defaults to attach, so setting up panels does not flash the board. SCV2 uses
static FreeRTOS allocation: the robot project's `xFreeBytesRemaining` heap watch
does not exist here. The watch list uses RTT drop counters instead.

Open this checkout with Cortex-Debug installed and choose **SCV2: wireless
attach (dashboard RTT stays connected)**. The checked-in `.vscode/launch.json`
attaches to the ESP32 without downloading or resetting the application. It
requests 4 MHz before scanning, disables reset-vector catching, and leaves
HardFault catching enabled. The IDE's own RTT decoder is disabled so it does
not compete with the dashboard for RTT rings. Adjust the STM32CubeCLT path in
`.vscode/settings.json` on another PC.

Continue/step/breakpoints belong to the IDE. At a stop, expand **Variables** or
add `SystemCoreClock`, `g_telemetry_rtt_stats`, `g_rtt_cli_commands`,
`g_rtt_cli_bad_frames`, and `g_rtt_cli_output_timeouts` to **Watch**. Source and
variable information appears only when a compatible ELF contains debug symbols.
MinSizeRel now keeps `-g` while retaining `-Oz`, LTO and `NDEBUG`; optimized-out
values and limited FreeRTOS task-root unwinding remain possible. A GDB idle-task
backtrace ended with a repeated-frame/"corrupt stack?" warning in this bench;
the fault registers were zero and runtime watchdog/guard diagnostics were clean.
This is a limitation of the observed backtrace, not a validated full-stack view.

The 2026-12-30 host-only rebuild kept **110,468 B flash / 32,280 B reserved RAM**.
All 848 existing function/object symbol addresses and sizes, and every mapped
section address/size, matched the original image. Only the build ID and build
date/time literals changed. Those metadata bytes were restored in the local
debug ELF so its complete load image again matched the unchanged board SHA-256
`354f9ae89245d9b8e2eee8bdb66dd3a96bcbd56381a7669095b7656c15ef394b`.
The ELF grew from 173,696 B to 1,125,104 B on the PC; the MCU was not reflashed.
[Verification record](evidence/scv2-debug-symbols-2026-12-30.json).
This was a one-time symbol reconstruction for the running image. Future clean
builds regenerate normal metadata; flash a matching build after source changes.

See the sibling dashboard's `docs/RTT_COEXISTENCE.md` for endpoint ownership,
bounded buffering, stalled-viewer eviction and reconnection limits.

RTT mirrors the existing USART1 T4/D2/L1 records without changing their schema.
It reuses the telemetry task's formatted records and adds no task, heap allocation
or formatting pass. A 1,024-byte ring holds a maximum 928-byte paired UART batch.
It drops a whole batch if full, preserving record boundaries, and keeps control
running when no debugger is connected. UART and USB continue independently.
`g_telemetry_rtt_stats` records accepted records/bytes and dropped records.

With probe **dfa618d-wd-rtt-recover1**, connect the dashboard directly to TCP 19021
and use TCP 19022 for CLI. The ESP32 services RTT without a GDB process. VS Code
can independently attach to port 2345; the dashboard stays connected and never
controls the target automatically. The explicit Reset & Run action is available
only with GDB disconnected. **CLI stays blocked while GDB is connected,
even while the CPU runs**; 19023 supplies the dashboard's ownership display.
New telemetry stops while the MCU is paused. Long debugger operations can lose telemetry when
the target's nonblocking ring fills.

The older **dfa618d-wd-rtt-cli1** image needs one GDB session polling:

```powershell
arm-none-eabi-gdb -q -nx -x tools/stream-rtt.gdb
```

### Physical reset while GDB is attached

Black Magic enables reset-vector catching by default. The reset button then
resets the MCU but GDB stops it at `Reset_Handler` with SIGTRAP, before the
application starts. The streaming script now disables only that catch:

```gdb
monitor vector_catch disable reset
continue
```

HardFault catching stays enabled. For deliberate debugging from the reset
handler, use `monitor vector_catch enable reset`. Ordinary breakpoints still
stop execution independently of this setting. A new scan/attachment should use
the checked-in VS Code profile (or the legacy streaming script) so the intended
monitoring settings are reapplied.

Verified with the actual SCV2 button: the original stopped PC was `0x08014F50`
(`Reset_Handler`), DEMCR was `0x01000401`, and RCC flags showed a pin reset.
The command changed DEMCR to `0x01000400`. After a second physical button press,
the application and RTT CLI restarted without a GDB stop; runtime diagnostics
reported `reset_flags=0x04000000`, `watchdog_boot=0`, `failed=0`, advancing task/ADC
activity, and the same three valid journal entries. This is a debugger setting;
no firmware or option-byte write was needed.

**Legacy GDB polling on this G431 requires `monitor mem_nohalt enable`.** The script includes it.
This driver otherwise halts the CPU briefly for each RTT memory poll, which
perturbs real-time control. Its live SRAM access setting is separate from the
SWD frequency. The script also selects RTT up-channel 1, 1 ms polling and the
32 KiB SRAM search range. With the legacy image, the GDB session must stay
connected. The current automatic RTT service uses a nonhalting memory-only
wrapper instead and does not change the debugger's CPU-control settings.

### ESP32 power cycle / hot-plug recovery

With **auto4**, the saved Windows Wi-Fi profile can rejoin the AP, the dashboard
reconnects its RTT socket and the probe rediscovers RTT. No GDB monitor process
or target reflash is needed. Windows scanning/association can delay recovery;
if the AP is missing from the cached network list, refresh the USB adapter's
scan and reconnect only that adapter. Internal Wi-Fi can keep Internet access.

An IDE's GDB session is not preserved across an ESP32 reboot. Reconnect it in
the IDE. A halted core or remaining hardware breakpoint is deliberately left
alone by automatic RTT. With recover1, use the explicit Reset & Run button
after GDB disconnects to rescan/reset/release it, or reconnect the IDE. No
automatic timeout/reconnect action issues Continue or Reset.

With older **cli1**, the returning AP/TCP servers do not restore RTT polling.
Close the stale monitoring GDB session and relaunch:

```powershell
arm-none-eabi-gdb -q -nx -x tools/stream-rtt.gdb
```

Do not start a second poller while a working debugger owns port 2345. This
reattaches the target and reapplies frequency, nonhalting I/O, vector-catch and
RTT settings. No board reflash is required. A healthy dashboard window can stay
open and resume receiving. Verified after physically hot-plugging this ESP32:
USB Wi-Fi rejoined, the old GDB reported a socket exception, and restarting only
the poller restored T4/L1/D2 ingress in the same dashboard process/recording.

The script also requests **4,000,000 Hz SWD**. The probe defaults to 100,000 Hz,
which was too slow for the complete SCV2 stream. This is a requested software
SWD frequency, not a scope measurement of the actual clock.

To stop current dashboard streaming, disconnect its RTT viewer. Normal GDB
detach is controlled by the IDE and normally resumes the application. The
dashboard never detaches an external debugger. For the legacy polling script,
interrupt GDB with Ctrl+C, then run `monitor rtt disable`, `detach`, `quit`.
Avoid terminating an old halting poller while it holds the CPU stopped.

In `scv2-dashboard/SCV2-Dashboard.exe`, choose **Wi-Fi RTT (SWD)**,
host **192.168.4.1**, port **19021**, then **Connect**. The source form is:

```powershell
.venv/Scripts/python.exe src/scv2_dashboard.py --transport rtt --tcp-host 192.168.4.1 --tcp-port 19021
```

Raw RTT has no W1 envelope or ESP capture timestamp. Graphs use host receive
timing, and raw recordings use source `rtt` so replay/export does not treat them
as timestamped bridge records. Only one raw TCP viewer can connect at a time.

## Full CLI over RTT

The CLI-capable probe build **dfa618d-wd-rtt-cli1** exposes a separate checked
command socket at **192.168.4.1:19022**. In the dashboard, connect the RTT source
on 19021, open **RTT CLI**, enter a command, and press **Send command**.
Telemetry continues independently. The previously released probe v0.1.0 is
telemetry-only and must be rebuilt/reflashed for this endpoint.

The automatic service and legacy script enable descriptor indices **0 1 2**: CLI up-channel 0, telemetry
up-channel 1, and CLI down-channel 0. Requests carry a length, request ID and
CRC-32 and are checked on both the ESP32 and target before dispatch. Replies
carry the matching ID and a CRC over the console text. Commands are never
automatically retried; an interrupted reply can have an unknown execution result.
The command socket accepts one checked request per connection and rejects a
second simultaneous client. The existing CLI handlers remain shared with USB;
there is no reduced command list. USB-specific GUI calibration/setup wizards
remain USB-specific, while their text commands are available through RTT CLI.

SCV2 uses 128 B up / 64 B down console rings and its existing CLI task. The
second parser/frame uses that task's stack, and input from USB/RTT cannot form
a mixed command. Output backpressure is bounded and does not block telemetry
or control tasks. `g_rtt_cli_commands`, `g_rtt_cli_bad_frames` and
`g_rtt_cli_output_timeouts` expose target counters; `monitor rtt_cli` exposes
probe counters. The ESP32 stages 8 KiB of CLI output separately from telemetry.

The dashboard's `docs/RTT_CLI.md` documents the wire protocol, setup, physical
tests and actual CLI screenshot. The application accepts `--rtt-cli-port` for
an alternate command endpoint.

## Measured footprint

Built with the required MinSizeRel/Oz/LTO preset and pinned SEGGER RTT V8.58.0:

| Build | Application flash | RAM including linker heap/stack reservations | Flash free | RAM free |
| --- | ---: | ---: | ---: | ---: |
| Baseline | 109,172 B | 30,944 B | 9,612 B | 1,824 B |
| Link-only 512-byte RTT ring experiment | 109,668 B | 31,584 B | 9,116 B | 1,184 B |
| Actual UART mirror, 1,024-byte ring | 109,596 B | 32,104 B | 9,188 B | 664 B |
| UART mirror + full RTT CLI | 110,468 B | 32,280 B | 8,316 B | 488 B |

The actual mirror adds **424 B flash and 1,160 B RAM**. Its different linked code
is smaller than the standalone fit harness. The final RAM margin is limited;
adding another task/stack or a large printf buffer requires a fresh size check.
Linker headroom does not certify runtime stack high-water margins.

Full CLI adds a further **872 B flash and 176 B static RAM** to the telemetry
build. No target task or stack allocation was added. After the read-only CLI
tests, 3,912 B of the existing 6,144 B CLI stack still had untouched fill, and
1,324 B of the telemetry task's 2,688 B stack remained untouched. These are
observed workload margins, not a proof for every hardware-changing command.

Native regression: `simulation/build-rtt-test.ps1` exercises real SEGGER source
for exact paired bytes, whole-batch drops, ring wraparound and recovery. Backup
tests are `python -m unittest discover -s simulation -p test_flash_backup_store.py`.

## Hardware validation and failed trials — 2026-12-28

The rebuilt RTT firmware was flashed through the USB Wi-Fi adapter. Every
loadable ELF section matched; pages 58–63 were byte-identical before normal
startup. SHA-256 of the candidate binary:
`0d261aa1c8fa6b48eb7f0b54338f1d29f352792c58e295dee5a416165ab8f63b`.
ELF flashing leaves eight padding bytes erased; those are gaps between sections,
not differing application contents.

| Experiment | Result | Finding |
| --- | --- | --- |
| Default 100 kHz, auto-halting RTT, 20.023 s | 135,897 B; 516 T4 / 12 L1 / 6 D2; no parser errors; one startup sequence gap of 2,175 T4 | Data arrived, but repeated CPU halts disturbed control timing. Rejected as the operational setup. |
| Nonhalting RTT, 100 kHz, 60.0513 s after 2 s warmup | 372,472 B; 6,202.56 B/s; 1,332 T4 / 120 L1 / 19 D2; 604 gap events, 4,549 missing T4; no parser errors | Controller time advanced normally, but default SWD speed could not drain the target ring fast enough. Failed completeness. |
| **Nonhalting RTT, requested 4 MHz, 60.0067 s after 2 s warmup** | **1,557,443 B; 25,954.50 B/s; 5,881 T4 / 120 L1 / 60 D2; zero sequence gaps, zero parser errors** | **Passed the normal full telemetry stream.** |
| Live dashboard with the final settings | About 98 T4/s; correct D2 UID; RTT recording/replay; CLI disabled | HUD/readouts use the real board stream. Recording replay decoded 454 samples with zero errors in the earlier UI check. |
| Final target readback | 6 tasks; watchdog-failed=0; SWEN=0; OPTR=0xFBEFF8AA | Application running normally. |

The successful stream's controller interval was 60,631 ms over 59.9802 s between
first/last host receipts. This test measures the application's emitted stream,
**not the maximum RTT transport bandwidth**. The adapter was explicitly bound
to `192.168.4.2`; internal Wi-Fi stayed at `192.168.1.3` on the home network.

Stopping/restarting the early halting poller was followed by a watchdog boot
latch (fault reason 3). The 60-byte retained fault record was saved locally before
a normal system reset. The crash journal was not erased or patched. The final
nonhalting run reported no watchdog failure. Use the orderly GDB shutdown above.

When no viewer is connected, the ESP32's 64 KiB staging eventually fills and the
target deliberately drops new whole batches. Reconnecting can first deliver
queued older records and then a sequence jump. The dashboard's cumulative gap
count includes this offline interval (4,753 in the final UI reconnect check);
it is distinct from **zero gaps during the connected steady 60-second test**.
No guarantee of lossless logging while disconnected is made by a 1 KiB target ring.

Observed untouched FreeRTOS stack-fill bytes after this workload were 1,324 of
2,688 for telemetry, 1,156 of 1,536 for myTask04, 4,976 of 6,144 for myTask05,
924 of 1,024 for myTask06, 328 of 512 for defaultTask, and 432 of 512 for IDLE.
These are observed stack watermarks for this run, not a worst-case stack proof.

The backup inventory initially contained seven unique full-flash backups and
seven candidate copies, with one redundant 103,432-byte candidate. Importing
the history and recording this flash produced eight runs referencing fifteen
unique objects (eight full-flash and seven candidates). The duplicate candidate
copy was removed after verification; all per-run metadata remains available.

The dashboard passed 104 tests, source self-test, offscreen UI smoke, Windows
package build and packaged self-test. The backup store passed its three tests;
native tests exercised the real vendored SEGGER implementation. This GDB build
has no Python scripting, so host-side checks use standalone Python.

Machine-readable results: [experiment summary](evidence/scv2-wireless-2026-12-28.json).
Raw captures, programming logs, RAM snapshots and backup objects remain local
in the ignored build/session directories. Reproduce a read-only capture from
the dashboard checkout with:

```powershell
.venv/Scripts/python.exe scripts/check-rtt-live.py --local-address 192.168.4.2 --seconds 60
```

## Full CLI validation — 2026-12-28

The CLI-capable firmware was rebuilt/flashed and verified through this same
wireless SWD path. The final full-flash snapshot, load, section verification and
reserved-page comparison were performed while halted in one GDB session:
**every loadable section matched, and pages 58–63 were byte-identical before boot**.
Boot options remain 0xFBEFF8AA with all other option words unchanged.
Application SHA-256 is
`354f9ae89245d9b8e2eee8bdb66dd3a96bcbd56381a7669095b7656c15ef394b`.

The real dashboard Send command button completed **45 / 45 CRC-verified
request/reply transactions** while receiving **5,899 T4, 120 L1 and 60 D2**
records over a steady 60 s (after 2 s warmup), totaling 1,560,949 B, with
**zero telemetry sequence gaps and zero decode errors**. Median/p95/max command
latency was 62.7/1,121.7/1,144.0 ms. The original `status` handler's averaging
read accounts for its approximately one-second runtime.

Of the 45 transactions, 25 were successful read commands, five were expected
calibration guard refusals, and fifteen were checked unknown-command replies.
This firmware does not implement `obs`; `cal status` is refused by its existing
mode/SWEN guard. The transport forwards these results unchanged. A separate
benign write test enabled the USB telemetry mirror, verified it through
`status`, then disabled it and verified restoration; SWEN remained off.
No power-stage, GPIO/DAC or calibration-write command was exercised.

Physical fault tests passed for corrupt-CRC and oversized request rejection,
truncated-input recovery, a 119-byte command sent one TCP byte at a time,
disconnecting during a command and matching the next reply to its own ID, and
second-client rejection. Native tests cover failed SWD writes and a lost commit
ACK without replay. The final target reported 99 commands, zero bad frames,
zero output timeouts and watchdog-failed=0. The probe counted two deliberately
invalid frames and zero downlink SWD errors.

Earlier trial corrections are retained in the linked evidence: the ESP32's
460800-baud upload failed before erase/write, then succeeded and hash-verified
at 115200 (now the working-tree upload default). A 64-byte valid watchdog journal
record appeared between a snapshot and programming across separate debugger
sessions; calibration was unchanged. The final same-session halted verification
preserved every reserved byte. No journal/fault evidence was erased. An earlier
UI run had one reset-concatenated telemetry line at 0.309 s; live/replay now
explicitly recover at a new T/L prefix, retain raw capture and count partial
bytes. CLI audit events no longer split a telemetry fragment.

Final checks: 111 dashboard tests, 18 probe tests, native SEGGER/framing tests,
source self-test, headless UI smoke, Windows packaging and packaged self-test.
Machine-readable [full CLI evidence](evidence/scv2-rtt-cli-2026-12-28.json)
contains exact images, source hashes, failures, stack margins and counters.
