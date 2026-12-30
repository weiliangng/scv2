# Building and programming the current checkout

Run `./flash-scv2.ps1` from PowerShell. The script locates the repository from
its own directory, so it also works when invoked by absolute path.

```powershell
.\flash-scv2.ps1 -BuildOnly
.\flash-scv2.ps1
# Optional compatibility flag:
.\flash-scv2.ps1 -BusOff
```

CMake always checks/configures `MinSizeRel` and performs an incremental build;
unchanged code is not recompiled. No image is programmed if any build step fails.
Tools are found on PATH or under `C:\ST\STM32CubeCLT_*`. Install STM32CubeCLT
and STM32CubeProgrammer plus the ST-LINK driver if needed. Python 3.10 or newer
is used for the local backup index (standard library only).

Powered reset/programming is allowed by the hardware owner's instruction.
The script does not require a load/DC-bus-off confirmation. `-BusOff` remains
accepted for compatibility but is optional. Firmware startup, watchdog latching
and output protection are not bypassed or changed. Programming resets the MCU;
normal firmware control can resume afterward.

Any supported SCV2 board can be programmed: the helper checks device ID `0x468`
and 128 KiB flash, then records its UID in the backup metadata. A specific UID
is not required. Connect one ST-LINK, or select a probe explicitly when several
are connected. Optionally pin a particular board with `-ExpectedUid`:

```powershell
.\flash-scv2.ps1 -StLinkSerial YOUR_PROBE_SERIAL -ExpectedUid YOUR_24_HEX_DIGIT_UID
```

Before programming, the script reads the UID and backs up the full 128 KiB flash
and exact candidate binary. The local database is
`build/MinSizeRel/flash-backups/index.sqlite3`; unique contents are stored once
as `objects/<sha256>.bin`. Each timestamped run keeps a `programming.json`
manifest pointing to its full-flash and candidate objects, plus programming logs.
The SHA-256 covers the entire flash, including calibration and the crash journal:
a matching application alone is insufficient to reuse an old full backup.
The chip is still read into a temporary file to determine whether it matches;
identical contents do not leave another stored copy. Backup failure stops flashing.
It verifies the new application
and resets the MCU. Only application pages are erased; crash-journal and
calibration pages are outside the permitted image range. Normal firmware boot
may append an EEPROM-emulation initialization record. No mass erase or option
byte writes are performed. Git branches and source files are not changed.

A successful flash verification is not a runtime health check. Check the expected identity, control/output state and current faults in the dashboard. A retained watchdog boot latch can prevent USB startup;
the script does not bypass that latch or clear fault evidence.

For a byte-for-byte preservation check over wireless SWD, keep the target halted
in the same GDB session from the full-flash snapshot through `load` and the
reserved-page comparison. Then perform normal startup. Application journal or
EEPROM writes made between separate debugger sessions are runtime changes and
must be recorded separately from the programming verification.

## Required option bytes and wireless debugging

For a new MCU, use **nSWBOOT0=0, nBOOT0=1, nBOOT1=1**, as highlighted in the
[root README](../README.md). This selects flash independently of the PB8/CAN RX
level. The ordinary ST-LINK helper does not program option bytes automatically.
Preserve all other option bytes and pages 58–63; never mass erase.

For ESP32 Black Magic SWD, RTT, dashboard connection, measured memory use and
the tested option-byte operation, see [Wireless debugging](WIRELESS_DEBUG.md).

Old timestamped backups can be indexed and deduplicated without losing their
per-run metadata:

```powershell
python tools/flash_backup_store.py --root build/MinSizeRel/flash-backups --import-existing --consume-sources
```

The import only removes source copies after the content-addressed files and
database have been saved and verified. Restoring uses the `full_flash.path` or
`candidate.path` in a run's manifest, relative to `flash-backups`.
