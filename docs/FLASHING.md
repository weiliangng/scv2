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
and STM32CubeProgrammer plus the ST-LINK driver if needed.

Powered reset/programming is allowed by the hardware owner's instruction.
The script does not require a load/DC-bus-off confirmation. `-BusOff` remains
accepted for compatibility but is optional. Firmware startup, watchdog latching
and output protection are not bypassed or changed. Programming resets the MCU;
normal firmware control can resume afterward.

Defaults target this bench's ST-LINK `37FF71064E573436B1C61943` and MCU UID
`003A000E35354B1332303432`. For another SCV2 explicitly pass its serial and UID:

```powershell
.\flash-scv2.ps1 -StLinkSerial YOUR_PROBE_SERIAL -ExpectedUid YOUR_24_HEX_DIGIT_UID
```

Before programming, the script checks the UID and saves the full 128 KiB flash,
exact candidate binary and programming metadata under
`build/MinSizeRel/flash-backups/<timestamp>/`. It verifies the new application
and resets the MCU. Only application pages are erased; crash-journal and
calibration pages are outside the permitted image range. Normal firmware boot
may append an EEPROM-emulation initialization record. No mass erase or option
byte writes are performed. Git branches and source files are not changed.

A successful flash verification is not a runtime health check. Check the expected identity, control/output state and current faults in the dashboard. A retained watchdog boot latch can prevent USB startup;
the script does not bypass that latch or clear fault evidence.
