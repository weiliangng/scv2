$ErrorActionPreference = 'Stop'
$repo = Split-Path -Parent $PSScriptRoot
$vswhere = Join-Path ${env:ProgramFiles(x86)} 'Microsoft Visual Studio/Installer/vswhere.exe'
$vs = & $vswhere -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
if (-not $vs) { throw 'MSVC C compiler not found' }
$setup = Join-Path $vs 'VC/Auxiliary/Build/vcvars64.bat'
$out = Join-Path $repo 'build/crash-journal-test'
New-Item -ItemType Directory -Force -Path $out | Out-Null
$command = 'call "{0}" >nul && cl /nologo /std:c11 /W4 /WX /LD /I"{1}" /I"{2}" "{3}" "{4}" /Fe"{5}" /link /EXPORT:CrashJournal_Scan /EXPORT:CrashJournal_Append /EXPORT:CrashJournal_ReadNewest /EXPORT:HostJournal_SetIo /EXPORT:HostJournal_Reset /EXPORT:AppDiagnostics_RecordWatchdog /EXPORT:AppDiagnostics_ReadPreviousFault /EXPORT:AppDiagnostics_JournalSaveResult /EXPORT:AppDiagnostics_JournalAttempts /EXPORT:HostGuard_Probe /EXPORT:AppDiagnostics_StackTaskName' -f $setup, (Join-Path $repo 'simulation/host_tests'), (Join-Path $repo 'Core/Inc'), (Join-Path $repo 'Core/Src/crash_journal.c'), (Join-Path $repo 'simulation/host_tests/crash_boot_test.c'), (Join-Path $out 'crash_journal.dll')
Push-Location $out
try {
    & $env:ComSpec /d /s /c $command
    if ($LASTEXITCODE -ne 0) { throw 'Journal host compilation failed' }
} finally { Pop-Location }
