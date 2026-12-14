$ErrorActionPreference = 'Stop'
$repo = Split-Path -Parent $PSScriptRoot
$vswhere = Join-Path ${env:ProgramFiles(x86)} 'Microsoft Visual Studio/Installer/vswhere.exe'
$vs = & $vswhere -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
if (-not $vs) { throw 'MSVC C compiler not found' }
$setup = Join-Path $vs 'VC/Auxiliary/Build/vcvars64.bat'
$out = Join-Path $repo 'build/comm-test'
New-Item -ItemType Directory -Force -Path $out | Out-Null
$includes = @(
  (Join-Path $repo 'simulation/host_tests/comm'),
  (Join-Path $repo 'Core/Inc')
) | ForEach-Object { '/I"' + $_ + '"' }
$includes = $includes -join ' '
$sources = @(
  (Join-Path $repo 'simulation/host_tests/comm/comm_test.c'),
  (Join-Path $repo 'Core/Src/task_dbg_over_usb.c'),
  (Join-Path $repo 'USB_Device/App/usbd_cdc_if.c'),
  (Join-Path $repo 'Core/Src/telemetry_uart.c'),
  (Join-Path $repo 'Core/Src/scap_readonly_telemetry.c')
) | ForEach-Object { '"' + $_ + '"' }
$sources = $sources -join ' '
$exports = @(
  'HostComm_Reset','HostComm_SetConfigured','HostComm_SetClass','HostComm_Service',
  'HostComm_OnSessionEnd','HostComm_RequestService','HostComm_Wait','HostComm_NotifyTxComplete','HostComm_CompleteUsb',
  'HostComm_SetTxState','HostComm_SetClassBusy','HostComm_WriteCli','HostComm_TryTelemetry',
  'HostComm_GetStats','HostComm_GetStatsSinceReset','HostComm_AssertCount','HostComm_NotifyBits','HostComm_NotifyWaits',
  'HostComm_CriticalNesting','HostComm_TxCount','HostComm_RearmCount','HostComm_TxInsideCritical',
  'HostComm_RearmInsideCritical','HostComm_LastTxLen','HostComm_LastTxBytes',
  'HostComm_TxPointerByte','HostComm_TxPointerLen','HostComm_CliCalls','HostComm_CliLen',
  'HostComm_CliSetSpace','HostComm_CliDrain','HostComm_CliBytes','HostComm_CdcReceive',
  'HostComm_CdcReceiveUserRx','HostComm_CdcResume','HostComm_CdcNotifySpace','HostComm_UserRx',
  'HostComm_FillUserRx','HostComm_UserRxBytes',
  'HostUart_Reset','HostUart_SetReady','HostUart_Complete','HostUart_LastLen','HostUart_LastBytes',
  'HostUart_Transmits','HostUart_GetStats','HostTelemetry_TryWrite','HostTelemetry_TryWritePair',
  'HostD1_Format'
) | ForEach-Object { '/EXPORT:' + $_ }
$command = 'call "{0}" >nul && cl /nologo /std:c11 /W4 /WX /wd4100 /LD {1} {2} /Fe"{3}" /link {4}' -f $setup, $includes, $sources, (Join-Path $out 'comm_test.dll'), ($exports -join ' ')
Push-Location $out
try {
    & $env:ComSpec /d /s /c $command
    if ($LASTEXITCODE -ne 0) { throw 'Communications host compilation failed' }
} finally { Pop-Location }

$wireTest = Join-Path $repo 'simulation/host_tests/comm/t2_writer_test.c'
$wireExe = Join-Path $out 't2_writer_test.exe'
$wireCommand = 'call "{0}" >nul && cl /nologo /std:c11 /O2 /W4 /WX /I"{1}" "{2}" "{3}" /Fe"{4}"' -f $setup, (Join-Path $repo 'Core/Inc'), $wireTest, (Join-Path $repo 'Core/Src/scap_readonly_telemetry.c'), $wireExe
Push-Location $out
try {
    & $env:ComSpec /d /s /c $wireCommand
    if ($LASTEXITCODE -ne 0) { throw 'T2 writer regression compilation failed' }
    & $wireExe
    if ($LASTEXITCODE -ne 0) { throw 'T2 writer regression failed' }
} finally { Pop-Location }
