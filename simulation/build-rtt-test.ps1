$ErrorActionPreference = 'Stop'
$repo = Split-Path -Parent $PSScriptRoot
$vswhere = Join-Path ${env:ProgramFiles(x86)} 'Microsoft Visual Studio/Installer/vswhere.exe'
$vs = & $vswhere -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
if (-not $vs) { throw 'MSVC C compiler not found' }
$setup = Join-Path $vs 'VC/Auxiliary/Build/vcvars64.bat'
$out = Join-Path $repo 'build/rtt-test'
New-Item -ItemType Directory -Force -Path $out | Out-Null
$arguments = @('/nologo','/std:c11','/O2','/W3','/D_CRT_SECURE_NO_WARNINGS',
    ('/I"' + (Join-Path $repo 'Core/Inc') + '"'),
    ('/I"' + (Join-Path $repo 'ThirdParty/SEGGER_RTT') + '"'),
    ('"' + (Join-Path $repo 'Core/Src/telemetry_rtt.c') + '"'),
    ('"' + (Join-Path $repo 'ThirdParty/SEGGER_RTT/SEGGER_RTT.c') + '"'),
    ('"' + (Join-Path $repo 'simulation/host_tests/rtt_test.c') + '"'),
    ('/Fe"' + (Join-Path $out 'rtt_test.exe') + '"'))
$command = 'call "{0}" >nul && cl {1}' -f $setup, ($arguments -join ' ')
Push-Location $out
try {
    & $env:ComSpec /d /s /c $command
    if ($LASTEXITCODE -ne 0) { throw 'RTT native compilation failed' }
    & (Join-Path $out 'rtt_test.exe')
    if ($LASTEXITCODE -ne 0) { throw 'RTT native regression failed' }
} finally { Pop-Location }
