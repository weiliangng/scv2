$ErrorActionPreference = 'Stop'
$repo = Split-Path -Parent $PSScriptRoot
$vswhere = Join-Path ${env:ProgramFiles(x86)} 'Microsoft Visual Studio/Installer/vswhere.exe'
$vs = & $vswhere -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
if (-not $vs) { throw 'MSVC C compiler not found' }
$setup = Join-Path $vs 'VC/Auxiliary/Build/vcvars64.bat'
$out = Join-Path $repo 'build/nvm-test'
New-Item -ItemType Directory -Force -Path $out | Out-Null
$command = 'call "{0}" >nul && cl /nologo /std:c11 /W4 /WX /LD /I"{1}" /I"{2}" "{3}" "{4}" /Fe"{5}" /link /EXPORT:NvmEeprom_TryBeginTransaction /EXPORT:NvmEeprom_EndTransaction /EXPORT:NvmEeprom_IsBusy /EXPORT:NvmEeprom_FlashProgress /EXPORT:NvmEeprom_FlashRefreshAllowed /EXPORT:NvmEeprom_WriteU32' -f $setup, (Join-Path $repo 'simulation/nvm_host'), (Join-Path $repo 'Core/Inc'), (Join-Path $repo 'Core/Src/nvm_eeprom.c'), (Join-Path $repo 'simulation/nvm_host/nvm_test.c'), (Join-Path $out 'nvm_test.dll')
Push-Location $out
try {
  & $env:ComSpec /d /s /c $command
  if ($LASTEXITCODE -ne 0) { throw 'NVM host compilation failed' }
} finally { Pop-Location }
