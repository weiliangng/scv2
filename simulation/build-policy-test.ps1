$ErrorActionPreference = 'Stop'
$repo = Split-Path -Parent $PSScriptRoot
$vswhere = Join-Path ${env:ProgramFiles(x86)} 'Microsoft Visual Studio/Installer/vswhere.exe'
$vs = & $vswhere -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
if (-not $vs) { throw 'MSVC C compiler not found' }
$setup = Join-Path $vs 'VC/Auxiliary/Build/vcvars64.bat'
$out = Join-Path $repo 'build/policy-test'
New-Item -ItemType Directory -Force -Path $out | Out-Null
$sources = @('Core/Src/scap_power_policy','Core/Src/scap_energy_pi',
  'simulation/legacy_referee/scap_adaptive_math','simulation/legacy_referee/scap_adaptive_core',
  'simulation/legacy_referee/scap_adaptive_checkpoint','simulation/legacy_referee/scap_readonly_telemetry')
$exports = @('ScapPowerPolicy_Reset','ScapPowerPolicy_Step','ScapPowerPolicy_Packets','ScapAdaptiveMath_Accumulate','ScapAdaptiveMath_Solve','ScapAdaptiveMath_Inverse','ScapAdaptiveCore_Size','ScapAdaptiveCore_Init','ScapAdaptiveCore_Observe','ScapAdaptiveCore_Validate','ScapEnergyPi_Init','ScapEnergyPi_SetEnabled','ScapEnergyPi_Preview','ScapEnergyPi_Observe','ScapEnergyPi_Hold','ScapAdaptiveCheckpoint_Load','ScapAdaptiveCheckpoint_Save')
$exports += 'ScapReadonly_Format'
$inputs = ($sources | ForEach-Object { '"' + (Join-Path $repo ($_+'.c')) + '"' }) -join ' '
$links = ($exports | ForEach-Object { '/EXPORT:'+$_ }) -join ' '
$command = 'call "{0}" >nul && cl /nologo /std:c11 /W4 /WX /LD /I"{1}/../../simulation/legacy_referee" /I"{1}" {2} /Fe"{3}" /link {4}' -f $setup, (Join-Path $repo 'Core/Inc'), $inputs, (Join-Path $out 'scap_power_policy.dll'), $links
Push-Location $out
try {
    & $env:ComSpec /d /s /c $command
    if ($LASTEXITCODE -ne 0) { throw 'Host controller compilation failed' }
    $hashes = @{}
    foreach ($name in $sources) {
        foreach ($file in @(($name+'.c'),(($name -replace 'Core/Src/','Core/Inc/')+'.h'))) {
            $hashes[$file]=(Get-FileHash -LiteralPath (Join-Path $repo $file) -Algorithm SHA256).Hash.ToLowerInvariant()
        }
    }
    $hashes['Core/Inc/app_constants.h']=(Get-FileHash -LiteralPath (Join-Path $repo 'Core/Inc/app_constants.h') -Algorithm SHA256).Hash.ToLowerInvariant()
    $hashes['Core/Inc/scap_referee.h']=(Get-FileHash -LiteralPath (Join-Path $repo 'Core/Inc/scap_referee.h') -Algorithm SHA256).Hash.ToLowerInvariant()
    $hashes | ConvertTo-Json | Set-Content -LiteralPath (Join-Path $out 'source-hashes.json') -Encoding ASCII
    $package=Join-Path $repo 'simulation/scv2_sim'
    Copy-Item -LiteralPath (Join-Path $out 'scap_power_policy.dll') -Destination (Join-Path $package 'scv2_native.dll') -Force
    Copy-Item -LiteralPath (Join-Path $out 'source-hashes.json') -Destination (Join-Path $package 'native_source_hashes.json') -Force
} finally { Pop-Location }
