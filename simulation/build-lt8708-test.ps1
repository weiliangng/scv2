$ErrorActionPreference='Stop'
$repo=Split-Path -Parent $PSScriptRoot
$out=Join-Path $repo 'build/lt8708-test'
New-Item -ItemType Directory -Force -Path $out | Out-Null
$vc='C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvars64.bat'
$sources=@('simulation/lt8708_host/adapter.c','Core/Src/scap_lt8708_math.c','Core/Src/lt8708_dual_estimator.c','Core/Src/scap_referee.c','Core/Src/scap_energy_pi.c','Core/Src/scap_readonly_telemetry.c')
$sourceArgs=($sources | ForEach-Object {'"'+(Join-Path $repo $_)+'"'}) -join ' '
$argsText='/nologo /std:c11 /O2 /W3 /LD /I"'+(Join-Path $repo 'simulation/lt8708_host')+'" /I"'+(Join-Path $repo 'Core/Inc')+'" '+$sourceArgs+' /Fe:"'+(Join-Path $out 'integration.dll')+'"'
Push-Location $out
try {
    cmd /c ('call "{0}" >nul 2>&1 && cl {1}' -f $vc,$argsText)
    if($LASTEXITCODE -ne 0){throw 'Native integration build failed'}
} finally {Pop-Location}
