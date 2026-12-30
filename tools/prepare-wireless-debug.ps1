param([string]$Toolchain='C:/ST/STM32CubeCLT_1.22.0/GNU-tools-for-STM32/bin')
$ErrorActionPreference='Stop'
$python=(Get-Command python.exe -CommandType Application -ErrorAction Stop | Select-Object -First 1).Source
& $python (Join-Path $PSScriptRoot 'wireless_debug.py') prepare --toolchain $Toolchain
if($LASTEXITCODE){throw 'Could not prepare the guarded wireless flash session.'}
