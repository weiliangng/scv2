$ErrorActionPreference='Stop'
$extension=Get-ChildItem -LiteralPath (Join-Path $HOME '.vscode/extensions') -Directory -Filter 'weiliangng.wireless-debug-workbench-*' |
    Sort-Object Name -Descending | Select-Object -First 1
if(-not $extension){throw 'The local Wireless Debug Panels helper is not installed. Use the standard debugger views and watches in docs/WIRELESS_DEBUG.md.'}
$module=Join-Path $extension.FullName 'panelSetup.cjs'
$original=Join-Path $extension.FullName 'panelSetup.robot.cjs'
if(-not(Test-Path -LiteralPath $original)){Copy-Item -LiteralPath $module -Destination $original}
Copy-Item -LiteralPath (Join-Path $PSScriptRoot 'vscode-panelSetup.cjs') -Destination $module -Force
Write-Host 'Installed the SCV2 operation module; the existing robot workspace module is retained.'
