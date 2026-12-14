#requires -Version 5.1
<#
.SYNOPSIS
Incrementally build this checkout and program SCV2 through ST-LINK.
.EXAMPLE
.\flash-scv2.ps1
.EXAMPLE
.\flash-scv2.ps1 -BusOff
.EXAMPLE
.\flash-scv2.ps1 -BuildOnly
#>
[CmdletBinding()]
param(
    [switch]$BuildOnly,
    # Optional compatibility flag; power-off confirmation is no longer required.
    [switch]$BusOff,
    [string]$StLinkSerial = '37FF71064E573436B1C61943',
    [ValidatePattern('^[0-9A-Fa-f]{24}$')]
    [string]$ExpectedUid = '003A000E35354B1332303432'
)
$ErrorActionPreference = 'Stop'
$repo = $PSScriptRoot
$build = Join-Path $repo 'build/MinSizeRel'
$applicationAddress = '0x08000000'
$applicationMaximumBytes = 118784 # Crash journal starts at 0x0801D000.

function Find-Tool([string]$Name, [string]$RelativePath) {
    $command = Get-Command $Name -CommandType Application -ErrorAction SilentlyContinue | Select-Object -First 1
    if ($command) { return $command.Source }
    foreach ($installation in @(Get-ChildItem -LiteralPath 'C:/ST' -Directory -Filter 'STM32CubeCLT_*' -ErrorAction SilentlyContinue | Sort-Object LastWriteTime -Descending)) {
        $candidate = Join-Path $installation.FullName $RelativePath
        if (Test-Path -LiteralPath $candidate -PathType Leaf) { return $candidate }
    }
    throw "$Name not found. Install STM32CubeCLT and/or STM32CubeProgrammer, or add its bin directory to PATH."
}
function Invoke-Tool([string]$File, [string[]]$Arguments) {
    # PS 5.1 can treat successful native stderr as a terminating PowerShell error.
    $savedPreference = $ErrorActionPreference
    try {
        $ErrorActionPreference = 'Continue'
        $lines = @(& $File @Arguments 2>&1)
        $code = $LASTEXITCODE
    } finally { $ErrorActionPreference = $savedPreference }
    $result = ($lines | ForEach-Object { $_.ToString() }) -join [Environment]::NewLine
    Write-Host $result
    if ($code -ne 0) { throw "$File failed (exit $code). No subsequent programming step will run." }
    return $result
}

$cmake = Find-Tool 'cmake.exe' 'CMake/bin/cmake.exe'
$ninja = Find-Tool 'ninja.exe' 'Ninja/bin/ninja.exe'
$gcc = Find-Tool 'arm-none-eabi-gcc.exe' 'GNU-tools-for-STM32/bin/arm-none-eabi-gcc.exe'
$objcopy = Find-Tool 'arm-none-eabi-objcopy.exe' 'GNU-tools-for-STM32/bin/arm-none-eabi-objcopy.exe'
$originalPath = $env:PATH
try {
    $env:PATH = ((@($cmake,$ninja,$gcc,$objcopy) | ForEach-Object { Split-Path -Parent $_ } | Select-Object -Unique) -join ';') + ';' + $originalPath
    Push-Location -LiteralPath $repo
    try {
        # Always ask the build system: it recompiles only missing/outdated targets.
        # Never flash an old binary after a configure/compile failure.
        [void](Invoke-Tool $cmake @('--preset','MinSizeRel'))
        [void](Invoke-Tool $cmake @('--build','--preset','MinSizeRel'))
        $elf = Join-Path $build 'test.elf'
        if (!(Test-Path -LiteralPath $elf -PathType Leaf)) { throw "Missing build output: $elf" }
        $binary = Join-Path $build 'scv2-current.bin'
        [void](Invoke-Tool $objcopy @('-O','binary',$elf,$binary))
        $length = (Get-Item -LiteralPath $binary).Length
        if ($length -le 0 -or $length -gt $applicationMaximumBytes) {
            throw "Image is $length bytes; allowed application range is 1..$applicationMaximumBytes. Flashing refused."
        }
        $digest = (Get-FileHash -LiteralPath $binary -Algorithm SHA256).Hash.ToLowerInvariant()
        Write-Host "Image: $binary ($length bytes); SHA256 $digest"
        if ($BuildOnly) { Write-Host 'Build-only complete. No device was accessed.'; return }

        # Powered reset/programming is explicitly allowed by the owner.
        # Do not alter firmware startup, output protection or watchdog behavior.
        Write-Host 'Programming will reset the MCU; outputs then follow normal firmware startup policy.'
        if ([string]::IsNullOrWhiteSpace($StLinkSerial)) { throw 'Specify an ST-LINK serial number with -StLinkSerial.' }
        $programmer = Find-Tool 'STM32_Programmer_CLI.exe' 'STM32CubeProgrammer/bin/STM32_Programmer_CLI.exe'
        $connection = @('-c','port=SWD','mode=HOTPLUG','freq=1000',"sn=$StLinkSerial")
        $identity = Invoke-Tool $programmer ($connection + @('-r32','0x1FFF7590','12'))
        if ($identity -notmatch '(?im)^0x1FFF7590\s*:\s*([0-9a-f]{8})\s+([0-9a-f]{8})\s+([0-9a-f]{8})') {
            throw 'Could not read target UID; programming refused.'
        }
        $actualUid = ($Matches[1]+$Matches[2]+$Matches[3]).ToUpperInvariant()
        if ($actualUid -ne $ExpectedUid.ToUpperInvariant()) {
            throw "UID mismatch: expected $ExpectedUid, found $actualUid. For another board, explicitly provide -ExpectedUid and -StLinkSerial."
        }
        $backupDirectory = Join-Path $build ('flash-backups/' + (Get-Date -Format 'yyyyMMdd-HHmmss-fff'))
        [void](New-Item -ItemType Directory -Path $backupDirectory)
        $backup = Join-Path $backupDirectory 'before-full-flash.bin'
        [void](Invoke-Tool $programmer ($connection + @('-u',$applicationAddress,'131072',$backup)))
        if (!(Test-Path -LiteralPath $backup) -or (Get-Item -LiteralPath $backup).Length -ne 131072) {
            throw 'Full 128 KiB backup was not created correctly; programming refused.'
        }
        Copy-Item -LiteralPath $binary -Destination (Join-Path $backupDirectory 'programmed.bin')
        [ordered]@{ uid=$actualUid; stlink=$StLinkSerial; bytes=$length; sha256=$digest; image=$binary; preset='MinSizeRel' } |
            ConvertTo-Json | Set-Content -LiteralPath (Join-Path $backupDirectory 'programming.json') -Encoding UTF8
        # Automatic erase covers only image pages (0..57 at most).
        # Never mass erase, modify option bytes, or touch journal/EEPROM pages 58..63.
        $arguments = @('-c','port=SWD','mode=UR','freq=1000',"sn=$StLinkSerial",'-w',$binary,$applicationAddress,'-v','-rst')
        $log = Invoke-Tool $programmer $arguments
        $log | Set-Content -LiteralPath (Join-Path $backupDirectory 'programmer.log') -Encoding UTF8
        Write-Host "Programming and verification completed. Backup: $backupDirectory"
        Write-Host 'Reconnect the dashboard and check the expected firmware identity, control/output state and fault status.'
        Write-Host 'This verifies flash contents; it does not certify runtime startup. If USB is absent, inspect the retained watchdog fault before resetting again.'
    } finally { Pop-Location }
} finally { $env:PATH = $originalPath }
