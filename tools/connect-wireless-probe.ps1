param(
    [string]$InterfaceAlias='Wi-Fi 5',
    [string]$ProfileName='WirelessDebug-95D759',
    [string]$ProbeAddress='192.168.4.1'
)
$ErrorActionPreference='Stop'
$adapter=Get-NetAdapter -Name $InterfaceAlias -ErrorAction Stop
if($adapter.Status -eq 'Disabled'){throw "Enable '$InterfaceAlias' before debugging."}
$network=Get-NetConnectionProfile -InterfaceAlias $InterfaceAlias -ErrorAction SilentlyContinue
if(-not $network -or $network.Name -ne $ProfileName){
    if(-not ('Scv2Debug.Wlan' -as [type])){
        Add-Type -TypeDefinition @'
using System;
using System.Runtime.InteropServices;
namespace Scv2Debug { public static class Wlan {
 [DllImport("wlanapi.dll")] public static extern uint WlanOpenHandle(uint v,IntPtr r,out uint n,out IntPtr h);
 [DllImport("wlanapi.dll")] public static extern uint WlanScan(IntPtr h,ref Guid i,IntPtr s,IntPtr e,IntPtr r);
 [DllImport("wlanapi.dll")] public static extern uint WlanCloseHandle(IntPtr h,IntPtr r);
}}
'@
    }
    [uint32]$version=0;[IntPtr]$handle=[IntPtr]::Zero;[Guid]$id=$adapter.InterfaceGuid
    if([Scv2Debug.Wlan]::WlanOpenHandle(2,[IntPtr]::Zero,[ref]$version,[ref]$handle) -eq 0){
        try{[void][Scv2Debug.Wlan]::WlanScan($handle,[ref]$id,[IntPtr]::Zero,[IntPtr]::Zero,[IntPtr]::Zero)}
        finally{[void][Scv2Debug.Wlan]::WlanCloseHandle($handle,[IntPtr]::Zero)}
    }
    Start-Sleep -Seconds 2
    & netsh.exe wlan connect "name=$ProfileName" "interface=$InterfaceAlias"
    if($LASTEXITCODE){throw "Cannot join '$ProfileName' using its saved profile on '$InterfaceAlias'."}
}
$deadline=[DateTime]::UtcNow.AddSeconds(20);$source=$null
do{
    $network=Get-NetConnectionProfile -InterfaceAlias $InterfaceAlias -ErrorAction SilentlyContinue
    if($network.Name -eq $ProfileName){
        $source=Find-NetRoute -RemoteIPAddress $ProbeAddress -ErrorAction SilentlyContinue |
            Where-Object {$_.InterfaceAlias -eq $InterfaceAlias -and $_.IPAddress -like '192.168.4.*'} | Select-Object -First 1
    }
    if(-not $source){Start-Sleep -Milliseconds 300}
}until($source -or [DateTime]::UtcNow -ge $deadline)
if(-not $source){throw "No route to the probe through '$InterfaceAlias'. Other adapters were not changed."}
# Test the read-only status socket, never connect to/steal the GDB port.
$client=[Net.Sockets.TcpClient]::new()
try{
    $client.Client.Bind([Net.IPEndPoint]::new([Net.IPAddress]::Parse($source.IPAddress),0))
    $pending=$client.ConnectAsync($ProbeAddress,19023)
    if(-not $pending.Wait(3000)){throw 'Probe status timed out. Check power/Wi-Fi; reconnect this adapter manually if association is stale.'}
    $null=$pending.GetAwaiter().GetResult();$client.ReceiveTimeout=3000
    $reader=[IO.StreamReader]::new($client.GetStream());$line=$reader.ReadLine()
    if(-not $line -or $line.Length -gt 8192){throw 'Invalid probe status response.'}
    $state=$line | ConvertFrom-Json
    if($state.protocol -ne 'WD-STATUS/1'){throw 'A current wireless-debug ESP32 firmware is required.'}
    if($state.gdb_connected){throw 'Another GDB session is connected. Stop it before starting this one.'}
    if($state.recovery_busy){throw 'Target recovery is in progress; wait for it to finish.'}
    Write-Host "Probe ready: ${ProbeAddress}:2345 via $InterfaceAlias ($($source.IPAddress))."
}finally{$client.Dispose()}
