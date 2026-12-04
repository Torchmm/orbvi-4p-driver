# Read-only ORBVI USB report. No driver installation or registry writes.
[CmdletBinding()]
param([string]$OutputFile)
Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'
function Read-Property([string]$Instance, [string]$Key) {
    try { (Get-PnpDeviceProperty -InstanceId $Instance -KeyName $Key -ErrorAction Stop).Data }
    catch { $null }
}
$reports = @(foreach ($device in Get-PnpDevice -PresentOnly | Where-Object { $_.InstanceId -match '^USB\\VID_3652&PID_105[56]' }) {
    $instance = $device.InstanceId
    $compatible = @(Read-Property $instance 'DEVPKEY_Device_CompatibleIds')
    $service = Read-Property $instance 'DEVPKEY_Device_Service'
    $capture = @($compatible | Where-Object { $_ -match '(?i)Class_ff&SubClass_58&Prot_35$' }).Count -gt 0
    $role = if ($capture) { 'CAPTURE: requires WinUSB' }
        elseif ($instance -notmatch '&MI_') { 'COMPOSITE PARENT: keep existing driver' }
        else { 'OTHER FUNCTION (ADB/UVC): keep existing driver' }
    $parameters = Join-Path ('HKLM:\SYSTEM\CurrentControlSet\Enum\' + $instance) 'Device Parameters'
    $guids = @()
    try {
        $registry = Get-ItemProperty -LiteralPath $parameters -ErrorAction Stop
        foreach ($name in @('DeviceInterfaceGUIDs', 'DeviceInterfaceGUID')) {
            $property = $registry.PSObject.Properties[$name]
            if ($null -ne $property) { $guids += @($property.Value) }
        }
    } catch { }
    [pscustomobject][ordered]@{
        Name = $device.FriendlyName
        Role = $role
        Status = $device.Status
        InstanceId = $instance
        Service = $service
        DriverInf = Read-Property $instance 'DEVPKEY_Device_DriverInfPath'
        ProblemCode = Read-Property $instance 'DEVPKEY_Device_ProblemCode'
        CompatibleIds = $compatible
        DeviceInterfaceGUIDs = $guids
    }
})
if ($reports.Count -eq 0) { Write-Output 'NO_ORBVI_PRESENT' }
else { $reports | Format-List | Out-Host }
if ($OutputFile) {
    $destination = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($OutputFile)
    $json = ConvertTo-Json -InputObject $reports -Depth 5
    [IO.File]::WriteAllText($destination, $json, [Text.UTF8Encoding]::new($false))
    Write-Output "Report: $destination"
}
