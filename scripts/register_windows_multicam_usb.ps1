<#
.SYNOPSIS
Registers Windows usbflags IgnoreHWSerNum entries for known duplicate-serial UVC cameras
(e.g., ELP 48MP 32E4:4802, ELP/Arducam/Sonix multi-cam arrays) so multiple identical cameras
enumerate simultaneously on Windows without requiring manual PowerShell commands.
#>
param(
    [switch]$Silent
)

$isAdmin = ([Security.Principal.WindowsPrincipal] [Security.Principal.WindowsIdentity]::GetCurrent()).IsInRole(
    [Security.Principal.WindowsBuiltInRole]::Administrator
)
if (-not $isAdmin) {
    if (-not $Silent) {
        Write-Host "[AV Scan] Skipping HKLM usbflags registration (run elevated or click 'Fix Multi-Cam USB IDs' in AV Scan)."
    }
    exit 0
}

$usbFlagsKey = "HKLM:\SYSTEM\CurrentControlSet\Control\usbflags"
$knownDuplicateSerialCameras = @(
    "IgnoreHWSerNum32E44802", # ELP 48MP USB Camera (shared serial 2023081002)
    "IgnoreHWSerNum32E40568", # ELP / Arducam 5MP/8MP USB Camera
    "IgnoreHWSerNum05A39230", # ELP 2MP/5MP Global Shutter UVC
    "IgnoreHWSerNum05A39331", # ELP 8MP/13MP UVC
    "IgnoreHWSerNum1E4E0102", # Cubeternet / ELP UVC
    "IgnoreHWSerNum0C456366"  # Microdia / Sonix UVC
)

foreach ($valName in $knownDuplicateSerialCameras) {
    New-ItemProperty -Path $usbFlagsKey -Name $valName -PropertyType Binary -Value ([byte[]](0x01)) -Force | Out-Null
}
if (-not $Silent) {
    Write-Host "[AV Scan] Registered Windows multi-camera USB port-ID flags for $($knownDuplicateSerialCameras.Count) UVC camera families."
}
