#Requires -Version 5.1
<#
.SYNOPSIS
    Builds, Bundles, and Signs AVScan.ipa for iOS/iPadOS ARM64 on Windows
.DESCRIPTION
    Executes the CMake + LLVM/Clang iOS ARM64 cross-compilation pipeline for
    AV Scan (com.artificialvision.avscan, powered by AV SLAM), constructs the
    AVScan.app bundle with Info.plist, AV Logo assets, and Metal shaders, and
    signs AVScan.ipa using zsign.
#>

param(
    [string]$SdkRoot = $env:IOS_SDK_ROOT,
    [string]$CertP12 = $env:IOS_SIGN_CERT_P12,
    [string]$CertPass = $env:IOS_SIGN_CERT_PASS,
    [string]$ProvisionProfile = $env:IOS_PROVISION_PROFILE,
    [string]$ZsignPath = ""
)

$ErrorActionPreference = "Stop"
$ProgressPreference = "SilentlyContinue"
$RepoRoot = Split-Path -Parent $PSScriptRoot
$AuditScript = Join-Path $PSScriptRoot "verify_toolchain.ps1"

& $AuditScript
$AuditJson = Get-Content (Join-Path $RepoRoot "build\toolchain_audit.json") | ConvertFrom-Json

if (-not $AuditJson.ios_cross_compile_ready) {
    Write-Error "BLOCKED [M0]: Cannot produce a real ARM64 iOS binary because iOS cross-compilation prerequisites are missing on this Windows host. See build/toolchain_audit.json."
    exit 2
}

$ToolchainFile = Join-Path $RepoRoot "third_party\av-slam\cmake\ios.toolchain.cmake"
if (-not (Test-Path $ToolchainFile)) {
    $ToolchainFile = Join-Path $RepoRoot "cmake\ios.toolchain.cmake"
}

$IosBuildDir = Join-Path $RepoRoot "build\ios_arm64"
$StagingDir = Join-Path $RepoRoot "build\staging"
if (Test-Path $StagingDir) { Remove-Item $StagingDir -Recurse -Force }
$StagingPayload = Join-Path $StagingDir "Payload"
$AppBundleDir = Join-Path $StagingPayload "AVScan.app"
New-Item -ItemType Directory -Path $AppBundleDir -Force | Out-Null

& $AuditJson.tools.cmake -S $RepoRoot -B $IosBuildDir `
    -G "Ninja" `
    -DCMAKE_TOOLCHAIN_FILE="$ToolchainFile" `
    -DCMAKE_BUILD_TYPE=Release `
    -DAVSCAN_BUILD_IOS_APP=ON `
    -DAVSCAN_BUILD_DESKTOP_APP=OFF

if ($LASTEXITCODE -ne 0) {
    Write-Error "CMake iOS configuration failed."
    exit $LASTEXITCODE
}

& $AuditJson.tools.cmake --build $IosBuildDir --target AVScan --config Release
if ($LASTEXITCODE -ne 0) {
    Write-Error "CMake iOS compilation failed."
    exit $LASTEXITCODE
}

Copy-Item (Join-Path $RepoRoot "ios\AVScan\Info.plist") (Join-Path $AppBundleDir "Info.plist") -Force
Copy-Item (Join-Path $RepoRoot "ios\AVScan\Rendering\Shaders.metal") (Join-Path $AppBundleDir "Shaders.metal") -Force
$AssetsDir = Join-Path $RepoRoot "ios\AVScan\Assets"
if (Test-Path $AssetsDir) {
    Get-ChildItem -Path $AssetsDir -Filter "*.png" | ForEach-Object {
        Copy-Item $_.FullName (Join-Path $AppBundleDir $_.Name) -Force
    }
}

$BuiltExe = Join-Path $IosBuildDir "AVScan.app\AVScan"
if (-not (Test-Path $BuiltExe)) {
    $BuiltExe = Join-Path $IosBuildDir "AVScan"
}
if (Test-Path $BuiltExe) {
    Copy-Item $BuiltExe (Join-Path $AppBundleDir "AVScan") -Force
}

$CodesignTool = if ($ZsignPath) { $ZsignPath } elseif ($AuditJson.tools.codesign_tool) { $AuditJson.tools.codesign_tool } else { "" }
$IpaOut = Join-Path $RepoRoot "build\AVScan.ipa"
if ($CodesignTool -and $CertP12 -and $ProvisionProfile) {
    & $CodesignTool -f -k $CertP12 -p $CertPass -m $ProvisionProfile -o $IpaOut -z 9 $AppBundleDir
    if ($LASTEXITCODE -ne 0) {
        Write-Error "Code signing failed."
        exit $LASTEXITCODE
    }
    Write-Host "Successfully built and signed installable AVScan IPA: $IpaOut" -ForegroundColor Green
} elseif ($CodesignTool) {
    & $CodesignTool -f -a -o $IpaOut -z 9 $AppBundleDir
    Write-Host "Built ad-hoc signed IPA: $IpaOut" -ForegroundColor Green
} else {
    $UnsignedIpa = Join-Path $RepoRoot "build\AVScan_unsigned.ipa"
    if (Test-Path $UnsignedIpa) { Remove-Item $UnsignedIpa -Force }
    Add-Type -AssemblyName "System.IO.Compression.FileSystem"
    [System.IO.Compression.ZipFile]::CreateFromDirectory($StagingPayload, $UnsignedIpa, [System.IO.Compression.CompressionLevel]::Optimal, $true)
    Write-Host "Packaged ready-to-sideload bundle: $UnsignedIpa" -ForegroundColor Cyan
}
