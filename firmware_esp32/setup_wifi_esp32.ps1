# ==============================================================================
# Robot Harvester - Wizard cau hinh Wi-Fi / Hotspot 2.4 GHz & ArduinoOTA (Newbie)
# Tu dong sinh 2 file cuc bo (da co trong .gitignore, KHONG day len GitHub):
#   - firmware_esp32/include/ota_secrets.h
#   - firmware_esp32/ota_local.ini
#
# Vi du:
#   powershell -ExecutionPolicy Bypass -File .\firmware_esp32\setup_wifi_esp32.ps1
#   powershell -ExecutionPolicy Bypass -File .\firmware_esp32\setup_wifi_esp32.ps1 -Ssid "MyWifi" -Pass "12345678" -HotspotSsid "Phone24G" -HotspotPass "87654321"
# ==============================================================================

[CmdletBinding()]
param(
    [string]$Ssid = "",
    [string]$Pass = "",
    [string]$HotspotSsid = "",
    [string]$HotspotPass = "",
    [string]$OtaPassword = "",
    [string]$DefaultUploadHost = "esp32-harvester.local",
    [int]$OtaPort = 3232,
    [int]$HostPort = 3232
)

$ErrorActionPreference = "Stop"

function ConvertTo-CppStringLiteral {
    param([string]$Value)
    if ($null -eq $Value) { return "" }
    $Escaped = $Value.Replace('\', '\\')
    $Escaped = $Escaped.Replace('"', '\"')
    $Escaped = $Escaped.Replace("`r", '')
    $Escaped = $Escaped.Replace("`n", '')
    return $Escaped
}

function ConvertFrom-SecurePlain {
    param([Security.SecureString]$Sec)
    if ($null -eq $Sec) { return "" }
    $Bstr = [Runtime.InteropServices.Marshal]::SecureStringToBSTR($Sec)
    try {
        return [Runtime.InteropServices.Marshal]::PtrToStringAuto($Bstr)
    } finally {
        [Runtime.InteropServices.Marshal]::ZeroFreeBSTR($Bstr)
    }
}

# Tu dong goi y ten Wi-Fi hien tai tren Windows
$CurrentSsid = ""
try {
    $WlanLines = netsh wlan show interfaces 2>$null
    foreach ($line in $WlanLines) {
        if ($line -match '^\s*SSID\s*:\s*(.+)$') {
            $CurrentSsid = $Matches[1].Trim()
            break
        }
    }
} catch { }

if ([string]::IsNullOrWhiteSpace($Ssid)) {
    $PromptLabel = if (-not [string]::IsNullOrWhiteSpace($CurrentSsid)) {
        "Ten Wi-Fi 2.4 GHz chinh (Enter de dung '$CurrentSsid')"
    } else {
        "Ten Wi-Fi 2.4 GHz chinh"
    }
    $InputSsid = Read-Host $PromptLabel
    if ([string]::IsNullOrWhiteSpace($InputSsid) -and -not [string]::IsNullOrWhiteSpace($CurrentSsid)) {
        $Ssid = $CurrentSsid
    } else {
        $Ssid = $InputSsid.Trim()
    }
}

if ([string]::IsNullOrWhiteSpace($Ssid)) {
    Write-Host "[LOI] Ten Wi-Fi chinh khong duoc de trong." -ForegroundColor Red
    exit 1
}

if ([string]::IsNullOrEmpty($Pass)) {
    $SecPass = Read-Host "Mat khau Wi-Fi '$Ssid' (an ky tu)" -AsSecureString
    $Pass = ConvertFrom-SecurePlain $SecPass
}

if ([string]::IsNullOrWhiteSpace($HotspotSsid)) {
    $InputHs = Read-Host "Ten Hotspot dien thoai 2.4 GHz du phong (Enter neu bo qua)"
    $HotspotSsid = $InputHs.Trim()
}

if (-not [string]::IsNullOrWhiteSpace($HotspotSsid) -and [string]::IsNullOrEmpty($HotspotPass)) {
    $SecHsPass = Read-Host "Mat khau Hotspot '$HotspotSsid' (an ky tu)" -AsSecureString
    $HotspotPass = ConvertFrom-SecurePlain $SecHsPass
}

if ([string]::IsNullOrEmpty($OtaPassword)) {
    $SecOta = Read-Host "Mat khau bao ve nap OTA (Enter neu de trong)" -AsSecureString
    $OtaPassword = ConvertFrom-SecurePlain $SecOta
}

$FwDir = $PSScriptRoot
$SecretsPath = Join-Path $FwDir "include\ota_secrets.h"
$LocalIniPath = Join-Path $FwDir "ota_local.ini"

$SsidEsc = ConvertTo-CppStringLiteral $Ssid
$PassEsc = ConvertTo-CppStringLiteral $Pass
$HsSsidEsc = ConvertTo-CppStringLiteral $HotspotSsid
$HsPassEsc = ConvertTo-CppStringLiteral $HotspotPass
$OtaPassEsc = ConvertTo-CppStringLiteral $OtaPassword

$ProfileLines = @("    {`"$SsidEsc`", `"$PassEsc`"},")
if (-not [string]::IsNullOrWhiteSpace($HotspotSsid)) {
    $ProfileLines += "    {`"$HsSsidEsc`", `"$HsPassEsc`"},"
}
$ProfilesBlock = $ProfileLines -join "`r`n"

$SecretsContent = @"
#pragma once

// File duoc sinh tu dong boi setup_wifi_esp32.ps1 (da nam trong .gitignore).
struct WifiProfile {
  const char* ssid;
  const char* pass;
};

static constexpr WifiProfile OTA_WIFI_PROFILES[] = {
$ProfilesBlock
};

static constexpr const char* OTA_HOSTNAME = "esp32-harvester";
static constexpr uint16_t    OTA_PORT     = $OtaPort;
static constexpr const char* OTA_PASSWORD = "$OtaPassEsc";

static constexpr bool        OTA_ENABLE_AP_FALLBACK = true;
static constexpr const char* OTA_AP_SSID            = "ESP32-Harvester-OTA";
static constexpr const char* OTA_AP_PASS            = "harvester2026";
"@

$IniFlags = @(
    "    --port=$OtaPort",
    "    --host_port=$HostPort"
)
if (-not [string]::IsNullOrEmpty($OtaPassword)) {
    $IniFlags += "    --auth=$OtaPassword"
}
$IniFlagsBlock = $IniFlags -join "`r`n"

$LocalIniContent = @"
; File duoc sinh tu dong boi setup_wifi_esp32.ps1 (da nam trong .gitignore).
[env:esp32s3_ota]
upload_port = $DefaultUploadHost
upload_flags =
$IniFlagsBlock
"@

$Utf8NoBom = [System.Text.UTF8Encoding]::new($false)
[System.IO.File]::WriteAllText($SecretsPath, $SecretsContent, $Utf8NoBom)
[System.IO.File]::WriteAllText($LocalIniPath, $LocalIniContent, $Utf8NoBom)

Write-Host ""
Write-Host "[XONG] Da tao thanh cong:" -ForegroundColor Green
Write-Host "  - $SecretsPath" -ForegroundColor Green
Write-Host "  - $LocalIniPath" -ForegroundColor Green
Write-Host ""
Write-Host "Luu y quan trong:" -ForegroundColor Yellow
Write-Host "  - ESP32-S3 chi bat duoc Wi-Fi / Hotspot bang tan 2.4 GHz." -ForegroundColor Yellow
Write-Host "  - 2 file tren da nam trong .gitignore nen KHONG lo mat khau khi push GitHub." -ForegroundColor Yellow
Write-Host "  - Buoc tiep theo (chi 1 lan duy nhat): cam day USB-C vao cong COM tren ESP32 roi chay:" -ForegroundColor Cyan
Write-Host "      powershell -ExecutionPolicy Bypass -File .\firmware_esp32\upload_ota.ps1 -UsbFirstTime" -ForegroundColor Cyan
