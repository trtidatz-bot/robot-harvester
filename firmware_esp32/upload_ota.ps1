# ==============================================================================
# Robot Harvester - Nap firmware ESP32-S3 khong day qua ArduinoOTA (PowerShell)
# Vi du:
#   powershell -ExecutionPolicy Bypass -File .\firmware_esp32\upload_ota.ps1
#   powershell -ExecutionPolicy Bypass -File .\firmware_esp32\upload_ota.ps1 -RpiIp 192.168.137.20
#   powershell -ExecutionPolicy Bypass -File .\firmware_esp32\upload_ota.ps1 -TargetIp 192.168.137.42 -Auth "my_ota_pass"
#   powershell -ExecutionPolicy Bypass -File .\firmware_esp32\upload_ota.ps1 -TargetIp 192.168.4.1
# ==============================================================================

[CmdletBinding()]
param(
    [string]$TargetIp = "",
    [string]$RpiUrl = "http://rpi-harvester.local:5000",
    [string]$RpiIp = "",
    [int]$OtaPort = 3232,
    [int]$HostPort = 3232,
    [string]$Auth = "",
    [switch]$UsbFirstTime,
    [switch]$SkipBuildCheck
)

$ErrorActionPreference = "Stop"

$FwDir = $PSScriptRoot
Set-Location $FwDir

if (-not [string]::IsNullOrWhiteSpace($RpiIp)) {
    $RpiUrl = "http://$($RpiIp.Trim()):5000"
}

# 1. Tim PlatformIO CLI (pio.exe trong PATH, PlatformIO venv, Python Scripts, hoac python -m platformio)
$PioExe = $null
$PioPrefixArgs = @()

$PioCmd = Get-Command pio -ErrorAction SilentlyContinue
if ($null -ne $PioCmd) {
    $PioExe = $PioCmd.Source
} else {
    $CandidatePaths = @(
        (Join-Path $env:USERPROFILE ".platformio\penv\Scripts\pio.exe")
    )
    $PyCmd = Get-Command python -ErrorAction SilentlyContinue
    if ($null -ne $PyCmd) {
        try {
            $PyScripts = (& $PyCmd.Source -c "import sysconfig; print(sysconfig.get_path('scripts'))" 2>$null | Out-String).Trim()
            if (-not [string]::IsNullOrWhiteSpace($PyScripts)) {
                $CandidatePaths += (Join-Path $PyScripts "pio.exe")
            }
        } catch { }
    }
    $PyRoot = Join-Path $env:LOCALAPPDATA "Programs\Python"
    if (Test-Path $PyRoot) {
        Get-ChildItem -Path $PyRoot -Directory -ErrorAction SilentlyContinue | ForEach-Object {
            $CandidatePaths += (Join-Path $_.FullName "Scripts\pio.exe")
        }
    }
    foreach ($cand in $CandidatePaths) {
        if (Test-Path $cand) {
            $PioExe = $cand
            break
        }
    }
    if ([string]::IsNullOrWhiteSpace($PioExe) -and $null -ne $PyCmd) {
        & $PyCmd.Source -m platformio --version *> $null
        if ($LASTEXITCODE -eq 0) {
            $PioExe = $PyCmd.Source
            $PioPrefixArgs = @("-m", "platformio")
        }
    }
}

if ([string]::IsNullOrWhiteSpace($PioExe)) {
    Write-Host "[LOI] Khong tim thay PlatformIO CLI ('pio')." -ForegroundColor Red
    Write-Host "  -> Cai PlatformIO IDE trong VS Code hoac chay:" -ForegroundColor Yellow
    Write-Host "     python -m pip install -U platformio" -ForegroundColor Yellow
    exit 1
}

# 1b. Che do nap moi lan dau qua cap USB-C COM/UART
if ($UsbFirstTime) {
    Write-Host "[USB] Che do nap moi lan dau cho ESP32-S3 qua cong USB-C 'COM / UART'..." -ForegroundColor Cyan
    if (-not (Test-Path (Join-Path $FwDir "include\ota_secrets.h"))) {
        Write-Host "  [LUU Y] Chua co 'include\ota_secrets.h' -> hay chay 'setup_wifi_esp32.ps1' truoc de dien Wi-Fi/Hotspot 2.4 GHz." -ForegroundColor Yellow
    }
    $Ports = [System.IO.Ports.SerialPort]::GetPortNames()
    if (-not $Ports -or $Ports.Count -eq 0) {
        Write-Host "[LOI] Chua phat hien bo ESP32-S3 nao tren cong USB/COM." -ForegroundColor Red
        Write-Host "  -> Cam cap du lieu vao cong USB-C ghi 'COM' (hoac 'UART') tren ESP32-S3-DevKitC-1 roi chay lai." -ForegroundColor Yellow
        exit 1
    }
    Write-Host ("  -> Cong COM phat hien: " + ($Ports -join ", ")) -ForegroundColor Green
    & $PioExe @PioPrefixArgs run -e esp32s3 -t upload
    $UsbExit = $LASTEXITCODE
    if ($UsbExit -ne 0) {
        Write-Host "[LOI] Nap USB lan dau that bai (exit=$UsbExit). Kiem tra cap du lieu & cong 'COM'." -ForegroundColor Red
        exit $UsbExit
    }
    Write-Host ""
    Write-Host "HOAN TAT NAP MOI LAN DAU! Tu lan sau ban co the rut cap va dung upload_ota.ps1 (khong day)." -ForegroundColor Green
    exit 0
}

# 2. Tu dong do IP ESP32 qua RPi Dashboard neu chua truyen -TargetIp
$ResolvedTarget = $TargetIp.Trim()
$ResolvedPort = $OtaPort
if ([string]::IsNullOrWhiteSpace($ResolvedTarget)) {
    $NetEndpoint = "$($RpiUrl.TrimEnd('/'))/api/system/network"
    Write-Host "[1/3] Dang lay IP ESP32-S3 tu RPi: $NetEndpoint ..." -ForegroundColor Cyan
    try {
        $NetInfo = Invoke-RestMethod -Method Get -Uri $NetEndpoint -TimeoutSec 3
        $EspInfo = $NetInfo.esp32
        if ($null -ne $EspInfo) {
            if ($EspInfo.ota_locked_match -eq $true) {
                Write-Host "[KHOA AN TOAN] Robot dang chay tran (LA16-11 Start / match_active == 1)." -ForegroundColor Red
                Write-Host "  -> ArduinoOTA da bi khoa cung. Giu LA16-11 >= 3s (hoac gui lenh reset STANDBY) roi thu lai." -ForegroundColor Yellow
                exit 3
            }
            if ($EspInfo.uart_connected -eq $false) {
                Write-Host "  [CANH BAO] RPi bao mat ket noi UART1 voi ESP32-S3; IP lay duoc co the khong moi." -ForegroundColor Yellow
            }
            if ($null -ne $EspInfo.ota_ready -and $EspInfo.ota_ready -eq $false) {
                Write-Host "  [CANH BAO] ESP32-S3 bao ota_ready == false; co the ESP32 chua ket noi Wi-Fi hoac dang khoa OTA." -ForegroundColor Yellow
            }
            if ($null -ne $EspInfo.ota_port -and [int]$EspInfo.ota_port -gt 0) {
                $ResolvedPort = [int]$EspInfo.ota_port
            }
            if (-not [string]::IsNullOrWhiteSpace([string]$EspInfo.ip)) {
                $ResolvedTarget = ([string]$EspInfo.ip).Trim()
                Write-Host "  -> Tim thay IP song qua UART1/RPi: $ResolvedTarget (port=$ResolvedPort)" -ForegroundColor Green
            } elseif (-not [string]::IsNullOrWhiteSpace([string]$EspInfo.recommended_upload_port)) {
                $ResolvedTarget = ([string]$EspInfo.recommended_upload_port).Trim()
                Write-Host "  -> Chua co IPv4, fallback: $ResolvedTarget" -ForegroundColor Yellow
            }
        }
    } catch {
        Write-Host "  -> Khong lien lac duoc voi RPi ($($_.Exception.Message))." -ForegroundColor Yellow
    }

    if ([string]::IsNullOrWhiteSpace($ResolvedTarget)) {
        $ResolvedTarget = "esp32-harvester.local"
        Write-Host "  -> Fallback mDNS: $ResolvedTarget" -ForegroundColor Yellow
    }
} else {
    Write-Host "[1/3] Dung truc tiep dich OTA do nguoi dung chi dinh: $ResolvedTarget" -ForegroundColor Cyan
}

# 3. Kiem tra build flag tuy chon
$OtaLocalIni = Join-Path $FwDir "ota_local.ini"
if (-not $SkipBuildCheck) {
    Write-Host "[2/3] Kiem tra cau hinh PlatformIO env 'esp32s3_ota'..." -ForegroundColor Cyan
    if (-not (Test-Path (Join-Path $FwDir "include\ota_secrets.h"))) {
        Write-Host "  [LUU Y] Chua co 'include\ota_secrets.h' -> firmware se dung Wi-Fi mac dinh trong code." -ForegroundColor Yellow
    }
} else {
    Write-Host "[2/3] Bo qua kiem tra nhanh (-SkipBuildCheck)." -ForegroundColor DarkGray
}

# 4. Chay upload OTA
# Giu nguyen --port / --host_port khi can truyen --auth bang tham so lenh.
$PrevUploadFlags = $env:PLATFORMIO_UPLOAD_FLAGS
$ChangedUploadFlags = $false
if (-not [string]::IsNullOrWhiteSpace($Auth) -or $ResolvedPort -ne 3232 -or $HostPort -ne 3232) {
    $FlagParts = @("--port=$ResolvedPort", "--host_port=$HostPort")
    if (-not [string]::IsNullOrWhiteSpace($Auth)) {
        $FlagParts += "--auth=$Auth"
    }
    $env:PLATFORMIO_UPLOAD_FLAGS = ($FlagParts -join " ")
    $ChangedUploadFlags = $true
} else {
    if (Test-Path $OtaLocalIni) {
        Write-Host "  -> Phat hien 'ota_local.ini' (tu dong ap dung cau hinh cuc bo)." -ForegroundColor DarkGray
    }
}

Write-Host "[3/3] Dang nap OTA toi $ResolvedTarget (port=$ResolvedPort, host_port=$HostPort)..." -ForegroundColor Cyan
try {
    & $PioExe @PioPrefixArgs run -e esp32s3_ota -t upload --upload-port $ResolvedTarget
    $UploadExit = $LASTEXITCODE
} finally {
    if ($ChangedUploadFlags) {
        if ($null -eq $PrevUploadFlags) {
            Remove-Item Env:PLATFORMIO_UPLOAD_FLAGS -ErrorAction SilentlyContinue
        } else {
            $env:PLATFORMIO_UPLOAD_FLAGS = $PrevUploadFlags
        }
    }
}

if ($UploadExit -ne 0) {
    Write-Host ""
    Write-Host "[LOI] Nap ArduinoOTA that bai (exit=$UploadExit)." -ForegroundColor Red
    Write-Host "Goi y kiem tra nhanh:" -ForegroundColor Yellow
    Write-Host "  1. Wi-Fi / Hotspot phai la bang tan 2.4 GHz (ESP32-S3 KHONG bat duoc 5 GHz)." -ForegroundColor Yellow
    Write-Host "     iPhone: bat 'Maximize Compatibility'. Android: chon 2.4 GHz." -ForegroundColor Yellow
    Write-Host "  2. Tren Windows, chuyen Network Profile cua Hotspot sang 'Private'" -ForegroundColor Yellow
    Write-Host "     va cho phep port TCP $HostPort (hoac python.exe) qua Windows Firewall." -ForegroundColor Yellow
    Write-Host "  3. Dam bao robot o trang thai STANDBY (chua bam LA16-11 Start) va da nha E-Stop." -ForegroundColor Yellow
    Write-Host "  4. Neu khong co Wi-Fi/Hotspot ngoai, bat vao SoftAP cuu ho 'ESP32-Harvester-OTA'" -ForegroundColor Yellow
    Write-Host "     va chay lai voi: -TargetIp 192.168.4.1" -ForegroundColor Yellow
    exit $UploadExit
}

Write-Host ""
Write-Host "HOAN TAT NAP ARDUINOOTA TOI $ResolvedTarget!" -ForegroundColor Green
exit 0
