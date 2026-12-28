# ==============================================================================
# Robot Harvester - Day model fruit_yolo.onnx len RPi 4B & benchmark onnxruntime
# Vi du:
#   powershell -ExecutionPolicy Bypass -File .\vision_rpi\deploy_model_rpi.ps1
#   powershell -ExecutionPolicy Bypass -File .\vision_rpi\deploy_model_rpi.ps1 -RpiHost "admin@192.168.137.10"
# ==============================================================================

[CmdletBinding()]
param(
    [string]$RpiHost = "rpi-harvester",
    [string]$ModelPath = "vision_rpi/models/fruit_yolo.onnx",
    [string]$RemoteDir = "/home/admin/robot_harvester/vision_rpi/models",
    [switch]$SkipBenchmark
)

$ErrorActionPreference = "Stop"

$RepoRoot = Split-Path -Parent $PSScriptRoot
Set-Location $RepoRoot

if (-not (Test-Path -LiteralPath $ModelPath)) {
    Write-Host "[LOI] Khong tim thay file model: $ModelPath" -ForegroundColor Red
    exit 1
}

$ModelItem = Get-Item -LiteralPath $ModelPath
$Ext = $ModelItem.Extension.ToLowerInvariant()
$FilesToCopy = @($ModelItem.FullName)
if ($Ext -eq ".param") {
    $BinPath = [System.IO.Path]::ChangeExtension($ModelItem.FullName, ".bin")
    if (-not (Test-Path -LiteralPath $BinPath)) {
        Write-Host "[LOI] Thieu file weights NCNN di kem: $BinPath" -ForegroundColor Red
        exit 1
    }
    $FilesToCopy += $BinPath
}

$FileSizeMB = [Math]::Round((($FilesToCopy | ForEach-Object { (Get-Item -LiteralPath $_).Length } | Measure-Object -Sum).Sum / 1MB), 2)
Write-Host "[1/3] Tao thu muc dich tren $RpiHost`: $RemoteDir ..." -ForegroundColor Cyan
ssh $RpiHost "mkdir -p $RemoteDir"
if ($LASTEXITCODE -ne 0) {
    Write-Host "[LOI] Khong ket noi duoc SSH toi $RpiHost. Kiem tra RPi da bat va cung mang Wi-Fi/Hotspot." -ForegroundColor Red
    exit $LASTEXITCODE
}

$RemoteModel = "$RemoteDir/$($ModelItem.Name)"
Write-Host "[2/3] Dang chep $($FilesToCopy.Count) file ($FileSizeMB MB) -> ${RpiHost}:$RemoteDir/ ..." -ForegroundColor Cyan
scp @FilesToCopy "${RpiHost}:$RemoteDir/"
if ($LASTEXITCODE -ne 0) {
    Write-Host "[LOI] scp model that bai." -ForegroundColor Red
    exit $LASTEXITCODE
}

if (-not $SkipBenchmark) {
    Write-Host "[3/3] Chay benchmark ($($ModelItem.Name)) tren RPi 4B (threads=2, imgsz=640)..." -ForegroundColor Cyan
    ssh $RpiHost "/home/admin/robot_venv/bin/python /home/admin/robot_harvester/vision_rpi/export_yolo_onnx.py --benchmark-only --out $RemoteModel"
    if ($LASTEXITCODE -ne 0) {
        Write-Host "[CANH BAO] Benchmark that bai (kiem tra lai /home/admin/robot_venv va export_yolo_onnx.py tren RPi)." -ForegroundColor Yellow
    }
} else {
    Write-Host "[3/3] Bo qua benchmark (-SkipBenchmark)." -ForegroundColor DarkGray
}

Write-Host ""
Write-Host "HOAN TAT DEPLOY MODEL!" -ForegroundColor Green
Write-Host "Buoc tiep theo tren Web Dashboard (http://rpi-harvester.local:5000/):" -ForegroundColor Yellow
Write-Host "  1. Nhap yolo_model_path = $RemoteModel"
Write-Host "  2. Xac nhan portrait_rotation = 90_cw, Z_cam = 425 (do lai thuc te neu doi)"
Write-Host "  3. Bam 'Luu & Ap dung', sau do bam 'Quet Motion-Stereo 3 diem' de kiem chung."
