# ==============================================================================
# Robot Harvester - Day code tu Windows len GitHub & tuy chon kich RPi dong bo
# Vi du:
#   powershell -ExecutionPolicy Bypass -File .\vision_rpi\push_github.ps1 -Message "Cap nhat vision"
#   powershell -ExecutionPolicy Bypass -File .\vision_rpi\push_github.ps1 -Message "Cap nhat vision" -TriggerRpi
#   powershell -ExecutionPolicy Bypass -File .\vision_rpi\push_github.ps1 -RepoUrl "https://github.com/<user>/<repo>.git" -Message "Initial commit"
# ==============================================================================

[CmdletBinding()]
param(
    [string]$Message = "chore: update Robot Harvester code",
    [string]$Branch = "main",
    [string]$Remote = "origin",
    [string]$RepoUrl = "",
    [switch]$TriggerRpi,
    [string]$RpiUrl = "http://thha.local:5000"
)

$ErrorActionPreference = "Stop"

$RepoRoot = Split-Path -Parent $PSScriptRoot
Set-Location $RepoRoot

# 1. Kiem tra git co san tren Windows
if (-not (Get-Command git -ErrorAction SilentlyContinue)) {
    Write-Host "[LOI] May Windows chua cai dat 'git' (hoac chua co trong PATH)." -ForegroundColor Red
    Write-Host "  -> Cai nhanh bang PowerShell: winget install --id Git.Git -e" -ForegroundColor Yellow
    exit 1
}

# 2. Khoi tao repo neu chua co .git
if (-not (Test-Path (Join-Path $RepoRoot ".git"))) {
    if ([string]::IsNullOrWhiteSpace($RepoUrl)) {
        Write-Host "[LOI] Thu muc du an chua khoi tao Git (.git)." -ForegroundColor Red
        Write-Host "  -> Chay lai kem -RepoUrl `"https://github.com/<user>/<repo>.git`"" -ForegroundColor Yellow
        exit 1
    }
    Write-Host "[1/4] Khoi tao Git repo (nhanh '$Branch') & gan remote '$Remote'..." -ForegroundColor Cyan
    git init -b $Branch
    if ($LASTEXITCODE -ne 0) { throw "git init that bai." }
    git remote add $Remote $RepoUrl
    if ($LASTEXITCODE -ne 0) { throw "git remote add that bai." }
} elseif (-not [string]::IsNullOrWhiteSpace($RepoUrl)) {
    git remote get-url $Remote 2>$null | Out-Null
    if ($LASTEXITCODE -eq 0) {
        git remote set-url $Remote $RepoUrl
    } else {
        git remote add $Remote $RepoUrl
    }
}

# 3. Stage & commit thay doi (neu co)
Write-Host "[2/4] Kiem tra & commit thay doi tai '$RepoRoot'..." -ForegroundColor Cyan
git add -A
$StatusLines = git status --porcelain
if ($StatusLines) {
    git commit -m $Message
    if ($LASTEXITCODE -ne 0) { throw "git commit that bai." }
} else {
    Write-Host "  -> Khong co thay doi moi can commit." -ForegroundColor DarkGray
}

# 4. Push len GitHub
Write-Host "[3/4] Day code len GitHub ($Remote/$Branch)..." -ForegroundColor Cyan
git push -u $Remote $Branch
if ($LASTEXITCODE -ne 0) { throw "git push that bai. Kiem tra quyen truy cap GitHub / RepoUrl." }

# 5. Tuy chon: kich RPi tu dong keo code qua Web API (khong can mo SSH)
if ($TriggerRpi) {
    $SyncEndpoint = "$($RpiUrl.TrimEnd('/'))/api/system/git-sync"
    Write-Host "[4/4] Gui yeu cau dong bo toi RPi: $SyncEndpoint ..." -ForegroundColor Cyan
    try {
        $Resp = Invoke-RestMethod -Method Post -Uri $SyncEndpoint -ContentType "application/json" -Body "{}" -TimeoutSec 30
        Write-Host ("  -> Ket qua RPi: " + ($Resp | ConvertTo-Json -Compress)) -ForegroundColor Green
    } catch {
        Write-Host "[CANH BAO] Push GitHub thanh cong, nhung khong kich duoc RPi tu dong: $($_.Exception.Message)" -ForegroundColor Yellow
        Write-Host "  -> Co the bam nut 'Dong bo GitHub' tren $RpiUrl hoac chay: bash ~/robot_harvester/vision_rpi/sync_github.sh" -ForegroundColor Yellow
    }
} else {
    Write-Host "[4/4] Bo qua kich RPi tu dong (them -TriggerRpi neu muon RPi keo code ngay)." -ForegroundColor DarkGray
}

Write-Host "HOAN TAT DONG BO GITHUB!" -ForegroundColor Green
