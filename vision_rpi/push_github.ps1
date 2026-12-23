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
    [string]$RpiUrl = "http://rpi-harvester.local:5000",
    [string]$RpiIp = "",
    [switch]$SkipSyncCheck
)

$ErrorActionPreference = "Stop"

if (-not [string]::IsNullOrWhiteSpace($RpiIp)) {
    $RpiUrl = "http://$($RpiIp.Trim()):5000"
}

$RepoRoot = Split-Path -Parent $PSScriptRoot
Set-Location $RepoRoot

# 1. Tim git tren Windows (tu dong do PATH va cac thu muc cai dat mac dinh)
$GitExe = $null
$GitCmd = Get-Command git -ErrorAction SilentlyContinue
if ($null -ne $GitCmd) {
    $GitExe = $GitCmd.Source
} else {
    $GitCandidates = @(
        "C:\Program Files\Git\cmd\git.exe",
        "C:\Program Files (x86)\Git\cmd\git.exe",
        (Join-Path $env:LOCALAPPDATA "Programs\Git\cmd\git.exe")
    )
    foreach ($cand in $GitCandidates) {
        if (Test-Path $cand) {
            $GitExe = $cand
            break
        }
    }
}
if ([string]::IsNullOrWhiteSpace($GitExe)) {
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
    & $GitExe init -b $Branch
    if ($LASTEXITCODE -ne 0) { throw "git init that bai." }
    & $GitExe remote add $Remote $RepoUrl
    if ($LASTEXITCODE -ne 0) { throw "git remote add that bai." }
} elseif (-not [string]::IsNullOrWhiteSpace($RepoUrl)) {
    & $GitExe remote get-url $Remote 2>$null | Out-Null
    if ($LASTEXITCODE -eq 0) {
        & $GitExe remote set-url $Remote $RepoUrl
    } else {
        & $GitExe remote add $Remote $RepoUrl
    }
}

# 2b. Tu dong kiem tra dong bo cheo (BOM, Pinout, UART1, FK/IK, Soft Limit, FPS, scripts)
if (-not $SkipSyncCheck) {
    $SyncAuditScript = Join-Path $RepoRoot "scripts\verify_project_sync.py"
    if (Test-Path $SyncAuditScript) {
        Write-Host "[1b/4] Kiem tra dong bo cheo du an (verify_project_sync.py)..." -ForegroundColor Cyan
        python $SyncAuditScript
        if ($LASTEXITCODE -ne 0) {
            Write-Host "[LOI] Phat hien lech dong bo du an! Sua loi truoc khi push (hoac them -SkipSyncCheck)." -ForegroundColor Red
            exit $LASTEXITCODE
        }
    }
}

# 3. Stage & commit thay doi (neu co)
Write-Host "[2/4] Kiem tra & commit thay doi tai '$RepoRoot'..." -ForegroundColor Cyan
& $GitExe add -A
$StatusLines = & $GitExe status --porcelain
if ($StatusLines) {
    & $GitExe commit -m $Message
    if ($LASTEXITCODE -ne 0) { throw "git commit that bai." }
} else {
    Write-Host "  -> Khong co thay doi moi can commit." -ForegroundColor DarkGray
}

# 4. Push len GitHub
Write-Host "[3/4] Day code len GitHub ($Remote/$Branch)..." -ForegroundColor Cyan
& $GitExe push -u $Remote $Branch
if ($LASTEXITCODE -ne 0) { throw "git push that bai. Kiem tra quyen truy cap GitHub / RepoUrl." }

# 5. Tuy chon: kich RPi tu dong keo code qua Web API (khong can mo SSH)
if ($TriggerRpi) {
    $SyncEndpoint = "$($RpiUrl.TrimEnd('/'))/api/system/git-sync"
    Write-Host "[4/4] Gui yeu cau dong bo toi RPi: $SyncEndpoint ..." -ForegroundColor Cyan
    try {
        $Resp = Invoke-RestMethod -Method Post -Uri $SyncEndpoint -ContentType "application/json" -Body "{}" -TimeoutSec 60
        $GitInfo = $Resp.git_status
        if ($null -ne $GitInfo -and $GitInfo.is_git_repo) {
            $Br = if ($GitInfo.branch) { $GitInfo.branch } else { $Branch }
            $Sha = if ($GitInfo.commit_short) { $GitInfo.commit_short } else { "?" }
            Write-Host ("  -> Ket qua RPi: $Br@$Sha | updated=$($Resp.updated) | restarting=$($Resp.restarting)") -ForegroundColor Green
        } else {
            Write-Host ("  -> Ket qua RPi: " + ($Resp | ConvertTo-Json -Compress)) -ForegroundColor Green
        }
    } catch {
        $StatusCode = $null
        if ($null -ne $_.Exception.Response -and $null -ne $_.Exception.Response.StatusCode) {
            try { $StatusCode = [int]$_.Exception.Response.StatusCode.value__ } catch { $StatusCode = $null }
        }
        if ($StatusCode -eq 403) {
            Write-Host "[KHOA AN TOAN] Push GitHub thanh cong, nhung RPi tu choi dong bo (HTTP 403: match_active == 1)." -ForegroundColor Yellow
            Write-Host "  -> Cho ket thuc tran / reset STANDBY roi bam 'Dong bo GitHub' tren $RpiUrl." -ForegroundColor Yellow
        } else {
            Write-Host "[CANH BAO] Push GitHub thanh cong, nhung khong kich duoc RPi tu dong: $($_.Exception.Message)" -ForegroundColor Yellow
            Write-Host "  -> Neu Hotspot khong phan giai duoc mDNS, dung -RpiIp <IP_RPI> hoac bam 'Dong bo GitHub' tren $RpiUrl." -ForegroundColor Yellow
        }
    }
} else {
    Write-Host "[4/4] Bo qua kich RPi tu dong (them -TriggerRpi neu muon RPi keo code ngay)." -ForegroundColor DarkGray
}

Write-Host "HOAN TAT DONG BO GITHUB!" -ForegroundColor Green
