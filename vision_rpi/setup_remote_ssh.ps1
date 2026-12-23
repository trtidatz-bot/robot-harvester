# ==============================================================================
# Robot Harvester - Setup SSH bao tri du phong tu Windows -> Raspberry Pi 4B
# LUU Y: Luong tai & cap nhat code chinh da chuyen sang GitHub Sync
#        (setup_github_rpi.sh, sync_github.sh, push_github.ps1).
# Chay tren PowerShell Windows tai thu muc goc repo:
#   powershell -ExecutionPolicy Bypass -File .\vision_rpi\setup_remote_ssh.ps1
# ==============================================================================

[CmdletBinding()]
param(
    [string]$HostAlias = "rpi-harvester",
    [string]$RemoteHost = "rpi-harvester.local",
    [string]$RemoteUser = "admin",
    [string]$RemoteProjectDir = "~/robot_harvester"
)

$ErrorActionPreference = "Stop"

$SshDir = Join-Path $env:USERPROFILE ".ssh"
$KeyPath = Join-Path $SshDir "id_ed25519"
$PubKeyPath = "$KeyPath.pub"
$SshConfigPath = Join-Path $SshDir "config"

$RepoRoot = Split-Path -Parent $PSScriptRoot
$LocalVsCodeSettings = Join-Path $RepoRoot ".vscode\settings.json"
$LocalVisionDir = $PSScriptRoot

if (-not (Test-Path $SshDir)) {
    New-Item -ItemType Directory -Path $SshDir -Force | Out-Null
}

Write-Host "[1/5] Kiem tra SSH key ed25519..." -ForegroundColor Cyan
if (-not (Test-Path $KeyPath)) {
    Write-Host "  -> Chua co key, dang tao $KeyPath (nhan Enter neu muon de trong passphrase)..."
    ssh-keygen -t ed25519 -C "robot-harvester-dev" -f $KeyPath
    if ($LASTEXITCODE -ne 0) { throw "Tao SSH key that bai." }
} else {
    Write-Host "  -> Da co san $KeyPath."
}

Write-Host "[2/5] Day public key len $RemoteUser@$RemoteHost (nhap mat khau Pi 1 lan duy nhat)..." -ForegroundColor Cyan
$PubKey = (Get-Content -Raw $PubKeyPath).Trim()
$RemoteAuthCmd = "mkdir -p ~/.ssh && chmod 700 ~/.ssh && touch ~/.ssh/authorized_keys && chmod 600 ~/.ssh/authorized_keys && (grep -qxF '$PubKey' ~/.ssh/authorized_keys || printf '%s\n' '$PubKey' >> ~/.ssh/authorized_keys)"
ssh "$RemoteUser@$RemoteHost" $RemoteAuthCmd
if ($LASTEXITCODE -ne 0) { throw "Khong the day public key sang $RemoteUser@$RemoteHost." }

Write-Host "[3/5] Cap nhat ~/.ssh/config voi alias '$HostAlias'..." -ForegroundColor Cyan
$Utf8NoBom = New-Object System.Text.UTF8Encoding($false)
$ExistingConfig = if (Test-Path $SshConfigPath) { Get-Content -Raw $SshConfigPath } else { "" }

if ($ExistingConfig -match "(?m)^Host\s+$([regex]::Escape($HostAlias))\b") {
    Write-Host "  -> Block 'Host $HostAlias' da ton tai trong $SshConfigPath (giu nguyen)."
} else {
    $ConfigBlock = @"

Host $HostAlias
    HostName $RemoteHost
    User $RemoteUser
    IdentityFile ~/.ssh/id_ed25519
    ServerAliveInterval 30
    ServerAliveCountMax 3
"@
    $NewConfig = ($ExistingConfig.TrimEnd() + $ConfigBlock.TrimStart("`r", "`n") + "`n").TrimStart("`r", "`n")
    if ($ExistingConfig.Trim().Length -gt 0) {
        $NewConfig = $ExistingConfig.TrimEnd() + "`n`n" + $ConfigBlock.TrimStart("`r", "`n") + "`n"
    }
    [System.IO.File]::WriteAllText($SshConfigPath, $NewConfig, $Utf8NoBom)
    Write-Host "  -> Da them 'Host $HostAlias' vao $SshConfigPath."
}

Write-Host "[4/5] Dong bo .vscode/settings.json & toan bo thu muc vision_rpi/ len Pi ($RemoteProjectDir)..." -ForegroundColor Cyan
ssh $HostAlias "mkdir -p $RemoteProjectDir/.vscode $RemoteProjectDir/vision_rpi"
if ($LASTEXITCODE -ne 0) { throw "Ket noi qua alias '$HostAlias' that bai." }

if (Test-Path $LocalVsCodeSettings) {
    scp $LocalVsCodeSettings "${HostAlias}:$RemoteProjectDir/.vscode/settings.json"
    if ($LASTEXITCODE -ne 0) { throw "Dong bo .vscode/settings.json that bai." }
}
scp -r $LocalVisionDir "${HostAlias}:$RemoteProjectDir/"
if ($LASTEXITCODE -ne 0) { throw "Dong bo thu muc vision_rpi/ that bai." }

Write-Host "[5/5] Kiem tra webcam & chay toan bo unit test tren Pi..." -ForegroundColor Cyan
$RemoteTestCmd = "v4l2-ctl --list-devices || true; echo '--- UNITTEST ---'; cd $RemoteProjectDir && ~/robot_venv/bin/python -m unittest discover -s vision_rpi/tests -v"
ssh $HostAlias $RemoteTestCmd
if ($LASTEXITCODE -ne 0) { throw "Unit test tren Pi that bai." }

Write-Host ""
Write-Host "HOAN TAT! Tu gio co the SSH khong mat khau:  ssh $HostAlias" -ForegroundColor Green
Write-Host "Trong VS Code: Ctrl+Shift+P -> Remote-SSH: Connect to Host... -> $HostAlias -> Open Folder: /home/$RemoteUser/robot_harvester" -ForegroundColor Green
