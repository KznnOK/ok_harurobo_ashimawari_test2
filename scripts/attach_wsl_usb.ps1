<#
.SYNOPSIS
    春ロボ足回り用の USB 機器（CANable2 / DualShock 4 / IMU）を WSL2 へ一括アタッチするスクリプト。
.DESCRIPTION
    ポート番号 (BUSID) ではなく機器固有の VID:PID (--hardware-id) で接続します。
    初回のみ「Not shared」の機器を管理者 PowerShell で `usbipd bind --busid <番号>` してください。
    ※ PC 内蔵 Bluetooth は誤操作防止のため対象外にしています。
#>

$ErrorActionPreference = 'Continue'

$targets = @(
    @{ Name = 'CANable2 (USB-CAN)'; HardwareId = '1d50:606f' },
    @{ Name = 'DualShock 4';        HardwareId = '054c:09cc' },
    @{ Name = 'IMU (CH343)';        HardwareId = '1a86:55d3' },
    @{ Name = 'IMU (CH340)';        HardwareId = '1a86:7523' },
    @{ Name = 'IMU (ESP32-S3 USB)'; HardwareId = '303a:1001' }
)

if (-not (Get-Command usbipd -ErrorAction SilentlyContinue)) {
    Write-Host '[ERROR] usbipd が見つかりません。usbipd-win をインストールしてください。' -ForegroundColor Red
    exit 1
}

$listText = (usbipd list | Out-String)

if ($listText -match '0483:df11') {
    Write-Host '[WARN] CANable2 が DFU モード (0483:df11) になっています。一度抜いてボタンを押さずに挿し直してください。' -ForegroundColor Yellow
}

Write-Host '=== WSL2 への USB 一括アタッチを開始します ===' -ForegroundColor Cyan

$attachedAny = $false
foreach ($item in $targets) {
    $hwid = $item.HardwareId
    $name = $item.Name
    $line = ($listText -split "`r?`n") | Where-Object { $_ -match [regex]::Escape($hwid) } | Select-Object -First 1

    if (-not $line) {
        continue
    }

    if ($line -match 'Attached') {
        Write-Host "[OK]   $name ($hwid) はすでに WSL2 へアタッチ済みです。" -ForegroundColor Green
        $attachedAny = $true
        continue
    }

    if ($line -match 'Not shared') {
        $busid = ($line.Trim() -split '\s+')[0]
        Write-Host "[WARN] $name ($hwid / BUSID $busid) が未共有です。管理者 PowerShell で初回のみ次を実行してください:" -ForegroundColor Yellow
        Write-Host "       usbipd bind --busid $busid" -ForegroundColor Yellow
        continue
    }

    Write-Host "[INFO] $name ($hwid) を WSL2 へアタッチします..." -ForegroundColor Cyan
    usbipd attach --wsl --hardware-id $hwid
    if ($LASTEXITCODE -eq 0) {
        Write-Host "[OK]   $name ($hwid) アタッチ完了" -ForegroundColor Green
        $attachedAny = $true
    } else {
        Write-Host "[WARN] $name ($hwid) のアタッチに失敗しました。" -ForegroundColor Yellow
    }
}

if (-not $attachedAny) {
    Write-Host '[WARN] 対象機器が見つかりませんでした。ケーブル接続を確認してください。' -ForegroundColor Yellow
}

Write-Host ''
Write-Host '=== 現在の usbipd list ===' -ForegroundColor Cyan
usbipd list
