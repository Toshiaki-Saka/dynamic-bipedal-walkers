#Requires -Version 7
<#
.SYNOPSIS
    walking_robot を実行し、オプションでアニメーションを表示する
.PARAMETER Config
    実行ファイルの構成 (Debug / Release)。デフォルト: Release
.PARAMETER Animate
    実行後に animate_robot.py を起動する
.PARAMETER NoBuild
    ビルドをスキップして実行のみ行う
.EXAMPLE
    .\run.ps1
    .\run.ps1 -Animate
    .\run.ps1 -Config Debug -Animate
    .\run.ps1 -NoBuild -Animate
#>
param(
    [ValidateSet('Debug', 'Release')]
    [string]$Config = 'Release',
    [switch]$Animate,
    [switch]$NoBuild
)

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

$ProjectRoot = $PSScriptRoot
$BuildDir    = Join-Path $ProjectRoot 'build'
$Exe         = Join-Path $BuildDir "$Config\walking_robot.exe"

# ── 必要に応じてビルド ─────────────────────────────────────────────────────
if (-not $NoBuild) {
    Write-Host ">> ビルドを実行します..." -ForegroundColor Cyan
    & "$ProjectRoot\build.ps1" -Config $Config
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
}

# ── 実行ファイルの確認 ─────────────────────────────────────────────────────
if (-not (Test-Path $Exe)) {
    Write-Error "実行ファイルが見つかりません: $Exe`nまず .\build.ps1 を実行してください。"
    exit 1
}

# ── シミュレーション実行 ───────────────────────────────────────────────────
Write-Host "`n== シミュレーション開始 ==" -ForegroundColor Cyan
Push-Location $ProjectRoot
try {
    & $Exe
    if ($LASTEXITCODE -ne 0) { Write-Error "シミュレーションが異常終了しました (code=$LASTEXITCODE)。"; exit $LASTEXITCODE }
} finally {
    Pop-Location
}
Write-Host "== シミュレーション完了 ==" -ForegroundColor Green

# ── アニメーション ─────────────────────────────────────────────────────────
if ($Animate) {
    $PyScript = Join-Path $ProjectRoot 'animate_robot.py'
    if (-not (Test-Path $PyScript)) {
        Write-Warning "animate_robot.py が見つかりません。アニメーションをスキップします。"
    } else {
        Write-Host "`n== アニメーション起動 ==" -ForegroundColor Cyan
        $py = (Get-Command python -ErrorAction SilentlyContinue) ?? (Get-Command python3 -ErrorAction SilentlyContinue)
        if (-not $py) { Write-Error "Python が見つかりません。PATH を確認してください。"; exit 1 }
        & $py.Source $PyScript
    }
}
