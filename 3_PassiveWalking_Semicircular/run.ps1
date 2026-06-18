#Requires -Version 7
<# 実行スクリプト — sc_walker (半円足受動歩行シミュレータ)
   使い方:
     .\run.ps1                  # シミュレーション実行のみ
     .\run.ps1 -Animate         # 実行後に animate.py でアニメーション表示
     .\run.ps1 -Config Debug    # デバッグビルド版を実行
     .\run.ps1 -AnimateOnly     # 既存の result.csv からアニメーションのみ表示
#>
param(
    [string] $Config      = "Release",
    [switch] $Animate,
    [switch] $AnimateOnly
)

Set-StrictMode -Version Latest
$ErrorActionPreference = "Stop"

$ProjectRoot = $PSScriptRoot
$BuildDir    = Join-Path $ProjectRoot "build"

# ── シミュレーション実行 ──────────────────────────────────────────────────
if (-not $AnimateOnly) {
    # 実行ファイルの検索 (MSVC マルチ構成 / Ninja 単一構成 両対応)
    $exeCandidates = @(
        Join-Path $BuildDir "$Config\sc_walker.exe"
        Join-Path $BuildDir "sc_walker.exe"
    )
    $exe = $exeCandidates | Where-Object { Test-Path $_ } | Select-Object -First 1

    if (-not $exe) {
        Write-Error "[run] 実行ファイルが見つかりません。先に .\build.ps1 を実行してください。"
    }

    Write-Host "[run] シミュレーション開始: $exe" -ForegroundColor Cyan
    Push-Location $ProjectRoot
    try {
        & $exe
        if ($LASTEXITCODE -ne 0) {
            Write-Error "[run] sc_walker が異常終了しました (exit code: $LASTEXITCODE)。"
        }
    } finally {
        Pop-Location
    }
    Write-Host "[run] シミュレーション完了。出力ファイル: result.csv, energy.csv, lambda.csv, period.csv" -ForegroundColor Green
}

# ── アニメーション表示 ──────────────────────────────────────────────────────
if ($Animate -or $AnimateOnly) {
    $animScript = Join-Path $ProjectRoot "animate.py"
    if (-not (Test-Path $animScript)) {
        Write-Error "[run] animate.py が見つかりません。"
    }

    # python / python3 のどちらが使えるか確認
    $py = $null
    foreach ($cmd in @("python", "python3")) {
        if (Get-Command $cmd -ErrorAction SilentlyContinue) { $py = $cmd; break }
    }
    if (-not $py) {
        Write-Error "[run] Python が見つかりません。Python 3 をインストールしてください。"
    }

    Write-Host "[run] アニメーション表示中 ($py animate.py)..." -ForegroundColor Cyan
    Push-Location $ProjectRoot
    try {
        & $py $animScript
    } finally {
        Pop-Location
    }
}
