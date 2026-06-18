#Requires -Version 5.1
<#
.SYNOPSIS
    rimless_wheel を実行し、オプションで可視化スクリプトも起動する。

.PARAMETER BuildType
    CMake ビルドタイプ。Release (既定) または Debug。

.PARAMETER Visualize
    実行後に visualize.py を起動する (python3 / python を自動検出)。

.EXAMPLE
    .\run.ps1
    .\run.ps1 -BuildType Debug
    .\run.ps1 -Visualize
#>
param(
    [ValidateSet('Release','Debug')]
    [string]$BuildType = 'Release',

    [switch]$Visualize
)

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

$ProjectRoot = $PSScriptRoot
$BuildDir    = Join-Path $ProjectRoot 'build'

# ── 実行ファイルの検索 ────────────────────────────────────────────────────
# MSVC マルチ構成: build\Release\rimless_wheel.exe
# Ninja / Make   : build\rimless_wheel.exe
$candidates = @(
    (Join-Path $BuildDir "$BuildType\rimless_wheel.exe"),
    (Join-Path $BuildDir "rimless_wheel.exe"),
    (Join-Path $BuildDir "rimless_wheel")        # Linux/macOS 互換
)

$exe = $null
foreach ($c in $candidates) {
    if (Test-Path $c) { $exe = $c; break }
}

if (-not $exe) {
    Write-Error "実行ファイルが見つかりません。先に .\build.ps1 を実行してください。`n探索パス:`n  $($candidates -join "`n  ")"
}

# ── rimless_wheel 実行 ────────────────────────────────────────────────────
Write-Host "[1/$(if ($Visualize) {'2'} else {'1'})] Running: $exe" -ForegroundColor Cyan
Push-Location $ProjectRoot
try {
    & $exe
    if ($LASTEXITCODE -ne 0) { Write-Error "rimless_wheel が終了コード $LASTEXITCODE で失敗しました。" }
} finally {
    Pop-Location
}

# ── 可視化 (オプション) ───────────────────────────────────────────────────
if ($Visualize) {
    $py = @('python3', 'python') | Where-Object { Get-Command $_ -ErrorAction SilentlyContinue } | Select-Object -First 1
    if (-not $py) { Write-Error "python3 / python が見つかりません。Python をインストールしてパスを通してください。" }

    $vizScript = Join-Path $ProjectRoot 'visualize.py'
    Write-Host "`n[2/2] Visualize: $py $vizScript" -ForegroundColor Cyan
    & $py $vizScript
    if ($LASTEXITCODE -ne 0) { Write-Error "visualize.py が終了コード $LASTEXITCODE で失敗しました。" }
}

Write-Host "`nDone." -ForegroundColor Green
