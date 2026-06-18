#Requires -Version 5.1
<#
.SYNOPSIS
    passive_walker を実行し、オプションで可視化する。

.DESCRIPTION
    シミュレーション本体 (passive_walker.exe) を実行してから、
    -Visualize を指定すると visualize.py も続けて起動します。

.PARAMETER Config
    ビルド構成。Release (既定) または Debug。

.PARAMETER Visualize
    指定すると実行後に visualize.py を Python で起動します。

.PARAMETER NoBuild
    指定するとビルドをスキップして実行だけ行います。

.EXAMPLE
    .\run.ps1
    .\run.ps1 -Visualize
    .\run.ps1 -Config Debug -NoBuild
#>
param(
    [ValidateSet('Release','Debug')]
    [string]$Config = 'Release',

    [switch]$Visualize,

    [switch]$NoBuild
)

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

$ProjectDir = $PSScriptRoot
$BuildDir   = Join-Path $ProjectDir 'build'

# ── ビルド ─────────────────────────────────────────────────────────────────
if (-not $NoBuild) {
    Write-Host "[run] ビルドを実行します..." -ForegroundColor Cyan
    & "$ProjectDir\build.ps1" -Config $Config
}

# ── 実行ファイルの探索 ─────────────────────────────────────────────────────
# MSVC は build\Release\passive_walker.exe、GCC/Clang は build\passive_walker.exe
$ExeCandidates = @(
    (Join-Path $BuildDir "$Config\passive_walker.exe"),
    (Join-Path $BuildDir 'passive_walker.exe')
)

$Exe = $ExeCandidates | Where-Object { Test-Path $_ } | Select-Object -First 1

if (-not $Exe) {
    Write-Error "[run] passive_walker.exe が見つかりません。先に build.ps1 を実行してください。`n  探索パス:`n    $($ExeCandidates -join "`n    ")"
}

# ── シミュレーション実行 ───────────────────────────────────────────────────
Write-Host "[run] 実行: $Exe" -ForegroundColor Cyan
Push-Location $ProjectDir
try {
    & $Exe
    if ($LASTEXITCODE -ne 0) {
        Write-Error "[run] passive_walker が異常終了しました (exit $LASTEXITCODE)"
    }
} finally {
    Pop-Location
}

Write-Host "[run] 完了。出力ファイル: result.csv, period.csv, energy.csv" -ForegroundColor Green

# ── 可視化 ─────────────────────────────────────────────────────────────────
if ($Visualize) {
    $PyScript = Join-Path $ProjectDir 'visualize.py'
    if (-not (Test-Path $PyScript)) {
        Write-Warning "[run] visualize.py が見つかりません。スキップします。"
    } else {
        # python3 → python の順で探す
        $Python = @('python3','python') |
            Where-Object { (Get-Command $_ -ErrorAction SilentlyContinue) } |
            Select-Object -First 1

        if (-not $Python) {
            Write-Warning "[run] Python が見つかりません。visualize.py をスキップします。"
        } else {
            Write-Host "[run] 可視化: $Python $PyScript" -ForegroundColor Cyan
            & $Python $PyScript
        }
    }
}
