#Requires -Version 5.1
<#
.SYNOPSIS
    dva_semicircular をビルドして実行し、オプションで結果を可視化する統合スクリプト。

.DESCRIPTION
    CMake で configure -> build を行い、生成された実行ファイルでシミュレーションを実行します。
    -Analyze を付けると、続けて analyze.py による可視化を起動します。
    build.ps1 と run.ps1 を1本にまとめたものです。

.PARAMETER Config
    ビルド構成。Release (既定) または Debug。

.PARAMETER Clean
    ビルドディレクトリを削除してからビルドします。

.PARAMETER NoBuild
    ビルドをスキップし、既存の実行ファイルをそのまま実行します。

.PARAMETER Analyze
    実行後に analyze.py を起動して結果を可視化します。

.PARAMETER Toolchain
    vcpkg の toolchain ファイルパス。未指定時は VCPKG_ROOT などから自動検出します。

.EXAMPLE
    .\build_and_run.ps1                    # ビルド -> シミュレーション実行
    .\build_and_run.ps1 -Analyze           # さらに analyze.py で可視化
    .\build_and_run.ps1 -Config Debug -Clean
    .\build_and_run.ps1 -NoBuild -Analyze  # ビルド省略、実行 + 可視化
#>
param(
    [ValidateSet('Release','Debug')]
    [string]$Config = 'Release',

    [switch]$Clean,
    [switch]$NoBuild,
    [switch]$Analyze,

    [string]$Toolchain = ''
)

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

$ProjectRoot = $PSScriptRoot
$BuildDir    = Join-Path $ProjectRoot 'build'
$ExeName     = 'dva_semicircular'

# ── ビルド ─────────────────────────────────────────────────────────────────
if (-not $NoBuild) {
    if (-not (Get-Command cmake -ErrorAction SilentlyContinue)) {
        Write-Error 'cmake が見つかりません。CMake をインストールして PATH を通してください。'
    }

    if ($Clean -and (Test-Path $BuildDir)) {
        Write-Host '[build] build/ を削除しています...' -ForegroundColor Yellow
        Remove-Item $BuildDir -Recurse -Force
    }

    # vcpkg toolchain の自動検出 (未指定時)
    if (-not $Toolchain) {
        $Toolchain = @($env:VCPKG_ROOT, $env:LOCALAPPDATA + '\vcpkg', $env:USERPROFILE + '\vcpkg', 'C:\vcpkg') |
            Where-Object { $_ } |
            ForEach-Object { Join-Path $_ 'scripts\buildsystems\vcpkg.cmake' } |
            Where-Object { Test-Path $_ } |
            Select-Object -First 1
    }

    $cmakeArgs = @('-S', $ProjectRoot, '-B', $BuildDir, "-DCMAKE_BUILD_TYPE=$Config", '-DVCPKG_APPLOCAL_DEPS=OFF')
    if ($Toolchain) {
        Write-Host "[build] vcpkg toolchain: $Toolchain" -ForegroundColor Cyan
        $cmakeArgs += "-DCMAKE_TOOLCHAIN_FILE=$Toolchain"
    } else {
        Write-Host '[build] vcpkg 未検出 — システムの Eigen3 を使用します。' -ForegroundColor Yellow
    }

    Write-Host "[build] CMake configure ($Config)..." -ForegroundColor Cyan
    & cmake @cmakeArgs
    if ($LASTEXITCODE -ne 0) { Write-Error "[build] CMake configure に失敗しました (exit $LASTEXITCODE)" }

    Write-Host "[build] CMake build ($Config)..." -ForegroundColor Cyan
    & cmake --build $BuildDir --config $Config
    if ($LASTEXITCODE -ne 0) { Write-Error "[build] CMake build に失敗しました (exit $LASTEXITCODE)" }

    Write-Host '[build] ビルド完了。' -ForegroundColor Green
}

# ── 実行ファイルの探索 ─────────────────────────────────────────────────────
# MSVC マルチ構成: build\<Config>\<exe>.exe / Ninja・Make: build\<exe>.exe / Linux: build/<exe>
$ExeCandidates = @(
    (Join-Path $BuildDir "$Config\$ExeName.exe"),
    (Join-Path $BuildDir "$ExeName.exe"),
    (Join-Path $BuildDir $ExeName)
)
$Exe = $ExeCandidates | Where-Object { Test-Path $_ } | Select-Object -First 1
if (-not $Exe) {
    Write-Error "[run] 実行ファイルが見つかりません。-NoBuild を外して先にビルドしてください。`n  探索パス:`n    $($ExeCandidates -join "`n    ")"
}

# ── シミュレーション実行 ───────────────────────────────────────────────────
Write-Host "[run] 実行: $Exe" -ForegroundColor Cyan
$RunDir = $BuildDir    # 実行ファイルは data/ を作業ディレクトリ基準で書き出すため build/ から実行する
Push-Location $RunDir
try {
    & $Exe
    if ($LASTEXITCODE -ne 0) { Write-Error "[run] $ExeName が異常終了しました (exit $LASTEXITCODE)" }
} finally {
    Pop-Location
}
Write-Host '[run] シミュレーション完了。出力: data/output_cpp.csv' -ForegroundColor Green

# ── 可視化 (オプション) ────────────────────────────────────────────────────
if ($Analyze) {
    $PyScript = Join-Path $ProjectRoot 'analyze.py'
    if (-not (Test-Path $PyScript)) {
        Write-Warning '[run] analyze.py が見つかりません。可視化をスキップします。'
    } else {
        $Python = @('python','python3') |
            Where-Object { Get-Command $_ -ErrorAction SilentlyContinue } |
            Select-Object -First 1
        if (-not $Python) {
            Write-Warning '[run] Python が見つかりません。analyze.py をスキップします。'
        } else {
            Write-Host "[run] 可視化: $Python analyze.py" -ForegroundColor Cyan
            Push-Location $ProjectRoot
            try { & $Python $PyScript } finally { Pop-Location }
        }
    }
}
