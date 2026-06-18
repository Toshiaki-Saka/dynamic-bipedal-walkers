#Requires -Version 7
<#
.SYNOPSIS
    walking_robot をビルドする CMake ビルドスクリプト
.PARAMETER Config
    ビルド構成 (Debug / Release)。デフォルト: Release
.PARAMETER Clean
    ビルドディレクトリを削除してからビルド
.PARAMETER Toolchain
    vcpkg の toolchain ファイルパス。未指定の場合は VCPKG_ROOT 環境変数を参照
.EXAMPLE
    .\build.ps1
    .\build.ps1 -Config Debug
    .\build.ps1 -Clean
#>
param(
    [ValidateSet('Debug', 'Release')]
    [string]$Config = 'Release',
    [switch]$Clean,
    [string]$Toolchain = ''
)

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

$ProjectRoot = $PSScriptRoot
$BuildDir    = Join-Path $ProjectRoot 'build'

# ── クリーンビルド ─────────────────────────────────────────────────────────
if ($Clean -and (Test-Path $BuildDir)) {
    Write-Host ">> ビルドディレクトリを削除: $BuildDir" -ForegroundColor Yellow
    Remove-Item -Recurse -Force $BuildDir
}

# ── vcpkg toolchain の解決 ─────────────────────────────────────────────────
$ToolchainArg = ''
if ($Toolchain) {
    $ToolchainArg = "-DCMAKE_TOOLCHAIN_FILE=$Toolchain"
} elseif ($env:VCPKG_ROOT) {
    $tc = Join-Path $env:VCPKG_ROOT 'scripts\buildsystems\vcpkg.cmake'
    if (Test-Path $tc) {
        $ToolchainArg = "-DCMAKE_TOOLCHAIN_FILE=$tc"
        Write-Host ">> vcpkg toolchain: $tc" -ForegroundColor Cyan
    }
}

# ── CMake 構成 ─────────────────────────────────────────────────────────────
Write-Host "`n== CMake 構成 ($Config) ==" -ForegroundColor Cyan
$configArgs = @('-S', $ProjectRoot, '-B', $BuildDir)
if ($ToolchainArg) { $configArgs += $ToolchainArg }

cmake @configArgs
if ($LASTEXITCODE -ne 0) { Write-Error "CMake 構成に失敗しました。"; exit $LASTEXITCODE }

# ── ビルド ────────────────────────────────────────────────────────────────
Write-Host "`n== ビルド ($Config) ==" -ForegroundColor Cyan
cmake --build $BuildDir --config $Config -- /verbosity:minimal
if ($LASTEXITCODE -ne 0) { Write-Error "ビルドに失敗しました。"; exit $LASTEXITCODE }

Write-Host "`n== ビルド完了 ==" -ForegroundColor Green
Write-Host "実行ファイル: $BuildDir\$Config\walking_robot.exe"
