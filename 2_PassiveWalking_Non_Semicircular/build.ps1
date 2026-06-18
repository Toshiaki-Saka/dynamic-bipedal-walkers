#Requires -Version 5.1
<#
.SYNOPSIS
    passive_walker をビルドする。

.DESCRIPTION
    CMake で configure → build を実行します。
    Eigen3 は vcpkg 経由での取得を想定しています。

.PARAMETER Config
    ビルド構成。Release (既定) または Debug。

.PARAMETER Clean
    指定するとビルドディレクトリを削除してからビルドします。

.EXAMPLE
    .\build.ps1
    .\build.ps1 -Config Debug
    .\build.ps1 -Clean
#>
param(
    [ValidateSet('Release','Debug')]
    [string]$Config = 'Release',

    [switch]$Clean
)

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

$ProjectDir = $PSScriptRoot
$BuildDir   = Join-Path $ProjectDir 'build'

# ── クリーンビルド ──────────────────────────────────────────────────────────
if ($Clean -and (Test-Path $BuildDir)) {
    Write-Host "[build] build/ を削除しています..." -ForegroundColor Yellow
    Remove-Item $BuildDir -Recurse -Force
}

# ── vcpkg ツールチェーンの検出 ─────────────────────────────────────────────
# 優先順位: 環境変数 VCPKG_ROOT → %LOCALAPPDATA%\vcpkg → C:\vcpkg
$ToolchainFlag = ''

$VcpkgCandidates = @(
    @(
        $env:VCPKG_ROOT,
        (Join-Path $env:LOCALAPPDATA 'vcpkg'),
        'C:\vcpkg'
    ) | Where-Object { $_ -and (Test-Path (Join-Path $_ 'scripts\buildsystems\vcpkg.cmake')) }
)

if ($VcpkgCandidates) {
    $VcpkgRoot    = $VcpkgCandidates[0]
    $Toolchain    = Join-Path $VcpkgRoot 'scripts\buildsystems\vcpkg.cmake'
    $ToolchainFlag = "-DCMAKE_TOOLCHAIN_FILE=$Toolchain"
    Write-Host "[build] vcpkg を検出: $VcpkgRoot" -ForegroundColor Cyan
} else {
    Write-Host "[build] vcpkg が見つかりません。Eigen3 がシステムにインストール済みであることを確認してください。" -ForegroundColor Yellow
}

# ── CMake configure ────────────────────────────────────────────────────────
Write-Host "[build] CMake configure ($Config)..." -ForegroundColor Cyan

$ConfigureArgs = @(
    '-S', $ProjectDir,
    '-B', $BuildDir
)
if ($ToolchainFlag) { $ConfigureArgs += $ToolchainFlag }

& cmake @ConfigureArgs
if ($LASTEXITCODE -ne 0) {
    Write-Error "[build] CMake configure に失敗しました (exit $LASTEXITCODE)"
}

# ── CMake build ────────────────────────────────────────────────────────────
Write-Host "[build] CMake build ($Config)..." -ForegroundColor Cyan

& cmake --build $BuildDir --config $Config
if ($LASTEXITCODE -ne 0) {
    Write-Error "[build] CMake build に失敗しました (exit $LASTEXITCODE)"
}

Write-Host "[build] 完了。" -ForegroundColor Green
