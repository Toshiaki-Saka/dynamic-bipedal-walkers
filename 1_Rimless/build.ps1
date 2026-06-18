#Requires -Version 5.1
<#
.SYNOPSIS
    rimless_wheel をビルドする。

.PARAMETER BuildType
    CMake ビルドタイプ。Release (既定) または Debug。

.PARAMETER VcpkgRoot
    vcpkg のルートディレクトリ。未指定時は環境変数 VCPKG_ROOT を参照。
    どちらも未設定の場合は toolchain ファイルを渡さない (システム Eigen3 を使用)。

.PARAMETER Clean
    ビルドディレクトリを削除してからビルドする。

.EXAMPLE
    .\build.ps1
    .\build.ps1 -BuildType Debug
    .\build.ps1 -VcpkgRoot C:\vcpkg -Clean
#>
param(
    [ValidateSet('Release','Debug')]
    [string]$BuildType = 'Release',

    [string]$VcpkgRoot = $env:VCPKG_ROOT,

    [switch]$Clean
)

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

$ProjectRoot = $PSScriptRoot
$BuildDir    = Join-Path $ProjectRoot 'build'

# ── cmake の確認 ──────────────────────────────────────────────────────────
if (-not (Get-Command cmake -ErrorAction SilentlyContinue)) {
    Write-Error "cmake が見つかりません。CMake をインストールしてパスを通してください。"
}

# ── クリーンビルド ────────────────────────────────────────────────────────
if ($Clean -and (Test-Path $BuildDir)) {
    Write-Host "Removing build directory..." -ForegroundColor Yellow
    Remove-Item $BuildDir -Recurse -Force
}

# ── vcpkg toolchain ──────────────────────────────────────────────────────
$CmakeArgs = @(
    '-S', $ProjectRoot,
    '-B', $BuildDir,
    "-DCMAKE_BUILD_TYPE=$BuildType"
)

if ($VcpkgRoot) {
    $ToolchainFile = Join-Path $VcpkgRoot 'scripts\buildsystems\vcpkg.cmake'
    if (Test-Path $ToolchainFile) {
        $CmakeArgs += "-DCMAKE_TOOLCHAIN_FILE=$ToolchainFile"
        Write-Host "vcpkg toolchain: $ToolchainFile" -ForegroundColor Cyan
    } else {
        Write-Warning "vcpkg toolchain が見つかりません: $ToolchainFile"
    }
} else {
    Write-Host "VCPKG_ROOT 未設定 — システムの Eigen3 を使用します。" -ForegroundColor Yellow
}

# ── Configure ────────────────────────────────────────────────────────────
Write-Host "`n[1/2] CMake Configure ($BuildType)..." -ForegroundColor Cyan
cmake @CmakeArgs
if ($LASTEXITCODE -ne 0) { Write-Error "CMake configure 失敗 (exit $LASTEXITCODE)" }

# ── Build ─────────────────────────────────────────────────────────────────
Write-Host "`n[2/2] CMake Build..." -ForegroundColor Cyan
cmake --build $BuildDir --config $BuildType
if ($LASTEXITCODE -ne 0) { Write-Error "CMake build 失敗 (exit $LASTEXITCODE)" }

Write-Host "`nBuild succeeded." -ForegroundColor Green
