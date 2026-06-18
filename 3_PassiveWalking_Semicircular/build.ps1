#Requires -Version 7
<# ビルドスクリプト — sc_walker (半円足受動歩行シミュレータ)
   使い方:
     .\build.ps1                        # 通常ビルド (Release)
     .\build.ps1 -Config Debug          # デバッグビルド
     .\build.ps1 -Toolchain <vcpkg-dir> # vcpkg ツールチェーンを指定
     .\build.ps1 -Clean                 # build/ を削除してから再ビルド
#>
param(
    [string] $Config     = "Release",
    [string] $Toolchain  = "",
    [switch] $Clean
)

Set-StrictMode -Version Latest
$ErrorActionPreference = "Stop"

$ProjectRoot = $PSScriptRoot
$BuildDir    = Join-Path $ProjectRoot "build"

# ── クリーンビルド ──────────────────────────────────────────────────────────
if ($Clean -and (Test-Path $BuildDir)) {
    Write-Host "[build] build/ を削除します..." -ForegroundColor Yellow
    Remove-Item -Recurse -Force $BuildDir
}

# ── vcpkg ツールチェーンの自動検索 ────────────────────────────────────────
if ($Toolchain -eq "") {
    $candidates = @(
        "$env:VCPKG_ROOT\scripts\buildsystems\vcpkg.cmake",
        "C:\vcpkg\scripts\buildsystems\vcpkg.cmake",
        "$env:USERPROFILE\vcpkg\scripts\buildsystems\vcpkg.cmake"
    )
    foreach ($c in $candidates) {
        if (Test-Path $c) { $Toolchain = $c; break }
    }
}

# ── CMake 設定 ─────────────────────────────────────────────────────────────
Write-Host "[build] CMake を設定しています... (Config=$Config)" -ForegroundColor Cyan

$cmakeArgs = @("-S", $ProjectRoot, "-B", $BuildDir)
if ($Toolchain -ne "") {
    Write-Host "[build] vcpkg ツールチェーン: $Toolchain" -ForegroundColor DarkCyan
    $cmakeArgs += "-DCMAKE_TOOLCHAIN_FILE=$Toolchain"
}

& cmake @cmakeArgs
if ($LASTEXITCODE -ne 0) {
    Write-Error "[build] CMake 設定に失敗しました。"
}

# ── コンパイル ────────────────────────────────────────────────────────────
Write-Host "[build] コンパイル中..." -ForegroundColor Cyan
& cmake --build $BuildDir --config $Config
if ($LASTEXITCODE -ne 0) {
    Write-Error "[build] ビルドに失敗しました。"
}

Write-Host "[build] ビルド完了: $BuildDir\$Config\sc_walker.exe" -ForegroundColor Green
