# build.ps1 — Configure and build dva_semicircular with CMake
param(
    [string]$Config   = "Release",
    [string]$BuildDir = "build",
    [string]$Toolchain = ""   # e.g. "C:/vcpkg/scripts/buildsystems/vcpkg.cmake"
)

$ProjectRoot = $PSScriptRoot

# Resolve vcpkg toolchain automatically if not provided
if (-not $Toolchain) {
    $candidates = @(
        "$env:VCPKG_ROOT\scripts\buildsystems\vcpkg.cmake",
        "C:\vcpkg\scripts\buildsystems\vcpkg.cmake",
        "$env:USERPROFILE\vcpkg\scripts\buildsystems\vcpkg.cmake"
    )
    foreach ($c in $candidates) {
        if (Test-Path $c) { $Toolchain = $c; break }
    }
}

$BuildPath = Join-Path $ProjectRoot $BuildDir

Write-Host "=== Configure ===" -ForegroundColor Cyan
$cmakeArgs = @(
    "-S", $ProjectRoot,
    "-B", $BuildPath,
    "-DCMAKE_BUILD_TYPE=$Config",
    "-DVCPKG_APPLOCAL_DEPS=OFF"   # Eigen3 is header-only; no DLLs to copy
)
if ($Toolchain) {
    Write-Host "vcpkg toolchain: $Toolchain"
    $cmakeArgs += "-DCMAKE_TOOLCHAIN_FILE=$Toolchain"
}

cmake @cmakeArgs
if ($LASTEXITCODE -ne 0) { Write-Error "CMake configure failed."; exit 1 }

Write-Host "`n=== Build ===" -ForegroundColor Cyan
cmake --build $BuildPath --config $Config --parallel
if ($LASTEXITCODE -ne 0) { Write-Error "CMake build failed."; exit 1 }

Write-Host "`nBuild succeeded. Artifacts in: $BuildPath" -ForegroundColor Green
