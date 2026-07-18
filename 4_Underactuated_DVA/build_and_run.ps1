#Requires -Version 5.1
<#
.SYNOPSIS
    Integrated script that builds and runs dva_semicircular, optionally visualizing the results.

.DESCRIPTION
    Runs CMake configure -> build, then runs the simulation with the generated executable.
    With -Analyze, it additionally launches visualization via analyze.py.
    This combines build.ps1 and run.ps1 into a single script.

.PARAMETER Config
    Build configuration. Release (default) or Debug.

.PARAMETER Clean
    Delete the build directory before building.

.PARAMETER NoBuild
    Skip the build and run the existing executable as-is.

.PARAMETER Analyze
    Launch analyze.py after the run to visualize the results.

.PARAMETER Toolchain
    Path to the vcpkg toolchain file. If omitted, it is auto-detected from VCPKG_ROOT and similar.

.EXAMPLE
    .\build_and_run.ps1                    # build -> run simulation
    .\build_and_run.ps1 -Analyze           # additionally visualize with analyze.py
    .\build_and_run.ps1 -Config Debug -Clean
    .\build_and_run.ps1 -NoBuild -Analyze  # skip build, run + visualize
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

# -- Build ------------------------------------------------------------------
if (-not $NoBuild) {
    if (-not (Get-Command cmake -ErrorAction SilentlyContinue)) {
        Write-Error 'cmake not found. Please install CMake and add it to PATH.'
    }

    if ($Clean -and (Test-Path $BuildDir)) {
        Write-Host '[build] Removing build/ ...' -ForegroundColor Yellow
        Remove-Item $BuildDir -Recurse -Force
    }

    # Auto-detect the vcpkg toolchain (when not specified)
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
        Write-Host '[build] vcpkg not detected -- using the system Eigen3.' -ForegroundColor Yellow
    }

    Write-Host "[build] CMake configure ($Config)..." -ForegroundColor Cyan
    & cmake @cmakeArgs
    if ($LASTEXITCODE -ne 0) { Write-Error "[build] CMake configure failed (exit $LASTEXITCODE)" }

    Write-Host "[build] CMake build ($Config)..." -ForegroundColor Cyan
    & cmake --build $BuildDir --config $Config
    if ($LASTEXITCODE -ne 0) { Write-Error "[build] CMake build failed (exit $LASTEXITCODE)" }

    Write-Host '[build] Build complete.' -ForegroundColor Green
}

# -- Locate the executable --------------------------------------------------
# MSVC multi-config: build\<Config>\<exe>.exe / Ninja/Make: build\<exe>.exe / Linux: build/<exe>
$ExeCandidates = @(
    (Join-Path $BuildDir "$Config\$ExeName.exe"),
    (Join-Path $BuildDir "$ExeName.exe"),
    (Join-Path $BuildDir $ExeName)
)
$Exe = $ExeCandidates | Where-Object { Test-Path $_ } | Select-Object -First 1
if (-not $Exe) {
    Write-Error "[run] Executable not found. Remove -NoBuild and build first.`n  Search paths:`n    $($ExeCandidates -join "`n    ")"
}

# -- Run the simulation -----------------------------------------------------
Write-Host "[run] Running: $Exe" -ForegroundColor Cyan
$RunDir = $BuildDir    # Run from build/ because the executable writes data/ relative to the working directory
Push-Location $RunDir
try {
    & $Exe
    if ($LASTEXITCODE -ne 0) { Write-Error "[run] $ExeName terminated abnormally (exit $LASTEXITCODE)" }
} finally {
    Pop-Location
}
Write-Host '[run] Simulation complete. Output: data/output_cpp.csv' -ForegroundColor Green

# -- Visualization (optional) -----------------------------------------------
if ($Analyze) {
    $PyScript = Join-Path $ProjectRoot 'analyze.py'
    if (-not (Test-Path $PyScript)) {
        Write-Warning '[run] analyze.py not found. Skipping visualization.'
    } else {
        $Python = @('python','python3') |
            Where-Object { Get-Command $_ -ErrorAction SilentlyContinue } |
            Select-Object -First 1
        if (-not $Python) {
            Write-Warning '[run] Python not found. Skipping analyze.py.'
        } else {
            Write-Host "[run] Visualization: $Python analyze.py" -ForegroundColor Cyan
            Push-Location $ProjectRoot
            try { & $Python $PyScript } finally { Pop-Location }
        }
    }
}
