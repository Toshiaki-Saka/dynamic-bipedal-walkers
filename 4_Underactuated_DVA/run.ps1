# run.ps1 — Run dva_semicircular from the build directory
param(
    [string]$Config   = "Release",
    [string]$BuildDir = "build"
)

$ProjectRoot = $PSScriptRoot
$BuildPath   = Join-Path $ProjectRoot $BuildDir

# MSVC puts the binary under build/<Config>/, MinGW puts it directly in build/
$candidates = @(
    (Join-Path $BuildPath "$Config\dva_semicircular.exe"),
    (Join-Path $BuildPath "dva_semicircular.exe")
)

$Exe = $null
foreach ($c in $candidates) {
    if (Test-Path $c) { $Exe = $c; break }
}

if (-not $Exe) {
    Write-Error "Executable not found. Run build.ps1 first."
    exit 1
}

# The program writes ../data/output_cpp.csv relative to cwd, so run from build/
Write-Host "Running: $Exe" -ForegroundColor Cyan
Push-Location $BuildPath
& $Exe @args
$exitCode = $LASTEXITCODE
Pop-Location

if ($exitCode -eq 0) {
    Write-Host "`nDone. Output written to: $(Join-Path $ProjectRoot 'data')" -ForegroundColor Green
} else {
    Write-Error "Process exited with code $exitCode"
}
exit $exitCode
