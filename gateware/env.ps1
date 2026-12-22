# GLONASS L1 gateware -- toolchain environment for Windows PowerShell (5.1+).
#
#   . .\gateware\env.ps1          (dot-source it)
#
# Puts the OSS CAD Suite on PATH.  BOTH bin\ and lib\ are required on Windows:
# the .exe files load their DLLs from lib\.  The suite also ships its own
# environment.ps1; this file is self-contained so it works from any cwd.
#
# Override the install location before sourcing if it moves:
#   $env:OSS_CAD_SUITE = "D:\tools\oss-cad-suite"; . .\gateware\env.ps1
#
# gateware\build.py (testbenches and checks) also works WITHOUT this file: it
# finds the suite at the default path itself.

$ocs = if ($env:OSS_CAD_SUITE) { $env:OSS_CAD_SUITE } else { Join-Path $HOME "oss-cad-suite\oss-cad-suite" }
if (-not (Test-Path (Join-Path $ocs "bin\yosys.exe"))) {
    Write-Warning "env.ps1: OSS CAD Suite not found at '$ocs' -- set `$env:OSS_CAD_SUITE"
} else {
    $bin = Join-Path $ocs "bin"
    $lib = Join-Path $ocs "lib"
    $parts = $env:Path -split ";"
    if (-not ($parts -contains $bin)) { $env:Path = "$bin;$lib;$env:Path" }
    $env:OSS_CAD_SUITE = $ocs
}

# Repo root and the project venv (numpy/scipy/pytest/pyserial live there).
$repo = (Resolve-Path (Join-Path $PSScriptRoot "..")).Path
$env:GLONASS_REPO = $repo
$venvPy = Join-Path $repo ".venv\Scripts\python.exe"
if (Test-Path $venvPy) { $env:GLONASS_PYTHON = $venvPy }

if ($env:GATEWARE_ENV_VERBOSE) {
    yosys -V | Select-Object -First 1
    nextpnr-ecp5 --version | Select-Object -First 1
    iverilog -V | Select-Object -First 1
}
