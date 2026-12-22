# GLONASS L1 -- LiteX / VexRiscv toolchain environment for Windows PowerShell (5.1+).
#
#   . .\gateware\litex\env.ps1       (dot-source it; works from any cwd)
#
# Puts on PATH, highest priority first:
#   1. the LiteX venv            ~\litex-env\Scripts                (python, meson, ninja, litex_*)
#   2. OSS CAD Suite bin AND lib ~\oss-cad-suite\oss-cad-suite\{bin,lib}
#      lib\ holds the DLLs that yosys/nextpnr/ecppack load via PATH.  It MUST come before the
#      RISC-V gcc bin\, which ships its own libstdc++-6.dll / libgcc_s_seh-1.dll: with gcc first,
#      yosys.exe dies at load with 0xC0000139 and LiteX's .bat still exits 0 (no bitstream).
#      lib\ also holds a python3.exe, which is why the venv goes first of all.  (gcc and make
#      load their own DLLs from next to their .exe, which Windows searches before PATH.)
#   3. RISC-V GCC (xPack 15.2.0) ~\riscv-toolchain\xpack-riscv-none-elf-gcc-15.2.0-1\bin
#   4. GNU make 4.4.1 + busybox  ~\riscv-toolchain\xpack-windows-build-tools-4.4.1-3\bin
#      (make.exe runs recipe lines with the first sh.exe on PATH -> this busybox-w32 sh)
# and sets:
#   LITEX_ENV_CC_TRIPLE=riscv-none-elf   pins LiteX's cross-compiler triple to the xPack gcc
#   PYTHON=<venv python>                 the BIOS Makefile runs "$(PYTHON) -m litex..."
#                                        (PYTHON ?= python3; the venv has no python3.exe)
#   VIRTUAL_ENV                          the LiteX venv (no Activate.ps1 prompt change)
#   GLONASS_BUILD_ROOT (and the older GLONASS_BUILD), default ~/glonass-build: ALL
#                                        LiteX/firmware outputs go there; LiteX's
#                                        Makefiles cannot handle spaces, and the repo path has one.
#
# LiteX 2026.08 needs two small Windows fixes applied to the checkout in ~\litex\litex
# (gateware\litex\patches\litex-2026.08-windows.patch); this script warns if they are missing.
#
# Override locations before dot-sourcing if they move:
#   $env:LITEX_ENV, $env:RISCV_GCC_DIR, $env:XPACK_BUILD_TOOLS_DIR, $env:OSS_CAD_SUITE, $env:LITEX_SRC_ROOT
#   (the older $env:LITEX_VENV, $env:RISCV_GCC_BIN, $env:XPACK_MAKE_BIN, $env:LITEX_SRC still work)

function _LitexEnvDefault([string]$name, [string]$default) {
    $v = [Environment]::GetEnvironmentVariable($name)
    if ($v) { return $v } else { return $default }
}

# Defaults and variable names as in glonass/devpaths.py; the older names (LITEX_VENV, RISCV_GCC_BIN,
# XPACK_MAKE_BIN, LITEX_SRC) still win when set.
$_venv = _LitexEnvDefault "LITEX_VENV"     (_LitexEnvDefault "LITEX_ENV" (Join-Path $HOME "litex-env"))
$_gcc  = _LitexEnvDefault "RISCV_GCC_BIN"  (Join-Path (_LitexEnvDefault "RISCV_GCC_DIR" (Join-Path $HOME "riscv-toolchain\xpack-riscv-none-elf-gcc-15.2.0-1")) "bin")
$_make = _LitexEnvDefault "XPACK_MAKE_BIN" (Join-Path (_LitexEnvDefault "XPACK_BUILD_TOOLS_DIR" (Join-Path $HOME "riscv-toolchain\xpack-windows-build-tools-4.4.1-3")) "bin")
$_ocs  = _LitexEnvDefault "OSS_CAD_SUITE"  (Join-Path $HOME "oss-cad-suite\oss-cad-suite")

$_ok = $true
foreach ($chk in @((Join-Path $_venv "Scripts\python.exe"), (Join-Path $_gcc "riscv-none-elf-gcc.exe"),
                   (Join-Path $_make "make.exe"), (Join-Path $_ocs "bin\yosys.exe"))) {
    if (-not (Test-Path $chk)) { Write-Warning "gateware\litex\env.ps1: missing $chk"; $_ok = $false }
}

# Prepend in reverse priority order.  An entry already on PATH (e.g. OSS CAD Suite from
# gateware\env.ps1) is MOVED to its slot, not skipped -- the order is what keeps yosys off gcc's
# DLLs -- and re-sourcing is harmless.
foreach ($p in @($_make, $_gcc, (Join-Path $_ocs "lib"), (Join-Path $_ocs "bin"), (Join-Path $_venv "Scripts"))) {
    $parts = @($env:Path -split ";" | Where-Object { $_ -and ($_.TrimEnd("\") -ne $p.TrimEnd("\")) })
    $env:Path = (@($p) + $parts) -join ";"
}

$env:VIRTUAL_ENV         = $_venv
$env:LITEX_PYTHON        = (Join-Path $_venv "Scripts\python.exe") -replace "\\", "/"
$env:PYTHON              = $env:LITEX_PYTHON
$env:LITEX_ENV_CC_TRIPLE = "riscv-none-elf"
$env:OSS_CAD_SUITE       = $_ocs
if (-not $env:GLONASS_BUILD_ROOT) {
    $env:GLONASS_BUILD_ROOT = if ($env:GLONASS_BUILD) { $env:GLONASS_BUILD } else { ($HOME -replace "\\", "/") + "/glonass-build" }
}
$env:GLONASS_BUILD = $env:GLONASS_BUILD_ROOT   # older name, still read by some scripts
Remove-Item Env:\PYTHONHOME -ErrorAction SilentlyContinue

# Warn when the LiteX checkout lacks the Windows fixes (e.g. after litex_setup.py --update).
$_litexSrc = _LitexEnvDefault "LITEX_SRC" (Join-Path (_LitexEnvDefault "LITEX_SRC_ROOT" (Join-Path $HOME "litex")) "litex")
if (Test-Path $_litexSrc) {
    $_tc  = Join-Path $_litexSrc "litex\build\yosys_nextpnr_toolchain.py"
    $_mk  = Join-Path $_litexSrc "litex\soc\software\libc\Makefile"
    $_ok1 = Select-String -Path $_tc -SimpleMatch -Quiet -Pattern "os.path.abspath(script)"
    $_ok2 = Select-String -Path $_mk -SimpleMatch -Quiet -Pattern 'patsubst $(PICOLIBC_SRC_DIR)/%'
    if (-not ($_ok1 -and $_ok2)) {
        Write-Warning "gateware\litex\env.ps1: LiteX Windows patch not applied; run:"
        Write-Warning "  git -C $_litexSrc apply <repo>\gateware\litex\patches\litex-2026.08-windows.patch"
    }
}

if ($env:LITEX_ENV_VERBOSE -or -not $_ok) {
    & $env:LITEX_PYTHON --version
    riscv-none-elf-gcc --version | Select-Object -First 1
    make --version | Select-Object -First 1
    yosys -V | Select-Object -First 1
    cmd /c "nextpnr-ecp5 --version 2>&1" | Select-Object -First 1   # prints to stderr
    meson --version
}
Remove-Variable _venv, _gcc, _make, _ocs, _ok, chk, p, parts, _litexSrc, _tc, _mk, _ok1, _ok2 -ErrorAction SilentlyContinue
Remove-Item Function:\_LitexEnvDefault -ErrorAction SilentlyContinue
