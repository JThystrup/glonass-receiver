#!/usr/bin/env bash
# GLONASS L1 -- LiteX / VexRiscv toolchain environment for Git Bash (MSYS2 bash works too).
#
#   . gateware/litex/env.sh          (source it; do not execute it)
#
# Puts on PATH, highest priority first:
#   1. the LiteX venv            ~/litex-env/Scripts                (python, meson, ninja, litex_*)
#   2. OSS CAD Suite bin AND lib ~/oss-cad-suite/oss-cad-suite/{bin,lib}
#      lib/ holds the DLLs that yosys/nextpnr/ecppack in bin/ load via PATH.  It MUST come before
#      the RISC-V gcc bin/, which ships its own libstdc++-6.dll / libgcc_s_seh-1.dll: with gcc
#      first, yosys.exe dies at load with 0xC0000139 (entry point not found) and LiteX's .bat
#      still exits 0 -- a "successful" build with no bitstream.  lib/ also holds a python3.exe,
#      which is why the venv goes first of all.  (gcc and make find their own DLLs next to their
#      .exe, which Windows searches before PATH, so they are unaffected by lib/.)
#   3. RISC-V GCC (xPack 15.2.0) ~/riscv-toolchain/xpack-riscv-none-elf-gcc-15.2.0-1/bin
#   4. GNU make 4.4.1 + busybox  ~/riscv-toolchain/xpack-windows-build-tools-4.4.1-3/bin
# and exports:
#   LITEX_ENV_CC_TRIPLE=riscv-none-elf   LiteX tries a list of triples (riscv64-unknown-elf ...
#                                        riscv-none-elf) and takes the first "<triple>-gcc" on
#                                        PATH; this pins it to the xPack compiler.
#   PYTHON=<venv python>                 the BIOS Makefile runs "$(PYTHON) -m litex..." with
#                                        PYTHON ?= python3, and the venv has no python3.exe.
#   VIRTUAL_ENV                          so tools that look for it see the LiteX venv.
#   GLONASS_BUILD_ROOT (and the older GLONASS_BUILD), default ~/glonass-build: ALL
#                                        LiteX/firmware outputs go there; LiteX's
#                                        Makefiles cannot handle spaces, and the repo path has one.
#
# make.exe (native Windows GNU make) runs recipe lines with the first sh.exe on the Windows
# PATH; putting the xPack build-tools dir ahead of Git's /usr/bin makes that the busybox-w32
# sh -- the same shell PowerShell users get from env.ps1, so both shells build identically.
# (Side effect in this shell: cp/rm/mkdir resolve to the busybox copies; they accept /c/... paths.)
#
# LiteX 2026.08 needs two small Windows fixes applied to the checkout in ~/litex/litex
# (gateware/litex/patches/litex-2026.08-windows.patch; this script warns if they are missing).
#
# Every path here is space-free on purpose.  Override locations before sourcing if they move:
#   LITEX_ENV=... RISCV_GCC_DIR=... XPACK_BUILD_TOOLS_DIR=... OSS_CAD_SUITE=... LITEX_SRC_ROOT=... . gateware/litex/env.sh
# (the older LITEX_VENV, RISCV_GCC_BIN, XPACK_MAKE_BIN, LITEX_SRC still work).

# Defaults and variable names as in glonass/devpaths.py (LITEX_VENV / RISCV_GCC_BIN / XPACK_MAKE_BIN are
# the older names and still win when set).
_u() { cygpath -u "$1" 2>/dev/null || printf '%s\n' "$1"; }
_venv="$(_u "${LITEX_VENV:-${LITEX_ENV:-$HOME/litex-env}}")"
_gcc="$(_u "${RISCV_GCC_BIN:-${RISCV_GCC_DIR:-$HOME/riscv-toolchain/xpack-riscv-none-elf-gcc-15.2.0-1}/bin}")"
_make="$(_u "${XPACK_MAKE_BIN:-${XPACK_BUILD_TOOLS_DIR:-$HOME/riscv-toolchain/xpack-windows-build-tools-4.4.1-3}/bin}")"
_ocs="$(_u "${OSS_CAD_SUITE:-$HOME/oss-cad-suite/oss-cad-suite}")"

_litex_env_ok=1
for _chk in "$_venv/Scripts/python.exe" "$_gcc/riscv-none-elf-gcc.exe" "$_make/make.exe" "$_ocs/bin/yosys.exe"; do
    if [ ! -e "$_chk" ]; then
        echo "gateware/litex/env.sh: missing $_chk" >&2
        _litex_env_ok=0
    fi
done

# Prepend in reverse priority order.  An entry already on PATH (e.g. OSS CAD Suite from
# gateware/env.sh) is MOVED to its slot, not skipped -- the order is what keeps yosys off gcc's
# DLLs -- and re-sourcing is harmless.
for _p in "$_make" "$_gcc" "$_ocs/lib" "$_ocs/bin" "$_venv/Scripts"; do
    _rest=":$PATH:"
    while case "$_rest" in *":$_p:"*) true ;; *) false ;; esac; do
        _rest="${_rest/:$_p:/:}"
    done
    _rest="${_rest#:}"; _rest="${_rest%:}"
    PATH="$_p${_rest:+:$_rest}"
done
export PATH
unset _rest

export VIRTUAL_ENV="$(cygpath -m "$_venv" 2>/dev/null || echo "$_venv")"
export LITEX_PYTHON="$VIRTUAL_ENV/Scripts/python.exe"
export PYTHON="$LITEX_PYTHON"
export LITEX_ENV_CC_TRIPLE=riscv-none-elf
export OSS_CAD_SUITE="$_ocs"
export GLONASS_BUILD_ROOT="${GLONASS_BUILD_ROOT:-${GLONASS_BUILD:-$(cygpath -m "$HOME" 2>/dev/null || printf '%s' "$HOME")/glonass-build}}"
export GLONASS_BUILD="$GLONASS_BUILD_ROOT"   # older name, still read by some scripts
unset PYTHONHOME

# Warn when the LiteX checkout lacks the Windows fixes (e.g. after litex_setup.py --update).
_litex_src="$(_u "${LITEX_SRC:-${LITEX_SRC_ROOT:-$HOME/litex}/litex}")"
if [ -d "$_litex_src" ]; then
    if ! grep -q 'os.path.abspath(script)' "$_litex_src/litex/build/yosys_nextpnr_toolchain.py" 2>/dev/null \
       || ! grep -q 'patsubst $(PICOLIBC_SRC_DIR)/%' "$_litex_src/litex/soc/software/libc/Makefile" 2>/dev/null; then
        echo "gateware/litex/env.sh: LiteX Windows patch not applied; run:" >&2
        echo "  git -C $_litex_src apply \"<repo>/gateware/litex/patches/litex-2026.08-windows.patch\"" >&2
    fi
fi
unset _litex_src

if [ -n "$LITEX_ENV_VERBOSE" ] || [ "$_litex_env_ok" = 0 ]; then
    "$LITEX_PYTHON" --version
    riscv-none-elf-gcc --version 2>/dev/null | head -1
    make --version 2>/dev/null | head -1
    yosys -V 2>/dev/null | head -1
    nextpnr-ecp5 --version 2>&1 | head -1
    meson --version 2>/dev/null
fi
unset _venv _gcc _make _ocs _p _chk _litex_env_ok
unset -f _u
