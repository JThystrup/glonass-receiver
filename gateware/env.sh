#!/usr/bin/env bash
# GLONASS L1 gateware -- toolchain environment for Git Bash / MSYS2.
#
#   . gateware/env.sh            (source it; do not execute it)
#
# Puts the OSS CAD Suite (Yosys, nextpnr-ecp5, ecppack, ecppll, iverilog, vvp,
# gtkwave, openFPGALoader) on PATH.  On Windows BOTH bin/ and lib/ must be on
# PATH: the .exe files in bin/ load their DLLs from lib/ and fail with a silent
# 0xC0000135 exit otherwise.
#
# Override the install location before sourcing if it moves:
#   OSS_CAD_SUITE=/d/tools/oss-cad-suite . gateware/env.sh
#
# Build flags for the carrier's LFE5U-25F-6BG256C:
#   nextpnr-ecp5 --25k --package CABGA256 --speed 6
# gateware/build.py (testbenches and checks) also works WITHOUT sourcing this
# file: it finds the suite at the default location itself.

_ocs="${OSS_CAD_SUITE:-$HOME/oss-cad-suite/oss-cad-suite}"
if [ ! -e "$_ocs/bin/yosys.exe" ] && [ ! -e "$_ocs/bin/yosys" ]; then
    echo "env.sh: OSS CAD Suite not found at '$_ocs' -- set OSS_CAD_SUITE" >&2
else
    case ":$PATH:" in
        *":$_ocs/bin:"*) ;;                       # already there
        *) export PATH="$_ocs/bin:$_ocs/lib:$PATH" ;;
    esac
    export OSS_CAD_SUITE="$_ocs"
fi

# Repo root and the project venv (numpy/scipy/pytest/pyserial live there).
_repo="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export GLONASS_REPO="$_repo"
if [ -e "$_repo/.venv/Scripts/python.exe" ]; then
    export GLONASS_PYTHON="$_repo/.venv/Scripts/python.exe"
elif [ -e "$_repo/.venv/bin/python" ]; then
    export GLONASS_PYTHON="$_repo/.venv/bin/python"
fi

if [ -n "$GATEWARE_ENV_VERBOSE" ]; then
    yosys -V 2>/dev/null | head -1
    nextpnr-ecp5 --version 2>&1 | head -1
    iverilog -V 2>/dev/null | head -1
fi
unset _ocs _repo
