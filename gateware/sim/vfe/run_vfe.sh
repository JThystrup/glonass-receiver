#!/usr/bin/env bash
# gateware/sim/vfe/run_vfe.sh -- bit-exact RTL-vs-model regression for sim_frontend.v
#
#   bash gateware/sim/vfe/run_vfe.sh              # default 240 000 samples, 3 configs
#   NSAMP=400000 bash gateware/sim/vfe/run_vfe.sh
#
# 1. gen_vectors.py writes stimulus + expected nibbles from glonass/frontend_sim.py
# 2. iverilog -g2005 compiles tb_sim_frontend.v for M=2 (48 MHz sys, 2-of-5 and
#    random sample_en) and M=1 (sample_en tied high, dedicated 19.2 MHz clock)
# 3. each run must print PASS; exit status 0 only if all three pass.
# Build outputs go to <build-root>/gateware/vfe/sim (no spaces); override with VFE_OUT.
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$HERE/../../.." && pwd)"
RTL="$REPO/gateware/rtl"
_upath() { cygpath -u "$1" 2>/dev/null || printf '%s\n' "$1"; }   # C:/x -> /c/x in Git Bash
# Machine-specific locations: environment variables, defaults as in glonass/devpaths.py
BUILD_ROOT="$(_upath "${GLONASS_BUILD_ROOT:-${GLONASS_BUILD:-$HOME/glonass-build}}")"
OSS="$(_upath "${OSS_CAD_SUITE:-$HOME/oss-cad-suite/oss-cad-suite}")"
OUT="${VFE_OUT:-$BUILD_ROOT/gateware/vfe}"
SIM="$OUT/sim"
VEC="$OUT/vectors"
NSAMP="${NSAMP:-240000}"
mkdir -p "$SIM" "$VEC"
# Python (with NumPy and SciPy) for the vector generators: GLONASS_PYTHON, else the repo venv, else the python on the caller's
# PATH -- looked up here, before the OSS CAD Suite's bin/ (which has a Python of its own) goes first in PATH.
PY="$(_upath "${GLONASS_PYTHON:-$REPO/.venv/Scripts/python}")"
[ -x "$PY" ] || PY="$REPO/.venv/bin/python"
[ -x "$PY" ] || PY="$(command -v python || command -v python3 || echo python)"
export PATH="$OSS/bin:$OSS/lib:$PATH"

"$PY" "$HERE/gen_vectors.py" --out "$VEC" --nsamp "$NSAMP" || { echo "FAIL: vector generation"; exit 1; }
read -r NSTIM NS UFL < "$VEC/meta.txt"
UFL="$(printf %s "$UFL" | tr -d '\015')"
# vvp wants a Windows-style path for $readmemh when run from Git Bash
VECW="$(cd "$VEC" && pwd -W 2>/dev/null || pwd)"

status=0
for cfg in "2 0" "2 2" "1 1"; do
    set -- $cfg
    m=$1; mode=$2
    exe="$SIM/tb_sim_frontend_m${m}_e${mode}.vvp"
    if ! iverilog -g2005 -Wall -Wno-timescale -I "$RTL" -P tb_sim_frontend.M=$m -P tb_sim_frontend.EN_MODE=$mode \
        -o "$exe" "$HERE/tb_sim_frontend.v" "$RTL/sim_frontend.v" "$RTL/sf_lane.v" "$RTL/sf_noise.v" "$RTL/sf_trig_rom.v" \
        2> "$SIM/iverilog_m${m}_e${mode}.log"; then
        cat "$SIM/iverilog_m${m}_e${mode}.log"; echo "FAIL: compile M=$m EN_MODE=$mode"; status=1; continue
    fi
    log="$SIM/run_m${m}_e${mode}.log"
    vvp -n "$exe" "+stim=$VECW/stim.hex" "+exp=$VECW/exp.hex" "+nstim=$NSTIM" "+nsamp=$NS" "+ufl=$UFL" > "$log" 2>&1
    tail -n 4 "$log"
    if grep -q FAIL "$log" || ! grep -q '^PASS' "$log"; then
        echo "==> M=$m EN_MODE=$mode FAIL"; status=1
    else
        echo "==> M=$m EN_MODE=$mode PASS"
    fi
done
if [ $status -eq 0 ]; then echo "run_vfe.sh: ALL PASS"; else echo "run_vfe.sh: FAIL"; fi
exit $status
