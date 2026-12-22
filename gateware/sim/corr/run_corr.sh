#!/usr/bin/env bash
# gateware/sim/corr/run_corr.sh -- bit-exact RTL-vs-model regression for the correlator engine.
#
#   bash gateware/sim/corr/run_corr.sh                 # 2.0 s of samples, 9 channels, both timings
#   SECONDS_SIM=0.1 bash gateware/sim/corr/run_corr.sh # quicker
#   SIM=iverilog SECONDS_SIM=0.01 bash gateware/sim/corr/run_corr.sh   # no Verilator
#
# 1. gen_corr_code_rom.py must reproduce the checked-in corr_code_rom.vh
# 2. gen_corr_vectors.py writes samples/script/expected from glonass/correlator_model.py
# 3. tb_corr.v + corr_top.v + corr_engine.v are built for GAP_MODE 0 (1 sample per 5 clocks,
#    live 96 MHz) and GAP_MODE 1 (random 5..8 clock spacing, replay) -- with Verilator
#    (OSS CAD Suite verilator_bin + the xpack mingw g++; ~2 M clocks/s, so 2 s of samples is
#    about 2 minutes per mode) or, with SIM=iverilog, Icarus (~15 k clocks/s: keep
#    SECONDS_SIM small).
# 4. the same for the LiteX wrapper (WB_MODES, default "0 1"): tb_corr.v with USE_WB = 1 drives
#    corr_wb.v (Wishbone on a 48 MHz sys clock, toggle bridge, sample FIFO + pacer into clk96,
#    N_ENG = 2) with vectors from gen_corr_vectors.py --max-ch 10 (in vectors_wb/).
# 5. each run must print PASS, its sorted record file must diff clean against expected.txt
#    and its snapshot file against snap_expected.txt.
# Build outputs go to <build-root>/host_tests/corr/ (no spaces); override with
# CORR_OUT=<dir>. The vectors directory is locked (mkdir "$OUT/vectors.lock") for the whole
# run: a second invocation against the same CORR_OUT exits 2 instead of rewriting samples.hex
# under a running simulation. A stale lock (no run in progress) is removed by hand.
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$HERE/../../.." && pwd)"
RTL="$REPO/gateware/rtl"
_upath() { cygpath -u "$1" 2>/dev/null || printf '%s\n' "$1"; }   # C:/x -> /c/x in Git Bash
# Machine-specific locations: environment variables, defaults as in glonass/devpaths.py
BUILD_ROOT="$(_upath "${GLONASS_BUILD_ROOT:-${GLONASS_BUILD:-$HOME/glonass-build}}")"
OSS="$(_upath "${OSS_CAD_SUITE:-$HOME/oss-cad-suite/oss-cad-suite}")"
OUT="${CORR_OUT:-$BUILD_ROOT/host_tests/corr}"
SIMDIR="$OUT/sim"
VEC="$OUT/vectors"
VECWB="$OUT/vectors_wb"
VL="$OUT/verilator"
SECS="${SECONDS_SIM:-2.0}"
MODES="${GAP_MODES-0 1}"
WB_MODES="${WB_MODES-0 1}"   # the LiteX wrapper corr_wb.v (2 engines, Wishbone + CDC); WB_MODES= to skip
SIM="${SIM:-verilator}"
MINGW="$(_upath "${MINGW_GCC_DIR:-$HOME/host-toolchain/xpack-mingw-w64-gcc-15.2.0-2}")/bin"
MAKEBIN="$(_upath "${XPACK_BUILD_TOOLS_DIR:-$HOME/riscv-toolchain/xpack-windows-build-tools-4.4.1-3}")/bin"
mkdir -p "$SIMDIR" "$VEC" "$VL"
if ! mkdir "$OUT/vectors.lock" 2>/dev/null; then
    echo "run_corr.sh: FAIL -- $OUT/vectors.lock exists: another run_corr.sh is using $VEC (or a stale lock; rmdir it)"
    exit 2
fi
trap 'rmdir "$OUT/vectors.lock" 2>/dev/null' EXIT
# Python (with NumPy and SciPy) for the vector generators: GLONASS_PYTHON, else the repo venv, else the python on the caller's
# PATH -- looked up here, before the OSS CAD Suite's bin/ (which has a Python of its own) goes first in PATH.
PY="$(_upath "${GLONASS_PYTHON:-$REPO/.venv/Scripts/python}")"
[ -x "$PY" ] || PY="$REPO/.venv/bin/python"
[ -x "$PY" ] || PY="$(command -v python || command -v python3 || echo python)"
# OSS CAD Suite first: its vvp/iverilog/verilator_bin must load the libstdc++ shipped in
# $OSS/lib, not the mingw one (mingw first in PATH makes vvp segfault on start). The
# Verilator build names x86_64-w64-mingw32-g++ explicitly, so mingw may follow.
export PATH="$OSS/bin:$OSS/lib:$MINGW:$MAKEBIN:$PATH"
export VERILATOR_ROOT="$OSS/share/verilator"

"$PY" "$HERE/gen_corr_code_rom.py" --out "$SIMDIR/corr_code_rom.vh" >/dev/null || { echo "FAIL: ROM generation"; exit 1; }
if ! cmp -s "$SIMDIR/corr_code_rom.vh" "$RTL/corr_code_rom.vh"; then echo "FAIL: corr_code_rom.vh is stale (run gen_corr_code_rom.py)"; exit 1; fi
"$PY" "$HERE/gen_corr_vectors.py" --out "$VEC" --seconds "$SECS" || { echo "FAIL: vector generation"; exit 1; }
read -r NSAMP NCH < "$VEC/meta.txt"
VECW="$(cd "$VEC" && pwd -W 2>/dev/null || pwd)"
if [ -n "$WB_MODES" ]; then
    mkdir -p "$VECWB"
    "$PY" "$HERE/gen_corr_vectors.py" --out "$VECWB" --seconds "$SECS" --max-ch 10 >/dev/null || { echo "FAIL: vector generation (--max-ch 10)"; exit 1; }
    read -r NSAMPWB NCHWB < "$VECWB/meta.txt"
    VECWBW="$(cd "$VECWB" && pwd -W 2>/dev/null || pwd)"
fi
RTLW="$(cd "$RTL" && pwd -W 2>/dev/null || pwd)"
HEREW="$(cd "$HERE" && pwd -W 2>/dev/null || pwd)"

SRC_FILES=("$RTL"/corr_engine.v "$RTL"/corr_top.v "$RTL"/corr_params.vh "$RTL"/corr_code_rom.vh "$HERE"/tb_corr.v)
SRC_FILES_WB=("${SRC_FILES[@]}" "$RTL"/corr_wb.v "$RTL"/async_fifo.v)
src_md5() { cat "${SRC_FILES[@]}" | md5sum | awk '{print $1}'; }
src_md5_wb() { cat "${SRC_FILES_WB[@]}" | md5sum | awk '{print $1}'; }

build_verilator() {   # $1 = gap mode, $2 = 1 for the corr_wb wrapper variant (2 engines)
    # rebuilds unless obj_<tag>/sources.md5 matches the current sources (content hash, not
    # mtimes: an edit made while a build is running would otherwise leave a binary that is
    # newer than, but does not correspond to, the sources; tests/test_corr_rtl.py reads
    # the same file to decide whether the direct binary is usable)
    local m=$1 wb=${2:-0}
    local tag="g$m" extra=() want
    if [ "$wb" = 1 ]; then
        tag="wb_g$m"; want="$(src_md5_wb)"
        extra=(-GUSE_WB=1 -GN_ENG=2 "$RTLW/corr_wb.v" "$RTLW/async_fifo.v")
    else
        want="$(src_md5)"
    fi
    local exe="$VL/obj_$tag/Vtb_corr.exe"
    if [ -x "$exe" ] && [ -f "$VL/obj_$tag/sources.md5" ] && [ "$(cat "$VL/obj_$tag/sources.md5")" = "$want" ]; then
        return 0
    fi
    rm -rf "$VL/obj_$tag"
    (cd "$VL" && verilator_bin.exe --binary --timing -Wno-fatal -Wno-WIDTH -Wno-TIMESCALEMOD --top-module tb_corr \
        -GGAP_MODE=$m "${extra[@]}" -I"$RTLW" "$HEREW/tb_corr.v" "$RTLW/corr_top.v" "$RTLW/corr_engine.v" --Mdir "obj_$tag" \
        -CFLAGS "-O2" -MAKEFLAGS "CXX=x86_64-w64-mingw32-g++ LINK=x86_64-w64-mingw32-g++ AR=x86_64-w64-mingw32-ar -j4" \
        > "$VL/build_$tag.log" 2>&1) || { tail -n 20 "$VL/build_$tag.log"; return 1; }
    [ -x "$exe" ] || return 1
    # stamp the binary only if the sources are still exactly what was hashed before the build
    if [ "$wb" = 1 ]; then [ "$(src_md5_wb)" = "$want" ] && echo "$want" > "$VL/obj_$tag/sources.md5"
    else [ "$(src_md5)" = "$want" ] && echo "$want" > "$VL/obj_$tag/sources.md5"; fi
    return 0
}

run_variant() {   # $1 = gap mode, $2 = wb (0/1)
    local mode=$1 wb=$2
    local tag="g$mode" vec="$VEC" vecw="$VECW" nsamp="$NSAMP" label="GAP_MODE=$mode"
    if [ "$wb" = 1 ]; then tag="wb_g$mode"; vec="$VECWB"; vecw="$VECWBW"; nsamp="$NSAMPWB"; label="corr_wb (2 engines) GAP_MODE=$mode"; fi
    local log="$SIMDIR/run_$tag.log"
    if [ "$SIM" = "verilator" ]; then
        if ! build_verilator "$mode" "$wb"; then echo "FAIL: verilator build $label"; return 1; fi
        "$VL/obj_$tag/Vtb_corr.exe" "+samples=$vecw/samples.hex" "+script=$vecw/script.txt" "+nsamp=$nsamp" \
            "+got=$vecw/got_$tag.txt" "+snapgot=$vecw/snap_got_$tag.txt" > "$log" 2>&1
    else
        local exe="$SIMDIR/tb_corr_$tag.vvp" params=(-P tb_corr.GAP_MODE=$mode) files=()
        if [ "$wb" = 1 ]; then params+=(-P tb_corr.USE_WB=1 -P tb_corr.N_ENG=2); files=("$RTL/corr_wb.v" "$RTL/async_fifo.v"); fi
        if ! iverilog -g2005 -Wall -Wno-timescale -I "$RTL" "${params[@]}" -o "$exe" \
            "$HERE/tb_corr.v" "$RTL/corr_top.v" "$RTL/corr_engine.v" "${files[@]}" 2> "$SIMDIR/iverilog_$tag.log"; then
            cat "$SIMDIR/iverilog_$tag.log"; echo "FAIL: compile $label"; return 1
        fi
        vvp -n "$exe" "+samples=$vecw/samples.hex" "+script=$vecw/script.txt" "+nsamp=$nsamp" \
            "+got=$vecw/got_$tag.txt" "+snapgot=$vecw/snap_got_$tag.txt" > "$log" 2>&1
    fi
    grep -E "^records=|^PASS|FAIL" "$log" | head -n 3
    # simulators write CRLF on Windows: normalise line endings and whitespace before the diff
    tr -d '\r' < "$vec/got_$tag.txt" | awk '{$1=$1; print}' | sort > "$vec/got_${tag}_sorted.txt"
    tr -d '\r' < "$vec/snap_got_$tag.txt" | awk '{$1=$1; print}' > "$vec/snap_got_${tag}_norm.txt"
    local ok=1
    grep -q '^PASS' "$log" || ok=0
    grep -q FAIL "$log" && ok=0
    if ! diff -q "$vec/expected.txt" "$vec/got_${tag}_sorted.txt" > /dev/null; then
        echo "record diff (expected vs got), first lines:"; diff "$vec/expected.txt" "$vec/got_${tag}_sorted.txt" | head -n 10; ok=0
    fi
    if ! diff -q "$vec/snap_expected.txt" "$vec/snap_got_${tag}_norm.txt" > /dev/null; then
        echo "snapshot diff:"; diff "$vec/snap_expected.txt" "$vec/snap_got_${tag}_norm.txt" | head -n 10; ok=0
    fi
    if [ $ok -eq 1 ]; then echo "==> $label PASS ($(wc -l < "$vec/expected.txt") records, $(wc -l < "$vec/snap_expected.txt") snapshot lines bit-exact)"; return 0
    else echo "==> $label FAIL"; return 1; fi
}

status=0
for mode in $MODES; do run_variant "$mode" 0 || status=1; done
for mode in $WB_MODES; do run_variant "$mode" 1 || status=1; done
if [ $status -eq 0 ]; then echo "run_corr.sh: ALL PASS"; else echo "run_corr.sh: FAIL"; fi
exit $status
