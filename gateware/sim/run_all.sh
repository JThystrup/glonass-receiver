#!/usr/bin/env bash
# gateware/sim/run_all.sh -- compile and run every gateware/sim/tb_*.v with Icarus Verilog.
#
#   bash gateware/sim/run_all.sh                  # all testbenches
#   bash gateware/sim/run_all.sh tb_async_fifo    # a subset (module names or file names)
#
# Each tb_X.v is compiled with
#   iverilog -g2005 -Wall -Wno-timescale -DSIMULATION -I rtl -y rtl -y sim/models -s <top module>
# (RTL is resolved by FILE NAME from gateware/rtl, vendor-primitive stubs from
# gateware/sim/models) and run with `vvp -n` from the REPO ROOT so testbenches
# can open vector files by repo-relative path.  A testbench FAILS if iverilog or
# vvp exit non-zero, if its output contains the substring FAIL, or if it prints
# no line containing PASS.  Also runs the documented negative checks on
# tb_adc_capture (sampling edge flipped must FAIL) and tb_corr_wb_async (clk_adc NOT locked to
# clk96/5 must FAIL with CDC drops), so both tests are proven
# meaningful.  Exit status 0 only if everything passed.
#
# After the tb_*.v suite (no arguments, or the argument "vectors") it also runs the bit-exact
# vector regressions of the correlator and the virtual front end, which need Python-generated
# vectors and so live in subdirectories:
#   sim/vfe/run_vfe.sh    sim_frontend.v vs glonass/frontend_sim.py (M = 2 two timings, M = 1),
#                         NSAMP=$RUN_ALL_VFE_NSAMP (default 120000) samples
#   sim/corr/run_corr.sh  corr_top.v vs glonass/correlator_model.py, direct AND through the LiteX
#                         wrapper corr_wb.v (Wishbone + clock crossing, 2 engines), both sample
#                         timings, SECONDS_SIM=$RUN_ALL_CORR_SECONDS (default 0.05 s with Verilator,
#                         0.01 s with Icarus when verilator_bin is not installed)
# Outputs of those go to <build-root>/gateware/vectors/run_all_{vfe,corr}, the tb_*.v outputs to <build-root>/gateware/sim.  RUN_ALL_VECTORS=0
# skips them (the full-length runs: bash sim/vfe/run_vfe.sh, bash sim/corr/run_corr.sh).
#
# Toolchain: uses iverilog/vvp on PATH, else sources gateware/env.sh.

set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
GW="$(cd "$HERE/.." && pwd)"
REPO="$(cd "$GW/.." && pwd)"
_upath() { cygpath -u "$1" 2>/dev/null || printf '%s\n' "$1"; }   # C:/x -> /c/x in Git Bash
# Machine-specific locations: environment variables, defaults as in glonass/devpaths.py
BUILD_ROOT="$(_upath "${GLONASS_BUILD_ROOT:-${GLONASS_BUILD:-$HOME/glonass-build}}")"
OSS="$(_upath "${OSS_CAD_SUITE:-$HOME/oss-cad-suite/oss-cad-suite}")"
OUT="$(_upath "${GLONASS_GATEWARE_BUILD:-$BUILD_ROOT/gateware}")/sim"   # build outputs stay outside the repo
mkdir -p "$OUT"

if ! command -v iverilog >/dev/null 2>&1; then
    # env.sh reads optional unset variables: source it with nounset off (with set -u a
    # non-interactive bash exits inside the source and run_all.sh printed nothing at all)
    set +u
    # shellcheck disable=SC1091
    source "$GW/env.sh" >/dev/null 2>&1 || true
    set -u
fi
if ! command -v iverilog >/dev/null 2>&1; then
    echo "run_all.sh: iverilog not found (source gateware/env.sh)" >&2
    exit 2
fi

IVFLAGS=(-g2005 -Wall -Wno-timescale -DSIMULATION -I "$GW/rtl" -y "$GW/rtl")
[ -d "$GW/sim/models" ] && IVFLAGS+=(-y "$GW/sim/models")

RUN_VECTORS="${RUN_ALL_VECTORS:-1}"
if [ $# -gt 0 ]; then
    TBS=()
    RUN_VECTORS=0
    for a in "$@"; do
        if [ "$a" = "vectors" ]; then RUN_VECTORS=1; continue; fi
        a="${a##*/}"; a="${a%.v}"
        TBS+=("$GW/sim/$a.v")
    done
else
    TBS=("$GW"/sim/tb_*.v)
fi

pass=0; failn=0; failed=()

run_one() {   # name, vvp file, log file  -> 0 pass / 1 fail
    local name="$1" vvp="$2" log="$3"
    local t0 t1 rc
    t0=$(date +%s)
    ( cd "$REPO" && vvp -n "$vvp" ) >"$log" 2>&1
    rc=$?
    t1=$(date +%s)
    if [ $rc -ne 0 ] || grep -q "FAIL" "$log" || ! grep -q "PASS" "$log"; then
        echo "  FAIL  $name  (rc=$rc, $((t1-t0)) s) -> $log"
        grep -m5 -E "FAIL|Error|error" "$log" | sed 's/^/        /'
        return 1
    fi
    echo "  PASS  $name  ($((t1-t0)) s): $(grep -m1 PASS "$log")"
    return 0
}

for tb in "${TBS[@]}"; do
    name="$(basename "$tb" .v)"
    if [ ! -f "$tb" ]; then
        echo "  FAIL  $name  (file not found: $tb)"; failn=$((failn+1)); failed+=("$name"); continue
    fi
    top="$(grep -m1 -E '^\s*module\s+[A-Za-z_][A-Za-z0-9_]*' "$tb" | sed -E 's/^\s*module\s+([A-Za-z_][A-Za-z0-9_]*).*/\1/')"
    vvp="$OUT/$name.vvp"; log="$OUT/$name.log"
    if ! iverilog "${IVFLAGS[@]}" -s "$top" -o "$vvp" "$tb" >"$OUT/$name.iverilog.log" 2>&1; then
        echo "  FAIL  $name  (iverilog) -> $OUT/$name.iverilog.log"
        grep -m5 -iE "error" "$OUT/$name.iverilog.log" | sed 's/^/        /'
        failn=$((failn+1)); failed+=("$name"); continue
    fi
    if run_one "$name" "$vvp" "$log"; then pass=$((pass+1)); else failn=$((failn+1)); failed+=("$name"); fi

    # negative check: the live-clocking test must fail when clk_adc is NOT locked to clk96
    if [ "$name" = "tb_corr_wb_async" ]; then
        nvvp="$OUT/${name}_neg.vvp"; nlog="$OUT/${name}_neg.log"
        if iverilog "${IVFLAGS[@]}" -P tb_corr_wb_async.ADC_FAST_PPM=5000 -P tb_corr_wb_async.N_ACCESS=3000 -s "$top" -o "$nvvp" "$tb" >"$OUT/${name}_neg.iverilog.log" 2>&1            && ( cd "$REPO" && vvp -n "$nvvp" ) >"$nlog" 2>&1; then :; fi
        if grep -q "^FAIL: cdc_drops [1-9]" "$nlog"; then
            echo "  PASS  ${name}_neg (clk_adc 5000 ppm off clk96/5 correctly FAILS): $(grep -m1 '^FAIL: cdc' "$nlog" | cut -c1-70)"
            pass=$((pass+1))
        else
            echo "  FAIL  ${name}_neg: an unlocked clk_adc did NOT make the testbench fail -> $nlog"
            failn=$((failn+1)); failed+=("${name}_neg")
        fi
    fi
    # negative check: the ADC sampling-edge test must fail when the edge is flipped
    if [ "$name" = "tb_adc_capture" ]; then
        nvvp="$OUT/${name}_neg.vvp"; nlog="$OUT/${name}_neg.log"
        if iverilog "${IVFLAGS[@]}" -P tb_adc_capture.DUT_SAMPLE_ON_FALLING=0 -s "$top" -o "$nvvp" "$tb" >"$OUT/${name}_neg.iverilog.log" 2>&1 \
           && ( cd "$REPO" && vvp -n "$nvvp" ) >"$nlog" 2>&1; then :; fi
        if grep -q "^FAIL" "$nlog"; then
            echo "  PASS  ${name}_neg (SAMPLE_ON_FALLING=0 correctly FAILS): $(grep -m1 '^FAIL' "$nlog" | cut -c1-70)"
            pass=$((pass+1))
        else
            echo "  FAIL  ${name}_neg: flipping the sampling edge did NOT make the testbench fail -> $nlog"
            failn=$((failn+1)); failed+=("${name}_neg")
        fi
    fi
done

# ---- bit-exact vector regressions (sub-directories; see the header)
if [ "$RUN_VECTORS" = "1" ]; then
    VOUT="${RUN_ALL_VECTOR_OUT:-$BUILD_ROOT/gateware/vectors}"
    mkdir -p "$VOUT"
    t0=$(date +%s)
    if NSAMP="${RUN_ALL_VFE_NSAMP:-120000}" VFE_OUT="$VOUT/run_all_vfe" bash "$GW/sim/vfe/run_vfe.sh" > "$OUT/vfe_bitexact.log" 2>&1        && grep -q "run_vfe.sh: ALL PASS" "$OUT/vfe_bitexact.log"; then
        echo "  PASS  vfe_bitexact  ($(( $(date +%s) - t0 )) s): sim_frontend.v == frontend_sim.py (M=2 x2 timings, M=1)"
        pass=$((pass+1))
    else
        echo "  FAIL  vfe_bitexact -> $OUT/vfe_bitexact.log"; grep -m5 FAIL "$OUT/vfe_bitexact.log" | sed 's/^/        /'
        failn=$((failn+1)); failed+=("vfe_bitexact")
    fi
    t0=$(date +%s)
    if [ -x "$OSS/bin/verilator_bin.exe" ]; then csim=verilator; csec="${RUN_ALL_CORR_SECONDS:-0.05}"
    else csim=iverilog; csec="${RUN_ALL_CORR_SECONDS:-0.01}"; fi
    if SIM="$csim" SECONDS_SIM="$csec" CORR_OUT="$VOUT/run_all_corr" bash "$GW/sim/corr/run_corr.sh" > "$OUT/corr_bitexact.log" 2>&1        && grep -q "run_corr.sh: ALL PASS" "$OUT/corr_bitexact.log"; then
        echo "  PASS  corr_bitexact  ($(( $(date +%s) - t0 )) s, $csim, $csec s): corr_top.v and corr_wb.v == correlator_model.py ($(grep -c '==> .* PASS' "$OUT/corr_bitexact.log") variants)"
        pass=$((pass+1))
    else
        echo "  FAIL  corr_bitexact -> $OUT/corr_bitexact.log"; grep -m5 -E "FAIL|diff" "$OUT/corr_bitexact.log" | sed 's/^/        /'
        failn=$((failn+1)); failed+=("corr_bitexact")
    fi
fi

echo "run_all.sh: $pass passed, $failn failed"
if [ $failn -ne 0 ]; then
    echo "  failed: ${failed[*]}"
    exit 1
fi
exit 0
