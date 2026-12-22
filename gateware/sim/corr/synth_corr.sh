#!/usr/bin/env bash
# gateware/sim/corr/synth_corr.sh -- standalone area / Fmax run of the correlator block.
#
#   bash gateware/sim/corr/synth_corr.sh                # yosys synth_ecp5 + nextpnr-ecp5 --freq 96
#   SEED=3 ROUTER=router2 bash gateware/sim/corr/synth_corr.sh
#   CORR_SYNTH=<build-root>/host_tests/corr/synth_try bash ...
#
# top_corr_synth.v (3 engines x 5 slots) is synthesised for the carrier's LFE5U-25F
# (CABGA256, speed 6) at the FW-9 correlator clock of 96 MHz. Outputs, in $CORR_SYNTH:
#   rtl/            the exact RTL that was synthesised (copied from gateware/rtl)
#   yosys.log, stat.txt, corr.json
#   nextpnr.log     full log; nextpnr_cmd.txt = the exact command line (nextpnr does not
#                   echo it); corr.config only when timing passed (no --timing-allow-fail)
#   summary.txt     one-line result: COMB / FF / RAMW / DP16KD / MULT18 / Fmax
# Exit status is nextpnr's (1 = Fmax below 96 MHz).
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$HERE/../../.." && pwd)"
RTL="$REPO/gateware/rtl"
_upath() { cygpath -u "$1" 2>/dev/null || printf '%s\n' "$1"; }   # C:/x -> /c/x in Git Bash
# Machine-specific locations: environment variables, defaults as in glonass/devpaths.py
BUILD_ROOT="$(_upath "${GLONASS_BUILD_ROOT:-${GLONASS_BUILD:-$HOME/glonass-build}}")"
OSS="$(_upath "${OSS_CAD_SUITE:-$HOME/oss-cad-suite/oss-cad-suite}")"
OUT="${CORR_SYNTH:-$BUILD_ROOT/host_tests/corr/synth}"
SEED="${SEED:-1}"
ROUTER="${ROUTER:-router1}"
FREQ="${FREQ:-96}"
EXTRA="${NEXTPNR_EXTRA:-}"
export PATH="$OSS/bin:$OSS/lib:$PATH"
mkdir -p "$OUT/rtl"
cp "$RTL"/corr_engine.v "$RTL"/corr_top.v "$RTL"/corr_params.vh "$RTL"/corr_code_rom.vh "$HERE"/top_corr_synth.v "$OUT/rtl/"
cd "$OUT" || exit 1

yosys -q -l yosys.log -p "read_verilog -Irtl rtl/corr_engine.v rtl/corr_top.v rtl/top_corr_synth.v; synth_ecp5 -top top_corr_synth -json corr.json; tee -o stat.txt stat" \
    > yosys_run.log 2>&1 || { echo "synth_corr.sh: yosys FAILED (see $OUT/yosys.log)"; exit 1; }

CMD="nextpnr-ecp5 --25k --package CABGA256 --speed 6 --json corr.json --freq $FREQ --seed $SEED --router $ROUTER $EXTRA --textcfg corr.config --log nextpnr.log"
echo "$CMD" > nextpnr_cmd.txt
echo "synth_corr.sh: $CMD"
$CMD > nextpnr_run.log 2>&1
rc=$?
{
    echo "rtl: $(cd "$RTL" && md5sum corr_engine.v corr_top.v | awk '{print $1}' | paste -sd,)  seed=$SEED router=$ROUTER freq=$FREQ $EXTRA"
    grep -E "^\s+[0-9]+\s+(LUT4|CCU2C|TRELLIS_DPR16X4|TRELLIS_FF|DP16KD|MULT18X18D)$" stat.txt | awk '{printf "%s=%s ", $2, $1}'
    echo
    grep -E "TRELLIS_COMB:|TRELLIS_FF:|TRELLIS_RAMW:|DP16KD:|MULT18X18D:" nextpnr.log | sed -n 1,5p | awk '{printf "%s %s  ", $2, $3}'
    echo
    grep -E "Max frequency for clock" nextpnr.log | tail -n 1
    echo "nextpnr exit $rc"
} | tee summary.txt
exit $rc
