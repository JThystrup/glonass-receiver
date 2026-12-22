#!/usr/bin/env bash
# gateware/litex/seed_sweep.sh -- place-and-route a receiver target with several nextpnr seeds in
# parallel (router1; router2 crashes in this nextpnr build) and tabulate the results.
#
#   SOC_EXTRA="--main-ram sdram --host-link mcu_spi --xip-sram-size 0xC000" \
#       bash gateware/litex/seed_sweep.sh live "1 2 3"    # -> <build-root>/sweep/live_s{1,2,3}
#
# Each seed is a complete `soc.py --target <t> --build --seed <s> $SOC_EXTRA` into its own directory
# (FW-9 and post-route timing are checked before ecppack, so a directory only gets a .bit if both
# pass).  The summary (utilisation + post-route Fmax per clock + FW-9 verdict) goes to
# <build-root>/sweep/<target>_summary.txt.  For the board, use the best seed's directory, or build
# again with that --seed.
set -u
TARGET="${1:?target: harness | live}"
SEEDS="${2:-1 2 3}"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$HERE/../.." && pwd)"
_root="${GLONASS_BUILD_ROOT:-${GLONASS_BUILD:-$HOME/glonass-build}}"   # glonass/devpaths.py
SWEEP="${SWEEP_DIR:-$(cygpath -m "$_root" 2>/dev/null || printf '%s' "$_root")/sweep}"
EXTRA="${SOC_EXTRA:-}"
mkdir -p "$SWEEP"
set +u
# shellcheck disable=SC1091
. "$HERE/env.sh"
set -u
pids=()
for s in $SEEDS; do
    out="$SWEEP/${TARGET}${SWEEP_TAG:-}_s$s"
    ( python "$REPO/gateware/litex/soc.py" --target "$TARGET" --build --seed "$s" --output-dir "$out" $EXTRA \
        > "$SWEEP/${TARGET}${SWEEP_TAG:-}_s$s.log" 2>&1; echo "exit $?" >> "$SWEEP/${TARGET}${SWEEP_TAG:-}_s$s.log" ) &
    pids+=($!)
done
for p in "${pids[@]}"; do wait "$p"; done
summary="$SWEEP/${TARGET}${SWEEP_TAG:-}_summary.txt"
python "$HERE/build_report.py" --md $(for s in $SEEDS; do echo "$SWEEP/${TARGET}${SWEEP_TAG:-}_s$s"; done) | tee "$summary"
