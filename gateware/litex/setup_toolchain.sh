#!/usr/bin/env bash
# Install the LiteX / VexRiscv toolchain on a Windows PC (Git Bash).  Idempotent: every step
# is skipped when its result is already there.  Needs network for a fresh install.
#
#   bash gateware/litex/setup_toolchain.sh
#
# Result (all outside the repo, no spaces in any path; ~ = your home directory, which is where
# glonass/devpaths.py looks by default -- override with the variables in brackets):
#   ~/riscv-toolchain/xpack-riscv-none-elf-gcc-15.2.0-1   riscv-none-elf-gcc 15.2.0  (RISCV_TOOLCHAIN_ROOT
#   ~/riscv-toolchain/xpack-windows-build-tools-4.4.1-3   GNU make 4.4.1 + busybox    = ~/riscv-toolchain)
#   ~/litex-env                                          venv (Python 3.13) with meson, ninja,
#                                                        pyserial and the LiteX repos (editable)
#                                                        (LITEX_ENV)
#   ~/litex/<repo>                                       LiteX 2026.08 checkouts (LITEX_SRC_ROOT)
#   ~/glonass-build                                      the (empty) build root (GLONASS_BUILD_ROOT)
# then applies gateware/litex/patches/litex-2026.08-windows.patch to ~/litex/litex.
# If you move RISCV_TOOLCHAIN_ROOT, set RISCV_GCC_DIR / XPACK_BUILD_TOOLS_DIR to the two xpack
# directories inside it for the other tools.
# The OSS CAD Suite (yosys/nextpnr/ecppack) is assumed installed already (gateware/env.sh).
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
_u() { cygpath -u "$1" 2>/dev/null || printf '%s\n' "$1"; }   # C:/x -> /c/x in Git Bash
TC="$(_u "${RISCV_TOOLCHAIN_ROOT:-$HOME/riscv-toolchain}")"
VENV="$(_u "${LITEX_ENV:-${LITEX_VENV:-$HOME/litex-env}}")"
LITEX="$(_u "${LITEX_SRC_ROOT:-$HOME/litex}")"
BUILD_ROOT="$(_u "${GLONASS_BUILD_ROOT:-${GLONASS_BUILD:-$HOME/glonass-build}}")"
PY_BASE="${PY_BASE:-/c/Python313/python.exe}"
LITEX_TAG="${LITEX_TAG:-2026.08}"
GCC_VER=15.2.0-1
GCC_ZIP="xpack-riscv-none-elf-gcc-${GCC_VER}-win32-x64.zip"
GCC_URL="https://github.com/xpack-dev-tools/riscv-none-elf-gcc-xpack/releases/download/v${GCC_VER}/${GCC_ZIP}"
MAKE_VER=4.4.1-3
MAKE_ZIP="xpack-windows-build-tools-${MAKE_VER}-win32-x64.zip"
MAKE_URL="https://github.com/xpack-dev-tools/windows-build-tools-xpack/releases/download/v${MAKE_VER}/${MAKE_ZIP}"

mkdir -p "$TC" "$LITEX" "$BUILD_ROOT"

fetch_unzip() {  # url zip dir
    if [ -d "$TC/$3" ]; then echo "have $3"; return; fi
    if ! unzip -tq "$TC/$2" >/dev/null 2>&1; then
        curl -L --fail -o "$TC/$2" "$1"
    fi
    unzip -q -o "$TC/$2" -d "$TC"
}
fetch_unzip "$GCC_URL"  "$GCC_ZIP"  "xpack-riscv-none-elf-gcc-${GCC_VER}"
fetch_unzip "$MAKE_URL" "$MAKE_ZIP" "xpack-windows-build-tools-${MAKE_VER}"
"$TC/xpack-riscv-none-elf-gcc-${GCC_VER}/bin/riscv-none-elf-gcc" --version | head -1
"$TC/xpack-windows-build-tools-${MAKE_VER}/bin/make.exe" --version | head -1

if [ ! -x "$VENV/Scripts/python.exe" ]; then
    "$PY_BASE" -m venv "$VENV"
fi
"$VENV/Scripts/python.exe" -m pip install -q --upgrade pip
"$VENV/Scripts/python.exe" -m pip install -q meson ninja pyserial

if [ ! -d "$LITEX/litex/.git" ]; then
    git clone -q https://github.com/enjoy-digital/litex.git "$LITEX/litex"
fi
# litex_setup.py must run from inside the litex checkout (it then puts the other repos next to
# it).  Without --dev it first overwrites litex_setup.py/litex_repos.py with master's copies (on
# Windows even an identical file differs by CRLF) and os.execl()s itself -- on Windows that is a
# NEW process and the original returns at once, so anything run after it races the real setup.
# --dev skips that self-update and uses the checkout's own litex_repos.py; GITHUB_ACTIONS=true only
# stops --dev from rewriting the clone URLs to git@github.com (SSH), see litex_setup.py main().
# --tag pins every release-tagged repo (litex, litedram, litex-boards, ...) to $LITEX_TAG; the
# pythondata-* repos follow their default branches (so a later re-run moves them).  The exact
# commits this repository was built and tested with are in gateware/litex/litex_repos_frozen.py
# (litex_setup.py --freeze output); to reproduce them bit-for-bit, copy that file over
# $LITEX/litex/litex_repos.py and run the same command WITHOUT --tag (sha1 pins then apply).
# The patch is reverted first so --update can move the checkout cleanly.
if git -C "$LITEX/litex" apply --check -R "$HERE/patches/litex-2026.08-windows.patch" 2>/dev/null; then
    git -C "$LITEX/litex" apply -R "$HERE/patches/litex-2026.08-windows.patch"
fi
git -C "$LITEX/litex" checkout -q -- litex_setup.py litex_repos.py 2>/dev/null || true
git -C "$LITEX/litex" -c advice.detachedHead=false checkout -q "$LITEX_TAG"
( cd "$LITEX/litex" && GITHUB_ACTIONS=true "$VENV/Scripts/python.exe" litex_setup.py --dev \
      --init --update --install --tag="$LITEX_TAG" --config=standard --clone-depth=1 -y )
git -C "$LITEX/litex" apply "$HERE/patches/litex-2026.08-windows.patch"

for d in "$LITEX"/*/; do
    printf "%-36s %s %s\n" "$(basename "$d")" "$(git -C "$d" rev-parse HEAD)" \
        "$(git -C "$d" describe --tags --exact-match 2>/dev/null || true)"
done
echo "done: now  . gateware/litex/env.sh"
