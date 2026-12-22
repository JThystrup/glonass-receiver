"""What a SoC build directory says about itself, and the checks made on it before anything is programmed.

gateware/litex/soc.py writes ``csr.csv`` (memory regions, registers, constants) into every build, and the firmware's
Makefile writes ``<fw>.soc`` next to each binary: which SoC build it was compiled against, how it is linked, which
position engine it holds.  scripts/carrier_load.py asks this module before it touches the FPGA or its flash:

    memory_region, soc_constant, soc_identifier    one row of csr.csv
    xip_layout                                     where the build expects its BIOS and firmware in the flash
    firmware_sidecar, check_firmware_matches_soc   the firmware belongs to this SoC build (CSR addresses differ
                                                   from build to build)
    check_bitstream                                the bitstream passed the FW-9 clock gate and timing, and is the
                                                   one of the run that those verdicts come from

Standard library only.
"""

from __future__ import annotations

import importlib.util
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent


def _load(name: str, path: Path):
    """A gateware script as a module (gateware/ is not a package)."""
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    spec.loader.exec_module(mod)
    return mod


def _memmap():
    return _load("glonass_memmap", ROOT / "gateware" / "litex" / "memmap.py")


# ----------------------------------------------------------------------------------------------- csr.csv
def _csr_rows(soc_dir: Path) -> list[list[str]]:
    p = Path(soc_dir) / "csr.csv"
    if not p.exists():
        return []
    return [line.split(",") for line in p.read_text(encoding="utf-8", errors="replace").splitlines()]


def memory_region(soc_dir: Path, name: str) -> tuple[int, int] | None:
    """(origin, size) of a memory region."""
    for f in _csr_rows(soc_dir):
        if len(f) >= 4 and f[0] == "memory_region" and f[1] == name:
            return int(f[2], 0), int(f[3], 0)
    return None


def soc_constant(soc_dir: Path, name: str) -> str | None:
    """A LiteX constant ('None' for a flag constant), or None if the build has no such constant."""
    for f in _csr_rows(soc_dir):
        if len(f) >= 3 and f[0] == "constant" and f[1] == name.lower():
            return f[2]
    return None


def soc_identifier(soc_dir: Path) -> str | None:
    """The build's CONFIG_IDENTIFIER: board, target, memory, seed and build time, so it names one build."""
    return soc_constant(soc_dir, "config_identifier")


def xip_layout(soc_dir: Path) -> dict:
    """The flash layout of a build whose BIOS lies in the flash: BIOS and firmware offsets and sizes, from the
    constants soc.py writes (GLONASS_XIP_*), with memmap.py's as the fallback."""
    mm = _memmap()

    def c(name, default):
        v = soc_constant(soc_dir, name)
        return int(v, 0) if v not in (None, "None") else default

    return {
        "bios_offset": c("glonass_xip_bios_offset", mm.XIP_BIOS_OFFSET),
        "bios_max": c("glonass_xip_bios_max", mm.XIP_BIOS_MAX),
        "fw_offset": c("glonass_xip_fw_offset", mm.XIP_FW_OFFSET),
        "fw_max": c("glonass_xip_fw_max", mm.XIP_FW_MAX),
    }


# ---------------------------------------------------------------------------------------------- firmware
def firmware_sidecar(fw: Path) -> dict:
    """The key=value lines of <fw>.soc (firmware/gnss/Makefile: identifier, build_dir, xip, engine, harness ...)."""
    side = Path(str(fw) + ".soc")
    out: dict = {}
    if side.exists():
        for line in side.read_text(encoding="utf-8", errors="replace").splitlines():
            if "=" in line:
                k, v = line.split("=", 1)
                out[k.strip()] = v.strip()
    return out


def flash_image(data: bytes, slot_max: int) -> bytes:
    """The flash image of a firmware binary: <u32 length><u32 CRC-32><data> (memmap.flash_image).  ValueError when
    it does not fit ``slot_max``."""
    return _memmap().flash_image(data, slot_max=slot_max)


def check_firmware_matches_soc(fw: Path, soc_dir: Path) -> str | None:
    """None if ``fw`` was built for the SoC build in ``soc_dir``, else the reason it was not."""
    want = soc_identifier(soc_dir)
    got = firmware_sidecar(fw).get("identifier")
    if want is None:
        return f"no config_identifier in {Path(soc_dir) / 'csr.csv'} (not a LiteX SoC build directory?)"
    if got is None:
        return (f"{fw}.soc is missing: rebuild the firmware (make -C firmware/gnss BUILD_DIR={soc_dir}); "
                f"it records which SoC build the binary belongs to")
    if got != want:
        return (f"{fw} was built for SoC '{got}' but the target SoC is '{want}' ({soc_dir}): CSR addresses "
                f"differ between SoC builds -- rebuild the firmware against {soc_dir}")
    return None


# --------------------------------------------------------------------------------------------- bitstream
def check_bitstream(bit: Path, board: str = "carrier") -> list[str]:
    """Why ``bit`` must not be programmed (empty = fine): the FW-9 clock gate and the timing of the SoC build it
    came from, and whether it is the bitstream of the run those verdicts describe.  ``board`` is the FW-9 board
    name (gateware/build.py): "carrier", or "carrier_selftest" for the self-test image."""
    build = _load("glonass_gateware_build", ROOT / "gateware" / "build.py")
    soc_dir = Path(bit).resolve().parent.parent
    probs: list[str] = []
    rc = build.fw9_check_litex(str(soc_dir), board)
    if rc != 0:
        probs.append(f"FW-9 gate {'FAILED' if rc == 1 else 'could not run (inputs missing)'} for {soc_dir} "
                     f"(gateware/build.py --fw9-check {soc_dir})")
        return probs
    netlist, log = build.fw9_find_litex_inputs(soc_dir)
    text = log.read_text(encoding="utf-8", errors="replace")
    # nextpnr prints an estimate after placement and the real figure after routing: judge each clock on its LAST
    # report, as soc.py's gate before the bitstream does (a placement estimate can read FAIL on a clock that
    # routing closes)
    last: dict[str, str] = {}
    for m in re.finditer(r"Max frequency for clock\s+'([^']+)': [0-9.]+ MHz \((PASS|FAIL) at", text):
        last[m.group(1)] = m.group(2)
    fails = [clk for clk, verdict in last.items() if verdict == "FAIL"]
    if fails:
        probs.append(f"nextpnr timing FAILED on {sorted(set(fails))} ({log})")
    if Path(bit).stat().st_mtime < netlist.stat().st_mtime:
        probs.append(f"{bit} is older than the netlist {netlist}: not the bitstream of the checked build")
    # The verdicts above come from the log, so it must be the log of the run that made this netlist and bitstream:
    # a rebuild by hand with LiteX's own build_<name>.bat (seed 1, --timing-allow-fail, no build.log) would write a
    # new netlist and bitstream next to the old log that says PASS.
    if log.stat().st_mtime < netlist.stat().st_mtime:
        probs.append(f"{log} is older than the netlist {netlist}: the FW-9 / timing verdict is not from the "
                     f"run that made this bitstream (rebuilt outside soc.py?) -- rebuild with gateware/litex/soc.py")
    # 'soc.py --build --no-compile-gateware' writes csr.csv, soc.h (a new CONFIG_IDENTIFIER) and bios.bin again but
    # keeps the old bitstream: firmware built against those headers would drive a bitstream with another CSR map
    for hdr in (soc_dir / "csr.csv", soc_dir / "software" / "include" / "generated" / "soc.h"):
        if hdr.exists() and Path(bit).stat().st_mtime < hdr.stat().st_mtime:
            probs.append(f"{bit} is older than {hdr}: the headers were regenerated without a new bitstream "
                         f"(soc.py --build --no-compile-gateware?) -- rebuild the gateware")
    return probs
