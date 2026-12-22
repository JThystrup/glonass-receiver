#!/usr/bin/env python
"""Program the GLONASS carrier (Rev D) over JTAG: a SEGGER J-Link on header J2 + openFPGALoader.

    python scripts/carrier_load.py detect [--flash]                    # JTAG chain: LFE5U-25F, IDCODE 0x41111043
                                                                       # (--flash: + the SPI flash, JEDEC EF 40 15)
    python scripts/carrier_load.py sram  --bit <build>/gateware/<name>.bit        # configure the SRAM (lost on power-off)
    python scripts/carrier_load.py flash --soc <build> [--fw <gnss.bin>] [--scenario f.glsc] [--regions ...]
    python scripts/carrier_load.py flash --bit <bit>                   # the bitstream region only (e.g. the self-test)
    python scripts/carrier_load.py dump  --region bios --out bios_readback.bin   # read a flash region back
    common: --cable jlink|jlink_base   --freq HZ (JTAG clock, default 2 MHz)   --dry-run   --yes
            --backend segger [--serial N]   (SEGGER's J-Link library instead of openFPGALoader: see below)

J2 (1x6, 2.54 mm; hardware/carrier, sheet FPGA_CONFIG): 1 +3V3_DIG, 2 TDO, 3 TDI, 4 TMS, 5 TCK, 6 GND.  J-Link
20-pin: VTref 1 <- J2.1 (the probe SENSES the target voltage; it never powers the board), TDI 5 <- J2.3,
TMS 7 <- J2.4, TCK 9 <- J2.5, TDO 13 <- J2.2, GND 4 <- J2.6.  +3V3_DIG exists only after USB enumeration
of the FT2232H (or with R8 shorted): docs/CARRIER_BRINGUP.md.  openFPGALoader v1.1.1 (OSS CAD Suite) talks
to the probe through libusb: cable 'jlink' = USB 1366:0105, 'jlink_base' = 1366:0101 (whichever the probe
enumerates as); on Windows the probe must use the WinUSB driver (SEGGER J-Link Configurator, or J-Link
Commander 'WinUSBEnable', then re-plug) -- with SEGGER's legacy driver openFPGALoader sees no probe.

--backend segger drives the J-Link through SEGGER's own J-Link library (J-Link Software installed; glonass/
jtag.py + glonass/ecp5_jtag.py) instead of openFPGALoader, for J-Links that enumerate with SEGGER's newer USB
IDs: the bring-up J-Link BASE Compact is 1366:1020, which openFPGALoader v1.1.1 finds and then refuses ("can't
find compatible device").  Same commands, same checks, same flash map; --cable does not apply, --serial picks
the J-Link when more than one is plugged in, and the probe's VTref must read at least 2.9 V.

Flash (W25Q16RV, 2 MiB; the carrier map of glonass/boards.py, which soc.py builds against):

    0x000000  bitstream   <build>/gateware/glonass_soc.bit (the ECP5 boots from offset 0; x1 reads, FW-14)
    0x0C0000  bios        <build>/software/bios/bios.bin (the BIOS, executed in place by both SoCs below)
    0x0D0000  firmware    <u32 LE len><u32 LE crc32><gnss.bin>  (memmap.flash_image; the BIOS checks the CRC)
    0x110000  scenario    a GLSC file for a harness build's scenario player

Two SoCs boot from this map (gateware/litex/soc.py): the XIP SoC executes the firmware in place
(gnss.bin.soc xip=1), the SDRAM SoC (--main-ram sdram) has its BIOS copy it into the SDRAM first (xip=0).
The firmware must be the one built against the SoC build being written, which also settles the kind.

openFPGALoader reaches the flash through the ECP5's own JTAG-to-SPI access (no bridge bitstream): it stops
the running design first, so the XIP CPU never shares the bus with the write.  Every region is written
with --verify (read back and compared); all but the last write skip the reset, the last one reconfigures
the FPGA from the flash.

Checks before anything is written (never skipped: there is no --force):
  * the build is a CARRIER build (glonass/boards.py build_board: csr.csv constant glonass_board): a bitstream
    for another board drives balls that are inputs or SDRAM DQ lines on the carrier;
  * the SoC build passes the FW-9 gate and nextpnr timing, and the .bit is the one of that run (glonass/
    soc_build.py check_bitstream with board 'carrier'; the self-test image as 'carrier_selftest');
  * the build's own flash layout (csr.csv GLONASS_XIP_*) is the carrier profile's, and every image fits
    its region;
  * the firmware's sidecar (<fw>.soc) names the same SoC build (the firmware refuses to run on another)
    and the same kind (xip=1 for the XIP SoC, xip=0 for the SDRAM SoC).
--dry-run prints the exact commands (and writes the derived firmware image file) without running them.
<build>/carrier_flashed.json records what a real flash write installed.  Hardware is never touched by
the tests (tests/test_carrier_load.py runs every path against a stubbed subprocess).
"""

from __future__ import annotations

import argparse
import datetime as _dt
import hashlib
import json
import os
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
from glonass import boards, devpaths, soc_build  # noqa: E402  (stdlib only)

BOARD = boards.get("carrier")
DEFAULT_FREQ = 2_000_000  # JTAG clock: conservative for flying leads; the ECP5 takes up to 25 MHz
FLASHED_JSON = "carrier_flashed.json"
REGIONS = ("bitstream", "bios", "firmware", "scenario")
SELFTEST_STEM = "carrier_selftest"  # gateware/litex/carrier_selftest.py, FW-9-checked as 'carrier_selftest'


def openfpgaloader() -> Path:
    exe = devpaths.oss_cad_suite() / "bin" / ("openFPGALoader.exe" if os.name == "nt" else "openFPGALoader")
    return exe


def tool_env() -> dict:
    """PATH with the OSS CAD Suite's bin AND lib (its DLLs), as gateware/build.py setup_toolchain."""
    ocs = devpaths.oss_cad_suite()
    env = dict(os.environ)
    env["PATH"] = os.pathsep.join([str(ocs / "bin"), str(ocs / "lib"), env.get("PATH", "")])
    return env


def base_cmd(cable: str, freq: int) -> list[str]:
    cables = {name for name, _vid, _pid in BOARD.programmer.cables}
    if cable not in cables:
        raise SystemExit(f"carrier_load: --cable {cable}: the carrier's programmer is one of {sorted(cables)}")
    return [str(openfpgaloader()), "-c", cable, "--freq", str(int(freq))]


# --------------------------------------------------------------------------------------------- checks
def bitstream_problems(bit: Path) -> list[str]:
    """Why ``bit`` must not go into a carrier (empty = fine): wrong board, FW-9, timing, stale."""
    bit = Path(bit)
    if not bit.is_file():
        return [f"{bit} does not exist"]
    board = boards.bitstream_board(bit)
    if board != "carrier":
        what = "not recognisably a carrier build" if board is None else f"built for board {board!r}"
        return [f"{bit} is {what}: another board's bitstream drives balls that are inputs or SDRAM DQ lines on "
                f"the carrier (build with gateware/litex/soc.py)"]
    fw9_board = "carrier_selftest" if bit.stem == SELFTEST_STEM else "carrier"
    probs = soc_build.check_bitstream(bit, board=fw9_board)
    size = bit.stat().st_size
    if size > BOARD.flash.region("bitstream").size:
        probs.append(f"{bit} is {size} B, more than the bitstream region (0x{BOARD.flash.region('bitstream').size:X})")
    return probs


def soc_kind(soc: Path) -> str | None:
    """'xip' (BIOS and firmware execute in place), 'sdram' (the BIOS executes in place and copies the
    firmware into the SDRAM) or None (no BIOS in the flash: the bram self-test SoC)."""
    rom, flash = soc_build.memory_region(soc, "rom"), soc_build.memory_region(soc, "spiflash")
    if not (rom and flash and flash[0] <= rom[0] < flash[0] + flash[1]):
        return None
    return "sdram" if soc_build.memory_region(soc, "main_ram") else "xip"


def soc_problems(soc: Path) -> list[str]:
    """The SoC build's flash layout must be the carrier profile's (a build from another map would boot
    a BIOS / firmware from the wrong offsets)."""
    probs = []
    if boards.build_board(soc) != "carrier":
        return [f"{soc} is not a carrier SoC build (csr.csv glonass_board): build with gateware/litex/soc.py"]
    if soc_kind(soc) is None:
        probs.append(f"{soc} has no BIOS in the flash: only the XIP and SDRAM SoCs boot from it (the bram "
                     f"self-test SoC is an SRAM load: carrier_load.py sram --bit ...)")
        return probs
    got = soc_build.xip_layout(soc)
    for name, key in (("bios", "bios"), ("firmware", "fw")):
        r = BOARD.flash.region(name)
        if (got[f"{key}_offset"], got[f"{key}_max"]) != (r.offset, r.size):
            probs.append(f"{soc}: {name} at 0x{got[key + '_offset']:06X} (0x{got[key + '_max']:X} B), the carrier map "
                         f"says 0x{r.offset:06X} (0x{r.size:X} B): rebuild the SoC")
    return probs


def firmware_image(fw: Path, soc: Path) -> tuple[bytes, list[str]]:
    """The flash-boot image of ``fw`` (u32 len, u32 crc32, image) and the problems that forbid it."""
    if not Path(fw).is_file():
        return b"", [f"{fw} does not exist"]
    probs = []
    why = soc_build.check_firmware_matches_soc(fw, soc)
    if why:
        probs.append(why)
    side = soc_build.firmware_sidecar(fw)
    want = {"xip": "1", "sdram": "0"}.get(soc_kind(soc))
    if want is not None and side.get("xip") != want:
        probs.append(f"{fw}.soc says xip={side.get('xip')}, the {soc_kind(soc).upper()} SoC {soc.name} needs xip={want} "
                     f"(firmware/gnss linked with {'linker.ld' if want == '1' else 'linker_sdram.ld'}: rebuild it "
                     f"against this SoC)")
    engine = side.get("engine", "local")
    csr = Path(soc) / "csr.csv"
    if engine in ("mcu", "shadow") and not (csr.exists() and "uart_eng_rxtx" in csr.read_text(encoding="utf-8")):
        probs.append(f"{fw}.soc says engine={engine} (the position engine on the STM32), but {soc.name} has no engine "
                     f"channel on its STM32 link (--host-link mcu_spi, docs/MCU_LINK.md \"Two channels\"): rebuild "
                     f"the SoC, or the firmware with ENGINE=local")
    data = Path(fw).read_bytes()
    try:
        img = soc_build.flash_image(data, slot_max=BOARD.flash.region("firmware").size)
    except ValueError as e:
        return b"", probs + [f"{fw}: {e} (the carrier's firmware slot is 0x{BOARD.flash.region('firmware').size:X} B)"]
    return img, probs


def scenario_problems(scn: Path) -> list[str]:
    if not Path(scn).is_file():
        return [f"{scn} does not exist"]
    r = BOARD.flash.region("scenario")
    n = Path(scn).stat().st_size
    probs = []
    if n > r.size:
        probs.append(f"{scn} is {n} B, the carrier's scenario region holds 0x{r.size:X} B")
    if Path(scn).read_bytes()[:4] != b"GLSC":
        probs.append(f"{scn} is not a GLSC scenario file (glonass/scenario.py)")
    return probs


# ------------------------------------------------------------------------------------------- commands
def flash_cmd(base: list[str], region: str, path: Path, last: bool) -> list[str]:
    r = BOARD.flash.region(region)
    cmd = base + ["-f", "-o", f"0x{r.offset:06X}", "--verify"]
    if path.suffix != ".bit":
        cmd += ["--file-type", "bin"]
    if not last:
        cmd.append("--skip-reset")
    return cmd + [str(path)]


def plan_flash(args) -> tuple[list[list[str]], dict, list[str]]:
    """(commands, record of what gets installed, problems) for 'flash'."""
    base = base_cmd(args.cable, args.freq)
    probs: list[str] = []
    files: dict[str, Path] = {}
    soc = Path(args.soc).resolve() if args.soc else None
    bit = Path(args.bit).resolve() if args.bit else (soc / "gateware" / "glonass_soc.bit" if soc else None)
    regions = [r.strip() for r in args.regions.split(",")] if args.regions else None
    if regions is None:
        regions = ["bitstream"] if soc is None else ["bitstream", "bios", "firmware"] + (["scenario"] if args.scenario else [])
    bad = [r for r in regions if r not in REGIONS]
    if bad:
        return [], {}, [f"--regions: unknown region(s) {bad} (the carrier map: {', '.join(REGIONS)})"]
    if soc is None and regions != ["bitstream"]:
        return [], {}, ["--soc <build> is needed for the bios / firmware / scenario regions"]
    if "bitstream" in regions:
        probs += bitstream_problems(bit)
        if soc is not None and bit.resolve().parent.parent != soc:
            probs.append(f"--bit {bit} is not the bitstream of --soc {soc}")
        files["bitstream"] = bit
    if soc is not None and any(r in regions for r in ("bios", "firmware")):
        probs += soc_problems(soc)
    if "bios" in regions:
        bios = soc / "software" / "bios" / "bios.bin"
        if not bios.is_file():
            probs.append(f"{bios} does not exist (build the SoC with software)")
        elif bios.stat().st_size > BOARD.flash.region("bios").size:
            probs.append(f"{bios} is larger than the BIOS region (0x{BOARD.flash.region('bios').size:X} B)")
        files["bios"] = bios
    if "firmware" in regions:
        if not args.fw:
            probs.append("--fw <gnss.bin> is needed for the firmware region (make -C firmware/gnss BUILD_DIR=<soc>)")
        else:
            img, p = firmware_image(Path(args.fw), soc)
            probs += p
            if img:
                out = soc / "carrier_flash" / "firmware.img"
                out.parent.mkdir(parents=True, exist_ok=True)
                out.write_bytes(img)
                files["firmware"] = out
    if "scenario" in regions:
        if not args.scenario:
            probs.append("--scenario <file.glsc> is needed for the scenario region")
        else:
            probs += scenario_problems(Path(args.scenario))
            files["scenario"] = Path(args.scenario).resolve()
    order = [r for r in REGIONS if r in files and files[r].is_file()]  # a missing file is in probs already
    cmds = [flash_cmd(base, r, files[r], last=(i == len(order) - 1)) for i, r in enumerate(order)]
    record = {"board": "carrier", "soc": str(soc) if soc else None, "kind": soc_kind(soc) if soc else None,
              "identifier": soc_build.soc_identifier(soc) if soc else None,
              "regions": {r: {"offset": f"0x{BOARD.flash.region(r).offset:06X}", "file": str(files[r]),
                              "bytes": files[r].stat().st_size,
                              "md5": hashlib.md5(files[r].read_bytes()).hexdigest()} for r in order}}
    return cmds, record, probs


# --------------------------------------------------------------------------- --backend segger
MIN_VTREF_MV = 2900


def segger_probe(args):
    """The J-Link through SEGGER's library (tests replace this with a simulated board)."""
    from glonass import jtag

    return jtag.JLink(serial=args.serial, khz=max(1, args.freq // 1000))


def segger_open(args, log=print):
    """(probe, Ecp5) after the VTref check, or SystemExit."""
    from glonass import ecp5_jtag, jtag

    probe = segger_probe(args)
    mv = probe.vtref_mv()
    log(f"carrier_load: J-Link S/N {probe.serial()}, {probe.firmware()}, TCK {probe.khz()} kHz, VTref {mv / 1000:.3f} V")
    if mv < MIN_VTREF_MV:
        probe.close()
        raise SystemExit(f"carrier_load: VTref {mv / 1000:.3f} V: +3V3_DIG is not up (J1 enumerated by a PC, or R8 "
                         f"shorted?) or J2 pin 1 is not on the J-Link's VTref")
    return probe, ecp5_jtag.Ecp5(jtag.Tap(probe), probe.khz() * 1000, log=log)


def segger_refresh(ecp, log=print) -> bool:
    """Reload the FPGA from the flash and say what happened."""
    from glonass import ecp5_jtag

    try:
        st = ecp.refresh()
    except ecp5_jtag.Ecp5Error as e:
        log(f"carrier_load: refresh (the FPGA loads itself from the flash): {e}")
        return False
    log(f"carrier_load: refresh: the FPGA loaded itself from the flash, status {ecp5_jtag.describe_status(st)}")
    return True


def segger_detect(args, log=print) -> int:
    from glonass import ecp5_jtag

    probe, ecp = segger_open(args, log)
    try:
        ecp.start()
        got = ecp.idcode()
        log(f"carrier_load: IDCODE 0x{got:08X} ({'LFE5U-25F, as expected' if got == BOARD.idcode else 'NOT the carrier FPGA'})"
            f"; status {ecp5_jtag.describe_status(ecp.status())}")
        if got != BOARD.idcode:
            return 3
        if not args.flash:
            return 0
        log("carrier_load: the flash is reached by erasing the FPGA's configuration first: the running design stops "
            "until the refresh at the end reloads it from the flash")
        fl = ecp.spi_flash(BOARD.idcode)
        jedec = fl.jedec_id()
        srs = [fl.status(r) for r in (ecp5_jtag.RDSR1, ecp5_jtag.RDSR2, ecp5_jtag.RDSR3)]
        blank = fl.read(0, 256).count(0xFF) == 256
        log(f"carrier_load: flash JEDEC ID {jedec >> 16:02X} {(jedec >> 8) & 0xFF:02X} {jedec & 0xFF:02X} "
            f"({BOARD.flash.part + ', as expected' if jedec == BOARD.flash.jedec_id else 'NOT the ' + BOARD.flash.part}); "
            f"status registers {' '.join(f'{s:02X}' for s in srs)}; first 256 B {'blank' if blank else 'programmed'}")
        segger_refresh(ecp, log)
        return 0 if jedec == BOARD.flash.jedec_id else 3
    finally:
        probe.close()


def segger_sram(args, log=print) -> int:
    from glonass import ecp5_jtag

    probe, ecp = segger_open(args, log)
    try:
        t0 = _dt.datetime.now()
        st = ecp.load_sram(Path(args.bit).read_bytes(), BOARD.idcode)
        dt = (_dt.datetime.now() - t0).total_seconds()
        log(f"carrier_load: SRAM loaded in {dt:.1f} s, status {ecp5_jtag.describe_status(st)}")
        return 0
    except ecp5_jtag.Ecp5Error as e:
        log(f"carrier_load: {e}")
        return 3
    finally:
        probe.close()


def segger_dump(args, log=print) -> int:
    r = BOARD.flash.region(args.region)
    probe, ecp = segger_open(args, log)
    try:
        log("carrier_load: reading the flash erases the FPGA's configuration first; the refresh at the end reloads it")
        fl = ecp.spi_flash(BOARD.idcode)
        data = fl.read(r.offset, r.size)
        Path(args.out).write_bytes(data)
        log(f"carrier_load: read 0x{r.offset:06X}-0x{r.offset + r.size:06X} ({args.region}) into {args.out}")
        segger_refresh(ecp, log)
        return 0
    finally:
        probe.close()


def segger_flash(record: dict, args, log=print) -> int:
    from glonass import ecp5_jtag

    order = list(record["regions"])
    if args.dry_run:
        for name in order:
            r = BOARD.flash.region(name)
            plan = ecp5_jtag.erase_plan(r.offset, record["regions"][name]["bytes"])
            log(f"(dry run) {name}: erase {len(plan)} sector(s) / block(s) from 0x{plan[0][1]:06X}, program, read back")
        log("(dry run) then refresh: the FPGA loads itself from the flash")
        return 0
    probe, ecp = segger_open(args, log)
    try:
        fl = ecp.spi_flash(BOARD.idcode)
        jedec = fl.jedec_id()
        if jedec != BOARD.flash.jedec_id:
            log(f"carrier_load: flash JEDEC ID 0x{jedec:06X}, expected 0x{BOARD.flash.jedec_id:06X} ({BOARD.flash.part}): "
                f"nothing written")
            return 3
        fl.check_writable()
        for name in order:
            r = BOARD.flash.region(name)
            data = Path(record["regions"][name]["file"]).read_bytes()
            got = fl.write(r.offset, data, limit=(r.offset, r.offset + r.size), what=name)
            log(f"carrier_load: {name}: {len(data)} B at 0x{r.offset:06X}: erased {got['erased'] // 1024} KiB, "
                f"{got['pages']} page(s) programmed ({got['skipped']} blank skipped) in {got['write_s']} s, "
                f"verified in {got['verify_s']} s")
        return 0 if segger_refresh(ecp, log) else 4  # written and verified, but the FPGA does not boot from it
    except (ecp5_jtag.Ecp5Error, ecp5_jtag.FlashError) as e:
        log(f"carrier_load: {e}: stopped (docs/CARRIER_BRINGUP.md, failure table)")
        return 3
    finally:
        probe.close()


def run(cmds: list[list[str]], dry_run: bool, log=print) -> int:
    for cmd in cmds:
        log("$ " + " ".join(f'"{c}"' if " " in c else c for c in cmd))
        if dry_run:
            continue
        r = subprocess.run(cmd, env=tool_env())
        if r.returncode != 0:
            log(f"carrier_load: openFPGALoader exited {r.returncode}: stopped (docs/CARRIER_BRINGUP.md, failure table)")
            return r.returncode
    return 0


def confirm(what: str, yes: bool) -> bool:
    if yes:
        return True
    try:
        return input(f"{what} -- go ahead? [y/N] ").strip().lower() in ("y", "yes")
    except EOFError:
        return False


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--cable", default="jlink", help="openFPGALoader cable: jlink (1366:0105) or jlink_base (1366:0101)")
    ap.add_argument("--freq", type=int, default=DEFAULT_FREQ, help="JTAG clock in Hz (default 2 MHz)")
    ap.add_argument("--dry-run", action="store_true", help="print the openFPGALoader commands, run nothing")
    ap.add_argument("--yes", action="store_true", help="no confirmation prompt before writing the flash")
    ap.add_argument("--backend", choices=("openfpgaloader", "segger"), default="openfpgaloader",
                    help="openfpgaloader (default) or segger: SEGGER's J-Link library, for J-Links that "
                         "openFPGALoader cannot open (USB 1366:1020 and other newer IDs)")
    ap.add_argument("--serial", type=int, help="with --backend segger: the J-Link's serial number, when more than "
                                               "one is plugged in")
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("detect", help="scan the JTAG chain (expect LFE5U-25F, IDCODE 0x41111043)")
    p.add_argument("--flash", action="store_true", help="also read the SPI flash's JEDEC ID (W25Q16RV: EF 40 15)")
    p = sub.add_parser("sram", help="configure the FPGA's SRAM with a .bit (lost at power-off / PROGRAMN)")
    p.add_argument("--bit", required=True)
    p = sub.add_parser("flash", help="write flash regions at the carrier map's offsets")
    p.add_argument("--soc", help="carrier SoC build directory (gateware/litex/soc.py --output-dir ...)")
    p.add_argument("--bit", help="the bitstream (default <soc>/gateware/glonass_soc.bit); alone: that region only")
    p.add_argument("--fw", help="the receiver firmware gnss.bin built against --soc (with its gnss.bin.soc sidecar)")
    p.add_argument("--scenario", help="a GLSC file for the scenario region (harness builds)")
    p.add_argument("--regions", help=f"comma-separated subset of {','.join(REGIONS)} (default: what the other "
                                     f"options name)")
    p = sub.add_parser("dump", help="read a flash region back into a file")
    p.add_argument("--region", required=True, choices=REGIONS)
    p.add_argument("--out", required=True)
    args = ap.parse_args(argv)

    base = base_cmd(args.cable, args.freq)
    segger = args.backend == "segger"
    if segger and args.dry_run and args.cmd != "flash":
        print(f"(dry run) --backend segger {args.cmd}: nothing sent")
        return 0
    if args.cmd == "detect":
        print(f"carrier_load: expect {BOARD.device}, IDCODE 0x{BOARD.idcode:08X} (J-Link VTref must read ~3.3 V)"
              + (f"; flash {BOARD.flash.part}, JEDEC 0x{BOARD.flash.jedec_id:06X}" if args.flash else ""))
        if segger:
            return segger_detect(args)
        return run([base + ["--detect"] + (["-f"] if args.flash else [])], args.dry_run)
    if args.cmd == "sram":
        probs = bitstream_problems(Path(args.bit))
        if probs:
            print("carrier_load: refusing to load " + str(args.bit) + ":\n  " + "\n  ".join(probs))
            return 2
        if segger:
            return segger_sram(args)
        return run([base + ["-m", str(Path(args.bit).resolve())]], args.dry_run)
    if args.cmd == "dump":
        if segger:
            return segger_dump(args)
        r = BOARD.flash.region(args.region)
        return run([base + ["--dump-flash", "-o", f"0x{r.offset:06X}", "--file-size", str(r.size),
                            str(Path(args.out).resolve())]], args.dry_run)
    if not (args.soc or args.bit):
        ap.error("flash needs --soc <build> and/or --bit <bitstream>")
    cmds, record, probs = plan_flash(args)
    if probs:
        print("carrier_load: refusing to write the flash:\n  " + "\n  ".join(probs))
        return 2
    print("carrier_load: carrier flash map (glonass/boards.py):")
    for name, info in record["regions"].items():
        print(f"  {info['offset']}  {name:<10} {info['bytes']:>8} B  {info['file']}")
    over = "SEGGER's J-Link library" if segger else args.cable
    if not args.dry_run and not confirm(f"write {len(cmds)} region(s) over {over}", args.yes):
        print("carrier_load: nothing written")
        return 1
    rc = segger_flash(record, args) if segger else run(cmds, args.dry_run)
    if rc == 0 and not args.dry_run and record.get("soc"):
        record["backend"] = args.backend
        record["time"] = _dt.datetime.now().isoformat(timespec="seconds")
        Path(record["soc"], FLASHED_JSON).write_text(json.dumps(record, indent=1), encoding="utf-8")
    return rc


if __name__ == "__main__":
    sys.exit(main())
