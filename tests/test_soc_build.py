"""glonass/soc_build.py: what a SoC build directory says about itself, and the checks made on it before anything
is programmed.

The build directories here are small fakes in a temporary folder: a csr.csv, a netlist with the carrier's one PLL and
a nextpnr log.  The FW-9 clock gate (gateware/build.py) that judges them is the real one.  The last two tests look at
the carrier images of this computer and skip when they have not been built.
"""

from __future__ import annotations

import json
import os
import re
import struct
import time
import zlib
from pathlib import Path

import pytest

from glonass import devpaths, soc_build

ROOT = Path(__file__).resolve().parents[1]
BUILD = devpaths.build_root()

IDENT = "GLONASS-L1 LiteX SoC on carrier live sram48k sdram mcu seed 3 2026-01-02 10:00:00"


# --------------------------------------------------------------------------------------- csr.csv
def _soc_dir(tmp_path: Path, ident: str = IDENT, extra: str = "") -> Path:
    d = tmp_path / "soc"
    d.mkdir(exist_ok=True)
    (d / "csr.csv").write_text(
        "csr_base,uart,0xf0001000,,\n"
        f"constant,config_identifier,{ident},,\n"
        "constant,config_cpu_has_interrupt,None,,\n"
        "constant,spiflash_phy_frequency,24000000,,\n"
        "memory_region,sram,0x10000000,49152,cached\n"
        "memory_region,spiflash,0x02000000,2097152,cached\n"
        "memory_region,main_ram,0x40000000,33554432,cached\n" + extra, encoding="utf-8")
    return d


def test_csr_csv_readers(tmp_path):
    d = _soc_dir(tmp_path)
    assert soc_build.memory_region(d, "spiflash") == (0x02000000, 2 << 20)
    assert soc_build.memory_region(d, "main_ram") == (0x40000000, 32 << 20)
    assert soc_build.memory_region(d, "uart") is None  # a csr_base row, not a memory region
    assert soc_build.soc_constant(d, "SPIFLASH_PHY_FREQUENCY") == "24000000"  # LiteX writes the names in lower case
    assert soc_build.soc_constant(d, "config_cpu_has_interrupt") == "None"  # a flag: defined, without a value
    assert soc_build.soc_constant(d, "glonass_xip") is None
    assert soc_build.soc_identifier(d) == IDENT


def test_csr_csv_readers_without_a_build(tmp_path):
    d = tmp_path / "nothing"
    assert soc_build.memory_region(d, "sram") is None
    assert soc_build.soc_constant(d, "config_identifier") is None and soc_build.soc_identifier(d) is None


def test_flash_layout_comes_from_the_build(tmp_path):
    """A build's own constants win; a csr.csv without them gets the memory map's layout."""
    assert soc_build.xip_layout(_soc_dir(tmp_path)) == {
        "bios_offset": 0x0C0000, "bios_max": 0x10000, "fw_offset": 0x0D0000, "fw_max": 0x40000}
    d = _soc_dir(tmp_path, extra="constant,glonass_xip_bios_offset,917504,,\nconstant,glonass_xip_fw_offset,0xF0000,,\n"
                                 "constant,glonass_xip_fw_max,131072,,\n")
    assert soc_build.xip_layout(d) == {
        "bios_offset": 0x0E0000, "bios_max": 0x10000, "fw_offset": 0x0F0000, "fw_max": 0x20000}


# -------------------------------------------------------------------------------------- firmware
def test_firmware_must_match_the_soc_build(tmp_path):
    """The CSR addresses move between SoC builds: a firmware goes only onto the build it was compiled against."""
    d = _soc_dir(tmp_path)
    fw = tmp_path / "gnss.bin"
    fw.write_bytes(bytes(64))
    side = tmp_path / "gnss.bin.soc"
    why = soc_build.check_firmware_matches_soc(fw, d)
    assert "gnss.bin.soc is missing" in why and str(d) in why  # and names the command's BUILD_DIR
    side.write_text("identifier=" + IDENT.replace("10:00:00", "09:59:59") + "\nbuild_dir=x\n", encoding="utf-8")
    why = soc_build.check_firmware_matches_soc(fw, d)
    assert "09:59:59" in why and "10:00:00" in why
    side.write_text(f"identifier={IDENT}\nxip=0\nengine=mcu\n", encoding="utf-8")
    assert soc_build.check_firmware_matches_soc(fw, d) is None
    assert soc_build.firmware_sidecar(fw) == {"identifier": IDENT, "xip": "0", "engine": "mcu"}
    assert "no config_identifier" in soc_build.check_firmware_matches_soc(fw, tmp_path / "not_a_soc")


def test_firmware_makefile_writes_the_sidecar():
    mk = (ROOT / "firmware" / "gnss" / "Makefile").read_text(encoding="utf-8")
    assert "$(OUT)/gnss.bin.soc" in mk and "CONFIG_IDENTIFIER" in mk
    for key in ("identifier=", "build_dir=", "xip=", "app=gnss", "harness=", "engine=", "uart_baud="):
        assert key in mk, key


def test_flash_image_is_length_crc_data():
    fw = bytes(range(256)) * 10
    img = soc_build.flash_image(fw, 0x40000)
    assert struct.unpack("<II", img[:8]) == (len(fw), zlib.crc32(fw)) and img[8:] == fw
    with pytest.raises(ValueError, match="does not fit"):
        soc_build.flash_image(fw, len(fw) + 7)


# ------------------------------------------------------------------------------------- bitstream
GOOD_LOG = ("Info:     Input frequency of PLL 'glonass_sys_pll' is constrained to 19.2 MHz\n"
            "Info: Max frequency for clock '$glbnet$sys_clk': 61.23 MHz (PASS at 48.00 MHz)\n"
            "Info: Max frequency for clock '$glbnet$clk96_clk': 104.10 MHz (PASS at 96.00 MHz)\n")


def _netlist(feedback_div: int = 6) -> str:
    """A yosys netlist with the carrier's sys PLL (glonass/boards.py): 19.2 MHz x 5 x ``feedback_div``.  6 is the
    real one (VCO 576, sys 48, clk96 96 MHz); 8 gives sys 64 MHz, whose 25th harmonic is 1600 MHz."""
    def b(n: int) -> str:
        return format(n, "032b")

    vco = 19.2 * 5 * feedback_div
    cell = {"type": "EHXPLLL", "connections": {},
            "parameters": {"CLKI_DIV": b(1), "CLKFB_DIV": b(5), "FEEDBK_PATH": "INT_OS3",
                           "CLKOP_ENABLE": "ENABLED", "CLKOP_DIV": b(12), "CLKOS_ENABLE": "ENABLED", "CLKOS_DIV": b(6),
                           "CLKOS3_ENABLE": "ENABLED", "CLKOS3_DIV": b(feedback_div)},
            "attributes": {"FREQUENCY_PIN_CLKI": "19.2", "FREQUENCY_PIN_CLKOP": f"{vco / 12:g}",
                           "FREQUENCY_PIN_CLKOS": f"{vco / 6:g}", "FREQUENCY_PIN_CLKOS3": f"{vco / feedback_div:g}"}}
    return json.dumps({"creator": "test", "modules": {"glonass_soc": {"cells": {"glonass_sys_pll": cell}}}})


class Build:
    """A finished build: csr.csv and headers, then the netlist, the nextpnr log and the bitstream, one second apart."""

    def __init__(self, tmp_path: Path, feedback_div: int = 6, log: str = GOOD_LOG):
        self.dir = _soc_dir(tmp_path)
        gw, gen = self.dir / "gateware", self.dir / "software" / "include" / "generated"
        gw.mkdir()
        gen.mkdir(parents=True)
        self.csr, self.soc_h = self.dir / "csr.csv", gen / "soc.h"
        self.netlist, self.log, self.bit = gw / "glonass_soc.json", gw / "build.log", gw / "glonass_soc.bit"
        self.soc_h.write_text(f'#define CONFIG_IDENTIFIER "{IDENT}"\n', encoding="utf-8")
        self.netlist.write_text(_netlist(feedback_div), encoding="utf-8")
        self.log.write_text(log, encoding="utf-8")
        self.bit.write_bytes(b"bitstream")
        self.t0 = time.time() - 1000
        for i, p in enumerate((self.csr, self.soc_h, self.netlist, self.log, self.bit)):
            self.at(p, i)

    def at(self, path: Path, seconds: float) -> None:
        os.utime(path, (self.t0 + seconds, self.t0 + seconds))

    def problems(self) -> list[str]:
        return soc_build.check_bitstream(self.bit)


def test_a_good_build_passes(tmp_path):
    assert Build(tmp_path).problems() == []


def test_a_build_that_breaks_the_clock_rule_is_refused(tmp_path, capsys):
    b = Build(tmp_path, feedback_div=8)
    probs = b.problems()
    assert len(probs) == 1 and "FW-9 gate FAILED" in probs[0] and str(b.dir) in probs[0]
    assert "1600.0000" in capsys.readouterr().out  # the gate names the harmonic


def test_a_build_without_a_log_is_refused(tmp_path):
    b = Build(tmp_path)
    b.log.unlink()
    assert "could not run (inputs missing)" in b.problems()[0]


def test_a_bitstream_older_than_its_netlist_is_refused(tmp_path):
    b = Build(tmp_path)
    b.at(b.bit, 1.5)  # the netlist was written at 2
    probs = b.problems()
    assert len(probs) == 1 and "older than the netlist" in probs[0] and str(b.bit) in probs[0]


def test_failed_timing_is_refused(tmp_path):
    b = Build(tmp_path, log=GOOD_LOG.replace("61.23 MHz (PASS", "41.23 MHz (FAIL"))
    probs = b.problems()
    assert len(probs) == 1 and "timing FAILED on ['$glbnet$sys_clk']" in probs[0]


def test_timing_is_judged_after_routing(tmp_path):
    """nextpnr reports each clock twice: an estimate after placement, the real figure after routing.  The last one
    counts, in both directions."""
    estimate = "Info: Max frequency for clock '$glbnet$clk96_clk': 88.00 MHz (FAIL at 96.00 MHz)\n"
    b = Build(tmp_path, log=estimate + GOOD_LOG)
    assert b.problems() == []
    b.log.write_text(GOOD_LOG + estimate, encoding="utf-8")
    b.at(b.log, 3)
    assert any("timing FAILED" in p for p in b.problems())


def test_a_log_older_than_the_netlist_is_not_this_builds_verdict(tmp_path, monkeypatch):
    """A rebuild by hand with LiteX's own script writes a new netlist and bitstream next to the old log that says
    PASS.  The clock gate already refuses that pair; check_bitstream checks it again itself."""
    b = Build(tmp_path)
    b.at(b.log, 1.5)
    assert "FW-9 gate could not run" in b.problems()[0]

    class Gate:  # a gate that would let it pass
        fw9_check_litex = staticmethod(lambda build_dir, board: 0)
        fw9_find_litex_inputs = staticmethod(lambda build_dir: (b.netlist, b.log))

    monkeypatch.setattr(soc_build, "_load", lambda name, path: Gate)
    probs = b.problems()
    assert len(probs) == 1 and "older than the netlist" in probs[0] and str(b.log) in probs[0]
    b.at(b.log, 3)
    assert b.problems() == []


@pytest.mark.parametrize("header", ["csr", "soc_h"])
def test_headers_newer_than_the_bitstream_are_refused(tmp_path, header):
    """soc.py --build --no-compile-gateware writes new headers and keeps the old bitstream: a firmware built against
    them would drive a bitstream with another register map."""
    b = Build(tmp_path)
    path = getattr(b, header)
    b.at(path, 10)
    probs = b.problems()
    assert len(probs) == 1 and f"older than {path}" in probs[0] and "headers were regenerated" in probs[0]


# ---------------------------------------------------------------------- this computer's own builds
#: firmware folder -> (SoC folder, firmware executes from the flash, virtual front end, position engine)
IMAGES = {
    "carrier_gnss_live48_sdram_mcu": ("carrier_live48_sdram_mcu", False, False, "mcu"),
    "carrier_gnss_live48_sdram": ("carrier_live48_sdram", False, False, "local"),
    "carrier_gnss_live48": ("carrier_live48", True, False, "local"),
    "carrier_gnss_harness48_sdram": ("carrier_harness48_sdram", False, True, "local"),
}


@pytest.mark.parametrize("name", IMAGES)
def test_built_images_belong_to_their_soc_builds(name):
    soc, xip, harness, engine = IMAGES[name]
    fw, d = BUILD / name / "gnss.bin", BUILD / soc
    if not fw.exists() or not (d / "csr.csv").exists():
        pytest.skip(f"{name} / {soc} not built")
    assert soc_build.check_firmware_matches_soc(fw, d) is None
    side = soc_build.firmware_sidecar(fw)
    assert side["app"] == "gnss" and side["engine"] == engine
    assert side["xip"] == str(int(xip)) == soc_build.soc_constant(d, "glonass_xip")
    assert side["harness"] == str(int(harness)) and harness == (int(soc_build.soc_constant(d, "glonass_vfe_channels")) > 0)
    assert len(soc_build.flash_image(fw.read_bytes(), soc_build.xip_layout(d)["fw_max"])) == fw.stat().st_size + 8


@pytest.mark.parametrize("soc", sorted({s for s, _xip, harness, _engine in IMAGES.values() if not harness}))
def test_built_bitstreams_pass(soc):
    """Without the harness image: it fills the FPGA and has no bitstream, only the SoC model runs it."""
    bit = BUILD / soc / "gateware" / "glonass_soc.bit"
    if not bit.exists():
        pytest.skip(f"{soc}: bitstream not built")
    assert soc_build.check_bitstream(bit) == []
    assert re.search(r"seed \d+", soc_build.soc_identifier(BUILD / soc))  # the identifier names this one build
