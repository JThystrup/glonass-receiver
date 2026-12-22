"""The board profiles (glonass/boards.py): flash map, clocks and pins, checked against the rest of the repository.
No toolchain needed; the built-image checks run on whatever <build-root> holds.

* every flash region lies inside its part, on 64 KiB blocks, below the 3-byte-address limit, and no two regions
  overlap; the map is memmap.py's, glonass/scenario.py's and gnss_cfg.h's
* the images in <build-root> fit their regions: bitstreams, BIOSes and receiver firmware of every SoC build,
  classified by board (boards.build_board)
* FW-9 for every clock: gateware/build.py's own verdicts (clock rule for the clocks that run, flash rule for the SPI
  flash clocks)
* pins: every ball a profile names against the board's .lpf, and the clock inputs against the Lattice pinout
"""

from __future__ import annotations

import csv
import importlib.util
import re
import sys
from fractions import Fraction
from pathlib import Path

import pytest

from glonass import boards, devpaths

REPO = Path(__file__).resolve().parents[1]
LITEX_DIR = REPO / "gateware" / "litex"
BUILD = devpaths.build_root()
PINOUT = REPO / "hardware" / "lib" / "FPGA-SC-02033-2-0-ECP5U-25-Pinout.csv"
ALL = sorted(boards.BOARDS)


def _load(name: str, path: Path):
    if str(LITEX_DIR) not in sys.path:
        sys.path.insert(0, str(LITEX_DIR))
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope="module")
def build():
    return _load("glonass_gateware_build_boards", REPO / "gateware" / "build.py")


@pytest.fixture(scope="module")
def memmap():
    return _load("memmap", LITEX_DIR / "memmap.py")


def _lpf(board) -> dict[str, str]:
    text = (REPO / board.lpf).read_text(encoding="utf-8")
    return dict(re.findall(r'^LOCATE\s+COMP\s+"([^"]+)"\s+SITE\s+"([^"]+)"\s*;', text, re.M))


# ------------------------------------------------------------------------------------------- profiles
@pytest.mark.parametrize("name", ALL)
def test_profile_is_consistent(name):
    b = boards.get(name)
    assert boards.check(b) == []
    assert b.device == "LFE5U-25F-6BG256C" and b.idcode == 0x41111043
    assert b.name == name and boards.get(name) is b


def test_unknown_board_is_refused():
    with pytest.raises(KeyError, match="unknown board"):
        boards.get("nexys")
    assert boards.get() is boards.CARRIER  # the default everywhere


@pytest.mark.parametrize("name", ALL)
def test_pll_plan_gives_48_and_96_mhz(name):
    b = boards.get(name)
    assert b.sys_pll.role_hz("sys") == [48_000_000]
    assert {f for p in b.plls for f in p.role_hz("clk96")} == {96_000_000}
    for p in b.plls:
        assert 400e6 <= p.vco_hz < 800e6 and p.pfd_hz >= Fraction(3_125_000)
        assert all(p.hz(o.pin, o.role) == p.vco_hz / o.div for o in p.outputs)


def test_carrier_clock_plan_is_one_pll_from_clkout():
    """The carrier's only clock is CLKOUT_19M2 -> one EHXPLLL, VCO 576 (pll_96.v's plan)."""
    p = boards.CARRIER.sys_pll
    assert [x.name for x in boards.CARRIER.plls] == ["glonass_sys_pll"]
    assert (p.ref, p.ref_hz, p.clki_div, p.clkfb_div, p.feedback) == ("clkout_19m2", 19_200_000, 1, 5, "INT_OS3")
    assert p.vco_hz == 576_000_000
    assert [(o.pin, o.div, o.role) for o in p.outputs] == [
        ("CLKOP", 12, "sys"), ("CLKOS", 6, "clk96"), ("CLKOS2", 8, "flash"), ("CLKOS2", 12, "sys_ps"),
        ("CLKOS3", 6, "feedback")]
    # CLKOS2 has two build-time roles: the --xip-flash-36mhz PHY clock (SCK 36 MHz) or the SDRAM clock
    assert p.hz("CLKOS2", "flash") == 72_000_000 and p.hz("CLKOS2", "sys_ps") == 48_000_000
    with pytest.raises(KeyError, match="two roles"):
        p.hz("CLKOS2")
    assert {c.port for c in boards.CARRIER.ref_clocks} == {"clkout_19m2", "ft_clk60"}  # no oscillator on the board


def test_carrier_sdram_profile():
    """FW-12: the W9825G6KB-6 as the 32 MiB main RAM (soc.py --main-ram sdram) with its clock on CLKOS2 at
    48 MHz -- CLKOS2's other role, the 72 MHz of the XIP 36 MHz option, is never in the same build -- at
    90 degrees by default (cores/sdram.py)."""
    import dataclasses

    c = boards.CARRIER
    assert "sdram" in c.main_ram and (c.sdram.part, c.sdram.size, c.sdram.width) == ("W9825G6KB-6", 32 << 20, 16)
    assert c.sdram.phase_deg == 90.0
    assert c.sys_pll.role_hz("sys_ps") == [48_000_000] and c.sys_pll.role_out("sys_ps").pin == "CLKOS2"
    # two roles on one pin only for build-time alternatives, never for a clock every build needs
    p = c.sys_pll
    bad = dataclasses.replace(p, outputs=p.outputs + (boards.PllOut("CLKOP", 6, "clk96"),))
    assert any("CLKOP listed with roles" in s for s in boards.check(dataclasses.replace(c, plls=(bad,))))
    no_ps = dataclasses.replace(p, outputs=tuple(o for o in p.outputs if o.role != "sys_ps"))
    assert any("sys_ps" in s for s in boards.check(dataclasses.replace(c, plls=(no_ps,))))


def test_memmap_constants_are_the_default_boards(memmap):
    """memmap.py asserts this at import; spelled out here so a failure names the field."""
    b = boards.CARRIER
    assert memmap.xip_layout() == memmap.xip_layout("carrier") == {
        "bios_offset": memmap.XIP_BIOS_OFFSET, "bios_max": memmap.XIP_BIOS_MAX,
        "fw_offset": memmap.XIP_FW_OFFSET, "fw_max": memmap.XIP_FW_MAX}
    assert (b.flash.size, b.flash.erase_block) == (memmap.FLASH_SIZE, memmap.FLASH_ERASE_BLOCK)
    assert b.flash.xip_clk_hz == memmap.XIP_SPIFLASH_CLK_HZ and b.flash.loader_clk_hz == memmap.SPIFLASH_CLK_HZ
    assert b.host_link.baud == memmap.UART_BAUD and b.sdram.size == memmap.MAIN_RAM_SIZE
    assert b.sys_pll.role_hz("sys") == [memmap.SYS_CLK_HZ] and b.sys_pll.role_hz("clk96") == [memmap.CORR_CLK_HZ]


def test_scenario_region_is_the_firmware_and_tool_one():
    from glonass import scenario as S

    r = boards.CARRIER.flash.region("scenario")
    assert (r.offset, r.end) == (S.SCENARIO_FLASH_OFFSET, S.SCENARIO_FLASH_END)
    cfg = (REPO / "firmware" / "gnss" / "gnss_cfg.h").read_text(encoding="utf-8")
    off = int(re.search(r"#define GNSS_SCENARIO_FLASH_OFFSET (0x[0-9A-Fa-f]+)u", cfg).group(1), 16)
    kib = int(re.search(r"#define GNSS_SCENARIO_MAX_BYTES \((\d+)u \* 1024u\)", cfg).group(1))
    assert off == r.offset and kib << 10 == r.size


# ----------------------------------------------------------------------------------------- flash maps
@pytest.mark.parametrize("name", ALL)
def test_flash_regions_fit_the_part_and_do_not_overlap(name):
    f = boards.get(name).flash
    regs = sorted(f.regions, key=lambda r: r.offset)
    assert regs[0].name == "bitstream" and regs[0].offset == 0  # the ECP5 boots from offset 0
    for r in regs:
        assert r.size > 0 and r.offset % f.erase_block == 0 and r.size % f.erase_block == 0, r
        assert r.end <= f.size and r.end <= f.addr_limit, r
    for a, b in zip(regs, regs[1:]):
        assert a.end <= b.offset, (a, b)
    assert {"bitstream", "bios", "firmware"} <= {r.name for r in regs}


def test_carrier_flash_map():
    """2 MiB W25Q16RV (FW-14: x1 / x2 only): bitstream 768 KiB, BIOS 64 KiB, firmware 256 KiB, the rest a
    scenario region big enough for the harness scenarios."""
    f = boards.CARRIER.flash
    assert (f.part, f.jedec_id, f.size) == ("W25Q16RV", 0xEF4015, 2 << 20)
    assert f.read_modes == ("1x", "2x") and f.xip_mode == "2x" and len(f.dq) == 2  # IO2 / IO3 not wired
    assert [(r.name, r.offset, r.size) for r in f.regions] == [
        ("bitstream", 0x000000, 0x0C0000), ("bios", 0x0C0000, 0x010000), ("firmware", 0x0D0000, 0x040000),
        ("scenario", 0x110000, 0x0F0000)]
    assert f.region("scenario").end == f.size  # nothing left unused
    # an uncompressed LFE5U-25 bitstream with every EBR initialised (56 x ~2.4 KB on 582,369 B)
    assert f.region("bitstream").size >= 582_369 + 56 * 2_400


def _sizes(path: Path) -> int | None:
    return path.stat().st_size if path.is_file() else None


def _soc_builds():
    out = {}
    if BUILD.is_dir():
        for d in sorted(BUILD.iterdir()):
            if (d / "csr.csv").is_file():
                out.setdefault(boards.build_board(d), []).append(d)
    return out


@pytest.mark.parametrize("name", ALL)
def test_built_images_fit_their_regions(name):
    """Every SoC build of this board in <build-root>: its bitstream fits the bitstream region; an XIP
    build's BIOS fits the BIOS region and its flash map (csr.csv) is the profile's; every receiver
    firmware built against it (gnss.bin + sidecar) fits the firmware slot."""
    builds = _soc_builds().get(name, [])
    if not builds:
        pytest.skip(f"{name} SoC not built in {BUILD}")
    f = boards.get(name).flash
    checked = 0
    for d in builds:
        bit = _sizes(d / "gateware" / "glonass_soc.bit")
        if bit is not None:
            assert bit <= f.region("bitstream").size, (d, bit)
            checked += 1
        consts = {r[1]: r[2] for r in csv.reader((d / "csr.csv").open(encoding="utf-8")) if r and r[0] == "constant"}
        if "glonass_xip_bios_offset" in consts:
            assert int(consts["glonass_xip_bios_offset"], 0) == f.region("bios").offset, d
            assert int(consts["glonass_xip_fw_offset"], 0) == f.region("firmware").offset, d
            bios = _sizes(d / "software" / "bios" / "bios.bin")
            if bios is not None:
                assert bios <= f.region("bios").size, (d, bios)
    for side in BUILD.glob("**/gnss.bin.soc"):
        info = dict(l.split("=", 1) for l in side.read_text(encoding="utf-8").splitlines() if "=" in l)
        build_dir = Path(info.get("build_dir", ""))
        if build_dir.is_dir() and boards.build_board(build_dir) == name:
            n = side.with_suffix("").stat().st_size
            assert n + 8 <= f.region("firmware").size, (side, n)
            checked += 1
    assert checked, f"{name}: SoC builds without bitstreams or firmware"


# ------------------------------------------------------------------------------------------------ FW-9
@pytest.mark.parametrize("name", ALL)
def test_fw9_holds_for_every_clock(name, build):
    b = boards.get(name)
    kinds = {k for _, _, k in b.clocks()}
    assert kinds == {"run", "flash", "config"}
    for where, mhz, kind in b.clocks():
        if kind == "run":
            assert build.fw9_verdict(mhz, where, name) is None, (where, float(mhz))
            assert mhz not in (100, 800), where
        elif kind == "flash":
            assert build.fw9_check_flash_clock(int(mhz * 1_000_000), name, where) == [], (where, float(mhz))
    # a common oscillator that would jam the receiver: x64 = 1600.0 MHz
    assert build.fw9_verdict(Fraction(25), "a 25 MHz oscillator", name) is not None


def test_carrier_configuration_clock_and_sysconfig(build):
    """MCCLK 38.8 MHz (0.12 s instead of 1.94 s to load) -- a valid ECP5 rate, no harmonic in the window, under the
    W25Q16RV's 66 MHz 03h read -- and bank 8 at 3.3 V; never quad."""
    c = boards.CARRIER
    assert c.sysconfig == "CONFIG_IOVOLTAGE=3.3 MCCLK_FREQ=38.8"
    assert Fraction(c.mcclk_hz, 10**6) == Fraction(c.sysconfig.split("MCCLK_FREQ=")[1])
    assert Fraction(c.mcclk_hz, 10**6) in {Fraction(x) for x in ("2.4", "4.8", "9.7", "19.4", "38.8", "62.0")}
    assert build.fw9_harmonics(Fraction(c.mcclk_hz, 10**6)) == []
    assert "QUAD" not in c.sysconfig.upper() and "SPI" not in c.sysconfig.upper()
    # nothing in the build flow asks ecppack for a quad read
    assert "--spimode" not in (REPO / "gateware" / "build.py").read_text(encoding="utf-8").split("def run_ecppack")[1][:2500]


# ----------------------------------------------------------------------------------------------- pins
@pytest.mark.parametrize("name", ALL)
def test_pins_agree_with_the_lpf(name):
    b = boards.get(name)
    lpf = _lpf(b)
    pins = [(c.port, c.ball) for c in b.ref_clocks] + [(l.port, l.ball) for l in b.leds]
    pins += [(p.port, p.ball) for p in (b.reset, *b.test_points) if p.lpf]
    pins += [(p.port, p.ball) for h in b.host_links for p in (h.tx, h.rx, *h.extra) if p.lpf]
    for port, ball in pins:
        assert lpf.get(port) == ball, (name, port, ball, lpf.get(port))
    assert len(dict(pins)) == len(set(pins))  # no port named with two different balls


def test_carrier_specific_balls():
    c = boards.CARRIER
    lpf = _lpf(c)
    assert lpf["mcu_clk_19m2"] == "A3"  # FW-8 HSE output (DRIVE=4 SLEWRATE=SLOW in the .lpf)
    assert (c.host_link.tx.ball, c.host_link.rx.ball) == ("D5", "E5") and c.host_link.usb is None
    assert c.host_link.baud == 115_200  # what a USB-UART dongle and the receiver firmware use
    assert c.reset.port == "btn_n" and c.reset.ball == "C5"
    assert [(l.ball, l.csr_bit, l.active_high, l.measured) for l in c.leds] == [("B5", 1, True, True)]
    assert "R30" in c.leds[0].note and "DS1" in c.leds[0].note  # the evidence for the polarity


def test_carrier_host_links():
    """The test-point UART is the default (it needs no STM32 firmware); the STM32 SPI link (docs/MCU_LINK.md) is
    soc.py --host-link mcu_spi, and what the PC then sees is the STM32's USB port."""
    c = boards.CARRIER
    assert [h.kind for h in c.host_links] == ["uart", "mcu_spi"] and c.host_link_of(None) is c.host_link
    m = c.host_link_of("mcu_spi")
    assert (m.tx.ball, m.rx.ball, [p.ball for p in m.extra]) == ("B3", "A4", ["D4", "E4"])
    assert "HW-5" in m.note and "MCU_LINK" in m.note
    assert c.host_link.usb is None and m.usb == (0x1209, 0x0001)  # any USB-UART dongle; firmware/stm32's own IDs
    with pytest.raises(KeyError, match="no host link"):
        c.host_link_of("ft245")


def test_clock_inputs_are_primary_clock_pads():
    """nextpnr does not check that a clock enters on a PCLK pad; the Lattice pinout tells."""
    rows = {}
    with PINOUT.open(newline="", encoding="utf-8", errors="replace") as fh:
        header = None
        for row in csv.reader(fh):
            if not row or row[0].startswith("#"):
                continue
            if header is None:
                header = row if row[0] == "PAD" else None
                continue
            rec = dict(zip(header, row))
            rows[rec.get("CABGA256", "").strip()] = rec.get("Dual Function", "")
    for name in ALL:
        for c in boards.get(name).ref_clocks:
            assert "PCLK" in rows[c.ball] or "GPLL" in rows[c.ball], (name, c.port, c.ball, rows[c.ball])


def test_pps_balls():
    """The PPS output's ball (cores/pps.py, soc.py --pps-pin): TP6 (D5), only with --host-link mcu_spi, because TP6 is
    the test-point UART's TX otherwise.  LVCMOS33, 8 mA, slow slew, no pull."""
    c = boards.CARRIER
    assert [(p.pin.ball, p.pin.port, p.host_link) for p in c.pps] == [("D5", "fpga_tp1", "mcu_spi")]
    assert (c.pps[0].drive_ma, c.pps[0].slew) == (8, "SLOW") and c.pps[0].gnd
    assert c.pps_pin(None) is None and c.pps_pin(None, "mcu_spi") is c.pps[0]
    assert c.pps_pin("d5", "mcu_spi") is c.pps[0] and c.pps_pin("none", "mcu_spi") is None
    assert c.pps[0].pin.ball == c.host_link.tx.ball  # why it needs the STM32 link
    with pytest.raises(ValueError, match="free only with --host-link mcu_spi"):
        c.pps_pin("D5")
    with pytest.raises(KeyError, match="no PPS ball"):
        c.pps_pin("A1", "mcu_spi")
    assert _lpf(c)["fpga_tp1"] == "D5"
    # the profile check refuses a PPS ball that is also a ball of the link it would be used with
    bad = boards.Board(**{**c.__dict__, "pps": (boards.PpsPin(boards.Pin("mcu_spi_sck", "E4"), "GND", "mcu_spi"),)})
    assert any("PPS ball E4" in x for x in boards.check(bad))


# --------------------------------------------------------------------------------- build identification
def test_build_board_and_bitstream_board(tmp_path):
    soc = tmp_path / "soc_x"
    (soc / "gateware").mkdir(parents=True)
    (soc / "csr.csv").write_text("constant,config_cpu_nop,nop,,\n", encoding="utf-8")
    bit = soc / "gateware" / "glonass_soc.bit"
    bit.write_bytes(b"\xff")
    assert boards.build_board(soc) is None and boards.bitstream_board(bit) is None  # a build that names no board
    (soc / "csr.csv").write_text("constant,glonass_board,carrier,,\n", encoding="utf-8")
    assert boards.build_board(soc) == boards.bitstream_board(bit) == "carrier"
    selftest = tmp_path / "carrier_selftest"  # no CPU, so no CSR map: board.txt says it
    (selftest / "gateware").mkdir(parents=True)
    (selftest / "board.txt").write_text("carrier\n", encoding="utf-8")
    assert boards.bitstream_board(selftest / "gateware" / "carrier_selftest.bit") == "carrier"
    assert boards.bitstream_board(tmp_path / "elsewhere" / "x.bit") is None
