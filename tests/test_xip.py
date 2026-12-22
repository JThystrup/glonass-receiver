"""The SoC that runs its firmware from the SPI flash (gateware/litex/soc.py --main-ram xip): the flash map, the
image format, the FW-9 rule for the flash clock, the linker script and the simulated flash path.

No board and no FPGA toolchain.  The Migen simulation runs when the LiteX venv is installed, the checks of built
files when <build-root> has them.  The SDRAM image has the same flash map, flash clock and BIOS in the flash; what
is only its own is in tests/test_carrier_soc.py.
"""

from __future__ import annotations

import importlib.util
import math
import re
import struct
import subprocess
import sys
import zlib
from fractions import Fraction
from pathlib import Path

import pytest

from glonass import boards, devpaths

REPO = Path(__file__).resolve().parents[1]
LITEX_DIR = REPO / "gateware" / "litex"
GNSS = REPO / "firmware" / "gnss"
LITEX_PY = devpaths.litex_python()
BUILD = devpaths.build_root()


def _load(name: str, path: Path):
    if str(LITEX_DIR) not in sys.path:
        sys.path.insert(0, str(LITEX_DIR))
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope="module")
def memmap():
    return _load("memmap", LITEX_DIR / "memmap.py")


@pytest.fixture(scope="module")
def build():
    return _load("glonass_gateware_build_xiptest", REPO / "gateware" / "build.py")


# ------------------------------------------------------------------------------------ memory map
def test_flash_map(memmap):
    """The BIOS and firmware slots: whole 64 KiB erase blocks behind the bitstream, disjoint, inside the 2 MiB."""
    assert memmap.FLASH_SIZE == 2 << 20 and memmap.SPIFLASH_BASE == 0x0200_0000
    slots = [(memmap.XIP_BIOS_OFFSET, memmap.XIP_BIOS_MAX), (memmap.XIP_FW_OFFSET, memmap.XIP_FW_MAX)]
    assert slots == [(0x0C_0000, 64 << 10), (0x0D_0000, 256 << 10)]
    end = boards.CARRIER.flash.region("bitstream").end
    for off, size in slots:
        assert off % memmap.FLASH_ERASE_BLOCK == 0 and size % memmap.FLASH_ERASE_BLOCK == 0, hex(off)
        assert off >= end, (hex(off), hex(end))
        end = off + size
    assert end <= memmap.FLASH_SIZE


def test_flash_image_format(memmap):
    """What the BIOS checks before it starts an image: <u32 length><u32 CRC-32><image>, inside the slot."""
    fw = bytes(range(256)) * 10
    img = memmap.flash_image(fw)
    ln, crc = struct.unpack("<II", img[:8])
    assert ln == len(fw) and crc == zlib.crc32(fw) and img[8:] == fw
    assert len(memmap.flash_image(b"x" * (memmap.XIP_FW_MAX - 8))) == memmap.XIP_FW_MAX  # fills the slot exactly
    for size in (31, memmap.XIP_FW_MAX - 7):  # the BIOS rejects a length below 32
        with pytest.raises(ValueError, match="does not fit the flash slot"):
            memmap.flash_image(b"x" * size)
    with pytest.raises(ValueError, match="does not fit the flash slot"):
        memmap.flash_image(fw, slot_max=len(fw) + 7)


def test_occupied_span_is_the_glonass_plan(memmap):
    assert memmap.OCCUPIED_LO_HZ == 1602_000_000 - 7 * 562_500 - 511_000 == 1_597_551_500
    assert memmap.OCCUPIED_HI_HZ == 1602_000_000 + 6 * 562_500 + 511_000 == 1_605_886_000


# ------------------------------------------------------------------------------- FW-9 flash clock
def test_flash_clock_table_picks_24_mhz(memmap):
    rows = {r["div"]: r for r in memmap.fw9_flash_clock_table()}
    assert memmap.XIP_SPIFLASH_DIV == 2 and memmap.XIP_SPIFLASH_CLK_HZ == 24_000_000
    r24, r12 = rows[2], rows[4]
    assert [h["n"] for h in r24["harmonics"]] == [67] and r24["harmonics"][0]["mhz"] == 1608.0
    assert r24["misses_occupied"] and math.isclose(r24["min_clear_mhz"], 2.114, abs_tol=1e-9)
    assert [h["n"] for h in r12["harmonics"]] == [133, 134] and r12["misses_occupied"]
    assert math.isclose(r12["min_clear_mhz"], 1.5515, abs_tol=1e-9)
    # every slower clock the litespi divider can make lands a harmonic inside the channels
    for d, r in rows.items():
        if d >= 6:
            assert not r["misses_occupied"], d
    # per-refill in-window energy: 24 MHz (1 line, +6 dB) == 12 MHz (2 lines, 0 dB)
    assert math.isclose(r24["avg_power_db"], r12["avg_power_db"], abs_tol=1e-9)
    assert math.isclose(r24["line_power_db"] - r12["line_power_db"], 20 * math.log10(2), abs_tol=1e-9)


def test_rom_bios_flash_clock_runs_at_boot_only(memmap):
    """The self-test SoC with its BIOS in block RAM (--main-ram bram) reads the flash at 12 MHz, which has in-window
    harmonics as every clock below 19.2 MHz does.  memmap.py says when it runs, and every variant with a flash core
    tells the BIOS not to re-tune the divider."""
    assert memmap.SPIFLASH_CLK_HZ == memmap.SYS_CLK_HZ // memmap.SPIFLASH_DIV == 12_000_000
    k = round(1602e6 / memmap.SPIFLASH_CLK_HZ)
    assert 1592.4e6 <= k * memmap.SPIFLASH_CLK_HZ <= 1611.6e6  # the harmonic is there, hence the note
    src = (LITEX_DIR / "memmap.py").read_text(encoding="utf-8")
    assert "It toggles only while the BIOS reads the flash at boot" in src and "spiflash_memspeed" in src
    soc = (LITEX_DIR / "soc.py").read_text(encoding="utf-8")
    assert soc.count("self.add_spi_flash(") == soc.count('self.add_constant("SPIFLASH_SKIP_FREQ_INIT")') == 2


def test_fw9_flash_allowlist(build):
    assert build.fw9_check_flash_clock(24_000_000, "carrier") == []
    assert build.fw9_check_flash_clock(12_000_000, "carrier") == []
    # a flash clock is accepted per board, with its reason in the entry
    names, why = build.FW9_FLASH_CLOCKS[Fraction(24)]
    assert names == ("carrier",) and all(s in why for s in ("XIP", "1-1-2", "1608.0"))
    assert any("only for board" in p for p in build.fw9_check_flash_clock(24_000_000, "some_other_board"))
    # 8 MHz: x200 = 1600.0 MHz is in the channels, and not allowlisted
    p8 = build.fw9_check_flash_clock(8_000_000, "carrier")
    assert any("not in gateware/build.py FW9_FLASH_CLOCKS" in p for p in p8)
    assert any("1600.000" in p for p in p8)
    assert build.fw9_check_flash_clock(100_000_000, "carrier")  # forbidden outright
    assert build.fw9_check_flash_clock(48_000_000, "carrier") == []  # no in-window harmonic
    assert build.FW9_OCCUPIED_LO_MHZ == Fraction("1597.5515") and build.FW9_OCCUPIED_HI_MHZ == Fraction("1605.886")


def test_fw9_check_reads_the_clocks_from_csr_csv(build, tmp_path):
    csv = tmp_path / "csr.csv"
    csv.write_text("constant,spiflash_phy_frequency,24000000,,\nconstant,glonass_xip,1,,\n")
    assert build.fw9_check_litex_flash(tmp_path, "carrier") == []
    assert "XIP" in build.fw9_flash_summary(tmp_path)[0]
    csv.write_text("constant,spiflash_phy_frequency,6000000,,\n")
    assert build.fw9_check_litex_flash(tmp_path, "carrier")
    csv.write_text("constant,config_cpu_nop,nop,,\n")  # no flash core
    assert build.fw9_check_litex_flash(tmp_path, "carrier") == []
    csv.write_text("constant,glonass_mcu_spi_sck_hz,4000000,,\n")  # the STM32 link's SCK, by the same rule
    assert any("MCU link SCK" in p for p in build.fw9_check_litex_flash(tmp_path, "carrier"))
    empty = tmp_path / "e1" / "e2"
    empty.mkdir(parents=True)
    assert build.fw9_check_litex_flash(empty, "carrier") == []  # netlist-only dir: no flash info


def test_soc_gate_includes_the_flash_clock():
    text = (LITEX_DIR / "soc.py").read_text(encoding="utf-8")
    assert "probs += build.fw9_check_litex_flash(gw.parent" in text  # before ecppack
    assert 'out["fw9_problems"] += build.fw9_check_litex_flash' in text  # and in the report


# ---------------------------------------------------------------------------------- soc.py (text)
def test_soc_xip_definition():
    text = (LITEX_DIR / "soc.py").read_text(encoding="utf-8")
    assert 'ap.add_argument("--main-ram", default="xip"' in text
    assert 'def make_soc(main_ram: str = "xip"' in text
    # no integrated ROM: the BIOS executes from the flash, in the XIP SoC and in the SDRAM SoC
    assert "integrated_rom_size=0 if flash_bios else rom_size" in text
    assert 'flash_bios = xip or main_ram == "sdram"' in text
    # memory-mapped 1-1-2 reads (FW-14); a CSR master beside them only where the CPU does not run from the flash
    assert "Codes.READ_1_1_2" in text and "with_master=flash_master" in text
    assert 'flash_master = main_ram == "sdram" and not vfe_channels' in text
    assert 'self.constants.pop("SPIFLASH_MODULE_QUAD_CAPABLE", None)' in text
    assert 'self.add_constant("SPIFLASH_SKIP_FREQ_INIT")  # never re-tune' in text
    assert '"spiflash": memmap.SPIFLASH_BASE' in text


def test_built_xip_soc(memmap):
    d = BUILD / "carrier_live48"
    csv = d / "csr.csv"
    if not csv.exists():
        pytest.skip(f"XIP SoC carrier_live48 not built in {BUILD}")
    t = csv.read_text()
    rom = memmap.SPIFLASH_BASE + memmap.XIP_BIOS_OFFSET
    assert f"memory_region,rom,0x{rom:08x},{memmap.XIP_BIOS_MAX}" in t
    assert "memory_region,main_ram" not in t
    assert f"constant,config_cpu_reset_addr,{rom}" in t  # the CPU starts in the BIOS
    assert "constant,spiflash_phy_frequency,24000000" in t
    assert "constant,glonass_spiflash_dual,1" in t and "constant,glonass_spiflash_quad,0" in t
    assert "spiflash_master" not in t  # no CSR master: it would take the flash away from the running CPU
    ld = (d / "software" / "include" / "generated" / "glonass_xip.ld").read_text()
    assert f"ORIGIN = 0x{memmap.SPIFLASH_BASE + memmap.XIP_FW_OFFSET + 8:08x}" in ld


# ------------------------------------------------------------------------------------- firmware
def test_xip_linker_script():
    ld = (GNSS / "linker.ld").read_text(encoding="utf-8")
    assert "INCLUDE generated/glonass_xip.ld" in ld
    assert ".text ORIGIN(xipflash) :" in ld  # an aligned input section must not move _start
    assert "} > sram AT > xipflash" in ld and "*(.ramtext .ramtext.*)" in ld
    assert "ASSERT(_ftext == ORIGIN(xipflash)" in ld
    mk = (GNSS / "Makefile").read_text(encoding="utf-8")
    assert "glonass_sdram.ld),linker_sdram.ld,linker.ld)" in mk and 'echo "xip=$(XIP)"' in mk
    # the interrupt path's code goes to block RAM; the start-up code flushes the I-cache after copying it there
    cfg = (GNSS / "gnss_cfg.h").read_text(encoding="utf-8")
    assert '#define GNSS_ISR_TEXT __attribute__((section(".ramtext.gnss_isr"), noinline))' in cfg
    crt0 = (GNSS / "crt0.S").read_text(encoding="utf-8")
    assert re.search(r"\.word 0x100F\s+/\* fence\.i", crt0)


def test_built_xip_firmware(memmap):
    d = BUILD / "carrier_gnss_live48"
    side = d / "gnss.bin.soc"
    if not side.exists():
        pytest.skip(f"XIP firmware carrier_gnss_live48 not built in {BUILD}")
    assert "xip=1" in side.read_text()
    m = re.search(r"^\.text\s+0x([0-9a-f]+)", (d / "gnss.elf.map").read_text(), re.M)
    assert m and int(m.group(1), 16) == memmap.SPIFLASH_BASE + memmap.XIP_FW_OFFSET + 8  # behind the image's header


# ------------------------------------------------------------------------------- simulation
@pytest.mark.skipif(not LITEX_PY.exists(), reason="LiteX venv not installed (LITEX_ENV)")
def test_sim_xip_flash():
    """litespi PHY + mmap + a pin-level flash model: 1-1-2 bursts, one command per cache line, the clock idle between
    refills (FW-9: burst-gated), no DQ contention.  The refill costs what the SoC simulator charges a cache miss."""
    r = subprocess.run([str(LITEX_PY), str(LITEX_DIR / "sim_xip_flash.py")], capture_output=True, text=True,
                       timeout=900)
    out = r.stdout + r.stderr
    assert r.returncode == 0 and "sim_xip_flash: PASS" in out, out[-3000:]
    m = re.search(r"sys/2 = 24 MHz: 32-byte line refill (\d+) sys cycles", out)
    sim = (GNSS / "host" / "gnss_soc_sim.py").read_text(encoding="utf-8")
    charged = int(re.search(r"^MISS_SRAM, MISS_FLASH = \d+, (\d+)", sim, re.M).group(1))
    assert m and int(m.group(1)) <= charged == 377
