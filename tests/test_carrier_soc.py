"""The carrier SoC (gateware/litex/soc.py): what the generator emits, and the built images when <build-root> has them.

Generation (LiteX venv, no toolchain run): the platform from carrier.lpf (balls, I/O standards, pulls, the SYSCONFIG
line, the test-point UART with its RX pull-up), ONE EHXPLLL from CLKOUT_19M2 with the profile's dividers, the STM32's
HSE through an ODDR on A3, the 2 MiB flash map (CPU reset into the BIOS at 0x0C0000, firmware at 0x0D0000), the board
constants the firmware reads, and the pinned CSR map.
Built images (carrier_* under <build-root>): FW-9 gate as board 'carrier', post-route timing, the SYSCONFIG preferences
in the text config, block RAM and the bitstream inside its flash region.
The SDRAM SoC (--main-ram sdram): the W9825G6KB module class against FW-12's constants, FW-12's start-up in the
generated sdram_phy.h (and what LiteDRAM's own would be), the BIOS in the flash copying the firmware into the SDRAM,
the SDRAM clock on CLKOS2 through an output DDR register on R5, DQM held and the controller in software control until
the BIOS's start-up, and gateware/litex/sim_sdram.py (data, LiteDRAM's DFI timing checker, refresh interval, refill
cost).
"""

from __future__ import annotations

import csv
import importlib.util
import os
import re
import subprocess
import sys
from pathlib import Path

import pytest

from glonass import boards, devpaths

REPO = Path(__file__).resolve().parents[1]
LITEX_DIR = REPO / "gateware" / "litex"
LITEX_PY = devpaths.litex_python()
OSS = devpaths.oss_cad_suite()
BUILD = devpaths.build_root()
CARRIER = boards.CARRIER


def _load(name: str, path: Path):
    if str(LITEX_DIR) not in sys.path:
        sys.path.insert(0, str(LITEX_DIR))
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    spec.loader.exec_module(mod)
    return mod


def _soc_py(*args, timeout=900):
    env = dict(os.environ)
    env["PATH"] = os.pathsep.join([str(LITEX_PY.parent), str(OSS / "bin"), str(OSS / "lib"), env.get("PATH", "")])
    env.pop("PYTHONHOME", None)
    return subprocess.run([str(LITEX_PY), str(LITEX_DIR / "soc.py"), *args], capture_output=True, text=True,
                          env=env, timeout=timeout)


def _csv(d: Path) -> dict:
    rows = list(csv.reader((d / "csr.csv").open(encoding="utf-8")))
    return {"const": {r[1]: r[2] for r in rows if r and r[0] == "constant"},
            "csr": {r[1]: r[2] for r in rows if r and r[0] == "csr_base"},
            "mem": {r[1]: (r[2], r[3]) for r in rows if r and r[0] == "memory_region"}}


# ------------------------------------------------------------------------------- no LiteX needed
def test_carrier_builds_default_to_their_own_directories():
    soc = _load("glonass_litex_soc_carrier", LITEX_DIR / "soc.py")
    root = soc.memmap.BUILD_ROOT
    assert soc.default_output_dir("carrier", "live", "xip") == f"{root}/carrier_live"
    assert soc.default_output_dir("carrier", None, "bram") == f"{root}/carrier_bram"
    assert soc.default_output_dir("carrier", "live", "sdram") == f"{root}/carrier_live_sdram"
    assert soc.default_output_dir("carrier", None, "sdram") == f"{root}/carrier_sdram"
    assert soc.default_output_dir("carrier", "live", "sdram", "mcu_spi") == f"{root}/carrier_live_sdram_mcu"
    assert soc.BOARDS == ["carrier"]


def test_carrier_platform_covers_every_lpf_port():
    """platforms/carrier.py parses carrier.lpf; without LiteX the same parse is checked here: every port
    of the .lpf is one the platform groups (a new port in the pin file must get a resource)."""
    text = (REPO / "gateware" / "litex" / "platforms" / "carrier.py").read_text(encoding="utf-8")
    lpf = (REPO / CARRIER.lpf).read_text(encoding="utf-8")
    ports = set(re.findall(r'^LOCATE COMP "([^"]+)"', lpf, re.M))
    stems = {re.sub(r"\[\d+\]$", "", p) for p in ports}
    named = set(re.findall(r'"(\w+)"', text))
    assert stems - named <= {"led", "btn_n", "fpga_tp1", "fpga_tp2"}  # these come from the board profile
    assert {CARRIER.leds[0].port, CARRIER.reset.port, CARRIER.host_link.tx.port, CARRIER.host_link.rx.port} <= ports


# ----------------------------------------------------------------------------------- generation
@pytest.fixture(scope="module")
def generated():
    if not LITEX_PY.exists():
        pytest.skip("LiteX venv not installed (LITEX_ENV)")
    out = devpaths.build("carrier_pytest", "live_gen")
    if " " in str(out):
        pytest.skip("output path has a space")
    r = _soc_py("--board", "carrier", "--target", "live", "--xip-sram-size", "0xC000", "--output-dir", str(out),
                "--build", "--no-compile-software", "--no-compile-gateware")
    assert r.returncode == 0, r.stdout[-3000:] + r.stderr[-3000:]
    return out


def test_carrier_csr_map_is_the_pinned_one(generated):
    m = _csv(generated)
    assert m["csr"] == {"ctrl": "0xf0000000", "identifier_mem": "0xf0000800", "uart": "0xf0001000",
                        "timer0": "0xf0001800", "capture": "0xf0002000", "clkmon": "0xf0002800",
                        "ledctl": "0xf0003000", "max2769b": "0xf0003800", "spiflash": "0xf0004000",
                        "samplehub": "0xf0004800", "corr": "0xf0005000"}
    assert m["mem"]["spiflash"] == ("0x02000000", str(CARRIER.flash.size))
    assert m["mem"]["rom"] == ("0x020c0000", str(CARRIER.flash.region("bios").size))
    assert m["mem"]["sram"][1] == "49152" and m["mem"]["corr"][0] == "0x82000000"


def test_carrier_constants_for_the_firmware(generated):
    c = _csv(generated)["const"]
    f = CARRIER.flash
    assert c["config_identifier"].startswith("GLONASS-L1 LiteX SoC on carrier")
    assert (c["glonass_board"], c["glonass_board_id_tag"], c["glonass_led_single"]) == ("carrier", "carrier", "1")
    assert int(c["glonass_scenario_flash_offset"]) == f.region("scenario").offset
    assert int(c["glonass_scenario_flash_max"]) == f.region("scenario").size
    assert int(c["config_cpu_reset_addr"]) == 0x0200_0000 + f.region("bios").offset
    assert int(c["flash_boot_address"]) == 0x0200_0000 + f.region("firmware").offset
    assert int(c["flash_boot_max_size"]) == f.region("firmware").size - 8
    assert int(c["glonass_uart_baud"]) == 115_200 == CARRIER.host_link.baud
    assert (c["glonass_spiflash_quad"], c["glonass_spiflash_dual"]) == ("0", "1")
    assert int(c["spiflash_phy_frequency"]) == f.xip_clk_hz and c["spiflash_module_name"] == "w25q16rv"
    assert c["glonass_corr_clk_sys_pll"] == "1" and c["glonass_clkmon_self_referenced"] == "1"
    gen = generated / "software" / "include" / "generated"
    assert "ORIGIN = 0x020d0008, LENGTH = 0x0003fff8" in (gen / "glonass_xip.ld").read_text(encoding="utf-8")
    assert '#define GLONASS_BOARD_ID_TAG "carrier"' in (gen / "soc.h").read_text(encoding="utf-8")
    assert "GLONASS_FLASH_FW_OFFSET" not in (gen / "glonass_memmap.h").read_text(encoding="utf-8")


def test_carrier_constraints(generated):
    lpf = (generated / "gateware" / "glonass_soc.lpf").read_text(encoding="utf-8")
    sites = dict(re.findall(r'LOCATE COMP "([^"]+)" SITE "([^"]+)";', lpf))
    attrs: dict[str, set] = {}
    for port, a in re.findall(r'IOBUF PORT "([^"]+)" ([^;]+);', lpf):
        attrs.setdefault(port, set()).add(a.strip())
    assert f"SYSCONFIG {CARRIER.sysconfig};" in lpf and 'FREQUENCY PORT "j1_clkout_19m2" 19.2 MHz;' in lpf
    assert sites["j1_clkout_19m2"] == "A7" and {"IO_TYPE=LVCMOS33", "PULLMODE=DOWN"} <= attrs["j1_clkout_19m2"]
    for p in ("spi_cs_n", "spi_sclk", "spi_sdata"):  # bank 7 = +2V5_IO7
        assert "IO_TYPE=LVCMOS25" in attrs[f"j1_{p}"], p
    assert (sites["serial_tx"], sites["serial_rx"]) == ("D5", "E5") and "PULLMODE=UP" in attrs["serial_rx"]
    assert sites["user_led"] == "B5" and sites["btn_n"] == "C5"
    assert sites["mcu_clk_19m2"] == "A3" and {"DRIVE=4", "SLEWRATE=SLOW"} <= attrs["mcu_clk_19m2"]
    assert (sites["spiflash2x_cs_n"], sites["spiflash2x_dq[0]"], sites["spiflash2x_dq[1]"]) == ("N8", "T8", "T7")
    # the flash's IO2 / IO3 are not wired (FW-14): the balls a quad read would drive stay unused
    assert not {"M7", "N7"} & set(sites.values())
    # the FIFO, SDRAM and MCU SPI lines are not requested: tristated (FW-12, FW-9 G16)
    assert not any(p.startswith(("ft", "sdram", "mcu_spi")) for p in sites)
    # TP6 is the UART's TX here: no PPS output in a test-point-UART build
    assert not any(p.startswith("pps") for p in sites)
    assert "csr_base,pps," not in (generated / "csr.csv").read_text(encoding="utf-8")


def test_carrier_clocking_in_the_netlist(generated):
    v = (generated / "gateware" / "glonass_soc.v").read_text(encoding="utf-8")
    plls = re.findall(r"EHXPLLL #\((.*?)\) (\w+) \(", v, re.S)
    assert [name for _, name in plls] == ["glonass_sys_pll"] and "pll_96" not in v.split("module glonass_soc")[1]
    params = dict(re.findall(r"\.(\w+)\s*\(([^)]*)\)", plls[0][0]))
    p = CARRIER.sys_pll
    want = {"FEEDBK_PATH": f'"{p.feedback}"', "CLKI_DIV": str(p.clki_div), "CLKFB_DIV": str(p.clkfb_div),
            "CLKOP_DIV": str(p.out("CLKOP").div), "CLKOS_DIV": str(p.out("CLKOS").div),
            "CLKOS3_DIV": str(p.out("CLKOS3").div), "PLLRST_ENA": '"ENABLED"', "INT_LOCK_STICKY": '"DISABLED"',
            "CLKOS2_ENABLE": '"DISABLED"'}
    got = {k: re.sub(r"^\d+'d", "", params[k]) for k in want}
    assert got == want
    attrs = re.search(r"\(\*([^*]*)\*\)\s*//-+\s*// Instance glonass_sys_pll of EHXPLLL", v).group(1)
    for a in ('FREQUENCY_PIN_CLKI = "19.2"', 'FREQUENCY_PIN_CLKOP = "48"', 'FREQUENCY_PIN_CLKOS = "96"',
              'ICP_CURRENT = "12"', 'LPF_RESISTOR = "8"'):  # pll_96.v's loop filter for this PFD / VCO
        assert a in attrs, a
    # SW1 alone resets the PLL.  The soft reset (BIOS 'reboot', REBOOT) is a sys-domain register clocked by this
    # PLL: on RST it would stop the clock that ends it, and the SoC would freeze
    rst_net = re.search(r"\.RST\s*\((\w+)\)", v[v.index("// Instance glonass_sys_pll of EHXPLLL"):]).group(1)
    assert re.search(rf"assign {rst_net} = \(~btn_n\);", v), rst_net
    # the STM32's HSE: a copy of CLKOUT through an output DDR register
    assert re.search(r"ODDRX1F ODDRX1F\([^;]*?\.SCLK\s*\(j1_clkout_19m2\)[^;]*?\.Q\s*\(mcu_clk_19m2\)", v, re.S)
    assert "crossbar_tx_cdc" not in v  # the default flash PHY runs on sys (24 MHz), no clock crossing
    top = v[v.index("module glonass_soc"):v.index(");")]
    assert "clk25" not in top and "j1_clkout_19m2" in top  # no oscillator port (the RTL's clk25 ports carry sys)


def test_carrier_max2769b_master_runs_on_the_gated_oscg(generated):
    """The CLKOUT watchdog (gateware/rtl/max2769b_wdog.v): the MAX2769B master on OSCG / 128 through a DCCA whose
    CE the block drives, its gate fed by the sys PLL's raw LOCK; no second master on sys; the watchdog's CSRs come
    after the master's eight, which keep their addresses with or without it."""
    v = (generated / "gateware" / "glonass_soc.v").read_text(encoding="utf-8")
    top = v[v.index("module glonass_soc"):]
    assert re.search(r"OSCG #\(\s*//[^\n]*\n\s*\.DIV \(8'd128\)\s*\) OSCG \(\s*//[^\n]*\n\s*\.OSC \(max2769b_wdog_osc\)", top)
    dcca = re.search(r"DCCA DCCA\((.*?)\);", top, re.S).group(1)
    ce = re.search(r"\.CE\s*\((\w+)\)", dcca).group(1)
    assert ".CLKI (max2769b_wdog_osc)" in dcca and ".CLKO (max2769b_wdog_clk)" in dcca
    inst = re.search(r"max2769b_wdog max2769b_wdog\((.*?)\);", top, re.S).group(1)
    pins = dict(re.findall(r"\.(\w+)\s*\((\w+)\)", inst))
    assert pins["clk_osc"] == "max2769b_wdog_clk" and pins["osc_ce"] == ce and pins["clkout"] == "j1_clkout_19m2"
    assert (pins["spi_cs_n"], pins["spi_sclk"], pins["spi_sdata"]) == ("j1_spi_cs_n", "j1_spi_sclk", "j1_spi_sdata")
    pll = top[top.index("// Instance glonass_sys_pll of EHXPLLL"):]
    assert re.search(r"\.LOCK\s*\((\w+)\)", pll).group(1) == pins["pll_lock"]  # the raw LOCK, not `locked`
    assert "max2769b_spi max2769b_spi" not in top
    # during an outage the watchdog owns DS1 (one flash per attempt), ahead of the firmware's override
    assert re.search(rf"assign user_led = \({pins['led_active']} \? {pins['led']} : ", top)
    lpf = (generated / "gateware" / "glonass_soc.lpf").read_text(encoding="utf-8")
    assert 'FREQUENCY NET "max2769b_wdog_osc" 2.42188 MHz;' in lpf
    regs = {r[1]: r[2] for r in csv.reader((generated / "csr.csv").open(encoding="utf-8")) if r and r[0] == "csr_register"}
    assert [regs[f"max2769b_{n}"] for n in ("control", "status", "writes_done", "conf1", "conf2", "pllconf", "div",
                                             "fdiv", "wdog_events", "wdog_status", "wdog_cycles")] == \
        [f"0x{0xf0003800 + 4 * i:08x}" for i in range(11)]
    assert _csv(generated)["const"]["glonass_max2769b_wdog"] == "1"
    # the firmware's CHIPEN cycle (control bit 1, a pulse) and its counter reach the block
    csr_h = (generated / "software" / "include" / "generated" / "csr.h").read_text(encoding="utf-8")
    assert re.search(r"#define CSR_MAX2769B_CONTROL_CYCLE_OFFSET 1\b", csr_h)
    assert re.search(r"#define CSR_MAX2769B_WDOG_CYCLES_FW_CYCLES_SIZE 16\b", csr_h)
    assert pins["cycle"] != pins["start"] and pins["fw_cycles"]


def test_opt_in_36_mhz_flash_clock():
    """--xip-flash-36mhz: the flash PHY on the PLL's CLKOS2 (72 MHz) behind LiteSPI's async FIFOs, SCK
    36 MHz -- neither has a harmonic in the FW-9 window, so the flash rule passes without an allowlist
    entry; the PHY samples one cycle later (extra_latency)."""
    if not LITEX_PY.exists():
        pytest.skip("LiteX venv not installed (LITEX_ENV)")
    from fractions import Fraction

    out = devpaths.build("carrier_pytest", "live36_gen")
    r = _soc_py("--board", "carrier", "--target", "live", "--xip-flash-36mhz", "--output-dir", str(out),
                "--build", "--no-compile-software", "--no-compile-gateware")
    assert r.returncode == 0, r.stdout[-3000:] + r.stderr[-3000:]
    c = _csv(out)["const"]
    assert int(c["spiflash_phy_frequency"]) == int(c["glonass_spiflash_clk_hz"]) == 36_000_000
    build = _load("glonass_gateware_build_carrier36", REPO / "gateware" / "build.py")
    assert build.fw9_harmonics(Fraction(36)) == [] and build.fw9_harmonics(Fraction(72)) == []
    assert build.fw9_check_litex_flash(out, "carrier") == []
    v = (out / "gateware" / "glonass_soc.v").read_text(encoding="utf-8")
    assert "crossbar_tx_cdc_asyncfifo" in v and "crossbar_rx_cdc_asyncfifo" in v  # sys <-> spiflash
    pll = re.search(r"EHXPLLL #\((.*?)\) glonass_sys_pll \(", v, re.S).group(1)
    assert re.search(r"\.CLKOS2_DIV\s*\(\d+'d8\)", pll) and re.search(r'\.CLKOS2_ENABLE\s*\("ENABLED"\)', pll)
    assert 'FREQUENCY_PIN_CLKOS2 = "72"' in v


def test_carrier_refuses_what_the_board_cannot_do():
    if not LITEX_PY.exists():
        pytest.skip("LiteX venv not installed (LITEX_ENV)")
    out = devpaths.build("carrier_pytest", "refused")
    for args, needle in ((["--main-ram", "sdram", "--xip-flash-36mhz"], "is for the XIP SoC"),
                         (["--xip-flash-mode", "4x"], "invalid choice: '4x'"),  # IO2 / IO3 are not wired (FW-14)
                         (["--target", "live", "--main-ram", "bram"], "--target builds need --main-ram sdram or xip"),
                         (["--xip-sram-size", "0x11000"], "8..64 KiB"),
                         (["--target", "live", "--no-flash-master"], "only the SDRAM SoC has the flash master")):
        r = _soc_py("--board", "carrier", *args, "--output-dir", str(out), "--no-compile-software",
                    "--no-compile-gateware", "--build")
        assert r.returncode != 0 and needle in (r.stdout + r.stderr), (args, (r.stdout + r.stderr)[-1500:])


# --------------------------------------------------------------------------------------------- SDRAM
_SDRAM_FACTS = r"""
import json, sys
sys.path.insert(0, sys.argv[1])
from migen import Record
import litedram.init as init
from litedram.phy import GENSDRPHY
from cores import crg
from cores.sdram import CarrierSDRPHY, W9825G6KB

def timings(hz):
    return {k: v for k, v in vars(W9825G6KB(hz, "1:1").timing_settings).items() if k.startswith("t")}

def pads():
    return Record([("a", 13), ("ba", 2), ("cs_n", 1), ("cke", 1), ("ras_n", 1), ("cas_n", 1), ("we_n", 1),
                   ("dq", 16), ("dm", 2)])

m = W9825G6KB(48e6, "1:1")
carrier, stock = CarrierSDRPHY(pads(), 48e6).settings, GENSDRPHY(pads(), 48e6).settings
seq = lambda s: [list(e) for e in init.get_sdram_phy_init_sequence(s, m.timing_settings)[0]]
print(json.dumps({"geom": [m.nbanks, m.nrows, m.ncols], "t48": timings(48e6), "t96": timings(96e6),
                  "carrier_seq": seq(carrier), "stock_seq": seq(stock),
                  "phy": [carrier.cl, carrier.read_latency, carrier.write_latency, carrier.nphases, carrier.with_dm],
                  "phase": {d: crg._phase(d, 12) for d in (45, 90, 135)}}))
"""


@pytest.fixture(scope="module")
def sdram_facts():
    if not LITEX_PY.exists():
        pytest.skip("LiteX venv not installed (LITEX_ENV)")
    import json

    env = dict(os.environ)
    env.pop("PYTHONHOME", None)
    r = subprocess.run([str(LITEX_PY), "-c", _SDRAM_FACTS, str(LITEX_DIR)], capture_output=True, text=True,
                       env=env, timeout=300)
    assert r.returncode == 0, r.stderr[-3000:]
    return json.loads(r.stdout.strip().splitlines()[-1])


def test_sdram_module_class_is_fw12(sdram_facts):
    """cores/sdram.py W9825G6KB: 4 x 8192 x 512 x 16 bit = the 32 MiB main RAM; at 48 MHz tRCD / tRP 1,
    tRC = tRFC 3, tRAS 3, tWR / tRRD 2 (2 tCK at any clock: not the stock class's 1), refresh every 375
    clocks; at 96 MHz exactly FW-12's 'Constants in clocks at 96 MHz'."""
    memmap = _load("memmap", LITEX_DIR / "memmap.py")
    nb, nr, nc = sdram_facts["geom"]
    assert (nb, nr, nc) == (4, 8192, 512) and nb * nr * nc * 2 == memmap.MAIN_RAM_SIZE == CARRIER.sdram.size
    t48 = sdram_facts["t48"]
    assert {k: t48[k] for k in ("tRCD", "tRP", "tRC", "tRFC", "tRAS", "tWR", "tRRD", "tCCD", "tREFI")} == {
        "tRCD": 1, "tRP": 1, "tRC": 3, "tRFC": 3, "tRAS": 3, "tWR": 2, "tRRD": 2, "tCCD": 1, "tREFI": 375}
    assert t48["tREFI"] * 8192 / 48e6 <= 0.064  # 8192 refreshes in 64 ms
    fw12 = (REPO / "hardware" / "FIRMWARE_REQUIRED.md").read_text(encoding="utf-8")
    fw12 = fw12[fw12.index("## FW-12"):fw12.index("## FW-13")]
    line = re.search(r"Constants in clocks at 96 MHz:([^\n]+)", fw12).group(1)
    want = {"tRCD": int(re.search(r"tRCD (\d+)", line).group(1)), "tRP": int(re.search(r"tRP (\d+)", line).group(1)),
            "tRFC": int(re.search(r"tRC = tRFC (\d+)", line).group(1)),
            "tRAS": int(re.search(r"tRAS (\d+) minimum", line).group(1)),
            "tWR": int(re.search(r"tWR (\d+)", line).group(1)), "tRRD": int(re.search(r"tRRD (\d+)", line).group(1)),
            "tCCD": int(re.search(r"tCCD (\d+)", line).group(1))}
    t96 = sdram_facts["t96"]
    assert {k: t96[k] for k in want} == want and t96["tRC"] == want["tRFC"]
    assert t96["tREFI"] <= int(re.search(r"one AUTO REFRESH every (\d+) clocks at most", line).group(1))


def test_sdram_start_up_is_fw12_not_litedrams(sdram_facts):
    """FW-12 steps 1-4: CKE high + >= 19,200 NOP loops (DQM high), PRECHARGE ALL, 8 x AUTO REFRESH, MODE
    REGISTER SET 0x020 (CL 2, BL 1, A8 = 0) -- not the two refreshes and the 'Reset DLL' write with A8 set of
    LiteDRAM's own GENSDRPHY."""
    seq = sdram_facts["carrier_seq"]
    cmds = [e[3] for e in seq]
    assert cmds[0].startswith("DFII_CONTROL_CKE") and seq[0][4] >= 19_200
    assert seq[1][1] == 0x400 and cmds[1] == "DFII_COMMAND_RAS|DFII_COMMAND_WE|DFII_COMMAND_CS"
    assert cmds[2:10] == ["DFII_COMMAND_RAS|DFII_COMMAND_CAS|DFII_COMMAND_CS"] * 8
    assert cmds[10] == "DFII_COMMAND_RAS|DFII_COMMAND_CAS|DFII_COMMAND_WE|DFII_COMMAND_CS" and len(seq) == 11
    assert (seq[10][1], seq[10][2]) == (0x020, 0) and not seq[10][1] & 0x1F80  # A12..A7 = 0, BA = 0
    stock = sdram_facts["stock_seq"]
    assert sum("Auto Refresh" in e[0] for e in stock) == 2 and any(e[1] & 0x100 for e in stock)
    assert sdram_facts["phy"] == [2, 3, 0, 1, True]  # CL 2, read latency CL + 1, write latency 0, DQM
    # CLKOS2 (divider 12) phase steps of 3.75 degrees: 90 deg = 3 VCO cycles
    assert sdram_facts["phase"] == {"45": [12, 4], "90": [14, 0], "135": [15, 4]}


@pytest.fixture(scope="module")
def generated_sdram():
    if not LITEX_PY.exists():
        pytest.skip("LiteX venv not installed (LITEX_ENV)")
    out = devpaths.build("carrier_pytest", "live_sdram_gen")
    if " " in str(out):
        pytest.skip("output path has a space")
    r = _soc_py("--board", "carrier", "--target", "live", "--main-ram", "sdram", "--xip-sram-size", "0xC000",
                "--output-dir", str(out), "--build", "--no-compile-software", "--no-compile-gateware")
    assert r.returncode == 0, r.stdout[-3000:] + r.stderr[-3000:]
    return out


def test_carrier_sdram_soc_memory_map_and_boot(generated_sdram):
    """BIOS in the flash (no integrated ROM: block RAM is short), 32 MiB main RAM at 0x40000000, the BIOS
    copies the firmware from the carrier's firmware slot into it (FLASH_BOOT_*, glonass_sdram.ld), captures go
    to the SDRAM, and GLONASS_XIP = 0 with the flash map constants kept (carrier_load.py, gnss_map.py)."""
    m = _csv(generated_sdram)
    c, mem, f = m["const"], m["mem"], CARRIER.flash
    assert m["csr"]["uart"] == "0xf0001000" and m["csr"]["corr"] == "0xf0005000"  # the pinned map stays
    assert mem["main_ram"] == ("0x40000000", str(32 << 20)) and mem["rom"] == ("0x020c0000", str(f.region("bios").size))
    assert mem["sram"][1] == "49152"
    assert int(c["config_cpu_reset_addr"]) == 0x0200_0000 + f.region("bios").offset
    assert int(c["flash_boot_address"]) == 0x0200_0000 + f.region("firmware").offset
    assert int(c["flash_boot_max_size"]) == f.region("firmware").size - 8
    assert c["glonass_xip"] == "0" and "glonass_xip_fw_entry" not in c
    assert int(c["glonass_xip_fw_offset"]) == f.region("firmware").offset and int(c["glonass_xip_fw_max"]) == f.region("firmware").size
    assert (c["glonass_main_ram_sdram"], c["glonass_sdram_cl"], c["glonass_sdram_phase_deg"]) == ("1", "2", "90")
    assert c["glonass_capture_ram_sdram"] == "1" and int(c["config_l2_size"]) == 8192
    assert int(c["spiflash_phy_frequency"]) == f.xip_clk_hz and c["glonass_spiflash_dual"] == "1"
    assert c["config_identifier"].startswith("GLONASS-L1 LiteX SoC on carrier")
    gen = generated_sdram / "software" / "include" / "generated"
    assert "fwram : ORIGIN = 0x40000000, LENGTH = 0x0003fff8" in (gen / "glonass_sdram.ld").read_text(encoding="utf-8")
    assert not (gen / "glonass_xip.ld").exists()  # firmware/gnss/Makefile picks linker_sdram.ld by this
    phy = (gen / "sdram_phy.h").read_text(encoding="utf-8")
    body = phy[phy.index("static inline void init_sequence(void)"):]
    assert body.count("Auto Refresh") == 8 and "sdram_dfii_pi0_address_write(0x20);" in body
    assert "Reset DLL" not in body and "cdelay(20000);" in body


def test_carrier_sdram_clock_dqm_and_start_up_state(generated_sdram):
    """CLKOS2 = 48 MHz at 90 degrees (CPHASE 14 = 11 + 3 VCO cycles) -> sys_ps -> ODDRX1F on R5; DQM =
    GENSDRPHY's write mask OR the hold (= the DFII in software control); the DFII control register resets to
    0 (software control, CKE low: only DESELECT reaches the SDRAM before the BIOS's start-up); refresh timer
    375 clocks; the FIFO and MCU lines still untouched."""
    v = (generated_sdram / "gateware" / "glonass_soc.v").read_text(encoding="utf-8")
    pll = re.search(r"EHXPLLL #\((.*?)\) glonass_sys_pll \(", v, re.S).group(1)
    for k, val in (("CLKOS2_DIV", "12"), ("CLKOS2_CPHASE", "14"), ("CLKOS2_FPHASE", "0")):
        assert re.search(rf"\.{k}\s*\(\d+'d{val}\)", pll), k
    assert re.search(r'\.CLKOS2_ENABLE\s*\("ENABLED"\)', pll) and 'FREQUENCY_PIN_CLKOS2 = "48"' in v
    assert re.search(r"ODDRX1F ODDRX1F\([^;]*?\.SCLK\s*\(sys_ps_clk\)[^;]*?\.Q\s*\(sdram_clock\)", v, re.S)
    assert re.search(r"assign dqm_hold = \(~sdram_sel\);", v)
    assert len(re.findall(r"\.D\s*\(\(\(dfi_p0_wrdata_en & dfi_p0_wrdata_mask\[\d\]\) \| dqm_hold\)\)", v)) == 2
    assert re.search(r"reg\s+\[3:0\] sdram_storage = 4'd0;", v)  # LiteDRAM's default would be 4'd1
    assert re.search(r"sdram_timer_count1 = 9'd374;", v)  # tREFI - 1
    lpf = (generated_sdram / "gateware" / "glonass_soc.lpf").read_text(encoding="utf-8")
    sites = dict(re.findall(r'LOCATE COMP "([^"]+)" SITE "([^"]+)";', lpf))
    board = dict(re.findall(r'^LOCATE COMP "([^"]+)" SITE "([^"]+)";', (REPO / CARRIER.lpf).read_text(encoding="utf-8"), re.M))
    assert sites["sdram_clock"] == board["sdram_clk"] == "R5"
    # dm[0] = DQML (low byte), dm[1] = DQMH: GENSDRPHY's byte lanes in the .lpf's order
    assert (sites["sdram_dm[0]"], sites["sdram_dm[1]"]) == (board["sdram_dqml"], board["sdram_dqmh"])
    assert all(sites[f"sdram_dq[{i}]"] == board[f"sdram_dq[{i}]"] for i in range(16))
    assert not any(p.startswith(("ft", "mcu_spi")) for p in sites)


def test_fw9_flash_summary_knows_the_boot_only_flash(tmp_path):
    build = _load("glonass_gateware_build_carrier_sdram", REPO / "gateware" / "build.py")
    (tmp_path / "csr.csv").write_text("constant,spiflash_phy_frequency,24000000,,\nconstant,glonass_xip,0,,\n"
                                      "constant,glonass_xip_bios_offset,786432,,\n", encoding="utf-8")
    (line,) = build.fw9_flash_summary(tmp_path)
    assert "boot only" in line and "x67 = 1608.000 MHz" in line
    assert build.fw9_check_litex_flash(tmp_path, "carrier") == []


@pytest.mark.skipif(not LITEX_PY.exists(), reason="LiteX venv not installed (LITEX_ENV)")
def test_sim_sdram():
    """gateware/litex/sim_sdram.py: data through the L2 and the controller, no DFI timing violation, refresh
    every 375 clocks, a 32-byte refill within the CPU budget's assumption (docs/CARRIER_BRINGUP.md)."""
    env = dict(os.environ)
    env.pop("PYTHONHOME", None)
    r = subprocess.run([str(LITEX_PY), str(LITEX_DIR / "sim_sdram.py")], capture_output=True, text=True, env=env,
                       timeout=600)
    out = r.stdout + r.stderr
    assert r.returncode == 0 and "sim_sdram: PASS" in out, out[-3000:]
    refill = {k: int(v) for k, v in re.findall(r"line refill, (\w+): (\d+) sys cycles", out)}
    assert set(refill) == {"l2_hit", "l2_miss_row_open", "l2_miss_row_change"}
    assert refill["l2_hit"] < refill["l2_miss_row_open"] <= refill["l2_miss_row_change"] <= 80


def test_built_carrier_sdram_images():
    """The SDRAM builds in <build-root>: BIOS in the flash and within its region, timing and FW-9 as every
    carrier build (test_built_carrier_images_pass_the_gates), and the receiver firmware built against them says xip=0 and fits the slot."""
    builds = [d for d in _carrier_builds() if _csv(d)["const"].get("glonass_main_ram_sdram") == "1"]
    if not builds:
        pytest.skip(f"bitstream of a carrier SDRAM SoC not built in {BUILD}")
    for d in builds:
        bios = d / "software" / "bios" / "bios.bin"
        assert bios.is_file() and bios.stat().st_size <= CARRIER.flash.region("bios").size, d
        assert _csv(d)["mem"]["main_ram"][0] == "0x40000000", d
    for side in BUILD.glob("carrier_gnss_*/gnss.bin.soc"):
        info = dict(l.split("=", 1) for l in side.read_text(encoding="utf-8").splitlines() if "=" in l)
        build_dir = Path(info.get("build_dir", ""))
        if build_dir in builds or (build_dir.is_dir() and build_dir.resolve() in [b.resolve() for b in builds]):
            assert info["xip"] == "0", side
            assert side.with_suffix("").stat().st_size + 8 <= CARRIER.flash.region("firmware").size


# ------------------------------------------------------------------------------------------ MCU link
def test_mcu_link_soc():
    """--host-link mcu_spi: the SoC's uart is the STM32 SPI link (cores/mculink.py) -- the LiteX UART's register
    names at the pinned uart location and interrupt 0 (the BIOS and the firmware use it unchanged), the link's
    counters after them, then the engine channel (link v2, docs/MCU_LINK.md 'Two channels'), no test-point UART
    and no baud PHY; SCK 12 MHz handed to the FW-9 gate; MISO pulled up."""
    if not LITEX_PY.exists():
        pytest.skip("LiteX venv not installed (LITEX_ENV)")
    out = devpaths.build("carrier_pytest", "live_sdram_mcu_gen")
    r = _soc_py("--board", "carrier", "--target", "live", "--main-ram", "sdram", "--host-link", "mcu_spi",
                "--output-dir", str(out), "--build", "--no-compile-software", "--no-compile-gateware")
    assert r.returncode == 0, r.stdout[-3000:] + r.stderr[-3000:]
    rows = list(csv.reader((out / "csr.csv").open(encoding="utf-8")))
    regs = [row[1] for row in rows if row and row[0] == "csr_register" and row[1].startswith("uart")]
    assert regs == ["uart_rxtx", "uart_txfull", "uart_rxempty", "uart_ev_status", "uart_ev_pending", "uart_ev_enable",
                    "uart_txempty", "uart_rxfull", "uart_frames_tx", "uart_frames_rx", "uart_bad_magic",
                    "uart_bad_crc", "uart_seq_gaps", "uart_tx_nolink", "uart_rx_overrun", "uart_status",
                    "uart_eng_rxtx", "uart_eng_rxpop", "uart_eng_status"]
    m = _csv(out)
    c = m["const"]
    assert m["csr"]["uart"] == "0xf0001000" and m["csr"]["corr"] == "0xf0005000"  # the pinned map
    assert (c["uart_interrupt"], c["timer0_interrupt"], c["corr_interrupt"]) == ("0", "1", "2")
    assert c["glonass_host_link_mcu_spi"] == "1" and int(c["glonass_mcu_spi_sck_hz"]) == 12_000_000
    build = _load("glonass_gateware_build_carrier_mcu", REPO / "gateware" / "build.py")
    assert build.fw9_check_litex_flash(out, "carrier") == []
    assert any(line.startswith("MCU link SCK 12 MHz") for line in build.fw9_flash_summary(out))
    lpf = (out / "gateware" / "glonass_soc.lpf").read_text(encoding="utf-8")
    sites = dict(re.findall(r'LOCATE COMP "([^"]+)" SITE "([^"]+)";', lpf))
    link = CARRIER.host_link_of("mcu_spi")
    want = {f"mcu_spi_{p.port.split('_')[-1]}": p.ball for p in (link.tx, link.rx, *link.extra)}
    assert {k: sites[k] for k in want} == want == {"mcu_spi_mosi": "B3", "mcu_spi_miso": "A4",
                                                   "mcu_spi_nss": "D4", "mcu_spi_sck": "E4"}
    assert 'IOBUF PORT "mcu_spi_miso" PULLMODE=UP;' in lpf
    assert not any(k.startswith("serial") for k in sites)  # the test-point UART is not built
    # ... so TP6 carries the PPS output (cores/pps.py), compared on CLKOUT; its CSR bank at the pinned location 12
    assert sites["pps0"] == "D5" == CARRIER.pps[0].pin.ball
    for a in ("IO_TYPE=LVCMOS33", "DRIVE=8", "SLEWRATE=SLOW", "PULLMODE=NONE"):
        assert f'IOBUF PORT "pps0" {a};' in lpf, a
    assert m["csr"]["pps"] == "0xf0006000" and m["csr"]["sdram"] == "0xf0005800"  # sdram keeps its location
    assert (c["glonass_pps_ball"], c["glonass_pps_on_clkout"]) == ("D5", "1")
    v = (out / "gateware" / "glonass_soc.v").read_text(encoding="utf-8")
    inst = re.search(r"pps_gen #\((.*?)\) pps_gen \((.*?)\);", v, re.S)
    assert inst and re.search(r"\.sclk\s*\(j1_clkout_19m2\)", inst.group(2)) and re.search(r"\.pin\s*\(pps0\)", inst.group(2))
    # the update path (docs/guides/updating-the-receiver.md): LiteSPI's CSR master beside the memory-mapped
    # flash, its clock divisor 0 (= the PHY's divisor, the boot reads' 24 MHz: FW-9 unchanged), no quad-enable flag
    # (liblitespi would write the status registers at boot), and the link's reset frame on the SoC reset, the same
    # path as REBOOT (cores/crg.py `rst`)
    assert [row[1] for row in rows if row and row[0] == "csr_register" and row[1].startswith("spiflash_master")] == [
        "spiflash_master_cs", "spiflash_master_phyconfig", "spiflash_master_rxtx", "spiflash_master_status",
        "spiflash_master_clk_divisor"]
    assert c["glonass_flash_master"] == "1" and c["glonass_mcu_link_reset"] == "1"
    assert "spiflash_module_quad_capable" not in c and "spiflash_skip_freq_init" in c
    assert re.search(r"reg\s+\[9:0\] master_clk_divisor_storage = 10'd0;", v)
    assert re.search(r"reg\s+\[9:0\] phy_clk_divisor_storage = 10'd2;", v)  # sys / 2 = 24 MHz
    assert re.search(r"if \(\(\w*soc_rst \| mculink_reset_req\)\) begin", v)
    assert "mculink_reset_req <= mculink_reset_hit;" in v
    assert any("while the firmware's update service writes it" in line for line in build.fw9_flash_summary(out))


# ------------------------------------------------------------------------------------- built images
def _carrier_builds():
    return [d for d in sorted(BUILD.glob("carrier_*")) if boards.build_board(d) == "carrier"
            and (d / "gateware" / "glonass_soc.bit").is_file()]


def test_built_carrier_images_pass_the_gates():
    """FW-9 as board 'carrier', post-route timing PASS for every clock, the SYSCONFIG preferences in the text
    config, block RAM and the bitstream within limits."""
    builds = _carrier_builds()
    if not builds:
        pytest.skip(f"carrier bitstream not built in {BUILD}")
    build = _load("glonass_gateware_build_carrier", REPO / "gateware" / "build.py")
    for d in builds:
        assert build.fw9_check_litex(str(d), "carrier") == 0, d
        log = (d / "gateware" / "build.log").read_text(encoding="utf-8", errors="replace")
        last = {}
        for m in re.finditer(r"Max frequency for clock\s+'([^']+)': ([0-9.]+) MHz \((PASS|FAIL) at", log):
            last[m.group(1)] = m.group(3)
        assert last and set(last.values()) == {"PASS"}, (d, last)
        cfg = (d / "gateware" / "glonass_soc.config").read_text(encoding="utf-8", errors="replace")[:2000]
        assert ".sysconfig CONFIG_IOVOLTAGE 3.3" in cfg and ".sysconfig MCCLK_FREQ 38.8" in cfg, d
        bram = re.findall(r"DP16KD:\s+(\d+)/\s*(\d+)", log)
        assert bram and int(bram[-1][0]) <= int(bram[-1][1]) == 56, d
        assert (d / "gateware" / "glonass_soc.bit").stat().st_size <= CARRIER.flash.region("bitstream").size
