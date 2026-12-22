"""The LiteX SoC generator (gateware/litex/soc.py, memmap.py, cores/) without LiteX or an FPGA toolchain: text
checks and plain Python.

* the memory map (memmap.py) and its generated C header
* the system PLL's dividers are FW-9 clean (VCO 576, sys 48, feedback 96) and cores/crg.py takes them from the board
  profile (glonass/boards.py)
* the capture checksum helper matches test_pattern.v's FW-7-packed sequence
* the capture RTL is wired into the LiteX wrapper with the verified front-end parameters
* the build driver: the FW-9 and timing gates before ecppack, the identifier tag, the retired LiteX build script

Two simulations run when the LiteX venv (and Icarus) is installed.  What the generated SoC looks like is
tests/test_carrier_soc.py's; the board profile itself tests/test_boards.py's.
"""

from __future__ import annotations

import importlib.util
import re
import sys
from fractions import Fraction
from pathlib import Path
from types import SimpleNamespace

import pytest

from glonass import devpaths

REPO = Path(__file__).resolve().parents[1]
LITEX_DIR = REPO / "gateware" / "litex"
LITEX_PY = devpaths.litex_python()

WINDOW_LO, WINDOW_HI = Fraction("1592.4"), Fraction("1611.6")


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
def soc(memmap):
    return _load("glonass_litex_soc", LITEX_DIR / "soc.py")  # top level imports stdlib + memmap only


def test_memory_map(memmap):
    assert memmap.MAIN_RAM_BASE == 0x4000_0000 and memmap.MAIN_RAM_SIZE == 32 << 20
    assert (memmap.FIRMWARE_BASE, memmap.FIRMWARE_SIZE) == (0x4000_0000, 4 << 20)
    assert (memmap.CAPTURE_BASE, memmap.CAPTURE_SIZE) == (0x4040_0000, 28 << 20)
    assert memmap.CAPTURE_BASE + memmap.CAPTURE_SIZE == memmap.MAIN_RAM_END == 0x4200_0000
    assert memmap.CAPTURE_MAX_SAMPLES == 58_720_256
    assert abs(memmap.CAPTURE_MAX_SAMPLES / memmap.SAMPLE_RATE_HZ - 3.058) < 1e-3


def test_c_header(memmap):
    h = memmap.c_header()
    assert "#define GLONASS_CAPTURE_BASE           0x40400000UL" in h
    assert "#define GLONASS_CAPTURE_SIZE           0x01C00000UL" in h
    assert "#define GLONASS_FIRMWARE_SIZE          0x00400000UL" in h
    assert "#define GLONASS_CAPTURE_SRC_PATTERN  1" in h
    assert h.startswith("/* Auto-generated") and h.rstrip().endswith("#endif")


def _harmonics(f: Fraction) -> list[int]:
    import math

    return list(range(max(1, math.ceil(WINDOW_LO / f)), math.floor(WINDOW_HI / f) + 1))


def test_system_pll_is_fw9_clean_and_exact(memmap):
    p = memmap.board().sys_pll
    mhz = {k: Fraction(v) / 10**6 for k, v in (("pfd", p.pfd_hz), ("vco", p.vco_hz), ("sys", p.hz("CLKOP")),
                                               ("clk96", p.hz("CLKOS")), ("feedback", p.hz("CLKOS3")))}
    assert mhz == {"pfd": Fraction("19.2"), "vco": 576, "sys": 48, "clk96": 96, "feedback": 96}
    assert mhz["pfd"] >= Fraction("3.125")  # ECP5 EHXPLLL fPFD minimum
    assert 400 <= mhz["vco"] < 800
    for k in ("vco", "sys", "clk96", "feedback"):
        assert mhz[k] != 100 and not _harmonics(mhz[k]), (k, _harmonics(mhz[k]))
    assert p.feedback == "INT_OS3"
    # LiteX's default sys clock would not do
    assert _harmonics(Fraction(50)) == [32]


def test_crg_uses_the_board_profile_and_labels_achieved_frequencies():
    text = (LITEX_DIR / "cores" / "crg.py").read_text(encoding="utf-8")
    for s in ("pll = board.sys_pll", "p_CLKI_DIV=pll.clki_div", "p_CLKFB_DIV=pll.clkfb_div", "p_FEEDBK_PATH=pll.feedback",
              'p_CLKOP_DIV=div["CLKOP"]', 'p_CLKOS_DIV=div["CLKOS"]', 'p_CLKOS3_DIV=div["CLKOS3"]'):
        assert s in text, s
    for pin in ("CLKI", "CLKOP", "CLKOS", "CLKOS2", "CLKOS3"):
        assert f'("FREQUENCY_PIN_{pin}",' in text
    assert "ECP5PLL(" not in text  # no automatic VCO search


def test_pattern_checksum_matches_test_pattern_sequence(memmap):
    def words(n):
        out = []
        for k in range(n):
            s = [(4 * k + j) % 16 for j in range(4)]  # samples 4k..4k+3
            b0, b1 = s[0] | (s[1] << 4), s[2] | (s[3] << 4)  # FW-7: byte = {s(n+1), s(n)}
            out.append(b0 | (b1 << 8))
        return out

    for n in (1, 2, 3, 4, 5, 250, 4800):
        assert memmap.pattern_checksum(n) == sum(words(n)) & 0xFFFFFFFF
        assert [memmap.pattern_word(k) for k in range(min(n, 8))] == words(min(n, 8))
    # values read back from the hardware (the BIOS's mem_read of capture_checksum)
    assert memmap.pattern_checksum(4800) == 0x0B2AA480
    assert memmap.pattern_checksum(250) == 0x00945AB4
    assert memmap.pattern_checksum(14_680_064) == 0x67400000
    assert memmap.capture_words(19200) == 4800 and memmap.capture_words(1) == 1 and memmap.capture_words(0) == 1
    assert memmap.pattern_word(0) | (memmap.pattern_word(1) << 16) == 0x76543210


def test_capture_wrapper_uses_the_verified_front_end():
    text = (LITEX_DIR / "cores" / "glonass.py").read_text(encoding="utf-8")
    assert '"capture_stream"' in text and "p_SAMPLE_ON_FALLING=1" in text
    assert "p_INT_ACC_INC=2, p_INT_ACC_MOD=5" in text  # 48 MHz * 2/5 = 19.2 MSPS
    for f in ("max2769b_spi.v", "clk_counter.v", "pll_96.v", "test_pattern.v", "async_fifo.v", "adc_capture.v",
              "capture_stream.v", "max2769b_regs.vh"):
        assert f'"{f}"' in text
        assert (REPO / "gateware" / "rtl" / f).exists()
    rtl = (REPO / "gateware" / "rtl" / "capture_stream.v").read_text(encoding="utf-8")
    assert "always @(negedge clk_adc) adc_s <= adc_pins;" in rtl
    assert "wire [3:0] adc_pins = {adc_i1, adc_i0, adc_q1, adc_q0};" in rtl
    assert "adc_nibble_packer" in rtl and "async_fifo" in rtl


def test_soc_driver_refuses_paths_with_spaces(soc):
    with pytest.raises(SystemExit):
        soc.main(["--output-dir", str(REPO / "gateware" / "build" / "litex soc")])


# ------------------------------------------------------------------------------- BRAM capture buffer
def test_bram_capture_buffer_constants(memmap):
    assert memmap.CAPTURE_BRAM_SIZE == 32 * 1024 and memmap.CAPTURE_BRAM_SAMPLES == 65_536
    assert memmap.CAPTURE_BRAM_SIZE & (memmap.CAPTURE_BRAM_SIZE - 1) == 0  # Wishbone region: power of two
    assert "#define GLONASS_CAPTURE_BRAM_SIZE      0x00008000UL" in memmap.c_header()


def test_capture_wrapper_has_the_bram_sink_and_stream_checker():
    text = (LITEX_DIR / "cores" / "glonass.py").read_text(encoding="utf-8")
    assert "class StreamPatternChecker" in text and "self._stream_errors" in text and "self._stored_bytes" in text
    assert 'autocsr_exclude = {"mem"}' in text  # the buffer must not become a CSR memory
    assert "SoCRegion(origin=memmap.CAPTURE_BASE, size=capture_bram_bytes" in text
    soc_text = (LITEX_DIR / "soc.py").read_text(encoding="utf-8")
    assert '"--capture-ram"' in soc_text and "GLONASS_CAPTURE_BUF_SIZE" in soc_text


@pytest.mark.skipif(not LITEX_PY.exists(), reason="LiteX venv not installed (LITEX_ENV)")
def test_stream_checker_migen_simulation():
    import subprocess

    r = subprocess.run([str(LITEX_PY), str(LITEX_DIR / "sim_stream_checker.py")], capture_output=True, text=True,
                       timeout=300)
    assert r.returncode == 0, r.stdout + r.stderr
    assert "sim_stream_checker: PASS" in r.stdout


# ------------------------------------------------------------------------------- the SoC definition
def test_soc_docstring_states_the_clock_plan(soc):
    """The file header is what a reader takes the clock plan from: it must match the build."""
    doc = soc.__doc__
    for s in ("VCO 576 MHz", "sys/2 = 24 MHz", "sys/4 = 12 MHz", "--no-flash-boot", "SPIFLASH_SKIP_FREQ_INIT"):
        assert s in doc, s


def test_sdram_phase_defaults_to_the_boards(soc):
    """The SDRAM clock's phase comes from the board profile (Sdram.phase_deg) unless --sdram-phase gives one."""
    import inspect

    assert soc.memmap.board().sdram.phase_deg == 90.0
    assert inspect.signature(soc.make_soc).parameters["sdram_phase"].default is None
    assert "sdram_phase = B.sdram.phase_deg if sdram_phase is None else sdram_phase" in inspect.getsource(soc.make_soc)
    assert re.search(r'"--sdram-phase", type=float, default=(\w+)', inspect.getsource(soc.main)).group(1) == "None"


def test_csr_locations_of_the_identity_check_are_pinned(soc):
    """The firmware's SoC-identity check reads identifier_mem before anything else, so it (and ctrl / uart /
    timer0) must sit at fixed CSR locations whatever cores are added."""
    assert soc.CSR_PINNED == {"ctrl": 0, "identifier_mem": 1, "uart": 2, "timer0": 3}
    assert "csr_map = dict(CSR_PINNED)" in (LITEX_DIR / "soc.py").read_text(encoding="utf-8")
    main_c = (REPO / "firmware" / "gnss" / "main_litex.c").read_text(encoding="utf-8")
    assert main_c.index("soc_matches_build()") < main_c.index("hal_init();")
    assert "CSR_IDENTIFIER_MEM_BASE" in main_c and "CONFIG_CPU_RESET_ADDR" in main_c


# --------------------------------------------------------------------------------- the build driver
def test_build_gateware_gates_fw9_and_timing_before_ecppack(soc, tmp_path, monkeypatch):
    """A design failing FW-9 (or strict timing) never gets a .bit, and a stale .bit from an earlier build is
    removed first."""
    gw = tmp_path / "gateware"
    gw.mkdir()
    (gw / "build_x.sh").write_text("yosys -q x.ys\nnextpnr-ecp5 --json x.json --seed 1 --timing-allow-fail\n"
                                   "ecppack x.config x.bit\n", encoding="utf-8")
    (gw / "x.bit").write_bytes(b"old bitstream")
    calls = []

    def fake_run_logged(cmd, cwd, log, timeout=3600):
        calls.append(cmd.split()[0])
        if cmd.startswith("yosys"):
            (gw / "x.json").write_text('{"creator": "t", "modules": {}}', encoding="utf-8")
        else:
            (gw / "x.config").write_text("cfg", encoding="utf-8")
            log.write("Info: Max frequency for clock 'sys': 60.00 MHz (PASS at 48.00 MHz)\n")
        return 0

    class FakeBuild:
        problems = ["EHXPLLL p VCO: 800 MHz is forbidden outright"]

        def fw9_check(self, board, netlist, text):
            calls.append("fw9_check")
            return list(self.problems)

        def fw9_check_litex_flash(self, build_dir, board):
            calls.append("fw9_check_litex_flash")
            return []

        def run_ecppack(self, *a):
            calls.append("ecppack")
            (gw / "x.bit").write_bytes(b"new")
            return True

    fb = FakeBuild()
    monkeypatch.setattr(soc, "run_logged", fake_run_logged)
    monkeypatch.setattr(soc, "_load_buildpy", lambda: fb)
    with pytest.raises(SystemExit, match="FW-9 clock rule violated -- no bitstream produced"):
        soc.build_gateware(gw, "x", 1, timing_strict=True)
    assert calls == ["yosys", "nextpnr-ecp5", "fw9_check", "fw9_check_litex_flash"] and not (gw / "x.bit").exists()

    # timing FAIL with strict timing: no ecppack either
    calls.clear()
    fb.problems = []

    def failing_timing(cmd, cwd, log, timeout=3600):
        fake_run_logged(cmd, cwd, log, timeout)
        if cmd.startswith("nextpnr"):
            log.write("Info: Max frequency for clock 'sys': 40.00 MHz (FAIL at 48.00 MHz)\n")
        return 0

    monkeypatch.setattr(soc, "run_logged", failing_timing)
    with pytest.raises(SystemExit, match="timing FAILED"):
        soc.build_gateware(gw, "x", 1, timing_strict=True)
    assert "ecppack" not in calls
    # ... but allowed with --timing-allow-fail, and a clean design gets its .bit
    calls.clear()
    soc.build_gateware(gw, "x", 1, timing_strict=False)
    assert calls[-3:] == ["fw9_check", "fw9_check_litex_flash", "ecppack"] and (gw / "x.bit").read_bytes() == b"new"


@pytest.mark.parametrize("script, stop", [("build_glonass_soc.bat", "exit /b 1"), ("build_glonass_soc.sh", "exit 1")])
def test_the_generated_build_script_is_replaced(soc, tmp_path, script, stop):
    """LiteX's own script builds with --timing-allow-fail and seed 1: after soc.py's run it refuses to run, and only
    records the commands that were used."""
    f = tmp_path / script
    f.write_text("nextpnr-ecp5 --json x --timing-allow-fail --seed 1\n")
    soc.replace_litex_script(tmp_path, "glonass_soc", ["yosys -l a.rpt a.ys",
                                                       "nextpnr-ecp5 --json x --seed 2 --router router1"])
    text = f.read_text()
    assert stop in text.splitlines() and "--seed 2 --router router1" in text
    assert not any(l.startswith("nextpnr") for l in text.splitlines())  # nothing runs nextpnr any more


def test_identifier_tag_separates_seeds_targets_and_options(soc):
    """Builds started together share LiteX's timestamp: the tag keeps their identifiers apart."""
    base = dict(build=True, no_compile_gateware=False, target="live", xip_sram_size=soc.memmap.XIP_SRAM_SIZE, seed=3)
    for change, tag in (
            ({}, "live seed 3"),
            (dict(target="harness", xip_sram_size=0xC000), "harness sram48k seed 3"),
            (dict(seed=4, xip_flash_36mhz=True), "live flash36 seed 4"),
            (dict(main_ram="sdram", sdram_phase=45.0, host_link="mcu_spi"), "live sdram ph45 mcu seed 3"),
            (dict(main_ram="sdram", no_clkout_wdog=True, no_flash_master=True), "live sdram no-wdog no-fm seed 3")):
        assert soc._ident_tag(SimpleNamespace(**{**base, **change}), 2) == tag
    # no tag without a place-and-route run, or without a correlator
    assert soc._ident_tag(SimpleNamespace(**{**base, "build": False}), 2) == ""
    assert soc._ident_tag(SimpleNamespace(**{**base, "no_compile_gateware": True}), 2) == ""
    assert soc._ident_tag(SimpleNamespace(**base), 0) == ""


# ----------------------------------------------------------------------------------- capture, at RTL level
def _iverilog_available() -> bool:
    import shutil

    return bool(shutil.which("iverilog")) or (devpaths.oss_cad_suite() / "bin" / "iverilog.exe").exists()


@pytest.mark.skipif(not (LITEX_PY.exists() and _iverilog_available()),
                    reason="LiteX venv (LITEX_ENV) or iverilog (OSS_CAD_SUITE) not installed")
def test_sample_capture_rtl_restart_overflow_and_bad_base():
    """SampleCapture (Migen -> Verilog) + the real capture_stream.v under iverilog: a restart at every word phase,
    a sink stall longer than the FIFO, a rejected start during a capture; null sink and LiteDRAM native-port sink
    (gateware/litex/sim_capture_rtl.py)."""
    import subprocess

    r = subprocess.run([str(LITEX_PY), str(LITEX_DIR / "sim_capture_rtl.py")], capture_output=True, text=True,
                       timeout=1800)
    assert r.returncode == 0, r.stdout + r.stderr
    out = r.stdout
    assert "sim_capture_rtl: PASS" in out
    for tag in ("null", "sdram"):
        assert f"[{tag}] restart: 20/20 phases ok" in out
        assert f"[{tag}] badbase: rejected start left the running capture intact" in out
        assert re.search(rf"\[{tag}\] stall: finished, \d+ words written \+ [1-9]\d* dropped = 10000", out)
