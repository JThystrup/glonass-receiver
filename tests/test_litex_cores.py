"""The receiver's hardware blocks as LiteX cores: the correlator, the virtual front end and the sample hub, and the
register map the firmware sees (gateware/litex/glonass_map.md).

* the register tables in gateware/litex/memmap.py (which writes glonass_regs.h) equal the RTL's localparams
  (corr_top.v, sim_frontend.v), and so does the address arithmetic of the per-channel windows
* the build targets (memmap.TARGETS), their clocks and the pinned CSR pages
* the firmware's side of the same map: its word addresses and its start sequence (glonass_map.md 7)
* gen_corr_vectors.py --max-ch 10 renumbers channels only
* with the LiteX venv: a harness SoC, generated without the FPGA tools, has the documented memory regions, CSRs,
  interrupt, pins and headers

The Verilog testbenches of these blocks run in tests/test_rtl_testbenches.py.
"""

from __future__ import annotations

import importlib.util
import os
import re
import subprocess
import sys
from fractions import Fraction
from pathlib import Path

import pytest

from glonass import boards, devpaths

REPO = Path(__file__).resolve().parents[1]
LITEX_DIR = REPO / "gateware" / "litex"
RTL = REPO / "gateware" / "rtl"
SIM = REPO / "gateware" / "sim"
GNSS = REPO / "firmware" / "gnss"
OSS = devpaths.oss_cad_suite()
LITEX_PY = devpaths.litex_python()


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


# --------------------------------------------------------------------------- register tables = RTL
def _localparams(path: Path, width_re: str) -> dict[str, int]:
    text = path.read_text(encoding="utf-8")
    out = {}
    for m in re.finditer(r"localparam\s+(?:\[[^\]]+\]\s+)?(A_\w+\s*=\s*[^;]+);", text):
        for part in m.group(1).split(","):
            k, v = part.split("=")
            v = v.strip()
            mm = re.fullmatch(width_re, v)
            if mm:
                out[k.strip()] = int(mm.group(1), 16)
    return out


def test_corr_register_table_matches_rtl(memmap):
    rtl = _localparams(RTL / "corr_top.v", r"\d+'h([0-9A-Fa-f]+)")
    names = {"A_ID": "ID", "A_CAPS": "CAPS", "A_CTRL": "CTRL", "A_STATUS": "STATUS", "A_SCNT_LO": "SAMPLE_LO",
             "A_SCNT_HI": "SAMPLE_HI", "A_PENDING": "DUMP_PENDING", "A_OVERRUN": "DUMP_OVERRUN",
             "A_IRQ_MASK": "IRQ_MASK", "A_BANK": "DUMP_BANK", "A_SNAP": "SNAP", "A_SNAP_LO": "SNAP_LO",
             "A_SNAP_HI": "SNAP_HI", "A_CH_EN": "CH_ENABLED", "A_LD_PEND": "LD_PENDING",
             "A_CM_PEND": "CM_PENDING", "A_DIS_PEND": "DIS_PENDING"}
    assert set(rtl) == set(names), rtl
    for a, n in names.items():
        assert memmap.CORR_REGS[n] == rtl[a], n
    text = (RTL / "corr_top.v").read_text(encoding="utf-8")
    assert "is_snap   = (bus_addr[9:6] == 4'b0001)" in text          # 0x040..0x07F
    assert "is_cfg    = (bus_addr[9:8] == 2'b01)" in text            # 0x100..0x1FF
    assert "is_mbox   = bus_addr[9]" in text                         # 0x200..0x3FF
    assert (memmap.CORR_SNAPSHOT_BASE, memmap.CORR_CHCFG_BASE, memmap.CORR_MAILBOX_BASE) == (0x40, 0x100, 0x200)
    params = (RTL / "corr_params.vh").read_text(encoding="utf-8")
    assert int(re.search(r"`define CORR_ID\s+32'h([0-9A-Fa-f]+)", params)[1], 16) == memmap.CORR_ID == 0x434F5202


def test_vfe_register_table_matches_rtl(memmap):
    text = (RTL / "sim_frontend.v").read_text(encoding="utf-8")
    rtl = {k: int(v, 16) for k, v in re.findall(r"localparam (A_\w+)\s*=\s*8'h([0-9A-Fa-f]+);", text)}
    alias = {"SAMPLE_CNT_LO": "SCNT_LO", "SAMPLE_CNT_HI": "SCNT_HI"}
    assert {("A_" + alias.get(k, k)): v for k, v in memmap.VFE_REGS.items()} == rtl
    assert "16'h5346" in text
    assert memmap.vfe_id(10) == 0x53460A21


def test_c_regs_header_address_math(memmap):
    h = memmap.c_regs_header(2, 10, "harness")
    assert "#define GLONASS_CORR_BASE_ADDR       0x82000000UL" in h
    assert "#define GLONASS_VFE_BASE_ADDR        0x82001000UL" in h
    assert "#define GLONASS_CORR_N_CH            10" in h
    assert "#define CORR_DUMP_PENDING             0x018u" in h
    assert "#define VFE_SAMPLE_CNT_LO             0x018u" in h

    def ev(expr: str, **kw) -> int:
        return eval(re.sub(r"(\d+|0x[0-9A-Fa-f]+)u", r"\1", expr), {}, kw)

    snap = re.search(r"#define CORR_SNAPSHOT\(c, j\)\s+(\(.*\))", h).group(1)
    cfg = re.search(r"#define CORR_CHCFG\(c, w\)\s+(\(.*\))", h).group(1)
    mbox = re.search(r"#define CORR_MAILBOX\(c, b, w\)\s+(\(.*\))", h).group(1)
    for c in range(10):
        for j in range(4):
            assert ev(snap, c=c, j=j) == 4 * (0x040 + 4 * c + j)
        for w in range(14):
            assert ev(cfg, c=c, w=w) == 4 * (0x100 + 16 * c + w)
        for b in range(2):
            for w in range(16):
                assert ev(mbox, c=c, b=b, w=w) == 4 * (0x200 + 32 * c + 16 * b + w)
    assert "GLONASS_VFE_BASE_ADDR" not in memmap.c_regs_header(2, 0, "live")


# ------------------------------------------------------------------------- targets, clocks, CSR pages
def test_targets_and_clocks(memmap):
    build = _load("glonass_gateware_build_cores", REPO / "gateware" / "build.py")
    assert set(memmap.TARGETS) == {"harness", "live"}
    h, lv = memmap.TARGETS["harness"], memmap.TARGETS["live"]
    assert h["vfe_channels"] >= 9 and h["vfe_channels"] % 2 == 0 and lv["vfe_channels"] == 0
    assert h["corr_engines"] * 5 >= 10 and lv["corr_engines"] * 5 >= 10
    # the correlator clock is an output of the sys PLL (glonass/boards.py), 96 MHz: FW-9 clean, unlike 100
    clk96, = boards.CARRIER.sys_pll.role_hz("clk96")
    assert clk96 == memmap.CORR_CLK_HZ == 96_000_000
    assert build.fw9_verdict(Fraction(clk96) / 1_000_000, "clk96", "carrier") is None
    crg = (LITEX_DIR / "cores" / "crg.py").read_text(encoding="utf-8")
    assert 'p_CLKOS_DIV=div["CLKOS"]' in crg and "self.cd_clk96.clk.eq(clkos)" in crg


def test_bus_windows_interrupt_and_csr_pages(memmap):
    assert memmap.CORR_BASE >= 0x8000_0000 and memmap.VFE_BASE >= 0x8000_0000  # VexRiscv's uncached IO region
    assert memmap.CORR_BASE % memmap.CORR_SIZE == 0 and memmap.VFE_BASE % memmap.VFE_SIZE == 0
    assert memmap.CORR_IRQ not in (0, 1)  # LiteX's uart and timer0
    pins = memmap.CSR_PINNED_GLONASS
    assert len(set(pins.values())) == len(pins) and min(pins.values()) == 4  # after ctrl/ident/uart/timer0


# ----------------------------------------------------------------------------------------------- RTL
def test_rtl_and_benches_are_in_the_tree():
    for f in ("corr_top.v", "corr_engine.v", "corr_params.vh", "corr_code_rom.vh", "sim_frontend.v",
              "sf_lane.v", "sf_noise.v", "sf_trig_rom.v", "sim_frontend_tables.vh", "sim_frontend_trig.vh",
              "corr_wb.v", "vfe_wb.v", "sample_hub.v"):
        assert (RTL / f).exists(), f
    for f in ("corr/tb_corr.v", "corr/run_corr.sh", "corr/gen_corr_vectors.py", "vfe/tb_sim_frontend.v",
              "vfe/run_vfe.sh", "vfe/gen_vectors.py", "tb_corr_wb.v", "tb_corr_wb_async.v", "tb_vfe_wb.v",
              "tb_sample_hub.v"):
        assert (SIM / f).exists(), f


def test_live_source_is_the_conjugate_of_the_adc(memmap):
    """The MAX2769B's I/Q stream is spectrally mirrored, so the hub's LIVE source emits conj(sample): the Q sign bit
    (bit 1 of the sample, glonass/capture_format.py BIT_Q1) flipped, nothing else.  The virtual front end, the test
    pattern and the zero source stay untouched.  The behaviour itself is in tb_sample_hub.v, T1..T3."""
    from glonass import capture_format as cf

    hub = (RTL / "sample_hub.v").read_text(encoding="utf-8")
    assert "parameter LIVE_Q_INVERT = 1" in hub
    assert "localparam [3:0] LIVE_XOR = (LIVE_Q_INVERT != 0) ? 4'b0010 : 4'b0000;" in hub
    assert cf.BIT_Q1 == 1 and 1 << cf.BIT_Q1 == 0b0010
    # live samples leave the hub only while it is armed, so that the PPS output's write index counts the same ones
    assert "S_LIVE: begin nv = live_on & arm & ~lf_empty; ns = lf_data ^ LIVE_XOR; end" in hub
    for src in ("S_VFE:  begin nv = vfe_valid;           ns = vfe_sample; end", "ns = pat; end"):
        assert src in hub, src  # the harness sources stay bit-exact
    assert memmap.LIVE_Q_INVERT == 1
    core = (LITEX_DIR / "cores" / "glonass.py").read_text(encoding="utf-8")
    assert "p_LIVE_Q_INVERT=_p32(memmap.LIVE_Q_INVERT)" in core
    assert 'soc.add_constant("GLONASS_LIVE_Q_INVERT", memmap.LIVE_Q_INVERT)' in core
    # conj() of a sign/magnitude nibble is exactly the Q sign flip
    import numpy as np

    n = np.arange(16, dtype=np.uint8)
    assert np.array_equal(cf.decode_levels(n ^ 0b0010), np.conj(cf.decode_levels(n)))


def test_pacer_runs_only_for_the_paced_sources():
    """sample_hub.v's 2-of-5 pacer is a clean 9.6 MHz pattern with harmonics on the GLONASS band (gateware/build.py,
    FW-9): it stands still while the live source streams."""
    hub = (RTL / "sample_hub.v").read_text(encoding="utf-8")
    assert "if (run && (src != S_LIVE)) acc <= pace ? (acc_sum - MOD_W) : acc_sum;" in hub


def test_correlator_interrupt_leaves_clk96_through_a_register():
    """A combinational level sampled by the sys clock could be caught in a glitch: corr_wb.v registers it on clk96
    first.  tb_corr_wb_async.v drives the crossing."""
    wb = (RTL / "corr_wb.v").read_text(encoding="utf-8")
    assert "irq96_q <= rst96 ? 1'b0 : irq96;" in wb and "{irq_sync[0], irq96_q}" in wb


def test_corr_vectors_max_ch_renumbers_only(tmp_path):
    sys.path.insert(0, str(SIM / "corr"))
    import gen_corr_vectors as g

    a = g.generate(tmp_path / "a", seconds=0.004, seed=1)
    b = g.generate(tmp_path / "b", seconds=0.004, seed=1, max_ch=10)
    ea = (a["expected"]).read_text().splitlines()
    eb = (b["expected"]).read_text().splitlines()
    remap = {f"{k:02d}": f"{v:02d}" for k, v in g.CH_REMAP_10.items()}
    ea2 = sorted(remap.get(l[:2], l[:2]) + l[2:] for l in ea)
    assert ea2 == eb and len(eb) > 5
    assert all(int(l[:2]) < 10 for l in eb)
    assert a["samples"].read_bytes() == b["samples"].read_bytes()


# -------------------------------------------------------------------- the firmware's side of the map
def test_start_sequence_order_follows_the_map():
    """gnss.c start_stream: hub stop -> VFE primed -> hub clear -> correlator reset + EN -> hub run -> VFE RUN
    (gateware/litex/glonass_map.md 7)."""
    src = (GNSS / "gnss.c").read_text(encoding="utf-8")
    body = src[src.index("static void start_stream(void)"):src.index("void gnss_init(void)")]
    harness = body[body.index("#if GNSS_HARNESS"):body.index("#else")]
    order = ["hal_stream(HAL_STREAM_STOP)", "player_prime()", "hal_stream(HAL_STREAM_CLEAR)", "corr_reset(1)",
             "hal_stream(HAL_STREAM_RUN)", "player_run()"]
    pos = [body.index(order[0])] + [harness.index(o) + body.index(harness) for o in order[1:]]
    assert pos == sorted(pos), dict(zip(order, pos))
    live = body[body.index("#else"):body.index("#endif")]
    assert live.index("HAL_STREAM_CLEAR") < live.index("corr_reset(1)") < live.index("HAL_STREAM_RUN")


def test_hal_uses_the_hub_and_the_capture_latch():
    src = (GNSS / "hal_litex.c").read_text(encoding="utf-8")
    assert "samplehub_control_write" in src and "HUB_CLEAR 8u" in src and "HUB_SRC 1u" in src
    assert "capture_start_sample_hi_read" in src and "0x80000000u" in src  # valid bit honoured
    for f in (GNSS / "host" / "hal_host.c", GNSS / "host" / "gnss_bench.c"):
        assert "void hal_stream(uint32_t op)" in f.read_text(encoding="utf-8")


def test_firmware_word_addresses_are_the_maps(memmap):
    """corr.h's word addresses = the table's byte offsets / 4, and the mailbox at 0x800 + 128 c + 64 b."""
    corr_h = (GNSS / "corr.h").read_text(encoding="utf-8")
    fw = {k: int(v, 16) for k, v in re.findall(r"^#define CORR_A_(\w+) 0x([0-9A-Fa-f]+)u$", corr_h, re.M)}
    alias = {"PENDING": "DUMP_PENDING", "OVERRUN": "DUMP_OVERRUN", "BANK": "DUMP_BANK"}
    assert len(fw) >= 15
    for name, word in fw.items():
        assert memmap.CORR_REGS[alias.get(name, name)] == word, name
    assert "(0x200u + 32u * (uint32_t)(c) + 16u * (uint32_t)(b))" in corr_h
    assert "(0x100u + 16u * (uint32_t)(c) + (uint32_t)(w))" in corr_h


# --------------------------------------------------------------------------------- a generated SoC
@pytest.fixture(scope="module")
def harness_soc():
    """The harness target, generated only: no software, no FPGA tools."""
    if not LITEX_PY.exists():
        pytest.skip("LiteX venv not installed (LITEX_ENV)")
    out = devpaths.build("litex_cores_pytest", "harness_gen")
    if " " in str(out):
        pytest.skip("output path has a space")
    env = dict(os.environ)
    env["PATH"] = os.pathsep.join([str(LITEX_PY.parent), str(OSS / "bin"), str(OSS / "lib"), env.get("PATH", "")])
    env.pop("PYTHONHOME", None)
    r = subprocess.run([str(LITEX_PY), str(LITEX_DIR / "soc.py"), "--target", "harness", "--host-link", "mcu_spi",
                        "--output-dir", str(out), "--no-compile-software", "--no-compile-gateware"],
                       capture_output=True, text=True, env=env, timeout=900)
    assert r.returncode == 0, r.stdout[-3000:] + r.stderr[-3000:]
    return out


def test_harness_target_generates_the_documented_map(harness_soc):
    csv = (harness_soc / "csr.csv").read_text()
    for line in ("memory_region,corr,0x82000000,4096,io", "memory_region,vfe,0x82001000,4096,io",
                 "memory_region,sram,0x10000000,45056,cached", "memory_region,capture_buf,0x40400000,32768,cached",
                 "csr_base,samplehub,0xf0004800", "csr_base,corr,0xf0005000", "csr_base,capture,0xf0002000",
                 "constant,corr_interrupt,2", "constant,glonass_corr_channels,10", "constant,glonass_vfe_channels,10",
                 "csr_register,capture_start_sample_lo,0xf000202c", "csr_register,samplehub_count_lo,0xf0004808",
                 # the PPS output (cores/pps.py): pinned at 12, the harness compares on sys
                 "csr_base,pps,0xf0006000", "csr_register,pps_target_lo,0xf0006000", "csr_register,pps_arm,0xf0006014",
                 "csr_register,pps_status,0xf0006018", "csr_register,pps_last_hi,0xf0006020",
                 "constant,glonass_pps_ball,D5", "constant,glonass_pps_on_clkout,0"):
        assert line in csv, line
    lpf = (harness_soc / "gateware" / "glonass_soc.lpf").read_text()
    assert 'LOCATE COMP "pps0" SITE "D5";' in lpf
    for a in ("IO_TYPE=LVCMOS33", "DRIVE=8", "SLEWRATE=SLOW", "PULLMODE=NONE"):
        assert f'IOBUF PORT "pps0" {a};' in lpf, a
    regs = (harness_soc / "software" / "include" / "generated" / "glonass_regs.h").read_text()
    assert "GLONASS_TARGET_HARNESS" in regs and "GLONASS_VFE_ID_VALUE         0x53460A21UL" in regs


def test_generated_instances_have_32_bit_parameters(harness_soc):
    """Migen writes a small integer parameter as a narrow literal, and N_ENG * N_SLOT then overflows in Verilog."""
    v = (harness_soc / "gateware" / "glonass_soc.v").read_text()
    for inst in ("corr_wb", "vfe_wb", "sample_hub", "pps_gen"):
        m = re.search(inst + r" #\((.*?)\) " + inst, v, re.S)
        assert m, inst
        vals = re.findall(r"\.\w+\s*\(([^)]*)\)", m.group(1))
        assert vals and all(x.strip().startswith("32'") for x in vals), (inst, vals)
    assert "EHXPLLL" in v and "CLKOS_DIV" in v


def _check_headers(inc: Path, harness: bool) -> None:
    """The addresses the firmware has as constants, in one build's generated headers."""
    mem, soc, csr = ((inc / n).read_text() for n in ("mem.h", "soc.h", "csr.h"))
    assert "#define CORR_BASE 0x82000000L" in mem
    assert "#define CORR_INTERRUPT 2" in soc and "#define TIMER0_INTERRUPT 1" in soc
    assert "CSR_SAMPLEHUB_CONTROL_ADDR (CSR_BASE + 0x4800L)" in csr
    assert "CSR_CAPTURE_START_SAMPLE_HI_ADDR (CSR_BASE + 0x2030L)" in csr
    assert "CSR_CORR_CDC_DROPS_ADDR (CSR_BASE + 0x5008L)" in csr
    if harness:
        assert "#define VFE_BASE 0x82001000L" in mem and "GLONASS_VFE_CHANNELS 10" in soc


def test_generated_headers_match_the_firmwares_constants(harness_soc):
    _check_headers(harness_soc / "software" / "include" / "generated", harness=True)


@pytest.mark.parametrize("build", ["carrier_live48_sdram_mcu", "carrier_live48", "carrier_harness48_sdram"])
def test_built_headers_match_the_firmwares_constants(build):
    inc = devpaths.build(build, "software", "include", "generated")
    if not (inc / "mem.h").exists():
        pytest.skip(f"{build} not built")
    _check_headers(inc, harness="harness" in build)
