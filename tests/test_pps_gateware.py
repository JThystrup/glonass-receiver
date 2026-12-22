"""The PPS output's gateware side (interface v1.1): gateware/rtl/pps_gen.v, sample_hub.v's write index,
gateware/litex/cores/pps.py, soc.py --pps-pin.

The behaviour is in two Icarus benches run by tests/test_rtl_testbenches.py (default tier): tb_pps_gen.v (the
core: edge on the target, width, LATE incl. the 2^47 boundary, re-arm, period, OUTPUT_EN / INVERT /
asynchronous clear, CSR crossing, 32-bit carry, 2^48 wrap, RUNNING, harness configuration) and tb_pps_chain.v
(sample_hub + corr_wb / corr_top + pps_gen with the live clocking: the write index equals corr_top's g sample
for sample, the edge lands on the write of sample `target`).  Here: the interface as written down (CSR order,
the v1.1 points, the CSR location), the SoC options, and one generated SoC with the output on TP6 (D5).
"""
from __future__ import annotations

import importlib.util
import os
import re
import subprocess
import sys
from argparse import Namespace
from pathlib import Path

import pytest

from glonass import boards, devpaths

REPO = Path(__file__).resolve().parents[1]
LITEX_DIR = REPO / "gateware" / "litex"
RTL = REPO / "gateware" / "rtl"
LITEX_PY = devpaths.litex_python()
OSS = devpaths.oss_cad_suite()


def _load(name: str, path: Path):
    if str(LITEX_DIR) not in sys.path:
        sys.path.insert(0, str(LITEX_DIR))
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    spec.loader.exec_module(mod)
    return mod


def test_csr_bank_is_the_interface():
    """CSR names and order exactly as the shared interface lists them; width resets to 100 ms of samples;
    status bits 0 / 1 / 2 / 8..31; the bank pinned at location 12 (11 is the SDRAM SoC's sdram)."""
    src = (LITEX_DIR / "cores" / "pps.py").read_text(encoding="utf-8")
    regs = re.findall(r"self\._(\w+) = CSR(?:Storage|Status)\(", src)
    assert regs == ["target_lo", "target_hi", "width", "period", "ctrl", "arm", "status", "last_lo", "last_hi"]
    assert "CSRStorage(32, reset=WIDTH_RESET" in src and "WIDTH_RESET = 1_920_000" in src
    for field, off, size in (("armed", 0, 1), ("late", 1, 1), ("running", 2, 1), ("fired", 8, 24)):
        assert re.search(rf'CSRField\("{field}", size={size}, offset={off}', src), field
    assert 'CSRField("output_en", size=1' in src and 'CSRField("invert", size=1' in src
    assert "i_arm=self._arm.re" in src  # any write arms
    assert "Cat(self._target_lo.storage, self._target_hi.storage[0:16])" in src  # target mod 2^48
    memmap = _load("memmap", LITEX_DIR / "memmap.py")
    assert memmap.CSR_PINNED_GLONASS["pps"] == 12 and 11 not in memmap.CSR_PINNED_GLONASS.values()


def test_interface_v11_is_written_down():
    """The five v1.1 points are in cores/pps.py's docstring (and the RTL says the same)."""
    doc = (LITEX_DIR / "cores" / "pps.py").read_text(encoding="utf-8").split('"""')[1]
    for s in ("Only target mod 2^48 is used", "(target - count) mod 2^48 lies in [1, 2^47)",
              "RISING edge of CLKOUT", "half a CLKOUT period (26.04 ns) after the FALLING edge",
              "RUNNING = 0", "cdc_drops", "SAMPLE_DROP", "CTRL.EN = 0", "live_drops", "Harness SoCs"):
        assert s in doc, s
    rtl = (RTL / "pps_gen.v").read_text(encoding="utf-8")
    assert "wire        future  = (d != 48'd0) & ~d[47];" in rtl  # [1, 2^47) on 48 bits
    assert "wire        hit     = armed & s_valid & (s_index == t_target);" in rtl
    assert re.search(r"OFS1P3DX #\(\.GSR\(\"ENABLED\"\)\) u_pin \(\.SCLK\(sclk\), \.SP\(1'b1\), \.CD\(~en_q\)", rtl)
    hub = (RTL / "sample_hub.v").read_text(encoding="utf-8")
    assert "output wire        wr_valid," in hub and "output reg  [47:0] wr_index" in hub
    assert "else if (arm_sync[1] & ~arm_sync[2]) wr_index <= count;" in hub
    assert "assign wr_valid = arm_sync[2] & ~lf_full;" in hub and ".wr_en(arm_sync[2])" in hub
    assert "arm <= live_on & ~clear & (arm | (hold_ok & lf_empty));" in hub


def test_wiring_live_on_clkout_harness_on_sys():
    core = (LITEX_DIR / "cores" / "glonass.py").read_text(encoding="utf-8")
    assert 'PPSGen(pps_pad, clk_adc, hub.wr_valid, hub.wr_index, Constant(1, 1), memmap.SYS_CLK_HZ)' in core
    assert 'PPSGen(pps_pad, ClockSignal("sys"), hub.valid, hub.index, hub.valid, memmap.SYS_CLK_HZ)' in core
    assert "o_wr_valid=self.wr_valid, o_wr_index=self.wr_index" in core
    assert "RTL_FILES_PPS" in core and (RTL / "pps_gen.v").is_file()
    assert (REPO / "gateware" / "sim" / "models" / "OFS1P3DX.v").is_file()  # the bench's pad register


def test_soc_options():
    """--pps-pin: the board's default without it, an identifier tag with it; receiver SoCs only."""
    soc = _load("glonass_litex_soc_pps", LITEX_DIR / "soc.py")
    memmap = sys.modules["memmap"]
    base = dict(build=True, no_compile_gateware=False, target="live", xip_sram_size=0xC000, xip_flash_36mhz=False,
                main_ram="xip", sdram_phase=None, host_link=None, seed=2)
    assert soc._ident_tag(Namespace(**base, pps_pin=None), 2) == "live sram48k seed 2"  # default builds keep theirs
    assert soc._ident_tag(Namespace(**base, pps_pin="D5"), 2) == "live sram48k pps-d5 seed 2"
    assert soc._ident_tag(Namespace(**base, pps_pin="none"), 2) == "live sram48k pps-none seed 2"
    assert memmap.XIP_SRAM_SIZE != 0xC000
    text = (LITEX_DIR / "soc.py").read_text(encoding="utf-8")
    assert 'ap.add_argument("--pps-pin", default=None,' in text and "pps_pin=args.pps_pin" in text
    assert "pps = B.pps_pin(pps_pin, host_link)" in text  # glonass/boards.py decides (tests/test_boards.py)


def _soc_py(*args, timeout=900):
    env = dict(os.environ)
    env["PATH"] = os.pathsep.join([str(LITEX_PY.parent), str(OSS / "bin"), str(OSS / "lib"), env.get("PATH", "")])
    env.pop("PYTHONHOME", None)
    return subprocess.run([str(LITEX_PY), str(LITEX_DIR / "soc.py"), *args], capture_output=True, text=True,
                          env=env, timeout=timeout, cwd=str(REPO))


@pytest.mark.skipif(not LITEX_PY.exists(), reason="LiteX venv not installed (LITEX_ENV)")
def test_generated_soc_and_refusals():
    """With the STM32 link the PPS is on D5, clocked by CLKOUT; "none" leaves the core out; and the generator refuses
    what cannot work."""
    out = devpaths.build("pps_pytest", "live_mcu")
    if " " in str(out):
        pytest.skip("output path has a space")
    gen = ("--build", "--no-compile-software", "--no-compile-gateware")
    r = _soc_py("--target", "live", "--host-link", "mcu_spi", "--output-dir", str(out), *gen)
    assert r.returncode == 0, r.stdout[-3000:] + r.stderr[-3000:]
    lpf = (out / "gateware" / "glonass_soc.lpf").read_text(encoding="utf-8")
    assert 'LOCATE COMP "pps0" SITE "D5";' in lpf
    csv = (out / "csr.csv").read_text(encoding="utf-8")
    assert "csr_base,pps,0xf0006000" in csv and "constant,glonass_pps_ball,D5" in csv
    assert "constant,glonass_pps_on_clkout,1" in csv
    r = _soc_py("--target", "live", "--host-link", "mcu_spi", "--pps-pin", "none", "--output-dir", str(out) + "_none", *gen)
    assert r.returncode == 0, r.stdout[-3000:] + r.stderr[-3000:]
    assert "pps" not in Path(str(out) + "_none", "csr.csv").read_text(encoding="utf-8")
    assert '"pps0"' not in Path(str(out) + "_none", "gateware", "glonass_soc.lpf").read_text(encoding="utf-8")
    for args, msg in ((("--target", "live", "--pps-pin", "D5"), "free only with --host-link mcu_spi"),
                      (("--target", "live", "--host-link", "mcu_spi", "--pps-pin", "A1"), "no PPS ball"),
                      (("--main-ram", "bram", "--capture-ram", "bram", "--pps-pin", "D5"), "receiver SoCs only")):
        r = _soc_py(*args, "--output-dir", str(out) + "_x", *gen)
        assert r.returncode != 0 and msg in (r.stdout + r.stderr), (args, r.stdout[-1500:] + r.stderr[-1500:])
