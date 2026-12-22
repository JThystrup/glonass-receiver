"""Every RTL testbench (gateware/sim/tb_*.v) runs from pytest.

gateware/sim/run_all.sh compiles each tb_*.v with Icarus Verilog, runs it, and also runs the documented negative checks
(tb_adc_capture with the sampling edge flipped, tb_corr_wb_async with clk_adc 5000 ppm off clk96/5: both must FAIL).
A bench that no test runs would rot unnoticed, so the first test here refuses one.

The bit-exact vector regressions (sim/vfe, sim/corr) are tests/test_frontend_sim.py and tests/test_corr_rtl.py.
"""
from __future__ import annotations

import os
import re
import shutil
import subprocess
from pathlib import Path

import pytest

from glonass import devpaths

REPO = Path(__file__).resolve().parents[1]
SIM = REPO / "gateware" / "sim"
OSS = devpaths.oss_cad_suite()

# testbench -> the test module that already runs it
ELSEWHERE = {
    "tb_glonass_code": "test_glonass_code_vector.py",
    "tb_max2769b_spi": "test_max2769b_rom.py",
}
# testbench -> negative checks run_all.sh adds for it (each must be reported as a PASS line)
NEGATIVE = {"tb_adc_capture": ["tb_adc_capture_neg"], "tb_corr_wb_async": ["tb_corr_wb_async_neg"]}
FAST = ["tb_adc_capture", "tb_async_fifo", "tb_capture_stream", "tb_sample_hub",  # seconds each
        "tb_corr_wb", "tb_vfe_wb",      # the Wishbone wrappers of the correlator and the virtual front end
        "tb_pps_gen", "tb_pps_chain",   # the PPS output
        "tb_max2769b_wdog"]             # the CLKOUT watchdog, seven scenarios: ~20 s
SLOW = ["tb_corr_wb_async"]             # ~80 s


def _iverilog():
    return shutil.which("iverilog") or (str(OSS / "bin" / "iverilog.exe") if (OSS / "bin" / "iverilog.exe").exists() else None)


def _run(tb: str):
    bash = shutil.which("bash") or "C:/Program Files/Git/bin/bash.exe"
    env = dict(os.environ)
    env["PATH"] = os.pathsep.join([str(OSS / "bin"), str(OSS / "lib"), env.get("PATH", "")])
    env["RUN_ALL_VECTORS"] = "0"
    return subprocess.run([bash, str(SIM / "run_all.sh"), tb], capture_output=True, text=True, env=env,
                          timeout=1800)


def test_every_testbench_runs_from_pytest():
    """A new tb_*.v must be added to FAST / SLOW (or to a module listed in ELSEWHERE)."""
    benches = sorted(p.stem for p in SIM.glob("tb_*.v"))
    assert benches, SIM
    missing = [b for b in benches if b not in ELSEWHERE and b not in FAST and b not in SLOW]
    assert not missing, f"testbenches no pytest runs: {missing}"
    for tb, mod in ELSEWHERE.items():
        assert tb in (REPO / "tests" / mod).read_text(encoding="utf-8"), (tb, mod)


def _check(tb: str):
    r = _run(tb)
    out = r.stdout + r.stderr
    n = 1 + len(NEGATIVE.get(tb, []))
    assert r.returncode == 0 and f"{n} passed, 0 failed" in r.stdout, out[-4000:]
    for name in [tb] + NEGATIVE.get(tb, []):
        assert re.search(r"^\s*PASS\s+%s\b" % re.escape(name), r.stdout, re.M), (name, out[-4000:])


@pytest.mark.skipif(_iverilog() is None, reason="iverilog not installed (OSS_CAD_SUITE, or on the PATH)")
@pytest.mark.parametrize("tb", FAST)
def test_testbench_passes(tb):
    _check(tb)


@pytest.mark.slow
@pytest.mark.skipif(_iverilog() is None, reason="iverilog not installed (OSS_CAD_SUITE, or on the PATH)")
@pytest.mark.parametrize("tb", SLOW)
def test_slow_testbench_passes(tb):
    _check(tb)
