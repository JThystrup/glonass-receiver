"""Co-simulation: the link gateware (gateware/litex/cores/mculink.py) against the STM32 firmware's own link code
(firmware/stm32/src/link.c as a host DLL) -- gateware/litex/sim_mculink.py's testbench with its STM32 model's
frame logic replaced by the C module (firmware/stm32/host/cosim_mculink.py), run with the LiteX venv.

Default tier: 'quick' (traffic both ways, every counter and frame decision judged by the model, ~40 s).
Slow tier: all of sim_mculink's scenarios plus 'usb_closed' (no host on the CDC port: RXRDY kept, payload
dropped, the FPGA never stalls; then the port opens).
"""

from __future__ import annotations

import importlib.util
import os
import subprocess
import sys
from pathlib import Path

import pytest

from glonass import devpaths

REPO = Path(__file__).resolve().parents[1]
COSIM = REPO / "firmware" / "stm32" / "host" / "cosim_mculink.py"
LITEX_PY = devpaths.litex_python()


def _host():
    spec = importlib.util.spec_from_file_location("stm32_host_cosim_tests", COSIM.parent / "stm32_host.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules["stm32_host_cosim_tests"] = mod
    spec.loader.exec_module(mod)
    return mod


def _cosim(dll: Path, *scenarios: str, timeout: int = 3600) -> str:
    env = dict(os.environ)
    env.pop("PYTHONHOME", None)
    r = subprocess.run([str(LITEX_PY), str(COSIM), "--dll", str(dll), *scenarios], capture_output=True, text=True,
                       env=env, timeout=timeout)
    out = r.stdout + r.stderr
    assert r.returncode == 0 and "cosim_mculink: PASS" in out, out[-4000:]
    assert "ERROR" not in out and "firmware/stm32/src/link.c" in out
    return out


@pytest.fixture(scope="module")
def dll(mingw_gcc):
    return _host().build_dll()


@pytest.mark.skipif(not LITEX_PY.exists(), reason="LiteX venv not installed (LITEX_ENV)")
def test_gateware_against_the_firmware_link_code(dll):
    out = _cosim(dll, "quick")
    assert "quick: " in out and "bad_crc 0" in out and "peer_usb_up 1" in out


@pytest.mark.slow
@pytest.mark.skipif(not LITEX_PY.exists(), reason="LiteX venv not installed (LITEX_ENV)")
def test_every_scenario_against_the_firmware_link_code(dll):
    out = _cosim(dll)
    for name in ("both_ways", "mcu_full", "cpu_full", "bad_crc", "no_mcu", "timing", "usb_closed", "quick",
                 "engine_both_ways", "engine_flow"):
        assert f"cosim_mculink: {name}:" in out, name
    assert "dropped_closed 400" in out  # usb_closed: the 400 bytes sent while no host had the port open
