"""The carrier's FPGA <-> STM32 SPI link in gateware (gateware/litex/cores/mculink.py) against the reference model
(glonass/mcu_link.py): gateware/litex/sim_mculink.py's STM32 slave model, run with the LiteX venv.

The default tier runs one scenario (traffic both ways, every counter and frame decision compared with the
model, ~1 min); the slow tier all six (flow control both ways, a bad CRC, a missing MCU, the real timing).
The SoC that builds the link (soc.py --board carrier --host-link mcu_spi) is checked in tests/test_carrier_soc.py.
"""

from __future__ import annotations

import os
import subprocess
from pathlib import Path

import pytest

from glonass import devpaths

LITEX_PY = devpaths.litex_python()
SIM = Path(__file__).resolve().parents[1] / "gateware" / "litex" / "sim_mculink.py"


def _sim(*scenarios: str, timeout: int = 1800) -> str:
    env = dict(os.environ)
    env.pop("PYTHONHOME", None)
    r = subprocess.run([str(LITEX_PY), str(SIM), *scenarios], capture_output=True, text=True, env=env,
                       timeout=timeout)
    out = r.stdout + r.stderr
    assert r.returncode == 0 and "sim_mculink: PASS" in out, out[-4000:]
    return out


@pytest.mark.skipif(not LITEX_PY.exists(), reason="LiteX venv not installed (LITEX_ENV)")
def test_both_directions_against_the_model():
    out = _sim("both_ways")
    assert "both_ways: 8 frames" in out and "bad_crc 0" in out and "peer_usb_up 1" in out


@pytest.mark.skipif(not LITEX_PY.exists(), reason="LiteX venv not installed (LITEX_ENV)")
def test_the_reset_frame_resets_once_and_near_misses_do_not():
    """The MCU's reset frame (flag 0x10, no payload, "BOOT") pulses reset_req once; the magic one letter off, the magic
    as payload and the right frame with a bad CRC do not (docs/MCU_LINK.md "Reset request"); the model agrees."""
    out = _sim("reset_request")
    assert "reset_request: 12 frames" in out and "reset_pulses 1" in out and "bad_crc 1" in out


@pytest.mark.slow
@pytest.mark.skipif(not LITEX_PY.exists(), reason="LiteX venv not installed (LITEX_ENV)")
def test_every_scenario_against_the_model():
    out = _sim()
    for name in ("both_ways", "mcu_full", "cpu_full", "bad_crc", "no_mcu", "timing", "engine_both_ways", "engine_flow",
                 "reset_request"):
        assert f"sim_mculink: {name}:" in out, name
    assert "ERROR" not in out
