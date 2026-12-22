"""The BMS=1 build's battery code (firmware/stm32/src/battery.c) on the PC: firmware/stm32/host/battery_sim.c runs the
real bit-banged I2C master and the gauge's read cycle against a bus-level model of the MAX17048 (wired-AND SCL / SDA,
START / STOP, ACK / NACK, the word protocols, its registers and ALRT pin).

It checks the values read and converted, RI and alert clearing, the BATTERY LOW warning's count and hysteresis (and
that USB power clears it), a gauge that stops answering, the bus recovery from a gauge left mid-read, and the bus time
of one main-loop pass.  No cell has been on the top board yet, so this is the only test the gauge code has had."""
from __future__ import annotations

import re
import subprocess
from pathlib import Path

from glonass import devpaths

STM32 = Path(__file__).resolve().parents[1] / "firmware" / "stm32"


def test_battery_sim(mingw_gcc):
    exe = devpaths.build("stm32", "battery_sim.exe")
    exe.parent.mkdir(parents=True, exist_ok=True)
    cmd = [str(mingw_gcc), "-std=gnu11", "-O2", "-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter",
           "-DBATTERY_HOST", f"-I{STM32 / 'src'}", "-o", str(exe), str(STM32 / "host" / "battery_sim.c"),
           str(STM32 / "src" / "battery.c")]
    r = subprocess.run(cmd, capture_output=True, text=True)
    assert r.returncode == 0, r.stdout + r.stderr
    r = subprocess.run([str(exe)], capture_output=True, text=True, timeout=60)
    assert r.returncode == 0 and "battery_sim: PASS" in r.stdout, r.stdout + r.stderr
    m = re.search(r"longest pass (\d+) us", r.stdout)
    assert m and int(m.group(1)) <= 1100, r.stdout  # one main-loop pass: shorter than an e-paper chunk (~1.3 ms)
