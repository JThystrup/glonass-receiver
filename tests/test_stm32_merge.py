"""The STM32's USB merge of the receiver's console stream and the engine's position sentences (firmware/stm32/src/
merge.c): an engine sentence goes in only between whole console units -- text lines, binary protocol frames (even
with '\\n' or A5 5A in their payload), a prompt after the console went quiet (firmware/stm32/host/merge_selftest.c)."""
from __future__ import annotations

import subprocess
from pathlib import Path

from glonass import devpaths

STM32 = Path(__file__).resolve().parents[1] / "firmware" / "stm32"


def test_console_units(mingw_gcc):
    exe = devpaths.build("stm32", "merge_selftest.exe")
    exe.parent.mkdir(parents=True, exist_ok=True)
    cmd = [str(mingw_gcc), "-std=c99", "-O2", "-Wall", "-Wextra", "-Werror", f"-I{STM32 / 'src'}", "-o", str(exe),
           str(STM32 / "src" / "merge.c"), str(STM32 / "host" / "merge_selftest.c")]
    r = subprocess.run(cmd, capture_output=True, text=True)
    assert r.returncode == 0, r.stdout + r.stderr
    r = subprocess.run([str(exe)], capture_output=True, text=True, timeout=60)
    assert r.returncode == 0 and "merge_selftest: PASS" in r.stdout, r.stdout + r.stderr
