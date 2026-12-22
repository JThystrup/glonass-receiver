"""The position engine's messages (firmware/lib/engine/engine_msg.c): every message round-trips through the
framing and the streaming parser with its doubles bit for bit, among garbage and a corrupted frame
(firmware/lib/engine/test/engine_msg_selftest.c), and the largest one fits the frame."""
from __future__ import annotations

import subprocess
from pathlib import Path

from glonass import devpaths

REPO = Path(__file__).resolve().parents[1]
LIB = REPO / "firmware" / "lib"


def test_engine_messages_round_trip(mingw_gcc):
    exe = devpaths.build("engine_msg") / "engine_msg_selftest.exe"
    exe.parent.mkdir(parents=True, exist_ok=True)
    cmd = [str(mingw_gcc), "-std=c99", "-O2", "-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter",
           *[f"-I{LIB / d}" for d in ("engine", "nav")], "-o", str(exe),
           str(LIB / "engine" / "engine_msg.c"), str(LIB / "engine" / "test" / "engine_msg_selftest.c")]
    r = subprocess.run(cmd, capture_output=True, text=True)
    assert r.returncode == 0, r.stdout + r.stderr
    r = subprocess.run([str(exe)], capture_output=True, text=True, timeout=60)
    assert r.returncode == 0 and "engine_msg_selftest: PASS" in r.stdout, r.stdout + r.stderr
