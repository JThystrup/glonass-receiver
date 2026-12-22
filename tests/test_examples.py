"""examples/: the short scripts the documentation points at keep working (against a fake receiver; no hardware)."""
from __future__ import annotations

import importlib.util
import subprocess
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO))
sys.path.insert(0, str(REPO / "examples"))

from glonass import host_proto as HP  # noqa: E402


def load(name):
    spec = importlib.util.spec_from_file_location(name, REPO / "examples" / f"{name}.py")
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


RN, RR, SH = load("read_nmea"), load("read_registers"), load("set_held_position")


class FakeReceiver:
    """Answers register reads from a dict, keeps register writes, and mixes NMEA text in, as the real port does."""

    def __init__(self, regs=None):
        self.regs, self.rx, self.tx, self.writes = dict(regs or {}), HP.FrameDecoder(), bytearray(), []

    def write(self, data):
        for fr in self.rx.feed(bytes(data)):
            if fr.type == HP.TYPE_REG_READ:
                a = HP.parse_reg_read(fr.payload)
                self.tx += b"$GNGGA,,,,,,0,00,,,M,,M,,*78\r\n"
                if a in self.regs:
                    self.tx += HP.encode_reg_read_reply(a, self.regs[a])
            elif fr.type == HP.TYPE_REG_WRITE:
                a, v = HP.parse_reg_write(fr.payload)
                self.writes.append((a, v))
                self.regs[a] = v

    def read(self, n):
        out, self.tx = bytes(self.tx[:n]), self.tx[n:]
        return out


def test_read_nmea_describes_a_recorded_stream():
    r = subprocess.run([sys.executable, str(REPO / "examples/read_nmea.py"), "--file", str(REPO / "examples/sample.nmea")],
                       capture_output=True, text=True, check=True)
    lines = r.stdout.splitlines()
    assert lines[0] == "12:00:00  no fix"
    fix = next(ln for ln in lines if "satellites" in ln)
    assert fix.startswith("12:00:05  49.144") and "12.878" in fix and "9 satellites" in fix
    assert any(ln.startswith("  slot ") and "dB-Hz" in ln for ln in lines)


def test_read_nmea_handles_time_only_south_west_and_junk():
    assert RN.describe("\x00\xff garbage") is None
    assert RN.describe("$GNGGA,,,,,,0,00,,,M,,M,,*00") is None  # a bad checksum
    assert RN.describe("$GNGGA,,,,,,0,00,,,M,,M,,*78") == "--:--:--  no fix"
    body = "GNGGA,120001.00,3352.1234,S,15112.5678,W,7,01,,25.3,M,20.1,M,,"
    line = f"${body}*{__import__('functools').reduce(lambda a, c: a ^ ord(c), body, 0):02X}"
    assert RN.describe(line) == "12:00:01  time only, 1 satellite(s)"
    assert RN.degrees("3352.1234", "S") == pytest.approx(-33.86872, abs=1e-5)


def test_read_registers_report():
    port = FakeReceiver({0x07: 3600, 0x40: 2, 0x41: 3, 0x42: 1200, 0x43: 489, 0x44: 0, 0x5F: (19 << 8) | 0xF3,
                         0x62: 211, 0x72: 16})
    text = RR.report(port)
    assert "up 3600 s, tracking, 3 satellites tracked, 1200 fixes, CPU 48.9 %" in text
    assert "time holdover, last solution 19 s ago, uncertainty 211 ns, PPS output on" in text
    assert "health 0x0 (clean), MAX2769B configuration sent 2 time(s)" in text


def test_read_registers_with_no_reply():
    assert "no reply" in RR.report(FakeReceiver())


def test_set_held_position_stages_then_commits():
    port = FakeReceiver({0x68: 0x26})
    SH.set_position(port, 49.1442, -12.8789, 620.0, 5.0)
    assert port.writes == [(0x64, 491442000), (0x65, (-128789000) & 0xFFFFFFFF), (0x66, 62000), (0x67, 500)]
    text = SH.describe(port)
    assert "49.144200, -12.878900, height 620.0 m, sigma 5.0 m" in text and "used for timing: yes" in text


def test_set_held_position_clear_and_nothing_held():
    port = FakeReceiver({0x64: 0x80000000, 0x65: 0x80000000, 0x66: 0x80000000, 0x67: 0xFFFFFFFF, 0x68: 0x20})
    assert SH.describe(port) == "no position held; source none"
    SH.clear_position(port)
    assert port.writes == [(0x68, 0)]


def test_run_firmware_on_pc_summary():
    run = load("run_firmware_on_pc")
    rows = [{"t": 10.0, "nsat": 6, "err3d": 3.0}, {"t": 11.0, "nsat": 6, "err3d": 4.0}, {"t": None, "nsat": 0, "err3d": 99.0}]
    first, error = run.summary({"fix_rows": rows})
    assert first == "first fix 10.0 s into the stream, 2 fixes, 6 satellites"
    assert error == "3D error against the true position: 3.54 m RMS, 4.00 m at worst"
    assert run.summary({"fix_rows": []}) == ["no fix"]


@pytest.mark.slow
def test_run_firmware_on_pc_end_to_end(capsys):
    """The real firmware, built for the PC, reaches a graded fix (needs the mingw-w64 compiler)."""
    run = load("run_firmware_on_pc")
    if not run.G.MINGW_GCC.exists():
        pytest.skip("mingw-w64 gcc not installed (MINGW_GCC_DIR)")
    assert run.main(["--seconds", "14"]) == 0
    out = capsys.readouterr().out
    assert "first fix" in out and "3D error against the true position" in out and "$GNGGA," in out


def test_the_register_numbers_match_the_firmware():
    proto = (REPO / "firmware/gnss/proto.h").read_text(encoding="utf-8")
    for name, a in (("UPTIME_S", RR.UPTIME_S), ("MODE", RR.MODE), ("TRACKED", RR.TRACKED), ("FIXES", RR.FIXES),
                    ("CPU_PERMILLE", RR.CPU_PERMILLE), ("HEALTH", RR.HEALTH), ("PPS_STATE", RR.PPS_STATE),
                    ("TIME_UNC_NS", RR.TIME_UNC_NS), ("FE_WRITES", RR.FE_WRITES), ("POS_LAT_E7", SH.POS_LAT_E7),
                    ("POS_LON_E7", SH.POS_LON_E7), ("POS_HGT_CM", SH.POS_HGT_CM), ("POS_SIGMA_CM", SH.POS_SIGMA_CM),
                    ("POS_STATE", SH.POS_STATE)):
        assert f"#define PR_{name} 0x{a:02X}" in proto, name
