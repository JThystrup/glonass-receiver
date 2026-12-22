"""scripts/board_selftest.py: verdicts per hardware block from the live firmware's registers (fake board)."""
from __future__ import annotations

import importlib.util
import re
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO))

from glonass import host_proto as HP  # noqa: E402

spec = importlib.util.spec_from_file_location("board_selftest", REPO / "scripts" / "board_selftest.py")
BS = importlib.util.module_from_spec(spec)
spec.loader.exec_module(BS)


class FakeBoard:
    """Answers ID and register reads from a dict; UPTIME advances by one per read."""

    def __init__(self, regs: dict, ident="GLONASS-L1 carrier fw v3.0 GNSS live"):
        self.regs, self.ident, self.rx, self.tx = dict(regs), ident, HP.FrameDecoder(), bytearray()

    def write(self, data):
        for fr in self.rx.feed(bytes(data)):
            if fr.type == HP.TYPE_ID_REQ and self.ident:
                self.tx += HP.encode_id_reply(self.ident)
            elif fr.type == HP.TYPE_REG_READ:
                a = fr.payload[0]
                if a == 0x07 and a in self.regs:
                    self.regs[a] += 1
                if a in self.regs:
                    self.tx += HP.encode_reg_read_reply(a, self.regs[a])

    def read(self, n):
        out, self.tx = bytes(self.tx[:n]), self.tx[n:]
        return out


def healthy():
    w = BS.design_words()
    r = {0x00: 0x474C0300, 0x07: 100, 0x1C: 0x6FC8F7FF, 0x1D: 0x0B, 0x40: 2, 0x41: 3, 0x42: 12093, 0x43: 460,
         0x44: 0, 0x4A: 582, 0x4F: 0b1111001, 0x51: 19_199_971, 0x52: 7792, 0x53: 9832, 0x55: 3, 0x56: 0,
         0x57: 0, 0x58: 3, 0x59: 62000, 0x5A: 12093, 0x5B: 0, 0x5C: 5, 0x5D: 0, 0x5E: 10000, 0x5F: 0x02,
         0x60: 0, 0x61: 0, 0x62: 23, 0x63: 0,  # time valid, no PPS core (soc.py --pps-pin none)
         0x64: 0x80000000, 0x65: 0x80000000, 0x66: 0x80000000, 0x67: 0xFFFFFFFF, 0x68: 0x20, 0x69: 7, 0x6A: 0xFFFFFF02,
         0x6B: 0,  # no held position yet (survey enabled), the last time from a height-aided fix
         0x6C: 3, 0x6D: (15 << 16) | 1, 0x6E: (3 << 16) | 3, 0x6F: 0, 0x70: 0xFF, 0x71: 0,  # one re-search, 3 back
         0x72: 8}  # only the FPGA's own configuration sequence
    for i, v in enumerate(w):
        r[0x08 + i] = v
    return r


def verdicts(regs, timeout_s=0.2, **kw):
    res, _r = BS.run_checks(BS.Link(FakeBoard(regs, **kw), timeout_s=timeout_s), uptime_wait_s=0.0)
    return {b: (v, d) for b, v, d in res}


def test_healthy_live_receiver_passes_every_block():
    v = verdicts(healthy())
    for block in ("host link / CPU", "MAX2769B config", "CLKOUT input", "sample clock check", "clk96 / correlator",
                  "receiver health", "firmware margins"):
        assert v[block][0] == BS.PASS, (block, v[block])
    assert "fixes 12093 (12093 height-aided), altitude hold 620 m" in v["receiver state"][1]
    assert "sent 1 time(s)" in v["MAX2769B config"][1]
    assert "only proves the counter runs" in v["CLKOUT input"][1]
    assert v["time / PPS"][0] == BS.INFO and "no PPS core" in v["time / PPS"][1] and "23 ns" in v["time / PPS"][1]


def test_time_states_follow_the_firmware_header():
    timing_h = (REPO / "firmware" / "gnss" / "timing.h").read_text()
    names = {0: "TM_NONE", 1: "TM_INIT", 2: "TM_VALID", 3: "TM_HOLD", 4: "TM_FAULT", 5: "TM_EXPIRED"}
    for code, name in names.items():
        assert re.search(r"%s = %d\b" % (name, code), timing_h), name
    assert set(BS.TIME_STATES) == set(names)


@pytest.mark.parametrize("change, block, verdict", [
    ({0x4F: 0b1110001}, "MAX2769B config", BS.FAIL),                 # GB_MAX2769_OK clear
    ({0x08: 0x0A29B80C}, "MAX2769B config", BS.FAIL),                # a configuration word differs
    ({0x51: 19_250_000}, "CLKOUT input", BS.FAIL),                   # +2600 ppm: wrong clock
    ({0x4F: 0b0111001}, "sample clock check", BS.WARN),              # not checked yet
    ({0x4F: 0b1011001}, "sample clock check", BS.FAIL),              # checked, out of range
    ({0x56: 2}, "clk96 / correlator", BS.FAIL),                      # CDC drops since the stream started
    ({0x44: 1 << 10}, "clk96 / correlator", BS.FAIL),                # GH_SOC_STREAM latched
    ({0x44: 1 << 2}, "receiver health", BS.WARN),                    # SEQ_GAP
    ({0x52: 9500}, "firmware margins", BS.WARN),                     # 332 B of stack left
    ({0x5F: 0xF2, 0x60: 120}, "time / PPS", BS.PASS),                # PPS core, pin driven, time valid
    ({0x5F: 0xD2}, "time / PPS", BS.INFO),                           # core present, output off (limit)
    ({0x5F: 0xD4}, "time / PPS", BS.WARN),                           # stream fault: no time until a restart
    ({0x5F: 0xF2, 0x61: 2}, "time / PPS", BS.WARN),                  # LATE arms
    ({0x68: 0x0E, 0x67: 300}, "held position", BS.WARN),             # register position refused by the fixes
    ({0x68: 0x0206, 0x67: 2500, 0x64: 491442000, 0x65: 128789000, 0x66: 62000, 0x6A: 0x3C14,
      0x6B: (3 << 16) | 1200}, "held position", BS.INFO),            # register position in use, 1 satellite
])
def test_each_fault_is_attributed_to_its_block(change, block, verdict):
    r = healthy()
    r.update(change)
    v = verdicts(r)
    assert v[block][0] == verdict, v[block]


def test_held_position_block_decodes_the_registers():
    r = healthy()
    r.update({0x68: 0x0206, 0x67: 2500, 0x64: 491442000, 0x65: 128789000, 0x66: 62000,
              0x6A: (60 << 8) | (1 << 4) | 4, 0x6B: (3 << 16) | 1200})
    v = verdicts(r)["held position"]
    assert v[0] == BS.INFO, v
    for want in ("register: 49.144200, 12.878900, h 620.0 m, sigma 25.0 m", "used for timing 1",
                 "held position, 1 satellite (1 sat)", "last cross-check 60 s ago", "fed 1200 / refused 3"):
        assert want in v[1], (want, v[1])
    v = verdicts(healthy())["held position"]
    assert v[0] == BS.INFO and "none: no position yet" in v[1] and "never" in v[1], v


def test_search_block_decodes_the_registers():
    v = verdicts(healthy())["satellite search"]
    assert v[0] == BS.INFO, v
    for want in ("channels stopped for a search 3", "re-searches 1 (2D rule every 15 min)", "handed back 3",
                 "cached ephemerides used 3"):
        assert want in v[1], (want, v[1])
    assert "background" not in v[1]  # an execute-in-place image has none
    r = healthy()
    r.update({0x6C: 0, 0x6D: 0, 0x6E: 0, 0x6F: 85, 0x70: (40 << 16) | (2 << 8) | (5 + 7), 0x71: 0})  # an SDRAM image
    v = verdicts(r)["satellite search"]
    assert v[0] == BS.INFO and "background search on k +5, 40 k searched, 2 found, CPU 8.5 %, late steps 0" in v[1], v
    r[0x71] = 2
    assert verdicts(r)["satellite search"][0] == BS.WARN


def test_held_position_tables_follow_the_firmware_header():
    engine_h = (REPO / "firmware" / "lib" / "engine" / "engine.h").read_text()
    assert re.search(r"HOLD_NONE = 0, HOLD_SURVEY = 1, HOLD_REGISTER = 2", engine_h)
    assert re.search(r"TS_NONE = 0, TS_FIX = 1, TS_FIX_AIDED = 2, TS_HOLD = 3, TS_HOLD_SINGLE = 4", engine_h)
    assert set(BS.HOLD_SOURCES) == {0, 1, 2} and set(BS.TIME_SOURCES) == {0, 1, 2, 3, 4}


def test_silent_board_fails_the_link_only():
    v = verdicts({}, timeout_s=0.02, ident=None)
    assert list(v) == ["host link / CPU"] and v["host link / CPU"][0] == BS.FAIL


def test_tables_follow_the_firmware_headers():
    gnss_h = (REPO / "firmware" / "gnss" / "gnss.h").read_text()
    for name, bit in BS.GB.items():
        assert re.search(r"#define GB_%s \(1u << %d\)" % (name, bit), gnss_h), name
    for name, bit in BS.GH.items():
        assert re.search(r"#define GH_%s \(1u << %d\)" % (name, bit), gnss_h), name
    proto_h = (REPO / "firmware" / "gnss" / "proto.h").read_text()
    names = {"CONF1": "MAX2769B_CONF1", "UPTIME_S": "UPTIME_S"}
    for name, addr in BS.REG.items():
        pr = names.get(name, name)
        assert re.search(r"#define PR_%s 0x%02X\b" % (pr, addr), proto_h), (name, hex(addr))
