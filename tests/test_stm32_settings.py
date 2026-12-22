"""The engine's settings in the STM32's flash (firmware/stm32/src/settings.c, src/engine_port.c engine_port_poll).

NMEA_CFG, ALT_HOLD_CM, TIME_SRC_CFG, NAV_MODEL and a written held position go to the flash once they have stood
unchanged ENGINE_SETTINGS_SETTLE_MS, and a new engine (the power came back) starts with them and answers a starting
receiver with them.  Kept in RAM only, the held height would be gone after a power cut, and a receiver that sees part
of the sky would have no fix until something wrote ALT_HOLD_CM again.

The engine's host build (firmware/stm32/host/engine_host.py) on its own, its flash in RAM: the image goes from one
engine to the next as the flash outlives the power, and a power cut can be planned (host/engine_dll.c
host_flash_cut).  Messages are framed here as the receiver frames them (firmware/lib/engine/engine_msg.h).  The
receiver's side of the same power cycle: tests/test_engine_cosim.py.
"""
from __future__ import annotations

import ctypes
import struct
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(REPO / "firmware" / "stm32" / "host"), str(REPO)]

SETTLE_MS = 1000
DEFINES = {"ENGINE_SETTINGS_SETTLE_MS": SETTLE_MS}
SLOTS = 2048 // 48
SET_WRITES, SET_ERRORS, SET_ECC, SET_ERASES = range(4)
EM_HELLO, EM_CFG, EM_E_HELLO, EM_E_CFG = 0x01, 0x03, 0x81, 0x85
ROLE_RECEIVER_BOOT = 2
# a held position (Wettzell) and its height as ALT_HOLD_CM; NMEA_CFG without VTG, TIME_SRC_CFG 5, NAV_MODEL 2
LAT_E7, LON_E7, HGT_CM = 491442000, 128789000, 62000
WRITTEN = {0x45: 0x6F, 0x59: 62000, 0x69: 0x5, 0x75: 2}


def _crc16(data: bytes) -> int:
    """CRC-16/CCITT-FALSE (engine_msg.h)."""
    c = 0xFFFF
    for b in data:
        c ^= b << 8
        for _ in range(8):
            c = (c << 1 ^ 0x1021) & 0xFFFF if c & 0x8000 else c << 1 & 0xFFFF
    return c


def _frame(kind: int, payload: bytes = b"") -> bytes:
    body = bytes([kind]) + struct.pack("<H", len(payload)) + payload
    return b"\xA5\x5A" + body + struct.pack("<H", _crc16(body))


def _cfg(reg: int, value: int) -> bytes:
    return _frame(EM_CFG, struct.pack("<BI", reg, value & 0xFFFFFFFF))


def _messages(data: bytes) -> list[tuple[int, bytes]]:
    out, i = [], 0
    while i < len(data):
        assert data[i:i + 2] == b"\xA5\x5A", data[i:].hex()
        kind, n = data[i + 2], struct.unpack_from("<H", data, i + 3)[0]
        body = data[i + 2:i + 5 + n]
        assert struct.unpack_from("<H", data, i + 5 + n)[0] == _crc16(body), "CRC"
        out.append((kind, data[i + 5:i + 5 + n]))
        i += 7 + n
    return out


@pytest.fixture
def E(mingw_gcc):
    import engine_host

    return engine_host


def _engine(E, flash: bytes | None = None):
    eng = E.Engine(DEFINES, flash=flash)
    for name in ("engine_alt_hold", "engine_hold_reg"):
        getattr(eng.L, name).restype = ctypes.c_int32
    eng.L.engine_hold_reg.argtypes = [ctypes.c_int]
    for name in ("engine_hold_cfg", "engine_nav_model", "engine_hold_state_reg", "engine_hold_sigma_reg"):
        getattr(eng.L, name).restype = ctypes.c_uint32
    eng.take()  # (its HELLO at the start)
    return eng


def _run(eng, ms: int) -> None:
    """The STM32's main loop for ms milliseconds (engine_port_poll every 10 ms)."""
    for _ in range(ms // 10):
        eng.ms += 10
        eng.poll()


def _held(eng) -> dict:
    L = eng.L
    return {0x59: L.engine_alt_hold(), 0x69: L.engine_hold_cfg(), 0x75: L.engine_nav_model(),
            "src": L.engine_hold_state_reg() & 3, "pos": [L.engine_hold_reg(i) for i in range(3)],
            "sigma": L.engine_hold_sigma_reg()}


def _write_all(eng) -> None:
    eng.feed(b"".join(_cfg(a, v) for a, v in WRITTEN.items()))
    eng.feed(_cfg(0x64, LAT_E7) + _cfg(0x65, LON_E7) + _cfg(0x66, HGT_CM) + _cfg(0x67, 500))


def test_the_settings_outlive_a_power_cycle(E):
    """Written over the protocol (as the receiver's registers send them), kept once they stand, and back in a new
    engine: in the engine, and in its answer to a starting receiver's HELLO (EM_E_CFG, then its HELLO)."""
    e1 = _engine(E)
    _write_all(e1)
    _run(e1, 3000)
    assert e1.L.settings_counter(SET_WRITES) == 1 and e1.L.settings_counter(SET_ERRORS) == 0

    e2 = _engine(E, e1.flash_image())
    h = _held(e2)
    assert {a: h[a] for a in (0x59, 0x69, 0x75)} == {a: WRITTEN[a] for a in (0x59, 0x69, 0x75)}
    assert h["src"] == 2 and h["sigma"] == 500, h  # HOLD_REGISTER: written, with its sigma
    assert all(abs(a - b) <= 1 for a, b in zip(h["pos"], (LAT_E7, LON_E7, HGT_CM))), h["pos"]
    e2.feed(_frame(EM_HELLO, bytes([2, ROLE_RECEIVER_BOOT])))
    msgs = _messages(e2.take())
    cfgs = {p[0]: struct.unpack_from("<I", p, 1)[0] for k, p in msgs if k == EM_E_CFG}
    assert cfgs == WRITTEN and msgs[-1][0] == EM_E_HELLO, msgs

    # the position read back through ECEF can differ by a unit from the one kept: that is no change to save
    _run(e2, 5000)
    assert e2.L.settings_counter(SET_WRITES) == 0


def test_a_new_part_keeps_nothing_until_a_receiver_writes(E):
    """An erased area: the engine starts with the defaults, answers a starting receiver with its HELLO alone, and
    writes no record of its boot values."""
    eng = _engine(E)
    eng.feed(_frame(EM_HELLO, bytes([2, ROLE_RECEIVER_BOOT])))
    assert [k for k, _ in _messages(eng.take())] == [EM_E_HELLO]
    _run(eng, 5000)
    assert eng.L.settings_counter(SET_WRITES) == 0
    assert _held(_engine(E, eng.flash_image()))[0x59] == -2**31  # ENGINE_ALT_HOLD_NONE


def test_a_value_that_does_not_stand_is_not_kept(E):
    """A restart passes through the receiver's boot values for a moment while the two sides trade settings: only a
    value that stands for ENGINE_SETTINGS_SETTLE_MS goes to the flash."""
    eng = _engine(E)
    eng.feed(_cfg(0x59, 11100))
    _run(eng, 1500)
    eng.feed(_cfg(0x59, 22200))
    _run(eng, 1000)
    assert eng.L.settings_counter(SET_WRITES) == 0
    _run(eng, 1000)
    assert eng.L.settings_counter(SET_WRITES) == 1
    assert _held(_engine(E, eng.flash_image()))[0x59] == 22200


def test_a_cleared_position_is_not_kept(E):
    """POS_STATE written 0 forgets the held position: the next record has none."""
    e1 = _engine(E)
    _write_all(e1)
    _run(e1, 3000)
    e1.feed(_cfg(0x68, 0))
    _run(e1, 3000)
    assert e1.L.settings_counter(SET_WRITES) == 2
    h = _held(_engine(E, e1.flash_image()))
    assert h["src"] == 0 and h[0x59] == WRITTEN[0x59], h


def test_a_power_cut_while_a_record_is_written_keeps_the_one_before(E):
    """The power goes after two of a record's six double words: the torn double word fails the ECC when it is read
    (counted, the record skipped), the record before it is in force, and the next record goes to the slot after."""
    e1 = _engine(E)
    e1.feed(_cfg(0x59, 11100))
    _run(e1, 3000)
    e1.L.host_flash_cut(2)
    e1.feed(_cfg(0x59, 22200))
    _run(e1, 3000)
    assert e1.L.settings_counter(SET_WRITES) == 1 and e1.L.settings_counter(SET_ERRORS) >= 1

    e2 = _engine(E, e1.flash_image())
    assert _held(e2)[0x59] == 11100 and e2.L.settings_counter(SET_ECC) >= 1
    e2.feed(_cfg(0x59, 33300))
    _run(e2, 3000)
    assert e2.L.settings_counter(SET_WRITES) == 1 and e2.L.settings_counter(SET_ERRORS) == 0
    assert _held(_engine(E, e2.flash_image()))[0x59] == 33300


def test_a_full_page_moves_to_the_other_and_a_cut_erase_costs_nothing(E):
    """42 records fill a page; the 43rd erases the other page and goes there.  A power cut during that erase tears the
    page being erased only: the newest record (in the full page) stays in force, and the next start erases again."""
    e1 = _engine(E)
    for i in range(SLOTS):
        e1.feed(_cfg(0x59, 10000 + i))
        _run(e1, 2100)
    assert e1.L.settings_counter(SET_WRITES) == SLOTS and e1.L.settings_counter(SET_ERASES) == 0
    e1.L.host_flash_cut(0)
    e1.feed(_cfg(0x59, 99999))
    _run(e1, 3000)
    assert e1.L.settings_counter(SET_ERASES) == 1 and e1.L.settings_counter(SET_WRITES) == SLOTS

    e2 = _engine(E, e1.flash_image())
    assert _held(e2)[0x59] == 10000 + SLOTS - 1, "the newest record before the cut"
    e2.feed(_cfg(0x59, 99999))
    _run(e2, 3000)
    assert (e2.L.settings_counter(SET_ERASES), e2.L.settings_counter(SET_WRITES)) == (1, 1)
    e3 = _engine(E, e2.flash_image())
    assert _held(e3)[0x59] == 99999 and e3.L.settings_counter(SET_ECC) == 0, "the torn page was erased again"
    for i in range(SLOTS + 1):  # round the two pages once more: the newest wins by its sequence number
        e3.feed(_cfg(0x59, 20000 + i))
        _run(e3, 2100)
    assert _held(_engine(E, e3.flash_image()))[0x59] == 20000 + SLOTS
