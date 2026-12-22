"""Searching while tracking: firmware/gnss acqmgr / rx / gnss.c on the host.

With part of the sky blocked the receiver holds 0-3 satellites and searches often; the search must not drop them.
  * SDRAM builds (GNSS_BG_SEARCH): the background search -- one bounded step per main-loop pass, ending before
    the next fix epoch, its own scratch in SDRAM -- finds new satellites while every channel keeps tracking.
  * XIP builds (GNSS_REHANDOFF): a re-search saves the tracked satellites' state, sweeps only the
    other k and hands them straight back (ephemerides from the nav cache, the satellite time carried over).
  * The live sample-clock check measures over 2 s from 0.5 s after the stream start, interrupts masked.

Default tier (~5 min): the split-bin power sum is bit-exact with acq_correlate_bin; the sample-clock window
(-11.7 ppm read to 1 Hz, not before 2.5 s); catalogue cases bg_rise and rehandoff_2d.  Slow tier: the other
search cases of the catalogue (scripts/fault_matrix.py runs them too) and the live-sky scenario rise4_2d of
firmware/gnss/host/search_scenarios.py on the SDRAM build at the target's CPU time (~45 min).
Needs the mingw-w64 gcc (MINGW_GCC_DIR); skips without it.
"""

from __future__ import annotations

import ctypes as C
import os
import struct
import sys
from pathlib import Path

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[1]
for p in (REPO, REPO / "firmware" / "gnss" / "host", REPO / "scripts"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import fault_catalogue as FC  # noqa: E402
import gnss_host as G  # noqa: E402
import search_scenarios as SS  # noqa: E402

from glonass import scenario as sc  # noqa: E402

pytestmark = pytest.mark.skipif(not G.MINGW_GCC.exists(), reason="mingw-w64 gcc not installed (MINGW_GCC_DIR)")


def _slow_enabled(config) -> bool:
    if os.environ.get("GLONASS_SLOW") == "1":
        return True
    expr = config.getoption("-m") or ""
    return "slow" in expr and "not slow" not in expr


@pytest.fixture(autouse=True)
def _gate_slow(request):
    if request.node.get_closest_marker("slow") and not _slow_enabled(request.config):
        pytest.skip("slow: run with -m slow or GLONASS_SLOW=1")


# ------------------------------------------------------------------------------------------------
# the split Doppler bin
# ------------------------------------------------------------------------------------------------
N = 1024  # ACQ_N (ACQ_LOG2N = 10)


class _Block(C.Structure):
    _fields_ = [("re", C.c_int8 * N), ("im", C.c_int8 * N), ("b_start", C.c_uint16), ("t_offset", C.c_int64)]


class _Bin(C.Structure):
    _fields_ = [("fd", C.c_int32), ("peak", C.c_uint32), ("pm", C.c_uint32), ("pp", C.c_uint32),
                ("second", C.c_uint32), ("sum_out", C.c_uint64), ("idx", C.c_uint16)]


class _Work(C.Structure):
    _fields_ = [("re", C.c_int16 * N), ("im", C.c_int16 * N), ("pw", C.c_uint32 * N), ("bins", _Bin * 64)]


def test_split_bin_sum_is_bit_exact():
    """acqmgr_bg_step correlates ONE block of a Doppler bin per step and sums the powers itself: the sum must be
    the full acq_correlate_bin's, word for word (uint32 adds of the same per-block terms), for 12 blocks with
    their own grid offsets (the code-Doppler shift is per block)."""
    L = G.load_dll(G.build_dll({"GNSS_HARNESS": 0, "GNSS_BG_SEARCH": 1}))
    assert C.sizeof(_Block) == 2064 and C.sizeof(_Work) == 10752  # acq.h on the host
    rng = np.random.default_rng(5)
    nb = 12
    blocks = (_Block * nb)()
    for j in range(nb):
        blocks[j].re[:] = [int(x) for x in rng.integers(-60, 60, N)]
        blocks[j].im[:] = [int(x) for x in rng.integers(-60, 60, N)]
        blocks[j].b_start = int(rng.integers(0, N))
        blocks[j].t_offset = j * 19200 * 7 + int(rng.integers(0, 1000))
    L.acq_correlate_bin.argtypes = [C.c_void_p, C.c_int, C.c_int, C.c_int32, C.c_void_p]
    w = _Work()
    for k in (-7, 0, 6):
        for fd in (-8000, -250, 0, 3500, 8000):
            L.acq_correlate_bin(blocks, nb, k, fd, C.byref(w))
            full = np.array(w.pw[:], dtype=np.uint64)
            acc = np.zeros(N, dtype=np.uint64)
            for j in range(nb):
                L.acq_correlate_bin(C.byref(blocks[j]), 1, k, fd, C.byref(w))
                acc = (acc + np.array(w.pw[:], dtype=np.uint64)) % (1 << 32)
            assert np.array_equal(acc, full), (k, fd)


# ------------------------------------------------------------------------------------------------
# the live sample-clock check
# ------------------------------------------------------------------------------------------------
def _regs(h, addrs):
    start = len(h.tx)
    h.send(b"".join(G.frame(0x03, bytes([a])) for a in addrs))
    h.run_ms(20)
    return {p[0]: struct.unpack_from("<I", p, 1)[0] for t, p in G.split_uart(bytes(h.tx[start:]))[1] if t == 0x83}


def test_live_sample_clock_window():
    """The sample clock 11.7 ppm slow against the sys clock:
    SAMPLE_RATE_HZ reads 19,199,775 to 1 Hz, and only once the window -- 0.5 s after the stream start, 2 s long --
    has closed (BOOT_FLAGS bit 6 still clear at 2.3 s, set at 2.7 s); bit 5 (within 0.1 %) set."""
    scn = FC.build_scenario("wtzr3", 4.0)
    h = G.HostHarness(sc.scenario_to_bytes(scn), live=True, strict=False)
    h.set_sample_clock_ppm(-11.7)
    h.run_until(0.01)
    t_start = h.ms  # the first main-loop pass found the clocks and started the stream
    h.run_ms(t_start + 2300 - h.ms)
    r = _regs(h, (0x4F, 0x51))
    assert not r[0x4F] & 0x40 and r[0x51] == 0, r
    h.run_ms(t_start + 2700 - h.ms)
    r = _regs(h, (0x4F, 0x51))
    assert r[0x4F] & 0x60 == 0x60, hex(r[0x4F])
    # the host model's sys / sample ratio is 5e6 / round(2e6 r) (gnss_host.set_sample_clock_ppm): -11.5 ppm here
    want = 48e6 * round(2_000_000 * (1.0 - 11.7e-6)) / 5_000_000
    assert abs(r[0x51] - want) <= 1.0, (r[0x51], want)
    assert not h.errors, h.errors[:4]


# ------------------------------------------------------------------------------------------------
# catalogue cases (also in scripts/fault_matrix.py)
# ------------------------------------------------------------------------------------------------
def _case(name):
    res = FC.run_case(FC.CASES[name], log=print)
    h = res.pop("_h")
    st = SS.search_stats(h)
    print(name, {k: res[k]["pass"] for k in ("integrity", "recovery", "liveness", "health")}, res["check"], st)
    return res, st


def test_bg_rise():
    """SDRAM build (live, GNSS_BG_SEARCH): a satellite that appears at 12 s is found by the background search and
    tracked while the five others keep a fix every second; no channel is stopped for it."""
    res, st = _case("bg_rise")
    assert res["pass"], res["check"]["failures"]
    assert st["ch_drops"] == 0 and st["researches"] == 0 and st["bg_found"] >= 1, st


def test_rehandoff_2d():
    """XIP build: the 2D re-search (after 15 s here) hands the three satellites back from their saved state with
    their ephemerides -- the fix is back within 6 s, not with the next frame's strings 1-4 (~40 s)."""
    res, st = _case("rehandoff_2d")
    assert res["pass"], res["check"]["failures"]
    assert st["rehandoffs"] == 3 and st["nav_restored"] >= 3, st


@pytest.mark.slow
@pytest.mark.parametrize("name", ["bg_dropout_cache", "bg_image", "bg_capture_stuck", "bg_epochs_realistic",
                                  "rehandoff_nofix_coarse", "rehandoff_clkout", "live_sample_clock"])
def test_search_case(name):
    res, _st = _case(name)
    assert res["pass"], (res["check"]["failures"], {k: res[k] for k in ("integrity", "recovery", "liveness", "health")})


# ------------------------------------------------------------------------------------------------
# the live sky at the target's CPU time
# ------------------------------------------------------------------------------------------------
@pytest.mark.slow
def test_live_sky_rise4_2d_sdram():
    """rise4_2d on the SDRAM build (search_scenarios.py): 3 satellites + held height, a 4th visible from 65 s.
    The background search finds it while the 2D fix continues: no channel stopped, no re-search, a fix every
    second from the first.  At the target's CPU costs it reaches the satellite's k ~135 s after it appears, and
    the ephemeris takes up to 38 s more: past the end of the run (a GLSC holds at most 223 s), so the 4th is
    required tracking here, not in a fix; the catalogue case bg_rise_fix requires it in the fix."""
    m = SS.run("rise4_2d", "sdram", log=print)
    assert m["ch_drops"] == 0 and m["researches"] == 0, m
    assert m["bg_found"] >= 1 and m["t_track4_s"] is not None, m
    assert m["longest_gap_s"] <= 1.5 and m["integrity"], m
