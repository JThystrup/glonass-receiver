"""firmware/gnss/rx.c robustness rules, on the host.

 * A symbol-count restart (trk_nav_skip re-sync after a >= 2 s record gap) drops the string-1 time, the
   anchor and the strings queued from the old count (rx_on_symbol).
 * A decoded tk is trusted at first sight only from a clean string 1 that no other channel contradicts;
   otherwise it needs a second string 1 that agrees, and one bad decode never moves a held tk
   (rx_tk_update).
 * Almanac frequency numbers H_n are collected from clean, consecutive almanac pairs of a known frame
   (rx_alm_note / rx_alm_k); fix.c drops a channel whose k is not its slot's H_n (zero-IF image).

The firmware is the gnss host DLL (firmware/gnss/host/gnss_host.py, mingw-w64 gcc; skips without it).
Run:  .venv/Scripts/python -m pytest -q -o addopts="" tests/test_fw_rx_robust.py
"""
from __future__ import annotations

import ctypes as C
import sys
from pathlib import Path

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[1]
for p in (REPO, REPO / "firmware" / "gnss" / "host", REPO / "firmware" / "host_tests"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import fwnav as F  # noqa: E402  (struct mirrors of navmsg.h; same compiler, same layout)
import gnss_host as G  # noqa: E402

from glonass import navmsg as nm  # noqa: E402
from glonass.rinex_nav import read_glonass_nav  # noqa: E402

pytestmark = pytest.mark.skipif(not G.MINGW_GCC.exists(), reason="mingw-w64 gcc not installed (MINGW_GCC_DIR)")


class RxTk(C.Structure):
    _fields_ = [("have", C.c_uint8), ("have_cand", C.c_uint8), ("tk_s", C.c_uint32), ("sym", C.c_uint32),
                ("cand_s", C.c_uint32), ("cand_sym", C.c_uint32)]


class TrkSymbol(C.Structure):
    _fields_ = [("i", C.c_int32), ("q", C.c_int32), ("start_sample", C.c_uint32), ("end_sample", C.c_uint32),
                ("index", C.c_uint32)]


@pytest.fixture(scope="module")
def dll_path():
    return G.build_dll()


def _lib(dll_path):
    """A fresh copy of the firmware DLL (zeroed statics: the almanac table starts empty)."""
    L = G.load_dll(dll_path, fresh=True)
    P = C.POINTER
    L.rx_tk_update.restype = C.c_int
    L.rx_tk_update.argtypes = [P(RxTk), C.c_uint32, C.c_uint32, C.c_int, C.c_int]
    L.rx_on_symbol.restype = None
    L.rx_on_symbol.argtypes = [C.c_void_p, C.c_uint8, P(TrkSymbol)]
    L.rx_alm_note.restype = None
    L.rx_alm_note.argtypes = [P(F.NavDecoder), P(F.NavString)]
    L.rx_alm_k.restype = C.c_int
    L.rx_alm_k.argtypes = [C.c_uint8, P(C.c_int)]
    L.nav_decoder_init.restype = None
    L.nav_decoder_init.argtypes = [P(F.NavDecoder), C.c_void_p]
    L.nav_decoder_push.restype = C.c_int
    L.nav_decoder_push.argtypes = [P(F.NavDecoder), P(F.NavString)]
    L.nav_decode_word.restype = None
    L.nav_decode_word.argtypes = [P(F.NavWord), C.c_int, P(F.NavString)]
    return L


# --------------------------------------------------------------------------------------------------
# symbol re-sync
# --------------------------------------------------------------------------------------------------
def test_symbol_count_restart_drops_tk_anchor_and_queued_strings(dll_path):
    L = _lib(dll_path)
    lay = list((C.c_uint32 * 10).in_dll(L, "rx_host_layout"))
    sz_track, off_ch, sz_g, off_tk, off_anch, off_abs, off_gen, off_have_sym, off_sym_idx, off_sym_first = lay
    buf = C.create_string_buffer(sz_track)
    rx_t = C.c_void_p.in_dll(L, "rx")  # rx_t.t is the first member
    rx_t.value = C.addressof(buf)
    try:
        g = C.addressof(buf) + off_ch + 1 * sz_g  # channel 1
        u8 = lambda off: C.c_uint8.from_address(g + off)  # noqa: E731
        u32 = lambda off: C.c_uint32.from_address(g + off)  # noqa: E731
        tk = RxTk.from_address(g + off_tk)
        sym = TrkSymbol(1000, 0, 0, 0, 5000)
        L.rx_on_symbol(None, 1, C.byref(sym))
        assert u8(off_have_sym).value == 1 and u32(off_sym_first).value == 5000 and u8(off_gen).value == 0
        tk.have, tk.have_cand, tk.tk_s, tk.sym = 1, 1, 3600, 4000
        u8(off_anch).value = 1
        u8(off_abs).value = 1
        for idx in (5001, 5002, 5100):  # the count goes on: nothing changes
            sym.index = idx
            L.rx_on_symbol(None, 1, C.byref(sym))
        assert tk.have == 1 and tk.have_cand == 1 and u8(off_anch).value == 1 and u8(off_abs).value == 1
        assert u8(off_gen).value == 0 and u32(off_sym_first).value == 5000 and u32(off_sym_idx).value == 5100
        sym.index = 0  # trk_nav_reset after a >= 2 s gap: the count restarts
        L.rx_on_symbol(None, 1, C.byref(sym))
        assert tk.have == 0 and tk.have_cand == 0, "tk.sym belongs to the old count"
        assert u8(off_anch).value == 0 and u8(off_abs).value == 0
        assert u8(off_gen).value == 1, "strings queued in the old count must be dropped"
        assert u32(off_sym_first).value == 0 and u32(off_sym_idx).value == 0
        # a restart whose first symbol equals the old last index (old count was at 0) is caught too
        tk.have = 1
        L.rx_on_symbol(None, 1, C.byref(sym))
        assert tk.have == 0 and u8(off_gen).value == 2
        # other channels are untouched
        g0 = C.addressof(buf) + off_ch
        assert C.c_uint8.from_address(g0 + off_gen).value == 0
    finally:
        rx_t.value = None


# --------------------------------------------------------------------------------------------------
# tk confirmation
# --------------------------------------------------------------------------------------------------
def _upd(L, t, tk_s, sym, clean=True, veto=False):
    return L.rx_tk_update(C.byref(t), tk_s, sym, int(clean), int(veto))


def test_clean_first_string1_is_trusted_at_once(dll_path):
    L = _lib(dll_path)
    t = RxTk()
    assert _upd(L, t, 3600, 1000) == 1  # first fix not delayed
    assert (t.have, t.have_cand, t.tk_s, t.sym) == (1, 0, 3600, 1000)
    assert _upd(L, t, 3630, 4000) == 1  # next frame, same time line: re-based
    assert (t.tk_s, t.sym, t.have_cand) == (3630, 4000, 0)


def test_corrected_first_string1_needs_a_second_that_agrees(dll_path):
    L = _lib(dll_path)
    t = RxTk()
    assert _upd(L, t, 3600, 1000, clean=False) == 0
    assert t.have == 0 and t.have_cand == 1
    assert _upd(L, t, 3630, 4000, clean=False) == 1  # two decodes 30 s apart agree
    assert (t.have, t.tk_s, t.sym, t.have_cand) == (1, 3630, 4000, 0)
    # a miscorrected first decode is replaced by the next clean one (no tk held yet)
    t = RxTk()
    assert _upd(L, t, 7200 + 3600, 1000, clean=False) == 0
    assert _upd(L, t, 3630, 4000) == 1 and t.tk_s == 3630


def test_one_bad_decode_never_moves_a_held_tk(dll_path):
    L = _lib(dll_path)
    t = RxTk()
    _upd(L, t, 3600, 1000)
    for bad in (3630 + 30, 3630 + 3600, 3600):  # 30 s / 1 h off, or a stale repeat: clean parity even
        assert _upd(L, t, bad, 4000) == 0
        assert (t.have, t.tk_s, t.sym) == (1, 3600, 1000) and t.have_cand == 1
        assert _upd(L, t, 3630, 4000) == 1 and t.have_cand == 0  # the next good one agrees with the held tk
        t.tk_s, t.sym = 3600, 1000
    # a symbol count off by one string (not whole seconds) is a disagreement too
    assert _upd(L, t, 3630, 4005) == 0 and t.sym == 1000


def test_two_agreeing_decodes_replace_a_wrong_held_tk(dll_path):
    L = _lib(dll_path)
    t = RxTk()
    _upd(L, t, 3600 + 30, 1000)  # a wrong decode that passed parity (very rare)
    assert _upd(L, t, 3630, 4000) == 0 and (t.tk_s, t.sym) == (3630, 1000)
    assert _upd(L, t, 3660, 7000) == 1 and (t.tk_s, t.sym) == (3660, 7000)
    assert _upd(L, t, 3690, 10000) == 1  # and the new line is held from now on


def test_veto_by_other_channels_defers_the_first_tk(dll_path):
    L = _lib(dll_path)
    t = RxTk()
    assert _upd(L, t, 3600, 1000, veto=True) == 0 and t.have == 0
    assert _upd(L, t, 3630, 4000, veto=True) == 1  # confirmed by its own second decode
    assert t.have == 1 and t.tk_s == 3630


def test_tk_agreement_across_midnight(dll_path):
    L = _lib(dll_path)
    t = RxTk()
    _upd(L, t, 86370, 50)
    assert _upd(L, t, 0, 3050) == 1 and t.tk_s == 0
    assert _upd(L, t, 60, 9050) == 1  # 60 s later, a frame missed in between


# --------------------------------------------------------------------------------------------------
# almanac H_n table
# --------------------------------------------------------------------------------------------------
@pytest.fixture(scope="module")
def eph():
    return read_glonass_nav(REPO / "tests" / "data" / "glonass_brdc_2026263_trim.rnx")[1][0]


def _almanac(rng):
    out = {}
    for s in range(1, 25):
        out[s] = nm.AlmanacEntry(
            slot=s, channel=int(rng.integers(-7, 7)), healthy=True, m_type=1, tau_a_s=1e-5, lambda_sc=0.1,
            t_lambda_s=1000.0, delta_i_sc=0.01, delta_t_s=-100.0, delta_t_dot=0.0, eps=0.001, omega_sc=0.2)
    return out


def _feed(L, words, flip=None):
    """Words through nav_decode_word -> rx_alm_note -> nav_decoder_push, as rx_process_strings does.
    flip: {index: ICD bit} to corrupt one data bit of that word (Hamming corrects it)."""
    dec = F.NavDecoder()
    L.nav_decoder_init(C.byref(dec), None)
    for i, w in enumerate(words):
        if flip and i in flip:
            w ^= 1 << (flip[i] - 1)
        ns = F.NavString()
        L.nav_decode_word(C.byref(F.NavWord.from_int(w)), 0, C.byref(ns))
        L.rx_alm_note(C.byref(dec), C.byref(ns))
        L.nav_decoder_push(C.byref(dec), C.byref(ns))
    return dec


def _known(L):
    out = {}
    k = C.c_int()
    for s in range(0, 34):
        if L.rx_alm_k(s, C.byref(k)):
            out[s] = k.value
    return out


def test_almanac_k_collected_from_a_superframe(dll_path, eph):
    L = _lib(dll_path)
    alm = _almanac(np.random.default_rng(5))
    sf0 = (eph.tb_s - 900) // 150 * 150
    words = nm.encode_superframe(eph, alm, superframe_start_s=sf0 % 86400)
    assert _known(L) == {}
    _feed(L, words)
    assert _known(L) == {s: a.channel for s, a in alm.items()}


def test_almanac_needs_a_known_frame_clean_parity_and_continuity(dll_path, eph):
    L = _lib(dll_path)
    alm = _almanac(np.random.default_rng(6))
    sf0 = (eph.tb_s - 900) // 150 * 150
    words = nm.encode_superframe(eph, alm, superframe_start_s=sf0 % 86400)
    _feed(L, words[3:15])  # frame 1 without its string 1: frame unknown, nothing recorded
    assert _known(L) == {}
    # frame 2 (slots 6-10): string 9 (pair 8/9 = slot 7) Hamming-corrected; string 10 missing, so the
    # frame is unknown again for 11-15 (slots 8-10) until the next string 1
    f2 = words[15:30]
    _feed(L, f2[:9] + f2[10:], flip={8: 40})
    assert _known(L) == {6: alm[6].channel}
    # frame 3 complete; frame 5 strings 14/15 (B1/B2, ln) are not an almanac pair
    _feed(L, words[30:45] + words[60:75])
    got = _known(L)
    assert set(got) == {6, 11, 12, 13, 14, 15, 21, 22, 23, 24} and all(got[s] == alm[s].channel for s in got)
    k = C.c_int()
    assert L.rx_alm_k(0, C.byref(k)) == 0 and L.rx_alm_k(25, C.byref(k)) == 0
