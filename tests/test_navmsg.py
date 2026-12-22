"""Tests for glonass.navmsg: string coding, Hamming, relative code, fields, frames.

Expected values are transcribed by hand from GLONASS ICD L1/L2 Edition 5.1 (2008)
(PDF page numbers of ICD_GLONASS_5.1_(2008)_en.pdf): Table 4.5/4.6 (p.33-35),
Table 4.9/4.11 (p.39-41), Table 4.13 (p.42-43), Fig. 3.6 (p.21), section 3.3.2.2
(p.18-19). Bit positions below are typed from the tables, not read from the module.
"""

from __future__ import annotations

import datetime as dt
import itertools
import math
from pathlib import Path

import numpy as np
import pytest

from glonass import navmsg as nm
from glonass.constants import TIME_MARK_BITS
from glonass.ephemeris import date_to_nt_n4, nt_n4_to_date
from glonass.rinex_nav import read_glonass_nav
from glonass.simulate import Satellite, nav_symbols, string_symbols

FIXTURE = Path(__file__).parent / "data" / "glonass_brdc_2026263_trim.rnx"


# --------------------------------------------------------------------------
# Independent bit helpers (do not use the module's)
# --------------------------------------------------------------------------
def put(word: int, msb: int, lsb: int, value: int) -> int:
    return word | (value << (lsb - 1))


def sm(value: int, nbits: int) -> int:
    return (1 << (nbits - 1)) | -value if value < 0 else value


def data_parity_set(word: int, positions) -> int:
    return sum((word >> (p - 1)) & 1 for p in positions) & 1


def rng_word(rng) -> int:
    """Random data bits 9..84 (bit 85 idle = 0), check bits cleared."""
    w = 0
    for p in range(9, 85):
        w |= int(rng.integers(0, 2)) << (p - 1)
    return w


# --------------------------------------------------------------------------
# Time mark and relative code (ICD 3.3.2.2 PDF p.18-19, Fig 3.6 PDF p.21)
# --------------------------------------------------------------------------
class TestTimeMarkAndRelativeCode:
    def test_time_mark_is_shortened_mseq_missing_zero(self):
        # g(x) = 1 + x^3 + x^5, period 31. Find the rotation that starts with the 30
        # ICD chips; the removed 31st chip must be the idle "0" that bit 85 restores.
        state = [1, 0, 0, 0, 0]
        seq = []
        for _ in range(31):
            seq.append(state[4])
            state = [state[2] ^ state[4]] + state[:4]
        tm = [int(c) for c in "111110001101110101000010010110"]
        assert list(TIME_MARK_BITS) == tm
        rots = [seq[s:] + seq[:s] for s in range(31)]
        matches = [r for r in rots if r[:30] == tm]
        assert len(matches) == 1
        assert matches[0][30] == 0

    def test_figure_3_6_example(self):
        # Fig 3.6: relative-code symbols 0 1 1 0 1 (20 ms) -> bi-binary 0 1 1 0 1 0 0 1 1 0.
        rel = np.array([0, 1, 1, 0, 1] + [0] * 80, dtype=np.int8)
        sym = string_symbols(rel)
        assert list((sym[:10] < 0).astype(int)) == [0, 1, 1, 0, 1, 0, 0, 1, 1, 0]
        word, pol = nm.relative_decode(rel)
        # information bits b85.. = 0, 1^0, 1^1, 0^1, 1^0 = 0 1 0 1 1
        assert list(nm.word_to_bits(word)[:5]) == [0, 1, 0, 1, 1]
        assert pol == 0

    def test_relative_code_roundtrip_and_idle_first(self):
        rng = np.random.default_rng(1)
        for _ in range(50):
            w = nm.add_hamming(rng_word(rng))
            tx = nm.relative_encode(w)
            assert tx[0] == 0  # first transmitted chip completes the time-mark m-sequence
            for k in range(1, 85):
                assert tx[k] == nm.word_to_bits(w)[k] ^ tx[k - 1]
            assert nm.relative_decode(tx) == (w, 0)
            assert nm.relative_decode(1 - tx) == (w, 1)  # 180-degree ambiguity

    def test_symbols_to_bits_soft_pairs(self):
        rng = np.random.default_rng(2)
        w = nm.add_hamming(rng_word(rng))
        tx = nm.relative_encode(w)
        sym = nm.bits_to_symbols(tx)
        assert sym.size == 200
        assert np.array_equal(sym[170:], 1.0 - 2.0 * TIME_MARK_BITS)
        bits, soft = nm.symbols_to_tx_bits(sym[:170] * 0.37)
        assert np.array_equal(bits, tx)
        assert np.allclose(np.abs(soft), 0.37)


# --------------------------------------------------------------------------
# Hamming code (ICD 4.7, Table 4.13, PDF p.42-43)
# --------------------------------------------------------------------------
def _ranges(*spec):
    out = []
    for s in spec:
        if isinstance(s, tuple):
            out += range(s[0], s[1] + 1)
        else:
            out.append(s)
    return tuple(out)


TABLE_4_13 = (
    (9, 10, 12, 13, 15, 17, 19, 20, 22, 24, 26, 28, 30, 32, 34, 35, 37, 39, 41, 43,
     45, 47, 49, 51, 53, 55, 57, 59, 61, 63, 65, 66, 68, 70, 72, 74, 76, 78, 80, 82, 84),
    (9, 11, 12, 14, 15, 18, 19, 21, 22, 25, 26, 29, 30, 33, 34, 36, 37, 40, 41, 44,
     45, 48, 49, 52, 53, 56, 57, 60, 61, 64, 65, 67, 68, 71, 72, 75, 76, 79, 80, 83, 84),
    _ranges((10, 12), (16, 19), (23, 26), (31, 34), (38, 41), (46, 49), (54, 57), (62, 65),
            (69, 72), (77, 80), 85),
    _ranges((13, 19), (27, 34), (42, 49), (58, 65), (73, 80)),
    _ranges((20, 34), (50, 65), (81, 85)),
    _ranges((35, 65)),
    _ranges((66, 85)),
)  # fmt: skip


class TestHamming:
    def test_check_sets_match_table_4_13(self):
        assert nm.CHECK_SETS == TABLE_4_13

    def test_check_bits_zero_all_checksums(self):
        rng = np.random.default_rng(3)
        for _ in range(100):
            w = nm.add_hamming(rng_word(rng))
            for k, s in enumerate(TABLE_4_13):  # C_k = beta_k xor parity(set)
                assert ((w >> k) & 1) ^ data_parity_set(w, s) == 0
            assert bin(w).count("1") % 2 == 0  # C_sigma over bits 1..85
            assert nm.hamming_decode(w).status == "ok"

    def test_every_single_data_error_is_corrected(self):
        rng = np.random.default_rng(4)
        w = nm.add_hamming(rng_word(rng))
        for i in range(9, 86):
            r = nm.hamming_decode(w ^ (1 << (i - 1)))
            assert r.status == "corrected" and r.corrected_bit == i and r.word == w

    def test_icor_formula_by_hand(self):
        # Error in bit 9: C1 = C2 = 1 -> 0b11 = 3, K = 2 -> i_cor = 3 + 8 - 2 = 9.
        w = nm.add_hamming(0)
        r = nm.hamming_decode(w ^ (1 << 8))
        assert r.syndrome == (1, 1, 0, 0, 0, 0, 0) and r.c_sigma == 1 and r.corrected_bit == 9
        # Error in bit 85: sets C3, C5, C7 -> 0b1010100 = 84, K = 7 -> 84 + 8 - 7 = 85.
        r = nm.hamming_decode(w ^ (1 << 84))
        assert r.syndrome == (0, 0, 1, 0, 1, 0, 1) and r.corrected_bit == 85

    def test_check_bit_errors(self):
        w = nm.add_hamming(rng_word(np.random.default_rng(5)))
        for k in range(1, 8):  # beta1..beta7: rule (a), string accepted as is
            r = nm.hamming_decode(w ^ (1 << (k - 1)))
            assert r.status == "check_bit" and r.word == w ^ (1 << (k - 1))
        assert nm.hamming_decode(w ^ (1 << 7)).status == "erased"  # beta8: rule (c)

    def test_all_double_errors_detected(self):
        w = nm.add_hamming(rng_word(np.random.default_rng(6)))
        for i, j in itertools.combinations(range(1, 86), 2):
            r = nm.hamming_decode(w ^ (1 << (i - 1)) ^ (1 << (j - 1)))
            assert r.status == "erased", (i, j)

    def test_single_channel_bit_error_after_relative_code(self):
        # One wrong 20 ms bit on air -> two adjacent information-bit errors after
        # relative decoding -> detected (erased), never silently accepted.
        w = nm.add_hamming(rng_word(np.random.default_rng(7)))
        tx = nm.relative_encode(w)
        for k in range(1, 84):  # tx index 1..83 = bits 84..2
            bad = tx.copy()
            bad[k] ^= 1
            assert nm.decode_tx_bits(bad).hamming.status == "erased"
        bad = tx.copy()
        bad[0] ^= 1  # c85: only b84 changes -> single error, corrected
        r = nm.decode_tx_bits(bad).hamming
        assert r.status == "corrected" and r.word == w
        bad = tx.copy()
        bad[84] ^= 1  # c1: only beta1 changes
        assert nm.decode_tx_bits(bad).hamming.status == "check_bit"


# --------------------------------------------------------------------------
# Field layouts and scale factors
# --------------------------------------------------------------------------
# (kind, name, msb, lsb, signed, scale) typed from Tables 4.5/4.6 and 4.9/4.11.
KM = 1000.0
EXPECTED_LAYOUT = [
    (1, "p1", 78, 77, False, 1), (1, "tk_h", 76, 72, False, 1), (1, "tk_m", 71, 66, False, 1),
    (1, "tk_30s", 65, 65, False, 1), (1, "vx", 64, 41, True, 2**-20 * KM),
    (1, "ax", 40, 36, True, 2**-30 * KM), (1, "x", 35, 9, True, 2**-11 * KM),
    (2, "bn", 80, 78, False, 1), (2, "p2", 77, 77, False, 1), (2, "tb", 76, 70, False, 900),
    (2, "vy", 64, 41, True, 2**-20 * KM), (2, "ay", 40, 36, True, 2**-30 * KM),
    (2, "y", 35, 9, True, 2**-11 * KM),
    (3, "p3", 80, 80, False, 1), (3, "gamma_n", 79, 69, True, 2**-40), (3, "p", 67, 66, False, 1),
    (3, "ln", 65, 65, False, 1), (3, "vz", 64, 41, True, 2**-20 * KM),
    (3, "az", 40, 36, True, 2**-30 * KM), (3, "z", 35, 9, True, 2**-11 * KM),
    (4, "tau_n", 80, 59, True, 2**-30), (4, "delta_tau_n", 58, 54, True, 2**-30),
    (4, "en", 53, 49, False, 1), (4, "p4", 34, 34, False, 1), (4, "ft", 33, 30, False, 1),
    (4, "nt", 26, 16, False, 1), (4, "n", 15, 11, False, 1), (4, "m_type", 10, 9, False, 1),
    (5, "na", 80, 70, False, 1), (5, "tau_c", 69, 38, True, 2**-31), (5, "n4", 36, 32, False, 1),
    (5, "tau_gps", 31, 10, True, 2**-30), (5, "ln", 9, 9, False, 1),
    ("alm_a", "cn", 80, 80, False, 1), ("alm_a", "mn", 79, 78, False, 1),
    ("alm_a", "slot", 77, 73, False, 1), ("alm_a", "tau_a", 72, 63, True, 2**-18),
    ("alm_a", "lambda_a", 62, 42, True, 2**-20), ("alm_a", "delta_i", 41, 24, True, 2**-20),
    ("alm_a", "eps", 23, 9, False, 2**-20),
    ("alm_b", "omega", 80, 65, True, 2**-15), ("alm_b", "t_lambda", 64, 44, False, 2**-5),
    ("alm_b", "delta_t", 43, 22, True, 2**-9), ("alm_b", "delta_t_dot", 21, 15, True, 2**-14),
    ("alm_b", "hn", 14, 10, False, 1), ("alm_b", "ln", 9, 9, False, 1),
    ("f5s14", "b1", 80, 70, True, 2**-10), ("f5s14", "b2", 69, 60, True, 2**-16),
    ("f5s14", "kp", 59, 58, False, 1), ("f5s15", "ln", 9, 9, False, 1),
]  # fmt: skip

# Reserved bits, Table 4.12 (PDF p.41), per string kind.
RESERVED = {
    1: [79, 80], 2: list(range(65, 70)), 3: [68], 4: [27, 28, 29] + list(range(35, 49)),
    5: [37], "f5s14": list(range(9, 58)), "f5s15": list(range(10, 81)),
}  # fmt: skip


class TestFieldLayout:
    def test_layout_matches_icd_tables(self):
        got = [
            (kind, f.name, f.msb, f.lsb, f.signed, f.scale)
            for kind, fields in nm.STRING_FIELDS.items()
            for f in fields
        ]
        assert sorted(got, key=str) == sorted(EXPECTED_LAYOUT, key=str)

    @pytest.mark.parametrize("kind", list(nm.STRING_FIELDS))
    def test_fields_tile_the_string(self, kind):
        # m (81-84) + fields + reserved cover 9..84 exactly once (bits 1-8 Hamming, 85 idle).
        used = list(range(81, 85)) + RESERVED.get(kind, [])
        for f in nm.STRING_FIELDS[kind]:
            used += range(f.lsb, f.msb + 1)
        assert sorted(used) == list(range(9, 85))

    def test_string1_hand_built(self):
        # tk = 13:47:30, x = -12345.6789 km, vx = +3.1415 km/s, ax = -2 LSB, P1 = 0b10
        x_raw = round(12345.6789 / 2**-11)
        vx_raw = round(3.1415 / 2**-20)
        w = put(0, 84, 81, 1)
        w = put(w, 78, 77, 0b10)
        w = put(w, 76, 72, 13)
        w = put(w, 71, 66, 47)
        w = put(w, 65, 65, 1)
        w = put(w, 64, 41, sm(vx_raw, 24))
        w = put(w, 40, 36, sm(-2, 5))
        w = put(w, 35, 9, sm(-x_raw, 27))
        s = nm.decode_word(nm.add_hamming(w))
        assert s.hamming.status == "ok" and s.m == 1
        assert s.values["tk"] == 13 * 3600 + 47 * 60 + 30
        assert s.raw["p1"] == 2
        assert s.values["x"] == pytest.approx(-x_raw * 2**-11 * 1000, abs=0)
        assert s.values["vx"] == pytest.approx(vx_raw * 2**-20 * 1000, abs=0)
        assert s.values["ax"] == -2 * 2**-30 * 1000
        # the sign bit of x is bit 35
        assert (w >> 34) & 1 == 1

    def test_string4_hand_built(self):
        w = put(0, 84, 81, 4)
        w = put(w, 80, 59, sm(-123456, 22))  # tau_n
        w = put(w, 58, 54, sm(-15, 5))  # delta_tau_n: -15 LSB = -13.97 ns (Table 4.5 range)
        w = put(w, 53, 49, 7)  # E_n
        w = put(w, 34, 34, 1)  # P4
        w = put(w, 33, 30, 3)  # F_T
        w = put(w, 26, 16, 1461)  # N_T
        w = put(w, 15, 11, 24)  # n
        w = put(w, 10, 9, 1)  # M
        s = nm.decode_word(nm.add_hamming(w))
        assert s.values["tau_n"] == -123456 * 2**-30
        assert s.values["delta_tau_n"] == pytest.approx(-13.97e-9, abs=0.01e-9)
        assert (s.raw["en"], s.raw["p4"], s.raw["ft"], s.raw["nt"], s.raw["n"], s.raw["m_type"]) == (
            7, 1, 3, 1461, 24, 1)  # fmt: skip

    def test_almanac_hand_built(self):
        wa = put(0, 84, 81, 8)
        wa = put(wa, 80, 80, 1)
        wa = put(wa, 79, 78, 1)
        wa = put(wa, 77, 73, 7)
        wa = put(wa, 72, 63, sm(-100, 10))
        wa = put(wa, 62, 42, sm(-2**19, 21))
        wa = put(wa, 41, 24, sm(12345, 18))
        wa = put(wa, 23, 9, 1000)
        wb = put(0, 84, 81, 9)
        wb = put(wb, 80, 65, sm(-2**14, 16))
        wb = put(wb, 64, 44, 44100 * 32)
        wb = put(wb, 43, 22, sm(-2655 * 512, 22))
        wb = put(wb, 21, 15, sm(3, 7))
        wb = put(wb, 14, 10, 27)  # H = 27 -> k = -5 (Table 4.10)
        sa = nm.decode_word(nm.add_hamming(wa))
        sb = nm.decode_word(nm.add_hamming(wb))
        a = nm.almanac_from_strings(sa, sb)
        assert (a.slot, a.healthy, a.m_type, a.channel) == (7, True, 1, -5)
        assert a.tau_a_s == -100 * 2**-18
        assert a.lambda_sc == -0.5
        assert a.delta_i_sc == 12345 * 2**-20
        assert a.eps == 1000 * 2**-20
        assert a.omega_sc == -0.5
        assert a.t_lambda_s == 44100.0
        assert a.delta_t_s == -2655.0
        assert a.delta_t_dot == 3 * 2**-14
        assert a.draconic_period_s == 43200.0 - 2655.0

    @pytest.mark.parametrize("kind", list(nm.STRING_FIELDS))
    def test_random_roundtrip_every_field(self, kind):
        rng = np.random.default_rng(100 + list(nm.STRING_FIELDS).index(kind))
        m = {"alm_a": 6, "alm_b": 7, "f5s14": 14, "f5s15": 15}.get(kind, kind)
        frame = 5 if kind in ("f5s14", "f5s15") else None
        fields = nm.STRING_FIELDS[kind]
        for trial in range(200):
            raw = {}
            for f in fields:
                if f.signed:
                    lim = 2 ** (f.nbits - 1) - 1
                    # include the extremes and negative zero's neighbours explicitly
                    raw[f.name] = [lim, -lim, -1, 1, 0][trial] if trial < 5 else int(rng.integers(-lim, lim + 1))
                else:
                    raw[f.name] = [2**f.nbits - 1, 0][trial % 2] if trial < 2 else int(rng.integers(0, 2**f.nbits))
            w = nm.pack_string(m, raw, frame, raw=True)
            s = nm.decode_word(w, frame)
            assert s.hamming.status == "ok" and s.m == m and s.kind == kind
            for f in fields:
                assert s.raw[f.name] == raw[f.name]
                assert s.values[f.name] == raw[f.name] * f.scale
            assert w >> 84 == 0  # idle bit

    def test_negative_zero_decodes_to_zero(self):
        w = put(put(0, 84, 81, 1), 35, 9, 1 << 26)  # x = "-0"
        assert nm.decode_word(nm.add_hamming(w)).values["x"] == 0.0

    def test_out_of_range_raises(self):
        with pytest.raises(ValueError):
            nm.pack_string(1, {"x": 2**26 * 2**-11 * 1000})  # one LSB beyond +range
        with pytest.raises(ValueError):
            nm.pack_string(4, {"n": 32})
        with pytest.raises(ValueError):
            nm.pack_string(2, {"tb": -900.0})

    def test_channel_mapping_table_4_10(self):
        assert [nm.h_to_channel(h) for h in (31, 30, 29, 28, 27, 26, 25)] == [-1, -2, -3, -4, -5, -6, -7]
        assert [nm.h_to_channel(h) for h in range(0, 7)] == list(range(0, 7))
        for k in range(-7, 7):
            assert nm.h_to_channel(nm.channel_to_h(k)) == k


# --------------------------------------------------------------------------
# Real ephemerides through the encoder/decoder
# --------------------------------------------------------------------------
@pytest.fixture(scope="module")
def rinex():
    return read_glonass_nav(FIXTURE)


LSB = {"pos": 2**-11 * 1000, "vel": 2**-20 * 1000, "acc": 2**-30 * 1000}


class TestEphemerisStrings:
    def test_rinex_ephemerides_roundtrip(self, rinex):
        hdr, ephs = rinex
        for e in ephs:
            words = nm.ephemeris_to_strings(e, tau_c_s=hdr.tau_c_s)
            strs = {k + 1: nm.decode_word(w) for k, w in enumerate(words)}
            assert all(s.hamming.status == "ok" for s in strs.values())
            assert [s.m for s in strs.values()] == [1, 2, 3, 4, 5]
            d = nm.ephemeris_from_strings(strs, e.freq_num)
            assert d.slot == e.slot and d.tb_s == e.tb_s and d.date == e.date
            for key, a, b in (("pos", d.pos_m, e.pos_m), ("vel", d.vel_mps, e.vel_mps), ("acc", d.acc_mps2, e.acc_mps2)):
                assert np.all(np.abs(np.subtract(a, b)) <= LSB[key] / 2 + 1e-9), key
            assert abs(d.tau_n_s - e.tau_n_s) <= 2**-31
            assert abs(d.gamma_n - e.gamma_n) <= 2**-41
            assert abs(d.tau_c_s - hdr.tau_c_s) <= 2**-32
            assert d.health == e.health

    def test_nt_n4(self):
        # ICD A.3.1.3 worked example: N_T = 839, N_4 = 2 -> year 2002
        assert nt_n4_to_date(839, 2).year == 2002
        assert nt_n4_to_date(1, 8) == dt.date(2024, 1, 1)
        assert nt_n4_to_date(1461, 8) == dt.date(2027, 12, 31)
        assert date_to_nt_n4(dt.date(2026, 9, 20)) == (994, 8)
        for d in (dt.date(1996, 1, 1), dt.date(2000, 2, 29), dt.date(2026, 12, 31)):
            assert nt_n4_to_date(*date_to_nt_n4(d)) == d


def _almanac(rng, slot: int, k: int) -> nm.AlmanacEntry:
    q = lambda v, lsb: round(v / lsb) * lsb  # noqa: E731
    return nm.AlmanacEntry(
        slot=slot, channel=k, healthy=bool(slot % 3), m_type=1,
        tau_a_s=q(rng.uniform(-1e-3, 1e-3), 2**-18), lambda_sc=q(rng.uniform(-1, 1), 2**-20),
        t_lambda_s=q(rng.uniform(0, 44100), 2**-5), delta_i_sc=q(rng.uniform(-0.06, 0.06), 2**-20),
        delta_t_s=q(rng.uniform(-3000, 3000), 2**-9), delta_t_dot=q(rng.uniform(-3e-3, 3e-3), 2**-14),
        eps=q(rng.uniform(0, 0.03), 2**-20), omega_sc=q(rng.uniform(-1, 1), 2**-15),
    )  # fmt: skip


class TestFrames:
    def test_superframe_structure(self, rinex):
        hdr, ephs = rinex
        e = ephs[0]
        rng = np.random.default_rng(12)
        alm = {s: _almanac(rng, s, (s % 14) - 7) for s in range(1, 25)}
        words = nm.encode_superframe(e, alm, superframe_start_s=1500.0, tau_c_s=hdr.tau_c_s,
                                     b1_s=0.123, b2=-1e-3, kp=0b10)  # fmt: skip
        assert len(words) == 75
        dec = [nm.decode_word(w, frame=i // 15 + 1) for i, w in enumerate(words)]
        assert all(d.hamming.status == "ok" for d in dec)
        assert [d.m for d in dec] == list(range(1, 16)) * 5
        for f in range(5):
            s1 = dec[15 * f]
            assert s1.values["tk"] == 1500.0 + 30 * f
            assert nm.frame_in_superframe(s1.values["tk"]) == f + 1
            assert dec[15 * f + 2].raw["p3"] == (0 if f == 4 else 1)
        got = {}
        for f in range(5):
            for m in range(6, 16, 2):
                a, b = dec[15 * f + m - 1], dec[15 * f + m]
                if a.kind == "alm_a":
                    entry = nm.almanac_from_strings(a, b)
                    assert entry.slot == nm.almanac_slot_for(f + 1, m)
                    got[entry.slot] = entry
        assert got == alm
        s74, s75 = dec[73], dec[74]
        assert s74.kind == "f5s14" and s75.kind == "f5s15"
        assert s74.values["b1"] == pytest.approx(0.123, abs=2**-11)
        assert s74.values["b2"] == pytest.approx(-1e-3, abs=2**-17)
        assert s74.raw["kp"] == 0b10

    def test_string_timing(self):
        assert nm.string_end_time(0.0, 1) == 2.0
        assert nm.string_end_time(86370.0, 15) == 0.0
        assert nm.superframe_string_index(5, 15) == 75
        assert nm.split_tk(13 * 3600 + 47 * 60 + 30) == (13, 47, 1)
        with pytest.raises(ValueError):
            nm.split_tk(31.0)


# --------------------------------------------------------------------------
# Symbol stream -> strings -> ephemeris (simulator helper)
# --------------------------------------------------------------------------
class TestSymbolDecode:
    @pytest.mark.parametrize("invert", [False, True])
    def test_symbols_to_ephemeris(self, rinex, invert):
        hdr, ephs = rinex
        e = ephs[3]
        start = e.tb_s - 900.0 + 6.0  # mid-frame start: strings 4.. first
        bits = nm.simulator_data_bits(e, start_s=start, n_strings=40, tau_c_s=hdr.tau_c_s)
        assert bits.shape == (40, 85) and not bits[:, 0].any()
        Satellite(k=e.freq_num, data_bits=bits)  # accepted by the simulator dataclass
        rng = np.random.default_rng(13)
        sym = nav_symbols(40, bits)
        lead = rng.choice([-1.0, 1.0], size=123)
        stream = np.concatenate([lead, sym]) * (-1.0 if invert else 1.0)
        stream = stream + 0.35 * rng.standard_normal(stream.size)  # ~9 dB symbol SNR

        asm = nm.StringAssembler()
        out = []
        for chunk in np.array_split(stream, 17):  # incremental feeding
            out += asm.push(chunk)
        assert len(out) == 39  # the first string (m=4) has no preceding time mark in the stream
        assert all(s.hamming.status == "ok" for s in out)
        assert all(s.polarity == int(invert) for s in out)
        idx = [s.symbol_index for s in out]
        assert np.all(np.diff(idx) == 200)
        first_m = [s.m for s in out][:3]
        assert first_m == [5, 6, 7]

        dec = nm.NavDecoder(freq_num=e.freq_num)
        news = [x for s in out if (x := dec.push(s)) is not None]
        assert news, "no ephemeris assembled"
        d = news[-1]
        assert d.slot == e.slot and d.tb_s == e.tb_s and d.freq_num == e.freq_num
        assert d.date == e.date
        assert np.all(np.abs(np.subtract(d.pos_m, e.pos_m)) <= LSB["pos"] / 2 + 1e-9)
        assert d.tau_c_s == pytest.approx(hdr.tau_c_s, abs=2**-32)
        # first string 1 seen starts at the next frame boundary
        s1 = next(s for s in out if s.m == 1)
        assert s1.values["tk"] == (start // 30 + 1) * 30

    def test_noise_only_never_emits(self):
        # False time-mark hits occur in noise (~1 per 10^4 symbols at 0.8), but a lock
        # needs two good time marks 200 symbols apart, so nothing is emitted.
        for seed in range(14, 20):
            noise = np.random.default_rng(seed).standard_normal(20000)
            assert nm.strings_from_symbols(noise) == []

    def test_survives_a_corrupted_time_mark(self):
        bits = nm.words_to_data_bits([nm.pack_string(m, {}) for m in range(1, 9)])
        sym = nav_symbols(8, bits)
        sym[570:600] = 1.0  # wipe the time mark after string 3
        out = nm.strings_from_symbols(sym)
        # string 1 has no preceding mark in the stream; strings 2-8 each have at least
        # one good bracketing mark (string 4's preceding one is the wiped mark)
        assert [s.m for s in out] == [2, 3, 4, 5, 6, 7, 8]
        assert all(s.hamming.status == "ok" for s in out)
        assert [round(s.time_mark_corr, 3) for s in out][2] < 0.8

    def test_time_mark_correlation_peak(self):
        bits = nm.words_to_data_bits([nm.pack_string(1, {"tk_h": 1})] * 3)
        sym = nav_symbols(3, bits)
        c = nm.time_mark_correlation(sym)
        peaks = np.flatnonzero(np.abs(c) >= 0.8)
        assert list(peaks) == [170, 370, 570]
        assert math.isclose(c[170], 1.0)
