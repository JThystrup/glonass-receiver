"""firmware/lib/nav/navmsg.c against glonass/navmsg.py (host DLL via ctypes).

Run:  .venv/Scripts/python -m pytest -q -o addopts="" tests/test_fw_nav.py
Everything is seeded; the DLL is built on first use by firmware/host_tests/build_nav_dll.py.
Also holds the RISC-V size / soft-float audit (skipped when the cross compiler is absent).
"""
from __future__ import annotations

import ctypes as C
import math
import sys
from pathlib import Path

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "firmware" / "host_tests"))
sys.path.insert(0, str(REPO))

import fwnav as F  # noqa: E402
from glonass import navmsg as nm  # noqa: E402
from glonass.constants import TIME_MARK_BITS  # noqa: E402
from glonass.rinex_nav import read_glonass_nav  # noqa: E402

FIXTURE = REPO / "tests" / "data" / "glonass_brdc_2026263_trim.rnx"
HAM_STATUS = {"ok": 0, "check_bit": 1, "corrected": 2, "erased": 3}


@pytest.fixture(scope="module")
def L(mingw_gcc):  # skips without the mingw-w64 gcc (conftest.py)
    return F.lib()


@pytest.fixture(scope="module")
def ephs():
    return read_glonass_nav(FIXTURE)[1]


def rng_word(rng) -> int:
    w = 0
    for p in range(9, 85):
        w |= int(rng.integers(0, 2)) << (p - 1)
    return w


# --------------------------------------------------------------------------
# bit helpers, Hamming code (ICD 5.1 4.7, Table 4.13 PDF p.42-43)
# --------------------------------------------------------------------------
class TestHamming:
    def test_get_set_bits_and_sign_magnitude(self, L):
        rng = np.random.default_rng(3)
        for _ in range(200):
            w = rng_word(rng) | int(rng.integers(0, 256))
            msb = int(rng.integers(2, 86))
            lsb = int(rng.integers(max(1, msb - 31), msb + 1))
            assert L.nav_get_bits(F.word(w), msb, lsb) == nm.get_bits(w, msb, lsb)
            nb = msb - lsb + 1
            raw = int(rng.integers(0, 1 << nb))
            assert L.nav_sm_decode(raw, nb) == nm.sm_decode(raw, nb)
            v = int(rng.integers(-(2 ** (nb - 1) - 1), 2 ** (nb - 1)))
            assert L.nav_sm_encode(v, nb) == nm.sm_encode(v, nb)
            ww = F.word(0)
            L.nav_set_bits(ww, msb, lsb, raw)
            assert ww.to_int() == nm.set_bits(0, msb, lsb, raw)

    def test_check_bits_match_reference(self, L):
        rng = np.random.default_rng(4)
        for _ in range(500):
            w = rng_word(rng)
            assert L.nav_hamming_check_bits(F.word(w)) == nm.hamming_check_bits(w)
            ww = F.word(w | int(rng.integers(0, 256)))
            L.nav_add_hamming(ww)
            assert ww.to_int() == nm.add_hamming(w)

    def test_every_single_error_handled_like_reference(self, L):
        rng = np.random.default_rng(5)
        for _ in range(40):
            w = nm.add_hamming(rng_word(rng))
            st, cw, cb = F.hamming_decode(w)
            assert (st, cw, cb) == (0, w, 0)
            for e in range(1, 86):
                we = w ^ (1 << (e - 1))
                r = nm.hamming_decode(we)
                st, cw, cb = F.hamming_decode(we)
                assert st == HAM_STATUS[r.status], (e, r.status, st)
                assert cw == r.word
                if r.status == "corrected":
                    assert cb == e and cw == w
                if e >= 9:
                    assert st == 2  # every data-bit error is corrected

    def test_double_errors_detected(self, L):
        rng = np.random.default_rng(6)
        for _ in range(300):
            w = nm.add_hamming(rng_word(rng))
            a, b = (int(v) + 1 for v in rng.choice(85, 2, replace=False))
            we = w ^ (1 << (a - 1)) ^ (1 << (b - 1))
            r = nm.hamming_decode(we)
            st, cw, cb = F.hamming_decode(we)
            assert st == HAM_STATUS[r.status] == 3


# --------------------------------------------------------------------------
# relative code, meander, time mark
# --------------------------------------------------------------------------
class TestRelativeCode:
    def test_encode_decode_roundtrip(self, L):
        rng = np.random.default_rng(7)
        for _ in range(200):
            w = nm.add_hamming(rng_word(rng))
            tx = F.relative_encode(w)
            assert tx == list(nm.relative_encode(w))
            assert tx[0] == 0
            s = F.decode_tx_bits(tx)
            assert s.word.to_int() == w and s.polarity == 0 and s.hamming == 0
            inv = [1 - b for b in tx]
            s2 = F.decode_tx_bits(inv)
            assert s2.word.to_int() == w and s2.polarity == 1

    def test_symbols_to_bits_soft(self, L):
        rng = np.random.default_rng(8)
        for _ in range(100):
            w = nm.add_hamming(rng_word(rng))
            tx = nm.relative_encode(w)
            syms = nm.bits_to_symbols(tx)  # 200 bipolar floats
            soft = (syms[:170] * 7 + rng.normal(0, 1.5, 170)).round().clip(-127, 127).astype(np.int8)
            got = (C.c_uint8 * 85)()
            sv = (C.c_int16 * 85)()
            L.nav_symbols_to_tx_bits((C.c_int8 * 170)(*soft.tolist()), got, sv)
            py_bits, py_soft = nm.symbols_to_tx_bits(soft.astype(float))
            assert list(got) == list(py_bits)
            assert np.array_equal(np.array(list(sv)), soft[0::2].astype(int) - soft[1::2].astype(int))
            # and the C meander generator agrees with the simulator's
            cs = (C.c_int8 * 200)()
            L.nav_bits_to_symbols((C.c_uint8 * 85)(*tx.tolist()), cs)
            assert np.array_equal(np.array(list(cs)), syms.astype(int))

    def test_time_mark_correlation(self, L):
        tm = (1 - 2 * TIME_MARK_BITS).astype(np.int8)
        num, den = C.c_int32(), C.c_int32()
        L.nav_time_mark_corr((C.c_int8 * 30)(*tm.tolist()), C.byref(num), C.byref(den))
        assert (num.value, den.value) == (30, 30)
        L.nav_time_mark_corr((C.c_int8 * 30)(*(-tm).tolist()), C.byref(num), C.byref(den))
        assert (num.value, den.value) == (-30, 30)


# --------------------------------------------------------------------------
# fields (Tables 4.5/4.6/4.9/4.11)
# --------------------------------------------------------------------------
class TestFields:
    def test_layout_matches_reference_tables(self, L):
        kinds = {1: 1, 2: 2, 3: 3, 4: 4, 5: 5, "alm_a": 6, "alm_b": 7, "f5s14": 8, "f5s15": 9}
        for key, kind in kinds.items():
            # the C tables are private; check them through pack/unpack of every field value
            fields = nm.STRING_FIELDS[key]
            m = key if isinstance(key, int) else {"alm_a": 6, "alm_b": 7, "f5s14": 14, "f5s15": 15}[key]
            frame = 5 if key in ("f5s14", "f5s15") else 1
            rng = np.random.default_rng(kind)
            for _ in range(50):
                vals = []
                for f in fields:
                    if f.signed:
                        vals.append(int(rng.integers(-(2 ** (f.nbits - 1) - 1), 2 ** (f.nbits - 1))))
                    else:
                        vals.append(int(rng.integers(0, 2 ** f.nbits)))
                w = nm.pack_string(m, {f.name: v for f, v in zip(fields, vals)}, frame, raw=True)
                cw = F.NavWord()
                arr = (C.c_int32 * len(vals))(*vals)
                assert L.nav_pack_string(m, frame, arr, len(vals), cw) == 0
                assert cw.to_int() == w
                s = F.decode_word(w, frame)
                assert s.kind == kind and s.m == m
                assert s.fields() == vals
                py = nm.decode_word(w, frame)
                assert [py.raw[f.name] for f in fields] == vals

    def test_string_kind_and_frame_helpers(self, L):
        for m in range(1, 16):
            for frame in (0, 1, 4, 5):
                kind = nm.string_kind(m, frame or None)
                exp = {1: 1, 2: 2, 3: 3, 4: 4, 5: 5, "alm_a": 6, "alm_b": 7, "f5s14": 8, "f5s15": 9}[kind]
                assert L.nav_string_kind(m, frame) == exp
                assert L.nav_almanac_slot_for(frame, m) == (nm.almanac_slot_for(frame, m) or 0)
        for tk in (0, 30, 60, 150, 86370, 43200 + 90):
            assert L.nav_frame_in_superframe(tk) == nm.frame_in_superframe(tk)
            for m in (1, 7, 15):
                assert L.nav_string_end_time(tk, m) == nm.string_end_time(tk, m)
                assert L.nav_string_start_time(tk, m) == (nm.string_end_time(tk, m) - 2) % 86400
        for h in range(32):
            assert L.nav_h_to_channel(h) == nm.h_to_channel(h)
        for k in range(-7, 7):
            assert L.nav_channel_to_h(k) == nm.channel_to_h(k)

    def test_out_of_range_pack_rejected(self, L):
        cw = F.NavWord()
        arr = (C.c_int32 * 7)(0, 0, 0, 0, 2 ** 23, 0, 0)  # vx needs |v| <= 2^23 - 1
        assert L.nav_pack_string(1, 1, arr, 7, cw) == -1
        arr = (C.c_int32 * 7)(4, 0, 0, 0, 0, 0, 0)  # p1 is 2 bits
        assert L.nav_pack_string(1, 1, arr, 7, cw) == -1

    def test_rinex_ephemerides_roundtrip_fields(self, L, ephs):
        for e in ephs[::5]:
            words = nm.encode_frame(1, e, tk_s=(e.tb_s - 900) % 86400 // 30 * 30)
            for m, w in enumerate(words, 1):
                py = nm.decode_word(w)
                c = F.decode_word(w)
                assert c.hamming == 0 and c.valid
                assert c.fields() == [v for k, v in py.raw.items() if k != "m"]
                if m == 1:
                    assert c.tk_s == py.values["tk"]


# --------------------------------------------------------------------------
# symbol stream -> strings -> ephemeris / almanac (assembler + decoder)
# --------------------------------------------------------------------------
def _almanac(rng, slots):
    out = {}
    for s in slots:
        out[s] = nm.AlmanacEntry(
            slot=s, channel=int(rng.integers(-7, 7)), healthy=bool(rng.integers(0, 2)), m_type=1,
            tau_a_s=float(rng.uniform(-1e-3, 1e-3)), lambda_sc=float(rng.uniform(-1, 1)),
            t_lambda_s=float(rng.uniform(0, 44100)), delta_i_sc=float(rng.uniform(-0.05, 0.05)),
            delta_t_s=float(rng.uniform(-3000, 3000)), delta_t_dot=float(rng.uniform(-0.003, 0.003)),
            eps=float(rng.uniform(0, 0.03)), omega_sc=float(rng.uniform(-1, 1)))
    return out


def _stream(words, invert=False):
    syms = np.concatenate([nm.bits_to_symbols(nm.relative_encode(w)) for w in words]).astype(np.int8)
    return -syms if invert else syms


def _run_asm(L, syms):
    a = F.NavAsm()
    L.nav_asm_init(a)
    out = []
    s = F.NavString()
    idx = C.c_uint32()
    corr = C.c_int32()
    for v in syms.tolist():
        if L.nav_asm_push(a, int(v), s, C.byref(idx), C.byref(corr)):
            out.append((F.NavString.from_buffer_copy(s), idx.value, corr.value))
    return a, out


class TestAssembler:
    @pytest.mark.parametrize("invert", [False, True], ids=["upright", "inverted"])
    def test_superframe_stream_matches_reference(self, L, ephs, invert):
        rng = np.random.default_rng(11)
        e = ephs[3]
        sf0 = (e.tb_s - 900) // 150 * 150
        words = nm.encode_superframe(e, _almanac(rng, range(1, 25)), superframe_start_s=sf0 % 86400,
                                     tau_c_s=-2.79e-9, na=123)
        lead = rng.choice([-1, 1], size=137).astype(np.int8)  # random symbols before the first string
        syms = np.concatenate([lead, _stream(words, invert), _stream(words[:2], invert)])
        a, got = _run_asm(L, syms)
        ref = nm.StringAssembler().push(syms.astype(float))
        assert len(got) == len(ref) == 76  # 75 strings + 1 of the repeat (last one waits for its mark)
        for (cs, cidx, ccorr), r in zip(got, ref):
            assert cs.m == r.m and cs.word.to_int() == r.word and cs.polarity == r.polarity
            assert cs.hamming == 0 and cidx == r.symbol_index
            assert ccorr == (-30 if invert else 30)
        assert a.n_false_locks == 0 and a.n_strings == 76 and L.nav_asm_locked(a)

    def test_bit_errors_and_time_mark_hits(self, L, ephs):
        rng = np.random.default_rng(12)
        e = ephs[0]
        sf0 = (e.tb_s - 900) // 150 * 150
        words = nm.encode_superframe(e, None, superframe_start_s=sf0 % 86400)[:20]
        syms = _stream(words)
        # one Manchester pair flipped in string 3 (bit 40), a time mark chip hit, and a 4-error
        # string (erased) at string 6
        base = 2 * 200
        syms[base + 2 * 45], syms[base + 2 * 45 + 1] = -syms[base + 2 * 45], -syms[base + 2 * 45 + 1]
        syms[4 * 200 + 170 + 7] = -syms[4 * 200 + 170 + 7]
        for b in (10, 20, 30, 40):
            syms[5 * 200 + 2 * b] = -syms[5 * 200 + 2 * b]
            syms[5 * 200 + 2 * b + 1] = -syms[5 * 200 + 2 * b + 1]
        _, got = _run_asm(L, syms)
        ref = nm.StringAssembler().push(syms.astype(float))
        assert len(got) == len(ref) == 19
        for (cs, cidx, _c), r in zip(got, ref):
            assert cs.m == r.m and cidx == r.symbol_index
            assert cs.hamming == HAM_STATUS[r.hamming.status]
            assert cs.valid == r.valid
            if r.valid:
                assert cs.word.to_int() == r.word
        # the single relative-code flip corrupts two adjacent bits -> erased, like the reference
        assert got[2][0].valid == ref[2].valid

    def test_noise_only_never_emits_and_false_lock_resolves(self, L):
        rng = np.random.default_rng(13)
        noise = rng.choice([-1, 1], size=6000).astype(np.int8)
        a, got = _run_asm(L, noise)
        assert got == [] and not L.nav_asm_locked(a)
        assert nm.StringAssembler().push(noise.astype(float)) == []
        # plant a lone time mark in noise (false alarm), then a real string stream
        tm = (1 - 2 * TIME_MARK_BITS).astype(np.int8)
        rng2 = np.random.default_rng(14)
        w = nm.add_hamming(rng_word(rng2)) | (7 << 80)
        syms = np.concatenate([noise[:500], tm, noise[500:900], _stream([w] * 4)])
        a, got = _run_asm(L, syms)
        ref = nm.StringAssembler().push(syms.astype(float))
        assert [g[1] for g in got] == [r.symbol_index for r in ref]
        assert len(got) == 3 and a.n_false_locks >= 1


class TestDecoder:
    def test_superframe_to_ephemeris_and_almanac(self, L, ephs):
        rng = np.random.default_rng(21)
        e = ephs[7]
        alm = _almanac(rng, range(1, 25))
        sf0 = (e.tb_s - 900) // 150 * 150
        words = nm.encode_superframe(e, alm, superframe_start_s=sf0 % 86400, tau_c_s=-2.79e-9, tau_gps_s=1.2e-8, na=555,
                                     b1_s=0.1, b2=-1e-4, kp=1)
        syms = np.concatenate([_stream(words), _stream(words[:1])])
        # C: assembler -> decoder
        shared = F.NavAlmanac()
        d = F.NavDecoder()
        L.nav_decoder_init(d, shared)
        a = F.NavAsm()
        L.nav_asm_init(a)
        s = F.NavString()
        idx = C.c_uint32()
        news = []
        for v in syms.tolist():
            if L.nav_asm_push(a, int(v), s, C.byref(idx), None):
                if L.nav_decoder_push(d, s):
                    news.append((int(s.m), d.n_eph))
        # Python reference
        ref = nm.NavDecoder(freq_num=e.freq_num)
        ref_news = []
        for ns in nm.StringAssembler().push(syms.astype(float)):
            if ref.push(ns) is not None:
                ref_news.append(ns.m)
        # frame 1 string 1 has no preceding time mark, so decoding starts at frame 2: strings 1-4 give
        # the ephemeris (m = 4), string 5 completes it with N4 (the date) -- and does so in every frame
        # because the m = 4 update of the following frame lacks N4 again (reference behaviour).
        assert [m for m, _ in news] == ref_news == [4, 5, 5, 5, 5]
        assert d.n_eph == 5 and d.n_erased == 0
        # ephemeris values: C raw x scale == Python decoded SI values
        g = F.GloEph()
        L.glo_eph_from_raw(C.byref(d.eph), e.freq_num, g)
        pe = ref.ephemeris
        assert g.slot == pe.slot and g.tb_s == pe.tb_s
        assert list(g.pos) == list(pe.pos_m) and list(g.vel) == list(pe.vel_mps) and list(g.acc) == list(pe.acc_mps2)
        assert g.tau_n == pe.tau_n_s and g.gamma_n == pe.gamma_n and g.delta_tau_n == pe.delta_tau_n_s
        assert (g.health, g.ln, g.age_days, g.p1, g.p2, g.p3, g.p4, g.ft, g.m_type) == (
            pe.health, pe.ln, pe.age_days, pe.p1, pe.p2, pe.p3, pe.p4, pe.ft, pe.m_type)
        assert g.nt == pe.nt_day and g.n4 == pe.n4 and g.tk_s == pe.tk_s
        assert g.has_tau_c and g.tau_c == pe.tau_c_s and g.tau_gps == pe.tau_gps_s
        assert pe.date is not None and g.day == F.day_from_date(pe.date)
        assert bool(L.glo_eph_healthy(g)) == pe.healthy()
        # time parameters and B1/B2/KP (frame 5 string 14)
        assert d.have_time_params and d.have_b and d.na == 555 and d.kp == 1
        assert d.b1 * 2.0 ** -10 == ref.time_params["b1"] and d.b2 * 2.0 ** -16 == ref.time_params["b2"]
        assert d.tau_c * 2.0 ** -31 == ref.time_params["tau_c"]
        # almanac: all 24 slots, every field
        assert sorted(ref.almanac) == list(range(1, 25))
        for slot, ra in ref.almanac.items():
            c = shared.slot[slot]
            assert c.valid and c.slot == slot
            assert L.nav_h_to_channel(c.hn) == ra.channel and bool(c.cn) == ra.healthy and c.mn == ra.m_type
            assert c.tau_a * 2.0 ** -18 == ra.tau_a_s
            assert c.lambda_a * 2.0 ** -20 == ra.lambda_sc and c.delta_i * 2.0 ** -20 == ra.delta_i_sc
            assert c.eps * 2.0 ** -20 == ra.eps and c.omega * 2.0 ** -15 == ra.omega_sc
            assert c.t_lambda * 2.0 ** -5 == ra.t_lambda_s and c.delta_t * 2.0 ** -9 == ra.delta_t_s
            assert c.delta_t_dot * 2.0 ** -14 == ra.delta_t_dot
            assert c.na == (ra.na or 0)

    def test_gap_resets_frame_and_erased_counted(self, L, ephs):
        e = ephs[1]
        words = nm.encode_frame(2, e, tk_s=((e.tb_s - 900) // 30 * 30) % 86400)
        d = F.NavDecoder()
        L.nav_decoder_init(d, None)
        strings = [F.decode_word(w) for w in words]
        assert L.nav_decoder_push(d, strings[0]) == 0
        assert L.nav_decoder_push(d, strings[1]) == 0
        assert L.nav_decoder_push(d, strings[3]) == 0  # gap: string 3 skipped
        assert d.frame == 0 and d.cur_mask == 1 << 4
        for s in strings[:4]:
            new = L.nav_decoder_push(d, s)
        assert new == 1 and d.eph.valid and d.eph.slot == e.slot
        bad = F.NavString.from_buffer_copy(strings[4])
        bad.valid = 0
        assert L.nav_decoder_push(d, bad) == 0 and d.n_erased == 1 and d.last_m == 0


# --------------------------------------------------------------------------
# RISC-V footprint and the float audit
# --------------------------------------------------------------------------
class TestFootprint:
    def test_riscv_sizes_and_soft_float_audit(self):
        import build_nav_dll as b

        if not b.RISCV_GCC.exists():
            pytest.skip("RISC-V cross compiler not installed (RISCV_GCC_DIR)")
        sizes = b.riscv_sizes()
        # integer-only modules must not reference soft-float or libm at all
        for mod in ("navmsg", "nmea", "geoid"):
            assert sizes[mod]["softfloat_refs"] == [] and sizes[mod]["libm_refs"] == [], mod
        # double modules: no single-precision helpers (no float promotion/demotion mixups)
        for mod in ("ephemeris", "pvt", "nav_report"):
            assert all("sf" not in s for s in sizes[mod]["softfloat_refs"]), sizes[mod]["softfloat_refs"]
        assert sizes["TOTAL_linked(lib+libm+libgcc)"]["text"] < 120_000
        assert sizes["TOTAL_linked(lib+libm+libgcc)"]["bss"] < 16_000  # the size stub's statics: 24 eph, 14 obs, solution ...

    def test_source_audit_double_only_in_slow_path(self):
        nav = REPO / "firmware" / "lib" / "nav"
        for f in ("navmsg.c", "nmea.c", "geoid.c", "nmea.h", "geoid.h", "nav_common.h"):
            txt = (nav / f).read_text(encoding="utf-8")
            code = "\n".join(ln.split("//")[0] for ln in txt.splitlines())
            # strip block comments
            import re

            code = re.sub(r"/\*.*?\*/", "", code, flags=re.S)
            assert "double" not in code and "float" not in code, f

    def test_ram_footprint_per_channel(self, L):
        """Data RAM the nav path needs (bytes, compiler struct sizes) for 14 channels, plus the stack
        budget: pvt_solve needs between 5 and 6 KiB on the rv32im build, most of it one static frame
        (the PVT_MAX_SATS=16 working arrays live on the stack; test_fw_nav_rv32.py measures both),
        so the nav path is given 8 KiB of stack.  The tracking path's state
        (firmware/lib/track) is counted separately."""
        per_channel = {"nav_asm_t": C.sizeof(F.NavAsm), "nav_decoder_t": C.sizeof(F.NavDecoder),
                       "glo_eph_t": C.sizeof(F.GloEph), "glo_prop_t": C.sizeof(F.GloProp),
                       "pvt_obs_t": C.sizeof(F.PvtObs), "nav_report_sat_t": C.sizeof(F.ReportSat)}
        shared = {"nav_almanac_t": C.sizeof(F.NavAlmanac), "pvt_solution_t": C.sizeof(F.PvtSolution),
                  "pvt_config_t": C.sizeof(F.PvtConfig), "nmea_fix_t": C.sizeof(F.NmeaFix),
                  "nav_string_t scratch": C.sizeof(F.NavString), "pvt_rx_clock_t": C.sizeof(F.PvtRxClock),
                  "NMEA output buffer": 1024}
        stack = 8192
        pc = sum(per_channel.values())
        sh = sum(shared.values())
        total = 14 * pc + sh + stack
        print(f"\nnav RAM: per channel {per_channel} = {pc} B; shared {shared} = {sh} B; "
              f"14 channels {14 * pc} + shared {sh} + stack {stack} = {total} B")
        assert pc == 768 + C.sizeof(F.PvtObs) + C.sizeof(F.ReportSat)  # 824: the README figure
        assert total < 32_000
