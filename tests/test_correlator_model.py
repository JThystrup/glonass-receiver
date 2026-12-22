"""Golden correlator model: widths, overflow proofs, bit-exactness, float agreement.

Everything here is deterministic (seeded RNGs, no clocks) and fast.
"""

import numpy as np
import pytest

from glonass import correlator_model as cm
from glonass.capture_format import decode_levels, quantise_levels
from glonass.code import CODE_BITS
from glonass.constants import CODE_CHIPS, CODE_RATE_HZ
from glonass.simulate import Satellite, simulate

FS = cm.FS_HZ


# --------------------------------------------------------------------------
# LUT and mixer
# --------------------------------------------------------------------------
class TestCarrierLut:
    def test_table_contents_pinned(self):
        # (i + 0.5) * 22.5 deg, round(5 cos / 5 sin): the RTL ROM must equal this.
        assert list(cm.COS_LUT) == [5, 4, 3, 1, -1, -3, -4, -5, -5, -4, -3, -1, 1, 3, 4, 5]
        assert list(cm.SIN_LUT) == [1, 3, 4, 5, 5, 4, 3, 1, -1, -3, -4, -5, -5, -4, -3, -1]

    def test_loss_and_harmonics_justify_choice(self):
        chosen = cm.lut_analysis()
        assert chosen["loss_db"] < 0.1
        m, db = chosen["worst_harmonic"]
        assert abs(m) == 15 and db < -23.0
        # The classic 8-phase +-1/+-2 table loses more and puts a -17 dB image at -7 f,
        # which for k = +1 lands exactly on channel -7 (-7 * 562.5 kHz).
        classic = cm.lut_analysis(3, 2)
        assert classic["loss_db"] > 0.2
        assert classic["worst_harmonic"][0] == -7 and classic["worst_harmonic"][1] > -18.0
        # 32 phases would buy < 0.05 dB more.
        assert chosen["loss_db"] - cm.lut_analysis(5, 10)["loss_db"] < 0.05

    def test_gain_constant(self):
        assert cm.LUT_GAIN == pytest.approx(cm.lut_analysis()["gain"])
        assert 4.95 < cm.LUT_GAIN < 5.05

    def test_mixer_bound_is_exhaustive_max(self):
        assert cm.max_mix_magnitude() == cm.MAX_MIX == 21
        rom = cm.mixer_rom()
        assert rom.shape == (256, 2)
        assert int(np.abs(rom).max()) == 21
        # ROM entry = definition, spot-check against capture_format's decoder.
        for addr in (0x00, 0x1F, 0x5A, 0xA5, 0xFF):
            idx, nib = addr >> 4, addr & 0xF
            x = complex(decode_levels(np.array([nib]))[0])
            r = complex(cm.COS_LUT[idx], cm.SIN_LUT[idx])
            y = x * r.conjugate()
            assert (rom[addr, 0], rom[addr, 1]) == (int(y.real), int(y.imag))

    def test_nibble_tables_match_capture_format(self):
        lv = decode_levels(np.arange(16))
        assert np.array_equal(cm.NIBBLE_I, lv.real.astype(np.int8))
        assert np.array_equal(cm.NIBBLE_Q, lv.imag.astype(np.int8))


# --------------------------------------------------------------------------
# Width proofs
# --------------------------------------------------------------------------
class TestNoOverflowProof:
    def test_analytic_bound_fits(self):
        assert cm.CODE_FCW_MIN == 511 << 17
        assert cm.ACC_BOUND == 21 * 32768 * 10 == 6_881_280
        assert cm.ACC_BOUND <= cm.ACC_MAX == (1 << 23) - 1
        # a single 1 ms epoch alone needs only 21-bit signed accumulators
        assert 21 * cm.MAX_SAMPLES_PER_EPOCH < (1 << 20)

    @pytest.mark.parametrize("frac0", [0, 1, cm.CODE_FCW_MIN - 1])
    def test_epoch_never_exceeds_32768_samples(self, frac0):
        ch = cm.Channel(cm.ChannelConfig(carr_fcw=0, code_fcw=cm.CODE_FCW_MIN, code_frac=frac0))
        assert ch.samples_to_dump() <= cm.MAX_SAMPLES_PER_EPOCH
        ch2 = cm.Channel(cm.ChannelConfig(carr_fcw=0, code_fcw=cm.CODE_FCW_MIN, code_frac=frac0,
                                          dump_epochs=10))
        assert ch2.samples_to_dump() <= 10 * cm.MAX_SAMPLES_PER_EPOCH

    def test_fcw_and_epochs_are_clamped_on_commit(self):
        ch = cm.Channel(cm.ChannelConfig(carr_fcw=0, code_fcw=cm.code_fcw(3e6)))
        ch.write_code_fcw(1000)  # absurdly slow code
        ch.write_dump_epochs(99)
        z = np.ones(ch.samples_to_dump(), dtype=np.int8)
        recs = ch.process(z, z, 0)
        assert len(recs) == 1 and recs[0].flags & cm.FLAG_COMMIT
        assert ch.code_fcw == cm.CODE_FCW_MIN
        assert ch.dump_epochs == cm.MAX_DUMP_EPOCHS
        assert cm.clamp_code_fcw(0) == cm.CODE_FCW_MIN
        assert cm.clamp_code_fcw(1 << 40) == cm.CODE_FCW_MAX
        assert cm.clamp_dump_epochs(0) == 1

    def test_adversarial_input_reaches_bound_without_overflow(self):
        """Worst possible 10-epoch dump: slowest legal code, carrier frozen in the
        (4, 3) LUT bin, and every sample chosen to add +21 to P_I."""
        fcw = cm.CODE_FCW_MIN
        n = 10 * cm.MAX_SAMPLES_PER_EPOCH
        k = np.arange(n, dtype=np.int64)
        chip = ((k * fcw) >> 32) % CODE_CHIPS
        cp = cm.CODE_PM[chip]
        i = (3 * cp).astype(np.int8)
        q = (3 * cp).astype(np.int8)
        cfg = cm.ChannelConfig(carr_fcw=0, carr_phase=1 << 28, code_fcw=fcw, dump_epochs=10)
        assert (cm.COS_LUT[1], cm.SIN_LUT[1]) == (4, 3)
        recs = cm.Channel(cfg).process(i, q, 0)
        assert len(recs) == 1
        r = recs[0]
        assert r.n_samples == n
        assert r.pi == cm.ACC_BOUND
        assert cm.ACC_MIN <= min(r.ei, r.eq, r.pi, r.pq, r.li, r.lq)
        assert max(r.ei, r.eq, r.pi, r.pq, r.li, r.lq) <= cm.ACC_MAX
        # and the record words carry it losslessly
        assert cm.EpochRecord.from_words(r.to_words()) == r


# --------------------------------------------------------------------------
# Vectorised model == per-sample RTL-style reference, bit for bit
# --------------------------------------------------------------------------
def _random_iq(n, seed):
    rng = np.random.default_rng(seed)
    nib = rng.integers(0, 16, n).astype(np.uint8)
    return cm.nibbles_to_iq(nib)


CASES = [
    # (carrier Hz, code chips/sample, chip, frac, half-spacing chips, dump epochs, start)
    (-3.9375e6 - 1234.5, 0.71, 17, 123456789, 0.25, 1, 0),
    (3.375e6 + 4321.0, 0.93, 510, 0xFFFFFFF0, 0.5, 3, 37),
    (0.0, 0.55, 0, 0, 0.05, 2, 5),
    (1.0e6, 0.999, 250, 1 << 31, 0.9, 1, 1000),
]


class TestBitExact:
    @pytest.mark.parametrize("ci", range(len(CASES)))
    def test_vectorised_equals_reference(self, ci):
        f, cps, chip, frac, hs, ne, start = CASES[ci]
        n = 12000
        i, q = _random_iq(n, seed=100 + ci)
        cfg = cm.ChannelConfig(carr_fcw=cm.carrier_fcw(f), code_fcw=int(cps * (1 << 32)),
                               code_chip=chip, code_frac=frac,
                               carr_phase=0x12345678, half_spacing=int(hs * (1 << 32)),
                               dump_epochs=ne, start_sample=start)
        a, b = cm.Channel(cfg), cm.Channel(cfg)
        ra, rb = [], []
        # shadow writes land at different points; chunking differs between the two
        for lo, hi in ((0, 1500), (1500, 1501), (1501, 7000), (7000, n)):
            if lo == 1501:
                for ch in (a, b):
                    ch.write_carr_fcw(cm.carrier_fcw(f + 777.0))
                    ch.write_code_fcw(int((cps - 0.02) * (1 << 32)))
                    ch.write_dump_epochs(ne % 3 + 1)
                    ch.write_half_spacing(int(0.3 * (1 << 32)))
            ra += a.process(i[lo:hi], q[lo:hi], lo)
            rb += b.process_reference(i[lo:hi], q[lo:hi], lo)
        assert len(ra) >= 4
        assert ra == rb
        assert a.U == b.U and a.carr_phase == b.carr_phase
        assert np.array_equal(a.acc, b.acc)

    def test_chunking_invariance_and_text_vectors(self):
        n = 80_000
        i, q = _random_iq(n, seed=11)
        nib = (((i < 0) << 3) | ((np.abs(i) == 3) << 2) | ((q < 0) << 1) | (np.abs(q) == 3)).astype(np.uint8)
        cfgs = [cm.ChannelConfig.from_physical(-1.6875e6 + 900.0, CODE_RATE_HZ * 1.000001, 100.3),
                cm.ChannelConfig.from_physical(2.25e6 - 50.0, CODE_RATE_HZ, 7.9, start_sample=333)]
        one = cm.run_channels(nib, cfgs, chunk=n)
        many = cm.run_channels(nib, cfgs, chunk=4097)
        assert one == many
        txt = cm.records_to_text(one)
        assert txt == cm.records_to_text(many)
        line = txt.splitlines()[0].split()
        assert line[0] == "00" and len(line) == 1 + cm.RECORD_WORDS

    def test_epoch_timing_matches_closed_form(self):
        rate = CODE_RATE_HZ * (1 + 1500.0 / 1.6e9)
        cfg = cm.ChannelConfig.from_physical(0.0, rate, 300.25)
        ch = cm.Channel(cfg)
        z = np.ones(50_000, dtype=np.int8)
        recs = ch.process(z, z, 0)
        fcw = cm.code_fcw(rate)
        u0 = 300 * (1 << 32) + (1 << 30)
        first = -((u0 - 511 * (1 << 32)) // fcw)
        assert recs[0].epoch_sample == first
        assert recs[0].flags & cm.FLAG_FIRST and not recs[1].flags & cm.FLAG_FIRST
        assert recs[1].epoch_sample - recs[0].epoch_sample in (19199, 19200, 19201)
        # the prompt chip at the epoch sample is 0 and the fraction is < one step
        assert recs[0].code_frac < fcw

    def test_shadow_write_latency(self):
        """A write made after dump n is read is in effect for period n + 2."""
        cfg = cm.ChannelConfig.from_physical(1000.0, CODE_RATE_HZ, 0.0)
        ch = cm.Channel(cfg)
        z = np.ones(19200 * 4, dtype=np.int8)
        n0 = ch.samples_to_dump()
        (r0,) = ch.process(z[:n0], z[:n0], 0)
        ch.write_carr_fcw(cm.carrier_fcw(2000.0))  # firmware reacts to dump 0
        rest = ch.process(z[n0:], z[n0:], n0)
        assert r0.carr_fcw == cm.carrier_fcw(1000.0)
        assert rest[0].carr_fcw == cm.carrier_fcw(1000.0) and rest[0].flags & cm.FLAG_COMMIT
        assert rest[1].carr_fcw == cm.carrier_fcw(2000.0)


# --------------------------------------------------------------------------
# Conversions and records
# --------------------------------------------------------------------------
class TestWords:
    def test_carrier_roundtrip_signed(self):
        for f in (-3.9375e6 - 5000, -1.0, 0.0, 12.34, 3.375e6 + 5000):
            assert cm.carrier_hz(cm.carrier_fcw(f)) == pytest.approx(f, abs=FS / 2**32)

    def test_code_words(self):
        w = cm.code_fcw(CODE_RATE_HZ)
        assert w == round(511e3 / 19.2e6 * 2**32)
        assert cm.code_rate(w) == pytest.approx(CODE_RATE_HZ, abs=0.005)
        assert cm.code_phase_words(510.75) == (510, 3 << 30)
        assert cm.code_phase_words(-0.25) == (510, 3 << 30)
        assert cm.half_spacing_word(0.5) == 1 << 30
        with pytest.raises(ValueError):
            cm.half_spacing_word(2.0)

    def test_record_words_roundtrip(self):
        r = cm.EpochRecord(seq=0x1234, ei=-5, eq=7, pi=-(1 << 23), pq=(1 << 23) - 1, li=0, lq=-1,
                           epoch_sample=0xDEADBEEF, code_frac=1, carr_phase=2, n_samples=19200,
                           carr_fcw=3, code_fcw=4, n_epochs=10, flags=3)
        w = r.to_words()
        assert w[0] == 0x12340A03 and w[15] == 0x1234
        assert cm.EpochRecord.from_words(w) == r
        assert cm.from_s24(w[3]) == -(1 << 23)


# --------------------------------------------------------------------------
# Integer model vs ideal float correlation
# --------------------------------------------------------------------------
def _setup_signal(cn0, noise, seed, dur=0.006, k=3, dopp=1800.0, phase=123.4):
    sat = Satellite(k=k, cn0_dbhz=cn0, doppler_hz=dopp, code_phase_chips=phase,
                    carrier_phase_rad=0.9)
    x = simulate([sat], dur, FS, noise=noise, seed=seed, modulate_data=False)
    f_if = k * 562.5e3 + dopp
    rate = CODE_RATE_HZ * (1 + dopp / (1602e6 + k * 562.5e3))
    return x, f_if, rate, phase


class TestModelVsFloat:
    def test_strong_signal_agrees_within_lut_error(self):
        x, f_if, rate, phase = _setup_signal(70.0, noise=True, seed=1)
        lv, _ = quantise_levels(x)
        cfg = cm.ChannelConfig.from_physical(f_if, rate, phase)
        ri = cm.Channel(cfg).process(lv.real.astype(np.int8), lv.imag.astype(np.int8), 0)
        rf = cm.FloatChannel(cfg).process(lv.real, lv.imag, 0)
        assert len(ri) == len(rf) >= 5
        for a, b in zip(ri[1:], rf[1:]):
            assert (a.epoch_sample, a.n_samples, a.code_frac) == (b.epoch_sample, b.n_samples, b.code_frac)
            pa, pb = a.prompt, cm.LUT_GAIN * b.prompt
            assert abs(pa - pb) / abs(pb) < 0.02

    def test_noise_only_accumulators_highly_correlated(self):
        rng = np.random.default_rng(5)
        nib = rng.integers(0, 16, 19200 * 25).astype(np.uint8)
        i, q = cm.nibbles_to_iq(nib)
        cfg = cm.ChannelConfig.from_physical(-2.8125e6 + 321.0, CODE_RATE_HZ, 44.4)
        ri = cm.Channel(cfg).process(i, q, 0)[1:]
        rf = cm.FloatChannel(cfg).process(i, q, 0)[1:]
        a = np.array([[r.ei, r.eq, r.pi, r.pq, r.li, r.lq] for r in ri], dtype=float).ravel()
        b = np.array([[r.ei, r.eq, r.pi, r.pq, r.li, r.lq] for r in rf], dtype=float).ravel()
        rho = np.corrcoef(a, b)[0, 1]
        # expected ~ 10^(-0.063/20) = 0.993
        assert rho > 0.98
        assert np.std(a) / np.std(b) == pytest.approx(cm.LUT_GAIN, rel=0.1)

    @pytest.mark.parametrize("tau", [0.1, -0.1, 0.2])
    def test_early_late_taps_measure_code_offset(self, tau):
        """Clean signal, replica offset by tau chips: normalised E-L gives tau back."""
        from glonass.track import dll_error

        x, f_if, rate, phase = _setup_signal(60.0, noise=False, seed=0, dur=0.004)
        cfg = cm.ChannelConfig.from_physical(f_if, rate, phase - tau)
        recs = cm.FloatChannel(cfg).process_complex(x, 0)
        r = recs[1]
        assert dll_error(r.early, r.late, 0.5) == pytest.approx(tau, abs=0.01)
        # the integer model agrees on the sign and size
        lv, _ = quantise_levels(x)
        ri = cm.Channel(cfg).process(lv.real.astype(np.int8), lv.imag.astype(np.int8), 0)[1]
        assert dll_error(ri.early, ri.late, 0.5) == pytest.approx(tau, abs=0.02)

    def test_code_rom_is_glonass_code(self):
        assert np.array_equal(cm.CODE_PM, 1 - 2 * CODE_BITS.astype(np.int32))


# --------------------------------------------------------------------------
# RTL vector generator (gateware/tools/gen_correlator_vectors.py)
# --------------------------------------------------------------------------
def _load_vector_tool():
    import importlib.util
    from pathlib import Path

    path = Path(__file__).resolve().parents[1] / "gateware" / "tools" / "gen_correlator_vectors.py"
    spec = importlib.util.spec_from_file_location("gen_correlator_vectors", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class TestVectorGenerator:
    def test_deterministic_and_exercises_corners(self, tmp_path):
        tool = _load_vector_tool()
        a = tool.generate(tmp_path / "a", seconds=0.012, seed=3)
        b = tool.generate(tmp_path / "b", seconds=0.012, seed=3)
        for k in a:
            assert a[k].read_bytes() == b[k].read_bytes()
        lines = a["expected"].read_text().splitlines()
        per_ch = {}
        for ln in lines:
            ch, *words = ln.split()
            per_ch.setdefault(int(ch), []).append(cm.EpochRecord.from_words([int(w, 16) for w in words]))
        assert set(per_ch) == {0, 1, 2, 3, 4}
        # channel 1: CODE_FCW=1000 written after record 1 -> clamped, in effect for record 3
        assert per_ch[1][3].code_fcw == cm.CODE_FCW_MIN
        # channel 3: slowest code -> 32768-sample epochs, DUMP_EPOCHS 99 clamped to 10 later
        assert all(r.n_samples <= cm.MAX_SAMPLES_PER_EPOCH * r.n_epochs for r in per_ch[3])
        # channel 0 is on a 55 dB-Hz signal: prompt dominates early/late
        r = per_ch[0][3]
        assert abs(r.prompt) > 1.2 * max(abs(r.early), abs(r.late))
        script = a["script"].read_text().splitlines()
        assert sum(ln.startswith("LOAD") for ln in script) == 5
        assert sum(ln.startswith("WRITE") for ln in script) == 8


class TestLoadDisable:
    def test_reload_restarts_seq_and_disable_stops(self):
        cfg = cm.ChannelConfig.from_physical(0.0, CODE_RATE_HZ, 0.0)
        ch = cm.Channel(cfg)
        z = np.ones(19200 * 3, dtype=np.int8)
        recs = ch.process(z, z, 0)
        assert [r.seq for r in recs] == [0, 1]
        ch.load(cm.ChannelConfig.from_physical(0.0, CODE_RATE_HZ, 0.0, start_sample=19200 * 3))
        recs = ch.process(z, z, 19200 * 3)
        assert recs[0].seq == 0 and recs[0].flags & cm.FLAG_FIRST
        ch.disable()
        assert ch.process(z, z, 19200 * 6) == []
