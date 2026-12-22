"""Tracking loops, lock detectors and nav-symbol recovery, graded against simulator truth.

Captures are made with :func:`glonass.sim_capture.synth_capture` (which drives
:func:`glonass.simulate.simulate`) at fs = 19.2 MHz and quantised to 2-bit
sign/magnitude through :mod:`glonass.capture_format`, exactly like the MAX2769B.

Fast tier (default): unit tests + 2 satellites for 1.2 s in both correlator modes,
including a hand-off from :func:`glonass.acquire.acquire_channel`; exercises lock,
code/carrier accuracy, symbol sync, a time mark and bit recovery.
Slow tier (``pytest -m slow`` or ``GLONASS_SLOW=1``): 5 satellites for 3 s in both
modes, and weak-signal cases.
"""

import math
import os

import numpy as np
import pytest

from glonass.acquire import acquire_channel
from glonass.capture_format import decode_levels
from glonass.constants import CODE_CHIPS, STRING_DATA_BITS, TIME_MARK_BITS
from glonass.sim_capture import SimSatellite, synth_capture
from glonass.simulate import nav_symbols
from glonass.track import (
    CarrierLoop,
    ChannelInit,
    ChannelTracker,
    NavDecoder,
    NibbleSource,
    TrackConfig,
    cn0_m2m4,
    costas_error,
    dll_error,
    false_lock_ratio,
    fll_error,
    phase_lock_metric,
)

FS = 19.2e6


def _slow_enabled(config) -> bool:
    if os.environ.get("GLONASS_SLOW") == "1":
        return True
    expr = config.getoption("-m") or ""
    return "slow" in expr and "not slow" not in expr


@pytest.fixture(autouse=True)
def _gate_slow(request):
    if request.node.get_closest_marker("slow") and not _slow_enabled(request.config):
        pytest.skip("slow: run with -m slow or GLONASS_SLOW=1")


# --------------------------------------------------------------------------
# helpers
# --------------------------------------------------------------------------
def code_error_chips(sat: SimSatellite, res) -> np.ndarray:
    """Truth minus replica prompt code phase at each epoch sample, wrapped to +-255.5."""
    truth = sat.code_phase_chips(res.epoch_sample / FS)
    return (truth - res.replica_code_phase + CODE_CHIPS / 2) % CODE_CHIPS - CODE_CHIPS / 2


def check_channel(sat, res, *, cn0_tol=1.5, min_bits=20, code_rms=0.05, settle_s=0.4,
                  tm_after_s=0.6, pld_min=0.85, doppler_rms=3.0):
    """The acceptance criteria shared by every tracking test."""
    n = res.epoch_sample.size
    t = res.epoch_sample / FS
    after = t > settle_s
    assert n > 0 and after.any()
    # Costas lock held from settle on
    assert res.locked[after].all(), f"k={sat.k}: lost lock"
    # PLD ~ cos(2 phi) * SNR/(1+SNR) with SNR = C/N0 * 1 ms (0.97 at 45 dB-Hz)
    assert np.mean(res.pld[after]) > pld_min
    # code phase
    err = code_error_chips(sat, res)[after]
    rms = float(np.sqrt(np.mean(err ** 2)))
    assert rms < code_rms, f"k={sat.k}: code RMS {rms:.4f} chip"
    # carrier Doppler
    derr = res.doppler_hz[after] - sat.doppler_hz
    assert abs(float(np.mean(derr))) < 1.0, f"k={sat.k}: Doppler bias {np.mean(derr):.2f} Hz"
    assert float(np.sqrt(np.mean(derr ** 2))) < doppler_rms  # per 1 ms update
    # C/N0 (2-bit ADC ~0.55 dB + LUT loss)
    cn0 = float(np.nanmean(res.cn0_dbhz[after]))
    assert abs(cn0 - (sat.cn0_dbhz - 0.5)) < cn0_tol, f"k={sat.k}: C/N0 {cn0:.1f}"
    # time marks: every detection is a true string boundary; none after tm_after_s missed
    t_end = res.epoch_sample[-1] / FS
    tb, m = sat.string_boundary_times(0.0, t_end)
    truth_samples = tb * FS
    for tm in res.time_marks:
        d = np.min(np.abs(truth_samples - tm.end_sample))
        assert d <= 2.0, f"k={sat.k}: time mark {tm.end_sample} is {d:.1f} samples off truth"
    expected = truth_samples[(tb > tm_after_s) & (tb < t_end - 0.005)]
    got = np.array([tm.end_sample for tm in res.time_marks])
    for e in expected:
        assert got.size and np.min(np.abs(got - e)) <= 2.0, f"k={sat.k}: missed time mark at {e:.0f}"
    assert len(res.time_marks) >= 1
    # bits
    n_bits = 0
    for s in res.strings:
        i_tm = int(np.argmin(np.abs(truth_samples - s.tm_end_sample)))
        m_str = int(m[i_tm]) if s.follows_mark else int(m[i_tm]) - 1
        truth = sat.bits_of_string(m_str)
        ok = s.bits >= 0
        assert np.array_equal(s.bits[ok], truth[ok]), f"k={sat.k}: bit errors in string {m_str}"
        assert s.manchester_errors == 0
        n_bits += int(ok.sum())
    assert n_bits >= min_bits, f"k={sat.k}: only {n_bits} bits"
    return {"code_rms": rms, "doppler_bias": float(np.mean(derr)), "cn0": cn0, "bits": n_bits}


def init_from_truth(sat: SimSatellite, d_dopp: float, d_code: float) -> ChannelInit:
    return ChannelInit(k=sat.k, doppler_hz=sat.doppler_hz + d_dopp,
                       code_phase_chips=float(sat.code_phase_chips(0.0)) + d_code)


# --------------------------------------------------------------------------
# Discriminators, estimators, loop filter
# --------------------------------------------------------------------------
class TestDiscriminators:
    def test_costas_ignores_data_sign(self):
        for phi in (-1.2, -0.3, 0.0, 0.4, 1.4):
            p = 1000 * complex(math.cos(phi), math.sin(phi))
            assert costas_error(p) == pytest.approx(phi)
            assert costas_error(-p) == pytest.approx(phi)

    def test_fll_value_sign_and_flip_tolerance(self):
        dt = 1e-3
        for f in (-200.0, -30.0, 0.0, 55.0, 240.0):
            p1 = complex(700, 300)
            p2 = p1 * complex(math.cos(2 * math.pi * f * dt), math.sin(2 * math.pi * f * dt))
            assert fll_error(p1, p2, dt) / (2 * math.pi) == pytest.approx(f, abs=1e-6)
            assert fll_error(p1, -p2, dt) / (2 * math.pi) == pytest.approx(f, abs=1e-6)

    @pytest.mark.parametrize("d", [0.5, 1.0])
    @pytest.mark.parametrize("tau", [-0.2, -0.05, 0.0, 0.1, 0.24])
    def test_dll_gain_is_chips(self, d, tau):
        if abs(tau) >= d / 2:
            pytest.skip("outside the linear region")
        e, l = 1 - d / 2 + tau, 1 - d / 2 - tau
        assert dll_error(complex(e, 0), complex(-l, 0), d) == pytest.approx(tau)

    def test_cn0_m2m4_unbiased_on_synthetic_prompts(self):
        rng = np.random.default_rng(42)
        T = 1e-3
        for cn0 in (35.0, 45.0):
            snr = 10 ** (cn0 / 10) * T  # per-dump SNR, noise power 1
            n = 4000
            data = rng.choice([-1.0, 1.0], n)
            p = math.sqrt(snr) * data * np.exp(1j * 0.7) + (
                rng.standard_normal(n) + 1j * rng.standard_normal(n)) / math.sqrt(2)
            assert cn0_m2m4(p, T) == pytest.approx(cn0, abs=0.5)

    def test_false_lock_ratio(self):
        rng = np.random.default_rng(3)
        d = np.repeat(rng.choice([-1.0, 1.0], 4), 10)  # 10 ms symbols
        assert false_lock_ratio(100 * d) < 0.15
        alt = 100 * d * (-1.0) ** np.arange(d.size)  # replica slipping pi per dump
        assert false_lock_ratio(alt) > 5.0

    def test_phase_lock_metric(self):
        rng = np.random.default_rng(1)
        d = rng.choice([-1.0, 1.0], 100)
        assert phase_lock_metric(1000 * d) == pytest.approx(1.0)
        assert phase_lock_metric(1000j * d) == pytest.approx(-1.0)
        rot = 1000 * np.exp(1j * np.linspace(0, 20 * np.pi, 100, endpoint=False))
        assert abs(phase_lock_metric(rot)) < 0.05


class TestCarrierLoop:
    def _closed_loop(self, f_sig, f0, ms, fll_ms, pll_bw=15.0, fll_bw=10.0, delay=1):
        """Ideal phase-domain loop with the hardware's commit latency."""
        T = 1e-3
        loop = CarrierLoop(f0)
        pending = [f0] * (delay + 1)
        th_s = 0.3
        th_r = 0.0
        prev = None
        errs = []
        for n in range(ms):
            f_nco = pending.pop(0)
            p = complex(math.cos(th_s - th_r), math.sin(th_s - th_r))
            # the dump sees the average phase; this is enough for a loop check
            th_s += 2 * math.pi * f_sig * T
            th_r += 2 * math.pi * f_nco * T
            ep = costas_error(p)
            ef = fll_error(prev, p, T) if prev is not None else 0.0
            prev = p
            fll = fll_bw if n < fll_ms else 0.0
            pending.append(loop.update(ep, ef, T, 25.0 if n < fll_ms else pll_bw, fll))
            errs.append(ep)
        return np.array(errs), loop.w / (2 * math.pi)

    @pytest.mark.parametrize("df", [-240.0, -60.0, 0.0, 90.0, 240.0])
    def test_fll_assisted_pull_in_to_zero_phase_error(self, df):
        errs, f_end = self._closed_loop(1000.0, 1000.0 + df, 600, fll_ms=150)
        assert f_end == pytest.approx(1000.0, abs=0.05)
        assert np.max(np.abs(errs[-200:])) < 1e-3  # 2nd-order: zero static phase error


# --------------------------------------------------------------------------
# Nav decoder on synthetic prompts
# --------------------------------------------------------------------------
class TestNavDecoder:
    @pytest.mark.parametrize("polarity", [1, -1])
    def test_sync_timemark_bits(self, polarity):
        rng = np.random.default_rng(9)
        bits = rng.integers(0, 2, (3, STRING_DATA_BITS))
        syms = nav_symbols(3, bits)  # 600 symbols, +1/-1
        start_sym = 57  # capture starts mid-string 0
        sym_stream = syms[start_sym:]
        dec = NavDecoder(TrackConfig())
        idx = 0
        sample = 0
        # three dumps before the first symbol edge
        dumps = [sym_stream[0]] * 3 + list(np.repeat(sym_stream[1:], 10))
        for v in dumps:
            p = complex(polarity * v * 100.0 + rng.normal(0, 10), rng.normal(0, 10))
            dec.push(idx, p, True, sample, sample + 19200)
            idx += 1
            sample += 19200
        assert dec.boundary == 3
        marks = dec.time_marks()
        assert len(marks) == 3  # the end of strings 0, 1 and 2
        assert all(np.sign(m.correlation) == polarity and abs(m.correlation) == 30 for m in marks)
        strings = dec.strings()
        # string 1 is complete (between the two marks); others partial
        full = [s for s in strings if s.complete]
        assert len(full) >= 1
        # decoder symbol 0 starts at dump d0 = 3 + 10 (j0 - 1) of stream symbol j0
        d0 = dec.symbol_start_sample[0] // 19200
        j0 = (d0 - 3) // 10 + 1
        for s in strings:
            ok = s.bits >= 0
            m_str = (start_sym + j0 + s.first_symbol) // 200
            assert np.array_equal(s.bits[ok], bits[m_str][ok])
            assert s.manchester_errors == 0

    def test_time_mark_constant(self):
        # meander-free mark: 5 equal symbols in a row, impossible inside Manchester data
        assert TIME_MARK_BITS.size == 30
        assert "11111" in "".join(map(str, TIME_MARK_BITS))


# --------------------------------------------------------------------------
# End to end, fast tier: 2 satellites, 1.2 s
# --------------------------------------------------------------------------
FAST_SATS = [
    SimSatellite(k=-7, cn0_dbhz=45.0, doppler_hz=1234.5, tx_time_s=1.25 + 0.0123456,
                 carrier_phase_rad=0.7),
    SimSatellite(k=6, cn0_dbhz=45.0, doppler_hz=-2750.0, tx_time_s=1.30 + 0.0071,
                 carrier_phase_rad=2.0),
]
FAST_ERRS = [(+80.0, +0.3), (-120.0, -0.25)]


@pytest.fixture(scope="module")
def fast_capture():
    return synth_capture(FAST_SATS, 1.2, FS, seed=7)


class TestTrackFast:
    def test_capture_is_2bit_sign_magnitude(self, fast_capture):
        nib = fast_capture.nibbles
        assert nib.dtype == np.uint8 and nib.max() <= 15
        mi = np.mean((nib >> 2) & 1)
        assert mi == pytest.approx(170 / 512, abs=0.01)

    @pytest.mark.parametrize("j", [0, 1])
    def test_float_mode(self, fast_capture, j):
        sat = fast_capture.satellites[j]
        src = NibbleSource(fast_capture.nibbles, FS)
        res = ChannelTracker(src, init_from_truth(sat, *FAST_ERRS[j]), mode="float").run()
        check_channel(sat, res)

    def test_integer_model_mode(self, fast_capture):
        sat = fast_capture.satellites[0]
        src = NibbleSource(fast_capture.nibbles, FS)
        res = ChannelTracker(src, init_from_truth(sat, *FAST_ERRS[0]), mode="int",
                             keep_records=True).run()
        check_channel(sat, res)
        # the loop really drove the integer model: records are integers and the
        # dump boundaries are the model's code epochs
        assert all(isinstance(r.pi, int) for r in res.records)
        assert [r.epoch_sample for r in res.records] == [int(v) & 0xFFFFFFFF for v in res.epoch_sample]
        assert [r.seq for r in res.records] == list(range(len(res.records)))

    def test_false_lock_at_500hz_is_detected_and_resolved(self, fast_capture):
        """Start exactly on the Costas/FLL false-lock point f + 1/(2T)."""
        sat = fast_capture.satellites[0]
        res = ChannelTracker(NibbleSource(fast_capture.nibbles, FS),
                             init_from_truth(sat, 500.0, 0.1), mode="float").run()
        assert res.false_locks >= 1
        check_channel(sat, res, settle_s=0.5, tm_after_s=0.7)

    def test_handoff_from_acquisition(self, fast_capture):
        sat = fast_capture.satellites[1]
        head = decode_levels(fast_capture.nibbles[: int(0.02 * FS)])
        acq = acquire_channel(head, FS, k=sat.k, noncoherent=20)
        assert acq.detected
        init = ChannelInit.from_acquisition(acq)
        res = ChannelTracker(NibbleSource(fast_capture.nibbles, FS), init, mode="float").run()
        check_channel(sat, res)


# --------------------------------------------------------------------------
# Slow tier: 5 satellites, 3 s
# --------------------------------------------------------------------------
SLOW_SATS = [
    SimSatellite(k=-7, cn0_dbhz=45.0, doppler_hz=1234.5, tx_time_s=0.95 + 0.00031,
                 carrier_phase_rad=0.1),
    SimSatellite(k=-2, cn0_dbhz=45.0, doppler_hz=-3100.0, tx_time_s=1.20 + 0.00077,
                 carrier_phase_rad=1.1),
    SimSatellite(k=0, cn0_dbhz=45.0, doppler_hz=450.0, tx_time_s=0.30 + 0.00012,
                 carrier_phase_rad=2.1),
    SimSatellite(k=3, cn0_dbhz=45.0, doppler_hz=2750.0, tx_time_s=1.63 + 0.00093,
                 carrier_phase_rad=3.1),
    SimSatellite(k=6, cn0_dbhz=45.0, doppler_hz=-800.0, tx_time_s=0.77 + 0.00055,
                 carrier_phase_rad=4.1),
]
SLOW_ERRS = [(+150.0, +0.4), (-200.0, -0.45), (+60.0, +0.2), (-90.0, +0.35), (+220.0, -0.3)]


@pytest.fixture(scope="module")
def slow_capture(request):
    if not _slow_enabled(request.config):
        pytest.skip("slow: run with -m slow or GLONASS_SLOW=1")
    return synth_capture(SLOW_SATS, 3.0, FS, seed=2026)


@pytest.mark.slow
class TestTrackFiveSatellites:
    @pytest.mark.parametrize("mode", ["float", "int"])
    def test_five_satellites_three_seconds(self, slow_capture, mode):
        src = NibbleSource(slow_capture.nibbles, FS)
        total_bits = 0
        complete = 0
        for sat, errs in zip(slow_capture.satellites, SLOW_ERRS):
            res = ChannelTracker(src, init_from_truth(sat, *errs), mode=mode).run()
            stats = check_channel(sat, res, min_bits=60)
            total_bits += stats["bits"]
            complete += sum(s.complete for s in res.strings)
        assert total_bits >= 5 * 60
        assert complete >= 3


@pytest.mark.slow
class TestWeakSignals:
    @pytest.mark.parametrize("cn0, code_rms", [(40.0, 0.05), (35.0, 0.05)])
    def test_weak(self, cn0, code_rms):
        sat = SimSatellite(k=2, cn0_dbhz=cn0, doppler_hz=-1811.0, tx_time_s=1.2 + 0.00437,
                           carrier_phase_rad=1.0)
        cap = synth_capture([sat], 2.0, FS, seed=int(cn0))
        sat = cap.satellites[0]
        res = ChannelTracker(NibbleSource(cap.nibbles, FS), init_from_truth(sat, 50.0, 0.2)).run()
        check_channel(sat, res, cn0_tol=2.0, code_rms=code_rms, settle_s=0.5, min_bits=20,
                      pld_min=0.5, doppler_rms=6.0)
