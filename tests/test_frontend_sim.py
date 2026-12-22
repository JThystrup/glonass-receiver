"""Tests for the virtual MAX2769B front end model (glonass/frontend_sim.py) and its RTL.

Run:  .venv/Scripts/python -m pytest -q -o addopts="" tests
All randomness is seeded; the RTL test is skipped when iverilog is not installed.
"""

from __future__ import annotations

import math
import os
import shutil
import subprocess
import sys
from pathlib import Path
from glonass import devpaths  # noqa: E402

import numpy as np
import pytest

from glonass import frontend_sim as fs
from glonass.acquire import acquire
from glonass.capture_format import AGC_MAGNITUDE_DENSITY, decode_levels, unpack
from glonass.code import CODE_BIPOLAR
from glonass.constants import CODE_CHIPS, CODE_RATE_HZ, L1_BASE_HZ, L1_CHANNEL_SPACING_HZ
from glonass.simulate import Satellite, simulate

REPO = Path(__file__).resolve().parents[1]
FS = fs.FS_HZ


def _aligned(ch: int, slot: int) -> int:
    """apply_at = ch (mod 16), 64 samples apart per slot: FREQ loads with PHASE."""
    return 64 * (slot + 1) + ch


# ---------------------------------------------------------------------------
# (a) noise / quantiser statistics
# ---------------------------------------------------------------------------
def _irreducible(n: int, k: int) -> bool:
    f = (1 << n) | (1 << k) | 1

    def mulmod(a, b):
        r = 0
        while b:
            if b & 1:
                r ^= a
            b >>= 1
            a <<= 1
            if (a >> n) & 1:
                a ^= f
        return r

    y = 2
    for _ in range(n):
        y = mulmod(y, y)
    return y == 2


def test_trinomials_primitive():
    # degrees 521 and 607 are Mersenne-prime exponents: irreducible => primitive
    assert _irreducible(*fs.LFSR_I) and _irreducible(*fs.LFSR_Q)
    for L, k in (fs.LFSR_I, fs.LFSR_Q):
        assert L - k >= 2 * fs.LFSR_LEAP


def test_default_threshold_pinned():
    assert fs.default_threshold() == fs.DEFAULT_THRESH
    vals, p = fs.noise_pmf()
    tail = p[np.abs(vals) > fs.DEFAULT_THRESH / (1 << fs.NOISE_SHIFT)].sum()
    assert abs(tail - AGC_MAGNITUDE_DENSITY) < 5e-4


def test_noise_distribution_vs_gaussian():
    """IH4 is adequate for the 2-bit quantiser: pdf at 0 and at the threshold within
    4 % of a Gaussian, weak-signal quantiser loss within 0.2 dB of the Gaussian value."""
    g = fs.quantiser_efficiency("gauss")
    h = fs.quantiser_efficiency("ih4")
    assert abs(g["loss_db"] - 0.55) < 0.01  # textbook 2-bit (4-level) loss
    assert abs(h["f0_sigma"] / g["f0_sigma"] - 1) < 0.04
    assert abs(h["fT_sigma"] / g["fT_sigma"] - 1) < 0.04
    assert abs(h["t_over_sigma"] - g["t_over_sigma"]) < 0.04
    assert 0.0 <= h["loss_db"] - g["loss_db"] < 0.2
    # generated noise follows the pmf: mean, variance, tail density
    ng = fs.NoiseGen(*fs.LFSR_I, 99)
    n = ng.noise(300_000).astype(np.float64)
    assert abs(n.mean()) < 5 * fs.NOISE_SIGMA_UNITS / math.sqrt(n.size)
    assert abs(n.std() / fs.NOISE_SIGMA_UNITS - 1) < 0.01
    assert abs(np.mean(np.abs(n) > fs.DEFAULT_THRESH / 64) - AGC_MAGNITUDE_DENSITY) < 0.004


def test_noise_only_output_statistics():
    sim = fs.FrontendSim(seed_i=11, seed_q=22)
    nib = sim.run(400_000)
    lv = decode_levels(nib)
    i, q = lv.real.astype(np.float64), lv.imag.astype(np.float64)
    N = i.size
    for comp in (i, q):
        dens = np.mean(np.abs(comp) > 1)
        assert abs(dens - 0.332) < 0.02  # AGC target 170/512 +/- 2 %
        assert abs(np.mean(comp > 0) - 0.5) < 0.005
    tol = 5.0 / math.sqrt(N)
    # I/Q independence (zero lag and a range of lags) and whiteness of each axis
    zi, zq = (i - i.mean()) / i.std(), (q - q.mean()) / q.std()
    assert abs(np.mean(zi * zq)) < tol
    for lag in (1, 2, 3, 5, 8, 9, 10, 16, 64, 100, 333):
        assert abs(np.mean(zi[lag:] * zq[:-lag])) < tol
        assert abs(np.mean(zi[lag:] * zi[:-lag])) < tol
        assert abs(np.mean(zq[lag:] * zq[:-lag])) < tol
    # complex PSD flat: 32 band averages of a Welch estimate within +/-4 %
    from scipy.signal import welch

    f, pxx = welch(i + 1j * q, nperseg=1024, return_onesided=False, detrend=False)
    bands = pxx.reshape(32, 32).mean(axis=1)
    assert np.max(np.abs(bands / bands.mean() - 1)) < 0.04


def test_seeds_change_realisation():
    a = fs.FrontendSim(seed_i=1, seed_q=2).run(5000)
    b = fs.FrontendSim(seed_i=3, seed_q=2).run(5000)
    assert np.mean(((a ^ b) >> 2) & 3 != 0) > 0.3  # I bits differ, Q identical
    assert np.all((a & 3) == (b & 3))


# ---------------------------------------------------------------------------
# (b) acquisition on the generated 2-bit stream
# ---------------------------------------------------------------------------
ACQ_CFG = [  # (ch, k, Doppler Hz (bin centres), code phase at n0, C/N0)
    (0, -7, 1500.0, 100.3, 46.0),
    (1, -2, -2000.0, 250.7, 44.0),
    (2, 1, 3000.0, 400.1, 48.0),
    (3, 5, -500.0, 30.0, 45.0),
    (4, 6, 0.0, 480.5, 50.0),
    (5, -4, 4500.0, 7.9, 43.0),
]


def _code_rate(k, dop):
    return CODE_RATE_HZ * (1.0 + dop / (L1_BASE_HZ + k * L1_CHANNEL_SPACING_HZ))


def test_acquisition_on_generated_stream():
    n0 = 1024
    sim = fs.FrontendSim(seed_i=5, seed_q=6)
    for slot, (ch, k, dop, cp, cn0) in enumerate(ACQ_CFG):
        at = _aligned(ch, slot)
        cp_at = cp - _code_rate(k, dop) * (n0 - at) / FS  # so the phase is cp at n0
        cph = -(k * L1_CHANNEL_SPACING_HZ + dop) * (n0 - at) / FS
        sim.push_record(fs.static_channel_record(ch, at, k, dop, cp_at, cph, cn0, epoch=slot))
        sim.push_symbols(ch, np.random.default_rng(ch).integers(0, 2, 8), at_sample=0)
    sim.run(n0)
    nib = sim.run(int(0.02 * FS))
    iq = unpack(fs.nibbles_to_bytes(nib))  # through the capture byte format
    chans = tuple(sorted(c[1] for c in ACQ_CFG))
    res = {r.k: r for r in acquire(iq, FS, channels=chans)}
    # reference: the same satellites, unquantised float, through the same estimator
    sats = [Satellite(k=k, cn0_dbhz=cn0, doppler_hz=d, code_phase_chips=cp) for _, k, d, cp, cn0 in ACQ_CFG]
    ref = {r.k: r for r in acquire(simulate(sats, 0.02, FS, seed=7), FS, channels=chans)}
    loss = fs.quantiser_efficiency("ih4")["loss_db"]  # 0.70 dB (Gaussian textbook 0.55 dB)
    for ch, k, dop, cp, cn0 in ACQ_CFG:
        r = res[k]
        assert r.detected, str(r)
        assert abs(r.doppler_hz - dop) <= 500.0, str(r)
        d = (r.code_phase_chips - cp + CODE_CHIPS / 2) % CODE_CHIPS - CODE_CHIPS / 2
        assert abs(d) < 0.5, str(r)
        assert abs(r.cn0_dbhz - (cn0 - loss)) <= 2.0, f"{r}  (ref float {ref[k].cn0_dbhz:.1f})"
        # and against the estimator's own bias on unquantised data
        assert abs(r.cn0_dbhz - (ref[k].cn0_dbhz - loss)) <= 2.0, f"{r} vs ref {ref[k]}"


def test_amplitude_cn0_roundtrip():
    for c in (35.0, 45.0, 55.0, 80.0):
        assert abs(fs.cn0_for_amplitude(fs.amplitude_for_cn0(c)) - c) < 0.05


# ---------------------------------------------------------------------------
# (c) symbol alignment
# ---------------------------------------------------------------------------
def test_symbol_boundaries_on_code_epochs():
    k, dop, e0 = 2, 1234.0, 7
    syms = np.random.default_rng(3).integers(0, 2, 12)
    sim = fs.FrontendSim(seed_i=8, seed_q=9)
    at = _aligned(0, 0)
    sim.push_record(fs.static_channel_record(0, at, k, dop, 300.25, 0.1, 60.0, epoch=e0, sym=1))
    sim.push_symbols(0, syms, at_sample=0)
    n = int(0.05 * FS)
    nib, dbg = sim.run(n, debug=True)
    ci, e, sym, p = dbg["Ci"][0], dbg["E"][0], dbg["sym"][0], dbg["P"][0]
    live = np.arange(n) > at  # after the record set the initial state
    wraps = np.flatnonzero(live[1:] & (ci[:-1] == 510) & (ci[1:] == 0)) + 1  # first sample of chip 0
    bnd = np.flatnonzero(live[1:] & (e[1:] == 0) & (e[:-1] == 9)) + 1
    assert set(bnd) <= set(wraps)                                  # boundaries only on epochs
    assert np.all(np.diff(np.searchsorted(wraps, bnd)) == 10)      # every 10th epoch
    assert np.searchsorted(wraps, bnd[0]) == 10 - e0 - 1              # initial epoch count honoured
    changes = np.flatnonzero(live[1:] & (sym[1:] != sym[:-1])) + 1
    assert set(changes) <= set(bnd)                                # symbol changes only on boundaries
    assert list(sim.boundaries[0]) == list(bnd)
    popped = [int(sym[b]) for b in bnd]
    assert popped == [int(v) for v in syms[: len(bnd)]]
    # correlation: wipe the exact carrier and code; per-epoch sums flip sign with the symbols
    x = decode_levels(nib).astype(np.complex128)
    base = x * np.exp(-2j * np.pi * p / 2.0**32) * CODE_BIPOLAR[ci]
    edges = np.r_[wraps, n]
    corr = np.array([base[a:b].sum() for a, b in zip(edges[:-1], edges[1:])])
    exp_sign = np.array([1 - 2 * int(sym[a]) for a in edges[:-1]])
    assert np.all(np.sign(corr.real) == exp_sign)
    assert np.all(np.abs(corr.imag) < 0.2 * np.abs(corr.real))
    # the sign pattern changes exactly at boundary epochs (and not elsewhere)
    flips = np.flatnonzero(np.diff(np.sign(corr.real)) != 0) + 1
    bnd_epochs = set(np.searchsorted(wraps, bnd))
    assert set(flips) <= bnd_epochs


def test_symbol_underflow_holds():
    sim = fs.FrontendSim(noise_en=False)
    sim.push_record(fs.static_channel_record(0, 16, 0, 0.0, 0.0, 0.0, 60.0, epoch=9, sym=0))
    sim.push_symbols(0, [1], at_sample=0)
    _, dbg = sim.run(int(0.035 * FS), debug=True)
    b = sim.boundaries[0]
    assert len(b) >= 3 and sim.underflow[0]
    assert dbg["sym"][0][b[0]] == 1 and dbg["sym"][0][b[1]] == 1 and dbg["sym"][0][b[2]] == 1


# ---------------------------------------------------------------------------
# (d) scheduler: exactness + 20-minute accuracy proof
# ---------------------------------------------------------------------------
def test_floor_sum_exact():
    rng = np.random.default_rng(0)
    for _ in range(500):
        n = int(rng.integers(0, 60))
        m = int(rng.integers(1, 50))
        a = int(rng.integers(-300, 300))
        b = int(rng.integers(-300, 300))
        assert fs.floor_sum(n, m, a, b) == sum((a * i + b) // m for i in range(n))


def _trajectories(clock_offset_hz: float = 150.0):
    """Smooth satellite-like ranges over 20 min: |range-rate| up to ~795 m/s, range
    acceleration 0.07..0.2 m/s^2 (quadratic pass geometry + a slow sinusoidal jerk),
    seen through a coherent receiver clock error (150 Hz at 1602 MHz = -0.094 ppm)."""
    w1, w2 = 2 * math.pi / 3000.0, 2 * math.pi / 2000.0
    r1 = lambda t: 2.0e7 - 770.0 * t + 0.5 * 0.12 * t * t + 11400.0 * math.sin(w1 * t + 0.5)   # noqa: E731
    r2 = lambda t: 2.3e7 + 760.0 * t - 0.5 * 0.15 * t * t + 5000.0 * math.sin(w2 * t)          # noqa: E731
    return [
        fs.satellite_truth(3, -5, 400, r1, clock_offset_hz=clock_offset_hz, code_offset_chips=2.0e5),
        fs.satellite_truth(10, 6, 400, r2, clock_offset_hz=clock_offset_hz, code_offset_chips=2.0e5),
    ]


def _rates(tr, t0=0.0, dt=100.0):
    """(carrier Hz, code chip/s) over [t0, t0+dt]; exact for a linear range."""
    return ((tr.carrier_cycles(t0 + dt) - tr.carrier_cycles(t0)) / dt,
            (tr.code_chips(t0 + dt) - tr.code_chips(t0)) / dt)


@pytest.mark.parametrize("clk", [dict(clock_offset_hz=150.0), dict(clock_offset_hz=-1000.0),
                                 dict(clock_ppm=0.6), dict(clock_ppm=-2.5)])
def test_satellite_truth_clock_coherent(clk):
    """One TCXO drives LO and ADC: the clock error must move code and carrier together
    (code Doppler = carrier Doppler * 511e3 / f_rf) and its carrier term scales with f_rf."""
    per_hz = []
    for k in range(-7, 7):
        f_rf = L1_BASE_HZ + k * L1_CHANNEL_SPACING_HZ
        f_bb = k * L1_CHANNEL_SPACING_HZ
        for v in (0.0, -640.0, 455.0):  # m/s, linear range -> constant rates
            tr = fs.satellite_truth(0, k, 400, lambda t, v=v: 2.0e7 + v * t, **clk)
            fc, fcode = _rates(tr)
            car_dop = fc - f_bb
            code_dop = fcode - CODE_RATE_HZ
            want = car_dop * CODE_RATE_HZ / f_rf
            # 1e-9 relative, with a 2e-10 chip/s floor = float64 resolution of a finite
            # difference of a ~5e7-chip phase (1.2e-4 m/s; a clock error that
            # misses the code would be 0.05..0.3 chip/s)
            assert abs(code_dop - want) <= 1e-9 * abs(want) + 2e-10, (k, v, code_dop, want)
            if v == 0.0:
                assert code_dop != 0.0  # the clock error does reach the code
                per_hz.append(car_dop / f_rf)  # clock contribution per Hz of RF
    per_hz = np.array(per_hz)
    assert np.max(np.abs(per_hz / per_hz.mean() - 1)) < 1e-9  # scales with f_rf, same eps
    if "clock_offset_hz" in clk:  # exactly the configured offset at 1602 MHz
        assert abs(per_hz.mean() * L1_BASE_HZ - clk["clock_offset_hz"]) < 1e-6 * abs(clk["clock_offset_hz"])
    else:
        eps = clk["clock_ppm"] * 1e-6
        assert abs(per_hz.mean() + eps / (1 + eps)) < 1e-9 * abs(eps)
    with pytest.raises(ValueError):
        fs.satellite_truth(0, 0, 400, lambda t: 2e7, clock_offset_hz=1.0, clock_ppm=0.1)


def test_scheduler_20min():
    trs = _trajectories()
    sched = fs.schedule(trs, 0.0, 1200.0, update_hz=10.0)
    res = sched.check(trs, points_per_interval=8)
    for ch, m in res.items():
        assert m["n_intervals"] >= 11990
        assert m["max_code_chip"] < 0.001, m
        assert m["max_carrier_cyc"] < 0.05, m
        assert m["boundary_code_chip"] < 1e-8, m     # error feedback: no drift, ~16 LSB
        assert m["boundary_carrier_cyc"] < 1e-7, m
    # records are sample-exact-schedulable
    recs = sched.records
    assert all(b.apply_at - a.apply_at >= 33 for a, b in zip(recs, recs[1:]))
    assert all(r.apply_at % 16 == r.ch for r in recs)


def test_scheduler_20min_dither():
    """20 min where the carrier curvature crosses zero (r = r0 + A cos(w t)), so the
    scheduler's RF dither engages in most intervals. Interior error is then set by one
    unit step of Fi / CRi inside the interval: bound N*2^-32/4 = 1.12e-4 cycle and
    N*2^-36/4 = 7.0e-6 chip (see WIDTH_JUSTIFICATION); measured 1.13e-4 / 7.04e-6."""
    w = 2 * math.pi / 3000.0
    trs = [
        fs.satellite_truth(5, 6, 400, lambda t: 1.95e7 + 3000.0 * math.cos(w * t),
                           clock_ppm=-0.3, code_offset_chips=2.0e5),
        fs.satellite_truth(9, -7, 400, lambda t: 2.05e7 - 2500.0 * math.cos(w * t + 1.0),
                           clock_ppm=-0.3, code_offset_chips=2.0e5),
    ]
    sched = fs.schedule(trs, 0.0, 1200.0, update_hz=10.0)
    q = int(round(FS / 10.0)) // fs.TICK
    min_rf = (1 << fs.F_FRAC) // q + 1
    res = sched.check(trs, points_per_interval=8)
    rng = np.random.default_rng(4)
    for tr in trs:
        m = res[tr.ch]
        ivs = sched.intervals[tr.ch]
        rf = np.array([iv.RF for iv in ivs])
        dith = np.flatnonzero(np.abs(rf) == min_rf)
        assert dith.size > 3000 and np.any(rf > 0) and np.any(rf < 0)  # dither engaged, curvature crosses 0
        assert m["n_intervals"] >= 11990
        assert m["boundary_code_chip"] < 1e-8 and m["boundary_carrier_cyc"] < 1e-7, m
        assert m["interior_carrier_cyc"] < 1.3e-4, m
        assert m["interior_code_chip"] < 8.0e-6, m
        assert m["interior_carrier_cyc"] > 8.0e-5  # really in the dither-dominated regime
        # dense re-check on dithered intervals: 201 points x 3 sub-tick offsets
        worst_p = worst_u = 0.0
        for idx in rng.choice(dith, 25, replace=False):
            iv = ivs[int(idx)]
            qq = (iv.n1 - iv.n0) // fs.TICK
            for i in np.linspace(0, qq, 201).astype(int):
                for r in (0, 7, 15):
                    n = iv.n0 + fs.TICK * int(i) + r
                    if n > iv.n1:
                        continue
                    pg = iv.p0 + fs.nco_advance(int(i), r, iv.F, iv.RF, fs.F_FRAC)
                    ug = iv.u0 + fs.nco_advance(int(i), r, iv.CR, iv.CRR, fs.CR_FRAC)
                    worst_p = max(worst_p, abs(pg / 2.0**32 - tr.carrier_cycles(n / FS)))
                    worst_u = max(worst_u, abs(ug / 2.0**36 - tr.code_chips(n / FS)))
        assert worst_p < 1.3e-4 and worst_u < 8.0e-6, (worst_p, worst_u)


def test_scheduler_trajectory_regime():
    trs = _trajectories(clock_offset_hz=0.0)  # geometric range only
    from glonass.constants import C

    for tr in trs:
        ts = np.linspace(0, 1200, 241)
        chips = np.array([tr.code_chips(t) for t in ts])
        rate = np.diff(chips) / np.diff(ts)  # chips/s
        rr = (CODE_RATE_HZ - rate) / CODE_RATE_HZ * C  # range rate, m/s
        acc = np.diff(rr) / np.diff(ts[:-1])
        assert np.max(np.abs(rr)) > 500 and np.max(np.abs(rr)) <= 800.5
        assert 0.05 < np.max(np.abs(acc)) <= 0.2


def test_scheduler_matches_model_bit_exact():
    trs = _trajectories()
    sched = fs.schedule(trs, 0.0, 0.25, update_hz=20.0)
    sim = fs.FrontendSim(n_ch=12)
    for r in sched.records:
        sim.push_record(r)
    checks = sorted({iv.n0 for ivs in sched.intervals.values() for iv in ivs}
                    | {iv.n0 + 16 * 1234 + 5 for ivs in sched.intervals.values() for iv in ivs})
    for n in checks:
        sim.run(n - sim.n, want_output=False)
        for tr in trs:
            ivs = sched.intervals[tr.ch]
            if not ivs[0].n0 <= n <= ivs[-1].n1:
                continue
            st = sim.state_at_next(tr.ch)
            p, u = sched.predicted(tr.ch, n)
            assert st.P == p % (1 << 32)
            assert st.Ci == (u >> fs.CF_BITS) % CODE_CHIPS and st.Cf == u % (1 << fs.CF_BITS)


# ---------------------------------------------------------------------------
# (e) register updates at the exact sample index
# ---------------------------------------------------------------------------
def _one_channel(noise=False):
    sim = fs.FrontendSim(noise_en=noise)
    sim.push_record(fs.static_channel_record(0, 16, 1, 800.0, 12.3, 0.0, 70.0))
    return sim


def test_fast_update_exact_sample():
    _, dbase = _one_channel().run(20000, debug=True)
    for N, rec in (
        (9001, fs.Record(apply_at=9001, ch=0, mask=fs.M_PHASE, P=0)),
        (12345, fs.Record(apply_at=12345, ch=0, mask=fs.M_AMP, A=0, en=1)),
        (7777, fs.Record(apply_at=7777, ch=0, mask=fs.M_CODE, Ci=100, Cf=0, E=3, sym=1)),
    ):
        sim = _one_channel()
        sim.push_record(rec)
        _, dbg = sim.run(20000, debug=True)
        diff = np.flatnonzero((dbg["xI"] != dbase["xI"]) | (dbg["xQ"] != dbase["xQ"]))
        assert diff.size and diff[0] == N, (N, diff[:3])


def test_slow_update_first_tick_at_or_after_apply():
    for N in (5000, 5003, 5015):  # channel 0 ticks at multiples of 16
        sim = _one_channel()
        sim.push_record(fs.Record(apply_at=N, ch=0, mask=fs.M_FREQ, F=fs.freq_word(2.0e6), RF=1000))
        _, dbg = sim.run(8000, debug=True)
        ref = _one_channel()
        _, dref = ref.run(8000, debug=True)
        e = N + ((0 - N) % 16)
        dP = np.flatnonzero(dbg["P"][0] != dref["P"][0])
        assert dP[0] == e + 1       # tick at e loads F; the advance after sample e uses it
        assert np.all(dbg["Fi"][0][e:] != dref["Fi"][0][e:]) and np.all(dbg["Fi"][0][:e] == dref["Fi"][0][:e])


def test_record_rules_and_words():
    r = fs.Record(apply_at=123456, ch=7, mask=fs.M_ALL, P=0xDEADBEEF, Cf=(1 << 36) - 5, Ci=509, E=9,
                  sym=1, A=65535, en=1, F=-(1 << 51), RF=-(1 << 23), CR=(1 << 63) - 1, CRR=(1 << 23) - 1)
    w = r.to_words()
    assert len(w) == fs.REC_WORDS and all(0 <= x < (1 << 32) for x in w)
    assert fs.Record.from_words(w) == r
    sim = fs.FrontendSim()
    sim.push_record(fs.Record(apply_at=100, ch=4, mask=fs.M_FREQ))  # completes at tick 100
    with pytest.raises(ValueError):
        sim.push_record(fs.Record(apply_at=110, ch=5, mask=fs.M_PHASE))
    sim.push_record(fs.Record(apply_at=116, ch=5, mask=fs.M_PHASE))
    with pytest.raises(ValueError):
        fs.FrontendSim().push_record(fs.Record(apply_at=0, ch=0, mask=fs.M_PHASE))


def test_block_size_independent():
    def make():
        s = fs.FrontendSim(seed_i=4)
        for slot, (ch, k, dop, cp, cn0) in enumerate(ACQ_CFG):
            s.push_record(fs.static_channel_record(ch, _aligned(ch, slot), k, dop, cp, 0.3, 75.0))
            s.push_symbols(ch, [1, 0, 1, 1, 0, 0, 1, 0, 1, 0, 1, 1], at_sample=0)
        return s

    a = make().run(70000)
    b = make().run(70000, chunk=4099)
    s = make()
    c = np.concatenate([s.run(12345), s.run(1), s.run(70000 - 12346)])
    assert np.array_equal(a, b) and np.array_equal(a, c)


# ---------------------------------------------------------------------------
# generated RTL tables in sync + short bit-exact RTL run
# ---------------------------------------------------------------------------
def test_verilog_tables_in_sync(tmp_path):
    rtl = REPO / "gateware" / "rtl"
    fs.write_verilog_include(tmp_path / "t.vh")
    fs.write_trig_init(tmp_path / "g.vh")
    assert (tmp_path / "t.vh").read_text() == (rtl / "sim_frontend_tables.vh").read_text()
    assert (tmp_path / "g.vh").read_text() == (rtl / "sim_frontend_trig.vh").read_text()


OSS = devpaths.oss_cad_suite()


def _iverilog():
    exe = shutil.which("iverilog") or (str(OSS / "bin" / "iverilog.exe") if (OSS / "bin" / "iverilog.exe").exists() else None)
    return exe


@pytest.mark.skipif(_iverilog() is None, reason="iverilog not installed (OSS_CAD_SUITE, or on the PATH)")
def test_rtl_bit_exact_short(tmp_path):
    out = tmp_path / "vec"
    gen = REPO / "gateware" / "sim" / "vfe" / "gen_vectors.py"
    subprocess.run([sys.executable, str(gen), "--out", str(out), "--nsamp", "30000"], check=True,
                   capture_output=True)
    nstim, nsamp, ufl = (out / "meta.txt").read_text().split()
    rtl = REPO / "gateware" / "rtl"
    env = dict(os.environ)
    env["PATH"] = str(OSS / "bin") + os.pathsep + str(OSS / "lib") + os.pathsep + env.get("PATH", "")
    vvp = tmp_path / "tb.vvp"
    srcs = [REPO / "gateware" / "sim" / "vfe" / "tb_sim_frontend.v"] + [
        rtl / f for f in ("sim_frontend.v", "sf_lane.v", "sf_noise.v", "sf_trig_rom.v")]
    subprocess.run([_iverilog(), "-g2005", "-I", str(rtl), "-P", "tb_sim_frontend.M=2", "-P",
                    "tb_sim_frontend.EN_MODE=0", "-o", str(vvp)] + [str(s) for s in srcs],
                   check=True, env=env, capture_output=True)
    vvp_exe = shutil.which("vvp", path=env["PATH"]) or "vvp"
    r = subprocess.run([vvp_exe, "-n", str(vvp), f"+stim={out.as_posix()}/stim.hex",
                        f"+exp={out.as_posix()}/exp.hex", f"+nstim={nstim}", f"+nsamp={nsamp}", f"+ufl={ufl}"],
                       env=env, capture_output=True, text=True, timeout=600)
    assert "PASS" in r.stdout and "FAIL" not in r.stdout, r.stdout[-2000:]
