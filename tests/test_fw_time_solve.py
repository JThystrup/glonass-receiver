"""The time-only solution at a held position: firmware/lib/nav/pvt.c pvt_solve_time against glonass/pvt.py
solve_time (the reference), and the reference against the truth.

Real broadcast ephemerides (tests/data, IGS BRDC 2026-09-20), synthetic observations
(glonass/pvt.py synthesize_observations: light time, Sagnac, troposphere, satellite clock).  Seeded RNGs only.

  parity     every status, the clock bias (< 0.03 mm of range), the stated sigma, the SSE, the residuals, the
             drift and the exclusion, across satellite counts 1..9, held positions 0 / 50 / 1000 m off, noise,
             a faulty satellite, transmit-time observations
  reference  exact at the truth; the error inside the stated sigma when the position error is honest; the
             single-satellite sigma = range error + position (nothing to cross-check); the outlier found and
             left out; ambiguity refused; the statistics of the error against the stated sigma
"""
from __future__ import annotations

import datetime as dt
import math
import sys
from pathlib import Path

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "firmware" / "host_tests"))
sys.path.insert(0, str(REPO))

import fwnav as F  # noqa: E402
from glonass import pvt  # noqa: E402
from glonass.constants import C as C_LIGHT  # noqa: E402
from glonass.rinex_nav import read_glonass_nav  # noqa: E402

DATA = REPO / "tests" / "data"
DATE = dt.date(2026, 9, 20)
WTZR = (math.radians(49.1442), math.radians(12.8789), 666.0)
BIAS = 1.234e-3
DRIFT = 4.2e-7


@pytest.fixture(scope="module")
def L(mingw_gcc):  # skips without the mingw-w64 gcc (conftest.py)
    return F.lib()


@pytest.fixture(scope="module")
def ephall():
    return read_glonass_nav(DATA / "glonass_brdc_2026263_1815_all.rnx")[1]


def _table(ephall, t):
    sel = {}
    for e in ephall:
        if abs(pvt.wrap_day_delta(t - e.tb_s)) <= 900.0 and e.slot not in sel:
            sel[e.slot] = e
    return sel


def _epoch(ephall, t, noise=0.0, seed=1, as_tt=False):
    rx = pvt.geodetic_to_ecef(*WTZR)
    tab = _table(ephall, t)
    rng = np.random.default_rng(seed) if noise else None
    ep = pvt.synthesize_observations(tab, rx, t, rx_clock_bias_s=BIAS, rx_clock_drift=DRIFT, elevation_mask_deg=10.0,
                                     date=DATE, pseudorange_noise_m=noise, doppler_noise_hz=0.05 * bool(noise),
                                     rng=rng, as_transmit_time=as_tt)
    return rx, tab, ep


def _py(obs, tab, t_rx, pos, sig, cfg=None):
    try:
        return pvt.solve_time(obs, tab, t_rx, pos, sig, date=DATE, config=cfg), None
    except pvt.PVTError as e:
        return e.details.get("solution"), e.code


def _c(obs, tab, t_rx, pos, sig, cfg=None):
    c = F.config_from_py(cfg or pvt.PVTConfig())
    return F.solve_time([F.obs_from_py(o) for o in obs], [F.eph_from_py(tab[o.slot]) for o in obs if o.slot in tab],
                        t_rx, F.day_from_date(DATE), pos, sig, c)


def _compare(obs, tab, t_rx, pos, sig, cfg=None):
    """C and Python on one epoch; returns the Python solution and status."""
    ps, code = _py(obs, tab, t_rx, pos, sig, cfg)
    cs, ct = _c(obs, tab, t_rx, pos, sig, cfg)
    assert cs.status == (code or 0), (cs.status, code)
    if ps is None:
        return ps, code
    assert abs(cs.clock_bias_s - ps.clock_bias_s) < 1e-13, (cs.clock_bias_s, ps.clock_bias_s)
    assert abs(cs.time_s - ps.time_s) < 1e-9
    assert cs.n_used == ps.n_used and ct.dof == ps.dof
    assert ct.sigma_s == pytest.approx(ps.sigma_s, rel=1e-9)
    assert ct.sigma_pos_s == pytest.approx(ps.sigma_pos_s, rel=1e-6, abs=1e-15)
    assert 0.0 <= ps.sigma_pos_s <= ps.sigma_s
    assert ct.sse == pytest.approx(ps.sse, rel=1e-7, abs=1e-9)
    assert ct.sse_limit == pytest.approx(ps.sse_limit, rel=1e-12)
    assert ct.min_el_deg == pytest.approx(ps.min_elevation_deg, abs=1e-9)
    for k in range(3):
        assert abs(ct.dx_m[k] - ps.dx_m[k]) < 1e-4  # (weakly observed when the prior is wide)
    assert bool(ct.has_drift) == (ps.clock_drift is not None)
    if ps.clock_drift is not None:
        assert abs(cs.clock_drift - ps.clock_drift) < 1e-15
        assert ct.sigma_drift == pytest.approx(ps.sigma_drift, rel=1e-9)
        assert ct.sse_rr == pytest.approx(ps.sse_rr, rel=1e-7, abs=1e-9)
    excl = [s for s, why in ps.excluded.items() if why == "residual"]
    assert ct.excluded_slot == (excl[0] if excl else 0)
    for i in range(cs.n_sats):
        si = cs.sats[i]
        if si.slot in ps.sats:
            p = ps.sats[si.slot]
            assert bool(si.used) == p.used, si.slot
            assert abs(si.residual_m - p.residual_m) < 1e-6, (si.slot, si.residual_m, p.residual_m)
            assert abs(si.elevation_deg - p.elevation_deg) < 1e-9
            assert abs(si.tropo_m - p.tropo_m) < 1e-9 and abs(si.sagnac_m - p.sagnac_m) < 1e-6
    if code == pvt.RESIDUALS:
        assert cs.error_slot != 0
    return ps, code


# ================================================================================================
# parity
# ================================================================================================
@pytest.mark.parametrize("t", [76230.0, 77100.0, 78000.0])
def test_parity_over_satellite_counts_and_position_errors(L, ephall, t):
    rx, tab, ep = _epoch(ephall, t, noise=1.5, seed=int(t))
    obs = sorted(ep.observations, key=lambda o: -ep.truth[o.slot]["el_deg"])
    n_all = len(obs)
    assert n_all >= 6
    checked = 0
    for n in sorted({n_all, 4, 3, 2, 1}, reverse=True):
        for off, sig in ((0.0, 1.0), (50.0, 50.0), (1000.0, 1000.0), (50.0, 2.0)):
            pos = rx + np.array([off * 0.6, off * 0.8, 0.0])
            _compare(obs[:n], tab, ep.receiver_time_s, pos, sig)
            checked += 1
    assert checked == 4 * len({n_all, 4, 3, 2, 1})


def test_parity_with_transmit_time_observations_and_cn0_weights(L, ephall):
    rx, tab, ep = _epoch(ephall, 76500.0, noise=2.0, seed=5, as_tt=True)
    cfg = pvt.PVTConfig(weighting="elevation_cn0")
    obs = [pvt.Observation(o.slot, k=o.k, transmit_time_s=o.transmit_time_s, cn0_dbhz=38.0 + (o.slot % 7),
                           doppler_hz=o.doppler_hz) for o in ep.observations]
    for n in (len(obs), 2, 1):
        _compare(obs[:n], tab, ep.receiver_time_s, rx, 5.0, cfg)
    # no C/N0 at all (the default 40 dB-Hz noise) and no Doppler (no drift)
    bare = [pvt.Observation(o.slot, k=o.k, pseudorange_m=ep.truth[o.slot]["pseudorange_m"]) for o in ep.observations]
    ps, _ = _compare(bare[:3], tab, ep.receiver_time_s, rx, 5.0)
    assert ps.clock_drift is None


def test_parity_fault_exclusion_and_refusals(L, ephall):
    rx, tab, ep = _epoch(ephall, 76230.0, noise=0.5, seed=3)
    obs = sorted(ep.observations, key=lambda o: -ep.truth[o.slot]["el_deg"])
    bad = obs[1].slot

    def biased(lst, m):
        return [pvt.Observation(o.slot, k=o.k, pseudorange_m=o.pseudorange_m + (m if o.slot == bad else 0.0),
                                cn0_dbhz=o.cn0_dbhz, doppler_hz=o.doppler_hz) for o in lst]

    for n, expect in ((len(obs), "excluded"), (4, "excluded"), (3, "excluded"), (2, "refused")):
        ps, code = _compare(biased(obs[:n], 300.0), tab, ep.receiver_time_s, rx, 2.0)
        if expect == "excluded":
            assert code is None and ps.excluded.get(bad) == "residual", (n, code, ps.excluded)
            assert abs(ps.clock_bias_s - BIAS) < 30e-9
        else:
            assert code == pvt.RESIDUALS
    # one satellite: nothing to cross-check -- the 300 m go straight into the time
    ps, code = _compare(biased(obs[1:2], 300.0), tab, ep.receiver_time_s, rx, 2.0)
    assert code is None and ps.dof == 0 and abs(ps.clock_bias_s - BIAS - 300.0 / C_LIGHT) < 30e-9
    # a range-rate fault (Doppler 100 Hz off, ~19 m/s) on one of five: found by the range-rate test
    dop = [pvt.Observation(o.slot, k=o.k, pseudorange_m=o.pseudorange_m, cn0_dbhz=o.cn0_dbhz,
                           doppler_hz=o.doppler_hz + (100.0 if o.slot == bad else 0.0)) for o in obs[:5]]
    ps, code = _compare(dop, tab, ep.receiver_time_s, rx, 2.0)
    assert code is None and ps.excluded.get(bad) == "residual"


def test_parity_input_errors(L, ephall):
    rx, tab, ep = _epoch(ephall, 76230.0)
    obs = ep.observations
    # height aiding with the whole position held: refused
    ps, code = _compare(obs[:3], tab, ep.receiver_time_s, rx, 1.0, pvt.PVTConfig(height_aid_m=666.0))
    assert code == pvt.BAD_INPUT
    # every ephemeris an hour old: EPHEMERIS_AGE (stale satellites are dropped, nothing is left)
    _compare(obs[:2], tab, ep.receiver_time_s + 3600.0, rx, 1.0)
    cs, _ct = _c(obs[:2], tab, ep.receiver_time_s + 3600.0, rx, 1.0)
    assert cs.status == pvt.EPHEMERIS_AGE
    # no ephemeris for the only satellite
    cs, _ct = _c(obs[:1], {}, ep.receiver_time_s, rx, 1.0)
    assert cs.status == pvt.TOO_FEW_SATELLITES
    # every satellite below a 89 deg mask
    _compare(obs, tab, ep.receiver_time_s, rx, 1.0, pvt.PVTConfig(elevation_mask_deg=89.0))


# ================================================================================================
# the reference against the truth
# ================================================================================================
def test_reference_is_exact_at_the_truth(ephall):
    rx, tab, ep = _epoch(ephall, 76230.0)
    for n in (len(ep.observations), 2, 1):
        s = pvt.solve_time(ep.observations[:n], tab, ep.receiver_time_s, rx, 1.0, date=DATE)
        assert abs(s.clock_bias_s - BIAS) < 1e-11 and abs(s.clock_drift - DRIFT) < 1e-12
        assert s.dof == n - 1 and s.n_used == n


def test_single_satellite_sigma_is_range_error_plus_position(ephall):
    """One satellite: var(b) = (2 sigma_m / sin el)^2 + noise^2 + sigma_p^2 exactly -- the held position's error
    on that line of sight is the whole of it; nothing to cross-check (dof 0, SSE 0)."""
    rx, tab, ep = _epoch(ephall, 76230.0)
    o = ep.observations[0]
    for sig in (0.5, 50.0, 1000.0):
        s = pvt.solve_time([o], tab, ep.receiver_time_s, rx, sig, date=DATE)
        el = math.radians(s.sats[o.slot].elevation_deg)
        noise = pvt.TIME_NOISE_M * 10.0 ** ((45.0 - o.cn0_dbhz) / 20.0)
        want = math.sqrt((2.0 * 5.0 / math.sin(el)) ** 2 + noise ** 2 + sig ** 2) / C_LIGHT
        assert s.sigma_s == pytest.approx(want, rel=1e-9) and s.dof == 0 and s.sse < 1e-12


def test_position_error_is_inside_the_stated_sigma_when_honest(ephall):
    """A held position 50 m / 1 km off, stated as such: the clock error stays inside ~3 sigma for every
    direction of the error and every satellite count (the correlated prior is what makes this true for a
    one-sided sky)."""
    rx, tab, ep = _epoch(ephall, 76230.0)
    obs = sorted(ep.observations, key=lambda o: ep.truth[o.slot]["az_deg"])
    narrow = [o for o in obs if ep.truth[o.slot]["az_deg"] < 150.0][:3]  # a one-sided sky, as the live antenna
    rng = np.random.default_rng(11)
    worst = 0.0
    for err in (50.0, 1000.0):
        for _ in range(12):
            d = rng.normal(size=3)
            d *= err / np.linalg.norm(d)
            for lst in (obs, narrow, narrow[:2], narrow[:1]):
                s = pvt.solve_time(lst, tab, ep.receiver_time_s, rx + d, err, date=DATE)
                worst = max(worst, abs(s.clock_bias_s - BIAS) / s.sigma_s)
    assert worst < 3.0, worst


def test_error_statistics_match_the_stated_sigma(ephall):
    """Pseudorange errors and position errors drawn from the stated model (range error 2 x 5 m / sin el, the
    position sigma_p per axis): the normalised clock errors have an RMS near 1."""
    rx, tab, ep0 = _epoch(ephall, 76230.0)
    rng = np.random.default_rng(2)
    z = []
    for trial in range(150):
        n = (1, 2, 4)[trial % 3]
        obs = sorted(ep0.observations, key=lambda o: -ep0.truth[o.slot]["el_deg"])[:n]
        noisy = []
        for o in obs:
            el = math.radians(ep0.truth[o.slot]["el_deg"])
            noisy.append(pvt.Observation(o.slot, k=o.k, pseudorange_m=o.pseudorange_m + rng.normal(0.0, 10.0 / math.sin(el)),
                                         cn0_dbhz=60.0, doppler_hz=o.doppler_hz))
        sp = 30.0
        d = rng.normal(0.0, sp, 3)
        s = pvt.solve_time(noisy, tab, ep0.receiver_time_s, rx + d, sp, date=DATE,
                           config=pvt.PVTConfig(raim_scale=0.0, max_residual_m=1e9))
        z.append((s.clock_bias_s - BIAS) / s.sigma_s)
    rms = float(np.sqrt(np.mean(np.square(z))))
    assert 0.75 < rms < 1.25, rms


def test_ambiguous_exclusion_is_refused(ephall):
    """Three satellites where leaving out either of two gives a consistent but different clock bias: the
    solver must not pick one (RESIDUALS), with or without the range rates."""
    rx, tab, ep = _epoch(ephall, 76230.0)
    obs = sorted(ep.observations, key=lambda o: -ep.truth[o.slot]["el_deg"])[:3]
    a, b = obs[0].slot, obs[1].slot
    bad = [pvt.Observation(o.slot, k=o.k, pseudorange_m=o.pseudorange_m + {a: 400.0, b: -400.0}.get(o.slot, 0.0),
                           cn0_dbhz=o.cn0_dbhz) for o in obs]
    with pytest.raises(pvt.PVTError) as ei:
        pvt.solve_time(bad, tab, ep.receiver_time_s, rx, 2.0, date=DATE)
    assert ei.value.code == pvt.RESIDUALS
