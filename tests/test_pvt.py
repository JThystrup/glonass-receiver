"""Tests for glonass.pvt -- single-point GLONASS position/velocity/time.

All observations are synthesised from REAL broadcast ephemerides (IGS BRDC,
2026-09-20, tests/data/README.md) for known receiver positions:

* ISPA -- Easter Island, Chile: 27.1250 S, 109.3443 W, h = 112 m (rounded
  coordinates near IGS station ISPA). With the 4-satellite fixture
  (R01, R02, R14, R17) all four are above 20 deg here around 21:00 UTC, which is
  also GLONASS midnight (00:00 Moscow time), so the midnight wrap is exercised.
* WTZR -- Wettzell, Germany: 49.1442 N, 12.8789 E, h = 666 m (rounded
  coordinates near IGS station WTZR). With the all-slot snapshot at 18:25 UTC
  (21:25 MT) 10 healthy satellites are above the horizon (R12 at 3.8 deg is below
  the 10 deg mask), giving redundancy for residual checks.

The coordinates are used as exact truth; they do not need to match the stations.
"""

from __future__ import annotations

import dataclasses
import datetime as dt
import json
import math
from pathlib import Path

import numpy as np
import pytest

from glonass import pvt
from glonass.constants import C
from glonass.pvt import Observation, PVTConfig, PVTError
from glonass.rinex_nav import read_glonass_nav

DATA = Path(__file__).parent / "data"
MIDNIGHT_DATE = dt.date(2026, 9, 20)  # Moscow date of the GLONASS day ending at 21:00 UTC
T_ISPA = 86399.95  # 23:59:59.95 MT = 20:59:59.95 UTC
T_WTZR = 77100.0  # 21:25 MT = 18:25 UTC (between the 18:15 and 18:45 UTC records)


def _site(lat, lon, h):
    return pvt.geodetic_to_ecef(math.radians(lat), math.radians(lon), h)


ISPA = _site(-27.1250, -109.3443, 112.0)
WTZR = _site(49.1442, 12.8789, 666.0)


@pytest.fixture(scope="module")
def eph4():
    return read_glonass_nav(DATA / "glonass_brdc_2026263_trim.rnx")[1]


@pytest.fixture(scope="module")
def ephall():
    return read_glonass_nav(DATA / "glonass_brdc_2026263_1815_all.rnx")[1]


def _err(sol, truth):
    return float(np.linalg.norm(sol.ecef_m - truth))


# --------------------------------------------------------------------------
# Noiseless accuracy
# --------------------------------------------------------------------------
@pytest.mark.parametrize(
    "t_true, date, bias",
    [(T_ISPA, MIDNIGHT_DATE, 1.234e-3), (0.02, MIDNIGHT_DATE + dt.timedelta(days=1), -0.5e-3)],
    ids=["before_midnight", "after_midnight"],
)
@pytest.mark.parametrize("as_tt", [False, True], ids=["pseudorange", "transmit_time"])
def test_noiseless_four_satellites_across_glonass_midnight(eph4, t_true, date, bias, as_tt):
    ep = pvt.synthesize_observations(eph4, ISPA, t_true, rx_clock_bias_s=bias, as_transmit_time=as_tt, date=date)
    assert sorted(o.slot for o in ep.observations) == [1, 2, 14, 17]
    sol = pvt.solve_pvt(ep.observations, eph4, ep.receiver_time_s, date=date)
    assert _err(sol, ISPA) < 0.1
    # Clock bias exact: pseudorange inputs to 1e-12 s (0.3 mm). Transmit-time inputs
    # are seconds-of-day near 86400, quantised by float64 to 1.5e-11 s (4 mm), which
    # TDOP (~10 here) amplifies -> 1e-10 s.
    tol = 1e-10 if as_tt else 1e-12
    assert abs(sol.clock_bias_s - bias) < tol
    assert abs(pvt.wrap_day_delta(sol.time_s - t_true)) < tol
    assert 0.0 <= sol.time_s < 86400.0
    assert sol.n_used == 4 and sol.sigma0_m is None
    assert abs(sol.lat_deg - -27.1250) < 1e-6 and abs(sol.lon_deg - -109.3443) < 1e-6
    assert abs(sol.height_m - 112.0) < 0.1
    # transmit times straddle midnight on the "after" side: they are ~86399.93 s
    for info in sol.sats.values():
        assert abs(pvt.wrap_day_delta(info.transmit_time_s - t_true + 0.07)) < 0.02


def test_noiseless_all_satellites_wtzr(ephall):
    ep = pvt.synthesize_observations(ephall, WTZR, T_WTZR, rx_clock_bias_s=3.3e-4)
    sol = pvt.solve_pvt(ep.observations, ephall, ep.receiver_time_s)
    assert _err(sol, WTZR) < 0.1
    assert abs(sol.clock_bias_s - 3.3e-4) < 1e-12
    assert sol.n_used == 9
    assert sol.excluded == {12: "below elevation mask"}
    assert max(abs(v) for v in sol.residuals_m.values()) < 1e-3
    assert sol.iterations <= 12
    # DOP identities
    assert sol.gdop**2 == pytest.approx(sol.pdop**2 + sol.tdop**2, rel=1e-12)
    assert sol.pdop**2 == pytest.approx(sol.hdop**2 + sol.vdop**2, rel=1e-9)
    assert 1.0 < sol.pdop < 3.0
    # troposphere applied and sane: ~2.4 m / sin(el)
    for info in sol.sats.values():
        if info.used:
            assert info.tropo_m == pytest.approx(2.4 / math.sin(math.radians(info.elevation_deg)), rel=0.1)


@pytest.mark.parametrize("weighting", ["equal", "elevation", "elevation_cn0"])
def test_weighting_modes_all_exact_on_noiseless_data(ephall, weighting):
    ep = pvt.synthesize_observations(ephall, WTZR, T_WTZR, rx_clock_bias_s=1e-5)
    obs = [dataclasses.replace(o, cn0_dbhz=35.0 + 2 * i) for i, o in enumerate(ep.observations)]
    sol = pvt.solve_pvt(obs, ephall, ep.receiver_time_s, config=PVTConfig(weighting=weighting))
    assert _err(sol, WTZR) < 0.1
    w = [i.weight for i in sol.sats.values() if i.used]
    assert (len(set(np.round(w, 12))) == 1) == (weighting == "equal")


def test_interfrequency_bias_vector(ephall):
    ifb = list(np.random.default_rng(11).uniform(-4.0, 4.0, pvt.N_CHANNELS))
    ep = pvt.synthesize_observations(ephall, WTZR, T_WTZR, ifb_m=ifb)
    with_ifb = pvt.solve_pvt(ep.observations, ephall, ep.receiver_time_s, config=PVTConfig(ifb_m=ifb))
    assert _err(with_ifb, WTZR) < 0.1
    as_map = {k: ifb[k + 7] for k in range(-7, 7)}
    assert _err(pvt.solve_pvt(ep.observations, ephall, ep.receiver_time_s,
                              config=PVTConfig(ifb_m=as_map)), WTZR) < 0.1  # fmt: skip
    without = pvt.solve_pvt(ep.observations, ephall, ep.receiver_time_s)  # default: zeros
    assert _err(without, WTZR) > 1.0
    with pytest.raises(PVTError) as ei:
        pvt.solve_pvt(ep.observations, ephall, ep.receiver_time_s, config=PVTConfig(ifb_m=[0.0] * 13))
    assert ei.value.code == pvt.BAD_INPUT


# --------------------------------------------------------------------------
# Noise statistics
# --------------------------------------------------------------------------
@pytest.mark.parametrize("site, t, ephname", [("ISPA", T_ISPA, "eph4"), ("WTZR", T_WTZR, "ephall")])
def test_five_metre_noise_error_consistent_with_pdop(request, site, t, ephname):
    ephs = request.getfixturevalue(ephname)
    truth = ISPA if site == "ISPA" else WTZR
    ep = pvt.synthesize_observations(ephs, truth, t, rx_clock_bias_s=1e-4, doppler=False,
                                     elevation_mask_deg=10.0)  # fmt: skip
    rng = np.random.default_rng(20260929)
    sigma = 5.0
    cfg = PVTConfig(weighting="equal", sigma_m=sigma, max_pdop=100.0)
    errs, sig0 = [], []
    pdop = None
    for _ in range(400):
        obs = [dataclasses.replace(o, pseudorange_m=o.pseudorange_m + rng.normal(0.0, sigma))
               for o in ep.observations]  # fmt: skip
        sol = pvt.solve_pvt(obs, ephs, ep.receiver_time_s, config=cfg)
        errs.append(sol.ecef_m - truth)
        pdop = sol.pdop
        if sol.sigma0_m is not None:
            sig0.append(sol.sigma0_m)
    rms3d = math.sqrt(float(np.mean(np.sum(np.array(errs) ** 2, axis=1))))
    # Expected 3-D RMS = sigma * PDOP for equal-weight LS with white noise.
    assert 0.85 < rms3d / (sigma * pdop) < 1.15, (rms3d, pdop)
    if sig0:  # WTZR: unit-weight sigma estimates sigma/sigma = 1
        assert 0.9 < math.sqrt(float(np.mean(np.square(sig0)))) < 1.1


# --------------------------------------------------------------------------
# Velocity from Doppler
# --------------------------------------------------------------------------
@pytest.mark.parametrize("site, t, ephname", [("ISPA", T_ISPA, "eph4"), ("WTZR", T_WTZR, "ephall")])
def test_velocity_from_doppler(request, site, t, ephname):
    ephs = request.getfixturevalue(ephname)
    truth = ISPA if site == "ISPA" else WTZR
    v = np.array([15.0, -22.0, 3.5])
    drift = 1.5e-7
    ep = pvt.synthesize_observations(ephs, truth, t, rx_vel_mps=v, rx_clock_drift=drift, troposphere=False)
    sol = pvt.solve_pvt(ep.observations, ephs, ep.receiver_time_s, config=PVTConfig(troposphere=False))
    assert np.linalg.norm(sol.velocity_mps - v) < 1e-4
    assert abs(sol.clock_drift - drift) < 1e-12
    # With troposphere on, the (unmodelled) tropo-delay rate costs mm/s x PDOP.
    ep = pvt.synthesize_observations(ephs, truth, t, rx_vel_mps=v, rx_clock_drift=drift)
    sol = pvt.solve_pvt(ep.observations, ephs, ep.receiver_time_s)
    assert np.linalg.norm(sol.velocity_mps - v) < 0.02


def test_no_velocity_without_doppler(ephall):
    ep = pvt.synthesize_observations(ephall, WTZR, T_WTZR, doppler=False)
    sol = pvt.solve_pvt(ep.observations, ephall, ep.receiver_time_s)
    assert sol.velocity_mps is None and sol.clock_drift is None


# --------------------------------------------------------------------------
# Earth rotation (Sagnac)
# --------------------------------------------------------------------------
def test_sagnac_correction_magnitude_and_form(ephall, eph4, monkeypatch):
    ep = pvt.synthesize_observations(ephall, WTZR, T_WTZR)
    sol = pvt.solve_pvt(ep.observations, ephall, ep.receiver_time_s)
    sag = {s: i.sagnac_m for s, i in sol.sats.items()}
    # tens of metres: |omega_e/c * (r_s x r_r)_z| <= 7.3e-5/3e8 * 2.55e7 * 6.4e6 ~ 40 m
    assert 10.0 < max(abs(v) for v in sag.values()) < 45.0
    assert any(v > 0 for v in sag.values()) and any(v < 0 for v in sag.values())
    for s, v in sag.items():
        tr = ep.truth[s]
        assert v == pytest.approx(tr["sagnac_m"], abs=1e-6)
        # the classic first-order formula omega_e/c (x_s y_r - y_s x_r) agrees to mm
        assert v == pytest.approx(pvt.sagnac_approx_m(tr["sat_pos"], WTZR), abs=5e-3)

    # Ignoring Earth rotation would cost tens of metres of position.
    monkeypatch.setattr(pvt, "rot_earth", lambda v, a, dtype=np.float64: np.asarray(v, dtype=dtype))
    bad = pvt.solve_pvt(ep.observations, ephall, ep.receiver_time_s, config=PVTConfig(max_residual_m=1e4))
    assert _err(bad, WTZR) > 10.0


# --------------------------------------------------------------------------
# Numerical precision: why the firmware uses double
# --------------------------------------------------------------------------
def test_float32_is_not_good_enough(eph4, ephall):
    # One float32 ulp at a GLONASS pseudorange (~2.2e7 m) is 2 m ...
    assert float(np.spacing(np.float32(2.2e7))) == 2.0
    # ... and seconds-of-day near midnight resolve only 7.8 ms (= 2300 km of range).
    assert float(np.spacing(np.float32(86399.0))) == pytest.approx(0.0078125)
    assert float(np.spacing(np.float64(86399.0))) < 2e-11
    e32, e64 = [], []
    for ephs, truth, t0 in ((eph4, ISPA, T_ISPA), (ephall, WTZR, T_WTZR)):
        for dt_s in (0.0, 60.0, 120.0, 200.0):
            t = (t0 + dt_s) % 86400.0
            ep = pvt.synthesize_observations(ephs, truth, t, rx_clock_bias_s=1.234e-3, doppler=False)
            s64 = pvt.solve_pvt(ep.observations, ephs, ep.receiver_time_s)
            s32 = pvt.solve_pvt(ep.observations, ephs, ep.receiver_time_s, dtype=np.float32)
            e64.append(_err(s64, truth))
            e32.append(_err(s32, truth))
    rms32 = math.sqrt(float(np.mean(np.square(e32))))
    assert max(e64) < 1e-3  # double: sub-millimetre with perfect inputs
    assert rms32 > 1.0  # single: metres of error with perfect inputs
    assert max(e32) > 2.0


# --------------------------------------------------------------------------
# Wrong time / wrong ephemeris must fail loudly
# --------------------------------------------------------------------------
def test_receiver_time_off_by_an_hour_is_ephemeris_age_error(ephall):
    ep = pvt.synthesize_observations(ephall, WTZR, T_WTZR)
    with pytest.raises(PVTError) as ei:
        pvt.solve_pvt(ep.observations, ephall, ep.receiver_time_s + 3600.0)
    assert ei.value.code == pvt.EPHEMERIS_AGE


@pytest.mark.parametrize("offset", [1.0, 5.0, -5.0, 60.0])
def test_pseudoranges_inconsistent_with_receiver_time_raise_residuals(ephall, offset):
    ep = pvt.synthesize_observations(ephall, WTZR, T_WTZR, rx_clock_bias_s=1e-4)
    with pytest.raises(PVTError) as ei:
        pvt.solve_pvt(ep.observations, ephall, ep.receiver_time_s + offset)
    assert ei.value.code == pvt.RESIDUALS
    assert abs(ei.value.details["solution"].residuals_m[ei.value.details["slot"]]) > 500.0


def test_four_satellites_time_error_caught_by_plausibility(eph4):
    ep = pvt.synthesize_observations(eph4, ISPA, T_ISPA, rx_clock_bias_s=1e-4)
    with pytest.raises(PVTError) as ei:
        pvt.solve_pvt(ep.observations, eph4, ep.receiver_time_s + 1.0)
    assert ei.value.code == pvt.IMPLAUSIBLE_SOLUTION


def test_four_satellites_cannot_detect_every_time_error(eph4):
    """Known limitation, pinned: with no redundancy a -5 s receiver-time error gives a
    'valid-looking' fix 35 km off (height ~34 km). Integrity needs >= 5 satellites,
    or transmit-time observations (next test)."""
    ep = pvt.synthesize_observations(eph4, ISPA, T_ISPA, rx_clock_bias_s=1e-4)
    sol = pvt.solve_pvt(ep.observations, eph4, ep.receiver_time_s - 5.0)
    assert sol.sigma0_m is None and _err(sol, ISPA) > 10_000.0


def test_transmit_time_observations_absorb_receiver_time_error(ephall):
    ep = pvt.synthesize_observations(ephall, WTZR, T_WTZR, as_transmit_time=True)
    sol = pvt.solve_pvt(ep.observations, ephall, ep.receiver_time_s + 0.3)
    assert _err(sol, WTZR) < 0.1
    assert sol.clock_bias_s == pytest.approx(0.3, abs=1e-10)
    assert abs(sol.time_s - T_WTZR) < 1e-9


def test_wrong_date_is_ephemeris_age_error(ephall):
    ep = pvt.synthesize_observations(ephall, WTZR, T_WTZR)
    ok = pvt.solve_pvt(ep.observations, ephall, ep.receiver_time_s, date=MIDNIGHT_DATE)
    assert _err(ok, WTZR) < 0.1
    with pytest.raises(PVTError) as ei:
        pvt.solve_pvt(ep.observations, ephall, ep.receiver_time_s, date=MIDNIGHT_DATE + dt.timedelta(days=1))
    assert ei.value.code == pvt.EPHEMERIS_AGE


def test_date_aware_age_across_midnight(eph4):
    # Receiver on the new Moscow date, ephemeris tb = 23:45 of the previous date: ok.
    d = MIDNIGHT_DATE + dt.timedelta(days=1)
    ep = pvt.synthesize_observations(eph4, ISPA, 0.02, date=d)
    sol = pvt.solve_pvt(ep.observations, eph4, ep.receiver_time_s, date=d)
    assert _err(sol, ISPA) < 0.1
    assert all(abs(i.eph_age_s) <= 900.1 for i in sol.sats.values())


def test_stale_ephemeris_record_is_dropped_not_fatal(ephall):
    """One stale record drops that satellite only (RTKLIB selgeph); the rest fix."""
    ep = pvt.synthesize_observations(ephall, WTZR, T_WTZR)
    table = {o.slot: pvt.select_ephemeris(ephall, o.slot, T_WTZR) for o in ep.observations}
    s = ep.observations[0].slot
    table[s] = table[s].with_(tb_s=table[s].tb_s - 3600.0)  # a record 1 h older
    sol = pvt.solve_pvt(ep.observations, table, ep.receiver_time_s)
    assert sol.excluded[s] == "ephemeris age" and s not in sol.sats and s not in sol.residuals_m
    assert sol.n_used == len(ep.observations) - 1 - sum(1 for v in sol.excluded.values() if v != "ephemeris age")
    assert _err(sol, WTZR) < 0.1


def test_stale_ephemeris_leaving_too_few_is_ephemeris_age(eph4):
    """With the stale satellite dropped fewer than 4 remain: EPHEMERIS_AGE names it."""
    ep = pvt.synthesize_observations(eph4, ISPA, T_ISPA)
    table = {o.slot: pvt.select_ephemeris(eph4, o.slot, T_ISPA) for o in ep.observations}
    assert len(table) == 4
    s = ep.observations[2].slot
    table[s] = table[s].with_(tb_s=table[s].tb_s - 3600.0)
    with pytest.raises(PVTError) as ei:
        pvt.solve_pvt(ep.observations, table, ep.receiver_time_s)
    assert ei.value.code == pvt.EPHEMERIS_AGE and ei.value.details["slot"] == s
    assert ei.value.details["excluded"] == {s: "ephemeris age"}


def _mislabelled(ephall, n_bad, n_obs=None):
    ep = pvt.synthesize_observations(ephall, WTZR, T_WTZR)
    obs = ep.observations if n_obs is None else ep.observations[:n_obs]
    table = {o.slot: pvt.select_ephemeris(ephall, o.slot, T_WTZR) for o in obs}
    bad = []
    for i in range(n_bad):
        a, b = obs[2 * i].slot, obs[2 * i + 1].slot
        table[a] = table[b].with_(slot=a, freq_num=table[a].freq_num)  # mislabelled record
        bad.append(a)
    return ep, obs, table, bad


def test_another_satellites_ephemeris_is_excluded_by_residuals(ephall):
    """One faulty satellite among >= 6 is excluded (largest residual) and the rest fix."""
    ep, obs, table, (a,) = _mislabelled(ephall, 1)
    full = pvt.solve_pvt(ep.observations, ephall, ep.receiver_time_s)
    assert full.n_used >= pvt.FDE_MIN_USED
    sol = pvt.solve_pvt(obs, table, ep.receiver_time_s)
    assert sol.excluded[a] == "residual" and not sol.sats[a].used and a not in sol.residuals_m
    assert abs(sol.sats[a].residual_m) > 1000.0
    assert sol.n_used == full.n_used - 1
    assert _err(sol, WTZR) < 0.1
    assert max(abs(v) for v in sol.residuals_m.values()) < 1e-3
    assert sol.velocity_mps is not None and np.linalg.norm(sol.velocity_mps) < 0.05


def test_two_faulty_satellites_still_raise_residuals(ephall):
    """Single-fault exclusion only: a second fault is not hidden."""
    ep = pvt.synthesize_observations(ephall, WTZR, T_WTZR)
    obs = list(ep.observations)
    one = [dataclasses.replace(obs[0], pseudorange_m=obs[0].pseudorange_m + 3000.0)] + obs[1:]
    sol = pvt.solve_pvt(one, ephall, ep.receiver_time_s)  # one 3 km fault: excluded
    assert sol.excluded[obs[0].slot] == "residual" and _err(sol, WTZR) < 0.1
    two = one[:3] + [dataclasses.replace(obs[3], pseudorange_m=obs[3].pseudorange_m - 2500.0)] + obs[4:]
    with pytest.raises(PVTError) as ei:
        pvt.solve_pvt(two, ephall, ep.receiver_time_s)
    assert ei.value.code == pvt.RESIDUALS
    assert "residual" not in ei.value.details["solution"].excluded.values()  # the first error stands


def test_five_satellites_with_a_fault_are_not_excluded(ephall):
    """With 5 satellites the largest residual does not identify the faulty one: no exclusion."""
    ep, obs, table, (a,) = _mislabelled(ephall, 1, n_obs=None)
    used = [o for o in obs if pvt.solve_pvt(ep.observations, ephall, ep.receiver_time_s).sats[o.slot].used]
    five = [o for o in used if o.slot == a] + [o for o in used if o.slot != a][:4]
    assert len(five) == 5
    with pytest.raises(PVTError) as ei:
        pvt.solve_pvt(five, table, ep.receiver_time_s)
    assert ei.value.code == pvt.RESIDUALS


def test_bad_inputs(ephall):
    ep = pvt.synthesize_observations(ephall, WTZR, T_WTZR)
    obs = ep.observations
    cases = [
        [dataclasses.replace(obs[0], k=obs[0].k + 1)] + obs[1:],  # k disagrees with ephemeris
        obs + [obs[0]],  # duplicate slot
        [dataclasses.replace(obs[0], transmit_time_s=1.0)] + obs[1:],  # both P and t_sv
        [dataclasses.replace(obs[0], pseudorange_m=None)] + obs[1:],  # neither
    ]
    for c in cases:
        with pytest.raises(PVTError) as ei:
            pvt.solve_pvt(c, ephall, ep.receiver_time_s)
        assert ei.value.code == pvt.BAD_INPUT
    table = {o.slot: pvt.select_ephemeris(ephall, o.slot, T_WTZR) for o in obs}
    table[obs[0].slot] = table[obs[1].slot]  # dict entry holds another slot's record
    with pytest.raises(PVTError) as ei:
        pvt.solve_pvt(obs, table, ep.receiver_time_s)
    assert ei.value.code == pvt.BAD_INPUT


def test_unhealthy_and_missing_ephemerides_are_excluded(ephall):
    ep = pvt.synthesize_observations(ephall, WTZR, T_WTZR)
    table = {o.slot: pvt.select_ephemeris(ephall, o.slot, T_WTZR) for o in ep.observations}
    sick, missing = ep.observations[0].slot, ep.observations[1].slot
    table[sick] = table[sick].with_(health=0b100)
    del table[missing]
    sol = pvt.solve_pvt(ep.observations, table, ep.receiver_time_s)
    assert sol.excluded[sick] == "unhealthy" and sol.excluded[missing] == "no ephemeris"
    assert _err(sol, WTZR) < 0.1
    # The real fixture has unhealthy R26/R27; they are screened by default.
    assert {26, 27} <= {e.slot for e in ephall if not e.healthy()}


# --------------------------------------------------------------------------
# Too few satellites / degenerate geometry
# --------------------------------------------------------------------------
def test_fewer_than_four_satellites(ephall, eph4):
    ep = pvt.synthesize_observations(ephall, WTZR, T_WTZR)
    with pytest.raises(PVTError) as ei:
        pvt.solve_pvt(ep.observations[:3], ephall, ep.receiver_time_s)
    assert ei.value.code == pvt.TOO_FEW_SATELLITES
    # 4 tracked at ISPA, but a 25 deg mask removes R01 (22.0 deg) -> 3 left.
    ep = pvt.synthesize_observations(eph4, ISPA, T_ISPA)
    with pytest.raises(PVTError) as ei:
        pvt.solve_pvt(ep.observations, eph4, ep.receiver_time_s, config=PVTConfig(elevation_mask_deg=25.0))
    assert ei.value.code == pvt.TOO_FEW_SATELLITES
    assert ei.value.details["below_mask"] == [1]


def _cone_ephemerides(rx, t, el_deg, n):
    lat, lon, _ = pvt.ecef_to_geodetic(rx)
    enu = pvt.enu_matrix(lat, lon)
    ephs = []
    for i in range(n):
        az = 2 * math.pi * i / n
        el = math.radians(el_deg)
        u_enu = np.array([math.cos(el) * math.sin(az), math.cos(el) * math.cos(az), math.sin(el)])
        pos = rx + 2.0e7 * (enu.T @ u_enu)
        ephs.append(pvt.Ephemeris(slot=i + 1, tb_s=t, pos_m=tuple(pos), vel_mps=(0.0, 0.0, 0.0),
                                  acc_mps2=(0.0, 0.0, 0.0), tau_n_s=0.0, gamma_n=0.0, freq_num=i - 7))  # fmt: skip
    return ephs


def test_singular_geometry_all_satellites_on_one_elevation_cone():
    # Equal elevations: the vertical and the clock are inseparable.
    ephs = _cone_ephemerides(WTZR, 40000.0, 35.0, 6)
    ep = pvt.synthesize_observations(ephs, WTZR, 40000.0, doppler=False)
    assert len(ep.observations) == 6
    with pytest.raises(PVTError) as ei:
        pvt.solve_pvt(ep.observations, ephs, ep.receiver_time_s, config=PVTConfig(x0=tuple(WTZR + 100.0)))
    assert ei.value.code == pvt.SINGULAR_GEOMETRY


def test_near_singular_geometry_rejected_by_pdop_limit(eph4):
    ep = pvt.synthesize_observations(eph4, ISPA, T_ISPA)
    sol = pvt.solve_pvt(ep.observations, eph4, ep.receiver_time_s)
    assert 10.0 < sol.pdop < 13.0
    with pytest.raises(PVTError) as ei:
        pvt.solve_pvt(ep.observations, eph4, ep.receiver_time_s, config=PVTConfig(max_pdop=10.0))
    assert ei.value.code == pvt.SINGULAR_GEOMETRY


# --------------------------------------------------------------------------
# Helpers
# --------------------------------------------------------------------------
def test_geodetic_round_trip_and_troposphere():
    for lat, lon, h in ((-27.125, -109.3443, 112.0), (49.1442, 12.8789, 666.0), (89.9, 45.0, -50.0),
                        (0.0, 180.0, 8000.0)):  # fmt: skip
        for ell in ("wgs84", "pz90"):
            x = pvt.geodetic_to_ecef(math.radians(lat), math.radians(lon), h, ell)
            la, lo, hh = pvt.ecef_to_geodetic(x, ell)
            assert math.degrees(la) == pytest.approx(lat, abs=1e-9)
            assert (math.degrees(lo) - lon + 180) % 360 - 180 == pytest.approx(0.0, abs=1e-9)
            assert hh == pytest.approx(h, abs=1e-4)
    zen = pvt.tropo_saastamoinen(math.radians(45.0), 0.0, math.pi / 2)
    assert 2.3 < zen < 2.5
    assert pvt.tropo_saastamoinen(0.8, 0.0, math.radians(10.0)) == pytest.approx(zen / math.sin(math.radians(10)),
                                                                                 rel=1e-3)  # fmt: skip
    assert pvt.tropo_saastamoinen(0.8, 20000.0, 1.0) == 0.0
    assert pvt.tropo_saastamoinen(0.8, 0.0, -0.1) == 0.0


def test_select_ephemeris_picks_nearest_tb(ephall):
    e = pvt.select_ephemeris(ephall, 10, 77000.0)  # 21:23:20 MT: 21:15 record (tb 76500)
    assert e.tb_s == 76500.0
    e = pvt.select_ephemeris(ephall, 10, 78000.0)
    assert e.tb_s == 78300.0
    assert pvt.select_ephemeris(ephall, 23, 78000.0) is None  # R23 not in the file


# --------------------------------------------------------------------------
# Firmware reference vectors
# --------------------------------------------------------------------------
def test_reference_vectors_reproduce():
    doc = json.loads((DATA / "pvt_vectors.json").read_text(encoding="ascii"))
    assert len(doc["cases"]) >= 7
    for case in doc["cases"]:
        ephs = {e["slot"]: pvt.ephemeris_from_json(e) for e in case["ephemerides"]}
        obs = [pvt.observation_from_json(o) for o in case["observations"]]
        cfg = pvt.config_from_json(case["config"])
        date = dt.date.fromisoformat(case["date"]) if case["date"] else None
        exp = case["expected"]
        if exp["status"] != pvt.OK:
            with pytest.raises(PVTError) as ei:
                pvt.solve_pvt(obs, ephs, case["receiver_time_s"], date=date, config=cfg)
            assert ei.value.code == exp["status"], case["name"]
            continue
        sol = pvt.solve_pvt(obs, ephs, case["receiver_time_s"], date=date, config=cfg)
        got = pvt.solution_to_json(sol)
        assert np.allclose(got["ecef_m"], exp["ecef_m"], rtol=0, atol=1e-6), case["name"]
        assert got["clock_bias_s"] == pytest.approx(exp["clock_bias_s"], abs=1e-14)
        assert got["iterations"] == exp["iterations"]
        assert got["excluded"] == exp["excluded"]
        for k in ("lat_deg", "lon_deg"):
            assert got[k] == pytest.approx(exp[k], abs=1e-11)
        for k in ("height_m", "pdop", "hdop", "vdop", "tdop", "gdop"):
            assert got[k] == pytest.approx(exp[k], abs=1e-6)
        for s, v in exp["residuals_m"].items():
            assert got["residuals_m"][s] == pytest.approx(v, abs=1e-6)
        if exp["velocity_mps"] is not None:
            assert np.allclose(got["velocity_mps"], exp["velocity_mps"], rtol=0, atol=1e-7)
        if case["truth"].get("ecef_m"):
            assert np.linalg.norm(np.array(exp["ecef_m"]) - case["truth"]["ecef_m"]) < 25.0
