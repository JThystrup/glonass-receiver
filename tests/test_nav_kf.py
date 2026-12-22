"""Tests for glonass.nav_kf -- the navigation Kalman filter (the reference for firmware/lib/nav/nav_kf.c).

Observations are synthesised from the real broadcast ephemerides of tests/data (IGS BRDC 2026-09-20,
the all-slot snapshot at 18:15 UTC: 10 healthy satellites above the horizon at WTZR, test_pvt.py) for a
known receiver, epoch by epoch over a few minutes around 18:25 UTC, with white pseudorange noise.  The
filter's behaviour on the live sky (biases correlated over minutes) is scripts/kf_replay.py's job; these
pin the mechanics: start, convergence, coasting, refusals, restarts, the clock steer, the motion models.
"""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import pytest

from glonass import nav_kf, pvt
from glonass.rinex_nav import read_glonass_nav

DATA = Path(__file__).parent / "data"
T0 = 76800.0  # 21:20 MT = 18:20 UTC
WTZR = pvt.geodetic_to_ecef(math.radians(49.1442), math.radians(12.8789), 666.0)
H_WTZR = 666.0


@pytest.fixture(scope="module")
def ephall():
    ephs = read_glonass_nav(DATA / "glonass_brdc_2026263_1815_all.rnx")[1]
    return {e.slot: e for e in ephs}


def _epoch(ephs, rx, t, *, bias=1e-4, drift=0.0, vel=(0.0, 0.0, 0.0), noise=0.0, rng=None, slots=None):
    use = {s: e for s, e in ephs.items() if slots is None or s in slots}
    ep = pvt.synthesize_observations(use, rx, t, rx_clock_bias_s=bias, rx_clock_drift=drift, rx_vel_mps=vel,
                                     elevation_mask_deg=10.0, pseudorange_noise_m=noise, rng=rng,
                                     as_transmit_time=True)
    return ep.observations, ep.receiver_time_s


def _snap(ephs, obs, t_rx, height=None):
    try:
        return pvt.solve_pvt(obs, ephs, t_rx, config=pvt.PVTConfig(height_aid_m=height))
    except pvt.PVTError:
        return None


def _run(kf, ephs, n, *, rx=WTZR, t0=T0, noise=3.0, seed=1, slots=None, height=None, vel=(0.0, 0.0, 0.0)):
    """n epochs at 1 Hz; the first has a snapshot (the filter starts from it).  Returns the outputs."""
    rng = np.random.default_rng(seed)
    out = []
    for i in range(n):
        p = np.asarray(rx) + np.asarray(vel) * i
        obs, t_rx = _epoch(ephs, p, t0 + i, noise=noise, rng=rng, slots=slots, vel=vel)
        snap = _snap(ephs, obs, t_rx, height) if not kf.active else None
        out.append((kf.step(1.0, obs, ephs, t_rx, snapshot=snap, height_hold=height), p))
    return out


def _err_h(o, truth):
    lat, lon, _ = pvt.ecef_to_geodetic(truth)
    e, n, _u = pvt.enu_matrix(lat, lon) @ (o.ecef_m - truth)
    return math.hypot(e, n)


def test_a_still_receiver_converges_and_its_sigma_covers_the_error(ephall):
    kf = nav_kf.NavKF()
    out = _run(kf, ephall, 180)
    assert out[0][0].started and out[0][0].quality == nav_kf.FIX
    assert all(o.quality == nav_kf.FIX for o, _ in out)
    errs = [_err_h(o, p) for o, p in out[60:]]
    assert max(errs) < 5.0                                        # white 3 m noise on 9-10 satellites
    assert all(_err_h(o, p) < 3.0 * o.sigma_h_m for o, p in out)  # never overconfident
    # the bias states keep the stated sigma at what the sky's geometry change can separate (module notes):
    # pessimistic on white noise, by design
    assert out[-1][0].sigma_h_m < out[0][0].sigma_h_m
    assert kf.restarts == 0 and kf.refused <= 3
    assert out[-1][0].n_pr >= 8 and out[-1][0].n_rr == out[-1][0].n_pr
    assert out[-1][0].pdop > 0.0
    assert len(kf.slots) == len(out[-1][0].used_slots)            # one bias state per satellite in use
    assert np.allclose(out[-1][0].velocity_mps, 0.0)              # STATIC holds the velocity at 0


def test_one_satellite_keeps_the_fix_of_a_still_receiver(ephall):
    kf = nav_kf.NavKF()
    _run(kf, ephall, 120)
    vis = [s for s in ephall if _epoch(ephall, WTZR, T0 + 120, slots={s})[0]]
    out = _run(kf, ephall, 60, t0=T0 + 120, slots={vis[0]}, height=H_WTZR)
    assert all(o.quality == nav_kf.FIX and o.n_pr == 1 for o, _ in out)
    assert max(_err_h(o, p) for o, p in out) < 10.0


def test_coasting_reports_quality_6_then_no_fix(ephall):
    cfg = nav_kf.KFConfig(coast_s=10.0)
    kf = nav_kf.NavKF(cfg)
    _run(kf, ephall, 60)
    q = [kf.step(1.0, [], ephall, 0.0).quality for _ in range(15)]
    assert q[:10] == [nav_kf.COAST] * 10
    assert q[10:] == [nav_kf.NO_FIX] * 5
    assert kf.active  # the state is kept: satellites back = fix again
    obs, t_rx = _epoch(ephall, WTZR, T0 + 75)
    assert kf.step(1.0, obs, ephall, t_rx).quality == nav_kf.FIX


def test_no_snapshot_no_filter(ephall):
    kf = nav_kf.NavKF()
    obs, t_rx = _epoch(ephall, WTZR, T0)
    o = kf.step(1.0, obs, ephall, t_rx)
    assert not kf.active and o.quality == nav_kf.NO_FIX


def test_a_pseudorange_step_is_refused(ephall):
    kf = nav_kf.NavKF()
    _run(kf, ephall, 60)
    before = kf.x[:3].copy()
    obs, t_rx = _epoch(ephall, WTZR, T0 + 60)
    bad = obs[0].slot
    obs = [pvt.Observation(o.slot, o.k, transmit_time_s=o.transmit_time_s - (2e-6 if o.slot == bad else 0.0),
                           cn0_dbhz=o.cn0_dbhz, doppler_hz=o.doppler_hz) for o in obs]  # +600 m
    o = kf.step(1.0, obs, ephall, t_rx)
    assert o.n_refused >= 1 and bad not in o.used_slots and abs(o.innovations[bad]) > 500.0
    assert np.linalg.norm(kf.x[:3] - before) < 2.0
    assert o.quality == nav_kf.FIX


def test_a_moved_antenna_restarts_the_static_filter(ephall):
    cfg = nav_kf.KFConfig(restart_reject_epochs=5)
    kf = nav_kf.NavKF(cfg)
    _run(kf, ephall, 60)
    moved = WTZR + np.array([800.0, -600.0, 300.0])
    out = _run(kf, ephall, 30, rx=moved, t0=T0 + 60)
    why = [o.restarted for o, _ in out if o.restarted]
    assert why and why[0] == "refused"
    assert kf.restarts == 1
    assert _err_h(out[-1][0], moved) < 10.0


def test_a_clock_steer_leaves_the_position_alone(ephall):
    kf = nav_kf.NavKF()
    rng = np.random.default_rng(3)
    for i in range(60):
        obs, t_rx = _epoch(ephall, WTZR, T0 + i, bias=1e-4, noise=3.0, rng=rng)
        kf.step(1.0, obs, ephall, t_rx, snapshot=_snap(ephall, obs, t_rx) if not kf.active else None)
    x = kf.x[:3].copy()
    kf.steer(1e-3)  # the engine moved the receiver clock back by 1 ms: biases now 1e-4 - 1e-3
    refused = kf.refused
    for i in range(60, 70):
        obs, t_rx = _epoch(ephall, WTZR, T0 + i, bias=1e-4 - 1e-3, noise=3.0, rng=rng)
        o = kf.step(1.0, obs, ephall, t_rx)
        assert o.quality == nav_kf.FIX
    assert kf.refused == refused and kf.restarts == 0
    assert np.linalg.norm(kf.x[:3] - x) < 3.0
    assert abs(kf.x[nav_kf.IB] / 299792458.0 - (1e-4 - 1e-3)) < 3e-8


def test_a_clock_bias_over_half_a_second_restarts(ephall):
    kf = nav_kf.NavKF()
    _run(kf, ephall, 10)
    kf.steer(-0.6)
    obs, t_rx = _epoch(ephall, WTZR, T0 + 10)
    o = kf.step(1.0, obs, ephall, t_rx)
    assert o.restarted == "clock" and kf.restarts == 1


@pytest.mark.parametrize("model, speed", [(nav_kf.WALKING, 1.5), (nav_kf.VEHICLE, 20.0)])
def test_walking_and_vehicle_models_follow_a_moving_receiver(ephall, model, speed):
    lat, lon, _ = pvt.ecef_to_geodetic(WTZR)
    east = pvt.enu_matrix(lat, lon)[0]
    vel = east * speed
    kf = nav_kf.NavKF(nav_kf.KFConfig(model=model))
    out = _run(kf, ephall, 120, vel=tuple(vel))
    assert kf.restarts == 0
    assert all(o.quality == nav_kf.FIX for o, _ in out)
    assert max(_err_h(o, p) for o, p in out[30:]) < 8.0
    assert np.linalg.norm(out[-1][0].velocity_mps - vel) < 0.5


def test_static_model_on_a_moving_receiver_is_caught(ephall):
    """A walker with the STATIC model: the filter cannot follow, refuses, and restarts (no silent drift)."""
    lat, lon, _ = pvt.ecef_to_geodetic(WTZR)
    vel = pvt.enu_matrix(lat, lon)[0] * 20.0
    kf = nav_kf.NavKF(nav_kf.KFConfig(restart_reject_epochs=5))
    out = _run(kf, ephall, 120, vel=tuple(vel))
    assert kf.restarts >= 1
    fixes = [(o, p) for o, p in out if o.quality == nav_kf.FIX]
    assert fixes and all(_err_h(o, p) < 3.5 * o.sigma_h_m for o, p in fixes)  # epochs in doubt are not fixes


def test_bias_states_are_bounded_and_pruned(ephall):
    cfg = nav_kf.KFConfig(max_bias_states=4, bias_keep_s=5.0)
    kf = nav_kf.NavKF(cfg)
    _run(kf, ephall, 20)
    assert len(kf.slots) == 4 and len(kf.x) == 12 and kf.P.shape == (12, 12)
    for _ in range(6):
        kf.step(1.0, [], ephall, 0.0)
    assert kf.slots == [] and len(kf.x) == 8


def test_bias_states_off_is_the_plain_8_state_filter(ephall):
    kf = nav_kf.NavKF(nav_kf.KFConfig(bias_sigma_m=0.0, pr_scale=1.0))
    out = _run(kf, ephall, 60)
    assert len(kf.x) == 8 and kf.slots == []
    assert max(_err_h(o, p) for o, p in out[30:]) < 5.0
    assert out[-1][0].sigma_h_m < out[0][0].sigma_h_m / 2  # white noise averages down
