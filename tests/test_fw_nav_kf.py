"""firmware/lib/nav/nav_kf.c (and pvt.c pvt_linearize) against glonass/nav_kf.py (and glonass/pvt.py linearize).

Run:  .venv/Scripts/python -m pytest -q -o addopts="" tests/test_fw_nav_kf.py
The C filter and the Python reference run side by side over synthetic epochs from the real broadcast
ephemerides of tests/data (WTZR, test_nav_kf.py): every epoch's quality and counts must be the same and the
state the same to rounding (C loops and numpy sum in different orders).  No recorded observations live in the
repository: real epochs encode where the antenna is.
"""
from __future__ import annotations

import dataclasses
import math
import sys
from pathlib import Path

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "firmware" / "host_tests"))
sys.path.insert(0, str(REPO))

import fwnav as F  # noqa: E402
from glonass import nav_kf, pvt  # noqa: E402
from glonass.rinex_nav import read_glonass_nav  # noqa: E402

DATA = REPO / "tests" / "data"
T0 = 76800.0
WTZR = pvt.geodetic_to_ecef(math.radians(49.1442), math.radians(12.8789), 666.0)
H_WTZR = 666.0
DAY = F.GLO_DAY_UNKNOWN


@pytest.fixture(scope="module")
def L(mingw_gcc):  # skips without the mingw-w64 gcc (conftest.py)
    return F.kf_lib()


@pytest.fixture(scope="module")
def ephall():
    return {e.slot: e for e in read_glonass_nav(DATA / "glonass_brdc_2026263_1815_all.rnx")[1]}


@pytest.fixture(scope="module")
def ceph(L, ephall):
    return [F.eph_from_py(e) for e in ephall.values()]


def _epoch(ephs, rx, t, *, noise=3.0, rng=None, slots=None, vel=(0.0, 0.0, 0.0), bias=1e-4):
    use = {s: e for s, e in ephs.items() if slots is None or s in slots}
    ep = pvt.synthesize_observations(use, rx, t, rx_clock_bias_s=bias, rx_vel_mps=vel, elevation_mask_deg=10.0,
                                     pseudorange_noise_m=noise, rng=rng, as_transmit_time=True)
    return ep.observations, ep.receiver_time_s


def test_layouts_and_defaults_match_the_reference(L):
    c = F.NavKfConfig()
    L.nav_kf_config_default(c)
    for f in dataclasses.fields(nav_kf.KFConfig):
        want = getattr(nav_kf.KFConfig(), f.name)
        got = getattr(c, f.name)
        if isinstance(want, tuple):
            assert list(got) == list(want), f.name
        else:
            assert got == want, f.name
    assert F.NAV_KF_MAX_BIAS == nav_kf.KFConfig().max_bias_states


def test_linearize_matches_the_reference(L, ephall, ceph):
    obs, t_rx = _epoch(ephall, WTZR, T0, noise=0.0)
    x = [WTZR[0] + 30.0, WTZR[1] - 20.0, WTZR[2] + 10.0, 1e-4 * 299792458.0 + 7.0]
    rows_py, _excl, geo_py = pvt.linearize(obs, ephall, t_rx, x)
    rows_c, geo_c = F.linearize([F.obs_from_py(o) for o in obs], ceph, t_rx, DAY,
                                F.config_from_py(pvt.PVTConfig()), x)
    assert len(rows_c) == len(rows_py) >= 8
    assert np.allclose(geo_c, geo_py, rtol=0, atol=1e-12)
    for rp, rc in zip(rows_py, rows_c):
        assert (rc.slot, rc.used, rc.has_rr, rc.k) == (rp.slot, rp.used, rp.has_rr, rp.k)
        assert rc.residual_m == pytest.approx(rp.residual_m, abs=1e-6)
        assert rc.elevation_rad == pytest.approx(rp.elevation_rad, abs=1e-12)
        assert np.allclose(list(rc.los), rp.los, rtol=0, atol=1e-14)
        assert rc.weight == pytest.approx(rp.weight, rel=1e-12)
        assert rc.rr_g == pytest.approx(rp.rr_g, abs=1e-15)
        assert rc.rr_y == pytest.approx(rp.rr_y, abs=1e-7)


def _side_by_side(L, ephall, ceph, cfg, script, *, seed=1):
    """Run the Python filter and the C filter over the same epochs.  script: [(t, rx, slots, vel, height)] per
    epoch, rx None = no observations (prediction only).  Returns the per-epoch (python, c) outputs."""
    py = nav_kf.NavKF(cfg)
    ckf, ccfg, pcfg = F.NavKf(), F.kf_config_from_py(cfg), F.config_from_py(pvt.PVTConfig())
    L.nav_kf_init(ckf)
    rng = np.random.default_rng(seed)
    out = []
    for t, rx, slots, vel, height in script:
        if rx is None:
            obs, t_rx = [], 0.0
        else:
            obs, t_rx = _epoch(ephall, rx, t, rng=rng, slots=slots, vel=vel)
        snap_py = snap_c = None
        if not py.active and obs:
            try:
                snap_py = pvt.solve_pvt(obs, ephall, t_rx, config=pvt.PVTConfig(height_aid_m=height))
            except pvt.PVTError:
                snap_py = None
        if not ckf.active and obs:
            sc = F.solve([F.obs_from_py(o) for o in obs], ceph, t_rx, DAY,
                         F.config_from_py(pvt.PVTConfig(height_aid_m=height)))
            snap_c = sc if sc.status == pvt.OK else None
        op = py.step(1.0, obs, ephall, t_rx, snapshot=snap_py, height_hold=height)
        oc = F.kf_step(ckf, ccfg, pcfg, 1.0, [F.obs_from_py(o) for o in obs], ceph, t_rx, DAY, snap_c, height)
        out.append((op, oc))
    assert py.restarts == ckf.restarts and py.refused == ckf.refused
    return out


REASON = {"": 0, "clock": 1, "refused": 2, "check": 3}


def _compare(pairs, pos_tol=1e-3):
    for i, (op, oc) in enumerate(pairs):
        assert (oc.quality, bool(oc.started), oc.restarted) == (op.quality, op.started, REASON[op.restarted]), i
        assert (oc.n_pr, oc.n_rr, oc.n_refused, bool(oc.height_row)) == (op.n_pr, op.n_rr, op.n_refused,
                                                                         op.height_row), i
        if op.ecef_m is None:
            assert not oc.valid, i
            continue
        assert oc.valid, i
        assert np.linalg.norm(np.array(list(oc.ecef_m)) - op.ecef_m) < pos_tol, i
        assert oc.sigma_h_m == pytest.approx(op.sigma_h_m, rel=1e-6), i
        assert oc.sigma_v_m == pytest.approx(op.sigma_v_m, rel=1e-6), i
        assert oc.clock_bias_s == pytest.approx(op.clock_bias_s, abs=1e-12), i
        assert np.allclose(list(oc.velocity_mps), op.velocity_mps, rtol=0, atol=1e-6), i
        assert list(oc.used_slots[:oc.n_used]) == op.used_slots, i
        assert [oc.sat_slot[k] for k in range(oc.n_sat)] == [s for s, _e, _a in op.sats], i
        assert np.allclose([oc.sat_el_deg[k] for k in range(oc.n_sat)], [e for _s, e, _a in op.sats], atol=1e-6), i
        assert np.allclose([oc.sat_az_deg[k] for k in range(oc.n_sat)], [a for _s, _e, a in op.sats], atol=1e-6), i
        if op.pdop:
            assert oc.pdop == pytest.approx(op.pdop, rel=1e-9) and oc.hdop == pytest.approx(op.hdop, rel=1e-9), i


def test_static_filter_matches_the_reference(L, ephall, ceph):
    """Start, 120 still epochs, 40 with one satellite and the held height, 15 without any, back to all."""
    vis = [s for s in ephall if _epoch(ephall, WTZR, T0 + 120, slots={s}, noise=0.0)[0]]
    one = {vis[0]}
    script = [(T0 + i, WTZR, None, (0.0, 0.0, 0.0), None) for i in range(120)]
    script += [(T0 + i, WTZR, one, (0.0, 0.0, 0.0), H_WTZR) for i in range(120, 160)]
    script += [(T0 + i, None, None, None, None) for i in range(160, 175)]
    script += [(T0 + i, WTZR, None, (0.0, 0.0, 0.0), None) for i in range(175, 200)]
    pairs = _side_by_side(L, ephall, ceph, nav_kf.KFConfig(), script)
    _compare(pairs)
    q = [op.quality for op, _ in pairs]
    assert nav_kf.COAST in q and q[-1] == nav_kf.FIX


@pytest.mark.parametrize("model, speed", [(nav_kf.WALKING, 1.5), (nav_kf.VEHICLE, 20.0)])
def test_moving_filters_match_the_reference(L, ephall, ceph, model, speed):
    lat, lon, _ = pvt.ecef_to_geodetic(WTZR)
    vel = pvt.enu_matrix(lat, lon)[0] * speed
    script = [(T0 + i, WTZR + vel * i, None, tuple(vel), None) for i in range(90)]
    _compare(_side_by_side(L, ephall, ceph, nav_kf.KFConfig(model=model), script))


def test_restarts_match_the_reference(L, ephall, ceph):
    """A still antenna moved 1 km (refusals, restart), then a static filter on a 20 m/s receiver."""
    moved = WTZR + np.array([800.0, -600.0, 300.0])
    lat, lon, _ = pvt.ecef_to_geodetic(WTZR)
    vel = pvt.enu_matrix(lat, lon)[0] * 20.0
    script = [(T0 + i, WTZR, None, (0.0, 0.0, 0.0), None) for i in range(40)]
    script += [(T0 + i, moved, None, (0.0, 0.0, 0.0), None) for i in range(40, 70)]
    script += [(T0 + i, moved + vel * (i - 70), None, tuple(vel), None) for i in range(70, 110)]
    pairs = _side_by_side(L, ephall, ceph, nav_kf.KFConfig(restart_reject_epochs=5), script)
    _compare(pairs)
    assert sum(1 for op, _ in pairs if op.restarted) >= 2


def test_bias_state_capacity_matches_the_reference(L, ephall, ceph):
    script = [(T0 + i, WTZR, None, (0.0, 0.0, 0.0), None) for i in range(30)]
    script += [(T0 + i, None, None, None, None) for i in range(30, 40)]
    script += [(T0 + i, WTZR, None, (0.0, 0.0, 0.0), None) for i in range(40, 50)]
    _compare(_side_by_side(L, ephall, ceph, nav_kf.KFConfig(max_bias_states=4, bias_keep_s=5.0), script))
