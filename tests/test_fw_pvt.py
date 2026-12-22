"""firmware/lib/nav/ephemeris.c and pvt.c against glonass/ephemeris.py and glonass/pvt.py.

Run:  .venv/Scripts/python -m pytest -q -o addopts="" tests/test_fw_pvt.py
Real broadcast ephemerides (tests/data, IGS BRDC 2026-09-20) and the reference vectors
tests/data/pvt_vectors.json.  Seeded RNGs only.
"""
from __future__ import annotations

import ctypes as C
import datetime as dt
import json
import math
import sys
from pathlib import Path

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "firmware" / "host_tests"))
sys.path.insert(0, str(REPO))

import fwnav as F  # noqa: E402
from glonass import ephemeris as ep  # noqa: E402
from glonass import pvt  # noqa: E402
from glonass.constants import C as C_LIGHT  # noqa: E402
from glonass.rinex_nav import read_glonass_nav  # noqa: E402

DATA = REPO / "tests" / "data"


@pytest.fixture(scope="module")
def L(mingw_gcc):  # skips without the mingw-w64 gcc (conftest.py)
    return F.lib()


@pytest.fixture(scope="module")
def eph4():
    return read_glonass_nav(DATA / "glonass_brdc_2026263_trim.rnx")[1]


@pytest.fixture(scope="module")
def ephall():
    return read_glonass_nav(DATA / "glonass_brdc_2026263_1815_all.rnx")[1]


@pytest.fixture(scope="module")
def vectors():
    return json.loads((DATA / "pvt_vectors.json").read_text(encoding="ascii"))


# --------------------------------------------------------------------------
# ephemeris
# --------------------------------------------------------------------------
class TestEphemeris:
    def test_sat_state_matches_reference_over_fixture(self, L, eph4):
        """Every record, offsets across the +/-15 min validity and beyond: < 1 mm / 1e-9 s asked,
        achieved bit-exact (same operation order)."""
        worst_p = worst_v = worst_c = 0.0
        for e in eph4:
            g = F.eph_from_py(e)
            for off in (-900.0, -600.0, -0.5, 0.0, 12.3456789, 300.0, 899.99, 900.0, 1800.0):
                t = (e.tb_s + off) % 86400.0
                pos, vel, clk = F.sat_state(g, t)
                p2, v2, c2 = ep.sat_state(e, t)
                worst_p = max(worst_p, float(np.max(np.abs(np.array(pos) - p2))))
                worst_v = max(worst_v, float(np.max(np.abs(np.array(vel) - v2))))
                worst_c = max(worst_c, abs(clk - c2))
        print(f"\nsat_state vs python: pos {worst_p:.2e} m, vel {worst_v:.2e} m/s, clock {worst_c:.2e} s")
        assert worst_p < 1e-3 and worst_v < 1e-6 and worst_c < 1e-9
        assert worst_p < 1e-6  # in practice identical arithmetic

    def test_midnight_wrap_and_clock(self, L, eph4):
        e = [x for x in eph4 if x.tb_s == 85500.0][0]  # 23:45 MT
        g = F.eph_from_py(e)
        for t in (85500.0 + 899.0, 0.02, 599.0):  # crosses 86400
            pos, vel, clk = F.sat_state(g, t)
            p2, v2, c2 = ep.sat_state(e, t)
            assert np.allclose(pos, p2, rtol=0, atol=1e-6) and clk == c2
            assert L.glo_clock_bias(g, t) == ep.clock_bias(e, t)
        for d in (-1.0, 0.0, 43199.0, 43200.0, 86399.0, 90000.0, -50000.0):
            assert L.glo_wrap_day_delta(d) == ep.wrap_day_delta(d)

    def test_step_size_sensitivity(self, L, eph4):
        e = eph4[5]
        g = F.eph_from_py(e)
        p60 = np.array(F.sat_state(g, e.tb_s + 900, 60.0)[0])
        p5 = np.array(F.sat_state(g, e.tb_s + 900, 5.0)[0])
        p300 = np.array(F.sat_state(g, e.tb_s + 900, 300.0)[0])
        print(f"\nRK4 step 60 vs 5 s: {np.linalg.norm(p60 - p5):.2e} m; 300 vs 5 s: {np.linalg.norm(p300 - p5):.2e} m")
        assert np.linalg.norm(p60 - p5) < 1e-3 and np.linalg.norm(p300 - p5) < 1.0  # ICD PDF p.56: 1..5 min equivalent at its m-level accuracy

    def test_incremental_propagation(self, L, eph4):
        """1 Hz fix loop: one small RK4 step per epoch instead of ~15 from tb; report the drift
        against the direct integration."""
        e = eph4[9]
        g = F.eph_from_py(e)
        prop = F.GloProp()
        L.glo_prop_reset(prop)
        pos, vel, clk = (C.c_double * 3)(), (C.c_double * 3)(), C.c_double()
        worst = 0.0
        t0 = e.tb_s - 600.0
        for i in range(0, 1201):  # 20 minutes of 1 Hz epochs
            t = t0 + i
            L.glo_sat_state_incremental(prop, g, t, 60.0, 5.0, pos, vel, C.byref(clk))
            if i % 97 == 0 or i == 1200:
                p_ref, v_ref, c_ref = F.sat_state(g, t)
                worst = max(worst, float(np.linalg.norm(np.array(list(pos)) - p_ref)))
                assert clk.value == c_ref
        print(f"\nincremental vs direct after 20 min of 1 s steps: {worst:.2e} m")
        assert worst < 2e-3
        # a gap beyond max_gap_s or a new ephemeris re-integrates from tb
        L.glo_sat_state_incremental(prop, g, t0 + 5000.0, 60.0, 5.0, pos, vel, C.byref(clk))
        assert np.allclose(list(pos), F.sat_state(g, t0 + 5000.0)[0], rtol=0, atol=1e-9)
        g2 = F.eph_from_py(eph4[10])
        L.glo_sat_state_incremental(prop, g2, eph4[10].tb_s + 1.0, 60.0, 5.0, pos, vel, C.byref(clk))
        assert prop.slot == g2.slot and prop.tb_s == g2.tb_s
        assert np.allclose(list(pos), F.sat_state(g2, eph4[10].tb_s + 1.0)[0], rtol=0, atol=1e-9)

    def test_calendar_helpers(self, L):
        for y, m, d in [(1996, 1, 1), (2002, 8, 27), (2026, 9, 20), (2100, 3, 1), (2099, 12, 31), (2120, 12, 31)]:
            day = L.glo_ymd_to_day(y, m, d)
            assert day == (dt.date(y, m, d) - dt.date(1996, 1, 1)).days
            yy, mm, dd = C.c_int(), C.c_int(), C.c_int()
            L.glo_day_to_ymd(day, C.byref(yy), C.byref(mm), C.byref(dd))
            assert (yy.value, mm.value, dd.value) == (y, m, d)
            if y < 2120:
                nt, n4 = ep.date_to_nt_n4(dt.date(y, m, d))
                assert L.glo_nt_n4_to_day(nt, n4) == day
                cnt, cn4 = C.c_int(), C.c_int()
                L.glo_day_to_nt_n4(day, C.byref(cnt), C.byref(cn4))
                assert (cnt.value, cn4.value) == (nt, n4)
        ex = ep.nt_n4_to_date(839, 2)  # ICD worked example: N_T = 839, N_4 = 2 -> 2002
        assert ex.year == 2002 and L.glo_nt_n4_to_day(839, 2) == (ex - dt.date(1996, 1, 1)).days
        assert L.glo_nt_n4_to_day(0, 2) == -1 and L.glo_nt_n4_to_day(5, 32) == -1
        # GLONASS -> UTC with the 3 h offset and day roll-over
        ud, us = C.c_int32(), C.c_double()
        L.glo_glonass_to_utc(100, 3600.0, -2.79e-9, C.byref(ud), C.byref(us))
        assert ud.value == 99 and abs(us.value - (86400.0 - 7200.0 - 2.79e-9)) < 1e-12
        L.glo_glonass_to_utc(-1, 50000.0, 0.0, C.byref(ud), C.byref(us))
        assert ud.value == -1 and us.value == 50000.0 - 10800.0


# --------------------------------------------------------------------------
# PVT reference vectors (tests/data/pvt_vectors.json)
# --------------------------------------------------------------------------
def _solve_case(case):
    ephs = [pvt.ephemeris_from_json(e) for e in case["ephemerides"]]
    obs = [pvt.observation_from_json(o) for o in case["observations"]]
    cfg = pvt.config_from_json(case["config"])
    date = dt.date.fromisoformat(case["date"]) if case["date"] else None
    sol = F.solve([F.obs_from_py(o) for o in obs], [F.eph_from_py(e) for e in ephs], case["receiver_time_s"],
                  F.day_from_date(date), F.config_from_py(cfg))
    return sol, ephs, obs, cfg, date


class TestPVT:
    def test_reference_vectors(self, L, vectors):
        assert len(vectors["cases"]) >= 7
        for case in vectors["cases"]:
            sol, ephs, obs, cfg, date = _solve_case(case)
            exp = case["expected"]
            assert sol.status == exp["status"], case["name"]
            if exp["status"] != 0:
                assert not sol.solution_valid or exp["status"] in (2, 5, 6)
                continue
            assert np.allclose(list(sol.ecef_m), exp["ecef_m"], rtol=0, atol=1e-2), case["name"]
            assert np.allclose(list(sol.ecef_m), exp["ecef_m"], rtol=0, atol=1e-6)  # in practice 1e-8
            assert sol.clock_bias_s == pytest.approx(exp["clock_bias_s"], abs=1e-14)
            assert sol.iterations == exp["iterations"] and sol.n_used == exp["n_used"]
            assert sol.lat_deg == pytest.approx(exp["lat_deg"], abs=1e-11)
            assert sol.lon_deg == pytest.approx(exp["lon_deg"], abs=1e-11)
            for k in ("height_m", "pdop", "hdop", "vdop", "tdop", "gdop", "time_s"):
                assert getattr(sol, k) == pytest.approx(exp[k], abs=1e-6), (case["name"], k)
            sats = {sol.sats[i].slot: sol.sats[i] for i in range(sol.n_sats)}
            for s, v in exp["residuals_m"].items():
                assert sats[int(s)].used and sats[int(s)].residual_m == pytest.approx(v, abs=1e-6)
            excl = {str(sats[s].slot): {1: "no ephemeris", 2: "unhealthy", 3: "below elevation mask", 4: "ephemeris age",
                                              5: "residual"}[sats[s].excluded]
                    for s in sats if sats[s].excluded}
            assert excl == exp["excluded"]
            for s, info in exp["sats"].items():
                si = sats[int(s)]
                assert bool(si.used) == info["used"]
                if info["used"]:
                    assert si.elevation_deg == pytest.approx(info["elevation_deg"], abs=1e-8)
                    assert si.azimuth_deg == pytest.approx(info["azimuth_deg"], abs=1e-8)
                    assert si.sagnac_m == pytest.approx(info["sagnac_m"], abs=1e-6)
                    assert si.tropo_m == pytest.approx(info["tropo_m"], abs=1e-9)
                    assert si.sat_clock_s == pytest.approx(info["sat_clock_s"], abs=1e-15)
                    assert si.transmit_time_s == pytest.approx(info["transmit_time_s"], abs=1e-9)
                    assert np.allclose(list(si.sat_pos_m), info["sat_pos_m"], rtol=0, atol=1e-6)
            if exp["velocity_mps"] is not None:
                assert sol.has_velocity
                assert np.allclose(list(sol.velocity_mps), exp["velocity_mps"], rtol=0, atol=1e-7)
                assert sol.clock_drift == pytest.approx(exp["clock_drift"], abs=1e-15)
            if exp["sigma0_m"] is not None:
                assert sol.has_sigma0 and sol.sigma0_m == pytest.approx(exp["sigma0_m"], abs=1e-6)
            if case["truth"].get("ecef_m"):
                assert np.linalg.norm(np.array(list(sol.ecef_m)) - case["truth"]["ecef_m"]) < 25.0

    def test_error_paths(self, L, vectors, ephall):
        base = [c for c in vectors["cases"] if c["name"] == "wtzr_allsat_noisy_moving"][0]
        ephs = [F.eph_from_py(pvt.ephemeris_from_json(e)) for e in base["ephemerides"]]
        obs = [F.obs_from_py(pvt.observation_from_json(o)) for o in base["observations"]]
        cfg = F.config_from_py(pvt.config_from_json(base["config"]))
        day = F.day_from_date(dt.date.fromisoformat(base["date"]))
        t = base["receiver_time_s"]
        # duplicate slot
        assert F.solve(obs + [obs[0]], ephs, t, day, cfg).status == 7
        # k mismatch
        o = F.PvtObs.from_buffer_copy(obs[1])
        o.k = (o.k + 1) if o.k < 6 else -7
        assert F.solve([o] + obs[2:], ephs, t, day, cfg).status == 7
        # neither / both of pseudorange and transmit time
        o = F.PvtObs.from_buffer_copy(obs[1])
        o.has_transmit_time = 1
        assert F.solve([o] + obs[2:], ephs, t, day, cfg).status == 7
        # no ephemeris for most -> too few
        assert F.solve(obs, ephs[:3], t, day, cfg).status == 1
        s = F.solve(obs, ephs[:3], t, day, cfg)
        assert sum(1 for i in range(s.n_sats) if s.sats[i].excluded == 1) == len(obs) - 3
        # receiver time off by an hour -> ephemeris age
        assert F.solve(obs, ephs, t + 3600.0, day, cfg).status == 4
        # tight PDOP limit -> singular geometry, solution still reported
        c2 = F.PvtConfig.from_buffer_copy(cfg)
        c2.max_pdop = 0.5
        s = F.solve(obs, ephs, t, day, c2)
        assert s.status == 2 and s.solution_valid and s.pdop > 0.5
        # implausible height
        c3 = F.PvtConfig.from_buffer_copy(cfg)
        c3.height_max_m = 100.0
        assert F.solve(obs, ephs, t, day, c3).status == 6
        # no convergence in one iteration
        c4 = F.PvtConfig.from_buffer_copy(cfg)
        c4.max_iter = 1
        assert F.solve(obs, ephs, t, day, c4).status == 3
        # everything below a 90 deg mask -> too few above mask
        c5 = F.PvtConfig.from_buffer_copy(cfg)
        c5.elevation_mask_deg = 89.0
        assert F.solve(obs, ephs, t, day, c5).status == 1

    def test_unhealthy_and_use_unhealthy(self, L, ephall):
        t = 77100.0
        site = pvt.geodetic_to_ecef(math.radians(49.1442), math.radians(12.8789), 666.0)
        epoch = pvt.synthesize_observations(ephall, site, t, use_unhealthy=True, doppler=False)
        ephs = {e.slot: e for e in (pvt.select_ephemeris(ephall, s, t) for s in {e.slot for e in ephall})}
        unhealthy = [s for s, e in ephs.items() if not e.healthy()]
        assert unhealthy  # R26/R27 in this snapshot
        cfg = pvt.PVTConfig()
        sol_py = pvt.solve_pvt(epoch.observations, ephs, epoch.receiver_time_s, config=cfg)
        sol_c = F.solve([F.obs_from_py(o) for o in epoch.observations], [F.eph_from_py(e) for e in ephs.values()],
                        epoch.receiver_time_s, -1, F.config_from_py(cfg))
        assert sol_c.status == 0
        assert np.allclose(list(sol_c.ecef_m), sol_py.ecef_m, rtol=0, atol=1e-6)
        excl = {sol_c.sats[i].slot: sol_c.sats[i].excluded for i in range(sol_c.n_sats) if sol_c.sats[i].excluded}
        assert all(excl.get(s) == 2 for s in unhealthy if s in {o.slot for o in epoch.observations})
        assert np.linalg.norm(np.array(list(sol_c.ecef_m)) - site) < 1e-3

    def test_height_aided_matches_reference(self, L, ephall):
        """Height aiding (the "2D" fix): 3 satellites, and 4 on one side of the sky (PDOP > 50 in 3D, as
        behind a building), solve with the height held -- C and glonass/pvt.py agree; the true height
        gives the true position, a 100 m height error moves it by about that much, not kilometres."""
        t = 77100.0
        h = 666.0
        site = pvt.geodetic_to_ecef(math.radians(49.1442), math.radians(12.8789), h)
        epoch = pvt.synthesize_observations(ephall, site, t, elevation_mask_deg=10.0)
        ephs = {o.slot: pvt.select_ephemeris(ephall, o.slot, t) for o in epoch.observations}
        by_az = sorted(epoch.observations, key=lambda o: epoch.truth[o.slot]["az_deg"])

        def both(o_list, cfg):
            sc = F.solve([F.obs_from_py(o) for o in o_list], [F.eph_from_py(ephs[o.slot]) for o in o_list],
                         epoch.receiver_time_s, -1, F.config_from_py(cfg))
            try:
                return sc, pvt.solve_pvt(o_list, ephs, epoch.receiver_time_s, config=cfg)
            except pvt.PVTError as e:
                return sc, e

        # the narrowest 4-satellite azimuth wedge
        wedge = min((by_az[i:i + 4] for i in range(len(by_az) - 3)),
                    key=lambda q: epoch.truth[q[-1].slot]["az_deg"] - epoch.truth[q[0].slot]["az_deg"])
        for o_list in (by_az[:3], by_az[2:5], wedge, list(epoch.observations)):
            for h_hold in (h, h + 100.0):
                cfg = pvt.PVTConfig(height_aid_m=h_hold)
                sc, sp = both(o_list, cfg)
                assert sc.status == 0 and isinstance(sp, pvt.PVTSolution), (o_list, sp)
                assert sc.height_aided == 1 and sp.height_aided
                assert np.allclose(list(sc.ecef_m), sp.ecef_m, rtol=0, atol=1e-6)
                assert sc.iterations == sp.iterations and sc.n_used == sp.n_used == len(o_list)
                assert abs(sc.pdop - sp.pdop) < 1e-9
                if len(o_list) == 3:  # exactly determined: the height is the held one
                    assert abs(sc.height_m - h_hold) < 1e-3
                err = np.linalg.norm(np.array(list(sc.ecef_m)) - site)
                assert err < 1e-3 if h_hold == h else err < 400.0
        # 3 satellites without aiding: too few (both)
        sc, sp = both(by_az[:3], pvt.PVTConfig())
        assert sc.status == 1 and isinstance(sp, pvt.PVTError) and sp.code == 1
        # 2 satellites with aiding: still too few
        sc, sp = both(by_az[:2], pvt.PVTConfig(height_aid_m=h))
        assert sc.status == 1 and isinstance(sp, pvt.PVTError) and sp.code == 1

    def test_fault_exclusion_matches_reference(self, L, ephall):
        """A stale ephemeris drops that satellite, one bad pseudorange among >= 6 is excluded
        (largest weighted residual) -- C and glonass/pvt.py agree on the result and on the failures."""
        import dataclasses

        t = 77100.0
        site = pvt.geodetic_to_ecef(math.radians(49.1442), math.radians(12.8789), 666.0)
        epoch = pvt.synthesize_observations(ephall, site, t)
        ephs = {o.slot: pvt.select_ephemeris(ephall, o.slot, t) for o in epoch.observations}
        obs = list(epoch.observations)
        cfg = pvt.PVTConfig()

        def both(o_list, table):
            sc = F.solve([F.obs_from_py(o) for o in o_list], [F.eph_from_py(e) for e in table.values()],
                         epoch.receiver_time_s, -1, F.config_from_py(cfg))
            try:
                sp = pvt.solve_pvt(o_list, table, epoch.receiver_time_s, config=cfg)
            except pvt.PVTError as e:
                return sc, e
            return sc, sp

        def excl_of(sc):
            return {sc.sats[i].slot: sc.sats[i].excluded for i in range(sc.n_sats) if sc.sats[i].excluded}

        # one stale record: dropped (code 4), the rest fix exactly as the reference
        s0 = obs[1].slot
        stale = dict(ephs)
        stale[s0] = stale[s0].with_(tb_s=stale[s0].tb_s - 3600.0)
        sc, sp = both(obs, stale)
        assert sc.status == 0 and isinstance(sp, pvt.PVTSolution)
        assert excl_of(sc)[s0] == 4 and sp.excluded[s0] == "ephemeris age"
        assert np.allclose(list(sc.ecef_m), sp.ecef_m, rtol=0, atol=1e-6)
        assert sc.iterations == sp.iterations and sc.n_used == sp.n_used
        assert np.linalg.norm(np.array(list(sc.ecef_m)) - site) < 1e-3

        # one 3 km pseudorange fault (each satellite in turn): excluded (code 5), same fix as the reference
        n_ok = 0
        for i, o in enumerate(obs):
            bad = obs[:i] + [dataclasses.replace(o, pseudorange_m=o.pseudorange_m + 3000.0)] + obs[i + 1:]
            sc, sp = both(bad, ephs)
            assert sc.status == 0 and isinstance(sp, pvt.PVTSolution), o.slot
            ce, pe = excl_of(sc), sp.excluded
            assert {s: {3: "below elevation mask", 5: "residual"}[v] for s, v in ce.items()} == pe
            if pe.get(o.slot) == "residual":
                n_ok += 1
                assert sc.error_slot == 0
                assert np.allclose(list(sc.ecef_m), sp.ecef_m, rtol=0, atol=1e-6)
                assert sc.iterations == sp.iterations and sc.n_used == sp.n_used
                assert sc.sigma0_m == pytest.approx(sp.sigma0_m, abs=1e-6)
                assert np.allclose(list(sc.velocity_mps), sp.velocity_mps, rtol=0, atol=1e-7)
                assert np.linalg.norm(np.array(list(sc.ecef_m)) - site) < 1e-3
        assert n_ok == len([o for o in obs if o.slot != 12])  # every used one (R12 is below the mask)

        # two faults: no exclusion hides them -> RESIDUALS in both, the first error's slot
        two = ([dataclasses.replace(obs[0], pseudorange_m=obs[0].pseudorange_m + 3000.0)] + obs[1:3] +
               [dataclasses.replace(obs[3], pseudorange_m=obs[3].pseudorange_m - 2500.0)] + obs[4:])
        sc, sp = both(two, ephs)
        assert sc.status == 5 and isinstance(sp, pvt.PVTError) and sp.code == 5
        assert sc.error_slot == sp.details["slot"]

        # 4 satellites with one stale: EPHEMERIS_AGE naming it
        four = obs[:4]
        sc, sp = both(four, {o.slot: stale[o.slot] for o in four})
        assert sc.status == 4 and sp.code == 4 and sc.error_slot == sp.details["slot"] == s0
        assert sc.error_value == pytest.approx(sp.details["age_s"], abs=1e-9)

        # 5 used satellites with one fault: no exclusion (cannot be identified) -> RESIDUALS
        used = [o for o in obs if o.slot != 12][:5]
        five = [dataclasses.replace(used[0], pseudorange_m=used[0].pseudorange_m + 3000.0)] + used[1:]
        sc, sp = both(five, ephs)
        assert sc.status == 5 and sp.code == 5 and sc.error_slot == sp.details["slot"]

    @staticmethod
    def _wtzr_epoch(ephall):
        t = 77100.0
        site = pvt.geodetic_to_ecef(math.radians(49.1442), math.radians(12.8789), 666.0)
        epoch = pvt.synthesize_observations(ephall, site, t)
        ephs = {o.slot: pvt.select_ephemeris(ephall, o.slot, t) for o in epoch.observations}
        return site, epoch, ephs

    @staticmethod
    def _both(o_list, ephs, t_rx, cfg):
        sc = F.solve([F.obs_from_py(o) for o in o_list], [F.eph_from_py(ephs[o.slot]) for o in o_list],
                     t_rx, -1, F.config_from_py(cfg))
        try:
            return sc, pvt.solve_pvt(o_list, ephs, t_rx, config=cfg)
        except pvt.PVTError as e:
            return sc, e

    def test_fde_identifies_by_leverage_and_refuses_when_ambiguous(self, L, ephall):
        """Six satellites of the test epoch, one pseudorange fault.  The plain rule (largest
        weighted residual: raim_scale 0) excludes a healthy satellite and reports the fix 230 m to
        1.9 km off; the satellite whose exclusion best restores consistency (w v^2 / (1 - h)) is the faulty
        one, and where two exclusions restore it equally well and disagree the epoch is refused.  A 563 m
        error under the 100 m residual test is caught by the chi-square test.  C == glonass/pvt.py."""
        import dataclasses

        site, epoch, ephs = self._wtzr_epoch(ephall)
        by_slot = {o.slot: o for o in epoch.observations}
        cases = [  # (six slots, faulty slot, PR error m, old rule: excluded slot or None, new: excluded or "refuse")
            ((1, 2, 8, 10, 19, 20), 1, 300.0, 8, 1),
            ((1, 2, 9, 11, 19, 20), 20, 300.0, 9, 20),
            ((1, 2, 10, 11, 19, 21), 19, 1000.0, 2, 19),
            ((1, 2, 8, 9, 10, 11), 2, 300.0, 9, "refuse"),
            ((1, 2, 8, 9, 10, 11), 10, 300.0, 9, "refuse"),
            ((1, 2, 8, 9, 10, 19), 10, 300.0, None, "refuse"),
        ]
        for slots, bad, mag, old_excl, new_excl in cases:
            obs = [dataclasses.replace(by_slot[s], pseudorange_m=by_slot[s].pseudorange_m + (mag if s == bad else 0.0))
                   for s in slots]
            for cfg, want in ((pvt.PVTConfig(raim_scale=0.0), old_excl), (pvt.PVTConfig(), new_excl)):
                sc, sp = self._both(obs, ephs, epoch.receiver_time_s, cfg)
                excl_c = [sc.sats[i].slot for i in range(sc.n_sats) if sc.sats[i].excluded == 5]
                if want == "refuse":
                    assert sc.status == 5 and isinstance(sp, pvt.PVTError) and sp.code == 5, (slots, sp)
                    assert sc.error_slot == sp.details["slot"]
                    continue
                assert sc.status == 0 and isinstance(sp, pvt.PVTSolution), (slots, cfg.raim_scale, sp)
                excl_p = [k for k, v in sp.excluded.items() if v == "residual"]
                assert excl_c == excl_p == ([] if want is None else [want]), (slots, cfg.raim_scale, excl_c, excl_p)
                assert np.allclose(list(sc.ecef_m), sp.ecef_m, rtol=0, atol=1e-6)
                err = np.linalg.norm(sp.ecef_m - site)
                assert err < 1e-3 if want == bad else err > 200.0, (slots, cfg.raim_scale, err)

    def test_velocity_fault_detection_and_exclusion(self, L, ephall):
        """A 40 m/s range-rate fault (a satellite clock running off, a carrier lock on the wrong line):
        excluded by the velocity test among the 9 used satellites -- position and velocity then exact --
        and refused with 5 (one redundancy: detection only).  With raim_scale 0 the old solver reported the
        velocity ~10-40 m/s off.  C == glonass/pvt.py."""
        import dataclasses
        from glonass.constants import channel_frequency

        site, epoch, ephs = self._wtzr_epoch(ephall)
        full = pvt.solve_pvt(epoch.observations, ephs, epoch.receiver_time_s)
        used = [o for o in epoch.observations if full.sats[o.slot].used]
        for o_list in (used, used[:5]):
            for bad in (o_list[0].slot, o_list[2].slot):
                obs = [dataclasses.replace(o, doppler_hz=o.doppler_hz - 40.0 * channel_frequency(o.k) / C_LIGHT)
                       if o.slot == bad else o for o in o_list]
                sc, sp = self._both(obs, ephs, epoch.receiver_time_s, pvt.PVTConfig())
                if len(o_list) == 5:
                    assert sc.status == 5 and isinstance(sp, pvt.PVTError) and sp.code == 5
                    assert sp.details["domain"] == "velocity" and sc.error_slot == sp.details["slot"]
                    assert sc.error_value == pytest.approx(abs(sp.details["solution"].sats[sp.details["slot"]]
                                                               .range_rate_residual_mps), abs=1e-6)
                else:
                    assert sc.status == 0 and isinstance(sp, pvt.PVTSolution), sp
                    assert sp.excluded.get(bad) == "residual" and sc.sats[[o.slot for o in obs].index(bad)].excluded == 5
                    assert np.allclose(list(sc.velocity_mps), sp.velocity_mps, rtol=0, atol=1e-7)
                    assert np.linalg.norm(sp.velocity_mps) < 0.01 and np.linalg.norm(sp.ecef_m - site) < 1e-3
                sc0, sp0 = self._both(obs, ephs, epoch.receiver_time_s, pvt.PVTConfig(raim_scale=0.0))
                assert sc0.status == 0 and np.linalg.norm(sp0.velocity_mps) > 5.0

    def test_height_aided_velocity_holds_the_vertical(self, L, ephall):
        """A height-aided fix holds the vertical velocity too (without it a static antenna with 4 satellites on one
        side of the sky reported 486 m/s at the 99th percentile): the narrowest
        4-satellite wedge with 0.05 Hz Doppler noise gives a static velocity to centimetres per second, and
        the redundancy the vertical row adds lets the velocity test refuse a 40 m/s fault.  C == pvt.py."""
        import dataclasses
        from glonass.constants import channel_frequency

        t = 77100.0
        site = pvt.geodetic_to_ecef(math.radians(49.1442), math.radians(12.8789), 666.0)
        epoch = pvt.synthesize_observations(ephall, site, t, elevation_mask_deg=10.0)
        ephs = {o.slot: pvt.select_ephemeris(ephall, o.slot, t) for o in epoch.observations}
        by_az = sorted(epoch.observations, key=lambda o: epoch.truth[o.slot]["az_deg"])
        wedge = min((by_az[i:i + 4] for i in range(len(by_az) - 3)),
                    key=lambda q: epoch.truth[q[-1].slot]["az_deg"] - epoch.truth[q[0].slot]["az_deg"])
        rng = np.random.default_rng(31)
        noisy = [dataclasses.replace(o, doppler_hz=o.doppler_hz + float(rng.normal(0.0, 0.05))) for o in wedge]
        cfg = pvt.PVTConfig(height_aid_m=666.0)
        sc, sp = self._both(noisy, ephs, epoch.receiver_time_s, cfg)
        assert sc.status == 0 and isinstance(sp, pvt.PVTSolution) and sc.has_velocity
        assert np.allclose(list(sc.velocity_mps), sp.velocity_mps, rtol=0, atol=1e-7)
        assert np.linalg.norm(sp.velocity_mps) < 0.1, sp.velocity_mps
        sc0, sp0 = self._both(noisy, ephs, epoch.receiver_time_s, dataclasses.replace(cfg, height_aid_vsigma_mps=0.0))
        assert np.linalg.norm(sp0.velocity_mps) > 5 * np.linalg.norm(sp.velocity_mps)  # the 4 satellites alone
        bad = [dataclasses.replace(o, doppler_hz=o.doppler_hz - 40.0 * channel_frequency(o.k) / C_LIGHT)
               if o.slot == wedge[1].slot else o for o in noisy]
        sc, sp = self._both(bad, ephs, epoch.receiver_time_s, cfg)
        assert sc.status == 5 and isinstance(sp, pvt.PVTError) and sp.details["domain"] == "velocity"

    def test_position_ambiguity_resolved_by_the_range_rates(self, L, ephall):
        """A satellite clock running off moves code and carrier together (fault matrix pr_ramp): where the
        position test cannot tell which of two satellites carries the pseudorange error, the range rates
        can -- the Doppler error does not spread the same way.  C == glonass/pvt.py."""
        import dataclasses
        from glonass.constants import channel_frequency

        site, epoch, ephs = self._wtzr_epoch(ephall)
        by_slot = {o.slot: o for o in epoch.observations}
        slots, bad = (1, 2, 8, 9, 10, 11), 10  # the 300 m PR fault on slot 10 alone is refused (above)
        obs = [dataclasses.replace(by_slot[s], pseudorange_m=by_slot[s].pseudorange_m + 300.0,
                                   doppler_hz=by_slot[s].doppler_hz - 40.0 * channel_frequency(by_slot[s].k) / C_LIGHT)
               if s == bad else by_slot[s] for s in slots]
        sc, sp = self._both(obs, ephs, epoch.receiver_time_s, pvt.PVTConfig())
        assert sc.status == 0 and isinstance(sp, pvt.PVTSolution), sp
        assert sp.excluded.get(bad) == "residual"
        assert np.allclose(list(sc.ecef_m), sp.ecef_m, rtol=0, atol=1e-6)
        assert np.linalg.norm(sp.ecef_m - site) < 1e-3

    def test_warm_start_reduces_iterations(self, L, vectors):
        case = [c for c in vectors["cases"] if c["name"] == "wtzr_transmit_time_ifb"][0]
        sol, ephs, obs, cfg, date = _solve_case(case)
        cfg2 = pvt.PVTConfig(**{**cfg.__dict__, "x0": list(sol.ecef_m)})
        sol2 = F.solve([F.obs_from_py(o) for o in obs], [F.eph_from_py(e) for e in ephs], case["receiver_time_s"],
                       F.day_from_date(date), F.config_from_py(cfg2))
        assert sol2.status == 0 and sol2.iterations < sol.iterations
        assert np.allclose(list(sol2.ecef_m), list(sol.ecef_m), rtol=0, atol=1e-3)
        print(f"\niterations cold {sol.iterations} -> warm {sol2.iterations}")

    def test_skip_coarse_warm_start(self, L, vectors):
        """Firmware extension: with x0 = last fix and skip_coarse the fine phase starts from x0 and
        converges in 2 iterations (the reference "coarse from x0, then fine" costs 5, because the
        coarse phase, without troposphere and weights, first moves x away from the fix).  Without
        x0 the flag changes nothing."""
        case = [c for c in vectors["cases"] if c["name"] == "wtzr_transmit_time_ifb"][0]
        sol, ephs, obs, cfg, date = _solve_case(case)
        args = ([F.obs_from_py(o) for o in obs], [F.eph_from_py(e) for e in ephs], case["receiver_time_s"],
                F.day_from_date(date))
        c_warm = F.config_from_py(pvt.PVTConfig(**{**cfg.__dict__, "x0": list(sol.ecef_m)}))
        warm = F.solve(*args, c_warm)
        c_skip = F.PvtConfig.from_buffer_copy(c_warm)
        c_skip.skip_coarse = 1
        skip = F.solve(*args, c_skip)
        assert skip.status == 0 and skip.iterations <= 3 < warm.iterations
        assert np.allclose(list(skip.ecef_m), list(sol.ecef_m), rtol=0, atol=1e-3)
        assert skip.n_used == sol.n_used and abs(skip.pdop - sol.pdop) < 1e-9
        c_nox0 = F.config_from_py(cfg)
        c_nox0.skip_coarse = 1
        same = F.solve(*args, c_nox0)
        assert same.iterations == sol.iterations and list(same.ecef_m) == list(sol.ecef_m)
        print(f"\niterations cold {sol.iterations}, warm coarse+fine {warm.iterations}, warm skip_coarse {skip.iterations}")

    def test_warm_tolerance_and_reuse_last_eval(self, L, vectors):
        """Firmware extension used by fix.c for warm fixes (with the code executed from the SPI flash a full
        warm fix took over a second of wall time, too long for 1 Hz): tol_m 1 cm and reuse_last_eval (no extra final
        evaluation; residuals / DOPs from the converged iteration at x - dx) give the same fix within
        1 cm and the same DOPs / satellites used within the |dx| < 1 cm linearisation change."""
        case = [c for c in vectors["cases"] if c["name"] == "wtzr_transmit_time_ifb"][0]
        sol, ephs, obs, cfg, date = _solve_case(case)
        args = ([F.obs_from_py(o) for o in obs], [F.eph_from_py(e) for e in ephs], case["receiver_time_s"],
                F.day_from_date(date))
        ref = F.config_from_py(pvt.PVTConfig(**{**cfg.__dict__, "x0": list(sol.ecef_m)}))
        ref.skip_coarse = 1
        base = F.solve(*args, ref)
        fast = F.PvtConfig.from_buffer_copy(ref)
        fast.tol_m = 1e-2
        fast.reuse_last_eval = 1
        got = F.solve(*args, fast)
        assert base.status == 0 and got.status == 0
        assert got.iterations <= base.iterations
        assert np.linalg.norm(np.array(list(got.ecef_m)) - np.array(list(base.ecef_m))) < 0.01
        assert abs(got.clock_bias_s - base.clock_bias_s) * 299792458.0 < 0.01
        assert got.n_used == base.n_used and abs(got.pdop - base.pdop) < 1e-6
        assert abs(got.lat_deg - base.lat_deg) < 1e-7 and abs(got.height_m - base.height_m) < 0.01
        print(f"\nwarm skip_coarse iterations {base.iterations} (+1 final evaluation) -> {got.iterations} (reused)")

    def test_solve_prop_incremental_matches_direct(self, L, ephall):
        """pvt_solve_prop, the 1 Hz path: propagators primed by the previous fix, one small RK4 step
        per satellite per epoch, x0 + skip_coarse.  Six consecutive 1 s epochs against pvt_solve."""
        t0 = 77100.0
        site = pvt.geodetic_to_ecef(math.radians(49.1442), math.radians(12.8789), 666.0)
        ephs = {s: pvt.select_ephemeris(ephall, s, t0) for s in {e.slot for e in ephall}}
        day = L.glo_ymd_to_day(2026, 9, 20)
        cfg = F.PvtConfig()
        L.pvt_config_default(cfg)
        slots = None
        props = eph_c = None
        last = None
        for i in range(6):
            epoch = pvt.synthesize_observations(ephs, site, t0 + i, rx_clock_bias_s=1e-4, elevation_mask_deg=10.0)
            obs_py = sorted(epoch.observations, key=lambda o: o.slot)
            if slots is None:
                slots = [o.slot for o in obs_py]
                eph_c = [F.eph_from_py(ephs[s]) for s in slots]
                for e in eph_c:
                    e.day = day
                props = (F.GloProp * len(slots))()
                for p in props:
                    L.glo_prop_reset(p)
            obs_c = [F.obs_from_py(o) for o in obs_py if o.slot in slots]
            assert len(obs_c) == len(slots)
            direct = F.solve(obs_c, eph_c, epoch.receiver_time_s, day, cfg)
            c_i = F.PvtConfig.from_buffer_copy(cfg)
            if last is not None:
                c_i.has_x0 = 1
                c_i.skip_coarse = 1
                for j in range(3):
                    c_i.x0[j] = last.ecef_m[j]
            incr = F.solve_prop(obs_c, eph_c, props, epoch.receiver_time_s, day, c_i)
            assert incr.status == 0 and direct.status == 0
            assert math.dist(list(incr.ecef_m), list(direct.ecef_m)) < 2e-3
            assert math.dist(list(incr.ecef_m), site) < 1e-3
            assert abs(incr.clock_bias_s - direct.clock_bias_s) < 1e-11
            if last is not None:
                assert incr.iterations <= 3
            assert all(p.valid and p.slot == s for p, s in zip(props, slots))
            assert all(abs(p.t_s - (t0 + i - 1e-4 - 0.07)) < 0.03 for p in props)  # left at this epoch's transmit times
            last = incr
        print(f"\nsolve_prop: last epoch {incr.iterations} iterations, "
              f"{math.dist(list(incr.ecef_m), list(direct.ecef_m)) * 1e3:.3f} mm from pvt_solve")

    def test_geodesy_helpers(self, L):
        lat, lon, h = C.c_double(), C.c_double(), C.c_double()
        rng = np.random.default_rng(31)
        for _ in range(50):
            la, lo, hh = rng.uniform(-89, 89), rng.uniform(-180, 180), rng.uniform(-500, 9000)
            xyz = pvt.geodetic_to_ecef(math.radians(la), math.radians(lo), hh)
            L.pvt_ecef_to_geodetic((C.c_double * 3)(*xyz), 0, C.byref(lat), C.byref(lon), C.byref(h))
            pl, po, ph = pvt.ecef_to_geodetic(xyz)
            assert (lat.value, lon.value, h.value) == (pl, po, ph)
            out = (C.c_double * 3)()
            L.pvt_geodetic_to_ecef(math.radians(la), math.radians(lo), hh, 0, out)
            assert np.allclose(list(out), xyz, rtol=0, atol=1e-6)
            el = rng.uniform(0.05, 1.5)
            assert L.pvt_tropo_saastamoinen(math.radians(la), hh, el) == pvt.tropo_saastamoinen(math.radians(la), hh, el)


# --------------------------------------------------------------------------
# measurement formation: correlator snapshot -> transmit time -> observation
# --------------------------------------------------------------------------
FS = 19.2e6
TWO32 = 2.0 ** 32


def _snapshot_from_split(sec: int, frac: float, slot: int, k: int, n_meas: int, rng) -> F.PvtSnapshot:
    """Invert the pvt.h formula for a transmit time given as whole seconds + fraction (so the truth
    is exact to ~1e-16 s).  A record sits at a code-epoch crossing: EPOCH_SAMPLE g is the first
    sample after the epoch, so the replica phase there (CODE_FRAC) is below one chip-per-sample.
    Pick a recent epoch, the sample gap that lands g just after it, and the string timing that
    labels the epoch."""
    while frac < 0.0:
        frac += 1.0
        sec -= 1
    while frac >= 1.0:
        frac -= 1.0
        sec += 1
    sec %= 86400
    fcw = int(round((511e3 / FS) * (1 + rng.uniform(-3e-6, 3e-6)) * TWO32))
    rate = fcw / TWO32  # chips per sample
    k_ms = int(rng.integers(0, 4))  # an epoch within the last 4 ms
    ms_total = int(math.floor(frac * 1000.0)) - k_ms  # epoch = sec + ms_total ms (may borrow a second)
    epoch_sec, epoch_ms = sec, ms_total
    while epoch_ms < 0:
        epoch_ms += 1000
        epoch_sec -= 1
    frac_epoch = epoch_ms * 1e-3
    dt_s = (frac - frac_epoch) + (sec - epoch_sec)  # seconds from the epoch to n_meas, > 0
    gap_chips = dt_s * 511e3
    gap = int(math.floor(gap_chips / rate))  # g = n_meas - gap lies within one sample after the epoch
    frac_chips = gap_chips - gap * rate  # replica phase at g, in [0, rate)
    assert 0.0 <= frac_chips < rate
    epoch_sec %= 86400
    start = (epoch_sec // 2) * 2  # strings start on even seconds
    ms = (epoch_sec - start) * 1000 + epoch_ms
    m = F.PvtSnapshot()
    m.epoch_sample = (n_meas - gap) & 0xFFFFFFFF
    m.code_frac = int(round(frac_chips * TWO32)) & 0xFFFFFFFF
    m.code_fcw, m.ms_count = fcw, ms
    m.string_start_s = start
    m.slot, m.k, m.has_doppler, m.carr_fcw, m.cn0_dbhz = slot, k, 0, 0, 45.0
    return m


def _snapshot_from_truth(t_sv_meas: float, slot: int, k: int, n_meas: int, rng) -> F.PvtSnapshot:
    sec = int(math.floor(t_sv_meas))
    return _snapshot_from_split(sec, t_sv_meas - sec, slot, k, n_meas, rng)


class TestMeasurementFormation:
    def test_transmit_time_formula_round_trip(self, L):
        rng = np.random.default_rng(41)
        for _ in range(500):
            t_true = float(rng.uniform(0, 86400))
            n_meas = int(rng.integers(0, 2 ** 32))
            m = _snapshot_from_truth(t_true, 5, -3, n_meas, rng)
            t = L.pvt_transmit_time_s(m, n_meas)
            assert abs(t - t_true) < 5e-11  # code_frac quantisation 2^-32 chip = 4.6e-15 s; the rest is double rounding at 86400 s
        # the record can also be a few samples AFTER n_meas (negative gap)
        m = _snapshot_from_truth(1234.5678, 5, -3, 1000, rng)
        m.epoch_sample = 1003
        t_before = L.pvt_transmit_time_s(m, 1000)
        m.epoch_sample = 1000
        t_at = L.pvt_transmit_time_s(m, 1000)
        assert t_at - t_before == pytest.approx(3 * (m.code_fcw / TWO32) / 511e3, rel=1e-6)

    def test_doppler_from_fcw(self, L):
        for k in range(-7, 7):
            for fd in (-4321.0, 0.0, 1234.5):
                f_nco = k * 562500.0 + fd
                fcw = int(round(f_nco / FS * TWO32))
                fcw_s = fcw - 2 ** 32 if fcw >= 2 ** 31 else fcw
                assert L.pvt_doppler_from_fcw(fcw_s, k, FS) == pytest.approx(fd, abs=0.005)

    def test_snapshot_observations_reproduce_the_fix(self, L, ephall):
        """Synthesize an epoch as transmit times, wrap them into correlator snapshots, run the
        receiver-time anchoring and pvt_obs_from_snapshot, and solve: the fix must equal the
        pseudorange-mode solution of the same epoch."""
        rng = np.random.default_rng(42)
        t_true = 77100.0
        site = pvt.geodetic_to_ecef(math.radians(49.1442), math.radians(12.8789), 666.0)
        ephs = {s: pvt.select_ephemeris(ephall, s, t_true) for s in {e.slot for e in ephall}}
        ep_pr = pvt.synthesize_observations(ephs, site, t_true, rx_clock_bias_s=0.25e-3, doppler=False,
                                            elevation_mask_deg=5.0)
        # exact transmit times as (seconds, fraction): t_sv = t_rcv - P/c with P to 1e-9 m
        rcv_sec = int(math.floor(ep_pr.receiver_time_s))
        rcv_frac = ep_pr.receiver_time_s - rcv_sec
        n_meas = 123456789
        snaps = [_snapshot_from_split(rcv_sec, rcv_frac - o.pseudorange_m / C_LIGHT, o.slot, o.k, n_meas, rng)
                 for o in ep_pr.observations]
        # receiver clock: anchored on the transmit times, then steered by the solved bias
        tts = (C.c_double * len(snaps))(*[L.pvt_transmit_time_s(m, n_meas) for m in snaps])
        clk = F.PvtRxClock()
        L.pvt_rx_time_init(clk, tts, len(snaps), n_meas, FS)
        t_rx = L.pvt_rx_time_s(clk, n_meas)
        t_sv_max = ep_pr.receiver_time_s - min(o.pseudorange_m for o in ep_pr.observations) / C_LIGHT
        assert abs(ep.wrap_day_delta(t_rx - t_sv_max) - 0.068) < 1e-9
        obs, obs_tt = [], []
        for m in snaps:
            o = F.PvtObs()
            L.pvt_obs_from_snapshot(m, n_meas, FS, clk, o)  # full-precision pseudorange
            assert o.has_pseudorange and not o.has_transmit_time
            assert 0.065 * C_LIGHT < o.pseudorange_m < 0.095 * C_LIGHT
            obs.append(o)
            o2 = F.PvtObs()
            L.pvt_obs_from_snapshot(m, n_meas, FS, None, o2)  # transmit-time form
            assert o2.has_transmit_time and not o2.has_pseudorange
            obs_tt.append(o2)
        cfg = F.PvtConfig()
        L.pvt_config_default(cfg)
        eph_c = [F.eph_from_py(e) for e in ephs.values()]
        sol = F.solve(obs, eph_c, t_rx, -1, cfg)
        assert sol.status == 0
        err_pr = np.linalg.norm(np.array(list(sol.ecef_m)) - site)
        sol_tt = F.solve(obs_tt, eph_c, t_rx, -1, cfg)
        err_tt = np.linalg.norm(np.array(list(sol_tt.ecef_m)) - site)
        print(f"\nsnapshot fix error: split-time pseudoranges {err_pr:.2e} m, transmit-time doubles {err_tt:.2e} m")
        assert err_pr < 5e-4  # split arithmetic (~1e-16 s); the solver stops at |dx| < 1e-4 m
        assert err_tt < 2e-2  # seconds-of-day doubles: 1.5e-11 s = 4.4 mm per range
        # solved GLONASS time of reception equals the truth; bias absorbs the anchor guess
        assert abs(ep.wrap_day_delta(sol.time_s - t_true)) < 1e-9
        L.pvt_rx_time_steer(clk, sol.clock_bias_s)
        assert abs(ep.wrap_day_delta(L.pvt_rx_time_s(clk, n_meas) - t_true)) < 1e-9
        # one second later (19.2 M samples) the clock model still tracks
        assert abs(ep.wrap_day_delta(L.pvt_rx_time_s(clk, n_meas + 19_200_000) - (t_true + 1.0))) < 1e-9
        # 32-bit sample differences wrap after 2^31 samples (111.8 s) and an old clock jumps
        # back 2^32 / fs = 223.696 s; rebasing every second keeps it on the time line for hours
        far = (n_meas + 3 * 2**31) & 0xFFFFFFFF
        assert abs(ep.wrap_day_delta(L.pvt_rx_time_s(clk, far) - (t_true + 3 * 2**31 / FS))) > 200.0
        c2 = F.PvtRxClock.from_buffer_copy(clk)
        n, steps = n_meas, 3 * 2**31 // 19_200_000 + 1  # 336 s of 1 s epochs, past three wraps
        for _ in range(steps):
            n = (n + 19_200_000) & 0xFFFFFFFF
            L.pvt_rx_time_rebase(c2, n)
        assert abs(ep.wrap_day_delta(L.pvt_rx_time_s(c2, n) - (t_true + steps))) < 1e-6
        # the same epoch solved by the reference from its own pseudoranges gives the same fix
        sol_py = pvt.solve_pvt(ep_pr.observations, ephs, ep_pr.receiver_time_s)
        assert np.allclose(list(sol.ecef_m), sol_py.ecef_m, rtol=0, atol=1e-3)
