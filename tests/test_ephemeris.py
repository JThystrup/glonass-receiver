"""Tests for glonass.ephemeris (ICD 5.1 Appendix A.3.1.2 RK4 propagation, clock, time).

The real-data regression uses public IGS broadcast ephemerides
(tests/data/glonass_brdc_2026263_trim.rnx, provenance in tests/data/README.md):
each record is propagated 30 min forward and must reproduce the next broadcast
record of the same satellite. Measured on the whole 24 h source file (1088 pairs):
median 2.0 m, p95 3.6 m, max 8.0 m; on the fixture: median 1.8 m, max 4.1 m.
"""

from __future__ import annotations

import datetime as dt
import math
from pathlib import Path

import numpy as np
import pytest

from glonass import ephemeris as ep
from glonass.constants import ORBIT_SEMI_MAJOR_M, PZ90_AE, PZ90_J2, PZ90_MU, PZ90_OMEGA_E
from glonass.rinex_nav import by_slot, read_glonass_nav, toc_utc

FIXTURE = Path(__file__).parent / "data" / "glonass_brdc_2026263_trim.rnx"

# Regression tolerances (see tests/data/README.md for the measured statistics).
TOL_30MIN_MAX_M = 10.0
TOL_30MIN_MEDIAN_M = 4.0
TOL_MID_MAX_M = 5.0
TOL_MID_MEDIAN_M = 2.0
TOL_VEL_MPS = 0.01
TOL_CLOCK_S = 1e-8


@pytest.fixture(scope="module")
def ephs():
    return read_glonass_nav(FIXTURE)[1]


def consecutive_pairs(ephs):
    for lst in by_slot(ephs).values():
        for a, b in zip(lst, lst[1:]):
            if (toc_utc(b) - toc_utc(a)).total_seconds() == 1800 and a.healthy() and b.healthy():
                yield a, b


class TestRealDataPropagation:
    def test_30min_forward_matches_next_record(self, ephs):
        pos_err, vel_err, clk_err = [], [], []
        for a, b in consecutive_pairs(ephs):
            p, v, c = ep.sat_state(a, a.tb_s + 1800.0)
            pos_err.append(np.linalg.norm(p - np.array(b.pos_m)))
            vel_err.append(np.linalg.norm(v - np.array(b.vel_mps)))
            clk_err.append(abs(c - (-b.tau_n_s + b.gamma_n * 0.0)))
        assert len(pos_err) == 44
        assert max(pos_err) < TOL_30MIN_MAX_M
        assert np.median(pos_err) < TOL_30MIN_MEDIAN_M
        assert max(vel_err) < TOL_VEL_MPS
        assert max(clk_err) < TOL_CLOCK_S

    def test_15min_midpoint_forward_vs_backward(self, ephs):
        err = []
        for a, b in consecutive_pairs(ephs):
            pa, va, _ = ep.sat_state(a, a.tb_s + 900.0)
            pb, vb, _ = ep.sat_state(b, b.tb_s - 900.0)
            err.append(np.linalg.norm(pa - pb))
            assert np.linalg.norm(va - vb) < TOL_VEL_MPS
        assert max(err) < TOL_MID_MAX_M
        assert np.median(err) < TOL_MID_MEDIAN_M

    def test_glonass_midnight_crossing(self, ephs):
        # 20:45 UTC = 23:45 MT (tb 85500 s) -> 21:15 UTC = 00:15 MT next day (tb 900 s)
        r01 = by_slot(ephs)[1]
        a = next(e for e in r01 if toc_utc(e) == dt.datetime(2026, 9, 20, 20, 45))
        b = next(e for e in r01 if toc_utc(e) == dt.datetime(2026, 9, 20, 21, 15))
        assert (a.tb_s, b.tb_s) == (85500.0, 900.0)
        assert b.date - a.date == dt.timedelta(days=1)
        for t in (a.tb_s + 1800.0, b.tb_s, b.tb_s + 86400.0):  # all the same instant
            p, _, _ = ep.sat_state(a, t)
            assert np.linalg.norm(p - np.array(b.pos_m)) < TOL_30MIN_MAX_M
        p, _, _ = ep.sat_state(b, a.tb_s)  # backwards across midnight
        assert np.linalg.norm(p - np.array(a.pos_m)) < TOL_30MIN_MAX_M


class TestOrbitSanity:
    def test_radius_and_energy(self, ephs):
        for e in ephs:
            for dt_s in (-900.0, 0.0, 900.0):
                p, v, _ = ep.sat_state(e, e.tb_s + dt_s)
                r = np.linalg.norm(p)
                assert 25_300e3 < r < 25_700e3  # nominal 25,510 km, e < 0.01
                a = ep.semi_major_axis(p, v)
                assert abs(a - ORBIT_SEMI_MAJOR_M) < 30e3
                vi = np.linalg.norm(ep.inertial_velocity(p, v))
                assert 3.85e3 < vi < 3.97e3  # circular speed sqrt(mu/a) = 3.953 km/s

    def test_jacobi_integral_conserved(self, ephs):
        # With no lunisolar term the rotating-frame equations conserve the Jacobi
        # integral v^2/2 - w^2 (x^2+y^2)/2 - U(r) exactly; a wrong J2 bracket breaks it.
        e = ephs[0].with_(acc_mps2=(0.0, 0.0, 0.0))

        def jacobi(p, v):
            x, y, z = p
            r = np.linalg.norm(p)
            u = PZ90_MU / r * (1 - PZ90_J2 * (PZ90_AE / r) ** 2 * (1.5 * (z / r) ** 2 - 0.5))
            return 0.5 * v @ v - 0.5 * PZ90_OMEGA_E**2 * (x * x + y * y) - u

        j0 = jacobi(np.array(e.pos_m), np.array(e.vel_mps))
        for dt_s in (-3600.0, 900.0, 3600.0):
            p, v, _ = ep.sat_state(e, e.tb_s + dt_s, step_s=30.0)
            assert abs(jacobi(p, v) - j0) < 1e-6 * abs(j0)

    def test_step_size_insensitive(self, ephs):
        # ICD A.3.1.1 accuracy table (PDF p.56): 1..5 min steps are equivalent.
        e = ephs[5]
        ref, _, _ = ep.sat_state(e, e.tb_s + 900.0, step_s=10.0)
        # measured vs a 10 s step: 60 s < 1 mm, 150 s 1.8 cm, 300 s 28 cm
        for step, tol in ((30.0, 0.001), (60.0, 0.001), (150.0, 0.05), (300.0, 0.5)):
            p, _, _ = ep.sat_state(e, e.tb_s + 900.0, step_s=step)
            assert np.linalg.norm(p - ref) < tol, step

    def test_forward_backward_reversible(self, ephs):
        e = ephs[7]
        p, v, _ = ep.sat_state(e, e.tb_s + 900.0)
        back = e.with_(pos_m=tuple(p), vel_mps=tuple(v), tb_s=e.tb_s + 900.0)
        p0, v0, _ = ep.sat_state(back, e.tb_s)
        assert np.linalg.norm(p0 - np.array(e.pos_m)) < 1e-3
        assert np.linalg.norm(v0 - np.array(e.vel_mps)) < 1e-6

    def test_zero_offset_returns_broadcast_state(self, ephs):
        e = ephs[0]
        p, v, c = ep.sat_state(e, e.tb_s)
        assert np.array_equal(p, np.array(e.pos_m)) and np.array_equal(v, np.array(e.vel_mps))
        assert c == -e.tau_n_s

    def test_lunisolar_term_matters(self, ephs):
        # The broadcast acceleration (~1e-6 m/s^2) moves the satellite by ~a t^2/2.
        e = ephs[0]
        a = np.array(e.acc_mps2)
        p1, _, _ = ep.sat_state(e, e.tb_s + 900.0)
        p0, _, _ = ep.sat_state(e.with_(acc_mps2=(0.0, 0.0, 0.0)), e.tb_s + 900.0)
        assert np.linalg.norm(p1 - p0) == pytest.approx(np.linalg.norm(a) * 900.0**2 / 2, rel=0.05)


class TestClockAndTime:
    def test_clock_bias_sign_convention(self):
        e = ep.Ephemeris(slot=1, tb_s=1800.0, pos_m=(2.55e7, 0, 0), vel_mps=(0, 3.9e3, 0),
                         acc_mps2=(0, 0, 0), tau_n_s=1.5e-4, gamma_n=2e-12)  # fmt: skip
        # dt_sv = t_sv - t_GLO = -tau_n + gamma_n (t - tb)   (ICD 3.3.3 / RINEX -TauN)
        assert ep.clock_bias(e, 1800.0) == -1.5e-4
        assert ep.clock_bias(e, 1800.0 + 600.0) == pytest.approx(-1.5e-4 + 2e-12 * 600.0, abs=1e-18)
        _, _, c = ep.sat_state(e, 1800.0 - 600.0)
        assert c == pytest.approx(-1.5e-4 - 2e-12 * 600.0, abs=1e-18)
        assert ep.clock_bias(e, 1800.0 + 86400.0) == -1.5e-4  # day wrap

    def test_utc_glonass_conversion(self):
        t_utc = dt.datetime(2026, 9, 20, 21, 15)
        t_glo = ep.utc_to_glonass(t_utc)
        assert t_glo == dt.datetime(2026, 9, 21, 0, 15)
        assert ep.glonass_day_and_seconds(t_glo) == (dt.date(2026, 9, 21), 900.0)
        assert ep.glonass_to_utc(t_glo) == t_utc
        # tau_c: UTC(SU) + 3h = t_GLO + tau_c  -> t_GLO = UTC + 3h - tau_c
        g = ep.utc_to_glonass(t_utc, tau_c_s=1e-3)
        assert (t_glo - g).total_seconds() == pytest.approx(1e-3, abs=1e-6)
        assert ep.glonass_to_utc(g, tau_c_s=1e-3) == t_utc

    def test_wrap_day_delta(self):
        assert ep.wrap_day_delta(86000.0 - 300.0) == 85700.0 - 86400.0
        assert ep.wrap_day_delta(-86000.0) == 400.0
        assert ep.wrap_day_delta(100.0) == 100.0

    def test_reference_datetimes(self, ephs):
        e = ephs[0]
        assert e.reference_utc_datetime() == toc_utc(e)
        assert e.reference_glonass_datetime() - e.reference_utc_datetime() == dt.timedelta(hours=3)

    def test_sat_states_vector(self, ephs):
        e = ephs[2]
        ts = e.tb_s + np.array([-600.0, 0.0, 600.0])
        pos, vel, clk = ep.sat_states(e, ts)
        assert pos.shape == (3, 3) and vel.shape == (3, 3) and clk.shape == (3,)
        p, v, c = ep.sat_state(e, ts[2])
        assert np.array_equal(pos[2], p) and clk[2] == c

    def test_healthy_flag(self):
        base = dict(slot=1, tb_s=900.0, pos_m=(1, 0, 0), vel_mps=(0, 0, 0), acc_mps2=(0, 0, 0),
                    tau_n_s=0.0, gamma_n=0.0)  # fmt: skip
        assert ep.Ephemeris(**base).healthy()
        assert ep.Ephemeris(**base, health=0b011).healthy()  # only the MSB of B_n counts
        assert not ep.Ephemeris(**base, health=0b100).healthy()
        assert not ep.Ephemeris(**base, ln=1).healthy()


def test_constants_are_pz90_11():
    assert PZ90_MU == 3.986004418e14 and PZ90_AE == 6378136.0
    assert math.isclose(PZ90_J2, 1082.62575e-6) and PZ90_OMEGA_E == 7.292115e-5
