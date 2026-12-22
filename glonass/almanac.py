"""Satellite position from the GLONASS almanac (for visibility / acquisition planning).

Implements ICD 5.1 Appendix A.3.2 "Algorithm of calculation of satellite motion
parameters using almanac" (PDF p.59-63) and is checked against the ICD's own worked
example A.3.2.3 (PDF p.64) in tests/test_almanac.py. Almanac accuracy is ~1 km after
one day (ICD Table 4.8, PDF p.39) -- ample for deciding which satellites are above the
horizon and roughly at what Doppler, not for navigation.

Inputs are an :class:`glonass.navmsg.AlmanacEntry` (decoded from strings 6-15) and an
epoch ``t_i`` in GLONASS (Moscow) time, seconds of calendar day ``n0`` within the
four-year interval (the same count as N^A). The ICD's result is in the absolute
(quasi-inertial) frame OXaYaZa whose X axis is offset from Greenwich by the true
sidereal time; :func:`almanac_state` also returns the Earth-fixed state by rotating
through S = S0 + w (t_i - 10800 s) (A.3.1.1 back-transformation, PDF p.55).

Notes on the printed algorithm:

* The Earth rotation rate is printed as 0.7392115e-4 s^-1 on PDF p.61; the correct
  value, used everywhere else in the ICD, is 0.7292115e-4.
* ``J = -3/2 C20`` and ``m = 1, tau = 0`` / ``m = 2, tau = t_i - t_lambda_k`` select the
  periodic terms at the node passage and at t_i (PDF p.62).
* S0 (true sidereal time at Greenwich midnight of day N0) is an input in the ICD;
  :func:`gmst_midnight` gives the IAU-1982 mean sidereal time as a default (the
  equation of the equinoxes, < 1.2 s = 0.0001 rad, is ignored -- irrelevant here).
"""

from __future__ import annotations

import datetime as _dt
import math

import numpy as np

from .constants import PZ90_AE, PZ90_OMEGA_E

# ICD A.3.2 constants (PDF p.61): mu = 398600.44 km^3/s^2, ae = 6378.136 km,
# C20 = -1082.63e-6. Kept as in the ICD so the worked example reproduces exactly
# (PZ-90.11's C20 = -1082.62575e-6 differs in the 7th digit -- irrelevant at almanac accuracy).
MU_KM = 398600.44
AE_KM = PZ90_AE / 1000.0
C20_ALM = -1082.63e-6
OMEGA_E = PZ90_OMEGA_E
T_MEAN_S = 43200.0
I_MEAN_RAD = math.radians(63.0)


def gmst_midnight(d: _dt.date) -> float:
    """Greenwich mean sidereal time at 0h UT of date ``d`` (rad), IAU 1982."""
    jd = (_dt.date(d.year, d.month, d.day) - _dt.date(2000, 1, 1)).days + 2451544.5
    t = (jd - 2451545.0) / 36525.0
    gmst_s = 24110.54841 + 8640184.812866 * t + 0.093104 * t * t - 6.2e-6 * t**3
    return (gmst_s % 86400.0) / 86400.0 * 2.0 * math.pi


def _periodic(a, h, l, lam, i, n, tau, j):  # noqa: E741 (ICD symbol names)
    """ICD formulae (1), PDF p.61-62: delta a/a, h, l, Omega, i, lambda-bar."""
    b = j * (AE_KM / a) ** 2
    s2i = math.sin(i) ** 2
    c2i = math.cos(i) ** 2
    s1, c1 = math.sin(lam), math.cos(lam)
    s2, c2 = math.sin(2 * lam), math.cos(2 * lam)
    s3, c3 = math.sin(3 * lam), math.cos(3 * lam)
    s4, c4 = math.sin(4 * lam), math.cos(4 * lam)
    k = 1.0 - 1.5 * s2i
    nt = n * tau
    da = 2 * b * k * (l * c1 + h * s1) + b * s2i * (0.5 * h * s1 - 0.5 * l * c1 + c2 + 3.5 * l * c3 + 3.5 * h * s3)
    dh = (
        b * k * (l * nt + s1 + 1.5 * l * s2 - 1.5 * h * c2)
        - 0.25 * b * s2i * (s1 - 7.0 / 3.0 * s3 + 5 * l * s2 - 8.5 * l * s4 + 8.5 * h * c4 + h * c2)
        + b * c2i * (l * nt - 0.5 * l * s2)
    )
    dl = (
        b * k * (-h * nt + c1 + 1.5 * l * c2 + 1.5 * h * s2)
        - 0.25 * b * s2i * (-c1 - 7.0 / 3.0 * c3 - 5 * h * s2 - 8.5 * l * c4 - 8.5 * h * s4 + l * c2)
        + b * c2i * (-h * nt + 0.5 * h * s2)
    )
    d_omega = -b * math.cos(i) * (nt + 3.5 * l * s1 - 2.5 * h * c1 - 0.5 * s2 - 7.0 / 6.0 * l * s3 + 7.0 / 6.0 * h * c3)
    di = 0.5 * b * math.sin(i) * math.cos(i) * (-l * c1 + h * s1 + c2 + 7.0 / 3.0 * l * c3 + 7.0 / 3.0 * h * s3)
    dlam = (
        2 * b * k * (nt + 1.75 * l * s1 - 1.75 * h * c1)
        + 3 * b * s2i * (-7.0 / 24 * h * c1 - 7.0 / 24 * l * s1 - 49.0 / 72 * h * c3 + 49.0 / 72 * l * s3 + 0.25 * s2)
        + b * c2i * (nt + 3.5 * l * s1 - 2.5 * h * c1 - 0.5 * s2 - 7.0 / 6.0 * l * s3 + 7.0 / 6.0 * h * c3)
    )
    return da, dh, dl, d_omega, di, dlam


def _kepler(m: float, e: float) -> float:
    ecc_anom = m
    for _ in range(50):
        new = m + e * math.sin(ecc_anom)
        if abs(new - ecc_anom) < 1e-12:
            return new
        ecc_anom = new
    return ecc_anom


def almanac_state_inertial(alm, n0: int, t_i: float, s0_rad: float):
    """ICD A.3.2.2 verbatim: (position_km, velocity_kmps) in OXaYaZa, plus S(t_i).

    ``alm`` needs lambda_sc, t_lambda_s, delta_i_sc, delta_t_s, delta_t_dot, eps,
    omega_sc and na (see :class:`glonass.navmsg.AlmanacEntry`).
    """
    if alm.na is None:
        raise ValueError("almanac entry needs N^A (string 5) to be propagated")
    lam = alm.lambda_sc * math.pi
    i = I_MEAN_RAD + alm.delta_i_sc * math.pi
    t_dr = T_MEAN_S + alm.delta_t_s
    dtd = alm.delta_t_dot
    e = alm.eps
    w = alm.omega_sc * math.pi

    # Step 1: node passage t_lambda_k and its longitude lambda_k
    t_star = t_i - alm.t_lambda_s + 86400.0 * (n0 - alm.na)
    big_w = math.floor(t_star / t_dr)
    dt_node = t_dr * big_w + dtd * big_w * big_w
    t_lk = alm.t_lambda_s + dt_node - 86400.0 * (n0 - alm.na)  # s of day N0

    # semi-major axis by successive approximation (PDF p.60)
    cos_w = math.cos(w)
    a = ((t_dr / (2 * math.pi)) ** 2 * MU_KM) ** (1.0 / 3.0)
    for _ in range(20):
        p = a * (1 - e * e)
        t_osc = t_dr / (
            1
            + 1.5 * C20_ALM * (AE_KM / p) ** 2
            * ((2 - 2.5 * math.sin(i) ** 2) * (1 - e * e) ** 1.5 / (1 + e * cos_w) ** 2
               + (1 + e * cos_w) ** 3 / (1 - e * e))
        )  # fmt: skip
        a_new = ((t_osc / (2 * math.pi)) ** 2 * MU_KM) ** (1.0 / 3.0)
        done = abs(a_new - a) < 1e-3
        a = a_new
        if done:
            break

    n = 2 * math.pi / t_dr
    omega_dot = 1.5 * C20_ALM * n * (AE_KM / a) ** 2 * math.cos(i) * (1 - e * e) ** -2
    lam_k = lam + (omega_dot - OMEGA_E) * dt_node
    s_node = s0_rad + OMEGA_E * (t_lk - 10800.0)
    big_omega = lam_k + s_node

    # Mean anomaly at the node: true anomaly nu = -omega
    nu = -w
    ecc = 2 * math.atan(math.sqrt((1 - e) / (1 + e)) * math.tan(nu / 2))
    m_anom = ecc - e * math.sin(ecc)
    h, l = e * math.sin(w), e * math.cos(w)  # noqa: E741
    j = -1.5 * C20_ALM
    tau = t_i - t_lk
    p1 = _periodic(a, h, l, m_anom + w, i, n, 0.0, j)
    p2 = _periodic(a, h, l, m_anom + w + n * tau, i, n, tau, j)
    da_a, dh, dl, d_om, di, dlam = (q2 - q1 for q1, q2 in zip(p1, p2))

    hi, li = h + dh, l + dl
    ei = math.hypot(hi, li)
    wi = math.atan2(hi, li) if ei else 0.0
    ai = a + da_a * a
    ii = i + di
    om_i = big_omega + d_om
    lam_star = m_anom + w + n * tau + dlam
    mi = lam_star - wi

    ecc_i = _kepler(mi, ei)
    nu_i = 2 * math.atan(math.sqrt((1 + ei) / (1 - ei)) * math.tan(ecc_i / 2))
    u = nu_i + wi
    r = ai * (1 - ei * math.cos(ecc_i))
    k = math.sqrt(MU_KM / ai) / math.sqrt(1 - ei * ei)
    vr = k * ei * math.sin(nu_i)
    vu = k * (1 + ei * math.cos(nu_i))
    cu, su = math.cos(u), math.sin(u)
    co, so = math.cos(om_i), math.sin(om_i)
    ci, si = math.cos(ii), math.sin(ii)
    pos = np.array([r * (cu * co - su * so * ci), r * (cu * so + su * co * ci), r * su * si])
    vel = np.array(
        [
            vr * (cu * co - su * so * ci) - vu * (su * co + cu * so * ci),
            vr * (cu * so + su * co * ci) - vu * (su * so - cu * co * ci),
            vr * su * si + vu * cu * si,
        ]
    )
    s_i = s0_rad + OMEGA_E * (t_i - 10800.0)
    return pos, vel, s_i


def almanac_state(alm, n0: int, t_i: float, s0_rad: float | None = None, date: _dt.date | None = None):
    """Earth-fixed (PZ-90) position [m] and velocity [m/s] from the almanac.

    ``n0``/``t_i``: GLONASS (MT) day number in the 4-year interval and seconds of that
    day. ``s0_rad`` defaults to :func:`gmst_midnight` of the calendar ``date`` of N0
    (``date`` required in that case). Returns ``(pos_m, vel_mps)``.
    """
    if s0_rad is None:
        if date is None:
            raise ValueError("give s0_rad or the calendar date of N0")
        s0_rad = gmst_midnight(date)
    p, v, s = almanac_state_inertial(alm, n0, t_i, s0_rad)
    cs, ss = math.cos(s), math.sin(s)
    x = p[0] * cs + p[1] * ss
    y = -p[0] * ss + p[1] * cs
    vx = v[0] * cs + v[1] * ss + OMEGA_E * y
    vy = -v[0] * ss + v[1] * cs - OMEGA_E * x
    return np.array([x, y, p[2]]) * 1e3, np.array([vx, vy, v[2]]) * 1e3
