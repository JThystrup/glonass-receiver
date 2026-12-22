"""GLONASS broadcast ephemeris: satellite state and clock at an arbitrary epoch.

Normative source: GLONASS ICD L1/L2, Edition 5.1 (2008) -- "ICD 5.1" below. Page
numbers are the page of the PDF file ``ICD_GLONASS_5.1_(2008)_en.pdf`` (65 pages;
the document's own table of contents is off by one in places, so PDF pages are used
throughout this package).

What the broadcast gives you (ICD 5.1 section 4.4, Table 4.5 PDF p.33-34)
--------------------------------------------------------------------------
A state vector -- position, velocity and the lunisolar acceleration -- in the
Earth-fixed PZ-90 frame at the reference instant ``tb`` (the *middle* of a 30-min
tb-interval, GLONASS time), plus the satellite clock terms ``tau_n`` and ``gamma_n``.
There are no Keplerian elements: the user integrates the equations of motion.

Integrator (ICD 5.1 Appendix A.3.1.2 PDF p.57, "simplified algorithm")
----------------------------------------------------------------------
Equations of motion in the rotating PZ-90 frame, central term + J2 + centrifugal +
Coriolis + the broadcast lunisolar acceleration held constant over the +/-15 min
interval::

    dVx/dt = -mu/r^3 x - 3/2 J2 mu ae^2/r^5 x (1 - 5 z^2/r^2) + w^2 x + 2 w Vy + ax
    dVy/dt = -mu/r^3 y - 3/2 J2 mu ae^2/r^5 y (1 - 5 z^2/r^2) + w^2 y - 2 w Vx + ay
    dVz/dt = -mu/r^3 z - 3/2 J2 mu ae^2/r^5 z (3 - 5 z^2/r^2)             + az

integrated with classical 4th-order Runge-Kutta (the ICD names RK4 in A.3.1.1,
PDF p.50). Two transcription errors in the printed A.3.1.2 equations are corrected
here, and both corrections are forced by physics and by the ICD's own A.3.1.1:

* the z equation's J2 bracket is printed ``(1 - 5z^2/r^2)``; the correct term is
  ``(3 - 5z^2/r^2)``, as printed in the full algorithm A.3.1.1 eq. (1), PDF p.50;
* the y equation's Coriolis term is printed ``+2 w Vx``; in a frame rotating at +w
  about z the Coriolis acceleration is ``-2 w x v``, whose y component is ``-2 w Vx``.

The ICD's accuracy table (PDF p.56) shows steps of 1-5 min are equivalent over a
15-min interval; this module uses <= 60 s steps (default) which is well inside that.
The real-data check in tests/test_ephemeris.py (IGS broadcast file) shows 30-min
propagation reproduces the next broadcast record to metres.

Constants: PZ-90.11 values from :mod:`glonass.constants` (mu = 398600.4418 km^3/s^2,
ae = 6378136 m, J2 = 1082.62575e-6, w = 7.292115e-5 rad/s). The ICD appendix quotes
mu = 398600.44 and J2 = 1082625.7e-9 (PDF p.57); the difference is < 1 mm over 15 min.

Clock (ICD 5.1 section 3.3.3 PDF p.22-23, section 4.4 PDF p.33)
---------------------------------------------------------------
``tau_n(tb) = t_c(tb) - t_n(tb)`` (GLONASS time minus satellite time) and
``gamma_n(tb)`` = relative carrier-frequency deviation. The ICD relation::

    t_UTC(SU) + 3 h = t + tau_c + tau_n(tb) - gamma_n(tb) (t - tb)

(t = onboard time of transmission) gives GLONASS system time
``t_GLO = t + tau_n - gamma_n (t - tb)`` and hence the satellite clock offset returned
by :func:`sat_state`::

    clock_bias_s = t_sv - t_GLO = -tau_n + gamma_n (t - tb)

This is the same convention as the RINEX GLONASS navigation record ("SV clock bias
= -TauN", "relative frequency bias = +GammaN"). gamma_n already includes the
gravitational and relativistic frequency shift (ICD PDF p.33), so no GPS-style
relativistic clock term is applied. tau_n refers to the L1 signal; an L2 user
would additionally apply delta_tau_n (Table 4.5).

Time scales (ICD 5.1 section 3.3.3 PDF p.22)
--------------------------------------------
GLONASS time = UTC(SU) + 3 h 00 min (it carries leap seconds, so there is no integer
offset beyond the 3 h). ``tau_c`` (string 5) is the sub-microsecond residual:
``t_UTC(SU) = t_GLO + tau_c - 3 h``. A GLONASS "day" runs from 00:00 Moscow time
(= 21:00 UTC of the previous calendar day); ``tb``, ``tk`` and the superframe start
are all counted from that midnight.
"""

from __future__ import annotations

import datetime as _dt
import math
from dataclasses import dataclass, field, replace

import numpy as np

from .constants import GLONASS_UTC_OFFSET_S, PZ90_AE, PZ90_J2, PZ90_MU, PZ90_OMEGA_E

SECONDS_PER_DAY = 86400.0
HALF_DAY_S = 43200.0

#: Nominal ephemeris validity about tb (ICD 5.1 A.3.1.1 PDF p.50: |ti - te| < 15 min).
VALIDITY_S = 900.0
#: Default RK4 step. ICD 5.1 PDF p.56: 1, 2.5 and 5 min steps give equal accuracy.
DEFAULT_STEP_S = 60.0


@dataclass(frozen=True)
class Ephemeris:
    """Immediate (per-satellite) broadcast data, all in SI units.

    Only ``slot``, ``tb_s``, ``pos_m``, ``vel_mps``, ``acc_mps2``, ``tau_n_s`` and
    ``gamma_n`` are needed by :func:`sat_state`; the rest is carried for PVT
    bookkeeping, health screening and date handling.

    Attributes
    ----------
    slot
        Orbital slot number n (1..24), string 4 bits 11-15.
    tb_s
        Reference instant, **GLONASS time, seconds since GLONASS-day midnight**
        (MT = UTC(SU) + 3 h). ``tb`` word (string 2) * 15 min * 60.
    pos_m, vel_mps, acc_mps2
        PZ-90 Earth-fixed state at tb. acc is the broadcast lunisolar acceleration.
    tau_n_s
        tau_n(tb) = t_GLONASS - t_sv at tb, seconds (string 4 bits 59-80).
    gamma_n
        Relative frequency deviation (string 3 bits 69-79), dimensionless.
    freq_num
        FDMA channel k (-7..+6). Not in the immediate data -- taken from the almanac
        (H_n^A) or from the tracking channel; RINEX carries it.
    delta_tau_n_s
        L2-L1 equipment delay difference (string 4 bits 54-58).
    health
        B_n word (3 bits; only the MSB is meaningful, ICD PDF p.30-31). The RINEX
        reader maps RINEX health 1 (= MSB of B_n) to 0b100.
    ln
        l_n health flag of GLONASS-M (string 3 bit 65 / string 5 bit 9).
    age_days
        E_n, age of the immediate data in days.
    date
        GLONASS (Moscow-time) calendar date of the GLONASS day that ``tb_s`` counts
        from, if known (from N_T/N_4 or from a RINEX epoch). Needed only for
        absolute-time conversions, never for :func:`sat_state`.
    """

    slot: int
    tb_s: float
    pos_m: tuple[float, float, float]
    vel_mps: tuple[float, float, float]
    acc_mps2: tuple[float, float, float]
    tau_n_s: float
    gamma_n: float
    freq_num: int | None = None
    delta_tau_n_s: float = 0.0
    health: int = 0
    ln: int = 0
    age_days: int = 0
    p: int = 0
    p1: int = 0
    p2: int = 0
    p3: int = 0
    p4: int = 0
    ft: int = 0
    m_type: int = 1
    nt_day: int | None = None
    n4: int | None = None
    tk_s: float | None = None
    tau_c_s: float | None = None
    tau_gps_s: float | None = None
    date: _dt.date | None = None
    extra: dict = field(default_factory=dict, compare=False, repr=False)

    def healthy(self) -> bool:
        """True when neither the B_n MSB nor l_n flags a malfunction (ICD Table 5.1)."""
        return not (self.health & 0b100) and not self.ln

    def with_(self, **kw) -> "Ephemeris":
        return replace(self, **kw)

    def reference_glonass_datetime(self) -> _dt.datetime:
        """tb as a naive datetime in GLONASS time (MT). Requires ``date``."""
        if self.date is None:
            raise ValueError("ephemeris has no date; set date= (or N_T/N_4) first")
        return _dt.datetime.combine(self.date, _dt.time()) + _dt.timedelta(seconds=self.tb_s)

    def reference_utc_datetime(self) -> _dt.datetime:
        """tb as a naive datetime in UTC(SU) (ignores tau_c, which is ~ns)."""
        return glonass_to_utc(self.reference_glonass_datetime(), self.tau_c_s or 0.0)


# --------------------------------------------------------------------------
# Time helpers
# --------------------------------------------------------------------------
def wrap_day_delta(dt_s: float) -> float:
    """Wrap a seconds-of-day difference into [-12 h, +12 h).

    ``t`` and ``tb`` are both seconds of a GLONASS day; an ephemeris is only used
    within +/-15 min of tb, so the nearest-day interpretation is always right and makes
    midnight crossings (tb = 23:45, t = 00:05) work.
    """
    return (dt_s + HALF_DAY_S) % SECONDS_PER_DAY - HALF_DAY_S


def utc_to_glonass(t_utc: _dt.datetime, tau_c_s: float = 0.0) -> _dt.datetime:
    """UTC(SU) -> GLONASS time: t_GLO = t_UTC + 3 h - tau_c (ICD 5.1 PDF p.22-23)."""
    return t_utc + _dt.timedelta(seconds=GLONASS_UTC_OFFSET_S - tau_c_s)


def glonass_to_utc(t_glo: _dt.datetime, tau_c_s: float = 0.0) -> _dt.datetime:
    """GLONASS time -> UTC(SU): t_UTC = t_GLO + tau_c - 3 h (ICD 5.1 PDF p.22-23)."""
    return t_glo - _dt.timedelta(seconds=GLONASS_UTC_OFFSET_S - tau_c_s)


def glonass_day_and_seconds(t_glo: _dt.datetime) -> tuple[_dt.date, float]:
    """Split a GLONASS-time datetime into (MT calendar date, seconds of that day)."""
    midnight = _dt.datetime.combine(t_glo.date(), _dt.time(), tzinfo=t_glo.tzinfo)
    return t_glo.date(), (t_glo - midnight).total_seconds()


def nt_n4_to_date(nt: int, n4: int) -> _dt.date:
    """N_T (day in 4-year interval, 1 = Jan 1 of the leap year) + N_4 -> date.

    ICD 5.1 A.3.1.3 (PDF p.57-58): year = 1996 + 4 (N4 - 1) + (J - 1). Worked
    example there: N_T = 839, N_4 = 2 -> 2002. Counting days from Jan 1 of the leap
    year is exactly equivalent to the ICD's J-table and ROM lookup.
    """
    if not 1 <= nt <= 1461:
        raise ValueError(f"N_T={nt} outside 1..1461")
    if not 1 <= n4 <= 31:
        raise ValueError(f"N_4={n4} outside 1..31")
    return _dt.date(1996 + 4 * (n4 - 1), 1, 1) + _dt.timedelta(days=nt - 1)


def date_to_nt_n4(d: _dt.date) -> tuple[int, int]:
    """Inverse of :func:`nt_n4_to_date`."""
    n4 = (d.year - 1996) // 4 + 1
    start = _dt.date(1996 + 4 * (n4 - 1), 1, 1)
    return (d - start).days + 1, n4


# --------------------------------------------------------------------------
# Equations of motion and RK4
# --------------------------------------------------------------------------
def _deriv(state: np.ndarray, acc: np.ndarray) -> np.ndarray:
    """d/dt [x y z vx vy vz] in the rotating PZ-90 frame (ICD A.3.1.2, corrected)."""
    x, y, z, vx, vy, vz = state
    r2 = x * x + y * y + z * z
    r = math.sqrt(r2)
    r3 = r2 * r
    a = 1.5 * PZ90_J2 * PZ90_MU * PZ90_AE * PZ90_AE / (r2 * r3)  # 3/2 J2 mu ae^2 / r^5
    b = 5.0 * z * z / r2
    c = -PZ90_MU / r3 - a * (1.0 - b)
    w = PZ90_OMEGA_E
    w2 = w * w
    return np.array(
        [
            vx,
            vy,
            vz,
            (c + w2) * x + 2.0 * w * vy + acc[0],
            (c + w2) * y - 2.0 * w * vx + acc[1],
            (c - 2.0 * a) * z + acc[2],  # -mu/r^3 z - a (3 - b) z
        ]
    )


def _rk4(state: np.ndarray, acc: np.ndarray, dt: float, step_s: float) -> np.ndarray:
    if dt == 0.0:
        return state.copy()
    n = max(1, int(math.ceil(abs(dt) / step_s - 1e-12)))
    h = dt / n
    s = state.astype(np.float64, copy=True)
    for _ in range(n):
        k1 = _deriv(s, acc)
        k2 = _deriv(s + 0.5 * h * k1, acc)
        k3 = _deriv(s + 0.5 * h * k2, acc)
        k4 = _deriv(s + h * k3, acc)
        s = s + (h / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4)
    return s


def clock_bias(eph: Ephemeris, t: float) -> float:
    """Satellite clock offset t_sv - t_GLO at GLONASS time ``t`` (seconds of day)."""
    return -eph.tau_n_s + eph.gamma_n * wrap_day_delta(t - eph.tb_s)


def sat_state(
    eph: Ephemeris, t: float, *, step_s: float = DEFAULT_STEP_S
) -> tuple[np.ndarray, np.ndarray, float]:
    """Satellite position, velocity and clock offset at GLONASS time ``t``.

    CONTRACT (consumed by the PVT stage -- keep stable)
    ---------------------------------------------------
    Parameters
    ----------
    eph
        Broadcast ephemeris.
    t
        **GLONASS system time of signal transmission, seconds since GLONASS-day
        midnight** (MT = UTC(SU) + 3 h), the same scale as ``eph.tb_s``. The
        difference ``t - tb`` is wrapped to +/-12 h, so midnight crossings need no
        special handling. Accuracy is specified for |t - tb| <= 15 min
        (:data:`VALIDITY_S`); larger offsets are integrated but degrade (real IGS
        data: median 2 m, max 8 m at 30 min -- tests/data/README.md).
    step_s
        Maximum RK4 step, seconds.

    Returns
    -------
    position_m : ndarray (3,)
        Antenna phase centre, PZ-90.11 ECEF, metres.
    velocity_mps : ndarray (3,)
        ECEF velocity (relative to the rotating Earth), m/s.
    clock_bias_s : float
        ``dt_sv = t_sv - t_GLO = -tau_n + gamma_n (t - tb)`` in seconds. A
        pseudorange is corrected as ``rho + c * dt_sv``; GLONASS transmit time is
        ``t_sv - dt_sv``. Relativistic effects are already inside gamma_n.
    """
    state0 = np.array([*eph.pos_m, *eph.vel_mps], dtype=np.float64)
    acc = np.asarray(eph.acc_mps2, dtype=np.float64)
    dt = wrap_day_delta(float(t) - eph.tb_s)
    s = _rk4(state0, acc, dt, step_s)
    return s[:3].copy(), s[3:].copy(), -eph.tau_n_s + eph.gamma_n * dt


def sat_states(eph: Ephemeris, times, *, step_s: float = DEFAULT_STEP_S):
    """Vector convenience wrapper: arrays ``(N,3)``, ``(N,3)``, ``(N,)``."""
    ts = np.atleast_1d(np.asarray(times, dtype=np.float64))
    pos = np.empty((ts.size, 3))
    vel = np.empty((ts.size, 3))
    clk = np.empty(ts.size)
    for i, t in enumerate(ts):
        pos[i], vel[i], clk[i] = sat_state(eph, t, step_s=step_s)
    return pos, vel, clk


def inertial_velocity(pos_m: np.ndarray, vel_mps: np.ndarray) -> np.ndarray:
    """ECEF velocity -> velocity in the instantaneously coincident inertial frame."""
    w = np.array([0.0, 0.0, PZ90_OMEGA_E])
    return np.asarray(vel_mps) + np.cross(w, pos_m)


def orbit_energy(pos_m: np.ndarray, vel_mps: np.ndarray) -> float:
    """Keplerian specific energy v_i^2/2 - mu/r (J/kg), inertial velocity."""
    vi = inertial_velocity(pos_m, vel_mps)
    return 0.5 * float(vi @ vi) - PZ90_MU / float(np.linalg.norm(pos_m))


def semi_major_axis(pos_m: np.ndarray, vel_mps: np.ndarray) -> float:
    """Vis-viva semi-major axis a = -mu / (2 E) (metres)."""
    return -PZ90_MU / (2.0 * orbit_energy(pos_m, vel_mps))
