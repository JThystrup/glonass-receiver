"""GLONASS L1OF single-point position / velocity / time (PVT) solver.

This module is the *golden reference* for the receiver firmware's navigation
solution (its C port is firmware/lib/nav/pvt.c). It takes per-satellite
code observations plus the decoded broadcast ephemerides (:mod:`glonass.ephemeris`)
and produces ECEF + geodetic position, receiver clock bias, DOPs, residuals and,
when Doppler is available, velocity and clock drift.

=====================================================================================
FIRMWARE PORT NOTES -- what the C implementation must reproduce
=====================================================================================

Arithmetic
    **IEEE-754 double precision everywhere** (positions, ranges, times, the normal
    equations). This is a project decision, and ``tests/test_pvt.py`` pins why:
    pseudoranges are ~2.2e7 m and float32 has a 24-bit mantissa, so one float32 ulp
    at 2.2e7 m is 2 m; the float32 variant of this same solver (``dtype=np.float32``)
    is off by well over 1 m even with perfect inputs, while float64 reproduces the
    truth to micrometres. Seconds-of-day (up to 86400) in double resolve 1.5e-11 s
    (4 mm of range) -- adequate; in float32 they would resolve 7.8 ms (2300 km).
    The VexRiscv has no double FPU; soft-float double (libgcc) is fine at 1 Hz.

Units and frames
    Metres, seconds, radians internally. Satellite states are PZ-90.11 Earth-fixed
    (ECEF). PZ-90.11 is aligned to ITRF2008 at the centimetre level, and WGS-84
    (G1762+) is aligned to ITRF at the centimetre level, so for single-frequency code
    positioning (metres) the PZ-90.11 ECEF solution **is used directly as WGS-84
    ECEF** -- no Helmert transformation. Geodetic latitude/longitude/height are
    computed on the **WGS-84 ellipsoid** (a = 6378137 m, 1/f = 298.257223563) by
    default so they match maps and NMEA; the PZ-90.11 ellipsoid (a = 6378136 m,
    1/f = 298.25784) is available via ``ellipsoid="pz90"``. Heights are
    ellipsoidal (NMEA's MSL altitude additionally needs a geoid model).

Time
    ``receiver_time_s`` = receiver clock reading at signal reception, in **GLONASS
    seconds of day** (Moscow time, UTC(SU) + 3 h, same scale as ``Ephemeris.tb_s``).
    All seconds-of-day differences are wrapped into [-12 h, +12 h)
    (:func:`glonass.ephemeris.wrap_day_delta`), so GLONASS midnight needs no special
    case. Output ``time_s`` = receiver_time_s - dtr wrapped into [0, 86400).
    An observation gives either the pseudorange P (m) or the satellite-clock
    transmit time t_sv (seconds of day, = what the tracking channel reconstructs
    from the time mark, string number, bit/symbol count and code phase); then
    P = c * wrap(receiver_time_s - t_sv).

Algorithm, in this order (per epoch)
    1. Screen: reject duplicate slots / k mismatches (BAD_INPUT); drop unhealthy
       ephemerides (``Ephemeris.healthy()``) unless ``use_unhealthy``.
    2. Per satellite: ``t_sv = t_rx - P/c``;
       ``dt1 = clock_bias(eph, t_sv)``; ``t_tx = t_sv - dt1``;
       ``dt_sv = clock_bias(eph, t_tx)`` (= -tau_n + gamma_n (t_tx - tb); gamma_n
       already includes relativity -- no GPS-style relativistic term).
       Ephemeris age = t_tx - tb (with the calendar ``date`` when both are known,
       else day-wrapped); ``|age| > max_eph_age_s`` drops that satellite
       (excluded "ephemeris age", like RTKLIB ``selgeph``); EPHEMERIS_AGE only
       when that leaves fewer than 4 satellites (the first stale slot is named).
       Satellite state at t_tx: :func:`glonass.ephemeris.sat_state` (RK4 on ICD
       A.3.1.2, <= 60 s steps). Note: ``t_rx - P/c`` is the satellite clock reading
       at transmission *exactly*, whatever the receiver clock error, so no receiver
       clock iteration is needed for the transmit time.
    3. Corrected pseudorange ``Pc = P + c*dt_sv - IFB[k]`` (IFB: inter-frequency
       bias per FDMA channel, metres, default 0).
    4. Gauss-Newton on x = [X, Y, Z, b = c*dtr], starting at the Earth's centre
       (or ``x0``). Two phases:

       * coarse phase: equal weights, no elevation mask, no troposphere, until the
         update norm < ``coarse_tol_m`` (1 m);
       * fine phase: elevation mask, troposphere and weights on, until the update
         norm < ``tol_m`` (1e-4 m).

       At most ``max_iter`` (10) iterations per phase -> NO_CONVERGENCE.
       Per satellite and iteration, the **light-time / Earth-rotation (Sagnac)
       correction**: ``tau = |r_s - r|/c``, then twice:
       ``r_s' = R3(omega_e * tau) r_s``, ``tau = |r_s' - r|/c`` (R3(a) = [[cos a,
       sin a, 0], [-sin a, cos a, 0], [0, 0, 1]], omega_e = 7.292115e-5 rad/s).
       Geometric range rho = |r_s' - r|, unit vector e = (r_s' - r)/rho. The
       Sagnac term is tens of metres (up to ~40 m); the classic approximation is
       omega_e/c (x_s y_r - y_s x_r).
       Model: ``Pc = rho + b + T``; residual ``v = Pc - rho - b - T``; design row
       ``[-e_x, -e_y, -e_z, 1]``; normal equations ``N = G^T W G``,
       ``dx = N^-1 G^T W v`` solved by 4x4 Cholesky (pivot <= 1e3 eps max(diag N)
       -> SINGULAR_GEOMETRY).
    5. Elevation/azimuth from the current estimate's geodetic lat/lon (local ENU).
       Elevation mask default 10 deg; fewer than 4 satellites -> TOO_FEW_SATELLITES.
    6. Troposphere: **Saastamoinen zenith delay with the standard atmosphere and
       1/sin(el) mapping** -- exactly RTKLIB's ``tropmodel()`` with humidity 0.7:
       p = 1013.25 (1 - 2.2557e-5 h)^5.2568 hPa, T = 15 - 6.5e-3 h + 273.16 K,
       e = 6.108 * 0.7 * exp((17.15 T - 4684)/(T - 38.45)) hPa,
       T_h = 0.0022768 p / (1 - 0.00266 cos(2 lat) - 0.00028 h_km) / sin(el),
       T_w = 0.002277 (1255/T + 0.05) e / sin(el); zero if h < -100 m, h > 10 km or
       el <= 0. About 2.4 m at zenith at sea level, ~14 m at 10 deg.
    7. Ionosphere: **not corrected.** GLONASS L1OF broadcasts no ionosphere model;
       the residual ionospheric delay (typ. 2-10 m zenith by day) is the dominant
       single-frequency error and is left in the residuals.
    8. Weights (fine phase): ``"elevation"`` (default) sigma_i = sigma_m / sin(el);
       ``"elevation_cn0"`` sigma_i^2 = sigma_m^2 / sin^2(el) * 10^((45 - cn0)/10);
       ``"equal"`` sigma_i = sigma_m. W = diag(1/sigma_i^2).
    9. After convergence one more evaluation at the final x gives the reported
       (post-fit) residuals, elevations and corrections. DOPs from the
       **unweighted** geometry: Q = (G^T G)^-1, GDOP = sqrt(tr Q),
       PDOP = sqrt(Q00+Q11+Q22), TDOP = sqrt(Q33), HDOP/VDOP from Q rotated to
       local ENU. Checks: PDOP > max_pdop -> SINGULAR_GEOMETRY; with redundancy
       (dof = used satellites + the height row - 4 > 0) fault DETECTION: any
       |residual| > max_residual_m, or the weighted SSE sum(w v^2) (height row
       included) > raim_limit(dof) = raim_scale * chi2_{1-1e-4}(dof) -> RESIDUALS.
       raim_scale 3.3 is the live sky's: 1420 height-aided 4-satellite fixes
       (one redundancy) had SSE <= 38 under the 5 m / sin(el) model (ionosphere,
       multipath, inter-frequency biases), the dof-1 limit is 50. With one redundancy that is all (no identification: every residual is
       proportional to the same null vector). With dof >= 2 (FDE_MIN_USED rows),
       once per epoch, IDENTIFICATION (_fde_pick): excluding satellite i lowers
       the SSE by r_i = w_i v_i^2 / (1 - h_i), h_i = w_i g_i' N^-1 g_i its leverage
       -- the largest r_i is the satellite whose exclusion best restores
       consistency (the largest raw or weighted residual is not: a high-leverage
       satellite's own residual stays small). It is excluded ("residual") unless
       another satellite whose exclusion would also restore consistency (SSE - r_i
       <= raim_limit(dof - 1)) moves the position (dx_i = N^-1 g_i w_i v_i /
       (1 - h_i)) further than raim_ambiguity_m from the best's -- then the data
       do not say which satellite is wrong (fault-matrix geometry wtzr6: a 2 km
       ephemeris error on slot 8 or on slot 19 leaves the same consistent 5-
       satellite sets, 1 km apart) and RESIDUALS stands. After an exclusion the
       fine phase is re-run from the current x and the rest must pass every
       check (that is where the best is verified: for a gross error the linear
       prediction is far off), else the first RESIDUALS error stands.
       raim_scale 0 turns the chi-square tests off: then only max_residual_m
       detects, and the exclusion is the largest w v^2.
       Ellipsoidal height outside height_limits_m -> IMPLAUSIBLE_SOLUTION.
   10. Velocity (only if >= 4 used satellites carry Doppler): measured
       pseudorange rate ``Pdot = -c * D / f_k`` with D = received minus nominal
       carrier frequency (Hz) and f_k = 1602 MHz + k 0.5625 MHz. Model
       ``Pdot + c gamma_n = e . (R3 v_s - v_r) / (1 - beta) + c ddtr`` with the rotated
       satellite velocity (same R3 as the position) and the light-time-rate factor
       ``beta = (e . (omega_e R3'(omega_e tau) r_s) - e . R3 v_s) / c`` (|beta| ~ 1e-5,
       worth ~1 cm/s; R3'(a) = [[-sin a, cos a, 0], [-cos a, -sin a, 0], [0, 0, 0]]).
       Design row ``[-e/(1 - beta), 1]``, y = ``Pdot + c gamma_n - e . R3 v_s/(1-beta)``,
       the W of the final position evaluation, one linear WLS step for
       [vx, vy, vz, c*ddtr]. Neglected: the tropospheric-delay rate (~1 mm/s above
       10 deg) and terms << 0.1 mm/s. Velocity test (more than 4 Doppler rows):
       the range-rate SSE in units of sigma_rr / sin(el) (= W * (sigma_m /
       sigma_rr_mps)^2) > raim_limit(dof) -> RESIDUALS, with the same one-
       redundancy detection / identification and exclusion as step 9 (ambiguity
       raim_ambiguity_mps on the velocity). A carrier-side fault -- a satellite
       clock running off, a false or CW-captured carrier lock -- shows here at
       once, long before its pseudorange error grows; the live sky (<= 4
       satellites) never has the redundancy for it.

Status codes (C enum values; Python raises :class:`PVTError` with ``.code``)
    0 OK, 1 TOO_FEW_SATELLITES, 2 SINGULAR_GEOMETRY, 3 NO_CONVERGENCE,
    4 EPHEMERIS_AGE, 5 RESIDUALS, 6 IMPLAUSIBLE_SOLUTION, 7 BAD_INPUT.

Reference vectors
    ``tests/data/pvt_vectors.json`` (made by ``scripts/make_pvt_vectors.py``) holds
    complete inputs (ephemerides, observations, receiver time, config) and this
    module's outputs; the C port must match them (position to 1 mm).

Constants: c = 299792458 m/s, PZ-90.11 mu/ae/J2/omega_e from
:mod:`glonass.constants`.
"""

from __future__ import annotations

import datetime as _dt
import math
from dataclasses import dataclass, field, replace
from typing import Iterable, Mapping, Sequence

import numpy as np

from .constants import C, K_MAX, K_MIN, PZ90_OMEGA_E, channel_frequency
from .ephemeris import (
    DEFAULT_STEP_S,
    SECONDS_PER_DAY,
    Ephemeris,
    clock_bias,
    sat_state,
    wrap_day_delta,
)

# --------------------------------------------------------------------------
# Status codes (the C enum mirrors these values)
# --------------------------------------------------------------------------
OK = 0
TOO_FEW_SATELLITES = 1
SINGULAR_GEOMETRY = 2
NO_CONVERGENCE = 3
EPHEMERIS_AGE = 4
RESIDUALS = 5
IMPLAUSIBLE_SOLUTION = 6
BAD_INPUT = 7

# Residual fault exclusion (step 9): at least this many used rows (satellites + the height row) before
# one may be excluded, so that the re-solved set keeps a redundancy (the C port: PVT_FDE_MIN_USED).
FDE_MIN_USED = 6
# chi-square quantiles at 1 - 1e-4, 1..16 degrees of freedom (scipy.stats.chi2.isf(1e-4, dof))
CHI2_1E4 = (15.137, 18.421, 21.108, 23.513, 25.745, 27.856, 29.878, 31.828,
            33.720, 35.564, 37.367, 39.134, 40.871, 42.579, 44.263, 45.925)

STATUS_NAMES = {
    OK: "OK",
    TOO_FEW_SATELLITES: "TOO_FEW_SATELLITES",
    SINGULAR_GEOMETRY: "SINGULAR_GEOMETRY",
    NO_CONVERGENCE: "NO_CONVERGENCE",
    EPHEMERIS_AGE: "EPHEMERIS_AGE",
    RESIDUALS: "RESIDUALS",
    IMPLAUSIBLE_SOLUTION: "IMPLAUSIBLE_SOLUTION",
    BAD_INPUT: "BAD_INPUT",
}

# --------------------------------------------------------------------------
# Ellipsoids
# --------------------------------------------------------------------------
ELLIPSOIDS = {
    "wgs84": (6378137.0, 1.0 / 298.257223563),
    "pz90": (6378136.0, 1.0 / 298.25784),  # PZ-90.11
}

N_CHANNELS = K_MAX - K_MIN + 1  # 14


class PVTError(Exception):
    """A navigation solution could not be produced. ``code`` is a status code."""

    def __init__(self, code: int, message: str, **details):
        super().__init__(f"{STATUS_NAMES.get(code, code)}: {message}")
        self.code = code
        self.name = STATUS_NAMES.get(code, str(code))
        self.details = details


# --------------------------------------------------------------------------
# Inputs / outputs
# --------------------------------------------------------------------------
@dataclass(frozen=True)
class Observation:
    """One satellite's measurements at the epoch.

    Exactly one of ``pseudorange_m`` / ``transmit_time_s`` must be given.

    slot
        Orbital slot n (1..24) -- selects the ephemeris.
    k
        FDMA channel (-7..+6). Optional if the ephemeris carries ``freq_num``;
        if both are known they must agree.
    pseudorange_m
        c * (receiver clock at reception - satellite clock at transmission).
    transmit_time_s
        Satellite clock reading at transmission, GLONASS seconds of day.
    cn0_dbhz
        Carrier-to-noise density (weighting option ``"elevation_cn0"``; reported).
    doppler_hz
        Received minus nominal carrier frequency f_k (positive when approaching).
    """

    slot: int
    k: int | None = None
    pseudorange_m: float | None = None
    transmit_time_s: float | None = None
    cn0_dbhz: float | None = None
    doppler_hz: float | None = None


@dataclass(frozen=True)
class PVTConfig:
    elevation_mask_deg: float = 10.0
    troposphere: bool = True
    weighting: str = "elevation"  # "elevation" | "elevation_cn0" | "equal"
    sigma_m: float = 5.0
    #: Inter-frequency bias per channel, metres, subtracted from the pseudorange.
    #: Mapping k -> m, or a length-14 sequence indexed by k + 7. None = zeros.
    ifb_m: Mapping[int, float] | Sequence[float] | None = None
    max_eph_age_s: float = 1800.0
    use_unhealthy: bool = False
    max_residual_m: float = 100.0
    max_pdop: float = 50.0
    height_limits_m: tuple[float, float] = (-1000.0, 100_000.0)
    x0: Sequence[float] | None = None  # initial [X, Y, Z] (m); None = Earth centre
    max_iter: int = 10  # per phase
    coarse_tol_m: float = 1.0
    tol_m: float = 1e-4
    step_s: float = DEFAULT_STEP_S
    ellipsoid: str = "wgs84"
    #: Height aiding (a "2D" solution, as receivers do with an altitude hold): the ellipsoidal
    #: height is held at this value (m) by one more measurement row with sigma
    #: ``height_aid_sigma_m``, so 3 satellites suffice and a narrow-sky geometry (all satellites
    #: on one side, VDOP in the tens) stops blowing up.  None = the plain 3D solution.
    height_aid_m: float | None = None
    height_aid_sigma_m: float = 10.0
    #: Integrity (module notes steps 9-10): chi-square limit factor on the weighted SSE (0 = the
    #: chi-square tests off), the range-rate sigma at zenith for the velocity test, and how far two
    #: exclusions that both restore consistency may move the solution apart before they are ambiguous.
    raim_scale: float = 3.3
    sigma_rr_mps: float = 0.5
    raim_ambiguity_m: float = 50.0
    raim_ambiguity_mps: float = 2.0
    #: With height aiding the vertical velocity is held at 0 by one more velocity row of this sigma
    #: (m/s; 0 = not): the satellites alone are the geometry the height row was needed for.
    height_aid_vsigma_mps: float = 1.0


def raim_limit(cfg: PVTConfig, dof: int) -> float:
    """The chi-square test limit for ``dof`` degrees of freedom (``raim_scale`` x the 1e-4 quantile)."""
    if dof < 1:
        return 0.0
    return cfg.raim_scale * CHI2_1E4[min(dof, len(CHI2_1E4)) - 1]


@dataclass
class SatInfo:
    """Per-satellite diagnostics of the final evaluation."""

    slot: int
    k: int | None
    used: bool
    elevation_deg: float
    azimuth_deg: float
    residual_m: float
    sagnac_m: float
    tropo_m: float
    sat_clock_s: float
    eph_age_s: float
    transmit_time_s: float  # GLONASS time of transmission, seconds of day
    sat_pos_m: np.ndarray  # rotated into the ECEF frame at reception
    weight: float
    cn0_dbhz: float | None = None
    range_rate_residual_mps: float | None = None


@dataclass
class PVTSolution:
    ecef_m: np.ndarray  # (3,)
    clock_bias_s: float  # receiver clock - GLONASS time
    lat_deg: float
    lon_deg: float
    height_m: float  # ellipsoidal
    time_s: float  # GLONASS time of reception, seconds of day, [0, 86400)
    gdop: float
    pdop: float
    hdop: float
    vdop: float
    tdop: float
    iterations: int
    n_used: int
    residuals_m: dict[int, float]  # post-fit, used satellites, keyed by slot
    sats: dict[int, SatInfo]
    excluded: dict[int, str]  # slot -> reason
    sigma0_m: float | None  # a-posteriori unit-weight sigma (None if n_used == 4)
    velocity_mps: np.ndarray | None = None
    clock_drift: float | None = None  # s/s
    date: _dt.date | None = None
    status: int = OK
    height_aided: bool = False  # the height was held at PVTConfig.height_aid_m ("2D" fix)
    extra: dict = field(default_factory=dict)

    @property
    def clock_bias_m(self) -> float:
        return self.clock_bias_s * C


# --------------------------------------------------------------------------
# Geodesy helpers
# --------------------------------------------------------------------------
def ecef_to_geodetic(xyz, ellipsoid: str = "wgs84") -> tuple[float, float, float]:
    """ECEF (m) -> (lat_rad, lon_rad, h_m). Fixed-point iteration (RTKLIB ecef2pos)."""
    a, f = ELLIPSOIDS[ellipsoid]
    e2 = f * (2.0 - f)
    x, y, z0 = (float(v) for v in xyz)
    r2 = x * x + y * y
    z, zk, v = z0, 0.0, a
    for _ in range(50):
        if abs(z - zk) < 1e-4:
            break
        zk = z
        sinp = z / math.sqrt(r2 + z * z)
        v = a / math.sqrt(1.0 - e2 * sinp * sinp)
        z = z0 + v * e2 * sinp
    if r2 > 1e-12:
        lat = math.atan(z / math.sqrt(r2))
        lon = math.atan2(y, x)
    else:
        lat = math.pi / 2 if z0 > 0 else -math.pi / 2
        lon = 0.0
    h = math.sqrt(r2 + z * z) - v
    return lat, lon, h


def geodetic_to_ecef(lat_rad: float, lon_rad: float, h_m: float, ellipsoid: str = "wgs84"):
    a, f = ELLIPSOIDS[ellipsoid]
    e2 = f * (2.0 - f)
    sl, cl = math.sin(lat_rad), math.cos(lat_rad)
    n = a / math.sqrt(1.0 - e2 * sl * sl)
    return np.array(
        [(n + h_m) * cl * math.cos(lon_rad), (n + h_m) * cl * math.sin(lon_rad), (n * (1.0 - e2) + h_m) * sl]
    )


def enu_matrix(lat_rad: float, lon_rad: float) -> np.ndarray:
    """Rows = east, north, up unit vectors in ECEF."""
    sl, cl = math.sin(lat_rad), math.cos(lat_rad)
    so, co = math.sin(lon_rad), math.cos(lon_rad)
    return np.array([[-so, co, 0.0], [-sl * co, -sl * so, cl], [cl * co, cl * so, sl]])


def azel(lat_rad: float, lon_rad: float, los_unit) -> tuple[float, float]:
    """(azimuth, elevation) in radians of an ECEF unit line-of-sight vector."""
    e, n, u = enu_matrix(lat_rad, lon_rad) @ np.asarray(los_unit, dtype=np.float64)
    az = math.atan2(e, n)
    if az < 0:
        az += 2 * math.pi
    return az, math.asin(max(-1.0, min(1.0, u)))


def tropo_saastamoinen(lat_rad: float, h_m: float, el_rad: float, humidity: float = 0.7) -> float:
    """Slant tropospheric delay (m): Saastamoinen + standard atmosphere (RTKLIB tropmodel)."""
    if h_m < -100.0 or h_m > 1e4 or el_rad <= 0.0:
        return 0.0
    hgt = max(h_m, 0.0)
    pres = 1013.25 * (1.0 - 2.2557e-5 * hgt) ** 5.2568
    temp = 15.0 - 6.5e-3 * hgt + 273.16
    e = 6.108 * humidity * math.exp((17.15 * temp - 4684.0) / (temp - 38.45))
    sin_el = math.sin(el_rad)
    trph = 0.0022768 * pres / (1.0 - 0.00266 * math.cos(2.0 * lat_rad) - 0.00028 * hgt / 1e3) / sin_el
    trpw = 0.002277 * (1255.0 / temp + 0.05) * e / sin_el
    return trph + trpw


def rot_earth(v, angle: float, dtype=np.float64) -> np.ndarray:
    """R3(angle) v: coordinates in an ECEF frame rotated by +angle about z."""
    ca, sa = np.cos(dtype(angle)), np.sin(dtype(angle))
    v = np.asarray(v, dtype=dtype)
    return np.array([ca * v[0] + sa * v[1], -sa * v[0] + ca * v[1], v[2]], dtype=dtype)


def sagnac_approx_m(sat_ecef, rx_ecef) -> float:
    """Classic first-order Sagnac correction omega_e/c (x_s y_r - y_s x_r), metres."""
    return PZ90_OMEGA_E / C * (sat_ecef[0] * rx_ecef[1] - sat_ecef[1] * rx_ecef[0])


# --------------------------------------------------------------------------
# Ephemeris selection / input screening
# --------------------------------------------------------------------------
def _eph_age(eph: Ephemeris, t_s: float, date: _dt.date | None) -> float:
    """t - tb in seconds; uses the calendar dates when both are known."""
    if date is not None and eph.date is not None:
        return (date - eph.date).days * SECONDS_PER_DAY + (t_s - eph.tb_s)
    return wrap_day_delta(t_s - eph.tb_s)


def select_ephemeris(
    ephemerides: Iterable[Ephemeris], slot: int, t_s: float, date: _dt.date | None = None
) -> Ephemeris | None:
    """The ephemeris of ``slot`` whose tb is nearest to GLONASS time ``t_s``."""
    best, best_age = None, math.inf
    for e in ephemerides:
        if e.slot != slot:
            continue
        age = abs(_eph_age(e, t_s, date))
        if age < best_age:
            best, best_age = e, age
    return best


def _ifb_for(ifb, k: int | None) -> float:
    if ifb is None or k is None:
        return 0.0
    if isinstance(ifb, Mapping):
        return float(ifb.get(k, 0.0))
    if len(ifb) != N_CHANNELS:
        raise PVTError(BAD_INPUT, f"ifb_m sequence must have {N_CHANNELS} entries (k = -7..+6)")
    return float(ifb[k - K_MIN])


def _pseudorange(obs: Observation, t_rx: float) -> float:
    have_p = obs.pseudorange_m is not None
    have_t = obs.transmit_time_s is not None
    if have_p == have_t:
        raise PVTError(BAD_INPUT, f"slot {obs.slot}: give exactly one of pseudorange_m / transmit_time_s")
    if have_p:
        return float(obs.pseudorange_m)
    return C * wrap_day_delta(t_rx - float(obs.transmit_time_s))


# --------------------------------------------------------------------------
# 4x4 Cholesky (mirrors the C port)
# --------------------------------------------------------------------------
def _cholesky(n: np.ndarray, dtype) -> np.ndarray:
    m = n.shape[0]
    L = np.zeros_like(n)
    tol = dtype(1e3) * np.finfo(dtype).eps * max(dtype(np.max(np.diag(n))), dtype(1))
    for j in range(m):
        s = n[j, j] - np.sum(L[j, :j] * L[j, :j])
        if not s > tol:
            raise PVTError(SINGULAR_GEOMETRY, "normal matrix is singular (degenerate satellite geometry)")
        L[j, j] = np.sqrt(s)
        for i in range(j + 1, m):
            L[i, j] = (n[i, j] - np.sum(L[i, :j] * L[j, :j])) / L[j, j]
    return L


def _chol_solve(L: np.ndarray, b: np.ndarray) -> np.ndarray:
    m = L.shape[0]
    y = np.zeros_like(b)
    for i in range(m):
        y[i] = (b[i] - np.sum(L[i, :i] * y[:i])) / L[i, i]
    x = np.zeros_like(b)
    for i in range(m - 1, -1, -1):
        x[i] = (y[i] - np.sum(L[i + 1 :, i] * x[i + 1 :])) / L[i, i]
    return x


def _chol_inverse(L: np.ndarray) -> np.ndarray:
    m = L.shape[0]
    inv = np.zeros_like(L)
    eye = np.eye(m, dtype=L.dtype)
    for j in range(m):
        inv[:, j] = _chol_solve(L, eye[:, j])
    return inv


def _fde_pick(G, v, w, n_cand: int, sse: float, limit: float, dmax: float) -> int:
    """Single-fault identification (module notes step 9; the C port's fde_pick, same two passes):
    the row among the first ``n_cand`` whose exclusion lowers the SSE most (r_i = w_i v_i^2 /
    (1 - h_i)), unless another row whose exclusion would also restore consistency (sse - r <= limit)
    moves the solution (dx_i = N^-1 g_i w_i v_i / (1 - h_i), position part) further than ``dmax``
    from it -- then -1. Whether the best restores consistency is the re-solve's check (a gross
    error's linear prediction is far off while its exclusion is plainly right)."""
    G = np.asarray(G, dtype=np.float64)
    v = np.asarray(v, dtype=np.float64)
    w = np.asarray(w, dtype=np.float64)
    m = G.shape[0]
    N = np.zeros((4, 4))
    for i in range(4):
        for j in range(4):
            acc = 0.0
            for k in range(m):
                acc += G[k, i] * w[k] * G[k, j]
            N[i, j] = acc
    try:
        L = _cholesky(N, np.float64)
    except PVTError:
        return -1
    best, rb, db = -1, -1.0, np.zeros(3)
    for pass_ in (0, 1):
        for i in range(n_cand):
            t = _chol_solve(L, G[i].copy())
            h = float(np.sum(G[i] * t)) * w[i]
            if not 1.0 - h > 1e-9:
                continue  # a critical satellite: its fault does not show, its exclusion is no test
            r = w[i] * v[i] * v[i] / (1.0 - h)
            f = w[i] * v[i] / (1.0 - h)
            if pass_ == 0:
                if r > rb:
                    rb, best, db = r, i, t[:3] * f
            elif i != best and sse - r <= limit:
                if float(np.sum((t[:3] * f - db) ** 2)) > dmax * dmax:
                    return -1
        if pass_ == 0 and best < 0:
            return -1
    return best


def _row_to_prep(info, row: int) -> int:
    """The prep index of used row ``row`` (_evaluate writes the used rows in prep order); -1 for -1."""
    if row < 0:
        return -1
    for i, (_p, used, *_r) in enumerate(info):
        if used:
            if row == 0:
                return i
            row -= 1
    return -1


# --------------------------------------------------------------------------
# Solver
# --------------------------------------------------------------------------
@dataclass
class _Prep:
    obs: Observation
    eph: Ephemeris
    k: int | None
    p_corr: float  # P + c dt_sv - IFB
    t_tx: float
    dt_sv: float
    age: float
    pos: np.ndarray
    vel: np.ndarray


def _as_eph_lookup(ephemerides, t_rx: float, date):
    if isinstance(ephemerides, Mapping):
        return lambda slot: ephemerides.get(slot)
    ephs = list(ephemerides)
    return lambda slot: select_ephemeris(ephs, slot, t_rx, date)


def _prepare(observations, ephemerides, t_rx, date, cfg: PVTConfig):
    lookup = _as_eph_lookup(ephemerides, t_rx, date)
    preps: list[_Prep] = []
    excluded: dict[int, str] = {}
    stale: list[tuple[int, float]] = []
    seen: set[int] = set()
    for obs in observations:
        if obs.slot in seen:
            raise PVTError(BAD_INPUT, f"duplicate observation for slot {obs.slot}")
        seen.add(obs.slot)
        eph = lookup(obs.slot)
        if eph is None:
            excluded[obs.slot] = "no ephemeris"
            continue
        if eph.slot != obs.slot:
            raise PVTError(BAD_INPUT, f"observation slot {obs.slot} paired with ephemeris of slot {eph.slot}")
        k = obs.k if obs.k is not None else eph.freq_num
        if obs.k is not None and eph.freq_num is not None and obs.k != eph.freq_num:
            raise PVTError(
                BAD_INPUT, f"slot {obs.slot}: observation k={obs.k} but ephemeris k={eph.freq_num}"
            )
        if not cfg.use_unhealthy and not eph.healthy():
            excluded[obs.slot] = "unhealthy"
            continue
        p = _pseudorange(obs, t_rx)
        t_sv = t_rx - p / C
        dt1 = clock_bias(eph, t_sv)
        t_tx = t_sv - dt1
        dt_sv = clock_bias(eph, t_tx)
        age = _eph_age(eph, t_tx, date)
        if abs(age) > cfg.max_eph_age_s:
            # stale for this epoch: drop this satellite only (as RTKLIB's selgeph); solve_pvt
            # raises EPHEMERIS_AGE if that leaves fewer than 4
            excluded[obs.slot] = "ephemeris age"
            stale.append((obs.slot, age))
            continue
        pos, vel, _ = sat_state(eph, t_tx, step_s=cfg.step_s)
        p_corr = p + C * dt_sv - _ifb_for(cfg.ifb_m, k)
        preps.append(_Prep(obs, eph, k, p_corr, t_tx % SECONDS_PER_DAY, dt_sv, age, pos, vel))
    return preps, excluded, stale


def _weight(cfg: PVTConfig, el: float, cn0: float | None, fine: bool) -> float:
    if not fine or cfg.weighting == "equal":
        return 1.0 / (cfg.sigma_m * cfg.sigma_m)
    s = max(math.sin(el), 1e-3)
    var = cfg.sigma_m * cfg.sigma_m / (s * s)
    if cfg.weighting == "elevation_cn0" and cn0 is not None:
        var *= 10.0 ** ((45.0 - cn0) / 10.0)
    elif cfg.weighting not in ("elevation", "elevation_cn0"):
        raise PVTError(BAD_INPUT, f"unknown weighting {cfg.weighting!r}")
    return 1.0 / var


def _evaluate(preps, x, cfg: PVTConfig, fine: bool, dtype, skip: int = -1):
    """Linearise at x. Returns rows for the used satellites plus per-sat diagnostics.
    preps[skip] (the residual-excluded satellite) is evaluated but not used."""
    c = dtype(C)
    w_e = dtype(PZ90_OMEGA_E)
    r = x[:3]
    b = x[3]
    geo = None
    if fine:
        lat, lon, h = ecef_to_geodetic(np.asarray(r, dtype=np.float64), cfg.ellipsoid)
        geo = (lat, lon, h)
    rows, resid, weights, info = [], [], [], []
    aid = cfg.height_aid_m is not None
    if aid and not fine:
        geo = ecef_to_geodetic(np.asarray(r, dtype=np.float64), cfg.ellipsoid)
    for i, p in enumerate(preps):
        rs = np.asarray(p.pos, dtype=dtype)
        tau = np.sqrt(np.sum((rs - r) ** 2)) / c
        for _ in range(2):
            rs_rot = rot_earth(rs, w_e * tau, dtype)
            tau = np.sqrt(np.sum((rs_rot - r) ** 2)) / c
        d = rs_rot - r
        rho = np.sqrt(np.sum(d * d))
        e = d / rho
        el = az = math.nan
        tropo = 0.0
        used = i != skip
        if fine:
            az, el = azel(geo[0], geo[1], np.asarray(e, dtype=np.float64))
            if el < math.radians(cfg.elevation_mask_deg):
                used = False
            if cfg.troposphere:
                tropo = tropo_saastamoinen(geo[0], geo[2], el)
        v = dtype(p.p_corr) - rho - b - dtype(tropo)
        wgt = _weight(cfg, el, p.obs.cn0_dbhz, fine) if used else 0.0
        info.append((p, used, el, az, float(v), float(tropo), rs_rot, e, wgt))
        if used:
            rows.append(np.array([-e[0], -e[1], -e[2], dtype(1)], dtype=dtype))
            resid.append(v)
            weights.append(dtype(wgt))
    if aid:
        # height pseudo-measurement, the last row: d(h)/d(r) = the ellipsoid normal at r
        cl = math.cos(geo[0])
        nrm = np.array([cl * math.cos(geo[1]), cl * math.sin(geo[1]), math.sin(geo[0])])
        rows.append(np.array([nrm[0], nrm[1], nrm[2], 0.0], dtype=dtype))
        resid.append(dtype(cfg.height_aid_m - geo[2]))
        weights.append(dtype(1.0 / (cfg.height_aid_sigma_m * cfg.height_aid_sigma_m)))
    return rows, resid, weights, info, geo


def _normal_solve(rows, resid, weights, dtype):
    G = np.array(rows, dtype=dtype)
    v = np.array(resid, dtype=dtype)
    W = np.array(weights, dtype=dtype)
    N = (G.T * W) @ G
    L = _cholesky(N, dtype)
    return _chol_solve(L, (G.T * W) @ v), G


def solve_pvt(
    observations: Sequence[Observation],
    ephemerides: Iterable[Ephemeris] | Mapping[int, Ephemeris],
    receiver_time_s: float,
    *,
    date: _dt.date | None = None,
    config: PVTConfig | None = None,
    dtype=np.float64,
) -> PVTSolution:
    """Single-epoch weighted-least-squares PVT (see the module notes for the algorithm).

    Parameters
    ----------
    observations
        One :class:`Observation` per tracked satellite.
    ephemerides
        Either ``{slot: Ephemeris}`` or any iterable of ephemerides (the one with tb
        nearest the receiver time is used per slot).
    receiver_time_s
        Receiver clock at reception, GLONASS seconds of day.
    date
        Optional Moscow-time calendar date of ``receiver_time_s``'s GLONASS day.
        When given (and the ephemerides carry dates) the ephemeris age check is done
        on absolute time, catching wrong-day ephemerides.
    dtype
        ``np.float64`` for real use. ``np.float32`` runs the range/least-squares
        arithmetic in single precision -- only to demonstrate why the firmware must
        use double.

    Raises
    ------
    PVTError
        With ``.code`` one of the status codes in the module notes.
    """
    cfg = config or PVTConfig()
    t_rx = float(receiver_time_s)
    preps, excluded0, stale = _prepare(observations, ephemerides, t_rx, date, cfg)
    aid = cfg.height_aid_m is not None
    n_min = 3 if aid else 4
    if len(preps) < n_min:
        if stale:
            slot, age = stale[0]
            raise PVTError(
                EPHEMERIS_AGE,
                f"slot {slot}: transmit time is {age:+.0f} s from ephemeris tb "
                f"(limit {cfg.max_eph_age_s:.0f} s) -- wrong receiver time or stale ephemeris; "
                f"{len(preps)} usable satellites left",
                slot=slot,
                age_s=age,
                excluded=dict(excluded0),
            )
        raise PVTError(
            TOO_FEW_SATELLITES, f"{len(preps)} usable satellites (need {n_min})", excluded=dict(excluded0)
        )

    # Precision-study mode (dtype != float64): the 1e-4 m tolerance is below the
    # float32 resolution of the ranges, so run out the iterations instead of raising.
    study = np.dtype(dtype) != np.dtype(np.float64)
    x = np.zeros(4, dtype=dtype)
    if cfg.x0 is not None:
        x[:3] = np.asarray(cfg.x0, dtype=dtype)
    elif aid:
        # the height row needs a point with a meaningful normal: start on the surface below the
        # mean satellite direction instead of at the Earth centre
        u = np.sum([p.pos for p in preps], axis=0)
        x[:3] = np.asarray((ELLIPSOIDS[cfg.ellipsoid][0] + cfg.height_aid_m) * u / np.linalg.norm(u), dtype=dtype)
    st = {"iterations": 0, "converged": True}

    def attempt(x, skip, phases):
        """Steps 4-9 with preps[skip] (if >= 0) left out; returns (x, sol, info, worst-or-None)."""
        excluded = dict(excluded0)
        for fine, tol in phases:
            for it in range(cfg.max_iter + 1):
                if it == cfg.max_iter:
                    if study:
                        st["converged"] = False
                        break
                    raise PVTError(
                        NO_CONVERGENCE,
                        f"{'fine' if fine else 'coarse'} phase did not converge in {cfg.max_iter} iterations",
                    )
                rows, resid, weights, _, _ = _evaluate(preps, x, cfg, fine, dtype, skip)
                if len(rows) < 4:
                    below = [p.obs.slot for p, used, *_ in _evaluate(preps, x, cfg, fine, dtype, skip)[3] if not used]
                    raise PVTError(
                        TOO_FEW_SATELLITES,
                        f"{len(rows) - aid} satellites above the {cfg.elevation_mask_deg:g} deg mask (need {n_min})",
                        below_mask=below,
                        excluded=dict(excluded),
                    )
                dx, _ = _normal_solve(rows, resid, weights, dtype)
                x = (x + dx).astype(dtype)
                st["iterations"] += 1
                if float(np.sqrt(np.sum(dx.astype(np.float64) ** 2))) < tol:
                    break

        # Final evaluation at the solution: post-fit residuals and diagnostics.
        rows, resid, weights, info, geo = _evaluate(preps, x, cfg, True, dtype, skip)
        if len(rows) < 4:
            raise PVTError(TOO_FEW_SATELLITES, "fewer than 4 satellites above the mask at the solution")
        G64 = np.array(rows, dtype=np.float64)
        W64 = np.array(weights, dtype=np.float64)
        L = _cholesky(G64.T @ G64, np.float64)
        Q = _chol_inverse(L)
        lat, lon, h = geo
        R = enu_matrix(lat, lon)
        Qenu = R @ Q[:3, :3] @ R.T
        gdop = math.sqrt(float(np.trace(Q)))
        pdop = math.sqrt(float(Q[0, 0] + Q[1, 1] + Q[2, 2]))
        hdop = math.sqrt(float(Qenu[0, 0] + Qenu[1, 1]))
        vdop = math.sqrt(float(Qenu[2, 2]))
        tdop = math.sqrt(float(Q[3, 3]))

        sats: dict[int, SatInfo] = {}
        residuals: dict[int, float] = {}
        for i, (p, used, el, az, v, tropo, rs_rot, e, wgt) in enumerate(info):
            slot = p.obs.slot
            rs64 = np.asarray(rs_rot, dtype=np.float64)
            sats[slot] = SatInfo(
                slot=slot,
                k=p.k,
                used=used,
                elevation_deg=math.degrees(el),
                azimuth_deg=math.degrees(az),
                residual_m=v,
                sagnac_m=float(
                    np.linalg.norm(rs64 - np.asarray(x[:3], np.float64))
                    - np.linalg.norm(p.pos - np.asarray(x[:3], np.float64))
                ),
                tropo_m=tropo,
                sat_clock_s=p.dt_sv,
                eph_age_s=p.age,
                transmit_time_s=p.t_tx,
                sat_pos_m=rs64,
                weight=wgt,
                cn0_dbhz=p.obs.cn0_dbhz,
            )
            if used:
                residuals[slot] = v
            else:
                excluded.setdefault(slot, "residual" if i == skip else "below elevation mask")

        n_used = len(residuals)
        n_rows = len(rows)  # n_used, + the height row when aided
        vw = np.array([residuals[s] for s in residuals] + ([float(resid[-1])] if aid else []))
        sigma0 = math.sqrt(float(np.sum(W64 * vw * vw)) / (n_rows - 4)) if n_rows > 4 else None
        ecef = np.asarray(x[:3], dtype=np.float64)
        b = float(x[3])
        sol = PVTSolution(
            ecef_m=ecef,
            clock_bias_s=b / C,
            lat_deg=math.degrees(lat),
            lon_deg=math.degrees(lon),
            height_m=h,
            time_s=(t_rx - b / C) % SECONDS_PER_DAY,
            gdop=gdop,
            pdop=pdop,
            hdop=hdop,
            vdop=vdop,
            tdop=tdop,
            iterations=st["iterations"],
            n_used=n_used,
            residuals_m=residuals,
            sats=sats,
            excluded=excluded,
            sigma0_m=sigma0,
            date=date,
            height_aided=aid,
            extra={"converged": st["converged"], "dtype": np.dtype(dtype).name},
        )

        if pdop > cfg.max_pdop:
            raise PVTError(SINGULAR_GEOMETRY, f"PDOP {pdop:.1f} exceeds {cfg.max_pdop:g}", solution=sol)
        # fault detection (module notes step 9): bad = (worst slot, its |residual|, SSE, dof) or None
        bad, pick = None, -1
        dof = n_rows - 4
        if dof > 0:
            ws = max(residuals, key=lambda s: abs(residuals[s]))
            sse = float(np.sum(W64 * vw * vw))
            if abs(residuals[ws]) > cfg.max_residual_m or (cfg.raim_scale > 0 and sse > raim_limit(cfg, dof)):
                bad = (ws, abs(residuals[ws]), sse, dof)
                if dof >= 2:
                    if cfg.raim_scale > 0:
                        v_rows = np.array([float(r_) for r_ in resid], dtype=np.float64)
                        pick = _row_to_prep(info, _fde_pick(G64, v_rows, W64, n_rows - aid, sse,
                                                            raim_limit(cfg, dof - 1), cfg.raim_ambiguity_m))
                    else:  # the chi-square tests off: the largest weighted residual w v^2
                        best = -1.0
                        for i, (p, used, _el, _az, v, *_r, wgt) in enumerate(info):
                            if used and wgt * v * v > best:
                                pick, best = i, wgt * v * v
        if bad is None and not cfg.height_limits_m[0] <= h <= cfg.height_limits_m[1]:
            raise PVTError(IMPLAUSIBLE_SOLUTION, f"height {h:.0f} m outside {cfg.height_limits_m}", solution=sol)
        return x, sol, info, bad, pick

    x, sol, info, bad, pick = attempt(x, -1, ((False, cfg.coarse_tol_m), (True, cfg.tol_m)))
    skip, first_err = -1, None
    while True:
        vbad, vpick = None, -1
        # the velocity test runs on a consistent position -- and on an inconsistent one the position
        # test could not attribute (first pass, chi-square tests on): a ramp's pseudorange error spreads
        # over a high-leverage geometry, its Doppler error does not (the fault case pr_ramp)
        if bad is None or (skip < 0 and pick < 0 and cfg.raim_scale > 0):
            try:
                vbad, vpick = _velocity(sol, info, cfg)
            except PVTError:
                if bad is None:
                    raise  # (asked only for the identification: the position failure stands)
        if bad is None and vbad is None:
            return sol
        if bad is not None:
            nxt = pick if pick >= 0 else (vpick if vbad is not None else -1)
        else:
            bad, nxt = vbad, vpick
        slot, value, sse, dof, domain = bad if len(bad) == 5 else (*bad, "position")
        if first_err is None:
            if domain == "position":
                msg = (f"post-fit residual {sol.residuals_m[slot]:+.1f} m on slot {slot} (weighted SSE "
                       f"{sse:.1f}, limit {raim_limit(cfg, dof):.1f} for {dof} dof, max_residual_m "
                       f"{cfg.max_residual_m:g}) -- inconsistent observations, receiver time or ephemeris")
            else:
                msg = (f"range-rate residual {value:.2f} m/s on slot {slot} (SSE {sse:.1f}, limit "
                       f"{raim_limit(cfg, dof):.1f} for {dof} dof) -- a carrier / frequency fault")
            first_err = PVTError(RESIDUALS, msg, slot=slot, solution=sol, domain=domain)
        if skip >= 0 or nxt < 0:
            raise first_err
        # single-fault exclusion: re-run the fine phase from here without it; the rest must pass every
        # check (position and velocity), else the first error stands
        skip = nxt
        try:
            x, sol, info, bad, pick = attempt(x, skip, ((True, cfg.tol_m),))
        except PVTError:
            raise first_err from None


def _rr_row(p: _Prep, e, rs_rot, ecef):
    """Step 10's range-rate row of one satellite at receiver position ``ecef``: (e as float64, the
    light-time-rate factor g = 1 / (1 - beta), y = Pdot + c gamma_n - e . R3 v_s g).  The model is
    ``y = -g e . v_r + c ddtr``.  ``p.k`` must be known."""
    e64 = np.asarray(e, dtype=np.float64)
    tau = float(np.linalg.norm(np.asarray(rs_rot, np.float64) - ecef)) / C
    ang = PZ90_OMEGA_E * tau
    vs = rot_earth(p.vel, ang)
    # d/dtau of R3(w tau) r_s = w * R3'(w tau) r_s  (light-time rate term)
    ca, sa = math.cos(ang), math.sin(ang)
    px, py = float(p.pos[0]), float(p.pos[1])
    drot = PZ90_OMEGA_E * np.array([-sa * px + ca * py, -ca * px - sa * py, 0.0])
    beta = (float(e64 @ drot) - float(e64 @ vs)) / C
    pdot = -C * p.obs.doppler_hz / channel_frequency(p.k)
    g = 1.0 / (1.0 - beta)
    return e64, g, pdot + C * p.eph.gamma_n - float(e64 @ vs) * g


@dataclass
class LinRow:
    """One satellite linearised at a receiver state (:func:`linearize`)."""

    slot: int
    k: int | None
    used: bool             # above the elevation mask (screened satellites never get a row)
    elevation_rad: float
    azimuth_rad: float
    los: np.ndarray        # unit vector receiver -> satellite (rotated to the reception frame), ECEF
    residual_m: float      # Pc - rho - b - T at the state: the pseudorange innovation
    weight: float          # 1 / sigma^2 of the snapshot's weighting model (0 when not used)
    cn0_dbhz: float | None
    has_rr: bool           # a Doppler and k: the range-rate row below is valid
    rr_g: float = 1.0      # model: rr_y = -rr_g los . v_r + c ddtr
    rr_y: float = 0.0


def prepare(observations, ephemerides, receiver_time_s: float, *, date: _dt.date | None = None,
            config: PVTConfig | None = None):
    """Steps 1-3 for :func:`linearize` (screening, transmit time, satellite state, corrected
    pseudorange): an opaque ``(preps, excluded)`` that does not depend on the receiver state."""
    preps, excluded, _stale = _prepare(observations, ephemerides, float(receiver_time_s), date,
                                       config or PVTConfig())
    return preps, excluded


def linearize(
    observations: Sequence[Observation],
    ephemerides: Iterable[Ephemeris] | Mapping[int, Ephemeris],
    receiver_time_s: float,
    x,
    *,
    date: _dt.date | None = None,
    config: PVTConfig | None = None,
    prepared=None,
):
    """Steps 1-3 and the fine evaluation of steps 4-8 (elevation mask, troposphere, weights) at the
    receiver state ``x`` = [X, Y, Z, b] (m), plus step 10's range-rate row per satellite: what a
    navigation filter (:mod:`glonass.nav_kf`) needs, with exactly the snapshot solver's satellite model.
    ``config.height_aid_m`` is ignored.  ``prepared``: :func:`prepare`'s result for the same epoch (steps
    1-3 do not depend on x).  Returns ``(rows, excluded, geo)``: one :class:`LinRow` per prepared
    satellite in observation order, the screened slots with their reason, and (lat, lon, h) at x.
    The C port is pvt.c ``pvt_linearize``."""
    cfg = config or PVTConfig()
    if cfg.height_aid_m is not None:
        cfg = replace(cfg, height_aid_m=None)
    t_rx = float(receiver_time_s)
    if prepared is None:
        prepared = prepare(observations, ephemerides, t_rx, date=date, config=cfg)
    preps, excluded = prepared
    x4 = np.asarray(x, dtype=np.float64)
    _rows, _resid, _w, info, geo = _evaluate(preps, x4, cfg, True, np.float64)
    out = []
    for p, used, el, az, v, _tropo, rs_rot, e, wgt in info:
        r = LinRow(p.obs.slot, p.k, used, el, az, np.asarray(e, dtype=np.float64), float(v), float(wgt),
                   p.obs.cn0_dbhz, p.obs.doppler_hz is not None and p.k is not None)
        if r.has_rr:
            _e, r.rr_g, r.rr_y = _rr_row(p, e, rs_rot, x4[:3])
        out.append(r)
    return out, excluded, geo


def _velocity(sol: PVTSolution, info, cfg: PVTConfig):
    """Step 10: velocity and clock drift from Doppler into ``sol`` (when every used satellite has
    one and there are >= 4), the range-rate residuals, and the velocity test: returns
    ``(bad, pick)`` -- bad = (worst slot, its |residual| m/s, SSE, dof, "velocity") or None."""
    ecef = sol.ecef_m
    sats = sol.sats
    dop = [(i, p, e, rs_rot, wgt) for i, (p, used, _el, _az, _v, _t, rs_rot, e, wgt) in enumerate(info) if used]
    bad, pick = None, -1
    # Velocity from Doppler (one linear WLS step on the final geometry).
    if all(p.obs.doppler_hz is not None for _i, p, *_ in dop) and len(dop) >= 4:
        rows_v, y, wv = [], [], []
        for _i, p, e, _rs, wgt in dop:
            if p.k is None:
                raise PVTError(BAD_INPUT, f"slot {p.obs.slot}: Doppler needs the channel k")
            e64, g, yi = _rr_row(p, e, _rs, ecef)
            rows_v.append([-e64[0] * g, -e64[1] * g, -e64[2] * g, 1.0])
            y.append(yi)
            wv.append(wgt)
        f = cfg.sigma_m * cfg.sigma_m / (cfg.sigma_rr_mps * cfg.sigma_rr_mps)
        vrow = sol.height_aided and cfg.height_aid_vsigma_mps > 0
        if vrow:
            # the vertical velocity held at 0 (seen live: height-aided 4-satellite fixes gave speeds of
            # 486 m/s at the 99th percentile, 10 km/s at worst, for an antenna that did not move)
            lat, lon = math.radians(sol.lat_deg), math.radians(sol.lon_deg)
            cl = math.cos(lat)
            rows_v.append([cl * math.cos(lon), cl * math.sin(lon), math.sin(lat), 0.0])
            y.append(0.0)
            wv.append(1.0 / (cfg.height_aid_vsigma_mps * cfg.height_aid_vsigma_mps * f))
        Gv = np.array(rows_v)
        Wv = np.array(wv)
        Lv = _cholesky((Gv.T * Wv) @ Gv, np.float64)
        sv = _chol_solve(Lv, (Gv.T * Wv) @ np.array(y))
        sol.velocity_mps = sv[:3].copy()
        sol.clock_drift = float(sv[3]) / C
        post = np.array(y) - Gv @ sv
        for (_i, p, *_), r_ in zip(dop, post):
            sats[p.obs.slot].range_rate_residual_mps = float(r_)
        nv = len(dop)
        m = nv + (1 if vrow else 0)
        if m > 4 and cfg.raim_scale > 0:
            sse = float(np.sum(Wv * post * post))
            if sse * f > raim_limit(cfg, m - 4):
                k = int(np.argmax(np.abs(post[:nv])))
                bad = (dop[k][1].obs.slot, float(abs(post[k])), sse * f, m - 4, "velocity")
                if m - 4 >= 2:
                    row = _fde_pick(Gv, post, Wv, nv, sse, raim_limit(cfg, m - 5) / f, cfg.raim_ambiguity_mps)
                    pick = -1 if row < 0 else dop[row][0]
    return bad, pick


# --------------------------------------------------------------------------
# Time-only solution at a held position (timing mode)
# --------------------------------------------------------------------------
#: 1-sigma code noise of a block-fitted pseudorange at 45 dB-Hz (m): the tracker's 1 Hz carrier-aided DLL
#: with 0.5-chip early-late spacing gives sqrt(B d / (2 C/N0)) = 2.8e-3 chip = 1.65 m per loop time constant,
#: and the 1 s measurement block spans ~4 of them.  Scaled by 10^((45 - C/N0) / 20); 40 dB-Hz when unknown.
TIME_NOISE_M = 0.8
TIME_NOISE_CN0_DEFAULT = 40.0
#: smallest held-position sigma the solver takes (m): keeps the prior rows of the normal matrix finite
TIME_POS_SIGMA_MIN_M = 0.01
#: observations taken (the first ones): the C port's arrays sit on the firmware's deepest stack path (pvt.h)
TIME_MAX_SATS = 10


@dataclass
class TimeSolution:
    """A time-only solution at a held position (:func:`solve_time`)."""

    clock_bias_s: float      # receiver clock - GLONASS time
    time_s: float            # GLONASS time of reception, seconds of day, [0, 86400)
    sigma_s: float           # stated 1-sigma of time_s / clock_bias_s
    sigma_pos_s: float       # the part of sigma_s the held position causes (the same every epoch: not to average)
    n_used: int
    dof: int                 # n_used - 1 (0: one satellite, nothing to cross-check)
    sse: float               # weighted SSE of the solution model, the position prior included (chi-square, dof)
    sse_limit: float         # raim_limit(dof) (0 when dof == 0)
    residuals_m: dict[int, float]
    sats: dict[int, SatInfo]
    excluded: dict[int, str]
    position_ecef: np.ndarray
    position_sigma_m: float
    dx_m: np.ndarray         # the position offset the data and the prior suggest (not applied)
    clock_drift: float | None = None   # s/s, from the range rates at the (static) held position
    sigma_drift: float | None = None
    sse_rr: float | None = None        # range-rate SSE (chi-square units), dof n_doppler - 1
    min_elevation_deg: float = 0.0
    status: int = OK
    extra: dict = field(default_factory=dict)


def _noise_var(cn0: float | None) -> float:
    c = TIME_NOISE_CN0_DEFAULT if cn0 is None else cn0
    s = TIME_NOISE_M * 10.0 ** ((45.0 - c) / 20.0)
    return s * s


def _time_lin(rows, z, ws, wt, sp2):
    """One linear solve of the time-only model z = g . x + e at the held position (x = [dx, b], the position
    offset with the prior dx ~ N(0, sp2 I)): (x, residuals, SSE incl. the prior, var(b) under the stated
    weights wt).  Mirrors pvt.c time_lin (same summation order)."""
    m = len(rows)
    N = np.zeros((4, 4))
    Nt = np.zeros((4, 4))
    rhs = np.zeros(4)
    for i in range(3):
        N[i, i] = 1.0 / sp2
        Nt[i, i] = 1.0 / sp2
    for k in range(m):
        g = rows[k]
        for i in range(4):
            rhs[i] += g[i] * ws[k] * z[k]
            for j in range(4):
                N[i, j] += g[i] * ws[k] * g[j]
                Nt[i, j] += g[i] * wt[k] * g[j]
    L = _cholesky(N, np.float64)
    x = _chol_solve(L, rhs)
    v = [z[k] - float(rows[k][0] * x[0] + rows[k][1] * x[1] + rows[k][2] * x[2] + rows[k][3] * x[3]) for k in range(m)]
    sse = 0.0
    for k in range(m):
        sse += ws[k] * v[k] * v[k]
    sse += float(x[0] * x[0] + x[1] * x[1] + x[2] * x[2]) / sp2
    Lt = _cholesky(Nt, np.float64)
    e3 = np.array([0.0, 0.0, 0.0, 1.0])
    var_b = float(_chol_solve(Lt, e3)[3])
    return x, v, sse, var_b


def _drift_lin(y, w5, f):
    """Clock drift (m/s) as the weighted mean of the per-satellite range-rate terms y (static receiver), its
    range-rate SSE in chi-square units (weights w5 * f) and the residuals."""
    sw = swy = 0.0
    for k in range(len(y)):
        sw += w5[k]
        swy += w5[k] * y[k]
    d = swy / sw
    r = [y[k] - d for k in range(len(y))]
    sse = 0.0
    for k in range(len(y)):
        sse += w5[k] * r[k] * r[k]
    return d, r, sse * f, sw


def solve_time(
    observations: Sequence[Observation],
    ephemerides: Iterable[Ephemeris] | Mapping[int, Ephemeris],
    receiver_time_s: float,
    position_ecef,
    position_sigma_m: float,
    *,
    date: _dt.date | None = None,
    config: PVTConfig | None = None,
) -> TimeSolution:
    """Time-only solution at a held (surveyed / entered) position -- the receiver clock bias from >= 1 satellite.

    The position is known to ``position_sigma_m`` (1-sigma along any line, isotropic), so each satellite's
    corrected pseudorange minus the geometric range to the held position is a measurement of the clock bias
    b.  Steps 1-3 (screen, transmit time, satellite clock, ephemeris age, satellite state, Pc), the light-time
    / Sagnac rotation, elevation mask and Saastamoinen troposphere are exactly the PVT's (:func:`solve_pvt`;
    ionosphere uncorrected, as there).  Then, linearised once at the held position (|dx| ~ sigma << range:
    the linearisation error is ~sigma^2 / (2 rho), 0.2 mm at 100 m):

      model     z_i = Pc_i - rho_i - T_i = -e_i . dx + b + eps_i, with the position offset dx a parameter
                under the prior dx ~ N(0, sigma_p^2 I) (three prior rows): b is the generalised least-squares
                estimate with C = D + sigma_p^2 E E' -- the held position's error on each line of sight is
                correlated across satellites, as it should be (a one-sided sky sees nearly the same error on
                every line of sight, which the clock bias then absorbs: an independent per-satellite term would
                understate it by up to the satellite count).
      weights   solution / test: sigma_i^2 = (the PVT weight's sigma_m / sin el)^2 + noise^2, noise =
                TIME_NOISE_M x 10^((45 - C/N0)/20); the stated sigma uses (2 sigma_m / sin el)^2 + noise^2
                (the range error doubled for the elevation mix, as the fix-fed clock measurement does).
      sigma     var(b) of the stated model -- the range error, the noise, the held position on each line of
                sight --, x max(1, SSE / dof) when there is redundancy.  sigma_pos_s is the held position's share (var(b)
                less var(b) with the position known): the same error in every epoch, which a clock filter must
                not average down (firmware/gnss/timing.h, the correlated floor).  One satellite: var = sigma_1^2 +
                sigma_p^2 exactly, and NOTHING to cross-check -- a satellite fault or a wrong held position
                goes straight into the time; the receiver's integrity rules (firmware/gnss/fix.c) bound it.
      test      dof = n_used - 1 >= 1: any |residual| > max_residual_m or SSE (incl. the prior term) >
                raim_limit(dof) is inconsistent; the same on the range rates (below) with >= 2 Doppler rows.
                dof >= 2: every single exclusion is tried (a linear re-solve: the geometry does not move);
                the candidates that pass both tests are ranked by SSE + range-rate SSE, and the best is taken
                unless another passing one moves the bias more than raim_ambiguity_m (m) or the drift more
                than raim_ambiguity_mps -- then RESIDUALS (two explanations that disagree).  dof 1: detection
                only.
      drift     every used satellite with Doppler and k: y_i = Pdot_i + c gamma_n - e_i . R3 v_s / (1 - beta)
                (the PVT's range-rate model with the receiver velocity 0 -- a held position is a static
                antenna) = c ddtr; the weighted mean (PVT weights), stated sigma from 2 sigma_rr_mps / sin el,
                x max(1, SSE_rr / dof).

    Raises :class:`PVTError` (TOO_FEW_SATELLITES, EPHEMERIS_AGE, RESIDUALS, BAD_INPUT, SINGULAR_GEOMETRY)
    as :func:`solve_pvt` does; a RESIDUALS error carries the fitted solution in ``details["solution"]``.
    ``config.height_aid_m`` must be None (BAD_INPUT).  The C port is pvt.c ``pvt_solve_time``
    (tests/test_fw_time_solve.py holds the two together).
    """
    cfg = config or PVTConfig()
    if cfg.height_aid_m is not None:
        raise PVTError(BAD_INPUT, "height aiding makes no sense with the whole position held")
    t_rx = float(receiver_time_s)
    xh = np.asarray(position_ecef, dtype=np.float64)
    sp = max(float(position_sigma_m), TIME_POS_SIGMA_MIN_M)
    sp2 = sp * sp
    preps, excluded0, stale = _prepare(list(observations)[:TIME_MAX_SATS], ephemerides, t_rx, date, cfg)
    if not preps:
        if stale:
            slot, age = stale[0]
            raise PVTError(EPHEMERIS_AGE, f"slot {slot}: transmit time is {age:+.0f} s from ephemeris tb", slot=slot,
                           age_s=age, excluded=dict(excluded0))
        raise PVTError(TOO_FEW_SATELLITES, "no usable satellite", excluded=dict(excluded0))
    x = np.array([xh[0], xh[1], xh[2], 0.0])
    rows, z, w5, info, geo = _evaluate(preps, x, cfg, True, np.float64)
    used = [i for i, it in enumerate(info) if it[1]]
    if not used:
        raise PVTError(TOO_FEW_SATELLITES, f"no satellite above the {cfg.elevation_mask_deg:g} deg mask",
                       excluded=dict(excluded0))
    z = [float(v) for v in z]
    w5 = [float(v) for v in w5]
    rows = [np.asarray(r, dtype=np.float64) for r in rows]
    nv = [_noise_var(info[i][0].obs.cn0_dbhz) for i in used]
    ws = [1.0 / (1.0 / w5[k] + nv[k]) for k in range(len(used))]
    wt = [1.0 / (4.0 / w5[k] + nv[k]) for k in range(len(used))]
    f = cfg.sigma_m * cfg.sigma_m / (cfg.sigma_rr_mps * cfg.sigma_rr_mps)
    # range-rate terms (static receiver) for the drift: only when every used satellite has Doppler and k
    y = None
    if all(info[i][0].obs.doppler_hz is not None and info[i][0].k is not None for i in used):
        y = []
        for i in used:
            p, _u, _el, _az, _v, _t, rs_rot, e, _w = info[i]
            e64 = np.asarray(e, dtype=np.float64)
            tau = float(np.linalg.norm(np.asarray(rs_rot, np.float64) - xh)) / C
            ang = PZ90_OMEGA_E * tau
            vs = rot_earth(p.vel, ang)
            ca, sa = math.cos(ang), math.sin(ang)
            px, py = float(p.pos[0]), float(p.pos[1])
            drot = PZ90_OMEGA_E * np.array([-sa * px + ca * py, -ca * px - sa * py, 0.0])
            beta = (float(e64 @ drot) - float(e64 @ vs)) / C
            pdot = -C * p.obs.doppler_hz / channel_frequency(p.k)
            g = 1.0 / (1.0 - beta)
            y.append(pdot + C * p.eph.gamma_n - float(e64 @ vs) * g)

    def attempt(keep):
        """Solve with the used rows `keep` (indices into `used`): (x, v, sse, var_b, drift tuple or None,
        time-test bad?, rate-test bad?, worst (slot, value, domain))."""
        r_ = [rows[k] for k in keep]
        x_, v_, sse_, var_ = _time_lin(r_, [z[k] for k in keep], [ws[k] for k in keep], [wt[k] for k in keep], sp2)
        dof_ = len(keep) - 1
        bad_t = False
        worst = None
        if dof_ >= 1:
            kk = max(range(len(keep)), key=lambda q: abs(v_[q]))
            worst = (info[used[keep[kk]]][0].obs.slot, abs(v_[kk]), "position")
            bad_t = abs(v_[kk]) > cfg.max_residual_m or (cfg.raim_scale > 0 and sse_ > raim_limit(cfg, dof_))
        dr, bad_r = None, False
        if y is not None:
            d_, rr_, sse_rr_, sw_ = _drift_lin([y[k] for k in keep], [w5[k] for k in keep], f)
            dr = (d_, rr_, sse_rr_, sw_)
            if dof_ >= 1 and cfg.raim_scale > 0 and sse_rr_ > raim_limit(cfg, dof_):
                bad_r = True
                if not bad_t:
                    kk = max(range(len(keep)), key=lambda q: abs(rr_[q]))
                    worst = (info[used[keep[kk]]][0].obs.slot, abs(rr_[kk]), "velocity")
        return x_, v_, sse_, var_, dr, bad_t, bad_r, worst

    def var0(keep):
        """var(b) of the stated model with the position known to TIME_POS_SIGMA_MIN_M (the held position's share of
        the sigma is the rest)."""
        m0 = TIME_POS_SIGMA_MIN_M * TIME_POS_SIGMA_MIN_M
        return _time_lin([rows[k] for k in keep], [z[k] for k in keep], [ws[k] for k in keep], [wt[k] for k in keep],
                         m0)[3]

    allk = list(range(len(used)))
    res = attempt(allk)
    keep, excl_slot = allk, None
    if res[5] or res[6]:
        first = res
        if len(used) >= 3:
            passing = []
            for q in allk:
                kq = [k for k in allk if k != q]
                rq = attempt(kq)
                if not rq[5] and not rq[6]:
                    score = rq[2] + (rq[4][2] if rq[4] is not None else 0.0)
                    passing.append((score, q, kq, rq))
            best = min(passing, key=lambda t: (t[0], t[1])) if passing else None
            if best is not None:
                for score, q, kq, rq in passing:
                    if q == best[1]:
                        continue
                    if abs(rq[0][3] - best[3][0][3]) > cfg.raim_ambiguity_m or (
                            rq[4] is not None and abs(rq[4][0] - best[3][4][0]) > cfg.raim_ambiguity_mps):
                        best = None
                        break
            if best is not None:
                keep, res = best[2], best[3]
                excl_slot = info[used[best[1]]][0].obs.slot
        if excl_slot is None:
            sol = _time_solution(first, allk, used, info, xh, sp, t_rx, geo, excluded0, None, cfg, f, var0(allk))
            slot, value, domain = first[7]
            raise PVTError(RESIDUALS, f"time-only solution inconsistent ({domain}): slot {slot} {value:.2f}",
                           slot=slot, solution=sol, domain=domain)
    return _time_solution(res, keep, used, info, xh, sp, t_rx, geo, excluded0, excl_slot, cfg, f, var0(keep))


def _time_solution(res, keep, used, info, xh, sp, t_rx, geo, excluded0, excl_slot, cfg, f, var0) -> TimeSolution:
    x_, v_, sse_, var_, dr, _bt, _br, _w = res
    dof = len(keep) - 1
    s0 = sse_ / dof if dof >= 1 else 1.0
    sigma_m = math.sqrt(var_ * (s0 if s0 > 1.0 else 1.0))
    sigma_pos_m = math.sqrt((var_ - var0) * (s0 if s0 > 1.0 else 1.0)) if var_ > var0 else 0.0
    b = float(x_[3])
    excluded = dict(excluded0)
    sats: dict[int, SatInfo] = {}
    residuals: dict[int, float] = {}
    kept = {used[k]: q for q, k in enumerate(keep)}
    for i, (p, u, el, az, v, tropo, rs_rot, e, wgt) in enumerate(info):
        slot = p.obs.slot
        in_sol = i in kept
        sats[slot] = SatInfo(
            slot=slot, k=p.k, used=in_sol, elevation_deg=math.degrees(el), azimuth_deg=math.degrees(az),
            residual_m=v_[kept[i]] if in_sol else float(v) + float(np.dot(np.asarray(e, np.float64), x_[:3])) - b,
            sagnac_m=float(np.linalg.norm(np.asarray(rs_rot, np.float64) - xh) - np.linalg.norm(p.pos - xh)),
            tropo_m=tropo, sat_clock_s=p.dt_sv, eph_age_s=p.age, transmit_time_s=p.t_tx,
            sat_pos_m=np.asarray(rs_rot, dtype=np.float64), weight=wgt, cn0_dbhz=p.obs.cn0_dbhz,
            range_rate_residual_mps=(dr[1][kept[i]] if (dr is not None and in_sol) else None))
        if in_sol:
            residuals[slot] = v_[kept[i]]
        elif not u:
            excluded.setdefault(slot, "below elevation mask")
        elif slot == excl_slot:
            excluded[slot] = "residual"
    drift = sig_d = sse_rr = None
    if dr is not None:
        d_, _rr, sse_rr, sw = dr
        drift = d_ / C
        s0r = sse_rr / dof if dof >= 1 else 1.0
        sig_d = math.sqrt(4.0 / (f * sw) * (s0r if s0r > 1.0 else 1.0)) / C
    return TimeSolution(
        clock_bias_s=b / C, time_s=(t_rx - b / C) % SECONDS_PER_DAY, sigma_s=sigma_m / C, sigma_pos_s=sigma_pos_m / C,
        n_used=len(keep), dof=dof,
        sse=sse_, sse_limit=raim_limit(cfg, dof), residuals_m=residuals, sats=sats, excluded=excluded,
        position_ecef=xh.copy(), position_sigma_m=sp, dx_m=np.asarray(x_[:3], dtype=np.float64).copy(),
        clock_drift=drift, sigma_drift=sig_d, sse_rr=sse_rr,
        min_elevation_deg=min(math.degrees(info[used[k]][2]) for k in keep),
        extra={"lat_deg": math.degrees(geo[0]), "lon_deg": math.degrees(geo[1]), "height_m": geo[2]})


# --------------------------------------------------------------------------
# Synthetic observations (test truth and firmware test vectors)
# --------------------------------------------------------------------------
@dataclass
class SyntheticEpoch:
    observations: list[Observation]
    receiver_time_s: float  # receiver clock reading at reception (seconds of day)
    truth: dict  # per slot: t_tx, sat_pos_rot, geometric_m, sagnac_m, tropo_m, el_deg, ...


def _light_time(eph: Ephemeris, rx: np.ndarray, t_rx: float, step_s: float):
    """Solve |R3(w tau) r_s(t_rx - tau) - r_rx| = c tau by fixed-point iteration."""
    tau = 0.075
    for _ in range(20):
        pos, vel, _ = sat_state(eph, t_rx - tau, step_s=step_s)
        rot = rot_earth(pos, PZ90_OMEGA_E * tau)
        tau_new = float(np.linalg.norm(rot - rx)) / C
        if abs(tau_new - tau) < 1e-16:
            tau = tau_new
            break
        tau = tau_new
    pos, vel, _ = sat_state(eph, t_rx - tau, step_s=step_s)
    rot = rot_earth(pos, PZ90_OMEGA_E * tau)
    return tau, pos, vel, rot


def synthesize_observations(
    ephemerides: Iterable[Ephemeris] | Mapping[int, Ephemeris],
    rx_ecef,
    t_rx_s: float,
    *,
    rx_clock_bias_s: float = 0.0,
    rx_vel_mps=(0.0, 0.0, 0.0),
    rx_clock_drift: float = 0.0,
    elevation_mask_deg: float = 0.0,
    troposphere: bool = True,
    ifb_m=None,
    pseudorange_noise_m: float = 0.0,
    doppler_noise_hz: float = 0.0,
    rng: np.random.Generator | None = None,
    cn0_dbhz: float = 45.0,
    as_transmit_time: bool = False,
    doppler: bool = True,
    date: _dt.date | None = None,
    use_unhealthy: bool = False,
    step_s: float = DEFAULT_STEP_S,
) -> SyntheticEpoch:
    """Exact code/Doppler observations for a receiver at ``rx_ecef``.

    ``t_rx_s`` is the **true** GLONASS time of reception (seconds of day); the
    receiver clock reads ``t_rx_s + rx_clock_bias_s``. The geometric range is solved
    by light-time iteration including Earth rotation during the signal flight; the
    pseudorange is ``P = rho + c (dtr - dt_sv) + T + IFB (+ noise)``. The Doppler is
    the finite-difference derivative of the noiseless P(t) (+/-0.05 s about t_rx)
    converted with ``D = -Pdot f_k / c`` -- an independent check on the solver's
    analytic range-rate model. Satellites below ``elevation_mask_deg`` are omitted.
    """
    rx0 = np.asarray(rx_ecef, dtype=np.float64)
    vr = np.asarray(rx_vel_mps, dtype=np.float64)
    if isinstance(ephemerides, Mapping):
        ephs = list(ephemerides.values())
    else:
        allephs = list(ephemerides)
        slots = sorted({e.slot for e in allephs})
        ephs = [select_ephemeris(allephs, s, t_rx_s, date) for s in slots]
    lat, lon, h = ecef_to_geodetic(rx0)
    if (pseudorange_noise_m or doppler_noise_hz) and rng is None:
        raise ValueError("noise requested without a seeded rng")

    def p_of(eph, dt):
        rx = rx0 + vr * dt
        tau, pos, vel, rot = _light_time(eph, rx, t_rx_s + dt, step_s)
        t_tx = t_rx_s + dt - tau
        dt_sv = clock_bias(eph, t_tx)
        rho = float(np.linalg.norm(rot - rx))
        la, lo, hh = ecef_to_geodetic(rx)
        az, el = azel(la, lo, (rot - rx) / rho)
        tropo = tropo_saastamoinen(la, hh, el) if troposphere else 0.0
        k = eph.freq_num
        dtr = rx_clock_bias_s + rx_clock_drift * dt
        p = rho + C * (dtr - dt_sv) + tropo + _ifb_for(ifb_m, k)
        return p, dict(
            t_tx=t_tx % SECONDS_PER_DAY, dt_sv=dt_sv, sat_pos=pos, sat_vel=vel, sat_pos_rot=rot,
            geometric_m=rho, sagnac_m=rho - float(np.linalg.norm(pos - rx)), tropo_m=tropo,
            el_deg=math.degrees(el), az_deg=math.degrees(az), k=k,
        )  # fmt: skip

    obs, truth = [], {}
    t_rcv = (t_rx_s + rx_clock_bias_s) % SECONDS_PER_DAY
    for eph in ephs:
        if eph is None or (not use_unhealthy and not eph.healthy()):
            continue
        p, tr = p_of(eph, 0.0)
        if tr["el_deg"] < elevation_mask_deg:
            continue
        k = eph.freq_num
        dopp = None
        if doppler:
            pp, _ = p_of(eph, 0.05)
            pm, _ = p_of(eph, -0.05)
            tr["pdot_mps"] = (pp - pm) / 0.1
            dopp = -tr["pdot_mps"] * channel_frequency(k) / C
            if doppler_noise_hz:
                dopp += float(rng.normal(0.0, doppler_noise_hz))
        if pseudorange_noise_m:
            p += float(rng.normal(0.0, pseudorange_noise_m))
        tr["pseudorange_m"] = p
        if as_transmit_time:
            o = Observation(eph.slot, k=k, transmit_time_s=(t_rcv - p / C) % SECONDS_PER_DAY,
                            cn0_dbhz=cn0_dbhz, doppler_hz=dopp)  # fmt: skip
        else:
            o = Observation(eph.slot, k=k, pseudorange_m=p, cn0_dbhz=cn0_dbhz, doppler_hz=dopp)
        obs.append(o)
        truth[eph.slot] = tr
    return SyntheticEpoch(obs, t_rcv, truth)


# --------------------------------------------------------------------------
# JSON helpers for the firmware reference vectors (tests/data/pvt_vectors.json)
# --------------------------------------------------------------------------
_EPH_JSON_FIELDS = ("slot", "tb_s", "tau_n_s", "gamma_n", "freq_num", "health", "ln")


def ephemeris_to_json(eph: Ephemeris) -> dict:
    d = {f: getattr(eph, f) for f in _EPH_JSON_FIELDS}
    d.update(
        pos_m=list(eph.pos_m), vel_mps=list(eph.vel_mps), acc_mps2=list(eph.acc_mps2),
        date=eph.date.isoformat() if eph.date else None,
    )  # fmt: skip
    return d


def ephemeris_from_json(d: Mapping) -> Ephemeris:
    return Ephemeris(
        slot=int(d["slot"]), tb_s=float(d["tb_s"]), pos_m=tuple(d["pos_m"]),
        vel_mps=tuple(d["vel_mps"]), acc_mps2=tuple(d["acc_mps2"]),
        tau_n_s=float(d["tau_n_s"]), gamma_n=float(d["gamma_n"]), freq_num=d.get("freq_num"),
        health=int(d.get("health", 0)), ln=int(d.get("ln", 0)),
        date=_dt.date.fromisoformat(d["date"]) if d.get("date") else None,
    )  # fmt: skip


def observation_to_json(o: Observation) -> dict:
    return {k: getattr(o, k) for k in Observation.__dataclass_fields__}


def observation_from_json(d: Mapping) -> Observation:
    return Observation(**{k: d.get(k) for k in Observation.__dataclass_fields__})


def solution_to_json(s: PVTSolution) -> dict:
    return {
        "status": s.status,
        "ecef_m": [float(v) for v in s.ecef_m],
        "clock_bias_s": s.clock_bias_s,
        "lat_deg": s.lat_deg,
        "lon_deg": s.lon_deg,
        "height_m": s.height_m,
        "time_s": s.time_s,
        "gdop": s.gdop, "pdop": s.pdop, "hdop": s.hdop, "vdop": s.vdop, "tdop": s.tdop,
        "iterations": s.iterations,
        "n_used": s.n_used,
        "residuals_m": {str(k): v for k, v in s.residuals_m.items()},
        "excluded": {str(k): v for k, v in s.excluded.items()},
        "sigma0_m": s.sigma0_m,
        "velocity_mps": None if s.velocity_mps is None else [float(v) for v in s.velocity_mps],
        "clock_drift": s.clock_drift,
        "sats": {
            str(k): {
                "used": i.used, "elevation_deg": i.elevation_deg, "azimuth_deg": i.azimuth_deg,
                "sagnac_m": i.sagnac_m, "tropo_m": i.tropo_m, "sat_clock_s": i.sat_clock_s,
                "transmit_time_s": i.transmit_time_s, "sat_pos_m": [float(v) for v in i.sat_pos_m],
            }  # fmt: skip
            for k, i in s.sats.items()
        },
    }


def config_to_json(cfg: PVTConfig) -> dict:
    d = {k: getattr(cfg, k) for k in PVTConfig.__dataclass_fields__}
    d["height_limits_m"] = list(cfg.height_limits_m)
    if isinstance(cfg.ifb_m, Mapping):
        d["ifb_m"] = [float(cfg.ifb_m.get(k, 0.0)) for k in range(K_MIN, K_MAX + 1)]
    elif cfg.ifb_m is not None:
        d["ifb_m"] = [float(v) for v in cfg.ifb_m]
    if cfg.x0 is not None:
        d["x0"] = [float(v) for v in cfg.x0]
    return d


def config_from_json(d: Mapping) -> PVTConfig:
    kw = dict(d)
    kw["height_limits_m"] = tuple(kw["height_limits_m"])
    return PVTConfig(**kw)
