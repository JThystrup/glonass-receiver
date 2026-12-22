"""GLONASS L1OF navigation Kalman filter: the golden reference for firmware/lib/nav/nav_kf.c.

The position engine's snapshot solver (:mod:`glonass.pvt`) solves every epoch from that epoch's
pseudoranges alone.  This filter carries the position, velocity and receiver clock from epoch to epoch
and takes each satellite's pseudorange and Doppler into the state one at a time ("tightly coupled"), so
it keeps a position through epochs with only 1-2 satellites and averages a still antenna's noise.  On
the carrier it runs on the STM32 (the engine, ``GNSS_KF``); the timing (the PPS clock filter) and the
held position's survey-in keep taking the snapshot solutions, which are independent from epoch to epoch.

=====================================================================================
FIRMWARE PORT NOTES -- what the C implementation must reproduce
=====================================================================================

State and units
    x = [X, Y, Z, VX, VY, VZ, b, d]: ECEF position (m) and velocity (m/s), the receiver clock bias
    b = c dtr (m, in the same receiver-time frame as the snapshot solver's x[3]) and its drift
    d = c ddtr (m/s).  P its 8 x 8 covariance.  Double precision throughout (pvt.py's notes).

Models (``KFConfig.model``)
    STATIC (1, the default): the antenna does not move.  The velocity states are held at 0 with zero
    variance (rows and columns of P cleared at every predict); the position takes a small random walk
    q_pos_static (m^2/s), so a moved antenna is followed (a large move is refused and restarts the filter).
    WALKING (2) / VEHICLE (3): constant velocity driven by white acceleration, spectral densities
    (q_h, q_h, q_v) m^2/s^3 along local east, north, up (rotated to ECEF at the predicted position).
    The clock: bias and drift driven by q_clk_bias (m^2/s) and q_clk_drift (m^2/s^3), the usual
    two-state oscillator model.

Satellite biases (bias_sigma_m > 0, the default)
    The pseudorange errors of a window antenna are not white: multipath, the ionosphere and the receiver's
    inter-frequency bias (per k) change over many minutes, and a filter that treats them as white averages
    them down and claims metres where it is off by a hundred (replaying a recorded log: 10 % of fixes
    within their 1-sigma).  So each satellite with a pseudorange row gets a bias state beta_s (m), a first-
    order Gauss-Markov process: prior N(0, bias_sigma_m^2) when the satellite first appears, beta_s *= phi,
    Q = bias_sigma_m^2 (1 - phi^2) per predict, phi = exp(-dt / bias_tau_s); the pseudorange row gets a 1 at
    beta_s and r keeps only the white part (pr_scale x the snapshot's sigma).  A state is dropped (row and
    column) when its satellite has had no pseudorange row for bias_keep_s, or, to make room for a new one,
    the longest unseen when max_bias_states are in use.  The filter can then only average as fast as the
    sky's geometry really changes, and its sigma stays honest (replay: 69 % within 1 sigma_h, 94 % within 2;
    a 2D Gaussian gives 63 % / 98 %).  Tuned by replaying that log (scripts/kf_replay.py): 30 m, 1200 s;
    pr_scale 0.4 (2 m / sin el white noise).

Predict over dt (s, from the epoch samples)
    F = I, F[pos, vel] = dt I (not STATIC), F[b, d] = dt.  x = F x, P = F P F' + Q with
    Q_pp = Qa dt^3/3, Q_pv = Qa dt^2/2, Q_vv = Qa dt (Qa the acceleration density, ECEF), STATIC:
    Q_pp = q_pos_static dt I; Q_bb = qb dt + qd dt^3/3, Q_bd = qd dt^2/2, Q_dd = qd dt.

Update (one epoch)
    pvt.linearize at the predicted state (x0): one row per satellite above the elevation mask, in
    observation order.  For each, a scalar pseudorange update, then (with a Doppler) a scalar range-rate
    update; innovations are taken against the current x with the rows of x0 (an extended filter):
      pseudorange  h = [-e, 0 0 0, 1, 0, (1 at beta_s)],  nu = v(x0) - h8 (x8 - x0_8) - beta_s,
                   r = pr_scale^2 / weight
                   (weight: the snapshot's 1 / (sigma_m / sin el)^2)
      range rate   h = [0 0 0, -g e, 0, 1], nu = rr_y - h x,  r = (sigma_rr_mps / max(sin el, 0.1))^2
    S = h P h' + r.  Refused when nu^2 > gate^2 S (counted).  Else K = P h' / S, x += K nu,
    P = (I - K h) P (I - K h)' + K r K' (Joseph form, evaluated expanded as P - K PH' - PH K' + S K K' with
    PH = P h', O(n^2)), then P symmetrised (P = (P + P') / 2).
    Height: with fewer than 4 pseudorange rows, a held height (the engine's: the last good 3D fix's or
    ALT_HOLD) and a vertical 1-sigma above height_sigma_m, one more row after the satellites:
    h = [n, 0 ...] (n the ellipsoid normal at x0), nu = h_hold - h(x0) - n . (x - x0), r = height_sigma_m^2.

Start, restart
    The filter starts from an accepted snapshot solution (3D or height-aided): its position and clock
    (velocity too, not STATIC, when it has one), P diagonal: position (pdop 2 sigma_m s0)^2 per axis,
    s0 = max(1, sigma0); velocity init_vel_sigma^2; bias (tdop 2 sigma_m s0)^2 (tdop >= 0.5); drift
    (tdop 1 m/s s0)^2, or init_drift_sigma_mps^2 without one.  The epoch it starts on is not also
    updated (its measurements are already in the snapshot).  It is stopped -- and starts again from the
    next accepted snapshot solution -- when:
      * restart_reject_epochs epochs in a row refuse more than half of their pseudoranges, or more than half
        of all their measurements (pseudoranges and range rates: a static filter on a moving receiver fails
        on the Dopplers first; a still antenna moved elsewhere only on the pseudoranges);
      * check_epochs epochs in a row a snapshot fix with >= check_min_used satellites (3D, RAIM-checked)
        lies more than check_sigmas x sqrt(tr P_pos + sf^2) away (sf = pdop 2 sigma_m s0) -- then it
        restarts from that fix at once;
      * |b| / c > max_bias_s (the engine re-anchors its receiver clock).
    steer(s): the engine moved the receiver clock back by s seconds (pvt_rx_time_steer): b -= c s.

Output (per epoch)
    sigma_h = sqrt(P_E + P_N), sigma_v = sqrt(P_U) (ENU at x).  quality FIX (GGA 1) when at least one
    pseudorange was taken this epoch and sigma_h < fix_sigma_m; COAST (GGA 6) when none was but the last
    one is at most coast_s old and sigma_h < fix_sigma_m; else NO_FIX.  An epoch that refused more than half
    of its pseudoranges or of all its measurements is NO_FIX whatever its sigma (the state is in doubt; restart_reject_epochs of them
    restart the filter).  DOPs from the taken pseudorange rows' unweighted geometry when there are 4 or
    more, else 0.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from . import pvt
from .constants import C

STATIC, WALKING, VEHICLE = 1, 2, 3
MODEL_NAMES = {STATIC: "static", WALKING: "walking", VEHICLE: "vehicle"}
NO_FIX, FIX, COAST = 0, 1, 6  # GGA quality

IP, IV, IB, ID = slice(0, 3), slice(3, 6), 6, 7


@dataclass(frozen=True)
class KFConfig:
    model: int = STATIC
    pr_scale: float = 0.4           # x the snapshot's pseudorange sigma (sigma_m / sin el): the white part
    sigma_rr_mps: float = 0.5       # range-rate sigma at zenith (/ sin el)
    q_pos_static: float = 1e-3      # m^2/s, STATIC position random walk
    q_acc_walking: tuple[float, float] = (0.5, 0.05)  # (horizontal, vertical) m^2/s^3
    q_acc_vehicle: tuple[float, float] = (5.0, 0.5)
    q_clk_bias: float = 1e-2        # m^2/s
    q_clk_drift: float = 4e-2       # m^2/s^3
    gate: float = 5.0               # normalised innovation limit
    height_sigma_m: float = 10.0
    fix_sigma_m: float = 50.0
    coast_s: float = 30.0
    restart_reject_epochs: int = 10
    check_min_used: int = 5
    check_sigmas: float = 5.0
    check_epochs: int = 5
    max_bias_s: float = 0.5
    init_vel_sigma_mps: tuple[float, float, float] = (0.0, 2.0, 20.0)  # STATIC, WALKING, VEHICLE
    init_drift_sigma_mps: float = 100.0
    # per-satellite pseudorange bias states (module notes "Satellite biases"; bias_sigma_m 0 = none)
    bias_sigma_m: float = 30.0
    bias_tau_s: float = 1200.0
    bias_keep_s: float = 60.0
    max_bias_states: int = 10


@dataclass
class KFEpoch:
    quality: int = NO_FIX
    started: bool = False
    restarted: str = ""             # why the filter stopped this epoch ("" = it did not)
    ecef_m: np.ndarray | None = None
    lat_deg: float = 0.0
    lon_deg: float = 0.0
    height_m: float = 0.0
    velocity_mps: np.ndarray | None = None
    clock_bias_s: float = 0.0
    clock_drift: float = 0.0
    sigma_h_m: float = math.inf
    sigma_v_m: float = math.inf
    n_pr: int = 0                   # pseudoranges taken
    n_rr: int = 0                   # range rates taken
    n_refused: int = 0
    height_row: bool = False
    used_slots: list[int] = field(default_factory=list)
    hdop: float = 0.0
    pdop: float = 0.0
    vdop: float = 0.0
    innovations: dict[int, float] = field(default_factory=dict)  # slot -> pseudorange innovation (m), taken or not
    sats: list[tuple[int, float, float]] = field(default_factory=list)  # every linearised satellite: slot, el, az (deg)


def _snap_sigma(sol: pvt.PVTSolution, sigma_m: float) -> tuple[float, float]:
    s0 = max(1.0, sol.sigma0_m or 0.0)
    return sol.pdop * 2.0 * sigma_m * s0, max(sol.tdop, 0.5) * 2.0 * sigma_m * s0


class NavKF:
    def __init__(self, config: KFConfig | None = None, pvt_config: pvt.PVTConfig | None = None):
        self.cfg = config or KFConfig()
        self.pcfg = pvt_config or pvt.PVTConfig()
        self.restarts = 0
        self.refused = 0
        self.stop()

    # ---- state ----------------------------------------------------------------------------------
    def stop(self):
        self.active = False
        self.x = np.zeros(8)
        self.P = np.zeros((8, 8))
        self.slots: list[int] = []        # the slot of bias state 8 + i
        self.unseen: list[float] = []     # seconds since that slot's last pseudorange row
        self.since_update = math.inf
        self.reject_run = 0
        self.check_run = 0

    def _bias_add(self, slot: int, current: set[int]):
        """A bias state for slot; when all are in use, the longest-unseen one of a satellite not in this
        epoch (``current``) makes room -- or, if every one is in this epoch, slot gets none."""
        c = self.cfg
        if len(self.slots) >= c.max_bias_states:
            free = [i for i, s in enumerate(self.slots) if s not in current]
            if not free:
                return
            self._bias_drop(max(free, key=lambda i: self.unseen[i]))
        n = len(self.x)
        self.x = np.append(self.x, 0.0)
        P = np.zeros((n + 1, n + 1))
        P[:n, :n] = self.P
        P[n, n] = c.bias_sigma_m ** 2
        self.P = P
        self.slots.append(slot)
        self.unseen.append(0.0)

    def _bias_drop(self, i: int):
        keep = [j for j in range(len(self.x)) if j != 8 + i]
        self.x = self.x[keep]
        self.P = self.P[np.ix_(keep, keep)]
        del self.slots[i]
        del self.unseen[i]

    def start(self, sol: pvt.PVTSolution):
        c = self.cfg
        sf, st = _snap_sigma(sol, self.pcfg.sigma_m)
        s0 = max(1.0, sol.sigma0_m or 0.0)
        self.stop()
        self.x[IP] = sol.ecef_m
        if c.model != STATIC and sol.velocity_mps is not None:
            self.x[IV] = sol.velocity_mps
        self.x[IB] = sol.clock_bias_s * C
        self.x[ID] = (sol.clock_drift or 0.0) * C
        sv = c.init_vel_sigma_mps[c.model - 1]
        sd = max(sol.tdop, 0.5) * 1.0 * s0 if sol.clock_drift is not None else c.init_drift_sigma_mps
        self.P = np.diag([sf * sf] * 3 + [sv * sv] * 3 + [st * st, sd * sd])
        self.active = True
        self.since_update = 0.0

    def steer(self, dbias_s: float):
        """The receiver clock was moved back by dbias_s seconds (pvt_rx_time_steer)."""
        self.x[IB] -= C * dbias_s

    # ---- predict ----------------------------------------------------------------------------------
    def predict(self, dt: float):
        c = self.cfg
        n = len(self.x)
        F = np.eye(n)
        Q = np.zeros((n, n))
        if n > 8:
            phi = math.exp(-dt / c.bias_tau_s)
            for j in range(8, n):
                F[j, j] = phi
                Q[j, j] = c.bias_sigma_m ** 2 * (1.0 - phi * phi)
            self.unseen = [u + dt for u in self.unseen]
        if c.model == STATIC:
            Q[IP, IP] = c.q_pos_static * dt * np.eye(3)
        else:
            F[IP, IV] = dt * np.eye(3)
            qh, qv = c.q_acc_walking if c.model == WALKING else c.q_acc_vehicle
            lat, lon, _ = pvt.ecef_to_geodetic(self.x[IP])
            R = pvt.enu_matrix(lat, lon)
            Qa = R.T @ np.diag([qh, qh, qv]) @ R
            Q[IP, IP] = Qa * dt ** 3 / 3.0
            Q[IP, IV] = Qa * dt ** 2 / 2.0
            Q[IV, IP] = Qa * dt ** 2 / 2.0
            Q[IV, IV] = Qa * dt
        F[IB, ID] = dt
        qb, qd = c.q_clk_bias, c.q_clk_drift
        Q[IB, IB] = qb * dt + qd * dt ** 3 / 3.0
        Q[IB, ID] = Q[ID, IB] = qd * dt ** 2 / 2.0
        Q[ID, ID] = qd * dt
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + Q
        if c.model == STATIC:
            self.x[IV] = 0.0
            self.P[IV, :] = 0.0
            self.P[:, IV] = 0.0
        self.P = 0.5 * (self.P + self.P.T)

    # ---- update -----------------------------------------------------------------------------------
    def _scalar(self, h: np.ndarray, nu: float, r: float) -> bool:
        PH = self.P @ h
        S = float(h @ PH) + r
        if nu * nu > self.cfg.gate ** 2 * S:
            return False
        K = PH / S
        self.x = self.x + K * nu
        # Joseph form (I - K h) P (I - K h)' + r K K', expanded: P - K PH' - PH K' + S K K'
        self.P = self.P - np.outer(K, PH) - np.outer(PH, K) + S * np.outer(K, K)
        self.P = 0.5 * (self.P + self.P.T)
        return True

    def sigmas(self) -> tuple[float, float, float, float]:
        """(sigma_h, sigma_v, lat, lon) at the current state."""
        lat, lon, _ = pvt.ecef_to_geodetic(self.x[IP])
        R = pvt.enu_matrix(lat, lon)
        Penu = R @ self.P[IP, IP] @ R.T
        return math.sqrt(max(Penu[0, 0] + Penu[1, 1], 0.0)), math.sqrt(max(Penu[2, 2], 0.0)), lat, lon

    def update(self, observations, ephemerides, t_rx: float, *, height_hold: float | None = None, date=None,
               prepared=None, out: KFEpoch):
        c = self.cfg
        x0 = self.x[:8].copy()  # the linearisation point (the bias states enter the rows linearly)
        rows, _excl, geo = pvt.linearize(observations, ephemerides, t_rx, [x0[0], x0[1], x0[2], x0[IB]],
                                         date=date, config=self.pcfg, prepared=prepared)
        G = []
        n_rows = n_meas = 0
        if c.bias_sigma_m > 0.0:
            current = {r_.slot for r_ in rows if r_.used}
            for r_ in rows:
                if r_.used and r_.slot not in self.slots:
                    self._bias_add(r_.slot, current)
        for r_ in rows:
            out.sats.append((r_.slot, math.degrees(r_.elevation_rad), math.degrees(r_.azimuth_rad)))
            if not r_.used:
                continue
            n_rows += 1
            e = r_.los
            h = np.zeros(len(self.x))
            h[IP] = -e
            h[IB] = 1.0
            r = c.pr_scale ** 2 / r_.weight
            if r_.slot in self.slots:
                j = self.slots.index(r_.slot)
                h[8 + j] = 1.0
                self.unseen[j] = 0.0
            elif c.bias_sigma_m > 0.0:
                r += c.bias_sigma_m ** 2  # no state left for it: its bias counted as noise
            nu = r_.residual_m - float(h[:8] @ (self.x[:8] - x0)) - float(h[8:] @ self.x[8:])
            out.innovations[r_.slot] = nu
            if self._scalar(h, nu, r):
                out.n_pr += 1
                out.used_slots.append(r_.slot)
                G.append([-e[0], -e[1], -e[2], 1.0])
            else:
                out.n_refused += 1
            if r_.has_rr:
                n_meas += 1
                h = np.zeros(len(self.x))
                h[IV] = -r_.rr_g * e
                h[ID] = 1.0
                s = c.sigma_rr_mps / max(math.sin(r_.elevation_rad), 0.1)
                if self._scalar(h, r_.rr_y - float(h @ self.x), s * s):
                    out.n_rr += 1
                else:
                    out.n_refused += 1
        if n_rows < 4 and height_hold is not None:
            lat, lon, hgt = geo
            cl = math.cos(lat)
            n = np.array([cl * math.cos(lon), cl * math.sin(lon), math.sin(lat)])
            if math.sqrt(max(float(n @ self.P[IP, IP] @ n), 0.0)) > c.height_sigma_m:
                h = np.zeros(len(self.x))
                h[IP] = n
                out.height_row = self._scalar(h, height_hold - hgt - float(n @ (self.x[IP] - x0[IP])),
                                              c.height_sigma_m ** 2)
        self.refused += out.n_refused
        n_meas += n_rows
        n_pr_refused = n_rows - out.n_pr
        if (n_rows and 2 * n_pr_refused > n_rows) or (n_meas and 2 * out.n_refused > n_meas):
            self.reject_run += 1
        else:
            self.reject_run = 0
        if len(G) >= 4:
            Gm = np.array(G)
            try:
                L = pvt._cholesky(Gm.T @ Gm, np.float64)
                Qd = pvt._chol_inverse(L)
                lat, lon, _ = pvt.ecef_to_geodetic(self.x[IP])
                R = pvt.enu_matrix(lat, lon)
                Qe = R @ Qd[:3, :3] @ R.T
                out.hdop = math.sqrt(Qe[0, 0] + Qe[1, 1])
                out.vdop = math.sqrt(Qe[2, 2])
                out.pdop = math.sqrt(Qd[0, 0] + Qd[1, 1] + Qd[2, 2])
            except pvt.PVTError:
                pass

    # ---- one epoch ----------------------------------------------------------------------------------
    def step(self, dt: float, observations, ephemerides, t_rx: float, *, snapshot: pvt.PVTSolution | None = None,
             height_hold: float | None = None, date=None, prepared=None) -> KFEpoch:
        """One epoch, dt seconds after the previous one.  ``snapshot``: the engine's accepted snapshot
        solution of this epoch, if any.  ``observations`` may be empty (prediction only)."""
        c = self.cfg
        out = KFEpoch()
        if self.active and abs(self.x[IB] / C) > c.max_bias_s:
            self._restart(out, "clock")
        if not self.active:
            if snapshot is None:
                return out
            self.start(snapshot)
            out.started = True
            out.n_pr = snapshot.n_used
        else:
            self.predict(dt)
            if observations:
                self.update(observations, ephemerides, t_rx, height_hold=height_hold, date=date,
                            prepared=prepared, out=out)
            for i in range(len(self.slots) - 1, -1, -1):
                if self.unseen[i] > c.bias_keep_s:
                    self._bias_drop(i)
            if self.reject_run >= c.restart_reject_epochs:
                self._restart(out, "refused")
            elif snapshot is not None and snapshot.n_used >= c.check_min_used and not snapshot.height_aided:
                sf, _ = _snap_sigma(snapshot, self.pcfg.sigma_m)
                d = self.x[IP] - snapshot.ecef_m
                lim = c.check_sigmas ** 2 * (float(np.trace(self.P[IP, IP])) + sf * sf)
                self.check_run = self.check_run + 1 if float(d @ d) > lim else 0
                if self.check_run >= c.check_epochs:
                    self._restart(out, "check")
            if not self.active:
                if snapshot is None:
                    return out
                self.start(snapshot)
                out.started = True
                out.n_pr = snapshot.n_used
            elif out.n_pr:
                self.since_update = 0.0
            else:
                self.since_update += dt
        sh, sv, lat, lon = self.sigmas()
        _, _, hgt = pvt.ecef_to_geodetic(self.x[IP])
        out.sigma_h_m, out.sigma_v_m = sh, sv
        out.ecef_m = self.x[IP].copy()
        out.lat_deg, out.lon_deg, out.height_m = math.degrees(lat), math.degrees(lon), hgt
        out.velocity_mps = self.x[IV].copy()
        out.clock_bias_s = self.x[IB] / C
        out.clock_drift = self.x[ID] / C
        if out.started and snapshot is not None:
            out.hdop, out.pdop, out.vdop = snapshot.hdop, snapshot.pdop, snapshot.vdop
            out.used_slots = [s for s in snapshot.residuals_m]
        if sh < c.fix_sigma_m and (out.started or self.reject_run == 0):
            if out.n_pr:
                out.quality = FIX
            elif self.since_update <= c.coast_s:
                out.quality = COAST
        return out

    def _restart(self, out: KFEpoch, why: str):
        self.stop()
        self.restarts += 1
        out.restarted = why
