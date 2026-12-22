"""Replay a receiver log through the navigation Kalman filter (glonass/nav_kf.py) and the engine's snapshot
rules, and score both -- and the firmware's own GGA fixes -- against a reference position.

The log is a receiver log (scripts/pi_monitor.py) with the solver's debug lines on:
    $PGLNS,Q,<ms>,<status>,<iter>,<n_used>,<n_obs>,<err slot>,<err x1000>,<t_rx s>,<t_rx ns>,<pdop x10>,<aided>
    $PGLNS,U,<ms>,<status>,<ok>,<n_used>,<n_obs>,<slot>,<bias ns>,<sigma ns>,<t_rx s>,<t_rx ns>   (time-only)
    $PGLNS,O,<ms>,<slot>,<k>,<tx s>,<tx ns>,<cn0 x10>,<dop x10>                                     (observations)
An epoch is a Q or U line and the O lines after it (a U line within 400 ms of a Q is the same epoch: the
time-only solution of an epoch the PVT also ran on, its O lines are the Q's).  Epochs with 1-2 satellites
reach the log only as U epochs (the engine's time-only path).  Seconds without an epoch are prediction-only
steps for the filter.  The receiver clock's steps (pvt_rx_time_steer) show as t_rx not advancing by the
whole seconds between epochs; they are passed to the filter as steer().

Snapshot rules (engine.c solve(), simplified): 4+ satellites 3D; height-aided at the held height (the last
3D fix's with VDOP < 6, else --alt-hold) when the 3D fix fails on geometry / residuals or has PDOP > 8, or
with 3 satellites; the plausibility gate (bias 0.5 s, 2 km + 100 m/s).  The reference position is never
printed.  --cache DIR keeps the per-epoch satellite states and snapshot solutions (they do not depend on the
filter's settings), so a tuning run only re-runs the filter.

    python scripts/kf_replay.py LOG RNX [RNX ...] --truth LAT,LON[,H] [--alt-hold M] [--model static]
                                [--set field=value ...] [--cache DIR] [--csv FILE] [--hours H]
"""
from __future__ import annotations

import argparse
import dataclasses
import hashlib
import math
import pickle
import re
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from glonass import nav_kf, pvt  # noqa: E402
from glonass.constants import C  # noqa: E402
from glonass.rinex_nav import read_glonass_nav  # noqa: E402

LINE = re.compile(r"\$PGLNS,([QUO]),([^*]*)\*")
GGA = re.compile(r"\$G[NL]GGA,([^*]*)\*")
TS = re.compile(r"^(\d{4}-\d\d-\d\dT\d\d:\d\d:\d\d)")


def parse(path, hours=None):
    """[(ms, t_rx, [obs...])], firmware GGA [(quality, lat, lon, h_ell, n_sat)], span seconds."""
    eps, gga = [], []
    cur = None
    t_first = t_last = None
    for line in open(path, encoding="ascii", errors="replace"):
        m = TS.match(line)
        if m:
            t_last = m.group(1)
            t_first = t_first or t_last
            if hours is not None and _secs(t_first, t_last) > hours * 3600:
                break
        g = GGA.search(line)
        if g:
            f = g.group(1).split(",")
            if len(f) > 10 and f[5] not in ("", "0") and f[1] and f[3]:
                lat = _deg(f[1], f[2])
                lon = _deg(f[3], f[4])
                h = float(f[8] or 0) + float(f[10] or 0)
                gga.append((int(f[5]), lat, lon, h, int(f[6] or 0)))
            elif len(f) > 6:
                gga.append((0, 0.0, 0.0, 0.0, int(f[6] or 0)))
            continue
        m = LINE.search(line)
        if not m:
            continue
        kind, f = m.group(1), m.group(2).split(",")
        if kind in "QU":
            ms = int(f[0])
            t_rx = (int(f[7]) + int(f[8]) * 1e-9) if kind == "Q" else (int(f[8]) + int(f[9]) * 1e-9)
            if cur is not None and 0 <= ms - cur[0] < 400:
                if kind == "Q" and cur[3] == "U":  # (does not happen: the PVT runs first) keep the Q's time
                    cur[1] = t_rx
                continue
            cur = [ms, t_rx, [], kind]
            eps.append(cur)
        elif cur is not None:
            slot = int(f[1])
            if not any(o.slot == slot for o in cur[2]):
                cur[2].append(pvt.Observation(slot=slot, k=int(f[2]), transmit_time_s=int(f[3]) + int(f[4]) * 1e-9,
                                              cn0_dbhz=int(f[5]) / 10.0, doppler_hz=int(f[6]) / 10.0))
    span = _secs(t_first, t_last) if t_first else 0
    return [(e[0], e[1], e[2]) for e in eps if e[2]], gga, span


def _secs(a, b):
    import datetime as dt
    fa = dt.datetime.fromisoformat(a)
    fb = dt.datetime.fromisoformat(b)
    return (fb - fa).total_seconds()


def _deg(v, hemi):
    d = int(float(v) / 100)
    x = d + (float(v) - 100 * d) / 60
    return -x if hemi in "SW" else x


class Snapshot:
    """The engine's snapshot rules (simplified, see the module notes)."""

    def __init__(self, alt_hold):
        self.alt_hold = alt_hold
        self.h3d = None
        self.last = None  # (ecef, epoch second)

    def held(self):
        return self.h3d if self.h3d is not None else self.alt_hold

    def solve(self, obs, ephs, t_rx, sec):
        hh = self.held()
        sol = None
        x0 = list(self.last[0]) if self.last is not None else None
        if len(obs) >= 4:
            err = None
            try:
                sol = pvt.solve_pvt(obs, ephs, t_rx, config=pvt.PVTConfig(x0=x0))
            except pvt.PVTError as e:
                err = e.code
            weak = sol is not None and sol.pdop > 8.0
            if hh is not None and (weak or err in (pvt.SINGULAR_GEOMETRY, pvt.TOO_FEW_SATELLITES, pvt.RESIDUALS)):
                try:
                    sol = pvt.solve_pvt(obs, ephs, t_rx, config=pvt.PVTConfig(x0=x0, height_aid_m=hh))
                except pvt.PVTError:
                    pass  # a weak 3D fix stands (the engine: the held height disagrees -> the 3D fix)
        elif len(obs) == 3 and hh is not None:
            try:
                sol = pvt.solve_pvt(obs, ephs, t_rx, config=pvt.PVTConfig(x0=x0, height_aid_m=hh))
            except pvt.PVTError:
                sol = None
        if sol is None:
            return None
        if abs(sol.clock_bias_s) > 0.5:
            return None
        if self.last is not None and sec - self.last[1] < 3600:
            lim = 2000.0 + 100.0 * (sec - self.last[1])
            if np.linalg.norm(sol.ecef_m - self.last[0]) > lim:
                return None
        self.last = (sol.ecef_m.copy(), sec)
        if not sol.height_aided and sol.vdop < 6.0:
            self.h3d = sol.height_m
        return sol


def enu_err(ecef, ref_ecef, R):
    e, n, u = R @ (np.asarray(ecef) - ref_ecef)
    return math.hypot(e, n), u


def pct(xs, p):
    xs = sorted(xs)
    return xs[min(len(xs) - 1, int(p * len(xs)))] if xs else math.nan


def stats(name, errs, total):
    if not errs:
        return f"{name:<22} no fixes"
    h = [a for a, _ in errs]
    v = [abs(b) for _, b in errs]
    return (f"{name:<22} {len(errs):6d} fixes ({100.0 * len(errs) / total:5.1f} %)  horizontal median {pct(h, .5):6.1f}"
            f"  95 % {pct(h, .95):7.1f}  max {max(h):8.1f} m   |vertical| median {pct(v, .5):6.1f} m")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("log")
    ap.add_argument("rinex", nargs="+")
    ap.add_argument("--truth", required=True, help="LAT,LON[,H]: reference position (H ellipsoidal m, default --alt-hold)")
    ap.add_argument("--alt-hold", type=float, default=None,
                    help="the receiver's ALT_HOLD, ellipsoidal m, for height aiding (default: none, only a 3D fix's height)")
    ap.add_argument("--model", default="static", choices=list(nav_kf.MODEL_NAMES.values()))
    ap.add_argument("--set", action="append", default=[], metavar="FIELD=VALUE", help="override a KFConfig field")
    ap.add_argument("--cache", default=None, metavar="DIR")
    ap.add_argument("--csv", default=None, metavar="FILE", help="per-second filter output")
    ap.add_argument("--hours", type=float, default=None, help="only the first H hours of the log")
    a = ap.parse_args(argv)

    t = [float(v) for v in a.truth.split(",")]
    ref_h = t[2] if len(t) > 2 else a.alt_hold
    if ref_h is None:
        ap.error("the reference needs a height: --truth LAT,LON,H or --alt-hold M")
    lat0, lon0 = math.radians(t[0]), math.radians(t[1])
    ref = pvt.geodetic_to_ecef(lat0, lon0, ref_h)
    R = pvt.enu_matrix(lat0, lon0)

    model = {v: k for k, v in nav_kf.MODEL_NAMES.items()}[a.model]
    kw = {"model": model}
    fields = {f.name: f for f in dataclasses.fields(nav_kf.KFConfig)}
    for s in a.set:
        k, v = s.split("=", 1)
        if k not in fields:
            raise SystemExit(f"--set: no KFConfig field {k!r}")
        kw[k] = eval(v)  # noqa: S307 (own command line)
    cfg = nav_kf.KFConfig(**kw)

    key = hashlib.sha1(f"{Path(a.log).resolve()}|{a.hours}|{a.alt_hold}|{sorted(a.rinex)}".encode()).hexdigest()[:12]
    cache = Path(a.cache) / f"kf_replay_{key}.pkl" if a.cache else None
    if cache is not None and cache.exists():
        with open(cache, "rb") as fh:
            eps, gga, span, pre = pickle.load(fh)
    else:
        by_slot = {}
        for r in a.rinex:
            for e in read_glonass_nav(r)[1]:
                by_slot.setdefault(e.slot, []).append(e)
        eps, gga, span = parse(a.log, a.hours)
        snap = Snapshot(a.alt_hold)
        ms0 = eps[0][0]
        pre = []
        for ms, t_rx, obs in eps:
            sec = round((ms - ms0) / 1000.0)
            ephs = {o.slot: pvt.select_ephemeris(by_slot[o.slot], o.slot, t_rx) for o in obs if o.slot in by_slot}
            prepared = pvt.prepare(obs, ephs, t_rx)
            sol = snap.solve(obs, ephs, t_rx, sec)
            pre.append((sec, t_rx, obs, prepared, sol, snap.held()))
        if cache is not None:
            cache.parent.mkdir(parents=True, exist_ok=True)
            with open(cache, "wb") as fh:
                pickle.dump((eps, gga, span, pre), fh)

    kf = nav_kf.NavKF(cfg)
    by_sec = {p[0]: p for p in pre}
    last_sec = pre[-1][0]
    total = last_sec + 1
    fw = [(enu_err(pvt.geodetic_to_ecef(math.radians(la), math.radians(lo), h), ref, R), n)
          for q, la, lo, h, n in gga if q == 1]
    sn = [(enu_err(p[4].ecef_m, ref, R), len(p[2])) for p in pre if p[4] is not None]
    kq1, kq6, within1, within2, starts = [], [], 0, 0, 0
    reasons = {}
    prev_t = None
    prev_sec = None
    csv = open(a.csv, "w") if a.csv else None
    if csv:
        csv.write("sec,n_obs,quality,err_h,err_u,sigma_h,sigma_v,n_pr,n_rr,refused,height_row,started,restarted\n")
    for sec in range(total):
        p = by_sec.get(sec)
        if p is None:
            o = kf.step(1.0, [], None, 0.0)
            n_obs = 0
        else:
            _, t_rx, obs, prepared, sol, held = p
            if prev_t is not None:
                d = pvt.wrap_day_delta(t_rx - (prev_t + (sec - prev_sec)))
                if abs(d) > 1e-6:
                    kf.steer(-d)
            prev_t, prev_sec = t_rx, sec
            o = kf.step(1.0, obs, None, t_rx, snapshot=sol, height_hold=held, prepared=prepared)
            n_obs = len(obs)
        if o.restarted:
            reasons[o.restarted] = reasons.get(o.restarted, 0) + 1
        starts += o.started
        eh = eu = math.nan
        if o.quality != nav_kf.NO_FIX:
            eh, eu = enu_err(o.ecef_m, ref, R)
            (kq1 if o.quality == nav_kf.FIX else kq6).append(((eh, eu), n_obs))
            if o.quality == nav_kf.FIX:
                within1 += eh <= o.sigma_h_m
                within2 += eh <= 2 * o.sigma_h_m
        if csv:
            csv.write(f"{sec},{n_obs},{o.quality},{eh:.2f},{eu:.2f},{o.sigma_h_m:.2f},{o.sigma_v_m:.2f},{o.n_pr},"
                      f"{o.n_rr},{o.n_refused},{int(o.height_row)},{int(o.started)},{o.restarted}\n")
    if csv:
        csv.close()

    nobs = {}
    for p in pre:
        k = min(len(p[2]), 5)
        nobs[k] = nobs.get(k, 0) + 1
    nobs[0] = total - len(pre)
    print(f"{total} s ({total / 3600:.1f} h); seconds by satellites logged: "
          + ", ".join(f"{k if k < 5 else '5+'}: {nobs.get(k, 0)}" for k in range(6)))
    print(f"filter: {cfg}")
    print(stats("firmware GGA q1", [e for e, _ in fw], total))
    print(stats("snapshot (replay)", [e for e, _ in sn], total))
    print(stats("filter q1", [e for e, _ in kq1], total))
    print(stats("filter q1 + q6", [e for e, _ in kq1 + kq6], total))
    for k in range(1, 6):
        sel = [e for e, n in kq1 if min(n, 5) == k]
        if sel:
            print(stats(f"  filter q1, {k if k < 5 else '5+'} sats", sel, total))
        sel = [e for e, n in sn if min(n, 5) == k]
        if sel:
            print(stats(f"  snapshot, {k if k < 5 else '5+'} sats", sel, total))
    if kq1:
        print(f"filter sigma honesty: {100.0 * within1 / len(kq1):.0f} % within 1 sigma_h (2D Gaussian: 63 %), "
              f"{100.0 * within2 / len(kq1):.0f} % within 2 (98 %)")
    print(f"filter starts {starts}, restarts {reasons or 'none'}, refused measurements {kf.refused}")


if __name__ == "__main__":
    main()
