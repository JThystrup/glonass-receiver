#!/usr/bin/env python
"""Assisted coherent acquisition: predicted satellites + one common LO offset.

    python scripts/acquire_assisted.py CAPTURES... --nav BRDC.rnx --lat 49.1442 --lon 12.8789 --height 666

For each capture the visible GLONASS satellites (channel k, Doppler, elevation, azimuth) are
predicted from a RINEX broadcast navigation file at the capture's sidecar timestamp. Each
satellite's channel is searched with :mod:`glonass.acquire_coherent` (whole capture
coherent, one symbol flip searched, CW lines excised) under two I/Q hypotheses:

    direct   the capture as recorded
    mirror   the capture conjugated (spectrum flipped: k -> -k, f -> -f)

The receiver's frequency error shifts every satellite by the same amount, so for each
hypothesis the script fits one common offset ``delta`` = apparent - predicted Doppler (Hz;
the TCXO error is -delta / 1602 MHz) by maximising the joint statistic

    S(delta) = sum over satellites of  max Z  over code phase and |fd - (D_pred + delta)| <= tol

per capture and summed over captures. Significance: the same maximisation over ``delta`` with
every satellite's prediction moved by an independent random offset (``--null`` draws) gives
the noise-only distribution of max S; the p-value is the share of draws that reach the
observed value. A satellite blocked by the building adds only a delta-independent baseline.
"""

from __future__ import annotations

import argparse
import datetime as dt
import glob
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from glonass import acquire_coherent as ac  # noqa: E402
from glonass import capture_format as cf  # noqa: E402
from glonass.constants import C, CODE_CHIPS, channel_frequency  # noqa: E402
from glonass.ephemeris import sat_state  # noqa: E402
from glonass.rinex_nav import read_glonass_nav, toc_utc  # noqa: E402

WGS84_A = 6378137.0
WGS84_F = 1 / 298.257223563


def geodetic_to_ecef(lat_deg, lon_deg, h):
    lat, lon = np.radians(lat_deg), np.radians(lon_deg)
    e2 = WGS84_F * (2 - WGS84_F)
    n = WGS84_A / np.sqrt(1 - e2 * np.sin(lat) ** 2)
    return np.array([(n + h) * np.cos(lat) * np.cos(lon), (n + h) * np.cos(lat) * np.sin(lon),
                     (n * (1 - e2) + h) * np.sin(lat)])


def predict(ephs, t_utc: dt.datetime, lat, lon, h, min_el=0.0):
    """Visible satellites at ``t_utc``: list of dicts slot, k, el, az, doppler_hz, healthy."""
    rx = geodetic_to_ecef(lat, lon, h)
    la, lo = np.radians(lat), np.radians(lon)
    enu = np.array([[-np.sin(lo), np.cos(lo), 0],
                    [-np.sin(la) * np.cos(lo), -np.sin(la) * np.sin(lo), np.cos(la)],
                    [np.cos(la) * np.cos(lo), np.cos(la) * np.sin(lo), np.sin(la)]])
    t_glo = t_utc + dt.timedelta(hours=3)
    sod = (t_glo - t_glo.replace(hour=0, minute=0, second=0, microsecond=0)).total_seconds()
    best = {}
    for e in ephs:
        d = abs((toc_utc(e) - t_utc).total_seconds())
        if e.slot not in best or d < best[e.slot][0]:
            best[e.slot] = (d, e)
    out = []
    for slot, (age, e) in sorted(best.items()):
        if age > 3 * 3600 or e.freq_num is None:
            continue
        pos, vel, _ = sat_state(e, sod)
        los = pos - rx
        rng = np.linalg.norm(los)
        u = los / rng
        e_, n_, up = enu @ u
        el = np.degrees(np.arcsin(up))
        if el < min_el:
            continue
        az = np.degrees(np.arctan2(e_, n_)) % 360
        dop = -float(vel @ u) / C * channel_frequency(e.freq_num)
        out.append({"slot": slot, "k": int(e.freq_num), "el": float(el), "az": float(az),
                    "doppler_hz": dop, "healthy": e.healthy(), "eph_age_s": age})
    return out


def capture_time(meta) -> dt.datetime:
    return dt.datetime.fromisoformat(meta.timestamp).astimezone(dt.timezone.utc).replace(tzinfo=None)


def search(files, sats_by_file, hyps, doppler_half):
    """profiles[file][hyp][k] = (row max Z over code phase, code phase of that max) on plan.dopplers."""
    prof, plan = {}, None
    for f in files:
        iq, meta = cf.read_capture(f)
        x = (iq - iq.mean()).astype(np.complex64)
        x, _ = ac.excise_lines(x)
        plan = ac.make_plan(meta.fs, x.size, doppler_range=(-doppler_half, doppler_half))
        spc = plan.fs_dec / 511e3
        prof[f] = {}
        ks = sorted({s["k"] for s in sats_by_file[f]})
        for h in hyps:
            xc = np.conj(x) if h == "mirror" else x
            prof[f][h] = {}
            for k in ks:
                _, z = ac.acquire_channel_coherent(xc, meta.fs, k, f_center=meta.f_center, plan=plan,
                                                   convention=h, return_grid=True)
                mi = np.argmax(z, axis=1)
                prof[f][h][k] = (z[np.arange(z.shape[0]), mi], (CODE_CHIPS - mi / spc) % CODE_CHIPS)
    return prof, plan


def joint(profile_k, sats, dopplers, deltas, tol, shifts=None, _cache={}):
    """S(delta) for one capture/hypothesis, plus per-satellite (Z, row index) at each delta.

    Each satellite contributes the best row maximum within +/-tol of D_pred + delta: a
    sliding maximum over the Doppler rows, then a gather at the predicted row."""
    from scipy.ndimage import maximum_filter1d

    step = dopplers[1] - dopplers[0]
    w = int(np.floor(tol / step))
    S = np.zeros(deltas.size)
    per = []
    for i, s in enumerate(sats):
        zrow, _ = profile_k[s["k"]]
        key = (id(zrow), w)
        if key not in _cache:
            zs = maximum_filter1d(zrow, size=2 * w + 1, mode="nearest")
            # row index of the max inside each window, for reporting
            idx = np.arange(zrow.size)
            cand = np.stack([np.clip(idx + o, 0, zrow.size - 1) for o in range(-w, w + 1)])
            arg = cand[np.argmax(zrow[cand], axis=0), idx]
            _cache[key] = (zs, arg)
        zs, arg = _cache[key]
        d0 = s["doppler_hz"] + (0.0 if shifts is None else shifts[i])
        r = np.clip(np.round((d0 + deltas - dopplers[0]) / step).astype(int), 0, zrow.size - 1)
        S += zs[r]
        per.append((zs[r], arg[r]))
    return S, per


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("files", nargs="+")
    ap.add_argument("--nav", required=True, help="RINEX navigation file with GLONASS records")
    ap.add_argument("--lat", type=float, required=True)
    ap.add_argument("--lon", type=float, required=True)
    ap.add_argument("--height", type=float, default=0.0)
    ap.add_argument("--min-el", type=float, default=0.0)
    ap.add_argument("--slots", type=int, nargs="+", help="restrict to these slots")
    ap.add_argument("--lo-range", type=float, default=4000.0, help="search delta in +/- this many Hz")
    ap.add_argument("--tol", type=float, default=75.0, help="Hz, Doppler window around D_pred + delta")
    ap.add_argument("--hypotheses", nargs="+", default=["direct", "mirror"], choices=["direct", "mirror"])
    ap.add_argument("--null", type=int, default=400, help="random-offset draws for the p-value")
    ap.add_argument("--seed", type=int, default=1)
    a = ap.parse_args(argv)

    files = []
    for f in a.files:
        files.extend(sorted(glob.glob(f)) or [f])
    _, ephs = read_glonass_nav(a.nav)

    sats_by_file = {}
    for f in files:
        meta = cf.read_sidecar(f)
        t = capture_time(meta)
        sats = predict(ephs, t, a.lat, a.lon, a.height, a.min_el)
        if a.slots:
            sats = [s for s in sats if s["slot"] in a.slots]
        sats_by_file[f] = sats
    f0 = files[0]
    print(f"Predicted satellites at {capture_time(cf.read_sidecar(f0))} UTC ({Path(f0).name}):")
    for s in sats_by_file[f0]:
        print(f"  slot {s['slot']:2d}  k={s['k']:+d}  el {s['el']:5.1f}  az {s['az']:5.1f}  "
              f"Doppler {s['doppler_hz']:+7.0f} Hz{'' if s['healthy'] else '  (unhealthy)'}")

    span = max(abs(s["doppler_hz"]) for ss in sats_by_file.values() for s in ss)
    half = float(np.ceil((span + a.lo_range + 3000 + 2 * a.tol) / 250.0) * 250.0)
    prof, plan = search(files, sats_by_file, a.hypotheses, half)
    dop = plan.dopplers
    deltas = np.arange(-a.lo_range, a.lo_range + 1e-9, 25.0)
    rng = np.random.default_rng(a.seed)
    max_shift = half - a.lo_range - a.tol - span - 50.0

    print(f"\nJoint fit of the common offset delta (apparent - predicted) over +/-{a.lo_range:.0f} Hz, "
          f"tolerance +/-{a.tol:.0f} Hz, {len(files)} captures; null = {a.null} draws with each satellite "
          f"moved by an independent random offset in +/-{max_shift:.0f} Hz")
    total = {h: np.zeros(deltas.size) for h in a.hypotheses}
    null_tot = {h: np.zeros((a.null, deltas.size)) for h in a.hypotheses}
    shifts = {f: rng.uniform(-max_shift, max_shift, size=(a.null, len(sats_by_file[f]))) for f in files}
    for h in a.hypotheses:
        print(f"\n== hypothesis: {h} ==")
        for f in files:
            sats = sats_by_file[f]
            S, per = joint(prof[f][h], sats, dop, deltas, a.tol)
            total[h] += S
            nm = np.empty(a.null)
            for i in range(a.null):
                Sn, _ = joint(prof[f][h], sats, dop, deltas, a.tol, shifts=shifts[f][i])
                null_tot[h][i] += Sn
                nm[i] = Sn.max()
            j = int(np.argmax(S))
            p = float(np.mean(nm >= S[j]))
            parts = []
            for s, (best, arg) in zip(sats, per):
                parts.append(f"s{s['slot']}/k{s['k']:+d}:{best[j]:4.1f}@{dop[arg[j]]:+6.0f}")
            print(f"  {Path(f).name:26s} best delta {deltas[j]:+6.0f} Hz  S={S[j]:6.1f}  p={p:.3f}  " + " ".join(parts))
        j = int(np.argmax(total[h]))
        nmax = null_tot[h].max(axis=1)
        p = float(np.mean(nmax >= total[h][j]))
        print(f"  ALL captures: best delta {deltas[j]:+.0f} Hz (TCXO {-deltas[j] / 1602e6 * 1e6:+.3f} ppm)  "
              f"S={total[h][j]:.1f}  null max median {np.median(nmax):.1f} p95 {np.quantile(nmax, 0.95):.1f}  p={p:.4f}")
        # per satellite at the combined best delta: per-capture Z and fd, and the summed Z
        for i, s in enumerate(sats_by_file[f0]):
            zs, fds, phs = [], [], []
            for f in files:
                sats = sats_by_file[f]
                idx = [q for q, t in enumerate(sats) if t["slot"] == s["slot"]]
                if not idx:
                    continue
                q = idx[0]
                zrow, ph = prof[f][h][s["k"]]
                c = sats[q]["doppler_hz"] + deltas[j]
                m = np.flatnonzero(np.abs(dop - c) <= a.tol)
                b = m[int(np.argmax(zrow[m]))]
                zs.append(zrow[b])
                fds.append(dop[b] - sats[q]["doppler_hz"])
                phs.append(ph[b])
            print(f"    slot {s['slot']:2d} k={s['k']:+d} el {s['el']:4.1f} az {s['az']:5.1f}: mean Z {np.mean(zs):5.1f} "
                  f"max {np.max(zs):5.1f}  (fd - pred) per capture: {' '.join(f'{v:+.0f}' for v in fds)}")
    if len(a.hypotheses) == 2:
        h1, h2 = a.hypotheses
        print(f"\nBest combined S: {h1} {total[h1].max():.1f} vs {h2} {total[h2].max():.1f}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
