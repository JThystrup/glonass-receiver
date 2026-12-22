#!/usr/bin/env python
"""Coherent acquisition over one or more bench captures, with a cross-capture check.

    python scripts/acquire_live.py C:/.../captures/live/outdoor_*.iq
    python scripts/acquire_live.py f1.iq f2.iq --conventions direct --coherent-ms 4

Each capture is searched with :mod:`glonass.acquire_coherent` (whole capture coherent,
one symbol flip searched, CW lines excised, both I/Q conventions by default; the threshold
is set for the stated false-alarm probability over the whole search of one capture).

The cross-capture table answers "is it a satellite?": a satellite keeps its channel and
its Doppler (which drifts < 1 Hz/s) from one capture to the next, while a noise peak lands
on a random k / Doppler each time. For every (convention, k) it lists the captures whose
best cell is above ``--candidate-z`` and groups them by Doppler within ``--doppler-tol``.
It also stacks the captures: per (convention, k, Doppler row) the per-capture best Z over
code phase is summed across captures (code phase is not carried over: the captures start
at unrelated times); rows are then ranked against the spread of all rows.
"""

from __future__ import annotations

import argparse
import glob
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from glonass import acquire_coherent as ac  # noqa: E402
from glonass import capture_format as cf  # noqa: E402
from glonass.constants import CHANNELS  # noqa: E402


def search_capture(path, conventions, doppler_hz, coherent_ms, excise, pfa, channels):
    """Full search of one capture. Returns (results, info, rowmax) where rowmax[conv][k] is
    the best Z over code phase for every Doppler row (for stacking)."""
    iq, meta = cf.read_capture(path)
    fs, f_center = meta.fs, meta.f_center
    x = (iq - iq.mean()).astype(np.complex64)
    exc = None
    if excise:
        x, exc = ac.excise_lines(x)
        exc["line_freqs_hz"] = exc.pop("line_freqs_norm") * fs
    plan = ac.make_plan(fs, x.size, doppler_range=(-doppler_hz, doppler_hz), coherent_ms=coherent_ms)
    results, grids, n_searches = ac.search_channels(x, fs, f_center, channels, conventions, plan, pfa,
                                                    want_grid=True)
    rowmax = {conv: {k: grids[(conv, k)].max(axis=1) for k in channels} for conv in conventions}
    results.sort(key=lambda r: r.margin_db, reverse=True)
    info = {"plan": plan, "excision": exc, "n_searches": n_searches, "pfa": pfa,
            "magnitude_density": cf.magnitude_bit_density(iq), "meta": meta}
    return results, info, rowmax


def consistency(per_file, candidate_z, doppler_tol):
    """(convention, k) -> list of Doppler clusters [(doppler list, file list, z list)]."""
    groups = {}
    for name, results in per_file:
        for r in results:
            if r.z < candidate_z:
                continue
            groups.setdefault((r.convention, r.k), []).append((r.doppler_hz, name, r.z))
    out = {}
    for key, items in groups.items():
        items.sort()
        clusters = []
        for fd, name, z in items:
            if clusters and abs(fd - np.mean(clusters[-1][0])) <= doppler_tol:
                clusters[-1][0].append(fd)
                clusters[-1][1].append(name)
                clusters[-1][2].append(z)
            else:
                clusters.append(([fd], [name], [z]))
        out[key] = clusters
    return out


def stack(rowmaxes, dopplers, doppler_tol):
    """Sum across captures of the per-capture row maxima, after a running max over
    +/-doppler_tol (Doppler drift between captures). Returns sorted candidate list."""
    step = dopplers[1] - dopplers[0]
    w = max(0, int(round(doppler_tol / step)))
    from scipy.ndimage import maximum_filter1d

    cands = []
    all_vals = []
    sums = {}
    for conv in rowmaxes[0]:
        for k in rowmaxes[0][conv]:
            tot = np.zeros(dopplers.size)
            for rm in rowmaxes:
                tot += maximum_filter1d(rm[conv][k], size=2 * w + 1, mode="nearest")
            sums[(conv, k)] = tot
            all_vals.append(tot)
    allv = np.concatenate(all_vals)
    med = np.median(allv)
    mad = 1.4826 * np.median(np.abs(allv - med))
    for (conv, k), tot in sums.items():
        i = int(np.argmax(tot))
        # the running max flattens a strong peak into a plateau: report the Doppler of the
        # unfiltered sum inside it
        raw = sum(rm[conv][k] for rm in rowmaxes)
        lo, hi = max(0, i - 2 * w), min(raw.size, i + 2 * w + 1)
        i = lo + int(np.argmax(raw[lo:hi])) if tot[i] > 0 else i
        cands.append({"convention": conv, "k": k, "doppler_hz": float(dopplers[i]),
                      "stack": float(tot[i]), "sigma": float((tot[i] - med) / mad)})
    cands.sort(key=lambda c: c["stack"], reverse=True)
    return cands, med, mad


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("files", nargs="+", help=".iq captures (globs allowed)")
    ap.add_argument("--conventions", nargs="+", default=["direct", "mirror"], choices=["direct", "mirror"])
    ap.add_argument("--doppler-range", type=float, default=ac.DEFAULT_DOPPLER_HZ, help="search +/- Hz (default 10000)")
    ap.add_argument("--coherent-ms", type=int, default=None, help="coherent group length (default: whole capture, <= 10 ms)")
    ap.add_argument("--no-excise", action="store_true", help="do not excise CW lines first")
    ap.add_argument("--pfa", type=float, default=ac.DEFAULT_PFA, help="false-alarm probability per capture search")
    ap.add_argument("--channels", type=int, nargs="+", default=list(CHANNELS))
    ap.add_argument("--top", type=int, default=5)
    ap.add_argument("--candidate-z", type=float, default=None,
                    help="Z above which a cell enters the consistency table (default: threshold for P_FA 50 %%)")
    ap.add_argument("--doppler-tol", type=float, default=300.0, help="Hz, same-satellite Doppler tolerance across captures")
    ap.add_argument("--json", help="write per-capture results here")
    a = ap.parse_args(argv)

    files = []
    for f in a.files:
        hits = sorted(glob.glob(f))
        files.extend(hits if hits else [f])

    per_file, rowmaxes, plan, dump = [], [], None, []
    for f in files:
        results, info, rowmax = search_capture(f, a.conventions, a.doppler_range, a.coherent_ms,
                                               not a.no_excise, a.pfa, tuple(a.channels))
        plan = info["plan"]
        meta = info["meta"]
        print(f"\n{f}: {meta.n_samples} samples, {meta.timestamp}, gw {meta.extra.get('gateware_id', '?')}")
        print(ac.format_report(results, info, top=a.top))
        per_file.append((Path(f).name, results))
        rowmaxes.append(rowmax)
        dump.append({"file": f, "timestamp": meta.timestamp,
                     "results": [{**{k: v for k, v in r.__dict__.items() if k != "extra"},
                                  "margin_db": r.margin_db} for r in results]})

    if len(files) > 1:
        cz = a.candidate_z
        if cz is None:
            cz = ac.threshold(0.5, plan.n_doppler, plan.groups, plan.group_ms, plan.transition,
                              ac.distinct_searches(a.channels, a.conventions))
        print(f"\nConsistency across {len(files)} captures (cells with Z >= {cz:.1f}, Doppler within +/-{a.doppler_tol:.0f} Hz):")
        cons = consistency(per_file, cz, a.doppler_tol)
        rows = []
        for (conv, k), clusters in cons.items():
            for fds, names, zs in clusters:
                rows.append((len(names), conv, k, np.mean(fds), np.ptp(fds), names, zs))
        rows.sort(key=lambda r: (-r[0], -max(r[6])))
        for n, conv, k, fd, spread, names, zs in rows[:15]:
            tag = "REPEATS" if n >= 2 else ""
            print(f"  {conv:6s} k={k:+d}  fd={fd:+8.0f} Hz (spread {spread:4.0f})  in {n} capture(s)  "
                  f"Z={', '.join(f'{z:.1f}' for z in zs)}  {tag}")
        if not rows:
            print("  none")
        cands, med, mad = stack(rowmaxes, plan.dopplers, a.doppler_tol)
        print(f"\nStacked over {len(files)} captures (sum of per-capture row maxima; all rows: median {med:.1f}, "
              f"robust sigma {mad:.2f}):")
        for c in cands[:10]:
            print(f"  {c['convention']:6s} k={c['k']:+d}  fd={c['doppler_hz']:+8.0f} Hz  stack={c['stack']:7.1f}  "
                  f"({c['sigma']:+5.1f} sigma)")
    if a.json:
        Path(a.json).write_text(json.dumps(dump, indent=1, default=float))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
