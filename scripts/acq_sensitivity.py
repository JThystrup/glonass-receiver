#!/usr/bin/env python
"""Sensitivity of the 8 ms acquisition modes on 2-bit quantised synthetic captures.

    python scripts/acq_sensitivity.py calibrate --captures 60 --out DIR
    python scripts/acq_sensitivity.py pd --cn0 28 30 32 34 36 38 40 --trials 40 --out DIR
    python scripts/acq_sensitivity.py pd --cw-db -4.6 --cn0 34 36 38 40 --k 6 --out DIR
    python scripts/acq_sensitivity.py report --out DIR

Captures come from :func:`glonass.sim_capture.synth_capture` (``glonass.simulate`` per
satellite, unit-power complex noise, MAX2769B-style 2-bit sign/magnitude quantisation at
the 170/512 AGC point), 8 ms at 19.2 MSPS centred on 1602 MHz -- the bench capture.

Modes compared (all searched over +/-10 kHz):
    coh8      8 ms coherent, one symbol flip searched     (glonass.acquire_coherent)
    coh8nf    8 ms coherent, no flip search
    coh4x2    2 x 4 ms coherent, flip searched per half, summed in power
    nc1x8     8 x 1 ms summed in power, CFAR-normalised   (250 Hz bins)
    legacy    glonass.acquire.acquire_channel, 8 x 1 ms, 500 Hz bins, metric = peak/2nd peak

``calibrate`` runs noise-only captures through every mode and records the per-channel
maximum of the statistic. ``report`` fits the effective number of independent cells
``N_eff`` per mode (median of the per-channel maximum), checks the fit at the 90th
percentile, prints the thresholds for P_FA = 1 % over a 14-channel search, and turns the
``pd`` trials into detection probability and the C/N0 needed for 50 % / 90 % detection.
A detection counts only if the peak is within 1.5 chips of the true code phase and
within 150 Hz of the true Doppler (300 Hz for the 1 ms modes nc1x8 and legacy, whose
Doppler resolution is coarser).
"""

from __future__ import annotations

import argparse
import json
import sys
from multiprocessing import Pool
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from glonass import acquire_coherent as ac  # noqa: E402
from glonass.acquire import acquire_channel  # noqa: E402
from glonass.capture_format import AGC_MAGNITUDE_DENSITY, decode_levels, quantise_levels  # noqa: E402
from glonass.constants import CHANNELS, CODE_CHIPS, L1_BASE_HZ, channel_frequency  # noqa: E402
from glonass.sim_capture import SimSatellite, synth_capture  # noqa: E402
from glonass.simulate import Satellite, simulate  # noqa: E402

FS = 19.2e6
DUR = 0.008
DOPPLER = 10_000.0
MODES = {  # name: (coherent_ms, transition)
    "coh8": (8, True),
    "coh8nf": (8, False),
    "coh4x2": (4, True),
    "nc1x8": (1, False),
}
PFA = 0.01
N_CHANNELS = 14


def _plans():
    return {m: ac.make_plan(FS, int(DUR * FS), doppler_range=(-DOPPLER, DOPPLER), n_ms=8,
                            coherent_ms=c, transition=t) for m, (c, t) in MODES.items()}


def chip_err(a, b):
    d = (a - b) % CODE_CHIPS
    return min(d, CODE_CHIPS - d)


def capture_with_cw(sat: SimSatellite | None, seed: int, cw_db: float | None, cw_hz: float):
    """synth_capture's single-block path with an optional CW line added before the ADC.

    ``cw_db`` is the CW power relative to the total input power (e.g. -4.6 dB as measured
    on the bench). The AGC then sets the threshold on noise + CW, as the chip does."""
    if cw_db is None:
        cap = synth_capture([sat] if sat else [], DUR, FS, seed=seed)
        return decode_levels(cap.nibbles)
    n = int(round(DUR * FS))
    rng = np.random.default_rng([seed, 0])
    x = (rng.standard_normal(n) + 1j * rng.standard_normal(n)) / np.sqrt(2.0)
    if sat is not None:
        s = Satellite(k=sat.k, cn0_dbhz=sat.cn0_dbhz, doppler_hz=sat.doppler_hz,
                      code_phase_chips=float(sat.code_phase_chips(0.0)),
                      carrier_phase_rad=sat.carrier_phase_rad, data_bits=sat.data_bits)
        x = x + simulate([s], DUR, FS, noise=False, symbol_offset_s=float(sat.tx_time(0.0)), seed=seed)
    # P_cw / (1 + P_cw) = 10^(cw_db/10)
    r = 10.0 ** (cw_db / 10.0)
    p_cw = r / (1.0 - r)
    t = np.arange(n) / FS
    x = x + np.sqrt(p_cw) * np.exp(2j * np.pi * cw_hz * t + 1j * rng.uniform(0, 2 * np.pi))
    levels, _ = quantise_levels(x, density=AGC_MAGNITUDE_DENSITY)
    return levels


# --------------------------------------------------------------------------
# workers
# --------------------------------------------------------------------------
def _init():
    ac.FFT_WORKERS = 1


def _search_all_modes(iq, k, plans, excise=False):
    x = (iq - iq.mean()).astype(np.complex64)
    if excise:
        x, _ = ac.excise_lines(x)
    out = {}
    blocks = ac._baseband_blocks(x, next(iter(plans.values())), channel_frequency(k) - L1_BASE_HZ)
    for m, plan in plans.items():
        stat, rowmed, tpos = ac._channel_search(blocks, plan)
        z = stat / ac._noise_reference(rowmed)[:, None]
        di, mi = np.unravel_index(int(np.argmax(z)), z.shape)
        spc = plan.fs_dec / 511e3
        out[m] = {
            "z": float(z[di, mi]),
            "fd": float(plan.dopplers[di]),
            "phase": float((CODE_CHIPS - mi / spc) % CODE_CHIPS),
        }
    old = acquire_channel(iq, FS, k, doppler_range=(-DOPPLER, DOPPLER), noncoherent=8)
    out["legacy"] = {"z": float(old.metric), "p2m": float(old.peak_to_mean),
                     "fd": float(old.doppler_hz), "phase": float(old.code_phase_chips)}
    return out


def _calib_job(seed):
    plans = _plans()
    iq = capture_with_cw(None, 10_000 + seed, None, 0.0)
    return {str(k): _search_all_modes(iq, k, plans) for k in CHANNELS}


def _pd_job(args):
    cn0, trial, k, cw_db, cw_hz, excise = args
    rng = np.random.default_rng([int(cn0 * 10), trial, 77])
    sat = SimSatellite(k=k, cn0_dbhz=cn0, doppler_hz=float(rng.uniform(-5000, 5000)),
                       tx_time_s=float(rng.uniform(0.0, 2.0)),
                       carrier_phase_rad=float(rng.uniform(0, 2 * np.pi)))
    iq = capture_with_cw(sat, 20_000 + trial + int(cn0 * 1000), cw_db, cw_hz)
    res = _search_all_modes(iq, k, _plans(), excise=excise)
    truth = {"fd": sat.doppler_hz, "phase": float(sat.code_phase_chips(0.0))}
    for m, r in res.items():
        tol_fd = 300.0 if m == "legacy" else 150.0
        r["correct"] = bool(chip_err(r["phase"], truth["phase"]) < 1.5 and abs(r["fd"] - truth["fd"]) < tol_fd)
    return {"cn0": cn0, "trial": trial, "k": k, "truth": truth, "res": res}


# --------------------------------------------------------------------------
# commands
# --------------------------------------------------------------------------
def cmd_calibrate(a):
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    with Pool(a.procs, initializer=_init) as pool:
        rows = pool.map(_calib_job, range(a.captures))
    (out / "calib.json").write_text(json.dumps(rows))
    print(f"wrote {out / 'calib.json'}: {len(rows)} captures x {len(CHANNELS)} channels")
    return 0


def cmd_pd(a):
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    jobs = [(cn0, t, a.k, a.cw_db, a.cw_hz, a.excise) for cn0 in a.cn0 for t in range(a.trials)]
    with Pool(a.procs, initializer=_init) as pool:
        rows = pool.map(_pd_job, jobs)
    name = a.tag or ("pd" if a.cw_db is None else f"pd_cw{a.cw_db:+.1f}" + ("_exc" if a.excise else ""))
    (out / f"{name}.json").write_text(json.dumps(rows))
    print(f"wrote {out / (name + '.json')}: {len(rows)} trials")
    return 0


def fit_neff(calib, mode, plans):
    zmax = np.array([row[str(k)][mode]["z"] for row in calib for k in CHANNELS])
    c, t = MODES[mode]
    plan = plans[mode]
    G = plan.groups
    med = np.median(zmax)
    n_eff = np.log(2.0) / ac.gamma_tail(med, G)  # P(max <= med) = 0.5
    per_cell = n_eff / (plan.n_doppler * CODE_CHIPS)
    p90 = np.quantile(zmax, 0.9)
    pred90 = -np.expm1(n_eff * np.log1p(-ac.gamma_tail(p90, G)))  # P(max > p90) predicted
    return zmax, per_cell, pred90


def cmd_report(a):
    out = Path(a.out)
    plans = _plans()
    calib = json.loads((out / "calib.json").read_text())
    thr = {}
    print(f"Noise-only calibration: {len(calib)} captures x {len(CHANNELS)} channels")
    for m in MODES:
        zmax, per_cell, pred90 = fit_neff(calib, m, plans)
        c, t = MODES[m]
        plan = plans[m]
        if a.use_module_constants:
            per_cell = ac.neff_per_cell(c, t)
        n_eff = per_cell * plan.n_doppler * CODE_CHIPS
        thr[m] = ac.threshold(PFA, plan.n_doppler, plan.groups, c, t, N_CHANNELS) if a.use_module_constants else \
            _thr_from(per_cell, plan, PFA, N_CHANNELS)
        emp = np.mean([max(row[str(k)][m]["z"] for k in CHANNELS) > thr[m] for row in calib])
        print(f"  {m:7s} groups={plan.groups} n_doppler={plan.n_doppler:4d}  per-channel max: median {np.median(zmax):6.2f} "
              f"p90 {np.quantile(zmax, 0.9):6.2f} max {zmax.max():6.2f}  ->  N_eff/cell = {per_cell:.3f} "
              f"(N_eff {n_eff:.3g}; P(max>p90) model {pred90:.3f} vs 0.100)  thr(PFA 1 %, 14 ch) = {thr[m]:.2f}  "
              f"empirical 14-ch PFA {emp:.3f}")
    lz = np.array([row[str(k)]["legacy"]["z"] for row in calib for k in CHANNELS])
    l14 = np.array([max(row[str(k)]["legacy"]["z"] for k in CHANNELS) for row in calib])
    print(f"  legacy  metric (peak/2nd): per-channel median {np.median(lz):.3f} max {lz.max():.3f}; "
          f"14-ch searches with any metric >= 2.5: {np.mean(l14 >= 2.5):.3f}")
    thr["legacy"] = 2.5

    for f in sorted(out.glob("pd*.json")):
        rows = json.loads(f.read_text())
        cn0s = sorted({r["cn0"] for r in rows})
        print(f"\n{f.name}: {len(rows)} trials, k={rows[0]['k']}")
        hdr = "  C/N0  " + "  ".join(f"{m:>8s}" for m in thr)
        print(hdr + "    (detection probability; mean Z at the true cell for coh8 / nc1x8)")
        pd_tab = {m: [] for m in thr}
        for r in rows:  # re-score: Doppler tolerance follows each mode's resolution
            for m, q in r["res"].items():
                tol = 300.0 if m in ("legacy", "nc1x8") else 150.0
                q["correct"] = bool(chip_err(q["phase"], r["truth"]["phase"]) < 1.5
                                    and abs(q["fd"] - r["truth"]["fd"]) < tol)
        for cn0 in cn0s:
            rr = [r for r in rows if r["cn0"] == cn0]
            line = f"  {cn0:4.1f}  "
            for m in thr:
                pdv = np.mean([r["res"][m]["correct"] and r["res"][m]["z"] >= thr[m] for r in rr])
                pd_tab[m].append(pdv)
                line += f"  {pdv:8.2f}"
            zc = np.mean([r["res"]["coh8"]["z"] for r in rr if r["res"]["coh8"]["correct"]] or [np.nan])
            zn = np.mean([r["res"]["nc1x8"]["z"] for r in rr if r["res"]["nc1x8"]["correct"]] or [np.nan])
            print(line + f"    {zc:7.1f} / {zn:6.1f}")
        print("  C/N0 for Pd = 50 % / 90 % (linear interpolation):")
        need = {}
        for m in thr:
            p = np.array(pd_tab[m])
            need[m] = (_interp(cn0s, p, 0.5), _interp(cn0s, p, 0.9))
            print(f"    {m:8s} {need[m][0]:6.2f} / {need[m][1]:6.2f} dB-Hz")
        for ref in ("nc1x8", "legacy"):
            g50 = need[ref][0] - need["coh8"][0]
            g90 = need[ref][1] - need["coh8"][1]
            print(f"  gain coh8 vs {ref}: {g50:+.2f} dB at Pd 50 %, {g90:+.2f} dB at Pd 90 %")
    return 0


def _thr_from(per_cell, plan, pfa, n_searches):
    n_eff = per_cell * plan.n_doppler * CODE_CHIPS * n_searches
    p_cell = -np.expm1(np.log1p(-pfa) / n_eff)
    lo, hi = 0.0, 300.0
    for _ in range(200):
        mid = 0.5 * (lo + hi)
        if ac.gamma_tail(mid, plan.groups) > p_cell:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def _interp(x, p, target):
    x = np.asarray(x, float)
    p = np.maximum.accumulate(np.asarray(p, float))  # monotone envelope
    if p[0] >= target:
        return float(x[0])
    if p[-1] < target:
        return float("nan")
    i = int(np.argmax(p >= target))
    return float(x[i - 1] + (target - p[i - 1]) * (x[i] - x[i - 1]) / max(p[i] - p[i - 1], 1e-9))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--procs", type=int, default=8)
    sub = ap.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("calibrate")
    s.add_argument("--captures", type=int, default=60)
    s.add_argument("--out", required=True)
    s.set_defaults(func=cmd_calibrate)
    s = sub.add_parser("pd")
    s.add_argument("--cn0", type=float, nargs="+", default=[28, 30, 32, 34, 36, 38, 40])
    s.add_argument("--trials", type=int, default=40)
    s.add_argument("--k", type=int, default=1)
    s.add_argument("--cw-db", type=float, default=None, help="add a CW line at this power relative to the total")
    s.add_argument("--cw-hz", type=float, default=3.585628e6)
    s.add_argument("--excise", action="store_true", help="run excise_lines before every mode except legacy")
    s.add_argument("--tag")
    s.add_argument("--out", required=True)
    s.set_defaults(func=cmd_pd)
    s = sub.add_parser("report")
    s.add_argument("--out", required=True)
    s.add_argument("--use-module-constants", action="store_true",
                   help="threshold with the N_eff constants stored in glonass.acquire_coherent")
    s.set_defaults(func=cmd_report)
    a = ap.parse_args(argv)
    return a.func(a)


if __name__ == "__main__":
    raise SystemExit(main())
