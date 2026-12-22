#!/usr/bin/env python3
"""The solder-mask gap between the two boards' ground planes, and what it does to the antenna.

The two B.Cu faces meet with solder mask round every opening, so the bare copper does not touch. JLCPCB's mask is
about 15 um thick over copper (0.6 mil in its impedance calculator) and ENIG adds only 3-6 um, so the facing copper
sits roughly 10-40 um apart. The grounds join at DC only through the screws. At RF the gap is a thin parallel-plate
cavity, 80 x 80 mm with open edges, which each probe rod crosses: an impedance in series with each feed, plus
coupling between the two feeds.

This script models that cavity (magnetic-wall modes; each rod as a vertical current spread over its antipad, about
4.7 mm across; copper loss; no dielectric loss, so the resonances come out as sharp as they can). It adds the 2x2
result in series at the probe bases of the openEMS run in runs/nominal, then repeats that run's LNA-side analysis
(patch_openems.evaluate: rod, lines, hybrid, R3): broadside axial ratio, realised RHCP gain and the match at the
LNA, for gaps of 10-300 um and permittivities from air (1.0) to mask (3.8) in the gap. The screws are left out:
their few nH is tens of ohms at 1.6 GHz, against the sub-ohm cavity, so they barely load it.

    python board_gap.py      -> runs/board_gap/summary.json (and a table on stdout)
"""
import argparse
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import patch_openems as po  # noqa: E402

C0, MU0 = 299_792_458.0, 4e-7 * np.pi
SIGMA_CU = 5.8e7
A = 80e-3                                     # board side
PROBES = [(-7.35e-3, 0.0), (0.0, -7.35e-3)]   # X, Y (patch top view, board centre at 0, 0)
R_ANTIPAD = 2.35e-3                           # mean of the patch board's 2.15 mm and the LNA board's 2.55 mm
GAPS_UM = (10, 20, 40, 100, 200, 300)
ERS = (1.0, 1.2, 1.37, 1.6, 2.0, 2.4, 2.74, 3.2, 3.8)


def gap_z(freqs, g, er, nmode=400):
    """(len(freqs), 2, 2) series impedance of the gap cavity at the X / Y rods (ohm)."""
    m = np.arange(nmode + 1)
    M, N = np.meshgrid(m, m, indexing="ij")
    kmn2 = (np.pi / A) ** 2 * (M ** 2 + N ** 2)
    norm = np.where(M == 0, A, A / 2) * np.where(N == 0, A, A / 2)
    w = np.sqrt(np.pi) * R_ANTIPAD                       # square of the antipad's area
    shape = np.sinc(M * w / (2 * A)) * np.sinc(N * w / (2 * A))
    psi = [np.cos(M * np.pi * (x + A / 2) / A) * np.cos(N * np.pi * (y + A / 2) / A) * shape for x, y in PROBES]
    out = np.zeros((len(freqs), 2, 2), complex)
    for k, f in enumerate(freqs):
        delta = 1 / np.sqrt(np.pi * f * MU0 * SIGMA_CU)
        q = g / delta                                     # copper loss of a parallel-plate gap: Q = g / skin depth
        keff2 = (2 * np.pi * f / C0) ** 2 * er * (1 - 1j / q)
        coef = 1j * 2 * np.pi * f * MU0 * g / (norm * (kmn2 - keff2))
        for i in range(2):
            for j in range(2):
                out[k, i, j] = np.sum(coef * psi[i] * psi[j])
    return out


def metrics(res):
    f, inb_s = po.F_FF, (po.F_S >= po.BAND[0]) & (po.F_S <= po.BAND[1])
    inb = (f >= po.BAND[0] - 1) & (f <= po.BAND[1] + 1)
    return dict(ar_max_db=float(res["ar"][inb].max()), g_rhcp_min_dbic=float(res["g_r"][inb].min()),
                s11_lna_worst_db=float(res["net_s"]["s11_in"][inb_s].max()))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--run", default=os.path.join(HERE, "runs", "nominal"))
    args = ap.parse_args()
    d = np.load(os.path.join(args.run, "fields.npz"))
    data = {k: d[k] for k in ("S_s", "S_ff", "I_ff", "E_bs")}
    p = argparse.Namespace(**json.load(open(os.path.join(args.run, "summary.json")))["params"])
    base = metrics(po.evaluate(p, data))
    print("no gap (the openEMS run):", base)
    zs0, zff0 = po.s_to_z(data["S_s"]), po.s_to_z(data["S_ff"])
    rows = []
    for g_um in GAPS_UM:
        for er in ERS:
            g = g_um * 1e-6
            zg_s, zg_ff = gap_z(po.F_S, g, er), gap_z(po.F_FF, g, er)
            dat = dict(data, S_s=po.z_to_s(zs0 + zg_s), S_ff=po.z_to_s(zff0 + zg_ff))
            r = metrics(po.evaluate(p, dat))
            inb = (po.F_S >= po.BAND[0]) & (po.F_S <= po.BAND[1])
            rows.append(dict(gap_um=g_um, er=er, zgap_xx_max_ohm=float(np.abs(zg_s[inb, 0, 0]).max()),
                             zgap_xy_max_ohm=float(np.abs(zg_s[inb, 0, 1]).max()),
                             d_ar_db=r["ar_max_db"] - base["ar_max_db"],
                             d_gain_db=r["g_rhcp_min_dbic"] - base["g_rhcp_min_dbic"],
                             d_s11_db=r["s11_lna_worst_db"] - base["s11_lna_worst_db"]))
    worst = {}
    for g_um in GAPS_UM:
        rs = [r for r in rows if r["gap_um"] == g_um]
        worst[g_um] = dict(zgap_xx_max_ohm=max(r["zgap_xx_max_ohm"] for r in rs),
                           zgap_xy_max_ohm=max(r["zgap_xy_max_ohm"] for r in rs),
                           d_ar_db_worst=max(r["d_ar_db"] for r in rs),
                           d_gain_db_worst=min(r["d_gain_db"] for r in rs),
                           d_s11_db_worst=max(r["d_s11_db"] for r in rs))
    print("\ngap (um) | |Z| at a rod, max (ohm) | X-Y |Z| max (ohm) | AR change (dB) | gain change (dB) | LNA S11 change (dB)")
    for g_um, w in worst.items():
        print("%8d | %24.3f | %18.4f | %+14.3f | %+16.3f | %+18.2f" % (g_um, w["zgap_xx_max_ohm"], w["zgap_xy_max_ohm"],
                                                                    w["d_ar_db_worst"], w["d_gain_db_worst"],
                                                                    w["d_s11_db_worst"]))
    print("(each row: the worst over er = %s in the gap, across 1597.55-1605.89 MHz)" % ", ".join(str(e) for e in ERS))
    out = os.path.join(HERE, "runs", "board_gap")
    os.makedirs(out, exist_ok=True)
    json.dump(dict(no_gap=base, worst_per_gap=worst, rows=rows, r_antipad_mm=R_ANTIPAD * 1e3, ers=ERS),
              open(os.path.join(out, "summary.json"), "w"), indent=1)


if __name__ == "__main__":
    main()
