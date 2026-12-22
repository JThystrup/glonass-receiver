"""Propagation check of glonass.ephemeris.sat_state against real broadcast data.

For every satellite, each RINEX record is propagated +30 min and compared with the
next record (and +15 min forward vs -15 min backward from the next record). Prints
median / p95 / max statistics. Example (IGS merged BRDC file for 2026-09-20):

    python scripts/validate_glonass_ephemeris.py BRDC00IGS_R_20262630000_01D_MN.rnx.gz

Public sources: https://igs.bkg.bund.de/root_ftp/IGS/BRDC/<yyyy>/<doy>/
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from glonass.ephemeris import sat_state, semi_major_axis
from glonass.rinex_nav import by_slot, read_glonass_nav, toc_utc


def stats(x) -> str:
    x = np.asarray(x)
    return f"n={x.size:5d} median {np.median(x):.3g}  p95 {np.percentile(x, 95):.3g}  max {x.max():.3g}"


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("rinex")
    ap.add_argument("--include-unhealthy", action="store_true")
    args = ap.parse_args()
    hdr, ephs = read_glonass_nav(args.rinex)
    print(f"RINEX {hdr.version}  tau_c={hdr.tau_c_s}  GLONASS records={len(ephs)}")
    pos30, mid15, vel30, clk30, radius, sma = [], [], [], [], [], []
    for lst in by_slot(ephs).values():
        for a, b in zip(lst, lst[1:]):
            if (toc_utc(b) - toc_utc(a)).total_seconds() != 1800:
                continue
            if not args.include_unhealthy and not (a.healthy() and b.healthy()):
                continue
            p, v, c = sat_state(a, a.tb_s + 1800.0)
            pos30.append(np.linalg.norm(p - np.array(b.pos_m)))
            vel30.append(np.linalg.norm(v - np.array(b.vel_mps)))
            clk30.append(abs(c + b.tau_n_s))
            pa, _, _ = sat_state(a, a.tb_s + 900.0)
            pb, _, _ = sat_state(b, b.tb_s - 900.0)
            mid15.append(np.linalg.norm(pa - pb))
        for e in lst:
            radius.append(np.linalg.norm(e.pos_m) / 1e3)
            sma.append(semi_major_axis(np.array(e.pos_m), np.array(e.vel_mps)) / 1e3)
    print("+30 min position error [m]      ", stats(pos30))
    print("15 min midpoint fwd/bwd [m]     ", stats(mid15))
    print("+30 min velocity error [m/s]    ", stats(vel30))
    print("+30 min clock error [s]         ", stats(clk30))
    print(f"radius {min(radius):.1f}..{max(radius):.1f} km, semi-major axis {min(sma):.1f}..{max(sma):.1f} km")


if __name__ == "__main__":
    main()
