"""Re-solve the live receiver's PVT epochs offline from its debug log.

The firmware (firmware/gnss/nmea_out.c, nmea_out_dbg_solve) logs every solver attempt as
    $PGLNS,Q,<ms>,<status>,<iter>,<n_used>,<n_obs>,<err slot>,<err x1000>,<t_rx s>,<t_rx ns>[,<pdop x10>,<aided>]
    $PGLNS,R,<ms>,<x>,<y>,<z>,<lat e7>,<lon e7>,<h m>,<bias us>          (when it filled a position)
    $PGLNS,O,<ms>,<slot>,<k>,<tx s>,<tx ns>,<cn0 x10>,<dop x10>           (one per observation)
This script groups them by <ms>, feeds the same transmit times and receiver time to the reference solver
glonass/pvt.py with broadcast ephemerides from a RINEX nav file (IGS BRDC), and prints both solutions
side by side, with the per-satellite residuals -- a cross-check of the firmware's measurements and solver
against an independent orbit source.

    python scripts/resolve_log.py <monitor log> <BRDC .rnx> [--height-aid M] [--max-eph-age S] [--last N] [--near LAT,LON]
"""
from __future__ import annotations

import argparse
import math
import re
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from glonass import pvt  # noqa: E402
from glonass.rinex_nav import read_glonass_nav  # noqa: E402

LINE = re.compile(r"\$PGLNS,([QRO]),([^*]*)\*")
STATUS = {0: "OK", 1: "TOO_FEW", 2: "GEOMETRY", 3: "NO_CONV", 4: "EPH_AGE", 5: "RESIDUALS", 6: "IMPLAUSIBLE",
          7: "BAD_INPUT"}


def parse(path):
    """{ms: {"Q": [...], "R": [...], "O": [[...], ...], "utc": str}} keyed by the Q line's <ms>; the R and
    O lines that follow a Q belong to it (their own <ms> runs on while they are formatted).  A 3D attempt
    and its height-aided retry in one epoch are two Q lines a few ms apart: the retry (the later Q, the
    same O lines) is the one kept, as the epoch of the first."""
    ep = {}
    e = None
    for line in open(path, encoding="ascii", errors="replace"):
        m = LINE.search(line)
        if not m:
            continue
        kind, f = m.group(1), m.group(2).split(",")
        if kind == "Q":
            ms = int(f[0])
            prev = max(ep) if ep else None
            if prev is not None and 0 <= ms - prev < 400 and "R" not in ep[prev]:
                ms = prev  # the height-aided retry of the same epoch
            e = ep.setdefault(ms, {"O": [], "utc": line.split(" ", 1)[0]})
        elif e is None:
            continue
        if kind == "O":
            if not any(o[0] == int(f[1]) for o in e["O"]):
                e["O"].append([int(f[1]), int(f[2]), int(f[3]) + int(f[4]) * 1e-9, int(f[5]) / 10.0,
                               int(f[6]) / 10.0])
        elif kind == "Q":
            e.setdefault("Qs", []).append(f)
            e["Q"] = f
        else:
            e["R"] = f
    return ep


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("log")
    ap.add_argument("rinex")
    ap.add_argument("--height-aid", type=float, default=None, help="hold this ellipsoidal height (m)")
    ap.add_argument("--max-eph-age", type=float, default=1800.0, help="ephemeris age limit (s); larger to use an older BRDC file")
    ap.add_argument("--last", type=int, default=10, help="epochs to show (the last N)")
    ap.add_argument("--near", default=None, help="LAT,LON: also print the distance to this point")
    a = ap.parse_args(argv)
    _, ephs = read_glonass_nav(a.rinex)
    near = None
    if a.near:
        la, lo = (float(v) for v in a.near.split(","))
        near = (la, lo)
    eps = [(ms, e) for ms, e in sorted(parse(a.log).items()) if "Q" in e and e["O"]]
    for ms, e in eps[-a.last:]:
        q = e["Q"]
        t_rx = int(q[7]) + int(q[8]) * 1e-9
        aided = len(q) > 10 and q[10] == "1"
        fw = f"fw {STATUS.get(int(q[1]), q[1])} it={q[2]} used={q[3]}/{q[4]}"
        if len(q) > 9:
            fw += f" pdop={int(q[9]) / 10:.1f}" + (" 2D" if aided else "")
        if "R" in e:
            r = e["R"]
            fw += f"  ({int(r[4]) / 1e7:.5f}, {int(r[5]) / 1e7:.5f}, h {r[6]} m, bias {r[7]} us)"
        print(f"{e['utc']} ms={ms} t_rx={t_rx:.6f}  {fw}")
        obs = [pvt.Observation(slot=o[0], k=o[1], transmit_time_s=o[2], cn0_dbhz=o[3], doppler_hz=o[4])
               for o in e["O"]]
        for h_aid in ([None, a.height_aid] if a.height_aid is not None else [None]):
            tag = "py 3D" if h_aid is None else f"py 2D@{h_aid:.0f}"
            try:
                s = pvt.solve_pvt(obs, ephs, t_rx, config=pvt.PVTConfig(height_aid_m=h_aid, max_eph_age_s=a.max_eph_age))
                msg = (f"OK ({s.lat_deg:.5f}, {s.lon_deg:.5f}, h {s.height_m:.0f} m) bias {s.clock_bias_s * 1e6:.1f} us"
                       f" pdop {s.pdop:.1f}")
                if near:
                    d = pvt.geodetic_to_ecef(math.radians(near[0]), math.radians(near[1]), s.height_m)
                    msg += f" | {np.linalg.norm(np.asarray(d) - s.ecef_m) / 1000:.2f} km from --near"
                res = " ".join(f"{sl}:{v:+.1f}" for sl, v in s.residuals_m.items())
                print(f"    {tag}: {msg}  res[m] {res}")
            except pvt.PVTError as err:
                sol = err.details.get("solution")
                extra = ""
                if sol is not None:
                    extra = f" -> ({sol.lat_deg:.5f}, {sol.lon_deg:.5f}, h {sol.height_m:.0f} m)"
                print(f"    {tag}: {err.name}: {err}{extra}")
        for o in e["O"]:
            print(f"      slot {o[0]:2d} k{o[1]:+d} tx {o[2]:.9f}  cn0 {o[3]:.1f}  dop {o[4]:+.1f}")


if __name__ == "__main__":
    main()
