"""Summarise a live receiver log (pi_monitor.py / uart_capture.py format: '<time> <sentence>').

    python scripts/live_log_summary.py monitor_20261025.log [--sweeps N]

Per acquisition sweep ($PGLNS,A lines, one per channel k; flags bit0 = CFAR detection, bit1 = ratio
detection, 16 = verification retry): each channel's ptm score (detection threshold 2063 for one 3 ms
snapshot, 1321 for two), then the tracking timeline ($PGLNS,C: k, state, C/N0, flags), the satellite IDs
from $GLGSV, and the fix count from $GNGGA.
"""
from __future__ import annotations
import argparse, re
from collections import OrderedDict

def main() -> None:
    ap = argparse.ArgumentParser(); ap.add_argument("log"); ap.add_argument("--sweeps", type=int, default=10)
    a = ap.parse_args()
    sweeps, cur, last_k = [], OrderedDict(), None
    track, gsv, fixes, gga, status = [], {}, 0, 0, []
    for line in open(a.log, encoding="utf-8", errors="replace"):
        parts = line.strip().split(" ", 1)
        if len(parts) < 2: continue
        t, s = parts
        if s.startswith("$PGLNS,A,"):
            f = s.split("*")[0].split(",")
            k, flags, fd, ptm, cn0 = int(f[3]), int(f[4]), int(f[5]), int(f[8]), int(f[9]) / 10
            if last_k is not None and k <= last_k and k in cur and not (flags & 4) and not (flags & 16):
                sweeps.append((t, cur)); cur = OrderedDict()
            key = k if k not in cur else f"{k}v{len(cur)}"
            cur[key] = (ptm, flags, fd, cn0); last_k = k
        elif s.startswith("$PGLNS,C,"):
            m = re.findall(r"([+-]\d)([A-Z])(\d+)([A-Z]*)", s)
            if m: track.append((t, m))
        elif s.startswith("$GLGSV"):
            f = s.split("*")[0].split(",")[4:]
            for i in range(0, len(f) - 3, 4):
                if f[i].isdigit():
                    gsv.setdefault(int(f[i]), []).append(f[i + 3])
        elif s.startswith("$GNGGA"):
            gga += 1
            q = s.split(",")
            if len(q) > 6 and q[6] not in ("", "0"): fixes += 1
        elif s.startswith("$PGLNS,S,"):
            status.append((t, s.split("*")[0]))
    if cur: sweeps.append((t, cur))
    print(f"{len(sweeps)} sweeps; showing the last {min(a.sweeps, len(sweeps))}")
    for t, sw in sweeps[-a.sweeps:]:
        row = " ".join(f"{k:+d}:{v[0]}{'*' if v[1] & 3 else ''}" for k, v in sw.items() if isinstance(k, int))
        print(f"  {t[11:19]}  {row}")
    print(f"tracking samples: {len(track)}")
    seen = {}
    for t, m in track:
        for k, st, cn0, fl in m:
            d = seen.setdefault(k, [t, t, [], set()]); d[1] = t; d[2].append(int(cn0)); d[3].add(st + fl)
    for k, (t0, t1, cns, sts) in sorted(seen.items(), key=lambda x: int(x[0])):
        print(f"  k={k}  {t0[11:19]}..{t1[11:19]}  C/N0 {min(cns)}-{max(cns)}  states {','.join(sorted(sts))}")
    print("GSV satellite IDs (slot = ID-64): " + ", ".join(f"{sid}(slot {sid-64})" for sid in sorted(gsv)))
    print(f"GGA epochs {gga}, with a fix {fixes}")
    if status: print("last status:", status[-1][1])

if __name__ == "__main__":
    main()
