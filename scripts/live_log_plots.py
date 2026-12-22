"""Plots and headline statistics of a live receiver log (scripts/pi_monitor.py format).

    python scripts/live_log_plots.py <monitor log> <out dir> [--rinex BRDC.rnx] [--near LAT,LON] [--alt-tag]

Writes <out dir>/live_timeline.png (fix mode, satellites tracked/used, per-satellite C/N0, distance from
--near per fix, all on one UTC axis) and <out dir>/live_stats.png (accuracy CDF by fix mode, C/N0 per
satellite, time budget), and prints the statistics.  --rinex adds each slot's frequency channel k to the
labels.  Lines used: $PGLNS,S (1 Hz status), $GNGGA/$GLGGA + GSA (fixes, 2D/3D), $GLGSV (C/N0 per slot),
$PGLNS,Q (solver status; 6 = refused by the plausibility gate).
"""
from __future__ import annotations

import argparse
import collections
import datetime as dt
import math
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.dates as mdates  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.colors import LinearSegmentedColormap, Normalize  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

# reference palette (dataviz skill): light surface, ink, categorical slots, status, blue ramp
SURFACE, INK, INK2, MUTED, GRID = "#fcfcfb", "#0b0b0b", "#52514e", "#8a8984", "#e8e7e3"
C_2D, C_3D = "#2a78d6", "#eb6834"          # categorical slots 1, 2
C_SEARCH, C_TRACK = "#dddcd6", "#a9a8a1"    # neutral states
C_BAD = "#d03b3b"                            # status: critical
BLUE_RAMP = ["#cde2fb", "#9ec5f4", "#6da7ec", "#3987e5", "#256abf", "#184f95", "#0d366b"]
CN0_CMAP = LinearSegmentedColormap.from_list("cn0", BLUE_RAMP)
WILD_M = 1000.0  # a fix this far from --near counts as wild


def parse(path):
    S, fixes, gsv, q = [], [], collections.defaultdict(list), []
    last_gga = None
    for line in open(path, encoding="ascii", errors="replace"):
        if len(line) < 25 or line[4] != "-":
            continue
        try:
            t = dt.datetime.strptime(line[:23], "%Y-%m-%dT%H:%M:%S.%f")
        except ValueError:
            continue
        body = line[24:].split("*")[0]
        f = body.split(",")
        if body.startswith("$PGLNS,S,") and len(f) >= 8:
            S.append((t, int(f[2]), f[3], int(f[6]), int(f[7]), int(f[4])))
        elif body[3:6] == "GGA" and len(f) > 9:
            last_gga = None
            if f[6] not in ("", "0", "7"):  # 7: a time-only epoch, the held position repeated
                lat = int(f[2][:2]) + float(f[2][2:]) / 60.0
                lat = -lat if f[3] == "S" else lat
                lon = int(f[4][:3]) + float(f[4][3:]) / 60.0
                lon = -lon if f[5] == "W" else lon
                last_gga = {"t": t, "lat": lat, "lon": lon, "nsat": int(f[7]), "hdop": float(f[8] or "nan"),
                            "mode": None}
                fixes.append(last_gga)
        elif body[3:6] == "GSA" and last_gga is not None and last_gga["mode"] is None:
            last_gga["mode"] = f[2]
        elif body[3:6] == "GSV":
            for i in range(4, len(f) - 3, 4):
                try:
                    sid = int(f[i])
                except ValueError:
                    continue
                if 65 <= sid <= 96 and f[i + 3].strip():
                    gsv[sid - 64].append((t, int(f[i + 3])))
        elif body.startswith("$PGLNS,Q,") and len(f) > 3:
            q.append((t, int(f[3])))
    return S, fixes, gsv, q


def runs(times, values, max_gap_s=2.5):
    """[(t0, t1, value)] of consecutive samples with the same value."""
    out = []
    for t, v in zip(times, values):
        if out and out[-1][2] == v and (t - out[-1][1]).total_seconds() <= max_gap_s:
            out[-1][1] = t
        else:
            out.append([t, t, v])
    return out


def style(ax):
    ax.set_facecolor(SURFACE)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color(GRID)
    ax.tick_params(colors=INK2, labelsize=8)
    ax.grid(True, color=GRID, lw=0.6)
    ax.set_axisbelow(True)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("log")
    ap.add_argument("out")
    ap.add_argument("--rinex")
    ap.add_argument("--near", help="reference position LAT,LON for the distances (default: the median of the log's fixes)")
    a = ap.parse_args(argv)
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    S, fixes, gsv, q = parse(a.log)
    if a.near:
        lat0, lon0 = (float(v) for v in a.near.split(","))
    else:
        lat0 = sorted(fx["lat"] for fx in fixes)[len(fixes) // 2] if fixes else 0.0
        lon0 = sorted(fx["lon"] for fx in fixes)[len(fixes) // 2] if fixes else 0.0
    kx = 111195.0 * math.cos(math.radians(lat0))
    kmap = {}
    if a.rinex:
        from glonass.rinex_nav import read_glonass_nav
        for e in read_glonass_nav(a.rinex)[1]:
            if e.freq_num is not None:
                kmap[e.slot] = e.freq_num
    for fx in fixes:
        fx["d"] = math.hypot((fx["lat"] - lat0) * 111195.0, (fx["lon"] - lon0) * kx)
        fx["wild"] = fx["d"] > WILD_M

    # ---- per-second state from the status line --------------------------------------------------------
    st_t = [s[0] for s in S]
    fix_mode = {fx["t"].replace(microsecond=0): ("bad" if fx["wild"] else ("3D" if fx["mode"] == "3" else "2D"))
                for fx in fixes}
    state = []
    for t, _up, m, _trk, _used, _cpu in S:
        if m.startswith("A"):
            state.append("search")
        elif m == "F":
            state.append(fix_mode.get(t.replace(microsecond=0), fix_mode.get((t - dt.timedelta(seconds=1)).replace(microsecond=0), "2D")))
        elif m == "T":
            state.append("track")
        else:
            state.append("other")
    restarts = [S[i][0] for i in range(1, len(S)) if S[i][1] < S[i - 1][1]]
    t_lo, t_hi = st_t[0], st_t[-1]

    # ---- timeline figure --------------------------------------------------------------------------------
    slots = sorted(gsv, key=lambda s: gsv[s][0][0])
    fig, axes = plt.subplots(4, 1, figsize=(13, 10.5), sharex=True,
                             gridspec_kw={"height_ratios": [0.55, 1.0, max(1.6, 0.26 * len(slots)), 1.5]})
    fig.patch.set_facecolor(SURFACE)
    colors = {"search": C_SEARCH, "track": C_TRACK, "2D": C_2D, "3D": C_3D, "bad": C_BAD, "other": "#ffffff"}
    labels = {"search": "searching", "track": "tracking, no fix", "2D": "2D fix (height held)", "3D": "3D fix",
              "bad": "wild fix (> 1 km)"}
    ax = axes[0]
    style(ax)
    ax.grid(False)
    for t0, t1, v in runs(st_t, state):
        ax.broken_barh([(mdates.date2num(t0), max(mdates.date2num(t1) - mdates.date2num(t0), 1.2e-5))], (0, 1),
                       color=colors[v], lw=0)
    ax.set_yticks([])
    ax.set_ylim(0, 1)
    ax.set_title("Receiver state", loc="left", fontsize=10, color=INK)
    handles = [plt.Rectangle((0, 0), 1, 1, color=colors[k]) for k in labels]
    ax.legend(handles, labels.values(), ncol=5, fontsize=8, frameon=False, loc="lower right",
              bbox_to_anchor=(1.0, 1.0), labelcolor=INK2, borderaxespad=0.2)

    ax = axes[1]
    style(ax)
    trk = np.array([s[3] for s in S])
    used = np.array([s[4] for s in S])
    ax.fill_between(st_t, trk, step="post", color=C_TRACK, alpha=0.55, lw=0, label="satellites tracked")
    ax.step(st_t, used, where="post", color=C_2D, lw=1.2, label="satellites used in the fix")
    ax.set_ylim(0, max(6, trk.max() + 1))
    ax.set_ylabel("count", fontsize=8, color=INK2)
    ax.set_title("Satellites tracked and used", loc="left", fontsize=10, color=INK)
    ax.legend(fontsize=8, frameon=False, loc="upper left", labelcolor=INK2)

    ax = axes[2]
    style(ax)
    ax.grid(axis="y", visible=False)
    norm = Normalize(30, 55)
    for row, s in enumerate(slots):
        pts = gsv[s]
        tt = [p[0] for p in pts]
        cn = [p[1] for p in pts]
        # one segment per run; colour = mean C/N0 of 60 s chunks
        for t0, t1, _v in runs(tt, [1] * len(tt), max_gap_s=5):
            chunk = [c for t, c in pts if t0 <= t <= t1]
            seg_t = [t for t in tt if t0 <= t <= t1]
            for j in range(0, len(seg_t), 60):
                a0, a1 = seg_t[j], seg_t[min(j + 60, len(seg_t)) - 1]
                c = np.mean(chunk[j:j + 60])
                ax.broken_barh([(mdates.date2num(a0), max(mdates.date2num(a1) - mdates.date2num(a0), 1.2e-5))],
                               (row - 0.36, 0.72), color=CN0_CMAP(norm(c)), lw=0)
    ax.set_yticks(range(len(slots)))
    ax.set_yticklabels([f"R{s:02d}" + (f" (k{kmap[s]:+d})" if s in kmap else "") for s in slots], fontsize=8)
    ax.invert_yaxis()
    ax.set_title("Satellites tracked (colour = C/N0)", loc="left", fontsize=10, color=INK)
    sm = plt.cm.ScalarMappable(cmap=CN0_CMAP, norm=norm)
    cb = fig.colorbar(sm, ax=ax, pad=0.01, fraction=0.025)
    cb.set_label("C/N0 (dB-Hz)", fontsize=8, color=INK2)
    cb.ax.tick_params(labelsize=7, colors=INK2)
    cb.outline.set_visible(False)

    ax = axes[3]
    style(ax)
    for kind, col, lab in (("2D", C_2D, "2D fix"), ("3D", C_3D, "3D fix"), ("bad", C_BAD, "wild fix")):
        sel = [fx for fx in fixes if (fx["wild"] and kind == "bad") or
               (not fx["wild"] and kind != "bad" and (fx["mode"] == "3") == (kind == "3D"))]
        if sel:
            ax.scatter([fx["t"] for fx in sel], [max(fx["d"], 1.0) for fx in sel], s=4, color=col, lw=0,
                       alpha=0.7, label=f"{lab} ({len(sel)})")
    ax.set_yscale("log")
    ax.set_ylim(5, 2e7)
    for y, lab in ((100, "100 m"), (1000, "1 km")):
        ax.axhline(y, color=MUTED, lw=0.8, ls=":")
        ax.text(t_lo, y * 1.15, lab, fontsize=7, color=MUTED)
    ax.set_ylabel("distance from the reference (m)", fontsize=8, color=INK2)
    ax.set_title("Each fix: distance from the reference position", loc="left", fontsize=10, color=INK)
    ax.legend(fontsize=8, frameon=False, loc="upper left", labelcolor=INK2, markerscale=3)
    for r in restarts:
        for axx in axes:
            axx.axvline(r, color=INK2, lw=0.7, ls="--", alpha=0.6)
    span_h = (t_hi - t_lo).total_seconds() / 3600.0
    step_h = max(1, math.ceil(span_h / 14.0))          # at most ~14 labelled ticks
    axes[3].xaxis.set_major_locator(mdates.HourLocator(interval=step_h))
    axes[3].xaxis.set_major_formatter(mdates.DateFormatter("%H:%M" if span_h <= 20 else "%m-%d %H:%M"))
    axes[3].set_xlabel(f"UTC, {t_lo:%Y-%m-%d} to {t_hi:%Y-%m-%d}", fontsize=8, color=INK2)
    axes[3].set_xlim(t_lo, t_hi)
    fig.suptitle("GLONASS L1 receiver, live log   (dashed lines: firmware installs / restarts)",
                 x=0.01, ha="left", fontsize=12, color=INK)
    fig.tight_layout(rect=(0, 0, 1, 0.97))
    fig.savefig(out / "live_timeline.png", dpi=110, facecolor=SURFACE)
    plt.close(fig)

    # ---- statistics -------------------------------------------------------------------------------------
    total = (t_hi - t_lo).total_seconds()
    counts = collections.Counter(state)
    good = [fx for fx in fixes if not fx["wild"]]
    d2 = np.sort([fx["d"] for fx in good if fx["mode"] != "3"])
    d3 = np.sort([fx["d"] for fx in good if fx["mode"] == "3"])
    cn0_all = {s: np.array([c for _t, c in gsv[s]]) for s in slots}
    ttff = []
    starts = [S[0][0]] + restarts
    for t0 in starts:
        nxt = [fx["t"] for fx in fixes if fx["t"] > t0]
        cut = [r for r in starts if r > t0]
        if nxt and (not cut or nxt[0] < cut[0]):
            ttff.append((nxt[0] - t0).total_seconds())
    gate = sum(1 for _t, s in q if s == 6)

    fig, axs = plt.subplots(1, 3, figsize=(13, 4.2), gridspec_kw={"width_ratios": [1.1, 1.3, 1.0]})
    fig.patch.set_facecolor(SURFACE)
    ax = axs[0]
    style(ax)
    for d, col, lab in ((d2, C_2D, "2D (height held)"), (d3, C_3D, "3D")):
        if len(d):
            ax.plot(d, np.arange(1, len(d) + 1) / len(d) * 100, color=col, lw=2,
                    label=f"{lab}: median {np.median(d):.0f} m, 95% {d[int(0.95 * (len(d) - 1))]:.0f} m")
    ax.set_xscale("log")
    ax.set_xlim(3, 1000)
    ax.set_ylim(0, 100)
    ax.set_xlabel("distance from the reference (m)", fontsize=8, color=INK2)
    ax.set_ylabel("% of fixes within", fontsize=8, color=INK2)
    ax.set_title("Fix accuracy (wild fixes left out)", loc="left", fontsize=10, color=INK)
    ax.legend(fontsize=7.5, frameon=False, loc="upper left", labelcolor=INK2)

    ax = axs[1]
    style(ax)
    data = [cn0_all[s] for s in slots]
    bp = ax.boxplot(data, patch_artist=True, widths=0.55, showfliers=False,
                    medianprops={"color": INK, "lw": 1.2}, whiskerprops={"color": MUTED},
                    capprops={"color": MUTED})
    for patch in bp["boxes"]:
        patch.set_facecolor(BLUE_RAMP[2])
        patch.set_edgecolor(BLUE_RAMP[4])
    ax.set_xticks(range(1, len(slots) + 1))
    ax.set_xticklabels([f"R{s:02d}" for s in slots], fontsize=7, rotation=90)
    ax.set_ylabel("C/N0 (dB-Hz)", fontsize=8, color=INK2)
    ax.set_title("Signal strength per satellite", loc="left", fontsize=10, color=INK)

    ax = axs[2]
    style(ax)
    ax.grid(False)
    order = [("search", "searching"), ("track", "tracking, no fix"), ("2D", "2D fix"), ("3D", "3D fix"),
             ("bad", "wild fix")]
    left = 0.0
    for k, lab in order:
        share = 100.0 * counts.get(k, 0) / max(1, len(state))
        ax.barh([0], [share], left=left, color=colors[k], edgecolor=SURFACE, lw=2, height=0.4)
        if share > 4:
            ax.text(left + share / 2, 0, f"{share:.0f}%", ha="center", va="center", fontsize=8,
                    color="#ffffff" if k in ("2D", "3D", "bad") else INK)
        left += share
    ax.set_xlim(0, 100)
    ax.set_ylim(-0.4, 1.4)
    ax.set_yticks([])
    ax.set_xlabel("% of the logged time", fontsize=8, color=INK2)
    ax.set_title("Where the time went", loc="left", fontsize=10, color=INK)
    handles = [plt.Rectangle((0, 0), 1, 1, color=colors[k]) for k, _ in order]
    ax.legend(handles, [lab for _k, lab in order], fontsize=7.5, frameon=False, loc="upper left",
              bbox_to_anchor=(0, 1.0), ncol=3, labelcolor=INK2)
    fig.tight_layout()
    fig.savefig(out / "live_stats.png", dpi=110, facecolor=SURFACE)
    plt.close(fig)

    print(f"log span: {t_lo:%H:%M:%S} - {t_hi:%H:%M:%S} UTC ({total / 3600:.1f} h), {len(restarts)} restarts")
    print("time share: " + ", ".join(f"{labels.get(k, k)} {100 * v / len(state):.1f}%" for k, v in counts.most_common()))
    print(f"fixes: {len(fixes)} (2D {sum(1 for f in fixes if f['mode'] != '3')}, 3D {sum(1 for f in fixes if f['mode'] == '3')}), "
          f"wild {sum(1 for f in fixes if f['wild'])}; solver status 6 (implausible / refused) {gate}")
    if len(d2):
        print(f"2D accuracy: median {np.median(d2):.0f} m, 95% {d2[int(0.95 * (len(d2) - 1))]:.0f} m")
    if len(d3):
        print(f"3D accuracy: median {np.median(d3):.0f} m, 95% {d3[int(0.95 * (len(d3) - 1))]:.0f} m")
        m3 = [f for f in good if f["mode"] == "3"]
        la, lo = np.mean([f["lat"] for f in m3]), np.mean([f["lon"] for f in m3])
        print(f"3D mean position {la:.6f}, {lo:.6f} = {math.hypot((la - lat0) * 111195, (lo - lon0) * kx):.0f} m from --near")
        for lab, sel in (("3D", m3), ("2D", [f for f in good if f["mode"] != "3"])):
            r = np.sort([math.hypot((f["lat"] - la) * 111195, (f["lon"] - lo) * kx) for f in sel])
            print(f"{lab} horizontal distance from the 3D mean: median {np.median(r):.0f} m, 95% {r[int(0.95 * (len(r) - 1))]:.0f} m")
    print(f"satellites tracked: {len(slots)} ({', '.join(f'R{s:02d}' for s in slots)})")
    print("C/N0 median per slot: " + ", ".join(f"R{s:02d} {np.median(cn0_all[s]):.0f}" for s in slots))
    print(f"strongest C/N0 {max(c.max() for c in cn0_all.values())} dB-Hz")
    print(f"time to first fix after each start (s): {[round(x) for x in ttff]}")
    cpu = np.array([s[5] for s in S])
    print(f"CPU %: median {np.median(cpu):.0f}, 95% {np.percentile(cpu, 95):.0f}")


if __name__ == "__main__":
    main()
