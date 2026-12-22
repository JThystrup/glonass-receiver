"""Search scenarios: searching for satellites while (or instead of) tracking.

    python firmware/gnss/host/search_scenarios.py run rise4 sdram --out r.json          # one run
    python firmware/gnss/host/search_scenarios.py run rise4 xip --src <tree>/firmware --out b.json
    python firmware/gnss/host/search_scenarios.py report <dir with *.json>               # markdown table

An antenna at a window sees part of the sky: 0-3 satellites tracked, a 4th rising now and then.  Each scenario is
the Wettzell scenario of the fault catalogue (real IGS ephemerides, t0 = 76198.2) with satellites hidden or
faded (faults.sat_dropout), played to the LIVE firmware build (GNSS_HARNESS = 0: the re-search rules, the
sample-clock check) with the target's CPU time charged (realistic_time: acquisition 19.8 ms per bin and block,
47 ms per decimation, measured on hardware running from the flash; fixes 0.9 / 0.29 s) and the tick's share of
the CPU (3.5 % + 8.9 % per channel, gnss_cycles.py):

  rise4      4 satellites, the 4th (slot 1, k=+1, 42.8 dB-Hz) hidden until 70 s -- after the first hand-off --
             no height aiding: no fix with 3
  rise4_2d   the same, hidden until 65 s, with the height held (ALT_HOLD at 2 s): 2D with 3, 3D once the 4th is in;
             the 2D re-search interval shortened to 60 s (GNSS_RESEARCH_2D_MS) so it happens in the run
  (A GLSC file holds at most 2^32 samples, 223 s: the runs are 215 s.)
  set_rise   4 satellites, height held: slot 20 (k=+2) sets at 100 s, slot 1 (k=+1) rises at 140 s (before the
             no-fix re-search at ~120 s reaches k=+1 in either build: ~145 s / ~153 s)
  weak       4 satellites, height held, slot 1 faded to 36.3 dB-Hz throughout (below the cold search's 50 %
             detection point, ~37 dB-Hz on 6 blocks)

Builds ("kind"):
  xip      the live XIP build (GNSS_REHANDOFF: a re-search keeps the tracked satellites' state and hands them
           straight back; nav cache)
  sdram    GNSS_BG_SEARCH = 1, the live SDRAM build: the background search, no re-search
--src runs another firmware tree instead of this one, to compare two versions.

Metrics: first fix, the 4th satellite tracked / first used, fix availability after the first fix, fix gaps,
re-searches and the time from each to the next fix, channels stopped for searches, the background search's
finds, integrity (invariants.evaluate).
"""

from __future__ import annotations

import argparse
import bisect
import json
import os
import re
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
# the repository (glonass/, scripts/): this file's, or GLONASS_REPO when run from a copy of the firmware tree
REPO = Path(os.environ.get("GLONASS_REPO") or HERE.parents[2])

FS = 19_200_000
ISR_BASE, ISR_PER_CH = 0.035, 0.089  # gnss_host.py "Time model" (gnss_cycles.py: the flushed tick)

# name: (satellites, duration s, height held, dropouts [(ch, t0, t1, fade_db)], defines for the xip build,
#        the satellite that appears (ch, stream second it becomes visible), title)
SCENARIOS = {
    "rise4": (4, 215.0, False, [(3, 0.0, 70.0, None)], {}, (3, 70.0),
              "4 satellites, the 4th hidden until 70 s, no height aiding"),
    "rise4_2d": (4, 215.0, True, [(3, 0.0, 65.0, None)], {"GNSS_RESEARCH_2D_MS": 60000}, (3, 65.0),
                 "4 satellites, the 4th hidden until 65 s, height held (2D re-search after 60 s)"),
    "set_rise": (4, 215.0, True, [(2, 100.0, None, None), (3, 0.0, 140.0, None)], {}, (3, 140.0),
                 "4 satellites, height held: slot 20 sets at 100 s, slot 1 rises at 140 s"),
    "weak": (4, 200.0, True, [(3, 0.0, None, 6.5)], {}, (3, 0.0),
             "4 satellites, height held, slot 1 at 36.3 dB-Hz"),
}
KINDS = ("xip", "sdram")


def _paths(src: str | None) -> None:
    """Import gnss_host / faults / invariants / fault_catalogue from the firmware tree under test."""
    host = Path(src) / "gnss" / "host" if src else HERE
    for p in (str(REPO), str(REPO / "scripts")):
        if p not in sys.path:
            sys.path.insert(0, p)
    sys.path.insert(0, str(host))


def build(name: str, FC, F):
    from glonass import scenario as sc
    n, dur, _alt, drops, _d, _app, _t = SCENARIOS[name]
    t0, _nch, seed, _shift, date = FC.SCENARIOS["wtzr6"]  # the catalogue's Wettzell scenario, n satellites
    hdr, ephs = FC.rinex()
    scn = sc.build_scenario(sc.ScenarioSpec(receiver=FC.WTZR, t0_s=t0, date=date, duration_s=dur + 0.5,
                                            ephemerides=ephs, tau_c_s=hdr.tau_c_s, seed=seed, max_channels=n))
    for ch, t0, t1, fade in drops:
        F.sat_dropout(scn, ch, t0, t1, fade_db=fade)
    return scn


def _line_times(h, lines):
    """Stream second at which each UART line (offset, text) left the firmware (the burst it came in)."""
    offs = [o for o, _s in h.tx_marks]
    out = []
    for off, ln in lines:
        i = bisect.bisect_right(offs, off) - 1
        out.append((h.tx_marks[i][1] / FS if i >= 0 else 0.0, ln))
    return out


_CH = re.compile(r"([+-]\d)([A-Z])(\d+)([A-Z]*)")


def metrics(h, scn, res, name: str, stats: dict) -> dict:
    import invariants as I
    _n, dur, _alt, _drops, _d, (app_ch, app_t), _title = SCENARIOS[name]
    lines = _line_times(h, I.uart_split(bytes(h.tx))[0])
    k_app = scn.satellites[app_ch].k
    # channel states per $PGLNS,C (k -> state letter)
    t_track4 = None
    last_c: dict = {}
    researches, drops_seen = [], 0
    prev_mode, prev_c = None, {}
    for t, ln in lines:
        if ln.startswith("$PGLNS,C,"):
            last_c = {int(k): st for k, st, _cn, _fl in _CH.findall(ln.split("*")[0])}
            if t_track4 is None and t >= app_t and last_c.get(k_app) == "T":
                t_track4 = round(t, 2)
        elif ln.startswith("$PGLNS,S,"):
            m = ln.split(",")[3][:1]
            if m == "A" and prev_mode in ("T", "F"):  # channels TRACKING as of the epoch before the search
                researches.append(round(t, 2))
                drops_seen += sum(1 for st in prev_c.values() if st == "T")
            prev_mode, prev_c = m, dict(last_c)
    fixes = [(f["t"], f["nsat"]) for f in res["fix_rows"] if f["t"] is not None]
    ft = [t for t, _ns in fixes]
    first = ft[0] if ft else None
    epochs_after = int(dur - first) if first is not None else 0
    gaps = [(round(a, 1), round(b, 1)) for a, b in zip(ft, ft[1:]) if b - a > 1.5]
    if ft and dur - ft[-1] > 2.0:
        gaps.append((round(ft[-1], 1), None))
    t_fix4 = next((round(t, 2) for t, ns in fixes if ns and ns >= 4 and t >= app_t), None)
    res_to_fix = []
    for tr in researches:
        nxt = next((t for t in ft if t > tr), None)
        res_to_fix.append(round(nxt - tr, 1) if nxt is not None else None)
    out = {
        "scenario": name, "first_fix_s": first, "fixes": len(ft),
        "availability": min(1.0, round(len([t for t in ft if first is not None and t >= first]) / epochs_after, 3))
        if epochs_after else 0.0,
        "gaps": gaps, "longest_gap_s": max((round((b or dur) - a, 1) for a, b in gaps), default=0.0),
        "appears_s": app_t, "k_appears": k_app, "t_track4_s": t_track4,
        "track4_after_s": round(t_track4 - app_t, 1) if t_track4 is not None else None,
        "t_fix4_s": t_fix4, "researches_s": researches, "research_to_fix_s": res_to_fix,
        "drops_seen": drops_seen, "integrity": res["integrity"]["pass"], "max_err_m": res["integrity"]["max_err_m"],
        "integrity_detail": {k: res["integrity"][k] for k in ("max_utc_err_s", "bad_dates", "max_speed_mps")}
        | {"bad_fixes": len(res["integrity"]["bad_fixes"])},
        "nsat_max": res["metrics"]["nsat_max"], "harness_errors": len(h.errors),
    }
    out.update(stats)
    return out


def search_stats(h) -> dict:
    """gnss_search_stat() of the firmware ({} if the tree under test has none: --src)."""
    try:
        f = h.L.gnss_search_stat
    except AttributeError:
        return {}
    import ctypes as C
    f.restype, f.argtypes = C.c_uint32, [C.c_int]
    names = ["ch_drops", "researches", "research_2d_ms", "bg_permille", "acq_passes", "nav_restored", "rehandoffs",
             "bg_searched", "bg_found", "bg_images", "bg_k", "est_dec_us", "est_bin_us", "bg_steps", "cpu_permille",
             "sample_rate_hz", "boot_flags", "bg_late"]
    out = {}
    for i, n in enumerate(names):
        v = f(i)
        if v != 0xFFFFFFFF:
            out[n] = v - (1 << 32) if n == "bg_k" and v >= 1 << 31 else v
    return out


def run(name: str, kind: str, src: str | None = None, fast: bool = False, log=print, sample_every_s: float = 1.0):
    """One scenario on one build; returns the metrics dict."""
    _paths(src)
    import fault_catalogue as FC
    import faults as F
    import gnss_host as G
    import invariants as I
    from glonass import scenario as sc

    n, dur, alt, _drops, defs, _app, title = SCENARIOS[name]
    defines = dict(defs) if kind == "xip" else {}
    if kind == "sdram":
        defines["GNSS_BG_SEARCH"] = 1
    scn = build(name, FC, F)
    t_wall = time.perf_counter()
    h = G.HostHarness(sc.scenario_to_bytes(scn), live=True, strict=False, defines=defines,
                      realistic_time=not fast, isr_load_base=0.0 if fast else ISR_BASE,
                      isr_load_per_ch=0.0 if fast else ISR_PER_CH)
    obs = I.Observer(h, extra=FC._alt_hold(2.0, FC.TRUE_CM) if alt else None)
    trace = []
    nxt = [0.0]

    def on_step(hh):
        obs(hh)
        if hh.S / FS >= nxt[0]:
            nxt[0] += sample_every_s
            if int(nxt[0]) % 20 == 0:
                print(f"  {name} {kind}: {hh.S / FS:.0f} s of stream, {time.perf_counter() - t_wall:.0f} s wall", flush=True)
            st = search_stats(hh)
            if st:
                trace.append((round(hh.S / FS, 1), st.get("bg_k"), st.get("bg_permille"), st.get("cpu_permille")))

    h.run_until(dur, on_step=on_step)
    # utc_tol_s: at realistic time the first GGA can be graded against the next epoch's truth (1.0 s), a grading
    # artefact of invariants.Observer: fault_catalogue.py bg_epochs_realistic
    res = I.evaluate(h, scn, obs, I.Expect(min_fixes=0, utc_tol_s=0.1 if fast else 1.05))
    m = metrics(h, scn, res, name, search_stats(h))
    m.update({"kind": kind, "title": title, "fast": fast, "wall_s": round(time.perf_counter() - t_wall, 1),
              "defines": defines, "isr_load_mean": round(h.stats["isr_load_mean"], 3),
              "bg_trace": trace[::10]})
    log(json.dumps({k: v for k, v in m.items() if k != "bg_trace"}))
    return m


def report(files) -> str:
    rows = [json.loads(Path(f).read_text()) for f in files]
    rows.sort(key=lambda r: (r["scenario"], KINDS.index(r["kind"]) if r["kind"] in KINDS else 9))
    out = ["| scenario | build | first fix | 4th tracked after | 4th in fix at | availability | longest gap | "
           "re-searches (s) | re-search -> fix (s) | channels stopped | bg finds | max err |",
           "|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for r in rows:
        out.append(f"| {r['scenario']} | {r['kind']} | {r['first_fix_s']} | {r['track4_after_s']} | {r['t_fix4_s']} | "
                   f"{r['availability']} | {r['longest_gap_s']} | {r['researches_s']} | {r['research_to_fix_s']} | "
                   f"{r.get('ch_drops', r['drops_seen'])} | {r.get('bg_found', '-')} | {r['max_err_m']} |")
    return "\n".join(out)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run")
    r.add_argument("scenario", choices=sorted(SCENARIOS))
    r.add_argument("kind", choices=KINDS)
    r.add_argument("--src", help="firmware tree to run (its gnss/ and lib/; default this one; give each tree its own "
                   "GLONASS_GNSS_BUILD)")
    r.add_argument("--fast", action="store_true", help="fast-CPU time model (smoke test)")
    r.add_argument("--out")
    p = sub.add_parser("report")
    p.add_argument("dir")
    a = ap.parse_args(argv)
    if a.cmd == "run":
        m = run(a.scenario, a.kind, a.src, a.fast)
        if a.out:
            Path(a.out).write_text(json.dumps(m, indent=1), encoding="utf-8")
        return 0
    print(report(sorted(Path(a.dir).glob("*.json"))))
    return 0


if __name__ == "__main__":
    sys.exit(main())
