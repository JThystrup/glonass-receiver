"""Resilience matrix: every fault class of the catalogue against the system invariants.

    python scripts/fault_matrix.py                    # the whole catalogue, in parallel
    python scripts/fault_matrix.py --only rec_loss bus_timeout --jobs 2
    python scripts/fault_matrix.py --list

Each case (firmware/gnss/host/fault_catalogue.py) runs the host-compiled receiver firmware with its
faults in its own process and is graded on integrity (position / UTC / speed against the truth),
recovery (fixes resume within the stated time), liveness (protocol answers within 2 s, no unexpected
harness error) and health (the expected $PGLNS,S bits, no others).  The matrix -- fault x invariant ->
pass / fail, with the metrics (fixes, max error, recovery time, health bits, first fix) -- goes to
<build-root>/fault_reports/latest.json and latest.md (and a time-stamped copy of each).

Exit status 0 when every case meets its expectations, 1 otherwise (scripts/verify_all.py --full).
The firmware DLLs are built once here, into GLONASS_GNSS_BUILD (default <build-root>/gnss_faults, so a
running test suite's DLLs are never in the way).
"""

from __future__ import annotations

import argparse
import datetime as dt
import json
import os
import subprocess
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
HOST = REPO / "firmware" / "gnss" / "host"
for p in (REPO, HOST, REPO / "scripts"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from glonass import devpaths  # noqa: E402

INVARIANTS = ("integrity", "recovery", "liveness", "health", "check")


def _env() -> dict:
    env = dict(os.environ)
    env.setdefault("GLONASS_GNSS_BUILD", str(devpaths.build("gnss_faults")))
    return env


def run_one(name: str, out: Path) -> dict:
    """Run one case in this process; the result (without the harness) as JSON to out."""
    import fault_catalogue as FC
    import invariants as I

    res = FC.run_case(FC.CASES[name], log=lambda *a: None)
    h = res.pop("_h", None)
    out.write_text(json.dumps(res, indent=1, default=str), encoding="utf-8")
    if h is not None:  # the receiver's NMEA text beside it, for the diagnosis of a failure
        out.with_suffix(".nmea").write_text("\n".join(ln for _o, ln in I.uart_split(bytes(h.tx))[0]) + "\n",
                                            encoding="ascii", errors="replace")
    return res


def prebuild(names) -> None:
    """Every DLL variant the cases need, built before the workers start (no two processes compile the
    same DLL at once)."""
    os.environ.update({k: v for k, v in _env().items() if k == "GLONASS_GNSS_BUILD"})
    import fault_catalogue as FC
    import gnss_host as G

    seen = set()
    for n in names:
        h = FC.CASES[n].harness
        d = dict(h.get("defines") or {})
        if h.get("live"):
            d["GNSS_HARNESS"] = 0
        key = tuple(sorted(d.items()))
        if key not in seen:
            seen.add(key)
            G.build_dll(d)


def _log(s: str) -> None:
    print(s, flush=True)


def run_matrix(names: list[str], jobs: int, work: Path, log=_log, timeout_s: float = 3600.0) -> list[dict]:
    """The cases in parallel worker processes; their results in catalogue order."""
    work.mkdir(parents=True, exist_ok=True)
    prebuild(names)
    pending, running, done = list(names), [], {}
    t0 = time.monotonic()
    while pending or running:
        while pending and len(running) < jobs:
            n = pending.pop(0)
            out = work / f"{n}.json"
            out.unlink(missing_ok=True)
            err = open(work / f"{n}.err", "w")
            p = subprocess.Popen([sys.executable, str(Path(__file__).resolve()), "--worker", n, str(out)], cwd=REPO,
                                 env=_env(), stdout=subprocess.DEVNULL, stderr=err)
            running.append((n, p, out, time.monotonic(), err))
        time.sleep(1.0)
        for item in list(running):
            n, p, out, ts, err = item
            rc = p.poll()
            if rc is None and time.monotonic() - ts > timeout_s:
                p.kill()  # only the process this runner started
                rc = p.wait()
            if rc is None:
                continue
            running.remove(item)
            err.close()
            if rc == 0 and out.exists():
                res = json.loads(out.read_text(encoding="utf-8"))
            else:
                err = (work / f"{n}.err").read_text(encoding="utf-8", errors="replace")[-2000:]
                res = {"case": n, "pass": False, "crash": f"exit {rc}", "stderr": err}
            done[n] = res
            log(f"[{time.monotonic() - t0:6.0f} s] {n:24s} {'PASS' if res.get('pass') else 'FAIL'}"
                f"  {_brief(res)}")
    return [done[n] for n in names]


def _brief(r: dict) -> str:
    if "crash" in r:
        return r["crash"]
    m = r["metrics"]
    return (f"fixes {m['fixes']}, max err {r['integrity']['max_err_m']} m, recovery {r['recovery']['after_s']} s, "
            f"health {r['health']['seen']}, wall {r.get('wall_s')} s")


def verdict(r: dict) -> str:
    """PASS, FAIL, or KNOWN (a documented weakness that still fails; KNOWN-FIXED when it passes now)."""
    if r.get("known"):
        return "KNOWN-FIXED" if r.get("pass") else "KNOWN"
    return "PASS" if r.get("pass") else "FAIL"


def markdown(results: list[dict], stamp: str, wall_s: float) -> str:
    import fault_catalogue as FC

    n_pass = sum(1 for r in results if verdict(r) == "PASS")
    n_known = sum(1 for r in results if verdict(r) == "KNOWN")
    out = [f"# Fault-injection resilience matrix ({stamp})", "",
           f"{n_pass} / {len(results)} fault classes meet their expectations, {n_known} known weakness(es) "
           f"documented; {wall_s:.0f} s wall.  "
           "Invariants: integrity = every fix within max(300 m, 50 x HDOP) and UTC within 0.1 s of the truth, "
           "speed < 20 m/s; recovery = fixes resume within the stated time after the fault; liveness = an ID "
           "request answered within 2 s throughout, no unexpected harness error; health = the expected "
           "$PGLNS,S bits and no others; check = the case's own assertions.", "",
           "| fault | verdict | " + " | ".join(INVARIANTS) + " | fixes | max err m | recovery s | health | first fix s "
           "| wall s |", "|---|" + "---|" * (len(INVARIANTS) + 7)]
    for r in results:
        if "crash" in r:
            out.append(f"| {r['case']} | CRASH | " + " | ".join([""] * len(INVARIANTS)) + " | | | | | | |")
            continue
        cells = []
        for k in INVARIANTS:
            cells.append(("pass" if r[k]["pass"] else "**FAIL**") if k in r else "")
        m = r["metrics"]
        out.append(f"| {r['case']} | {verdict(r)} | " + " | ".join(cells) + f" | {m['fixes']} | {r['integrity']['max_err_m']} | "
                   f"{r['recovery']['after_s'] if r['recovery']['after_s'] is not None else '-'} | "
                   f"{r['health']['seen']} | {m['first_fix_s'] if m['first_fix_s'] is not None else '-'} | "
                   f"{r.get('wall_s')} |")
    out += ["", "## Cases", ""]
    for r in results:
        c = FC.CASES.get(r["case"])
        title = c.title if c else ""
        note = f" -- {c.note}" if c and c.note else ""
        line = f"* **{r['case']}**: {title}{note}."
        if r.get("known"):
            line += f"  KNOWN WEAKNESS: {r['known']}"
        if not r.get("pass"):
            why = []
            for k in INVARIANTS:
                if k in r and not r[k]["pass"]:
                    why.append(f"{k}: " + json.dumps({kk: v for kk, v in r[k].items() if kk != "pass"}, default=str))
            if "crash" in r:
                why.append(r["crash"] + ": " + r.get("stderr", "")[-300:].replace("\n", " "))
            line += "  FAILED -- " + "; ".join(why)
        out.append(line)
    return "\n".join(out) + "\n"


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--only", nargs="+", help="case names (default: the whole catalogue)")
    ap.add_argument("--jobs", type=int, default=max(1, min(6, (os.cpu_count() or 2) // 2)))
    ap.add_argument("--list", action="store_true")
    ap.add_argument("--worker", nargs=2, help=argparse.SUPPRESS)
    a = ap.parse_args(argv)
    if a.worker:
        run_one(a.worker[0], Path(a.worker[1]))
        return 0
    os.environ.update({k: v for k, v in _env().items() if k == "GLONASS_GNSS_BUILD"})
    import fault_catalogue as FC

    if a.list:
        for c in FC.CASES.values():
            print(f"{c.name:24s} {c.title}")
        return 0
    names = a.only or list(FC.CASES)
    unknown = [n for n in names if n not in FC.CASES]
    if unknown:
        ap.error(f"unknown case(s): {unknown}")
    stamp = dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    reports = devpaths.build("fault_reports")
    t0 = time.monotonic()
    results = run_matrix(names, a.jobs, reports / f"work_{stamp}")
    wall = time.monotonic() - t0
    v = [verdict(r) for r in results]
    doc = {"stamp": stamp, "wall_s": round(wall, 1), "cases": results,
           "summary": {"total": len(results), "pass": v.count("PASS"), "known": v.count("KNOWN"),
                       "fail": v.count("FAIL") + v.count("KNOWN-FIXED")}}  # a crash is a FAIL
    md = markdown(results, stamp, wall)
    reports.mkdir(parents=True, exist_ok=True)
    for name in ("latest", stamp):
        (reports / f"{name}.json").write_text(json.dumps(doc, indent=1, default=str), encoding="utf-8")
        (reports / f"{name}.md").write_text(md, encoding="utf-8")
    s = doc["summary"]
    print(f"\n{s['pass']} / {s['total']} pass, {s['known']} known weakness(es), {s['fail']} fail; "
          f"report {reports / 'latest.md'}", flush=True)
    return 0 if s["fail"] == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
