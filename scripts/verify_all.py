"""One command for "does everything still work": tests, RTL, firmware images, fault matrix -> one report.

    python scripts/verify_all.py                 default pytest tier + firmware image builds (about an hour)
    python scripts/verify_all.py --full          + slow pytest tier, full RTL suite with vectors, fault matrix
    python scripts/verify_all.py --only fw       one step (pytest, slow, rtl, fw, faults)

Steps (each PASS / FAIL / SKIP with its log under <build-root>/verify/<stamp>/):
  pytest   the default tier (GLONASS_STRICT_SKIPS=1 with --strict: a missing toolchain is a failure)
  slow     the slow tier (--full)
  rtl      gateware/sim/run_all.sh: every tb_*.v, the negative checks, the bit-exact VFE / correlator
           vector regressions (--full; the default tier already runs the fast testbenches)
  fw       firmware/gnss target images for every receiver SoC build present (FW_SOCS: live and harness), built
           into a scratch OUT dir (installed images are never touched): check_ramtext (no flash call from
           block RAM) and gnss_map.py worst-case stack headroom >= --min-stack
  faults   scripts/fault_matrix.py (--full)
Report: <build-root>/verify/latest.md (also printed).  Exit status 1 if any step FAILs.
"""
from __future__ import annotations

import argparse
import datetime as dt
import os
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO))
from glonass import devpaths  # noqa: E402

PY = sys.executable
BASH = shutil.which("bash") or "C:/Program Files/Git/bin/bash.exe"
# receiver SoC builds whose firmware is rebuilt, where present: build dir -> make variables (docs/firmware/build.md)
FW_SOCS = {"carrier_live48_sdram_mcu": "HARNESS=0 ENGINE=mcu", "carrier_live48_sdram": "HARNESS=0",
           "carrier_live_sdram": "HARNESS=0", "carrier_live48": "HARNESS=0 TRACK_MAX=5",
           "carrier_harness48_sdram": "HARNESS=1"}


def run(cmd, log: Path, env=None, cwd=REPO, timeout=None):
    t0 = time.monotonic()
    with open(log, "w", encoding="utf-8", errors="replace") as fh:
        try:
            r = subprocess.run(cmd, cwd=cwd, env=env, stdout=fh, stderr=subprocess.STDOUT, timeout=timeout)
            rc = r.returncode
        except subprocess.TimeoutExpired:
            fh.write(f"\nverify_all: TIMEOUT after {timeout} s\n")
            rc = -1
    return rc, time.monotonic() - t0


def tail(log: Path, n=1) -> str:
    lines = [ln for ln in log.read_text(encoding="utf-8", errors="replace").splitlines() if ln.strip()]
    return " | ".join(lines[-n:]) if lines else ""


def step_pytest(out: Path, strict: bool, slow: bool):
    env = dict(os.environ)
    if strict:
        env["GLONASS_STRICT_SKIPS"] = "1"
    args = [PY, "-m", "pytest", "-rfEs", "-p", "no:cacheprovider"]  # pyproject's addopts has -q; a second one hides the count
    if slow:
        args += ["-q", "-m", "slow", "-o", "addopts="]
        env.setdefault("GLONASS_GNSS_BUILD", str(devpaths.build("gnss_verify_slow")))
    log = out / ("pytest_slow.log" if slow else "pytest.log")
    rc, secs = run(args, log, env=env)
    text = log.read_text(encoding="utf-8", errors="replace")
    m = re.findall(r"(\d+ (?:passed|failed|skipped|deselected|error|errors)[^\n]*)", text)
    return ("PASS" if rc == 0 else "FAIL"), secs, (m[-1] if m else tail(log)), log


def step_rtl(out: Path):
    log = out / "rtl.log"
    env = dict(os.environ)
    oss = devpaths.oss_cad_suite()
    env["PATH"] = os.pathsep.join([str(oss / "bin"), str(oss / "lib"), env.get("PATH", "")])
    env.setdefault("GLONASS_PYTHON", PY)  # the vector generators need numpy and scipy, as this script's Python has
    rc, secs = run([BASH, str(REPO / "gateware" / "sim" / "run_all.sh")], log, env=env, timeout=7200)
    return ("PASS" if rc == 0 else "FAIL"), secs, tail(log, 2), log


def step_fw(out: Path, min_stack: int):
    root = devpaths.build_root()
    socs = [(d, v) for d, v in FW_SOCS.items() if (root / d / "software" / "include" / "generated").exists()]
    if not socs:
        return "SKIP", 0.0, "no receiver SoC build under " + str(root), None
    rows, ok, t0 = [], True, time.monotonic()
    env_sh = REPO / "gateware" / "litex" / "env.sh"
    for d, variables in socs:
        tgt = out / "fw" / d
        log = out / f"fw_{d}.log"
        cmd = (f". '{env_sh.as_posix()}' >/dev/null 2>&1; make -C firmware/gnss {variables} "
               f"BUILD_DIR='{(root / d).as_posix()}' OUT='{tgt.as_posix()}'")
        rc, _ = run([BASH, "-c", cmd], log)
        elf = tgt / "gnss.elf"
        if rc != 0 or not elf.exists():
            ok = False
            rows.append(f"{d}: BUILD FAILED ({tail(log)})")
            continue
        mlog = out / f"fw_{d}_map.log"
        run([PY, str(REPO / "firmware" / "gnss" / "host" / "gnss_map.py"), str(elf)], mlog)
        m = re.search(r"headroom (-?\d+) B", mlog.read_text(encoding="utf-8", errors="replace"))
        head = int(m.group(1)) if m else None
        good = head is not None and head >= min_stack
        ok &= good
        rows.append(f"{d}: stack headroom {head} B{'' if good else ' (< %d)' % min_stack}")
    return ("PASS" if ok else "FAIL"), time.monotonic() - t0, "; ".join(rows), None


def step_faults(out: Path):
    script = REPO / "scripts" / "fault_matrix.py"
    log = out / "faults.log"
    rc, secs = run([PY, str(script)], log, timeout=14400)
    return ("PASS" if rc == 0 else "FAIL"), secs, tail(log, 2), log


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--full", action="store_true")
    ap.add_argument("--strict", action="store_true", help="GLONASS_STRICT_SKIPS=1 for the pytest tiers")
    ap.add_argument("--only", choices=("pytest", "slow", "rtl", "fw", "faults"))
    ap.add_argument("--min-stack", type=int, default=512, help="firmware stack headroom required (bytes)")
    a = ap.parse_args(argv)
    stamp = dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    out = devpaths.build("verify", stamp)
    out.mkdir(parents=True, exist_ok=True)
    steps = ["pytest", "fw"] + (["slow", "rtl", "faults"] if a.full else [])
    if a.only:
        steps = [a.only]
    results = []
    for s in steps:
        print(f"verify_all: {s} ...", flush=True)
        if s == "pytest":
            r = step_pytest(out, a.strict, slow=False)
        elif s == "slow":
            r = step_pytest(out, a.strict, slow=True)
        elif s == "rtl":
            r = step_rtl(out)
        elif s == "fw":
            r = step_fw(out, a.min_stack)
        else:
            r = step_faults(out)
        results.append((s,) + r)
        print(f"  {r[0]}  {r[1]:.0f} s  {r[2]}", flush=True)
    lines = [f"# verify_all {stamp}", "", "| step | result | time | detail |", "|---|---|---|---|"]
    for s, verdict, secs, detail, log in results:
        lines.append(f"| {s} | {verdict} | {secs:.0f} s | {detail}{' (' + log.name + ')' if log else ''} |")
    failed = [s for s, v, *_ in results if v == "FAIL"]
    lines += ["", "RESULT: " + ("FAIL: " + ", ".join(failed) if failed else "PASS"), f"Logs: {out}"]
    report = "\n".join(lines) + "\n"
    (out / "report.md").write_text(report, encoding="utf-8")
    devpaths.build("verify", "latest.md").write_text(report, encoding="utf-8")
    print(report)
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
