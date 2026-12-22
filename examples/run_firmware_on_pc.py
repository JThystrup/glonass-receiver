"""Run the real receiver firmware on your PC, against a simulated sky, with no hardware at all.

    python examples/run_firmware_on_pc.py                  (30 s of simulated time: about 5 minutes)
    python examples/run_firmware_on_pc.py --seconds 60

The firmware's C source is compiled for the PC (this needs the mingw-w64 compiler), and Python models stand in for the
FPGA.  The sky is built from real broadcast satellite orbits, at Wettzell, Germany, so every fix can be graded against
the true position.  The search takes less simulated time here than it would on the board, because the model doesn't
charge the CPU's time.  How the model works: firmware/gnss/host/README.md
"""
import argparse
import math
import os
import sys

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "firmware", "gnss", "host"))

import fault_catalogue as FC  # noqa: E402
import gnss_host as G  # noqa: E402
import invariants as I  # noqa: E402


def summary(res):
    """The result in a few lines: when the first fix came, how many fixes, and how far they were from the truth."""
    rows = [r for r in res["fix_rows"] if r["t"] is not None]
    if not rows:
        return ["no fix"]
    rms = math.sqrt(sum(r["err3d"] ** 2 for r in rows) / len(rows))
    return [f"first fix {rows[0]['t']:.1f} s into the stream, {len(rows)} fixes, {rows[-1]['nsat']} satellites",
            f"3D error against the true position: {rms:.2f} m RMS, {max(r['err3d'] for r in rows):.2f} m at worst"]


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--seconds", type=float, default=30.0, help="simulated seconds to run")
    args = ap.parse_args(argv)
    if not G.MINGW_GCC.exists():
        sys.exit(f"needs the mingw-w64 compiler at {G.MINGW_GCC} (MINGW_GCC_DIR): docs/getting-started/what-you-need.md")
    print(f"building the firmware and running {args.seconds:g} s of the stream; this takes a few minutes ...", flush=True)
    case = FC.Case("example", "the live firmware, no faults", lambda: [], I.Expect(min_fixes=1),
                   duration=args.seconds, harness={"live": True})
    res = FC.run_case(case, log=lambda *_: None)
    lines = [ln for _off, ln in I.uart_split(bytes(res["_h"].tx))[0]]
    fixes = [ln for ln in lines if ln[3:6] == "GGA" and ",1," in ln]
    print("the firmware's output for one second, as it would come out of the board:")
    if fixes:
        start = lines.index(fixes[-1])
        for ln in lines[max(0, start - 1):start + 8]:
            print("  " + ln)
    for ln in summary(res):
        print(ln)
    return 0 if res["fix_rows"] else 1


if __name__ == "__main__":
    sys.exit(main())
