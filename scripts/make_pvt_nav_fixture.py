"""Extract an all-satellite GLONASS broadcast snapshot for the PVT tests.

Produces tests/data/glonass_brdc_2026263_1815_all.rnx from the public IGS merged
broadcast file (provenance in tests/data/README.md):

    curl -O https://igs.bkg.bund.de/root_ftp/IGS/BRDC/2026/263/BRDC00IGS_R_20262630000_01D_MN.rnx.gz
    gunzip BRDC00IGS_R_20262630000_01D_MN.rnx.gz
    python scripts/make_pvt_nav_fixture.py BRDC00IGS_R_20262630000_01D_MN.rnx \
        tests/data/glonass_brdc_2026263_1815_all.rnx

Every GLONASS record (all slots, healthy or not) whose epoch lies in [T0, T1] is
copied verbatim; the header keeps only the version line, provenance comments, the
GLUT correction and LEAP SECONDS -- the same layout as make_rinex_nav_fixture.py.
The 4-satellite fixture (glonass_brdc_2026263_trim.rnx) has no redundancy for a
least-squares solution; this snapshot gives 8-10 satellites above a mid-latitude
site, which the residual, weighting and elevation-mask tests need.
"""

from __future__ import annotations

import argparse
import datetime as dt

T0 = dt.datetime(2026, 9, 20, 18, 15)  # UTC
T1 = dt.datetime(2026, 9, 20, 18, 45)


def _hdr(text: str, label: str) -> str:
    return f"{text:<60.60s}{label:<20s}"


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("src")
    ap.add_argument("dst")
    args = ap.parse_args()
    lines = open(args.src, encoding="ascii").read().splitlines()
    end = next(i for i, ln in enumerate(lines) if ln[60:].strip() == "END OF HEADER")
    head = lines[: end + 1]
    out = [head[0], _hdr("make_pvt_nav_fixture.py", "PGM / RUN BY / DATE")]
    for c in (
        "All-slot GLONASS extract of the IGS merged broadcast file",
        "BRDC00IGS_R_20262630000_01D_MN.rnx (2026-09-20), from",
        "igs.bkg.bund.de/root_ftp/IGS/BRDC/2026/263/ ; records",
        f"copied verbatim: all R slots, epochs {T0:%H:%M} .. {T1:%H:%M} UTC.",
    ):
        out.append(_hdr(c, "COMMENT"))
    out += [ln for ln in head if ln[60:].strip() == "LEAP SECONDS" or ln.startswith("GLUT")]
    out.append(head[-1])

    body = lines[end + 1 :]
    i = 0
    while i < len(body):
        ln = body[i]
        j = i + 1
        while j < len(body) and body[j][:1] == " ":
            j += 1
        if ln[:1] == "R":
            t = dt.datetime(int(ln[4:8]), int(ln[9:11]), int(ln[12:14]), int(ln[15:17]), int(ln[18:20]))
            if T0 <= t <= T1:
                out += body[i:j]
        i = j
    with open(args.dst, "w", encoding="ascii", newline="\n") as fh:
        fh.write("\n".join(out) + "\n")


if __name__ == "__main__":
    main()
