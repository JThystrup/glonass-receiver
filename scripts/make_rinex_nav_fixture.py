"""Trim a RINEX 3 broadcast navigation file to a small GLONASS-only test fixture.

Reproduces tests/data/glonass_brdc_2026263_trim.rnx from the public IGS merged
broadcast file (see tests/data/README.md for provenance):

    curl -O https://igs.bkg.bund.de/root_ftp/IGS/BRDC/2026/263/BRDC00IGS_R_20262630000_01D_MN.rnx.gz
    gunzip BRDC00IGS_R_20262630000_01D_MN.rnx.gz
    python scripts/make_rinex_nav_fixture.py BRDC00IGS_R_20262630000_01D_MN.rnx \
        tests/data/glonass_brdc_2026263_trim.rnx

Records are copied verbatim (no reformatting); only the header is reduced to the
lines the reader needs plus provenance comments.
"""

from __future__ import annotations

import argparse
import datetime as dt

KEEP_SLOTS = (1, 2, 14, 17)  # k = +1, -4, -7, +4
T0 = dt.datetime(2026, 9, 20, 18, 15)  # UTC; window spans GLONASS midnight (21:00 UTC)
T1 = dt.datetime(2026, 9, 20, 23, 45)
SOURCE_URL = "https://igs.bkg.bund.de/root_ftp/IGS/BRDC/2026/263/BRDC00IGS_R_20262630000_01D_MN.rnx.gz"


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
    out = [head[0]]
    out.append(_hdr("make_rinex_nav_fixture.py", "PGM / RUN BY / DATE"))
    for c in (
        "Trimmed GLONASS-only extract of the IGS merged broadcast",
        "file BRDC00IGS_R_20262630000_01D_MN.rnx (2026-09-20), from",
        "igs.bkg.bund.de/root_ftp/IGS/BRDC/2026/263/ ; records",
        f"copied verbatim: slots {','.join(f'R{s:02d}' for s in KEEP_SLOTS)},",
        f"epochs {T0:%Y-%m-%d %H:%M} .. {T1:%H:%M} UTC.",
    ):
        out.append(_hdr(c, "COMMENT"))
    out += [ln for ln in head if ln[60:].strip() in ("LEAP SECONDS",) or ln.startswith("GLUT")]
    out.append(head[-1])

    body = lines[end + 1 :]
    i = 0
    while i < len(body):
        ln = body[i]
        j = i + 1
        while j < len(body) and body[j][:1] == " ":
            j += 1
        if ln[:1] == "R":
            slot = int(ln[1:3])
            t = dt.datetime(int(ln[4:8]), int(ln[9:11]), int(ln[12:14]), int(ln[15:17]), int(ln[18:20]))
            if slot in KEEP_SLOTS and T0 <= t <= T1:
                out += body[i:j]
        i = j
    with open(args.dst, "w", encoding="ascii", newline="\n") as fh:
        fh.write("\n".join(out) + "\n")


if __name__ == "__main__":
    main()
