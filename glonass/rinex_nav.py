"""Minimal RINEX navigation reader for GLONASS broadcast ephemerides.

Supports RINEX 3.0x mixed or GLONASS-only navigation files (``R`` records) and
RINEX 2.1x GLONASS navigation files (``.yyg``). Other constellations' records are
skipped. RINEX 4 (``> EPH`` framing) is rejected with a clear error.

RINEX GLONASS record content (RINEX 3.04/3.05 Table A10, RINEX 2.11 Table A11)::

    SV/EPOCH     sat, toc (UTC), -TauN [s], +GammaN, message frame time tk [s of UTC week/day]
    ORBIT-1      X [km], Xdot [km/s], Xacc [km/s^2], health (0 = OK; MSB of Bn)
    ORBIT-2      Y, Ydot, Yacc, frequency number k
    ORBIT-3      Z, Zdot, Zacc, age of operational information E [days]
    ORBIT-4      (3.05 only) status flags, L1/L2 group delay, URAI, health flags

The epoch ``toc`` is UTC and equals tb - 3 h: ``tb_s`` (GLONASS seconds of day) is
therefore ``toc + 3 h`` taken modulo one day, and the Ephemeris ``date`` is the
Moscow-time calendar date of that instant.
"""

from __future__ import annotations

import datetime as _dt
import gzip
import os
from dataclasses import dataclass, field

from .ephemeris import Ephemeris, glonass_day_and_seconds, utc_to_glonass


@dataclass
class RinexNavHeader:
    version: float
    file_type: str
    tau_c_s: float | None = None  # from "GLUT" TIME SYSTEM CORR (a0 = -TauC, RINEX 3)
    leap_seconds: int | None = None
    lines: list[str] = field(default_factory=list)


def _f(s: str) -> float:
    s = s.strip().replace("D", "E").replace("d", "e")
    return float(s) if s else 0.0


def _fields4(line: str, first_col: int) -> list[float]:
    return [_f(line[first_col + 19 * i : first_col + 19 * (i + 1)]) for i in range(4)]


def _read_text(source) -> str:
    if isinstance(source, (str, os.PathLike)) and os.path.exists(source):
        path = os.fspath(source)
        if path.endswith(".gz"):
            with gzip.open(path, "rt", encoding="ascii", errors="replace") as fh:
                return fh.read()
        with open(path, encoding="ascii", errors="replace") as fh:
            return fh.read()
    if isinstance(source, str):
        return source
    raise FileNotFoundError(source)


def _parse_header(lines: list[str]) -> tuple[RinexNavHeader, int]:
    hdr = None
    for i, line in enumerate(lines):
        label = line[60:80].strip()
        if label == "RINEX VERSION / TYPE":
            hdr = RinexNavHeader(version=float(line[0:9]), file_type=line[20:21])
        elif hdr is not None and label == "TIME SYSTEM CORR" and line[0:4] == "GLUT":
            hdr.tau_c_s = -_f(line[5:22])
        elif hdr is not None and label == "CORR TO SYSTEM TIME":  # RINEX 2 GLONASS
            hdr.tau_c_s = -_f(line[21:40])
        elif hdr is not None and label == "LEAP SECONDS":
            hdr.leap_seconds = int(line[0:6])
        if hdr is not None:
            hdr.lines.append(line)
        if label == "END OF HEADER":
            if hdr is None:
                raise ValueError("RINEX header lacks RINEX VERSION / TYPE")
            return hdr, i + 1
    raise ValueError("no END OF HEADER found")


def _make_eph(
    slot: int, toc_utc: _dt.datetime, clk: float, gam: float, tk: float, o1, o2, o3, tau_c
) -> Ephemeris:
    t_glo = utc_to_glonass(toc_utc)
    date, tb_s = glonass_day_and_seconds(t_glo)
    return Ephemeris(
        slot=slot,
        tb_s=tb_s,
        pos_m=(o1[0] * 1e3, o2[0] * 1e3, o3[0] * 1e3),
        vel_mps=(o1[1] * 1e3, o2[1] * 1e3, o3[1] * 1e3),
        acc_mps2=(o1[2] * 1e3, o2[2] * 1e3, o3[2] * 1e3),
        tau_n_s=-clk,
        gamma_n=gam,
        freq_num=int(round(o2[3])),
        health=0b100 if int(round(o1[3])) & 1 else 0,
        age_days=int(round(o3[3])),
        tau_c_s=tau_c,
        date=date,
        extra={"toc_utc": toc_utc, "frame_time_s": tk},
    )


def parse_glonass_nav(text: str) -> tuple[RinexNavHeader, list[Ephemeris]]:
    """Parse RINEX 2/3 navigation text; returns (header, GLONASS ephemerides)."""
    lines = text.splitlines()
    hdr, i0 = _parse_header(lines)
    if hdr.version >= 4.0:
        raise ValueError("RINEX 4 navigation files are not supported by this reader")
    v3 = hdr.version >= 3.0
    if not v3 and hdr.file_type.upper() != "G":
        raise ValueError(f"RINEX {hdr.version} file type {hdr.file_type!r} is not GLONASS nav")

    # Group into records: a record starts on a line whose first column is not blank.
    records: list[list[str]] = []
    for line in lines[i0:]:
        if not line.strip():
            continue
        if v3:
            starts = line[0] != " "
        else:
            starts = line[0:2].strip() != ""
        if starts:
            records.append([line])
        elif records:
            records[-1].append(line)

    ephs: list[Ephemeris] = []
    seen: set[tuple[int, _dt.datetime]] = set()
    for rec in records:
        head = rec[0]
        if len(rec) < 4:
            continue
        if v3:
            if head[0] != "R":
                continue
            slot = int(head[1:3])
            toc = _dt.datetime(
                int(head[4:8]), int(head[9:11]), int(head[12:14]),
                int(head[15:17]), int(head[18:20]), int(head[21:23]),
            )  # fmt: skip
            clk, gam, tk = (_f(head[23 + 19 * k : 42 + 19 * k]) for k in range(3))
            col = 4
        else:
            slot = int(head[0:2])
            yy = int(head[3:5])
            sec = float(head[17:22])
            toc = _dt.datetime(
                yy + (2000 if yy < 80 else 1900), int(head[6:8]), int(head[9:11]),
                int(head[12:14]), int(head[15:17]), int(sec),
            )  # fmt: skip
            clk, gam, tk = (_f(head[22 + 19 * k : 41 + 19 * k]) for k in range(3))
            col = 3
        key = (slot, toc)
        if key in seen:
            continue
        seen.add(key)
        o1, o2, o3 = (_fields4(rec[k], col) for k in (1, 2, 3))
        ephs.append(_make_eph(slot, toc, clk, gam, tk, o1, o2, o3, hdr.tau_c_s))
    ephs.sort(key=lambda e: (e.slot, e.extra["toc_utc"]))
    return hdr, ephs


def read_glonass_nav(source) -> tuple[RinexNavHeader, list[Ephemeris]]:
    """Read a RINEX nav file (path, ``.gz`` path, or the text itself)."""
    return parse_glonass_nav(_read_text(source))


def toc_utc(eph: Ephemeris) -> _dt.datetime:
    """The RINEX epoch (UTC) an ephemeris was read from."""
    return eph.extra["toc_utc"]


def by_slot(ephs: list[Ephemeris]) -> dict[int, list[Ephemeris]]:
    out: dict[int, list[Ephemeris]] = {}
    for e in ephs:
        out.setdefault(e.slot, []).append(e)
    return out
