#!/usr/bin/env python
"""NMEA 0183 map viewer and remote health monitor for the GLONASS L1OF receiver.

    python scripts/nmea_map.py [--port auto|COMx] [--baud 115200] [--truth LAT,LON[,ALT]] [--open]
    python scripts/nmea_map.py --replay capture.nmea [--speed 10] [--truth ...]
    python scripts/nmea_map.py --tcp 127.0.0.1:10110 [--truth ...] [--http HOST:PORT] [--history-file FILE]

Reads an NMEA 0183 stream from ONE of
  * a serial port (``--port``; ``auto`` = the carrier's STM32, the port whose USB VID:PID is
    1209:0001; ``--baud`` default 115,200, the receiver firmware's baud on a UART:
    glonass/host_proto.py RECEIVER_BAUD; the STM32's USB port ignores it).  Baud and timeout are
    set exactly once when the port is opened and never reassigned on the open port (measured on
    a USB-UART bridge: a timeout reassignment drops bytes).
  * a recorded file (``--replay FILE``), paced in real time from the GGA/RMC/ZDA timestamps;
    ``--speed N`` plays N times faster, ``--speed 0`` plays as fast as possible.  Lines may
    carry the host-timestamp prefix written by ``--log`` (everything before ``$`` is ignored).
  * a TCP client connection (``--tcp HOST:PORT``, e.g. to ``nmea_sim.py --tcp PORT`` or a Raspberry
    Pi's ``nmea_tcp_feed.py``); it reconnects after a drop, and after TCP_IDLE_S of silence.

Every raw sentence is appended to ``--log FILE`` (default ``nmea_YYYYmmdd_HHMMSS.log`` in the
current directory) as ``<host UTC ISO time>\\t<sentence>``; ``--no-log`` turns that off.

It serves a web page (default http://127.0.0.1:8765, ``--open`` launches the browser), laid out for
a desktop and for a phone:
  * a status bar: FIX / COASTING / TIME ONLY / NO FIX / NO DATA, with how long ago data and the last
    fix arrived.  Data older than ``--stale-after`` seconds (default 10) is NO DATA.  No fix and
    coasting are normal states for this receiver (a window antenna, 1-3 satellites), shown in
    neutral colours; only a dead link, a stopped or faulted receiver are red;
  * the receiver's own status from ``$PGLNS`` (S: mode, uptime, tracked / used, CPU, HEALTH bits;
    T: time state and PPS; K: the navigation filter; C: the correlator channels), and the restarts
    it has seen (the receiver's uptime going backwards);
  * a history (default 5-minute buckets, 14 days kept): epochs with a fix / coasting / time-only /
    no fix, satellites tracked and used, best C/N0, the horizontal error (median and 95 %).
    ``--history-file FILE`` appends each closed bucket to FILE (one JSON line) and reloads it at
    start, so the history survives a restart of the viewer;
  * a Leaflet/OpenStreetMap map (loaded from the internet; offline the map area shows a
    placeholder and every other panel stays live), the current position, a trail of the fixes,
    an optional TRUTH marker + error line (``--truth LAT,LON[,ALT]`` in decimal degrees, ALT in
    metres above MSL to match GGA field 9), accuracy statistics, C/N0 bars and a sky plot.

HTTP endpoints (GET):
  /             the page
  /state        JSON.  Without parameters the full state (the last TRAIL_SEND trail points, the
                altitude history, the raw lines); the page asks ``/state?since=N&sid=S&raw=0|1`` and
                gets only the trail points it does not have yet (a few kB per poll, gzip if the
                client accepts it), every 500 ms while it is visible
  /history      JSON, columnar; ``?since=T`` only the buckets that start at T or later
  /status.txt   one line of text (state, detail, ages) for a terminal: curl http://HOST:PORT/status.txt
  /reset-stats  (GET or POST, also the page's button) clears the accumulated statistics and
                counters; the history stays.  Refused when a browser says the request comes from
                another site (Sec-Fetch-Site / Origin), so another page cannot reset it.
A request whose Host header is not an IP literal, localhost, a single-label name, *.local, *.lan,
*.home.arpa, *.internal or *.ts.net (Tailscale MagicDNS) is refused (DNS-rebinding guard): add a
name with ``--allow-host NAME`` (``--allow-host '*'`` turns the check off).

Parsed sentences (talkers GP, GL, GN; anything else is still checksum-counted):
  GGA, RMC, GSA, GSV (multi-sentence, assembled per talker), VTG, ZDA, and this receiver's
  $PGLNS,S / T / K / C (docs/firmware/nmea.md; the other $PGLNS lines are counted only).
Sentences with a bad or missing checksum are dropped and counted.  A sentence whose fields do not
parse (also 'nan' / 'inf' numbers) is counted as malformed and never stops the reader.

NMEA field definitions used here follow the public "NMEA Revealed" reference maintained by
the gpsd project (Eric S. Raymond, https://gpsd.gitlab.io/gpsd/NMEA.html):
  GGA  1 UTC hhmmss.ss  2 lat ddmm.mmm  3 N/S  4 lon dddmm.mmm  5 E/W  6 fix quality
       (0 invalid, 1 GPS/SPS, 2 DGPS, 3 PPS, 4 RTK fixed, 5 RTK float, 6 estimated,
       7 manual, 8 simulation)  7 satellites used  8 HDOP  9 altitude above MSL  10 'M'
       11 geoidal separation (ellipsoid minus geoid)  12 'M'  13 DGPS age  14 DGPS station
  RMC  1 UTC  2 status A=valid/V=warning  3 lat  4 N/S  5 lon  6 E/W  7 speed over ground,
       knots  8 course over ground, degrees true  9 date ddmmyy  10 magnetic variation
       11 E/W  [12 FAA mode indicator (2.3+)  13 navigational status (4.1+)]
  GSA  1 selection mode M/A  2 fix type 1=none 2=2D 3=3D  3..14 IDs of the (up to 12)
       satellites used  15 PDOP  16 HDOP  17 VDOP  [18 system ID (4.11)]
  GSV  1 total number of GSV sentences in this cycle  2 this sentence's number  3 satellites
       in view, then up to 4 groups of (satellite ID, elevation deg, azimuth deg true,
       C/N0 dB-Hz; any may be empty)  [trailing signal ID (4.11)]
  VTG  1 course true  2 'T'  3 course magnetic  4 'M'  5 speed knots  6 'N'  7 speed km/h
       8 'K'  [9 mode indicator]
  ZDA  1 UTC  2 day  3 month  4 year  5 local zone hours  6 local zone minutes
Checksum: XOR of every character between '$' and '*', two upper-case hex digits; sentences
end with CR LF.  Satellite IDs: 1..32 GPS PRN, 33..64 SBAS (PRN 120..151), 65..96 GLONASS
(slot = ID - 64, NMEA 0183 v2.3+/v4.10); a GL talker with IDs 1..32 (seen in some receivers)
is taken as slot = ID.
This receiver (docs/firmware/nmea.md): GGA quality 1 = a fix (3D, or height-aided: GSA type 2),
6 = the navigation filter coasting without satellites (up to 30 s), 7 = a time-only epoch at a held
position (never plotted or counted as a fix).

Off-the-shelf viewers:
  * The receiver talks plain NMEA at 115,200 baud 8N1, after a few lines of BIOS text at power-up or
    a reset, so programs that read NMEA from a serial port can open it directly: PyGPSClient,
    u-center, 4river NMEA Monitor, OpenCPN, QGIS.
  * Only one program can have a Windows COM port open: close this script before another one opens
    it.  For several viewers at once run scripts/nmea_bridge.py (the port -> tcp://127.0.0.1:10110)
    and point each viewer, or this script (--tcp 127.0.0.1:10110), at it.

Design notes
  * stdlib + pyserial only; Leaflet 1.9.4 (with subresource integrity) and OSM tiles come from the
    internet at page load.
  * Long runs: every list is bounded (trail MAX_TRAIL, history ``--history-days``, rate window,
    raw lines, sentence types, channels), also when no page is open.  The accuracy statistics are
    recomputed only when a fix arrives, not per poll.  The reader survives garbage and restarts a
    live source (serial, TCP) that fails unexpectedly.
  * Accuracy statistics are computed against ``--truth`` when given, else against the running
    mean of the fixes, over the last MAX_TRAIL fixes (the page says how many and over what time).
    Horizontal errors are local east/north metres (WGS84 curvature radii at the reference
    latitude).  2D RMS = sqrt(mean(e^2+n^2)); CEP50/CEP95 = 50th/95th percentile of the horizontal
    radial error (linear interpolation); vertical mean is the signed bias, vertical RMS the
    root-mean-square of (alt - ref alt).  The history's per-bucket error is against the truth, or
    against the running mean of every fix since the viewer started.
  * The history's time axis is the host clock at arrival: a fast replay is compressed into a few
    buckets.
  * TTFF is reported three ways: host seconds from the first received sentence to the first
    valid fix, host seconds from app start, and receiver-clock seconds (difference of the
    sentence timestamps), the latter being the meaningful one in fast replay.
  * A "fix" is counted for each GGA with quality > 0 (not 7) and a position; if the stream
    carries no GGA at all, each RMC with status A counts instead.
"""
from __future__ import annotations

import argparse
import collections
import datetime as _dt
import gzip
import ipaddress
import json
import math
import os
import re
import socket
import sys
import threading
import time
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse


def _receiver_baud(default: int = 115200) -> int:
    """glonass/host_proto.py RECEIVER_BAUD, the receiver firmware's UART baud after boot (the one host-side
    source of truth).  Loaded by file path so this script stays stdlib-only at import; ``default`` if the
    file is not next to it (a copy of the script elsewhere)."""
    import importlib.util

    path = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "glonass", "host_proto.py")
    name = "_nmea_map_host_proto"
    try:
        spec = importlib.util.spec_from_file_location(name, path)
        mod = importlib.util.module_from_spec(spec)
        sys.modules[name] = mod  # dataclasses look the module up while the file executes
        spec.loader.exec_module(mod)
        return int(mod.RECEIVER_BAUD)
    except (OSError, AttributeError, ImportError, ValueError):
        return default
    finally:
        sys.modules.pop(name, None)


DEFAULT_BAUD = _receiver_baud()  # 115200: the receiver firmware

RECEIVER_VID, RECEIVER_PID = 0x1209, 0x0001  # the carrier's STM32 (glonass/boards.py, firmware/stm32)

QUALITY_TEXT = {
    0: "invalid", 1: "GPS/SPS", 2: "DGPS", 3: "PPS", 4: "RTK fixed", 5: "RTK float",
    6: "estimated", 7: "manual / time only", 8: "simulation",
}
# Quality 7 ("manual input"): this receiver's time-only epochs (firmware/lib/nav/nmea.c), the time
# solved at a held position and the position only repeated -- never counted or plotted as a fix.
TIME_ONLY_QUALITY = 7
# Quality 6 ("estimated"): the navigation filter coasting without satellites (docs/firmware/nmea.md).
COAST_QUALITY = 6
FIX_TYPE_TEXT = {1: "none", 2: "2D", 3: "3D"}

# $PGLNS (docs/firmware/nmea.md, firmware/gnss/nmea_out.c, docs/firmware/registers.md HEALTH 0x44)
HEALTH_BITS = ("DUMP_OVERRUN", "SAMPLE_DROP", "SEQ_GAP", "VFE_LATE", "VFE_SYM_OVF", "VFE_UNDERFLOW",
               "STRQ_DROP", "UART_DROP", "COMMIT_SKIP", "REC_LEAD", "SOC_STREAM", "LATE_LOAD")
RX_MODE_TEXT = {"B": "booting", "A": "acquiring", "T": "tracking, no fix", "F": "fix", "X": "stopped",
                "E": "fault"}
TIME_STATE_TEXT = {"N": "no time", "I": "initialising", "V": "valid", "H": "holdover", "E": "expired",
                   "F": "stream fault"}
PPS_TEXT = {"-": "no PPS core", "O": "on", "A": "not on yet", "D": "disabled", "X": "off"}
KF_STOP_TEXT = {1: "clock", 2: "refusals", 3: "a disagreeing snapshot fix"}

# WGS84
_A = 6378137.0
_E2 = 6.69437999014e-3


# --------------------------------------------------------------------------- parsing

def nmea_checksum(body: str) -> str:
    """Two upper-case hex digits: XOR of the characters between '$' and '*'."""
    cs = 0
    for ch in body:
        cs ^= ord(ch)
    return "%02X" % cs


def split_sentence(line: str):
    """Return (talker, type, fields) for a checksum-valid sentence.

    Returns ``None`` if the line is not an NMEA sentence at all (no leading '$'),
    ``False`` if it is one but the checksum is missing or wrong.
    """
    line = line.strip()
    i = line.find("$")
    if i < 0:
        return None
    line = line[i + 1:]
    star = line.rfind("*")
    if star < 0 or len(line) < star + 3:
        return False
    body, given = line[:star], line[star + 1:star + 3]
    if nmea_checksum(body) != given.upper():
        return False
    fields = body.split(",")
    addr = fields[0]
    if len(addr) < 3:
        return False
    if addr.startswith("P"):          # proprietary
        talker, stype = addr[:1], addr[1:]
    else:
        talker, stype = addr[:2], addr[2:]
    return talker, stype, fields[1:]


def _f(s):
    """Finite float or None for an empty/garbage field ('nan' and 'inf' count as garbage: they would
    make the page's JSON unparseable and int() of them raises)."""
    if s is None or s == "":
        return None
    try:
        v = float(s)
    except (TypeError, ValueError):
        return None
    return v if math.isfinite(v) else None


def _i(s):
    if s is None or s == "":
        return None
    try:
        return int(s)
    except (TypeError, ValueError):
        v = _f(s)
        return None if v is None else int(v)


def parse_latlon(value: str, hemi: str):
    """ddmm.mmmm / dddmm.mmmm with N/S/E/W to signed decimal degrees; None if empty or out of range."""
    if not value or not hemi:
        return None
    h = hemi.upper()
    if h not in ("N", "S", "E", "W"):
        return None
    try:
        dot = value.index(".") if "." in value else len(value)
        deg = int(value[:dot - 2])
        mins = float(value[dot - 2:])
    except ValueError:
        return None
    if deg < 0 or not 0.0 <= mins < 60.0:      # also rejects nan
        return None
    v = deg + mins / 60.0
    if v > (90.0 if h in ("N", "S") else 180.0):
        return None
    return -v if h in ("S", "W") else v


def parse_utc_time(s: str):
    """hhmmss[.sss] -> seconds of day (float) or None (also for an out-of-range or non-numeric time)."""
    if not s or len(s) < 6 or not s[:6].isdigit():
        return None
    h, m = int(s[0:2]), int(s[2:4])
    sec = _f(s[4:])
    if sec is None or h > 23 or m > 59 or not 0.0 <= sec < 61.0:
        return None
    return h * 3600 + m * 60 + sec


def format_utc_time(sod):
    if sod is None or not math.isfinite(sod):
        return None
    sod = sod % 86400
    h = int(sod // 3600)
    m = int((sod - h * 3600) // 60)
    s = sod - h * 3600 - m * 60
    return "%02d:%02d:%05.2f" % (h, m, s)


def parse_date_ddmmyy(s: str):
    """ddmmyy -> 'YYYY-MM-DD' or None (two-digit years 80..99 -> 19xx, else 20xx)."""
    if not s or len(s) != 6 or not s.isdigit():
        return None
    d, m, y = int(s[0:2]), int(s[2:4]), int(s[4:6])
    y += 1900 if y >= 80 else 2000
    try:
        return _dt.date(y, m, d).isoformat()
    except ValueError:
        return None


def sat_system(talker: str, sid: int):
    """(system, number, label) for an NMEA satellite ID (see module docstring)."""
    if 65 <= sid <= 96:
        return "GLONASS", sid - 64, "R%02d" % (sid - 64)
    if talker == "GL" and 1 <= sid <= 32:
        return "GLONASS", sid, "R%02d" % sid
    if 1 <= sid <= 32:
        return "GPS", sid, "G%02d" % sid
    if 33 <= sid <= 64:
        return "SBAS", sid + 87, "S%03d" % (sid + 87)
    return "OTHER", sid, "%s%d" % (talker, sid)


def health_text(value):
    """'OK' or the names of the set HEALTH bits (docs/firmware/registers.md, register 0x44)."""
    if value is None:
        return None
    if value == 0:
        return "OK"
    names = [n for b, n in enumerate(HEALTH_BITS) if value >> b & 1]
    rest = value >> len(HEALTH_BITS) << len(HEALTH_BITS)
    if rest:
        names.append("0x%X" % rest)
    return ", ".join(names)


def fmt_age(s):
    """'4.2 s', '17 s', '12 min', '3.5 h', '2.1 d' (None -> 'never')."""
    if s is None:
        return "never"
    s = max(0.0, s)
    if s < 10:
        return "%.1f s" % s
    if s < 120:
        return "%d s" % round(s)
    if s < 7200:
        return "%d min" % round(s / 60)
    if s < 172800:
        return "%.1f h" % (s / 3600)
    return "%.1f d" % (s / 86400)


# --------------------------------------------------------------------------- geometry / stats

def _metres_per_degree(ref_lat):
    """(east, north) metres per degree of longitude / latitude at ref_lat (WGS84 curvature radii)."""
    phi = math.radians(ref_lat)
    s2 = math.sin(phi) ** 2
    n_rad = _A / math.sqrt(1 - _E2 * s2)                 # prime vertical
    m_rad = _A * (1 - _E2) / (1 - _E2 * s2) ** 1.5       # meridional
    k = math.pi / 180.0
    return n_rad * math.cos(phi) * k, m_rad * k


def enu_offset(lat, lon, ref_lat, ref_lon):
    """Local east/north metres of (lat, lon) from (ref_lat, ref_lon), WGS84 radii at ref."""
    ke, kn = _metres_per_degree(ref_lat)
    dlon = lon - ref_lon
    if dlon > 180:
        dlon -= 360
    elif dlon < -180:
        dlon += 360
    return dlon * ke, (lat - ref_lat) * kn


def percentile(sorted_vals, p):
    """p-th percentile (0..100) of an ascending list, linear interpolation (numpy default)."""
    n = len(sorted_vals)
    if n == 0:
        return None
    if n == 1:
        return sorted_vals[0]
    k = (n - 1) * p / 100.0
    lo = int(math.floor(k))
    hi = min(lo + 1, n - 1)
    return sorted_vals[lo] + (sorted_vals[hi] - sorted_vals[lo]) * (k - lo)


def horizontal_stats(errors):
    """RMS, CEP50, CEP95, max, mean of a list of radial horizontal errors (metres)."""
    if not errors:
        return {"n": 0, "rms": None, "cep50": None, "cep95": None, "max": None, "mean": None}
    srt = sorted(errors)
    return {
        "n": len(errors),
        "rms": math.sqrt(sum(e * e for e in errors) / len(errors)),
        "cep50": percentile(srt, 50),
        "cep95": percentile(srt, 95),
        "max": srt[-1],
        "mean": sum(errors) / len(errors),
    }


def vertical_stats(dalts):
    """Signed mean (bias), RMS and max |.| of altitude differences (metres)."""
    if not dalts:
        return {"n": 0, "mean": None, "rms": None, "max_abs": None}
    return {
        "n": len(dalts),
        "mean": sum(dalts) / len(dalts),
        "rms": math.sqrt(sum(d * d for d in dalts) / len(dalts)),
        "max_abs": max(abs(d) for d in dalts),
    }


def error_stats(fixes, truth=None):
    """Accuracy of ``fixes`` = iterable of (lat, lon, alt|None, ...) against ``truth``.

    ``truth`` is (lat, lon) or (lat, lon, alt) or None; with None the reference is the
    running mean of the fixes (vertical against the mean altitude).
    """
    pts = [(f[0], f[1], f[2]) for f in fixes if f[0] is not None and f[1] is not None]
    if not pts:
        return {"n": 0, "reference": None, "horizontal": horizontal_stats([]),
                "vertical": vertical_stats([])}
    if truth is not None:
        ref_lat, ref_lon = float(truth[0]), float(truth[1])
        ref_alt = float(truth[2]) if len(truth) > 2 and truth[2] is not None else None
        is_truth = True
    else:
        ref_lat = sum(p[0] for p in pts) / len(pts)
        ref_lon = sum(p[1] for p in pts) / len(pts)
        alts = [p[2] for p in pts if p[2] is not None]
        ref_alt = sum(alts) / len(alts) if alts else None
        is_truth = False
    ke, kn = _metres_per_degree(ref_lat)     # once, not per point: this runs over up to MAX_TRAIL fixes
    herr = []
    for lat, lon, _ in pts:
        dlon = lon - ref_lon
        if dlon > 180:
            dlon -= 360
        elif dlon < -180:
            dlon += 360
        herr.append(math.hypot(dlon * ke, (lat - ref_lat) * kn))
    dalts = [p[2] - ref_alt for p in pts if p[2] is not None] if ref_alt is not None else []
    return {
        "n": len(pts),
        "reference": {"lat": ref_lat, "lon": ref_lon, "alt": ref_alt, "is_truth": is_truth},
        "horizontal": horizontal_stats(herr),
        "vertical": vertical_stats(dalts),
    }


def parse_truth(s: str):
    """'LAT,LON[,ALT]' -> (lat, lon, alt|None)."""
    parts = [p.strip() for p in s.split(",")]
    if len(parts) not in (2, 3):
        raise argparse.ArgumentTypeError("--truth wants LAT,LON[,ALT] in decimal degrees / metres")
    try:
        lat, lon = float(parts[0]), float(parts[1])
        alt = float(parts[2]) if len(parts) == 3 and parts[2] != "" else None
    except ValueError as exc:
        raise argparse.ArgumentTypeError("bad --truth: %s" % exc)
    if not (-90 <= lat <= 90 and -180 <= lon <= 180) or (alt is not None and not math.isfinite(alt)):
        raise argparse.ArgumentTypeError("--truth out of range")
    return lat, lon, alt


def _r_err(v):
    """An error in metres, rounded to about three significant digits (keeps the history JSON small)."""
    if v is None:
        return None
    return round(v, 2) if v < 10 else round(v, 1) if v < 1000 else round(v)


# --------------------------------------------------------------------------- history

class History:
    """Per-bucket counts over a long run (default 5-minute buckets, 14 days), bounded in memory.

    A row is a list in COLS order: the bucket's start (host UTC epoch seconds, a multiple of
    ``bucket_s``), the GGA epochs by outcome (fix / coast / time-only / no fix), the checksum-valid
    sentences and the host seconds in which any arrived, the mean satellites tracked ($PGLNS,S, else
    the GSV satellites with a C/N0) and used (GGA), the mean best C/N0 of a GSV cycle, the horizontal
    error's median, 95th percentile and count, and the receiver restarts seen.  A bucket with no data
    has no row.  Not thread-safe: NmeaState calls it under its lock.
    """

    COLS = ("t", "fix", "coast", "time", "nofix", "sent", "alive", "trk", "used", "cn0", "err50", "err95",
            "errn", "restarts")

    def __init__(self, bucket_s=300, keep_s=14 * 86400, path=None):
        self.bucket_s = max(10, int(bucket_s))
        self.maxlen = max(1, int(keep_s // self.bucket_s))
        self.rows = collections.deque(maxlen=self.maxlen)
        self.cur = None
        self._last_sec = None
        self.path = path
        self.error = None
        if path:
            self._load()

    def _new(self, t0):
        return {"t": t0, "fix": 0, "coast": 0, "time": 0, "nofix": 0, "sent": 0, "alive": 0, "trk_s": 0.0, "trk_n": 0,
                "used_s": 0.0, "used_n": 0, "cn0_s": 0.0, "cn0_n": 0, "errs": [], "restarts": 0}

    def _at(self, wall):
        t0 = int(wall // self.bucket_s) * self.bucket_s
        if self.cur is None:
            if self.rows and t0 <= self.rows[-1][0]:     # restarted inside a bucket the file already has
                t0 = self.rows[-1][0] + self.bucket_s
            self.cur = self._new(t0)
        elif t0 > self.cur["t"]:
            self._close()
            self.cur = self._new(t0)
        # a host clock stepping backwards keeps adding to the open bucket
        return self.cur

    @staticmethod
    def _row(b):
        errs = sorted(b["errs"])
        mean = lambda s, n: round(s / n, 2) if n else None   # noqa: E731
        return [b["t"], b["fix"], b["coast"], b["time"], b["nofix"], b["sent"], b["alive"],
                mean(b["trk_s"], b["trk_n"]), mean(b["used_s"], b["used_n"]), mean(b["cn0_s"], b["cn0_n"]),
                _r_err(percentile(errs, 50)), _r_err(percentile(errs, 95)), len(errs), b["restarts"]]

    def _close(self):
        row = self._row(self.cur)
        self.rows.append(row)
        if self.path:
            try:
                with open(self.path, "a", encoding="ascii") as fh:
                    fh.write(json.dumps({"b": self.bucket_s, "r": row}, separators=(",", ":")) + "\n")
                self.error = None
            except OSError as exc:
                self.error = "history file: %s" % exc

    def _load(self):
        rows = {}
        n_lines = 0
        try:
            with open(self.path, "r", encoding="ascii", errors="replace") as fh:
                for line in fh:
                    n_lines += 1
                    try:
                        d = json.loads(line)
                        r = d["r"]
                        if d.get("b") == self.bucket_s and isinstance(r, list) and len(r) == len(self.COLS) \
                                and isinstance(r[0], int) and all(
                                    v is None or (isinstance(v, (int, float)) and math.isfinite(v)) for v in r):
                            rows[r[0]] = r
                    except (ValueError, KeyError, TypeError, AttributeError):
                        continue
        except FileNotFoundError:
            return
        except OSError as exc:
            self.error = "history file: %s" % exc
            return
        horizon = time.time() - self.maxlen * self.bucket_s
        kept = [rows[t] for t in sorted(rows) if t >= horizon]
        self.rows.extend(kept[-self.maxlen:])
        if n_lines > 2 * self.maxlen + 100:            # an append-only file: compact it now and then
            tmp = self.path + ".tmp"
            try:
                with open(tmp, "w", encoding="ascii") as fh:
                    for r in self.rows:
                        fh.write(json.dumps({"b": self.bucket_s, "r": r}, separators=(",", ":")) + "\n")
                os.replace(tmp, self.path)
            except OSError as exc:
                self.error = "history file: %s" % exc

    # -- notes from NmeaState -------------------------------------------------------------
    def note_sentence(self, wall):
        b = self._at(wall)
        b["sent"] += 1
        sec = int(wall)
        if sec != self._last_sec:
            self._last_sec = sec
            b["alive"] += 1

    def note_epoch(self, wall, outcome, used):
        b = self._at(wall)
        b[outcome] += 1
        if used is not None:
            b["used_s"] += used
            b["used_n"] += 1

    def note_tracked(self, wall, n):
        b = self._at(wall)
        b["trk_s"] += n
        b["trk_n"] += 1

    def note_cn0(self, wall, cn0):
        b = self._at(wall)
        b["cn0_s"] += cn0
        b["cn0_n"] += 1

    def note_error(self, wall, herr):
        self._at(wall)["errs"].append(herr)

    def note_restart(self, wall):
        self._at(wall)["restarts"] += 1

    def rows_since(self, since=None):
        """Closed rows starting at ``since`` or later, then the open bucket (always, if any)."""
        out = [r for r in self.rows if since is None or r[0] >= since]
        if self.cur is not None and (since is None or self.cur["t"] >= since):
            out.append(self._row(self.cur))
        return out


# --------------------------------------------------------------------------- receiver state

def _epoch_outcome(q, has_pos):
    if q == TIME_ONLY_QUALITY:
        return "time"
    if q == COAST_QUALITY and has_pos:
        return "coast"
    if q and q > 0 and has_pos:
        return "fix"
    return "nofix"


_CHANNEL_RE = re.compile(r"([+-]\d{1,2})([A-Z])(-?\d{1,3})([A-Z]{0,6})$")
_HEX_RE = re.compile(r"[0-9A-Fa-f]{1,8}$")


def _short(s, n=12):
    return (s or None) if s is None or len(s) <= n else s[:n]


class NmeaState:
    """Everything the page shows.  ``feed_line`` from the reader thread, ``snapshot`` from HTTP."""

    MAX_TRAIL = 20000
    TRAIL_SEND = 5000
    ALT_HISTORY = 3600
    ALT_SEND = 600
    RAW_KEEP = 10
    RAW_MAX_LEN = 200
    RATE_WINDOW = 5.0
    MAX_TYPES = 64          # distinct sentence types counted by name; the rest count as "other"
    MAX_CHANNELS = 64
    MAX_GSV_PARTS = 20
    RECENT_S = 600.0        # "in the last 10 minutes" warnings
    RESTART_WARN_S = 6 * 3600.0

    def __init__(self, truth=None, clock=time.monotonic, stale_after=10.0, history=None, wall_clock=time.time):
        self.lock = threading.RLock()
        self.truth = truth
        self.clock = clock
        self.stale_after = float(stale_after)
        self.t_app_start = clock()
        self.boot = os.urandom(4).hex()             # changes with every viewer start: the page reloads its history
        self._wall_offset = wall_clock() - self.t_app_start   # host UTC = ingest clock + offset (history axis)
        self.history = history if history is not None else History()
        self.source = ""
        self.source_status = "starting"
        self.source_connects = 0
        self.t_source_connect = None
        self.log_path = None
        self.log_error = None
        self._seen_gga = False
        self.fix = self._empty_fix()
        self._gsv_pending = {}        # talker -> {"total", "in_view", "parts": {idx: [sats]}}
        self._gsv_done = {}           # talker -> {"in_view": n, "sats": [..], "t": t}
        self._used_ids = {}           # talker -> (t, set of (system, number))
        self.rx = {"S": None, "T": None, "K": None}   # the last $PGLNS,S / T / K, parsed, with "t"
        self._channels = {}           # channel number -> {"ch", "k", "state", "cn0", "flags", "t"}
        self.rx_restarts = 0
        self.t_rx_restart = None
        self.t_last_sentence = None   # the last checksum-valid sentence
        self.t_last_epoch = None      # the last GGA (RMC if the stream has no GGA)
        self.t_last_fix = None        # the last measured fix (coasting does not count)
        self.last_fix_utc = None
        self._bad_times = collections.deque(maxlen=256)
        self._mean = [0.0, 0.0, 0]    # running mean of every fix (the history's reference without --truth)
        self._stats_cache = None
        self.reset_stats(full=True)

    @staticmethod
    def _empty_fix():
        return {
            "lat": None, "lon": None, "alt": None, "geoid_sep": None,
            "quality": None, "fix_type": None, "sats_used": None,
            "hdop": None, "pdop": None, "vdop": None,
            "speed_kn": None, "course": None, "utc_time": None, "utc_date": None,
            "status": None, "mode": None, "talker": None, "t_last": None,
        }

    # -- statistics ---------------------------------------------------------------------
    def reset_stats(self, full=False):
        with self.lock:
            now = self.clock()
            self.t_stats_reset = now
            self.sid = os.urandom(4).hex()      # the page clears its trail when this changes
            self.fixes = []           # (lat, lon, alt, t)
            self.trail_total = 0
            self.alt_history = collections.deque(maxlen=self.ALT_HISTORY)
            self.counters = collections.Counter()
            self.per_type = collections.Counter()
            self._rate_win = collections.deque(maxlen=100000)   # (t, nbytes); pruned on every line
            self.raw = collections.deque(maxlen=self.RAW_KEEP)
            self.t_first_sentence = None
            self.t_first_fix = None
            self.rx_first_sentence = None          # receiver seconds-of-day
            self.rx_first_fix = None
            self._stats_cache = None
            if full:
                self.t_app_start = now

    # -- ingest -------------------------------------------------------------------------
    def feed_line(self, line: str, nbytes: int | None = None, t=None):
        """One raw line (with or without CRLF).  Returns the sentence type handled or None.

        Never raises for any line content: a checksum-valid sentence that does not parse is counted
        as ``malformed`` (an exception here would stop the reader thread for good)."""
        t = self.clock() if t is None else t
        nbytes = len(line.encode("ascii", "replace")) if nbytes is None else nbytes
        with self.lock:
            self.counters["bytes"] += nbytes
            parsed = split_sentence(line)
            if parsed is None:
                self.counters["non_nmea"] += 1
                return None
            self.counters["sentences"] += 1
            win = self._rate_win
            win.append((t, nbytes))
            while win and t - win[0][0] > self.RATE_WINDOW:    # bounded even when no page polls
                win.popleft()
            raw = line.strip()
            self.raw.append(raw if len(raw) <= self.RAW_MAX_LEN else raw[:self.RAW_MAX_LEN] + "...")
            if self.t_first_sentence is None:
                self.t_first_sentence = t
            if parsed is False:
                self.counters["bad_checksum"] += 1
                self._bad_times.append(t)
                return None
            self.t_last_sentence = t
            talker, stype, fields = parsed
            try:
                self.history.note_sentence(t + self._wall_offset)
                key = talker + stype
                if key in self.per_type or len(self.per_type) < self.MAX_TYPES:
                    self.per_type[key] += 1
                else:
                    self.per_type["other"] += 1
                handler = getattr(self, "_h_" + stype, None)
                if handler is None:
                    self.counters["unknown_type"] += 1
                    return stype
                handler(talker, fields, t)
            except Exception:   # noqa: BLE001 -- garbage that passed the checksum must not stop the reader
                self.counters["malformed"] += 1
            return stype

    def _field(self, fields, idx):
        return fields[idx] if idx < len(fields) else ""

    def _wall(self, t):
        return t + self._wall_offset

    def _note_rx_time(self, sod):
        if sod is not None and self.rx_first_sentence is None:
            self.rx_first_sentence = sod

    def _record_fix(self, lat, lon, alt, sod, t, measured=True):
        self.fixes.append((lat, lon, alt, t))
        self.trail_total += 1
        if len(self.fixes) > self.MAX_TRAIL:
            del self.fixes[: len(self.fixes) - self.MAX_TRAIL]
        if alt is not None:
            self.alt_history.append((sod if sod is not None else t, alt))
        if self.t_first_fix is None:
            self.t_first_fix = t
            self.rx_first_fix = sod
        if measured:                      # "last fix" in the status bar: not a coasting position
            self.t_last_fix = t
            self.last_fix_utc = sod
        # the history's horizontal error: against the truth, else the running mean of every fix so far
        m = self._mean
        m[0] += lat
        m[1] += lon
        m[2] += 1
        if self.truth is not None:
            e, n = enu_offset(lat, lon, self.truth[0], self.truth[1])
        else:
            e, n = enu_offset(lat, lon, m[0] / m[2], m[1] / m[2])
        self.history.note_error(self._wall(t), math.hypot(e, n))

    def _h_GGA(self, talker, f, t):
        g = lambda i: self._field(f, i)   # noqa: E731
        self._seen_gga = True
        self.t_last_epoch = t
        sod = parse_utc_time(g(0))
        self._note_rx_time(sod)
        lat = parse_latlon(g(1), g(2))
        lon = parse_latlon(g(3), g(4))
        q = _i(g(5))
        nsat = _i(g(6))
        fx = self.fix
        fx.update({
            "quality": q, "sats_used": nsat, "hdop": _f(g(7)),
            "alt": _f(g(8)), "geoid_sep": _f(g(10)), "talker": talker, "t_last": t,
        })
        if sod is not None:
            fx["utc_time"] = sod
        has_pos = lat is not None and lon is not None
        self.history.note_epoch(self._wall(t), _epoch_outcome(q, has_pos), nsat if nsat is not None else 0)
        if q == TIME_ONLY_QUALITY:
            self.counters["gga_time_only"] += 1  # the held position repeated, not a measured position
        elif q and q > 0 and has_pos:
            fx["lat"], fx["lon"] = lat, lon
            if q == COAST_QUALITY:
                self.counters["gga_coast"] += 1
            self._record_fix(lat, lon, fx["alt"], sod, t, measured=q != COAST_QUALITY)
        elif q == 0:
            self.counters["gga_nofix"] += 1

    def _h_RMC(self, talker, f, t):
        g = lambda i: self._field(f, i)   # noqa: E731
        sod = parse_utc_time(g(0))
        self._note_rx_time(sod)
        status = g(1).upper() or None
        lat = parse_latlon(g(2), g(3))
        lon = parse_latlon(g(4), g(5))
        fx = self.fix
        fx.update({"status": _short(status, 2), "speed_kn": _f(g(6)), "course": _f(g(7)),
                   "talker": talker, "t_last": t})
        date = parse_date_ddmmyy(g(8))
        if date:
            fx["utc_date"] = date
        if sod is not None:
            fx["utc_time"] = sod
        mode = g(11)
        if mode:
            fx["mode"] = _short(mode, 2)
        if not self._seen_gga:
            self.t_last_epoch = t
        if status == "A" and lat is not None and lon is not None:
            fx["lat"], fx["lon"] = lat, lon
            if not self._seen_gga:
                if fx["quality"] in (None, 0):
                    fx["quality"] = 1
                self.history.note_epoch(self._wall(t), "fix", None)
                self._record_fix(lat, lon, fx["alt"], sod, t)
        elif status == "V":
            self.counters["rmc_void"] += 1
            if not self._seen_gga:
                fx["quality"] = 0
                self.history.note_epoch(self._wall(t), "nofix", None)

    def _h_GSA(self, talker, f, t):
        g = lambda i: self._field(f, i)   # noqa: E731
        fx = self.fix
        fx["fix_type"] = _i(g(1))
        used = set()
        for i in range(2, 14):
            sid = _i(g(i))
            if sid is not None:
                sysname, num, _ = sat_system(talker, sid)
                used.add((sysname, num))
        self._used_ids[talker] = (t, used)
        fx["pdop"], fx["hdop2"], fx["vdop"] = _f(g(14)), _f(g(15)), _f(g(16))
        if fx.get("hdop") is None and fx["hdop2"] is not None:
            fx["hdop"] = fx["hdop2"]
        fx["t_last"] = t

    def _h_GSV(self, talker, f, t):
        total, idx, in_view = _i(self._field(f, 0)), _i(self._field(f, 1)), _i(self._field(f, 2))
        if not total or not idx or idx < 1 or idx > total or total > self.MAX_GSV_PARTS:
            self.counters["gsv_malformed"] += 1
            return
        pend = self._gsv_pending.get(talker)
        if pend is None or pend["total"] != total or idx in pend["parts"]:
            if pend is not None and len(pend["parts"]) < pend["total"]:
                self.counters["gsv_incomplete"] += 1
            pend = {"total": total, "in_view": in_view, "parts": {}}
            self._gsv_pending[talker] = pend
        sats = []
        body = f[3:]
        ngroups = len(body) // 4
        for k in range(ngroups):
            sid = _i(body[4 * k])
            if sid is None:
                continue
            sysname, num, label = sat_system(talker, sid)
            sats.append({
                "id": sid, "system": sysname, "num": num, "label": label,
                "el": _f(body[4 * k + 1]), "az": _f(body[4 * k + 2]),
                "cn0": _f(body[4 * k + 3]),
            })
        pend["parts"][idx] = sats
        if len(pend["parts"]) == total:
            merged = []
            for i in range(1, total + 1):
                merged.extend(pend["parts"][i])
            self._gsv_done[talker] = {"in_view": in_view if in_view is not None else len(merged),
                                      "sats": merged, "t": t}
            del self._gsv_pending[talker]
            cn0s = [s["cn0"] for s in merged if s["cn0"] is not None]
            wall = self._wall(t)
            if cn0s:
                self.history.note_cn0(wall, max(cn0s))
            s_rx = self.rx["S"]
            if s_rx is None or t - s_rx["t"] > self.stale_after:   # no $PGLNS,S: count GSV's satellites
                self.history.note_tracked(wall, len(cn0s))

    def _h_VTG(self, talker, f, t):
        g = lambda i: self._field(f, i)   # noqa: E731
        fx = self.fix
        crs, spd = _f(g(0)), _f(g(4))
        if crs is not None:
            fx["course"] = crs
        if spd is not None:
            fx["speed_kn"] = spd
        elif _f(g(6)) is not None:
            fx["speed_kn"] = _f(g(6)) / 1.852
        fx["t_last"] = t

    def _h_ZDA(self, talker, f, t):
        g = lambda i: self._field(f, i)   # noqa: E731
        sod = parse_utc_time(g(0))
        self._note_rx_time(sod)
        if sod is not None:
            self.fix["utc_time"] = sod
        d, m, y = _i(g(1)), _i(g(2)), _i(g(3))
        if d and m and y:
            try:
                self.fix["utc_date"] = _dt.date(y, m, d).isoformat()
            except (ValueError, OverflowError):
                pass

    # -- $PGLNS (docs/firmware/nmea.md) --------------------------------------------------
    def _h_GLNS(self, talker, f, t):
        kind = self._field(f, 0)
        handler = getattr(self, "_glns_" + kind, None) if len(kind) == 1 and kind.isalpha() else None
        if handler is not None:
            handler(f, t)       # the debug lines (Q R O U A H D P) are only counted

    def _glns_S(self, f, t):
        """$PGLNS,S,uptime,mode,cpu,isr,tracked,used,health,scenario"""
        g = lambda i: self._field(f, i)   # noqa: E731
        up = _i(g(1))
        mode = g(2)
        letter = mode[:1] or None
        health = int(g(7), 16) if _HEX_RE.match(g(7)) else None
        tracked = _i(g(5))
        prev = self.rx["S"]
        if prev is not None and up is not None and prev["uptime_s"] is not None and up + 2 < prev["uptime_s"]:
            self.rx_restarts += 1                       # the receiver's uptime went backwards: it restarted
            self.t_rx_restart = t
            self.history.note_restart(self._wall(t))
        self.rx["S"] = {
            "t": t, "uptime_s": up, "mode": _short(letter, 1),
            "mode_text": RX_MODE_TEXT.get(letter, letter),
            "acq_k": _i(mode[1:]) if letter == "A" and len(mode) > 1 else None,
            "cpu_pct": _i(g(3)), "isr_us": _i(g(4)), "tracked": tracked, "used": _i(g(6)),
            "health": health, "health_text": health_text(health), "scenario": _short(g(8)),
        }
        if tracked is not None:
            self.history.note_tracked(self._wall(t), tracked)

    def _glns_T(self, f, t):
        """$PGLNS,T,state,unc,bias,drift,holdover,pps,edges,lates,offset,rejects,src"""
        g = lambda i: self._field(f, i)   # noqa: E731
        state, pps = g(1)[:1] or None, g(6)[:1] or None
        self.rx["T"] = {
            "t": t, "state": state, "state_text": TIME_STATE_TEXT.get(state, state),
            "unc_ns": _i(g(2)), "bias_ns": _i(g(3)), "drift_ppt": _i(g(4)), "holdover_s": _i(g(5)),
            "pps": pps, "pps_text": PPS_TEXT.get(pps, pps), "edges": _i(g(7)), "lates": _i(g(8)),
            "offset_ns": _i(g(9)), "rejects": _i(g(10)), "src": _short(g(11), 4),
        }

    def _glns_K(self, f, t):
        """$PGLNS,K,ms,model,quality,pr,rr,refused,sigma_h dm,sigma_v dm,bias states,restarts,stopped,height"""
        g = lambda i: self._field(f, i)   # noqa: E731
        sh, sv = _i(g(7)), _i(g(8))
        stopped = _i(g(11))
        self.rx["K"] = {
            "t": t, "model": _i(g(2)), "quality": _i(g(3)), "n_pr": _i(g(4)), "n_rr": _i(g(5)),
            "refused": _i(g(6)),
            "sigma_h_m": None if sh is None or sh >= 65535 else sh / 10.0,
            "sigma_v_m": None if sv is None or sv >= 65535 else sv / 10.0,
            "bias_states": _i(g(9)), "restarts": _i(g(10)),
            "stopped": stopped, "stopped_text": KF_STOP_TEXT.get(stopped), "height_taken": _i(g(12)),
        }

    def _glns_C(self, f, t):
        """$PGLNS,C,first,ch,ch,ch,ch,ch: k with sign, state letter, C/N0 (-99: none), flags; '-' unused"""
        first = _i(self._field(f, 1))
        if first is None or not 0 <= first < self.MAX_CHANNELS:
            raise ValueError("channel number")
        for j, tok in enumerate(f[2:]):
            ch = first + j
            if ch >= self.MAX_CHANNELS:
                break
            m = _CHANNEL_RE.match(tok)
            if m is None:
                self._channels.pop(ch, None)
                continue
            cn0 = int(m.group(3))
            self._channels[ch] = {"ch": ch, "k": int(m.group(1)), "state": m.group(2),
                                  "cn0": None if cn0 <= -99 else cn0, "flags": m.group(4), "t": t}

    # -- output -------------------------------------------------------------------------
    def satellites(self, now=None):
        """Merged satellite list from the last complete GSV cycle of every talker (a talker whose last
        cycle is more than ``stale_after`` older than the newest one is left out: it stopped talking)."""
        newest_gsv = max((d["t"] for d in self._gsv_done.values()), default=None)
        newest_gsa = max((v[0] for v in self._used_ids.values()), default=None)
        used_all = set()
        for t_used, s in self._used_ids.values():
            if t_used >= newest_gsa - self.stale_after:
                used_all |= s
        out = {}
        for talker, done in self._gsv_done.items():
            if done["t"] < newest_gsv - self.stale_after:
                continue
            for s in done["sats"]:
                key = (s["system"], s["num"])
                d = dict(s)
                d["used"] = key in used_all
                out[key] = d
        return sorted(out.values(), key=lambda s: (s["system"], s["num"]))

    def sats_in_view(self):
        newest = max((d["t"] for d in self._gsv_done.values()), default=None)
        return sum(d["in_view"] or 0 for d in self._gsv_done.values() if d["t"] >= newest - self.stale_after)

    def rates(self, now):
        while self._rate_win and now - self._rate_win[0][0] > self.RATE_WINDOW:
            self._rate_win.popleft()
        if not self._rate_win:
            return 0.0, 0.0
        span = max(now - self._rate_win[0][0], 1.0)
        return len(self._rate_win) / span, sum(b for _, b in self._rate_win) / span

    def ttff(self):
        def rxdiff(a, b):
            if a is None or b is None:
                return None
            d = b - a
            return d + 86400 if d < -43200 else d
        return {
            "from_first_sentence_s": (None if self.t_first_fix is None or self.t_first_sentence is None
                                      else self.t_first_fix - self.t_first_sentence),
            # after a stats reset the "app start" reference becomes the reset instant, so
            # reset + receiver power-cycle re-measures TTFF
            "from_app_start_s": (None if self.t_first_fix is None
                                 else self.t_first_fix - max(self.t_app_start, self.t_stats_reset)),
            "receiver_s": rxdiff(self.rx_first_sentence, self.rx_first_fix),
        }

    def _error_stats(self):
        """error_stats over the kept fixes, recomputed only when a fix arrived or the stats were reset."""
        key = (self.sid, self.trail_total)
        if self._stats_cache is None or self._stats_cache[0] != key:
            self._stats_cache = (key, error_stats(self.fixes, self.truth))
        return self._stats_cache[1]

    def _fresh(self, d, now):
        return d is not None and now - d["t"] <= self.stale_after

    def receiver(self, now):
        """The receiver's own status from $PGLNS (None before the first one), with the ages of its parts."""
        if not any(self.rx.values()) and not self._channels:
            return None
        out = {}
        for k in ("S", "T", "K"):
            d = self.rx[k]
            if d is not None:
                d = dict(d)
                d["age_s"] = now - d.pop("t")
            out[k] = d
        chans = []
        for ch in sorted(self._channels):
            c = self._channels[ch]
            if now - c["t"] <= self.stale_after:
                c = dict(c)
                del c["t"]
                chans.append(c)
        out["channels"] = chans
        out["restarts"] = self.rx_restarts
        out["restart_age_s"] = None if self.t_rx_restart is None else now - self.t_rx_restart
        return out

    def status(self, now=None):
        """The one-line verdict for the status bar: level ok / info / idle / warn / bad, a state word, a
        detail, the ages of the last data / epoch / fix and a list of [level, text] warnings."""
        with self.lock:
            now = self.clock() if now is None else now
            age = lambda t0: None if t0 is None else now - t0     # noqa: E731
            data_age, epoch_age, fix_age = age(self.t_last_sentence), age(self.t_last_epoch), age(self.t_last_fix)
            fx = self.fix
            q, ft, nsat = fx["quality"], fx["fix_type"], fx["sats_used"]
            s_rx = self.rx["S"] if self._fresh(self.rx["S"], now) else None
            stale = self.stale_after
            if data_age is None:
                level = "bad" if now - self.t_app_start > 3 * stale else "idle"
                state, detail = "WAITING FOR DATA", self.source_status
            elif data_age > stale:
                level, state = "bad", "NO DATA"
                detail = "nothing from the receiver for %s (link: %s)" % (fmt_age(data_age), self.source_status)
            elif s_rx is not None and s_rx["mode"] in ("E", "X"):
                level = "bad"
                state = "RECEIVER FAULT" if s_rx["mode"] == "E" else "RECEIVER STOPPED"
                detail = "the receiver reports mode %s" % s_rx["mode"]
            elif epoch_age is None or epoch_age > stale:
                level, state = "warn", "NO EPOCHS"
                detail = "data arrives, but no position epochs" + (
                    " (receiver: %s)" % s_rx["mode_text"] if s_rx is not None else "")
            elif q == COAST_QUALITY:
                level, state = "info", "COASTING"
                detail = "navigation filter carrying the position without satellites (up to 30 s)"
            elif q == TIME_ONLY_QUALITY:
                level, state = "info", "TIME ONLY"
                detail = "timing at the held position from %s satellite%s" % (
                    nsat if nsat is not None else "?", "" if nsat == 1 else "s")
            elif q and q > 0 and fx["lat"] is not None:
                level, state = "ok", "FIX"
                kind = "3D" if ft == 3 else "height-aided" if ft == 2 else QUALITY_TEXT.get(q, "Q%s" % q)
                detail = "%s, %s satellite%s" % (kind, nsat if nsat is not None else "?", "" if nsat == 1 else "s")
            else:
                level, state = "idle", "NO FIX"
                if s_rx is not None and s_rx["mode"] == "A":
                    detail = "searching for satellites"
                elif s_rx is not None and s_rx["tracked"] is not None:
                    n = s_rx["tracked"]
                    detail = "tracking %d satellite%s" % (n, "" if n == 1 else "s") if n else "no satellite tracked"
                else:
                    n = sum(1 for s in self.satellites() if s["cn0"] is not None)
                    detail = "%d satellite%s with a signal" % (n, "" if n == 1 else "s")
            warnings = []
            if s_rx is not None and s_rx["health"]:
                warnings.append(["warn", "receiver HEALTH 0x%X: %s (sticky since boot)" % (
                    s_rx["health"], s_rx["health_text"])])
            if self.t_rx_restart is not None and now - self.t_rx_restart < self.RESTART_WARN_S:
                warnings.append(["warn", "receiver restarted %s ago" % fmt_age(now - self.t_rx_restart)])
            t_rx = self.rx["T"]
            if self._fresh(t_rx, now) and t_rx["state"] == "F":
                warnings.append(["warn", "receiver time: stream fault"])
            nbad = sum(1 for tb in self._bad_times if now - tb <= self.RECENT_S)
            if nbad:
                warnings.append(["info", "%d bad checksum%s in the last 10 min" % (nbad, "" if nbad == 1 else "s")])
            if self.source_connects > 1 and self.t_source_connect is not None \
                    and now - self.t_source_connect <= self.RECENT_S:
                warnings.append(["info", "link reconnected %s ago" % fmt_age(now - self.t_source_connect)])
            for err in (self.log_error, self.history.error):
                if err:
                    warnings.append(["warn", err])
            return {
                "level": level, "state": state, "detail": detail,
                "data_age_s": data_age, "epoch_age_s": epoch_age, "fix_age_s": fix_age,
                "last_fix_utc": format_utc_time(self.last_fix_utc),
                "warnings": warnings,
            }

    def status_line(self):
        st = self.status()
        ago = lambda a: "never" if a is None else "%s ago" % fmt_age(a)   # noqa: E731
        line = "%s: %s; data %s, last fix %s" % (st["state"], st["detail"], ago(st["data_age_s"]), ago(st["fix_age_s"]))
        for _, w in st["warnings"]:
            line += "; " + w
        return line

    def history_json(self, since=None):
        with self.lock:
            return {
                "boot": self.boot, "bucket_s": self.history.bucket_s,
                "keep_s": self.history.maxlen * self.history.bucket_s,
                "now": self._wall(self.clock()), "ref": "truth" if self.truth is not None else "mean",
                "cols": list(History.COLS), "rows": self.history.rows_since(since),
            }

    def snapshot(self, since=None, sid=None, raw=True):
        """The page's state.  ``since`` None: everything (the last TRAIL_SEND trail points, the altitude
        history, the raw lines).  ``since`` N with the current ``sid``: only the trail points from number
        N on (numbered from the last reset), no altitude history; ``raw`` False leaves out the raw lines."""
        with self.lock:
            now = self.clock()
            fx = dict(self.fix)
            fx.pop("hdop2", None)
            fx["quality_text"] = QUALITY_TEXT.get(fx["quality"], str(fx["quality"])) if fx["quality"] is not None else None
            fx["fix_type_text"] = FIX_TYPE_TEXT.get(fx["fix_type"], str(fx["fix_type"])) if fx["fix_type"] is not None else None
            fx["utc_time_text"] = format_utc_time(fx["utc_time"])
            fx["speed_kmh"] = None if fx["speed_kn"] is None else fx["speed_kn"] * 1.852
            fx["age_s"] = None if fx["t_last"] is None else now - fx["t_last"]
            fx.pop("t_last", None)
            fx["valid"] = bool(fx["quality"]) and fx["quality"] != TIME_ONLY_QUALITY and fx["lat"] is not None
            rate, bps = self.rates(now)
            errs = self._error_stats()
            cur_err = None
            if self.truth is not None and fx["valid"]:     # a time-only / no-fix epoch has no current error
                e, n = enu_offset(fx["lat"], fx["lon"], self.truth[0], self.truth[1])
                cur_err = {"east": e, "north": n, "horizontal": math.hypot(e, n),
                           "vertical": (None if fx["alt"] is None or len(self.truth) < 3 or self.truth[2] is None
                                        else fx["alt"] - self.truth[2])}
            total, kept = self.trail_total, len(self.fixes)
            first_idx = total - kept                        # the number of self.fixes[0]
            begin = max(first_idx, total - self.TRAIL_SEND)
            if since is not None and sid == self.sid and since <= total:
                begin = max(begin, since)
            trail = [[round(p[0], 7), round(p[1], 7), None if p[2] is None else round(p[2], 2)]
                     for p in self.fixes[begin - first_idx:]]
            sats = self.satellites()
            newest_gsv = max((d["t"] for d in self._gsv_done.values()), default=None)
            out = {
                "app": {
                    "uptime_s": now - self.t_app_start,
                    "since_reset_s": now - self.t_stats_reset,
                    "source": self.source, "source_status": self.source_status,
                    "source_connects": self.source_connects,
                    "log": self.log_path,
                    "stale_after_s": self.stale_after,
                },
                "boot": self.boot,
                "sid": self.sid,
                "status": self.status(now),
                "truth": (None if self.truth is None else
                          {"lat": self.truth[0], "lon": self.truth[1],
                           "alt": self.truth[2] if len(self.truth) > 2 else None}),
                "fix": fx,
                "current_error": cur_err,
                "counters": {
                    "sentences": self.counters["sentences"],
                    "bad_checksum": self.counters["bad_checksum"],
                    "bytes": self.counters["bytes"],
                    "non_nmea": self.counters["non_nmea"],
                    "unknown_type": self.counters["unknown_type"],
                    "malformed": self.counters["malformed"],
                    "gsv_incomplete": self.counters["gsv_incomplete"],
                    "gga_nofix": self.counters["gga_nofix"],
                    "gga_time_only": self.counters["gga_time_only"],
                    "gga_coast": self.counters["gga_coast"],
                    "rate_sps": rate, "bytes_per_s": bps,
                    "per_type": dict(self.per_type),
                },
                "ttff": self.ttff(),
                "fix_count": total,
                "errors": errs,
                "stats_window": {"n": kept, "max": self.MAX_TRAIL,
                                 "span_s": (now - self.fixes[0][3]) if kept else None},
                "receiver": self.receiver(now),
                "sats": sats,
                "sats_in_view": self.sats_in_view(),
                "sats_age_s": None if newest_gsv is None else now - newest_gsv,
                "trail": trail,
                "trail_from": begin,
                "trail_total": total,
            }
            if since is None:
                out["alt_history"] = list(self.alt_history)[-self.ALT_SEND:]
            if since is None or raw:
                out["raw"] = list(self.raw)
            return out


# --------------------------------------------------------------------------- sources

def list_serial_ports():
    from serial.tools import list_ports
    return list(list_ports.comports())


def find_receiver_port(ports=None):
    """Name of the receiver's serial port: the carrier's STM32, USB VID:PID 1209:0001.  SystemExit with a list
    of the ports there are when it is not attached or not the only one.  Does not open anything."""
    ports = list_serial_ports() if ports is None else list(ports)
    found = [p.device for p in ports if p.vid == RECEIVER_VID and p.pid == RECEIVER_PID]
    if len(found) == 1:
        return found[0]
    raise SystemExit("%s receiver port (the carrier's STM32, USB VID:PID %04X:%04X) found; pass --port.  Ports: %s" % (
        "no" if not found else "more than one", RECEIVER_VID, RECEIVER_PID,
        ", ".join("%s (%s)" % (p.device, p.description) for p in ports) or "none"))


def iter_serial(port: str, baud: int, stop: threading.Event, status=lambda s: None):
    """Yield (t_host, raw_bytes_line) from a serial port; baud/timeout fixed at open."""
    import serial
    while not stop.is_set():
        ser = None
        try:
            ser = serial.Serial(port, baud, timeout=1)     # set ONCE; never reassigned
            status("serial %s @ %d open" % (port, baud))
            while not stop.is_set():
                raw = ser.readline()
                if not raw:
                    continue
                yield time.monotonic(), raw
        except serial.SerialException as exc:
            status("serial error: %s (retrying)" % exc)
            for _ in range(20):
                if stop.is_set():
                    break
                time.sleep(0.1)
        finally:
            if ser is not None:
                try:
                    ser.close()
                except Exception:
                    pass


TCP_IDLE_S = 15  # no bytes for this long on a TCP source = a dead link (iter_tcp reconnects)
TCP_MAX_LINE = 65536  # a "line" longer than this without a newline is garbage: dropped, not buffered forever


def iter_tcp(host: str, port: int, stop: threading.Event, status=lambda s: None,
             reconnect=True):
    """Yield (t_host, raw_bytes_line) from a TCP NMEA server (reconnects while ``reconnect``)."""
    while not stop.is_set():
        sock = None
        try:
            sock = socket.create_connection((host, port), timeout=5)
            sock.settimeout(1.0)
            status("tcp %s:%d connected" % (host, port))
            buf = b""
            last_rx = time.monotonic()
            while not stop.is_set():
                try:
                    chunk = sock.recv(4096)
                except socket.timeout:
                    # a receiver talks every second: a long silence is a dead link (a sleep or network
                    # change can leave a half-open connection that never closes), so reconnect
                    if time.monotonic() - last_rx > TCP_IDLE_S:
                        status("tcp %s:%d silent for %d s, reconnecting" % (host, port, TCP_IDLE_S))
                        break
                    continue
                last_rx = time.monotonic()
                if not chunk:
                    status("tcp %s:%d closed by peer" % (host, port))
                    break
                buf += chunk
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    yield time.monotonic(), line + b"\n"
                if len(buf) > TCP_MAX_LINE:
                    buf = b""
        except OSError as exc:
            status("tcp error: %s%s" % (exc, " (retrying)" if reconnect else ""))
        finally:
            if sock is not None:
                try:
                    sock.close()
                except OSError:
                    pass
        if not reconnect:
            return
        for _ in range(20):
            if stop.is_set():
                break
            time.sleep(0.1)


_TIME_RE = re.compile(r"\$(?:GP|GL|GN|GA|GB|GQ|GI)(?:GGA|RMC|ZDA),(\d{6}(?:\.\d*)?)")


def replay_timestamp(line: str):
    """Receiver seconds-of-day carried by a GGA/RMC/ZDA line, else None."""
    m = _TIME_RE.search(line)
    return parse_utc_time(m.group(1)) if m else None


def iter_replay(path: str, speed: float, stop: threading.Event, status=lambda s: None,
                max_gap_s: float = 5.0):
    """Yield (t_host, raw_bytes_line) from a file, paced by the receiver timestamps.

    ``speed`` 1 = real time, 10 = ten times faster, 0 = no pacing.  Any host-timestamp prefix
    written by ``--log`` (text before the first '$') is stripped.
    """
    last_rx = None
    with open(path, "r", encoding="ascii", errors="replace") as fh:
        status("replaying %s x%g" % (path, speed))
        for line in fh:
            if stop.is_set():
                return
            i = line.find("$")
            if i < 0:
                continue
            sentence = line[i:].rstrip("\r\n") + "\r\n"
            rx = replay_timestamp(sentence)
            if rx is not None:
                if last_rx is not None and rx != last_rx and speed > 0:
                    dt = rx - last_rx
                    if dt < 0:
                        dt += 86400
                    dt = min(dt, max_gap_s) / speed
                    end = time.monotonic() + dt
                    while not stop.is_set():
                        rem = end - time.monotonic()
                        if rem <= 0:
                            break
                        time.sleep(min(rem, 0.05))
                last_rx = rx
            yield time.monotonic(), sentence.encode("ascii", "replace")
    status("replay finished")


# --------------------------------------------------------------------------- HTTP

PAGE_HTML = r"""<!doctype html>
<html lang="en"><head><meta charset="utf-8"><title>NMEA map</title>
<meta name="viewport" content="width=device-width,initial-scale=1,viewport-fit=cover">
<meta name="theme-color" content="#0f141a">
<link rel="icon" href="data:,">
<link rel="stylesheet" href="https://unpkg.com/leaflet@1.9.4/dist/leaflet.css" integrity="sha256-p4NxAoJBhIIN+hmNHrzRCf9tD/miZyoHS5obTRR9BMY=" crossorigin="">
<style>
:root{--bg:#0f141a;--panel:#171e26;--ink:#e6edf3;--dim:#8b98a5;--acc:#4cc2ff;--ok:#3ddc84;--info:#4cc2ff;--idle:#d8b65a;--warn:#ffb347;--bad:#ff5c5c;--coast:#2fb6c9;--time:#a98ee8;--truth:#ff4fd8;--line:#2a3441}
*{box-sizing:border-box}
html,body{margin:0;background:var(--bg);color:var(--ink);font:13px/1.35 system-ui,-apple-system,Segoe UI,Roboto,sans-serif}
body{height:100vh;display:flex;flex-direction:column}
#top{flex:none;display:flex;flex-wrap:wrap;align-items:center;gap:4px 14px;padding:6px 10px;background:#121920;border-bottom:1px solid var(--line);z-index:2000}
#st{display:flex;align-items:baseline;gap:10px;min-width:0;flex:1 1 320px}
#stState{font-size:20px;font-weight:700;letter-spacing:.03em;white-space:nowrap}
#stDetail{color:var(--ink);opacity:.9;min-width:0}
#ages{display:flex;gap:14px;color:var(--dim);white-space:nowrap;font-variant-numeric:tabular-nums}
#ages b{color:var(--ink);font-weight:600}
#warns{flex-basis:100%;display:none;gap:4px 12px;flex-wrap:wrap;font-size:12px}
#warns span{white-space:normal}
.L-ok{color:var(--ok)}.L-info{color:var(--info)}.L-idle{color:var(--idle)}.L-warn{color:var(--warn)}.L-bad{color:var(--bad)}
#top.bad{background:#2a1416}
/* An explicit row height: with an auto-sized row, Chrome resolves the map's percentage height to 0 on
   first layout (a 0x0 Leaflet map then centres at zoom 0). */
#wrap{flex:1;min-height:0;display:grid;grid-template-columns:minmax(0,1fr) 440px;grid-template-rows:minmax(0,1fr)}
#map{height:100%;min-height:0;background:#1b2430;position:relative}
#map .offline{position:absolute;inset:0;display:flex;align-items:center;justify-content:center;text-align:center;color:var(--dim);padding:20px}
#side{overflow:auto;padding:8px;border-left:1px solid var(--line)}
.panel{background:var(--panel);border:1px solid var(--line);border-radius:6px;padding:8px 10px;margin-bottom:8px}
.panel h2{margin:0 0 6px;font-size:12px;letter-spacing:.08em;text-transform:uppercase;color:var(--dim);display:flex;justify-content:space-between;align-items:center;gap:8px}
.sub{text-transform:none;letter-spacing:0;font-weight:400}
table{width:100%;border-collapse:collapse}td{padding:1px 4px;vertical-align:top}td:first-child{color:var(--dim);width:40%}
td.v{font-variant-numeric:tabular-nums;font-family:ui-monospace,Consolas,monospace;overflow-wrap:anywhere}
button{background:#22303f;color:var(--ink);border:1px solid var(--line);border-radius:4px;padding:3px 8px;cursor:pointer;font:inherit}button:hover{background:#2d3f53}
.seg button{padding:2px 7px;font-size:12px}.seg button.on{background:#35506b;border-color:#4a6a8a}
canvas{display:block;width:100%;background:#111820;border-radius:4px;touch-action:pan-y}
.leaflet-container canvas{width:auto;background:transparent;border-radius:0}
.legend{display:flex;flex-wrap:wrap;gap:2px 10px;font-size:11px;color:var(--dim);margin:3px 0 6px}
.legend i{display:inline-block;width:9px;height:9px;border-radius:2px;margin-right:4px;vertical-align:-1px}
.sum{margin:0 0 5px;font-variant-numeric:tabular-nums}
.pick{font-size:11px;color:var(--dim);min-height:2.6em;margin-top:3px;font-variant-numeric:tabular-nums}
pre{margin:0;font:11px/1.3 ui-monospace,Consolas,monospace;color:#b8c4d0;white-space:pre-wrap;word-break:break-all;max-height:170px;overflow:auto}
details summary{cursor:pointer;color:var(--dim);font-size:12px;letter-spacing:.08em;text-transform:uppercase}
.followbtn{background:#fff;color:#222;border:2px solid rgba(0,0,0,.2);border-radius:4px;padding:3px 7px;font:12px system-ui,sans-serif;cursor:pointer}
.followbtn.on{background:#3ddc84;color:#062;border-color:#2a9a5c}
.hint{position:absolute;right:6px;bottom:18px;z-index:500;font-size:11px;color:#333;background:rgba(255,255,255,.75);padding:1px 5px;border-radius:3px;pointer-events:none}
.leaflet-container{background:#1b2430}
@media(max-width:900px){
 body{height:auto;display:block}
 #top{position:sticky;top:0}
 #stState{font-size:18px}
 #wrap{display:block}
 #map{height:42vh;height:42svh}
 #side{overflow:visible;border-left:0;padding:8px 6px}
 td:first-child{width:38%}
 button{padding:6px 10px}.seg button{padding:5px 9px}
}
</style></head><body>
<header id="top">
 <div id="st"><span id="stState" class="L-idle">CONNECTING</span><span id="stDetail"></span></div>
 <div id="ages"><span>data <b id="ageData">&mdash;</b></span><span>last fix <b id="ageFix">&mdash;</b></span></div>
 <div id="warns"></div>
</header>
<div id="wrap">
 <div id="map"></div>
 <div id="side">
  <div class="panel"><h2>Receiver <span class="sub" id="rxAge"></span></h2>
   <table>
    <tr><td>Mode</td><td class="v" id="rxMode">&mdash;</td></tr>
    <tr><td>Uptime &middot; restarts seen</td><td class="v" id="rxUp">&mdash;</td></tr>
    <tr><td>CPU &middot; longest ISR</td><td class="v" id="rxCpu">&mdash;</td></tr>
    <tr><td>Health (sticky since boot)</td><td class="v" id="rxHealth">&mdash;</td></tr>
    <tr><td>Time &middot; PPS</td><td class="v" id="rxTime">&mdash;</td></tr>
    <tr><td>Navigation filter</td><td class="v" id="rxKf">&mdash;</td></tr>
    <tr><td>Channels (k state C/N0)</td><td class="v" id="rxCh">&mdash;</td></tr>
   </table></div>
  <div class="panel"><h2>History <span class="seg" id="hRange"><button data-h="6">6 h</button><button data-h="24" class="on">24 h</button><button data-h="168">7 d</button><button data-h="0">all</button></span></h2>
   <div class="sum" id="hSum">&mdash;</div>
   <canvas id="hAvail" aria-label="fix availability and satellites over time"></canvas>
   <div class="legend"><span><i style="background:#3ddc84"></i>fix</span><span><i style="background:#2fb6c9"></i>coasting</span><span><i style="background:#a98ee8"></i>time only</span><span><i style="background:#d8b65a"></i>no fix</span><span><i style="background:#4a5562"></i>no epochs</span><span><i style="background:#e6edf3;height:2px"></i>tracked</span><span><i style="background:#3ddc84;height:2px"></i>used</span><span><i style="background:#ff5c5c"></i>restart</span></div>
   <canvas id="hErr" aria-label="horizontal error over time"></canvas>
   <div class="pick" id="hPick">Tap or hover a bar for details.</div>
  </div>
  <div class="panel"><h2>Fix</h2>
   <table>
    <tr><td>Quality</td><td class="v" id="qual">&mdash;</td></tr>
    <tr><td>Lat / Lon</td><td class="v" id="latlon">&mdash;</td></tr>
    <tr><td>Altitude (MSL)</td><td class="v" id="alt">&mdash;</td></tr>
    <tr><td>Fix type / status</td><td class="v" id="ftype">&mdash;</td></tr>
    <tr><td>Sats used / in view</td><td class="v" id="sats">&mdash;</td></tr>
    <tr><td>HDOP / PDOP / VDOP</td><td class="v" id="dop">&mdash;</td></tr>
    <tr><td>Speed / course</td><td class="v" id="spd">&mdash;</td></tr>
    <tr><td>Receiver UTC</td><td class="v" id="utc">&mdash;</td></tr>
    <tr><td>Error vs truth now</td><td class="v" id="curerr">&mdash;</td></tr>
   </table></div>
  <div class="panel"><h2>C/N0 by GLONASS slot (el/az) <span class="sub" id="satAge"></span></h2><canvas id="bars"></canvas></div>
  <div class="panel"><h2>Sky plot</h2><canvas id="sky"></canvas></div>
  <div class="panel"><h2>Accuracy <button id="reset">reset stats</button></h2>
   <table>
    <tr><td>Reference</td><td class="v" id="ref">&mdash;</td></tr>
    <tr><td>Fixes</td><td class="v" id="nfix">&mdash;</td></tr>
    <tr><td>Statistics over</td><td class="v" id="win">&mdash;</td></tr>
    <tr><td>2D RMS</td><td class="v" id="rms">&mdash;</td></tr>
    <tr><td>CEP50 / CEP95</td><td class="v" id="cep">&mdash;</td></tr>
    <tr><td>Max horizontal</td><td class="v" id="hmax">&mdash;</td></tr>
    <tr><td>Vertical mean / RMS</td><td class="v" id="vert">&mdash;</td></tr>
    <tr><td>TTFF (rx clock)</td><td class="v" id="ttffrx">&mdash;</td></tr>
    <tr><td>TTFF (host: 1st sentence / app start or reset)</td><td class="v" id="ttff">&mdash;</td></tr>
   </table></div>
  <div class="panel"><h2>Altitude</h2><canvas id="spark"></canvas></div>
  <div class="panel"><h2>Link</h2>
   <table>
    <tr><td>Source</td><td class="v" id="src">&mdash;</td></tr>
    <tr><td>Status</td><td class="v" id="srcst">&mdash;</td></tr>
    <tr><td>Sentences / s &middot; bytes / s</td><td class="v" id="rate">&mdash;</td></tr>
    <tr><td>Sentences &middot; bad checksum</td><td class="v" id="cnt">&mdash;</td></tr>
    <tr><td>By type</td><td class="v" id="types">&mdash;</td></tr>
    <tr><td>Viewer up &middot; log</td><td class="v" id="log">&mdash;</td></tr>
   </table></div>
  <div class="panel"><details id="rawbox"><summary>Last sentences</summary><pre id="raw">&mdash;</pre></details></div>
 </div>
</div>
<script src="https://unpkg.com/leaflet@1.9.4/dist/leaflet.js" integrity="sha256-20nQCchB9co0qIjJZRGuk2/Z9VM+kNiyxNV1lvTlZBo=" crossorigin=""></script>
<script>
(function(){
'use strict';
var $=function(id){return document.getElementById(id)};
var D='\u2014';
function nul(v){return v===null||v===undefined||(typeof v==='number'&&isNaN(v));}
function fmt(v,d){return nul(v)?D:Number(v).toFixed(d===undefined?2:d);}
function ago(s){if(nul(s))return D;s=Math.max(0,s);if(s<10)return s.toFixed(1)+' s';if(s<120)return Math.round(s)+' s';if(s<7200)return Math.round(s/60)+' min';if(s<172800)return (s/3600).toFixed(1)+' h';return (s/86400).toFixed(1)+' d';}
function dur(s){if(nul(s))return D;s=Math.floor(s);var d=Math.floor(s/86400),h=Math.floor(s%86400/3600),m=Math.floor(s%3600/60);return d?d+' d '+h+' h '+m+' min':h?h+' h '+m+' min':m?m+' min '+(s%60)+' s':(s%60)+' s';}
function plural(n,w){return n+' '+w+(n===1?'':'s');}
function setText(id,t){var e=$(id);if(e.textContent!==t)e.textContent=t;}
// A canvas sized to its CSS width and the given CSS height at the device's pixel ratio (sharp on phones).
function fit(c,h){var dpr=window.devicePixelRatio||1,w=c.clientWidth||300,W=Math.round(w*dpr),H=Math.round(h*dpr);
  if(c.width!==W||c.height!==H){c.width=W;c.height=H;}c.style.height=h+'px';var x=c.getContext('2d');x.setTransform(dpr,0,0,dpr,0,0);x.clearRect(0,0,w,h);return {x:x,W:w,H:h};}

var POLL_MS=500,last=null,lastOkAt=0,pollTimer=null,inflight=false;
var boot=null,sid=null,total=0;

// ------------------------------------------------------------------ map
var map=null,pos=null,truthM=null,errLine=null,trailLayer=null,renderer=null,centered=false,follow=true,followBtn=null;
var MAX_DRAW=5000,drawn=[],trailPts=[];
function initMap(){
  if(typeof L==='undefined'){$('map').innerHTML='<div class="offline">Leaflet / OpenStreetMap not reachable (offline?).<br>Status, receiver, history, satellites and statistics stay live.</div>';return;}
  var touch=L.Browser.mobile;
  map=L.map('map',{zoomControl:true,preferCanvas:true,dragging:!touch}).setView([0,0],2);
  renderer=L.canvas({padding:0.2});
  // OSM's tile policy (operations.osmfoundation.org/policies/tiles): a tile request must say which site it comes from.
  // Without a Referer desktop browsers get an "Access blocked" picture for every tile -- with HTTP 200, so nothing
  // reports an error.  The page sends no referrer (Handler._send), so the tiles alone carry its origin.
  L.tileLayer('https://tile.openstreetmap.org/{z}/{x}/{y}.png',{maxZoom:19,referrerPolicy:'strict-origin-when-cross-origin',
    attribution:'&copy; <a href="https://www.openstreetmap.org/copyright">OpenStreetMap</a> contributors'}).addTo(map);
  trailLayer=L.layerGroup().addTo(map);
  var Follow=L.Control.extend({options:{position:'topleft'},onAdd:function(){var b=L.DomUtil.create('button','followbtn on');b.type='button';b.textContent='Follow';b.title='Keep the current fix in view';
    L.DomEvent.disableClickPropagation(b);L.DomEvent.on(b,'click',function(){setFollow(!follow);if(follow)recentre();});followBtn=b;return b;}});
  map.addControl(new Follow());
  // A real interaction with the map stops following; one finger on a phone scrolls the page instead.
  var c=map.getContainer();
  c.addEventListener('mousedown',function(){setFollow(false);},{passive:true});
  c.addEventListener('wheel',function(){setFollow(false);},{passive:true});
  c.addEventListener('touchstart',function(e){if(e.touches.length>1)setFollow(false);},{passive:true});
  if(touch){var h=document.createElement('div');h.className='hint';h.textContent='two fingers to move the map';c.appendChild(h);}
  window.__nmeaMap=map;  // for debugging from the browser console
}
function setFollow(on){follow=on;if(followBtn)followBtn.className='followbtn'+(on?' on':'');}
function recentre(){if(!map||!last||!last.fix.valid)return;map.setView([last.fix.lat,last.fix.lon],Math.max(map.getZoom(),17),{animate:false});}
function clearTrail(){if(trailLayer)trailLayer.clearLayers();drawn=[];trailPts=[];}
function addTrail(s){
  if(s.sid!==sid||s.boot!==boot||s.trail_total<total){clearTrail();total=0;}
  sid=s.sid;
  var pts=s.trail||[],from=s.trail_from||0;
  for(var i=0;i<pts.length;i++){
    if(from+i<total)continue;
    var p=pts[i];trailPts.push(p);if(trailPts.length>MAX_DRAW)trailPts.shift();
    if(trailLayer){var m=L.circleMarker([p[0],p[1]],{renderer:renderer,radius:2,color:'#4cc2ff',weight:1,fillOpacity:.6,interactive:false});trailLayer.addLayer(m);drawn.push(m);
      if(drawn.length>MAX_DRAW)trailLayer.removeLayer(drawn.shift());}
  }
  total=s.trail_total;
}
function updMap(s){
  if(!map)return;
  var f=s.fix;
  if(s.truth&&!truthM){truthM=L.circleMarker([s.truth.lat,s.truth.lon],{radius:7,color:'#ff4fd8',weight:2,fillOpacity:.3}).addTo(map).bindTooltip('TRUTH');}
  if(!f.valid||nul(f.lat))return;
  var ll=[f.lat,f.lon];
  if(!pos){pos=L.circleMarker(ll,{radius:6,color:'#fff',weight:2,fillColor:'#3ddc84',fillOpacity:1}).addTo(map);}else pos.setLatLng(ll);
  if(s.truth){var tl=[s.truth.lat,s.truth.lon];if(!errLine)errLine=L.polyline([tl,ll],{color:'#ff4fd8',weight:2,dashArray:'4 4'}).addTo(map);else errLine.setLatLngs([tl,ll]);}
  // Centre once the container has a real size: fitBounds on a 0x0 map resolves to zoom 0 (world view) and
  // Leaflet keeps it.  Then, while following, pan only when the fix leaves the middle of the view.
  if(!centered){map.invalidateSize({animate:false});var sz=map.getSize();
    if(sz.x>0&&sz.y>0){centered=true;
      if(truthM)map.fitBounds(L.latLngBounds([ll,[s.truth.lat,s.truth.lon]]).pad(0.5),{maxZoom:19,animate:false});
      else map.setView(ll,18,{animate:false});}}
  else if(follow){if(map.getZoom()<10)map.setView(ll,18,{animate:false});else if(!map.getBounds().pad(-0.2).contains(ll))map.panTo(ll,{animate:false});}
}

// ------------------------------------------------------------------ satellites
function drawBars(s){
  var c=fit($('bars'),150),x=c.x,W=c.W,H=c.H,sats=s.sats||[],stale=!nul(s.sats_age_s)&&s.sats_age_s>s.app.stale_after_s;
  var list=sats.filter(function(v){return v.system==='GLONASS'}).concat(sats.filter(function(v){return v.system!=='GLONASS'}));
  x.font='12px system-ui,sans-serif';
  if(!list.length){x.fillStyle='#8b98a5';x.fillText('no satellites in GSV yet',10,H/2);return;}
  var pad=6,bot=30,top=16,n=list.length,bw=Math.min(44,(W-2*pad)/n),x0=(W-bw*n)/2,y;
  x.strokeStyle='#2a3441';x.lineWidth=1;
  for(var v=10;v<=50;v+=10){y=top+(H-top-bot)*(1-v/55);x.beginPath();x.moveTo(pad,y);x.lineTo(W-pad,y);x.stroke();x.fillStyle='#55626f';x.font='9px system-ui,sans-serif';x.fillText(v,pad,y-1);}
  x.globalAlpha=stale?0.4:1;
  list.forEach(function(sv,i){var xx=x0+i*bw,cn=sv.cn0===null?0:sv.cn0,h=(H-top-bot)*Math.min(cn,55)/55,yy=H-bot-h;
    x.fillStyle=sv.used?'#3ddc84':(cn?'#4cc2ff':'#3a4653');x.fillRect(xx+3,yy,bw-6,h);
    x.textAlign='center';x.fillStyle='#e6edf3';x.font='11px system-ui,sans-serif';x.fillText(sv.label,xx+bw/2,H-bot+12);
    x.fillStyle='#8b98a5';x.font='9px system-ui,sans-serif';x.fillText((sv.el===null?D:sv.el+'\u00b0')+'/'+(sv.az===null?D:sv.az+'\u00b0'),xx+bw/2,H-bot+23);
    if(cn){x.fillStyle='#e6edf3';x.font='10px system-ui,sans-serif';x.fillText(cn,xx+bw/2,yy-2);}x.textAlign='left';});
  x.globalAlpha=1;
}
function drawSky(s){
  var el=$('sky'),w=el.clientWidth||300,c=fit(el,Math.min(260,Math.max(180,w*0.62))),x=c.x,W=c.W,H=c.H,cx=W/2,cy=H/2,R=Math.min(W,H)/2-16,sats=s.sats||[];
  x.globalAlpha=(!nul(s.sats_age_s)&&s.sats_age_s>s.app.stale_after_s)?0.4:1;
  x.strokeStyle='#2a3441';x.fillStyle='#55626f';x.font='10px system-ui,sans-serif';x.textAlign='center';
  [0,30,60].forEach(function(e){var r=R*(90-e)/90;x.beginPath();x.arc(cx,cy,r,0,2*Math.PI);x.stroke();x.fillText(e+'\u00b0',cx+r-10,cy-3);});
  x.beginPath();x.moveTo(cx-R,cy);x.lineTo(cx+R,cy);x.moveTo(cx,cy-R);x.lineTo(cx,cy+R);x.stroke();
  x.fillStyle='#8b98a5';x.fillText('N',cx,cy-R-4);x.fillText('S',cx,cy+R+12);x.fillText('E',cx+R+8,cy+4);x.fillText('W',cx-R-8,cy+4);
  var nopos=0;
  sats.forEach(function(sv){if(sv.el===null||sv.az===null){nopos++;return;}var r=R*(90-sv.el)/90,a=sv.az*Math.PI/180,px=cx+r*Math.sin(a),py=cy-r*Math.cos(a);
    x.beginPath();x.arc(px,py,6,0,2*Math.PI);x.fillStyle=sv.used?'#3ddc84':'#4cc2ff';x.fill();
    x.fillStyle='#e6edf3';x.font='10px system-ui,sans-serif';x.fillText(sv.label,px,py-9);});
  x.textAlign='left';x.fillStyle='#8b98a5';if(nopos)x.fillText(plural(nopos,'satellite')+' without a position yet',6,H-6);
  x.globalAlpha=1;
}
function drawSpark(){
  var c=fit($('spark'),80),x=c.x,W=c.W,H=c.H,h=[];
  for(var i=Math.max(0,trailPts.length-600);i<trailPts.length;i++)if(!nul(trailPts[i][2]))h.push(trailPts[i][2]);
  x.font='12px system-ui,sans-serif';
  if(h.length<2){x.fillStyle='#8b98a5';x.fillText('no altitude history yet',10,H/2);return;}
  var mn=Math.min.apply(null,h),mx=Math.max.apply(null,h);if(mx-mn<1){mx+=0.5;mn-=0.5;}
  x.strokeStyle='#4cc2ff';x.lineWidth=1.5;x.beginPath();
  h.forEach(function(v,i){var px=4+(W-8)*i/(h.length-1),py=H-10-(H-20)*(v-mn)/(mx-mn);if(i)x.lineTo(px,py);else x.moveTo(px,py);});x.stroke();
  x.fillStyle='#8b98a5';x.font='10px system-ui,sans-serif';x.fillText(mx.toFixed(1)+' m',4,10);x.fillText(mn.toFixed(1)+' m',4,H-1);
  x.textAlign='right';x.fillText(h[h.length-1].toFixed(1)+' m (last '+h.length+' fixes)',W-4,10);x.textAlign='left';
}

// ------------------------------------------------------------------ status bar + receiver
function renderStatus(st,extraAge){
  var lvl=st.level,state=st.state,detail=st.detail;
  setText('stState',state);$('stState').className='L-'+lvl;setText('stDetail',detail||'');
  $('top').className=lvl==='bad'?'bad':'';
  setText('ageData',nul(st.data_age_s)?'never':ago(st.data_age_s+extraAge)+' ago');
  setText('ageFix',nul(st.fix_age_s)?'none yet':ago(st.fix_age_s+extraAge)+' ago'+(st.last_fix_utc?' ('+st.last_fix_utc.slice(0,8)+' UTC)':''));
  var w=$('warns');w.textContent='';
  (st.warnings||[]).forEach(function(x){var sp=document.createElement('span');sp.className='L-'+x[0];sp.textContent='\u25b2 '+x[1];w.appendChild(sp);});
  w.style.display=(st.warnings&&st.warnings.length)?'flex':'none';
  document.title=state+' \u00b7 NMEA map';
}
function renderReceiver(rx){
  if(!rx){['rxMode','rxUp','rxCpu','rxHealth','rxTime','rxKf','rxCh'].forEach(function(id){setText(id,D);});setText('rxMode','no $PGLNS status lines (standard NMEA only)');setText('rxAge','');return;}
  var S=rx.S,T=rx.T,K=rx.K;
  if(S){setText('rxMode',(S.mode_text||D)+(S.acq_k!==null?' (k '+(S.acq_k>0?'+':'')+S.acq_k+')':'')+' \u00b7 '+(nul(S.tracked)?D:S.tracked)+' tracked / '+(nul(S.used)?D:S.used)+' used');
    setText('rxUp',dur(S.uptime_s)+' \u00b7 '+rx.restarts+(rx.restarts?' (last '+ago(rx.restart_age_s)+' ago)':''));
    setText('rxCpu',(nul(S.cpu_pct)?D:S.cpu_pct+' %')+' \u00b7 '+(nul(S.isr_us)?D:S.isr_us+' \u00b5s'));
    setText('rxHealth',S.health===null?D:(S.health?'0x'+S.health.toString(16).toUpperCase()+': ':'')+S.health_text);
    $('rxHealth').className='v'+(S.health?' L-warn':'');
    setText('rxAge',S.age_s>5?'S line '+ago(S.age_s)+' old':'');}
  else{setText('rxMode',D);setText('rxUp',D);setText('rxCpu',D);setText('rxHealth',D);}
  if(T){setText('rxTime',(T.state_text||D)+(nul(T.unc_ns)?'':' \u00b1'+T.unc_ns+' ns')+(T.holdover_s?' \u00b7 holdover '+T.holdover_s+' s':'')+' \u00b7 PPS '+(T.pps_text||D)+(nul(T.edges)?'':' ('+T.edges+' edges)')+(T.src&&T.src!=='-'?' \u00b7 src '+T.src:''));}
  else setText('rxTime',D);
  if(K){setText('rxKf','Q'+(nul(K.quality)?'?':K.quality)+' \u00b7 '+(nul(K.n_pr)?D:K.n_pr)+' PR + '+(nul(K.n_rr)?D:K.n_rr)+' RR'+(K.refused?' ('+K.refused+' refused)':'')+' \u00b7 \u03c3h '+(nul(K.sigma_h_m)?D:fmt(K.sigma_h_m,1)+' m')+' \u03c3v '+(nul(K.sigma_v_m)?D:fmt(K.sigma_v_m,1)+' m')+(nul(K.restarts)?'':' \u00b7 '+K.restarts+' restarts')+(K.stopped_text?' \u00b7 stopped: '+K.stopped_text:''));}
  else setText('rxKf',D);
  var ch=rx.channels||[];
  setText('rxCh',ch.length?ch.map(function(c){return (c.k>0?'+':'')+c.k+' '+c.state+(c.cn0===null?' \u2013':' '+c.cn0)+(c.flags?' '+c.flags:'');}).join(' \u00b7 '):'none in use');
}

// ------------------------------------------------------------------ the poll
function render(s){
  var f=s.fix,e=s.errors,c=s.counters;
  if(boot&&s.boot!==boot){loadHist(true);}
  addTrail(s);boot=s.boot;
  renderStatus(s.status,0);renderReceiver(s.receiver);
  var q=f.quality;
  setText('qual',q===null?'no data':('Q'+q+' '+f.quality_text)+(f.fix_type_text?' \u00b7 '+(f.fix_type===2?'2D (height-aided)':f.fix_type_text):'')+(f.age_s!==null&&f.age_s>s.app.stale_after_s?' \u00b7 '+ago(f.age_s)+' old':''));
  $('qual').className='v '+(q===0||q===null?'L-idle':q===7||q===6?'L-info':'L-ok');
  setText('latlon',f.lat===null?D:fmt(f.lat,7)+', '+fmt(f.lon,7)+(f.valid?'':' (last fix)'));
  setText('alt',f.alt===null?D:fmt(f.alt,1)+' m'+(f.geoid_sep!==null?' (geoid sep '+fmt(f.geoid_sep,1)+' m)':''));
  setText('ftype',(f.fix_type_text||D)+' / RMC '+(f.status||D)+(f.mode?' mode '+f.mode:''));
  setText('sats',(f.sats_used===null?D:f.sats_used)+' / '+s.sats_in_view);
  setText('dop',fmt(f.hdop,1)+' / '+fmt(f.pdop,1)+' / '+fmt(f.vdop,1));
  setText('spd',(f.speed_kn===null?D:fmt(f.speed_kn,2)+' kn ('+fmt(f.speed_kmh,1)+' km/h)')+' / '+(f.course===null?D:fmt(f.course,1)+'\u00b0'));
  setText('utc',(f.utc_date||D)+' '+(f.utc_time_text||D)+(f.talker?' ['+f.talker+']':''));
  var ce=s.current_error;setText('curerr',!ce?(s.truth?D+' (no fix now)':'no --truth'):fmt(ce.horizontal,2)+' m (E '+fmt(ce.east,1)+', N '+fmt(ce.north,1)+')'+(ce.vertical!==null?', V '+fmt(ce.vertical,1)+' m':''));
  var r=e.reference;setText('ref',r?((r.is_truth?'TRUTH ':'mean ')+fmt(r.lat,7)+', '+fmt(r.lon,7)+(r.alt!==null?', '+fmt(r.alt,1)+' m':'')):D);
  setText('nfix',s.fix_count+' in '+dur(s.app.since_reset_s)+(c.gga_coast?' ('+c.gga_coast+' coasting)':'')+(c.gga_time_only?' \u00b7 '+c.gga_time_only+' time-only epochs':''));
  var sw=s.stats_window;setText('win',sw.n?(sw.n<s.fix_count?'the last ':'all ')+sw.n+' fixes ('+ago(sw.span_s)+')':D);
  setText('rms',fmt(e.horizontal.rms)+' m');
  setText('cep',fmt(e.horizontal.cep50)+' / '+fmt(e.horizontal.cep95)+' m');
  setText('hmax',fmt(e.horizontal.max)+' m');
  setText('vert',fmt(e.vertical.mean)+' / '+fmt(e.vertical.rms)+' m');
  setText('ttffrx',s.ttff.receiver_s===null?D:fmt(s.ttff.receiver_s,1)+' s');
  setText('ttff',(s.ttff.from_first_sentence_s===null?D:fmt(s.ttff.from_first_sentence_s,1)+' s')+' / '+(s.ttff.from_app_start_s===null?D:fmt(s.ttff.from_app_start_s,1)+' s'));
  setText('src',s.app.source||D);
  setText('srcst',(s.app.source_status||D)+(s.app.source_connects>1?' \u00b7 '+(s.app.source_connects-1)+' reconnects':''));
  setText('rate',fmt(c.rate_sps,1)+' /s \u00b7 '+fmt(c.bytes_per_s,0)+' B/s');
  setText('cnt',c.sentences+' \u00b7 '+c.bad_checksum+(c.gsv_incomplete?' \u00b7 GSV incomplete '+c.gsv_incomplete:'')+(c.malformed?' \u00b7 malformed '+c.malformed:''));
  setText('types',Object.keys(c.per_type).sort().map(function(k){return k+':'+c.per_type[k]}).join(' ')||D);
  setText('log',dur(s.app.uptime_s)+' \u00b7 '+(s.app.log||'no log'));
  setText('satAge',!nul(s.sats_age_s)&&s.sats_age_s>s.app.stale_after_s?'GSV '+ago(s.sats_age_s)+' old':'');
  drawBars(s);drawSky(s);drawSpark();
  if(s.raw)setText('raw',s.raw.length?s.raw.join('\n'):D);
  updMap(s);
}
function unreachable(){
  var away=(Date.now()-lastOkAt)/1000;
  if(last)renderStatus(last.status,away);
  setText('stState','VIEWER UNREACHABLE');$('stState').className='L-bad';$('top').className='bad';
  setText('stDetail',lastOkAt?'no answer from the viewer for '+ago(away)+'; the receiver state below is from then':'no answer from the viewer yet');
  document.title='UNREACHABLE \u00b7 NMEA map';
}
function poll(){
  if(inflight)return;
  if(document.hidden){pollTimer=setTimeout(poll,2000);return;}
  inflight=true;
  var ctl=window.AbortController?new AbortController():null,to=setTimeout(function(){if(ctl)ctl.abort();},8000);
  var url='/state?since='+total+'&sid='+(sid||'')+'&raw='+($('rawbox').open?1:0);
  fetch(url,{cache:'no-store',signal:ctl?ctl.signal:undefined}).then(function(r){if(!r.ok)throw new Error(r.status);return r.json();})
   .then(function(s){last=s;lastOkAt=Date.now();render(s);})
   .catch(function(){if(!lastOkAt||Date.now()-lastOkAt>3000)unreachable();})   // one lost poll is not an outage
   .then(function(){clearTimeout(to);inflight=false;clearTimeout(pollTimer);pollTimer=setTimeout(poll,POLL_MS);});
}
document.addEventListener('visibilitychange',function(){if(!document.hidden){clearTimeout(pollTimer);poll();loadHist(false);}});
$('reset').onclick=function(){if(!confirm('Reset the accuracy statistics, the trail and the counters? (The history stays.)'))return;
  fetch('/reset-stats',{method:'POST'}).then(function(){clearTrail();total=0;});};

// ------------------------------------------------------------------ history
var H={rows:{},keys:[],bucket:300,now:0,ref:'truth',hours:24,boot:null,cols:null,since:0,loading:false,colsDrawn:[]};
var CI={};
function loadHist(full){
  if(H.loading)return;H.loading=true;
  var since=full?0:H.since;
  fetch('/history'+(since?'?since='+since:''),{cache:'no-store'}).then(function(r){if(!r.ok)throw new Error(r.status);return r.json();}).then(function(h){
    if(full||h.boot!==H.boot){H.rows={};}
    H.boot=h.boot;H.bucket=h.bucket_s;H.now=h.now;H.ref=h.ref;H.cols=h.cols;h.cols.forEach(function(c,i){CI[c]=i;});
    h.rows.forEach(function(r){H.rows[r[0]]=r;});
    H.keys=Object.keys(H.rows).map(Number).sort(function(a,b){return a-b;});
    var cut=h.now-h.keep_s;while(H.keys.length&&H.keys[0]<cut){delete H.rows[H.keys.shift()];}
    H.since=H.keys.length?H.keys[H.keys.length-1]:0;
    drawHist();
  }).catch(function(){}).then(function(){H.loading=false;});
}
function histRange(){var end=H.now,start;
  if(H.hours)start=end-H.hours*3600;else start=H.keys.length?H.keys[0]:end-3600;
  if(end-start<H.bucket)start=end-H.bucket;return [start,end];}
function aggregate(W){
  // columns of a whole number of buckets, aligned to bucket starts: a column never holds part of a bucket
  var rg=histRange(),end=rg[1],b=H.bucket,k=Math.max(1,Math.ceil((end-rg[0])/b/Math.max(1,Math.floor(W/3)))),cs=k*b;
  var start=Math.floor(rg[0]/cs)*cs,ncol=Math.max(1,Math.ceil((end-start)/cs)),cols=[];
  end=start+ncol*cs;var now=H.now;
  for(var i=0;i<ncol;i++)cols.push({t0:start+i*cs,t1:start+(i+1)*cs,fix:0,coast:0,time:0,nofix:0,sent:0,alive:0,trk:0,trkw:0,used:0,usedw:0,cn0:0,cn0w:0,e50:[],e95:null,errn:0,rst:0,rows:0});
  var rate=1,tot={fix:0,coast:0,time:0,nofix:0,sent:0,alive:0,rst:0,e50:[]},first=null;
  H.keys.forEach(function(t){var r=H.rows[t],ep=r[CI.fix]+r[CI.coast]+r[CI.time]+r[CI.nofix];if(ep/b>rate)rate=Math.round(ep/b);});
  H.keys.forEach(function(t){
    if(t+b<=start||t>=end)return;var r=H.rows[t],ci=Math.min(ncol-1,Math.max(0,Math.floor((t-start)/cs))),c=cols[ci];
    if(first===null)first=t;
    ['fix','coast','time','nofix','sent','alive'].forEach(function(k){c[k]+=r[CI[k]];tot[k]+=r[CI[k]];});
    c.rows++;c.rst+=r[CI.restarts];tot.rst+=r[CI.restarts];
    var ep=r[CI.fix]+r[CI.coast]+r[CI.time]+r[CI.nofix];
    if(r[CI.trk]!==null){c.trk+=r[CI.trk];c.trkw++;}
    if(r[CI.used]!==null){c.used+=r[CI.used]*ep;c.usedw+=ep;}
    if(r[CI.cn0]!==null){c.cn0+=r[CI.cn0];c.cn0w++;}
    if(r[CI.err50]!==null){c.e50.push(r[CI.err50]);tot.e50.push(r[CI.err50]);c.e95=Math.max(c.e95||0,r[CI.err95]);c.errn+=r[CI.errn];}
  });
  // the expected epochs: a full rate over the part of the range the viewer was running (from its first row)
  var from=first===null?now:Math.max(start,first);
  cols.forEach(function(c){var a=Math.max(c.t0,from),bb=Math.min(c.t1,now);c.expect=Math.max(0,bb-a)*rate;});
  tot.expect=Math.max(0,now-from)*rate;
  return {cols:cols,start:start,end:end,cs:cs,tot:tot,rate:rate};
}
function median(a){if(!a.length)return null;var s=a.slice().sort(function(x,y){return x-y;}),m=s.length>>1;return s.length%2?s[m]:(s[m-1]+s[m])/2;}
function pct(n,d){return d>0?Math.round(100*n/d)+'\u00a0%':D;}
function tlabel(t,long){var d=new Date(t*1000),hh=('0'+d.getHours()).slice(-2)+':'+('0'+d.getMinutes()).slice(-2);
  return long?['Sun','Mon','Tue','Wed','Thu','Fri','Sat'][d.getDay()]+' '+hh:hh;}
function drawHist(){
  var ca=fit($('hAvail'),118),x=ca.x,W=ca.W,Hh=ca.H,ag=aggregate(W),cols=ag.cols,n=cols.length,cw=W/n;
  H.colsDrawn=cols;H.agg=ag;
  var top=4,band=62,gap=6,sb=28,axis=Hh-14;   // availability band, then satellites band, then the time axis
  x.font='10px system-ui,sans-serif';
  var maxTrk=4;cols.forEach(function(c){if(c.trkw)maxTrk=Math.max(maxTrk,Math.ceil(c.trk/c.trkw));if(c.usedw)maxTrk=Math.max(maxTrk,Math.ceil(c.used/c.usedw));});
  // each column, bottom up: fix, coasting, time only, no fix, then grey for the seconds that had data but no
  // epoch (the receiver up, no sample stream); what is left up to the top is time with no data at all
  cols.forEach(function(c,i){var x0=i*cw,w=Math.max(1,cw-(cw>3?1:0)),yb=top+band,ep=c.fix+c.coast+c.time+c.nofix,ex=Math.max(c.expect,ep,c.alive*ag.rate);
    if(ex<=0)return;
    [['fix','#3ddc84'],['coast','#2fb6c9'],['time','#a98ee8'],['nofix','#d8b65a']].forEach(function(p){var h=band*c[p[0]]/ex;if(h>0){x.fillStyle=p[1];x.fillRect(x0,yb-h,w,h);yb-=h;}});
    var noep=Math.max(0,c.alive*ag.rate-ep);if(noep>0){var h=band*noep/ex;x.fillStyle='#4a5562';x.fillRect(x0,yb-h,w,h);}
    if(c.rst){x.fillStyle='#ff5c5c';x.fillRect(x0,top,Math.max(2,w),3);}
  });
  // satellites band
  var sy0=top+band+gap,sy1=sy0+sb;x.strokeStyle='#2a3441';x.beginPath();x.moveTo(0,sy1+0.5);x.lineTo(W,sy1+0.5);x.stroke();
  function line(key,wkey,color,mul){x.strokeStyle=color;x.lineWidth=1.5;x.beginPath();var on=false;
    cols.forEach(function(c,i){if(!c[wkey]){on=false;return;}var v=c[key]/c[wkey],px=(i+0.5)*cw,py=sy1-sb*Math.min(1,v/maxTrk);if(on)x.lineTo(px,py);else x.moveTo(px,py);on=true;});x.stroke();}
  line('trk','trkw','#e6edf3');line('used','usedw','#3ddc84');
  x.fillStyle='#8b98a5';x.textAlign='right';x.fillText(maxTrk+' sats',W-2,sy0+8);x.textAlign='left';
  // time axis
  var span=ag.end-ag.start,steps=[1800,3600,7200,4*3600,6*3600,12*3600,86400,2*86400,7*86400],step=steps[steps.length-1];
  for(var k=0;k<steps.length;k++){if(span/steps[k]<=W/60){step=steps[k];break;}}
  var tz=new Date().getTimezoneOffset()*60;x.fillStyle='#8b98a5';x.strokeStyle='#26303b';
  for(var t=Math.ceil((ag.start-tz)/step)*step+tz;t<ag.end;t+=step){var px=(t-ag.start)/span*W;x.beginPath();x.moveTo(px+0.5,top);x.lineTo(px+0.5,sy1);x.stroke();
    var tl=tlabel(t,step>=86400||span>2*86400),hw=x.measureText(tl).width/2+2;if(px>hw&&px<W-hw){x.textAlign='center';x.fillText(tl,px,axis+11);}}
  x.textAlign='left';
  // error band
  var ce=fit($('hErr'),78),y=ce.x,EW=ce.W,EH=ce.H,vals=[];cols.forEach(function(c){if(c.e50.length){vals.push(median(c.e50));vals.push(c.e95);}});
  y.font='10px system-ui,sans-serif';
  if(!vals.length){y.fillStyle='#8b98a5';y.fillText('no fixes in this range: no horizontal error to show',8,EH/2+4);}
  else{var lo=Math.max(0.1,Math.min.apply(null,vals)),hi=Math.max.apply(null,vals),l0=Math.floor(Math.log10(lo)),l1=Math.max(l0+1,Math.ceil(Math.log10(hi))),et=6,eb=EH-6;
    var ey=function(v){return eb-(eb-et)*(Math.log10(Math.max(v,Math.pow(10,l0)))-l0)/(l1-l0);};
    y.strokeStyle='#26303b';for(var d=l0;d<=l1;d++){var py=ey(Math.pow(10,d));y.beginPath();y.moveTo(0,py+0.5);y.lineTo(EW,py+0.5);y.stroke();}
    cols.forEach(function(c,i){if(!c.e50.length)return;var px=i*cw,w=Math.max(1,cw-(cw>3?1:0)),m=median(c.e50);
      y.fillStyle='rgba(76,194,255,.28)';y.fillRect(px,ey(c.e95),w,Math.max(1,ey(m)-ey(c.e95)));y.fillStyle='#4cc2ff';y.fillRect(px,ey(m)-1,w,2);});
    for(d=l0;d<=l1;d++){var lab=Math.pow(10,d),txt=lab>=1000?(lab/1000)+' km':lab+' m',ly=ey(lab);ly=ly<14?ly+11:ly-2;   // the labels on top
      y.fillStyle='rgba(17,24,32,.8)';y.fillRect(0,ly-9,y.measureText(txt).width+5,11);y.fillStyle='#8b98a5';y.fillText(txt,2,ly);}
    y.fillStyle='#8b98a5';y.textAlign='right';y.fillText('horizontal error vs '+(H.ref==='truth'?'truth':'mean')+': median, to 95 %',EW-2,10);y.textAlign='left';}
  // the summary over the range
  var tt=ag.tot,sh=shares(tt,tt.expect);
  setText('hSum',sh.any?('fix '+sh.fix+' \u00b7 coasting '+sh.coast+' \u00b7 time only '+sh.time+' \u00b7 no fix '+sh.nofix+(sh.noepRaw?' \u00b7 no epochs '+sh.noep:'')+' \u00b7 no data '+sh.nodata+' \u00b7 '+plural(tt.rst,'restart')+(tt.e50.length?' \u00b7 median error '+fmt(median(tt.e50),1)+' m':'')):'no history yet: it fills one '+Math.round(H.bucket/60)+'-minute bucket at a time');
}
// shares of the expected epochs: by outcome, data without epochs, and no data at all
function shares(c,expect){var ep=c.fix+c.coast+c.time+c.nofix,live=Math.max(ep,c.alive*H.agg.rate),ex=Math.max(expect,live),noep=Math.max(0,live-ep);
  return {any:ep>0||c.sent>0,fix:pct(c.fix,ex),coast:pct(c.coast,ex),time:pct(c.time,ex),nofix:pct(c.nofix,ex),noep:pct(noep,ex),noepRaw:noep>=1,nodata:pct(Math.max(0,ex-live),ex)};}
function pick(ev){
  var el=ev.currentTarget,r=el.getBoundingClientRect(),cols=H.colsDrawn;if(!cols.length)return;
  var i=Math.min(cols.length-1,Math.max(0,Math.floor((ev.clientX-r.left)/r.width*cols.length))),c=cols[i],sh=shares(c,c.expect);
  var t=tlabel(c.t0,true)+'\u2013'+tlabel(Math.min(c.t1,H.now),false);
  if(!c.rows){setText('hPick',t+': no data');return;}
  setText('hPick',t+': fix '+sh.fix+', coasting '+sh.coast+', time only '+sh.time+', no fix '+sh.nofix+(sh.noepRaw?', no epochs '+sh.noep:'')+', no data '+sh.nodata+
    ' \u00b7 tracked '+(c.trkw?fmt(c.trk/c.trkw,1):D)+', used '+(c.usedw?fmt(c.used/c.usedw,1):D)+', best C/N0 '+(c.cn0w?fmt(c.cn0/c.cn0w,0)+' dB-Hz':D)+
    (c.e50.length?' \u00b7 error median '+fmt(median(c.e50),1)+' m, 95 % '+fmt(c.e95,1)+' m':'')+(c.rst?' \u00b7 '+plural(c.rst,'restart'):''));
}
['hAvail','hErr'].forEach(function(id){$(id).addEventListener('mousemove',pick);$(id).addEventListener('click',pick);});
Array.prototype.forEach.call($('hRange').querySelectorAll('button'),function(b){b.onclick=function(){H.hours=Number(b.getAttribute('data-h'));
  Array.prototype.forEach.call($('hRange').querySelectorAll('button'),function(o){o.className=o===b?'on':'';});drawHist();};});
var rz=null;window.addEventListener('resize',function(){clearTimeout(rz);rz=setTimeout(function(){drawHist();if(last){drawBars(last);drawSky(last);drawSpark();}},150);});

initMap();poll();loadHist(true);setInterval(function(){if(!document.hidden)loadHist(false);},30000);
})();
</script></body></html>
"""

# Content-Security-Policy of the page: its own inline script, Leaflet from unpkg, OSM tiles, fetches to itself.
PAGE_CSP = ("default-src 'none'; script-src 'unsafe-inline' https://unpkg.com; "
            "style-src 'unsafe-inline' https://unpkg.com; img-src data: https://unpkg.com https://tile.openstreetmap.org "
            "https://*.tile.openstreetmap.org; connect-src 'self'; base-uri 'none'; form-action 'none'; "
            "frame-ancestors 'none'")

# Host names that cannot be an attacker's public DNS name (DNS-rebinding guard; see host_allowed).
_PRIVATE_SUFFIXES = (".localhost", ".local", ".lan", ".home.arpa", ".internal", ".ts.net")


def host_allowed(host_header, extra=()):
    """True if a request's Host header names this viewer in a way a web page elsewhere cannot fake with
    DNS rebinding: an IP literal, localhost, a single-label name (a MagicDNS short name, /etc/hosts),
    a private-use suffix, or a name given with --allow-host ('*' allows everything)."""
    if "*" in extra:
        return True
    if not host_header:
        return True                     # HTTP/1.0 without Host: not a browser
    h = host_header.strip().lower()
    if h.startswith("["):              # [IPv6]:port
        return "]" in h
    if h.count(":") == 1:
        h = h.rsplit(":", 1)[0]
    h = h.rstrip(".")
    if h in extra:
        return True
    try:
        ipaddress.ip_address(h)
        return True
    except ValueError:
        pass
    return h == "localhost" or "." not in h or h.endswith(_PRIVATE_SUFFIXES)


def _json_bytes(obj):
    try:
        return json.dumps(obj, separators=(",", ":"), allow_nan=False).encode("utf-8")
    except ValueError:                 # a non-finite float slipped through: null, never invalid JSON
        def clean(o):
            if isinstance(o, float) and not math.isfinite(o):
                return None
            if isinstance(o, dict):
                return {k: clean(v) for k, v in o.items()}
            if isinstance(o, (list, tuple)):
                return [clean(v) for v in o]
            return o
        return json.dumps(clean(obj), separators=(",", ":")).encode("utf-8")


def _qint(q, name):
    try:
        v = int(q[name][0])
        return v if v >= 0 else None
    except (KeyError, IndexError, ValueError):
        return None


class _Handler(BaseHTTPRequestHandler):
    server_version = "nmea_map/2.0"
    protocol_version = "HTTP/1.1"   # keep-alive: one TCP connection for the page's polls (Tailscale latency)
    timeout = 30                    # an idle or stalled client cannot hold a handler thread for ever

    def log_message(self, *args):   # quiet
        pass

    def _send(self, code, body, ctype, extra=()):
        data = body if isinstance(body, bytes) else body.encode("utf-8")
        gz = len(data) > 1024 and "gzip" in (self.headers.get("Accept-Encoding") or "")
        if gz:
            data = gzip.compress(data, 5)
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Referrer-Policy", "no-referrer")  # the map tiles override it (initMap): OSM needs one
        self.send_header("Vary", "Accept-Encoding")
        if gz:
            self.send_header("Content-Encoding", "gzip")
        for k, v in extra:
            self.send_header(k, v)
        self.end_headers()
        if self.command != "HEAD":
            self.wfile.write(data)

    def _guard(self):
        """False (and a 403 sent) for a Host header a DNS-rebinding page could produce."""
        if host_allowed(self.headers.get("Host"), self.server.allowed_hosts):
            return True
        self._send(403, "Host not allowed. Open the viewer by its IP address, or start it with "
                        "--allow-host NAME.\n", "text/plain; charset=utf-8")
        return False

    def _cross_site(self):
        """True when a browser says the request comes from a page on another site."""
        sfs = self.headers.get("Sec-Fetch-Site")
        if sfs and sfs not in ("same-origin", "none"):
            return True
        origin = self.headers.get("Origin")
        if origin:
            return origin == "null" or urlparse(origin).netloc != (self.headers.get("Host") or "")
        return False

    def _reset(self):
        if self._cross_site():
            self._send(403, '{"ok": false, "error": "cross-site request"}', "application/json")
            return
        self.server.state.reset_stats()
        self._send(200, '{"ok": true}', "application/json")

    def do_GET(self):
        if not self._guard():
            return
        u = urlparse(self.path)
        path = u.path
        try:
            q = parse_qs(u.query, max_num_fields=8)
        except ValueError:
            self._send(400, "bad query\n", "text/plain; charset=utf-8")
            return
        st = self.server.state
        if path in ("/", "/index.html"):
            self._send(200, PAGE_HTML, "text/html; charset=utf-8",
                       (("Content-Security-Policy", PAGE_CSP), ("X-Frame-Options", "DENY")))
        elif path == "/state":
            sid = (q.get("sid") or [""])[0]
            sid = sid if re.fullmatch(r"[0-9a-f]{1,16}", sid) else None
            raw = (q.get("raw") or ["1"])[0] != "0"
            self._send(200, _json_bytes(st.snapshot(since=_qint(q, "since"), sid=sid, raw=raw)),
                       "application/json")
        elif path == "/history":
            self._send(200, _json_bytes(st.history_json(_qint(q, "since"))), "application/json")
        elif path == "/status.txt":
            self._send(200, st.status_line() + "\n", "text/plain; charset=utf-8")
        elif path == "/reset-stats":
            self._reset()
        else:
            self._send(404, "not found\n", "text/plain; charset=utf-8")

    def do_HEAD(self):
        self.do_GET()

    def do_POST(self):
        try:
            n = int(self.headers.get("Content-Length") or 0)
        except ValueError:
            n = -1
        if 0 < n <= 4096:
            self.rfile.read(n)          # keep the keep-alive connection in step
        elif n != 0:
            self.close_connection = True
        if not self._guard():
            return
        if urlparse(self.path).path == "/reset-stats":
            self._reset()
        else:
            self._send(404, "not found\n", "text/plain; charset=utf-8")


class Viewer:
    """Reader thread (source -> state + log) plus the HTTP server thread."""

    RESTART_DELAY_S = 5.0

    def __init__(self, state: NmeaState, source_factory, http_host="127.0.0.1", http_port=8765,
                 log_path=None, source_desc="", restart_on_error=False, allowed_hosts=()):
        self.state = state
        self.source_factory = source_factory        # (stop_event, status_cb) -> iterator
        self.http_host, self.http_port = http_host, http_port
        self.log_path = log_path
        self.restart_on_error = restart_on_error    # live sources: a source that raises is started again
        self.allowed_hosts = tuple(h.lower().rstrip(".") for h in allowed_hosts)
        self.state.source = source_desc
        self.state.log_path = log_path
        self.stop_event = threading.Event()
        self.finished = threading.Event()
        self.server = None
        self._threads = []

    @property
    def port(self):
        return self.server.server_address[1] if self.server else None

    @property
    def url(self):
        return "http://%s:%d/" % (self.http_host, self.port)

    def _set_status(self, s):
        with self.state.lock:
            self.state.source_status = s
            if s.endswith(" connected") or s.endswith(" open"):
                self.state.source_connects += 1
                self.state.t_source_connect = self.state.clock()

    def _reader(self):
        log = None
        if self.log_path:
            try:
                log = open(self.log_path, "a", encoding="ascii", errors="replace")
            except OSError as exc:
                self.state.log_error = "log file: %s" % exc
        try:
            while not self.stop_event.is_set():
                try:
                    for t_host, raw in self.source_factory(self.stop_event, self._set_status):
                        line = raw.decode("ascii", "replace")
                        self.state.feed_line(line, nbytes=len(raw), t=t_host)
                        if log is not None:
                            try:
                                ts = _dt.datetime.now(_dt.timezone.utc).strftime("%Y-%m-%dT%H:%M:%S.%f")[:-3] + "Z"
                                log.write("%s\t%s\n" % (ts, line.strip()))
                                log.flush()
                            except OSError as exc:      # a full disk stops the log, not the viewer
                                self.state.log_error = "log file: %s (logging stopped)" % exc
                                log = None
                    break                               # the source ended by itself (replay done, no reconnect)
                except Exception as exc:                # noqa: BLE001 -- keep the HTTP side and the reader alive
                    if not self.restart_on_error:
                        self._set_status("source failed: %r" % (exc,))
                        break
                    self._set_status("source failed: %r (restarting in %d s)" % (exc, self.RESTART_DELAY_S))
                    self.stop_event.wait(self.RESTART_DELAY_S)
        finally:
            if log is not None:
                log.close()
            self.finished.set()

    def start(self):
        self.server = ThreadingHTTPServer((self.http_host, self.http_port), _Handler)
        self.server.daemon_threads = True
        self.server.state = self.state
        self.server.allowed_hosts = self.allowed_hosts
        t_http = threading.Thread(target=self.server.serve_forever, kwargs={"poll_interval": 0.2},
                                  name="nmea-http", daemon=True)
        t_rd = threading.Thread(target=self._reader, name="nmea-reader", daemon=True)
        self._threads = [t_http, t_rd]
        t_http.start()
        t_rd.start()
        return self

    def stop(self, timeout=5.0):
        self.stop_event.set()
        if self.server is not None:
            self.server.shutdown()
            self.server.server_close()
        for t in self._threads:
            t.join(timeout)


# --------------------------------------------------------------------------- CLI

def build_parser():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    src = ap.add_argument_group("source (pick one; default: serial --port auto)")
    src.add_argument("--port", default="auto", help="serial port, or 'auto' = the carrier's STM32 (USB VID:PID 1209:0001)")
    src.add_argument("--baud", type=int, default=DEFAULT_BAUD,
                     help=f"serial baud, set once at open (default {DEFAULT_BAUD}, the receiver firmware)")
    src.add_argument("--replay", metavar="FILE", help="replay a recorded NMEA/log file")
    src.add_argument("--speed", type=float, default=1.0, help="replay speed factor (0 = no pacing)")
    src.add_argument("--tcp", metavar="HOST:PORT", help="connect to a TCP NMEA server")
    ap.add_argument("--truth", type=parse_truth, metavar="LAT,LON[,ALT]",
                    help="true position (decimal degrees; ALT metres above MSL) for error stats")
    ap.add_argument("--log", metavar="FILE", help="append raw sentences with host timestamp (default nmea_<ts>.log)")
    ap.add_argument("--no-log", action="store_true", help="do not write a log file")
    ap.add_argument("--http", default="127.0.0.1:8765", metavar="HOST:PORT", help="web page address (port 0 = ephemeral)")
    ap.add_argument("--open", action="store_true", help="open the page in the default browser")
    ap.add_argument("--exit-when-done", action="store_true", help="exit when a replay/TCP source ends")
    mon = ap.add_argument_group("monitoring")
    mon.add_argument("--stale-after", type=float, default=10.0, metavar="S",
                     help="seconds without data before the page says NO DATA (default 10)")
    mon.add_argument("--history-bucket", type=int, default=300, metavar="S",
                     help="history bucket length in seconds (default 300)")
    mon.add_argument("--history-days", type=float, default=14.0, metavar="D",
                     help="days of history kept in memory (default 14)")
    mon.add_argument("--history-file", metavar="FILE",
                     help="append each closed history bucket to FILE (JSON lines) and reload it at start")
    mon.add_argument("--allow-host", action="append", default=[], metavar="NAME",
                     help="also accept this Host name (repeatable; '*' = any).  IP addresses, localhost, "
                          "single-label and *.ts.net / *.local / *.lan names are always accepted")
    return ap


def _split_hostport(s: str, default_port: int):
    if ":" in s:
        host, port = s.rsplit(":", 1)
        return host or "127.0.0.1", int(port)
    return s, default_port


def viewer_from_args(args) -> Viewer:
    if args.replay and args.tcp:
        raise SystemExit("pick one of --replay / --tcp")
    restart = False
    if args.replay:
        path, speed = args.replay, args.speed
        if not os.path.exists(path):
            raise SystemExit("replay file not found: %s" % path)
        factory = lambda stop, status: iter_replay(path, speed, stop, status)   # noqa: E731
        desc = "replay %s x%g" % (path, speed)
    elif args.tcp:
        host, port = _split_hostport(args.tcp, 10110)
        factory = lambda stop, status: iter_tcp(host, port, stop, status, reconnect=not args.exit_when_done)  # noqa: E731
        desc = "tcp %s:%d" % (host, port)
        restart = not args.exit_when_done
    else:
        port = args.port
        if port == "auto":
            port = find_receiver_port()
        baud = args.baud
        factory = lambda stop, status: iter_serial(port, baud, stop, status)   # noqa: E731
        desc = "serial %s @ %d" % (port, baud)
        restart = True
    if args.no_log:
        log_path = None
    else:
        log_path = args.log or _dt.datetime.now().strftime("nmea_%Y%m%d_%H%M%S.log")
    host, hport = _split_hostport(args.http, 8765)
    if not args.stale_after > 0:
        raise SystemExit("--stale-after must be > 0")
    history = History(bucket_s=args.history_bucket, keep_s=args.history_days * 86400, path=args.history_file)
    state = NmeaState(truth=args.truth, stale_after=args.stale_after, history=history)
    allowed = list(args.allow_host)
    try:
        ipaddress.ip_address(host)
    except ValueError:
        allowed.append(host)            # the name the viewer was told to bind is its own
    return Viewer(state, factory, host, hport, log_path, desc, restart_on_error=restart, allowed_hosts=allowed)


def main(argv=None):
    args = build_parser().parse_args(argv)
    v = viewer_from_args(args).start()
    print("nmea_map: %s -> %s  (log: %s)" % (v.state.source, v.url, v.log_path or "off"), flush=True)
    if args.open:
        webbrowser.open(v.url)
    try:
        while True:
            if args.exit_when_done and v.finished.wait(0.5):
                break
            elif not args.exit_when_done:
                time.sleep(0.5)
    except KeyboardInterrupt:
        pass
    finally:
        v.stop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
