#!/usr/bin/env python
"""GLONASS-only NMEA 0183 stream simulator for testing ``scripts/nmea_map.py``.

    python scripts/nmea_sim.py --truth 55.7522,37.6156,150 [--seed 1] [--nofix 20] [--duration 300]
    python scripts/nmea_sim.py --truth ... --out run.nmea          # file, no pacing
    python scripts/nmea_sim.py --truth ... --tcp 10110             # TCP server for nmea_map --tcp
    python scripts/nmea_sim.py --truth ... | python scripts/nmea_map.py --tcp ...   (or --replay)

Per epoch (1 Hz by default) it emits, with correct checksums and CR LF line endings:
    GLZDA  UTC time and date
    GLGGA  position, quality (0 while acquiring, 1 afterwards), sats used, HDOP, MSL altitude,
           geoidal separation
    GLRMC  status (V while acquiring, A afterwards), position, speed (kn), course, date, mode A
    GLGSA  fix type (1 while acquiring, 3 afterwards), the used satellite IDs (64 + slot),
           PDOP/HDOP/VDOP
    GLGSV  multi-sentence, 4 satellites per sentence, IDs 65..88 = slot 1..24 (NMEA 0183 v4.10)
    GLVTG  course true, speed kn and km/h, mode A

Model
  * The reported position is TRUTH + a first-order Gauss-Markov (AR(1)) offset per axis with
    stationary sigma ``--sigma-h`` for east and north (each) and ``--sigma-v`` for up, and
    correlation time ``--tau`` seconds.  Hence the stationary 2D RMS error is
    sqrt(2)*sigma_h (4.24 m at the 3 m default) and CEP50 ~ 1.1774*sigma_h (3.53 m).
    Speed is a small smoothed jitter (~0.1-0.5 kn) and course random-walks, like a real
    static receiver's Doppler-derived velocity.
  * ``--truth ALT`` is metres above MSL, i.e. what GGA field 9 carries; the geoidal
    separation field (GGA 11, ellipsoid minus geoid) is the constant ``--geoid``.  The
    ellipsoidal height would be ALT + geoid.
  * 6..9 GLONASS slots (``--nsats`` fixes the count) at elevations 8..85 deg drift slowly
    (azimuth ~0.01-0.05 deg/s, elevation random walk); C/N0 ~ 28 + 18*sin(el) dB-Hz + noise.
    A satellite is "used" when el >= 10 deg and C/N0 >= 30.  DOPs scale with 1/sqrt(used).
  * For the first ``--nofix`` seconds the receiver is acquiring: GGA quality 0 with empty
    position fields, RMC status V, GSA fix type 1 with no satellites, and GSV with lower
    C/N0 ramping up.  This exercises the viewer's TTFF.
  * ``--seed`` makes everything (including the UTC start time, 2026-09-30T12:00:00Z unless
    ``--start`` is given) deterministic.

Pacing: real time when writing to stdout or a TCP client, none when only ``--out`` is given;
``--fast`` disables pacing everywhere.  ``--duration 0`` runs until Ctrl-C.
"""
from __future__ import annotations

import argparse
import datetime as _dt
import math
import random
import socket
import sys
import threading
import time

R_EARTH = 6371008.8   # mean radius, fine for metre-scale offsets
DEFAULT_START = "2026-09-30T12:00:00"


def checksum(body: str) -> str:
    cs = 0
    for ch in body:
        cs ^= ord(ch)
    return "%02X" % cs


def make_sentence(body: str) -> str:
    """'GLGGA,...' -> '$GLGGA,...*CS' (no line ending)."""
    return "$%s*%s" % (body, checksum(body))


def fmt_lat(lat: float):
    hemi = "N" if lat >= 0 else "S"
    lat = abs(lat)
    deg = int(lat)
    mins = (lat - deg) * 60.0
    if mins >= 59.9999995:
        deg, mins = deg + 1, 0.0
    return "%02d%09.6f" % (deg, mins), hemi


def fmt_lon(lon: float):
    hemi = "E" if lon >= 0 else "W"
    lon = abs(lon)
    deg = int(lon)
    mins = (lon - deg) * 60.0
    if mins >= 59.9999995:
        deg, mins = deg + 1, 0.0
    return "%03d%09.6f" % (deg, mins), hemi


def parse_truth(s: str):
    parts = [p.strip() for p in s.split(",")]
    if len(parts) not in (2, 3):
        raise argparse.ArgumentTypeError("--truth wants LAT,LON[,ALT]")
    lat, lon = float(parts[0]), float(parts[1])
    alt = float(parts[2]) if len(parts) == 3 and parts[2] else 0.0
    return lat, lon, alt


class GlonassSim:
    """Deterministic epoch generator.  ``epoch()`` returns the sentences of the next second."""

    def __init__(self, truth, sigma_h=3.0, sigma_v=6.0, nofix=20.0, seed=None, nsats=None,
                 start=DEFAULT_START, rate_hz=1.0, tau=10.0, geoid=14.0):
        self.rng = random.Random(seed)
        self.lat0, self.lon0, self.alt0 = truth
        self.sigma_h, self.sigma_v, self.tau = sigma_h, sigma_v, tau
        self.nofix = nofix
        self.geoid = geoid
        self.dt = 1.0 / rate_hz
        self.t = 0.0
        self.start = _dt.datetime.fromisoformat(start).replace(tzinfo=_dt.timezone.utc)
        # stationary start of the AR(1) offsets (east, north, up)
        self.off = [self.rng.gauss(0, sigma_h), self.rng.gauss(0, sigma_h), self.rng.gauss(0, sigma_v)]
        self.speed_ms = 0.1
        self.course = self.rng.uniform(0, 360)
        n = nsats if nsats else self.rng.randint(6, 9)
        slots = self.rng.sample(range(1, 25), n)
        self.sats = []
        for slot in sorted(slots):
            el = self.rng.uniform(8, 85)
            self.sats.append({
                "slot": slot, "el": el, "az": self.rng.uniform(0, 360),
                "az_rate": self.rng.choice([-1, 1]) * self.rng.uniform(0.01, 0.05),
                "el_rate": self.rng.uniform(-0.01, 0.01),
                "cn0_bias": self.rng.gauss(0, 1.5),
            })

    # -- dynamics -----------------------------------------------------------------------
    def _step(self):
        a = math.exp(-self.dt / self.tau) if self.tau > 0 else 0.0
        q = math.sqrt(1 - a * a)
        for i, sig in enumerate((self.sigma_h, self.sigma_h, self.sigma_v)):
            self.off[i] = a * self.off[i] + q * sig * self.rng.gauss(0, 1)
        for s in self.sats:
            s["az"] = (s["az"] + s["az_rate"] * self.dt) % 360
            s["el"] += s["el_rate"] * self.dt + self.rng.gauss(0, 0.02)
            if s["el"] > 85:
                s["el"], s["el_rate"] = 85.0, -abs(s["el_rate"])
            if s["el"] < 8:
                s["el"], s["el_rate"] = 8.0, abs(s["el_rate"])

    def position(self):
        e, n, u = self.off
        lat = self.lat0 + math.degrees(n / R_EARTH)
        lon = self.lon0 + math.degrees(e / (R_EARTH * math.cos(math.radians(self.lat0))))
        return lat, lon, self.alt0 + u

    def _cn0(self, s, acquiring):
        cn0 = 28 + 18 * math.sin(math.radians(s["el"])) + s["cn0_bias"] + self.rng.gauss(0, 0.7)
        if acquiring:
            ramp = min(1.0, self.t / max(self.nofix, 1e-9))
            cn0 = 20 + (cn0 - 20) * ramp
        return max(0, min(55, cn0))

    # -- sentences ----------------------------------------------------------------------
    def epoch(self):
        acquiring = self.t < self.nofix
        utc = self.start + _dt.timedelta(seconds=self.t)
        hms = utc.strftime("%H%M%S") + (".%02d" % (int(round(utc.microsecond / 1e4)) % 100))
        ddmmyy = utc.strftime("%d%m%y")
        sats = []
        for s in self.sats:
            cn0 = self._cn0(s, acquiring)
            used = (not acquiring) and s["el"] >= 10 and cn0 >= 30
            sats.append((s, cn0, used))
        used_ids = [64 + s["slot"] for s, _, u in sats if u][:12]
        nused = len(used_ids)
        hdop = 0.9 * math.sqrt(8.0 / max(nused, 4)) + 0.05 * self.rng.random()
        vdop = 1.6 * hdop
        pdop = math.hypot(hdop, vdop)

        out = [make_sentence("GLZDA,%s,%02d,%02d,%04d,00,00" % (hms, utc.day, utc.month, utc.year))]
        if acquiring:
            out.append(make_sentence("GLGGA,%s,,,,,0,00,,,M,,M,," % hms))
            out.append(make_sentence("GLRMC,%s,V,,,,,,,%s,,,N" % (hms, ddmmyy)))
            out.append(make_sentence("GLGSA,A,1,,,,,,,,,,,,,,,"))
        else:
            lat, lon, alt = self.position()
            la, lah = fmt_lat(lat)
            lo, loh = fmt_lon(lon)
            # static receiver: velocity from Doppler is tiny and jittery, course wanders
            self.speed_ms = max(0.0, 0.7 * self.speed_ms + 0.3 * abs(self.rng.gauss(0.08, 0.12)))
            self.course = (self.course + self.rng.gauss(0, 25)) % 360
            speed_kn = self.speed_ms / 0.514444
            course = self.course
            out.append(make_sentence("GLGGA,%s,%s,%s,%s,%s,1,%02d,%.1f,%.1f,M,%.1f,M,," % (
                hms, la, lah, lo, loh, nused, hdop, alt, self.geoid)))
            out.append(make_sentence("GLRMC,%s,A,%s,%s,%s,%s,%.2f,%.1f,%s,,,A" % (
                hms, la, lah, lo, loh, speed_kn, course, ddmmyy)))
            ids = used_ids + [""] * (12 - nused)
            out.append(make_sentence("GLGSA,A,3,%s,%.1f,%.1f,%.1f" % (
                ",".join(str(i) for i in ids), pdop, hdop, vdop)))
        # GSV, 4 per sentence
        total = max(1, (len(sats) + 3) // 4)
        for k in range(total):
            chunk = sats[4 * k:4 * k + 4]
            body = "GLGSV,%d,%d,%02d" % (total, k + 1, len(sats))
            for s, cn0, _ in chunk:
                body += ",%d,%02d,%03d,%02d" % (64 + s["slot"], round(s["el"]), round(s["az"]), round(cn0))
            out.append(make_sentence(body))
        if acquiring:
            out.append(make_sentence("GLVTG,,T,,M,,N,,K,N"))
        else:
            out.append(make_sentence("GLVTG,%.1f,T,,M,%.2f,N,%.2f,K,A" % (course, speed_kn, speed_kn * 1.852)))
        self.t += self.dt
        self._step()
        return out


# --------------------------------------------------------------------------- sinks

class TcpBroadcast:
    """Accepts any number of clients and writes every epoch to all of them."""

    def __init__(self, host="127.0.0.1", port=10110):
        self.srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.srv.bind((host, port))
        self.srv.listen(8)
        self.srv.settimeout(0.5)
        self.port = self.srv.getsockname()[1]
        self.clients = []
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self._accept, name="nmea-sim-accept", daemon=True)
        self.thread.start()

    def _accept(self):
        while not self.stop.is_set():
            try:
                c, _ = self.srv.accept()
            except socket.timeout:
                continue
            except OSError:
                return
            c.settimeout(2.0)
            with self.lock:
                self.clients.append(c)

    def write(self, data: bytes):
        with self.lock:
            dead = []
            for c in self.clients:
                try:
                    c.sendall(data)
                except OSError:
                    dead.append(c)
            for c in dead:
                self.clients.remove(c)
                try:
                    c.close()
                except OSError:
                    pass

    def close(self):
        self.stop.set()
        try:
            self.srv.close()
        except OSError:
            pass
        with self.lock:
            for c in self.clients:
                try:
                    c.close()
                except OSError:
                    pass
            self.clients = []
        self.thread.join(2)


def run(sim: GlonassSim, sinks, duration: float, pace: bool, stop: threading.Event | None = None):
    """Drive ``sim`` for ``duration`` seconds (0 = forever) into callables taking bytes."""
    stop = stop or threading.Event()
    n_epochs = int(round(duration / sim.dt)) if duration > 0 else None
    k = 0
    t_next = time.monotonic()
    while not stop.is_set() and (n_epochs is None or k < n_epochs):
        data = ("".join(s + "\r\n" for s in sim.epoch())).encode("ascii")
        for sink in sinks:
            sink(data)
        k += 1
        if pace:
            t_next += sim.dt
            while not stop.is_set():
                rem = t_next - time.monotonic()
                if rem <= 0:
                    break
                time.sleep(min(rem, 0.1))
    return k


def build_parser():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--truth", type=parse_truth, default="55.7522,37.6156,150",
                    metavar="LAT,LON[,ALT]", help="true position (deg, ALT metres above MSL)")
    ap.add_argument("--sigma-h", type=float, default=3.0, help="per-axis horizontal sigma, m")
    ap.add_argument("--sigma-v", type=float, default=6.0, help="vertical sigma, m")
    ap.add_argument("--tau", type=float, default=10.0, help="error correlation time, s")
    ap.add_argument("--nofix", type=float, default=20.0, help="initial acquiring period, s")
    ap.add_argument("--nsats", type=int, help="number of satellites (default random 6..9)")
    ap.add_argument("--geoid", type=float, default=14.0, help="geoidal separation, m")
    ap.add_argument("--rate", type=float, default=1.0, help="epochs per second")
    ap.add_argument("--start", default=None, help="UTC start ISO time (default now, or %s with --seed)" % DEFAULT_START)
    ap.add_argument("--seed", type=int, help="deterministic run")
    ap.add_argument("--duration", type=float, default=0.0, help="seconds to run (0 = forever)")
    ap.add_argument("--out", metavar="FILE", help="write sentences to FILE")
    ap.add_argument("--tcp", type=int, metavar="PORT", help="serve sentences on TCP PORT (0 = ephemeral)")
    ap.add_argument("--host", default="127.0.0.1", help="TCP bind address")
    ap.add_argument("--fast", action="store_true", help="no real-time pacing")
    ap.add_argument("--echo", action="store_true", help="also echo sentences to stdout when --out/--tcp is used")
    return ap


def sim_from_args(args) -> GlonassSim:
    if isinstance(args.truth, str):
        args.truth = parse_truth(args.truth)
    start = args.start
    if start is None:
        start = DEFAULT_START if args.seed is not None else \
            _dt.datetime.now(_dt.timezone.utc).replace(tzinfo=None).isoformat(timespec="seconds")
    return GlonassSim(args.truth, args.sigma_h, args.sigma_v, args.nofix, args.seed, args.nsats,
                      start, args.rate, args.tau, args.geoid)


def main(argv=None):
    args = build_parser().parse_args(argv)
    sim = sim_from_args(args)
    sinks, closers = [], []
    to_stdout = not (args.out or args.tcp is not None) or args.echo
    if args.out:
        fh = open(args.out, "a", encoding="ascii", newline="")
        sinks.append(lambda b: (fh.write(b.decode("ascii")), fh.flush()))
        closers.append(fh.close)
    tcp = None
    if args.tcp is not None:
        tcp = TcpBroadcast(args.host, args.tcp)
        sinks.append(tcp.write)
        closers.append(tcp.close)
        print("nmea_sim: serving on tcp://%s:%d" % (args.host, tcp.port), file=sys.stderr, flush=True)
    if to_stdout:
        out = sys.stdout.buffer
        sinks.append(lambda b: (out.write(b), out.flush()))
    pace = not args.fast and (to_stdout or tcp is not None)
    try:
        run(sim, sinks, args.duration, pace)
    except KeyboardInterrupt:
        pass
    finally:
        for c in closers:
            c()
    return 0


if __name__ == "__main__":
    sys.exit(main())
