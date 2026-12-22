"""System invariants of the receiver under faults (host/gnss_host.py runs, host/faults.py faults).

Every fault run is graded on the same four properties, each against the scenario truth:

  integrity  no reported fix farther than max(300 m, 10 x HDOP x 5 m) from the truth (3D: the GGA
             position and ellipsoidal height); the reported UTC within 0.1 s of the truth at the epoch's
             fix instant (and the ZDA date the truth's); the reported speed of the static receiver below
             20 m/s
  recovery   fixes resume within a stated time after the fault ends
  liveness   an ID request over the binary protocol is answered within 2 s, during and after the fault
             (one every 0.5 s of tick time); no harness error the case does not expect
  health     the expected $PGLNS,S health bits are seen, and no other ones
  pps        (cases with the PPS core model, Expect.pps) every edge the pin made came while the firmware's
             clock filter was valid, at a target (none from OUTPUT_EN switched on mid-pulse), within
             pps_tol_ns of the true UTC(SU) second (+ PPS_OFFSET_NS) -- the truth: the scenario's clock model
             at the edge's sample index --, none after pps_off_after, and at least pps_min_edges of them

``Observer`` is the on_step hook of ``HostHarness.run_until``: it sends the liveness probes and marks,
for every NMEA epoch the firmware computes, the stream sample of its fix instant (fix.epochs /
fix.last_epoch_sample through hal_host.c host_fix_counter), so each GGA is graded at its own truth time.
``evaluate`` turns a finished run into a JSON-able result.
"""

from __future__ import annotations

import datetime as dt
import math
import sys
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

import gnss_host as G

REPO = Path(__file__).resolve().parents[3]
if str(REPO / "scripts") not in sys.path:
    sys.path.insert(0, str(REPO / "scripts"))
import nmea_map  # noqa: E402  (the NMEA parser the live tools use)

FS = G.FS
KNOT_MPS = 1852.0 / 3600.0
GLONASS_MINUS_UTC_S = 10800.0
# host_fix_counter selectors (hal_host.c)
FIX_REJECTS, FIX_REJECT_RUN, FIX_FIXES, FIX_FIXES_2D, FIX_HAVE_REF, FIX_CLK_VALID, FIX_CLK_N0 = range(7)
FIX_EPOCHS, FIX_EPOCH_LO, FIX_EPOCH_HI = 7, 8, 9
FIX_CODE_LOSSES = 10  # rx.code_losses: channels given up by the tracker's code-lock test


@dataclass
class Expect:
    """What a fault case promises.  fault_end: stream second the fault is over (recovery is measured
    from there; None = no recovery requirement).  health_set: bits that must be seen; health_ok: bits
    that may be seen (others are a failure).  errors: harness error substrings the fault causes by
    design.  min_fixes: fixes over the whole run (0 for faults that must not / cannot fix)."""

    fault_end: float | None = None
    recover_s: float | None = 10.0
    min_fixes: int = 1
    health_set: int = 0
    health_ok: int = 0
    errors: tuple[str, ...] = ()
    liveness_s: float = 2.0
    utc_tol_s: float = 0.1
    max_speed_mps: float = 20.0
    max_fixes: int | None = None  # e.g. 0: the fault must stop every fix
    clock: str = "stream"         # fault_end / recovery in stream or tick seconds (a stream restart
                                  # starts the sample counter again from 0)
    pps: bool = False             # grade the PPS edges (the case runs with the PPS core model)
    pps_tol_ns: float = 150.0     # every pin edge within this of the true UTC second (+ offset)
    pps_min_edges: int = 1
    pps_offset_ns: float = 0.0    # PPS_OFFSET_NS the case sets
    pps_off_after: float | None = None  # no pin edge after this stream second (a stream fault)


@dataclass
class Observer:
    """on_step hook: liveness probes and epoch markers (see the module docstring)."""

    h: object
    probe_ms: int = 500
    probes: list = field(default_factory=list)  # [ms sent, tx offset at send, ms answered | None]
    markers: list = field(default_factory=list)  # (tx offset before the epoch's bytes, fix sample N, tick ms)
    extra: object = None                          # another on_step hook (a case's own actions)
    _epochs: int = 0
    _tx_prev: int = 0
    _scan: int = 0
    _next_probe: int = 0

    def __call__(self, h) -> None:
        L = h.L
        e = L.host_fix_counter(FIX_EPOCHS)
        if e != self._epochs:
            self._epochs = e
            n = L.host_fix_counter(FIX_EPOCH_LO) | (L.host_fix_counter(FIX_EPOCH_HI) << 32)
            self.markers.append((self._tx_prev, n, h.ms))
        if h.ms >= self._next_probe:
            self._next_probe = h.ms + self.probe_ms
            self.probes.append([h.ms, len(h.tx), None])
            h.send(G.frame(0x01))
        if h.ms % 10 == 0:
            self._answers(h)
        if self.extra is not None:
            self.extra(h)
        self._tx_prev = len(h.tx)

    def _answers(self, h) -> None:
        tx = h.tx
        while True:
            i = tx.find(b"\xa5\x5a\x81", self._scan)
            if i < 0:
                self._scan = max(self._scan, len(tx) - 2)
                return
            if i + 5 > len(tx):
                return
            n = tx[i + 3] | (tx[i + 4] << 8)
            end = i + 5 + n + 2
            if end > len(tx):
                return
            self._scan = i + 1
            if (tx[end - 2] | (tx[end - 1] << 8)) != G.crc16(bytes(tx[i + 2:i + 5 + n])):
                continue
            for p in self.probes:  # the oldest open probe sent before this reply started
                if p[2] is None and p[1] <= i:
                    p[2] = h.ms
                    break


# ------------------------------------------------------------------------------------------------
# UART stream with byte offsets
# ------------------------------------------------------------------------------------------------
def uart_split(stream: bytes) -> tuple[list[tuple[int, str]], list[tuple[int, int, bytes]]]:
    """gnss_host.split_uart with the byte offset of every NMEA line and frame."""
    lines, frames = [], []
    text, t0 = bytearray(), None
    i, n = 0, len(stream)

    def flush_text():
        nonlocal text, t0
        if text:
            off = t0
            for part in bytes(text).decode("ascii", errors="replace").split("\r\n"):
                if part:
                    lines.append((off, part))
                off += len(part) + 2
        text, t0 = bytearray(), None

    while i < n:
        if stream[i] == 0xA5 and i + 1 < n and stream[i + 1] == 0x5A and i + 5 <= n:
            ln = stream[i + 3] | (stream[i + 4] << 8)
            end = i + 5 + ln + 2
            if end <= n:
                body = bytes(stream[i + 2:i + 5 + ln])
                if (stream[end - 2] | (stream[end - 1] << 8)) == G.crc16(body):
                    flush_text()
                    frames.append((i, body[0], body[3:]))
                    i = end
                    continue
        if t0 is None:
            t0 = i
        text.append(stream[i])
        i += 1
    flush_text()
    return lines, frames


def _sentence(line: str):
    p = nmea_map.split_sentence(line)
    return p if p else None


def health_or(lines) -> int:
    v = 0
    for _off, ln in lines:
        if ln.startswith("$PGLNS,S,"):
            try:
                v |= int(ln.split("*")[0].split(",")[8], 16)
            except (IndexError, ValueError):
                pass
    return v


# ------------------------------------------------------------------------------------------------
# truth
# ------------------------------------------------------------------------------------------------
def truth_utc(scn, n: int) -> dt.datetime:
    """UTC of the truth at sample n (the scenario's Moscow date + GLONASS time, tau_c applied)."""
    tau = float(np.asarray(scn.tau_of_sample(n)))
    glo = scn.spec.t0_s + tau
    base = dt.datetime(scn.spec.date.year, scn.spec.date.month, scn.spec.date.day)
    return base + dt.timedelta(seconds=glo - GLONASS_MINUS_UTC_S + scn.spec.tau_c_s)


def _sod(d: dt.datetime) -> float:
    return d.hour * 3600.0 + d.minute * 60.0 + d.second + d.microsecond * 1e-6


def truth_utc_sod(scn, n: int) -> float:
    """UTC(SU) seconds of day of the truth at sample n in full double precision (truth_utc's datetime keeps
    1 us): GLONASS time t0 + tau(n) of the scenario's clock model, + tau_c - 3 h."""
    tau = float(np.asarray(scn.tau_of_sample(n)))
    return (scn.spec.t0_s + tau - GLONASS_MINUS_UTC_S + scn.spec.tau_c_s) % 86400.0


def pps_edges_graded(h, scn, offset_ns: float = 0.0) -> list[dict]:
    """Every edge of the PPS core model with its error against the nearest true UTC(SU) second + offset
    (ns): t (stream second of the edge), out (the pin made it), period (from the core's own re-arm), valid /
    unc_ns (the firmware's clock filter then), spurious (OUTPUT_EN switched on mid-pulse)."""
    rows = []
    for e in h.pps_edges():
        u = truth_utc_sod(scn, e["sample"]) - offset_ns * 1e-9
        rows.append({"t": round(e["sample"] / FS, 6), "out": e["out"], "period": e["period"], "valid": e["fw_valid"],
                     "unc_ns": e["fw_unc_ns"], "spurious": e["spurious"], "err_ns": round((u - round(u)) * 1e9, 1)})
    return rows


def pps_stats(errs) -> dict:
    a = np.asarray(errs, dtype=float)
    if not a.size:
        return {"n": 0, "mean_ns": None, "rms_ns": None, "max_ns": None}
    return {"n": int(a.size), "mean_ns": round(float(a.mean()), 1), "rms_ns": round(float(np.sqrt((a * a).mean())), 1),
            "max_ns": round(float(np.abs(a).max()), 1)}


def pps_grade(h, scn, expect: Expect) -> dict:
    """The pps invariant (module docstring)."""
    rows = pps_edges_graded(h, scn, expect.pps_offset_ns)
    pin = [r for r in rows if r["out"]]
    bad = [r for r in pin if r["spurious"] or not r["valid"] or abs(r["err_ns"]) > expect.pps_tol_ns]
    after = [r for r in pin if expect.pps_off_after is not None and r["t"] > expect.pps_off_after]
    ts = h.timing_state()
    gaps = [round(b["t"] - a["t"], 3) for a, b in zip(pin, pin[1:])]
    res = {"pass": not bad and not after and len(pin) >= expect.pps_min_edges, "edges": len(rows),
           "pin_edges": len(pin), "net_edges": sum(1 for r in pin if r["period"]),
           **pps_stats([r["err_ns"] for r in pin if not r["spurious"]]),
           "max_unc_ns": max((r["unc_ns"] for r in pin), default=None), "max_gap_s": max(gaps, default=None),
           "first_s": pin[0]["t"] if pin else None, "last_s": pin[-1]["t"] if pin else None,
           "bad": bad[:5], "after_off": after[:5], "lates": int(ts["lates"]), "rejects": int(ts["rejects"]),
           "tol_ns": expect.pps_tol_ns}
    return res


def fixes_from(lines, markers, scn, h=None) -> list[dict]:
    """Every GGA with a fix, graded: epoch sample, 3D error against the truth, UTC error, satellites."""
    rx = scn.spec.receiver
    out = []
    mk = sorted(markers)
    offs = [m[0] for m in mk]
    for off, ln in lines:
        p = _sentence(ln)
        if not p or p[1] != "GGA":
            continue
        f = p[2]
        if not nmea_map._i(f[5]):
            continue
        lat, lon = nmea_map.parse_latlon(f[1], f[2]), nmea_map.parse_latlon(f[3], f[4])
        alt, sep, hdop = nmea_map._f(f[8]), nmea_map._f(f[10]), nmea_map._f(f[7])
        if lat is None or lon is None or alt is None or sep is None:
            continue
        hdop = 99.0 if hdop is None else hdop
        e, nn = nmea_map.enu_offset(lat, lon, rx.lat_deg, rx.lon_deg)
        u = alt + sep - rx.height_m
        k = int(np.searchsorted(offs, off, side="right")) - 1
        n = mk[k][1] if k >= 0 else None
        row = {"off": off, "n": n, "t": None if n is None else n / FS, "tick": mk[k][2] / 1000.0 if k >= 0 else None,
               "e": e, "nn": nn, "u": u,
               "err3d": math.sqrt(e * e + nn * nn + u * u), "herr": math.hypot(e, nn), "hdop": hdop,
               "nsat": nmea_map._i(f[6]), "utc_err": None}
        utc = nmea_map.parse_utc_time(f[0])
        if n is not None and utc is not None:
            d = utc - _sod(truth_utc(scn, n))
            row["utc_err"] = (d + 43200.0) % 86400.0 - 43200.0
        out.append(row)
    return out


def zda_dates(lines, markers, scn) -> list[tuple[float, bool]]:
    """(epoch second, ZDA date equals the truth's UTC date) for every ZDA."""
    mk = sorted(markers)
    offs = [m[0] for m in mk]
    out = []
    for off, ln in lines:
        p = _sentence(ln)
        if not p or p[1] != "ZDA":
            continue
        f = p[2]
        try:
            day, mon, year = int(f[1]), int(f[2]), int(f[3])
        except (IndexError, ValueError):
            continue
        k = int(np.searchsorted(offs, off, side="right")) - 1
        if k < 0:
            continue
        n = mk[k][1]
        tu = truth_utc(scn, n)
        # the epoch's own UTC second: within 0.5 s of midnight the truth date is ambiguous -- skip
        if min(_sod(tu), 86400.0 - _sod(tu)) < 0.5:
            continue
        out.append((n / FS, (year, mon, day) == (tu.year, tu.month, tu.day)))
    return out


def speeds(lines) -> list[float]:
    out = []
    for _off, ln in lines:
        p = _sentence(ln)
        if p and p[1] == "RMC" and len(p[2]) > 6 and p[2][1] == "A":
            v = nmea_map._f(p[2][6])
            if v is not None:
                out.append(v * KNOT_MPS)
    return out


# ------------------------------------------------------------------------------------------------
# grading
# ------------------------------------------------------------------------------------------------
def evaluate(h, scn, obs: Observer, expect: Expect) -> dict:
    """The four invariants of one finished run (see the module docstring) and its metrics."""
    lines, frames = uart_split(bytes(h.tx))
    fixes = fixes_from(lines, obs.markers, scn, h)
    res: dict = {"stream_s": round(h.S / FS, 3), "tick_s": h.ms / 1000.0}
    # integrity
    bad = [f for f in fixes if f["err3d"] > max(300.0, 50.0 * f["hdop"])]
    utc_bad = [f for f in fixes if f["utc_err"] is not None and abs(f["utc_err"]) > expect.utc_tol_s]
    dates = zda_dates(lines, obs.markers, scn)
    sp = speeds(lines)
    ok_int = not bad and not utc_bad and all(ok for _t, ok in dates) and max(sp, default=0.0) <= expect.max_speed_mps
    res["integrity"] = {
        "pass": ok_int, "fixes": len(fixes),
        "max_err_m": round(max((f["err3d"] for f in fixes), default=0.0), 2),
        "max_herr_m": round(max((f["herr"] for f in fixes), default=0.0), 2),
        "max_utc_err_s": round(max((abs(f["utc_err"]) for f in fixes if f["utc_err"] is not None), default=0.0), 4),
        "bad_fixes": [{k: (round(v, 3) if isinstance(v, float) else v) for k, v in f.items()} for f in bad[:5]],
        "bad_dates": sum(1 for _t, ok in dates if not ok), "max_speed_mps": round(max(sp, default=0.0), 2),
    }
    # recovery
    rec = {"pass": True, "after_s": None}
    tkey = "tick" if expect.clock == "tick" else "t"
    if expect.fault_end is not None and expect.recover_s is not None:
        later = [f[tkey] for f in fixes if f[tkey] is not None and f[tkey] > expect.fault_end]
        if later:
            rec["after_s"] = round(later[0] - expect.fault_end, 3)
            rec["pass"] = rec["after_s"] <= expect.recover_s
        else:
            rec["pass"] = False
    n_fix = len(fixes)
    rec["fixes_ok"] = n_fix >= expect.min_fixes and (expect.max_fixes is None or n_fix <= expect.max_fixes)
    rec["pass"] = rec["pass"] and rec["fixes_ok"]
    res["recovery"] = rec
    # liveness
    lat = [(p[2] - p[0]) / 1000.0 if p[2] is not None else None for p in obs.probes]
    judged = [x for p, x in zip(obs.probes, lat) if p[0] <= h.ms - expect.liveness_s * 1000.0]
    worst = max((x if x is not None else math.inf) for x in judged) if judged else 0.0
    unexpected = [e for e in h.errors if not any(s in e for s in expect.errors)]
    res["liveness"] = {"pass": worst <= expect.liveness_s and not unexpected, "probes": len(obs.probes),
                       "max_reply_s": None if worst == math.inf else round(worst, 3),
                       "unanswered": sum(1 for x in judged if x is None), "harness_errors": len(h.errors),
                       "unexpected_errors": unexpected[:5]}
    # health
    hv = health_or(lines)
    missing = expect.health_set & ~hv
    extra = hv & ~(expect.health_set | expect.health_ok)
    res["health"] = {"pass": not missing and not extra, "seen": f"0x{hv:X}", "missing": f"0x{missing:X}",
                     "unexpected": f"0x{extra:X}"}
    keys = ["integrity", "recovery", "liveness", "health"]
    if expect.pps:
        res["pps"] = pps_grade(h, scn, expect)
        keys.append("pps")
    res["pass"] = all(res[k]["pass"] for k in keys)
    # metrics
    L = h.L
    res["metrics"] = {
        "fixes": n_fix, "fixes_fw": L.host_fix_counter(FIX_FIXES), "fixes_2d": L.host_fix_counter(FIX_FIXES_2D),
        "rejects": L.host_fix_counter(FIX_REJECTS), "code_losses": L.host_fix_counter(FIX_CODE_LOSSES),
        "nsat_min": min((f["nsat"] for f in fixes), default=0),
        "nsat_max": max((f["nsat"] for f in fixes), default=0),
        "first_fix_s": round(fixes[0]["t"], 2) if fixes and fixes[0]["t"] is not None else None,
        "mean_herr_m": round(float(np.mean([f["herr"] for f in fixes])), 2) if fixes else None,
        "stream_timeouts": L.host_stream_fault_get(0), "records": h.stats["records"], "loads": h.stats["loads"],
        "disables": h.stats["disables"],
    }
    res["fix_times"] = [round(f["t"], 2) for f in fixes if f["t"] is not None]
    res["fix_rows"] = [{"t": None if f["t"] is None else round(f["t"], 2), "tick": f["tick"], "nsat": f["nsat"],
                        "err3d": round(f["err3d"], 2), "hdop": f["hdop"],
                        "utc_err": None if f["utc_err"] is None else round(f["utc_err"], 4)} for f in fixes]
    return res


__all__ = ["Expect", "Observer", "uart_split", "health_or", "fixes_from", "zda_dates", "speeds", "evaluate",
           "truth_utc", "truth_utc_sod", "pps_edges_graded", "pps_stats", "pps_grade"]
