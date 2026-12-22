"""PPS check on a Raspberry Pi: timestamps the receiver's PPS edges on a Pi GPIO and checks them.

Wiring (docs/guides/pps-timing.md, on the carrier's STM32-link image): TP6 (ball D5) -> 220 ohm -> Pi header
pin 12 (GPIO18); J2 pin 6 (GND) -> Pi pin 14.  No overlay, no reboot: the line is read through
libgpiod (python3 gpiod 2.x) with kernel timestamps on CLOCK_REALTIME, which systemd-timesyncd keeps within a
few ms of UTC.

    python3 scripts/pps_check.py                    # 60 s of edges, then the summary
    python3 scripts/pps_check.py --seconds 300 --log ~/glonassl1/logs/monitor_20261104.log
    python3 scripts/pps_check.py --idle 30          # before a fix: the line must stay low, no edges

Checks (PASS / FAIL each, exit status 0 / 1, 2 when the line cannot be read):
  * every rising edge 1 s after the previous one (+-1 ms; a missing edge shows as a 2 s gap),
  * high for the receiver's pulse width (pps_width reset value 100 ms, +-1 ms), no runt pulses (< 1 ms),
  * the straight line through the edge times: the Pi clock's rate against the PPS (a few ppm is normal) and the
    scatter about it (interrupt latency, tens of us; a PPS that wanders would show here first),
  * the edges' offset from the UTC second by the Pi's clock within --max-offset-ms (the Pi's NTP clock, not the
    PPS, sets this limit),
  * with --log (pi_monitor's log, read only): the receiver's own edge count over the same interval
    ($PGLNS,T field 8) against the edges seen here.
--idle checks only that the line stays low (output off before the first valid time) and counts any edge.
"""
import argparse, os, sys, time, datetime as dt

NS = 1_000_000_000
PERIOD_TOL_NS = 1_000_000
WIDTH_TOL_NS = 1_000_000
RUNT_NS = 1_000_000


def offset_from_second_ns(t_ns):
    """Signed offset of a CLOCK_REALTIME timestamp from the nearest whole UTC second."""
    return (t_ns + NS // 2) % NS - NS // 2


def analyse(events, width_ns=100_000_000, max_offset_ns=20_000_000):
    """events: [(t_ns, rising)] in time order.  Returns (stats, checks); checks = [(name, ok, text)]."""
    rises = [t for t, r in events if r]
    widths, runts = [], 0
    for (t0, r0), (t1, r1) in zip(events, events[1:]):
        if r0 and not r1:
            if t1 - t0 < RUNT_NS:
                runts += 1
            else:
                widths.append(t1 - t0)
    gaps = [b - a for a, b in zip(rises, rises[1:])]
    missing = sum(max(0, round(g / NS) - 1) for g in gaps)
    bad_gaps = [g for g in gaps if abs(g - round(g / NS) * NS) > PERIOD_TOL_NS or round(g / NS) < 1]
    st = {"edges": len(rises), "missing": missing, "runts": runts, "widths_ns": widths, "gaps_ns": gaps}
    checks = []
    if len(rises) < 3:
        checks.append(("edges", False, f"{len(rises)} rising edges (need >= 3 to judge)"))
        return st, checks
    # the edges' index = whole seconds from the first one, so a missing edge does not bend the fit
    k = [round((t - rises[0]) / NS) for t in rises]
    y = [t - rises[0] for t in rises]
    n = len(k); mk = sum(k) / n; my = sum(y) / n
    sxx = sum((a - mk) ** 2 for a in k)
    slope = sum((a - mk) * (b - my) for a, b in zip(k, y)) / sxx
    resid = [b - (my + slope * (a - mk)) for a, b in zip(k, y)]
    rms = (sum(r * r for r in resid) / n) ** 0.5
    offs = [offset_from_second_ns(t) for t in rises]
    st.update(rate_ppm=(slope - NS) / 1e3, scatter_rms_ns=rms, scatter_max_ns=max(abs(r) for r in resid),
              offset_mean_ns=sum(offs) / n, offset_min_ns=min(offs), offset_max_ns=max(offs))
    checks.append(("period", not bad_gaps,
                   f"{len(gaps)} intervals, {missing} missing edge(s), {len(bad_gaps)} off 1 s by > 1 ms"
                   + (f" (worst {max(bad_gaps, key=lambda g: abs(g - round(g / NS) * NS)) / 1e6:.3f} ms)"
                      if bad_gaps else "")))
    if widths:
        wbad = [w for w in widths if abs(w - width_ns) > WIDTH_TOL_NS]
        checks.append(("width", not wbad and not runts,
                       f"{len(widths)} pulses {min(widths) / 1e6:.3f} .. {max(widths) / 1e6:.3f} ms "
                       f"(want {width_ns / 1e6:.0f} +-1), {runts} runt(s)"))
    else:
        checks.append(("width", False, "no complete pulse (no falling edge after a rising one)"))
    checks.append(("scatter", rms < 200_000,
                   f"Pi clock {st['rate_ppm']:+.2f} ppm against the PPS, scatter {rms / 1e3:.1f} us RMS, "
                   f"max {st['scatter_max_ns'] / 1e3:.1f} us"))
    checks.append(("utc", max(abs(o) for o in offs) <= max_offset_ns,
                   f"offset from the UTC second by the Pi clock {st['offset_mean_ns'] / 1e6:+.3f} ms mean, "
                   f"{st['offset_min_ns'] / 1e6:+.3f} .. {st['offset_max_ns'] / 1e6:+.3f} ms "
                   f"(limit +-{max_offset_ns / 1e6:.0f} ms)"))
    return st, checks


def parse_t_sentence(line):
    """'<iso> $PGLNS,T,<time>,<unc ns>,<bias ns>,<drift ppt>,<holdover s>,<pps>,<edges>,<lates>,<offset ns>,
    <rejects>*hh' -> dict, or None.  Fields after <rejects> are ignored (later firmware may add some)."""
    i = line.find("$PGLNS,T,")
    if i < 0:
        return None
    f = line[i:].split("*")[0].split(",")
    try:
        return {"iso": line[:i].strip(), "time": f[2], "unc_ns": int(f[3]) if f[3] else None,
                "pps": f[7], "edges": int(f[8]), "lates": int(f[9]), "offset_ns": int(f[10])}
    except (IndexError, ValueError):
        return None


def last_t_state(path, tail_bytes=65536):
    """The newest $PGLNS,T line of a pi_monitor log (read only), parsed, or None."""
    try:
        with open(path, "rb") as fh:
            fh.seek(0, 2); fh.seek(max(0, fh.tell() - tail_bytes))
            lines = fh.read().decode("ascii", "replace").splitlines()
    except OSError:
        return None
    for ln in reversed(lines):
        t = parse_t_sentence(ln)
        if t:
            return t
    return None


def capture(chip, gpio, seconds, verbose=True):
    """[(t_ns, rising)] from the line for `seconds`, kernel timestamps on CLOCK_REALTIME; also the start level."""
    import gpiod
    from gpiod.line import Edge, Bias, Clock, Value
    cfg = {gpio: gpiod.LineSettings(edge_detection=Edge.BOTH, bias=Bias.PULL_DOWN, event_clock=Clock.REALTIME)}
    events = []
    with gpiod.request_lines(chip, consumer="pps_check", config=cfg) as req:
        level = req.get_value(gpio) == Value.ACTIVE
        end = time.monotonic() + seconds; last = None
        while time.monotonic() < end:
            if not req.wait_edge_events(dt.timedelta(seconds=0.5)):
                continue
            for ev in req.read_edge_events():
                rising = ev.event_type == ev.Type.RISING_EDGE
                events.append((ev.timestamp_ns, rising))
                if verbose and rising:
                    off = offset_from_second_ns(ev.timestamp_ns)
                    gap = "" if last is None else f"  +{(ev.timestamp_ns - last) / 1e9:.6f} s"
                    stamp = dt.datetime.fromtimestamp(ev.timestamp_ns / NS, dt.timezone.utc).strftime("%H:%M:%S.%f")
                    print(f"  edge {stamp} UTC  offset {off / 1e6:+8.3f} ms{gap}", flush=True)
                    last = ev.timestamp_ns
    return events, level


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--chip", default="/dev/gpiochip0", help="Pi 5: gpiochip0 = RP1, the 40-pin header")
    ap.add_argument("--gpio", type=int, default=18, help="BCM line number (18 = header pin 12)")
    ap.add_argument("--seconds", type=float, default=60.0)
    ap.add_argument("--idle", type=float, metavar="S", help="only check that the line stays low for S seconds")
    ap.add_argument("--width-ms", type=float, default=100.0, help="the receiver's pulse width (pps_width)")
    ap.add_argument("--max-offset-ms", type=float, default=20.0)
    ap.add_argument("--log", help="pi_monitor log to compare the receiver's edge count with (read only)")
    a = ap.parse_args(argv)
    secs = a.idle if a.idle is not None else a.seconds
    before = last_t_state(a.log) if a.log else None
    if before:
        print(f"receiver before: time {before['time']}, unc {before['unc_ns']} ns, pps {before['pps']}, "
              f"edges {before['edges']} ({before['iso']})")
    print(f"listening on {a.chip} line {a.gpio} for {secs:.0f} s ...", flush=True)
    try:
        events, level = capture(a.chip, a.gpio, secs, verbose=a.idle is None)
    except Exception as e:  # no gpiod, no permission, line busy
        print(f"cannot read {a.chip} line {a.gpio}: {e}")
        return 2
    if a.idle is not None:
        ok = not events and not level
        print(f"{'PASS' if ok else 'FAIL'}  idle   line {'high' if level else 'low'} at the start, "
              f"{len(events)} edge(s) in {secs:.0f} s")
        return 0 if ok else 1
    st, checks = analyse(events, width_ns=int(a.width_ms * 1e6), max_offset_ns=int(a.max_offset_ms * 1e6))
    if a.log:
        after = last_t_state(a.log)
        if before and after:
            rx = after["edges"] - before["edges"]
            # the log's T lines trail the edges by up to a second at each end
            checks.append(("count", abs(rx - st["edges"]) <= 2,
                           f"receiver counted {rx} edges, the Pi saw {st['edges']} (+-2 for the window ends)"))
        else:
            checks.append(("count", False, f"no $PGLNS,T line in {a.log}"))
    for name, ok, text in checks:
        print(f"{'PASS' if ok else 'FAIL'}  {name:<7} {text}")
    ok = all(c[1] for c in checks)
    print("RESULT:", "PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
