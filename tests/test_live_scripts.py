"""The scripts that log a running receiver and work on its logs.

scripts/pi_monitor.py (the Raspberry Pi logger that also re-applies register 0x59 ALT_HOLD_CM),
scripts/resolve_log.py (re-solves logged $PGLNS,Q/R/O epochs with glonass/pvt.py and broadcast orbits),
scripts/live_log_plots.py (timeline / statistics figures) and scripts/nmea_tcp_feed.py (serves the logger's
NMEA to a remote viewer).  No serial port, board or network beyond 127.0.0.1 is touched.
"""
from __future__ import annotations

import importlib.util
import io
import math
import socket
import sys
import threading
import time
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[1]
DATA = REPO / "tests" / "data"
sys.path.insert(0, str(REPO))

from glonass import host_proto as HP  # noqa: E402
from glonass import pvt  # noqa: E402
from glonass.rinex_nav import read_glonass_nav  # noqa: E402


def _load(name):
    spec = importlib.util.spec_from_file_location(name, REPO / "scripts" / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _nmea(body: str) -> str:
    cs = 0
    for ch in body:
        cs ^= ord(ch)
    return f"${body}*{cs:02X}"


class FakeSerial:
    def __init__(self, chunks=()):
        self.chunks = list(chunks)
        self.written = bytearray()

    def read(self, n):
        return self.chunks.pop(0) if self.chunks else b""

    def write(self, data):
        self.written += data


def _frames(data: bytes):
    dec = HP.FrameDecoder()
    return list(dec.feed(bytes(data)))


# ------------------------------------------------------------------------------------- pi_monitor
@pytest.fixture
def mon(tmp_path, monkeypatch):
    m = _load("pi_monitor")
    monkeypatch.setattr(m, "HOME", str(tmp_path))
    monkeypatch.setattr(m, "ALT_FILE", str(tmp_path / "ALT_HOLD_CM"))
    monkeypatch.setattr(m.time, "sleep", lambda s: None)
    (tmp_path / "logs").mkdir()
    return m


def test_monitor_reapplies_the_altitude_hold_after_a_reboot(mon, tmp_path):
    (tmp_path / "ALT_HOLD_CM").write_text("62000\n")
    s, f = FakeSerial(), io.StringIO()
    pending = {0x07: 12, 0x59: 0x80000000}   # boot value: no hold
    mon.poll(s, pending, f)
    frames = _frames(s.written)
    writes = [HP.parse_reg_write(fr.payload) for fr in frames if fr.type == HP.TYPE_REG_WRITE]
    reads = [fr.payload[0] for fr in frames if fr.type == HP.TYPE_REG_READ]
    assert writes == [(0x59, 62000)]
    assert reads == [a for a, _n in mon.REGS]       # and the next poll is requested
    log = f.getvalue()
    assert "REG up=12" in log and "alt_hold=2147483648" in log and "MON alt_hold set 62000 cm" in log
    assert pending == {}

    # the receiver already holds it: no write; a negative height (cm, two's complement) is kept signed
    s2, f2 = FakeSerial(), io.StringIO()
    mon.poll(s2, {0x59: 62000}, f2)
    assert not [fr for fr in _frames(s2.written) if fr.type == HP.TYPE_REG_WRITE]
    (tmp_path / "ALT_HOLD_CM").write_text("-2500")
    s3, f3 = FakeSerial(), io.StringIO()
    mon.poll(s3, {0x59: 0x80000000}, f3)
    assert [HP.parse_reg_write(fr.payload) for fr in _frames(s3.written)
            if fr.type == HP.TYPE_REG_WRITE] == [(0x59, (-2500) & 0xFFFFFFFF)]
    assert "MON alt_hold set -2500 cm" in f3.getvalue()


def test_monitor_without_a_hold_file_writes_nothing(mon):
    s, f = FakeSerial(), io.StringIO()
    mon.poll(s, {0x59: 0x80000000}, f)
    assert not [fr for fr in _frames(s.written) if fr.type == HP.TYPE_REG_WRITE]


def test_monitor_session_logs_sentences_and_register_answers(mon, tmp_path, monkeypatch):
    gga = _nmea("GNGGA,103038.34,4908.752000,N,01252.874000,E,1,03,38.9,620.6,M,45.4,M,,")
    chunks = [(gga + "\r\n").encode()[:20], (gga + "\r\n").encode()[20:],
              HP.encode_reg_read_reply(0x42, 7) + b"junk", b"", b""]
    clock = iter(range(0, 10_000, 3))
    monkeypatch.setattr(mon.time, "time", lambda: float(next(clock)))
    s = FakeSerial(chunks)
    with open(mon.log_name(), "a", buffering=1) as f:
        n = iter(range(8))
        f = mon.session(s, f, stop=lambda: next(n) >= 7)
    text = Path(mon.log_name()).read_text()
    assert f" {gga}\n" in text                       # the split sentence, re-assembled, time-stamped
    assert "REG " in text and "fixes=7" in text      # the reply is logged at the next poll


# ------------------------------------------------------------------------------------- resolve_log
def _epoch_lines(ms, t_rx, obs, status=0, aided=0, pdop=27):
    def split(t):
        s = int(math.floor(t))
        return f"{s},{int(round((t - s) * 1e9)):09d}"
    lines = [_nmea(f"PGLNS,Q,{ms},{status},5,{len(obs)},{len(obs)},0,0,{split(t_rx)},{pdop},{aided}")]
    for i, o in enumerate(obs):
        k = o.k if o.k is not None else 0
        lines.append(_nmea(f"PGLNS,O,{ms + 2 + 2 * i},{o.slot},{'+' if k >= 0 else '-'}{abs(k)},"
                           f"{split(o.transmit_time_s)},{int(round((o.cn0_dbhz or 45) * 10))},"
                           f"{int(round((o.doppler_hz or 0) * 10))}"))
    return lines


def test_resolve_log_reproduces_a_synthetic_epoch(tmp_path, capsys):
    rl = _load("resolve_log")
    ephall = read_glonass_nav(DATA / "glonass_brdc_2026263_1815_all.rnx")[1]
    t = 77100.0
    site = pvt.geodetic_to_ecef(math.radians(49.1442), math.radians(12.8789), 666.0)
    ep = pvt.synthesize_observations(ephall, site, t, rx_clock_bias_s=0.0123, as_transmit_time=True,
                                     elevation_mask_deg=10.0)
    obs = ep.observations
    # a 3D attempt that failed (status 2) and its height-aided retry 1 ms later are one epoch
    lines = _epoch_lines(1000, ep.receiver_time_s, obs, status=2)[:1] + _epoch_lines(
        1001, ep.receiver_time_s, obs, status=0)
    log = tmp_path / "monitor.log"
    log.write_text("".join(f"2026-09-20T18:15:00.000 {ln}\n" for ln in lines))
    eps = rl.parse(log)
    assert list(eps) == [1000] and eps[1000]["Q"][1] == "0" and len(eps[1000]["O"]) == len(obs)
    o0 = eps[1000]["O"][0]
    assert o0[0] == obs[0].slot and abs(o0[2] - obs[0].transmit_time_s) < 1e-9

    rl.main([str(log), str(DATA / "glonass_brdc_2026263_1815_all.rnx"), "--near", "49.1442,12.8789"])
    out = capsys.readouterr().out
    line3d = [ln for ln in out.splitlines() if "py 3D:" in ln][0]
    assert "OK" in line3d and "0.00 km from --near" in line3d and "bias 12300.0 us" in line3d, out


# ---------------------------------------------------------------------------------- live_log_plots
def test_live_log_plots_on_a_synthetic_log(tmp_path, capsys):
    pytest.importorskip("matplotlib", reason="matplotlib not installed")
    lp = _load("live_log_plots")
    rows = []
    for i in range(240):
        t = f"2026-10-25T10:{30 + i // 60:02d}:{i % 60:02d}.500"
        up = i + 1 if i < 120 else i - 119              # a restart at i = 120
        fix = 30 <= i < 100 or 150 <= i < 200
        mode = "F" if fix else ("A+1" if i % 50 < 10 else "T")
        rows.append(f"{t} {_nmea(f'PGLNS,S,{up},{mode},45,300,3,{3 if fix else 0},0,-')}")
        if fix:
            rows.append(f"{t} {_nmea('GNGGA,103038.34,4908.652000,N,01252.734000,E,1,03,2.5,620.6,M,45.4,M,,')}")
            rows.append(f"{t} {_nmea('GNGSA,A,' + ('3' if i < 60 else '2') + ',81,66,88,,,,,,,,,,2.6,2.5,1.0')}")
        rows.append(f"{t} {_nmea('GLGSV,1,1,03,81,,,45,66,,,41,88,,,38')}")
    log = tmp_path / "monitor.log"
    log.write_text("\n".join(rows) + "\n")
    lp.main([str(log), str(tmp_path / "out")])
    out = capsys.readouterr().out
    assert (tmp_path / "out" / "live_timeline.png").stat().st_size > 10_000
    assert (tmp_path / "out" / "live_stats.png").stat().st_size > 10_000
    assert "fixes: 120 (2D 90, 3D 30)" in out and "1 restarts" in out and "R17" in out


# ---------------------------------------------------------------------------------- nmea_tcp_feed
def test_tcp_feed_streams_new_lines_and_follows_the_next_day(tmp_path, monkeypatch):
    fd = _load("nmea_tcp_feed")
    logs = tmp_path / "logs"
    logs.mkdir()
    monkeypatch.setattr(fd, "LOGS", str(logs))
    day1 = logs / "monitor_20261025.log"
    old = _nmea("GNGGA,235958.00,,,,,0,00,,,M,,M,,")
    day1.write_text(f"2026-10-25T23:59:58.000 {old}\n")
    fd.start()                                       # follows day1 from its current end
    srv = socket.create_server(("127.0.0.1", 0))
    threading.Thread(target=fd.accept_loop, args=(srv,), daemon=True).start()
    c = socket.create_connection(srv.getsockname(), timeout=5)
    c.settimeout(5)
    time.sleep(0.5)

    def received(want, limit=8.0):
        buf, t0 = b"", time.time()
        while want.encode() not in buf and time.time() - t0 < limit:
            try:
                buf += c.recv(4096)
            except socket.timeout:
                break
        return buf.decode()

    new1 = _nmea("GNGGA,235959.00,4908.6,N,01252.7,E,1,03,2.5,620.6,M,45.4,M,,")
    with open(day1, "a") as f:
        f.write(f"2026-10-25T23:59:59.000 {new1}\nMON not a sentence\n")
    got = received(new1)
    assert new1 in got and old not in got and "MON" not in got
    day2 = logs / "monitor_20261026.log"
    new2 = _nmea("GNGGA,000000.00,4908.6,N,01252.7,E,1,03,2.5,620.6,M,45.4,M,,")
    day2.write_text(f"2026-10-26T00:00:00.000 {new2}\n")   # the next day's file, read from its start
    assert new2 in received(new2)
    c.close()


def test_tcp_feed_drops_viewers_that_left_while_the_log_is_quiet(tmp_path, monkeypatch):
    """Viewers that hang up are dropped without waiting for a line to send; one that sends something (a poll) stays.
    (With the log quiet, a viewer that keeps reconnecting would otherwise leave one dead connection per attempt until
    accept() fails with 'Too many open files'.)"""
    fd = _load("nmea_tcp_feed")
    logs = tmp_path / "logs"
    logs.mkdir()
    monkeypatch.setattr(fd, "LOGS", str(logs))
    monkeypatch.setattr(fd, "PRUNE_S", 0.2)
    (logs / "monitor_20261106.log").write_text("")
    fd.start()
    srv = socket.create_server(("127.0.0.1", 0))
    threading.Thread(target=fd.accept_loop, args=(srv,), daemon=True).start()

    def wait_for(n):
        t0 = time.time()
        while len(fd.clients) != n and time.time() - t0 < 5:
            time.sleep(0.05)
        return len(fd.clients)

    gone = [socket.create_connection(srv.getsockname(), timeout=5) for _ in range(20)]
    stay = socket.create_connection(srv.getsockname(), timeout=5)
    talker = socket.create_connection(srv.getsockname(), timeout=5)
    talker.sendall(b"$PUBX,00*33\r\n")
    assert wait_for(22) == 22
    for c in gone:
        c.close()
    assert wait_for(2) == 2                      # nothing was broadcast, and the 20 that left are gone
    stay.close()
    talker.close()
