"""Tests for scripts/nmea_bridge.py (read-only COM port -> TCP/UDP NMEA re-server).

Run with:  python -m pytest -o addopts="" tests/test_nmea_bridge.py
No hardware: serial.Serial and the USB port inventory are replaced by a guard that fails the test;
the serial path runs on a fake port object, everything else on --replay files and loopback sockets.
"""
import io
import os
import random
import socket
import sys
import threading
import time
from types import SimpleNamespace

import pytest

_SCRIPTS = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "scripts")
if _SCRIPTS not in sys.path:
    sys.path.insert(0, _SCRIPTS)

import nmea_bridge as B   # noqa: E402
import nmea_map as NM     # noqa: E402
import nmea_sim as sim    # noqa: E402

TRUTH = (55.7522, 37.6156, 150.0)


@pytest.fixture(autouse=True)
def no_hardware(monkeypatch):
    def boom(*a, **k):
        raise AssertionError("a test tried to touch real hardware (COM port / USB inventory)")

    try:
        import serial
        import serial.tools.list_ports as lp

        monkeypatch.setattr(serial, "Serial", boom)
        monkeypatch.setattr(lp, "comports", boom)
    except ImportError:  # pragma: no cover
        pass
    yield


def S(body: str) -> bytes:
    return ("$%s*%s\r\n" % (body, NM.nmea_checksum(body))).encode("ascii")


def sim_stream(n_epochs=5, seed=3):
    """Simulator epochs (GL talker) retalked to the firmware's GN/GL mix, plus $PGLNS lines."""
    g = sim.GlonassSim(TRUTH, nofix=0, seed=seed, nsats=7)
    out = []
    for k in range(n_epochs):
        for s in g.epoch():
            body = s[1:s.index("*")]
            if not body.startswith("GLGSV"):
                body = "GN" + body[2:]
            out.append(S(body))
        out.append(S("PGLNS,S,%d,TRK,12,40,7,6,0,1" % k))
    return out


def wait_until(cond, timeout=5.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.005)
    return cond()


class Reader(threading.Thread):
    """A TCP client that reads everything into ``data``."""

    def __init__(self, port, rcvbuf=None, read=True):
        super().__init__(daemon=True)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        if rcvbuf:
            self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, rcvbuf)
        self.sock.connect(("127.0.0.1", port))
        self.sock.settimeout(0.2)
        self.data = bytearray()
        self.eof = False
        self.do_read = read
        self.stop = threading.Event()
        if read:
            self.start()

    def run(self):
        while not self.stop.is_set():
            try:
                chunk = self.sock.recv(65536)
            except socket.timeout:
                continue
            except OSError:
                break
            if not chunk:
                self.eof = True
                break
            self.data += chunk

    def close(self):
        self.stop.set()
        if self.do_read:
            self.join(2)
        self.sock.close()


# --------------------------------------------------------------------------- filtering

def test_clean_sentence_verdicts():
    gga = S("GNGGA,120000.00,5545.13,N,03736.93,E,1,07,1.0,150.0,M,14.0,M,,")
    assert B.clean_sentence(gga) == (B.OK, gga)
    # lower-case checksum digits accepted, re-emitted upper case
    low = gga[:-4] + gga[-4:-2].lower() + b"\r\n"
    assert B.clean_sentence(low) == (B.OK, gga)
    # LF-only and no terminator at all -> re-terminated with CR LF
    assert B.clean_sentence(gga[:-2] + b"\n") == (B.OK, gga)
    assert B.clean_sentence(gga[:-2]) == (B.OK, gga)
    # binary host frame / boot text in front, junk behind the checksum
    assert B.clean_sentence(b"\xa5\x5a\x01\x00\x10$\x00" + gga[:-2] + b"\x00\xff\r\n") == (B.OK, gga)
    assert B.clean_sentence(b"BIOS> boot " + gga) == (B.OK, gga)
    # damaged: wrong digits, one changed byte, missing checksum, non-printable byte in the body
    assert B.clean_sentence(gga[:-4] + b"00\r\n")[0] == B.BAD
    assert B.clean_sentence(gga.replace(b",N,", b",S,"))[0] == B.BAD
    assert B.clean_sentence(gga[:gga.index(b"*")] + b"\r\n")[0] == B.BAD
    assert B.clean_sentence(gga.replace(b"GNGGA,", b"GNGGA,\x01"))[0] == B.BAD
    assert B.clean_sentence(b"$*00\r\n")[0] == B.BAD                  # no address field
    # no '$' at all
    assert B.clean_sentence(b"LiteX BIOS v2023\r\n") == (B.NON_NMEA, None)
    assert B.clean_sentence(b"\xa5\x5a\x81\x04\x00\x00\x00\x00\x12\x34\n") == (B.NON_NMEA, None)


def test_proprietary_filter():
    pg = S("PGLNS,S,12,TRK,12,40,7,6,0,1")
    assert B.clean_sentence(pg) == (B.OK, pg)
    assert B.clean_sentence(pg, proprietary=False) == (B.PROPRIETARY, None)
    gsv = S("GLGSV,2,1,07,66,41,274,40,67,12,080,31,72,55,190,44,80,30,310,38")
    assert B.clean_sentence(gsv, proprietary=False) == (B.OK, gsv)


def test_line_splitter_chunking_and_overflow():
    sp = B.LineSplitter(max_line=64)
    assert sp.feed(b"$GNG") == []
    assert sp.feed(b"GA,1*00\r\n$GNR") == [b"$GNGGA,1*00\r\n"]
    assert sp.feed(b"MC\n") == [b"$GNRMC\n"]
    sp.feed(b"\x00" * 100)                                   # binary run without a newline
    assert sp.overflows == 1 and len(sp.buf) == 0
    sp.feed(b"\x00" * 70 + b"$GNV")                          # overflow keeps a starting sentence
    assert sp.overflows == 2 and bytes(sp.buf) == b"$GNV"
    assert sp.feed(b"TG*00\r\n") == [b"$GNVTG*00\r\n"]


def test_bridge_filters_a_mixed_stream_split_at_random_points(tmp_path):
    good = sim_stream(4)
    noise = [b"\r\n", b"LiteX BIOS\r\n", b"\xa5\x5a\x81\x04\x00\x01\x02\x03\n",
             good[0][:-4] + (b"01" if good[0][-4:-2] == b"00" else b"00") + b"\r\n"]    # bad checksum
    stream = b"".join(noise[:3]) + b"".join(good[:5]) + noise[3] + b"".join(good[5:])
    rng = random.Random(1)
    got, sink = [], []
    br = B.Bridge([sink.append], log_path=str(tmp_path / "b.log"))
    i = 0
    while i < len(stream):
        n = rng.randint(1, 40)
        got += br.feed(stream[i:i + n])
        i += n
    br.close()
    assert got == good and sink == good
    assert br.counts[B.OK] == len(good) and br.counts[B.BAD] == 1 and br.counts[B.NON_NMEA] == 3
    assert br.bytes_in == len(stream)
    # the log is nmea_map's replay format and replays to the same sentences
    replayed = [raw for _, raw in NM.iter_replay(str(tmp_path / "b.log"), 0, threading.Event())]
    assert replayed == good
    br2 = B.Bridge([], proprietary=False)
    kept = br2.feed(stream)
    assert kept == [s for s in good if not s.startswith(b"$P")] and br2.counts[B.PROPRIETARY] == 4


# --------------------------------------------------------------------------- serial source (fake port)

class FakeSerial:
    """Serves ``script`` (a list of bytes chunks; an Exception instance raises) and records misuse."""

    instances = []
    scripts = []

    def __init__(self, port, baud, timeout=None, **kw):
        self.port, self._baud, self._timeout = port, baud, timeout
        self.ctor_kwargs = dict(kw, timeout=timeout)
        self.setattr_log = []
        self.writes = []
        self.closed = False
        self.script = list(FakeSerial.scripts.pop(0)) if FakeSerial.scripts else []
        FakeSerial.instances.append(self)
        if self.script and isinstance(self.script[0], BaseException) and getattr(self.script[0], "on_open", False):
            raise self.script.pop(0)

    # any reassignment of timeout / baudrate on the open port is the bug this guards against
    timeout = property(lambda self: self._timeout, lambda self, v: self.setattr_log.append(("timeout", v)))
    baudrate = property(lambda self: self._baud, lambda self, v: self.setattr_log.append(("baudrate", v)))

    @property
    def in_waiting(self):
        if self.script and isinstance(self.script[0], bytes):
            return len(self.script[0])
        return 0

    def read(self, n=1):
        if not self.script:
            time.sleep(0.01)
            return b""
        item = self.script.pop(0)
        if isinstance(item, BaseException):
            raise item
        if len(item) > n:
            self.script.insert(0, item[n:])
            item = item[:n]
        return item

    def write(self, data):
        self.writes.append(data)
        raise AssertionError("the bridge wrote to the receiver's port")

    def close(self):
        self.closed = True


@pytest.fixture
def fake_serial():
    FakeSerial.instances, FakeSerial.scripts = [], []
    yield FakeSerial
    FakeSerial.instances, FakeSerial.scripts = [], []


def test_serial_opened_once_with_fixed_timeout_and_reopened_after_error(fake_serial):
    good = sim_stream(2)
    first, second = b"".join(good[:6]), b"".join(good[6:])
    fake_serial.scripts = [[first[:50], first[50:], OSError("device re-enumerated")], [second]]
    stop = threading.Event()
    status = []
    br = B.Bridge()
    got = []
    for chunk in B.iter_serial_chunks("COM99", 1_000_000, stop, status.append, serial_factory=fake_serial,
                                      retry_s=0.05):
        got += br.feed(chunk)
        if len(got) == len(good):
            stop.set()
    assert got == good
    assert len(fake_serial.instances) == 2 and all(s.closed for s in fake_serial.instances)
    for s in fake_serial.instances:
        assert s._baud == 1_000_000 and s.ctor_kwargs == {"timeout": B.SERIAL_TIMEOUT_S}
        assert s.setattr_log == [] and s.writes == []
    assert any("re-enumerated" in m for m in status)


def test_busy_port_on_first_open_is_reported_not_retried(fake_serial):
    exc = OSError("could not open port 'COM5': PermissionError(13, 'Access is denied.', None, 5)")
    exc.on_open = True
    fake_serial.scripts = [[exc]]
    with pytest.raises(B.PortBusy, match="held by another program"):
        list(B.iter_serial_chunks("COM5", 1_000_000, threading.Event(), serial_factory=fake_serial))
    assert len(fake_serial.instances) == 1


def test_port_auto_uses_the_stm32_vid_pid(fake_serial, capsys):
    ports = [SimpleNamespace(device="COM7", vid=0x0403, pid=0x6001, description="a USB-UART dongle"),
             SimpleNamespace(device="COM5", vid=0x1209, pid=0x0001, description="the carrier's STM32")]
    args = B.build_parser().parse_args(["--tcp-port", "0", "--status-every", "0"])
    app = B.App(args, serial_factory=fake_serial, comports=ports).start()
    try:
        # the default --baud is the receiver's (glonass/host_proto.py RECEIVER_BAUD), what viewers open too
        assert app.port == "COM5" and "serial COM5 @ 115200 baud" in app.source_desc
    finally:
        app.close()
    args = B.build_parser().parse_args(["--tcp-port", "0"])
    with pytest.raises(SystemExit, match="1209:0001"):
        B.App(args, serial_factory=fake_serial, comports=ports[:1]).start()


# --------------------------------------------------------------------------- TCP / UDP outputs

def test_tcp_fanout_to_many_clients_and_client_input_is_discarded(fake_serial):
    good = sim_stream(3)
    fake_serial.scripts = [[b"BIOS junk\r\n"] + [bytes(s) for s in good]]
    args = B.build_parser().parse_args(["--port", "COM99", "--tcp-port", "0", "--status-every", "0",
                                        "--wait-client", "5"])
    app = B.App(args, serial_factory=fake_serial, out=io.StringIO()).start()
    readers = []
    try:
        readers = [Reader(app.tcp.port) for _ in range(3)]
        assert wait_until(lambda: app.tcp.client_count == 3)
        # viewer polls (PyGPSClient $PQTMVERNO, a UBX MON-VER poll, gpsd ?WATCH) must never reach the port
        poll = b"$PQTMVERNO*58\r\n\xb5\x62\x0a\x04\x00\x00\x0e\x34?WATCH={};\n"
        for r in readers:
            r.sock.sendall(poll)
        th = threading.Thread(target=app.run, daemon=True)
        th.start()
        total = sum(len(s) for s in good)
        assert wait_until(lambda: all(len(r.data) >= total for r in readers))
        assert wait_until(lambda: app.tcp.stats["input_discarded"] == 3 * len(poll))
        app.stop.set()
        th.join(3)
        for r in readers:
            assert bytes(r.data) == b"".join(good)
        assert fake_serial.instances[0].writes == [] and fake_serial.instances[0].setattr_log == []
    finally:
        for r in readers:
            r.close()
        app.close()


def test_slow_client_is_dropped_without_blocking_the_reader():
    fan = B.TcpFanout("127.0.0.1", 0, max_backlog=16 * 1024, sndbuf=4096)
    good = slow = None
    try:
        good = Reader(fan.port)
        slow = Reader(fan.port, rcvbuf=4096, read=False)      # connected, never reads
        assert wait_until(lambda: fan.client_count == 2)
        chunk = (S("GNGGA,120000.00,5545.13,N,03736.93,E,1,07,1.0,150.0,M,14.0,M,,") * 50)[:4000]
        sent, worst = 0, 0.0
        for _ in range(4000):
            t0 = time.perf_counter()
            fan.write(chunk)
            worst = max(worst, time.perf_counter() - t0)
            sent += len(chunk)
            assert wait_until(lambda: len(good.data) >= sent), "the reading client fell behind"
            if fan.stats["dropped_slow"]:
                break
        assert fan.stats["dropped_slow"] == 1
        assert wait_until(lambda: fan.client_count == 1)
        assert worst < 0.25                                   # write() never waited on the stuck client
        # the good client still gets everything afterwards
        fan.write(b"$TAIL*00\r\n")
        assert wait_until(lambda: bytes(good.data).endswith(b"$TAIL*00\r\n"))
        assert len(good.data) == sent + 10
    finally:
        for r in (good, slow):
            if r is not None:
                r.close()
        fan.close()


def test_client_disconnect_is_noticed():
    fan = B.TcpFanout("127.0.0.1", 0)
    try:
        r = Reader(fan.port)
        assert wait_until(lambda: fan.client_count == 1)
        r.close()
        assert wait_until(lambda: fan.client_count == 0)
        fan.write(b"$GNVTG*00\r\n")                             # no clients: harmless
    finally:
        fan.close()


def test_udp_one_datagram_per_sentence():
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.bind(("127.0.0.1", 0))
    rx.settimeout(2)
    udp = B.UdpSender("127.0.0.1", rx.getsockname()[1])
    good = sim_stream(1)
    try:
        br = B.Bridge([udp.write], proprietary=False)
        br.feed(b"".join(good))
        want = [s for s in good if not s.startswith(b"$P")]
        got = [rx.recvfrom(2048)[0] for _ in want]
        assert got == want and udp.sent == len(want) and udp.errors == 0
    finally:
        udp.close()
        rx.close()


# --------------------------------------------------------------------------- CLI end to end (replay)

def write_log(path, sentences):
    """A recorded stream as --log writes it, '<UTC ISO>\\t<sentence>' lines, with a comment on top and a broken one."""
    with open(path, "w", encoding="ascii", newline="\n") as fh:
        fh.write("# a comment line\n")
        for k, s in enumerate(sentences):
            fh.write("2026-09-30T12:00:%02d.000Z\t%s\n" % (k % 60, s.decode("ascii").rstrip()))
            if k == 2:
                fh.write("2026-09-30T12:00:02.500Z\t$GNGGA,broken*00\n")


def test_replay_cli_serves_tcp_udp_and_log(tmp_path, capsys):
    good = sim_stream(3)
    src, log = tmp_path / "nmea.log", tmp_path / "out.log"
    write_log(src, good)
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.bind(("127.0.0.1", 0))
    rx.settimeout(2)
    args = B.build_parser().parse_args([
        "--replay", str(src), "--speed", "0", "--tcp-port", "0", "--udp", "127.0.0.1:%d" % rx.getsockname()[1],
        "--no-proprietary", "--log", str(log), "--status-every", "0", "--wait-client", "5"])
    app = B.App(args).start()
    r = None
    try:
        r = Reader(app.tcp.port)
        assert app.run() == 0
        want = [s for s in good if not s.startswith(b"$P")]
        assert wait_until(lambda: bytes(r.data) == b"".join(want))
        assert [rx.recvfrom(2048)[0] for _ in want] == want
        assert app.bridge.counts[B.BAD] == 1 and app.bridge.counts[B.PROPRIETARY] == 3
    finally:
        if r is not None:
            r.close()
        app.close()
        rx.close()
    replayed = [raw for _, raw in NM.iter_replay(str(log), 0, threading.Event())]
    assert replayed == want
    err = capsys.readouterr().err
    assert "tcp://127.0.0.1:%d" % app.tcp.port in err and "nmea_map.py --tcp 127.0.0.1:" in err


def test_main_replay_exits_when_the_file_ends(tmp_path):
    src = tmp_path / "n.nmea"
    src.write_bytes(b"".join(sim_stream(2)))
    t0 = time.monotonic()
    assert B.main(["--replay", str(src), "--speed", "0", "--tcp-port", "0", "--status-every", "0"]) == 0
    assert time.monotonic() - t0 < 10
    with pytest.raises(SystemExit):
        B.main(["--replay", str(tmp_path / "missing.log"), "--tcp-port", "0"])


def test_second_bridge_on_the_same_port_is_refused():
    fan = B.TcpFanout("127.0.0.1", 0)
    try:
        with pytest.raises(OSError):
            B.TcpFanout("127.0.0.1", fan.port)
    finally:
        fan.close()


def test_map_command_and_banner():
    cmd = B.map_command("0.0.0.0", 10110, truth="55.75,37.61,150", http="127.0.0.1:0", python="py")
    assert cmd[0] == "py" and cmd[1].endswith("nmea_map.py")
    assert cmd[2:] == ["--tcp", "127.0.0.1:10110", "--no-log", "--open", "--truth", "55.75,37.61,150",
                       "--http", "127.0.0.1:0"]
    b = B.banner("serial COM5 @ 115200 baud", "127.0.0.1", 10110)
    assert "tcp://127.0.0.1:10110" in b and "PyGPSClient" in b and "WARNING" not in b
    assert "WARNING" in B.banner("x", "0.0.0.0", 10110)
    assert B.split_hostport("192.168.1.255:10110") == ("192.168.1.255", 10110)
    with pytest.raises(Exception):
        B.split_hostport("nohostport")
