#!/usr/bin/env python
"""Read-only NMEA bridge: opens the receiver's COM port once and re-serves the sentences on TCP/UDP.

    python scripts/nmea_bridge.py [--port auto|COMx] [--baud 115200]
                                  [--host 127.0.0.1] [--tcp-port 10110] [--udp HOST:PORT]
                                  [--no-proprietary] [--log FILE] [--also-map [--truth LAT,LON[,ALT]]]
    python scripts/nmea_bridge.py --replay nmea.log [--speed 1] ...     (no board needed)

Why: the receiver talks plain NMEA at 115,200 baud, so most GNSS viewers can open its port directly.
But only one program can have a Windows COM port open.  This bridge is that program when you want
several viewers at once, or a viewer that reads NMEA over TCP/UDP: any number of them can connect to
``tcp://127.0.0.1:10110`` (the usual NMEA-over-IP port) at the same time -- PyGPSClient (socket
client), ``scripts/nmea_map.py --tcp``, u-center, 4river NMEA Monitor, OpenCPN, ...  It also keeps
viewer polls off the board.

Behaviour
  * Serial: ``--port auto`` = the carrier's STM32 (USB VID:PID 1209:0001).  Baud and read timeout are
    set ONCE when the port is opened and never reassigned: with some USB-UART bridges every
    SetCommState on the open port drops bytes.  After an I/O error the port is closed and re-opened
    (the STM32 re-enumerates when the board is powered again).
  * Read-only: nothing is ever written to the port.  Bytes that clients send (viewer polls such as
    PyGPSClient's $PQTMVERNO, u-center's UBX polls, gpsd's ?WATCH) are read and thrown away.
  * Only checksum-valid, printable NMEA 0183 sentences are forwarded, re-terminated with CR LF.
    Boot text, binary host-protocol frames (A5 5A ...) and damaged lines are always dropped.
    ``--no-proprietary`` also drops proprietary sentences ($P..., i.e. the receiver's $PGLNS
    status/debug lines).
  * TCP: every client gets every sentence.  A client whose unsent backlog grows past
    ``--max-backlog`` bytes (it stopped reading) is disconnected; the reader never waits on a client.
  * UDP (``--udp HOST:PORT``): one datagram per sentence sent to HOST:PORT (a broadcast address is
    allowed), for programs that listen for NMEA datagrams.
  * ``--replay FILE`` plays a recorded stream instead of the port (nmea_map.py --log format, or plain
    NMEA; anything before the '$' on a line is ignored).  Playback is paced by the
    GGA/RMC/ZDA timestamps; ``--speed N`` plays N times faster, 0 = as fast as possible.  The bridge
    exits when the file ends.
  * ``--log FILE`` appends ``<host UTC ISO time>\\t<sentence>`` lines (the nmea_map.py --replay format).
  * ``--also-map`` also starts scripts/nmea_map.py --tcp on this bridge (browser map, sky plot, C/N0).

stdlib + pyserial only.  pyserial is imported only for a serial source.
"""
from __future__ import annotations

import argparse
import collections
import datetime as _dt
import os
import re
import select
import socket
import subprocess
import sys
import threading
import time

SCRIPTS = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(SCRIPTS)
if SCRIPTS not in sys.path:
    sys.path.insert(0, SCRIPTS)

import nmea_map as NM  # noqa: E402  (stdlib only at import: checksum + replay reader)

DEFAULT_BAUD = NM.DEFAULT_BAUD    # 115200 = glonass/host_proto.py RECEIVER_BAUD
DEFAULT_HOST = "127.0.0.1"
DEFAULT_TCP_PORT = 10110          # conventional NMEA-over-IP port
DEFAULT_MAX_BACKLOG = 64 * 1024   # ~100 one-second epochs of unsent data per client
SERIAL_TIMEOUT_S = 0.05           # the only read timeout; set at open, never reassigned
SERIAL_RETRY_S = 2.0
MAX_LINE = 4096                   # a longer run without a newline is binary junk

# '$' + body (printable ASCII except '$' and '*') + '*' + two hex digits
_SENTENCE_RE = re.compile(rb"\$([\x20-\x23\x25-\x29\x2B-\x7E]+?)\*([0-9A-Fa-f]{2})")
_ADDR_RE = re.compile(rb"[A-Z][A-Z0-9]{2,15}")

OK, PROPRIETARY, BAD, NON_NMEA = "ok", "proprietary", "bad", "non_nmea"


# --------------------------------------------------------------------------- filtering

def clean_sentence(line: bytes, proprietary: bool = True):
    """Classify one received line.  Returns ``(verdict, sentence_or_None)``.

    ``verdict`` is OK (the sentence is returned as ``b"$...*HH\\r\\n"``), PROPRIETARY (a valid $P...
    sentence dropped because ``proprietary`` is False), BAD (a '$' was seen but no checksum-valid
    sentence) or NON_NMEA (no '$' at all: boot text, binary frames).  Bytes before the '$' and after
    the checksum are discarded, so a sentence behind a binary frame on the same line still gets out.
    """
    for m in _SENTENCE_RE.finditer(line):
        body, given = m.group(1), m.group(2).upper()
        if NM.nmea_checksum(body.decode("ascii")).encode("ascii") != given:
            continue
        if not _ADDR_RE.fullmatch(body.split(b",", 1)[0]):
            continue
        if not proprietary and body.startswith(b"P"):
            return PROPRIETARY, None
        return OK, b"$" + body + b"*" + given + b"\r\n"
    return (BAD if b"$" in line else NON_NMEA), None


class LineSplitter:
    """Bytes in, complete ``\\n``-terminated lines out; runaway binary without newlines is discarded."""

    def __init__(self, max_line: int = MAX_LINE):
        self.max_line = max_line
        self.buf = bytearray()
        self.overflows = 0

    def feed(self, data: bytes) -> list[bytes]:
        self.buf += data
        out = []
        while True:
            i = self.buf.find(b"\n")
            if i < 0:
                break
            out.append(bytes(self.buf[:i + 1]))
            del self.buf[:i + 1]
        if len(self.buf) > self.max_line:
            self.overflows += 1
            j = self.buf.rfind(b"$")               # keep a sentence that may be starting
            self.buf = self.buf[j:] if j >= 0 and len(self.buf) - j <= 128 else bytearray()
        return out


# --------------------------------------------------------------------------- outputs

class _Client:
    __slots__ = ("sock", "addr", "out", "dead")

    def __init__(self, sock, addr):
        self.sock, self.addr = sock, addr
        self.out = bytearray()
        self.dead = None                      # reason string once it must be closed


class TcpFanout:
    """TCP server that sends every ``write()`` to every client from one select() thread.

    ``write`` only appends to per-client buffers, so it never blocks.  A client whose buffer would
    exceed ``max_backlog`` is dropped.  Whatever clients send is read and discarded.
    ``sndbuf`` (bytes) shrinks the kernel send buffer of accepted sockets (tests).
    """

    def __init__(self, host=DEFAULT_HOST, port=DEFAULT_TCP_PORT, max_backlog=DEFAULT_MAX_BACKLOG,
                 log=lambda msg: None, sndbuf=None):
        self.max_backlog = max_backlog
        self.log = log
        self.sndbuf = sndbuf
        self.srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        # Windows: no option.  Its default already refuses a second listener on the port, while
        # SO_REUSEADDR would let one bind silently and SO_EXCLUSIVEADDRUSE can block a restart
        # while old connections sit in TIME_WAIT.  POSIX: the usual server SO_REUSEADDR.
        if os.name != "nt":
            self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.srv.bind((host, port))
        self.srv.listen(16)
        self.srv.setblocking(False)
        self.host, self.port = host, self.srv.getsockname()[1]
        self._wake_r, self._wake_w = socket.socketpair()
        self._wake_r.setblocking(False)
        self._wake_w.setblocking(False)
        self._lock = threading.Lock()
        self._clients: dict = {}
        self.stats = collections.Counter()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._loop, name="nmea-bridge-tcp", daemon=True)
        self._thread.start()

    @property
    def client_count(self) -> int:
        with self._lock:
            return sum(1 for c in self._clients.values() if not c.dead)

    def backlog(self) -> int:
        with self._lock:
            return sum(len(c.out) for c in self._clients.values() if not c.dead)

    def write(self, data: bytes) -> None:
        with self._lock:
            for c in self._clients.values():
                if c.dead:
                    continue
                if len(c.out) + len(data) > self.max_backlog:
                    c.dead = "slow (backlog over %d bytes)" % self.max_backlog
                    self.stats["dropped_slow"] += 1
                    continue
                c.out += data
        self._wake()

    def flush(self, timeout: float = 2.0) -> bool:
        """Wait until every live client's buffer is sent (or ``timeout``)."""
        end = time.monotonic() + timeout
        while self.backlog() and time.monotonic() < end:
            time.sleep(0.01)
        return not self.backlog()

    def _wake(self):
        try:
            self._wake_w.send(b"x")
        except OSError:                       # buffer full: a wake-up is already pending
            pass

    def _close_client(self, c: _Client):
        self._clients.pop(c.sock, None)
        try:
            c.sock.close()
        except OSError:
            pass
        self.log("client %s:%d disconnected: %s" % (c.addr[0], c.addr[1], c.dead))

    def _loop(self):
        while not self._stop.is_set():
            with self._lock:
                for c in [c for c in self._clients.values() if c.dead]:
                    self._close_client(c)
                rlist = [self.srv, self._wake_r] + list(self._clients)
                wlist = [s for s, c in self._clients.items() if c.out]
            try:
                readable, writable, _ = select.select(rlist, wlist, [], 0.5)
            except OSError:
                continue
            for s in readable:
                if s is self.srv:
                    self._accept()
                elif s is self._wake_r:
                    try:
                        while s.recv(4096):
                            pass
                    except OSError:
                        pass
                else:
                    self._discard_input(s)
            if writable:
                with self._lock:
                    for s in writable:
                        c = self._clients.get(s)
                        if c is None or c.dead or not c.out:
                            continue
                        try:
                            n = s.send(c.out)
                            del c.out[:n]
                            self.stats["bytes_sent"] += n
                        except (BlockingIOError, InterruptedError):
                            pass
                        except OSError as exc:
                            c.dead = "send failed (%s)" % exc

    def _accept(self):
        while True:
            try:
                s, addr = self.srv.accept()
            except (BlockingIOError, InterruptedError):
                return
            except OSError:
                return
            s.setblocking(False)
            try:
                s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                if self.sndbuf:
                    s.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, self.sndbuf)
            except OSError:
                pass
            with self._lock:
                self._clients[s] = _Client(s, addr)
            self.stats["accepted"] += 1
            self.log("client %s:%d connected" % addr[:2])

    def _discard_input(self, s):
        with self._lock:
            c = self._clients.get(s)
        if c is None:
            return
        try:
            data = s.recv(4096)
        except (BlockingIOError, InterruptedError):
            return
        except OSError as exc:
            c.dead = "recv failed (%s)" % exc
            return
        if not data:
            c.dead = "closed by client"
            self.stats["closed"] += 1
        else:
            self.stats["input_discarded"] += len(data)     # read-only: never reaches the port

    def close(self):
        self._stop.set()
        self._wake()
        self._thread.join(2.0)
        with self._lock:
            for c in list(self._clients.values()):
                try:
                    c.sock.close()
                except OSError:
                    pass
            self._clients.clear()
        for s in (self.srv, self._wake_r, self._wake_w):
            try:
                s.close()
            except OSError:
                pass


class UdpSender:
    """One datagram per sentence to (host, port); a broadcast address is allowed."""

    def __init__(self, host: str, port: int):
        self.addr = (host, port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        self.sent = 0
        self.errors = 0

    def write(self, data: bytes) -> None:
        try:
            self.sock.sendto(data, self.addr)
            self.sent += 1
        except OSError:                       # no listener / network down: keep going
            self.errors += 1

    def close(self):
        self.sock.close()


# --------------------------------------------------------------------------- sources

class PortBusy(RuntimeError):
    """The COM port is open in another program (Windows lets only one program open it)."""


def _is_busy(exc: BaseException) -> bool:
    t = "%r %s" % (exc, exc)
    return isinstance(exc, PermissionError) or any(
        k in t for k in ("PermissionError", "Access is denied", "WinError 5", "Errno 13", "EBUSY", "busy"))


def iter_serial_chunks(port: str, baud: int, stop: threading.Event, status=lambda s: None,
                       serial_factory=None, retry_s: float = SERIAL_RETRY_S):
    """Yield raw byte chunks from a serial port.

    The port is opened with ``timeout=SERIAL_TIMEOUT_S`` and nothing on the open port is ever
    reassigned (no ``ser.timeout`` / ``ser.baudrate`` writes: pyserial's setters re-run SetCommState,
    and some USB-UART bridges then drop buffered bytes) and nothing is ever written.  An I/O error closes the
    port and re-opens it after ``retry_s``; a busy port on the FIRST open raises :class:`PortBusy`.
    ``serial_factory(port, baud, timeout=...)`` defaults to ``serial.Serial`` (injectable for tests).
    """
    if serial_factory is None:
        import serial
        serial_factory = serial.Serial
    first = True
    while not stop.is_set():
        ser = None
        try:
            ser = serial_factory(port, baud, timeout=SERIAL_TIMEOUT_S)    # set ONCE, here
            status("serial %s @ %d open" % (port, baud))
            first = False
            while not stop.is_set():
                waiting = ser.in_waiting
                data = ser.read(waiting if waiting else 1)
                if data:
                    yield bytes(data)
        except OSError as exc:                # pyserial's SerialException is an OSError
            if first and _is_busy(exc):
                raise PortBusy("%s is held by another program (a viewer, nmea_map.py, a logger, a "
                               "serial terminal?).  Close it and start the bridge again.  (%s)"
                               % (port, exc)) from exc
            status("serial error on %s: %s (retrying in %gs)" % (port, exc, retry_s))
            end = time.monotonic() + retry_s
            while not stop.is_set() and time.monotonic() < end:
                time.sleep(0.05)
        finally:
            if ser is not None:
                try:
                    ser.close()
                except Exception:
                    pass


def iter_replay_chunks(path: str, speed: float, stop: threading.Event, status=lambda s: None):
    """Yield the lines of a recorded stream, paced like ``nmea_map.py --replay``."""
    for _, raw in NM.iter_replay(path, speed, stop, status):
        yield raw


# --------------------------------------------------------------------------- bridge core

class Bridge:
    """Split, filter and fan out: ``feed(bytes)`` -> every sink gets each clean sentence."""

    def __init__(self, sinks=(), proprietary: bool = True, log_path: str | None = None):
        self.sinks = list(sinks)
        self.proprietary = proprietary
        self.splitter = LineSplitter()
        self.counts = collections.Counter()
        self.bytes_in = 0
        self._log = open(log_path, "a", encoding="ascii", errors="replace") if log_path else None

    def feed(self, data: bytes) -> list[bytes]:
        self.bytes_in += len(data)
        out = []
        for line in self.splitter.feed(data):
            verdict, sentence = clean_sentence(line, self.proprietary)
            self.counts[verdict] += 1
            if sentence is None:
                continue
            out.append(sentence)
            for sink in self.sinks:
                sink(sentence)
            if self._log is not None:
                ts = _dt.datetime.now(_dt.timezone.utc).strftime("%Y-%m-%dT%H:%M:%S.%f")[:-3] + "Z"
                self._log.write("%s\t%s\n" % (ts, sentence.decode("ascii").rstrip()))
                self._log.flush()
        return out

    def run(self, chunks, stop: threading.Event) -> None:
        try:
            for data in chunks:
                self.feed(data)
                if stop.is_set():
                    break
        finally:
            close = getattr(chunks, "close", None)     # a generator: closes the serial port now
            if close is not None:
                close()

    def summary(self) -> str:
        c = self.counts
        return ("forwarded %d, proprietary dropped %d, bad/damaged %d, non-NMEA lines %d, bytes in %d"
                % (c[OK], c[PROPRIETARY], c[BAD], c[NON_NMEA], self.bytes_in))

    def close(self):
        if self._log is not None:
            self._log.close()
            self._log = None


# --------------------------------------------------------------------------- CLI

def split_hostport(s: str, default_port: int | None = None):
    host, sep, port = s.rpartition(":")
    if not sep:
        if default_port is None:
            raise argparse.ArgumentTypeError("expected HOST:PORT, got %r" % s)
        return s, default_port
    try:
        return host or DEFAULT_HOST, int(port)
    except ValueError:
        raise argparse.ArgumentTypeError("bad port in %r" % s) from None


def connect_host(bind_host: str) -> str:
    """The address a local client uses to reach a server bound to ``bind_host``."""
    return "127.0.0.1" if bind_host in ("", "0.0.0.0") else bind_host


def map_command(host: str, port: int, truth: str | None = None, http: str | None = None,
                python: str = sys.executable) -> list[str]:
    cmd = [python, os.path.join(SCRIPTS, "nmea_map.py"), "--tcp", "%s:%d" % (connect_host(host), port),
           "--no-log", "--open"]
    if truth:
        cmd += ["--truth", truth]
    if http:
        cmd += ["--http", http]
    return cmd


def banner(source: str, host: str, port: int, udp=None, proprietary: bool = True) -> str:
    ch = connect_host(host)
    lines = [
        "nmea_bridge: %s -> tcp://%s:%d%s  (read-only; %s; Ctrl+C stops)"
        % (source, host, port, "" if udp is None else " + udp %s:%d" % udp,
           "all NMEA incl. $PGLNS" if proprietary else "$P... dropped"),
        "Connect any number of viewers to %s port %d:" % (ch, port),
        "  nmea_map.py : .venv/Scripts/python scripts/nmea_map.py --tcp %s:%d --open" % (ch, port),
        "  PyGPSClient : socket client, server %s, port %d, protocol TCP; tick NMEA in Protocols Shown" % (ch, port),
        "  u-center    : Receiver > Connection > Network connection, tcp://%s:%d (classic syntax unverified)" % (ch, port),
        "  4river NMEA Monitor, OpenCPN, other NMEA-over-TCP clients: TCP, host %s, port %d" % (ch, port),
    ]
    if host in ("", "0.0.0.0"):
        lines.append("  WARNING: bound to every interface: other machines on the network can read the stream")
    return "\n".join(lines)


def build_parser():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    src = ap.add_argument_group("source (default: serial --port auto)")
    src.add_argument("--port", default="auto", help="receiver serial port, or 'auto' = the carrier's STM32 (USB VID:PID 1209:0001)")
    src.add_argument("--baud", type=int, default=DEFAULT_BAUD, help="serial baud, set once at open (default %d, the receiver firmware)" % DEFAULT_BAUD)
    src.add_argument("--replay", metavar="FILE", help="play a recorded NMEA or nmea_map log instead")
    src.add_argument("--speed", type=float, default=1.0, help="replay speed factor (0 = no pacing)")
    out = ap.add_argument_group("outputs")
    out.add_argument("--host", default=DEFAULT_HOST, help="TCP bind address (default 127.0.0.1 = this PC only)")
    out.add_argument("--tcp-port", type=int, default=DEFAULT_TCP_PORT, help="TCP port (default 10110; 0 = ephemeral)")
    out.add_argument("--max-backlog", type=int, default=DEFAULT_MAX_BACKLOG,
                     help="drop a TCP client with more unsent bytes than this (default 65536)")
    out.add_argument("--udp", metavar="HOST:PORT", type=split_hostport, help="also send one UDP datagram per sentence")
    out.add_argument("--no-proprietary", action="store_true", help="drop proprietary $P... sentences ($PGLNS)")
    out.add_argument("--log", metavar="FILE", help="append <UTC ISO>\\t<sentence> lines (nmea_map --replay format)")
    out.add_argument("--wait-client", type=float, default=None, metavar="S",
                     help="wait up to S seconds for the first TCP client before reading the source "
                          "(default 15 with --also-map --replay, else 0)")
    out.add_argument("--status-every", type=float, default=10.0, metavar="S",
                     help="print a counter line every S seconds (0 = off)")
    mp = ap.add_argument_group("map viewer")
    mp.add_argument("--also-map", action="store_true", help="also start scripts/nmea_map.py --tcp on this bridge")
    mp.add_argument("--truth", metavar="LAT,LON[,ALT]", help="passed to nmea_map.py (error statistics)")
    mp.add_argument("--map-http", metavar="HOST:PORT", help="passed to nmea_map.py --http (default 127.0.0.1:8765)")
    return ap


class App:
    """The CLI's objects, separated from main() so tests can drive it with a fake serial port."""

    def __init__(self, args, serial_factory=None, comports=None, out=None):
        self.args = args
        self.out = out or sys.stderr
        self.serial_factory = serial_factory
        self.comports = comports
        self.stop = threading.Event()
        self.tcp = self.udp = self.map_proc = None
        self.bridge = None
        self.port = None
        self.source_desc = ""
        self.last_status = ""

    def say(self, msg: str):
        print("nmea_bridge: %s" % msg, file=self.out, flush=True)

    def _status(self, msg: str):
        self.last_status = msg
        self.say(msg)

    def _source(self):
        a = self.args
        if a.replay:
            return iter_replay_chunks(a.replay, a.speed, self.stop, self._status)
        return iter_serial_chunks(self.port, a.baud, self.stop, self._status, serial_factory=self.serial_factory)

    def start(self) -> "App":
        a = self.args
        if a.replay:
            if not os.path.exists(a.replay):
                raise SystemExit("replay file not found: %s" % a.replay)
            self.source_desc = "replay %s x%g" % (a.replay, a.speed)
        else:
            self.port = NM.find_receiver_port(self.comports) if a.port.lower() == "auto" else a.port
            self.source_desc = "serial %s @ %d baud" % (self.port, a.baud)
        try:
            self.tcp = TcpFanout(a.host, a.tcp_port, a.max_backlog, log=self.say)
        except OSError as exc:
            raise SystemExit("cannot listen on %s:%d (%s) -- another bridge running? try --tcp-port"
                             % (a.host, a.tcp_port, exc)) from None
        sinks = [self.tcp.write]
        if a.udp:
            self.udp = UdpSender(*a.udp)
            sinks.append(self.udp.write)
        self.bridge = Bridge(sinks, proprietary=not a.no_proprietary, log_path=a.log)
        print(banner(self.source_desc, a.host, self.tcp.port, a.udp, not a.no_proprietary), file=self.out, flush=True)
        if a.also_map:
            cmd = map_command(a.host, self.tcp.port, a.truth, a.map_http)
            self.map_proc = subprocess.Popen(cmd, cwd=ROOT)
            self.say("started the map viewer: %s" % subprocess.list2cmdline(cmd))
        return self

    def _status_loop(self, every: float):
        last = (0, 0)
        while not self.stop.wait(every):
            b = self.bridge
            fwd, nbytes = b.counts[OK], b.bytes_in
            hint = ""
            if nbytes > last[1] and fwd == last[0]:
                hint = "  <- bytes but no valid NMEA: wrong --baud or port?"
            elif nbytes == last[1]:
                hint = "  <- no data"
            self.say("%s | tcp clients %d%s" % (b.summary(), self.tcp.client_count, hint))
            last = (fwd, nbytes)

    def run(self) -> int:
        a = self.args
        wait = a.wait_client if a.wait_client is not None else (15.0 if a.also_map and a.replay else 0.0)
        end = time.monotonic() + wait
        while wait > 0 and not self.tcp.client_count and time.monotonic() < end and not self.stop.is_set():
            time.sleep(0.05)
        if a.status_every > 0:
            threading.Thread(target=self._status_loop, args=(a.status_every,), daemon=True).start()
        try:
            self.bridge.run(self._source(), self.stop)
        except PortBusy as exc:
            self.say(str(exc))
            return 2
        self.tcp.flush(2.0)                   # a finished replay: let clients get the tail
        return 0

    def close(self):
        self.stop.set()
        if self.bridge is not None:
            self.say(self.bridge.summary())
            self.bridge.close()
        if self.tcp is not None:
            self.tcp.close()
        if self.udp is not None:
            self.udp.close()
        if self.map_proc is not None and self.map_proc.poll() is None:
            self.map_proc.terminate()


def main(argv=None, serial_factory=None, comports=None) -> int:
    args = build_parser().parse_args(argv)
    if args.speed < 0:
        raise SystemExit("--speed must be >= 0")
    app = App(args, serial_factory=serial_factory, comports=comports).start()
    try:
        return app.run()
    except KeyboardInterrupt:
        return 0
    finally:
        app.close()


if __name__ == "__main__":
    sys.exit(main())
