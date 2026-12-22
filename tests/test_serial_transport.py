"""The host tools' serial port (glonass/flash_update.py SerialTransport and find_port), without a port.

pyserial's ``timeout`` and ``baudrate`` setters reconfigure an open port, and with some USB-serial bridges every such
call drops a few buffered bytes: a register read then fails now and then, a long transfer nearly always.  So the
settings are fixed once, when the port is opened, and a poll loop does the waiting.  These tests drive the transport
with a fake ``serial`` module that notices any later assignment, and check the source of every tool for one.
"""

from __future__ import annotations

import re
import sys
import time
import types
from pathlib import Path

import pytest

from glonass import flash_update

REPO = Path(__file__).resolve().parents[1]


class _SerialException(OSError):
    pass


class _FakeSerial:
    """Enough of ``serial.Serial``: a scripted receive stream, and a list of the settings assigned after open."""

    instances: list["_FakeSerial"] = []
    missing: set[str] = set()  # ports that cannot be opened (yet)

    def __init__(self, port, baud, timeout=None):
        if port in self.missing:
            raise _SerialException(f"could not open port {port}")
        self.__dict__.update(port=port, baudrate=baud, timeout=timeout, is_open=True, rx=bytearray(), tx=bytearray(),
                             flushed=0, breaks=[], reassigned=[])
        self.instances.append(self)

    def __setattr__(self, name, value):
        if name in ("timeout", "baudrate", "port", "write_timeout"):
            self.reassigned.append(name)
        self.__dict__[name] = value

    def read(self, n=1):
        out = bytes(self.rx[:n])
        del self.rx[:n]
        return out

    def write(self, data):
        self.tx.extend(data)
        return len(data)

    def flush(self):
        self.__dict__["flushed"] += 1

    def send_break(self, duration):
        self.breaks.append(duration)

    def close(self):
        self.__dict__["is_open"] = False


def _port(device, vid, pid):
    return types.SimpleNamespace(device=device, vid=vid, pid=pid)


@pytest.fixture
def fake(monkeypatch):
    """The fake ``serial`` package; ``fake.ports`` is what list_ports.comports() returns."""
    _FakeSerial.instances, _FakeSerial.missing = [], set()
    serial, tools, list_ports = (types.ModuleType(n) for n in ("serial", "serial.tools", "serial.tools.list_ports"))
    serial.Serial, serial.SerialException, serial.tools = _FakeSerial, _SerialException, tools
    tools.list_ports = list_ports
    list_ports.ports = []
    list_ports.comports = lambda: list(list_ports.ports)
    for m in (serial, tools, list_ports):
        monkeypatch.setitem(sys.modules, m.__name__, m)
    return list_ports


def test_settings_are_fixed_at_open(fake):
    t = flash_update.SerialTransport("COMX")
    ser, = _FakeSerial.instances
    assert (ser.port, ser.baudrate) == ("COMX", 115_200) and 0 < ser.timeout <= 0.1
    ser.rx.extend(b"\xa5\x5a" * 300)
    assert t.read(0.05) == b"\xa5\x5a" * 300
    assert t.read(0.0) == b"" and t.read(0.03) == b""
    t.write(b"\xa5\x5a\x01\x00\x00\xac\xfb")
    assert bytes(ser.tx) == b"\xa5\x5a\x01\x00\x00\xac\xfb" and ser.flushed == 1
    t.send_break(0.3)
    assert ser.breaks == [0.3]
    assert ser.reassigned == [], "a setting was assigned on the open port: some USB bridges drop bytes when it is"
    t.close()
    assert not ser.is_open


def test_read_waits_for_the_first_bytes_and_ends_at_the_deadline(fake):
    t = flash_update.SerialTransport("COMX")
    ser, = _FakeSerial.instances
    t0 = time.monotonic()
    assert t.read(0.05) == b"" and 0.05 <= time.monotonic() - t0 < 1.0
    ser.rx.extend(b"abc")
    t0 = time.monotonic()
    assert t.read(5.0) == b"abc" and time.monotonic() - t0 < 1.0  # what is there, without waiting for more


def test_reopen_makes_a_new_port_object(fake):
    """After a power cycle the STM32 may come back under another name; the baud stays the one given at the start."""
    t = flash_update.SerialTransport("COM5", baud=230_400)
    first, = _FakeSerial.instances
    fake.ports = [_port("COM9", 0x1209, 0x0001)]
    t.reopen(timeout=1.0)
    assert not first.is_open and first.reassigned == []
    assert [(s.port, s.baudrate, s.timeout) for s in _FakeSerial.instances] == [("COM5", 230_400, 0.02), ("COM9", 230_400, 0.02)]
    assert t.port == "COM9"


def test_reopen_waits_until_the_port_is_back(fake):
    t = flash_update.SerialTransport("COM5")
    _FakeSerial.missing = {"COM5"}
    opens = []
    real = _FakeSerial.__init__

    def init(self, port, *a, **k):
        opens.append(port)
        if len(opens) == 3:
            _FakeSerial.missing = set()
        real(self, port, *a, **k)

    _FakeSerial.__init__ = init
    try:
        t.reopen(timeout=5.0)
        assert opens == ["COM5"] * 3 and _FakeSerial.instances[-1].is_open  # no 1209:0001 port listed: the old name
        _FakeSerial.missing = {"COM5"}
        with pytest.raises(OSError):
            t.reopen(timeout=0.2)
    finally:
        _FakeSerial.__init__ = real


def test_find_port_takes_the_carriers_stm32(fake):
    fake.ports = [_port("COM3", None, None),        # a Bluetooth port has no VID / PID
                  _port("COM4", 0x0403, 0x6010),    # an FT2232H
                  _port("COM6", 0x1366, 0x0105)]    # a J-Link's own CDC port
    assert flash_update.find_port() is None
    fake.ports.append(_port("COM7", 0x1209, 0x0001))
    assert flash_update.find_port() == "COM7"
    assert flash_update.find_port(vid=0x0403, pid=0x6010) == "COM4"


def test_no_tool_assigns_baud_or_timeout_on_an_open_port():
    """The baud and the timeout change only through a new serial.Serial(...)."""
    # any '.baudrate =', and '.timeout =' on a port-like name (other classes have reply timeouts of their own)
    pat = re.compile(r"\.baudrate\s*=(?!=)|\b(?:_?ser|s|port|sp|com|tr|transport)\.timeout\s*=(?!=)")
    files = [f for d in ("scripts", "examples", "glonass", "gateware/litex") for f in sorted((REPO / d).glob("*.py"))]
    assert len(files) > 40
    bad = []
    for f in files:
        for i, line in enumerate(f.read_text(encoding="utf-8", errors="replace").splitlines(), 1):
            if pat.search(line.split("#", 1)[0]):
                bad.append(f"{f.relative_to(REPO)}:{i}: {line.strip()}")
    assert not bad, "baud / timeout assigned on a port object:\n" + "\n".join(bad)
