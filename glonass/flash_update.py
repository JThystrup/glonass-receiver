"""Host side of the receiver's flash update service (firmware/gnss/update.h): the carrier's over-the-air path.

The carrier's live SDRAM SoC built with a flash master (soc.py --flash-master, its default) lets the running receiver
firmware erase, program and read the SPI configuration flash.  This module speaks that service over any byte transport
-- the STM32's USB port (``SerialTransport``), the firmware's host build (tests), the SoC model -- plus the LiteX BIOS's
console and serial boot (``BiosLoader``), and builds the steps scripts/carrier_update.py runs on top.

Wire format (update.h): request PT_UPDATE 0x30 = op u8, seq u16, args; reply PT_UPDATE_REP 0xB0 = op u8, seq u16,
status u8, data.  Requests are stop-and-wait: one in flight, matched to its reply by op and seq, sent again (the same
bytes, the same seq) after ``timeout`` s up to ``retries`` times.  Every request is safe to repeat: a WRITE programs the
same bytes over themselves (programming only clears bits), an ERASE or a COPY that already started answers BUSY, and
STATUS's last_seq says whose result 'last' is.  The receiver's NMEA output keeps flowing around the replies; the
decoder skips it.  If BIOS text shows up instead (the CPU was reset mid-session), ``BiosSeen`` is raised at once: the
host must stop sending, because a 'Q' or an ESC in its frames would cancel the BIOS's boot (boot.c check_ack).
"""

from __future__ import annotations

import random
import re
import struct
import time
import zlib
from dataclasses import dataclass
from typing import Callable, Protocol

from glonass import host_proto as P

PT_UPDATE = 0x30
PT_UPDATE_REP = 0xB0

OP_INFO, OP_OPEN, OP_CLOSE, OP_ERASE, OP_WRITE, OP_CRC, OP_READ, OP_STATUS, OP_COPY = range(9)

(ST_OK, ST_BUSY, ST_BAD_OP, ST_BAD_ARG, ST_RANGE, ST_NOT_OPEN, ST_KEY, ST_VERIFY, ST_NO_FLASH, ST_TIMEOUT,
 ST_WEL) = range(11)
STATUS_NAMES = {
    ST_OK: "OK", ST_BUSY: "BUSY", ST_BAD_OP: "BAD_OP", ST_BAD_ARG: "BAD_ARG", ST_RANGE: "RANGE",
    ST_NOT_OPEN: "NOT_OPEN", ST_KEY: "KEY", ST_VERIFY: "VERIFY", ST_NO_FLASH: "NO_FLASH", ST_TIMEOUT: "TIMEOUT",
    ST_WEL: "WEL (the flash refused write-enable)",
}

REGION_FIRMWARE, REGION_STAGING, REGION_GATEWARE = 0, 1, 2
REGION_NAMES = {REGION_FIRMWARE: "firmware", REGION_STAGING: "staging", REGION_GATEWARE: "gateware"}
REGION_KEYS = {REGION_FIRMWARE: 0x46575550, REGION_STAGING: 0x53544147, REGION_GATEWARE: 0x47415445}

UF_MASTER, UF_BUSY, UF_OPEN, UF_COPY, UF_DIRTY_FW, UF_DIRTY_GW, UF_HELD = (1, 2, 4, 8, 16, 32, 64)
UD_FIRMWARE, UD_GATEWARE = 1, 2

CHUNK_MAX = 256
READ_MAX = 56
CRC_MAX = 0x4000
BLOCK = 0x10000
PAGE = 256
COPY_IDLE, COPY_ERASE, COPY_PROG, COPY_VERIFY = range(4)

# what the LiteX BIOS prints (litex/soc/software/bios): any of it in the stream means the CPU was reset
BIOS_MARKERS = (b"sL5DdSMmkekro", b"BIOS built on", b"litex>", b"Booting from serial", b"Memtest")


class UpdateError(RuntimeError):
    """A request the receiver refused (``status``) or never answered (``status`` None)."""

    def __init__(self, msg: str, status: int | None = None) -> None:
        super().__init__(msg)
        self.status = status


class NoService(UpdateError):
    """The firmware has no update service (older firmware: no answer; a SoC without a flash master: NO_FLASH)."""


class BiosSeen(UpdateError):
    """BIOS text in the stream: the FPGA's CPU was reset during the session.  Stop sending."""


class Transport(Protocol):
    def write(self, data: bytes) -> None: ...

    def read(self, timeout: float) -> bytes:
        """Whatever arrived within ``timeout`` seconds (may be empty)."""
        ...


@dataclass(frozen=True)
class Info:
    version: int
    flags: int
    open_region: int | None
    chunk: int
    jedec: int
    flash_size: int
    regions: dict[int, tuple[int, int]]  # region -> (offset, size)
    boot_len: int | None  # the slot header's length when the firmware started (None: not a valid header)
    boot_crc: int

    @property
    def busy(self) -> bool:
        return bool(self.flags & UF_BUSY)

    @property
    def held(self) -> bool:
        """The reset interlock: REBOOT and the CHIPEN cycle are refused (update.h)."""
        return bool(self.flags & UF_HELD)

    @property
    def copying(self) -> bool:
        return bool(self.flags & UF_COPY)


@dataclass(frozen=True)
class Status:
    busy: bool
    sr1: int
    last: int
    copy_state: int
    copy_done: int
    copy_len: int
    writes: int
    erases: int
    last_seq: int
    dirty: int
    slot: int  # 0 invalid, 1 valid, 0xFF never checked


def crc32(data: bytes, init: int = 0) -> int:
    return zlib.crc32(data, init) & 0xFFFF_FFFF


def parse_info(d: bytes) -> Info:
    ver, flags, opn, chunk, jedec, size, n = struct.unpack_from("<BBBHIIB", d)
    regions = {i: struct.unpack_from("<II", d, 14 + 8 * i) for i in range(n)}
    boot_len, boot_crc = struct.unpack_from("<II", d, 14 + 8 * n)
    return Info(ver, flags, None if opn == 0xFF else opn, chunk, jedec, size, regions,
                None if boot_len == 0xFFFF_FFFF else boot_len, boot_crc)


class Client:
    """The update service (and the plain register / ID requests) over one transport."""

    def __init__(self, transport: Transport, *, timeout: float = 0.6, retries: int = 6,
                 log: Callable[[str], None] | None = None) -> None:
        self.t = transport
        self.timeout = timeout
        self.retries = retries
        self.log = log or (lambda s: None)
        self.dec = P.FrameDecoder(max_payload=1024)
        self.seq = random.randrange(1, 0xFFFF)  # a fresh run never matches a late reply of an earlier one
        self.resends = 0
        self.requests = 0
        self._tail = b""  # the end of the last read, for BIOS markers split across reads

    # ------------------------------------------------------------------ frames
    def _read(self, timeout: float) -> bytes:
        data = self.t.read(timeout)
        if data:
            seen = self._tail + data
            if any(m in seen for m in BIOS_MARKERS):
                self._tail = b""
                raise BiosSeen("BIOS text on the port: the FPGA's CPU was reset during the session")
            self._tail = seen[-16:]
        return data

    def _wait(self, match: Callable[[P.Frame], bool], timeout: float) -> P.Frame | None:
        end = time.monotonic() + timeout
        while True:
            left = end - time.monotonic()
            if left <= 0:
                return None
            for f in self.dec.feed(self._read(min(left, 0.05))):
                if match(f):
                    return f

    def exchange(self, ftype: int, payload: bytes, match: Callable[[P.Frame], bool], *,
                 timeout: float | None = None, retries: int | None = None) -> P.Frame:
        timeout = self.timeout if timeout is None else timeout
        retries = self.retries if retries is None else retries
        frame = P.encode_frame(ftype, payload)
        for attempt in range(retries + 1):
            if attempt:
                self.resends += 1
            self.t.write(frame)
            f = self._wait(match, timeout)
            if f is not None:
                return f
        raise UpdateError(f"no answer to frame 0x{ftype:02X} after {retries + 1} tries")

    def ident(self) -> str:
        f = self.exchange(P.TYPE_ID_REQ, b"", lambda f: f.type == P.TYPE_ID_REPLY)
        return P.parse_id_reply(f.payload)

    def reg_read(self, addr: int) -> int:
        f = self.exchange(P.TYPE_REG_READ, bytes([addr]),
                          lambda f: f.type == P.TYPE_REG_READ_REPLY and f.payload[:1] == bytes([addr]))
        return P.parse_reg_read_reply(f.payload)[1]

    def reg_write(self, addr: int, value: int) -> None:
        """No reply exists: sent once (callers read the register back where it matters)."""
        self.t.write(P.encode_reg_write(addr, value & 0xFFFF_FFFF))

    def drain(self, seconds: float) -> bytes:
        """Read (and check for BIOS text) for ``seconds``."""
        out = bytearray()
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            out += self._read(0.05)
        return bytes(out)

    # ------------------------------------------------------------------ the service
    def request(self, op: int, args: bytes = b"", *, timeout: float | None = None, retries: int | None = None,
                accept: tuple[int, ...] = (ST_OK,)) -> tuple[int, bytes]:
        """One request; (status, data).  A status outside ``accept`` raises UpdateError (NO_FLASH: NoService).
        The request's seq is self.seq afterwards."""
        self.seq = self.seq % 0xFFFF + 1
        seq = self.seq
        self.requests += 1
        head = struct.pack("<BH", op, seq)

        def match(f: P.Frame) -> bool:
            return f.type == PT_UPDATE_REP and len(f.payload) >= 4 and f.payload[:3] == head

        try:
            f = self.exchange(PT_UPDATE, head + args, match, timeout=timeout, retries=retries)
        except BiosSeen:
            raise
        except UpdateError as e:
            if op == OP_INFO:
                raise NoService("the firmware does not answer the update service (older than it, or not running)") from e
            raise
        st, data = f.payload[3], f.payload[4:]
        if st == ST_NO_FLASH:
            raise NoService("this SoC has no flash master (or the flash does not answer as the board's part): no "
                            "update service", st)
        if st not in accept:
            raise UpdateError(f"op {op}: {STATUS_NAMES.get(st, st)}", st)
        return st, data

    def info(self) -> Info:
        _, d = self.request(OP_INFO, retries=2)
        return parse_info(d)

    def status(self) -> Status:
        _, d = self.request(OP_STATUS)
        busy, sr1, last, copy = d[:4]
        done, total, writes, erases = struct.unpack_from("<IIII", d, 4)
        last_seq, dirty, slot = struct.unpack_from("<HBB", d, 20)
        return Status(bool(busy), sr1, last, copy, done, total, writes, erases, last_seq, dirty, slot)

    def open(self, region: int) -> None:
        self.request(OP_OPEN, struct.pack("<BI", region, REGION_KEYS[region]))

    def close(self, timeout: float = 10.0) -> tuple[int, int]:
        """Close the open region: (dirty bits, slot 0 invalid / 1 valid / 0xFF unchecked).  Waits out a busy flash."""
        end = time.monotonic() + timeout
        while True:
            st, d = self.request(OP_CLOSE, accept=(ST_OK, ST_BUSY), timeout=max(self.timeout, 2.0))
            if st == ST_OK:
                return d[0], d[1]
            if time.monotonic() > end:
                raise UpdateError("close: the flash stayed busy", ST_TIMEOUT)
            time.sleep(0.1)

    def wait_ready(self, timeout: float = 6.0, poll: float = 0.05) -> Status:
        end = time.monotonic() + timeout
        while True:
            s = self.status()
            if not s.busy:
                return s
            if time.monotonic() > end:
                raise UpdateError("the flash stayed busy", ST_TIMEOUT)
            time.sleep(poll)

    def erase(self, addr: int, attempts: int = 3) -> None:
        """One 64 KiB block; returns when the flash is ready again and the erase was this one's (last_seq)."""
        for _ in range(attempts):
            st, _ = self.request(OP_ERASE, struct.pack("<I", addr), accept=(ST_OK, ST_BUSY))
            seq = self.seq
            s = self.wait_ready()
            if s.last_seq == seq:  # this erase ran (a BUSY answer was a resend of it)
                if s.last != ST_OK:
                    raise UpdateError(f"erase 0x{addr:06X}: {STATUS_NAMES.get(s.last, s.last)}", s.last)
                return
            self.log(f"erase 0x{addr:06X}: the flash was busy with something else; again")
        raise UpdateError(f"erase 0x{addr:06X} never started", ST_BUSY)

    def write(self, addr: int, data: bytes) -> None:
        for i in range(0, len(data), CHUNK_MAX):
            self.request(OP_WRITE, struct.pack("<I", addr + i) + data[i:i + CHUNK_MAX])

    def read(self, addr: int, n: int, progress: Callable[[int, int], None] | None = None) -> bytes:
        out = bytearray()
        while len(out) < n:
            k = min(READ_MAX, n - len(out))
            _, d = self.request(OP_READ, struct.pack("<IB", addr + len(out), k))
            if len(d) != k:
                raise UpdateError(f"read 0x{addr + len(out):06X}: {len(d)} bytes, not {k}")
            out += d
            if progress:
                progress(len(out), n)
        return bytes(out)

    def crc(self, addr: int, n: int) -> int:
        """zlib.crc32 of flash[addr:addr+n], computed by the receiver."""
        c = 0
        done = 0
        while done < n:
            k = min(CRC_MAX, n - done)
            _, d = self.request(OP_CRC, struct.pack("<III", addr + done, k, c), timeout=max(self.timeout, 1.5))
            c = struct.unpack("<I", d[:4])[0]
            done += k
        return c

    # ------------------------------------------------------------------ whole images
    def program(self, addr: int, image: bytes, progress: Callable[[str, int, int], None] | None = None) -> None:
        """Erase the 64 KiB blocks under [addr, addr + len(image)), write the image (256-byte chunks that are all
        0xFF are left erased), then prove it with the receiver's CRC.  The region must be open; addr on a block."""
        if addr % BLOCK:
            raise ValueError(f"0x{addr:X} is not on a 64 KiB block")
        n = len(image)
        blocks = range(addr, addr + n, BLOCK)
        for i, b in enumerate(blocks):
            self.erase(b)
            if progress:
                progress("erase", i + 1, len(blocks))
        for off in range(0, n, CHUNK_MAX):
            chunk = image[off:off + CHUNK_MAX]
            if chunk.count(0xFF) != len(chunk):
                self.request(OP_WRITE, struct.pack("<I", addr + off) + chunk)
            if progress:
                progress("write", min(off + CHUNK_MAX, n), n)
        self.verify(addr, image)

    def verify(self, addr: int, image: bytes) -> None:
        got, want = self.crc(addr, len(image)), crc32(image)
        if got != want:
            raise UpdateError(f"CRC of 0x{addr:06X}+{len(image)}: flash 0x{got:08X}, image 0x{want:08X}", ST_VERIFY)

    def copy(self, src: int, dst: int, n: int, progress: Callable[[str, int, int], None] | None = None,
             timeout: float = 600.0, poll: float = 0.25) -> None:
        """The receiver copies staging [src, src + n) to dst in the open region, by itself; waits for its result
        (STATUS last for this request's seq)."""
        end = time.monotonic() + timeout
        for _ in range(3):
            self.request(OP_COPY, struct.pack("<III", src, dst, n), accept=(ST_OK, ST_BUSY))
            seq = self.seq
            while True:
                s = self.status()
                if s.copy_state == COPY_IDLE and not s.busy:
                    break
                if progress:
                    progress(("idle", "erase", "program", "verify")[s.copy_state], s.copy_done, s.copy_len)
                if time.monotonic() > end:
                    raise UpdateError("copy: no end in sight", ST_TIMEOUT)
                time.sleep(poll)
            if s.last_seq == seq:
                if s.last != ST_OK:
                    raise UpdateError(f"copy: {STATUS_NAMES.get(s.last, s.last)}", s.last)
                return
            self.log("copy: the flash was busy with something else; again")
        raise UpdateError("copy never started", ST_BUSY)

    def slot_image(self, slot: int, slot_size: int, progress: Callable[[int, int], None] | None = None) -> bytes | None:
        """The firmware slot's flash-boot image (<u32 len><u32 crc32><firmware>) as the BIOS would accept it, read
        back; None when the slot holds no valid image."""
        head = self.read(slot, 8)
        n, crc = struct.unpack("<II", head)
        if not 32 <= n <= slot_size - 8:
            return None
        if self.crc(slot + 8, n) != crc:
            return None
        body = self.read(slot + 8, n, progress)
        if crc32(body) != crc:
            raise UpdateError("the slot read back differs from its own CRC (a read error on the way)")
        return head + body


# ------------------------------------------------------------------------------------------ BIOS serialboot
# The LiteX BIOS (litex/soc/software/bios).  At every start it sends SFL_MAGIC_REQ and waits ~250 ms: SFL_MAGIC_ACK
# starts a serial boot, 'Q' or ESC stops the boot sequence at the console; then frames [len u8][crc16 XMODEM BE over
# cmd+payload][cmd][payload], LOAD = address BE u32 + <= 251 bytes, each answered 'K' (anything else: send it again),
# ABORT ends the load.  ABORT at BOOT time lets the sequence go on to the flash boot (which would copy the slot over
# the loaded image), so the loader stops at the console first, loads with the console's 'serialboot', proves the image
# with the console's 'crc', and starts it with 'boot'.
SFL_MAGIC_REQ = b"sL5DdSMmkekro\n"
SFL_MAGIC_ACK = b"z6IHG7cYDID6o\n"
SFL_CMD_ABORT, SFL_CMD_LOAD, SFL_CMD_JUMP = 0x00, 0x01, 0x02
SFL_DATA_MAX = 251
ESC = b"\x1b"
ANSI_RE = re.compile(rb"\x1b\[[0-9;]*[A-Za-z]")
PROMPT = b"litex>"


def crc16_xmodem(data: bytes) -> int:
    crc = 0
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def sfl_frame(cmd: int, payload: bytes) -> bytes:
    if len(payload) > 255:
        raise ValueError("SFL payload is at most 255 bytes")
    body = bytes([cmd]) + payload
    return bytes([len(payload)]) + crc16_xmodem(body).to_bytes(2, "big") + body


class BiosLoader:
    """The BIOS console and serial boot on a transport."""

    def __init__(self, transport: Transport, log: Callable[[str], None] | None = None,
                 char_pace: float = 0.002) -> None:
        self.t = transport
        self.log = log or (lambda s: None)
        self.text = bytearray()
        self.char_pace = char_pace

    def _seen(self, start: int) -> bytes:
        return ANSI_RE.sub(b"", bytes(self.text[start:]))

    def stop_at_console(self, timeout: float, nudge: float = 0.05) -> bool:
        """Get the BIOS to its prompt: ESC every ``nudge`` s (it cancels the boot sequence at the serial-boot check,
        and an ESC waiting in the receive FIFO does it too), then a CR for a fresh prompt."""
        start = len(self.text)
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self.t.write(ESC)
            self.text += self.t.read(nudge)
            if PROMPT in self._seen(start):
                self.text += self.t.read(0.2)
                self.t.write(b"\r")
                self.text += self.t.read(0.2)
                return True
        return False

    def command(self, line: str, timeout: float = 10.0, want_prompt: bool = True) -> str:
        """Type a console command (paced: the BIOS echoes as it reads) and return its output up to the next prompt."""
        self.text += self.t.read(0.05)
        mark = len(self.text)
        for ch in line:
            self.t.write(ch.encode("latin1"))
            if self.char_pace:
                time.sleep(self.char_pace)
        self.t.write(b"\r")
        if not want_prompt:
            return ""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self.text += self.t.read(0.05)
            seen = self._seen(mark)
            i = seen.find(PROMPT, len(line))
            if i >= 0:
                return seen[:i].decode("latin1", "replace")
        raise UpdateError(f"BIOS command {line!r}: no prompt within {timeout:g} s")

    def _reply(self, timeout: float = 1.0) -> bytes:
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            data = self.t.read(0.02)
            if data:
                self.text += data
                return data[:1]
        return b""

    def send(self, frame: bytes, retries: int = 12) -> None:
        for _ in range(retries):
            self.t.write(frame)
            if self._reply() == b"K":
                return
            self.text += self.t.read(0.05)  # a late answer to the last try must not count for the next one
        raise UpdateError(f"SFL frame (cmd {frame[3]}) not acknowledged after {retries} tries")

    def serialboot_load(self, image: bytes, addr: int, progress: Callable[[str, int, int], None] | None = None,
                        timeout: float = 5.0) -> None:
        """From the console: 'serialboot', answer its request, LOAD the image, ABORT back to the prompt."""
        mark = len(self.text)
        for ch in "serialboot":
            self.t.write(ch.encode())
            if self.char_pace:
                time.sleep(self.char_pace)
        self.t.write(b"\r")
        end = time.monotonic() + timeout
        while SFL_MAGIC_REQ not in bytes(self.text[mark:]):
            if time.monotonic() > end:
                raise UpdateError("the console's serialboot sent no request")
            self.text += self.t.read(0.02)
        self.t.write(SFL_MAGIC_ACK)
        self.text += self.t.read(0.05)
        for off in range(0, len(image), SFL_DATA_MAX):
            self.send(sfl_frame(SFL_CMD_LOAD, struct.pack(">I", addr + off) + image[off:off + SFL_DATA_MAX]))
            if progress:
                progress("serialboot", min(off + SFL_DATA_MAX, len(image)), len(image))
        self.send(sfl_frame(SFL_CMD_ABORT, b""))
        end = time.monotonic() + timeout
        start = len(self.text)
        while PROMPT not in self._seen(start):
            if time.monotonic() > end:
                break
            self.text += self.t.read(0.05)

    def ram_crc(self, addr: int, n: int) -> int:
        out = self.command(f"crc 0x{addr:08x} {n}")
        m = re.search(r"CRC32:\s*([0-9a-fA-F]{8})", out)
        if not m:
            raise UpdateError(f"the BIOS's crc answered {out!r}")
        return int(m.group(1), 16)

    def boot(self, addr: int) -> None:
        self.command(f"boot 0x{addr:08x}", want_prompt=False)


class SerialTransport:
    """pyserial, every setting fixed once at open: nothing is reassigned on an open port (some USB bridges drop
    bytes when it is).  The STM32 ignores the baud; 115200 is the receiver's."""

    def __init__(self, port: str, baud: int = 115_200) -> None:
        import serial

        self.port, self.baud = port, baud
        self.s = serial.Serial(port, baud, timeout=0.02)

    def write(self, data: bytes) -> None:
        self.s.write(data)
        self.s.flush()

    def read(self, timeout: float) -> bytes:
        end = time.monotonic() + timeout
        out = bytearray()
        while True:
            out += self.s.read(4096)
            if out or time.monotonic() >= end:
                return bytes(out)

    def send_break(self, duration: float = 0.25) -> None:
        """A USB CDC break: the carrier's STM32 answers it with the link's reset frame (firmware/stm32 main.c), the
        FPGA's SoC resets and its BIOS starts again (docs/MCU_LINK.md "Reset request")."""
        self.s.send_break(duration)

    def reopen(self, timeout: float = 60.0) -> None:
        """Close and open the port again once it is back (a power cycle re-enumerates the STM32)."""
        import serial

        try:
            self.s.close()
        except Exception:
            pass
        end = time.monotonic() + timeout
        while True:
            port = find_port() or self.port
            try:
                self.s = serial.Serial(port, self.baud, timeout=0.02)
                self.port = port
                return
            except (OSError, serial.SerialException):
                if time.monotonic() > end:
                    raise
                time.sleep(0.1)

    def close(self) -> None:
        self.s.close()


def find_port(vid: int = 0x1209, pid: int = 0x0001) -> str | None:
    """The carrier's STM32 USB port (1209:0001, firmware/stm32)."""
    from serial.tools import list_ports

    return next((p.device for p in list_ports.comports() if p.vid == vid and p.pid == pid), None)
