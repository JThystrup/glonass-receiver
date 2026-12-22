"""FPGA <-> STM32 SPI link of the carrier (docs/MCU_LINK.md): the executable form of the frame format.

The FPGA is the SPI master (mode 0, MSB first, SCK 12 MHz = 48 MHz / 4), the STM32G474's SPI1 the slave.
Every transaction is one 64-byte frame in each direction at once, NSS low throughout, NSS high for at least
20 us between frames.  The FPGA runs a frame when it may send bytes, and otherwise every 1 ms to collect the
STM32's bytes.  Both directions use the same layout:

    byte 0      magic: 0xA5 FPGA -> MCU (MOSI), 0x5A MCU -> FPGA (MISO)
    byte 1      payload length N, 0..59
    byte 2      sequence number, +1 per frame sent (wraps at 256)
    byte 3      flags: bit 0 RXRDY; MCU -> FPGA also bit 1 USB_UP (a host has the CDC port open);
                bit 2 ENGINE (the payload is the engine channel's), bit 3 ERXRDY (the engine channel's RXRDY)
    4..62       payload, N bytes valid, the rest 0
    63          CRC-8 (polynomial 0x07, init 0x00, no reflection, no final XOR) over bytes 0..62

Link rules:
  * SCK 12 MHz, not 4 MHz: SCK bursts every frame, also while the receiver samples, and 4 MHz puts its
    x400 / x401 harmonics on 1600.0 / 1604.0 MHz, inside the occupied GLONASS channels; 12 MHz has
    x133 = 1596.0 and x134 = 1608.0 MHz, clear of them (FW-9's rule for the SPI flash clock, which the
    gateware's FW-9 gate applies to this clock too);
  * a side sends payload only while the other side's last RXRDY (from its last GOOD frame) was 1;
  * RXRDY = 1 promises room for TWO frames' payload, 2 x 59 = 118 bytes: each side prepares its frame
    before the exchange, so the payload the peer sends in THIS exchange was decided on the previous RXRDY,
    and the next exchange may bring another 59 bytes;
  * a frame with a wrong magic, a length above 59 or a wrong CRC is dropped whole and counted; no
    retransmission (NMEA tolerates a lost sentence; the binary protocol has its own CRC-16 and the host
    retries); a gap in the received sequence numbers is counted;
  * link down: after LINK_TIMEOUT_FRAMES frames in a row without a good frame (no MCU, MCU not running
    its link firmware, a broken wire), the FPGA sends its payload without waiting for RXRDY -- as a UART
    sends with nothing on the line -- so the CPU (the BIOS console, the receiver's output) never stalls on a
    missing MCU; the first good frame restores flow control.  The MCU keeps RXRDY = 1 while no host has the
    CDC port open and drops what it cannot forward, so a closed port does not stall the FPGA either.

Two channels share the frames (link v2, for the position engine on the STM32): the CONSOLE (the byte stream
above) and the ENGINE (messages between the receiver firmware and the STM32's position engine).  A frame carries
one channel's payload, named by its ENGINE flag; each channel has its own flow control (RXRDY / ERXRDY, the same
118-byte rule) and the same link-down rule; the engine channel ignores the MCU's closed-port rule.  With both
channels waiting and allowed, the frames alternate.  A side without the engine channel (v1) never sets bits 2-3:
its peer then never sends it engine payload (ERXRDY 0), and v1 drops nothing it would have received.
``Endpoint`` is one side (TX / RX byte queues per channel, flow control, sequence numbers, counters); ``exchange`` runs
one full-duplex frame between two of them.  gateware/litex/sim_mculink.py checks the gateware
(gateware/litex/cores/mculink.py) against this module, tests/test_stm32_link.py the STM32 firmware (src/link.c).
Stdlib only: the LiteX venv imports it by path.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field

FRAME_LEN = 64
HEADER_LEN = 4
PAYLOAD_MAX = 59
MAGIC_FPGA = 0xA5  # FPGA -> MCU (MOSI)
MAGIC_MCU = 0x5A  # MCU -> FPGA (MISO)
FLAG_RXRDY = 0x01
FLAG_USB_UP = 0x02  # MCU -> FPGA only
FLAG_ENGINE = 0x04  # the payload belongs to the engine channel (v2)
FLAG_ERXRDY = 0x08  # the engine channel's RXRDY (v2)
# MCU -> FPGA only: reset the FPGA's SoC (the CPU, as its REBOOT does) -- only in a frame with no
# payload whose bytes 4..7 hold RESET_MAGIC, so neither a stray bit nor a payload byte can cause one
FLAG_RESET = 0x10
RESET_MAGIC = b"BOOT"
RXRDY_ROOM = 2 * PAYLOAD_MAX  # bytes of free receive buffer behind RXRDY = 1
LINK_TIMEOUT_FRAMES = 16  # frames without a good frame before the FPGA calls the link down
CRC_POLY = 0x07

SYS_HZ = 48_000_000
SCK_DIV = 4  # SCK = 12 MHz (FW-9: the harmonics clear of the occupied channels)
SCK_HZ = SYS_HZ // SCK_DIV
NSS_GAP_S = 20e-6  # NSS high between frames, at least
POLL_S = 1e-3  # a frame at least every 1 ms
FRAME_S = FRAME_LEN * 8 / SCK_HZ  # 42.7 us of clocking per frame


def crc8(data: bytes, crc: int = 0) -> int:
    """CRC-8, polynomial x^8 + x^2 + x + 1 (0x07), MSB first, init 0, no final XOR ('CRC-8/SMBUS':
    crc8(b'123456789') == 0xF4)."""
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ CRC_POLY) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


class FrameError(ValueError):
    """A frame the receiver drops; ``kind`` is 'magic', 'length' or 'crc' (what the counters count)."""

    def __init__(self, kind: str, msg: str):
        super().__init__(msg)
        self.kind = kind


@dataclass(frozen=True)
class Frame:
    magic: int
    seq: int
    flags: int
    payload: bytes

    @property
    def rxrdy(self) -> bool:
        return bool(self.flags & FLAG_RXRDY)

    @property
    def usb_up(self) -> bool:
        return bool(self.flags & FLAG_USB_UP)

    @property
    def engine(self) -> bool:
        return bool(self.flags & FLAG_ENGINE)

    @property
    def erxrdy(self) -> bool:
        return bool(self.flags & FLAG_ERXRDY)


def encode(magic: int, seq: int, flags: int, payload: bytes = b"") -> bytes:
    """The 64 bytes of one frame."""
    if len(payload) > PAYLOAD_MAX:
        raise ValueError(f"payload {len(payload)} bytes > {PAYLOAD_MAX}")
    body = bytes([magic & 0xFF, len(payload), seq & 0xFF, flags & 0xFF]) + bytes(payload)
    body += bytes(FRAME_LEN - 1 - len(body))
    return body + bytes([crc8(body)])


def decode(raw: bytes, magic: int) -> Frame:
    """Check and unpack one received frame (``magic``: the one expected from the other side)."""
    if len(raw) != FRAME_LEN:
        raise ValueError(f"a frame is {FRAME_LEN} bytes, not {len(raw)}")
    if raw[0] != magic:
        raise FrameError("magic", f"magic 0x{raw[0]:02X}, expected 0x{magic:02X}")
    if crc8(raw[:FRAME_LEN - 1]) != raw[FRAME_LEN - 1]:
        raise FrameError("crc", f"CRC 0x{raw[-1]:02X}, computed 0x{crc8(raw[:-1]):02X}")
    n = raw[1]
    if n > PAYLOAD_MAX:
        raise FrameError("length", f"payload length {n} > {PAYLOAD_MAX}")
    return Frame(raw[0], raw[2], raw[3], bytes(raw[HEADER_LEN:HEADER_LEN + n]))


@dataclass
class Counters:
    frames_tx: int = 0  # frames sent
    frames_rx: int = 0  # good frames received
    bad_magic: int = 0
    bad_crc: int = 0  # a wrong CRC or a length above 59: the frame is malformed either way
    seq_gaps: int = 0  # good frames whose sequence number was not the last one + 1
    tx_nolink: int = 0  # payload bytes sent while the link was down (FPGA side; nobody may be listening)
    rx_overrun: int = 0  # payload bytes dropped for want of room (the peer broke flow control)


@dataclass
class Endpoint:
    """One side of the link.  ``fpga=True``: magic 0xA5 out / 0x5A in, the link-down rule applies;
    ``fpga=False``: the MCU (0x5A out, 0xA5 in, ``usb_up`` reported in its flags).  ``engine=False``: a v1 side
    (no engine channel: flags bits 2-3 never set, every received payload taken as the console's)."""

    fpga: bool = True
    rx_capacity: int = 128  # receive buffer the RXRDY rule looks at
    usb_up: bool = False  # MCU only: a host has the CDC port open
    tx: deque = field(default_factory=deque)  # bytes waiting to be sent
    rx: deque = field(default_factory=deque)  # bytes received, not yet taken by the application
    engine: bool = True  # v2: the engine channel
    erx_capacity: int = 256  # the engine channel's receive buffer (ERXRDY)
    etx: deque = field(default_factory=deque)  # engine bytes waiting to be sent
    erx: deque = field(default_factory=deque)  # engine bytes received
    peer_erxrdy: bool = False  # ERXRDY of the last good frame received
    last_engine: bool = False  # the last frame sent carried engine payload (the channels alternate)
    seq: int = 0  # sequence number of the next frame sent
    peer_rxrdy: bool = False  # RXRDY of the last good frame received
    peer_usb_up: bool = False
    last_rx_seq: int | None = None
    frames_since_good: int = 0
    counters: Counters = field(default_factory=Counters)
    reset_pending: bool = False  # MCU: the next frame asks the FPGA for a SoC reset (request_fpga_reset)
    resets_seen: int = 0  # FPGA: good reset frames received (each resets the SoC)

    def request_fpga_reset(self) -> None:
        """MCU: the next frame built is the reset frame (no payload, FLAG_RESET, RESET_MAGIC in bytes 4..7)."""
        if self.fpga:
            raise ValueError("only the MCU asks for the FPGA's reset")
        self.reset_pending = True

    @property
    def magic_tx(self) -> int:
        return MAGIC_FPGA if self.fpga else MAGIC_MCU

    @property
    def magic_rx(self) -> int:
        return MAGIC_MCU if self.fpga else MAGIC_FPGA

    @property
    def link_up(self) -> bool:
        return self.frames_since_good < LINK_TIMEOUT_FRAMES

    def may_send(self) -> bool:
        """Console payload allowed in the next frame: the peer's last RXRDY, or (FPGA) the link is down."""
        return self.peer_rxrdy or (self.fpga and not self.link_up)

    def may_send_engine(self) -> bool:
        """Engine payload allowed: the peer's last ERXRDY, or (FPGA) the link is down."""
        return self.engine and (self.peer_erxrdy or (self.fpga and not self.link_up))

    def wants_frame(self) -> bool:
        """The FPGA starts a frame early (before the 1 ms poll) when this is true."""
        return (bool(self.tx) and self.may_send()) or (bool(self.etx) and self.may_send_engine())

    def rxrdy(self) -> bool:
        return self.rx_capacity - len(self.rx) >= RXRDY_ROOM

    def erxrdy(self) -> bool:
        return self.engine and self.erx_capacity - len(self.erx) >= RXRDY_ROOM

    def send(self, data: bytes) -> None:
        self.tx.extend(data)

    def take(self, n: int | None = None) -> bytes:
        n = len(self.rx) if n is None else min(n, len(self.rx))
        return bytes(self.rx.popleft() for _ in range(n))

    def send_engine(self, data: bytes) -> None:
        self.etx.extend(data)

    def take_engine(self, n: int | None = None) -> bytes:
        n = len(self.erx) if n is None else min(n, len(self.erx))
        return bytes(self.erx.popleft() for _ in range(n))

    def next_frame(self) -> bytes:
        """Build the frame this side sends in the coming exchange (and account for it)."""
        if self.reset_pending and not self.fpga:
            self.reset_pending = False
            flags = (FLAG_RXRDY if self.rxrdy() else 0) | (FLAG_USB_UP if self.usb_up else 0)
            flags |= (FLAG_ERXRDY if self.erxrdy() else 0) | FLAG_RESET
            body = bytes([self.magic_tx, 0, self.seq, flags]) + RESET_MAGIC
            body += bytes(FRAME_LEN - 1 - len(body))
            self.seq = (self.seq + 1) & 0xFF
            self.counters.frames_tx += 1
            return body + bytes([crc8(body)])
        console = bool(self.tx) and self.may_send()
        engine = bool(self.etx) and self.may_send_engine()
        use_engine = engine and (not console or not self.last_engine)  # both waiting: alternate
        q = self.etx if use_engine else self.tx
        n = min(PAYLOAD_MAX, len(q)) if (engine if use_engine else console) else 0
        if n and self.fpga and not self.link_up:
            self.counters.tx_nolink += n
        payload = bytes(q.popleft() for _ in range(n))
        if n:
            self.last_engine = use_engine
        flags = (FLAG_RXRDY if self.rxrdy() else 0) | (FLAG_USB_UP if (self.usb_up and not self.fpga) else 0)
        flags |= (FLAG_ERXRDY if self.erxrdy() else 0) | (FLAG_ENGINE if (n and use_engine) else 0)
        raw = encode(self.magic_tx, self.seq, flags, payload)
        self.seq = (self.seq + 1) & 0xFF
        self.counters.frames_tx += 1
        return raw

    def receive(self, raw: bytes) -> Frame | None:
        """Take the frame received in an exchange: drop it (counted) or deliver its payload."""
        try:
            f = decode(raw, self.magic_rx)
        except FrameError as e:
            if e.kind == "magic":
                self.counters.bad_magic += 1
            else:
                self.counters.bad_crc += 1
            self.frames_since_good += 1
            self.peer_rxrdy = self.peer_erxrdy = False  # unknown: send nothing until a good frame says otherwise
            return None
        self.frames_since_good = 0
        self.counters.frames_rx += 1
        if self.fpga and f.flags & FLAG_RESET and not f.payload and raw[HEADER_LEN:HEADER_LEN + 4] == RESET_MAGIC:
            self.resets_seen += 1
        if self.last_rx_seq is not None and f.seq != (self.last_rx_seq + 1) & 0xFF:
            self.counters.seq_gaps += 1
        self.last_rx_seq = f.seq
        self.peer_rxrdy, self.peer_usb_up = f.rxrdy, f.usb_up
        self.peer_erxrdy = self.engine and f.erxrdy
        q, cap = (self.erx, self.erx_capacity) if (self.engine and f.engine) else (self.rx, self.rx_capacity)
        room = cap - len(q)
        q.extend(f.payload[:room])
        self.counters.rx_overrun += max(0, len(f.payload) - room)
        return f


def exchange(fpga: Endpoint, mcu: Endpoint, corrupt=None) -> tuple[bytes, bytes]:
    """One full-duplex frame: both sides build their frame first (as the hardware does), then each takes
    the other's.  ``corrupt(mosi, miso) -> (mosi, miso)`` may alter the bytes on the wires (tests)."""
    mosi, miso = fpga.next_frame(), mcu.next_frame()
    if corrupt is not None:
        mosi, miso = corrupt(mosi, miso)
    fpga.receive(miso)
    mcu.receive(mosi)
    return mosi, miso


def missing_mcu_frame(level: int = 1) -> bytes:
    """What the FPGA clocks in when nothing drives MISO: all ones (the platform's pull-up) or all zeros."""
    return bytes([0xFF if level else 0x00]) * FRAME_LEN
