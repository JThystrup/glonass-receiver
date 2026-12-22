"""The receiver's binary serial protocol: frame codec, register addresses, magic words.

This is the PC's side of ``firmware/gnss/proto.h`` and ``proto.c``.  The protocol shares the serial port with the
NMEA text: a host that sends nothing only sees NMEA, and replies are whole frames between two sentences.
``docs/firmware/registers.md`` explains every register; ``docs/guides/read-registers.md`` and
``examples/read_registers.py`` show how to use this module.  ``tests/test_host_proto.py`` compares every constant
below with proto.h.

Frame (both directions)::

    A5 5A | type u8 | length u16 LE | payload[length] | crc u16 LE

``crc`` is CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no reflection, no xorout; check value of b"123456789"
is 0x29B1) over ``type + length + payload``.  Every multi-byte field is little-endian, the CRC included.

Requests and their replies::

    0x01 ID request        (no payload)            -> 0x81 ASCII "GLONASS-L1 carrier fw v3.0 GNSS live"
    0x02 register write    (addr u8, value u32 LE) -> no reply: read the register back
    0x03 register read     (addr u8)               -> 0x83 (addr u8, value u32 LE)
    0x20 scenario control  (op u8)                 -> 0xA0 scenario status, 40 bytes
    0x21 receiver status   (no payload)            -> 0xA1 receiver status, 32 bytes
    0x30 flash update      (glonass/flash_update.py) -> 0xB0
"""

from __future__ import annotations

import struct
import zlib
from dataclasses import dataclass

SYNC = b"\xa5\x5a"
HEADER_LEN = len(SYNC) + 1 + 2  # sync, type, length
CRC_LEN = 2
MAX_PAYLOAD = 0xFFFF  # what the length field can say; the firmware accepts far less (proto.h PROTO_RX_MAX_PAYLOAD)

CRC_POLY = 0x1021
CRC_INIT = 0xFFFF
CRC_BYTE_ORDER = "little"

# Frame types, host -> receiver
TYPE_ID_REQ = 0x01
TYPE_REG_WRITE = 0x02
TYPE_REG_READ = 0x03
TYPE_SCN_CTRL = 0x20
TYPE_RX_STATUS = 0x21
TYPE_UPDATE = 0x30
# receiver -> host
TYPE_ID_REPLY = 0x81
TYPE_REG_READ_REPLY = 0x83
TYPE_SCN_REPLY = 0xA0
TYPE_RX_STATUS_REPLY = 0xA1
TYPE_UPDATE_REPLY = 0xB0

# The ID text is "GLONASS-L1 <board> fw v3.0 GNSS" and " live" or " harness"; the board's name is
# glonass/boards.py id_tag.
ID_PREFIX_CARRIER = "GLONASS-L1 carrier fw v"
ID_VALUE = 0x474C0300  # register ID: 'GL', v3.0

# --------------------------------------------------------------------------
# Register map (u8 address, u32 value; the names are proto.h's PR_*)
# --------------------------------------------------------------------------
REG_ID = 0x00
REG_UPTIME_S = 0x07
REG_MAX2769B_CONF1 = 0x08  # the RF chip's configuration words as programmed
REG_MAX2769B_CONF2 = 0x09
REG_MAX2769B_PLLCONF = 0x0A
REG_MAX2769B_DIV = 0x0B
REG_MAX2769B_FDIV = 0x0C
REG_UART_BAUD = 0x1B
REG_BUILD_ID = 0x1C  # build_id_of() of the SoC the firmware was built for (0: none)
REG_BUILD_FLAGS = 0x1D  # BUILD_FLAG_*
REG_PARK = 0x1E  # w PARK_MAGIC: the CPU stops, with no flash access, until a reset
REG_REBOOT = 0x1F  # w REBOOT_MAGIC: reset the SoC; the BIOS loads the firmware again
REG_MODE = 0x40
REG_TRACKED = 0x41
REG_FIXES = 0x42
REG_CPU_PERMILLE = 0x43
REG_HEALTH = 0x44
REG_NMEA_CFG = 0x45
REG_SAMPLE_LO = 0x46
REG_SAMPLE_HI = 0x47
REG_SCN_STATE = 0x48
REG_SCN_NEXT_RECORD = 0x49
REG_ISR_MAX_US = 0x4A
REG_TTFF_MS = 0x4B
REG_LAT_E7 = 0x4C
REG_LON_E7 = 0x4D
REG_ALT_MSL_CM = 0x4E
REG_BOOT_FLAGS = 0x4F
REG_ACQ_CAND = 0x50
REG_SAMPLE_RATE_HZ = 0x51
REG_STACK_PEAK = 0x52
REG_STACK_SIZE = 0x53
REG_LED = 0x54
REG_STREAM_TIMEOUTS = 0x55
REG_STREAM_CDC_DROPS = 0x56
REG_STREAM_LIVE_DROPS = 0x57
REG_STREAM_FAULTS_BASE = 0x58
REG_ALT_HOLD_CM = 0x59
REG_FIXES_2D = 0x5A
REG_CODE_LOSSES = 0x5B
REG_PPS_CFG = 0x5C
REG_PPS_OFFSET_NS = 0x5D
REG_PPS_LIMIT_NS = 0x5E
REG_PPS_STATE = 0x5F
REG_PPS_EDGES = 0x60
REG_PPS_LATES = 0x61
REG_TIME_UNC_NS = 0x62
REG_TIME_REJECTS = 0x63
REG_POS_LAT_E7 = 0x64
REG_POS_LON_E7 = 0x65
REG_POS_HGT_CM = 0x66
REG_POS_SIGMA_CM = 0x67
REG_POS_STATE = 0x68
REG_TIME_SRC_CFG = 0x69
REG_TIME_SRC = 0x6A
REG_TIME_ONLY_COUNT = 0x6B
REG_CH_DROPS = 0x6C
REG_RESEARCHES = 0x6D
REG_HANDBACKS = 0x6E
REG_BG_CPU_PERMILLE = 0x6F
REG_BG_SEARCH = 0x70
REG_BG_LATE = 0x71
REG_FE_WRITES = 0x72  # w FE_RESEND_MAGIC: send the RF chip's configuration again
REG_ENGINE = 0x73
REG_ENGINE_SHADOW = 0x74
REG_NAV_MODEL = 0x75
REG_KF_STATUS = 0x76
REG_FE_CYCLES = 0x77  # w FE_CYCLE_MAGIC: cycle the RF chip's CHIPEN (the receiver restarts)
REG_FE_WDOG = 0x78

REG_NAMES = {value: name[4:] for name, value in list(globals().items()) if name.startswith("REG_")}

# The five MAX2769B words in register order, each with the glonass.max2769b.Configuration field that holds the
# design's value
MAX2769B_READBACK = (
    (REG_MAX2769B_CONF1, "conf1"),
    (REG_MAX2769B_CONF2, "conf2"),
    (REG_MAX2769B_PLLCONF, "pllconf"),
    (REG_MAX2769B_DIV, "div"),
    (REG_MAX2769B_FDIV, "fdiv"),
)

# A write to these registers does nothing without its magic word
PARK_MAGIC = 0x5041524B  # 'PARK'
REBOOT_MAGIC = 0x5245424F  # 'REBO'
FE_RESEND_MAGIC = 0x46455253  # 'FERS'
FE_CYCLE_MAGIC = 0x43484950  # 'CHIP'

BUILD_FLAG_XIP = 1 << 0  # the code runs in place from the SPI flash (the fallback image)
BUILD_FLAG_PARK = 1 << 1  # REG_PARK works
BUILD_FLAG_GNSS = 1 << 3  # the receiver application
BUILD_FLAG_HARNESS = 1 << 4  # virtual front end and scenario player instead of the RF module

# The serial port after boot, 8N1: NMEA and this protocol alike (firmware/gnss/gnss_cfg.h GNSS_UART_BAUD).  The
# host tools take their default from here.  The STM32's USB port ignores the baud.
RECEIVER_BAUD = 115_200
UART_BAUD_MIN = 9_600  # the range the firmware's build accepts
UART_BAUD_MAX = 4_000_000


def build_id_of(identifier: str) -> int:
    """REG_BUILD_ID for a SoC identifier string (csr.csv constant config_identifier)."""
    return zlib.crc32(identifier.encode("latin1")) & 0xFFFFFFFF


def id_version(value: int) -> str:
    """``0x474C0300`` -> ``"GL v3.0"``."""
    tag = bytes([(value >> 24) & 0xFF, (value >> 16) & 0xFF]).decode("ascii", "replace")
    return f"{tag} v{(value >> 8) & 0xFF}.{value & 0xFF}"


# --------------------------------------------------------------------------
# CRC-16/CCITT-FALSE
# --------------------------------------------------------------------------
def _make_table() -> list[int]:
    table = []
    for byte in range(256):
        crc = byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ CRC_POLY) if crc & 0x8000 else (crc << 1)
            crc &= 0xFFFF
        table.append(crc)
    return table


_CRC_TABLE = _make_table()


def crc16_ccitt_false(data: bytes | bytearray | memoryview, crc: int = CRC_INIT) -> int:
    for b in bytes(data):
        crc = ((crc << 8) & 0xFFFF) ^ _CRC_TABLE[((crc >> 8) ^ b) & 0xFF]
    return crc


def crc16_bitwise(data: bytes, crc: int = CRC_INIT) -> int:
    """The bit-serial form, as proto.c computes it; the tests check :func:`crc16_ccitt_false` against it."""
    for b in bytes(data):
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ CRC_POLY) if crc & 0x8000 else (crc << 1)
            crc &= 0xFFFF
    return crc


# --------------------------------------------------------------------------
# Frames
# --------------------------------------------------------------------------
@dataclass(frozen=True)
class Frame:
    type: int
    payload: bytes

    def __repr__(self) -> str:
        head = self.payload[:16].hex()
        more = "..." if len(self.payload) > 16 else ""
        return f"Frame(type=0x{self.type:02X}, len={len(self.payload)}, payload={head}{more})"


def encode_frame(ftype: int, payload: bytes = b"") -> bytes:
    if not 0 <= ftype <= 0xFF:
        raise ValueError("frame type is one byte")
    payload = bytes(payload)
    if len(payload) > MAX_PAYLOAD:
        raise ValueError(f"payload {len(payload)} exceeds {MAX_PAYLOAD}")
    body = bytes([ftype]) + struct.pack("<H", len(payload)) + payload
    crc = crc16_ccitt_false(body)
    return SYNC + body + crc.to_bytes(2, CRC_BYTE_ORDER)


class FrameDecoder:
    """Incremental decoder. Feed it whatever bytes arrive, NMEA text included; get back complete frames.

    It hunts for the ``A5 5A`` sync again after text, garbage or a CRC failure, so a USB port that goes away and
    comes back mid-stream costs at most the frame in flight. A header announcing more than ``max_payload`` bytes
    is treated as noise rather than waited for: the receiver never sends more than 64 (proto.h PROTO_MAX_PAYLOAD),
    and without the guard a corrupted length field would stall the decoder for up to 64 KB of stream.
    """

    def __init__(self, max_payload: int = 1024) -> None:
        self.max_payload = max_payload
        self._buf = bytearray()
        self.frames = 0
        self.bad_crc = 0
        self.bad_crc_swapped = 0  # those of bad_crc whose trailer was the byte-swapped CRC: a wrong encoder, not noise
        self.resyncs = 0  # bytes skipped hunting for sync

    def reset(self) -> None:
        self._buf.clear()

    @property
    def pending(self) -> int:
        return len(self._buf)

    def feed(self, data: bytes | bytearray | memoryview) -> list[Frame]:
        self._buf.extend(data)
        out: list[Frame] = []
        buf = self._buf
        while True:
            idx = buf.find(SYNC)
            if idx < 0:
                # Keep a trailing 0xA5 -- the 0x5A may be in the next read.
                keep = 1 if buf and buf[-1] == SYNC[0] else 0
                self.resyncs += len(buf) - keep
                del buf[: len(buf) - keep]
                break
            if idx:
                self.resyncs += idx
                del buf[:idx]
            if len(buf) < HEADER_LEN:
                break
            length = buf[3] | (buf[4] << 8)
            if length > self.max_payload:
                self.resyncs += 1
                del buf[:1]
                continue
            total = HEADER_LEN + length + CRC_LEN
            if len(buf) < total:
                break
            body = bytes(buf[2 : HEADER_LEN + length])
            trailer = bytes(buf[HEADER_LEN + length : total])
            crc = crc16_ccitt_false(body)
            if trailer != crc.to_bytes(2, CRC_BYTE_ORDER):
                self.bad_crc += 1
                if trailer == crc.to_bytes(2, "big"):
                    self.bad_crc_swapped += 1
                del buf[:1]  # skip this sync byte and hunt again
                continue
            out.append(Frame(body[0], body[3:]))
            self.frames += 1
            del buf[:total]
        return out


# --------------------------------------------------------------------------
# Payloads, host side
# --------------------------------------------------------------------------
def encode_id_request() -> bytes:
    return encode_frame(TYPE_ID_REQ)


def encode_reg_write(addr: int, value: int) -> bytes:
    if not 0 <= addr <= 0xFF:
        raise ValueError("register address is one byte")
    if not 0 <= value <= 0xFFFFFFFF:
        raise ValueError("register value is u32")
    return encode_frame(TYPE_REG_WRITE, struct.pack("<BI", addr, value))


def encode_reg_read(addr: int) -> bytes:
    if not 0 <= addr <= 0xFF:
        raise ValueError("register address is one byte")
    return encode_frame(TYPE_REG_READ, bytes([addr]))


def parse_reg_read_reply(payload: bytes) -> tuple[int, int]:
    if len(payload) != 5:
        raise ValueError(f"reg read reply payload must be 5 bytes, got {len(payload)}")
    addr, value = struct.unpack("<BI", payload)
    return addr, value


def parse_id_reply(payload: bytes) -> str:
    return bytes(payload).rstrip(b"\x00").decode("ascii", "replace")


# --------------------------------------------------------------------------
# Payloads, receiver side: for the simulated receivers in the tests
# --------------------------------------------------------------------------
def encode_id_reply(text: str) -> bytes:
    return encode_frame(TYPE_ID_REPLY, text.encode("ascii"))


def encode_reg_read_reply(addr: int, value: int) -> bytes:
    return encode_frame(TYPE_REG_READ_REPLY, struct.pack("<BI", addr, value & 0xFFFFFFFF))


def parse_reg_write(payload: bytes) -> tuple[int, int]:
    if len(payload) != 5:
        raise ValueError(f"reg write payload must be 5 bytes, got {len(payload)}")
    addr, value = struct.unpack("<BI", payload)
    return addr, value


def parse_reg_read(payload: bytes) -> int:
    if len(payload) != 1:
        raise ValueError(f"reg read payload must be 1 byte, got {len(payload)}")
    return payload[0]
