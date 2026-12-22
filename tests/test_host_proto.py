"""glonass/host_proto.py: the frame codec, and its constants against the firmware's (firmware/gnss/proto.h).

The byte vectors are the ones docs/firmware/registers.md shows.  That the firmware's own codec (proto.c) and this one
understand each other is covered where the compiled firmware runs: tests/test_fw_gnss_host.py and, for frames built
by this module, tests/test_carrier_update.py.  No serial port is opened.
"""

from __future__ import annotations

import ctypes
import re
import sys
from pathlib import Path

import numpy as np
import pytest

from glonass import boards, max2769b
from glonass import host_proto as proto

ROOT = Path(__file__).resolve().parents[1]
PROTO_H = (ROOT / "firmware" / "gnss" / "proto.h").read_text(encoding="utf-8")
GNSS_CFG_H = (ROOT / "firmware" / "gnss" / "gnss_cfg.h").read_text(encoding="utf-8")


def _defines(pattern: str, text: str = PROTO_H) -> dict[str, int]:
    """{name: value} of the header's `#define <pattern> <number>` lines."""
    return {name: int(value.rstrip("u"), 0)
            for name, value in re.findall(rf"^#define ({pattern}) (0x[0-9A-Fa-f]+u?|\d+u?)\b", text, re.M)}


# --------------------------------------------------------------------------
# Codec
# --------------------------------------------------------------------------
class TestCrc:
    def test_check_value(self):
        # The canonical CRC-16/CCITT-FALSE check value.
        assert proto.crc16_ccitt_false(b"123456789") == 0x29B1
        assert proto.crc16_bitwise(b"123456789") == 0x29B1

    def test_init_and_empty(self):
        assert proto.crc16_ccitt_false(b"") == 0xFFFF
        assert proto.CRC_POLY == 0x1021 and proto.CRC_INIT == 0xFFFF

    def test_single_bytes_and_continuation(self):
        # 0xFFFF ^ (0x00 << 8) pushed through eight 0x1021 steps is 0xE1F0; 0xFF cancels the top byte of the
        # init value and leaves 0xFF00
        assert proto.crc16_ccitt_false(b"\x00") == proto.crc16_bitwise(b"\x00") == 0xE1F0
        assert proto.crc16_ccitt_false(b"\xff") == proto.crc16_bitwise(b"\xff") == 0xFF00
        a, b = b"GLONASS", b"-L1 carrier"
        assert proto.crc16_ccitt_false(b, proto.crc16_ccitt_false(a)) == proto.crc16_ccitt_false(a + b)

    def test_table_matches_bitwise(self):
        rng = np.random.default_rng(0)
        for n in (1, 2, 7, 64, 300):
            data = rng.integers(0, 256, n, dtype=np.uint8).tobytes()
            assert proto.crc16_ccitt_false(data) == proto.crc16_bitwise(data)


class TestFrameLayout:
    def test_sync_type_length_le_payload_crc(self):
        fr = proto.encode_frame(0x02, bytes([0x59, 0x08, 0x04, 0x01, 0x00]))
        assert fr[:2] == b"\xa5\x5a"
        assert fr[2] == 0x02
        assert fr[3:5] == b"\x05\x00"  # length 5, little-endian
        assert fr[5:10] == bytes([0x59, 0x08, 0x04, 0x01, 0x00])
        crc = proto.crc16_ccitt_false(fr[2:10])
        assert fr[10:12] == crc.to_bytes(2, "little") and proto.CRC_BYTE_ORDER == "little"
        assert len(fr) == 12

    def test_documented_vectors(self):
        """docs/firmware/registers.md, "Worked example" and the ID request."""
        assert proto.encode_id_request().hex(" ").upper() == "A5 5A 01 00 00 AC FB"
        assert proto.encode_reg_read(0x5F).hex(" ").upper() == "A5 5A 03 01 00 5F 36 83"
        assert proto.encode_reg_read_reply(0x5F, 0xF2).hex(" ").upper() == "A5 5A 83 05 00 5F F2 00 00 00 83 7F"
        assert proto.encode_reg_write(0x03, 0xDEADBEEF).hex().upper() == "A55A02050003EFBEADDE86DD"

    def test_the_park_frame_is_the_one_the_interrupt_looks_for(self, mingw_gcc):
        """The receive interrupt acts on these exact 12 bytes.  uart_init() builds them at start-up (uart.c
        park_frame), so the compiled firmware is asked for them after its boot."""
        sys.path.insert(0, str(ROOT / "firmware" / "gnss" / "host"))
        import gnss_host

        h = gnss_host.HostHarness(None)
        h.L.uart_park_frame.restype = ctypes.c_void_p
        assert ctypes.string_at(h.L.uart_park_frame(), 12) == proto.encode_reg_write(proto.REG_PARK, proto.PARK_MAGIC)

    def test_reg_write_payload_is_addr_u8_data_u32_le(self):
        fr = proto.encode_reg_write(0x45, 0x01020304)
        assert fr[5:10] == b"\x45\x04\x03\x02\x01"
        assert proto.parse_reg_write(fr[5:10]) == (0x45, 0x01020304)

    def test_reg_read_and_reply(self):
        fr = proto.encode_reg_read(0x0C)
        assert fr[5:6] == b"\x0c" and proto.parse_reg_read(fr[5:6]) == 0x0C
        reply = proto.encode_reg_read_reply(proto.REG_ID, proto.ID_VALUE)
        assert proto.parse_reg_read_reply(reply[5:10]) == (0x00, 0x474C0300)

    def test_id_reply_ascii(self):
        text = "GLONASS-L1 carrier fw v3.0 GNSS live"
        fr = proto.encode_id_reply(text)
        assert proto.parse_id_reply(fr[5:-2]) == text
        assert text.startswith(proto.ID_PREFIX_CARRIER)

    def test_bounds(self):
        with pytest.raises(ValueError):
            proto.encode_frame(0x100)
        with pytest.raises(ValueError):
            proto.encode_frame(0x01, b"\x00" * 65536)
        with pytest.raises(ValueError):
            proto.encode_reg_write(0x100, 0)
        with pytest.raises(ValueError):
            proto.encode_reg_write(0, 1 << 32)
        with pytest.raises(ValueError):
            proto.encode_reg_read(-1)
        with pytest.raises(ValueError):
            proto.parse_reg_read_reply(b"\x00\x00")
        with pytest.raises(ValueError):
            proto.parse_reg_write(b"\x00")
        with pytest.raises(ValueError):
            proto.parse_reg_read(b"")


class TestFrameDecoder:
    def test_single_frame(self):
        d = proto.FrameDecoder()
        frames = d.feed(proto.encode_reg_read_reply(0x01, 0x1F))
        assert frames == [proto.Frame(0x83, b"\x01\x1f\x00\x00\x00")]
        assert d.pending == 0 and (d.frames, d.bad_crc, d.resyncs) == (1, 0, 0)

    def test_byte_at_a_time_and_concatenated(self):
        stream = proto.encode_id_reply("x") + proto.encode_frame(0xA0, bytes(range(40))) + proto.encode_reg_read_reply(2, 3)
        d = proto.FrameDecoder()
        got = []
        for b in stream:
            got += d.feed(bytes([b]))
        assert [f.type for f in got] == [0x81, 0xA0, 0x83]
        assert proto.FrameDecoder().feed(stream) == got

    def test_frames_between_nmea_sentences(self):
        """Replies come between two sentences of the same port; the text is skipped and counted."""
        nmea = b"$GLGGA,000000.00,,,,,0,00,,,M,,M,,*79\r\n"
        d = proto.FrameDecoder()
        got = d.feed(nmea + proto.encode_reg_read_reply(0x42, 7) + nmea + proto.encode_reg_read_reply(0x41, 5) + nmea)
        assert [proto.parse_reg_read_reply(f.payload) for f in got] == [(0x42, 7), (0x41, 5)]
        assert d.resyncs == 3 * len(nmea) and d.bad_crc == 0 and d.pending == 0

    def test_garbage_before_sync_and_split_sync(self):
        d = proto.FrameDecoder()
        fr = proto.encode_reg_read_reply(4, 0x4B00)
        assert d.feed(b"\x00\xff\x5a\xa5") == []  # trailing A5 kept as a possible sync start
        assert d.pending == 1
        assert d.feed(fr[1:]) == [proto.Frame(0x83, b"\x04\x00\x4b\x00\x00")]
        assert d.resyncs == 3

    def test_bad_crc_is_skipped_and_stream_recovers(self):
        good = proto.encode_reg_read_reply(1, 2)
        bad = bytearray(good)
        bad[7] ^= 0x01  # corrupt a payload byte
        d = proto.FrameDecoder()
        frames = d.feed(bytes(bad) + good)
        assert frames == [proto.Frame(0x83, b"\x01\x02\x00\x00\x00")]
        assert d.bad_crc == 1

    def test_rejects_byte_swapped_crc_and_names_it(self):
        """Little-endian only: accepting the swapped order too would double the false-accept rate and hide an
        encoder that has it wrong."""
        fr = proto.encode_reg_read_reply(1, 2)
        assert fr[-2] != fr[-1]  # otherwise the two orders are indistinguishable
        swapped = fr[:-2] + fr[-1:] + fr[-2:-1]
        d = proto.FrameDecoder()
        assert d.feed(fr) == [proto.Frame(0x83, b"\x01\x02\x00\x00\x00")]
        assert d.feed(swapped) == []
        assert d.bad_crc == 1 and d.bad_crc_swapped == 1
        bad = bytearray(fr)
        bad[7] ^= 0x01
        assert d.feed(bytes(bad)) == []
        assert d.bad_crc == 2 and d.bad_crc_swapped == 1  # plain corruption is not "swapped"

    def test_sync_bytes_inside_payload(self):
        payload = b"\xa5\x5a\xa5\x5a\x00\x01"
        d = proto.FrameDecoder()
        assert d.feed(proto.encode_frame(0x90, payload)) == [proto.Frame(0x90, payload)]

    def test_waits_for_incomplete_frame(self):
        fr = proto.encode_frame(0xA0, bytes(100))
        d = proto.FrameDecoder()
        assert d.feed(fr[:-1]) == []
        assert d.feed(fr[-1:]) == [proto.Frame(0xA0, b"\x00" * 100)]

    def test_oversize_length_is_noise(self):
        noise = bytes([0xA5, 0x5A, 0x01, 0xFF, 0xFF]) + proto.encode_id_request()
        assert [f.type for f in proto.FrameDecoder().feed(noise)] == [0x01]


# --------------------------------------------------------------------------
# The constants, against the firmware's header
# --------------------------------------------------------------------------
class TestAgreesWithTheFirmware:
    def test_registers(self):
        pr = {name[3:]: value for name, value in _defines(r"PR_\w+").items()}
        assert len(pr) > 60, "proto.h's PR_ table was not found"
        mine = {name: addr for addr, name in proto.REG_NAMES.items()}
        # proto.h names the first of the five MAX2769B words and counts from there (proto.c reg_read)
        words = {"MAX2769B_CONF1": 0, "MAX2769B_CONF2": 1, "MAX2769B_PLLCONF": 2, "MAX2769B_DIV": 3, "MAX2769B_FDIV": 4}
        pr |= {name: pr["MAX2769B_CONF1"] + i for name, i in words.items()}
        assert mine == pr
        assert len(set(mine.values())) == len(mine)
        assert {n: getattr(proto, f"REG_{n}") for n in pr} == pr

    def test_frame_types(self):
        pt = _defines(r"PT_\w+")
        assert pt == {
            "PT_ID_REQ": proto.TYPE_ID_REQ, "PT_REG_WR": proto.TYPE_REG_WRITE, "PT_REG_RD": proto.TYPE_REG_READ,
            "PT_SCN_CTRL": proto.TYPE_SCN_CTRL, "PT_RX_STATUS": proto.TYPE_RX_STATUS, "PT_UPDATE": proto.TYPE_UPDATE,
            "PT_ID_REP": proto.TYPE_ID_REPLY, "PT_REG_RD_REP": proto.TYPE_REG_READ_REPLY,
            "PT_SCN_REP": proto.TYPE_SCN_REPLY, "PT_RX_STATUS_REP": proto.TYPE_RX_STATUS_REPLY,
            "PT_UPDATE_REP": proto.TYPE_UPDATE_REPLY}
        assert (proto.TYPE_ID_REQ, proto.TYPE_ID_REPLY) == (0x01, 0x81)
        assert (proto.TYPE_REG_WRITE, proto.TYPE_REG_READ, proto.TYPE_REG_READ_REPLY) == (0x02, 0x03, 0x83)

    def test_magic_words_and_build_flags(self):
        magic = _defines(r"\w+_MAGIC")
        assert magic == {n: getattr(proto, n) for n in ("PARK_MAGIC", "REBOOT_MAGIC", "FE_RESEND_MAGIC", "FE_CYCLE_MAGIC")}
        assert {n: v.to_bytes(4, "big") for n, v in magic.items()} == {
            "PARK_MAGIC": b"PARK", "REBOOT_MAGIC": b"REBO", "FE_RESEND_MAGIC": b"FERS", "FE_CYCLE_MAGIC": b"CHIP"}
        flags = dict(re.findall(r"^#define BF_(\w+) \(1u << (\d)\)", PROTO_H, re.M))
        assert {n: 1 << int(b) for n, b in flags.items()} == {
            n: getattr(proto, f"BUILD_FLAG_{n}") for n in ("XIP", "PARK", "GNSS", "HARNESS")}

    def test_identity(self):
        assert _defines("GNSS_ID_VALUE")["GNSS_ID_VALUE"] == proto.ID_VALUE == 0x474C0300
        assert proto.id_version(proto.ID_VALUE) == "GL v3.0"
        assert f"GLONASS-L1 {boards.CARRIER.id_tag} fw v" == proto.ID_PREFIX_CARRIER
        assert '#define GNSS_ID_STRING "GLONASS-L1 " GLONASS_BOARD_ID_TAG " fw v3.0 GNSS"' in PROTO_H

    def test_baud(self):
        assert _defines("GNSS_UART_BAUD", GNSS_CFG_H)["GNSS_UART_BAUD"] == proto.RECEIVER_BAUD == 115_200
        assert f"#if GNSS_UART_BAUD < {proto.UART_BAUD_MIN} || GNSS_UART_BAUD > {proto.UART_BAUD_MAX}" in GNSS_CFG_H

    def test_build_id_is_the_identifiers_crc32(self):
        # CRC-32 check value
        assert proto.build_id_of("123456789") == 0xCBF43926

    def test_readback_fields_match_design_configuration(self):
        cfg = max2769b.design_configuration()
        assert [a for a, _ in proto.MAX2769B_READBACK] == [0x08, 0x09, 0x0A, 0x0B, 0x0C]
        words = [getattr(cfg, f) for _, f in proto.MAX2769B_READBACK]
        assert words == [0xA29B80D, 0x855028C, 0x9EC0000, 0x00A6008, 0x7000070]
        assert [a for a, _ in cfg.as_writes()] == [0, 1, 3, 4, 5, 2, 6, 7]
