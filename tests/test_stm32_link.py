"""The STM32 firmware's link module (firmware/stm32/src/link.c, built for the host by
firmware/stm32/host/stm32_host.py) against the reference model glonass/mcu_link.py (docs/MCU_LINK.md).

CRC-8, encode / decode, a lock-step differential run (the C MCU and the model's MCU fed the same frames, the
same corruptions, the same application behaviour: every MISO frame byte-identical, every counter equal),
sequence gaps, bad magic / CRC / length, the 118-byte RXRDY rule, RXRDY 0 after a bad frame, the USB-closed rule
(RXRDY kept 1, payload dropped and counted, USB_UP 0), short frames, the counters.  Default tier, ~2 s.
The co-simulation with the gateware is tests/test_stm32_cosim.py.
"""

from __future__ import annotations

import importlib.util
import random
import re
import sys
from pathlib import Path

import pytest

from glonass import mcu_link as M

REPO = Path(__file__).resolve().parents[1]
STM32 = REPO / "firmware" / "stm32"


def _host():
    spec = importlib.util.spec_from_file_location("stm32_host_tests", STM32 / "host" / "stm32_host.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules["stm32_host_tests"] = mod
    spec.loader.exec_module(mod)
    return mod


H = _host()


@pytest.fixture(scope="module")
def lib(mingw_gcc):
    return H.load(H.build_dll())


def _model_counters(ep) -> list[int]:
    c = ep.counters
    return [c.frames_tx, c.frames_rx, c.bad_magic, c.bad_crc, c.seq_gaps, c.tx_nolink, c.rx_overrun]


def _c_counters(ep) -> list[int]:
    return ep.counter_list()[:7]


# ----------------------------------------------------------------------------------------- frame helpers
def test_constants_match_the_model():
    hdr = (STM32 / "src" / "link.h").read_text(encoding="utf-8")
    want = {"LINK_FRAME_LEN": M.FRAME_LEN, "LINK_HEADER_LEN": M.HEADER_LEN, "LINK_PAYLOAD_MAX": M.PAYLOAD_MAX,
            "LINK_MAGIC_FPGA": M.MAGIC_FPGA, "LINK_MAGIC_MCU": M.MAGIC_MCU, "LINK_FLAG_RXRDY": M.FLAG_RXRDY,
            "LINK_FLAG_USB_UP": M.FLAG_USB_UP, "LINK_TIMEOUT_FRAMES": M.LINK_TIMEOUT_FRAMES}
    for name, val in want.items():
        m = re.search(rf"#define {name}\s+(0x[0-9A-Fa-f]+|\d+)u", hdr)
        assert m and int(m.group(1), 0) == val, name
    assert "#define LINK_RXRDY_ROOM     (2u * LINK_PAYLOAD_MAX)" in hdr and M.RXRDY_ROOM == 118


def test_crc8_matches_the_model(lib):
    assert H.crc8(lib, b"123456789") == 0xF4 == M.crc8(b"123456789")
    rng = random.Random(7)
    for n in list(range(0, 70)) + [rng.randrange(1, 300) for _ in range(50)]:
        data = bytes(rng.randrange(256) for _ in range(n))
        assert H.crc8(lib, data) == M.crc8(data)
        if n > 4:  # the word loop at every alignment
            assert H.crc8(lib, data[1:]) == M.crc8(data[1:]) and H.crc8(lib, data[3:]) == M.crc8(data[3:])


def test_crc8_slicing_tables():
    """src/crc8_tables.h: t[k][x] = crc8 of byte x followed by k zero bytes (the slicing-by-4 tables)."""
    txt = (STM32 / "src" / "crc8_tables.h").read_text(encoding="utf-8")
    vals = [int(v, 16) for v in re.findall(r"0x([0-9A-F]{2}),", txt[txt.index("crc8_t[4][256]"):])]
    assert len(vals) == 1024
    for k in range(4):
        assert vals[256 * k:256 * (k + 1)] == [M.crc8(bytes([x]) + bytes(k)) for x in range(256)], k


def test_encode_matches_the_model(lib):
    rng = random.Random(11)
    for _ in range(300):
        magic = rng.choice([M.MAGIC_FPGA, M.MAGIC_MCU])
        seq, flags = rng.randrange(256), rng.randrange(4)
        payload = bytes(rng.randrange(256) for _ in range(rng.randrange(60)))
        assert H.encode(lib, magic, seq, flags, payload) == M.encode(magic, seq, flags, payload)


def _model_kind(raw: bytes, magic: int) -> int:
    try:
        M.decode(raw, magic)
    except M.FrameError as e:
        return {"magic": H.LINK_BAD_MAGIC, "crc": H.LINK_BAD_CRC, "length": H.LINK_BAD_LENGTH}[e.kind]
    return H.LINK_OK


def test_decode_classifies_like_the_model(lib):
    rng = random.Random(13)
    frames = [M.missing_mcu_frame(0), M.missing_mcu_frame(1)]
    for _ in range(400):
        raw = bytearray(M.encode(M.MAGIC_FPGA, rng.randrange(256), rng.randrange(2),
                                 bytes(rng.randrange(256) for _ in range(rng.randrange(60)))))
        kind = rng.randrange(5)
        if kind == 1:
            raw[rng.randrange(64)] ^= 1 << rng.randrange(8)  # any single bit, magic and CRC included
        elif kind == 2:
            raw[1] = rng.randrange(60, 256)
            raw[63] = M.crc8(bytes(raw[:63]))  # a good CRC over an impossible length
        elif kind == 3:
            raw = bytearray(rng.randrange(256) for _ in range(64))
        frames.append(bytes(raw))
    kinds = set()
    for raw in frames:
        want = _model_kind(raw, M.MAGIC_FPGA)
        assert H.decode(lib, raw, M.MAGIC_FPGA) == want
        kinds.add(want)
    assert kinds == {H.LINK_OK, H.LINK_BAD_MAGIC, H.LINK_BAD_CRC, H.LINK_BAD_LENGTH}


# ------------------------------------------------------------------------ lock step against the model
def _lockstep(lib, seed: int, capacity: int, frames: int = 600):
    """An FPGA model talks to the C MCU; a model MCU receives the same MOSI frames and its MISO frames must be
    byte-identical to the C ones.  Random traffic both ways, random corruption on either wire, random readers."""
    rng = random.Random(seed)
    fpga = M.Endpoint(fpga=True, rx_capacity=128)
    model = M.Endpoint(fpga=False, rx_capacity=capacity, usb_up=True)
    c = H.CEndpoint(lib, rx_capacity=capacity, usb_up=True)
    sent_up, sent_down, got_c, got_m, got_fpga = bytearray(), bytearray(), bytearray(), bytearray(), bytearray()
    stall = 0
    for i in range(frames):
        if rng.random() < 0.4:
            d = bytes(rng.randrange(256) for _ in range(rng.randrange(1, 90)))
            fpga.send(d)
            sent_up += d
        if rng.random() < 0.3 and len(c.tx) < 3000:
            d = bytes(rng.randrange(256) for _ in range(rng.randrange(1, 70)))
            assert c.send(d) == len(d)
            model.send(d)
            sent_down += d
        mosi = fpga.next_frame()
        miso_c, miso_m = c.next_frame(), model.next_frame()
        assert miso_c == miso_m, f"seed {seed} frame {i}: MISO differs"
        r = rng.random()
        if r < 0.03:
            mosi = bytearray(mosi)
            mosi[rng.randrange(64)] ^= 1 << rng.randrange(8)
            mosi = bytes(mosi)
        elif r < 0.05:
            mosi = M.missing_mcu_frame(rng.randrange(2))
        elif r < 0.06:
            mosi = bytearray(mosi)
            mosi[1] = 60 + rng.randrange(196)
            mosi[63] = M.crc8(bytes(mosi[:63]))
            mosi = bytes(mosi)
        elif r < 0.09:
            miso_c = bytes([miso_c[0] ^ 0x10]) + miso_c[1:]
        fpga.receive(miso_c)
        c.receive(mosi)
        model.receive(mosi)
        # the applications: sometimes slow, sometimes stopped (flow control both ways)
        if rng.random() < 0.7:
            n = rng.choice([None, rng.randrange(0, 80)])
            a, b = c.take(n), model.take(n)
            assert a == b
            got_c += a
            got_m += b
        if rng.random() < 0.6:
            got_fpga += fpga.take(rng.choice([None, rng.randrange(0, 80)]))
        assert _c_counters(c) == _model_counters(model), f"seed {seed} frame {i}"
        assert (c.peer_rxrdy, c.peer_usb_up, c.last_rx_seq, c.frames_since_good, c.link_up) == \
               (model.peer_rxrdy, model.peer_usb_up, model.last_rx_seq, model.frames_since_good, model.link_up)
        assert c.rx == bytes(model.rx) and c.tx == bytes(model.tx)
        stall += not M.decode(miso_c, M.MAGIC_MCU).rxrdy if miso_c[0] == M.MAGIC_MCU else 0
    cc = c.counters
    return cc, stall, fpga


@pytest.mark.parametrize("seed,capacity", [(1, 4096), (2, 200), (3, 128), (4, 300), (5, 4096)])
def test_lockstep_with_the_model(lib, seed, capacity):
    cc, stall, fpga = _lockstep(lib, seed, capacity)
    # the run exercised what it is meant to
    assert cc.bad_magic and cc.bad_crc and cc.seq_gaps and cc.frames_rx > 400
    assert cc.tx_payload > 1000 and cc.rx_payload > 1000
    if capacity <= 300:
        assert stall, "the C side never cleared RXRDY"
    assert fpga.counters.rx_overrun == 0  # the FPGA's 128-byte FIFO never overran on the C side's payloads
    assert cc.tx_nolink == 0 and cc.short_frames == 0 and cc.rx_dropped_closed == 0


def test_both_directions_at_full_rate(lib):
    """test_mcu_link.py's scenario with the C MCU: 59 bytes per frame each way, nothing lost or reordered."""
    rng = random.Random(1)
    fpga, mcu = M.Endpoint(fpga=True), H.CEndpoint(lib, usb_up=True)
    M.exchange(fpga, mcu)
    up = bytes(rng.randrange(256) for _ in range(1000))
    down = bytes(rng.randrange(256) for _ in range(300))
    fpga.send(up)
    mcu.send(down)
    at_fpga, at_mcu = bytearray(), bytearray()
    for _ in range(18):
        M.exchange(fpga, mcu)
        at_fpga += fpga.take()
        at_mcu += mcu.take()
    assert bytes(at_mcu) == up and bytes(at_fpga) == down
    c = mcu.counters
    assert (c.frames_tx, c.frames_rx, c.bad_magic, c.bad_crc, c.seq_gaps, c.rx_overrun) == (19, 19, 0, 0, 0, 0)
    assert fpga.peer_usb_up and (c.tx_payload, c.rx_payload) == (300, 1000)


# ----------------------------------------------------------------------------------------- the rules
def _flags(raw: bytes) -> tuple[int, bool, bool]:
    f = M.decode(raw, M.MAGIC_MCU)
    return len(f.payload), f.rxrdy, f.usb_up


def test_rxrdy_promises_118_bytes(lib):
    mcu = H.CEndpoint(lib, rx_capacity=200, usb_up=True)
    good = M.encode(M.MAGIC_FPGA, 0, M.FLAG_RXRDY, bytes(59))
    mcu.receive(good)  # 59 queued: 141 free
    assert _flags(mcu.next_frame())[1]
    mcu.receive(M.encode(M.MAGIC_FPGA, 1, M.FLAG_RXRDY, bytes(23)))  # 82 queued: 118 free
    assert _flags(mcu.next_frame())[1]
    mcu.receive(M.encode(M.MAGIC_FPGA, 2, M.FLAG_RXRDY, bytes(1)))  # 83 queued: 117 free
    assert not _flags(mcu.next_frame())[1]
    mcu.take(1)
    assert _flags(mcu.next_frame())[1]
    # a peer that ignores RXRDY: what does not fit is dropped and counted, never written past the capacity
    for k in range(4):
        mcu.receive(M.encode(M.MAGIC_FPGA, 3 + k, M.FLAG_RXRDY, bytes(59)))
    assert len(mcu.rx) == 200 and mcu.counters.rx_overrun == 82 + 4 * 59 - 200


def test_payload_waits_for_the_peers_rxrdy(lib):
    mcu = H.CEndpoint(lib, usb_up=True)
    mcu.send(bytes(range(100)))
    assert _flags(mcu.next_frame())[0] == 0  # no frame from the FPGA yet: its RXRDY is unknown
    mcu.receive(M.encode(M.MAGIC_FPGA, 0, 0))  # RXRDY 0
    assert _flags(mcu.next_frame())[0] == 0
    mcu.receive(M.encode(M.MAGIC_FPGA, 1, M.FLAG_RXRDY))
    f = M.decode(mcu.next_frame(), M.MAGIC_MCU)
    assert f.payload == bytes(range(59))
    # a bad frame: the peer's RXRDY counts as 0 until the next good frame
    bad = bytearray(M.encode(M.MAGIC_FPGA, 2, M.FLAG_RXRDY))
    bad[40] ^= 4
    assert mcu.receive(bytes(bad)) == H.LINK_BAD_CRC
    assert _flags(mcu.next_frame())[0] == 0 and not mcu.peer_rxrdy
    mcu.receive(M.encode(M.MAGIC_FPGA, 3, M.FLAG_RXRDY))
    f = M.decode(mcu.next_frame(), M.MAGIC_MCU)
    assert f.payload == bytes(range(59, 100)) and mcu.counters.seq_gaps == 1  # 2 was lost


def test_bad_frames_are_dropped_whole_and_counted(lib):
    mcu = H.CEndpoint(lib, usb_up=True)
    mcu.receive(M.encode(M.MAGIC_FPGA, 0, M.FLAG_RXRDY, b"good"))
    assert mcu.receive(M.missing_mcu_frame(1)) == H.LINK_BAD_MAGIC
    assert mcu.receive(M.encode(M.MAGIC_MCU, 1, M.FLAG_RXRDY, b"echo")) == H.LINK_BAD_MAGIC  # its own magic
    crc = bytearray(M.encode(M.MAGIC_FPGA, 1, M.FLAG_RXRDY, b"payload"))
    crc[6] ^= 0x80
    assert mcu.receive(bytes(crc)) == H.LINK_BAD_CRC
    long = bytearray(M.encode(M.MAGIC_FPGA, 1, M.FLAG_RXRDY))
    long[1] = 60
    long[63] = M.crc8(bytes(long[:63]))
    assert mcu.receive(bytes(long)) == H.LINK_BAD_LENGTH
    c = mcu.counters
    assert (c.frames_rx, c.bad_magic, c.bad_crc, c.rx_payload) == (1, 2, 2, 4) and mcu.take() == b"good"
    assert mcu.frames_since_good == 4


def test_sequence_numbers_and_gaps(lib):
    mcu = H.CEndpoint(lib, usb_up=True)
    seqs = [M.decode(mcu.next_frame(), M.MAGIC_MCU).seq for _ in range(300)]
    assert seqs == [i & 0xFF for i in range(300)]  # +1 per frame, wrapping
    for s in [250, 251, 252, 253, 254, 255, 0, 1]:  # the wrap is not a gap
        mcu.receive(M.encode(M.MAGIC_FPGA, s, M.FLAG_RXRDY))
    assert mcu.counters.seq_gaps == 0
    mcu.receive(M.encode(M.MAGIC_FPGA, 5, M.FLAG_RXRDY))  # 2..4 lost: one gap
    mcu.receive(M.encode(M.MAGIC_FPGA, 5, M.FLAG_RXRDY))  # a repeat is a gap too (not last + 1)
    assert mcu.counters.seq_gaps == 2
    mcu.restart()  # a new FPGA configuration starts again at 0: not a gap
    mcu.receive(M.encode(M.MAGIC_FPGA, 0, M.FLAG_RXRDY))
    assert mcu.counters.seq_gaps == 2 and mcu.counters.frames_rx == 11


def test_usb_closed_keeps_rxrdy_and_drops(lib):
    """docs/MCU_LINK.md: the STM32 keeps RXRDY = 1 while no host has the CDC port open, drops what it cannot
    forward and reports the port state in USB_UP -- a closed port never stalls the FPGA."""
    fpga = M.Endpoint(fpga=True)
    mcu = H.CEndpoint(lib, rx_capacity=200, usb_up=False)
    fpga.send(bytes(range(256)) * 4)
    sent = 0
    for _ in range(20):
        mosi, miso = fpga.next_frame(), mcu.next_frame()
        n, rxrdy, usb_up = _flags(miso)
        assert rxrdy and not usb_up
        sent += len(M.decode(mosi, M.MAGIC_FPGA).payload)
        fpga.receive(miso)
        mcu.receive(mosi)
    assert sent == 1024 and not fpga.tx  # the FPGA was never held back
    c = mcu.counters
    assert c.rx_dropped_closed == 1024 and c.rx_overrun == 0 and mcu.rx == b"" and not fpga.peer_usb_up
    # bytes towards the FPGA still go while the port is closed (a host may write without DTR)
    mcu.send(b"$PCMD*00\r\n")
    assert M.decode(mcu.next_frame(), M.MAGIC_MCU).payload == b"$PCMD*00\r\n"
    # the port opens: USB_UP, bytes queued, RXRDY by the room again
    mcu.usb_up = True
    mcu.receive(M.encode(M.MAGIC_FPGA, 21, M.FLAG_RXRDY, b"$GNGGA"))
    assert mcu.rx == b"$GNGGA"
    n, rxrdy, usb_up = _flags(mcu.next_frame())
    assert rxrdy and usb_up
    mcu.receive(M.encode(M.MAGIC_FPGA, 22, M.FLAG_RXRDY, bytes(59)))
    assert _flags(mcu.next_frame())[1]  # 65 queued: 135 free
    mcu.receive(M.encode(M.MAGIC_FPGA, 23, M.FLAG_RXRDY, bytes(59)))
    assert not _flags(mcu.next_frame())[1]  # 124 queued: 76 free
    mcu.usb_up = False  # the port closes: the queue is flushed (stale for the next host), RXRDY 1 at once
    assert mcu.rx == b"" and _flags(mcu.next_frame())[1:] == (True, False)
    assert mcu.counters.rx_payload == 124


def test_short_frame(lib):
    mcu = H.CEndpoint(lib, usb_up=True)
    mcu.receive(M.encode(M.MAGIC_FPGA, 0, M.FLAG_RXRDY))
    assert mcu.peer_rxrdy
    mcu.short_frame()
    c = mcu.counters
    assert c.short_frames == 1 and not mcu.peer_rxrdy and mcu.frames_since_good == 1
    mcu.send(b"x")
    assert _flags(mcu.next_frame())[0] == 0


def test_link_down_after_16_bad_frames(lib):
    mcu = H.CEndpoint(lib, usb_up=True)
    for i in range(M.LINK_TIMEOUT_FRAMES):
        assert mcu.link_up
        mcu.receive(M.missing_mcu_frame(i & 1))
    assert not mcu.link_up and mcu.counters.bad_magic == 16
    mcu.receive(M.encode(M.MAGIC_FPGA, 0, 0))
    assert mcu.link_up


def test_queues(lib):
    mcu = H.CEndpoint(lib, usb_up=True)
    ring = lib.lk_tx_ring()
    assert ring == lib.lk_rx_ring() == 4096 and mcu.rx_capacity == 4096
    assert mcu.send(bytes(ring + 100)) == ring  # a full tx queue takes what fits
    assert mcu.send(b"more") == 0
    mcu.receive(M.encode(M.MAGIC_FPGA, 0, M.FLAG_RXRDY))
    assert _flags(mcu.next_frame())[0] == 59 and mcu.send(bytes(100)) == 59
    assert H.CEndpoint(lib, rx_capacity=0).rx_capacity == 4096  # 0 / too big: the whole ring
    assert H.CEndpoint(lib, rx_capacity=99999).rx_capacity == 4096


# ------------------------------------------------------------------- link v2: the engine channel
def _lockstep_two_channels(lib, seed: int, capacity: int, ecap: int, frames: int = 800):
    """As _lockstep, with engine traffic both ways mixed in (docs/MCU_LINK.md "Two channels"): every MISO frame of
    the C MCU byte-identical to the model MCU's, the same counters, the same queues on both channels."""
    rng = random.Random(seed)
    fpga = M.Endpoint(fpga=True, rx_capacity=128, erx_capacity=256)
    model = M.Endpoint(fpga=False, rx_capacity=capacity, usb_up=True, erx_capacity=ecap)
    c = H.CEndpoint(lib, rx_capacity=capacity, usb_up=True, erx_capacity=ecap)
    got_fpga_e = bytearray()
    engine_frames = 0
    for i in range(frames):
        if rng.random() < 0.3:
            fpga.send(bytes(rng.randrange(256) for _ in range(rng.randrange(1, 90))))
        if rng.random() < 0.3:
            fpga.send_engine(bytes(rng.randrange(256) for _ in range(rng.randrange(1, 120))))
        if rng.random() < 0.25 and len(c.tx) < 3000:
            d = bytes(rng.randrange(256) for _ in range(rng.randrange(1, 70)))
            assert c.send(d) == len(d)
            model.send(d)
        if rng.random() < 0.25 and c.etx_used < 800:
            d = bytes(rng.randrange(256) for _ in range(rng.randrange(1, 100)))
            assert c.send_engine(d) == len(d)
            model.send_engine(d)
        mosi = fpga.next_frame()
        miso_c, miso_m = c.next_frame(), model.next_frame()
        assert miso_c == miso_m, f"seed {seed} frame {i}: MISO differs"
        engine_frames += bool(M.decode(miso_c, M.MAGIC_MCU).engine) + bool(M.decode(mosi, M.MAGIC_FPGA).engine)
        r = rng.random()
        if r < 0.03:
            mosi = bytearray(mosi)
            mosi[rng.randrange(64)] ^= 1 << rng.randrange(8)
            mosi = bytes(mosi)
        elif r < 0.05:
            mosi = M.missing_mcu_frame(rng.randrange(2))
        elif r < 0.07:
            miso_c = bytes([miso_c[0] ^ 0x10]) + miso_c[1:]
        fpga.receive(miso_c)
        c.receive(mosi)
        model.receive(mosi)
        if rng.random() < 0.7:
            n = rng.choice([None, rng.randrange(0, 80)])
            assert c.take(n) == model.take(n)
        if rng.random() < 0.5:  # the engine reads in bursts
            n = rng.choice([None, rng.randrange(0, 200)])
            assert c.take_engine(n) == model.take_engine(n)
        if rng.random() < 0.6:
            fpga.take(rng.choice([None, rng.randrange(0, 80)]))
        if rng.random() < 0.6:
            got_fpga_e += fpga.take_engine(rng.choice([None, rng.randrange(0, 200)]))
        assert _c_counters(c) == _model_counters(model), f"seed {seed} frame {i}"
        assert (c.peer_rxrdy, c.peer_erxrdy, c.last_rx_seq, c.frames_since_good) == \
               (model.peer_rxrdy, model.peer_erxrdy, model.last_rx_seq, model.frames_since_good)
        assert c.rx == bytes(model.rx) and c.tx == bytes(model.tx) and c.erx_used == len(model.erx)
    return c.counters, engine_frames, got_fpga_e


@pytest.mark.parametrize("seed,capacity,ecap", [(11, 4096, 1024), (12, 200, 200), (13, 128, 128), (14, 4096, 300)])
def test_lockstep_two_channels(lib, seed, capacity, ecap):
    cc, engine_frames, got_fpga_e = _lockstep_two_channels(lib, seed, capacity, ecap)
    assert engine_frames > 200 and len(got_fpga_e) > 2000 and cc.frames_rx > 500
    assert cc.bad_magic and cc.bad_crc and cc.tx_payload > 1000 and cc.rx_payload > 1000


def test_engine_channel_ignores_the_closed_port(lib):
    """No host on the CDC port: the console's payload is dropped (and RXRDY kept 1), the engine's is delivered and
    its ERXRDY is honest -- the position engine works without a PC."""
    fpga = M.Endpoint(fpga=True)
    c = H.CEndpoint(lib, rx_capacity=4096, usb_up=False, erx_capacity=256)
    fpga.send(b"console" * 20)
    fpga.send_engine(bytes(range(200)))
    got = bytearray()
    for _ in range(20):
        mosi, miso = fpga.next_frame(), c.next_frame()
        fpga.receive(miso)
        c.receive(mosi)
        got += c.take_engine()
    assert c.counters.rx_dropped_closed == 140 and c.rx == b""
    assert got == bytes(range(200))
    # an engine that stops reading: ERXRDY falls once fewer than 118 bytes are free, and the FPGA holds back
    fpga.send_engine(bytes(1000))
    for _ in range(40):
        mosi, miso = fpga.next_frame(), c.next_frame()
        fpga.receive(miso)
        c.receive(mosi)
    assert 256 - 118 < c.erx_used <= 256 and not fpga.peer_erxrdy and c.counters.rx_overrun == 0
    assert len(fpga.etx) == 1000 - c.erx_used


def test_channels_alternate_and_a_v1_peer_gets_no_engine_bytes(lib):
    c = H.CEndpoint(lib, rx_capacity=4096, usb_up=True)
    fpga = M.Endpoint(fpga=True, erx_capacity=4096, rx_capacity=4096)
    c.send(bytes(59 * 6))
    c.send_engine(bytes([1]) * (59 * 6))
    kinds = []
    for _ in range(14):
        mosi, miso = fpga.next_frame(), c.next_frame()
        f = M.decode(miso, M.MAGIC_MCU)
        if f.payload:
            kinds.append(f.engine)
        fpga.receive(miso)
        c.receive(mosi)
    assert kinds[:12] == [kinds[0], not kinds[0]] * 6  # both waiting: strictly alternating
    assert len(fpga.erx) == 59 * 6 and len(fpga.rx) == 59 * 6
    # a v1 FPGA (no engine channel) never declares ERXRDY: the C side keeps its engine bytes
    v1 = M.Endpoint(fpga=True, engine=False)
    c2 = H.CEndpoint(lib, rx_capacity=4096, usb_up=True)
    c2.send_engine(b"engine")
    c2.send(b"console")
    for _ in range(4):
        mosi, miso = v1.next_frame(), c2.next_frame()
        assert not (M.decode(miso, M.MAGIC_MCU).flags & M.FLAG_ENGINE)
        v1.receive(miso)
        c2.receive(mosi)
    assert v1.take() == b"console" and c2.etx_used == 6 and not (M.decode(v1.next_frame(), M.MAGIC_FPGA).flags & 0x0C)


def test_reset_frame_matches_the_model_and_resets_the_fpga_once(lib):
    """link_request_fpga_reset: the next MISO frame is the reset frame (no payload, FLAG_RESET, "BOOT" in bytes 4..7),
    byte-identical to the model's; the queued console bytes wait for the frame after it; the FPGA model counts one
    reset; the header defines match the model (docs/MCU_LINK.md "Reset request")."""
    hdr = (STM32 / "src" / "link.h").read_text(encoding="utf-8")
    assert re.search(r"#define LINK_FLAG_RESET\s+0x10u", hdr) and M.FLAG_RESET == 0x10
    assert '#define LINK_RESET_MAGIC    "BOOT"' in hdr and M.RESET_MAGIC == b"BOOT"
    fpga = M.Endpoint(fpga=True, rx_capacity=128)
    model = M.Endpoint(fpga=False, rx_capacity=4096, usb_up=True)
    c = H.CEndpoint(lib, rx_capacity=4096, usb_up=True)
    for _ in range(3):  # the link up, the peer's RXRDY known
        mosi = fpga.next_frame()
        a, b = c.next_frame(), model.next_frame()
        assert a == b
        fpga.receive(a)
        c.receive(mosi)
        model.receive(mosi)
    c.send(b"waiting bytes")
    model.send(b"waiting bytes")
    c.request_fpga_reset()
    model.request_fpga_reset()
    mosi = fpga.next_frame()
    a, b = c.next_frame(), model.next_frame()
    assert a == b
    f = M.decode(a, M.MAGIC_MCU)
    assert f.flags & M.FLAG_RESET and f.payload == b"" and a[4:8] == b"BOOT" and a[8:63] == bytes(55)
    fpga.receive(a)
    c.receive(mosi)
    model.receive(mosi)
    assert fpga.resets_seen == 1 and c.resets_sent == 1
    # the next frame carries the waiting bytes and no reset
    mosi = fpga.next_frame()
    a, b = c.next_frame(), model.next_frame()
    assert a == b
    f = M.decode(a, M.MAGIC_MCU)
    assert not f.flags & M.FLAG_RESET and f.payload == b"waiting bytes"
    fpga.receive(a)
    assert fpga.resets_seen == 1 and fpga.take() == b"waiting bytes"
    assert _c_counters(c) == _model_counters(model)
    # a near miss resets nothing: the flag with payload, the flag with another word
    for frame in (M.encode(M.MAGIC_MCU, 9, M.FLAG_RESET, b"BOOT"),
                  M.encode(M.MAGIC_MCU, 10, M.FLAG_RESET, b"")[:4] + b"BOOX" + bytes(55)):
        raw = frame[:63] + bytes([M.crc8(frame[:63])])
        fpga.receive(raw)
    assert fpga.resets_seen == 1


def test_a_reset_request_does_not_outlive_a_link_restart(lib):
    """A break that arrives while the link is stopped (no FPGA clock: src/clock.c stops it) must not reset the FPGA's SoC
    whenever the link starts again: link_restart drops the request; the host sends another break."""
    c = H.CEndpoint(lib, rx_capacity=4096, usb_up=True)
    c.request_fpga_reset()
    lib.lk_restart(c.h)
    f = M.decode(c.next_frame(), M.MAGIC_MCU)
    assert not f.flags & M.FLAG_RESET and c.resets_sent == 0

