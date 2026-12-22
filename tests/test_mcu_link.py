"""The FPGA <-> STM32 SPI link reference model (glonass/mcu_link.py, docs/MCU_LINK.md): frame layout, CRC-8,
flow control, error accounting, the link-down rule.  Pure Python; the gateware is checked against the same
model by gateware/litex/sim_mculink.py (tests/test_mculink_gateware.py)."""

from __future__ import annotations

import random
import re
from pathlib import Path

import pytest

from glonass import mcu_link as M

REPO = Path(__file__).resolve().parents[1]


def test_crc8_is_crc8_smbus():
    assert M.crc8(b"123456789") == 0xF4  # the catalogue check value of CRC-8 (poly 0x07, init 0)
    assert M.crc8(b"") == 0 and M.crc8(b"\x00" * 63) == 0
    frame = M.encode(M.MAGIC_FPGA, 7, M.FLAG_RXRDY, b"hello")
    assert M.crc8(frame) == 0  # CRC over the data and its own CRC byte is 0 (no final XOR)


def test_frame_layout():
    f = M.encode(M.MAGIC_MCU, 0x1FF, M.FLAG_RXRDY | M.FLAG_USB_UP, b"$GNGGA")
    assert len(f) == M.FRAME_LEN == 64
    assert f[0] == 0x5A and f[1] == 6 and f[2] == 0xFF and f[3] == 0x03
    assert f[4:10] == b"$GNGGA" and f[10:63] == bytes(53)  # unused payload bytes are 0
    assert f[63] == M.crc8(f[:63])
    assert M.HEADER_LEN + M.PAYLOAD_MAX + 1 == M.FRAME_LEN
    with pytest.raises(ValueError):
        M.encode(M.MAGIC_FPGA, 0, 0, bytes(60))


def test_decode_round_trip_and_errors():
    raw = M.encode(M.MAGIC_FPGA, 42, M.FLAG_RXRDY, bytes(range(59)))
    f = M.decode(raw, M.MAGIC_FPGA)
    assert (f.magic, f.seq, f.rxrdy, f.usb_up, f.payload) == (0xA5, 42, True, False, bytes(range(59)))
    with pytest.raises(M.FrameError) as e:
        M.decode(raw, M.MAGIC_MCU)
    assert e.value.kind == "magic"
    bad = bytearray(raw)
    bad[30] ^= 0x10
    with pytest.raises(M.FrameError) as e:
        M.decode(bytes(bad), M.MAGIC_FPGA)
    assert e.value.kind == "crc"
    long = bytearray(raw)
    long[1] = 60
    long[63] = M.crc8(bytes(long[:63]))  # a well-formed CRC over an impossible length
    with pytest.raises(M.FrameError) as e:
        M.decode(bytes(long), M.MAGIC_FPGA)
    assert e.value.kind == "length"
    for level in (0, 1):
        with pytest.raises(M.FrameError) as e:
            M.decode(M.missing_mcu_frame(level), M.MAGIC_MCU)
        assert e.value.kind == "magic"


def _run(fpga, mcu, frames, corrupt=None, drain_fpga=True, drain_mcu=True):
    got_fpga, got_mcu = bytearray(), bytearray()
    for _ in range(frames):
        M.exchange(fpga, mcu, corrupt)
        if drain_fpga:
            got_fpga += fpga.take()
        if drain_mcu:
            got_mcu += mcu.take()
    return bytes(got_fpga), bytes(got_mcu)


def _pair():
    fpga, mcu = M.Endpoint(fpga=True), M.Endpoint(fpga=False, usb_up=True)
    M.exchange(fpga, mcu)  # the first frame tells each side the other's RXRDY
    return fpga, mcu


def test_both_directions_in_order_at_full_rate():
    rng = random.Random(1)
    fpga, mcu = _pair()
    up = bytes(rng.randrange(256) for _ in range(1000))  # FPGA -> PC: NMEA, protocol replies
    down = bytes(rng.randrange(256) for _ in range(300))  # PC -> FPGA: protocol requests
    fpga.send(up)
    mcu.send(down)
    at_fpga, at_mcu = _run(fpga, mcu, 18)
    assert at_mcu == up and at_fpga == down
    # an application that keeps its buffer empty never sees RXRDY drop: 59 bytes in every frame
    assert -(-len(up) // M.PAYLOAD_MAX) == 17
    for ep in (fpga, mcu):
        c = ep.counters
        assert (c.bad_magic, c.bad_crc, c.seq_gaps, c.rx_overrun, c.tx_nolink) == (0, 0, 0, 0, 0)
        assert c.frames_tx == c.frames_rx == 19
    assert fpga.peer_usb_up and not mcu.peer_usb_up  # USB_UP travels MCU -> FPGA only


def test_flow_control_stops_and_resumes_without_loss():
    fpga, mcu = _pair()
    fpga.send(bytes(range(256)) * 2)
    # the MCU's application does not take its bytes (USB host stalled): RXRDY drops, the FPGA holds back
    _, at_mcu = _run(fpga, mcu, 10, drain_mcu=False)
    assert len(mcu.rx) <= mcu.rx_capacity and mcu.counters.rx_overrun == 0
    assert not mcu.rxrdy() and len(fpga.tx) > 0
    held = len(fpga.tx)
    _run(fpga, mcu, 3, drain_mcu=False)
    assert len(fpga.tx) == held  # nothing sent while the MCU's last RXRDY was 0
    at_mcu = mcu.take()
    _, rest = _run(fpga, mcu, 12)
    assert at_mcu + rest == bytes(range(256)) * 2 and mcu.counters.rx_overrun == 0


def test_rxrdy_promises_two_frames_of_room():
    """Each side builds its frame before the exchange, so a peer may already be sending on the previous
    RXRDY: RXRDY = 1 needs room for 2 x 59 bytes, or a full-rate sender would overrun a slow reader."""
    ep = M.Endpoint(fpga=True, rx_capacity=128)
    assert ep.rxrdy()
    ep.rx.extend(bytes(10))
    assert ep.rxrdy()  # 118 free
    ep.rx.append(0)
    assert not ep.rxrdy()  # 117 free
    fpga, mcu = _pair()
    mcu.send(bytes(2000))
    for _ in range(40):  # the FPGA's application takes only 20 bytes per frame
        M.exchange(fpga, mcu)
        fpga.take(20)
        assert fpga.counters.rx_overrun == 0


def test_bad_crc_drops_the_frame_and_the_gap_is_counted():
    fpga, mcu = _pair()
    mcu.send(bytes(range(59)) + bytes(range(100, 159)))
    hits = []

    def corrupt(mosi, miso):
        if not hits:
            hits.append(1)
            miso = bytes([miso[0]]) + bytes([miso[1] ^ 0x01]) + miso[2:]  # length byte hit: CRC fails
        return mosi, miso

    at_fpga, _ = _run(fpga, mcu, 1, corrupt=corrupt)
    assert at_fpga == b"" and fpga.counters.bad_crc == 1 and not fpga.peer_rxrdy
    at_fpga, _ = _run(fpga, mcu, 3)
    assert at_fpga == bytes(range(100, 159))  # the first 59 bytes are lost: no retransmission
    assert fpga.counters.seq_gaps == 1


def test_missing_mcu_link_goes_down_and_the_fpga_keeps_sending():
    fpga = M.Endpoint(fpga=True)
    fpga.send(b"BIOS banner " * 20)
    sent = []
    for i in range(M.LINK_TIMEOUT_FRAMES + 5):
        mosi = fpga.next_frame()
        fpga.receive(M.missing_mcu_frame(1))
        sent.append(M.decode(mosi, M.MAGIC_FPGA).payload)
        if i < M.LINK_TIMEOUT_FRAMES - 1:
            assert sent[-1] == b"" and fpga.link_up  # waiting for an MCU: nothing sent blind yet
    assert not fpga.link_up and fpga.counters.bad_magic == M.LINK_TIMEOUT_FRAMES + 5
    assert b"".join(sent) == (b"BIOS banner " * 20)[:len(b"".join(sent))] and len(b"".join(sent)) > 0
    assert fpga.counters.tx_nolink == len(b"".join(sent))
    # an MCU appears: the first good frame restores flow control
    mcu = M.Endpoint(fpga=False)
    M.exchange(fpga, mcu)
    assert fpga.link_up and fpga.counters.frames_rx == 1


def test_rates_and_timing_constants():
    assert M.SCK_HZ == 12_000_000 and M.SYS_HZ // M.SCK_DIV == M.SCK_HZ
    assert M.FRAME_S == pytest.approx(512 / 12e6)  # 42.7 us
    assert M.FRAME_S + M.NSS_GAP_S < M.POLL_S
    # throughput: 59 bytes per 1 ms poll towards the FPGA, ~940 kB/s towards the MCU at back-to-back frames
    assert M.PAYLOAD_MAX / M.POLL_S == pytest.approx(59_000)
    assert M.PAYLOAD_MAX / (M.FRAME_S + M.NSS_GAP_S) > 900_000


def test_sck_is_fw9_clean():
    """SCK bursts during RF sampling, so FW-9's flash-clock rule applies (gateware/build.py checks the build's
    GLONASS_MCU_SPI_SCK_HZ with it): 12 MHz puts x133 / x134 on 1596.0 / 1608.0 MHz, clear of the occupied
    channels (4 MHz would put x400 / x401 on 1600.0 / 1604.0 MHz, inside them)."""
    import importlib.util
    import sys

    spec = importlib.util.spec_from_file_location("glonass_gateware_build_mcu", REPO / "gateware" / "build.py")
    build = importlib.util.module_from_spec(spec)
    sys.modules["glonass_gateware_build_mcu"] = build
    spec.loader.exec_module(build)
    assert build.fw9_check_flash_clock(M.SCK_HZ, "carrier", "MCU link SCK") == []
    assert any("1600.000" in s for s in build.fw9_check_flash_clock(4_000_000, "carrier", "MCU link SCK"))


def test_spec_document_agrees():
    doc = (REPO / "docs" / "MCU_LINK.md").read_text(encoding="utf-8")
    assert "64-byte frame" in doc and "0..59" in doc and "0xA5" in doc and "0x5A" in doc
    assert "polynomial 0x07, init 0x00" in doc and "SCK 12 MHz (48 MHz sys / 4)" in doc
    assert re.search(r"at least\s+20 us", doc)
    assert "glonass/mcu_link.py" in doc
    # the refinements this model implements are written down there too
    assert "118" in doc and "link down" in doc.lower()
