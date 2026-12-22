"""glonass/jtag.py and glonass/ecp5_jtag.py against a bit-level model of the carrier's ECP5 and W25Q16 flash:
the TAP state machine, long shifts split across transfers, the SRAM load (every bitstream byte MSB first),
the JTAG-to-SPI bridge (key, CS per DR scan, bit-reversed bytes), erase plans that stay inside a region,
page programming that waits for the flash, read-back verification and the refresh.  No probe, no board.
"""

from __future__ import annotations

import pytest

from glonass import ecp5_jtag as E
from glonass import jtag as J

IDCODE = 0x41111043
PREAMBLE = b"\xff\xff\xbd\xb3"


class Clock:
    """The driver's clock (ecp5_jtag.time) in these tests: a millisecond passes each time it is looked at, and sleeping
    takes no real time.  A busy PC can't make a wait run out."""

    def __init__(self):
        self.t = 0.0

    def monotonic(self) -> float:
        self.t += 0.001
        return self.t

    def sleep(self, seconds: float):
        self.t += seconds


@pytest.fixture(autouse=True)
def clock(monkeypatch):
    c = Clock()
    monkeypatch.setattr(E, "time", c)
    return c


class SimFlash:
    """A W25Q16 at the byte level: JEDEC, status, write enable, page program (AND into the page, wrapping),
    4 KiB / 64 KiB erase, read.  Commands other than a status read while it is busy are ignored and
    counted, as the chip ignores them."""

    def __init__(self, size=2 << 20, jedec=0xEF4015, busy_reads=2, sr1=0x00, stuck=None):
        self.mem = bytearray(b"\xff") * size
        self.jedec, self.busy_reads, self.sr1, self.stuck = jedec, busy_reads, sr1, stuck
        self.wel, self.busy, self.ignored, self.log = False, 0, 0, []

    def begin(self):
        self.rx, self.cur, self.nbit, self.out = bytearray(), 0, 0, 0xFF

    def bit(self, mosi: int) -> int:
        k, j = divmod(self.nbit, 8)
        if j == 0:
            self.out = self._out(k)
        miso = (self.out >> (7 - j)) & 1
        self.cur = (self.cur << 1) | mosi
        if j == 7:
            self.rx.append(self.cur & 0xFF)
            self.cur = 0
        self.nbit += 1
        return miso

    def _sr1(self):
        return self.sr1 | (E.SR1_WIP if self.busy else 0) | (E.SR1_WEL if self.wel else 0)

    def _out(self, k):
        if not self.rx:
            return 0xFF
        c = self.rx[0]
        if c == E.JEDEC and 1 <= k <= 3:
            return self.jedec.to_bytes(3, "big")[k - 1]
        if c == E.RDSR1 and k >= 1:
            return self._sr1()
        if c in (E.RDSR2, E.RDSR3) and k >= 1:
            return 0x00
        if c == E.READ and k >= 4:
            return self.mem[(int.from_bytes(self.rx[1:4], "big") + k - 4) % len(self.mem)]
        return 0xFF

    def end(self):
        if not self.rx:
            return
        c = self.rx[0]
        if c == E.RDSR1:
            self.busy = max(0, self.busy - 1)
            return
        if c in (E.JEDEC, E.READ, E.RDSR2, E.RDSR3):
            return
        if self.busy:
            self.ignored += 1
            return
        a = int.from_bytes(self.rx[1:4], "big") if len(self.rx) >= 4 else None
        if c == E.WREN:
            self.wel = True
        elif c in (E.PP, E.SE_4K, E.BE_64K) and self.wel and not self.sr1 & E.SR1_BP:
            if c == E.PP:
                base = a - a % 256
                for i, b in enumerate(self.rx[4:]):
                    p = base + (a % 256 + i) % 256
                    self.mem[p] &= b
                    if self.stuck == p:
                        self.mem[p] |= 0x01
            else:
                n = 4096 if c == E.SE_4K else 65536
                self.mem[a - a % n:a - a % n + n] = b"\xff" * n
            self.log.append((c, a))
            self.wel, self.busy = False, self.busy_reads


class SimEcp5:
    """The ECP5's TAP: IDCODE, status, busy, ISC enable / erase / disable, the bitstream burst, the
    JTAG-to-SPI bridge (instruction 0x3A, opened by the key 0xFE 0x68 only while the SRAM is erased), and
    the refresh (a configuration from the flash, which needs the preamble in its first bytes)."""

    def __init__(self, flash: SimFlash | None = None, idcode=IDCODE, vtref=3341):
        self.flash = flash or SimFlash()
        self.idcode, self.vtref = idcode, vtref
        self.state, self.ir, self.ir_sr = "RESET", E.IDCODE, 0
        self.isc_en = self.done = self.fail = False
        self.burst: list[int] = []
        self.loaded = b""
        self.bridge = self.cs = False
        self.key_while_configured = False
        self.transfers = 0
        self.closed = False

    # the probe interface (glonass.jtag.JLink)
    def vtref_mv(self):
        return self.vtref

    def serial(self):
        return 123456789  # invented

    def firmware(self):
        return "simulated J-Link"

    def khz(self):
        return 2000

    def close(self):
        self.closed = True

    def xfer(self, tdi: bytes, tms: bytes, n: int) -> bytes:
        self.transfers += 1
        out = bytearray((n + 7) // 8)
        for i in range(n):
            o = self._clock((tms[i >> 3] >> (i & 7)) & 1, (tdi[i >> 3] >> (i & 7)) & 1)
            out[i >> 3] |= o << (i & 7)
        return bytes(out)

    def status(self):
        return (E.ST_DONE if self.done else 0) | (E.ST_ISC_EN if self.isc_en else 0) | (E.ST_FAIL if self.fail else 0)

    def _clock(self, tms, tdi):
        s, tdo = self.state, 0
        if s == "SHIFT_IR":
            tdo = self.ir_sr & 1
            self.ir_sr = (self.ir_sr >> 1) | (tdi << 7)
        elif s == "SHIFT_DR":
            tdo = self._shift_dr(tdi)
        nxt = J.NEXT[s][tms]
        if s == "SHIFT_DR" and nxt != "SHIFT_DR" and self.cs:
            self.flash.end()
            self.cs = False
        if nxt == "RESET":
            self.ir = E.IDCODE
        elif nxt == "CAPTURE_IR":
            self.ir_sr = 0b101
        elif nxt == "UPDATE_IR":
            self.ir = self.ir_sr
            self._update_ir()
        elif nxt == "CAPTURE_DR":
            self._capture_dr()
        elif nxt == "UPDATE_DR":
            self._update_dr()
        self.state = nxt
        return tdo

    def _capture_dr(self):
        self.dr_n = 0
        if self.ir == E.LSC_PROG_SPI and self.bridge:
            self.flash.begin()
            self.cs = True
            return
        self.dr_len, self.dr = {E.IDCODE: (32, self.idcode), E.LSC_READ_STATUS: (32, self.status()),
                                E.LSC_CHECK_BUSY: (8, 0), E.ISC_ENABLE: (8, 0), E.ISC_ERASE: (8, 0),
                                E.LSC_INIT_ADDRESS: (8, 0), E.LSC_PROG_SPI: (16, 0), E.PRELOAD: (E.BSR_BITS, 0),
                                E.LSC_BITSTREAM_BURST: (0, 0)}.get(self.ir, (1, 0))

    def _shift_dr(self, tdi):
        self.dr_n += 1
        if self.cs:
            return self.flash.bit(tdi)
        if self.ir == E.LSC_BITSTREAM_BURST:
            self.burst.append(tdi)
            return 0
        tdo = self.dr & 1
        self.dr = (self.dr >> 1) | (tdi << (self.dr_len - 1))
        return tdo

    def _update_ir(self):
        if self.ir == E.ISC_DISABLE:
            if self.isc_en and self.burst:
                data = bytes(sum(self.burst[8 * k + i] << (7 - i) for i in range(8)) for k in range(len(self.burst) // 8))
                self.loaded, self.done, self.fail = data, PREAMBLE in data[:64], PREAMBLE not in data[:64]
            self.isc_en = False
        elif self.ir == E.LSC_REFRESH:
            image = bytes(self.flash.mem[:64])
            self.isc_en, self.bridge = False, False
            self.done, self.fail = PREAMBLE in image, PREAMBLE not in image
        elif self.ir == E.LSC_PROG_SPI:
            self.bridge = False  # opened by the key in the next DR scan

    def _update_dr(self):
        if self.ir == E.ISC_ENABLE:
            self.isc_en = True
        elif self.ir == E.ISC_ERASE and self.isc_en and self.dr == 0x01:
            self.done = self.fail = False
            self.loaded, self.burst = b"", []
        elif self.ir == E.LSC_INIT_ADDRESS:
            self.burst = []
        elif self.ir == E.LSC_PROG_SPI and not self.bridge and self.dr == 0x68FE:
            self.bridge = True
            self.key_while_configured |= self.done or self.isc_en


def _ecp(sim, max_bits=1 << 18):
    return E.Ecp5(J.Tap(sim, max_bits=max_bits), 2_000_000, log=lambda *a: None)


def _bitstream(n=3000, seed=7):
    body = bytes((seed * 31 + i * 17) & 0xFF for i in range(n))
    return b"\xff\x00LSCC header\x00\xff" + PREAMBLE + body


# ------------------------------------------------------------------------------------------------- TAP
def test_pack_unpack_round_trip():
    bits = [1, 0, 1, 1, 0, 0, 0, 1, 1, 1]
    assert J.pack(bits) == bytes([0b10001101, 0b11]) and J.unpack(J.pack(bits), len(bits)) == bits


def test_idcode_and_a_wrong_idcode():
    sim = SimEcp5()
    ecp = _ecp(sim)
    ecp.start()
    assert ecp.idcode() == IDCODE
    with pytest.raises(E.Ecp5Error, match="0x00000000.*TDI / TDO"):
        _ecp(SimEcp5(idcode=0)).check_idcode(IDCODE)


def test_long_shifts_through_bypass_come_back_whole():
    """A 10,000-bit shift through the 1-bit BYPASS register, split into 128-byte transfers, returns the data
    delayed by one bit, with the read assembled across every transfer."""
    sim = SimEcp5()
    tap = J.Tap(sim, max_bits=1024)
    tap.reset()
    tap.ir(E.BYPASS)
    data = bytes((i * 37 + 11) & 0xFF for i in range(1250))
    before = sim.transfers
    rd = tap.dr(data, 10_000, read=True, end="IDLE")
    assert rd.value == (int.from_bytes(data, "little") << 1) & ((1 << 10_000) - 1)
    assert sim.transfers - before >= 10 and tap.state == sim.state == "IDLE"


def test_a_new_scan_from_pause_dr_captures_again():
    """From Pause-DR the shortest way to Shift-DR skips Update / Capture; a new dr() must not take it."""
    sim = SimEcp5()
    tap = J.Tap(sim)
    tap.reset()
    tap.ir(E.IDCODE)
    first = tap.dr(0, 32, read=True, end="PAUSE")
    second = tap.dr(0, 32, read=True, end="IDLE")
    tap.run()
    assert first.value == second.value == IDCODE


def test_stay_and_continue_make_one_scan():
    sim = SimEcp5()
    tap = J.Tap(sim)
    tap.reset()
    tap.ir(E.IDCODE)
    a = tap.dr(0, 16, read=True, stay=True)
    b = tap.dr_continue(0, 16, read=True, end="IDLE")
    tap.run()
    assert a.value | b.value << 16 == IDCODE
    with pytest.raises(RuntimeError, match="stay=True"):
        tap.dr_continue(0, 8)


# ------------------------------------------------------------------------------------------- SRAM load
def test_sram_load_sends_every_byte_msb_first_and_checks_done():
    sim = SimEcp5()
    bit = _bitstream()
    st = _ecp(sim, max_bits=4096).load_sram(bit, IDCODE)
    assert sim.loaded == bit and st & E.ST_DONE and not st & E.ST_FAIL and not sim.isc_en


def test_sram_load_reports_a_configuration_that_fails():
    with pytest.raises(E.Ecp5Error, match="did not finish.*FAIL"):
        _ecp(SimEcp5()).load_sram(b"\x00" * 600, IDCODE)


def test_sram_load_refuses_another_device_before_sending_anything():
    sim = SimEcp5(idcode=0x21111043)
    with pytest.raises(E.Ecp5Error, match="0x21111043"):
        _ecp(sim).load_sram(_bitstream(), IDCODE)
    assert sim.burst == [] and not sim.isc_en


def test_describe_status():
    assert E.describe_status(E.ST_DONE) == "0x00000100 (DONE; configuration check: none)"
    assert "FAIL" in E.describe_status(E.ST_FAIL | 3 << 23) and "CRC error" in E.describe_status(3 << 23)


# --------------------------------------------------------------------------------------- erase plans
@pytest.mark.parametrize("start,length,want", [
    (0x000000, 582_369, [(E.BE_64K, a) for a in range(0, 0x80000, 0x10000)]
     + [(E.SE_4K, a) for a in range(0x80000, 0x8F000, 0x1000)]),  # 582,369 B ends at 0x8E2E1
    (0x0C0000, 24_124, [(E.SE_4K, a) for a in range(0x0C0000, 0x0C6000, 0x1000)]),
    (0x0D0000, 65_536, [(E.BE_64K, 0x0D0000)]),
    (0x0D0800, 100, [(E.SE_4K, 0x0D0000)]),
    (0x00F000, 0x2000, [(E.SE_4K, 0x00F000), (E.SE_4K, 0x010000)]),
])
def test_erase_plan(start, length, want):
    assert E.erase_plan(start, length) == want


# ------------------------------------------------------------------------------------------ the flash
def test_the_bridge_opens_only_after_the_sram_erase_and_reads_the_jedec_id():
    sim = SimEcp5()
    _ecp(sim).load_sram(_bitstream(), IDCODE)
    assert sim.done
    fl = _ecp(sim).spi_flash(IDCODE)
    assert sim.bridge and not sim.done and not sim.key_while_configured
    assert fl.jedec_id() == 0xEF4015 and fl.status() == 0


def test_write_erases_programs_skips_blank_pages_and_verifies():
    flash = SimFlash()
    flash.mem[0x0BF000:0x0C8000] = b"\x00" * 0x9000  # the end of the bitstream region and old BIOS data
    sim = SimEcp5(flash)
    fl = _ecp(sim, max_bits=8192).spi_flash(IDCODE)
    data = bytearray(bytes((i * 7 + 3) & 0xFF for i in range(24_124)))
    data[4096:4096 + 512] = b"\xff" * 512  # two blank pages
    got = fl.write(0x0C0000, bytes(data), limit=(0x0C0000, 0x0D0000), what="bios")
    assert flash.mem[0x0C0000:0x0C0000 + len(data)] == data
    assert flash.mem[0x0BF000:0x0C0000] == b"\x00" * 0x1000  # the bitstream region is untouched
    assert flash.mem[0x0C0000 + len(data):0x0C6000] == b"\xff" * (0x6000 - len(data))  # erased to the sector end
    assert flash.mem[0x0C6000:0x0C8000] == b"\x00" * 0x2000  # beyond the last sector touched: untouched
    assert got["erase_ops"] == 6 and got["skipped"] == 2 and got["pages"] == -(-len(data) // 256) - 2
    assert flash.ignored == 0  # never a command while the flash was busy


def test_write_refuses_an_erase_outside_the_region():
    fl = _ecp(SimEcp5()).spi_flash(IDCODE)
    with pytest.raises(E.FlashError, match="outside"):
        fl.write(0x0BF800, b"\x01" * 4096, limit=(0x0C0000, 0x0D0000), what="bios")


def test_a_protected_flash_is_refused():
    fl = _ecp(SimEcp5(SimFlash(sr1=0x1C))).spi_flash(IDCODE)
    with pytest.raises(E.FlashError, match="write-protected"):
        fl.check_writable()


def test_verify_finds_a_stuck_bit():
    fl = _ecp(SimEcp5(SimFlash(stuck=0x0D0105))).spi_flash(IDCODE)
    with pytest.raises(E.FlashError, match="verify failed at 0x0D0105"):
        fl.write(0x0D0000, b"\x10" * 1024, limit=(0x0D0000, 0x110000), what="firmware")


def test_a_slow_flash_is_waited_for():
    flash = SimFlash(busy_reads=6)
    fl = _ecp(SimEcp5(flash)).spi_flash(IDCODE)
    fl.write(0x110000, bytes(range(256)) * 9, limit=(0x110000, 0x200000), what="scenario")
    assert flash.mem[0x110000:0x110000 + 2304] == bytes(range(256)) * 9 and flash.ignored == 0


def test_a_stall_of_the_pc_is_not_a_busy_flash(clock):
    """The PC stops for a second in every status read, longer than a page program may take.  A flash that said busy
    before the stall is asked once more; one that is still busy then is an error."""
    class Stalled(SimFlash):
        def _sr1(self):
            clock.t += 1.0
            return super()._sr1()

    flash = Stalled(busy_reads=2)  # busy when program_page looks and when wait_ready does, ready at the next read
    _ecp(SimEcp5(flash)).spi_flash(IDCODE).program_page(0x110000, b"\x55" * 256)
    assert flash.mem[0x110000:0x110100] == b"\x55" * 256
    stuck = _ecp(SimEcp5(Stalled(busy_reads=99))).spi_flash(IDCODE)
    with pytest.raises(E.FlashError, match="page program at 0x110000: the flash stayed busy for 0.05 s"):
        stuck.program_page(0x110000, b"\x55" * 256)


def test_refresh_boots_what_the_flash_holds():
    sim = SimEcp5()
    ecp = _ecp(sim)
    ecp.spi_flash(IDCODE).write(0, _bitstream(), limit=(0, 0xC0000), what="bitstream")
    st = ecp.refresh()
    assert st & E.ST_DONE and not sim.bridge
    blank = SimEcp5()
    with pytest.raises(E.Ecp5Error, match="no DONE"):
        _ecp(blank).refresh(timeout_s=0.2)
