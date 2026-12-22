"""The carrier's over-the-air update path, host side and firmware side together.

firmware/gnss/update.c runs in the firmware's host build (firmware/gnss/host: the real proto.c / uart.c / gnss.c main
loop) against hal_host.c's W25Q16RV model behind the flash master; glonass/flash_update.Client and
scripts/carrier_update.py talk to it through a transport that pushes bytes into the UART and runs the firmware for a
few milliseconds per read.  Checked: every op and every refusal (key, range, alignment, busy, no master, the wrong part,
a part that refuses write-enable), that only the commands update.h allows reach the flash, whole images in and back out
with the receiver's CRC, a stuck bit caught by the read-back, the background copy, the reset interlock (REBOOT and the
CHIPEN cycle refused while a region is open or the slot is not proved valid; an ERASE whose host vanished still ends
and closes; a dirty slot keeps resets held), the CLI's identity checks, staging + copy + reboot with the booted-image
proof, the rollback and the stranded messages, BIOS text mid-session, 'gateware' end to end and 'recover' through a
BIOS console emulator.  The last test runs the RISC-V image itself on the SoC model.
"""

from __future__ import annotations

import os
import random
import struct
import sys
import zlib
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "firmware" / "gnss" / "host"))
sys.path.insert(0, str(ROOT / "scripts"))
sys.path.insert(0, str(ROOT / "gateware" / "litex"))

pytestmark = pytest.mark.skipif(os.name != "nt", reason="the firmware's host build (a mingw DLL) is not available on this system")

import carrier_update as CU  # noqa: E402

from glonass import flash_update as U  # noqa: E402

JEDEC = 0xEF4015
FW_SLOT, FW_SIZE = 0x0D0000, 0x040000
STAGING, STAGING_SIZE = 0x110000, 0x0F0000
# the service on, the 1 KiB RX ring, and the ID a carrier firmware gives
DEFINES = {"GNSS_FLASH_UPDATE": 1, "GNSS_UART_RX_LEN": 1024, "GLONASS_BOARD_ID_TAG": "\"carrier\""}
HOST_BUILD_ID = 0x484F5354  # hal_host.c hal_build_id: 'HOST'


def _G():
    import gnss_host as G

    if not G.MINGW_GCC.exists():
        pytest.skip("mingw-w64 gcc not installed (MINGW_GCC_DIR)")
    return G


class HarnessTransport:
    """Bytes in = the UART RX (interrupt at once); a read runs the firmware ``ms_per_read`` ms and returns its TX.
    ``on_reboot(transport)`` runs when the firmware asked for a reset (hal_reboot)."""

    def __init__(self, h, ms_per_read: int = 4, on_reboot=None) -> None:
        self.h = h
        self.ms_per_read = ms_per_read
        self.pos = len(h.tx)
        self.reboots = h.L.host_reboots()
        self.on_reboot = on_reboot
        self.sent = bytearray()
        self.inject = b""  # extra bytes the next read returns (BIOS text, say)
        self.offset = 0.0  # model seconds of the instances before a fresh_boot

    def clock(self) -> float:
        """Model time, s: the CLI's clock in these tests (its timeouts then mean what they mean on the board -- with
        the wall clock a model thousands of times faster would run half a minute while one reply is awaited)."""
        return self.offset + self.h.ms / 1000.0

    def write(self, data: bytes) -> None:
        self.sent += data
        self.h.send(bytes(data))

    def read(self, timeout: float) -> bytes:
        self.h.run_ms(self.ms_per_read)
        if self.h.L.host_reboots() != self.reboots:
            self.reboots = self.h.L.host_reboots()
            if self.on_reboot:
                self.on_reboot(self)
        out = self.inject + bytes(self.h.tx[self.pos:])
        self.inject = b""
        self.pos = len(self.h.tx)
        return out

    def close(self) -> None:
        pass


def harness(flash=(2 << 20, JEDEC), live: bool = True, defines: dict | None = None, service: bool = True):
    G = _G()
    d = dict(DEFINES) if service else {"GLONASS_BOARD_ID_TAG": "\"carrier\""}
    d.update(defines or {})
    h = G.HostHarness(None, defines=d, flash=flash, live=live)
    h.run_ms(20)
    return h


def fresh_boot(t: HarnessTransport) -> None:
    """A real reset: a new firmware instance (gnss.ms from 0, update_init reading the slot) on the same flash."""
    img = flash_get(t.h, 0, 2 << 20)
    t.offset += t.h.ms / 1000.0
    n = harness()
    flash_load(n, 0, img)
    n.L.gnss_init()  # update_init again, now with the flash content
    t.h, t.pos, t.reboots = n, len(n.tx), n.L.host_reboots()


def client(h, **kw) -> U.Client:
    return U.Client(HarnessTransport(h, **kw), timeout=2.0, retries=2)


def flash_get(h, off: int, n: int) -> bytes:
    import ctypes as C

    buf = C.create_string_buffer(n)
    h.L.host_flash_get(off, buf, n)
    return buf.raw


def flash_load(h, off: int, data: bytes) -> None:
    import ctypes as C

    buf = C.create_string_buffer(bytes(data), len(data))
    h.L.host_flash_load(off, buf, len(data))


def raw(h, op: int, args: bytes = b"", seq: int = 0x1234, ms: int = 6) -> tuple[int, bytes]:
    """One request by hand: (status, data) of its reply."""
    G = _G()
    n0 = len(h.tx)
    h.send(G.frame(U.PT_UPDATE, struct.pack("<BH", op, seq) + args))
    h.run_ms(ms)
    _, frames = G.split_uart(bytes(h.tx[n0:]))
    reps = [p for t, p in frames if t == U.PT_UPDATE_REP]
    assert len(reps) == 1, reps
    assert reps[0][:3] == struct.pack("<BH", op, seq)
    return reps[0][3], reps[0][4:]


def reg_write(h, addr: int, value: int) -> None:
    h.send(_G().frame(0x02, struct.pack("<BI", addr, value)))
    h.run_ms(5)


def open_(h, region: int) -> int:
    return raw(h, U.OP_OPEN, struct.pack("<BI", region, U.REGION_KEYS[region]))[0]


# ---------------------------------------------------------------------------------------------- the service
def test_info_reports_the_carrier_map():
    h = harness()
    info = client(h).info()
    assert (info.version, info.jedec, info.flash_size, info.chunk) == (1, JEDEC, 2 << 20, 256)
    assert info.regions == {0: (FW_SLOT, FW_SIZE), 1: (STAGING, STAGING_SIZE), 2: (0, FW_SLOT)}
    assert info.open_region is None and not info.busy and not info.held
    assert info.boot_len is None  # an erased flash: no slot header at boot


def test_info_regions_match_glonass_boards():
    from glonass import boards

    f = boards.get("carrier").flash
    assert (f.region("firmware").offset, f.region("firmware").size) == (FW_SLOT, FW_SIZE)
    assert (f.region("scenario").offset, f.region("scenario").size) == (STAGING, STAGING_SIZE)
    assert f.region("bios").offset + f.region("bios").size == FW_SLOT and f.region("bitstream").offset == 0
    assert f.size == 2 << 20 and f.jedec_id == JEDEC


def test_refusals():
    h = harness()
    a = struct.pack
    assert raw(h, U.OP_OPEN, a("<BI", 0, 0x12345678))[0] == U.ST_KEY            # wrong key
    assert raw(h, U.OP_OPEN, a("<BI", 3, 0))[0] == U.ST_KEY                     # no such region
    assert raw(h, U.OP_OPEN, a("<B", 0))[0] == U.ST_BAD_ARG                     # short
    assert raw(h, U.OP_WRITE, a("<I", FW_SLOT) + b"x")[0] == U.ST_NOT_OPEN      # nothing open
    assert raw(h, U.OP_ERASE, a("<I", FW_SLOT))[0] == U.ST_NOT_OPEN
    assert raw(h, 0x55)[0] == U.ST_BAD_OP
    assert open_(h, 0) == U.ST_OK
    assert raw(h, U.OP_ERASE, a("<I", FW_SLOT + 0x1000))[0] == U.ST_BAD_ARG    # not on a block
    assert raw(h, U.OP_ERASE, a("<I", STAGING))[0] == U.ST_RANGE              # another region
    assert raw(h, U.OP_ERASE, a("<I", 0))[0] == U.ST_RANGE                    # the bitstream
    assert raw(h, U.OP_WRITE, a("<I", FW_SLOT - 1) + b"xx")[0] == U.ST_RANGE  # straddles the start
    assert raw(h, U.OP_WRITE, a("<I", FW_SLOT + FW_SIZE - 1) + b"xy")[0] == U.ST_RANGE  # and the end
    assert raw(h, U.OP_WRITE, a("<I", FW_SLOT))[0] == U.ST_BAD_ARG             # no data
    assert raw(h, U.OP_READ, a("<IB", 0, 57))[0] == U.ST_BAD_ARG               # > READ_MAX
    assert raw(h, U.OP_READ, a("<IB", (2 << 20) - 4, 8))[0] == U.ST_RANGE      # past the flash
    assert raw(h, U.OP_CRC, a("<III", 0, U.CRC_MAX + 1, 0))[0] == U.ST_BAD_ARG
    # COPY: the source must be staging, the destination the open region (not staging), on a block
    assert raw(h, U.OP_COPY, a("<III", 0, FW_SLOT, 16))[0] == U.ST_RANGE
    assert raw(h, U.OP_COPY, a("<III", STAGING, FW_SLOT + 0x100, 16))[0] == U.ST_BAD_ARG
    assert raw(h, U.OP_COPY, a("<III", STAGING, FW_SLOT, FW_SIZE + 1))[0] == U.ST_RANGE
    assert open_(h, 1) == U.ST_OK                                               # OPEN switches regions
    assert raw(h, U.OP_COPY, a("<III", STAGING, STAGING + 0x10000, 16))[0] == U.ST_RANGE  # into staging
    # nothing outside the allowed command set ever reached the flash, and nothing was written
    assert h.L.host_flash_stats(3) == 0
    assert h.L.host_flash_stats(1) == 0 and h.L.host_flash_stats(2) == 0
    assert flash_get(h, 0, 2 << 20) == b"\xff" * (2 << 20)


def test_harness_builds_have_no_service():
    """A harness build streams its scenario from the flash in an interrupt: no service there (GNSS_FLASH_UPDATE needs a
    live build); the SDRAM switch alone turns it on for a live build."""
    h = harness(live=False, defines={"GNSS_SDRAM": 1}, service=False)
    assert raw(h, U.OP_INFO) == (U.ST_NO_FLASH, b"")
    h = harness(live=True, defines={"GNSS_SDRAM": 1, "GNSS_UART_RX_LEN": 1024}, service=False)
    assert raw(h, U.OP_INFO)[0] == U.ST_OK


def test_no_master_answers_no_flash():
    h = harness(flash=None)
    for op in (U.OP_INFO, U.OP_STATUS, U.OP_OPEN):
        st, data = raw(h, op, struct.pack("<BI", 0, U.REGION_KEYS[0]))
        assert (st, data) == (U.ST_NO_FLASH, b"")
    with pytest.raises(U.NoService):
        client(h).info()


@pytest.mark.parametrize("jedec", [0xFFFFFF, 0x000000, 0xEF4016, 0xC84015])
def test_only_the_boards_part_is_served(jedec):
    """No answer, another capacity (4 MiB), another maker: the service stays off and touches nothing."""
    h = harness(flash=(2 << 20, jedec))
    assert raw(h, U.OP_INFO)[0] == U.ST_NO_FLASH
    assert h.L.host_flash_stats(1) == 0 and h.L.host_flash_stats(2) == 0


def test_firmware_without_the_service_is_no_service():
    class Silent:
        def write(self, data):
            pass

        def read(self, timeout):
            return b"$GNGGA,,,,,,0,00,,,,,,,*66\r\n"

    with pytest.raises(U.NoService):
        U.Client(Silent(), timeout=0.05, retries=1).info()


def test_image_into_the_slot_and_back():
    h = harness()
    c = client(h)
    rng = random.Random(7)
    fw = bytes(rng.randrange(256) for _ in range(90_001))
    img = CU.slot_image(fw, FW_SIZE)
    assert img == __import__("memmap").flash_image(fw, slot_max=FW_SIZE)  # the BIOS's format
    c.open(U.REGION_FIRMWARE)
    c.program(FW_SLOT, img)
    assert c.close() == (0, 1)  # the slot checked on close: valid, nothing dirty
    assert flash_get(h, FW_SLOT, len(img)) == img
    assert flash_get(h, FW_SLOT + len(img), 0x20000 - len(img)) == b"\xff" * (0x20000 - len(img))  # erased tail
    assert h.L.host_flash_stats(2) == 2                      # two 64 KiB blocks
    assert h.L.host_flash_stats(3) == 0
    assert c.crc(FW_SLOT, len(img)) == zlib.crc32(img)
    assert c.slot_image(FW_SLOT, FW_SIZE) == img             # what 'backup' reads
    assert c.read(FW_SLOT + 1000, 300) == img[1000:1300]
    st = c.status()
    assert not st.busy and st.erases == 2 and st.writes >= len(img) // 256 and st.dirty == 0 and st.slot == 1


def test_a_stuck_bit_is_caught_by_the_read_back():
    h = harness()
    c = client(h)
    h.L.host_flash_stuck(FW_SLOT + 300)
    c.open(U.REGION_FIRMWARE)
    c.erase(FW_SLOT)
    data = bytes(range(256)) * 2
    with pytest.raises(U.UpdateError) as e:
        c.write(FW_SLOT, data)
    assert e.value.status == U.ST_VERIFY


def test_a_part_that_refuses_write_enable():
    """A protected (or absent) part does not set its write-enable latch: nothing is erased or programmed, and the
    service says so (UPD_WEL) instead of waiting or verifying garbage."""
    h = harness()
    h.L.host_flash_wel_dead(1)
    assert open_(h, 0) == U.ST_OK
    assert raw(h, U.OP_ERASE, struct.pack("<I", FW_SLOT))[0] == U.ST_WEL
    assert raw(h, U.OP_WRITE, struct.pack("<I", FW_SLOT) + b"abc")[0] == U.ST_WEL
    assert h.L.host_flash_stats(1) == 0 and h.L.host_flash_stats(2) == 0


def test_erase_is_busy_until_the_flash_is_ready():
    h = harness()
    h.L.host_flash_timing(1, 500, 0)                         # 500 status reads of erase time
    a = struct.pack
    assert open_(h, 0) == U.ST_OK
    assert raw(h, U.OP_ERASE, a("<I", FW_SLOT), seq=0x2001)[0] == U.ST_OK
    assert raw(h, U.OP_READ, a("<IB", 0, 4))[0] == U.ST_BUSY
    assert raw(h, U.OP_WRITE, a("<I", FW_SLOT) + b"x")[0] == U.ST_BUSY
    assert raw(h, U.OP_ERASE, a("<I", FW_SLOT), seq=0x2001)[0] == U.ST_BUSY  # a resend of the same ERASE
    assert raw(h, U.OP_CLOSE)[0] == U.ST_BUSY                                 # not while erasing
    st, d = raw(h, U.OP_STATUS)
    assert st == U.ST_OK and d[0] == 1 and d[2] == U.ST_BUSY and struct.unpack_from("<H", d, 20)[0] == 0x2001
    s = client(h).wait_ready(timeout=30.0, poll=0.0)
    assert s.last == U.ST_OK and s.last_seq == 0x2001 and h.L.host_flash_stats(2) == 1


def test_an_erase_that_never_ends_times_out():
    h = harness()
    a = struct.pack
    assert open_(h, 0) == U.ST_OK
    h.L.host_flash_timing(1, 1, 1)                           # busy for ever
    assert raw(h, U.OP_ERASE, a("<I", FW_SLOT))[0] == U.ST_OK
    h.run_ms(3100)                                           # T_BE_MS = 3 s
    st, d = raw(h, U.OP_STATUS)
    assert d[2] == U.ST_TIMEOUT


def test_copy_staging_over_the_gateware_region():
    h = harness()
    c = client(h, ms_per_read=10)
    rng = random.Random(11)
    gate = bytes(rng.randrange(256) for _ in range(0x2_3456))   # spans three blocks, a partial page at the end
    gate = gate[:0x1_0000] + b"\xff" * 0x800 + gate[0x1_0800:]  # with all-0xFF pages, which stay erased
    flash_load(h, 0, b"\x00" * 0x40000)                          # an old bitstream to be replaced
    c.open(U.REGION_STAGING)
    c.program(STAGING, gate)
    c.close()
    n_prog = h.L.host_flash_stats(1)
    c.open(U.REGION_GATEWARE)
    seen = []
    c.copy(STAGING, 0, len(gate), progress=lambda stage, d, n: seen.append(stage), poll=0.0)
    assert flash_get(h, 0, len(gate)) == gate
    assert flash_get(h, len(gate), 0x30000 - len(gate)) == b"\xff" * (0x30000 - len(gate))
    assert flash_get(h, 0x30000, 0x10000) == b"\x00" * 0x10000   # the block after the copy untouched
    assert h.L.host_flash_stats(1) - n_prog == -(-len(gate) // 256) - 8  # the 8 all-0xFF pages skipped
    assert {"erase", "program"} & set(seen)
    assert h.L.host_flash_stats(3) == 0
    # while a copy runs, everything but STATUS / INFO waits
    assert raw(h, U.OP_COPY, struct.pack("<III", STAGING, 0, 0x20000), ms=1)[0] == U.ST_OK
    assert raw(h, U.OP_READ, struct.pack("<IB", 0, 4), ms=1)[0] == U.ST_BUSY
    assert raw(h, U.OP_CLOSE, ms=1)[0] == U.ST_BUSY
    assert raw(h, U.OP_OPEN, struct.pack("<BI", 0, U.REGION_KEYS[0]), ms=1)[0] == U.ST_BUSY
    assert raw(h, U.OP_INFO, ms=1)[0] == U.ST_OK


def test_a_copy_with_a_stuck_bit_fails():
    h = harness()
    c = client(h, ms_per_read=10)
    c.open(U.REGION_STAGING)
    c.program(STAGING, b"\x00" * 1024)
    c.close()
    h.L.host_flash_stuck(0x200)
    c.open(U.REGION_GATEWARE)
    with pytest.raises(U.UpdateError) as e:
        c.copy(STAGING, 0, 1024, poll=0.0)
    assert e.value.status == U.ST_VERIFY


def test_an_open_region_closes_itself():
    h = harness()
    assert open_(h, 0) == U.ST_OK
    assert client(h).info().open_region == 0
    h.run_ms(121_000)
    info = client(h).info()
    assert info.open_region is None and not info.held   # nothing written: nothing dirty
    assert raw(h, U.OP_ERASE, struct.pack("<I", FW_SLOT))[0] == U.ST_NOT_OPEN


# ---------------------------------------------------------------------------------------------- the reset interlock
def _valid_slot(h, n: int = 4000, seed: int = 1) -> bytes:
    img = CU.slot_image(bytes(random.Random(seed).randrange(256) for _ in range(n)), FW_SIZE)
    flash_load(h, FW_SLOT, img)
    return img


def test_an_erase_whose_host_vanished_ends_closes_and_keeps_resets_held():
    """The host sends OPEN + ERASE and is gone (a Pi crash, a USB reset).  The erase still ends, the session closes
    after UPD_IDLE_CLOSE_MS -- and because the slot is now erased, the resets stay held: neither REBOOT nor the CHIPEN
    cycle restarts the CPU into a slot the BIOS would refuse."""
    h = harness()
    _valid_slot(h)
    h.L.host_flash_timing(1, 50, 0)
    assert open_(h, 0) == U.ST_OK
    assert raw(h, U.OP_ERASE, struct.pack("<I", FW_SLOT))[0] == U.ST_OK
    h.run_ms(121_000)
    info = client(h).info()
    assert info.open_region is None and not info.busy
    assert info.held and info.flags & U.UF_DIRTY_FW
    assert client(h).status().slot == 0                         # checked at the idle close: invalid
    cycles = h.L.host_spi_cycles()
    reg_write(h, 0x1F, CU.REBOOT_MAGIC)
    reg_write(h, 0x77, 0x43484950)
    assert h.L.host_reboots() == 0 and h.L.host_spi_cycles() == cycles


def test_reboot_waits_for_a_valid_slot():
    h = harness()
    img = _valid_slot(h)
    c = client(h)
    c.open(U.REGION_FIRMWARE)
    c.program(FW_SLOT, img[:100] + b"\x00" * (len(img) - 100))  # a corrupt slot
    reg_write(h, 0x1F, CU.REBOOT_MAGIC)
    assert h.L.host_reboots() == 0                                # open: held
    assert c.close() == (U.UD_FIRMWARE, 0)                        # invalid: still held after the close
    reg_write(h, 0x1F, CU.REBOOT_MAGIC)
    assert h.L.host_reboots() == 0
    c.open(U.REGION_FIRMWARE)
    c.program(FW_SLOT, img)
    assert c.close() == (0, 1)                                    # valid: released
    assert not c.info().held
    reg_write(h, 0x1F, CU.REBOOT_MAGIC)
    assert h.L.host_reboots() == 1


def test_gateware_writes_hold_resets_until_power_up():
    h = harness()
    c = client(h)
    c.open(U.REGION_GATEWARE)
    c.program(0, b"\x12" * 300)
    assert c.close() == (U.UD_GATEWARE, 0xFF)
    info = c.info()
    assert info.held and info.flags & U.UF_DIRTY_GW
    reg_write(h, 0x1F, CU.REBOOT_MAGIC)
    assert h.L.host_reboots() == 0


# ---------------------------------------------------------------------------------------------- the CLI
def test_firmware_problems():
    ident = "GLONASS-L1 LiteX SoC on carrier live sram48k sdram mcu seed 1 2026-12-21 00:00:00"
    good = {"identifier": ident, "xip": "0", "harness": "0", "engine": "mcu"}
    bid = CU.build_id_of(ident)
    assert CU.firmware_problems(Path("gnss.bin"), good, bid) == []
    assert any("would not start" in p for p in CU.firmware_problems(Path("gnss.bin"), good, bid ^ 1))
    assert any("xip=1" in p for p in CU.firmware_problems(Path("gnss.bin"), {**good, "xip": "1"}, bid))
    assert any("harness" in p for p in CU.firmware_problems(Path("gnss.bin"), {**good, "harness": "1"}, bid))
    assert CU.firmware_problems(Path("gnss.bin"), {}, bid)
    from glonass import host_proto as P

    assert CU.build_id_of(ident) == P.build_id_of(ident)


def test_check_slot_image():
    fw = bytes(range(256)) * 4
    img = CU.slot_image(fw, FW_SIZE)
    assert CU.check_slot_image(img, FW_SIZE) is None
    assert "CRC" in CU.check_slot_image(img[:-1] + b"\x00", FW_SIZE)
    assert CU.check_slot_image(img[:-1], FW_SIZE)
    with pytest.raises(ValueError):
        CU.slot_image(b"x" * FW_SIZE, FW_SIZE)


def _cli(monkeypatch, t, argv):
    monkeypatch.setattr(CU.U, "SerialTransport", lambda port: t)
    monkeypatch.setattr(CU, "STABLE_S", 2.0)
    monkeypatch.setattr(CU, "NMEA_WAIT_S", 2.0)
    monkeypatch.setattr(CU.time, "sleep", lambda s: t.h.run_ms(max(1, int(s * 1000))))
    monkeypatch.setattr(CU.time, "monotonic", t.clock)  # model time for every timeout (CU.time is the time module)
    return CU.main(["--port", "test", *argv])


def _gnss_bin(tmp_path: Path, n: int, seed: int, ident: str = "HOST") -> Path:
    rng = random.Random(seed)
    fw = tmp_path / f"gnss_{seed}.bin"
    fw.write_bytes(bytes(rng.randrange(256) for _ in range(n)))
    Path(str(fw) + ".soc").write_text(f"identifier={ident}\nxip=0\napp=gnss\nharness=0\nengine=mcu\n")
    return fw


@pytest.fixture
def host_ident(monkeypatch):
    """The host model's BUILD_ID is the constant 'HOST'; let the identifier 'HOST' map to it."""
    monkeypatch.setattr(CU, "build_id_of", lambda ident: HOST_BUILD_ID if ident == "HOST" else 0)


def test_cli_firmware_backup_stage_copy_reboot(monkeypatch, tmp_path, host_ident, capsys):
    h = harness()
    old = _valid_slot(h, 5000, seed=2)
    fw = _gnss_bin(tmp_path, 70_000, 3)
    new = CU.slot_image(fw.read_bytes(), FW_SIZE)
    t = HarnessTransport(h, on_reboot=fresh_boot)
    rc = _cli(monkeypatch, t, ["--backup-dir", str(tmp_path / "bk"), "firmware", str(fw)])
    out = capsys.readouterr().out
    assert rc in (0, 1), out  # 1 only for "no NMEA yet": the host model's live build without RF prints little
    assert flash_get(t.h, FW_SLOT, len(new)) == new
    assert flash_get(t.h, STAGING, len(new)) == new                     # it went through staging
    backups = sorted((tmp_path / "bk").glob("fw_slot_*.img"))
    assert len(backups) == 1 and backups[0].read_bytes() == old
    assert CU.backup_build_id(backups[0]) == HOST_BUILD_ID
    assert "copied by the receiver" in out and "back:" in out
    assert f"booted image CRC 0x{zlib.crc32(fw.read_bytes()):08X}" in out  # the slot header's CRC: the firmware's
    assert t.h is not h                                                  # it really rebooted (a fresh instance)
    # again: already there, nothing written
    n_prog = t.h.L.host_flash_stats(1)
    rc = _cli(monkeypatch, t, ["--backup-dir", str(tmp_path / "bk"), "firmware", str(fw)])
    assert rc == 0 and "already holds" in capsys.readouterr().out and t.h.L.host_flash_stats(1) == n_prog
    # restore the backup (its .json names this board's BUILD_ID)
    rc = _cli(monkeypatch, t, ["--no-reboot", "--backup-dir", str(tmp_path / "bk2"), "restore", str(backups[0])])
    assert rc == 0 and flash_get(t.h, FW_SLOT, len(old)) == old


def test_cli_restore_refuses_another_boards_backup(monkeypatch, tmp_path, host_ident):
    h = harness()
    _valid_slot(h)
    img = CU.slot_image(b"\x44" * 3000, FW_SIZE)
    p = tmp_path / "other.img"
    p.write_bytes(img)
    p.with_suffix(".json").write_text('{"build_id": "0x12345678"}')
    with pytest.raises(SystemExit) as e:
        _cli(monkeypatch, HarnessTransport(h), ["restore", str(p)])
    assert "would not start here" in str(e.value)
    assert h.L.host_flash_stats(1) == 0


def test_cli_refuses_a_firmware_for_another_soc(monkeypatch, tmp_path, host_ident):
    h = harness()
    fw = _gnss_bin(tmp_path, 40_000, 4, ident="some other SoC")
    with pytest.raises(SystemExit) as e:
        _cli(monkeypatch, HarnessTransport(h), ["firmware", str(fw)])
    assert "would not start" in str(e.value)
    assert h.L.host_flash_stats(1) == 0 and h.L.host_flash_stats(2) == 0


def test_cli_dry_run_writes_nothing(monkeypatch, tmp_path, host_ident, capsys):
    h = harness()
    _valid_slot(h, 3000)
    fw = _gnss_bin(tmp_path, 30_000, 5)
    rc = _cli(monkeypatch, HarnessTransport(h), ["--dry-run", "--backup-dir", str(tmp_path), "firmware", str(fw)])
    assert rc == 0 and "dry run" in capsys.readouterr().out
    assert h.L.host_flash_stats(1) == 0 and h.L.host_flash_stats(2) == 0


def test_cli_staging_failure_leaves_the_slot_alone(monkeypatch, tmp_path, host_ident, capsys):
    """A write failing while the new image goes into staging: the slot was never touched; the backup goes back the
    same way (staging + copy), and nothing reboots."""
    h = harness()
    old = _valid_slot(h, 9000, seed=3)
    fw = _gnss_bin(tmp_path, 50_000, 6)
    calls = {"n": 0}
    real = U.Client.request

    def flaky(self, op, args=b"", **kw):  # the 60th WRITE fails verification once
        if op == U.OP_WRITE:
            calls["n"] += 1
            if calls["n"] == 60:
                raise U.UpdateError("op 4: VERIFY", U.ST_VERIFY)
        return real(self, op, args, **kw)

    monkeypatch.setattr(U.Client, "request", flaky)
    rc = _cli(monkeypatch, HarnessTransport(h), ["--backup-dir", str(tmp_path), "firmware", str(fw)])
    assert rc == 1
    assert "the backup is back in the slot" in capsys.readouterr().out
    assert flash_get(h, FW_SLOT, len(old)) == old
    assert h.L.host_reboots() == 0 and not client(h).info().held


def test_cli_stranded_when_the_slot_cannot_be_written(monkeypatch, tmp_path, host_ident, capsys):
    """A slot byte that never programs: every copy fails, the backup cannot go back either.  The tool says so loudly
    with the next commands, and the receiver holds resets (it would otherwise boot a broken slot)."""
    h = harness()
    _valid_slot(h, 9000, seed=4)
    h.L.host_flash_stuck(FW_SLOT + 100)
    fw = _gnss_bin(tmp_path, 20_000, 7)
    rc = _cli(monkeypatch, HarnessTransport(h, ms_per_read=10), ["--backup-dir", str(tmp_path), "firmware", str(fw)])
    out = capsys.readouterr().out
    assert rc == 2 and "Do NOT power-cycle" in out and "restore" in out and "recover" in out
    info = client(h).info()
    assert info.held and info.flags & U.UF_DIRTY_FW
    reg_write(h, 0x1F, CU.REBOOT_MAGIC)
    assert h.L.host_reboots() == 0


def test_cli_stops_sending_when_the_bios_speaks(monkeypatch, tmp_path, host_ident, capsys):
    """BIOS text mid-session (the CPU was reset): the tool stops at once -- a 'Q' or ESC in its frames would cancel the
    BIOS's boot -- and says what state the slot may be in."""
    h = harness()
    _valid_slot(h, 9000, seed=5)
    fw = _gnss_bin(tmp_path, 40_000, 8)
    t = HarnessTransport(h)
    real = U.Client.request
    state = {"done": False}

    def bios_midway(self, op, args=b"", **kw):
        if op == U.OP_WRITE and len(t.sent) > 20_000 and not state["done"]:
            t.inject = b"\r\n BIOS built on Dec 21 2026\r\n Memtest OK\r\n"
            state["done"] = True
        return real(self, op, args, **kw)

    monkeypatch.setattr(U.Client, "request", bios_midway)
    rc = _cli(monkeypatch, t, ["--backup-dir", str(tmp_path), "firmware", str(fw)])
    out = capsys.readouterr().out
    assert rc == 2 and "reset during the update" in out
    sent_after = t.sent[t.sent.rfind(b"\xa5\x5a"):]
    assert len(sent_after) < 300  # nothing after the frame in flight


def test_cli_gateware_end_to_end(monkeypatch, tmp_path, host_ident, capsys):
    """Stage bitstream + BIOS + firmware, the receiver copies them over, the slot is proved valid, resets stay held until
    power-up.  carrier_load.py's build checks are replaced here (a fake build cannot pass the clock rule)."""
    h = harness()
    _valid_slot(h, 6000, seed=6)
    soc = tmp_path / "soc"
    (soc / "gateware").mkdir(parents=True)
    (soc / "software" / "bios").mkdir(parents=True)
    rng = random.Random(12)
    bit = CU.ECP5_PART + b"6CABGA256\x00" + b"\xff\xff\xff\xbd\xb3\xff\xff\xff\xff\x3b\x00\x00\x00\xe2\x00\x00\x00" + \
        bytes.fromhex("41111043") + bytes(rng.randrange(256) for _ in range(150_000))
    bios = bytes(rng.randrange(256) for _ in range(30_000))
    (soc / "gateware" / "glonass_soc.bit").write_bytes(bit)
    (soc / "software" / "bios" / "bios.bin").write_bytes(bios)
    consts = {"config_identifier": "HOST", "glonass_flash_master": "1", "glonass_mcu_link_reset": "1",
              "glonass_xip_bios_offset": str(0x0C0000), "glonass_xip_bios_max": str(0x10000),
              "glonass_xip_fw_offset": str(FW_SLOT), "glonass_xip_fw_max": str(FW_SIZE),
              "glonass_scenario_flash_offset": str(STAGING), "glonass_scenario_flash_max": str(STAGING_SIZE)}
    (soc / "csr.csv").write_text("".join(f"constant,{k},{v},,\n" for k, v in consts.items()))
    fw = _gnss_bin(tmp_path, 25_000, 9)
    monkeypatch.setattr(CU, "gateware_problems", lambda s, f: [])
    t = HarnessTransport(h, ms_per_read=10)
    with pytest.raises(SystemExit):  # the promise first
        _cli(monkeypatch, t, ["gateware", "--soc", str(soc), "--fw", str(fw)])
    rc = _cli(monkeypatch, t, ["--backup-dir", str(tmp_path / "bk"), "gateware", "--soc", str(soc), "--fw", str(fw),
                               "--i-can-reach-j2"])
    out = capsys.readouterr().out
    assert rc == 0, out
    gate = bit + b"\xff" * (0x0C0000 - len(bit)) + bios
    assert flash_get(h, 0, len(gate)) == gate
    assert flash_get(h, FW_SLOT, 25_008) == CU.slot_image(fw.read_bytes(), FW_SIZE)
    assert "Power-cycle it now" in out
    info = client(h).info()
    assert info.held and info.flags & U.UF_DIRTY_GW and not info.flags & U.UF_DIRTY_FW
    # a build without the update path is refused: it would end remote updates
    consts["glonass_flash_master"] = "0"
    (soc / "csr.csv").write_text("".join(f"constant,{k},{v},,\n" for k, v in consts.items()))
    with pytest.raises(SystemExit) as e:
        _cli(monkeypatch, t, ["gateware", "--soc", str(soc), "--fw", str(fw), "--i-can-reach-j2"])
    assert "glonass_flash_master" in str(e.value)


# ---------------------------------------------------------------------------------------------- recover
def test_sfl_frames():
    assert U.crc16_xmodem(b"123456789") == 0x31C3  # CRC-16/XMODEM check value (LiteX boot.c crc16)
    f = U.sfl_frame(U.SFL_CMD_LOAD, struct.pack(">I", 0x40000000) + b"abc")
    assert f[0] == 7 and f[3] == U.SFL_CMD_LOAD and int.from_bytes(f[1:3], "big") == U.crc16_xmodem(f[3:])


class FakeBios:
    """The LiteX BIOS as recover meets it (boot.c, cmd_bios.c, cmd_boot.c): until a break the broken firmware (no
    answer); after it a boot that stops at the console on ESC, the console's serialboot (request, ACK, LOAD frames
    answered 'K' -- every fourth one 'C' the first time -- ABORT back to the prompt), crc printing 'CRC32: xxxxxxxx',
    and boot <addr>, which starts the image it holds: from then on the host model behind ``after`` answers."""

    PROMPT = b"\x1b[92;1mlitex\x1b[0m> "

    def __init__(self, after: HarnessTransport) -> None:
        self.after = after
        self.state = "dead"
        self.out = bytearray()
        self.inbuf = bytearray()
        self.line = bytearray()
        self.ram: dict[int, bytes] = {}
        self.booted = None
        self.frames = 0

    def send_break(self, duration: float = 0.25) -> None:
        self.state = "booting"
        self.out += b"\r\nBIOS built on Dec 21 2026\r\nMemtest OK\r\nBooting from serial...\r\n" + U.SFL_MAGIC_REQ

    def write(self, data: bytes) -> None:
        if self.state == "fw":
            self.after.write(data)
            return
        for b in data:
            self._byte(b)

    def _byte(self, b: int) -> None:
        if self.state == "booting":
            if b in (0x1B, ord("Q")):
                self.state = "console"
                self.out += b"Cancelled\r\n" + self.PROMPT
            return
        if self.state == "console":
            if b == 0x0D:
                cmd = self.line.decode()
                self.line.clear()
                self.out += b"\r\n"
                self._command(cmd.strip())
            elif b != 0x1B:
                self.line.append(b)
                self.out.append(b)  # echo
            return
        if self.state == "sfl_wait":
            self.inbuf.append(b)
            if bytes(self.inbuf).endswith(U.SFL_MAGIC_ACK):
                self.state, self.inbuf = "sfl", bytearray()
            return
        if self.state == "sfl":
            self.inbuf.append(b)
            while len(self.inbuf) >= 4 and len(self.inbuf) >= 4 + self.inbuf[0]:
                n = self.inbuf[0]
                fr, self.inbuf = bytes(self.inbuf[:4 + n]), self.inbuf[4 + n:]
                self.frames += 1
                if int.from_bytes(fr[1:3], "big") != U.crc16_xmodem(fr[3:]) or self.frames % 4 == 0:
                    self.out += b"C"
                    continue
                cmd, pl = fr[3], fr[4:]
                self.out += b"K"
                if cmd == U.SFL_CMD_LOAD:
                    self.ram[struct.unpack(">I", pl[:4])[0]] = pl[4:]
                    self.on_load()
                elif cmd == U.SFL_CMD_ABORT:
                    self.state = "console"
                    self.out += b"\r\n" + self.PROMPT

    def on_load(self) -> None:
        pass

    def _command(self, cmd: str) -> None:
        if cmd == "serialboot":
            self.state = "sfl_wait"
            self.out += b"Booting from serial...\r\n" + U.SFL_MAGIC_REQ
            return
        if cmd.startswith("crc "):
            _, a, n = cmd.split()
            self.out += f"CRC32: {zlib.crc32(self.loaded(int(a, 16))[:int(n)]) & 0xFFFFFFFF:08x}\r\n".encode()
        elif cmd.startswith("boot "):
            self.booted = int(cmd.split()[1], 16)
            self.state = "fw"
            return
        self.out += self.PROMPT

    def read(self, timeout: float) -> bytes:
        if self.state == "fw" and not self.out:
            return self.after.read(timeout)
        self.after.h.run_ms(2)  # the model's clock goes on while the BIOS talks
        out, self.out = bytes(self.out), bytearray()
        return out

    def clock(self) -> float:
        return self.after.clock()

    def loaded(self, base: int) -> bytes:
        out = bytearray()
        for a in sorted(self.ram):
            assert a == base + len(out)
            out += self.ram[a]
        return bytes(out)

    def close(self) -> None:
        pass


def _recover_cli(monkeypatch, bios, h, argv):
    monkeypatch.setattr(CU.U, "SerialTransport", lambda port: bios)
    monkeypatch.setattr(CU, "STABLE_S", 2.0)
    monkeypatch.setattr(CU, "NMEA_WAIT_S", 2.0)
    monkeypatch.setattr(CU.time, "sleep", lambda s: h.run_ms(max(1, int(s * 1000))))
    monkeypatch.setattr(CU.time, "monotonic", bios.clock)
    return CU.main(["--port", "test", *argv])


def test_cli_recover_through_the_bios_console(monkeypatch, tmp_path, host_ident, capsys):
    h = harness()
    flash_load(h, FW_SLOT, b"\x00" * 64)  # a slot whose image the BIOS refuses
    fw = _gnss_bin(tmp_path, 20_000, 10)

    class Broken(FakeBios):  # the broken firmware answers nothing until the break
        pass

    bios = Broken(HarnessTransport(h))
    rc = _recover_cli(monkeypatch, bios, h, ["--no-reboot", "--backup-dir", str(tmp_path / "bk"), "recover", str(fw)])
    out = capsys.readouterr().out
    assert rc == 0, out
    assert bios.booted == CU.MAIN_RAM_BASE and bios.loaded(CU.MAIN_RAM_BASE) == fw.read_bytes()
    assert flash_get(h, FW_SLOT, 20_008) == CU.slot_image(fw.read_bytes(), FW_SIZE)
    assert "checked by the BIOS" in out and "running from the SDRAM" in out


def test_cli_recover_does_not_start_a_corrupt_load(monkeypatch, tmp_path, host_ident):
    """An SFL frame taken as acknowledged whose data never landed: the BIOS's own CRC of the RAM image disagrees, and
    the image is not started."""
    h = harness()
    fw = _gnss_bin(tmp_path, 20_000, 11)

    class Lossy(FakeBios):
        def on_load(self):
            if len(self.ram) == 3:
                self.ram[sorted(self.ram)[1]] = b"\x00" * U.SFL_DATA_MAX  # the second LOAD's data lost after its 'K'

    bios = Lossy(HarnessTransport(h))
    with pytest.raises(SystemExit) as e:
        _recover_cli(monkeypatch, bios, h, ["recover", str(fw)])
    assert "not started" in str(e.value) and bios.booted is None


def test_cli_recover_without_a_bios_explains(monkeypatch, tmp_path, host_ident):
    h = harness()
    fw = _gnss_bin(tmp_path, 20_000, 12)

    class Deaf(FakeBios):
        def send_break(self, duration: float = 0.25) -> None:  # old gateware: the break changes nothing
            pass

    bios = Deaf(HarnessTransport(h))
    with pytest.raises(SystemExit) as e:
        _recover_cli(monkeypatch, bios, h, ["recover", "--wait", "0.3", str(fw)])
    assert "--trigger none" in str(e.value)


def test_cli_recover_prefers_restore_while_the_firmware_answers(monkeypatch, tmp_path, host_ident):
    h = harness()
    fw = _gnss_bin(tmp_path, 20_000, 13)
    with pytest.raises(SystemExit) as e:
        _cli(monkeypatch, HarnessTransport(h), ["recover", str(fw)])
    assert "use 'restore'" in str(e.value)


# ---------------------------------------------------------------------------------------------- the real image
def _soc_build():
    """The primary carrier SoC and its firmware in <build-root>, if both are there and belong together."""
    from glonass import devpaths

    root = devpaths.build_root()
    soc, fw = root / "carrier_live48_sdram_mcu", root / "carrier_gnss_live48_sdram_mcu" / "gnss.bin"
    if not (soc / "csr.csv").exists() or not fw.exists():
        return None
    csr = (soc / "csr.csv").read_text(encoding="utf-8")
    ident = CU.sidecar(fw).get("identifier")
    return (soc, fw) if ident and ident in csr and "spiflash_master_cs" in csr else None


def test_the_riscv_image_serves_updates_on_the_soc_model():
    """The actual firmware image (built against the primary carrier SoC) on the RV32 SoC model
    (gnss_soc_sim.run_carrier, FlashMasterModel = LiteSPI's CSR master + a W25Q16RV): requests injected into its
    UART RX after boot, every reply checked -- the 263-byte frame through the SDRAM RX ring and buffers, the CSR
    sequence of hal_flash_cmd, the write-enable check, the commands the part sees (none outside update.h's set), the
    slot header read at boot."""
    found = _soc_build()
    if found is None:
        pytest.skip("carrier_live48_sdram_mcu and its firmware not built (docs/fpga/build.md)")
    soc, fw = found
    import gnss_soc_sim as sim

    def req(op, seq, args=b""):
        return _G().frame(U.PT_UPDATE, struct.pack("<BH", op, seq) + args)

    data = bytes((i * 7 + 3) & 0xFF for i in range(256))
    a = struct.pack
    inj = [(1.00, req(0, 1)), (1.05, req(1, 2, a("<BI", 0, U.REGION_KEYS[0]))), (1.10, req(3, 3, a("<I", 0x0F0000))),
           (1.20, req(7, 4)), (1.25, req(7, 5)), (1.30, req(4, 6, a("<I", 0x0F0000) + data)),
           (1.40, req(5, 7, a("<III", 0x0F0000, 256, 0))), (1.45, req(6, 8, a("<IB", 0x0F0010, 16))),
           (1.50, req(1, 9, a("<BI", 2, 0x1234))), (1.55, req(4, 10, a("<I", 0x000000) + b"x")), (1.60, req(2, 11))]
    # CLOSE checks the whole slot (~93 KB through the master, ~0.1 s on the model): run on long enough for its reply
    r = sim.run_carrier(soc, fw, seconds=2.0, min_seconds=2.0, rx_inject=inj)
    reps = {}
    for t, hexp in r["tx_frames"]:
        if t == U.PT_UPDATE_REP:
            p = bytes.fromhex(hexp)
            reps[struct.unpack_from("<H", p, 1)[0]] = (p[3], p[4:])
    info = U.parse_info(reps[1][1])
    image = Path(fw).read_bytes()
    assert reps[1][0] == U.ST_OK and info.jedec == JEDEC and info.flash_size == 2 << 20
    assert (info.boot_len, info.boot_crc) == (len(image), zlib.crc32(image))   # the slot the BIOS booted
    assert [reps[k][0] for k in (2, 3, 6, 7, 8, 11)] == [U.ST_OK] * 6
    assert reps[4][1][0] == 1 and reps[4][1][2] == U.ST_BUSY       # just after the ERASE: busy
    assert reps[5][1][2] in (U.ST_BUSY, U.ST_OK)                    # (the model's erase lasts 3 status reads)
    assert struct.unpack("<I", reps[7][1])[0] == zlib.crc32(data)
    assert reps[8][1] == data[16:32]
    assert reps[9][0] == U.ST_KEY                                    # GATEWARE with a wrong key
    assert reps[10][0] == U.ST_RANGE                                 # the slot still open: the bitstream is outside
    assert reps[11][1] == bytes([0, 1])                              # CLOSE: the image untouched, the slot valid
    fm = r["flash_master"]
    assert fm["foreign"] == 0 and fm["bad_phyconfig"] == 0 and fm["cs_errors"] == 0
    assert fm["erases"] == 1 and fm["programs"] == 1
