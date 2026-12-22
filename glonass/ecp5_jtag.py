"""ECP5 configuration and its SPI flash over JTAG, on any glonass/jtag.py ``Tap``.  Standard library only.

What openFPGALoader does for an ECP5 behind a J-Link, for scripts/carrier_load.py ``--backend segger``:

* ``Ecp5.load_sram``: the SRAM load ecppack writes into its .svf (IDCODE check, PRELOAD, ISC_ENABLE,
  ISC_ERASE, LSC_INIT_ADDRESS, LSC_BITSTREAM_BURST with every byte MSB first, ISC_DISABLE, then DONE set and
  FAIL clear).  The bring-up loaded carrier_selftest.svf with SEGGER's JTAGLoad this way first.  The .svf
  differs from the .bit in three bytes: ecppack clears the low byte of CTRL0 (the MCCLK_FREQ setting, 0x38 for
  the carrier's 38.8 MHz) and fixes the CRC after it.  The MCCLK setting matters only for booting from the
  flash, so the .bit goes in as it is, as openFPGALoader sends it.
* ``Ecp5.spi_flash``: erase the SRAM (a configured design may drive the flash pins), then instruction 0x3A
  with the key 0xFE 0x68, which turns the JTAG port into a bridge to the configuration flash: TDI -> MOSI,
  MISO -> TDO, TCK -> SCK, and CS low while the TAP is in Shift-DR.  Every DR scan is one SPI transaction, each
  byte bit-reversed (JTAG shifts LSB first, SPI MSB first).  The trick is Greg Davill's, via openFPGALoader's
  lattice.cpp.
* ``Ecp5.refresh``: LSC_REFRESH, the same as pulsing PROGRAMN: the FPGA loads itself from the flash.

``SpiFlash`` speaks the Winbond W25Q command set (W25Q16RV on the carrier): JEDEC ID, status, 4 KiB / 64 KiB
erase, page program and read, with a write that erases only the sectors it covers, skips pages that stay
0xFF, and reads everything back.
"""

from __future__ import annotations

import time

# ECP5 JTAG instructions (Lattice TN1260 / FPGA-TN-02039, and openFPGALoader's lattice.cpp)
IDCODE, PRELOAD, BYPASS, USERCODE = 0xE0, 0x1C, 0xFF, 0xC0
ISC_ENABLE, ISC_ERASE, ISC_DISABLE = 0xC6, 0x0E, 0x26
LSC_INIT_ADDRESS, LSC_BITSTREAM_BURST = 0x46, 0x7A
LSC_READ_STATUS, LSC_CHECK_BUSY, LSC_REFRESH, LSC_PROG_SPI = 0x3C, 0xF0, 0x79, 0x3A
SPI_KEY = bytes([0xFE, 0x68])  # the DR value after LSC_PROG_SPI that opens the bridge
BSR_BITS = 510  # ecppack's PRELOAD length (all ones)

ST_DONE, ST_ISC_EN, ST_BUSY, ST_FAIL = 1 << 8, 1 << 9, 1 << 12, 1 << 13
BSE_ERRORS = {0: "none", 1: "ID error", 2: "illegal command", 3: "CRC error", 4: "preamble error",
              5: "user abort", 6: "data overflow", 7: "SDM EOF"}

# Winbond W25Q
WREN, RDSR1, RDSR2, RDSR3, READ, PP, SE_4K, BE_64K, JEDEC = 0x06, 0x05, 0x35, 0x15, 0x03, 0x02, 0x20, 0xD8, 0x9F
SR1_WIP, SR1_WEL, SR1_BP = 0x01, 0x02, 0x1C
PAGE, SECTOR, BLOCK = 256, 4096, 65536

REV = bytes(int(f"{i:08b}"[::-1], 2) for i in range(256))


def rev(data) -> bytes:
    """Every byte bit-reversed."""
    return bytes(data).translate(REV)


def describe_status(st: int) -> str:
    flags = [n for n, b in (("DONE", ST_DONE), ("ISC_EN", ST_ISC_EN), ("BUSY", ST_BUSY), ("FAIL", ST_FAIL)) if st & b]
    bse = (st >> 23) & 7
    return f"0x{st:08X} ({' '.join(flags) or 'no flags'}; configuration check: {BSE_ERRORS.get(bse, bse)})"


def erase_plan(start: int, length: int) -> list[tuple[int, int]]:
    """(opcode, address) erasing every 4 KiB sector that [start, start + length) touches: 64 KiB blocks
    where a whole block lies inside, 4 KiB sectors elsewhere."""
    a = start - start % SECTOR
    end = -(-(start + length) // SECTOR) * SECTOR
    ops = []
    while a < end:
        if a % BLOCK == 0 and a + BLOCK <= end:
            ops.append((BE_64K, a))
            a += BLOCK
        else:
            ops.append((SE_4K, a))
            a += SECTOR
    return ops


class Ecp5Error(RuntimeError):
    pass


class Ecp5:
    """An ECP5, the only device on the chain behind ``tap``, with TCK at ``hz``."""

    def __init__(self, tap, hz: int, log=print):
        self.tap = tap
        self.hz = hz
        self.log = log

    # --------------------------------------------------------------------------------------- basics
    def _wait(self, seconds: float, min_clocks: int = 2):
        """Run-Test/Idle for at least ``seconds`` (TCK clocks, then the host's clock for the rest)."""
        clocks = max(min_clocks, min(int(seconds * self.hz), 20_000))
        self.tap.idle(clocks)
        self.tap.run()
        left = seconds - clocks / self.hz
        if left > 0:
            time.sleep(left)

    def _op(self, op: int, data: int | None = None, nbits: int = 8):
        if self.tap.state == "UNKNOWN":
            self.start()
        self.tap.ir(op)
        if data is not None:
            self.tap.dr(data, nbits, end="IDLE")

    def _read(self, op: int, nbits: int) -> int:
        if self.tap.state == "UNKNOWN":
            self.start()
        self.tap.ir(op)
        rd = self.tap.dr(0, nbits, read=True, end="IDLE")
        self.tap.run()
        return rd.value

    def start(self):
        self.tap.reset()
        self.tap.run()

    def idcode(self) -> int:
        return self._read(IDCODE, 32)

    def check_idcode(self, want: int):
        got = self.idcode()
        if got != want:
            hint = " (no target voltage, TDI / TDO swapped or a missing ground)" if got in (0, 0xFFFFFFFF) else ""
            raise Ecp5Error(f"IDCODE 0x{got:08X}, expected 0x{want:08X}{hint}")
        return got

    def status(self) -> int:
        return self._read(LSC_READ_STATUS, 32)

    def wait_not_busy(self, timeout_s: float = 3.0):
        end = time.monotonic() + timeout_s
        while self._read(LSC_CHECK_BUSY, 8):
            if time.monotonic() > end:
                raise Ecp5Error(f"the configuration engine stayed busy for {timeout_s} s: "
                                f"{describe_status(self.status())}")
            self._wait(0.001)

    def _isc(self, op: int, data: int | None, what: str, isc_en: bool | None = None, no_fail: bool = False):
        """An ISC command, then the checks openFPGALoader makes after it: ISC_EN set (enable) or clear
        (disable), FAIL clear (erase)."""
        self._op(op, data)
        self._wait(0.01, min_clocks=1000)
        self.wait_not_busy()
        st = self.status()
        if (no_fail and st & ST_FAIL) or (isc_en is not None and bool(st & ST_ISC_EN) != isc_en):
            raise Ecp5Error(f"{what}: status {describe_status(st)}")
        return st

    # ------------------------------------------------------------------------------------ SRAM load
    def load_sram(self, bitstream: bytes, idcode: int) -> int:
        """Configure the SRAM with ``bitstream`` (the .bit file's bytes); returns the final status."""
        self.start()
        self.check_idcode(idcode)
        self.tap.ir(PRELOAD)
        self.tap.dr(b"\xff" * ((BSR_BITS + 7) // 8), BSR_BITS, end="IDLE")
        self._isc(ISC_ENABLE, 0x00, "ISC_ENABLE", isc_en=True)
        self._isc(ISC_ERASE, 0x01, "SRAM erase", no_fail=True)
        self._op(LSC_INIT_ADDRESS, 0x01)
        self._wait(0.01)
        self.tap.ir(LSC_BITSTREAM_BURST)
        self._wait(0.01)
        self.tap.dr(rev(bitstream), len(bitstream) * 8, end="IDLE")
        self.tap.ir(BYPASS)
        self._wait(0.01, min_clocks=100)
        self._op(ISC_DISABLE)
        self._wait(0.2)
        self.tap.ir(BYPASS)
        self._wait(0.001)
        st = self.status()
        if not st & ST_DONE or st & ST_FAIL:
            raise Ecp5Error(f"the SRAM load did not finish: status {describe_status(st)}")
        return st

    # ------------------------------------------------------------------------------- flash access
    def clear_sram(self):
        """Erase the configuration, so that nothing in the fabric drives the flash pins."""
        self.start()
        self.tap.ir(PRELOAD)
        self.tap.dr(b"\xff" * ((BSR_BITS + 7) // 8), BSR_BITS, end="IDLE")
        self.tap.ir(BYPASS)
        self._isc(ISC_ENABLE, 0x00, "ISC_ENABLE", isc_en=True)
        self._isc(ISC_ERASE, 0x01, "SRAM erase", no_fail=True)
        self._isc(ISC_DISABLE, None, "ISC_DISABLE", isc_en=False)

    def spi_flash(self, idcode: int) -> "SpiFlash":
        """Erase the SRAM and open the JTAG-to-SPI bridge.  The FPGA stays unconfigured until ``refresh``."""
        self.start()
        self.check_idcode(idcode)
        self.clear_sram()
        self.tap.ir(LSC_PROG_SPI, end="EXIT1")
        self.tap.dr(SPI_KEY, 16, end="IDLE")
        self.tap.run()
        return SpiFlash(self.tap, self.hz, self.log)

    def refresh(self, timeout_s: float = 3.0) -> int:
        """LSC_REFRESH: the FPGA loads itself from the flash.  Returns the status once DONE is set; raises
        an Ecp5Error with the status if it is not set within ``timeout_s`` (a blank or bad image)."""
        self.start()
        self._op(LSC_REFRESH)
        self._wait(0.05, min_clocks=1000)
        end = time.monotonic() + timeout_s
        while True:
            st = self.status()
            if st & ST_DONE and not st & ST_BUSY:
                break
            if time.monotonic() > end:
                raise Ecp5Error(f"no DONE after the refresh: status {describe_status(st)}")
            self._wait(0.05)
        self.tap.ir(BYPASS)
        self.start()
        return st


class FlashError(RuntimeError):
    pass


class SpiFlash:
    """The configuration flash through the ECP5's JTAG-to-SPI bridge (``Ecp5.spi_flash``)."""

    def __init__(self, tap, hz: int, log=print):
        self.tap = tap
        self.hz = hz
        self.log = log

    def _queue(self, out: bytes, nrx: int = 0):
        return self.tap.dr(rev(bytes(out) + bytes(nrx)), (len(out) + nrx) * 8, read=bool(nrx), end="IDLE")

    def xfer(self, out: bytes, nrx: int = 0) -> bytes:
        """One SPI transaction: send ``out``, then clock ``nrx`` more bytes in."""
        rd = self._queue(out, nrx)
        self.tap.run()
        return rev(rd.bytes()[len(out):]) if nrx else b""

    def jedec_id(self) -> int:
        return int.from_bytes(self.xfer(bytes([JEDEC]), 3), "big")

    def status(self, reg: int = RDSR1) -> int:
        return self.xfer(bytes([reg]), 1)[0]

    def wait_ready(self, timeout_s: float, what: str):
        end = time.monotonic() + timeout_s
        while True:
            late = time.monotonic() > end  # looked at before the read: if this PC stalled, the flash gets one more read
            sr = self.status()
            if not sr & SR1_WIP:
                return
            if late:
                raise FlashError(f"{what}: the flash stayed busy for {timeout_s} s (status 0x{sr:02X})")
            time.sleep(0.002)

    def read(self, addr: int, n: int, chunk: int = 4096) -> bytes:
        out = bytearray()
        for a in range(addr, addr + n, chunk):
            k = min(chunk, addr + n - a)
            out += self.xfer(bytes([READ]) + a.to_bytes(3, "big"), k)
        return bytes(out)

    def erase(self, plan: list[tuple[int, int]]):
        for op, a in plan:
            self._queue(bytes([WREN]))
            self._queue(bytes([op]) + a.to_bytes(3, "big"))
            self.tap.run()
            self.wait_ready(3.0 if op == BE_64K else 1.0, f"erase at 0x{a:06X}")

    def program_page(self, addr: int, data: bytes):
        """One page program (``data`` within one 256-byte page), checked with one status read when the
        typical programming time has passed, then polled."""
        if addr // PAGE != (addr + len(data) - 1) // PAGE:
            raise ValueError(f"page program at 0x{addr:06X} of {len(data)} B crosses a page")
        self._queue(bytes([WREN]))
        self._queue(bytes([PP]) + addr.to_bytes(3, "big") + bytes(data))
        self.tap.idle(int(self.hz * 0.0007))  # tPP typical 0.4 ms (maximum 3 ms)
        if self.xfer(bytes([RDSR1]), 1)[0] & SR1_WIP:
            self.wait_ready(0.05, f"page program at 0x{addr:06X}")

    def check_writable(self):
        sr1 = self.status(RDSR1)
        if sr1 & SR1_BP:
            raise FlashError(f"the flash is write-protected (status register 1 = 0x{sr1:02X}, BP bits set): "
                             f"clear them first")

    def write(self, addr: int, data: bytes, limit: tuple[int, int] | None = None, what: str = "") -> dict:
        """Erase what [addr, addr + len) touches, program it and read it back.  ``limit`` = (start, end)
        that every erased byte must lie inside (the region).  Returns counts for the log."""
        plan = erase_plan(addr, len(data))
        lo = plan[0][1]
        hi = plan[-1][1] + (BLOCK if plan[-1][0] == BE_64K else SECTOR)
        if limit and not (limit[0] <= lo and hi <= limit[1]):
            raise FlashError(f"{what}: the erase would cover 0x{lo:06X}-0x{hi:06X}, outside 0x{limit[0]:06X}-"
                             f"0x{limit[1]:06X}")
        t0 = time.monotonic()
        self.erase(plan)
        pages = skipped = 0
        a = addr
        while a < addr + len(data):
            n = min(PAGE - a % PAGE, addr + len(data) - a)
            chunk = data[a - addr:a - addr + n]
            if chunk.count(0xFF) == n:
                skipped += 1  # erased flash already reads 0xFF
            else:
                self.program_page(a, chunk)
                pages += 1
            a += n
        t1 = time.monotonic()
        back = self.read(addr, len(data))
        if back != bytes(data):
            bad = next(i for i in range(len(data)) if back[i] != data[i])
            raise FlashError(f"{what}: verify failed at 0x{addr + bad:06X}: wrote 0x{data[bad]:02X}, read "
                             f"0x{back[bad]:02X}")
        return {"erase_ops": len(plan), "erased": hi - lo, "pages": pages, "skipped": skipped,
                "write_s": round(t1 - t0, 2), "verify_s": round(time.monotonic() - t1, 2)}
