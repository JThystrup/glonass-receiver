"""Read the STM32's memory over SWD without stopping it: raw DP / AP accesses through SEGGER's J-Link library
(the J-Link on J5), no J-Link `connect` -- so no reset, no halt, and no DEMCR write.

    from swd_dap import Dap
    with Dap() as d:
        words = d.read32(0x20000000, 31)

J-Link Commander's `connect` falls back to "connect under reset" whenever its attach fails, and its disconnect
clears DEMCR.TRCENA; this path does neither (firmware/stm32/README.md "Status block").  The library is found as
scripts/carrier_load.py --backend segger finds it (glonass/jtag.py find_jlink_library).
"""
from __future__ import annotations

import ctypes
import struct
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from glonass.jtag import find_jlink_library  # noqa: E402

TIF_SWD = 1
DP, AP = 0, 1
DHCSR = 0xE000EDF0
IDCODE_CM4 = 0x2BA01477  # the Cortex-M4 SW-DP


class Dap:
    def __init__(self, serial: int | None = None, khz: int = 1000):
        loader = ctypes.WinDLL if sys.platform == "win32" else ctypes.CDLL
        dll = self.dll = loader(find_jlink_library())
        dll.JLINKARM_OpenEx.restype = ctypes.c_char_p
        dll.JLINKARM_CORESIGHT_Configure.argtypes = [ctypes.c_char_p]
        dll.JLINKARM_CORESIGHT_ReadAPDPReg.argtypes = [ctypes.c_uint8, ctypes.c_uint8, ctypes.POINTER(ctypes.c_uint32)]
        dll.JLINKARM_CORESIGHT_WriteAPDPReg.argtypes = [ctypes.c_uint8, ctypes.c_uint8, ctypes.c_uint32]
        if serial is not None and dll.JLINKARM_EMU_SelectByUSBSN(int(serial)) < 0:
            raise RuntimeError(f"no J-Link with serial {serial}")
        err = dll.JLINKARM_OpenEx(None, None)
        if err:
            raise RuntimeError(f"J-Link: {err.decode(errors='replace')}")
        if dll.JLINKARM_TIF_Select(TIF_SWD) != 0:
            raise RuntimeError("J-Link: SWD not selectable")
        dll.JLINKARM_SetSpeed(int(khz))
        self.idcode = self._power_up()

    def _rd(self, reg: int, apndp: int) -> int:
        v = ctypes.c_uint32()
        r = self.dll.JLINKARM_CORESIGHT_ReadAPDPReg(reg, apndp, ctypes.byref(v))
        if r < 0:
            raise IOError(f"SWD: read {'AP' if apndp else 'DP'} register {reg} failed ({r})")
        return v.value

    def _wr(self, reg: int, apndp: int, val: int) -> None:
        r = self.dll.JLINKARM_CORESIGHT_WriteAPDPReg(reg, apndp, val & 0xFFFFFFFF)
        if r < 0:
            raise IOError(f"SWD: write {'AP' if apndp else 'DP'} register {reg} failed ({r})")

    def _power_up(self) -> int:
        self.dll.JLINKARM_CORESIGHT_Configure(b"PerformTIFInit=1;")
        idcode = self._rd(0, DP)
        self._wr(0, DP, 0x1E)            # ABORT: clear the sticky flags
        self._wr(1, DP, 0x50000000)      # CSYSPWRUPREQ | CDBGPWRUPREQ
        for _ in range(50):
            if self._rd(1, DP) & 0xA0000000 == 0xA0000000:
                break
            time.sleep(0.01)
        else:
            raise IOError("SWD: the debug domain did not power up")
        self._wr(2, DP, 0)               # AP0 (the AHB-AP), bank 0
        self._rd(0, AP)
        csw = self._rd(3, DP)
        self._wr(0, AP, (csw & ~0x37) | 0x02)  # 32-bit accesses, no auto-increment
        return idcode

    def read_word(self, addr: int) -> int:
        self._wr(1, AP, addr)            # TAR
        self._rd(3, AP)                  # DRW (posted on SWD)
        return self._rd(3, DP)           # RDBUFF: that read's value

    def read32(self, addr: int, n: int) -> list[int]:
        return [self.read_word(addr + 4 * i) for i in range(n)]

    def read_bytes(self, addr: int, n: int) -> bytes:
        return struct.pack(f"<{(n + 3) // 4}I", *self.read32(addr, (n + 3) // 4))[:n]

    def halted(self) -> bool:
        return bool(self.read_word(DHCSR) >> 17 & 1)

    def close(self) -> None:
        self.dll.JLINKARM_Close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()
