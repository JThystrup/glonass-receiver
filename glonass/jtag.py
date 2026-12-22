"""Bit-level JTAG: the TAP state machine, and a SEGGER J-Link driven through SEGGER's own J-Link library.

Standard library only (ctypes): scripts/carrier_load.py ``--backend segger`` uses it, with
glonass/ecp5_jtag.py on top.  It exists because openFPGALoader v1.1.1 cannot open J-Links that enumerate with
SEGGER's newer USB IDs (the bring-up J-Link BASE Compact enumerates as 1366:1020 on WinUSB: openFPGALoader
finds the probe and then fails with "can't find compatible device"), while SEGGER's library talks to every
J-Link.  ``JLINKARM_JTAG_StoreGetRaw`` clocks TMS / TDI bits and returns TDO; everything else is here.

Bits travel LSB first: bit 0 of byte 0 is clocked first, the same order as an SVF hex string read from its
right-hand end.  A ``Tap`` queues TAP moves, shifts and idle clocks and sends them in as few USB transfers as
it can; ``run()`` sends the queue and fills in what each queued read captured.  Long shifts (a bitstream, a
flash read) go out in byte-aligned transfers of their own: the TAP simply stays in Shift-DR between them.
"""

from __future__ import annotations

import ctypes
import glob
import os
import sys

# (state, TMS) -> next state: IEEE 1149.1 figure 6-1
NEXT = {
    "RESET": ("IDLE", "RESET"), "IDLE": ("IDLE", "SELECT_DR"),
    "SELECT_DR": ("CAPTURE_DR", "SELECT_IR"), "CAPTURE_DR": ("SHIFT_DR", "EXIT1_DR"),
    "SHIFT_DR": ("SHIFT_DR", "EXIT1_DR"), "EXIT1_DR": ("PAUSE_DR", "UPDATE_DR"),
    "PAUSE_DR": ("PAUSE_DR", "EXIT2_DR"), "EXIT2_DR": ("SHIFT_DR", "UPDATE_DR"),
    "UPDATE_DR": ("IDLE", "SELECT_DR"),
    "SELECT_IR": ("CAPTURE_IR", "RESET"), "CAPTURE_IR": ("SHIFT_IR", "EXIT1_IR"),
    "SHIFT_IR": ("SHIFT_IR", "EXIT1_IR"), "EXIT1_IR": ("PAUSE_IR", "UPDATE_IR"),
    "PAUSE_IR": ("PAUSE_IR", "EXIT2_IR"), "EXIT2_IR": ("SHIFT_IR", "UPDATE_IR"),
    "UPDATE_IR": ("IDLE", "SELECT_DR"),
}

# TMS from a stable or exit state to Select-DR-Scan *through an update state*, so that a new scan always
# captures and updates (the shortest path from Pause-DR to Shift-DR would continue the old scan instead)
_TO_SELECT_DR = {
    "RESET": (0, 1), "IDLE": (1,), "UPDATE_DR": (1,), "UPDATE_IR": (1,),
    "EXIT1_DR": (1, 1), "EXIT1_IR": (1, 1), "PAUSE_DR": (1, 1, 1), "PAUSE_IR": (1, 1, 1),
}
_TO_IDLE = {
    "RESET": (0,), "IDLE": (), "UPDATE_DR": (0,), "UPDATE_IR": (0,),
    "EXIT1_DR": (1, 0), "EXIT1_IR": (1, 0), "PAUSE_DR": (1, 1, 0), "PAUSE_IR": (1, 1, 0),
}
BIG = 4096  # shifts longer than this go out in byte-aligned transfers of their own


def pack(bits) -> bytes:
    """0/1 values, first-clocked first -> bytes, LSB first."""
    n = len(bits)
    if not n:
        return b""
    return int("".join("1" if b else "0" for b in reversed(bits)), 2).to_bytes((n + 7) // 8, "little")


def unpack(data: bytes, nbits: int) -> list[int]:
    v = int.from_bytes(data, "little")
    return [(v >> i) & 1 for i in range(nbits)]


class Read:
    """What a queued shift captured: ``value`` (int, LSB = first bit out) once the queue has run."""

    def __init__(self, nbits: int):
        self.nbits = nbits
        self.value: int | None = None

    def bytes(self) -> bytes:
        return self.value.to_bytes((self.nbits + 7) // 8, "little")


class Tap:
    """The TAP of a single-device chain behind a raw probe with ``xfer(tdi, tms, nbits) -> tdo``."""

    def __init__(self, probe, max_bits: int = 1 << 18):
        if max_bits % 8:
            raise ValueError("max_bits must be a multiple of 8")
        self.probe = probe
        self.max_bits = max_bits
        self.state = "UNKNOWN"
        self._tms: list[int] = []
        self._tdi: list[int] = []
        self._reads: list[tuple[int, Read]] = []

    # ---------------------------------------------------------------------------------------- queue
    def _clock(self, tms: int, tdi: int = 0):
        self._tms.append(tms)
        self._tdi.append(tdi)
        if self.state != "UNKNOWN":
            self.state = NEXT[self.state][tms]

    def run(self):
        """Send the queue; fill every pending Read."""
        n = len(self._tms)
        if not n:
            return
        tdo = bytearray()
        for start in range(0, n, self.max_bits):  # every part but the last is whole bytes
            end = min(n, start + self.max_bits)
            got = self.probe.xfer(pack(self._tdi[start:end]), pack(self._tms[start:end]), end - start)
            tdo += got[:(end - start + 7) // 8]
        bits = unpack(bytes(tdo), n)
        for pos, rd in self._reads:
            rd.value = sum(b << i for i, b in enumerate(bits[pos:pos + rd.nbits]))
        self._tms, self._tdi, self._reads = [], [], []

    # ------------------------------------------------------------------------------------- moves
    def reset(self):
        """Test-Logic-Reset (five TMS = 1 clocks: from any state), then Run-Test/Idle."""
        self.state = "UNKNOWN"
        for _ in range(5):
            self._clock(1)
        self.state = "RESET"
        self._clock(0)

    def _require_known(self):
        if self.state == "UNKNOWN":
            raise RuntimeError("TAP state unknown: call reset() first")

    def idle(self, clocks: int = 0):
        """Go to Run-Test/Idle and stay there for ``clocks`` TCK periods."""
        self._require_known()
        for t in _TO_IDLE[self.state]:
            self._clock(t)
        for _ in range(clocks):
            self._clock(0)

    def _end(self, end: str):
        # the last bit of a shift has already moved the TAP to Exit1
        if end == "PAUSE":
            self._clock(0)
        elif end == "IDLE":
            self._clock(1)
            self._clock(0)
        elif end != "EXIT1":
            raise ValueError(f"end state {end!r}: one of EXIT1, PAUSE, IDLE")

    def ir(self, value: int, nbits: int = 8, end: str = "PAUSE"):
        """Shift ``value`` into the instruction register."""
        self._require_known()
        for t in _TO_SELECT_DR[self.state] + (1, 0, 0):  # Select-DR, Select-IR, Capture-IR, Shift-IR
            self._clock(t)
        for i in range(nbits):
            self._clock(1 if i == nbits - 1 else 0, (value >> i) & 1)
        self._end(end)

    def dr(self, data: bytes | int, nbits: int, read: bool = False, end: str = "IDLE", stay: bool = False) -> Read | None:
        """Shift ``nbits`` of ``data`` (bytes, LSB first, or an int) through the data register.

        ``stay=True`` leaves the TAP in Shift-DR after the last bit, and ``dr_continue`` goes on with the same
        scan.  Returns a Read when ``read``.
        """
        self._require_known()
        for t in _TO_SELECT_DR[self.state] + (0, 0):  # Capture-DR, Shift-DR
            self._clock(t)
        return self._shift(data, nbits, read, end, stay)

    def dr_continue(self, data: bytes | int, nbits: int, read: bool = False, end: str = "IDLE",
                    stay: bool = False) -> Read | None:
        """More bits of a scan that a ``stay=True`` shift left open in Shift-DR."""
        if self.state != "SHIFT_DR":
            raise RuntimeError(f"dr_continue from {self.state}: the previous shift must use stay=True")
        return self._shift(data, nbits, read, end, stay)

    def _shift(self, data, nbits, read, end, stay):
        if isinstance(data, int):
            data = data.to_bytes((nbits + 7) // 8, "little")
        if len(data) * 8 < nbits:
            raise ValueError(f"{len(data)} bytes for {nbits} bits")
        if nbits > BIG:
            return self._shift_big(data, nbits, read, end, stay)
        rd = Read(nbits) if read else None
        if rd:
            self._reads.append((len(self._tms), rd))
        bits = unpack(data[: (nbits + 7) // 8], nbits)
        for i, b in enumerate(bits):
            self._clock(0 if (stay or i < nbits - 1) else 1, b)
        if not stay:
            self._end(end)
        return rd

    def _shift_big(self, data, nbits, read, end, stay):
        """A long shift in byte-aligned transfers of its own (the queue up to Shift-DR goes first)."""
        self.run()  # the moves up to Shift-DR go first: the TAP waits there between transfers
        nbytes = (nbits - (0 if stay else 1)) // 8  # whole bytes with TMS = 0; the last bit (TMS = 1) is queued
        step = self.max_bits // 8
        got = bytearray()
        for k in range(0, nbytes, step):
            chunk = bytes(data[k:min(nbytes, k + step)])
            got += self.probe.xfer(chunk, bytes(len(chunk)), len(chunk) * 8)[:len(chunk)]
        rest = nbits - nbytes * 8
        tail = Read(rest) if (read and rest) else None
        if tail:
            self._reads.append((len(self._tms), tail))
        for i, b in enumerate(unpack(bytes(data[nbytes:nbytes + (rest + 7) // 8]), rest)):
            self._clock(0 if (stay or i < rest - 1) else 1, b)
        if not stay:
            self._end(end)
        if not read:
            return None
        self.run()
        rd = Read(nbits)
        rd.value = int.from_bytes(bytes(got), "little") | ((tail.value if tail else 0) << (nbytes * 8))
        return rd


# --------------------------------------------------------------------------------- SEGGER J-Link
def find_jlink_library() -> str:
    """SEGGER's J-Link library: $GLONASS_JLINK_DLL, else the newest J-Link Software install."""
    env = os.environ.get("GLONASS_JLINK_DLL")
    if env:
        return env
    if sys.platform == "win32":
        name = "JLink_x64.dll" if ctypes.sizeof(ctypes.c_void_p) == 8 else "JLinkARM.dll"
        pats = [os.path.join(os.environ.get(v, d), "SEGGER", "JLink*", name)
                for v, d in (("ProgramFiles", r"C:\Program Files"), ("ProgramFiles(x86)", r"C:\Program Files (x86)"))]
    elif sys.platform == "darwin":
        pats = ["/Applications/SEGGER/JLink*/libjlinkarm.dylib"]
    else:
        pats = ["/opt/SEGGER/JLink*/libjlinkarm.so"]
    found = sorted({p for pat in pats for p in glob.glob(pat)}, key=os.path.getmtime)
    if not found:
        raise FileNotFoundError("SEGGER J-Link Software not found (install it, or set GLONASS_JLINK_DLL to its "
                                "JLink_x64.dll / libjlinkarm.so)")
    return found[-1]


class _HwStatus(ctypes.Structure):
    _fields_ = [("vtarget_mv", ctypes.c_uint16), ("tck", ctypes.c_uint8), ("tdi", ctypes.c_uint8),
                ("tdo", ctypes.c_uint8), ("tms", ctypes.c_uint8), ("tres", ctypes.c_uint8), ("trst", ctypes.c_uint8)]


class JLink:
    """A J-Link in raw JTAG mode through SEGGER's library (``xfer`` for ``Tap``)."""

    TIF_JTAG = 0

    def __init__(self, serial: int | None = None, khz: int = 2000, library: str | None = None):
        self.library = library or find_jlink_library()
        loader = ctypes.WinDLL if sys.platform == "win32" else ctypes.CDLL
        dll = self.dll = loader(self.library)
        dll.JLINKARM_OpenEx.restype = ctypes.c_char_p
        dll.JLINKARM_GetFirmwareString.argtypes = [ctypes.c_char_p, ctypes.c_int]
        dll.JLINKARM_JTAG_StoreGetRaw.argtypes = [ctypes.c_char_p, ctypes.c_char_p, ctypes.c_char_p, ctypes.c_uint32]
        if serial is not None:
            if dll.JLINKARM_EMU_SelectByUSBSN(int(serial)) < 0:
                raise RuntimeError(f"no J-Link with serial number {serial} on USB")
        elif dll.JLINKARM_EMU_GetNumDevices() > 1:
            raise RuntimeError("more than one J-Link on USB: pass the serial number of the one on J2 (--serial)")
        err = dll.JLINKARM_OpenEx(None, None)
        if err:
            raise RuntimeError(f"J-Link: {err.decode(errors='replace')} (re-plug the probe, close other J-Link "
                               f"programs, try another USB port)")
        self._open = True
        if dll.JLINKARM_TIF_Select(self.TIF_JTAG) != 0:
            self.close()
            raise RuntimeError("J-Link: cannot select the JTAG interface")
        dll.JLINKARM_SetSpeed(int(khz))

    def firmware(self) -> str:
        buf = ctypes.create_string_buffer(256)
        self.dll.JLINKARM_GetFirmwareString(buf, 256)
        return buf.value.decode(errors="replace")

    def serial(self) -> int:
        return int(self.dll.JLINKARM_GetSN())

    def khz(self) -> int:
        return int(self.dll.JLINKARM_GetSpeed())

    def vtref_mv(self) -> int:
        st = _HwStatus()
        self.dll.JLINKARM_GetHWStatus(ctypes.byref(st))
        return int(st.vtarget_mv)

    def xfer(self, tdi: bytes, tms: bytes, nbits: int) -> bytes:
        tdo = ctypes.create_string_buffer((nbits + 7) // 8)
        self.dll.JLINKARM_JTAG_StoreGetRaw(bytes(tdi), tdo, bytes(tms), nbits)
        return tdo.raw

    def close(self):
        if getattr(self, "_open", False):
            self.dll.JLINKARM_Close()
            self._open = False

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()
