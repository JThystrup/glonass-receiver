"""Host build of the STM32 firmware's portable parts: the link module (firmware/stm32/src/link.c) and the clock
plan (src/clock_plan.h), compiled with the mingw-w64 gcc into a DLL and wrapped for ctypes.

``CEndpoint`` has the interface of glonass/mcu_link.py's ``Endpoint(fpga=False)`` (send / take / next_frame /
receive, tx / rx / rx_capacity / counters / usb_up / peer_rxrdy ...), backed by the C code, so the same tests and
the gateware testbench (gateware/litex/sim_mculink.py, through host/cosim_mculink.py) can drive the firmware's
own logic in place of the Python model.

Standard library only (host/cosim_mculink.py loads this file by path from the LiteX venv).

    build_dll() -> Path          compile (cached by source time) into <build-root>/stm32/host/
    load(path) -> ctypes.CDLL    with the argument types set
    CEndpoint(lib, rx_capacity=4096, usb_up=False)
    clock_words(lib, plan) -> dict of the register words src/clock.c writes
"""

from __future__ import annotations

import ctypes as C
import importlib.util
import os
import shutil
import subprocess
import time
import uuid
from pathlib import Path
from types import SimpleNamespace

HERE = Path(__file__).resolve().parent
STM32 = HERE.parent
SRC = STM32 / "src"
REPO = STM32.parents[1]

SOURCES = [HERE / "link_dll.c", SRC / "link.c"]
HEADERS = [SRC / "link.h", SRC / "clock_plan.h"]

FRAME_LEN = 64
COUNTER_NAMES = ("frames_tx", "frames_rx", "bad_magic", "bad_crc", "seq_gaps", "tx_nolink", "rx_overrun",
                 "short_frames", "rx_dropped_closed", "tx_payload", "rx_payload")
STATE_NAMES = ("seq", "peer_rxrdy", "peer_usb_up", "have_rx_seq", "last_rx_seq", "frames_since_good", "usb_up",
               "peer_erxrdy", "last_engine")
CLOCK_WORDS = ("pllcfgr", "cfgr_step", "cfgr_final", "ccipr_clk48", "flash_acr", "r1mode", "hse_hz", "sysclk_hz",
               "hsi48_on")
LINK_OK, LINK_BAD_MAGIC, LINK_BAD_CRC, LINK_BAD_LENGTH, LINK_SHORT = range(5)


def _devpaths():
    spec = importlib.util.spec_from_file_location("glonass_devpaths_stm32", REPO / "glonass" / "devpaths.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def build_dir() -> Path:
    return _devpaths().build("stm32", "host")


def mingw_gcc() -> Path:
    return _devpaths().mingw_gcc_bin() / "x86_64-w64-mingw32-gcc.exe"


def build_dll(out_dir: Path | None = None) -> Path:
    """Compile link.c + link_dll.c (cached: rebuilt when a source or this file is newer than the DLL)."""
    out_dir = Path(out_dir) if out_dir else build_dir()
    out_dir.mkdir(parents=True, exist_ok=True)
    dll = out_dir / "stm32_link_host.dll"
    deps = SOURCES + HEADERS + [Path(__file__)]
    if dll.exists() and dll.stat().st_mtime >= max(p.stat().st_mtime for p in deps):
        return dll
    gcc = mingw_gcc()
    if not gcc.exists():
        raise FileNotFoundError(gcc)
    tmp = out_dir / f"{dll.stem}.{os.getpid()}.tmp.dll"
    cmd = [str(gcc), "-std=c99", "-O2", "-g", "-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter", "-shared",
           "-static-libgcc", "-DLINK_HOST", f"-I{SRC}", "-o", str(tmp), *[str(s) for s in SOURCES]]
    r = subprocess.run(cmd, capture_output=True, text=True)
    (out_dir / "stm32_link_host.log").write_text(" ".join(cmd) + "\n" + r.stdout + r.stderr, encoding="utf-8")
    if r.returncode != 0:
        raise RuntimeError("host build of firmware/stm32 failed:\n" + " ".join(cmd) + "\n" + r.stdout + r.stderr)
    for _ in range(50):
        try:
            os.replace(tmp, dll)
            break
        except PermissionError:  # another process has the old one loaded
            time.sleep(0.1)
    else:
        tmp.unlink(missing_ok=True)
    return dll


_copies = 0


def load(path: Path, private: bool = True) -> C.CDLL:
    """Load the DLL (private=True: a private copy, so a rebuild never meets a loaded file)."""
    global _copies
    path = Path(path)
    if private:
        _copies += 1
        inst = path.parent / "inst"
        inst.mkdir(exist_ok=True)
        for old in inst.glob("*.dll"):
            try:
                if time.time() - old.stat().st_mtime > 600.0:
                    old.unlink()
            except OSError:
                pass
        # unique per load: the tests load this module more than once per process (one copy per test file)
        copy = inst / f"{path.stem}_{os.getpid()}_{_copies}_{uuid.uuid4().hex[:8]}.dll"
        shutil.copyfile(path, copy)
        path = copy
    lib = C.CDLL(str(path))
    u8p, u32p, vp = C.POINTER(C.c_uint8), C.POINTER(C.c_uint32), C.c_void_p
    sig = {
        "lk_sizeof": ([], C.c_uint32), "lk_rx_ring": ([], C.c_uint32), "lk_tx_ring": ([], C.c_uint32),
        "lk_ncounters": ([], C.c_uint32),
        "lk_new": ([C.c_uint32], vp), "lk_free": ([vp], None), "lk_restart": ([vp], None),
        "lk_build": ([vp, u8p], None), "lk_take": ([vp, u8p], C.c_int), "lk_short": ([vp], None),
        "lk_set_usb_up": ([vp, C.c_int], None),
        "lk_tx_write": ([vp, u8p, C.c_uint32], C.c_uint32), "lk_tx_used": ([vp], C.c_uint32),
        "lk_tx_free": ([vp], C.c_uint32), "lk_tx_peek": ([vp, u8p, C.c_uint32], C.c_uint32),
        "lk_rx_used": ([vp], C.c_uint32), "lk_rx_read": ([vp, u8p, C.c_uint32], C.c_uint32),
        "lk_rx_peek": ([vp, u8p, C.c_uint32], C.c_uint32), "lk_rx_capacity": ([vp], C.c_uint32),
        "lk_link_up": ([vp], C.c_int),
        "lk_request_reset": ([vp], None), "lk_resets_sent": ([vp], C.c_uint32),
        "lk_counters": ([vp, u32p], None), "lk_state": ([vp, u32p], None),
        "lk_crc8": ([u8p, C.c_uint32], C.c_uint8),
        "lk_encode": ([u8p, C.c_uint8, C.c_uint8, C.c_uint8, u8p, C.c_uint32], None),
        "lk_decode": ([u8p, C.c_uint8], C.c_int),
        "cp_count": ([], C.c_uint32), "cp_words": ([C.c_int, u32p], None), "cp_default_plan": ([], C.c_int),
        "lk_set_erx_capacity": ([vp, C.c_uint32], None), "lk_erx_capacity": ([vp], C.c_uint32),
        "lk_eng_tx_write": ([vp, u8p, C.c_uint32], C.c_uint32), "lk_eng_tx_free": ([vp], C.c_uint32),
        "lk_eng_tx_used": ([vp], C.c_uint32), "lk_eng_rx_used": ([vp], C.c_uint32),
        "lk_eng_rx_read": ([vp, u8p, C.c_uint32], C.c_uint32),
    }
    for name, (args, res) in sig.items():
        f = getattr(lib, name)
        f.argtypes, f.restype = args, res
    if lib.lk_ncounters() != len(COUNTER_NAMES):
        raise RuntimeError(f"link_counters_t has {lib.lk_ncounters()} fields, stm32_host.py knows {len(COUNTER_NAMES)}")
    return lib


def _buf(data: bytes):
    return (C.c_uint8 * max(1, len(data))).from_buffer_copy(bytes(data) or b"\0")


def crc8(lib, data: bytes) -> int:
    return lib.lk_crc8(_buf(data), len(data))


def encode(lib, magic: int, seq: int, flags: int, payload: bytes = b"") -> bytes:
    out = (C.c_uint8 * FRAME_LEN)()
    lib.lk_encode(out, magic & 0xFF, seq & 0xFF, flags & 0xFF, _buf(payload), len(payload))
    return bytes(out)


def decode(lib, raw: bytes, magic: int) -> int:
    return lib.lk_decode(_buf(raw), magic)


def clock_words(lib, plan: int) -> dict:
    out = (C.c_uint32 * lib.cp_count())()
    lib.cp_words(plan, out)
    return dict(zip(CLOCK_WORDS, list(out)))


class CEndpoint:
    """glonass/mcu_link.py Endpoint(fpga=False), backed by firmware/stm32/src/link.c."""

    fpga = False

    def __init__(self, lib, rx_capacity: int = 4096, usb_up: bool = False, erx_capacity: int = 0):
        self.lib = lib
        self.h = lib.lk_new(rx_capacity)
        if not self.h:
            raise MemoryError("lk_new")
        self.usb_up = usb_up
        if erx_capacity:
            lib.lk_set_erx_capacity(self.h, erx_capacity)

    def request_fpga_reset(self) -> None:
        self.lib.lk_request_reset(self.h)

    @property
    def resets_sent(self) -> int:
        return self.lib.lk_resets_sent(self.h)

    # ---- the engine channel (link v2)
    def send_engine(self, data: bytes) -> int:
        return self.lib.lk_eng_tx_write(self.h, _buf(data), len(data))

    def take_engine(self, n: int | None = None) -> bytes:
        n = self.lib.lk_eng_rx_used(self.h) if n is None else n
        out = (C.c_uint8 * max(1, n))()
        return bytes(out[:self.lib.lk_eng_rx_read(self.h, out, n)])

    @property
    def erx_used(self) -> int:
        return self.lib.lk_eng_rx_used(self.h)

    @property
    def etx_used(self) -> int:
        return self.lib.lk_eng_tx_used(self.h)

    @property
    def peer_erxrdy(self) -> bool:
        return bool(self.state()["peer_erxrdy"])

    def __del__(self):
        h, self.h = getattr(self, "h", None), None
        if h:
            self.lib.lk_free(h)

    # ---- the model's interface
    @property
    def usb_up(self) -> bool:
        return bool(self.state()["usb_up"])

    @usb_up.setter
    def usb_up(self, up: bool) -> None:
        self.lib.lk_set_usb_up(self.h, int(bool(up)))

    @property
    def rx_capacity(self) -> int:
        return self.lib.lk_rx_capacity(self.h)

    @property
    def tx(self) -> bytes:
        n = self.lib.lk_tx_used(self.h)
        out = (C.c_uint8 * max(1, n))()
        return bytes(out[:self.lib.lk_tx_peek(self.h, out, n)])

    @property
    def rx(self) -> bytes:
        n = self.lib.lk_rx_used(self.h)
        out = (C.c_uint8 * max(1, n))()
        return bytes(out[:self.lib.lk_rx_peek(self.h, out, n)])

    def send(self, data: bytes) -> int:
        """Queue bytes towards the FPGA (the CDC OUT side); returns how many fitted."""
        data = bytes(data)
        return self.lib.lk_tx_write(self.h, _buf(data), len(data))

    def take(self, n: int | None = None) -> bytes:
        n = self.lib.lk_rx_used(self.h) if n is None else n
        out = (C.c_uint8 * max(1, n))()
        return bytes(out[:self.lib.lk_rx_read(self.h, out, n)])

    def next_frame(self) -> bytes:
        out = (C.c_uint8 * FRAME_LEN)()
        self.lib.lk_build(self.h, out)
        return bytes(out)

    def receive(self, raw: bytes) -> int:
        if len(raw) != FRAME_LEN:
            raise ValueError(f"a frame is {FRAME_LEN} bytes, not {len(raw)}")
        return self.lib.lk_take(self.h, _buf(raw))

    def short_frame(self) -> None:
        self.lib.lk_short(self.h)

    def restart(self) -> None:
        self.lib.lk_restart(self.h)

    def rxrdy(self) -> bool:
        """The RXRDY the next frame would carry (read back from a built frame would change the state)."""
        free = self.rx_capacity - self.lib.lk_rx_used(self.h)
        return (not self.usb_up) or free >= 118

    # ---- state and counters
    def counter_list(self) -> list[int]:
        out = (C.c_uint32 * len(COUNTER_NAMES))()
        self.lib.lk_counters(self.h, out)
        return list(out)

    @property
    def counters(self) -> SimpleNamespace:
        return SimpleNamespace(**dict(zip(COUNTER_NAMES, self.counter_list())))

    def state(self) -> dict:
        out = (C.c_uint32 * len(STATE_NAMES))()
        self.lib.lk_state(self.h, out)
        return dict(zip(STATE_NAMES, list(out)))

    @property
    def seq(self) -> int:
        return self.state()["seq"]

    @property
    def peer_rxrdy(self) -> bool:
        return bool(self.state()["peer_rxrdy"])

    @property
    def peer_usb_up(self) -> bool:
        return bool(self.state()["peer_usb_up"])

    @property
    def last_rx_seq(self) -> int | None:
        s = self.state()
        return s["last_rx_seq"] if s["have_rx_seq"] else None

    @property
    def frames_since_good(self) -> int:
        return self.state()["frames_since_good"]

    @property
    def link_up(self) -> bool:
        return bool(self.lib.lk_link_up(self.h))
