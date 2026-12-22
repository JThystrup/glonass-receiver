"""The STM32's position engine (firmware/stm32/src/engine_port.c with firmware/lib/engine and firmware/lib/nav) built
for the host, and its co-simulation with the receiver firmware's host build in GNSS_ENGINE 1 (firmware/gnss/host
gnss_host.py): the bytes of the link's engine channel moved between the two every millisecond, the engine's position
sentences collected as the STM32 would hand them to the USB port.

    import engine_host as E
    fpga_lines, engine_lines, h, engine = E.cosim(glsc_bytes, seconds=20.0)
    h2, engine, step = E.attach(glsc_bytes, engine=engine)   # the FPGA's CPU restarted alone: a new receiver,
    h2.run_until(10.0, on_step=step)                         # the same engine
    fresh = E.Engine(flash=engine.flash_image())             # a power cycle: a new engine, the same flash

Compiled as the receiver's host build compiles the engine (-std=c99 -O2 -fwrapv -ffp-contract=off), so the two
engines' numbers agree bit for bit; tests/test_engine_cosim.py compares a run with the engine on the STM32 with one
with the engine in the receiver.
"""
from __future__ import annotations

import ctypes as C
import hashlib
import os
import shutil
import subprocess
import sys
import time
import uuid
from pathlib import Path

HERE = Path(__file__).resolve().parent
STM32 = HERE.parent
REPO = STM32.parents[1]
LIB = REPO / "firmware" / "lib"
GNSS = REPO / "firmware" / "gnss"
sys.path[:0] = [str(REPO), str(GNSS / "host")]

from glonass import devpaths  # noqa: E402

SOURCES = [STM32 / "src" / "engine_port.c", STM32 / "src" / "settings.c", HERE / "engine_dll.c",
           *[LIB / "engine" / f for f in ("engine.c", "engine_msg.c", "nmea_text.c")],
           *[LIB / "nav" / f for f in ("ephemeris.c", "pvt.c", "geoid.c", "nmea.c", "nav_report.c", "navmsg.c",
                                       "nav_kf.c")]]
INCLUDES = [STM32 / "src", LIB / "engine", LIB / "nav", GNSS]


def build_engine_dll(defines: dict | None = None) -> Path:
    """The engine port as a DLL (cached by source time).  defines: as the receiver's (GNSS_MAX_CH ...)."""
    out = devpaths.build("stm32", "host")
    out.mkdir(parents=True, exist_ok=True)
    # GNSS_KF: the STM32 engine runs the navigation filter (firmware/stm32/Makefile)
    d = {"GNSS_HARNESS": 1, "GNSS_MAX_CH": 10, "TRK_MAX_CHANNELS": 10, "ACQ_LOG2N": 10, "GNSS_KF": 1, **(defines or {})}
    tag = hashlib.sha1(repr(sorted(d.items())).encode()).hexdigest()[:10]
    dll = out / f"stm32_engine_host_{tag}.dll"
    deps = SOURCES + [h for p in INCLUDES for h in p.glob("*.h")] + [Path(__file__)]
    if dll.exists() and dll.stat().st_mtime >= max(p.stat().st_mtime for p in deps):
        return dll
    gcc = devpaths.mingw_gcc_bin() / "x86_64-w64-mingw32-gcc.exe"
    tmp = out / f"{dll.stem}.{os.getpid()}.tmp.dll"
    cmd = [str(gcc), "-std=c99", "-O2", "-g", "-fwrapv", "-ffp-contract=off", "-Wall", "-Wextra",
           "-Wno-unused-parameter", "-shared", "-static-libgcc", "-Wl,--export-all-symbols",
           *[f"-D{k}={v}" for k, v in d.items()], *[f"-I{p}" for p in INCLUDES], "-o", str(tmp),
           *[str(s) for s in SOURCES], "-lm"]
    r = subprocess.run(cmd, capture_output=True, text=True)
    (out / f"{dll.stem}.log").write_text(" ".join(cmd) + "\n" + r.stdout + r.stderr, encoding="utf-8")
    if r.returncode != 0:
        raise RuntimeError("host build of the STM32 engine failed:\n" + r.stdout + r.stderr)
    for _ in range(50):
        try:
            os.replace(tmp, dll)
            break
        except PermissionError:
            time.sleep(0.1)
    else:
        tmp.unlink(missing_ok=True)
    return dll


class Engine:
    """One STM32 engine (a private copy of the DLL: its statics start from power-on).  flash: the settings area as
    another engine left it (flash_image), as after a power cycle; None: erased, as a new part."""

    def __init__(self, defines: dict | None = None, flash: bytes | None = None):
        path = build_engine_dll(defines)
        if hasattr(os, "add_dll_directory"):
            os.add_dll_directory(str(devpaths.mingw_gcc_bin()))
        copy = path.parent / "inst" / f"{path.stem}_{os.getpid()}_{uuid.uuid4().hex[:8]}.dll"
        copy.parent.mkdir(exist_ok=True)
        shutil.copyfile(path, copy)
        L = self.L = C.CDLL(str(copy))
        u8p = C.POINTER(C.c_uint8)
        for name, args, res in (("engine_port_init", [], None), ("engine_port_feed", [u8p, C.c_uint32], None),
                                ("engine_port_take", [u8p, C.c_uint32], C.c_uint32),
                                ("engine_port_nmea_read", [u8p, C.c_uint32], C.c_uint32),
                                ("engine_port_counter", [C.c_int], C.c_uint32),
                                ("engine_port_poll", [C.c_uint32], None),
                                ("settings_counter", [C.c_int], C.c_uint32),
                                ("host_flash_image", [u8p, C.c_uint32], C.c_uint32),
                                ("host_flash_load", [u8p, C.c_uint32], C.c_int),
                                ("host_flash_cut", [C.c_int], None)):
            f = getattr(L, name)
            f.argtypes, f.restype = args, res
        if flash is not None:
            buf = (C.c_uint8 * len(flash)).from_buffer_copy(flash)
            assert L.host_flash_load(buf, len(flash)) == 0, "not a flash image of this build"
        L.engine_port_init()
        self.nmea = bytearray()
        self.ms = 0  # the STM32's millisecond clock (pump advances it)

    def poll(self, ms: int | None = None) -> None:
        """The main loop's engine_port_poll at the STM32's time ms (default: the clock as it stands)."""
        if ms is not None:
            self.ms = ms
        self.L.engine_port_poll(self.ms & 0xFFFFFFFF)

    def flash_image(self) -> bytes:
        out = (C.c_uint8 * 8192)()
        return bytes(out[:self.L.host_flash_image(out, 8192)])

    def feed(self, data: bytes) -> None:
        if data:
            buf = (C.c_uint8 * len(data)).from_buffer_copy(data)
            self.L.engine_port_feed(buf, len(data))

    def take(self) -> bytes:
        out = (C.c_uint8 * 4096)()
        return bytes(out[:self.L.engine_port_take(out, 4096)])

    def take_nmea(self) -> bytes:
        out = (C.c_uint8 * 4096)()
        return bytes(out[:self.L.engine_port_nmea_read(out, 4096)])

    def counter(self, which: int) -> int:
        return self.L.engine_port_counter(which)


def pump(h, eng: Engine) -> None:
    """One millisecond of the link's engine channel, both ways (the harness's on_step)."""
    L = h.L
    out = (C.c_uint8 * 4096)()
    n = L.host_eng_tx_pop(out, 4096)
    eng.feed(bytes(out[:n]))
    back = eng.take()
    if back:
        buf = (C.c_uint8 * len(back)).from_buffer_copy(back)
        assert L.host_eng_rx_push(buf, len(back)) == len(back)
    eng.nmea += eng.take_nmea()
    eng.ms += 1
    eng.poll()


def attach(glsc: bytes, defines: dict | None = None, engine: Engine | None = None, **harness):
    """A receiver (GNSS_ENGINE 1 unless defines says otherwise) from power-on, on the link's engine channel with
    `engine`.  engine None: a new one, so both start from power-on.  An engine that has run before: the FPGA's CPU
    restarted alone (REBOOT, SW1, a CHIPEN cycle) while the STM32 ran on.  Returns (harness, engine, step): run the
    harness with on_step=step, which moves the channel's bytes every millisecond.  harness: more HostHarness
    arguments (pps=True ...)."""
    import gnss_host as G

    d = {"GNSS_ENGINE": 1, **(defines or {})}
    eng = engine if engine is not None else Engine({k: v for k, v in d.items() if k != "GNSS_ENGINE"})
    h = G.HostHarness(glsc, defines=d, **harness)
    h.L.host_eng_enable.argtypes = [C.c_uint32]
    h.L.host_eng_tx_pop.argtypes, h.L.host_eng_tx_pop.restype = [C.POINTER(C.c_uint8), C.c_uint32], C.c_uint32
    h.L.host_eng_rx_push.argtypes, h.L.host_eng_rx_push.restype = [C.POINTER(C.c_uint8), C.c_uint32], C.c_uint32
    h.L.host_eng_enable(1)
    return h, eng, lambda hh: pump(hh, eng)


def cosim(glsc: bytes, seconds: float, defines: dict | None = None, on_step=None, engine: Engine | None = None,
          **harness):
    """The receiver firmware (GNSS_ENGINE 1) with the STM32's engine (attach).  Returns (the receiver's UART text
    lines, the engine's sentences of this run, the harness, the engine)."""
    import gnss_host as G

    h, eng, move = attach(glsc, defines, engine, **harness)
    before = len(eng.nmea)

    def step(hh):
        move(hh)
        if on_step is not None:
            on_step(hh)

    h.run_until(seconds, on_step=step)
    lines, _frames = G.split_uart(bytes(h.tx))
    return lines, eng.nmea[before:].decode("ascii", "replace").splitlines(), h, eng
