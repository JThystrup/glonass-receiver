"""Host end-to-end harness for the receiver firmware (firmware/gnss) -- no hardware.

The firmware C code (main loop, interrupt handlers, scenario player, drivers, acquisition, tracking,
navigation, PVT, NMEA, host protocol) is compiled UNCHANGED for the PC together with
``host/hal_host.c``, a register-level emulation of the SoC peripherals, into a DLL.  This module is
the machine around it:

  * virtual front end  -> ``glonass.frontend_fast.FastFrontendSim`` (bit-exact with
    ``sim_frontend.v``), fed ONLY by the register writes the firmware's scenario player makes
    (records and symbol words, each applied at the sample index at which it was written; FIFO
    occupancy, LATE / REC_OVF / SYM_OVF / UNDERFLOW reported back through the registers);
  * correlator         -> one ``glonass.correlator_model.Channel`` per LOADed channel (bit-exact with
    ``corr_top.v``), driven record by record: every record lands in the emulated mailbox, the
    firmware's correlator interrupt runs, and its COMMIT / LOAD / DISABLE strobes are applied before
    the channel integrates another sample (the hardware's "record n -> commit -> in effect n + 2");
  * capture engine     -> a snapshot of the generated stream at the sample the request was seen;
  * 1 kHz tick         -> ``gnss_isr_tick()`` once per millisecond of stream time;
  * UART               -> captured bytes (NMEA text and binary frames), and bytes injected by tests.

Time model.  The stream advances in 1 ms steps.  Each main-loop pass (``gnss_poll``) costs one step
by default ("fast CPU"); with ``realistic_time=True`` a pass costs the target CPU time the firmware
declares for it through ``hal_cost_hint`` (acquisition bin ~20 ms x blocks and decimation 47 ms, measured
on hardware running from the flash; cold fix 0.9 s, warm fix 0.29 s), during which only the interrupts
run.  The time is charged AT the hint, in the middle of the pass (a ctypes callback runs the stream, the
tick interrupt, the VFE and the correlator on): a sample index the firmware read before the costly work is
stale afterwards, as on the hardware (a channel start computed from a counter read before a 120 ms
acquisition step is 120 ms late).  Those declared costs are CPU time with the whole CPU; on the target the
interrupts take their share of every millisecond first, so ``isr_load_base`` / ``isr_load_per_ch`` stretch
each pass to ceil(cost / (1 - load)) ms, load = base + per_ch x (correlator channels LOADed) (<= 0.95).
The defaults (0, 0) charge no interrupt time; a realistic run uses 0.035 + 0.089 per channel (the idle tick
of the SoC boot model, and gnss_cycles.py's flushed tick: 4.27k cycles per record-channel of the 48k per
ms).  ``stats["isr_load_mean"]`` reports the load charged.

API::

    h = HostHarness(glsc_bytes, realistic_time=False)
    h.run_until(seconds_of_stream)        # or h.step() for one main-loop pass
    h.send(frame_bytes)                   # UART RX (a host command)
    h.led_log()                           # status-LED writes: (tick ms, sample, ledctl_control value)
    h.pps_edges()                         # PPS core model (pps=True): every edge, its pin state and the
                                          # firmware's time state then (hal_host.c PPS_EV_*)
    text_lines, frames = split_uart(h.tx) # NMEA sentences and 0xA5 0x5A frames
    h.stats                               # counters (records, ISR calls, VFE errors, ...)

Live build (``live=True``): the firmware is compiled with GNSS_HARNESS=0 -- clock wait, MAX2769B check,
sample-clock check, no scenario player -- and this module plays the GLSC scenario as the ADC stream
itself, from sample 0 at every stream CLEAR the firmware makes (hal_stream, EV_STREAM).  The RF clocks
the firmware sees (CLKOUT present / PLL96 locked / clk96 running, CLKOUT frequency) are
``set_rf_clock()``: without CLKOUT no sample flows and every correlator access answers 0xDEADC10C, as
on the SoC.  A live run must end before the scenario does (the stream stops there).

Fault injection: ``faults=`` takes an object with the hooks below (host/faults.py FaultPlan builds one);
each seam calls it only when it is set, so a plain run is unchanged:
  boot(h)                  before gnss_init: the machine state of the faults active from time 0
  on_ms(h) -> ticks        start of every millisecond: time-windowed HAL state; tick ISRs to run (0 = missed)
  on_poll(h) -> bool       False: the main loop is stalled for this millisecond (no gnss_poll)
  extra_samples(h) / samples(h, nib, n)   sample post-processing (n + extra generated, n returned)
  record(h, c, words) -> None | list      a correlator record: None = as is, [] = lost, else the
                                          word lists delivered (duplicate / torn / corrupted)
  record_irq(h, c) -> bool                False: no correlator interrupt for it (overrun)
  command(h, op, c, w) -> bool            a LOAD / COMMIT / DISABLE strobe: False = not applied now
  vfe_event(h, typ, w, at) -> bool        a VFE write: False = not applied now
  capture(h, start, packed) -> None | (start, packed)   None = the capture never completes
  cost(h, us) -> us        declared CPU cost (realistic time)
  uart_rx(h, data) -> data / uart_rx_held(h) -> bool / uart_tx(h, data) -> data
Deferred strobes / VFE writes are applied later with ``apply_command`` / ``apply_vfe_event``.

Build: ``build_dll(defines)`` compiles firmware/gnss + firmware/lib + host/hal_host.c with the
mingw-w64 gcc into ``<build-root>/gnss/host/`` (override with GLONASS_GNSS_BUILD).
"""

from __future__ import annotations

import ctypes as C
import hashlib
import os
import shutil
import struct
import subprocess
import sys
import time
from collections import deque
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
GNSS = HERE.parent
REPO = GNSS.parents[1]
LIB = REPO / "firmware" / "lib"
if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))
from glonass import devpaths  # noqa: E402  (build root + toolchain locations, env-overridable)

from glonass import correlator_model as cm  # noqa: E402
from glonass import frontend_sim as fsim  # noqa: E402
from glonass.capture_format import pack_nibbles  # noqa: E402

BUILD = Path(os.environ.get("GLONASS_GNSS_BUILD") or devpaths.build("gnss")) / "host"
MINGW_BIN = devpaths.mingw_gcc_bin()
MINGW_GCC = MINGW_BIN / "x86_64-w64-mingw32-gcc.exe"

FS = 19_200_000
MS = 19_200

APP_SOURCES = ["gnss.c", "rx.c", "fix.c", "acqmgr.c", "corr.c", "vfe.c", "player.c", "nmea_out.c", "proto.c",
               "uart.c", "led_status.c", "timing.c", "update.c"]
LIB_SOURCES = {
    "track": ["track.c", "trk_math.c", "trk_nav.c", "trk_nco.c"],
    "nav": ["navmsg.c", "ephemeris.c", "pvt.c", "geoid.c", "nmea.c", "nav_report.c"],
    "meas": ["meas_fit.c"],
    "acq": ["acq.c", "acq_fft.c"],
    "engine": ["engine.c", "nmea_text.c"],
}
DEFAULT_DEFINES = {"GNSS_HARNESS": 1, "GNSS_MAX_CH": 10, "TRK_MAX_CHANNELS": 10, "ACQ_LOG2N": 10}

# hal_host.c command / event codes
CMD_LOAD, CMD_DISABLE, CMD_COMMIT, CMD_SOFT_RESET, CMD_CTRL = 1, 2, 3, 4, 5
EV_RECORD, EV_SYM, EV_CTRL, EV_SOFT_RESET, EV_SYM_FLUSH, EV_STREAM = 1, 2, 3, 4, 5, 6
STREAM_STOP, STREAM_CLEAR, STREAM_RUN = 0, 1, 2  # hal.h HAL_STREAM_*
VFE_ST_LATE = 1 << 3
# hal.h RF / clock status bits (live build)
CLK_CLKOUT_PRESENT, CLK_PLL96_LOCKED, CLK_CLK96_PRESENT = 1, 2, 4
SPI_DONE = 2
# hal_host.c PPS edge log flags
PPS_EV_OUT, PPS_EV_INVERT, PPS_EV_PERIOD, PPS_EV_FW_VALID, PPS_EV_SPURIOUS = 1, 2, 4, 8, 16
# host_timing_get fields
TIMING_FIELDS = ("x0", "x1", "p00", "p01", "p11", "ref_n", "ref_s", "ref_day", "state", "n_acc", "fault", "unc_ns",
                 "out_on", "core_target", "period", "rej_run", "edges", "lates", "rejects", "cfg")
PPS_FIELDS = ("ctrl", "armed", "late", "fired", "last_lo", "last_hi", "target_lo", "target_hi", "width", "period",
              "arms", "lates", "spurious", "count_lo", "count_hi", "high")


class BufferedNoise:
    """A noise generator's output served from blocks of BLOCK samples.  FastNoiseGen pays a fixed head
    per call (the first J L bits from the base recurrence: ~11 % of a 1 ms call); the harness asks for
    1 ms at a time, so this pays it once per block.  The LFSR only ever advances, so the sequence -- and
    every nibble -- is the same however it is cut."""

    BLOCK = 1 << 20

    def __init__(self, gen):
        self.gen = gen
        self.buf = np.zeros(0, dtype=np.int64)
        self.pos = 0

    def noise(self, count: int) -> np.ndarray:
        if self.pos + count > self.buf.size:
            self.buf = np.concatenate([self.buf[self.pos:], self.gen.noise(max(self.BLOCK, count))])
            self.pos = 0
        out = self.buf[self.pos:self.pos + count]
        self.pos += count
        return out


# firmware/lib/engine by GNSS_ENGINE (gnss_cfg.h; the Makefile's ENGINE): 0 the engine here, 1 only its messages (the
# engine is the STM32's: firmware/stm32/host), 2 both
ENGINE_SOURCES = {0: ["engine.c", "nmea_text.c"], 1: ["nmea_text.c", "engine_msg.c"],
                  2: ["engine.c", "nmea_text.c", "engine_msg.c"]}


def sources(defines: dict | None = None) -> list[Path]:
    srcs = [GNSS / s for s in APP_SOURCES] + [HERE / "hal_host.c"]
    for d, files in LIB_SOURCES.items():
        if d == "engine":
            files = ENGINE_SOURCES[int((defines or {}).get("GNSS_ENGINE", 0))]
        srcs += [LIB / d / f for f in files]
    return srcs


def build_dll(defines: dict | None = None) -> Path:
    """Compile the firmware for the host (cached by source time and the define set)."""
    d = dict(DEFAULT_DEFINES)
    d.update(defines or {})
    tag = hashlib.sha1(repr(sorted(d.items())).encode()).hexdigest()[:10]
    BUILD.mkdir(parents=True, exist_ok=True)
    dll = BUILD / f"gnss_host_{tag}.dll"
    srcs = sources(d)
    hdrs = [h for p in [GNSS, HERE] + [LIB / k for k in LIB_SOURCES] for h in p.glob("*.h")]
    if dll.exists() and dll.stat().st_mtime >= max(p.stat().st_mtime for p in srcs + hdrs + [Path(__file__)]):
        return dll
    if not MINGW_GCC.exists():
        raise FileNotFoundError(MINGW_GCC)
    inc = [f"-I{GNSS}"] + [f"-I{LIB / k}" for k in LIB_SOURCES]
    # built under a private name and moved into place: processes that find the DLL stale at the same
    # time (scripts/fault_matrix.py workers) never load each other's half-written file
    tmp = BUILD / f"{dll.stem}.{os.getpid()}.tmp.dll"
    cmd = [str(MINGW_GCC), "-std=c99", "-O2", "-g", "-fwrapv", "-ffp-contract=off", "-Wall", "-Wextra",
           "-Wno-unused-parameter", "-shared", "-static-libgcc", "-Wl,--export-all-symbols",
           *[f"-D{k}={v}" for k, v in d.items()], *inc, "-o", str(tmp), *[str(s) for s in srcs], "-lm"]
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode != 0:
        raise RuntimeError("host build failed:\n" + " ".join(cmd) + "\n" + r.stdout + r.stderr)
    for _ in range(50):
        try:
            os.replace(tmp, dll)
            break
        except PermissionError:  # another process is copying the one it just built
            time.sleep(0.1)
    else:
        tmp.unlink(missing_ok=True)
    (BUILD / f"gnss_host_{tag}.log").write_text(" ".join(cmd) + "\n" + r.stdout + r.stderr, encoding="utf-8")
    return dll


_instances = 0


def load_dll(path: Path, fresh: bool = True) -> C.CDLL:
    """Load the firmware DLL.  fresh=True loads a private copy, so every HostHarness starts from a
    power-on state (zeroed .bss / initialised .data, as crt0 leaves them on the SoC) instead of
    sharing the statics of an earlier instance in this process."""
    global _instances
    if hasattr(os, "add_dll_directory"):
        os.add_dll_directory(str(MINGW_BIN))
    if fresh:
        _instances += 1
        inst = BUILD / "inst"
        inst.mkdir(parents=True, exist_ok=True)
        if _instances == 1:  # copies of earlier processes (still mapped ones cannot be removed); only old
            # ones: a worker that started a moment ago may not have loaded its fresh copy yet (fault_matrix)
            for old in inst.glob("*.dll"):
                try:
                    if time.time() - old.stat().st_mtime > 600.0:
                        old.unlink()
                except OSError:
                    pass
        copy = inst / f"{path.stem}_{os.getpid()}_{_instances}.dll"
        shutil.copyfile(path, copy)
        path = copy
    L = C.CDLL(str(path))
    u8p, u32p, u64p = C.POINTER(C.c_uint8), C.POINTER(C.c_uint32), C.POINTER(C.c_uint64)
    proto = {
        "host_reset": (None, [C.c_uint32, C.c_int, C.c_uint32]),
        "host_set_sample": (None, [C.c_uint64]),
        "host_get_sample": (C.c_uint64, []),
        "host_set_scenario": (None, [C.c_void_p, C.c_uint32]),
        "host_set_rf": (None, [u32p, C.c_uint32, C.c_uint32, C.c_uint32]),
        "host_spi_writes": (C.c_uint32, []),
        "host_spi_cycles": (C.c_uint32, []),
        "host_set_spi_wdog": (None, [C.c_int]),
        "host_corr_deliver": (None, [C.c_uint32, u32p]),
        "host_corr_irq": (C.c_int, []),
        "host_corr_pop_cmd": (C.c_int, [u8p, u8p, u32p]),
        "host_vfe_pop_event": (C.c_int, [u32p, u32p, u64p]),
        "host_vfe_set_state": (None, [C.c_uint32, u32p, C.c_uint32, C.c_uint32]),
        "host_vfe_lost_events": (C.c_uint32, []),
        "host_capture_poll": (C.c_int, [u32p]),
        "host_capture_fill": (None, [C.c_void_p, C.c_uint32, C.c_uint64]),
        "host_uart_rx_push": (None, [C.c_void_p, C.c_uint32]),
        "host_uart_tx_pop": (C.c_uint32, [C.c_void_p, C.c_uint32]),
        "host_irq_enabled": (C.c_uint32, []),
        "host_take_cost_us": (C.c_uint64, []),
        "host_set_cost_cb": (None, [C.c_void_p]),
        "host_set_sub": (None, [C.c_uint32]),
        "host_reboots": (C.c_uint32, []),
        "host_parks": (C.c_uint32, []),
        "host_led_count": (C.c_uint32, []),
        "host_led_get": (C.c_int, [C.c_uint32, u32p, u32p, u64p]),
        # fault injection (hal_host.c)
        "host_corr_sample_drop": (None, []),
        "host_fault_commit_stuck": (None, [C.c_uint32]),
        "host_fault_bus_dead": (None, [C.c_uint32]),
        "host_stream_fault_add": (None, [C.c_uint32, C.c_uint32]),
        "host_stream_fault_get": (C.c_uint32, [C.c_uint32]),
        "host_fault_capture_error": (None, [C.c_uint32]),
        "host_capture_drop": (None, []),
        "host_set_tick_ratio": (None, [C.c_uint32, C.c_uint32]),
        "host_ticks_advance": (None, [C.c_uint32]),
        "host_uart_tx_limit": (None, [C.c_uint32]),
        "host_uart_tx_line": (None, [C.c_uint32]),
        "host_uart_rx_depth": (None, [C.c_uint32]),
        "host_uart_rx_lost": (C.c_uint32, []),
        "host_uart_rx_level": (C.c_uint32, []),
        "host_clock_age": (C.c_int, [C.c_uint32]),
        "host_clock_jump": (C.c_int, [C.c_double]),
        "host_anchor_shift": (C.c_int, [C.c_uint32, C.c_double]),
        "host_fix_counter": (C.c_uint32, [C.c_uint32]),
        # PPS core model
        "host_pps_present": (None, [C.c_int]),
        "host_pps_running": (None, [C.c_int]),
        "host_pps_advance": (None, [C.c_uint64]),
        "host_pps_hub_skip": (None, [C.c_uint32]),
        "host_pps_arm_delay": (None, [C.c_uint32]),
        "host_pps_n_edges": (C.c_uint32, []),
        "host_pps_edge": (C.c_int, [C.c_uint32, u64p, u32p, u32p]),
        "host_pps_get": (None, [u32p]),
        "host_timing_get": (None, [C.POINTER(C.c_double)]),
        "host_time_shift": (C.c_uint32, [C.c_double]),
        # the flash behind the SoC's flash master (update.c)
        "host_flash_setup": (None, [C.c_int, C.c_uint32, C.c_uint32]),
        "host_flash_timing": (None, [C.c_uint32, C.c_uint32, C.c_uint32]),
        "host_flash_stuck": (None, [C.c_int64]),
        "host_flash_wel_dead": (None, [C.c_uint32]),
        "host_flash_load": (None, [C.c_uint32, C.c_void_p, C.c_uint32]),
        "host_flash_get": (None, [C.c_uint32, C.c_void_p, C.c_uint32]),
        "host_flash_stats": (C.c_uint32, [C.c_uint32]),
        "gnss_init": (None, []),
        "gnss_poll": (None, []),
        "gnss_isr_corr": (None, []),
        "gnss_isr_tick": (None, []),
        "gnss_isr_uart": (None, []),
    }
    for name, (res, args) in proto.items():
        f = getattr(L, name)
        f.restype = res
        f.argtypes = args
    return L


class HarnessError(RuntimeError):
    pass


class HostHarness:
    """The machine around the firmware DLL (see the module docstring)."""

    def __init__(self, glsc: bytes | None, *, defines: dict | None = None, n_corr_ch: int = 15,
                 capture_bytes: int = 32768, realistic_time: bool = False, strict: bool = True, log=None,
                 isr_load_base: float = 0.0, isr_load_per_ch: float = 0.0, live: bool = False, faults=None,
                 rf_clock: bool = True, pps: bool = False, flash: tuple[int, int] | None = None):
        self.live = live
        if live:
            defines = {**(defines or {}), "GNSS_HARNESS": 0}
        self.L = load_dll(build_dll(defines))
        self.realistic_time = realistic_time
        self.isr_load_base, self.isr_load_per_ch = isr_load_base, isr_load_per_ch
        self.strict = strict
        self.log = log or (lambda *a: None)
        self.fx = faults
        L = self.L
        L.host_reset(n_corr_ch, 1 if glsc is not None and not live else 0, capture_bytes)
        self._scn = None
        self._live_scn = None
        if live:
            from glonass.scenario import scenario_from_bytes

            self._live_scn = scenario_from_bytes(bytes(glsc)) if glsc is not None else None
        elif glsc is not None:
            self._scn = C.create_string_buffer(bytes(glsc) + b"\0" * 64, len(glsc) + 64)
            L.host_set_scenario(self._scn, len(glsc))
        # stream / VFE model state
        self.S = 0                     # stream position = VFE SAMPLE_CNT = correlator g
        self.run_flag = False
        self.noise_en = True
        self.seeds = (fsim.DEFAULT_SEED_I, fsim.DEFAULT_SEED_Q)
        self.thresh = fsim.DEFAULT_THRESH
        self.model = None
        self.pending_recs: list = []   # records written before the generator was created
        self.pending_syms: list = []
        self.completions: deque = deque()
        self.sym_words = {c: [] for c in range(16)}
        self.sym_base = [0] * 16
        self.buf = np.zeros(0, dtype=np.uint8)
        self.base = 0
        self.cap_start = None
        # correlator
        self.corr_en = False
        self.chans: dict[int, dict] = {}
        # test hook: {correlator channel: stream second} -- from then on that channel correlates the
        # samples time-reversed (no satellite correlates with its replica: a signal loss on that channel)
        self.blank: dict[int, float] = {}
        # UART / time
        self.tx = bytearray()
        self.tx_marks: list[tuple[int, int]] = []  # (offset in tx, stream sample) where each burst arrived
        self.ms = 0
        self.ms_samples = float(MS)  # samples per 1 kHz tick (set_sample_clock_ppm)
        self._smp_acc = 0.0
        # live build: the RF clocks the firmware sees (set_rf_clock)
        self.rf_clock = rf_clock
        self.stats = {"polls": 0, "ms": 0, "records": 0, "isr_corr": 0, "late_records": 0, "load_in_past": 0,
                      "rec_ovf": 0, "sym_race": 0, "captures": 0, "cost_us": 0, "vfe_records": 0, "vfe_symbols": 0,
                      "loads": 0, "commits": 0, "disables": 0, "max_rec_queued": 0, "isr_load_mean": 0.0,
                      "isr_load_max": 0.0, "stretched_ms": 0}
        self._load_sum = 0.0
        self._load_n = 0
        self.errors: list[str] = []
        # optional logs for the RISC-V cycle bench (gnss_cycles.py): per channel the delivered record
        # words and the commit the firmware answered with, and every LOAD
        self.rec_log: dict[int, list] | None = None
        self.load_log: list = []
        self._commit_seen: dict[int, tuple] = {}
        # per millisecond: the records that landed in the mailbox and the commits the next tick wrote
        self.tick_log: list | None = None
        self._ms_recs: list = []
        self._u8 = (C.c_uint8(), C.c_uint8())
        self._w8 = (C.c_uint32 * 8)()
        self._w11 = (C.c_uint32 * 11)()
        self._w16 = (C.c_uint32 * 16)()
        self._symq = (C.c_uint32 * 16)()
        self._txbuf = C.create_string_buffer(1 << 16)
        # realistic time: the declared CPU cost advances the machine where it is declared (hal_host.c
        # hal_cost_hint), in the middle of the main-loop pass -- the interrupts and the sample stream run
        # on while the main loop computes, as on the hardware
        self._cost_frac = 0.0
        self._sub = 0
        self._pass_ms = 0
        self._cost_cb = None
        if realistic_time:
            self._cost_cb = C.CFUNCTYPE(None, C.c_uint32)(self._on_cost)
            L.host_set_cost_cb(C.cast(self._cost_cb, C.c_void_p))
        if live:
            self.set_rf_clock(rf_clock)
        # the PPS core (PPSGen) on this SoC: hal_pps_present() = 1 and the model runs with the stream
        self.pps = pps
        L.host_pps_present(1 if pps else 0)
        if faults is not None:
            faults.boot(self)  # what is wrong from time 0 on is wrong before the firmware boots
        # flash=(size, jedec): the SoC has the flash master (update.c) with a W25Q part of that size behind it,
        # erased; None: no master (hal_flash_present() = 0)
        if flash is not None:
            L.host_flash_setup(1, int(flash[0]), int(flash[1]))
        else:
            L.host_flash_setup(0, 0, 0)
        L.gnss_init()
        self._after_firmware()

    # ------------------------------------------------------------------ machine settings
    def set_rf_clock(self, present: bool, clkout_hz: int = 19_200_000) -> None:
        """Live build: the MAX2769B CLKOUT (and with it PLL96 and clk96) present or not.  The front end
        reads back its design words (SPI done).  Without CLKOUT the ADC stream stops and the correlator
        bridge answers 0xDEADC10C (clk96 is held in reset)."""
        self.rf_clock = present
        words = (C.c_uint32 * 5).in_dll(self.L, "gnss_max2769b_design")
        clk = CLK_CLKOUT_PRESENT | CLK_PLL96_LOCKED | CLK_CLK96_PRESENT if present else 0
        self.L.host_set_rf(words, SPI_DONE, clk, clkout_hz if present else 0)
        self.L.host_fault_bus_dead(0 if present else 1)
        self.L.host_pps_running(1 if present else 0)  # the PPS core's CLKOUT domain

    def set_sample_clock_ppm(self, ppm: float) -> None:
        """The sample clock against the sys clock (fast-CPU mode): each 1 kHz tick sees MS x (1 + ppm
        1e-6) samples and hal_ticks() runs 2.5 / (1 + ppm 1e-6) per sample (the firmware's sample-clock
        check measures exactly this ratio)."""
        r = 1.0 + ppm * 1e-6
        self.ms_samples = MS * r
        self.L.host_set_tick_ratio(5_000_000, int(round(2_000_000 * r)))

    # ------------------------------------------------------------------ helpers
    def _err(self, msg: str) -> None:
        self.errors.append(f"[{self.S / FS:.3f} s] {msg}")
        if self.strict:
            raise HarnessError(self.errors[-1])

    def _full64(self, lo: int) -> int:
        """A 32-bit sample value near the stream position -> 64-bit (wrap-safe, as the RTL)."""
        full = (self.S & ~0xFFFFFFFF) | (lo & 0xFFFFFFFF)
        if full < self.S - (1 << 31):
            full += 1 << 32
        elif full > self.S + (1 << 31):
            full -= 1 << 32
        return full

    def _pop_tx(self) -> None:
        while True:
            n = self.L.host_uart_tx_pop(self._txbuf, len(self._txbuf))
            if not n:
                break
            data = self._txbuf.raw[:n]
            if self.fx is not None:
                data = self.fx.uart_tx(self, data)
            self.tx_marks.append((len(self.tx), self.S))
            self.tx += data

    # ------------------------------------------------------------------ VFE
    def _new_model(self, n_ch: int):
        from glonass.frontend_fast import FastFrontendSim

        m = FastFrontendSim(n_ch=n_ch, seed_i=self.seeds[0], seed_q=self.seeds[1], thresh=self.thresh,
                            noise_en=self.noise_en)
        m.noise_i, m.noise_q = BufferedNoise(m.noise_i), BufferedNoise(m.noise_q)
        return m

    def _make_model(self) -> None:
        n_ch = 1 + max([r.ch for r in self.pending_recs] + [c for c, _, _ in self.pending_syms] + [0])
        self.model = self._new_model(n_ch)
        for r in self.pending_recs:
            self.model.push_record(r)
        for c, bits, at in self.pending_syms:
            self.model.push_symbols(c, bits, at_sample=at)
        self.pending_recs, self.pending_syms = [], []

    def _reset_stream(self) -> None:
        """Stream position 0, nothing generated, no capture or correlation in flight."""
        self.run_flag = False
        self.S = 0
        self.buf = np.zeros(0, dtype=np.uint8)
        self.base = 0
        self.completions.clear()
        self.sym_words = {c: [] for c in range(16)}
        self.sym_base = [0] * 16
        self.cap_start = None
        self.L.host_set_sample(0)

    def _live_stream(self, op: int) -> None:
        """Live build: the sample hub's STOP / CLEAR / RUN.  At the CLEAR the scenario starts again from
        its sample 0 as the ADC stream (every record and symbol known in advance: no player)."""
        if op == STREAM_CLEAR:
            self._reset_stream()
            f = self._live_scn
            self.model = None
            if f is not None:
                self.seeds, self.thresh, self.noise_en = (f.seed_i, f.seed_q), f.thresh, f.noise_en
                self.model = self._new_model(f.n_ch)
                for r in f.records:
                    self.model.push_record(r)
                for c, bits in f.symbols.items():
                    self.model.push_symbols(c, bits, at_sample=0)
        else:
            self.run_flag = op == STREAM_RUN

    def _vfe_events(self) -> None:
        L, t, at = self.L, C.c_uint32(), C.c_uint64()
        while L.host_vfe_pop_event(C.byref(t), self._w11, C.byref(at)):
            w = list(self._w11)
            if self.fx is not None and not self.fx.vfe_event(self, t.value, w, at.value):
                continue
            self.apply_vfe_event(t.value, w, at.value)

    def apply_vfe_event(self, typ: int, w: list, at: int) -> None:
        """One write the firmware made to the VFE (or the live sample hub) at sample `at`, applied to
        the generator."""
        if typ == EV_STREAM:
            if self.live:
                self._live_stream(w[0])
        elif typ == EV_SOFT_RESET:
            self.noise_en = bool(w[0] & 2)
            self.seeds = (w[1], w[2])
            self.thresh = w[3] & 0x1FFFFFFF
            self.model, self.pending_recs, self.pending_syms = None, [], []
            self._reset_stream()
        elif typ == EV_CTRL:
            self.run_flag = bool(w[0] & 1)
            self.noise_en = bool(w[0] & 2)
            if self.run_flag and self.model is None:
                self._make_model()
            if self.model is not None:
                self.model.noise_en = self.noise_en
        elif typ == EV_RECORD:
            self.stats["vfe_records"] += 1
            rec = fsim.Record.from_words(w, 0)
            rec.apply_at = self._full64(w[0])
            if rec.apply_at - 16 < self.S or rec.apply_at < 1:
                self.stats["late_records"] += 1
                self._err(f"record for ch{rec.ch} written at {at} too late for apply_at {rec.apply_at}")
                return
            self.completions.append(rec.completion())
            if self.model is None:
                self.pending_recs.append(rec)
            else:
                try:
                    self.model.push_record(rec)
                except ValueError as e:
                    self._err(f"VFE record rejected: {e}")
        elif typ == EV_SYM:
            ch, count, bits = (w[0] >> 24) & 15, ((w[0] >> 16) & 15) + 1, w[0] & 0xFFFF
            arr = np.array([(bits >> i) & 1 for i in range(count)], dtype=np.uint8)
            self.stats["vfe_symbols"] += count
            self.sym_words[ch].append(count)
            if self.model is None:
                self.pending_syms.append((ch, arr, at))
            else:
                self.model.push_symbols(ch, arr, at_sample=max(at, self.model.n))
        elif typ == EV_SYM_FLUSH:
            for c in range(16):
                if w[0] & (1 << c):
                    if self.model is not None and c < self.model.n_ch:
                        self.model.flush_symbols(c)
                        self.sym_base[c] = self.model.sym_rd[c]
                    self.sym_words[c] = []

    def _vfe_state(self) -> None:
        while self.completions and self.completions[0] <= self.S:
            self.completions.popleft()
        rq = len(self.completions)
        self.stats["max_rec_queued"] = max(self.stats["max_rec_queued"], rq)
        ufl = 0
        for c in range(16):
            q = 0
            if self.sym_words[c]:
                used = (self.model.sym_rd[c] - self.sym_base[c]) if (self.model is not None and c < self.model.n_ch) else 0
                cum = 0
                for n in self.sym_words[c]:
                    cum += n
                    if cum > used:
                        q += 1
                # drop fully consumed words from the front (keeps the lists short)
                while self.sym_words[c] and self.sym_words[c][0] <= used:
                    used -= self.sym_words[c][0]
                    self.sym_base[c] += self.sym_words[c].pop(0)
            self._symq[c] = q
            if self.model is not None and c < self.model.n_ch and self.model.underflow[c]:
                ufl |= 1 << c
        sticky = VFE_ST_LATE if self.stats["late_records"] else 0
        self.L.host_vfe_set_state(rq, self._symq, sticky, ufl)

    def _generate(self, n: int) -> None:
        if not self.run_flag or self.model is None:
            return
        if self.live and not self.rf_clock:  # no ADC clock: no sample counted, but the sky moves on
            self.model.run(n, chunk=1 << 20)
            return
        extra = self.fx.extra_samples(self) if self.fx is not None else 0
        try:
            nib = self.model.run(n + extra, chunk=1 << 20)
        except ValueError as e:  # a symbol pushed too close to the boundary that needs it
            self.stats["sym_race"] += 1
            self._err(f"VFE: {e}")
            raise
        if self.fx is not None:
            nib = self.fx.samples(self, nib, n)
        self.buf = np.concatenate([self.buf, nib])
        self.S += n
        self.L.host_set_sample(self.S)
        self.L.host_pps_advance(self.S)

    def _capture(self) -> None:
        n = C.c_uint32()
        if not self.L.host_capture_poll(C.byref(n)):
            self.cap_start = None
            return
        if self.cap_start is None:
            self.cap_start = self.S  # the engine stores from the next sample on
        if self.S >= self.cap_start + n.value:
            a = self.cap_start - self.base
            start, packed = self.cap_start, pack_nibbles(self.buf[a:a + n.value])
            if self.fx is not None:
                got = self.fx.capture(self, start, packed)
                if got is None:  # the engine never completes: the firmware keeps waiting
                    return
                start, packed = got
            self.L.host_capture_fill(packed, len(packed), start)
            self.stats["captures"] += 1
            self.cap_start = None

    def _trim(self) -> None:
        keep = self.S
        for st in self.chans.values():
            keep = min(keep, st["pos"])
        if self.cap_start is not None:
            keep = min(keep, self.cap_start)
        cut = keep - self.base
        if cut > (1 << 20):
            self.buf = self.buf[cut:]
            self.base = keep

    # ------------------------------------------------------------------ correlator
    def _corr_cmds(self) -> None:
        L = self.L
        op, ch = self._u8
        while L.host_corr_pop_cmd(C.byref(op), C.byref(ch), self._w8):
            w = list(self._w8)
            if self.fx is not None and not self.fx.command(self, op.value, ch.value, w):
                continue
            self.apply_command(op.value, ch.value, w)

    def apply_command(self, o: int, c: int, w: list) -> None:
        """One strobe the firmware wrote (LOAD / COMMIT / DISABLE / SOFT_RESET / CTRL), executed by the
        correlator model now."""
        if o == CMD_LOAD:
            self.stats["loads"] += 1
            self.load_log.append((c, list(w), self.S))
            start = self._full64(w[7])
            now_w = self.S + self._sub  # the counter at the write (realistic time: sub-ms carry)
            if start < now_w:
                # corr_top.v: the channel starts at the first sample it sees (~ the write), with
                # the phases meant for start_sample -- off by the lateness in code and carrier
                self.stats["load_in_past"] += 1
                self._err(f"ch{c} LOAD with start_sample {start} < now {now_w} "
                          f"({(now_w - start) / MS:.3f} ms late)")
                start = now_w
            cfg = cm.ChannelConfig(carr_fcw=w[1], code_fcw=w[4], code_chip=w[2], code_frac=w[3], carr_phase=w[0],
                                   half_spacing=w[5], dump_epochs=w[6], start_sample=start)
            self.chans[c] = {"model": cm.Channel(cfg), "pos": start}
        elif o == CMD_COMMIT:
            self.stats["commits"] += 1
            self._commit_seen[c] = (w[0], w[1], w[2])
            st = self.chans.get(c)
            if st is not None:
                if w[2] & 1:
                    st["model"].write_carr_fcw(w[0])
                if w[2] & 2:
                    st["model"].write_code_fcw(w[1])
        elif o == CMD_DISABLE:
            self.stats["disables"] += 1
            self.chans.pop(c, None)
        elif o == CMD_SOFT_RESET:
            self.chans.clear()
            self.corr_en = False
        elif o == CMD_CTRL:
            self.corr_en = bool(w[0] & 1)

    def _correlate(self) -> None:
        if not self.corr_en:
            return
        L = self.L
        for c in sorted(self.chans):
            while c in self.chans:
                st = self.chans[c]
                m = st["model"]
                need = m.samples_to_dump()
                if st["pos"] + need > self.S:
                    break
                a = st["pos"] - self.base
                i, q = cm.nibbles_to_iq(self.buf[a:a + need])
                if c in self.blank and st["pos"] >= self.blank[c] * FS:
                    i, q = i[::-1].copy(), q[::-1].copy()
                recs = m.process(i, q, st["pos"])
                st["pos"] += need
                for r in recs:
                    words = r.to_words()
                    out = self.fx.record(self, c, words) if self.fx is not None else None
                    for wl in ((words,) if out is None else out):  # fault: lost / duplicated / altered
                        for k, v in enumerate(wl):
                            self._w16[k] = v
                        L.host_set_sample(r.epoch_sample if r.epoch_sample <= self.S else self.S)
                        L.host_corr_deliver(c, self._w16)
                        self.stats["records"] += 1
                        if L.host_corr_irq() and (self.fx is None or self.fx.record_irq(self, c)):
                            L.gnss_isr_corr()
                            self.stats["isr_corr"] += 1
                        L.host_set_sample(self.S)
                        self._corr_cmds()
                        if self.rec_log is not None:
                            self.rec_log.setdefault(c, []).append((list(self._w16), self._commit_seen.pop(c, None)))
                        if self.tick_log is not None:
                            self._ms_recs.append((c, list(self._w16)))
                    if c not in self.chans or self.chans[c] is not st:
                        break

    # ------------------------------------------------------------------ stepping
    def _after_firmware(self) -> None:
        """Apply what the firmware just wrote (strobes, VFE writes) before any sample moves."""
        self._corr_cmds()
        self._vfe_events()
        self._pop_tx()

    def _millisecond(self) -> None:
        L = self.L
        recs, self._ms_recs = self._ms_recs, []
        self._commit_seen = {}
        ticks = self.fx.on_ms(self) if self.fx is not None else 1  # fault: a missed / late tick
        if L.host_irq_enabled() & 2:
            for _ in range(ticks):
                L.gnss_isr_tick()
        self._vfe_events()
        self._corr_cmds()
        if self.tick_log is not None:
            self.tick_log.append((recs, dict(self._commit_seen)))
        s0 = self.S
        if self.ms_samples == MS:
            self._generate(MS)
        else:  # sample clock against the sys clock (set_sample_clock_ppm)
            self._smp_acc += self.ms_samples
            n = int(self._smp_acc)
            self._smp_acc -= n
            self._generate(n)
        if self.S == s0:  # no stream: hal_ticks() (the 48 MHz sys clock) runs on without samples
            L.host_ticks_advance(48_000)
        self._capture()
        self._correlate()
        self._vfe_state()
        self._trim()
        self._pop_tx()
        self.ms += 1
        self.stats["ms"] += 1

    def _on_cost(self, us: int) -> None:
        """hal_cost_hint callback (realistic time): the main loop just spent `us` of target CPU time.
        Stretched by the interrupt load (the interrupts take their share of every millisecond first),
        the stream advances by that many milliseconds NOW -- with the tick interrupt, the VFE and the
        correlator running -- before the firmware's main loop continues."""
        if self.fx is not None:
            us = self.fx.cost(self, us)  # fault: a slower CPU than declared
        load = min(0.95, self.isr_load_base + self.isr_load_per_ch * len(self.chans))
        cpu_ms = us / 1000.0
        wall_ms = cpu_ms / (1.0 - load) if load > 0.0 else cpu_ms
        self.stats["cost_us"] += us
        if us:
            self._load_sum += load
            self._load_n += 1
            self.stats["isr_load_mean"] = self._load_sum / self._load_n
            self.stats["isr_load_max"] = max(self.stats["isr_load_max"], load)
            self.stats["stretched_ms"] += wall_ms - cpu_ms
        self._cost_frac += wall_ms
        n_ms = int(self._cost_frac)
        self._cost_frac -= n_ms
        if n_ms:
            self._after_firmware()  # what the main loop wrote so far takes effect first
            for _ in range(n_ms):
                self._millisecond()
            self._pass_ms += n_ms
        # the CPU is this far into the current millisecond: the counter the firmware reads shows it
        self._sub = int(self._cost_frac * MS)
        self.L.host_set_sub(self._sub)

    def step(self) -> None:
        """One main-loop pass, then the stream time it costs (at least 1 ms per pass)."""
        L = self.L
        self._pass_ms = 0
        if self.fx is None or self.fx.on_poll(self):  # fault: the main loop stalled this millisecond
            L.gnss_poll()
            self.stats["polls"] += 1
            self._after_firmware()
            self.stats["cost_us"] += L.host_take_cost_us()  # fast-CPU mode: declared, not charged
        if not self.realistic_time or self._pass_ms == 0:
            self._millisecond()

    def run_until(self, seconds: float, max_ms: int | None = None, on_step=None) -> None:
        """Run until the stream reaches `seconds` (or max_ms of harness time pass)."""
        target = int(round(seconds * FS))
        start_ms = self.ms
        while self.S < target:
            self.step()
            if on_step is not None:
                on_step(self)
            if max_ms is not None and self.ms - start_ms >= max_ms:
                break

    def run_ms(self, n_ms: int) -> None:
        end = self.ms + n_ms
        while self.ms < end:
            self.step()

    def pps_edges(self) -> list[dict]:
        """The PPS core model's edge log: sample (hub count = stream sample while no sample was lost before
        the hub), out (the pin made it), period (from the core's own re-arm), fw_valid / fw_unc_ns (the
        firmware's clock filter then), spurious (OUTPUT_EN switched on mid-pulse)."""
        out = []
        smp, fl, unc = C.c_uint64(), C.c_uint32(), C.c_uint32()
        n = self.L.host_pps_n_edges()
        for i in range(n):
            if not self.L.host_pps_edge(i, C.byref(smp), C.byref(fl), C.byref(unc)):
                continue
            f = fl.value
            out.append({"sample": smp.value, "out": bool(f & PPS_EV_OUT), "period": bool(f & PPS_EV_PERIOD),
                        "fw_valid": bool(f & PPS_EV_FW_VALID), "spurious": bool(f & PPS_EV_SPURIOUS),
                        "invert": bool(f & PPS_EV_INVERT), "fw_unc_ns": unc.value})
        return out

    def pps_state(self) -> dict:
        """The PPS core model's registers and counters (hal_host.c host_pps_get)."""
        o = (C.c_uint32 * 16)()
        self.L.host_pps_get(o)
        return dict(zip(PPS_FIELDS, list(o)))

    def timing_state(self) -> dict:
        """The firmware's clock filter (timing.h tm, hal_host.c host_timing_get)."""
        o = (C.c_double * 20)()
        self.L.host_timing_get(o)
        return dict(zip(TIMING_FIELDS, list(o)))

    def led_log(self) -> list[tuple[int, int, int]]:
        """The status-LED writes (hal_leds) still in the host HAL's ring, oldest first:
        (tick ms = gnss.ms, stream sample index, ledctl_control value: glonass.status_led.single_seen)."""
        L, v, ms, smp = self.L, C.c_uint32(), C.c_uint32(), C.c_uint64()
        n = L.host_led_count()
        out = []
        for i in range(max(0, n - 4096), n):
            if L.host_led_get(i, C.byref(v), C.byref(ms), C.byref(smp)):
                out.append((ms.value, smp.value, v.value))
        return out

    def send(self, data: bytes, fifo: int = 0) -> None:
        """Bytes into the UART RX FIFO (the UART interrupt runs at once).  fifo > 0: a FIFO of that
        depth (host_uart_rx_depth), the interrupt draining it after every `fifo` bytes -- unless a fault
        holds the interrupt off (faults.UartRxHeld sets the depth): the bytes beyond it are lost."""
        if self.fx is not None:
            data = self.fx.uart_rx(self, bytes(data))
        held = self.fx is not None and self.fx.uart_rx_held(self)
        step = fifo if fifo > 0 and not held else max(1, len(data))
        if fifo > 0:
            self.L.host_uart_rx_depth(fifo)
        for i in range(0, len(data), step):
            part = bytes(data[i:i + step])
            buf = C.create_string_buffer(part, len(part))
            self.L.host_uart_rx_push(buf, len(part))
            if self.L.host_irq_enabled() & 4 and not held:
                self.L.gnss_isr_uart()


# ---------------------------------------------------------------------- UART stream helpers
def crc16(data: bytes, crc: int = 0xFFFF) -> int:
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def frame(ftype: int, payload: bytes = b"") -> bytes:
    body = bytes([ftype]) + struct.pack("<H", len(payload)) + payload
    return b"\xa5\x5a" + body + struct.pack("<H", crc16(body))


def split_uart(stream: bytes) -> tuple[list[str], list[tuple[int, bytes]]]:
    """NMEA text lines and binary frames (type, payload) from the TX byte stream.  A frame is only
    accepted with a good CRC; NMEA is 7-bit text, so 0xA5 never occurs inside a sentence."""
    lines, frames = [], []
    text = bytearray()
    i, n = 0, len(stream)
    while i < n:
        if stream[i] == 0xA5 and i + 1 < n and stream[i + 1] == 0x5A and i + 5 <= n:
            ln = stream[i + 3] | (stream[i + 4] << 8)
            end = i + 5 + ln + 2
            if end <= n:
                body = bytes(stream[i + 2:i + 5 + ln])
                crc = stream[end - 2] | (stream[end - 1] << 8)
                if crc == crc16(body):
                    frames.append((body[0], body[3:]))
                    i = end
                    continue
        text.append(stream[i])
        i += 1
    for ln in bytes(text).decode("ascii", errors="replace").split("\r\n"):
        if ln:
            lines.append(ln)
    return lines, frames


__all__ = ["HostHarness", "HarnessError", "build_dll", "load_dll", "frame", "split_uart", "crc16", "FS", "MS"]
