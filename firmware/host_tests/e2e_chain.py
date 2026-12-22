"""The receiver's C modules chained end to end on the host: a model of the firmware's main loop.

This is the glue that tests/test_e2e_c_chain.py drives.  Every signal-processing step is
the C code that runs on the VexRiscv, compiled for the host and called through ctypes; the
only Python in the loop is (a) the bit-exact integer correlator model standing in for the RTL
(glonass.correlator_model.Channel), (b) the buffering of the sample stream and (c) the
bookkeeping that the firmware's channel manager does in C (a few dozen lines: which string
anchors which channel, which dumps fall in the fit window).

    snapshot (packed nibbles)  -> firmware/lib/acq      acq_decimate / acq_search
    per record (16 words)      -> firmware/lib/track    trk_channel_start / _service
    complete strings           -> firmware/lib/nav      nav_decode_tx_bits / nav_decoder_push /
                                                        glo_eph_from_raw
    per record                 -> firmware/lib/meas     meas_fit_push
    at the fix epoch           -> firmware/lib/meas     meas_fit_solve
                               -> firmware/lib/nav      pvt_rx_time_init / pvt_solve /
                                                        nav_report_fix / nmea_epoch

Outputs are kept in plain Python containers so the test can compare them with the Python
reference chain (glonass.acquire / track / observables / pvt) and with the scenario truth.
"""

from __future__ import annotations

import ctypes as C
import math
import os
import subprocess
import sys
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

HOST = Path(__file__).resolve().parent
REPO = HOST.parents[1]
sys.path.insert(0, str(HOST))
sys.path.insert(0, str(REPO))
from glonass import devpaths  # noqa: E402  (build root + toolchain locations, env-overridable)

import fwnav as F  # noqa: E402  (firmware/lib/nav bindings; builds fwnav.dll on first use)
from glonass import correlator_model as cm  # noqa: E402
from glonass.capture_format import pack_nibbles  # noqa: E402
from glonass.constants import CODE_CHIPS  # noqa: E402

BUILD = Path(os.environ.get("GLONASS_HOST_TESTS_BUILD") or devpaths.build("host_tests")) / "e2e"
MINGW_BIN = devpaths.mingw_gcc_bin()
MINGW_GCC = MINGW_BIN / "x86_64-w64-mingw32-gcc.exe"
ACQ_SRC = REPO / "firmware" / "lib" / "acq"
MEAS_SRC = REPO / "firmware" / "lib" / "meas"
FS_INT = 19_200_000
FS = 19.2e6
LSB_HZ = FS / 2.0**32
SAMPLES_PER_MS = 19200
STRING_BITS = 85
STRING_SYMBOLS = 200
NOMINAL_FLIGHT_S = 0.07


def _build_dll(name: str, srcs: list[Path], hdr_dirs: list[Path], extra: list[str] = ()) -> Path:
    BUILD.mkdir(parents=True, exist_ok=True)
    dll = BUILD / name
    deps = list(srcs) + [h for d in hdr_dirs for h in d.glob("*.h")]
    if dll.exists() and dll.stat().st_mtime >= max(d.stat().st_mtime for d in deps):
        return dll
    if not MINGW_GCC.exists():
        raise FileNotFoundError(MINGW_GCC)
    cmd = [str(MINGW_GCC), "-std=c99", "-O2", "-Wall", "-Wextra", "-pedantic", "-Werror", "-shared",
           "-static-libgcc", "-Wl,--export-all-symbols", *extra, "-o", str(dll), *[str(s) for s in srcs]]
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode != 0:
        raise RuntimeError("build failed:\n" + " ".join(cmd) + "\n" + r.stdout + r.stderr)
    return dll


def _load(dll: Path) -> C.CDLL:
    if hasattr(os, "add_dll_directory"):
        os.add_dll_directory(str(MINGW_BIN))
    return C.CDLL(str(dll))


# ---------------------------------------------------------------------------------------------
# firmware/lib/acq
# ---------------------------------------------------------------------------------------------
ACQ_N = 1024
ACQ_MAX_BLOCKS = 15
ACQ_MAX_BINS = 64
ACQ_THRESHOLD_Q8 = 640


class AcqBlock(C.Structure):
    _fields_ = [("re", C.c_int8 * ACQ_N), ("im", C.c_int8 * ACQ_N), ("b_start", C.c_uint16), ("t_offset", C.c_int64)]


class AcqBin(C.Structure):
    _fields_ = [("fd_hz", C.c_int32), ("peak", C.c_uint32), ("pm", C.c_uint32), ("pp", C.c_uint32),
                ("second", C.c_uint32), ("sum_out", C.c_uint64), ("idx", C.c_uint16)]


class AcqWork(C.Structure):
    _fields_ = [("re", C.c_int16 * ACQ_N), ("im", C.c_int16 * ACQ_N), ("pw", C.c_uint32 * ACQ_N),
                ("bins", AcqBin * ACQ_MAX_BINS)]


class AcqResult(C.Structure):
    _fields_ = [("k", C.c_int8), ("detected", C.c_uint8), ("detected_ptm", C.c_uint8), ("n_blocks", C.c_uint8),
                ("n_bins", C.c_uint16), ("peak_idx", C.c_uint16), ("metric_q8", C.c_int32), ("ptm_q8", C.c_int32),
                ("doppler_hz", C.c_int32), ("doppler_fine_hz", C.c_int32), ("code_phase_q16", C.c_uint32),
                ("code_phase_fine_q16", C.c_uint32), ("cn0_x10", C.c_int32), ("input_power", C.c_uint32),
                ("ref_sample", C.c_uint64)]

    @property
    def code_phase_chips(self) -> float:
        return self.code_phase_fine_q16 / 65536.0


class AcqLib:
    """ctypes view of firmware/lib/acq built for the host (N = 1024)."""

    def __init__(self):
        dll = _build_dll("acq_e2e.dll", [ACQ_SRC / "acq.c", ACQ_SRC / "acq_fft.c"], [ACQ_SRC], ["-DACQ_LOG2N=10"])
        L = _load(dll)
        L.acq_decimate.restype = C.c_int
        L.acq_decimate.argtypes = [C.POINTER(C.c_uint8), C.c_uint32, C.c_uint64, C.c_int, C.POINTER(AcqBlock),
                                   C.c_int, C.c_int, C.POINTER(C.c_uint64)]
        L.acq_search.restype = C.c_int
        L.acq_search.argtypes = [C.POINTER(AcqBlock), C.c_int, C.c_uint64, C.c_int, C.c_int32, C.c_int32,
                                 C.c_int32, C.c_int32, C.POINTER(AcqWork), C.POINTER(AcqResult)]
        self.L = L
        self.work = AcqWork()

    def search_channel(self, snapshots: list[tuple[np.ndarray, int, int]], k: int, blocks_per_snapshot: int,
                       fd_min: int, fd_max: int, step: int) -> AcqResult:
        """snapshots: (packed bytes, n_samples, absolute start sample) of each capture; the blocks
        of all snapshots land on one absolute millisecond grid (acq_decimate appends, the
        code-Doppler shift between snapshots is applied inside acq_search)."""
        blocks = (AcqBlock * ACQ_MAX_BLOCKS)()
        ref = C.c_uint64(0)
        n = 0
        for packed, n_samples, start_sample in snapshots:
            n = self.L.acq_decimate(packed.ctypes.data_as(C.POINTER(C.c_uint8)), n_samples, start_sample, k, blocks, n,
                                    n + blocks_per_snapshot, C.byref(ref))
        assert n == blocks_per_snapshot * len(snapshots), n
        r = AcqResult()
        rc = self.L.acq_search(blocks, n, ref.value, k, fd_min, fd_max, step, ACQ_THRESHOLD_Q8, C.byref(self.work),
                               C.byref(r))
        assert rc == 0
        return r


CAPTURE_SAMPLES = 65536  # the SoC's 32 KiB BRAM capture buffer: 3.41 ms = 3 whole blocks


def acquire_all(acq: AcqLib, nibbles: np.ndarray, snap_starts: list[int], snap_samples: int = CAPTURE_SAMPLES,
                fd_range: tuple[int, int] = (-6000, 6000), step: int = 500, channels=range(-7, 7)) -> dict[int, AcqResult]:
    """The firmware's cold search: one capture-buffer snapshot per entry of snap_starts (3 blocks
    each), accumulated noncoherently on the absolute grid, every FDMA channel, Doppler +/- range.
    Four snapshots = 12 blocks is the weak-signal mode of ACQUISITION_DESIGN.md (38 dB-Hz)."""
    snaps = []
    for s in snap_starts:
        nib = nibbles[s:s + snap_samples]
        assert nib.size == snap_samples
        snaps.append((np.frombuffer(pack_nibbles(nib), dtype=np.uint8).copy(), nib.size, s))
    per = (snap_samples - 64) // SAMPLES_PER_MS
    return {k: acq.search_channel(snaps, k, per, fd_range[0], fd_range[1], step) for k in channels}


# ---------------------------------------------------------------------------------------------
# firmware/lib/meas (measurement formation)
# ---------------------------------------------------------------------------------------------
class MeasFit(C.Structure):
    _fields_ = [("have_ref", C.c_uint8), ("j0", C.c_uint32), ("n0", C.c_uint32), ("j_last", C.c_uint32),
                ("n_last", C.c_uint32), ("y_last", C.c_int64), ("n", C.c_uint32), ("sx", C.c_int64),
                ("sxx", C.c_int64), ("sy", C.c_int64), ("sxy", C.c_int64), ("syy", C.c_int64)]


class MeasResult(C.Structure):
    _fields_ = [("t_sv_s", C.c_double), ("rms_m", C.c_double), ("slope_chip_per_ms", C.c_double), ("n_used", C.c_uint32)]


class MeasLib:
    def __init__(self):
        dll = _build_dll("meas_e2e.dll", [MEAS_SRC / "meas_fit.c"], [MEAS_SRC])
        L = _load(dll)
        L.meas_fit_reset.argtypes = [C.POINTER(MeasFit)]
        L.meas_fit_push.argtypes = [C.POINTER(MeasFit), C.c_uint32, C.c_uint32, C.c_uint32]
        L.meas_fit_solve.restype = C.c_int
        L.meas_fit_solve.argtypes = [C.POINTER(MeasFit), C.c_uint32, C.c_uint32, C.c_double, C.c_double,
                                     C.POINTER(MeasResult)]
        L.meas_anchor_from_coarse.restype = C.c_double
        L.meas_anchor_from_coarse.argtypes = [C.c_int, C.c_double]
        L.meas_anchor_from_tk.restype = C.c_double
        L.meas_anchor_from_tk.argtypes = [C.c_uint32, C.c_uint32, C.c_uint32]
        self.L = L

    def fit(self, dumps, n_meas: int, anchor_j: int, anchor_t_s: float) -> MeasResult:
        """dumps: iterable of (j, epoch_sample, code_frac)."""
        f = MeasFit()
        self.L.meas_fit_reset(f)
        for j, ep, frac in dumps:
            self.L.meas_fit_push(f, j & 0xFFFFFFFF, ep & 0xFFFFFFFF, frac & 0xFFFFFFFF)
        out = MeasResult()
        assert self.L.meas_fit_solve(f, n_meas & 0xFFFFFFFF, anchor_j & 0xFFFFFFFF, anchor_t_s, FS, out) == 0
        return out


# ---------------------------------------------------------------------------------------------
# channel bookkeeping (what the firmware's channel manager keeps per correlator channel)
# ---------------------------------------------------------------------------------------------
@dataclass
class DecodedString:
    m: int
    symbol_index: int  # stream index of the first data symbol
    start_sample: int  # code epoch of that symbol (n_a)
    dump_j: int  # dump index whose EPOCH_SAMPLE == start_sample
    ns: F.NavString
    new_eph: bool


@dataclass
class ChannelState:
    ch: int
    k: int
    acq: AcqResult
    model: cm.Channel
    pos: int  # next sample the correlator model consumes
    j: int = -1  # running dump index (seq-tracked)
    last_seq: int | None = None
    lost: bool = False
    # per-dump log (the firmware keeps only the fit accumulators and the anchor)
    seq: list = field(default_factory=list)
    epoch_sample: list = field(default_factory=list)
    code_frac: list = field(default_factory=list)
    code_fcw: list = field(default_factory=list)
    carr_fcw: list = field(default_factory=list)
    doppler_hz: list = field(default_factory=list)
    cn0: list = field(default_factory=list)
    locked: list = field(default_factory=list)
    state: list = field(default_factory=list)
    n_samples: list = field(default_factory=list)
    prompt: list = field(default_factory=list)
    # nav
    symbols: dict = field(default_factory=dict)  # index -> (start_sample, end_sample)
    marks: list = field(default_factory=list)
    strings: list = field(default_factory=list)  # DecodedString, reception order
    n_erased: int = 0
    n_partial: int = 0
    decoder: F.NavDecoder = field(default_factory=F.NavDecoder)
    eph: F.GloEph | None = None
    eph_ready_sample: int | None = None
    tk_ref: tuple[int, int] | None = None  # (symbol_index of a string 1, tk_s)
    anchor: tuple[int, float, bool] | None = None  # (dump_j, T_a, absolute)

    def epoch_index(self, sample: int) -> int | None:
        ep = self.epoch_sample
        i = int(np.searchsorted(ep, sample))
        return i if i < len(ep) and ep[i] == sample else None


def _string_bits(s: dict) -> np.ndarray | None:
    """trk_string_t -> 85 transmission-order bits (None unless every pair was observed)."""
    bits = s["bits"]
    if s["n_bits"] != STRING_BITS or np.any(bits < 0):
        return None
    return bits.astype(np.uint8)


class CChain:
    """All correlator channels of one receiver run, driven record by record.

    `trk` is a CTracker (tests/test_fw_track.py) wrapping firmware/lib/track's DLL; the
    HAL path is the same one the firmware uses (records in, commits out)."""

    def __init__(self, trk, acq_lib: AcqLib, meas_lib: MeasLib, coarse_clock=None, log=print):
        self.trk = trk
        self.acq_lib = acq_lib
        self.meas = meas_lib
        self.L = F.lib()
        self.coarse_clock = coarse_clock  # sample -> coarse GLONASS time (RTC); None = none
        self.log = log
        self.channels: dict[int, ChannelState] = {}
        self.almanac = F.NavAlmanac()

    # ---- acquisition + hand-off -------------------------------------------------------------
    def acquire(self, nibbles: np.ndarray, snap_starts: list[int], **kw) -> dict[int, AcqResult]:
        res = acquire_all(self.acq_lib, nibbles, snap_starts, **kw)
        for k, r in sorted(res.items()):
            self.log(f"   {'ACQ ' if r.detected_ptm else '  . '}k={k:+d} ptm={r.ptm_q8 / 256:5.2f} "
                     f"metric={r.metric_q8 / 256:5.2f} fd={r.doppler_fine_hz:+6d} Hz phase={r.code_phase_chips:7.2f} "
                     f"chip C/N0={r.cn0_x10 / 10:5.1f}")
        return res

    def start_channel(self, ch: int, r: AcqResult, start_sample: int) -> ChannelState:
        """LOAD a correlator channel from an acquisition result: the phase refers to the
        acquisition's ref_sample; the tracker advances it to start_sample (hardware cannot
        rewind), exactly as trk_channel_start does on the target."""
        self.trk.start(ch, r.k, float(r.doppler_fine_hz), r.code_phase_fine_q16 / 65536.0,
                       ref_sample=int(r.ref_sample), start_sample=start_sample)
        ld = self.trk.load_words(ch)
        cfg = cm.ChannelConfig(carr_fcw=ld["carr_fcw"], code_fcw=ld["code_fcw"], code_chip=ld["code_chip"],
                               code_frac=ld["code_frac"], carr_phase=ld["carr_phase"], half_spacing=ld["half_spacing"],
                               dump_epochs=ld["dump_epochs"], start_sample=ld["start_sample"])
        st = ChannelState(ch=ch, k=r.k, acq=r, model=cm.Channel(cfg), pos=start_sample)
        self.L.nav_decoder_init(st.decoder, self.almanac)
        self.channels[ch] = st
        return st

    # ---- the per-record service (what the 1 kHz loop does) ------------------------------------
    def feed(self, buf: np.ndarray, base: int, end: int) -> int:
        """Run every channel as far as the buffered samples buf[i] = sample base + i allow
        (up to absolute sample `end`).  Returns the number of records processed."""
        n = 0
        for st in self.channels.values():
            if st.lost:
                continue
            while True:
                need = st.model.samples_to_dump()
                if st.pos + need > end:
                    break
                i, q = cm.nibbles_to_iq(buf[st.pos - base:st.pos - base + need])
                recs = st.model.process(i, q, st.pos)
                st.pos += need
                assert len(recs) == 1
                self._record(st, recs[0])
                n += 1
                if st.lost:
                    break
        self._drain_nav()
        return n

    def _record(self, st: ChannelState, rec) -> None:
        trk = self.trk
        words = rec.to_words()
        trk.push_record(st.ch, words)
        assert trk.service() == 1
        s = trk.state(st.ch)
        cmd = trk.pop_commit(st.ch)
        st.j += 1 if st.last_seq is None else (rec.seq - st.last_seq) & 0xFFFF
        st.last_seq = rec.seq
        if cmd is None:
            assert s["state_name"] == "LOST"
            st.lost = True
            self.log(f"   ch{st.ch} k={st.k:+d} LOST at sample {rec.epoch_sample}")
            return
        st.model.write_carr_fcw(cmd[0])
        st.model.write_code_fcw(cmd[1])
        st.seq.append(rec.seq)
        st.epoch_sample.append(rec.epoch_sample)
        st.code_frac.append(rec.code_frac)
        st.code_fcw.append(rec.code_fcw)
        st.carr_fcw.append(rec.carr_fcw)
        st.n_samples.append(rec.n_samples)
        st.prompt.append(complex(rec.pi, rec.pq))
        st.doppler_hz.append(s["doppler_hz"])
        st.cn0.append(s["cn0_dbhz"])
        st.locked.append(bool(s["locked"]))
        st.state.append(s["state"])

    def _drain_nav(self) -> None:
        """Symbols, marks and strings queued by the tracker since the last drain (the firmware
        gets them as HAL callbacks in the record's epoch)."""
        for st in self.channels.values():
            for sym in self.trk.symbols(st.ch):
                st.symbols[sym["index"]] = (sym["start"], sym["end"])
            st.marks.extend(self.trk.marks(st.ch))
            for s in self.trk.strings(st.ch):
                self._string(st, s)

    def _string(self, st: ChannelState, s: dict) -> None:
        bits = _string_bits(s)
        if bits is None:
            st.n_partial += 1
            return
        first = s["tm_symbol"] + 1 if s["follows_mark"] else s["tm_symbol"] - (STRING_SYMBOLS - 1)
        sym = st.symbols.get(first)
        if sym is None:  # a partial-history string before sync: not anchorable
            st.n_partial += 1
            return
        ns = F.NavString()
        arr = (C.c_uint8 * STRING_BITS)(*[int(b) for b in bits])
        self.L.nav_decode_tx_bits(arr, 0, ns)
        if not ns.valid:
            st.n_erased += 1
            self.L.nav_decoder_push(st.decoder, ns)  # breaks frame continuity, as it should
            return
        new = bool(self.L.nav_decoder_push(st.decoder, ns))
        j_a = st.epoch_index(sym[0])
        assert j_a is not None, "string start is not a code epoch of this channel"
        d = DecodedString(m=int(ns.m), symbol_index=first, start_sample=sym[0], dump_j=j_a, ns=ns, new_eph=new)
        st.strings.append(d)
        if ns.m == 1:
            st.tk_ref = (first, int(ns.tk_s))
        if new:
            g = F.GloEph()
            self.L.glo_eph_from_raw(C.byref(st.decoder.eph), st.k, g)
            st.eph = g
            if st.eph_ready_sample is None:
                st.eph_ready_sample = sym[0] + int(2.0 * FS)  # in hand once its own time mark has passed
        # anchor on this (latest) string
        if st.tk_ref is not None:
            t_a = self.meas.L.meas_anchor_from_tk(st.tk_ref[1], st.tk_ref[0] & 0xFFFFFFFF, first & 0xFFFFFFFF)
            st.anchor = (j_a, t_a, True)
        elif self.coarse_clock is not None:
            coarse = float(self.coarse_clock(sym[0])) - NOMINAL_FLIGHT_S
            st.anchor = (j_a, self.meas.L.meas_anchor_from_coarse(int(ns.m), coarse), False)
        else:
            st.anchor = None

    # ---- the fix epoch (the 1 Hz slow path) -----------------------------------------------------
    def epoch_sample(self) -> int:
        return int(min(st.epoch_sample[-1] for st in self.channels.values() if st.epoch_sample))

    def measurements(self, n_meas: int, window_s: float = 1.0) -> dict[int, dict]:
        """Per anchored channel: t_sv(N) from the C fit over the dumps in (N - window, N]."""
        out = {}
        for st in self.channels.values():
            if st.anchor is None or not st.epoch_sample or st.epoch_sample[0] > n_meas or st.epoch_sample[-1] < n_meas:
                continue
            ep = np.asarray(st.epoch_sample, dtype=np.int64)
            j_hi = int(np.searchsorted(ep, n_meas, side="right"))  # dumps with ep <= n_meas
            j_lo = int(np.searchsorted(ep, n_meas - window_s * FS, side="right"))
            dumps = [(st.j - (len(ep) - 1) + i, int(ep[i]), st.code_frac[i]) for i in range(j_lo, j_hi)]
            # (j is the running dump index of the *last* record; the log has no gaps unless a
            #  record was dropped, which the seq bookkeeping in _record would have counted)
            assert st.j == len(ep) - 1, "records were dropped: fit indices would need the seq gaps"
            anchor_j, t_a, absolute = st.anchor
            fit = self.meas.fit(dumps, n_meas, anchor_j, t_a)
            # single-dump path through the snapshot formula, for the record just before n_meas
            i = j_hi - 1
            snap = F.PvtSnapshot()
            snap.epoch_sample = int(ep[i]) & 0xFFFFFFFF
            snap.code_frac = st.code_frac[i]
            snap.code_fcw = st.code_fcw[min(i + 1, len(ep) - 1)]  # word in effect after g
            snap.ms_count = (i - anchor_j) & 0xFFFFFFFF
            assert abs(t_a - round(t_a)) < 1e-9  # a string starts on an even satellite second
            snap.string_start_s = int(round(t_a)) % 86400
            snap.slot = st.eph.slot if st.eph is not None else 0
            snap.k = st.k
            snap.has_doppler = 1
            snap.carr_fcw = C.c_int32(st.carr_fcw[i] & 0xFFFFFFFF).value
            snap.cn0_dbhz = float(np.nanmean(st.cn0[j_lo:j_hi]))
            single = self.L.pvt_transmit_time_s(snap, n_meas & 0xFFFFFFFF)
            out[st.ch] = {
                "k": st.k, "slot": snap.slot, "t_sv_s": fit.t_sv_s, "fit_rms_m": fit.rms_m, "n_dumps": fit.n_used,
                "slope_chip_per_ms": fit.slope_chip_per_ms, "single_t_sv_s": single, "absolute": absolute,
                "doppler_hz": float(np.mean(st.doppler_hz[j_lo:j_hi])), "cn0_dbhz": snap.cn0_dbhz,
                "doppler_from_fcw_hz": self.L.pvt_doppler_from_fcw(snap.carr_fcw, st.k, FS),
            }
        return out

    def solve(self, n_meas: int, meas: dict[int, dict], stored_ephemerides: dict[int, F.GloEph] | None = None,
              day: int | None = None, cfg: F.PvtConfig | None = None) -> dict:
        """pvt_rx_time_init -> pvt_solve -> nav_report_fix -> nmea_epoch."""
        L = self.L
        obs, ephs, view = [], [], []
        for ch, m in sorted(meas.items()):
            st = self.channels[ch]
            eph = st.eph
            if eph is None and stored_ephemerides is not None:
                eph = next((e for e in stored_ephemerides.values() if e.has_freq and e.freq_num == st.k), None)
            if eph is None:
                continue
            m["slot"] = eph.slot
            o = F.PvtObs()
            o.slot = eph.slot
            o.has_k, o.k = 1, st.k
            o.has_transmit_time, o.transmit_time_s = 1, m["t_sv_s"]
            o.has_cn0, o.cn0_dbhz = 1, m["cn0_dbhz"]
            o.has_doppler, o.doppler_hz = 1, m["doppler_hz"]
            obs.append(o)
            ephs.append(eph)
            view.append(F.ReportSat(eph.slot, 1, m["cn0_dbhz"]))
        clk = F.PvtRxClock()
        tsv = (C.c_double * len(obs))(*[o.transmit_time_s for o in obs])
        L.pvt_rx_time_init(clk, tsv, len(obs), n_meas & 0xFFFFFFFF, FS)
        t_rx = L.pvt_rx_time_s(clk, n_meas & 0xFFFFFFFF)
        if day is None:
            days = {e.day for e in ephs if e.day != F.GLO_DAY_UNKNOWN}
            day = days.pop() if len(days) == 1 else F.GLO_DAY_UNKNOWN
        if cfg is None:
            cfg = F.PvtConfig()
            L.pvt_config_default(cfg)
        sol = F.solve(obs, ephs, t_rx, day, cfg)
        # NMEA: rx_day rule from nav_report.h; tau_c from string 5 when decoded
        rx_day = day
        if rx_day != F.GLO_DAY_UNKNOWN and ephs and sol.time_s < ephs[0].tb_s - 43200:
            rx_day += 1
        tau_c = next((e.tau_c for e in ephs if e.has_tau_c), 0.0)
        fix = F.NmeaFix()
        varr = (F.ReportSat * len(view))(*view)
        L.nav_report_fix(sol, rx_day, tau_c, varr, len(view), fix)
        buf = C.create_string_buffer(4096)
        n = L.nmea_epoch(fix, buf, 4096)
        assert n > 0
        return {"obs": obs, "ephs": ephs, "sol": sol, "fix": fix, "nmea": buf.raw[:n].decode("ascii"),
                "t_rx_s": t_rx, "day": day, "rx_day": rx_day, "tau_c": tau_c, "clk": clk}


def eph_tuple(e) -> tuple:
    """Comparable content of a glo_eph_t / glonass.ephemeris.Ephemeris."""
    if isinstance(e, F.GloEph):
        return (e.slot, e.tb_s, tuple(e.pos), tuple(e.vel), tuple(e.acc), e.tau_n, e.gamma_n, e.health, e.ln,
                e.day, e.delta_tau_n)
    return (e.slot, e.tb_s, tuple(e.pos_m), tuple(e.vel_mps), tuple(e.acc_mps2), e.tau_n_s, e.gamma_n, e.health,
            e.ln, F.day_from_date(e.date), e.delta_tau_n_s)


def wrap_day(dt: float) -> float:
    return (dt + 43200.0) % 86400.0 - 43200.0


def enu(lat_rad: float, lon_rad: float, d) -> np.ndarray:
    sl, cl, sp, cp = math.sin(lon_rad), math.cos(lon_rad), math.sin(lat_rad), math.cos(lat_rad)
    m = np.array([[-sl, cl, 0.0], [-sp * cl, -sp * sl, cp], [cp * cl, cp * sl, sp]])
    return m @ np.asarray(d, dtype=np.float64)


__all__ = ["AcqLib", "MeasLib", "CChain", "ChannelState", "acquire_all", "eph_tuple", "wrap_day", "enu",
           "CODE_CHIPS", "FS", "FS_INT"]
