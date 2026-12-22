"""Host tests for the C tracking module firmware/lib/track against glonass/track.py.

The module is built into a DLL (firmware/host_tests/track_build.py, mingw gcc) and driven through
ctypes.  Signals come from glonass.sim_capture.synth_capture (2-bit FW-7 nibbles, seeded); the
correlator is the bit-exact integer model glonass.correlator_model.Channel, driven exactly as the
FPGA will drive it (records out, shadow NCO words in, committed at the next dump).  The C
tracker's converged Doppler, code phase, C/N0, symbols and bits are compared with the Python
reference tracker on the same capture and with the simulator truth.

Run:  "<venv>/python" -m pytest -q -o addopts="" tests/test_fw_track.py
The 4-satellite capture (3 s) is cached under <build-root>/host_tests/captures.
"""

from __future__ import annotations

import ctypes
import hashlib
import math
import os
import sys
from pathlib import Path

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "firmware" / "host_tests"))

import track_build as fwbuild  # noqa: E402
import rv32sim  # noqa: E402
from glonass import correlator_model as cm  # noqa: E402
from glonass.constants import CODE_CHIPS, CODE_RATE_HZ, L1_BASE_HZ, STRING_DATA_BITS, channel_frequency  # noqa: E402
from glonass.sim_capture import SimSatellite, synth_capture  # noqa: E402
from glonass.simulate import nav_symbols  # noqa: E402
from glonass.track import ChannelInit, ChannelTracker, NibbleSource, TrackConfig  # noqa: E402

FS = 19.2e6
FS_INT = 19_200_000
F_CENTER = 1_602_000_000
Q29 = float(1 << 29)
LSB_HZ = FS / 2.0 ** 32  # carrier / code NCO LSB in Hz
STATE = ["IDLE", "HANDOFF", "PULLIN", "PROBE", "TRACKING", "LOST"]
CAPTURE_DIR = fwbuild.BUILD / "captures"


# --------------------------------------------------------------------------
# DLL wrapper
# --------------------------------------------------------------------------
def load_lib():
    """Build (if stale) and load the DLL with ctypes prototypes for every export."""
    dll = fwbuild.build_dll()
    os.add_dll_directory(str(fwbuild.MINGW_BIN))
    L = ctypes.CDLL(str(dll))
    u32, i32, i64, u64, vp, cp = (ctypes.c_uint32, ctypes.c_int32, ctypes.c_int64, ctypes.c_uint64,
                                  ctypes.c_void_p, ctypes.c_char_p)
    P_u32, P_i32 = ctypes.POINTER(u32), ctypes.POINTER(i32)
    sig = {
        "th_create": (vp, [u32, u32]), "th_destroy": (None, [vp]),
        "th_set_cfg": (i32, [vp, cp, ctypes.c_double]), "th_init": (i32, [vp]),
        "th_start": (i32, [vp, i32, i32, i32, u32, u32, u32, u32, u32]),
        "th_stop": (None, [vp, i32]), "th_get_load": (i32, [vp, i32, P_u32]),
        "th_disable_count": (i32, [vp, i32]), "th_push_record": (i32, [vp, i32, P_u32]),
        "th_service": (i32, [vp]), "th_process": (i32, [vp, i32, P_u32]),
        "th_pop_commit": (i32, [vp, i32, P_u32]), "th_lost_mask": (u32, [vp]),
        "th_get_state": (i32, [vp, i32, P_i32]), "th_pop_symbol": (i32, [vp, i32, P_i32]),
        "th_pop_string": (i32, [vp, i32, P_u32]), "th_pop_state_change": (i32, [vp, i32, P_i32]),
        "th_pop_mark": (i32, [vp, i32, P_i32]),
        "th_nav_push": (None, [vp, i32, u32, i32, i32, i32, u32, u32]),
        "th_nav_reset": (None, [vp, i32]), "th_sizeof": (i32, [i32]),
        "th_cn0_block": (i32, [vp, i32, i32, P_i32, P_i32]),
        "th_block": (i32, [vp, i32, i32, P_i32, P_i32, P_i32, P_i32, P_i32, P_i32, P_i32]),
        "th_atan_q29": (i32, [i32, i32]), "th_atan_q29_64": (i32, [i64, i64]),
        "th_isqrt64": (u32, [u64]), "th_log2_q16": (i32, [u64]), "th_ratio_q15": (i32, [i64, i64]),
        "th_bitlen64": (i32, [u64]), "th_fcw_from_hz": (i32, [i32, u32]),
        "th_fcw_from_mhz": (i32, [i32, u32]), "th_fcw_to_mhz": (i32, [i32, u32]),
        "th_code_nominal_q8": (i64, [u32]), "th_code_aid_q32": (u32, [u32]),
        "th_code_fcw_for": (u32, [i64, u32, i32, i64]),
        "th_code_phase_advance": (u64, [u64, u32, u32]),
        "th_gains": (None, [ctypes.c_float, ctypes.c_float, ctypes.c_float, ctypes.c_float, u32, P_i32]),
    }
    for name, (res, args) in sig.items():
        f = getattr(L, name)
        f.restype = res
        f.argtypes = args
    return L


@pytest.fixture(scope="module")
def lib(mingw_gcc):  # skips without the mingw-w64 gcc (conftest.py)
    return load_lib()


class CTracker:
    """Python view of one trk_manager_t inside the DLL (HAL = queues)."""

    STATE_KEYS = ["state", "locked", "pullin", "doppler_fcw", "pld_q15", "cn0_cdb", "ep_q29",
                  "dphi_q29", "de_q29", "n_dumps", "false_locks", "boundary", "sym_count",
                  "carr_fcw_cmd", "code_fcw_cmd", "epoch_sample", "code_frac", "carr_fcw_eff",
                  "code_fcw_eff", "n_samples", "lost_reason", "marks", "f_if_fcw", "aid_q32",
                  "seq_gaps", "lost_symbols", "last_seq", "code_q15", "code_bad"]

    def __init__(self, lib, fs: int = FS_INT, f_center: int = F_CENTER, **cfg):
        self.L = lib
        self.h = lib.th_create(fs, f_center)
        assert self.h
        for k, v in cfg.items():
            assert lib.th_set_cfg(self.h, k.encode(), float(v)) == 1, k
        assert lib.th_init(self.h) == 0

    def close(self):
        if self.h:
            self.L.th_destroy(self.h)
            self.h = None

    @staticmethod
    def phase_q32(code_phase_chips: float) -> int:
        return int(math.floor((code_phase_chips % CODE_CHIPS) * 2.0 ** 32))

    def start(self, ch: int, k: int, doppler_hz: float, code_phase_chips: float,
              ref_sample: int = 0, start_sample: int = 0, carr_phase: int = 0) -> None:
        ph = self.phase_q32(code_phase_chips)
        r = self.L.th_start(self.h, ch, k, int(round(doppler_hz * 1000.0)), ph & 0xFFFFFFFF,
                            ph >> 32, ref_sample & 0xFFFFFFFF, start_sample & 0xFFFFFFFF, carr_phase)
        assert r == 0

    def stop(self, ch: int) -> None:
        self.L.th_stop(self.h, ch)

    def load_words(self, ch: int) -> dict:
        out = (ctypes.c_uint32 * 8)()
        n = self.L.th_get_load(self.h, ch, out)
        keys = ["carr_phase", "carr_fcw", "code_chip", "code_frac", "code_fcw", "half_spacing",
                "dump_epochs", "start_sample"]
        d = dict(zip(keys, out))
        d["load_count"] = n
        return d

    def push_record(self, ch: int, words) -> None:
        arr = (ctypes.c_uint32 * 16)(*[w & 0xFFFFFFFF for w in words])
        assert self.L.th_push_record(self.h, ch, arr) == 1

    def service(self) -> int:
        return self.L.th_service(self.h)

    def process(self, ch: int, words) -> None:
        arr = (ctypes.c_uint32 * 16)(*[w & 0xFFFFFFFF for w in words])
        assert self.L.th_process(self.h, ch, arr) == 1

    def pop_commit(self, ch: int):
        out = (ctypes.c_uint32 * 2)()
        if self.L.th_pop_commit(self.h, ch, out):
            return int(out[0]), int(out[1])
        return None

    def state(self, ch: int) -> dict:
        out = (ctypes.c_int32 * len(self.STATE_KEYS))()
        self.L.th_get_state(self.h, ch, out)
        d = dict(zip(self.STATE_KEYS, [int(v) for v in out]))
        d["state_name"] = STATE[d["state"]]
        d["doppler_hz"] = d["doppler_fcw"] * LSB_HZ
        d["pld"] = d["pld_q15"] / 32768.0
        d["cn0_dbhz"] = d["cn0_cdb"] / 100.0 if d["cn0_cdb"] != -(1 << 31) else float("nan")
        d["code_lock"] = d["code_q15"] / 32768.0
        return d

    def symbols(self, ch: int) -> list[dict]:
        out = (ctypes.c_int32 * 5)()
        res = []
        while self.L.th_pop_symbol(self.h, ch, out):
            res.append({"i": out[0], "q": out[1], "start": out[2] & 0xFFFFFFFF,
                        "end": out[3] & 0xFFFFFFFF, "index": out[4]})
        return res

    def strings(self, ch: int) -> list[dict]:
        out = (ctypes.c_uint32 * 12)()
        res = []
        while self.L.th_pop_string(self.h, ch, out):
            bits = np.full(STRING_DATA_BITS, -1, dtype=np.int8)
            for b in range(STRING_DATA_BITS):
                if (out[3 + (b >> 5)] >> (b & 31)) & 1:
                    bits[b] = (out[b >> 5] >> (b & 31)) & 1
            res.append({"bits": bits, "tm_end_sample": out[6], "tm_symbol": out[7],
                        "follows_mark": bool(out[8]), "n_bits": out[9], "manchester_errors": out[10],
                        "polarity": ctypes.c_int32(out[11]).value})
        return res

    def marks(self, ch: int) -> list[dict]:
        out = (ctypes.c_int32 * 4)()
        res = []
        while self.L.th_pop_mark(self.h, ch, out):
            res.append({"end": out[0] & 0xFFFFFFFF, "symbol": out[1], "polarity": out[2],
                        "correlation": out[3]})
        return res

    def state_changes(self, ch: int) -> list[tuple[str, str]]:
        out = (ctypes.c_int32 * 2)()
        res = []
        while self.L.th_pop_state_change(self.h, ch, out):
            res.append((STATE[out[0]], STATE[out[1]]))
        return res

    def nav_push(self, ch, idx, pi, pq, locked, start, end):
        self.L.th_nav_push(self.h, ch, idx, int(pi), int(pq), int(locked), start & 0xFFFFFFFF,
                           end & 0xFFFFFFFF)

    def nav_reset(self, ch):
        self.L.th_nav_reset(self.h, ch)


# --------------------------------------------------------------------------
# helpers
# --------------------------------------------------------------------------
def capture_cached(sats: list[SimSatellite], duration: float, seed: int):
    """synth_capture with an on-disk cache (57.6 M nibbles for 3 s take ~30 s to make)."""
    key = hashlib.sha1(repr([(s.k, s.cn0_dbhz, s.doppler_hz, s.tx_time_s, s.carrier_phase_rad)
                             for s in sats] + [duration, seed, FS]).encode()).hexdigest()[:16]
    CAPTURE_DIR.mkdir(parents=True, exist_ok=True)
    f = CAPTURE_DIR / f"cap_{key}.npz"
    cap = synth_capture(sats, duration, FS, seed=seed) if not f.exists() else None
    if cap is None:
        z = np.load(f, allow_pickle=True)
        nib = z["nibbles"]
        bits = list(z["bits"])
        full = [SimSatellite(**{**s.__dict__, "data_bits": b}) for s, b in zip(sats, bits)]
        return nib, full
    np.savez(f, nibbles=cap.nibbles, bits=np.array([s.data_bits for s in cap.satellites], dtype=object))
    return cap.nibbles, cap.satellites


def init_from_truth(sat: SimSatellite, d_dopp: float, d_code: float) -> ChannelInit:
    return ChannelInit(k=sat.k, doppler_hz=sat.doppler_hz + d_dopp,
                       code_phase_chips=float(sat.code_phase_chips(0.0)) + d_code)


def run_c_tracker(trk: CTracker, ch: int, nibbles: np.ndarray, init: ChannelInit,
                  start_sample: int = 0, until_sample: int | None = None,
                  ref_sample: int = 0, record_sink: list | None = None,
                  drop: set | None = None) -> dict:
    """Drive a correlator_model.Channel with the C tracker over the HAL path, like the FPGA will.
    Records whose index is in `drop` are produced by the correlator but never handed to the
    tracker (a mailbox overrun: the NCO words then stay as they were)."""
    trk.start(ch, init.k, init.doppler_hz, init.code_phase_chips, ref_sample=ref_sample,
              start_sample=start_sample)
    ld = trk.load_words(ch)
    ccfg = cm.ChannelConfig(carr_fcw=ld["carr_fcw"], code_fcw=ld["code_fcw"], code_chip=ld["code_chip"],
                            code_frac=ld["code_frac"], carr_phase=ld["carr_phase"],
                            half_spacing=ld["half_spacing"], dump_epochs=ld["dump_epochs"],
                            start_sample=ld["start_sample"])
    chan = cm.Channel(ccfg)
    pos = start_sample
    end = nibbles.size if until_sample is None else min(until_sample, nibbles.size)
    log = {k: [] for k in ("epoch_sample", "n_samples", "doppler_hz", "code_frac", "pld", "cn0",
                           "locked", "state", "de", "ep", "prompt")}
    while True:
        need = chan.samples_to_dump()
        if pos + need > end:
            break
        i, q = cm.nibbles_to_iq(nibbles[pos:pos + need])
        recs = chan.process(i, q, pos)
        pos += need
        assert len(recs) == 1
        rec = recs[0]
        words = rec.to_words()
        if record_sink is not None:
            record_sink.append(words)
        if drop and rec.seq in drop:
            continue
        trk.push_record(ch, words)
        assert trk.service() == 1
        st = trk.state(ch)
        cmd = trk.pop_commit(ch)
        if cmd is None:
            assert st["state_name"] == "LOST"
            log["state"].append(st["state"])
            break
        chan.write_carr_fcw(cmd[0])
        chan.write_code_fcw(cmd[1])
        log["epoch_sample"].append(rec.epoch_sample)
        log["n_samples"].append(rec.n_samples)
        log["doppler_hz"].append(st["doppler_hz"])
        log["code_frac"].append(rec.code_frac / 2.0 ** 32)
        log["pld"].append(st["pld"])
        log["cn0"].append(st["cn0_dbhz"])
        log["locked"].append(bool(st["locked"]))
        log["state"].append(st["state"])
        log["de"].append(st["de_q29"] / Q29)
        log["ep"].append(st["ep_q29"] / Q29)
        log["prompt"].append(complex(rec.pi, rec.pq))
    out = {k: np.asarray(v) for k, v in log.items()}
    out["symbols"] = trk.symbols(ch)
    out["marks"] = trk.marks(ch)
    out["strings"] = trk.strings(ch)
    out["transitions"] = trk.state_changes(ch)
    out["final"] = trk.state(ch)
    return out


def code_error_chips(sat: SimSatellite, epoch_sample, replica_phase) -> np.ndarray:
    truth = sat.code_phase_chips(np.asarray(epoch_sample) / FS)
    return (truth - replica_phase + CODE_CHIPS / 2) % CODE_CHIPS - CODE_CHIPS / 2


def check_marks(sat: SimSatellite, marks: list[dict], t_end: float, t_from: float) -> None:
    """Every detected mark is a true string boundary (within 2 samples) and none after t_from
    is missed."""
    tb, _ = sat.string_boundary_times(0.0, t_end)
    truth = tb * FS
    for mk in marks:
        d = np.min(np.abs(truth - mk["end"]))
        assert d <= 2.0, f"k={sat.k}: time mark {mk['end']} is {d:.1f} samples off truth"
        assert abs(mk["correlation"]) >= 26
    got = np.array([mk["end"] for mk in marks])
    for e in truth[(tb > t_from) & (tb < t_end - 0.005)]:
        assert got.size and np.min(np.abs(got - e)) <= 2.0, f"k={sat.k}: missed time mark at {e / FS:.3f} s"


def truth_symbol_signs(sat: SimSatellite, end_samples) -> np.ndarray:
    """+-1 navigation symbol (data XOR meander, time mark) the satellite transmitted in the
    10 ms symbol that ends at each sample index."""
    tx = sat.tx_time((np.asarray(end_samples, dtype=np.float64) - 1.0) / FS)
    idx = np.floor(tx / 0.01).astype(int)
    bits = np.atleast_2d(np.asarray(sat.data_bits))
    syms = nav_symbols(bits.shape[0], bits)
    return syms[idx % syms.size]


def check_bits(sat: SimSatellite, strings: list[dict], t_end: float) -> int:
    """Every C-decoded bit equals the truth bit; returns the number of bits checked."""
    tb, m = sat.string_boundary_times(0.0, t_end)
    truth_samples = tb * FS
    n = 0
    for s in strings:
        d = np.abs(truth_samples - s["tm_end_sample"])
        assert d.min() <= 2.0, f"k={sat.k}: time mark {s['tm_end_sample']} is {d.min():.1f} samples off"
        i_tm = int(np.argmin(d))
        m_str = int(m[i_tm]) if s["follows_mark"] else int(m[i_tm]) - 1
        truth = sat.bits_of_string(m_str)
        ok = s["bits"] >= 0
        assert int(ok.sum()) == s["n_bits"]
        assert np.array_equal(s["bits"][ok], truth[ok]), f"k={sat.k}: bit errors in string {m_str}"
        assert s["manchester_errors"] == 0
        n += int(ok.sum())
    return n


# --------------------------------------------------------------------------
# 1. primitives
# --------------------------------------------------------------------------
class TestPrimitives:
    def test_atan_two_quadrant(self, lib):
        rng = np.random.default_rng(1)
        worst = 0.0
        for _ in range(3000):
            mag = 10.0 ** rng.uniform(0, 6.9)
            phi = rng.uniform(-np.pi, np.pi)
            x, y = int(round(mag * math.cos(phi))), int(round(mag * math.sin(phi)))
            if x == 0:
                continue
            got = lib.th_atan_q29(y, x) / Q29
            worst = max(worst, abs(got - math.atan(y / x)))
        assert worst < 1e-4, worst  # ratio quantised to 15 bits; the 1 ms phase noise is ~0.1 rad
        assert lib.th_atan_q29(0, 0) == 0
        assert lib.th_atan_q29(5, 0) / Q29 == pytest.approx(math.pi / 2, abs=1e-6)
        assert lib.th_atan_q29(-5, 0) / Q29 == pytest.approx(-math.pi / 2, abs=1e-6)
        # data flip (both arms negated) leaves the Costas error unchanged
        assert lib.th_atan_q29(-300, -1000) == lib.th_atan_q29(300, 1000)
        # 64-bit form (the FLL cross/dot products)
        p1 = complex(7000, 3000)
        for f in (-200.0, -30.0, 0.0, 55.0, 240.0):
            rot = complex(math.cos(2 * math.pi * f * 1e-3), math.sin(2 * math.pi * f * 1e-3))
            p2 = p1 * rot
            cross = int(round(p1.real * p2.imag - p2.real * p1.imag))
            dot = int(round(p1.real * p2.real + p1.imag * p2.imag))
            got = lib.th_atan_q29_64(cross, dot) / Q29
            assert got / (2 * math.pi * 1e-3) == pytest.approx(f, abs=0.01)
            assert lib.th_atan_q29_64(-cross, -dot) == lib.th_atan_q29_64(cross, dot)

    def test_isqrt_log2_ratio(self, lib):
        rng = np.random.default_rng(2)
        edge = [0, 1, 2, 3, 4, 5, 7, 8, 15, 16, 17, 24, 25, 26, 63, 64, 65, 2 ** 31 - 1, 2 ** 31, 2 ** 32 - 1,
                65535 ** 2, 65535 ** 2 - 1, 65535 ** 2 + 1, 2 ** 32, 2 ** 40 + 12345, 2 ** 47]
        # every bit length (odd and even: the two seeds) and the neighbourhood of perfect squares
        for b in range(2, 33):
            edge += [int(x) for x in rng.integers(1 << (b - 1), 1 << b, 8)]
            r = math.isqrt(1 << (b - 1))
            edge += [r * r - 1, r * r, r * r + 1, (r + 1) * (r + 1) - 1]
        for v in edge:
            r = lib.th_isqrt64(v)
            if v < 2 ** 32:
                assert r == math.isqrt(v), v
            else:
                assert abs(r - math.sqrt(v)) / math.sqrt(v) < 2 ** -15
        for _ in range(500):
            v = int(rng.integers(1, 2 ** 31)) * int(rng.integers(1, 2 ** 16))
            assert abs(lib.th_log2_q16(v) / 65536.0 - math.log2(v)) < 1.5e-4  # order-4 fit, 4.5e-4 dB
        for _ in range(500):
            d = int(rng.integers(1, 2 ** 44))
            n = int(rng.integers(-d, d + 1))
            assert abs(lib.th_ratio_q15(n, d) / 32768.0 - n / d) < 2e-4

    def test_nco_words_match_correlator_model(self, lib):
        # carrier: exact for integer-Hz IFs and milli-Hz Doppler
        for k in range(-7, 7):
            f_if = int(channel_frequency(k) - L1_BASE_HZ)
            assert lib.th_fcw_from_hz(f_if, FS_INT) & 0xFFFFFFFF == cm.carrier_fcw(f_if)
        for d in (-4999.123, -1.0, 0.0, 0.004, 1234.5, 4999.999):
            got = lib.th_fcw_from_mhz(int(round(d * 1000)), FS_INT)
            assert abs(got - cm.carrier_fcw(d) if cm.carrier_fcw(d) < 2 ** 31 else got - (cm.carrier_fcw(d) - 2 ** 32)) <= 1
            assert abs(lib.th_fcw_to_mhz(got, FS_INT) / 1000.0 - d) < 0.006
        # code rate: nominal + carrier aiding equals code_fcw(511000 (1 + fd/fk)) within 1 LSB
        nom = lib.th_code_nominal_q8(FS_INT)
        assert nom / 256.0 == pytest.approx(CODE_RATE_HZ * 2 ** 32 / FS, abs=1 / 256)
        for k in (-7, 0, 6):
            fk = channel_frequency(k)
            aid = lib.th_code_aid_q32(int(fk))
            for fd in (-5000.0, -1811.0, 0.0, 1234.5, 4999.0):
                dopp_fcw = lib.th_fcw_from_mhz(int(round(fd * 1000)), FS_INT)
                got = lib.th_code_fcw_for(nom, aid, dopp_fcw, 0)
                want = cm.code_fcw(CODE_RATE_HZ * (1.0 + fd / fk))
                assert abs(got - want) <= 1, (k, fd, got, want)
        # code phase words and the advance to start_sample (ChannelInit.from_acquisition)
        for ph in (0.0, 0.3, 123.456789, 510.999999):
            q = CTracker.phase_q32(ph)
            assert (q >> 32, q & 0xFFFFFFFF) == cm.code_phase_words(ph)
        fcw = cm.code_fcw(CODE_RATE_HZ * (1 + 2750 / channel_frequency(3)))
        for n in (0, 1, 19200, 12345678, 2 ** 32 - 1):
            got = lib.th_code_phase_advance(CTracker.phase_q32(100.25), n, fcw)
            want = (CTracker.phase_q32(100.25) + n * fcw) % (511 << 32)
            assert got == want

    def test_gains_match_reference_formula(self, lib):
        out = (ctypes.c_int32 * 4)()
        for pll, fll, dll in ((25.0, 10.0, 5.0), (15.0, 0.0, 1.0)):
            lib.th_gains(pll, fll, dll, 1e-3, FS_INT, out)
            lsb = 2 ** 32 / FS
            w0p, w0f = pll / 0.53, fll / 0.25
            want = [1e-3 * w0p ** 2 / (2 * np.pi) * lsb, w0f / (2 * np.pi) * lsb,
                    1.414 * w0p / (2 * np.pi) * lsb, dll / 0.25 * lsb]
            for g, w in zip(out, want):
                assert g / 65536.0 == pytest.approx(w, rel=1e-4, abs=1e-4)

    def test_sizes_are_reported_and_within_budget(self, lib):
        mgr, chan, nav, rec, nch = (lib.th_sizeof(i) for i in range(5))
        print(f"\nsizeof trk_manager_t = {mgr} B for {nch} channels; trk_channel_t = {chan} B "
              f"(trk_nav_t = {nav} B); trk_record_t = {rec} B")
        assert chan <= 1024  # per-channel RAM
        assert mgr <= 16 * 1024  # all channels + config: well inside the 40 KiB data budget


# --------------------------------------------------------------------------
# 2. nav decoder on synthetic prompts (mirror of tests/test_track.py::TestNavDecoder)
# --------------------------------------------------------------------------
class TestNavDecoder:
    @pytest.mark.parametrize("polarity", [1, -1])
    def test_sync_timemark_bits(self, lib, polarity):
        rng = np.random.default_rng(9)
        bits = rng.integers(0, 2, (3, STRING_DATA_BITS))
        syms = nav_symbols(3, bits)  # 600 symbols
        start_sym = 57
        stream = syms[start_sym:]
        trk = CTracker(lib)
        try:
            trk.nav_reset(0)
            dumps = [stream[0]] * 3 + list(np.repeat(stream[1:], 10))
            sample = 0
            for idx, v in enumerate(dumps):
                pi = int(polarity * v * 100.0 + rng.normal(0, 10))
                pq = int(rng.normal(0, 10))
                trk.nav_push(0, idx, pi, pq, 1, sample, sample + 19200)
                sample += 19200
            st = trk.state(0)
            assert st["boundary"] == 3
            symbols = trk.symbols(0)
            strings = trk.strings(0)
            assert st["marks"] == 3  # end of strings 0, 1 and 2
            assert all(s["polarity"] == polarity for s in strings)
            # decoder symbol j covers stream symbols; the first full symbol starts at dump 3
            d0 = symbols[0]["start"] // 19200
            j0 = (d0 - 3) // 10 + 1
            full = [s for s in strings if s["n_bits"] == STRING_DATA_BITS]
            assert len(full) >= 1
            for s in strings:
                ok = s["bits"] >= 0
                first = s["tm_symbol"] + 1 if s["follows_mark"] else s["tm_symbol"] - 199
                m_str = (start_sym + j0 + first) // 200
                assert np.array_equal(s["bits"][ok], bits[m_str][ok])
                assert s["manchester_errors"] == 0
            # the string between two marks is emitted once, not twice
            firsts = [(s["tm_symbol"], s["follows_mark"]) for s in strings]
            assert len(firsts) == len(set(firsts))
            # partial string 0 before mark 0, string 1 after mark 0, string 2 after mark 1 (the
            # stream ends at mark 2, so nothing follows it)
            assert len(strings) == 3
            assert sorted(s["n_bits"] for s in strings)[1:] == [STRING_DATA_BITS, STRING_DATA_BITS]
        finally:
            trk.close()


# --------------------------------------------------------------------------
# 3. end to end: 4 satellites, 3 s, one at 36 dB-Hz, C vs reference vs truth
# --------------------------------------------------------------------------
E2E_SATS = [
    SimSatellite(k=-7, cn0_dbhz=45.0, doppler_hz=1234.5, tx_time_s=0.95 + 0.00031, carrier_phase_rad=0.1),
    SimSatellite(k=-2, cn0_dbhz=45.0, doppler_hz=-3100.0, tx_time_s=1.20 + 0.00077, carrier_phase_rad=1.1),
    SimSatellite(k=3, cn0_dbhz=36.0, doppler_hz=2750.0, tx_time_s=1.63 + 0.00093, carrier_phase_rad=3.1),
    SimSatellite(k=6, cn0_dbhz=45.0, doppler_hz=-800.0, tx_time_s=0.77 + 0.00055, carrier_phase_rad=4.1),
]
E2E_ERRS = [(+150.0, +0.4), (-200.0, -0.45), (+60.0, +0.2), (+220.0, -0.3)]
E2E_SECONDS = 3.0


@pytest.fixture(scope="module")
def e2e_capture():
    nib, sats = capture_cached(E2E_SATS, E2E_SECONDS, seed=2026)
    return nib, sats


@pytest.fixture(scope="module")
def e2e_runs(lib, e2e_capture):
    """C tracker (HAL path) and Python reference on every satellite; records of channel 0 kept
    for the RISC-V bench."""
    nib, sats = e2e_capture
    trk = CTracker(lib)
    runs = []
    try:
        for j, (sat, errs) in enumerate(zip(sats, E2E_ERRS)):
            init = init_from_truth(sat, *errs)
            sink: list = [] if j == 0 else None
            c = run_c_tracker(trk, j, nib, init, record_sink=sink)
            ref = ChannelTracker(NibbleSource(nib, FS), init, mode="int").run()
            runs.append({"sat": sat, "init": init, "c": c, "ref": ref, "records": sink})
    finally:
        trk.close()
    return runs


class TestEndToEnd:
    @pytest.mark.parametrize("j", range(len(E2E_SATS)))
    def test_channel_tracks_like_the_reference(self, e2e_runs, j):
        run = e2e_runs[j]
        sat, c, ref = run["sat"], run["c"], run["ref"]
        weak = sat.cn0_dbhz < 40
        settle = 0.8 if weak else 0.5
        t = c["epoch_sample"] / FS
        after = t > settle
        assert c["epoch_sample"].size >= int(E2E_SECONDS * 1000) - 5
        # state machine: HANDOFF -> PULLIN -> TRACKING, then stays in TRACKING
        assert c["transitions"][:3] == [("IDLE", "HANDOFF"), ("HANDOFF", "PULLIN"), ("PULLIN", "TRACKING")]
        assert np.all(c["state"][after] == STATE.index("TRACKING")), f"k={sat.k}: lost lock"
        assert c["locked"][after].all()
        assert ref.locked[after].all()
        # the two trackers see the same capture: same lock verdicts after settling
        n = min(c["locked"].size, ref.locked.size)
        assert np.mean(c["locked"][:n] == ref.locked[:n]) > 0.97
        # carrier: bias vs truth, per-dump difference vs the reference
        derr = c["doppler_hz"][after] - sat.doppler_hz
        assert abs(derr.mean()) < 1.0, f"k={sat.k}: Doppler bias {derr.mean():.2f} Hz"
        assert np.sqrt(np.mean(derr ** 2)) < (6.0 if weak else 3.0)
        dref = c["doppler_hz"][:n][after[:n]] - ref.doppler_hz[:n][after[:n]]
        assert abs(dref.mean()) < 0.5, f"k={sat.k}: C vs reference Doppler bias {dref.mean():.2f} Hz"
        assert np.sqrt(np.mean(dref ** 2)) < (4.0 if weak else 2.0)
        # code phase: vs truth and vs the reference replica
        cerr = code_error_chips(sat, c["epoch_sample"], c["code_frac"])[after]
        rms = float(np.sqrt(np.mean(cerr ** 2)))
        assert rms < 0.05, f"k={sat.k}: code RMS {rms:.4f} chip"
        assert abs(cerr.mean()) < 0.02
        diff = (c["code_frac"][:n] - ref.replica_code_phase[:n] + 0.5) % 1.0 - 0.5
        assert np.sqrt(np.mean(diff[after[:n]] ** 2)) < 0.02
        # phase-lock metric and C/N0 (block estimator vs the reference's sliding one)
        assert c["pld"][after].mean() > (0.5 if weak else 0.85)
        cn0 = float(np.nanmean(c["cn0"][after]))
        assert abs(cn0 - (sat.cn0_dbhz - 0.5)) < (2.0 if weak else 1.5), f"k={sat.k}: C/N0 {cn0:.1f}"
        assert abs(cn0 - float(np.nanmean(ref.cn0_dbhz[after]))) < 1.0
        # symbols: same boundary as the reference, same symbol edges
        assert c["final"]["boundary"] == ref.symbol_boundary
        c_ends = np.array([s["end"] for s in c["symbols"]])
        assert abs(c_ends.size - ref.symbol_end_sample.size) <= 2
        common = np.intersect1d(c_ends, ref.symbol_end_sample & 0xFFFFFFFF)
        assert common.size >= min(c_ends.size, ref.symbol_end_sample.size) - 2
        # time marks and bits against truth; at least as many bits as the reference found
        t_end = c["epoch_sample"][-1] / FS
        check_marks(sat, c["marks"], t_end, settle + 0.3)
        assert len(c["marks"]) == len(ref.time_marks)
        assert [mk["end"] for mk in c["marks"]] == [tm.end_sample & 0xFFFFFFFF for tm in ref.time_marks]
        n_bits = check_bits(sat, c["strings"], t_end)
        # (the batch reference also reports the partial string after the last mark, which a
        # streaming decoder emits only once complete)
        ref_bits = sum(int((s.bits >= 0).sum()) for s in ref.strings
                       if s.complete or not s.follows_mark)
        assert n_bits >= 60 and n_bits >= ref_bits, (n_bits, ref_bits)
        print(f"\nk={sat.k:+d} {sat.cn0_dbhz:.0f} dB-Hz: code RMS {rms:.4f} chip, Doppler bias "
              f"{derr.mean():+.3f} Hz (C-ref {dref.mean():+.3f}, rms {np.sqrt(np.mean(dref**2)):.2f}), "
              f"C/N0 {cn0:.1f}, bits {n_bits} (ref {ref_bits}), false locks {c['final']['false_locks']}")

    def test_no_false_lock_events_on_clean_handoff(self, e2e_runs):
        assert all(r["c"]["final"]["false_locks"] == 0 for r in e2e_runs)


# --------------------------------------------------------------------------
# 4. lock loss, recovery and LOST
# --------------------------------------------------------------------------
@pytest.fixture(scope="module")
def gapped_capture(e2e_capture):
    """Satellite k=-7 with the signal replaced by noise from 1.2 s to 1.6 s (and, for the LOST
    test, a longer 1.2 .. 2.4 s gap)."""
    nib, sats = e2e_capture
    noise = synth_capture([], E2E_SECONDS, FS, seed=77).nibbles
    a, b = int(1.2 * FS), int(1.6 * FS)
    short = nib.copy()
    short[a:b] = noise[a:b]
    long_ = nib.copy()
    long_[a:int(2.4 * FS)] = noise[a:int(2.4 * FS)]
    return short, long_, sats[0]


class TestLockLoss:
    def test_unlock_and_reacquire_within_pull_in(self, lib, gapped_capture):
        short, _, sat = gapped_capture
        trk = CTracker(lib)
        try:
            c = run_c_tracker(trk, 0, short, init_from_truth(sat, 150.0, 0.4))
        finally:
            trk.close()
        t = c["epoch_sample"] / FS
        tr = c["transitions"]
        assert ("PULLIN", "TRACKING") in tr
        # lock is lost during the gap ...
        assert ("TRACKING", "PULLIN") in tr
        lost_idx = np.flatnonzero((c["state"][1:] == STATE.index("PULLIN")) &
                                  (c["state"][:-1] == STATE.index("TRACKING")))
        assert lost_idx.size >= 1
        assert 1.2 < t[lost_idx[0]] < 1.75
        # ... and comes back through pull-in without re-acquisition
        after = t > 2.3
        assert np.all(c["state"][after] == STATE.index("TRACKING")), "did not recover"
        assert c["final"]["state_name"] == "TRACKING"
        cerr = code_error_chips(sat, c["epoch_sample"], c["code_frac"])[after]
        assert np.sqrt(np.mean(cerr ** 2)) < 0.05
        assert abs((c["doppler_hz"][after] - sat.doppler_hz).mean()) < 1.0
        # symbols recovered after the gap are the transmitted ones (up to the Costas polarity)
        ends = np.array([s["end"] for s in c["symbols"]])
        sel = ends > 2.3 * FS
        signs = np.sign([s["i"] for s in c["symbols"]])[sel]
        truth = truth_symbol_signs(sat, ends[sel])
        agree = np.mean(signs == truth)
        assert sel.sum() >= 60 and max(agree, 1 - agree) >= 0.98, agree
        check_marks(sat, c["marks"], t[-1], 0.6)
        print(f"\nlock lost at {t[lost_idx[0]]:.3f} s, transitions: {tr}")

    def test_lost_after_pull_in_timeout_and_restart(self, lib, gapped_capture):
        _, long_, sat = gapped_capture
        trk = CTracker(lib, pullin_timeout_ms=400)
        try:
            c = run_c_tracker(trk, 0, long_, init_from_truth(sat, 150.0, 0.4))
            t = c["epoch_sample"] / FS
            assert c["final"]["state_name"] == "LOST" and c["final"]["lost_reason"] == 1
            assert c["transitions"][-1] == ("PULLIN", "LOST")
            assert 1.2 + 0.05 < t[-1] < 1.2 + 0.05 + 0.5  # unlock_ms + timeout
            assert lib.th_lost_mask(trk.h) == 1
            assert lib.th_disable_count(trk.h, 0) == 1
            # records for a LOST channel are ignored
            assert trk.service() == 0
            # re-acquisition hand-off: restart from truth at 2.5 s with the phase given 0.1 s
            # earlier (exercises the advance to start_sample)
            start = int(2.5 * FS)
            ref_s = start - int(0.1 * FS)
            init = ChannelInit(k=sat.k, doppler_hz=sat.doppler_hz + 100.0,
                               code_phase_chips=float(sat.code_phase_chips(ref_s / FS)) + 0.3)
            c2 = run_c_tracker(trk, 0, long_, init, start_sample=start, ref_sample=ref_s)
            assert lib.th_lost_mask(trk.h) == 0
            assert c2["transitions"][:3] == [("LOST", "HANDOFF"), ("HANDOFF", "PULLIN"), ("PULLIN", "TRACKING")]
            assert c2["final"]["state_name"] == "TRACKING"
            t2 = c2["epoch_sample"] / FS
            after = t2 > 2.9
            cerr = code_error_chips(sat, c2["epoch_sample"], c2["code_frac"])[after]
            assert np.sqrt(np.mean(cerr ** 2)) < 0.05
        finally:
            trk.close()


# --------------------------------------------------------------------------
# 5. C/N0 block estimator: bursts must not wrap the int64 arithmetic
# --------------------------------------------------------------------------
class TestCN0Block:
    def _block(self, trk, prompts):
        n = len(prompts)
        pi = (ctypes.c_int32 * n)(*[int(p.real) for p in prompts])
        pq = (ctypes.c_int32 * n)(*[int(p.imag) for p in prompts])
        return trk.L.th_cn0_block(trk.h, 0, n, pi, pq)

    def test_steady_blocks_match_reference(self, lib):
        from glonass.track import cn0_m2m4
        rng = np.random.default_rng(5)
        trk = CTracker(lib)
        try:
            for cn0 in (30.0, 36.0, 45.0, 52.0):
                amp = math.sqrt(2 * 10 ** (cn0 / 10) * 1e-3) * 1000.0  # signal ~ amp, noise sigma 1000
                prompts = [complex(amp + rng.normal(0, 1000), rng.normal(0, 1000)) for _ in range(100)]
                got = self._block(trk, prompts) / 100.0
                ref = cn0_m2m4(prompts, 1e-3)
                assert abs(got - ref) < 0.05, (cn0, got, ref)
            # noise only: d = 2 S2^2 - n S4 is a near-cancellation, so the 2^14-unit rounding of the
            # fourth moment can move the (meaningless) answer by a few tenths of a dB or flip the
            # sign of d; both sides must agree that there is no usable signal (< 30 dB-Hz or -inf)
            for _ in range(20):
                prompts = [complex(rng.normal(0, 1000), rng.normal(0, 1000)) for _ in range(100)]
                got, ref = self._block(trk, prompts), cn0_m2m4(prompts, 1e-3)
                assert got == -9999 or got < 3000, got
                assert ref == float("-inf") or ref < 30.0, ref
        finally:
            trk.close()

    @pytest.mark.parametrize("n_burst", [1, 2, 3, 5])
    def test_burst_blocks_report_no_signal_not_infinite(self, lib, n_burst):
        """One saturated |P|^2 = 2 (21 * 19200)^2 (or a few |P| = 30 000 dumps) among weak dumps:
        M4 > 2 M2^2, the reference says -inf; the C code must say -9999, never +9999 (the old
        scaling wrapped n * S4 and reported +inf, i.e. a perfect signal, for such blocks)."""
        from glonass.track import cn0_m2m4
        trk = CTracker(lib)
        try:
            for strong in (21 * 19200, 30000, 60000, 120000):
                strong_c = complex(strong, strong) if strong == 21 * 19200 else complex(strong, 0)
                prompts = [strong_c] * n_burst + [complex(strong // 10 if strong < 100000 else 100, 0)] * (100 - n_burst)
                got, ref = self._block(trk, prompts), cn0_m2m4(prompts, 1e-3)
                if ref == float("-inf"):
                    assert got == -9999, (n_burst, strong, got)
                elif ref == float("inf"):
                    assert got == 9999
                else:
                    assert abs(got / 100.0 - ref) < 0.05, (n_burst, strong, got, ref)
        finally:
            trk.close()


# --------------------------------------------------------------------------
# 6. missed mailbox records must not shift the symbol timing
# --------------------------------------------------------------------------
class TestDroppedRecords:
    @pytest.mark.parametrize("n_drop", [1, 12])
    def test_time_marks_stay_aligned_after_a_gap(self, lib, e2e_runs, n_drop):
        """Record(s) after symbol sync (0.7 s) are never read.  Without seq tracking every later
        time mark would shift by exactly n_drop ms; with it the
        marks equal the no-drop run's and the decoded bits are the transmitted ones."""
        run = e2e_runs[0]
        sat, init = run["sat"], run["init"]
        nib, _ = capture_cached(E2E_SATS, E2E_SECONDS, seed=2026)
        drop = set(range(700, 700 + n_drop))
        trk = CTracker(lib)
        try:
            c = run_c_tracker(trk, 0, nib, init, drop=drop)
        finally:
            trk.close()
        assert c["final"]["state_name"] == "TRACKING"
        assert c["final"]["seq_gaps"] == n_drop
        assert c["final"]["lost_symbols"] == (1 if n_drop == 1 else 2)  # partial symbol(s) become placeholders
        t_end = c["epoch_sample"][-1] / FS
        check_marks(sat, c["marks"], t_end, 0.8)
        ref_marks = np.array([mk["end"] for mk in run["c"]["marks"]], dtype=np.int64)
        got_marks = np.array([mk["end"] for mk in c["marks"]], dtype=np.int64)
        assert got_marks.size == ref_marks.size
        assert np.all(np.abs(got_marks - ref_marks) <= 2)  # the lost commit may move a code epoch by a sample
        n_bits = check_bits(sat, c["strings"], t_end)  # every valid bit equals the truth
        ref_bits = sum(s["n_bits"] for s in run["c"]["strings"])
        # the string spanning the gap loses the bit(s) whose symbol pair was hit, nothing else
        assert ref_bits - (1 if n_drop == 1 else 2) <= n_bits <= ref_bits
        # symbol edges after the gap are the no-drop run's (within a sample or two)
        ends = np.array(sorted(s["end"] for s in c["symbols"] if s["end"] > 0.75 * FS), dtype=np.int64)
        ref_ends = np.array(sorted(s["end"] for s in run["c"]["symbols"] if s["end"] > 0.75 * FS), dtype=np.int64)
        assert ends.size == ref_ends.size and np.all(np.abs(ends - ref_ends) <= 2)


# --------------------------------------------------------------------------
# 7. false lock at +-500 Hz: PROBE path
# --------------------------------------------------------------------------
class TestFalseLock:
    def test_false_lock_at_500hz_is_detected_and_resolved(self, lib, e2e_capture):
        """Hand-off with a +500 Hz Doppler error (the Costas/FLL alias): the loops lock on the
        alias, the consecutive-prompt test catches it, the probe tries f +- 500 Hz and the channel
        ends up tracking the truth (mirror of tests/test_track.py)."""
        nib, sats = e2e_capture
        sat = sats[0]
        init = init_from_truth(sat, 500.0, E2E_ERRS[0][1])
        trk = CTracker(lib)
        try:
            c = run_c_tracker(trk, 0, nib, init, until_sample=int(2.0 * FS))
        finally:
            trk.close()
        tr = c["transitions"]
        assert c["final"]["false_locks"] >= 1
        assert ("PULLIN", "PROBE") in tr and ("PROBE", "PULLIN") in tr
        assert tr[-1] == ("PULLIN", "TRACKING") and c["final"]["state_name"] == "TRACKING"
        t = c["epoch_sample"] / FS
        after = t > 1.5
        derr = c["doppler_hz"][after] - sat.doppler_hz
        assert abs(derr.mean()) < 1.0 and np.sqrt(np.mean(derr ** 2)) < 3.0, derr.mean()
        cerr = code_error_chips(sat, c["epoch_sample"], c["code_frac"])[after]
        assert np.sqrt(np.mean(cerr ** 2)) < 0.05
        ref = ChannelTracker(NibbleSource(nib, FS), init, mode="int").run(n_dumps=2000)
        assert ref.false_locks >= 1
        print(f"\n+500 Hz hand-off: false_locks {c['final']['false_locks']} (ref {ref.false_locks}), "
              f"transitions {tr}, Doppler error after 1.5 s {derr.mean():+.2f} Hz")


# --------------------------------------------------------------------------
# 7b. code-lock test: a carrier loop captured by an in-band CW is given up (LOST, reason 2)
# --------------------------------------------------------------------------
def with_cw(nibbles: np.ndarray, f_hz: float, level: float, t0: float, t1: float) -> np.ndarray:
    """A CW at baseband f_hz (amplitude `level` quantiser thresholds) added to the reconstruction
    levels from t0 to t1 and re-quantised (the fault-injection CwTone model)."""
    a, b = int(t0 * FS), int(t1 * FS)
    x = nibbles[a:b]
    ph = 2.0 * np.pi * f_hz * np.arange(a, b) / FS
    i = np.where(x & 4, 1.5, 0.5) * np.where(x & 8, -1.0, 1.0) + level * np.cos(ph)
    q = np.where(x & 1, 1.5, 0.5) * np.where(x & 2, -1.0, 1.0) + level * np.sin(ph)
    u8 = np.uint8
    out = nibbles.copy()
    out[a:b] = (((i < 0).astype(u8) << 3) | ((np.abs(i) > 1.0).astype(u8) << 2) |
                ((q < 0).astype(u8) << 1) | (np.abs(q) > 1.0).astype(u8))
    return out


def lock_block(rng, n, cn0, kind, spacing=0.5, phase=0.3):
    """n synthetic dumps (noise sigma 1000 per arm, E/P/L noise correlated as for 0.25-chip
    offsets): 'lock' = a code-locked signal (|E| = |L| = (1 - d/2)|P|, data flips), 'cw' = a CW
    line (|E| = |P| = |L|), 'noise' = no signal.  Returns the complex arms and the six int32 arrays
    (PI, PQ, EI, EQ, LI, LQ) for th_block."""
    amp = math.sqrt(10 ** (cn0 / 10) * 1e-3) * 1000.0 if kind != "noise" else 0.0
    cov = np.array([[1.0, 0.75, 0.5], [0.75, 1.0, 0.75], [0.5, 0.75, 1.0]])
    lc = np.linalg.cholesky(cov)
    z = (lc @ rng.normal(0, 1000 / math.sqrt(2), (3, n))) + 1j * (lc @ rng.normal(0, 1000 / math.sqrt(2), (3, n)))
    d = np.repeat(rng.choice([-1.0, 1.0], n // 10 + 1), 10)[:n] if kind == "lock" else np.ones(n)
    s = amp * np.exp(1j * phase) * d
    side = (1 - spacing / 2) if kind == "lock" else 1.0
    e = np.round(side * s + z[0])
    p = np.round(s + z[1])
    l = np.round(side * s + z[2])

    def as_i(v):
        return (ctypes.c_int32 * n)(*[int(x) for x in v])

    return (e, p, l), [as_i(p.real), as_i(p.imag), as_i(e.real), as_i(e.imag), as_i(l.real), as_i(l.imag)]


class TestCodeLock:
    def _feed(self, trk, ch, arrays, n=100):
        out = (ctypes.c_int32 * 5)()
        trk.L.th_block(trk.h, ch, n, *arrays, out)
        return list(out)

    def test_block_metric_matches_reference(self, lib):
        """cn0_block's integer g and C/N0 against glonass.track.code_lock_metric on the same blocks."""
        from glonass.track import code_lock_metric
        rng = np.random.default_rng(11)
        trk = CTracker(lib, code_lock_blocks=0)  # metric only: no state change
        try:
            worst_g = 0.0
            for kind in ("lock", "cw"):
                for cn0 in (35.0, 40.0, 45.0, 52.0):
                    for _ in range(3):
                        (e, p, l), arrays = lock_block(rng, 100, cn0, kind)
                        out = self._feed(trk, 0, arrays)
                        g_ref, cn0_ref = code_lock_metric(e, p, l)
                        assert abs(out[0] / 100.0 - cn0_ref) < 0.05, (kind, cn0, out[0], cn0_ref)
                        worst_g = max(worst_g, abs(out[1] / 32768.0 - g_ref))
                        if kind == "lock":
                            assert g_ref > 0.25, (cn0, g_ref)
                        else:
                            assert abs(g_ref) < 0.1, (cn0, g_ref)
            assert worst_g < 2e-3, worst_g
        finally:
            trk.close()

    def test_cw_line_after_lock_gives_the_channel_up(self, lib):
        """Locked on a code-locked signal, then the prompt turns into a CW line (|E| = |P| = |L|): two
        decided blocks with g < 0.15 are a failure -- the first re-runs pull-in, the carrier re-locks on
        the line and the second failure gives the channel up (LOST, lost_reason 2)."""
        rng = np.random.default_rng(12)
        trk = CTracker(lib)
        try:
            for _ in range(4):  # lock is declared at ~120 dumps
                out = self._feed(trk, 0, lock_block(rng, 100, 45.0, "lock")[1])
            assert STATE[out[3]] == "TRACKING" and out[2] == 0
            trk.state_changes(0)
            out = self._feed(trk, 0, lock_block(rng, 100, 45.0, "cw")[1])
            assert STATE[out[3]] == "TRACKING" and out[2] == 1  # one failing block: not yet
            out = self._feed(trk, 0, lock_block(rng, 100, 45.0, "cw")[1])
            assert STATE[out[3]] == "PULLIN"  # the first failure: pull-in again
            for _ in range(6):
                out = self._feed(trk, 0, lock_block(rng, 100, 45.0, "cw")[1])
                if STATE[out[3]] == "LOST":
                    break
            st = trk.state(0)
            assert st["state_name"] == "LOST" and st["lost_reason"] == 2, st
            assert trk.state_changes(0) == [("TRACKING", "PULLIN"), ("PULLIN", "TRACKING"), ("TRACKING", "LOST")]
        finally:
            trk.close()

    def test_transient_code_error_only_reruns_pull_in(self, lib):
        """A transient code error (two failing blocks, then the code is back -- an NCO held open loop, lost
        records) costs a pull-in, not the channel; a second failure after TRK_CODE_STRIKE_BLOCKS (20) good
        blocks is a first failure again."""
        rng = np.random.default_rng(13)
        trk = CTracker(lib)
        try:
            for _ in range(4):
                self._feed(trk, 0, lock_block(rng, 100, 45.0, "lock")[1])
            for _round in range(2):
                trk.state_changes(0)
                for _ in range(2):
                    out = self._feed(trk, 0, lock_block(rng, 100, 45.0, "cw")[1])
                assert STATE[out[3]] == "PULLIN", _round
                for _ in range(22):  # re-lock, then 20+ good decided blocks: the strike expires
                    out = self._feed(trk, 0, lock_block(rng, 100, 45.0, "lock")[1])
                assert STATE[out[3]] == "TRACKING"
                assert trk.state_changes(0) == [("TRACKING", "PULLIN"), ("PULLIN", "TRACKING")]
        finally:
            trk.close()

    @pytest.mark.parametrize("cn0", [30.0, 35.5, 38.0])
    def test_weak_locked_signal_is_never_given_up(self, lib, cn0):
        """60 s of code-locked blocks near the gate: the test must never fire (below 35 dB-Hz it
        does not decide; above, a locked code is > 5 sigma from the threshold)."""
        rng = np.random.default_rng(int(cn0 * 10))
        trk = CTracker(lib, pld_lock=0.3)  # let the synthetic weak blocks lock
        try:
            locked_blocks = 0
            for _ in range(600):
                out = self._feed(trk, 0, lock_block(rng, 100, cn0, "lock")[1])
                assert STATE[out[3]] != "LOST", (cn0, trk.state(0))
                locked_blocks += out[4]
            assert locked_blocks > 500
        finally:
            trk.close()

    def test_cw_capture_end_to_end(self, lib, e2e_capture):
        """A CW (3 quantiser thresholds) at satellite k=+3's carrier from 1.0 s: the loops leave the
        satellite for a 1 kHz line of the code-modulated CW (Doppler 2750 -> 3000 Hz) and lock on it;
        the code-lock test fails 2 blocks after the lock (pull-in again), the carrier re-locks on the
        line and the second failure gives the channel up.  The reference tracker decides alike."""
        from glonass.track import LOST_CODE
        nib, sats = e2e_capture
        j = 2
        sat = sats[j]
        x = with_cw(nib, sat.k * 562.5e3, 3.0, 1.0, E2E_SECONDS)
        init = init_from_truth(sat, *E2E_ERRS[j])
        trk = CTracker(lib)
        try:
            c = run_c_tracker(trk, 0, x, init)
        finally:
            trk.close()
        assert c["final"]["state_name"] == "LOST" and c["final"]["lost_reason"] == 2, c["transitions"]
        assert c["transitions"][-1] == ("TRACKING", "LOST")
        t_lost = c["epoch_sample"][-1] / FS
        assert 1.0 < t_lost < 2.0, t_lost
        before = c["epoch_sample"] / FS < 1.0
        # (the state log has one more entry than the others: the LOST epoch commits nothing)
        assert np.all(c["state"][:before.size][before][-300:] == STATE.index("TRACKING"))  # it was fine
        ref = ChannelTracker(NibbleSource(x, FS), init, mode="int").run()
        assert ref.lost_reason == LOST_CODE and ref.code_unlocks == 1
        n_ref = ref.epoch_sample.size
        assert abs(n_ref - c["epoch_sample"].size) <= 150, (n_ref, c["epoch_sample"].size)
        locked_g = [g for (_i, g, _cn0, _b) in ref.code_blocks[2:8]]
        assert min(locked_g) > 0.3  # before the CW
        print(f"\nCW capture: LOST at {t_lost:.3f} s (reference {ref.epoch_sample[-1] / FS:.3f} s); "
              f"last g {c['final']['code_lock']:+.3f}, Doppler {c['doppler_hz'][-1]:.1f} Hz")

    def test_clean_channels_keep_a_locked_code(self, e2e_runs):
        for run in e2e_runs:
            st = run["c"]["final"]
            assert st["code_bad"] == 0 and st["code_lock"] > 0.3, (run["sat"].k, st["code_lock"])
            gs = [g for (_i, g, _cn0, _b) in run["ref"].code_blocks[3:]]
            assert run["ref"].lost_reason == 0 and min(gs) > 0.25, (run["sat"].k, min(gs))


# --------------------------------------------------------------------------
# 8. rv32im build: bit-exact against the host DLL over a representative window; cost on the
#    target with the 4 KiB direct-mapped I- and D-caches modelled
# --------------------------------------------------------------------------
import trk_cycles  # noqa: E402

BUDGET_CYCLES = trk_cycles.BUDGET_CYCLES  # 60 us per channel-epoch at 48 MHz
MS_CYCLES = 48_000


class TestRiscV:
    N_EPOCHS = 1300   # HANDOFF, PULLIN, lock at ~124, TRACKING with C/N0 blocks (100 ms) and
                      # false-lock tests (200 ms), symbol sync, the time mark at ~1049 and the
                      # 9-dump string decode after it
    N_CH = 14
    N_MS = 300

    @pytest.mark.skipif(not fwbuild.RV_GCC.exists(), reason="RISC-V cross compiler not installed (RISCV_GCC_DIR)")
    def test_rv32im_bit_exact_and_cost_model(self, lib, e2e_runs):
        run = e2e_runs[0]
        sat, init, records, c = run["sat"], run["init"], run["records"], run["c"]
        # host reference over the direct path (th_process) on the same records
        trk = CTracker(lib)
        try:
            trk.start(0, init.k, init.doppler_hz, init.code_phase_chips)
            host_cmds = []
            for w in records[:self.N_EPOCHS]:
                trk.process(0, w)
                st = trk.state(0)
                host_cmds.append((st["carr_fcw_cmd"] & 0xFFFFFFFF, st["code_fcw_cmd"] & 0xFFFFFFFF))
        finally:
            trk.close()
        sim, rv = trk_cycles.make_sim(1, sat, init)
        hot, cold = trk_cycles.hot_section_lines(rv)
        m1 = trk_cycles.measure_single(sim, records, self.N_EPOCHS)
        for n, (got, want) in enumerate(zip(m1["cmds"], host_cmds)):
            assert got == want, f"epoch {n}: rv32im {got} != host {want}"
        lock = int(np.flatnonzero(c["locked"])[0])
        mark_ends = {mk["end"] for mk in c["marks"]}
        marks = [i for i, e in enumerate(c["epoch_sample"]) if e in mark_ends]
        assert lock < 200 and marks and marks[0] < self.N_EPOCHS - 10
        sizes = rv["sizes"]
        print("\nrv32im -Os: " + ", ".join(f"{k} text={v[0]}" for k, v in sizes.items() if k.endswith(".o"))
              + f"; library .text = {rv['lib_text']} B; hot section {hot} lines ({hot * 32} B), cold {cold} lines; "
              f"bench ELF text={sizes['rv_bench.elf'][0]} bss={sizes['rv_bench.elf'][2]}")
        print(trk_cycles.summarize_single(m1, c, lock, marks))
        multi = {}
        for flushed in (False, True):
            simn, _ = trk_cycles.make_sim(self.N_CH, sat, init)
            multi[flushed] = trk_cycles.measure_multi(simn, records, self.N_CH, self.N_MS, flushed)
            print(trk_cycles.summarize_multi(multi[flushed], self.N_CH, flushed))
        # --- the every-epoch code fits the 128-line I-cache with room for the SoC's own glue
        assert hot <= 128
        # --- steady state: no libgcc, few misses; the mean channel-epoch is inside the budget and
        #     only the cold start, the lock epoch and the 100 ms C/N0 block closes exceed it
        cy = m1["cycles"]
        assert cy.mean() <= BUDGET_CYCLES
        assert (cy > BUDGET_CYCLES).sum() <= 24, np.flatnonzero(cy > BUDGET_CYCLES).tolist()
        assert cy[1:].max() <= 2 * BUDGET_CYCLES
        assert m1["imiss"][lock + 200:].mean() < 12 and m1["dmiss"][lock + 200:].mean() < 2
        # --- 14 channels per millisecond fit the millisecond, even with both caches flushed by
        #     the slow path before every service call
        assert multi[False]["cycles"].mean() <= 0.75 * MS_CYCLES
        assert multi[True]["cycles"].mean() <= 0.85 * MS_CYCLES
        assert multi[True]["cycles"].max() <= MS_CYCLES
