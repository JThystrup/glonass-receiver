"""Bit-exact tests of firmware/lib/acq (C99) against glonass/acquire_fw_model.py.

The C library is compiled into a host DLL with the MinGW gcc named in HOST_GCC (or the
default xPack path) and driven through ctypes on the same snapshots the Python model
sees. Every comparison is exact integer equality. Skipped when no compiler is found.

Run:  .venv/Scripts/python -m pytest -q -o addopts="" tests/test_fw_acq.py
"""

from __future__ import annotations

import ctypes as C
import os
import shutil
import subprocess
from pathlib import Path
from glonass import devpaths  # noqa: E402

import numpy as np
import pytest

from glonass import acquire_fw_model as m
from glonass import correlator_model as cm
from glonass.capture_format import pack_nibbles
from glonass.sim_capture import SimSatellite, synth_capture

REPO = Path(__file__).resolve().parents[1]
SRC = REPO / "firmware" / "lib" / "acq"
OUT = Path(os.environ.get("ACQ_BUILD_DIR") or devpaths.build("host_tests", "acq"))
HOST_GCC = os.environ.get(
    "HOST_GCC", str(devpaths.mingw_gcc_bin() / "x86_64-w64-mingw32-gcc.exe")
)
RISCV_GCC = os.environ.get(
    "RISCV_GCC", str(devpaths.riscv_gcc_bin() / "riscv-none-elf-gcc.exe")
)


def _gcc():
    if Path(HOST_GCC).exists():
        return HOST_GCC
    return shutil.which("gcc")


# ---------------------------------------------------------------------------
# ctypes bridge
# ---------------------------------------------------------------------------
class AcqLib:
    def __init__(self, log2n: int):
        gcc = _gcc()
        if gcc is None:
            pytest.skip("no host C compiler (HOST_GCC, MINGW_GCC_DIR or gcc on the PATH)")
        OUT.mkdir(parents=True, exist_ok=True)
        self.n = 1 << log2n
        self.p = m.AcqParams.for_n(self.n)
        dll = OUT / f"acq_test_{self.n}.dll"
        srcs = [str(SRC / "acq.c"), str(SRC / "acq_fft.c")]
        newest = max(Path(s).stat().st_mtime for s in srcs + [str(f) for f in SRC.glob("*.h")])
        if not dll.exists() or dll.stat().st_mtime < newest:
            cmd = [gcc, "-std=c99", "-O2", "-Wall", "-Wextra", "-pedantic", "-Werror", "-shared",
                   "-static-libgcc", f"-DACQ_LOG2N={log2n}", "-o", str(dll)] + srcs
            subprocess.run(cmd, check=True)
        bindir = str(Path(gcc).parent)
        if hasattr(os, "add_dll_directory"):
            os.add_dll_directory(bindir)
        self.lib = C.CDLL(str(dll))
        n = self.n

        class Block(C.Structure):
            _fields_ = [("re", C.c_int8 * n), ("im", C.c_int8 * n), ("b_start", C.c_uint16),
                        ("t_offset", C.c_int64)]

        class Bin(C.Structure):
            _fields_ = [("fd_hz", C.c_int32), ("peak", C.c_uint32), ("pm", C.c_uint32), ("pp", C.c_uint32),
                        ("second", C.c_uint32), ("sum_out", C.c_uint64), ("idx", C.c_uint16)]

        class Work(C.Structure):
            _fields_ = [("re", C.c_int16 * n), ("im", C.c_int16 * n), ("pw", C.c_uint32 * n),
                        ("bins", Bin * m.MAX_DOPPLER_BINS)]

        class Result(C.Structure):
            _fields_ = [("k", C.c_int8), ("detected", C.c_uint8), ("detected_ptm", C.c_uint8),
                        ("n_blocks", C.c_uint8), ("n_bins", C.c_uint16), ("peak_idx", C.c_uint16),
                        ("metric_q8", C.c_int32), ("ptm_q8", C.c_int32), ("doppler_hz", C.c_int32),
                        ("doppler_fine_hz", C.c_int32), ("code_phase_q16", C.c_uint32),
                        ("code_phase_fine_q16", C.c_uint32), ("cn0_x10", C.c_int32),
                        ("input_power", C.c_uint32), ("ref_sample", C.c_uint64)]

        self.Block, self.Bin, self.Work, self.Result = Block, Bin, Work, Result
        L = self.lib
        L.acq_decimate.restype = C.c_int
        L.acq_decimate.argtypes = [C.POINTER(C.c_uint8), C.c_uint32, C.c_uint64, C.c_int, C.POINTER(Block),
                                   C.c_int, C.c_int, C.POINTER(C.c_uint64)]
        L.acq_search.restype = C.c_int
        L.acq_search.argtypes = [C.POINTER(Block), C.c_int, C.c_uint64, C.c_int, C.c_int32, C.c_int32,
                                 C.c_int32, C.c_int32, C.POINTER(Work), C.POINTER(Result)]
        L.acq_fft16.argtypes = [C.POINTER(C.c_int16), C.POINTER(C.c_int16), C.c_int]
        L.acq_correlate_bin.argtypes = [C.POINTER(Block), C.c_int, C.c_int, C.c_int32, C.POINTER(Work)]
        L.acq_summarize_bin.argtypes = [C.POINTER(C.c_uint32), C.c_int32, C.POINTER(Bin)]
        L.acq_carrier_fcw.restype = C.c_uint32
        L.acq_carrier_fcw.argtypes = [C.c_int32]
        L.acq_code_fcw.restype = C.c_uint32
        L.acq_code_fcw.argtypes = [C.c_int, C.c_int32]
        L.acq_ratio_db_x10.restype = C.c_int32
        L.acq_ratio_db_x10.argtypes = [C.c_uint64, C.c_uint64]
        L.acq_isqrt.restype = C.c_uint32
        L.acq_isqrt.argtypes = [C.c_uint32]
        L.acq_interp3_amp_q8.restype = C.c_int32
        L.acq_interp3_amp_q8.argtypes = [C.c_uint32, C.c_uint32, C.c_uint32]
        L.acq_code_phase_q16_from_lag.restype = C.c_uint32
        L.acq_code_phase_q16_from_lag.argtypes = [C.c_int32]
        L.acq_code_doppler_shift_bins.restype = C.c_int32
        L.acq_code_doppler_shift_bins.argtypes = [C.c_int32, C.c_int64, C.c_int]
        L.acq_propagate_code_phase.argtypes = [C.c_uint32, C.c_uint64, C.c_uint64, C.c_int, C.c_int32,
                                               C.POINTER(C.c_uint32), C.POINTER(C.c_uint32)]

    # -- wrappers --------------------------------------------------------
    def decimate(self, nibbles, start_sample, k, blocks=None, n_have=0, max_blocks=m.MAX_BLOCKS, ref=None):
        packed = np.frombuffer(pack_nibbles(nibbles), dtype=np.uint8).copy()
        if blocks is None:
            blocks = (self.Block * m.MAX_BLOCKS)()
        refv = C.c_uint64(0 if ref is None else ref)
        n = self.lib.acq_decimate(packed.ctypes.data_as(C.POINTER(C.c_uint8)), len(nibbles), start_sample, k,
                                  blocks, n_have, max_blocks, C.byref(refv))
        return blocks, n, refv.value

    def blocks_to_py(self, blocks, n, ref):
        out = []
        for j in range(n):
            b = blocks[j]
            out.append(m.Block(re=np.frombuffer(b.re, dtype=np.int8).astype(np.int64),
                               im=np.frombuffer(b.im, dtype=np.int8).astype(np.int64),
                               b_start=b.b_start, t_offset=b.t_offset, ref_sample=ref))
        return out

    def blocks_from_py(self, py_blocks):
        blocks = (self.Block * m.MAX_BLOCKS)()
        for j, b in enumerate(py_blocks):
            blocks[j].re[:] = [int(v) for v in b.re]
            blocks[j].im[:] = [int(v) for v in b.im]
            blocks[j].b_start = b.b_start
            blocks[j].t_offset = b.t_offset
        return blocks

    def fft(self, re, im, inverse):
        r = (C.c_int16 * self.n)(*[int(v) for v in re])
        i = (C.c_int16 * self.n)(*[int(v) for v in im])
        self.lib.acq_fft16(r, i, int(inverse))
        return np.frombuffer(r, dtype=np.int16).astype(np.int64), np.frombuffer(i, dtype=np.int16).astype(np.int64)

    def correlate_bin(self, blocks, n, k, fd):
        w = self.Work()
        self.lib.acq_correlate_bin(blocks, n, k, fd, C.byref(w))
        return np.frombuffer(w.pw, dtype=np.uint32).astype(np.int64)

    def search(self, blocks, n, ref, k, fd_min, fd_max, step, thr=m.DEFAULT_THRESHOLD_Q8):
        w = self.Work()
        r = self.Result()
        rc = self.lib.acq_search(blocks, n, ref, k, fd_min, fd_max, step, thr, C.byref(w), C.byref(r))
        assert rc == 0
        return r, w


@pytest.fixture(scope="module")
def lib():
    return AcqLib(10)


@pytest.fixture(scope="module")
def lib2048():
    return AcqLib(11)


def _capture(sats, duration_s, seed, start=0):
    cap = synth_capture(sats, duration_s + (start + 64) / 19.2e6, seed=seed)
    return cap.nibbles[start:]


SATS = [
    SimSatellite(k=-7, cn0_dbhz=48.0, doppler_hz=-4321.0, tx_time_s=0.0123),
    SimSatellite(k=0, cn0_dbhz=44.0, doppler_hz=2750.0, tx_time_s=0.4567),
    SimSatellite(k=5, cn0_dbhz=41.0, doppler_hz=-250.0, tx_time_s=0.789),
]


def _assert_result_equal(r, py: m.FwAcqResult):
    assert r.k == py.k
    assert bool(r.detected) == py.detected
    assert bool(r.detected_ptm) == py.detected_ptm
    assert r.n_blocks == py.n_blocks
    assert r.peak_idx == py.peak_idx
    assert r.metric_q8 == py.metric_q8
    assert r.ptm_q8 == py.ptm_q8
    assert r.doppler_hz == py.doppler_hz
    assert r.doppler_fine_hz == py.doppler_fine_hz
    assert r.code_phase_q16 == py.code_phase_q16
    assert r.code_phase_fine_q16 == py.code_phase_fine_q16
    assert r.cn0_x10 == py.cn0_x10
    assert r.input_power == py.input_power
    assert r.ref_sample == py.ref_sample


# ---------------------------------------------------------------------------
# tables and primitives
# ---------------------------------------------------------------------------
@pytest.mark.parametrize("n", [1024, 2048])
def test_generated_tables_in_sync(n):
    """The committed acq_tables_<N>.h equals what the model generates now."""
    text = (SRC / f"acq_tables_{n}.h").read_text(encoding="utf-8")
    assert text == m.c_tables_text(m.AcqParams.for_n(n))


def test_fft_bit_exact_random(lib):
    rng = np.random.default_rng(1)
    for scale in (100, 1000, 8000, 32767):
        for inv in (False, True):
            re = rng.integers(-scale, scale + 1, lib.n)
            im = rng.integers(-scale, scale + 1, lib.n)
            cr, ci = lib.fft(re, im, inv)
            pr, pi = m.fft16(re, im, lib.p, inverse=inv)
            assert np.array_equal(cr, pr) and np.array_equal(ci, pi), (scale, inv)


def test_fft_wraps_identically_at_extremes(lib):
    """Full-scale constant input overflows the no-shift stages; both must wrap the same."""
    re = np.full(lib.n, 32767, dtype=np.int64)
    im = np.full(lib.n, -32768, dtype=np.int64)
    cr, ci = lib.fft(re, im, False)
    pr, pi = m.fft16(re, im, lib.p)
    assert np.array_equal(cr, pr) and np.array_equal(ci, pi)


def test_fft_matches_float_within_scaling(lib):
    rng = np.random.default_rng(2)
    re = rng.normal(0, 800, lib.n).round().astype(np.int64)
    im = rng.normal(0, 800, lib.n).round().astype(np.int64)
    cr, ci = lib.fft(re, im, False)
    ref = np.fft.fft(re + 1j * im) / (1 << lib.p.n_shifts[0])
    err = np.abs((cr + 1j * ci) - ref).std() / np.abs(ref).std()
    assert err < 0.01  # -40 dB; measured about -52 dB


def test_scalar_helpers(lib):
    rng = np.random.default_rng(3)
    for _ in range(200):
        x = int(rng.integers(0, 2**32))
        assert lib.lib.acq_isqrt(x) == m.isqrt(x)
    for _ in range(200):
        a, b, c = (int(v) for v in rng.integers(0, 2**31, 3))
        assert lib.lib.acq_interp3_amp_q8(a, b, c) == m.interp3_amp_q8(a, b, c)
    for _ in range(200):
        num, den = (int(v) for v in rng.integers(1, 2**40, 2))
        assert lib.lib.acq_ratio_db_x10(num, den) == m.ratio_db_x10(num, den)
        assert abs(m.ratio_db_x10(num, den) - round(100 * np.log10(num / den))) <= 1
    for lag in (0, 1, 255, 256, 511 * 256, lib.n * 256 - 1, -1, -300):
        assert lib.lib.acq_code_phase_q16_from_lag(lag) == m.code_phase_q16_from_lag(lag, lib.p)
    for f in (-3937500 - 5000, -562500, 0, 1, 2750, 3375000 + 8000):
        assert lib.lib.acq_carrier_fcw(f) == m.carrier_fcw_int(f)
        assert abs(((m.carrier_fcw_int(f) - cm.carrier_fcw(f) + 2**31) % 2**32) - 2**31) <= 1
    for k in (-7, 0, 6):
        for fd in (-8000, -1, 0, 1, 4990, 8000):
            assert lib.lib.acq_code_fcw(k, fd) == m.code_fcw_int(k, fd)
            ref = cm.code_fcw(511000.0 * (1 + fd / m.channel_hz(k)))
            assert abs(m.code_fcw_int(k, fd) - ref) <= 1
            for t in (0, 19200, 19_200_000, 2**31):
                assert lib.lib.acq_code_doppler_shift_bins(fd, t, k) == m.code_doppler_shift_bins(fd, t, k, lib.p)


def test_propagate_code_phase(lib):
    chip = C.c_uint32()
    frac = C.c_uint32()
    for phase_chips, dn, k, fd in ((123.456, 0, 0, 0), (510.999, 19200, 3, 1000), (0.25, 12345678, -7, -4321)):
        q16 = int(round(phase_chips * 65536))
        lib.lib.acq_propagate_code_phase(q16, 1000, 1000 + dn, k, fd, C.byref(chip), C.byref(frac))
        pc, pf = m.propagate_code_phase(q16, 1000, 1000 + dn, k, fd)
        assert (chip.value, frac.value) == (pc, pf)
        # against the float reference used by glonass.track.ChannelInit.from_acquisition
        rate = 511000.0 * (1 + fd / m.channel_hz(k))
        ref = (q16 / 65536 + dn * rate / 19.2e6) % 511
        got = pc + pf / 2**32
        assert abs((got - ref + 255.5) % 511 - 255.5) < 1e-9 + dn * 2**-31  # <= 1 FCW LSB per sample


# ---------------------------------------------------------------------------
# decimation, correlation, full search
# ---------------------------------------------------------------------------
@pytest.mark.parametrize("start", [0, 1, 18, 19, 12345, 19199, 19200 * 7 + 4096, 2**32 + 777])
def test_decimate_bit_exact(lib, start):
    nib = _capture(SATS, 0.0035, seed=21, start=start % 100000)
    blocks, n, ref = lib.decimate(nib, start, -7)
    py = m.decimate(nib, start, -7, lib.p)
    assert n == len(py) == 3
    assert ref == py[0].ref_sample == start - m.ms_grid_offset(start)
    for j in range(n):
        assert blocks[j].b_start == py[j].b_start
        assert blocks[j].t_offset == py[j].t_offset
        assert np.array_equal(np.frombuffer(blocks[j].re, dtype=np.int8), py[j].re.astype(np.int8))
        assert np.array_equal(np.frombuffer(blocks[j].im, dtype=np.int8), py[j].im.astype(np.int8))


def test_decimate_block_count_rules(lib):
    nib = _capture(SATS, 0.003, seed=22)
    # exactly 3 ms starting on the grid: 3 blocks; 3 ms starting mid-bin: 2 blocks
    _, n0, _ = lib.decimate(nib[:57600], 0, 0)
    _, n1, _ = lib.decimate(nib[:57600], 5, 0)
    assert (n0, n1) == (3, 2)
    assert len(m.decimate(nib[:57600], 5, 0, lib.p)) == 2
    # max_blocks honoured and appending across snapshots keeps one reference
    blocks, n, ref = lib.decimate(nib[:57600], 0, 0, max_blocks=2)
    assert n == 2
    blocks, n2, ref2 = lib.decimate(nib[:57600], 19200 * 100, 0, blocks=blocks, n_have=n, ref=ref)
    assert n2 == 5 and ref2 == ref
    assert blocks[2].t_offset == 19200 * 100


def test_correlate_bin_bit_exact(lib):
    nib = _capture(SATS, 0.0035, seed=23, start=777)
    blocks, n, ref = lib.decimate(nib, 777, 0)
    py = m.decimate(nib, 777, 0, lib.p)
    for fd in (-5000, 2500, 3000, 137):
        c = lib.correlate_bin(blocks, n, 0, fd)
        p = m.correlate_bin(py, fd, 0, lib.p)
        assert np.array_equal(c, p), fd
        b = lib.Bin()
        lib.lib.acq_summarize_bin((C.c_uint32 * lib.n)(*[int(v) for v in c]), fd, C.byref(b))
        s = m.summarize_bin(p, fd, lib.p)
        assert (b.fd_hz, b.peak, b.idx, b.pm, b.pp, b.second, b.sum_out) == (
            s.fd_hz, s.peak, s.idx, s.pm, s.pp, s.second, s.sum_out)


def test_search_bit_exact_all_channels(lib):
    """Full search, present and absent channels, result words identical."""
    start = 4321
    nib = _capture(SATS, 0.0035, seed=24, start=start)
    for k in (-7, 0, 5, -3, 6):
        blocks, n, ref = lib.decimate(nib, start, k)
        py_blocks = m.decimate(nib, start, k, lib.p)
        r, _ = lib.search(blocks, n, ref, k, -5000, 5000, 500)
        py = m.search(py_blocks, k, -5000, 5000, 500, lib.p)
        _assert_result_equal(r, py)
        truth = next((s for s in SATS if s.k == k), None)
        if truth is not None and truth.cn0_dbhz >= 44:
            assert r.detected
            rr = m.to_acquisition_result(py, at_sample=start)
            tp = float(truth.code_phase_chips(start / 19.2e6))
            assert abs((rr.code_phase_chips - tp + 255.5) % 511 - 255.5) < 0.25
            assert abs(r.doppler_fine_hz - truth.doppler_hz) < 250
        if truth is None:
            assert not r.detected and not r.detected_ptm


def test_search_two_snapshots_bit_exact(lib):
    """Blocks from two snapshots 0.5 s apart, combined with the code-Doppler shift."""
    sats = [SimSatellite(k=-7, cn0_dbhz=43.0, doppler_hz=-4800.0, tx_time_s=0.5)]
    cap = synth_capture(sats, 0.5 + 0.0035, seed=25)
    g_b = 9_600_000 + 2222
    a = cap.nibbles[:57700]
    b = cap.nibbles[g_b:g_b + 57700]
    blocks, n, ref = lib.decimate(a, 0, -7, max_blocks=6)
    blocks, n, ref = lib.decimate(b, g_b, -7, blocks=blocks, n_have=n, max_blocks=6, ref=ref)
    pa = m.decimate(a, 0, -7, lib.p)
    pb = m.decimate(b, g_b, -7, lib.p, ref_sample=pa[0].ref_sample)
    r, _ = lib.search(blocks, n, ref, -7, -5000, 5000, 500)
    py = m.search(pa + pb, -7, -5000, 5000, 500, lib.p)
    assert n == 6
    _assert_result_equal(r, py)
    assert r.detected
    tp = float(sats[0].code_phase_chips(0.0))
    assert abs((py.code_phase_chips - tp + 255.5) % 511 - 255.5) < 0.25


def test_search_rejects_bad_arguments(lib):
    blocks = (lib.Block * m.MAX_BLOCKS)()
    w = lib.Work()
    r = lib.Result()
    assert lib.lib.acq_search(blocks, 0, 0, 0, -5000, 5000, 500, 640, C.byref(w), C.byref(r)) == -1
    assert lib.lib.acq_search(blocks, 1, 0, 0, -5000, 5000, 300, 640, C.byref(w), C.byref(r)) == -1
    assert lib.lib.acq_search(blocks, 1, 0, 0, -20000, 20000, 500, 640, C.byref(w), C.byref(r)) == -1
    assert lib.lib.acq_search(blocks, 16, 0, 0, -5000, 5000, 500, 640, C.byref(w), C.byref(r)) == -1


def test_search_noise_only_no_detection(lib):
    for seed in range(3):
        cap = synth_capture([], 0.0036, seed=300 + seed)
        blocks, n, ref = lib.decimate(cap.nibbles, 0, seed - 1)
        r, _ = lib.search(blocks, n, ref, seed - 1, -8000, 8000, 500)
        py = m.search(m.decimate(cap.nibbles, 0, seed - 1, lib.p), seed - 1, -8000, 8000, 500, lib.p)
        _assert_result_equal(r, py)
        assert not r.detected and not r.detected_ptm
        assert r.metric_q8 < 400  # noise peak/second stays near 1.0-1.3


def test_n2048_variant_bit_exact(lib2048):
    start = 100
    nib = _capture(SATS[:2], 0.0035, seed=26, start=start)
    for k in (-7, 0):
        blocks, n, ref = lib2048.decimate(nib, start, k)
        py_blocks = m.decimate(nib, start, k, lib2048.p)
        assert n == len(py_blocks) == 3
        r, _ = lib2048.search(blocks, n, ref, k, -5000, 5000, 500)
        py = m.search(py_blocks, k, -5000, 5000, 500, lib2048.p)
        _assert_result_equal(r, py)
        assert r.detected


# ---------------------------------------------------------------------------
# RISC-V size (no hardware): the numbers quoted in ACQUISITION_DESIGN.md
# ---------------------------------------------------------------------------
def test_riscv_cross_compile_size():
    if not Path(RISCV_GCC).exists():
        pytest.skip("RISC-V cross compiler not installed (RISCV_GCC_DIR)")
    OUT.mkdir(parents=True, exist_ok=True)
    sizes = {}
    for opt in ("-O2", "-Os"):
        objs = []
        for src in ("acq.c", "acq_fft.c"):
            obj = OUT / f"{Path(src).stem}_rv{opt}.o"
            subprocess.run([RISCV_GCC, "-march=rv32im", "-mabi=ilp32", "-std=c99", "-ffreestanding",
                            "-fno-builtin", "-Wall", "-Werror", opt, "-DACQ_LOG2N=10", "-c", str(SRC / src),
                            "-o", str(obj)], check=True)
            objs.append(obj)
        out = subprocess.run([str(Path(RISCV_GCC).with_name("riscv-none-elf-size.exe"))] + [str(o) for o in objs],
                             check=True, capture_output=True, text=True).stdout
        text = sum(int(line.split()[0]) for line in out.splitlines()[1:])
        sizes[opt] = text
    # text includes 6.8 KiB of const tables; code alone is about 7 KiB at -O2
    assert sizes["-O2"] < 20000 and sizes["-Os"] < 20000, sizes
