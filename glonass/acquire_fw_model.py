"""Integer model of the firmware acquisition (``firmware/lib/acq``).

This is the bit-exact reference for the C acquisition that runs on the VexRiscv
(48 MHz, rv32im, no FPU) from a 1-3 ms 2-bit snapshot held in block RAM. Every value
that reaches a result is an integer of a stated width, produced by the same operations
in the same order as the C code; ``tests/test_fw_acq.py`` checks the two on
identical snapshots word for word. Floats appear only in helpers that turn physical
quantities into register words and in the table generator (whose output is a pinned
integer table, ``firmware/lib/acq/acq_tables_<N>.h``).

Algorithm (design choice and the numbers behind it: ``docs/reference/ACQUISITION_DESIGN.md``)
--------------------------------------------------------------------------------------------------
Per FDMA channel ``k``:

1. **Mix and decimate** the FW-7 nibble snapshot to ``N`` bins per millisecond
   (``N = 1024`` -> 1.024 MSPS, 2.0 bins per chip). The mixer is the correlator's own
   16-phase LUT ROM (``correlator_model.mixer_rom``, carrier FCW = k * 562.5 kHz, phase
   continuous in the absolute sample index). Bins are box sums of 18 or 19 samples on an
   **absolute grid**: sample ``g`` lands in bin ``((g mod 19200) * N) // 19200`` and the
   bin's array position is that index mod ``N``. Because one code period is exactly 19200
   samples, blocks taken from different snapshots line up on this grid without any
   resampling, and the correlation lag directly gives the code phase at a millisecond
   boundary of the sample counter. Bin sums are stored as int8 (``>> BLK_SHIFT``).
2. **Per Doppler bin**, per block: rotate the block by the residual Doppler (64-phase
   int8 LUT), forward FFT (int16, radix-2 DIT, fixed shift schedule), multiply by the
   conjugate spectrum of the box-averaged replica (int16 table), inverse FFT, and add
   ``|corr|^2 >> 2`` into a ``uint32`` power array, circularly shifted by the code-Doppler
   drift between this block and block 0.
3. **Per Doppler bin** keep a summary (peak, its position, largest value outside a
   +/-2-chip guard around that peak, power sum outside the guard). The channel result is
   the strongest bin; ``metric = peak / second`` (peak/second-peak as in
   :mod:`glonass.acquire`, approximated with per-bin guards) decides detection, and
   3-point interpolation refines both code phase (Q16 chips) and Doppler.

Fixed-point scaling
-------------------
The input to everything is the 2-bit sign/magnitude stream whose statistics the
MAX2769B AGC holds fixed (magnitude-bit density 170/512). Therefore the standard
deviation of every intermediate quantity is known a priori and the FFTs use a fixed
schedule -- a right shift by one at every other stage -- instead of block floating
point. The schedule keeps the noise standard deviation near 2^10 through both
transforms (quantisation loss < 0.01 dB) with 30 dB of headroom above the noise for
the correlation peak, i.e. no wrap-around up to about 60 dB-Hz with 1 ms coherent
integration. Arithmetic wraps modulo 2^16 in both implementations, so a gross
interferer degrades both identically rather than differently.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from .capture_format import unpack_nibbles
from .code import CODE_BITS
from .constants import CODE_CHIPS, CODE_RATE_HZ, L1_BASE_HZ, L1_CHANNEL_SPACING_HZ
from .correlator_model import (
    CARR_MASK,
    CARR_MOD,
    NIBBLE_I,
    NIBBLE_Q,
    carrier_fcw,
    mixer_rom,
)

FS_HZ = 19.2e6
SAMPLES_PER_MS = 19200  # = one code period exactly
POW_SHIFT = 3  # |corr|^2 >> 3 per block: <= 2^28, so 15 blocks stay below 2^32
MAX_BLOCKS = 15
MAX_DOPPLER_BINS = 64
ROT_PHASE_BITS = 6
ROT_SIZE = 1 << ROT_PHASE_BITS
TW_AMP = 32767
GUARD_CHIPS = 2.0
DEFAULT_THRESHOLD_Q8 = 640  # 2.5 in Q8, same rule as glonass.acquire.DEFAULT_THRESHOLD
CODE_FCW_NOMINAL = 114308765  # correlator_model.code_fcw(511000.0)

# Peak-to-mean CFAR thresholds, Q8, indexed by the number of blocks M = 1..15. A noise
# cell's power is Gamma(M, 1) in units of the mean, so ``ptm_noise = Gamma(M,1)/M``;
# the table is ``gammaincinv(M, 1 - 1e-8) / M`` (cell false-alarm 1e-8: about 3e-4 per
# channel for 33 Doppler bins x 1024 lags). Unlike peak/second-peak this statistic does
# not saturate as M grows; it is what the firmware should use for weak signals.
PTM_THRESHOLD_Q8 = (0, 4716, 2757, 2063, 1701, 1476, 1321, 1207, 1120, 1050, 993, 946, 905, 871, 840, 813)

_MIXER_ROM = mixer_rom()  # (256, 2) int8: address {phase_idx[3:0], nibble[3:0]} -> (mi, mq)


def wrap16(x):
    """Two's-complement wrap to int16 (numpy int64 in, int64 out)."""
    return ((np.asarray(x, dtype=np.int64) + 32768) & 0xFFFF) - 32768


def wrap16_scalar(x: int) -> int:
    return ((int(x) + 32768) & 0xFFFF) - 32768


def channel_hz(k: int) -> float:
    return L1_BASE_HZ + k * L1_CHANNEL_SPACING_HZ


# --------------------------------------------------------------------------
# Parameters (everything the C code has as compile-time constants)
# --------------------------------------------------------------------------
@dataclass(frozen=True)
class AcqParams:
    """Fixed-point parameters for one FFT size. ``for_n()`` gives the pinned sets."""

    log2n: int = 10
    blk_shift: int = 2  # bin sum -> int8
    rot_amp: int = 76  # amplitude of the 64-phase rotation LUT (int8)
    code_scale: int = 300  # replica spectrum -> int16
    mul_shift: int = 13  # after X * conj(C)
    fft_shift_mask: int = 0b0101010101  # bit s set: stage s halves its outputs
    ifft_shift_mask: int = 0b0101010101

    @property
    def n(self) -> int:
        return 1 << self.log2n

    @property
    def bins_per_chip(self) -> float:
        return self.n / CODE_CHIPS

    @property
    def guard_bins(self) -> int:
        return int(math.ceil(GUARD_CHIPS * self.bins_per_chip))

    @property
    def n_shifts(self) -> tuple[int, int]:
        return bin(self.fft_shift_mask).count("1"), bin(self.ifft_shift_mask).count("1")

    @staticmethod
    def for_n(n: int) -> "AcqParams":
        if n == 1024:
            return AcqParams()
        if n == 2048:
            return AcqParams(log2n=11, blk_shift=1, rot_amp=54, code_scale=320, mul_shift=13,
                             fft_shift_mask=0b10101010101, ifft_shift_mask=0b10101010101)
        raise ValueError("pinned parameter sets exist for N = 1024 and 2048")


P1024 = AcqParams.for_n(1024)
P2048 = AcqParams.for_n(2048)


# --------------------------------------------------------------------------
# Tables
# --------------------------------------------------------------------------
def twiddle_table(n: int) -> np.ndarray:
    """``W_k = round(32767 * exp(-2 pi j k / N))`` for ``k = 0 .. N/2-1`` as int64 (re, im)."""
    k = np.arange(n // 2)
    ang = 2.0 * np.pi * k / n
    return np.stack([np.rint(TW_AMP * np.cos(ang)), np.rint(-TW_AMP * np.sin(ang))], axis=1).astype(np.int64)


def rotation_lut(amp: int) -> np.ndarray:
    """64-phase ``(cos, sin)`` int8 table at bin centres ``(i + 0.5) * 2 pi / 64``."""
    ang = (np.arange(ROT_SIZE) + 0.5) * 2.0 * np.pi / ROT_SIZE
    return np.stack([np.rint(amp * np.cos(ang)), np.rint(amp * np.sin(ang))], axis=1).astype(np.int64)


def bin_start(b, n: int):
    """First sample offset (within the 19200-sample millisecond grid, continuing past
    it for ``b >= N``) of bin ``b``: ``ceil(b * 19200 / N)``."""
    return (np.asarray(b, dtype=np.int64) * SAMPLES_PER_MS + n - 1) >> int(round(math.log2(n)))


def box_averaged_code(n: int) -> np.ndarray:
    """The replica the decimated data actually contains: the bipolar code sampled at
    19.2 MSPS and averaged over each bin's 18-19 (N=1024) samples. float64, (N,)."""
    r = np.arange(SAMPLES_PER_MS)
    chips = (r * CODE_CHIPS) // SAMPLES_PER_MS
    pm = 1.0 - 2.0 * CODE_BITS[chips].astype(np.float64)
    bins = (r * n) // SAMPLES_PER_MS
    sums = np.bincount(bins, weights=pm, minlength=n)
    counts = np.bincount(bins, minlength=n)
    return sums / counts


def code_spectrum_table(p: AcqParams) -> np.ndarray:
    """``round(code_scale * conj(FFT(box_averaged_code)))`` as int64 (re, im), (N, 2)."""
    c = np.fft.fft(box_averaged_code(p.n))
    t = np.rint(p.code_scale * np.conj(c))
    if np.abs(t).max() > 32767:
        raise ValueError("code_scale too large for int16")
    return np.stack([t.real, t.imag], axis=1).astype(np.int64)


@dataclass
class Tables:
    p: AcqParams
    mixer: np.ndarray = field(init=False)  # (256, 2) int8 as int64
    tw: np.ndarray = field(init=False)  # (N/2, 2)
    rot: np.ndarray = field(init=False)  # (64, 2)
    code: np.ndarray = field(init=False)  # (N, 2)

    def __post_init__(self):
        self.mixer = _MIXER_ROM.astype(np.int64)
        self.tw = twiddle_table(self.p.n)
        self.rot = rotation_lut(self.p.rot_amp)
        self.code = code_spectrum_table(self.p)


_TABLES: dict[int, Tables] = {}


def tables(p: AcqParams) -> Tables:
    t = _TABLES.get(p.n)
    if t is None or t.p != p:
        t = Tables(p)
        _TABLES[p.n] = t
    return t


# --------------------------------------------------------------------------
# Step 1: mix + decimate a snapshot into blocks
# --------------------------------------------------------------------------
@dataclass
class Block:
    """One millisecond of channel-``k`` baseband on the absolute grid.

    ``re``/``im``: int8 values (as int64) indexed by array position ``p = bin mod N``.
    ``b_start``: position of the block's first (earliest) bin. ``t_offset``: sample
    offset of this block's grid origin relative to block 0's ``ref_sample``
    (a multiple of 19200 for blocks of the same or a later snapshot)."""

    re: np.ndarray
    im: np.ndarray
    b_start: int
    t_offset: int
    ref_sample: int  # absolute sample index g with g mod 19200 == 0 at which the phase is reported


def ms_grid_offset(start_sample: int) -> int:
    """``g mod 19200`` for a possibly 64-bit sample index (the C code does it from the
    lo/hi words: ``2^32 mod 19200 == 4096``)."""
    lo = start_sample & 0xFFFFFFFF
    hi = start_sample >> 32
    return (lo + 4096 * hi) % SAMPLES_PER_MS


def decimate(
    nibbles: np.ndarray,
    start_sample: int,
    k: int,
    p: AcqParams = P1024,
    max_blocks: int = MAX_BLOCKS,
    ref_sample: int | None = None,
) -> list[Block]:
    """Mix channel ``k`` to baseband and box-decimate onto the absolute grid.

    ``nibbles``: FW-7 nibble per sample (uint8, one per sample -- use
    :func:`glonass.capture_format.unpack_nibbles` on packed bytes). ``start_sample``: the
    absolute index of ``nibbles[0]``. Only bins fully inside the snapshot are used, and
    only whole blocks of ``N`` consecutive bins are returned (a 3 ms + 38 sample snapshot
    always gives 3 blocks; exactly 3 ms may give 2). ``ref_sample`` is the reference of an
    earlier snapshot's block 0 when several snapshots are combined.
    """
    nib = np.asarray(nibbles, dtype=np.int64)
    n = p.n
    n_s = nib.size
    r0 = ms_grid_offset(start_sample)
    g_ref = start_sample - r0
    if ref_sample is None:
        ref_sample = g_ref
    elif (g_ref - ref_sample) % SAMPLES_PER_MS:
        raise ValueError("ref_sample must be a millisecond-grid sample")

    # first fully covered bin: smallest b with bin_start(b) >= r0
    b = (r0 * n) // SAMPLES_PER_MS
    if int(bin_start(b, n)) < r0:
        b += 1
    b0 = int(b)
    # last fully covered bin: largest b with bin_start(b + 1) <= r0 + n_s
    r_end = r0 + n_s
    b_end = (r_end * n) // SAMPLES_PER_MS  # bin containing r_end (its start <= r_end)
    n_full = int(b_end - b0)  # bins b0 .. b_end-1 are full
    n_blocks = min(n_full // n, max_blocks)
    if n_blocks <= 0:
        return []

    s_first = int(bin_start(b0, n))  # offset of the first used sample
    s_last = int(bin_start(b0 + n_blocks * n, n))  # one past the last used sample
    r = np.arange(s_first, s_last, dtype=np.int64)  # grid offsets of the used samples
    idx = r - r0  # indices into nibbles
    nb = nib[idx]

    fcw = carrier_fcw(k * L1_CHANNEL_SPACING_HZ)
    ph0 = (fcw * (start_sample % CARR_MOD)) % CARR_MOD  # (fcw * g) mod 2^32 needs only g mod 2^32
    ph = (ph0 + (idx * fcw) % CARR_MOD) % CARR_MOD
    rom_addr = ((ph >> 28) << 4) | nb
    mi = _MIXER_ROM[rom_addr, 0].astype(np.int64)
    mq = _MIXER_ROM[rom_addr, 1].astype(np.int64)

    bins = (r * n) // SAMPLES_PER_MS - b0  # 0 .. n_blocks*N-1
    si = np.bincount(bins, weights=mi, minlength=n_blocks * n).astype(np.int64)
    sq = np.bincount(bins, weights=mq, minlength=n_blocks * n).astype(np.int64)
    sh = p.blk_shift
    vi = np.clip((si + (1 << (sh - 1))) >> sh, -128, 127) if sh else np.clip(si, -128, 127)
    vq = np.clip((sq + (1 << (sh - 1))) >> sh, -128, 127) if sh else np.clip(sq, -128, 127)

    out = []
    for j in range(n_blocks):
        bs = b0 + j * n
        pos = (bs + np.arange(n)) & (n - 1)  # array positions of the bins in time order
        re = np.zeros(n, dtype=np.int64)
        im = np.zeros(n, dtype=np.int64)
        re[pos] = vi[j * n:(j + 1) * n]
        im[pos] = vq[j * n:(j + 1) * n]
        out.append(Block(re=re, im=im, b_start=bs & (n - 1),
                         t_offset=int(g_ref - ref_sample) + (bs // n) * SAMPLES_PER_MS,
                         ref_sample=ref_sample))
    return out


# --------------------------------------------------------------------------
# Step 2: int16 FFT, rotation, spectrum multiply, power
# --------------------------------------------------------------------------
def bit_reverse_permutation(n: int) -> np.ndarray:
    log2n = int(round(math.log2(n)))
    idx = np.arange(n)
    rev = np.zeros(n, dtype=np.int64)
    for b in range(log2n):
        rev |= ((idx >> b) & 1) << (log2n - 1 - b)
    return rev


def fft16(re, im, p: AcqParams, inverse: bool = False):
    """In-place-semantics radix-2 DIT FFT on int16 data (int64 arrays holding int16
    values). Returns ``(re, im)`` new arrays. Twiddle multiply is Q15 with round-half-up;
    stage ``s`` halves (round-half-up) both butterfly outputs when bit ``s`` of the shift
    mask is set; every store wraps to int16. The inverse uses conjugate twiddles and the
    same schedule (no 1/N)."""
    n = p.n
    t = tables(p)
    mask = p.ifft_shift_mask if inverse else p.fft_shift_mask
    rev = bit_reverse_permutation(n)
    xr = np.asarray(re, dtype=np.int64)[rev].copy()
    xi = np.asarray(im, dtype=np.int64)[rev].copy()
    twr = t.tw[:, 0]
    twi = -t.tw[:, 1] if inverse else t.tw[:, 1]
    for s in range(p.log2n):
        half = 1 << s
        stride = n // (2 * half)
        sh = (mask >> s) & 1
        ar = xr.reshape(-1, 2 * half)[:, :half]
        ai = xi.reshape(-1, 2 * half)[:, :half]
        br = xr.reshape(-1, 2 * half)[:, half:]
        bi = xi.reshape(-1, 2 * half)[:, half:]
        wr = twr[::stride][None, :]
        wi = twi[::stride][None, :]
        tr = (br * wr - bi * wi + (1 << 14)) >> 15
        ti = (br * wi + bi * wr + (1 << 14)) >> 15
        nr_a = wrap16((ar + tr + sh) >> sh)
        ni_a = wrap16((ai + ti + sh) >> sh)
        nr_b = wrap16((ar - tr + sh) >> sh)
        ni_b = wrap16((ai - ti + sh) >> sh)
        xr = np.concatenate([nr_a, nr_b], axis=1).reshape(-1)
        xi = np.concatenate([ni_a, ni_b], axis=1).reshape(-1)
    return xr, xi


def rotation_phase_step(fd_hz: float, p: AcqParams) -> int:
    """Phase increment per bin (2^-32 cycle) for residual Doppler ``fd`` at ``1000 * N`` bins/s."""
    return int(round(fd_hz * CARR_MOD / (1000.0 * p.n))) & CARR_MASK


def rotate_block(blk: Block, dphi: int, p: AcqParams):
    """``x[p] * exp(-j phi)`` with ``phi`` advancing by ``dphi`` per bin *in time order*
    (position ``b_start`` first). int8 x int8 -> int16, no shift, no rounding."""
    n = p.n
    t = tables(p)
    i = np.arange(n, dtype=np.int64)
    pos = (blk.b_start + i) & (n - 1)
    ph = (i * dphi) & CARR_MASK
    idx = ph >> (32 - ROT_PHASE_BITS)
    c = t.rot[idx, 0]
    s = t.rot[idx, 1]
    vr = blk.re[pos]
    vi = blk.im[pos]
    out_r = np.zeros(n, dtype=np.int64)
    out_i = np.zeros(n, dtype=np.int64)
    out_r[pos] = vr * c + vi * s
    out_i[pos] = vi * c - vr * s
    return out_r, out_i


def multiply_code_spectrum(xr, xi, p: AcqParams):
    t = tables(p)
    cr = t.code[:, 0]
    ci = t.code[:, 1]
    rnd = 1 << (p.mul_shift - 1)
    yr = wrap16((xr * cr - xi * ci + rnd) >> p.mul_shift)
    yi = wrap16((xr * ci + xi * cr + rnd) >> p.mul_shift)
    return yr, yi


def code_doppler_shift_bins(fd_hz: int, t_offset: int, k: int, p: AcqParams) -> int:
    """Bins the correlation peak of a block ``t_offset`` samples after block 0 has moved
    by, for Doppler ``fd`` (integer Hz): ``round(fd * t_offset * N / (19200 * f_k))``,
    evaluated in int64 with ``f_k`` in Hz (an integer for every k). Positive Doppler
    makes the code run fast, so later blocks peak earlier and are shifted forward."""
    fk = int(round(channel_hz(k)))
    num = int(fd_hz) * int(t_offset) * p.n
    den = SAMPLES_PER_MS * fk
    # round half away from zero, like the C code
    if num >= 0:
        return (num + den // 2) // den
    return -((-num + den // 2) // den)


def correlate_bin(blocks: list[Block], fd_hz: int, k: int, p: AcqParams) -> np.ndarray:
    """Noncoherent power array (uint32 values as int64) for one Doppler bin."""
    n = p.n
    acc = np.zeros(n, dtype=np.int64)
    dphi = rotation_phase_step(fd_hz, p)
    for blk in blocks:
        xr, xi = rotate_block(blk, dphi, p)
        xr, xi = fft16(xr, xi, p)
        yr, yi = multiply_code_spectrum(xr, xi, p)
        zr, zi = fft16(yr, yi, p, inverse=True)
        pw = (zr * zr + zi * zi) >> POW_SHIFT
        shift = code_doppler_shift_bins(fd_hz, blk.t_offset, k, p) & (n - 1)
        acc[(np.arange(n) + shift) & (n - 1)] += pw
    return acc & 0xFFFFFFFF


# --------------------------------------------------------------------------
# Step 3: statistics
# --------------------------------------------------------------------------
@dataclass
class BinSummary:
    fd_hz: int
    peak: int
    idx: int
    pm: int  # power at idx-1 and idx+1 (circular), for the code-phase interpolation
    pp: int
    second: int  # max outside the guard around idx
    sum_out: int  # power sum outside the guard


def summarize_bin(pw: np.ndarray, fd_hz: int, p: AcqParams) -> BinSummary:
    n = p.n
    idx = int(np.argmax(pw))  # first maximum, like the C scan
    peak = int(pw[idx])
    off = (np.arange(n) - idx) & (n - 1)
    off = np.where(off > n // 2, off - n, off)
    outside = np.abs(off) > p.guard_bins
    return BinSummary(fd_hz=fd_hz, peak=peak, idx=idx, pm=int(pw[(idx - 1) & (n - 1)]),
                      pp=int(pw[(idx + 1) & (n - 1)]), second=int(pw[outside].max()),
                      sum_out=int(pw[outside].sum()))


LOG2_FRAC_TABLE = [int(round(math.log2(1.0 + i / 32.0) * 65536)) for i in range(33)]


def _log2_q16(x: int) -> int:
    """``round(log2(x) * 2^16)`` via bit scan + 32-entry table, linear interpolation."""
    if x <= 0:
        raise ValueError
    e = x.bit_length() - 1
    # mantissa in [1, 2) with 16 fractional bits
    if e >= 16:
        m = x >> (e - 16)
    else:
        m = x << (16 - e)
    f = m - 65536  # 0 .. 65535
    i = f >> 11  # 0..31
    r = f & 2047
    lo = LOG2_FRAC_TABLE[i]
    hi = LOG2_FRAC_TABLE[i + 1]
    return (e << 16) + lo + ((hi - lo) * r >> 11)


def _db_from_log2(l2_q16: int) -> int:
    """``round(100 * log10(2) * l2)`` = ``l2 * 30103 / 2^16 / 10 ...`` in 0.1 dB units."""
    # 100*log10(2) = 30.1029995...; Q16: 30.103 * 65536 = 1972838 -> use 1972839/2^32 scaling
    return (l2_q16 * 1972839 + (1 << 31)) >> 32 if l2_q16 >= 0 else -((-l2_q16 * 1972839 + (1 << 31)) >> 32)


def ratio_db_x10(num: int, den: int) -> int:
    """``round(100 * log10(num/den))`` in 0.1 dB, from the integer log2 routine."""
    if num <= 0 or den <= 0:
        return -9999
    return _db_from_log2(_log2_q16(num) - _log2_q16(den))


@dataclass
class FwAcqResult:
    k: int
    detected: bool  # metric >= threshold: the glonass.acquire rule (peak / second peak)
    detected_ptm: bool  # ptm >= PTM_THRESHOLD_Q8[n_blocks]: the non-saturating CFAR rule
    metric_q8: int  # peak / second, Q8
    ptm_q8: int  # peak / off-peak mean, Q8
    doppler_hz: int  # bin centre
    doppler_fine_hz: int  # 3-point interpolation across bins
    peak_idx: int
    code_phase_q16: int  # chips * 2^16 at ref_sample (coarse, peak bin only)
    code_phase_fine_q16: int  # with 3-point interpolation
    cn0_x10: int  # 0.1 dB-Hz
    ref_sample: int
    n_blocks: int
    input_power: int  # sum(re^2 + im^2) of block 0 (int8 values): AGC / dead-input check
    bins: list[BinSummary] = field(default_factory=list)

    @property
    def code_phase_chips(self) -> float:
        return self.code_phase_fine_q16 / 65536.0

    @property
    def metric(self) -> float:
        return self.metric_q8 / 256.0

    def __str__(self) -> str:
        flag = "ACQ " if self.detected else "  . "
        return (f"{flag}k={self.k:+d} metric={self.metric:5.2f} fd={self.doppler_fine_hz:+6d} Hz "
                f"phase={self.code_phase_chips:7.2f} chip C/N0={self.cn0_x10 / 10:5.1f} dB-Hz")


def _div_round(num: int, den: int) -> int:
    """``round(num / den)`` with halves away from zero, ``den > 0`` (C: acq_div_round)."""
    if num >= 0:
        return (num + den // 2) // den
    return -((-num + den // 2) // den)


def isqrt(x: int) -> int:
    """Floor square root of a non-negative integer (the C code uses a bit-by-bit routine
    with the same result)."""
    return math.isqrt(int(x))


def interp3_amp_q8(pm: int, p0: int, pp: int) -> int:
    """Peak offset from three *power* values, interpolating a parabola through their
    square roots (amplitudes). For the sinc Doppler response and the near-triangular
    code correlation the amplitude parabola is within 12 % of the true offset (< 0.03 bin
    bias); the power parabola is up to 31 % low."""
    return interp3_q8(isqrt(pm), isqrt(p0), isqrt(pp))


def interp3_q8(pm: int, p0: int, pp: int) -> int:
    """Parabolic peak offset ``(pp - pm) / (2 (2 p0 - pm - pp))`` in Q8, clamped to
    [-128, 127] (half a bin), 0 when the denominator is not positive."""
    den = 2 * (2 * p0 - pm - pp)
    if den <= 0:
        return 0
    num = (pp - pm) * 256
    # round half away from zero
    if num >= 0:
        v = (num + den // 2) // den
    else:
        v = -((-num + den // 2) // den)
    return max(-128, min(127, v))


def search(
    blocks: list[Block],
    k: int,
    fd_min_hz: int = -8000,
    fd_max_hz: int = 8000,
    step_hz: int = 500,
    p: AcqParams = P1024,
    threshold_q8: int = DEFAULT_THRESHOLD_Q8,
) -> FwAcqResult:
    """Search one channel over ``fd_min .. fd_max`` in ``step`` Hz (integers, exact multiples)."""
    if not blocks:
        raise ValueError("no blocks")
    if len(blocks) > MAX_BLOCKS:
        raise ValueError("too many blocks")
    if (fd_max_hz - fd_min_hz) % step_hz:
        raise ValueError("Doppler range must be a multiple of the step")
    n = p.n
    fds = list(range(fd_min_hz, fd_max_hz + 1, step_hz))
    if len(fds) > MAX_DOPPLER_BINS:
        raise ValueError("too many Doppler bins")
    bins = [summarize_bin(correlate_bin(blocks, fd, k, p), fd, p) for fd in fds]
    return finish(bins, blocks, k, p, threshold_q8)


def finish(bins: list[BinSummary], blocks: list[Block], k: int, p: AcqParams, threshold_q8: int,
           neighbours: tuple[int, int, int] | None = None) -> FwAcqResult:
    """Combine the per-bin summaries into the channel result (the C ``acq_finish``).

    ``neighbours`` = (pm, p0, pp) power at the peak position in the previous / peak / next
    Doppler bin, for the fine Doppler; ``search`` obtains them from the bin summaries
    (a neighbour's own peak is used when it lies within one bin of the global peak)."""
    n = p.n
    g = p.guard_bins
    best = max(range(len(bins)), key=lambda i: (bins[i].peak, -i))
    b = bins[best]
    # second peak: other bins contribute their own peak if it lies outside the guard
    # around the global peak position, else their own second
    second = b.second
    sum_out = 0
    for s in bins:
        d = (s.idx - b.idx) & (n - 1)
        if d > n // 2:
            d -= n
        cand = s.peak if abs(d) > g else s.second
        if cand > second:
            second = cand
        sum_out += s.sum_out
    n_out = len(bins) * (n - (2 * g + 1))
    mean_num = sum_out
    metric_q8 = (b.peak * 256) // second if second > 0 else 0x7FFFFFFF
    ptm_q8 = (b.peak * 256 * n_out) // mean_num if mean_num > 0 else 0x7FFFFFFF
    # C/N0: snr = peak/mean - 1 = (peak*n_out - sum_out) / sum_out ; T_coh = 1 ms -> +30 dB
    snr_num = b.peak * n_out - sum_out
    cn0_x10 = ratio_db_x10(snr_num, sum_out) + 300 if snr_num > 0 and sum_out > 0 else -9999

    # fine Doppler from the neighbours' peaks at (about) the same code phase
    def neigh(i):
        if 0 <= i < len(bins):
            s = bins[i]
            d = (s.idx - b.idx) & (n - 1)
            if d > n // 2:
                d -= n
            if abs(d) <= 1:
                return s.peak
        return 0
    if neighbours is None:
        neighbours = (neigh(best - 1), b.peak, neigh(best + 1))
    step = bins[1].fd_hz - bins[0].fd_hz if len(bins) > 1 else 0
    dq8 = interp3_amp_q8(*neighbours)
    fine_fd = b.fd_hz + (_div_round(step * dq8, 256) if step else 0)

    # fine code phase from the peak's neighbours (kept in the bin summary)
    cq8 = interp3_amp_q8(b.pm, b.peak, b.pp)
    coarse = code_phase_q16_from_lag(b.idx * 256, p)
    fine = code_phase_q16_from_lag(b.idx * 256 + cq8, p)
    n_blk = len(blocks)
    return FwAcqResult(
        k=k, detected=metric_q8 >= threshold_q8,
        detected_ptm=ptm_q8 >= PTM_THRESHOLD_Q8[min(n_blk, MAX_BLOCKS)],
        metric_q8=metric_q8, ptm_q8=ptm_q8,
        doppler_hz=b.fd_hz, doppler_fine_hz=int(fine_fd), peak_idx=b.idx,
        code_phase_q16=coarse, code_phase_fine_q16=fine, cn0_x10=cn0_x10,
        ref_sample=blocks[0].ref_sample, n_blocks=len(blocks),
        input_power=int(np.sum(blocks[0].re ** 2 + blocks[0].im ** 2)), bins=bins,
    )


def code_phase_q16_from_lag(lag_q8: int, p: AcqParams) -> int:
    """Correlation lag (array position, Q8) -> code phase at the grid origin, chips * 2^16:
    ``((N*256 - lag) mod N*256) * 511 * 2^16 / (N * 256)``, rounded."""
    n256 = p.n * 256
    lag = (n256 - lag_q8) % n256
    num = lag * CODE_CHIPS * 65536
    return (num + n256 // 2) // n256


# --------------------------------------------------------------------------
# Handoff helpers (integer, mirrored in C)
# --------------------------------------------------------------------------
def carrier_fcw_int(f_hz: int) -> int:
    """``round(f * 2^32 / 19.2e6)`` in int64 (mod 2^32), for integer Hz."""
    num = int(f_hz) * CARR_MOD
    den = 19_200_000
    v = (num + den // 2) // den if num >= 0 else -((-num + den // 2) // den)
    return v & CARR_MASK


def code_fcw_int(k: int, fd_hz: int) -> int:
    """``round(511000 * (1 + fd/f_k) * 2^32 / fs)`` = nominal + round(nominal * fd / f_k)``."""
    fk = int(round(channel_hz(k)))
    num = CODE_FCW_NOMINAL * int(fd_hz)
    v = (num + fk // 2) // fk if num >= 0 else -((-num + fk // 2) // fk)
    return CODE_FCW_NOMINAL + v


def propagate_code_phase(code_phase_q16: int, ref_sample: int, target_sample: int, k: int,
                         fd_hz: int) -> tuple[int, int]:
    """Code phase at ``ref_sample`` -> ``(chip, frac)`` correlator LOAD words at
    ``target_sample`` (>= ref), advancing with the Doppler-scaled code FCW in 2^-32 chip
    units exactly like the correlator NCO would."""
    u = (int(code_phase_q16) << 16) + int(target_sample - ref_sample) * code_fcw_int(k, fd_hz)
    u %= CODE_CHIPS << 32
    return u >> 32, u & 0xFFFFFFFF


def to_acquisition_result(r: FwAcqResult, at_sample: int | None = None):
    """Convert to :class:`glonass.acquire.AcquisitionResult` with the code phase referred
    to ``at_sample`` (default ``ref_sample``), so :meth:`glonass.track.ChannelInit.from_acquisition`
    and the reference tests can consume it."""
    from .acquire import AcquisitionResult

    phase = r.code_phase_fine_q16 / 65536.0
    if at_sample is not None:
        rate = CODE_RATE_HZ * (1.0 + r.doppler_fine_hz / channel_hz(r.k))
        phase = (phase + (at_sample - r.ref_sample) * rate / FS_HZ) % CODE_CHIPS
    return AcquisitionResult(k=r.k, detected=r.detected, metric=r.metric_q8 / 256.0,
                             doppler_hz=float(r.doppler_fine_hz), code_phase_chips=phase,
                             cn0_dbhz=r.cn0_x10 / 10.0, carrier_hz=channel_hz(r.k),
                             peak_to_mean=r.ptm_q8 / 256.0)


# --------------------------------------------------------------------------
# C table generation
# --------------------------------------------------------------------------
def c_tables_text(p: AcqParams) -> str:
    t = tables(p)
    n = p.n
    out = [
        f"/* Generated by glonass/acquire_fw_model.py: c_tables_text(AcqParams.for_n({n})). Do not edit. */",
        f"#ifndef ACQ_TABLES_{n}_H",
        f"#define ACQ_TABLES_{n}_H",
        "#include <stdint.h>",
        f"#define ACQ_TAB_LOG2N {p.log2n}",
        f"#define ACQ_TAB_BLK_SHIFT {p.blk_shift}",
        f"#define ACQ_TAB_ROT_AMP {p.rot_amp}",
        f"#define ACQ_TAB_CODE_SCALE {p.code_scale}",
        f"#define ACQ_TAB_MUL_SHIFT {p.mul_shift}",
        f"#define ACQ_TAB_FFT_SHIFT_MASK 0x{p.fft_shift_mask:x}u",
        f"#define ACQ_TAB_IFFT_SHIFT_MASK 0x{p.ifft_shift_mask:x}u",
        f"#define ACQ_TAB_GUARD_BINS {p.guard_bins}",
        "/* {mi, mq} for address {phase_idx[3:0], nibble[3:0]}: correlator_model.mixer_rom() */",
        "static const int8_t acq_mixer_rom[256][2] = {",
        _pairs(t.mixer),
        "};",
        f"/* W_k = round(32767 exp(-2 pi j k / N)), k = 0..N/2-1, (re, im) */",
        f"static const int16_t acq_twiddle[{n // 2}][2] = {{",
        _pairs(t.tw),
        "};",
        "/* 64-phase rotation LUT (cos, sin) at bin centres, amplitude ACQ_TAB_ROT_AMP */",
        "static const int8_t acq_rot_lut[64][2] = {",
        _pairs(t.rot),
        "};",
        "/* round(code_scale * conj(FFT(box-averaged replica))), (re, im) */",
        f"static const int16_t acq_code_spec[{n}][2] = {{",
        _pairs(t.code),
        "};",
        "#endif",
        "",
    ]
    return "\n".join(out)


def _pairs(arr: np.ndarray, per_line: int = 8) -> str:
    a = arr.reshape(-1, 2)
    items = [f"{{{int(r)},{int(i)}}}" for r, i in a]
    lines = []
    for i in range(0, len(items), per_line):
        lines.append("    " + ", ".join(items[i:i + per_line]) + ",")
    return "\n".join(lines)


def write_c_tables(path, p: AcqParams) -> None:
    from pathlib import Path

    Path(path).write_text(c_tables_text(p), encoding="utf-8", newline="\n")


__all__ = [
    "AcqParams", "P1024", "P2048", "Block", "BinSummary", "FwAcqResult",
    "decimate", "search", "finish", "correlate_bin", "fft16", "rotate_block",
    "multiply_code_spectrum", "summarize_bin", "code_doppler_shift_bins",
    "code_phase_q16_from_lag", "carrier_fcw_int", "code_fcw_int", "propagate_code_phase",
    "to_acquisition_result", "ratio_db_x10", "c_tables_text", "write_c_tables",
    "box_averaged_code", "twiddle_table", "rotation_lut", "code_spectrum_table", "tables",
    "ms_grid_offset", "bin_start",
]
