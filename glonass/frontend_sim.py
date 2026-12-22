"""Virtual MAX2769B front end: integer, bit-exact golden model of the FPGA generator.

This module is the reference that ``gateware/rtl/sim_frontend.v`` must match
sample for sample, and it doubles as a fast pure-software source of 2-bit captures for
end-to-end tests. Everything that reaches the output is integer arithmetic with fixed
widths; floats appear only in the helpers that turn physical quantities (Hz, chips,
dB-Hz) into register words, and in the scheduler's truth functions.

What it emits
-------------
Exactly what the MAX2769B emits in this design: zero-IF complex baseband at
fs = 19.2 MSPS, 2-bit sign/magnitude per I and Q, one 4-bit nibble per sample
``{I1, I0, Q1, Q0}`` (FW-7 order, ``glonass.capture_format``).

Per-sample data path (sample index ``n``; every channel ``c`` in parallel)
-------------------------------------------------------------------------
::

    addr_c   = P_c[31:22] XOR (bpsk_c << 9)             bpsk_c = CODE[Ci_c] XOR sym_c
    I_c      = en_c * A_c * COS[addr_c]                  COS/SIN: 1024 x 9-bit signed
    Q_c      = en_c * A_c * SIN[addr_c]
    x_I      = sum_c I_c + noise_en * (nI(n) << 6)       (same for Q)
    I1 = x_I < 0 ;  I0 = (x_I > T) or (x_I < -T)         T = THRESH register

BPSK by code chip and navigation symbol is a half-cycle rotation of the table address
(cos(t+pi) = -cos t), so it costs nothing and is exact.

Channel registers and widths (why these widths: see ``WIDTH_JUSTIFICATION`` below)
-------------------------------------------------------------------------------
fast (advance every sample):
    P   32 b   carrier phase, cycles * 2^32 (wraps)
    Cf  36 b   code phase fraction, chips * 2^36
    Ci   9 b   code chip index 0..510
    E    4 b   code-epoch count within the 10 ms symbol, 0..9
    sym  1 b   current navigation symbol (0 -> +1, 1 -> -1)
    A   16 b   amplitude (unsigned);  en 1 b
    Fi  32 b   instantaneous carrier frequency = F >> 20 (signed, cycles/sample * 2^32)
    CRi 36 b   instantaneous code rate = CR >> 28 (chips/sample * 2^36, < 1 chip/sample)
slow (updated once every 16 samples, the channel's "tick"):
    F   52 b signed  carrier frequency, cycles/sample * 2^52
    RF  24 b signed  carrier frequency rate: added to F every tick
    CR  64 b         code rate, chips/sample * 2^64 (must stay < 2^63, i.e. < 0.5 chip/sample)
    CRR 24 b signed  code rate-rate: added to CR every tick

Sample-by-sample semantics (the contract the RTL implements)
------------------------------------------------------------
For each sample n, for each channel c, in this order:

1. TICK. If n >= 1 and n = c (mod 16): if a pending record for c has reached its slow
   apply point (see records), load F/RF (mask FREQ) and/or CR/CRR (mask CRATE) from
   it; groups not loaded advance: F += RF (52-bit wrap), CR += CRR (64-bit wrap). Then
   Fi = F >> 20, CRi = CR >> 28 (arithmetic / logical shift).
2. FAST APPLY. If the pending record for c has apply_at == n: load P (PHASE); Ci, Cf,
   E, sym (CODE); A, en (AMP).
3. OUTPUT sample n from P, Ci, sym, A, en (formula above).
4. ADVANCE. P += Fi (mod 2^32). {carry, Cf} = Cf + CRi. If carry: Ci += 1, and if Ci
   was 510 it wraps to 0 = a CODE EPOCH. On an epoch E += 1; if E was 9 it wraps to 0
   = a SYMBOL BOUNDARY: sym <- next symbol popped from the channel FIFO (if the FIFO
   is empty sym holds and the channel's UNDERFLOW flag is set).

So the first sample of every code period is chip 0, and a new symbol starts exactly on
the first sample of chip 0 of every 10th code epoch -- data stays aligned to code by
construction, and ``E`` sets where in the 10 ms symbol grid the code currently is.

Register updates (records) -- sample-exact
------------------------------------------
Firmware never writes live channel state. It pushes 11-word RECORDS into a 16-deep
FIFO. The head record becomes "pending"; its fast groups (PHASE, CODE, AMP) take effect
at step 2 of sample ``apply_at``; its slow groups (FREQ, CRATE) take effect at step 1 of
the first tick of that channel at or after ``apply_at`` (``e = apply_at + ((ch -
apply_at) mod 16)``, e >= 1). When both parts are done the next record becomes
pending. So output depends only on apply_at, never on when firmware wrote the words.
Rules: records in FIFO order must have apply_at >= completion of the previous record
+ 16 samples (completion = the later of apply_at and e); spacing records >= 32 samples
apart satisfies this always. Aligning apply_at = ch (mod 16) makes FREQ/CRATE take
effect on the very same sample as PHASE/CODE (the scheduler does this). apply_at >= 1
(the RTL loads the fast groups in the write-back of sample apply_at - 1), and the 11th
word must be written before sample apply_at - 16 is generated (fetch takes <= 13
clocks). A record that the hardware could only apply late is applied at the next
opportunity and sets STATUS.LATE; the model does not model lateness.

Symbol FIFOs
------------
Per channel the hardware holds two words of 1..16 symbols (SYM_PUSH carries
``{ch, count-1, 16 symbol bits, bit 0 first}``); pushes land in the tail word, which
moves to the head when the head empties. A symbol boundary pops the head's next bit.
The model keeps a plain per-symbol queue (``push_symbols``): identical output as long as
at most two words are queued and a word is pushed >= SYM_GUARD samples before the
boundary that needs it (``_pop_symbol`` raises on such a race). Empty FIFO at a boundary:
the symbol holds and the channel's UNDERFLOW flag sets (model: ``underflow[c]``).

Noise
-----
Two independent Fibonacci LFSRs over primitive trinomials (I: x^521+x^168+1, Q:
x^607+x^273+1 -- both degrees are Mersenne-prime exponents, so irreducible =>
primitive; checked in tests), each leaping 64 bits per sample. The 64 new bits form
four 16-bit uniforms; ``n = u0+u1+u2+u3 - 131070`` (Irwin-Hall, K = 4), scaled << 6.
sigma = 64 * sqrt(4 * (2^32 - 1) / 12) = 2 421 583 in sum units. The quantiser only
cares about the pdf near 0 and near +/-T (~0.97 sigma), where IH4 is within a few % of
Gaussian: see :func:`quantiser_efficiency` (IH4 vs true Gaussian, both at the AGC
threshold): f(0)*sigma = 0.385 vs 0.399, f(T)*sigma = 0.249 vs 0.249, T/sigma = 0.997 vs
0.970, weak-signal 2-bit loss 0.70 dB vs 0.55 dB (the textbook 4-level figure, e.g.
Kaplan & Hegarty, Understanding GPS 2nd ed. sec. 5.12; Chang 1982). The extra 0.15 dB is
the price of a cheap CLT source and is far below any tolerance a receiver test uses.
The lattice step (sigma/37838) is 3 orders of magnitude below the weakest useful signal
per sample, so the quantiser's weak-signal response stays linear (no hard-limiting).

Known limitation -- higher-order structure: an LFSR's bits obey its linear recurrence
(and that of p(x)^2 = x^(2L) + x^(2k) + 1, p^4, ...), so products of *three* noise
samples at a few specific lag pairs are not zero-mean. Measured over 4M samples (z =
normalised noise, E[z_n z_(n-a) z_(n-b)]): I at (11, 16) = -0.017 (34 sigma), (11, 17)
= -0.007; Q at (5, 9) = -0.023, (6, 10) = -0.012, (5, 10) = -0.012; everything else
at chance level. Pairwise statistics (auto- and I/Q cross-correlation of levels, sign
and magnitude bits, lags 1..199) are at chance level, so linear correlators, C/N0
estimators and anything second-order are unaffected; do not use this noise to test
higher-order-statistics algorithms.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Callable, Sequence

import numpy as np

from .capture_format import (
    AGC_MAGNITUDE_DENSITY,
    BIT_I0,
    BIT_I1,
    BIT_Q0,
    BIT_Q1,
    pack_nibbles,
)
from .code import CODE_BITS
from .constants import CODE_CHIPS

# --------------------------------------------------------------------------
# Fixed parameters (the RTL include file is generated from these)
# --------------------------------------------------------------------------
FS_HZ = 19.2e6
N_CH_DEFAULT = 12
N_CH_MAX = 16

P_BITS = 32
F_FRAC = 20
F_BITS = P_BITS + F_FRAC  # 52
RF_BITS = 24
CF_BITS = 36
CR_FRAC = 28
CR_BITS = CF_BITS + CR_FRAC  # 64
CRR_BITS = 24
A_BITS = 16
TICK = 16

TRIG_ADDR_BITS = 10
TRIG_SIZE = 1 << TRIG_ADDR_BITS
TRIG_AMP = 255  # table peak; entries are 9-bit signed

NOISE_K = 4
NOISE_UBITS = 16
NOISE_SHIFT = 6
NOISE_OFFSET = NOISE_K * ((1 << NOISE_UBITS) - 1) // 2  # 131070
LFSR_I = (521, 168)
LFSR_Q = (607, 273)
LFSR_LEAP = NOISE_K * NOISE_UBITS  # 64 bits per sample
DEFAULT_SEED_I = 0x1234_5678
DEFAULT_SEED_Q = 0x9ABC_DEF0
SEED_GOLDEN = 0x9E37_79B9

SUM_BITS = 30  # signed width of x_I / x_Q in the RTL (12 * 2^24.0 + 2^23 < 2^29)
THRESH_BITS = 29

SYM_FIFO_DEPTH = 16
REC_FIFO_DEPTH = 16
REC_WORDS = 11
REC_MIN_GAP = 16  # samples between one record's completion and the next apply_at
SYM_GUARD = 64  # a symbol pushed at sample s is usable at a boundary m >= s + SYM_GUARD

# record masks (word 1 bits [8:4])
M_PHASE = 1 << 0
M_CODE = 1 << 1
M_FREQ = 1 << 2
M_CRATE = 1 << 3
M_AMP = 1 << 4
M_FAST = M_PHASE | M_CODE | M_AMP
M_SLOW = M_FREQ | M_CRATE
M_ALL = M_FAST | M_SLOW

_MASK = lambda b: (1 << b) - 1  # noqa: E731

WIDTH_JUSTIFICATION = """
Update interval N = fs/update_hz = 1.92e6 samples at 10 Hz; boundaries are tick-aligned
so an interval is Q = N/16 = 120000 ticks.

* Carrier: generated phase advance over an interval = 16 * sum_i floor((F + i*RF)/2^20)
  LSB of P (2^-32 cycle). When the fractional parts of F + i*RF cover a full unit
  (|RF|*Q >= 2^20; the scheduler dithers RF up to min_rf = 2^20 // Q + 1 = 9 when the
  true curvature is smaller) the sum takes every multiple of 16 as F moves, so the
  boundary lands within a few tens of LSB of round(truth * 2^32) (20-min tests: <= ~112
  LSB = 2.6e-8 cycle). Without dither the resolution is N LSB = 4.5e-4 cycle -- still
  100x inside the 0.05 cycle budget, so 32 bits of phase is plenty. RF (LSB 5.1 mHz/s,
  range +/-43 kHz/s) follows a 0.2 m/s^2 range acceleration (1.07 Hz/s) to 0.5 %.
* Code: same algebra with 2^-36 chip LSB: boundary within ~8 LSB = 1.2e-10 chip of
  round(truth * 2^36); even undithered the resolution N * 2^-36 = 2.8e-5 chip is 36x
  inside 0.001 chip. NF = 36 makes the per-sample rate exact to 1.5e-11 chip/sample
  (free-running drift of a held rate < 3e-5 chip/s). CR carries 28 more fractional bits
  (CR is 64 bits, wraps mod 2^64, must stay < 2^63) so CRR has LSB fs^2/16/2^64 =
  1.25e-6 chip/s^2 (range +/-10.5 chip/s^2) and follows the physical code-rate
  curvature (0.2 m/s^2 -> 3.4e-4 chip/s^2 = 272 LSB) to 0.4 %. The code is therefore
  always in the dithered regime (min_crr = 2^28 // Q + 1 = 2238 LSB).
* What the boundary figures mean: they are measured against the float64 truth, whose own
  resolution at t = 1200 s is ~1e-7 chip (code phase ~6e8 chips) and ~5e-7..1e-6 cycle
  (k = 6 baseband carrier phase ~4e9 cycles). So "1e-10 chip / 1e-8 cycle" shows that
  the scheduler reproduces the (rounded) float truth, not physical accuracy beyond
  float64; physically the generator is as good as the truth it is given. (When the truth
  is coarser than 16 LSB the boundary hit is often exact, i.e. 0 LSB.)
* Interior error. Fi = F >> 20 is a staircase in steps of 2^-32 cycle/sample (CRi:
  2^-36 chip/sample). In the dithered regime the staircase takes one or two unit steps
  inside an interval that a nearly-linear truth does not have; one unit step at mid
  interval departs from the chord (both ends are hit) by N * 2^-32 / 4 = 1.12e-4 cycle
  (code: N * 2^-36 / 4 = 7.0e-6 chip). The truth's jerk term adds ~1e-9 chip. Measured
  over 20 minutes with dither engaged (range curvature crossing zero):
  1.13e-4 cycle, 7.0e-6 chip; undithered carrier (|RF| >= 73): ~8e-6 cycle.
  Budgets: 0.05 cycle, 0.001 chip. Tests: tests/test_frontend_sim.py::
  test_scheduler_20min and ::test_scheduler_20min_dither.
"""


# --------------------------------------------------------------------------
# Tables
# --------------------------------------------------------------------------
def _trig_tables() -> tuple[np.ndarray, np.ndarray]:
    a = np.arange(TRIG_SIZE, dtype=np.float64)
    ang = 2.0 * np.pi * (a + 0.5) / TRIG_SIZE  # bin centres: no half-bin phase bias
    cos = np.rint(TRIG_AMP * np.cos(ang)).astype(np.int64)
    sin = np.rint(TRIG_AMP * np.sin(ang)).astype(np.int64)
    return cos, sin


COS_LUT, SIN_LUT = _trig_tables()
COS_LUT.flags.writeable = False
SIN_LUT.flags.writeable = False
CODE_ROM = np.asarray(CODE_BITS, dtype=np.int64)  # 511 entries, 0/1


# --------------------------------------------------------------------------
# Noise: leaped trinomial LFSRs -> Irwin-Hall(4) integers
# --------------------------------------------------------------------------
def lfsr_seed_bits(seed: int, length: int) -> np.ndarray:
    """Initial LFSR state s[0..L-1]: 32-bit word 0 is ``seed ^ 0x9E3779B9`` and word
    w >= 1 is the constant ``(w+1)*0x9E3779B9`` (bit b of word w -> s[32w+b]). Only
    word 0 depends on the seed so that in hardware every other state bit reloads from a
    constant via the flip-flop's synchronous set/reset (free) -- different seeds still
    give different (astronomically far apart) phases of the same m-sequence. Never
    all-zero (the constant words are non-zero)."""
    nw = (length + 31) // 32
    bits = np.zeros(nw * 32, dtype=np.uint8)
    sh = np.arange(32, dtype=np.uint64)
    for w in range(nw):
        v = ((seed if w == 0 else 0) ^ (((w + 1) * SEED_GOLDEN) & 0xFFFFFFFF)) & 0xFFFFFFFF
        bits[32 * w : 32 * w + 32] = ((np.uint64(v) >> sh) & np.uint64(1)).astype(np.uint8)
    return bits[:length]


class NoiseGen:
    """Bit sequence s[t+L] = s[t+k] ^ s[t]; sample n uses s[L+64n .. L+64n+63].

    In hardware the register R holds s[64n .. 64n+L+63]; R[L+16i+b] is bit b of
    uniform i; the step is R <- {R[64+k+j] ^ R[64+j] for j<64, R[W-1:64]}.
    """

    def __init__(self, length: int, tap: int, seed: int):
        if length - tap < 2 * LFSR_LEAP:
            raise ValueError("need L - k >= 128 for a 2-level 64-bit leap")
        self.L, self.k = length, tap
        self.state = lfsr_seed_bits(seed, length)  # s[64n .. 64n+L-1]

    def uniforms(self, count: int) -> np.ndarray:
        """(count, 4) int64 uniforms for the next ``count`` samples; advances."""
        L, k = self.L, self.k
        total = L + LFSR_LEAP * count
        arr = np.empty(total, dtype=np.uint8)
        arr[:L] = self.state
        blk = L - k
        t = 0
        while t + L < total:
            e = min(blk, total - L - t)
            np.bitwise_xor(arr[t + k : t + k + e], arr[t : t + e], out=arr[t + L : t + L + e])
            t += e
        bits = arr[L:].reshape(count, NOISE_K, NOISE_UBITS).astype(np.int64)
        u = bits @ (np.int64(1) << np.arange(NOISE_UBITS, dtype=np.int64))
        self.state = arr[LFSR_LEAP * count : LFSR_LEAP * count + L].copy()
        return u

    def noise(self, count: int) -> np.ndarray:
        """Centred integer noise (before the << NOISE_SHIFT), int64."""
        return self.uniforms(count).sum(axis=1) - NOISE_OFFSET


def noise_pmf() -> tuple[np.ndarray, np.ndarray]:
    """Exact pmf of ``u0+u1+u2+u3 - 131070`` (values, probabilities)."""
    from scipy.signal import fftconvolve

    u = np.full(1 << NOISE_UBITS, 1.0 / (1 << NOISE_UBITS))
    p = u
    for _ in range(NOISE_K - 1):
        p = fftconvolve(p, u)
    p = np.clip(p, 0.0, None)
    p /= p.sum()
    vals = np.arange(p.size, dtype=np.int64) - NOISE_OFFSET
    return vals, p


NOISE_SIGMA_UNITS = math.sqrt(NOISE_K * ((1 << (2 * NOISE_UBITS)) - 1) / 12.0)  # before shift
NOISE_SIGMA = NOISE_SIGMA_UNITS * (1 << NOISE_SHIFT)  # in sum units


def default_threshold(density: float = AGC_MAGNITUDE_DENSITY) -> int:
    """THRESH that makes a fraction ``density`` of noise-only samples set the magnitude
    bit (MAX2769B GAINREF 170/512). Placed mid-way between noise lattice points."""
    vals, p = noise_pmf()
    d = np.abs(vals)
    # P(|n| > m) for integer m
    order = np.argsort(d)
    ds, ps = d[order], p[order]
    cum = np.cumsum(ps)
    # tail(m) = 1 - P(|n| <= m)
    uniq, idx = np.unique(ds, return_index=True)
    last = np.r_[idx[1:] - 1, ds.size - 1]
    tail = 1.0 - cum[last]
    m = int(uniq[np.argmin(np.abs(tail - density))])
    return (m << NOISE_SHIFT) + (1 << (NOISE_SHIFT - 1))


DEFAULT_THRESH = 2_415_200  # == default_threshold(); pinned so import stays cheap (tested)


def quantiser_efficiency(pdf: str = "ih4", density: float = AGC_MAGNITUDE_DENSITY) -> dict:
    """Weak-signal SNR efficiency of the {+/-1,+/-3} quantiser with the magnitude
    threshold at the AGC density. eta = (dE[q]/ds)^2 sigma^2 / Var(q); loss = -10 log eta.

    dE[q(n+s)]/ds at s = 0 is the sum of level jumps times the pdf there: jump 2 at 0,
    jumps 2 at +/-T -> g = 2 f(0) + 4 f(T). Var(q) = 1 + 8 p (p = density).
    """
    if pdf == "gauss":
        from scipy.stats import norm

        t = norm.isf(density / 2.0)
        f0, ft = norm.pdf(0.0), norm.pdf(t)
        sigma = 1.0
        p = density
    elif pdf == "ih4":
        vals, pm = noise_pmf()
        sigma = NOISE_SIGMA_UNITS
        thr = DEFAULT_THRESH / (1 << NOISE_SHIFT)
        # pdf per unit = pmf at the nearest lattice point
        f0 = pm[NOISE_OFFSET]
        ft = pm[NOISE_OFFSET + int(round(thr))]
        p = float(pm[np.abs(vals) > thr].sum())
        t = thr / sigma
    else:
        raise ValueError(pdf)
    g = 2.0 * f0 + 4.0 * ft
    eta = (g * sigma) ** 2 / (1.0 + 8.0 * p)
    return {"eta": eta, "loss_db": -10.0 * math.log10(eta), "t_over_sigma": t, "density": p,
            "f0_sigma": f0 * sigma, "fT_sigma": ft * sigma}


def amplitude_for_cn0(cn0_dbhz: float, fs: float = FS_HZ) -> int:
    """Amplitude word giving ``cn0_dbhz`` against the generator's own noise.

    Same convention as ``glonass.simulate``: complex amplitude sqrt(C/N0 / fs) against
    unit complex noise power. Here the per-axis noise sigma is NOISE_SIGMA and the
    complex signal magnitude is A * 255, so A = sqrt(C/N0/fs) * sqrt(2) * sigma / 255.
    """
    a = math.sqrt(10.0 ** (cn0_dbhz / 10.0) / fs) * math.sqrt(2.0) * NOISE_SIGMA / TRIG_AMP
    return int(min(max(round(a), 0), _MASK(A_BITS)))


def cn0_for_amplitude(a: int, fs: float = FS_HZ) -> float:
    r = a * TRIG_AMP / (math.sqrt(2.0) * NOISE_SIGMA)
    return 10.0 * math.log10(r * r * fs)


# --------------------------------------------------------------------------
# Register-word helpers
# --------------------------------------------------------------------------
def freq_word(f_hz: float, fs: float = FS_HZ) -> int:
    """Carrier F (52-bit signed, cycles/sample * 2^52) for a baseband frequency."""
    return int(round(f_hz / fs * (1 << F_BITS)))


def freq_rate_word(fdot_hz_s: float, fs: float = FS_HZ) -> int:
    """RF for a frequency rate in Hz/s (added to F every 16 samples)."""
    return int(round(fdot_hz_s / fs / fs * TICK * (1 << F_BITS)))


def code_rate_word(chips_per_s: float, fs: float = FS_HZ) -> int:
    return int(round(chips_per_s / fs * (1 << CR_BITS)))


def code_rate_rate_word(chips_per_s2: float, fs: float = FS_HZ) -> int:
    return int(round(chips_per_s2 / fs / fs * TICK * (1 << CR_BITS)))


def _wrap_signed(v: int, bits: int) -> int:
    v &= _MASK(bits)
    return v - (1 << bits) if v >> (bits - 1) else v


@dataclass
class Record:
    """One sample-exact register update (11 bus words). See module docstring."""

    apply_at: int
    ch: int
    mask: int
    P: int = 0
    Cf: int = 0
    Ci: int = 0
    E: int = 0
    sym: int = 0
    A: int = 0
    en: int = 0
    F: int = 0
    RF: int = 0
    CR: int = 0
    CRR: int = 0

    def validate(self) -> None:
        if not 0 <= self.ch < N_CH_MAX:
            raise ValueError("ch out of range")
        if not 0 <= self.Ci < CODE_CHIPS:
            raise ValueError("Ci must be 0..510")
        if not 0 <= self.E < 10:
            raise ValueError("E must be 0..9")
        if not 0 <= self.A <= _MASK(A_BITS):
            raise ValueError("A out of range")
        if not -(1 << (F_BITS - 1)) <= self.F < (1 << (F_BITS - 1)):
            raise ValueError("F out of range")
        if not -(1 << (RF_BITS - 1)) <= self.RF < (1 << (RF_BITS - 1)):
            raise ValueError("RF out of range")
        if not 0 <= self.CR < (1 << (CR_BITS - 1)):
            raise ValueError("CR out of range")
        if not -(1 << (CRR_BITS - 1)) <= self.CRR < (1 << (CRR_BITS - 1)):
            raise ValueError("CRR out of range")
        if not 0 <= self.Cf < (1 << CF_BITS):
            raise ValueError("Cf out of range")

    def to_words(self) -> list[int]:
        self.validate()
        w = [0] * REC_WORDS
        w[0] = self.apply_at & 0xFFFFFFFF
        w[1] = (
            (self.ch & 0xF)
            | ((self.mask & 0x1F) << 4)
            | ((self.en & 1) << 9)
            | ((self.sym & 1) << 10)
            | ((self.E & 0xF) << 11)
            | ((self.Ci & 0x1FF) << 15)
        )
        w[2] = self.P & 0xFFFFFFFF
        w[3] = self.Cf & 0xFFFFFFFF
        w[4] = ((self.Cf >> 32) & 0xF) | ((self.A & 0xFFFF) << 16)
        f = self.F & _MASK(F_BITS)
        w[5] = f & 0xFFFFFFFF
        w[6] = f >> 32
        w[7] = self.RF & _MASK(RF_BITS)
        w[8] = self.CR & 0xFFFFFFFF
        w[9] = self.CR >> 32
        w[10] = self.CRR & _MASK(CRR_BITS)
        return w

    @classmethod
    def from_words(cls, w: Sequence[int], sample_hi: int = 0) -> "Record":
        return cls(
            apply_at=(sample_hi << 32) | w[0],
            ch=w[1] & 0xF,
            mask=(w[1] >> 4) & 0x1F,
            en=(w[1] >> 9) & 1,
            sym=(w[1] >> 10) & 1,
            E=(w[1] >> 11) & 0xF,
            Ci=(w[1] >> 15) & 0x1FF,
            P=w[2],
            Cf=w[3] | ((w[4] & 0xF) << 32),
            A=(w[4] >> 16) & 0xFFFF,
            F=_wrap_signed(w[5] | ((w[6] & 0xFFFFF) << 32), F_BITS),
            RF=_wrap_signed(w[7], RF_BITS),
            CR=w[8] | (w[9] << 32),
            CRR=_wrap_signed(w[10], CRR_BITS),
        )

    def slow_sample(self) -> int:
        """First tick of this channel at or after apply_at (where FREQ/CRATE load)."""
        e = self.apply_at + ((self.ch - self.apply_at) % TICK)
        return e + TICK if e < 1 else e

    def completion(self) -> int:
        c = -1
        if self.mask & M_FAST:
            c = max(c, self.apply_at)
        if self.mask & M_SLOW:
            c = max(c, self.slow_sample())
        return self.apply_at if c < 0 else c

    def as_tuple(self) -> tuple[int, int, dict]:
        d = {"mask": self.mask}
        if self.mask & M_PHASE:
            d["P"] = self.P
        if self.mask & M_CODE:
            d.update(Ci=self.Ci, Cf=self.Cf, E=self.E, sym=self.sym)
        if self.mask & M_AMP:
            d.update(A=self.A, en=self.en)
        if self.mask & M_FREQ:
            d.update(F=self.F, RF=self.RF)
        if self.mask & M_CRATE:
            d.update(CR=self.CR, CRR=self.CRR)
        return (self.apply_at, self.ch, d)


def static_channel_record(
    ch: int,
    apply_at: int,
    k: int,
    doppler_hz: float = 0.0,
    code_phase_chips: float = 0.0,
    carrier_phase_cycles: float = 0.0,
    cn0_dbhz: float = 45.0,
    epoch: int = 0,
    sym: int = 0,
    fs: float = FS_HZ,
) -> Record:
    """A full (all-mask) record for a constant-Doppler channel.

    ``code_phase_chips`` / ``carrier_phase_cycles`` are the values at sample
    ``apply_at``. Choose ``apply_at = ch (mod 16)`` so the frequency loads on the same
    sample as the phase (otherwise F is still the old value until the next tick).
    """
    from .constants import CODE_RATE_HZ, L1_BASE_HZ, L1_CHANNEL_SPACING_HZ

    f_rf = L1_BASE_HZ + k * L1_CHANNEL_SPACING_HZ
    f_bb = k * L1_CHANNEL_SPACING_HZ + doppler_hz
    u = int(round((code_phase_chips % CODE_CHIPS) * (1 << CF_BITS)))
    ci, cf = divmod(u, 1 << CF_BITS)
    ci %= CODE_CHIPS
    return Record(
        apply_at=apply_at,
        ch=ch,
        mask=M_ALL,
        P=int(round((carrier_phase_cycles % 1.0) * (1 << P_BITS))) & _MASK(P_BITS),
        Ci=ci,
        Cf=cf,
        E=epoch % 10,
        sym=sym & 1,
        A=amplitude_for_cn0(cn0_dbhz, fs),
        en=1,
        F=freq_word(f_bb, fs),
        RF=0,
        CR=code_rate_word(CODE_RATE_HZ * (1.0 + doppler_hz / f_rf), fs),
        CRR=0,
    )


# --------------------------------------------------------------------------
# The generator model
# --------------------------------------------------------------------------
@dataclass
class ChannelState:
    P: int = 0
    Cf: int = 0
    Ci: int = 0
    E: int = 0
    sym: int = 0
    A: int = 0
    en: int = 0
    F: int = 0
    RF: int = 0
    CR: int = 0
    CRR: int = 0

    @property
    def Fi(self) -> int:
        return self.F >> F_FRAC

    @property
    def CRi(self) -> int:
        return self.CR >> CR_FRAC

    @property
    def code_phase_int(self) -> int:
        """Ci * 2^36 + Cf: code phase within the period, 2^-36 chip units."""
        return (self.Ci << CF_BITS) | self.Cf


class FrontendSim:
    """Bit-exact model. ``run(n)`` returns the next ``n`` nibbles.

    ``self.n`` is the index of the next sample; ``self.ch[c]`` is channel state
    *before* step 1 (tick) of sample ``self.n``.
    """

    def __init__(
        self,
        n_ch: int = N_CH_DEFAULT,
        seed_i: int = DEFAULT_SEED_I,
        seed_q: int = DEFAULT_SEED_Q,
        thresh: int = DEFAULT_THRESH,
        noise_en: bool = True,
    ):
        if not 1 <= n_ch <= N_CH_MAX:
            raise ValueError("n_ch must be 1..16")
        self.n_ch = n_ch
        self.seed_i, self.seed_q = seed_i, seed_q
        self.thresh = thresh
        self.noise_en = noise_en
        self.soft_reset()

    # -- control ---------------------------------------------------------
    def soft_reset(self) -> None:
        self.n = 0
        self.ch = [ChannelState() for _ in range(self.n_ch)]
        self.events: list[list[tuple[int, int, Record]]] = [[] for _ in range(self.n_ch)]
        self.sym_fifo: list[list[tuple[int, int]]] = [[] for _ in range(self.n_ch)]
        self.sym_rd = [0] * self.n_ch
        self.underflow = [False] * self.n_ch
        self.boundaries: list[list[int]] = [[] for _ in range(self.n_ch)]  # symbol-boundary samples
        self._last_completion: int | None = None
        self.noise_i = NoiseGen(*LFSR_I, self.seed_i)
        self.noise_q = NoiseGen(*LFSR_Q, self.seed_q)
        self._noise_valid = True

    def push_record(self, rec: Record) -> None:
        rec.validate()
        if rec.ch >= self.n_ch:
            raise ValueError(f"record for channel {rec.ch} but n_ch={self.n_ch}")
        if rec.apply_at < max(self.n, 1):
            raise ValueError(f"record apply_at={rec.apply_at} is in the past (n={self.n}; apply_at >= 1)")
        if self._last_completion is not None and rec.apply_at < self._last_completion + REC_MIN_GAP:
            raise ValueError(
                f"record apply_at={rec.apply_at} too close to previous record completion "
                f"{self._last_completion} (need >= {REC_MIN_GAP} samples)"
            )
        self._last_completion = rec.completion()
        ev = self.events[rec.ch]
        if rec.mask & M_SLOW:
            ev.append((rec.slow_sample(), 0, rec))
        if rec.mask & M_FAST:
            ev.append((rec.apply_at, 1, rec))
        ev.sort(key=lambda t: (t[0], t[1]))

    def push_symbols(self, ch: int, bits, at_sample: int | None = None) -> None:
        at = self.n if at_sample is None else int(at_sample)
        for b in np.asarray(bits, dtype=np.int64).ravel():
            self.sym_fifo[ch].append((int(b) & 1, at))

    def flush_symbols(self, ch: int) -> None:
        self.sym_rd[ch] = len(self.sym_fifo[ch])

    # -- per-sample events ---------------------------------------------
    def _take(self, c: int, s: int, kind: int) -> Record | None:
        ev = self.events[c]
        for i, (t, k, r) in enumerate(ev):
            if t == s and k == kind:
                del ev[i]
                return r
            if t > s:
                break
        return None

    def _at_sample(self, c: int, s: int) -> None:
        st = self.ch[c]
        slow = self._take(c, s, 0)
        if s >= 1 and (s - c) % TICK == 0:
            if slow is not None and slow.mask & M_FREQ:
                st.F, st.RF = slow.F, slow.RF
            else:
                st.F = _wrap_signed(st.F + st.RF, F_BITS)
            if slow is not None and slow.mask & M_CRATE:
                st.CR, st.CRR = slow.CR, slow.CRR
            else:
                st.CR = (st.CR + st.CRR) & _MASK(CR_BITS)
        elif slow is not None:  # pragma: no cover - slow_sample() is always a tick
            raise AssertionError("slow event off a tick")
        fast = self._take(c, s, 1)
        if fast is not None:
            if fast.mask & M_PHASE:
                st.P = fast.P
            if fast.mask & M_CODE:
                st.Ci, st.Cf, st.E, st.sym = fast.Ci, fast.Cf, fast.E, fast.sym
            if fast.mask & M_AMP:
                st.A, st.en = fast.A, fast.en

    def _pop_symbol(self, c: int, m: int, cur: int) -> int:
        """Symbol boundary at sample m: pop if available, else hold + underflow."""
        self.boundaries[c].append(m)
        q, i = self.sym_fifo[c], self.sym_rd[c]
        if i < len(q):
            bit, at = q[i]
            if at + SYM_GUARD <= m:
                self.sym_rd[c] = i + 1
                return bit
            if at <= m:
                raise ValueError(f"ch{c}: symbol pushed at {at} races the boundary at {m}")
        self.underflow[c] = True
        return cur

    # -- segment: no events strictly inside [s0, s1) ----------------------
    def _segment(self, c, s0, s1, sI, sQ, off, want_output, dbg):
        st = self.ch[c]
        m = np.arange(s0, s1, dtype=np.int64)
        tk = (m - c) // TICK - (s0 - c) // TICK  # ticks in (s0, m]
        f_m = st.F + st.RF * tk
        f_m = ((f_m + (1 << (F_BITS - 1))) & _MASK(F_BITS)) - (1 << (F_BITS - 1))
        fi = f_m >> F_FRAC
        cr_m = st.CR + st.CRR * tk
        if cr_m.min() < 0 or cr_m.max() >= (1 << (CR_BITS - 1)):
            raise ValueError("code rate left [0, 0.5) chip/sample (64-bit CR wrap not modelled)")
        cri = cr_m >> CR_FRAC
        cp = np.cumsum(fi)
        cu = np.cumsum(cri)
        L = s1 - s0
        p_m = (st.P + np.concatenate(([0], cp[:-1]))) & _MASK(P_BITS)
        u = st.Cf + np.concatenate(([0], cu[:-1]))
        ci_tot = st.Ci + (u >> CF_BITS)
        ci_m = ci_tot % CODE_CHIPS
        e_tot = st.E + ci_tot // CODE_CHIPS
        nsym = e_tot // 10
        # state at s1 (before tick(s1))
        u_end = st.Cf + int(cu[-1])
        ci_tot_end = st.Ci + (u_end >> CF_BITS)
        e_tot_end = st.E + ci_tot_end // CODE_CHIPS
        nb_end = e_tot_end // 10
        vals = [st.sym]
        for j in range(1, nb_end + 1):
            idx = int(np.searchsorted(nsym, j))  # idx == L -> boundary at sample s1
            vals.append(self._pop_symbol(c, s0 + idx, vals[-1]))
        sym_m = np.asarray(vals, dtype=np.int64)[nsym]
        if want_output and st.en and st.A:
            bpsk = CODE_ROM[ci_m] ^ sym_m
            addr = ((p_m >> (P_BITS - TRIG_ADDR_BITS)) & (TRIG_SIZE - 1)) ^ (bpsk << (TRIG_ADDR_BITS - 1))
            sI[off : off + L] += st.A * COS_LUT[addr]
            sQ[off : off + L] += st.A * SIN_LUT[addr]
        if dbg is not None:
            dbg["P"][c].append(p_m)
            dbg["Ci"][c].append(ci_m)
            dbg["Cf"][c].append(u & _MASK(CF_BITS))
            dbg["E"][c].append(e_tot % 10)
            dbg["sym"][c].append(sym_m)
            dbg["Fi"][c].append(fi)
        st.P = int((st.P + int(cp[-1])) & _MASK(P_BITS))
        st.Cf = u_end & _MASK(CF_BITS)
        st.Ci = ci_tot_end % CODE_CHIPS
        st.E = e_tot_end % 10
        st.sym = vals[-1]
        st.F = int(f_m[-1])
        st.CR = int(cr_m[-1])

    # -- main entry --------------------------------------------------------
    def run(self, count: int, want_output: bool = True, debug: bool = False, chunk: int = 1 << 16):
        """Generate ``count`` samples. Returns uint8 nibbles (or None when
        ``want_output`` is False: state-only fast advance, noise not generated).
        With ``debug`` returns ``(nibbles, dbg)``; dbg holds per-channel arrays
        (P, Ci, Cf, E, sym, Fi) and the pre-quantiser sums xI, xQ."""
        if want_output and not self._noise_valid:
            raise RuntimeError("noise LFSR state was skipped by a state-only run; soft_reset()")
        if not want_output:
            self._noise_valid = False
        out = np.empty(count, dtype=np.uint8) if want_output else None
        dbg = None
        if debug:
            dbg = {k: [[] for _ in range(self.n_ch)] for k in ("P", "Ci", "Cf", "E", "sym", "Fi")}
            dbg["xI"], dbg["xQ"] = [], []
        pos = 0
        while pos < count:
            a = self.n
            L = min(chunk, count - pos)
            b = a + L
            sI = np.zeros(L, dtype=np.int64)
            sQ = np.zeros(L, dtype=np.int64)
            for c in range(self.n_ch):
                self._at_sample(c, a)
                cur = a
                brk = sorted({t for (t, _, _) in self.events[c] if a < t < b})
                for s1 in brk + [b]:
                    self._segment(c, cur, s1, sI, sQ, cur - a, want_output, dbg)
                    if s1 < b:
                        self._at_sample(c, s1)
                    cur = s1
            if want_output:
                nI = self.noise_i.noise(L)
                nQ = self.noise_q.noise(L)
                if self.noise_en:
                    sI += nI << NOISE_SHIFT
                    sQ += nQ << NOISE_SHIFT
                out[pos : pos + L] = quantise_sums(sI, sQ, self.thresh)
                if dbg is not None:
                    dbg["xI"].append(sI)
                    dbg["xQ"].append(sQ)
            self.n = b
            pos += L
        if dbg is not None:
            for k in ("P", "Ci", "Cf", "E", "sym", "Fi"):
                dbg[k] = [np.concatenate(v) if v else np.zeros(0, np.int64) for v in dbg[k]]
            dbg["xI"] = np.concatenate(dbg["xI"]) if dbg["xI"] else None
            dbg["xQ"] = np.concatenate(dbg["xQ"]) if dbg["xQ"] else None
            return out, dbg
        return out

    def state_at_next(self, c: int) -> ChannelState:
        """Channel state that sample ``self.n`` will be generated from (after its tick
        and fast apply), without consuming anything."""
        import copy

        saved = (copy.deepcopy(self.ch[c]), list(self.events[c]), self.sym_rd[c], self.underflow[c])
        self._at_sample(c, self.n)
        st = copy.deepcopy(self.ch[c])
        self.ch[c], self.events[c], self.sym_rd[c], self.underflow[c] = saved
        return st


def quantise_sums(sI: np.ndarray, sQ: np.ndarray, thresh: int) -> np.ndarray:
    """2-bit sign/magnitude per axis -> FW-7 nibbles {I1,I0,Q1,Q0}."""
    i1 = (sI < 0).astype(np.uint8)
    i0 = ((sI > thresh) | (sI < -thresh)).astype(np.uint8)
    q1 = (sQ < 0).astype(np.uint8)
    q0 = ((sQ > thresh) | (sQ < -thresh)).astype(np.uint8)
    return (i1 << BIT_I1) | (i0 << BIT_I0) | (q1 << BIT_Q1) | (q0 << BIT_Q0)


def nibbles_to_bytes(nibbles) -> bytes:
    """Pack exactly as the capture path does (glonass.capture_format)."""
    return pack_nibbles(nibbles)


# --------------------------------------------------------------------------
# Scheduler: truth trajectories -> sample-exact records with error feedback
# --------------------------------------------------------------------------
def floor_sum(n: int, m: int, a: int, b: int) -> int:
    """sum_{i=0}^{n-1} floor((a*i + b) / m) exactly, m > 0, any-sign a, b (O(log))."""
    if n <= 0:
        return 0
    ans = 0
    if a < 0 or a >= m:
        q, a = divmod(a, m)
        ans += q * (n * (n - 1) // 2)
    if b < 0 or b >= m:
        q, b = divmod(b, m)
        ans += q * n
    while True:
        if a >= m:
            q, a = divmod(a, m)
            ans += q * (n * (n - 1) // 2)
        if b >= m:
            q, b = divmod(b, m)
            ans += q * n
        y_max = a * n + b
        if y_max < m:
            break
        n, b = divmod(y_max, m)
        m, a = a, m
    return ans


def nco_advance(i: int, r: int, word: int, rate: int, frac: int) -> int:
    """Phase advance (in phase LSB) of a tick-aligned NCO after 16*i + r samples,
    when the word is loaded at a tick and ``rate`` is added every tick:
    16 * sum_{j<i} floor((word + j*rate) / 2^frac) + r * floor((word + i*rate) / 2^frac)."""
    return TICK * floor_sum(i, 1 << frac, rate, word) + r * ((word + i * rate) >> frac)


@dataclass
class ChannelTruth:
    """Truth for one generator channel. Times are seconds on the generator's sample
    clock (t = n / fs). ``code_chips`` is continuous and unwrapped (symbol boundaries
    sit at multiples of 5110 chips); ``carrier_cycles`` is the *baseband* carrier phase
    (includes k * 562.5 kHz, Doppler, clock offset). For a physical signal both must be
    coherent -- a receiver clock error appears in *both* (use :func:`satellite_truth`).
    Build every term at baseband magnitude: never form f_rf * t - 1602e6 * t in float64.
    ``symbol(i)`` gives nav symbol i (0 -> +1, 1 -> -1); symbol i covers code chips
    [5110 i, 5110 (i+1))."""

    ch: int
    code_chips: Callable[[float], float]
    carrier_cycles: Callable[[float], float]
    amplitude: int
    enable: int = 1
    symbol: Callable[[int], int] | None = None


@dataclass
class _Interval:
    n0: int
    n1: int
    p0: int  # unwrapped carrier phase at n0, 2^-32 cycles
    u0: int  # unwrapped code phase at n0, 2^-36 chip
    F: int
    RF: int
    CR: int
    CRR: int


@dataclass
class ScheduleResult:
    records: list[Record]
    first_symbol_index: dict[int, int]
    intervals: dict[int, list[_Interval]] = field(default_factory=dict)
    fs: float = FS_HZ

    def as_tuples(self) -> list[tuple[int, int, dict]]:
        return [r.as_tuple() for r in self.records]

    def predicted(self, ch: int, n: int) -> tuple[int, int]:
        """Exact (unwrapped carrier phase 2^-32 cyc, unwrapped code phase 2^-36 chip)
        that the generator produces at sample n (n inside the scheduled span)."""
        ivs = self.intervals[ch]
        for iv in ivs:
            if iv.n0 <= n <= iv.n1:
                i, r = divmod(n - iv.n0, TICK)
                return (
                    iv.p0 + nco_advance(i, r, iv.F, iv.RF, F_FRAC),
                    iv.u0 + nco_advance(i, r, iv.CR, iv.CRR, CR_FRAC),
                )
        raise ValueError("sample outside schedule")

    def check(self, truths: Sequence[ChannelTruth], points_per_interval: int = 8, seed: int = 1) -> dict:
        """Max |generated - truth| at every update boundary and at interior points."""
        rng = np.random.default_rng(seed)
        res = {}
        for tr in truths:
            bc = bp = ic = ip = 0.0
            bl_c = bl_p = 0
            for iv in self.intervals[tr.ch]:
                q = (iv.n1 - iv.n0) // TICK
                # boundary at n1
                pe = iv.p0 + nco_advance(q, 0, iv.F, iv.RF, F_FRAC)
                ue = iv.u0 + nco_advance(q, 0, iv.CR, iv.CRR, CR_FRAC)
                t1 = iv.n1 / self.fs
                dp = pe - int(round(tr.carrier_cycles(t1) * (1 << P_BITS)))
                du = ue - int(round(tr.code_chips(t1) * (1 << CF_BITS)))
                bl_p, bl_c = max(bl_p, abs(dp)), max(bl_c, abs(du))
                bp = max(bp, abs(dp) / (1 << P_BITS))
                bc = max(bc, abs(du) / (1 << CF_BITS))
                for k in range(points_per_interval):
                    i = int(q * (k + 0.5) / points_per_interval)
                    r = int(rng.integers(0, TICK))
                    n = iv.n0 + TICK * i + r
                    t = n / self.fs
                    pg = iv.p0 + nco_advance(i, r, iv.F, iv.RF, F_FRAC)
                    ug = iv.u0 + nco_advance(i, r, iv.CR, iv.CRR, CR_FRAC)
                    ip = max(ip, abs(pg - int(round(tr.carrier_cycles(t) * (1 << P_BITS)))) / (1 << P_BITS))
                    ic = max(ic, abs(ug - int(round(tr.code_chips(t) * (1 << CF_BITS)))) / (1 << CF_BITS))
            res[tr.ch] = {
                "boundary_carrier_cyc": bp,
                "boundary_code_chip": bc,
                "boundary_carrier_lsb": bl_p,
                "boundary_code_lsb": bl_c,
                "interior_carrier_cyc": ip,
                "interior_code_chip": ic,
                "max_carrier_cyc": max(bp, ip),
                "max_code_chip": max(bc, ic),
                "n_intervals": len(self.intervals[tr.ch]),
            }
        return res


def _choose_word(delta: int, q: int, rate: int, frac: int, est: int) -> tuple[int, int]:
    """Word w minimising |16 * floor_sum(q, 2^frac, rate, w) - delta|. Returns (w, advance)."""
    target = delta / TICK
    w = est
    for _ in range(4):  # secant-free fixed point: slope is q / 2^frac per unit of w
        s = floor_sum(q, 1 << frac, rate, w)
        step = int(round((target - s) * (1 << frac) / q))
        if step == 0:
            break
        w += step
    # bracket then bisect for the first w with s(w) >= target
    span = max(4, 4 * ((1 << frac) // max(q, 1) + 1))
    lo, hi = w - span, w + span
    while floor_sum(q, 1 << frac, rate, lo) >= target:
        lo -= span
    while floor_sum(q, 1 << frac, rate, hi) < target:
        hi += span
    while hi - lo > 1:
        mid = (lo + hi) // 2
        if floor_sum(q, 1 << frac, rate, mid) >= target:
            hi = mid
        else:
            lo = mid
    best = None
    for cand in (lo, hi):
        adv = TICK * floor_sum(q, 1 << frac, rate, cand)
        if best is None or abs(adv - delta) < abs(best[1] - delta):
            best = (cand, adv)
    return best


def schedule(
    truths: Sequence[ChannelTruth],
    t0: float,
    t1: float,
    update_hz: float = 10.0,
    fs: float = FS_HZ,
    dither: bool = True,
) -> ScheduleResult:
    """Plan records reproducing ``truths`` over [t0, t1] with updates at ``update_hz``.

    Channel c's update instants are N_j = base_j + 33 c with base_j a multiple of 16,
    so N_j = c (mod 16): FREQ/CRATE load on the same sample as PHASE/CODE, and records
    are >= 33 samples apart globally (REC_MIN_GAP satisfied). The first record for
    each channel loads everything (phase, code phase, epoch count, symbol, amplitude,
    rates); later ones load only FREQ + CRATE, so phase is continuous forever.

    Error feedback: the exact integer phase the hardware will reach at N_{j+1} is
    computed with :func:`floor_sum` (no approximation), and the word for interval j
    is chosen so that it lands closest to round(truth(N_{j+1}) * 2^32) (carrier) /
    round(truth * 2^36) (code), starting from the *generated* (not the true) phase at
    N_j. Errors therefore never accumulate. RF / CRR come from the truth's curvature
    over the interval; with ``dither`` a curvature too small to spread the NCO's
    fractional bits is replaced by the smallest one that does (|rate| * Q >= 2^20, i.e.
    ``min_rf = 2^20 // Q + 1``), which is what lets the boundary land within a few tens
    of LSB of round(truth * 2^32) (see ``WIDTH_JUSTIFICATION`` for what that means
    physically).
    """
    nu = int(round(fs / update_hz))
    if nu % TICK:
        raise ValueError("fs / update_hz must be a multiple of 16 samples")
    q = nu // TICK
    base0 = max(TICK, int(math.ceil(t0 * fs / TICK)) * TICK)
    n_last = int(math.floor(t1 * fs))
    n_int = (n_last - base0 - 33 * (N_CH_MAX - 1)) // nu
    if n_int < 1:
        raise ValueError("span shorter than one update interval")
    records: list[Record] = []
    first_sym: dict[int, int] = {}
    intervals: dict[int, list[_Interval]] = {}
    min_rf = (1 << F_FRAC) // q + 1  # |rate| * Q >= 2^frac spreads the fractional parts
    min_crr = (1 << CR_FRAC) // q + 1
    for tr in truths:
        c = tr.ch
        if not 0 <= c < N_CH_MAX:
            raise ValueError("channel out of range")
        ns = [base0 + j * nu + 33 * c for j in range(n_int + 1)]
        tn = [n / fs for n in ns]
        p = int(round(tr.carrier_cycles(tn[0]) * (1 << P_BITS)))
        u = int(round(tr.code_chips(tn[0]) * (1 << CF_BITS)))
        if u < 0:
            raise ValueError("code phase truth must be >= 0 chips")
        chips = u >> CF_BITS
        epochs = chips // CODE_CHIPS
        sym_idx = epochs // 10
        first_sym[c] = sym_idx + 1
        ivs = []
        for j in range(n_int):
            n0, n1 = ns[j], ns[j + 1]
            tm = 0.5 * (tn[j] + tn[j + 1])
            h = (n1 - n0) / 2.0
            # carrier
            phi0, phim, phi1 = tr.carrier_cycles(tn[j]), tr.carrier_cycles(tm), tr.carrier_cycles(tn[j + 1])
            curv = (phi1 - 2.0 * phim + phi0) / (h * h)  # cycles / sample^2
            rf = int(round(curv * TICK * (1 << F_BITS)))
            if dither and abs(rf) < min_rf:
                rf = min_rf if rf >= 0 else -min_rf
            pt = int(round(phi1 * (1 << P_BITS)))
            slope = (phi1 - phi0) / (n1 - n0)
            f_est = int(round(slope * (1 << F_BITS) - rf * (q - 1) / 2.0 + (1 << (F_FRAC - 1))))
            F, adv_p = _choose_word(pt - p, q, rf, F_FRAC, f_est)
            # code
            c0, cm, c1 = tr.code_chips(tn[j]), tr.code_chips(tm), tr.code_chips(tn[j + 1])
            ccurv = (c1 - 2.0 * cm + c0) / (h * h)
            crr = int(round(ccurv * TICK * (1 << CR_BITS)))
            if dither and abs(crr) < min_crr:
                crr = min_crr if crr >= 0 else -min_crr
            ut = int(round(c1 * (1 << CF_BITS)))
            cslope = (c1 - c0) / (n1 - n0)
            cr_est = int(round(cslope * (1 << CR_BITS) - crr * (q - 1) / 2.0 + (1 << (CR_FRAC - 1))))
            CR, adv_u = _choose_word(ut - u, q, crr, CR_FRAC, cr_est)
            ivs.append(_Interval(n0, n1, p, u, F, rf, CR, crr))
            mask = M_FREQ | M_CRATE
            rec = Record(apply_at=n0, ch=c, mask=mask, F=F, RF=rf, CR=CR, CRR=crr)
            if j == 0:
                rec.mask = M_ALL
                rec.P = p & _MASK(P_BITS)
                rec.Ci = chips % CODE_CHIPS
                rec.Cf = u & _MASK(CF_BITS)
                rec.E = epochs % 10
                rec.sym = (tr.symbol(sym_idx) & 1) if tr.symbol else 0
                rec.A = tr.amplitude
                rec.en = tr.enable
            rec.validate()
            records.append(rec)
            p += adv_p
            u += adv_u
        intervals[c] = ivs
    records.sort(key=lambda r: r.apply_at)
    return ScheduleResult(records=records, first_symbol_index=first_sym, intervals=intervals, fs=fs)


def satellite_truth(
    ch: int,
    k: int,
    amplitude: int,
    range_m: Callable[[float], float],
    clock_offset_hz: float = 0.0,
    code_offset_chips: float = 0.0,
    symbol: Callable[[int], int] | None = None,
    clock_ppm: float | None = None,
) -> ChannelTruth:
    """Truth for a satellite at FDMA channel k with geometric range ``range_m(t)``
    (t = true time), seen by a receiver whose clock has a fractional frequency error.

    Receiver clock model (coherent): the MAX2769B derives its LO *and* its sample clock
    from one TCXO. If that TCXO runs fast by the fractional error eps, sample n (nominal
    time t = n / fs) is taken at true time tau = t / (1 + eps), and the real LO is
    1602 MHz * (1 + eps), so LO phase = 1602e6 * t exactly. Hence, exactly::

        d       = eps / (1 + eps)            tau = t - d * t
        carrier = f_rf * tau - 1602e6 * t - f_rf * r(tau) / c
                = k*562.5e3 * t  -  f_rf * d * t  -  f_rf * r(tau) / c      (cycles)
        code    = 511e3 * (tau - r(tau) / c) + code_offset                  (chips)

    so code Doppler = carrier Doppler * 511e3 / f_rf for the clock term as well as for
    the geometry, and the clock's carrier contribution (-f_rf * d Hz) scales with f_rf.
    Every term is formed at baseband magnitude (f_rf * t - LO * t is never formed in
    float64: at 1200 s that alone would put ~2e-4 cycle of rounding noise into the truth).

    Clock error, give at most one of:
      * ``clock_ppm``: eps * 1e6 (positive = receiver clock fast).
      * ``clock_offset_hz``: the apparent carrier offset the clock error causes at
        1602 MHz (k = 0), i.e. d = -clock_offset_hz / 1602e6; channel k then sees
        clock_offset_hz * f_rf / 1602e6 and the code sees clock_offset_hz * 511e3 /
        1602e6 chip/s (a code *phase* ramp, i.e. a pseudorange clock drift).
    ``code_offset`` must keep the code phase >= 0 chips over the span."""
    from .constants import C, CODE_RATE_HZ, L1_BASE_HZ, L1_CHANNEL_SPACING_HZ

    if clock_ppm is not None and clock_offset_hz != 0.0:
        raise ValueError("give clock_ppm or clock_offset_hz, not both")
    if clock_ppm is not None:
        eps = clock_ppm * 1e-6
        d = eps / (1.0 + eps)
    else:
        d = -clock_offset_hz / L1_BASE_HZ
    f_rf = L1_BASE_HZ + k * L1_CHANNEL_SPACING_HZ
    f_bb = k * L1_CHANNEL_SPACING_HZ
    f_clk = f_rf * d  # Hz, removed from the carrier

    def carrier(t: float) -> float:
        tau = t - d * t
        return f_bb * t - f_clk * t - f_rf * range_m(tau) / C

    def code(t: float) -> float:
        tau = t - d * t
        return CODE_RATE_HZ * (tau - range_m(tau) / C) + code_offset_chips

    return ChannelTruth(ch=ch, code_chips=code, carrier_cycles=carrier, amplitude=amplitude, symbol=symbol)


# --------------------------------------------------------------------------
# Verilog include generation (the RTL reads tables/constants from here)
# --------------------------------------------------------------------------
def write_verilog_include(path) -> None:
    """Emit ``sim_frontend_tables.vh``: code ROM constant, trig ROM init, defaults."""
    from pathlib import Path

    code = 0
    for i, b in enumerate(CODE_ROM):
        code |= int(b) << i
    lines = [
        "// sim_frontend_tables.vh -- GENERATED by glonass.frontend_sim.write_verilog_include().",
        "// Do not edit. Code ROM from glonass.code.CODE_BITS; trig table round(255*cos/sin(2*pi*(a+0.5)/1024)).",
        f"localparam [511:0] SF_CODE_ROM = 512'h{code:0128x};",
        f"localparam [28:0] SF_DEFAULT_THRESH = 29'd{DEFAULT_THRESH};",
        f"localparam [31:0] SF_DEFAULT_SEED_I = 32'h{DEFAULT_SEED_I:08x};",
        f"localparam [31:0] SF_DEFAULT_SEED_Q = 32'h{DEFAULT_SEED_Q:08x};",
        "",
    ]
    Path(path).write_text("\n".join(lines), encoding="ascii")


def write_trig_init(path) -> None:
    """Emit ``sim_frontend_trig.vh``: ``initial`` block filling the 1024 x 18 ROM
    ``rom[a] = {cos[8:0], sin[8:0]}`` (included inside the ROM module)."""
    from pathlib import Path

    lines = ["// GENERATED by glonass.frontend_sim.write_trig_init(). Do not edit.", "initial begin"]
    for a in range(TRIG_SIZE):
        cv = int(COS_LUT[a]) & 0x1FF
        sv = int(SIN_LUT[a]) & 0x1FF
        lines.append(f"    rom[{a}] = 18'h{(cv << 9) | sv:05x};")
    lines.append("end")
    Path(path).write_text("\n".join(lines) + "\n", encoding="ascii")
