"""Carrier/code tracking, lock detection and navigation-symbol recovery.

This is the reference for the soft-CPU tracking firmware. It drives a correlator
channel (either the bit-exact integer model :class:`glonass.correlator_model.Channel`
or its ideal-carrier twin :class:`~glonass.correlator_model.FloatChannel`) through the
same register interface the firmware will use -- NCO words written to shadow
registers, committed at the next dump, so a correction computed from period ``n`` is
in effect from period ``n + 2`` -- and turns the 1 ms E/P/L dumps into Doppler, code
phase, C/N0, lock state, 10 ms symbols, time marks and navigation bits.

Loops (per 1 ms dump, ``T`` = dump length)
------------------------------------------
Carrier: 2nd-order PLL with 1st-order FLL assist -- Kaplan & Hegarty (eds.),
*Understanding GPS/GNSS: Principles and Applications*, 2nd ed., Artech House 2006,
Sec. 5.3.3, Fig. 5.20(a) and Table 5.6 (natural frequencies from noise bandwidth:
1st order ``w0 = B/0.25``; 2nd order ``w0 = B/0.53``, ``a2 = 1.414``), bilinear
(trapezoidal) integrator as drawn there::

    vel_n  = vel_{n-1} + T (w0p^2 * e_phase + w0f * e_freq)          [rad/s]
    w_nco  = (vel_n + vel_{n-1}) / 2 + a2 * w0p * e_phase

* PLL discriminator: Costas two-quadrant ``atan(Q_P / I_P)`` (Kaplan Table 5.4) --
  insensitive to the 180 deg flips of the data and the 100 Hz meander.
* FLL discriminator: ``atan(cross / dot) / (t2 - t1)`` with ``cross = I1 Q2 - I2 Q1``,
  ``dot = I1 I2 + Q1 Q2`` (Kaplan Table 5.5, the two-quadrant form that tolerates a
  data flip between the two dumps); pull-in range ``+-1 / (4 T) = +-250 Hz`` at 1 ms.
* The FLL assist is on during pull-in and switched off once the phase-lock detector
  is satisfied; the PLL bandwidth then narrows (``pll_bw_pullin_hz`` ->
  ``pll_bw_hz``).

Code: carrier-aided 1st-order DLL. Discriminator: normalised early-minus-late
envelope ``(|E| - |L|) / (|E| + |L|)`` (Kaplan Table 5.3) scaled by ``(1 - d/2)``
so its output is chips for an ideal triangle and E-L spacing ``d`` (derivation: with
replica lag ``tau < d/2``, ``E = 1 - d/2 + tau``, ``L = 1 - d/2 - tau``, so
``tau = (1 - d/2)(E - L)/(E + L)``). Rate command::

    f_code = 511 kHz * (1 + f_doppler / f_k) + (B_dll / 0.25) * e_code

C/N0: the M2M4 moments estimator, Pauluzzi & Beaulieu, "A comparison of SNR
estimation techniques for the AWGN channel", IEEE Trans. Commun. 48(10), 2000,
complex-signal form ``Ps = sqrt(2 M2^2 - M4)``, ``Pn = M2 - Ps``,
``C/N0 = Ps / (Pn T)``. Insensitive to carrier phase and to data.

Phase lock: narrow-band phase-lock detector ``sum(I^2 - Q^2) / sum(I^2 + Q^2)``
(an estimate of ``cos 2 phi``) -- A. J. Van Dierendonck, "GPS Receivers", ch. 8 of
Parkinson & Spilker (eds.), *Global Positioning System: Theory and Applications*
Vol. I, AIAA 1996.

Code lock: the phase-lock detector only says that the carrier loop holds a steady phasor,
and an in-band CW gives one too (wiped off by the replica it leaves the code's 1 kHz spectral
lines; the loop locks onto the nearest line while the code runs free on carrier aiding). A
CW line has the same magnitude at every code offset, ``|E| = |P| = |L|``; a code-locked
signal has ``|E| = |L| = (1 - d/2)|P|``. Per C/N0 block of n dumps (:func:`code_lock_metric`)::

    g = (S2 - SEL) / (n Ps),   S2 = sum |P|^2,   SEL = sum (|E|^2 + |L|^2) / 2

with ``n Ps`` the block's M2M4 signal power (the noise enters S2 and SEL alike): ``g = 1 -
(1 - d/2)^2 = 0.44`` for a centred replica at d = 0.5 chip (0.29 a tenth of a chip off), 0 for a
CW or noise. The test decides only when the block C/N0 >= ``code_lock_min_cn0_dbhz`` (35 dB-Hz:
sigma(g) < 0.05 there); ``code_lock_blocks`` consecutive blocks with g < ``code_lock`` (0.15)
while locked are a failure. The first one only re-runs pull-in (the wide DLL pulls a transient
code error back -- an NCO held open loop for 300 ms drifts 0.2 chip); a second one within
``code_lock_strike_blocks`` decided good blocks gives the channel up (``lost_reason`` =
:data:`LOST_CODE`) -- re-acquisition, as the loop state is the interferer's (a CW line, or a
zero-IF image whose mirrored carrier Doppler makes the carrier-aided DLL lag ~0.3 chip, fail
again right after the re-lock). The firmware (firmware/lib/track) does the same in integers.

Symbol synchronisation: histogram of prompt sign changes by dump index mod 10 (the
meander guarantees a transition at least every 20 ms, so a clear peak forms in a few
hundred ms). Symbols are coherent 10-dump sums. The time mark (the 30-symbol
``TIME_MARK_BITS``, meander off) is found by sliding correlation; its sign resolves
the Costas 180 deg ambiguity, and its end is the string boundary. Bits are the
Manchester (meander) pairs of the 170 data symbols of each string.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from . import correlator_model as cm
from .constants import (
    CODE_CHIPS,
    CODE_RATE_HZ,
    L1_BASE_HZ,
    STRING_DATA_BITS,
    STRING_SYMBOLS,
    TIME_MARK_BITS,
    TIME_MARK_CHIPS,
    channel_frequency,
)

TIME_MARK_PM = (1 - 2 * TIME_MARK_BITS.astype(np.int64)).astype(np.int64)  # 0 -> +1
DUMPS_PER_SYMBOL = 10
DATA_SYMBOLS = 2 * STRING_DATA_BITS  # 170
LOST_PULLIN = 1  # lost_reason values (the firmware's TRK_LOST_*); the reference has no pull-in timeout
LOST_CODE = 2  # carrier locked, code not: the code-lock test failed


# --------------------------------------------------------------------------
# Sample sources
# --------------------------------------------------------------------------


class NibbleSource:
    """FW-7 nibble stream (what the FPGA captures). Works in both modes."""

    def __init__(self, nibbles, fs: float = cm.FS_HZ, f_center: float = L1_BASE_HZ):
        self.nibbles = np.asarray(nibbles, dtype=np.uint8)
        self.fs = fs
        self.f_center = f_center

    @property
    def size(self) -> int:
        return int(self.nibbles.size)

    def iq(self, start: int, n: int):
        return cm.nibbles_to_iq(self.nibbles[start:start + n])


class ComplexSource:
    """Float complex baseband (e.g. unquantised simulator output). Float mode only."""

    def __init__(self, x, fs: float, f_center: float = L1_BASE_HZ):
        self.x = np.asarray(x)
        self.fs = fs
        self.f_center = f_center

    @property
    def size(self) -> int:
        return int(self.x.size)

    def iq(self, start: int, n: int):
        seg = self.x[start:start + n]
        return seg.real, seg.imag


# --------------------------------------------------------------------------
# Configuration / initial conditions
# --------------------------------------------------------------------------


@dataclass
class TrackConfig:
    pll_bw_hz: float = 15.0
    pll_bw_pullin_hz: float = 25.0
    fll_bw_hz: float = 10.0
    pullin_min_ms: int = 100
    dll_bw_hz: float = 1.0
    dll_bw_pullin_hz: float = 5.0
    el_spacing_chips: float = cm.DEFAULT_EL_SPACING_CHIPS
    pld_window_ms: int = 20
    pld_lock: float = 0.6
    pld_unlock: float = 0.3
    unlock_ms: int = 50
    cn0_window_ms: int = 100
    cn0_lock_dbhz: float = 28.0
    false_lock_window: int = 20
    false_lock_check_ms: int = 200
    false_lock_step_hz: float = 500.0  # 1 / (2 T): Costas + 2-quadrant FLL ambiguity
    probe_dumps: int = 20
    code_lock: float = 0.15  # code-lock threshold on g (module notes)
    code_lock_min_cn0_dbhz: float = 35.0  # the test decides only at a block C/N0 at least this
    code_lock_blocks: int = 2  # failing blocks in a row while locked: a failure (0 = the test off)
    code_lock_strike_blocks: int = 20  # a 2nd failure within this many good blocks -> lost (TRK_CODE_STRIKE_BLOCKS)
    sync_min_transitions: int = 12
    sync_ratio: float = 3.0
    tm_threshold: int = 26  # of 30: tolerates 2 symbol errors


@dataclass
class ChannelInit:
    """Where to start a channel: FDMA ``k``, Doppler estimate, and the code phase
    (chips, glonass.simulate convention) at global sample ``start_sample``."""

    k: int
    doppler_hz: float
    code_phase_chips: float
    start_sample: int = 0
    carrier_phase_cycles: float = 0.0

    @classmethod
    def from_acquisition(cls, res, start_sample: int = 0, fs: float = cm.FS_HZ) -> "ChannelInit":
        """From :class:`glonass.acquire.AcquisitionResult` whose code phase refers to
        sample 0 of the analysed block; advanced to ``start_sample``."""
        rate = CODE_RATE_HZ * (1.0 + res.doppler_hz / channel_frequency(res.k))
        phase = (res.code_phase_chips + start_sample * rate / fs) % CODE_CHIPS
        return cls(k=res.k, doppler_hz=res.doppler_hz, code_phase_chips=phase,
                   start_sample=start_sample)


# --------------------------------------------------------------------------
# Loop filters and estimators
# --------------------------------------------------------------------------


class CarrierLoop:
    """2nd-order PLL + 1st-order FLL assist (Kaplan Fig. 5.20a). State in rad/s."""

    A2 = 1.414

    def __init__(self, f0_hz: float):
        self.vel = 2.0 * np.pi * f0_hz
        self.w = self.vel

    def update(self, e_phase: float, e_freq: float, T: float, pll_bw: float, fll_bw: float) -> float:
        w0p = pll_bw / 0.53
        w0f = fll_bw / 0.25
        prev = self.vel
        self.vel = prev + T * (w0p * w0p * e_phase + w0f * e_freq)
        self.w = 0.5 * (self.vel + prev) + self.A2 * w0p * e_phase
        return self.w / (2.0 * np.pi)


def costas_error(p: complex) -> float:
    """Two-quadrant Costas discriminator ``atan(Q/I)``, radians in (-pi/2, pi/2]."""
    if p.real == 0.0:
        return math.copysign(math.pi / 2, p.imag) if p.imag else 0.0
    return math.atan(p.imag / p.real)


def fll_error(p1: complex, p2: complex, dt: float) -> float:
    """Two-quadrant cross/dot FLL discriminator, rad/s (signal minus replica)."""
    cross = p1.real * p2.imag - p2.real * p1.imag
    dot = p1.real * p2.real + p1.imag * p2.imag
    if dot == 0.0:
        return 0.0
    return math.atan(cross / dot) / dt


def dll_error(e: complex, l: complex, spacing: float) -> float:
    """Normalised early-minus-late envelope, in chips (positive: replica lags)."""
    ae, al = abs(e), abs(l)
    if ae + al == 0.0:
        return 0.0
    return (1.0 - spacing / 2.0) * (ae - al) / (ae + al)


def cn0_m2m4(prompts, T: float) -> float:
    """M2M4 C/N0 estimate in dB-Hz from complex prompt dumps of length ``T`` s."""
    p = np.asarray(prompts)
    if p.size < 2:
        return float("nan")
    a2 = np.abs(p) ** 2
    m2 = float(np.mean(a2))
    m4 = float(np.mean(a2 * a2))
    d = 2.0 * m2 * m2 - m4
    if d <= 0.0:
        return float("-inf")
    ps = math.sqrt(d)
    pn = m2 - ps
    if pn <= 0.0:
        return float("inf")
    return 10.0 * math.log10(ps / (pn * T))


def code_lock_metric(early, prompt, late) -> tuple[float, float]:
    """``(g, C/N0)`` of one block of dumps: ``g = (S2 - SEL) / (n Ps)`` clipped to [-1, 1] (module
    notes; 0.44 for a centred replica at 0.5 chip E-L spacing, 0 for a CW line or noise) and the
    block's M2M4 C/N0 in dB-Hz (``(0, -inf)`` when M2M4 sees no signal, C/N0 ``inf`` when it sees
    no noise). The firmware's cn0_block() computes both in integers on the same blocks."""
    p = np.asarray(prompt)
    n = p.size
    if n < 2:
        return 0.0, float("nan")
    a2 = np.abs(p) ** 2
    s2 = float(np.sum(a2))
    s4 = float(np.sum(a2 * a2))
    d = 2.0 * s2 * s2 - n * s4
    if d <= 0.0:
        return 0.0, float("-inf")
    nps = math.sqrt(d)
    npn = s2 - nps
    sel = 0.5 * float(np.sum(np.abs(np.asarray(early)) ** 2 + np.abs(np.asarray(late)) ** 2))
    g = min(1.0, max(-1.0, (s2 - sel) / nps))
    cn0 = float("inf") if npn <= 0.0 else 10.0 * math.log10(nps / npn * 1000.0)
    return g, cn0


def false_lock_ratio(prompts) -> float:
    """``sum|P_k - P_k+1|^2 / sum|P_k + P_k+1|^2`` over consecutive 1 ms prompts.

    A Costas loop with 1 ms dumps (and the two-quadrant FLL) also has stable points at
    ``+-1/(2T) = +-500 Hz``: the replica then slips exactly half a cycle per dump, which
    a pi-periodic discriminator cannot see. There consecutive prompts alternate in
    sign, so the difference power dominates; in true lock the sum power dominates
    (data/meander flips affect at most 1 pair in 10). Ratio > 1 => false lock.
    Standard false-frequency-lock check, cf. Kaplan & Hegarty 2nd ed. Sec. 5.11.
    """
    p = np.asarray(prompts)
    if p.size < 2:
        return 0.0
    plus = float(np.sum(np.abs(p[1:] + p[:-1]) ** 2))
    minus = float(np.sum(np.abs(p[1:] - p[:-1]) ** 2))
    return minus / plus if plus > 0 else float("inf")


def phase_lock_metric(prompts) -> float:
    """``sum(I^2 - Q^2) / sum(I^2 + Q^2)`` ~ ``cos(2 phi) * SNR/(1+SNR)``."""
    p = np.asarray(prompts)
    num = float(np.sum(p.real ** 2 - p.imag ** 2))
    den = float(np.sum(np.abs(p) ** 2))
    return num / den if den > 0 else 0.0


# --------------------------------------------------------------------------
# Navigation symbols, time marks and bits
# --------------------------------------------------------------------------


@dataclass
class TimeMark:
    symbol_index: int  # index of the last time-mark symbol
    end_sample: int  # global sample index of the string boundary (end of the mark)
    correlation: int  # +-30 at best; sign = polarity of the prompt I arm


@dataclass
class DecodedString:
    first_symbol: int  # symbol index of the string's first data symbol (may be < 0)
    start_sample: int | None  # global sample index of the string start, if observed
    tm_end_sample: int  # the time mark this string was framed by
    follows_mark: bool  # True: string starts at this mark; False: ends just before it
    bits: np.ndarray  # int8 (85,), -1 where the pair was not observed
    manchester_errors: int
    polarity: int

    @property
    def complete(self) -> bool:
        return bool(np.all(self.bits >= 0))


class NavDecoder:
    """Symbol sync, 10 ms symbols, time marks, Manchester bits (streaming in, batch out)."""

    def __init__(self, cfg: TrackConfig):
        self.cfg = cfg
        self.hist = np.zeros(DUMPS_PER_SYMBOL, dtype=np.int64)
        self.boundary: int | None = None  # dump index mod 10 where symbols start
        self._prev: tuple[int, complex, bool] | None = None
        self._acc = 0j
        self._acc_n = 0
        self._acc_start: int | None = None
        self.symbols: list[complex] = []
        self.symbol_start_sample: list[int] = []
        self.symbol_end_sample: list[int] = []

    def push(self, idx: int, p: complex, locked: bool, start_sample: int, end_sample: int) -> None:
        if self.boundary is None:
            if self._prev is not None and locked and self._prev[2] and self._prev[0] == idx - 1:
                if (p.real >= 0) != (self._prev[1].real >= 0):
                    self.hist[idx % DUMPS_PER_SYMBOL] += 1
            self._prev = (idx, p, locked)
            tot = int(self.hist.sum())
            if tot >= self.cfg.sync_min_transitions:
                order = np.argsort(self.hist)[::-1]
                best, second = self.hist[order[0]], self.hist[order[1]]
                if best >= self.cfg.sync_ratio * max(second, 1):
                    self.boundary = int(order[0])
            return
        if idx % DUMPS_PER_SYMBOL == self.boundary:
            self._acc = 0j
            self._acc_n = 0
            self._acc_start = start_sample
        if self._acc_start is None:
            return  # still inside the symbol in which sync was declared
        self._acc += p
        self._acc_n += 1
        if self._acc_n == DUMPS_PER_SYMBOL:
            self.symbols.append(self._acc)
            self.symbol_start_sample.append(self._acc_start)
            self.symbol_end_sample.append(end_sample)
            self._acc_start = None

    # ---- batch stage ------------------------------------------------------
    def time_marks(self) -> list[TimeMark]:
        s = np.array([1 if z.real >= 0 else -1 for z in self.symbols], dtype=np.int64)
        n = TIME_MARK_CHIPS
        if s.size < n:
            return []
        corr = np.correlate(s, TIME_MARK_PM, mode="valid")  # corr[j] ~ symbols j..j+29
        cand = np.flatnonzero(np.abs(corr) >= self.cfg.tm_threshold)
        marks: list[TimeMark] = []
        for j in cand:
            # non-maximum suppression over +-10 symbols
            lo, hi = max(0, j - 10), min(corr.size, j + 11)
            if np.abs(corr[j]) < np.abs(corr[lo:hi]).max():
                continue
            if marks and j + n - 1 - marks[-1].symbol_index < 10:
                continue
            last = int(j + n - 1)
            marks.append(TimeMark(symbol_index=last, end_sample=self.symbol_end_sample[last],
                                  correlation=int(corr[j])))
        return marks

    def strings(self) -> list[DecodedString]:
        marks = self.time_marks()
        out: list[DecodedString] = []
        seen: set[int] = set()
        for tm in marks:
            pol = 1 if tm.correlation > 0 else -1
            for follows, first in ((True, tm.symbol_index + 1),
                                   (False, tm.symbol_index - (STRING_SYMBOLS - 1))):
                if first in seen:
                    continue
                seen.add(first)
                bits = np.full(STRING_DATA_BITS, -1, dtype=np.int8)
                errs = 0
                have = 0
                for b in range(STRING_DATA_BITS):
                    a, c = first + 2 * b, first + 2 * b + 1
                    if a < 0 or c >= len(self.symbols):
                        continue
                    s0 = self.symbols[a].real * pol
                    s1 = self.symbols[c].real * pol
                    if (s0 >= 0) == (s1 >= 0):
                        errs += 1
                    bits[b] = 1 if (s0 - s1) < 0 else 0  # Manchester soft decision; 0 -> +1
                    have += 1
                if have == 0:
                    continue
                start = self.symbol_start_sample[first] if 0 <= first < len(self.symbols) else None
                out.append(DecodedString(first_symbol=first, start_sample=start,
                                         tm_end_sample=tm.end_sample, follows_mark=follows,
                                         bits=bits, manchester_errors=errs, polarity=pol))
        return sorted(out, key=lambda d: d.first_symbol)


# --------------------------------------------------------------------------
# Channel tracker
# --------------------------------------------------------------------------


@dataclass
class TrackResult:
    k: int
    mode: str
    epoch_sample: np.ndarray  # first sample of the next period (the code epoch), per dump
    n_samples: np.ndarray
    early: np.ndarray
    prompt: np.ndarray
    late: np.ndarray
    carrier_hz: np.ndarray  # NCO carrier frequency in effect for this dump
    doppler_hz: np.ndarray  # loop estimate after this dump (NCO command - f_IF)
    code_rate_hz: np.ndarray  # code NCO rate in effect for this dump
    replica_code_phase: np.ndarray  # chips, replica prompt phase at epoch_sample (0 <= . < 1)
    pll_error: np.ndarray
    dll_error: np.ndarray
    pld: np.ndarray
    cn0_dbhz: np.ndarray
    locked: np.ndarray
    symbol_boundary: int | None
    symbols: np.ndarray
    symbol_end_sample: np.ndarray
    time_marks: list[TimeMark]
    strings: list[DecodedString]
    records: list = field(default_factory=list, repr=False)
    false_locks: int = 0  # false-frequency-lock events detected and resolved
    lost_reason: int = 0  # LOST_CODE when the code-lock test gave the channel up (it then stops)
    code_unlocks: int = 0  # first code-lock failures (pull-in re-run)
    code_blocks: list = field(default_factory=list)  # (dump index, g, block C/N0, failing run) per block


class ChannelTracker:
    """One tracking channel driving one correlator :class:`~glonass.correlator_model.Channel`."""

    def __init__(self, source, init: ChannelInit, mode: str = "float",
                 cfg: TrackConfig | None = None, keep_records: bool = False):
        if mode not in ("float", "int"):
            raise ValueError("mode must be 'float' or 'int'")
        if mode == "int" and not isinstance(source, NibbleSource):
            raise ValueError("the integer model takes FW-7 nibbles (NibbleSource)")
        self.src = source
        self.fs = source.fs
        self.cfg = cfg or TrackConfig()
        self.mode = mode
        self.k = init.k
        self.f_k = channel_frequency(init.k)
        self.f_if = self.f_k - source.f_center
        self.keep_records = keep_records

        f0 = self.f_if + init.doppler_hz
        rate0 = CODE_RATE_HZ * (1.0 + init.doppler_hz / self.f_k)
        ccfg = cm.ChannelConfig.from_physical(
            f0, rate0, init.code_phase_chips, init.carrier_phase_cycles,
            start_sample=init.start_sample, el_spacing_chips=self.cfg.el_spacing_chips, fs=self.fs)
        self.ch = cm.Channel(ccfg) if mode == "int" else cm.FloatChannel(ccfg)
        self.pos = init.start_sample
        self.carrier = CarrierLoop(f0)
        self.doppler = init.doppler_hz
        self.n_dumps = 0
        self.pullin = True
        self.locked = False
        self._lock_run = 0
        self._unlock_run = 0
        self.nav = NavDecoder(self.cfg)
        self._prompts: list[complex] = []
        self._prev_p: complex | None = None
        self._last_boundary = init.start_sample
        self._probe: dict | None = None
        self._skip_fll = 0
        self._since_check = 0
        self.false_locks = 0
        self.lost_reason = 0
        self.code_unlocks = 0
        self._code_bad = 0
        self._code_strikes = 0
        self._cb: list[tuple[complex, complex, complex]] = []  # the current code-lock block (E, P, L)
        self.code_blocks: list[tuple[int, float, float, int]] = []
        self.log: dict[str, list] = {k: [] for k in (
            "epoch_sample", "n_samples", "early", "prompt", "late", "carrier_hz", "doppler_hz",
            "code_rate_hz", "replica_code_phase", "pll_error", "dll_error", "pld", "cn0_dbhz", "locked")}
        self.records: list = []

    # ---- correlator feeding -------------------------------------------------
    def _next_record(self):
        need = self.ch.samples_to_dump()
        if self.pos + need > self.src.size:
            return None
        i, q = self.src.iq(self.pos, need)
        recs = self.ch.process(i, q, self.pos)
        self.pos += need
        assert len(recs) == 1
        return recs[0]

    # ---- one dump -------------------------------------------------------------
    def step(self) -> bool:
        if self.lost_reason:
            return False  # gave up (the firmware disables the channel)
        rec = self._next_record()
        if rec is None:
            return False
        cfg = self.cfg
        T = rec.n_samples / self.fs
        e, p, l = rec.early, rec.prompt, rec.late
        first = bool(rec.flags & cm.FLAG_FIRST)
        idx = self.n_dumps
        self.n_dumps += 1
        boundary = self._last_boundary + rec.n_samples
        start = self._last_boundary
        self._last_boundary = boundary

        ep = costas_error(p)
        ef = 0.0
        if self._prev_p is not None and not first and self._skip_fll == 0:
            ef = fll_error(self._prev_p, p, T)
        self._skip_fll = max(0, self._skip_fll - 1)
        self._prev_p = p

        # lock detectors
        self._prompts.append(p)
        win = self._prompts[-cfg.pld_window_ms:]
        pld = phase_lock_metric(win)
        cwin = self._prompts[-cfg.cn0_window_ms:]
        cn0 = cn0_m2m4(cwin, 1e-3) if len(cwin) >= min(20, cfg.cn0_window_ms) else float("nan")
        if len(self._prompts) > 2 * max(cfg.pld_window_ms, cfg.cn0_window_ms):
            del self._prompts[: len(self._prompts) - max(cfg.pld_window_ms, cfg.cn0_window_ms)]

        # code-lock test on the C/N0 blocks (firmware cn0_block: closed before the lock decisions,
        # with the lock state of the previous dump)
        self._cb.append((e, p, l))
        if len(self._cb) >= cfg.cn0_window_ms:
            blk = np.array(self._cb)
            self._cb = []
            g, bcn0 = code_lock_metric(blk[:, 0], blk[:, 1], blk[:, 2])
            if not self.locked:
                self._code_bad = 0
            elif cfg.code_lock_blocks and bcn0 >= cfg.code_lock_min_cn0_dbhz:
                self._code_bad = 0 if g >= cfg.code_lock else self._code_bad + 1
                if g >= cfg.code_lock and self._code_strikes:
                    self._code_strikes -= 1
                if self._code_bad >= cfg.code_lock_blocks:
                    self._code_bad = 0
                    self.locked = False
                    if self._code_strikes:
                        self.lost_reason = LOST_CODE
                    else:  # the first failure: pull-in again (firmware unlock())
                        self._code_strikes = cfg.code_lock_strike_blocks
                        self.pullin = True
                        self._lock_run = 0
                        self.code_unlocks += 1
            self.code_blocks.append((idx, g, bcn0, self._code_bad))

        fl_win = self._prompts[-cfg.false_lock_window:]
        if self._probe is not None or self.lost_reason:
            pass
        elif not self.locked:
            self._lock_run = self._lock_run + 1 if (pld >= cfg.pld_lock and len(win) == cfg.pld_window_ms) else 0
            if self._lock_run >= cfg.pld_window_ms and idx >= cfg.pullin_min_ms:
                if false_lock_ratio(fl_win) > 1.0:
                    self._start_probe()
                else:
                    self.locked = True
                    self.pullin = False
                    self._unlock_run = 0
                    self._since_check = 0
        else:
            self._unlock_run = self._unlock_run + 1 if pld < cfg.pld_unlock else 0
            self._since_check += 1
            if self._unlock_run >= cfg.unlock_ms:
                self.locked = False
                self.pullin = True
                self._lock_run = 0
            elif self._since_check >= cfg.false_lock_check_ms:
                self._since_check = 0
                if false_lock_ratio(fl_win) > 1.0:
                    self._start_probe()

        # carrier loop
        if self._probe is not None:
            f_cmd = self._probe_step(p)
        elif first:
            f_cmd = self.carrier.w / (2.0 * np.pi)
        else:
            pll_bw = cfg.pll_bw_pullin_hz if self.pullin else cfg.pll_bw_hz
            fll_bw = cfg.fll_bw_hz if self.pullin else 0.0
            f_cmd = self.carrier.update(ep, ef, T, pll_bw, fll_bw)
        self.doppler = f_cmd - self.f_if

        # code loop (carrier aided)
        de = dll_error(e, l, cfg.el_spacing_chips)
        dll_bw = cfg.dll_bw_pullin_hz if self.pullin else cfg.dll_bw_hz
        rate_cmd = CODE_RATE_HZ * (1.0 + self.doppler / self.f_k)
        if not first:
            rate_cmd += (dll_bw / 0.25) * de

        self.ch.write_carr_fcw(cm.carrier_fcw(f_cmd, self.fs))
        self.ch.write_code_fcw(cm.code_fcw(rate_cmd, self.fs))

        self.nav.push(idx, p, self.locked, start, boundary)

        lg = self.log
        lg["epoch_sample"].append(boundary)
        lg["n_samples"].append(rec.n_samples)
        lg["early"].append(e)
        lg["prompt"].append(p)
        lg["late"].append(l)
        lg["carrier_hz"].append(cm.carrier_hz(rec.carr_fcw, self.fs))
        lg["doppler_hz"].append(self.doppler)
        lg["code_rate_hz"].append(cm.code_rate(rec.code_fcw, self.fs))
        lg["replica_code_phase"].append(rec.code_frac / cm.CODE_FRAC_ONE)
        lg["pll_error"].append(ep)
        lg["dll_error"].append(de)
        lg["pld"].append(pld)
        lg["cn0_dbhz"].append(cn0)
        lg["locked"].append(self.locked)
        if self.keep_records:
            self.records.append(rec)
        return True

    # ---- false-lock resolution -------------------------------------------------
    def _start_probe(self) -> None:
        """Hold the carrier loop and measure prompt power at ``f +- 1/(2T)``; the true
        frequency gives ``sinc(0)^2 = 1``, the other alias ``sinc(1)^2 = 0`` and the
        false lock itself ``sinc(1/2)^2 = 0.405``. Each probe discards the one dump
        still integrated at the old frequency (shadow-register latency)."""
        f_lock = self.carrier.w / (2.0 * np.pi)
        step = self.cfg.false_lock_step_hz
        self.false_locks += 1
        self.locked = False
        self.pullin = True
        self._lock_run = 0
        self._probe = {"cands": [f_lock + step, f_lock - step], "i": 0, "n": -1, "acc": 0.0,
                       "pow": []}

    def _probe_step(self, p: complex) -> float:
        pr = self._probe
        pr["n"] += 1
        if pr["n"] > 0:
            pr["acc"] += abs(p) ** 2
            if pr["n"] == self.cfg.probe_dumps:
                pr["pow"].append(pr["acc"] / pr["n"])
                pr["i"] += 1
                pr["n"] = -1
                pr["acc"] = 0.0
                if pr["i"] == len(pr["cands"]):
                    best = pr["cands"][int(np.argmax(pr["pow"]))]
                    self._probe = None
                    self.carrier = CarrierLoop(best)
                    self._skip_fll = 2
                    return best
        return pr["cands"][min(pr["i"], len(pr["cands"]) - 1)]

    def run(self, n_dumps: int | None = None) -> "TrackResult":
        count = 0
        while n_dumps is None or count < n_dumps:
            if not self.step():
                break
            count += 1
        return self.result()

    def result(self) -> TrackResult:
        lg = self.log
        arr = lambda k, dt=None: np.asarray(lg[k], dtype=dt)  # noqa: E731
        return TrackResult(
            k=self.k, mode=self.mode,
            epoch_sample=arr("epoch_sample", np.int64), n_samples=arr("n_samples", np.int64),
            early=arr("early", np.complex128), prompt=arr("prompt", np.complex128),
            late=arr("late", np.complex128), carrier_hz=arr("carrier_hz"),
            doppler_hz=arr("doppler_hz"), code_rate_hz=arr("code_rate_hz"),
            replica_code_phase=arr("replica_code_phase"), pll_error=arr("pll_error"),
            dll_error=arr("dll_error"), pld=arr("pld"), cn0_dbhz=arr("cn0_dbhz"),
            locked=arr("locked", bool), symbol_boundary=self.nav.boundary,
            symbols=np.asarray(self.nav.symbols, dtype=np.complex128),
            symbol_end_sample=np.asarray(self.nav.symbol_end_sample, dtype=np.int64),
            time_marks=self.nav.time_marks(), strings=self.nav.strings(),
            records=self.records, false_locks=self.false_locks,
            lost_reason=self.lost_reason, code_unlocks=self.code_unlocks, code_blocks=list(self.code_blocks),
        )


def track(source, inits: list[ChannelInit], mode: str = "float", cfg: TrackConfig | None = None,
          n_dumps: int | None = None) -> list[TrackResult]:
    """Track several channels over one source (channels are independent, as in the RTL)."""
    return [ChannelTracker(source, it, mode=mode, cfg=cfg).run(n_dumps) for it in inits]


__all__ = [
    "NibbleSource", "ComplexSource", "TrackConfig", "ChannelInit", "CarrierLoop",
    "costas_error", "fll_error", "dll_error", "cn0_m2m4", "phase_lock_metric", "false_lock_ratio",
    "code_lock_metric", "LOST_PULLIN", "LOST_CODE",
    "TimeMark", "DecodedString", "NavDecoder", "TrackResult", "ChannelTracker", "track",
]
