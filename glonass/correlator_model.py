"""Integer, sample-exact golden model of the FPGA correlator engine.

This is the reference that the RTL correlators (``docs/reference/CORRELATOR_SPEC.md``) and
the soft-CPU tracking firmware are checked against. Every quantity here is an
integer of a stated width, and :class:`Channel` produces exactly the words the RTL
channel writes into its epoch record. A slow per-sample implementation
(:meth:`Channel.process_reference`) mirrors the RTL datapath line by line; the
vectorised :meth:`Channel.process` is proven equal to it by
``tests/test_correlator_model.py``.

Input
-----
FW-7 nibbles ``{I1,I0,Q1,Q0}`` at ``fs = 19.2 MSPS`` (CLKOUT_19M2), decoded exactly as
:func:`glonass.capture_format.decode_levels`: ``I, Q in {-3, -1, +1, +3}``.

Per-sample datapath (one channel)::

    idx      = carr_phase[31:28]                      # 4 phase bits
    c, s     = COS_LUT[idx], SIN_LUT[idx]             # {+-1,+-3,+-4,+-5}
    mi       = I*c + Q*s                              # Re{x e^-j theta}, |mi| <= 21
    mq       = Q*c - I*s                              # Im{x e^-j theta}
    e_chip   = chip + 1 (mod 511) if frac + HS >= 2^32 else chip     # Early
    l_chip   = chip - 1 (mod 511) if frac <  HS        else chip     # Late
    acc_{E,P,L}{I,Q} += code(tap_chip) * {mi, mq}     # code(bit) = +1 for 0, -1 for 1
    -- advance --
    carr_phase = (carr_phase + carr_fcw) mod 2^32
    {carry, frac} = frac + code_fcw ; chip += carry ; if chip == 511: chip = 0, epoch
    on the DUMP_EPOCHS-th epoch: emit record, clear accumulators, commit shadow words

Width choices (all justified in ``docs/reference/CORRELATOR_SPEC.md`` section 2)
--------------------------------------------------------------------------
* Carrier NCO: 32-bit phase accumulator clocked at fs. Resolution
  ``19.2e6 / 2^32 = 4.47 mHz``; the FDMA channels span -3.94..+3.38 MHz plus
  +-5 kHz Doppler, well inside +-fs/2, and a 32-bit word is one CSR / one VexRiscv
  register.
* Carrier LUT: 16 phases (4 phase bits -- each output bit is exactly one ECP5 LUT4),
  entries at bin centres ``(i + 0.5) * 22.5 deg``, amplitude ``round(5 cos)``:
  ``{5, 4, 3, 1}``. Correlation loss for a noise-limited input is 0.063 dB (8 phases
  of +-1/+-2 lose 0.25 dB; 32 phases buy only 0.045 dB more). Largest replica
  harmonic is the -15th at -23.5 dB (the 8-phase table's -7th at -16.9 dB can land on
  another FDMA channel: -7 * 562.5 kHz is exactly channel -7).
* Code NCO: 9-bit chip counter (0..510) + 32-bit chip fraction clocked at fs.
  Resolution 4.47 mHz of chip rate (8.7e-9 relative, 2.6 m/s of range rate).
* Early/Late: offsets of +-HALF_SPACING in the 32-bit fraction domain, so the
  spacing is exact and independent of fs; any spacing below 2 chips needs only
  the chips n-1, n, n+1.
* Accumulators: signed 24 bit. ``|mi|, |mq| <= 21`` per sample (exhaustive over the
  256 LUT x nibble combinations); a code epoch lasts at most 32768 samples because
  the committed code FCW is clamped to ``>= CODE_FCW_MIN = 511 * 2^17``; a dump holds
  at most ``MAX_DUMP_EPOCHS = 10`` epochs (the 10 ms meander symbol caps coherent
  integration anyway). Bound: ``21 * 32768 * 10 = 6_881_280 < 2^23 - 1``.
  One 1 ms dump alone would need only 21 bits.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from .capture_format import BIT_I0, BIT_I1, BIT_Q0, BIT_Q1, DEFAULT_FS_HZ
from .code import CODE_BITS
from .constants import CODE_CHIPS, CODE_RATE_HZ

# --------------------------------------------------------------------------
# Fixed widths and constants (the RTL parameters)
# --------------------------------------------------------------------------
FS_HZ = DEFAULT_FS_HZ  # 19.2 MSPS, CLKOUT_19M2

CARR_PHASE_BITS = 32
CARR_MOD = 1 << CARR_PHASE_BITS
CARR_MASK = CARR_MOD - 1

LUT_PHASE_BITS = 4
LUT_SIZE = 1 << LUT_PHASE_BITS
LUT_AMPLITUDE = 5
LUT_SHIFT = CARR_PHASE_BITS - LUT_PHASE_BITS  # idx = phase >> 28

CODE_FRAC_BITS = 32
CODE_FRAC_ONE = 1 << CODE_FRAC_BITS
CODE_FRAC_MASK = CODE_FRAC_ONE - 1
CODE_CHIP_BITS = 9  # 0..510
CODE_PERIOD_UNITS = CODE_CHIPS * CODE_FRAC_ONE  # one code epoch in NCO units

MAX_SAMPLES_PER_EPOCH = 1 << 15  # 32768, enforced by the FCW clamp below
CODE_FCW_MIN = CODE_PERIOD_UNITS // MAX_SAMPLES_PER_EPOCH  # 511 * 2^17 = 66_977_792
CODE_FCW_MAX = CODE_FRAC_ONE - 1  # < 1 chip per sample (needed for the +-1 chip window)
MAX_DUMP_EPOCHS = 10
MIN_DUMP_EPOCHS = 1

ACC_BITS = 24
ACC_MIN = -(1 << (ACC_BITS - 1))
ACC_MAX = (1 << (ACC_BITS - 1)) - 1

DEFAULT_EL_SPACING_CHIPS = 0.5  # early-to-late total spacing
MAX_HALF_SPACING = CODE_FRAC_ONE - 1  # < 1 chip each side

RECORD_WORDS = 16

# --------------------------------------------------------------------------
# LUTs
# --------------------------------------------------------------------------


def make_carrier_lut(phase_bits: int = LUT_PHASE_BITS, amplitude: float = LUT_AMPLITUDE):
    """``(cos, sin)`` integer tables at bin centres ``(i + 0.5) * 2 pi / 2^phase_bits``."""
    n = 1 << phase_bits
    ph = (np.arange(n) + 0.5) * 2.0 * np.pi / n
    c = np.round(amplitude * np.cos(ph)).astype(np.int32)
    s = np.round(amplitude * np.sin(ph)).astype(np.int32)
    return c, s


COS_LUT, SIN_LUT = make_carrier_lut()
COS_LUT.flags.writeable = False
SIN_LUT.flags.writeable = False

# Bipolar code as int32: bit 0 -> +1, bit 1 -> -1 (same mapping as glonass.code).
CODE_PM = (1 - 2 * CODE_BITS.astype(np.int32)).astype(np.int32)
CODE_PM.flags.writeable = False

# FW-7 nibble -> integer level tables (index = nibble 0..15).
_nib = np.arange(16)
NIBBLE_I = np.where((_nib >> BIT_I1) & 1, -1, 1) * np.where((_nib >> BIT_I0) & 1, 3, 1)
NIBBLE_Q = np.where((_nib >> BIT_Q1) & 1, -1, 1) * np.where((_nib >> BIT_Q0) & 1, 3, 1)
NIBBLE_I = NIBBLE_I.astype(np.int8)
NIBBLE_Q = NIBBLE_Q.astype(np.int8)
NIBBLE_I.flags.writeable = False
NIBBLE_Q.flags.writeable = False
del _nib


def lut_analysis(phase_bits: int = LUT_PHASE_BITS, amplitude: float = LUT_AMPLITUDE,
                 oversample: int = 4096) -> dict:
    """Figures of merit of a carrier LUT against an ideal complex exponential.

    ``loss_db``: correlation SNR loss for a noise-limited input,
    ``-10 log10(|E[r e^-j th]|^2 / E[|r|^2])`` over uniform phase -- the replica power
    that does not correlate with the carrier only correlates with noise.
    ``gain``: ``|E[r e^-j th]|``, the amplitude scale of integer vs ideal correlation.
    ``worst_harmonic``: ``(m, dB)`` of the strongest replica component at ``m * f``,
    ``m != 1``. ``max_abs_sum``: ``max(|c| + |s|)`` (sets the per-sample bound).
    """
    c, s = make_carrier_lut(phase_bits, amplitude)
    n = c.size
    th = (np.arange(n * oversample) + 0.5) * 2.0 * np.pi / (n * oversample)
    idx = (np.arange(n * oversample) // oversample)
    r = c[idx] + 1j * s[idx]
    g = np.mean(r * np.exp(-1j * th))
    loss = -10.0 * np.log10(abs(g) ** 2 / np.mean(np.abs(r) ** 2))
    spec = np.abs(np.fft.fft(r)) / r.size
    fund = spec[1]
    spec[1] = 0.0
    m = int(np.argmax(spec))
    m_signed = m if m < r.size // 2 else m - r.size
    return {
        "loss_db": float(loss),
        "gain": float(abs(g)),
        "worst_harmonic": (m_signed, float(20.0 * np.log10(spec[m] / fund))),
        "max_abs_sum": int(np.max(np.abs(c) + np.abs(s))),
    }


LUT_GAIN = lut_analysis()["gain"]  # ~5.013: integer correlation / ideal unit-amplitude correlation


def max_mix_magnitude() -> int:
    """Exhaustive ``max |mi|, |mq|`` over all 16 phases x 16 nibbles (the RTL mixer ROM)."""
    worst = 0
    for idx in range(LUT_SIZE):
        c, s = int(COS_LUT[idx]), int(SIN_LUT[idx])
        for nib in range(16):
            i, q = int(NIBBLE_I[nib]), int(NIBBLE_Q[nib])
            worst = max(worst, abs(i * c + q * s), abs(q * c - i * s))
    return worst


MAX_MIX = 21  # asserted equal to max_mix_magnitude() in the tests
ACC_BOUND = MAX_MIX * MAX_SAMPLES_PER_EPOCH * MAX_DUMP_EPOCHS  # 6_881_280


def mixer_rom() -> np.ndarray:
    """The 256-entry mixer ROM: address ``{phase_idx[3:0], nibble[3:0]}`` ->
    ``(mi, mq)`` as int8. The RTL may implement the mixer as this ROM."""
    rom = np.empty((256, 2), dtype=np.int8)
    for idx in range(LUT_SIZE):
        c, s = int(COS_LUT[idx]), int(SIN_LUT[idx])
        for nib in range(16):
            i, q = int(NIBBLE_I[nib]), int(NIBBLE_Q[nib])
            rom[(idx << 4) | nib] = (i * c + q * s, q * c - i * s)
    return rom


# --------------------------------------------------------------------------
# NCO word conversions (firmware mirrors these)
# --------------------------------------------------------------------------


def carrier_fcw(freq_hz: float, fs: float = FS_HZ) -> int:
    """Signed carrier frequency -> unsigned 32-bit FCW (two's complement wrap)."""
    return int(round(freq_hz * CARR_MOD / fs)) & CARR_MASK


def carrier_hz(fcw: int, fs: float = FS_HZ) -> float:
    """Inverse of :func:`carrier_fcw`; FCW >= 2^31 is a negative frequency."""
    fcw &= CARR_MASK
    signed = fcw - CARR_MOD if fcw >= (1 << 31) else fcw
    return signed * fs / CARR_MOD


def code_fcw(rate_chips_per_s: float, fs: float = FS_HZ) -> int:
    """Chip rate -> unsigned 32-bit code FCW (unclamped; the channel clamps on commit)."""
    v = int(round(rate_chips_per_s * CODE_FRAC_ONE / fs))
    if not 0 <= v <= CODE_FCW_MAX:
        raise ValueError(f"code rate {rate_chips_per_s} chips/s not representable at fs={fs}")
    return v


def code_rate(fcw: int, fs: float = FS_HZ) -> float:
    return fcw * fs / CODE_FRAC_ONE


def half_spacing_word(el_spacing_chips: float) -> int:
    """Early-to-late spacing (chips, 0 < d < 2) -> HALF_SPACING word (d/2 in 2^-32 chip)."""
    if not 0.0 < el_spacing_chips < 2.0:
        raise ValueError("early-late spacing must be in (0, 2) chips")
    return int(round(el_spacing_chips / 2.0 * CODE_FRAC_ONE))


def code_phase_words(phase_chips: float) -> tuple[int, int]:
    """Code phase in chips (any real) -> ``(chip 0..510, frac u32)``."""
    total = int(math.floor((phase_chips % CODE_CHIPS) * CODE_FRAC_ONE))
    total %= CODE_PERIOD_UNITS
    return total >> CODE_FRAC_BITS, total & CODE_FRAC_MASK


def clamp_code_fcw(fcw: int) -> int:
    """The commit-time clamp that makes the accumulator bound unconditional."""
    return min(max(int(fcw), CODE_FCW_MIN), CODE_FCW_MAX)


def clamp_dump_epochs(n: int) -> int:
    return min(max(int(n), MIN_DUMP_EPOCHS), MAX_DUMP_EPOCHS)


def to_u32(v: int) -> int:
    return int(v) & 0xFFFFFFFF


def from_s24(word: int) -> int:
    """Sign-extend a 24-bit accumulator field."""
    word &= 0xFFFFFF
    return word - (1 << 24) if word & 0x800000 else word


# --------------------------------------------------------------------------
# Epoch record
# --------------------------------------------------------------------------

FLAG_FIRST = 0x1  # first dump after a LOAD (partial period)
FLAG_COMMIT = 0x2  # shadow NCO words were committed at this dump


@dataclass(frozen=True)
class EpochRecord:
    """One dump, exactly as the RTL writes it (see CORRELATOR_SPEC.md section 6).

    ``epoch_sample`` is the global index of the first sample of the *next*
    integration period (low 32 bits in hardware); ``code_frac`` / ``carr_phase`` are
    the NCO states at that sample (the prompt chip there is 0 by definition).
    ``carr_fcw`` / ``code_fcw`` are the words that were in effect for this period.
    """

    seq: int
    ei: int
    eq: int
    pi: int
    pq: int
    li: int
    lq: int
    epoch_sample: int
    code_frac: int
    carr_phase: int
    n_samples: int
    carr_fcw: int
    code_fcw: int
    n_epochs: int
    flags: int

    @property
    def early(self) -> complex:
        return complex(self.ei, self.eq)

    @property
    def prompt(self) -> complex:
        return complex(self.pi, self.pq)

    @property
    def late(self) -> complex:
        return complex(self.li, self.lq)

    def to_words(self) -> list[int]:
        """The 16-word CSR record (CORRELATOR_SPEC.md section 6)."""
        hdr = ((self.seq & 0xFFFF) << 16) | ((self.n_epochs & 0xF) << 8) | (self.flags & 0xFF)
        w = [
            hdr,
            to_u32(self.ei), to_u32(self.eq),
            to_u32(self.pi), to_u32(self.pq),
            to_u32(self.li), to_u32(self.lq),
            to_u32(self.epoch_sample),
            to_u32(self.code_frac),
            to_u32(self.carr_phase),
            to_u32(self.n_samples),
            to_u32(self.carr_fcw),
            to_u32(self.code_fcw),
            0, 0,
            self.seq & 0xFFFF,  # commit marker, written last
        ]
        assert len(w) == RECORD_WORDS
        return w

    @classmethod
    def from_words(cls, w) -> "EpochRecord":
        def s32(x):
            x &= 0xFFFFFFFF
            return x - (1 << 32) if x & 0x80000000 else x

        return cls(
            seq=(w[0] >> 16) & 0xFFFF, n_epochs=(w[0] >> 8) & 0xF, flags=w[0] & 0xFF,
            ei=s32(w[1]), eq=s32(w[2]), pi=s32(w[3]), pq=s32(w[4]), li=s32(w[5]), lq=s32(w[6]),
            epoch_sample=w[7], code_frac=w[8], carr_phase=w[9], n_samples=w[10],
            carr_fcw=w[11], code_fcw=w[12],
        )


# --------------------------------------------------------------------------
# One channel
# --------------------------------------------------------------------------


@dataclass
class ChannelConfig:
    """Everything a LOAD writes. ``start_sample``: global index of the first sample
    the channel integrates, with the phases given here applying to that sample."""

    carr_fcw: int
    code_fcw: int
    code_chip: int = 0
    code_frac: int = 0
    carr_phase: int = 0
    half_spacing: int = half_spacing_word(DEFAULT_EL_SPACING_CHIPS)
    dump_epochs: int = 1
    start_sample: int = 0

    @classmethod
    def from_physical(cls, carrier_hz_: float, code_rate_hz: float, code_phase_chips: float,
                      carrier_phase_cycles: float = 0.0, start_sample: int = 0,
                      el_spacing_chips: float = DEFAULT_EL_SPACING_CHIPS,
                      dump_epochs: int = 1, fs: float = FS_HZ) -> "ChannelConfig":
        chip, frac = code_phase_words(code_phase_chips)
        return cls(
            carr_fcw=carrier_fcw(carrier_hz_, fs),
            code_fcw=code_fcw(code_rate_hz, fs),
            code_chip=chip,
            code_frac=frac,
            carr_phase=int(round((carrier_phase_cycles % 1.0) * CARR_MOD)) & CARR_MASK,
            half_spacing=half_spacing_word(el_spacing_chips),
            dump_epochs=dump_epochs,
            start_sample=start_sample,
        )


class Channel:
    """One correlator channel: NCO words in, epoch records out.

    Register semantics (mirror of the RTL / firmware view):

    * :meth:`load` -- all state at once; the channel arms and starts integrating
      at ``cfg.start_sample``. Pending shadow writes are discarded, ``seq`` restarts
      at 0. :meth:`disable` stops the channel without a record.
    * :meth:`write_carr_fcw`, :meth:`write_code_fcw`, :meth:`write_dump_epochs`,
      :meth:`write_half_spacing` -- shadow registers, committed at the next dump
      boundary (code FCW clamped to ``[CODE_FCW_MIN, CODE_FCW_MAX]``, dump epochs
      to ``[1, 10]``). A write made after the dump of period ``n`` is read back
      is therefore in effect from period ``n + 2`` -- the hardware latency.
    * :meth:`process` -- feed consecutive samples; returns the records dumped.
    """

    def __init__(self, cfg: ChannelConfig | None = None):
        self.enabled = False
        self.seq = 0
        self._pending: dict[str, int] = {}
        self._first = False
        self._committed = False
        self.acc = np.zeros(6, dtype=np.int64)  # EI EQ PI PQ LI LQ
        self.n_in_period = 0
        if cfg is not None:
            self.load(cfg)

    # ---- register interface -------------------------------------------------
    def load(self, cfg: ChannelConfig) -> None:
        if not 0 <= cfg.code_chip < CODE_CHIPS:
            raise ValueError("code_chip must be 0..510")
        self.carr_fcw = int(cfg.carr_fcw) & CARR_MASK
        self.code_fcw_ = clamp_code_fcw(cfg.code_fcw)
        self.carr_phase = int(cfg.carr_phase) & CARR_MASK
        # U = epochs_done * 511 * 2^32 + chip * 2^32 + frac
        self.U = int(cfg.code_chip) * CODE_FRAC_ONE + (int(cfg.code_frac) & CODE_FRAC_MASK)
        self.half_spacing = min(int(cfg.half_spacing), MAX_HALF_SPACING)
        self.dump_epochs = clamp_dump_epochs(cfg.dump_epochs)
        self.start_sample = int(cfg.start_sample)
        self.acc[:] = 0
        self.n_in_period = 0
        self._pending = {}
        self._first = True
        self.seq = 0
        self.enabled = True

    def disable(self) -> None:
        """DISABLE: stop at once, no record for the partial period."""
        self.enabled = False
        self._pending = {}

    def write_carr_fcw(self, fcw: int) -> None:
        self._pending["carr_fcw"] = int(fcw) & CARR_MASK

    def write_code_fcw(self, fcw: int) -> None:
        self._pending["code_fcw"] = int(fcw) & 0xFFFFFFFF

    def write_dump_epochs(self, n: int) -> None:
        self._pending["dump_epochs"] = int(n)

    def write_half_spacing(self, hs: int) -> None:
        self._pending["half_spacing"] = int(hs) & 0xFFFFFFFF

    @property
    def code_fcw(self) -> int:
        return self.code_fcw_

    @property
    def code_chip(self) -> int:
        return (self.U >> CODE_FRAC_BITS) % CODE_CHIPS

    @property
    def code_frac(self) -> int:
        return self.U & CODE_FRAC_MASK

    def _commit(self) -> None:
        self._committed = bool(self._pending)
        p = self._pending
        if "carr_fcw" in p:
            self.carr_fcw = p["carr_fcw"]
        if "code_fcw" in p:
            self.code_fcw_ = clamp_code_fcw(p["code_fcw"])
        if "dump_epochs" in p:
            self.dump_epochs = clamp_dump_epochs(p["dump_epochs"])
        if "half_spacing" in p:
            self.half_spacing = min(p["half_spacing"], MAX_HALF_SPACING)
        self._pending = {}

    def samples_to_dump(self) -> int:
        """Samples (including the current one) until this period's dump."""
        end = self.dump_epochs * CODE_PERIOD_UNITS
        return -((self.U - end) // self.code_fcw_)  # ceil((end - U) / fcw)

    # ---- dump ---------------------------------------------------------------
    def _dump(self, next_sample: int, fcw_c: int, fcw_k: int, n_ep: int) -> EpochRecord:
        a = self.acc
        for v in a:
            if not ACC_MIN <= int(v) <= ACC_MAX:  # provably unreachable; see module doc
                raise OverflowError("accumulator overflow -- the width proof is broken")
        flags = FLAG_FIRST if self._first else 0
        self._first = False
        self._commit()
        if self._committed:
            flags |= FLAG_COMMIT
        rec = EpochRecord(
            seq=self.seq & 0xFFFF,
            ei=int(a[0]), eq=int(a[1]), pi=int(a[2]), pq=int(a[3]), li=int(a[4]), lq=int(a[5]),
            epoch_sample=next_sample & 0xFFFFFFFF,
            code_frac=self.code_frac,
            carr_phase=self.carr_phase,
            n_samples=self.n_in_period,
            carr_fcw=fcw_c,
            code_fcw=fcw_k,
            n_epochs=n_ep,
            flags=flags,
        )
        self.seq += 1
        self.acc[:] = 0
        self.n_in_period = 0
        return rec

    # ---- vectorised processing ----------------------------------------------
    def process(self, i_samples, q_samples, first_index: int) -> list[EpochRecord]:
        """Integrate ``I, Q`` (integer levels, global indices ``first_index..``).

        Samples before ``start_sample`` are ignored. Returns every record dumped.
        Bit-identical to :meth:`process_reference`.
        """
        out: list[EpochRecord] = []
        if not self.enabled:
            return out
        i_all = np.asarray(i_samples)
        q_all = np.asarray(q_samples)
        n_total = i_all.size
        pos = max(0, self.start_sample - first_index)
        while pos < n_total:
            j_star = self.samples_to_dump()
            m = min(j_star, n_total - pos)
            self._accumulate(i_all[pos:pos + m], q_all[pos:pos + m])
            pos += m
            if m == j_star:
                dumped_epochs = self.dump_epochs
                fcw_c, fcw_k = self.carr_fcw, self.code_fcw_
                self.U -= self.dump_epochs * CODE_PERIOD_UNITS
                out.append(self._dump(first_index + pos, fcw_c, fcw_k, dumped_epochs))
        self.start_sample = max(self.start_sample, first_index + n_total)
        return out

    def _accumulate(self, i_s, q_s) -> None:
        m = i_s.size
        if m == 0:
            return
        n = np.arange(m, dtype=np.int64)
        th = (self.carr_phase + n * self.carr_fcw) & CARR_MASK
        idx = th >> LUT_SHIFT
        c = COS_LUT[idx]
        s = SIN_LUT[idx]
        i32 = i_s.astype(np.int32)
        q32 = q_s.astype(np.int32)
        mi = i32 * c + q32 * s
        mq = q32 * c - i32 * s

        u = self.U + n * self.code_fcw_
        chip = (u >> CODE_FRAC_BITS) % CODE_CHIPS
        frac = u & CODE_FRAC_MASK
        hs = self.half_spacing
        e_chip = np.where(frac + hs >= CODE_FRAC_ONE, chip + 1, chip)
        e_chip[e_chip == CODE_CHIPS] = 0
        l_chip = np.where(frac < hs, chip - 1, chip)
        l_chip[l_chip < 0] = CODE_CHIPS - 1
        ce = CODE_PM[e_chip]
        cp = CODE_PM[chip]
        cl = CODE_PM[l_chip]
        self.acc += np.array(
            [
                np.dot(ce, mi), np.dot(ce, mq),
                np.dot(cp, mi), np.dot(cp, mq),
                np.dot(cl, mi), np.dot(cl, mq),
            ],
            dtype=np.int64,
        )
        self.n_in_period += m
        self.U += m * self.code_fcw_
        self.carr_phase = (self.carr_phase + m * self.carr_fcw) & CARR_MASK

    # ---- per-sample reference (the RTL datapath, literally) -----------------
    def process_reference(self, i_samples, q_samples, first_index: int) -> list[EpochRecord]:
        """Slow sample-by-sample twin of :meth:`process`, written as the RTL does it:
        separate chip counter / fraction / epoch counter, explicit carries."""
        out: list[EpochRecord] = []
        if not self.enabled:
            return out
        epochs_done = self.U // CODE_PERIOD_UNITS
        chip = (self.U >> CODE_FRAC_BITS) % CODE_CHIPS
        frac = self.U & CODE_FRAC_MASK
        ph = self.carr_phase
        acc = [int(v) for v in self.acc]
        for k in range(len(i_samples)):
            g = first_index + k
            if g < self.start_sample:
                continue
            i = int(i_samples[k])
            q = int(q_samples[k])
            idx = ph >> LUT_SHIFT
            c = int(COS_LUT[idx])
            s = int(SIN_LUT[idx])
            mi = i * c + q * s
            mq = q * c - i * s
            e_chip = (chip + 1) % CODE_CHIPS if frac + self.half_spacing >= CODE_FRAC_ONE else chip
            l_chip = (chip - 1) % CODE_CHIPS if frac < self.half_spacing else chip
            ce, cp, cl = int(CODE_PM[e_chip]), int(CODE_PM[chip]), int(CODE_PM[l_chip])
            acc[0] += ce * mi
            acc[1] += ce * mq
            acc[2] += cp * mi
            acc[3] += cp * mq
            acc[4] += cl * mi
            acc[5] += cl * mq
            self.n_in_period += 1
            # advance
            ph = (ph + self.carr_fcw) & CARR_MASK
            frac += self.code_fcw_
            if frac >= CODE_FRAC_ONE:
                frac -= CODE_FRAC_ONE
                chip += 1
                if chip == CODE_CHIPS:
                    chip = 0
                    epochs_done += 1
                    if epochs_done == self.dump_epochs:
                        epochs_done = 0
                        self.acc[:] = acc
                        self.carr_phase = ph
                        self.U = frac
                        fcw_c, fcw_k, n_ep = self.carr_fcw, self.code_fcw_, self.dump_epochs
                        out.append(self._dump(g + 1, fcw_c, fcw_k, n_ep))
                        acc = [0] * 6
        self.acc[:] = acc
        self.carr_phase = ph
        self.U = epochs_done * CODE_PERIOD_UNITS + chip * CODE_FRAC_ONE + frac
        self.start_sample = max(self.start_sample, first_index + len(i_samples))
        return out


# --------------------------------------------------------------------------
# Ideal (float-carrier) twin, same NCO timing
# --------------------------------------------------------------------------


class FloatChannel(Channel):
    """Same code NCO, same epoch/dump timing and register semantics as
    :class:`Channel`, but the carrier is wiped off with an exact complex exponential
    of the same 32-bit phase, in floating point, and inputs may be any real/complex
    samples (e.g. unquantised simulator output). Accumulators are float and scaled to
    unit replica amplitude: ``Channel`` output ~= ``LUT_GAIN * FloatChannel`` output.

    This is the "float" path of :mod:`glonass.track` and the yardstick for the LUT."""

    def __init__(self, cfg: ChannelConfig | None = None):
        super().__init__(cfg)
        self.acc = np.zeros(6, dtype=np.float64)

    def load(self, cfg: ChannelConfig) -> None:
        super().load(cfg)
        self.acc = np.zeros(6, dtype=np.float64)

    def _dump(self, next_sample, fcw_c, fcw_k, n_ep):
        a = self.acc.copy()
        flags = FLAG_FIRST if self._first else 0
        self._first = False
        self._commit()
        if self._committed:
            flags |= FLAG_COMMIT
        rec = FloatEpochRecord(
            seq=self.seq & 0xFFFF,
            ei=float(a[0]), eq=float(a[1]), pi=float(a[2]), pq=float(a[3]),
            li=float(a[4]), lq=float(a[5]),
            epoch_sample=next_sample & 0xFFFFFFFF, code_frac=self.code_frac,
            carr_phase=self.carr_phase, n_samples=self.n_in_period,
            carr_fcw=fcw_c, code_fcw=fcw_k, n_epochs=n_ep, flags=flags,
        )
        self.seq += 1
        self.acc[:] = 0.0
        self.n_in_period = 0
        return rec

    def process_complex(self, x, first_index: int) -> list:
        """Like :meth:`process` but with complex samples ``x = I + jQ``."""
        x = np.asarray(x)
        return self.process(x.real, x.imag, first_index)

    def _accumulate(self, i_s, q_s) -> None:
        m = i_s.size
        if m == 0:
            return
        n = np.arange(m, dtype=np.int64)
        th = (self.carr_phase + n * self.carr_fcw) & CARR_MASK
        ang = (th.astype(np.float64) * (2.0 * np.pi / CARR_MOD)).astype(np.float32)
        c = np.cos(ang)
        s = np.sin(ang)
        i_f = np.asarray(i_s, dtype=np.float32)
        q_f = np.asarray(q_s, dtype=np.float32)
        mi = i_f * c + q_f * s
        mq = q_f * c - i_f * s
        u = self.U + n * self.code_fcw_
        chip = (u >> CODE_FRAC_BITS) % CODE_CHIPS
        frac = u & CODE_FRAC_MASK
        hs = self.half_spacing
        e_chip = np.where(frac + hs >= CODE_FRAC_ONE, chip + 1, chip)
        e_chip[e_chip == CODE_CHIPS] = 0
        l_chip = np.where(frac < hs, chip - 1, chip)
        l_chip[l_chip < 0] = CODE_CHIPS - 1
        ce = CODE_PM[e_chip].astype(np.float32)
        cp = CODE_PM[chip].astype(np.float32)
        cl = CODE_PM[l_chip].astype(np.float32)
        self.acc += np.array(
            [np.dot(ce, mi), np.dot(ce, mq), np.dot(cp, mi), np.dot(cp, mq),
             np.dot(cl, mi), np.dot(cl, mq)], dtype=np.float64)
        self.n_in_period += m
        self.U += m * self.code_fcw_
        self.carr_phase = (self.carr_phase + m * self.carr_fcw) & CARR_MASK

    def process_reference(self, *a, **k):  # pragma: no cover - integer-only concept
        raise NotImplementedError("the per-sample reference is the integer datapath")


@dataclass(frozen=True)
class FloatEpochRecord:
    """:class:`EpochRecord` with float accumulators (from :class:`FloatChannel`)."""

    seq: int
    ei: float
    eq: float
    pi: float
    pq: float
    li: float
    lq: float
    epoch_sample: int
    code_frac: int
    carr_phase: int
    n_samples: int
    carr_fcw: int
    code_fcw: int
    n_epochs: int
    flags: int

    early = EpochRecord.early
    prompt = EpochRecord.prompt
    late = EpochRecord.late


# --------------------------------------------------------------------------
# Multi-channel convenience + deterministic text vectors for RTL comparison
# --------------------------------------------------------------------------


def nibbles_to_iq(nibbles) -> tuple[np.ndarray, np.ndarray]:
    """FW-7 nibbles -> ``(I, Q)`` int8 levels (same values as capture_format.decode_levels)."""
    n = np.asarray(nibbles, dtype=np.uint8)
    return NIBBLE_I[n], NIBBLE_Q[n]


def run_channels(nibbles, configs: list[ChannelConfig], first_index: int = 0,
                 chunk: int = 1 << 18) -> list[list[EpochRecord]]:
    """Run independent channels over one nibble stream (the RTL engines share it)."""
    chans = [Channel(c) for c in configs]
    out: list[list[EpochRecord]] = [[] for _ in chans]
    nib = np.asarray(nibbles, dtype=np.uint8)
    for a in range(0, nib.size, chunk):
        i, q = nibbles_to_iq(nib[a:a + chunk])
        for ch, o in zip(chans, out):
            o.extend(ch.process(i, q, first_index + a))
    return out


def records_to_text(records_per_channel: list[list[EpochRecord]]) -> str:
    """Deterministic text form (one line per record: ``ch w0 .. w15`` in hex) -- the
    format the RTL testbench writes, so the bit-exact check is a text diff."""
    lines = []
    for ch, recs in enumerate(records_per_channel):
        for r in recs:
            lines.append(f"{ch:02d} " + " ".join(f"{w:08x}" for w in r.to_words()))
    return "\n".join(lines) + ("\n" if lines else "")


__all__ = [
    "FS_HZ", "CARR_PHASE_BITS", "LUT_PHASE_BITS", "LUT_AMPLITUDE", "COS_LUT", "SIN_LUT",
    "CODE_FRAC_BITS", "CODE_FCW_MIN", "CODE_FCW_MAX", "MAX_SAMPLES_PER_EPOCH",
    "MAX_DUMP_EPOCHS", "ACC_BITS", "ACC_MIN", "ACC_MAX", "ACC_BOUND", "MAX_MIX", "LUT_GAIN",
    "RECORD_WORDS", "FLAG_FIRST", "FLAG_COMMIT",
    "make_carrier_lut", "lut_analysis", "max_mix_magnitude", "mixer_rom",
    "carrier_fcw", "carrier_hz", "code_fcw", "code_rate", "half_spacing_word",
    "code_phase_words", "clamp_code_fcw", "clamp_dump_epochs",
    "EpochRecord", "FloatEpochRecord", "ChannelConfig", "Channel", "FloatChannel",
    "nibbles_to_iq", "run_channels", "records_to_text",
]
