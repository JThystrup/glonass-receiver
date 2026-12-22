"""GLONASS L1OF navigation message: strings, Hamming code, relative code, fields.

Normative source: GLONASS ICD L1/L2 Edition 5.1 (2008), "ICD 5.1". Page numbers are
pages of the PDF ``ICD_GLONASS_5.1_(2008)_en.pdf`` (see :mod:`glonass.ephemeris`).

Transmit chain (ICD 5.1 Fig. 3.4 PDF p.20; section 4.3 PDF p.25; Fig. 4.3 PDF p.29)
-----------------------------------------------------------------------------------
::

    information bits  --Hamming coder-->  b85..b9 + beta8..beta1   (85 "string" bits)
                      --relative code-->  c85..c1                  (20 ms each)
                      --XOR meander---->  170 bi-binary symbols    (10 ms each)
                      + 30-chip time mark (10 ms chips, meander OFF)  = 2.0 s string

* **Bit numbering.** Bits are numbered 85..1 from left to right and transmitted
  85 first, MSB first (ICD 5.1 section 4.3.3 PDF p.29: "numbers of bits in the string
  are increased from right to the left"). Bits 9..84 are data, 1..8 are the Hamming
  check bits beta1..beta8, and bit 85 is the idle chip "0".
* **Hamming code** (section 4.7 + Table 4.13, PDF p.42-43): an extended Hamming code
  over bits 9..85 with check bits beta1..beta7 (single-error correction) and beta8
  (overall parity -> double-error detection). See :func:`hamming_decode` for the
  correction rules and the two wording errors in the English ICD that are resolved.
* **Relative (differential) code** (section 3.3.2.2 PDF p.18; section 4.3 PDF p.25;
  Fig. 3.4 PDF p.20). It is applied to all 85 string bits *after* Hamming coding --
  Fig. 4.3 labels both the data bits and the Hamming bits "in relative bi-binary
  code". The idle bit 85 "serves for realization of sequential relative code" (PDF
  p.29) and "supplements the shortened pseudo random sequence of the previous string
  time mark to the complete (non-shortened) one" (PDF p.19). The 30-chip time mark is
  the 31-chip m-sequence of g(x) = 1 + x^3 + x^5 with one chip removed, and the
  missing 31st chip is **0** (verified in tests/test_navmsg.py); therefore the first
  transmitted symbol of every string is 0, i.e. the relative code is restarted in
  every string with c85 = b85 = 0 and::

        c_k = b_k XOR c_(k+1)       (k = 84 .. 1, transmission order)
        b_k = c_k XOR c_(k+1)       (decoder)

  The decoder is insensitive to a 180-degree carrier-phase ambiguity (XOR of
  neighbours), and the received c85 reveals the absolute polarity.
* **Meander / bi-binary** (section 3.3.2.2 PDF p.18, Fig. 3.6 PDF p.21): each 20 ms
  relative-code bit ``c`` is sent as the 10 ms symbol pair ``(c, NOT c)`` (Fig. 3.6:
  relative symbol 0 -> bi-binary 0,1; relative 1 -> 1,0). This is exactly what
  :func:`glonass.simulate.string_symbols` does with the 85 bits it is given, so the
  *transmitted* bits produced by :func:`transmit_bits` can be passed straight to
  ``Satellite(data_bits=...)``. Symbol mapping (as in the simulator): 0 -> +1, 1 -> -1.
* **Time mark** (section 3.3.2.2 PDF p.18): 111110001101110101000010010110, 10 ms
  chips, at the end of the string; its trailing edge is at an even second of the
  satellite time scale (PDF p.19).

Message structure (section 4.3 PDF p.25-29)
-------------------------------------------
Superframe 150 s = 5 frames x 30 s; frame = 15 strings x 2 s. The superframe starts
at the GLONASS-day midnight (PDF p.30), so the frame number within the superframe is
``(tk // 30) % 5 + 1``. Strings 1-4 carry the immediate data (ephemeris), string 5
the time parameters, strings 6-15 the almanac (2 strings per satellite, 5 satellites
per frame in frames 1-4, 4 in frame 5; frame 5 strings 14-15 carry B1/B2/KP and
reserved bits -- Fig. 4.2b PDF p.28, Table 4.1 PDF p.27, Table 4.11 PDF p.41).

Field layouts: Table 4.6 (PDF p.35), Table 4.11 (PDF p.40-41), reserved bits Table 4.12
(PDF p.41). Scale factors: Table 4.5 (PDF p.33-34), Table 4.9 (PDF p.39-40). Signed
words are **sign-magnitude**, MSB = sign, 0 = "+" (Table 4.5 remark 2, Table 4.9 note
2). (Cross-check: Table 4.5 gives delta_tau_n 5 bits x 2^-30 s with range +/-13.97e-9
s = +/-15 LSB, only possible with sign-magnitude.)
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from .constants import STRING_DATA_BITS, STRING_SYMBOLS, TIME_MARK_BITS
from .ephemeris import Ephemeris, date_to_nt_n4, nt_n4_to_date

STRING_BITS = STRING_DATA_BITS  # 85
DATA_SYMBOLS = 2 * STRING_BITS  # 170
TIME_MARK_LEN = len(TIME_MARK_BITS)  # 30
TIME_MARK_BIPOLAR = 1.0 - 2.0 * TIME_MARK_BITS.astype(np.float64)

STRINGS_PER_FRAME = 15
FRAMES_PER_SUPERFRAME = 5


# ==========================================================================
# Bit containers
# ==========================================================================
# A string is held as a Python int whose bit (n-1) is ICD bit n (n = 1..85), so ICD
# bit 85 is the int's MSB. As an array it is in transmission order: index 0 = bit 85.
def bits_to_word(bits) -> int:
    """85 bits in transmission order (bit 85 first) -> int (ICD bit n at int bit n-1)."""
    b = np.asarray(bits, dtype=np.int64).ravel()
    if b.size != STRING_BITS:
        raise ValueError(f"a string has {STRING_BITS} bits, got {b.size}")
    w = 0
    for v in b:
        w = (w << 1) | (int(v) & 1)
    return w


def word_to_bits(word: int) -> np.ndarray:
    """Inverse of :func:`bits_to_word`: int8 array, transmission order."""
    return np.array([(word >> (STRING_BITS - 1 - i)) & 1 for i in range(STRING_BITS)], dtype=np.int8)


def get_bits(word: int, msb: int, lsb: int) -> int:
    """Unsigned field occupying ICD bits msb..lsb (inclusive, msb > lsb)."""
    return (word >> (lsb - 1)) & ((1 << (msb - lsb + 1)) - 1)


def set_bits(word: int, msb: int, lsb: int, value: int) -> int:
    n = msb - lsb + 1
    if not 0 <= value < (1 << n):
        raise ValueError(f"value {value} does not fit bits {msb}..{lsb}")
    mask = ((1 << n) - 1) << (lsb - 1)
    return (word & ~mask) | (value << (lsb - 1))


def sm_decode(raw: int, nbits: int) -> int:
    """Sign-magnitude -> int (MSB = sign, 1 = negative)."""
    mag = raw & ((1 << (nbits - 1)) - 1)
    return -mag if raw >> (nbits - 1) & 1 else mag


def sm_encode(value: int, nbits: int) -> int:
    lim = (1 << (nbits - 1)) - 1
    if abs(value) > lim:
        raise ValueError(f"|{value}| exceeds {nbits}-bit sign-magnitude range +/-{lim}")
    return ((1 << (nbits - 1)) | -value) if value < 0 else value


# ==========================================================================
# Hamming code (ICD 5.1 section 4.7, Table 4.13, PDF p.42-43)
# ==========================================================================
def _hamming_position(i: int) -> int:
    """Map string bit i (9..85) to its position h in a standard Hamming codeword.

    Data bits fill the non-power-of-two positions 3, 5, 6, 7, 9, ... in order; bit 9
    is h = 3. This reproduces every index list in Table 4.13 (asserted in tests) and
    makes the ICD's correction formula i_cor = C7..C1 + 8 - K come out exactly.
    """
    idx = i - 8  # 1-based data index
    h = 0
    while idx:
        h += 1
        if h & (h - 1):
            idx -= 1
    return h


_HPOS = {i: _hamming_position(i) for i in range(9, 86)}
#: CHECK_SETS[k-1] = the string-bit positions summed into checksum C_k (k = 1..7).
CHECK_SETS: tuple[tuple[int, ...], ...] = tuple(
    tuple(i for i in range(9, 86) if _HPOS[i] >> (k - 1) & 1) for k in range(1, 8)
)
_CHECK_MASKS = tuple(sum(1 << (i - 1) for i in s) for s in CHECK_SETS)
_DATA_MASK = sum(1 << (i - 1) for i in range(9, 86))


def _parity(x: int) -> int:
    return bin(x).count("1") & 1


def hamming_check_bits(word: int) -> int:
    """beta8..beta1 for the data bits 9..85 of ``word``, as an 8-bit int (beta1 = LSB)."""
    beta = 0
    for k, m in enumerate(_CHECK_MASKS):
        beta |= _parity(word & m) << k
    beta |= (_parity(beta & 0x7F) ^ _parity(word & _DATA_MASK)) << 7
    return beta


def add_hamming(word: int) -> int:
    """Replace bits 1..8 of ``word`` with the correct Hamming check bits."""
    w = word & ~0xFF
    return w | hamming_check_bits(w)


def hamming_syndrome(word: int) -> tuple[tuple[int, ...], int]:
    """Checksums (C1..C7) and C_sigma of Table 4.13."""
    cs = tuple(((word >> k) & 1) ^ _parity(word & m) for k, m in enumerate(_CHECK_MASKS))
    c_sigma = _parity(word & 0xFF) ^ _parity(word & _DATA_MASK)
    return cs, c_sigma


@dataclass(frozen=True)
class HammingResult:
    """Outcome of the ICD verification algorithm.

    status: ``"ok"`` (all checksums zero), ``"check_bit"`` (single error in
    beta1..beta7; data are good), ``"corrected"`` (single data-bit error fixed at
    ``corrected_bit``) or ``"erased"`` (multiple errors -- discard the string).
    """

    status: str
    word: int
    corrected_bit: int | None = None
    syndrome: tuple[int, ...] = ()
    c_sigma: int = 0

    @property
    def valid(self) -> bool:
        return self.status != "erased"


def hamming_decode(word: int) -> HammingResult:
    """Verify (and single-error-correct) one string, per ICD 5.1 section 4.7.

    Rules as printed (PDF p.42), with the English edition's evident slips resolved:

    a) correct if all of C1..C7 and C_sigma are 0, *or if exactly one of C1..C7 is 1
       and C_sigma = 1* (a single error in a check bit beta_k; the printed text says
       "equal to zero", which contradicts rules b/c and the code structure);
    b) if two or more of C1..C7 are 1 and C_sigma = 1, invert bit
       ``i_cor = (C7..C1)_2 + 8 - K`` (K = ordinal number of the most significant
       non-zero checksum), provided i_cor <= 85; otherwise erase (odd multiple error);
    c) if any of C1..C7 is 1 and C_sigma = 0, or all of C1..C7 are 0 and C_sigma = 1,
       erase. (The latter also catches a lone beta8 error -- the ICD errs on the side
       of erasure there and so does this implementation.)
    """
    cs, c_sigma = hamming_syndrome(word)
    n1 = sum(cs)
    if n1 == 0 and c_sigma == 0:
        return HammingResult("ok", word, None, cs, c_sigma)
    if n1 == 1 and c_sigma == 1:
        return HammingResult("check_bit", word, None, cs, c_sigma)
    if n1 >= 2 and c_sigma == 1:
        syn = sum(c << k for k, c in enumerate(cs))
        k_msb = max(k + 1 for k, c in enumerate(cs) if c)
        icor = syn + 8 - k_msb
        if icor <= STRING_BITS:
            return HammingResult("corrected", word ^ (1 << (icor - 1)), icor, cs, c_sigma)
    return HammingResult("erased", word, None, cs, c_sigma)


# ==========================================================================
# Relative code and bi-binary symbols
# ==========================================================================
def relative_encode(word: int) -> np.ndarray:
    """String bits (int) -> 85 transmitted relative-code bits (transmission order).

    c85 = b85 (= idle 0), c_k = b_k XOR c_(k+1).
    """
    b = word_to_bits(word)
    c = np.empty_like(b)
    c[0] = b[0]
    for i in range(1, STRING_BITS):
        c[i] = b[i] ^ c[i - 1]
    return c


def relative_decode(tx_bits) -> tuple[int, int]:
    """85 received relative-code bits -> (string word, polarity).

    ``polarity`` is the received c85 (0 = upright, 1 = inverted by a 180-degree
    carrier ambiguity). The returned word is polarity-independent; its bit 85 is set
    to the idle 0.
    """
    c = np.asarray(tx_bits, dtype=np.int8).ravel()
    if c.size != STRING_BITS:
        raise ValueError(f"a string has {STRING_BITS} bits, got {c.size}")
    b = np.empty_like(c)
    b[0] = 0
    b[1:] = c[1:] ^ c[:-1]
    return bits_to_word(b), int(c[0])


def transmit_bits(word: int) -> np.ndarray:
    """Alias of :func:`relative_encode`: the 85 bits a satellite puts on the meander."""
    return relative_encode(word)


def bits_to_symbols(tx_bits) -> np.ndarray:
    """85 relative-code bits -> 200 bipolar symbols incl. the time mark.

    Same convention as :func:`glonass.simulate.string_symbols` (it is called here so
    there is a single implementation of the meander).
    """
    from .simulate import string_symbols

    return string_symbols(np.asarray(tx_bits, dtype=np.int8))


def symbols_to_tx_bits(data_symbols, polarity: float = 1.0) -> tuple[np.ndarray, np.ndarray]:
    """170 data symbols (soft, bipolar) -> (85 hard relative-code bits, soft values).

    Each bit is the pair ``(c, NOT c)``; the pair is combined as ``(s0 - s1) / 2`` so
    both halves contribute (coherent 20 ms integration). ``polarity`` (+1/-1) is the
    sign of the time-mark correlation; it only affects c85, not the decoded data.
    """
    s = np.asarray(data_symbols, dtype=np.float64).ravel()
    if s.size != DATA_SYMBOLS:
        raise ValueError(f"expected {DATA_SYMBOLS} data symbols, got {s.size}")
    soft = 0.5 * (s[0::2] - s[1::2]) * np.sign(polarity or 1.0)
    return (soft < 0).astype(np.int8), soft


# ==========================================================================
# Field tables
# ==========================================================================
@dataclass(frozen=True)
class Field:
    name: str
    msb: int
    lsb: int
    signed: bool = False
    scale: float = 1.0  # SI units per LSB
    unit: str = ""

    @property
    def nbits(self) -> int:
        return self.msb - self.lsb + 1


P2 = 2.0  # base of the ICD scale factors (readability of the tables below)
_KM = 1000.0

# Common to every string: m (bits 81-84) and idle bit 85 (Table 4.6).
M_FIELD = Field("m", 84, 81)

#: Table 4.6 (PDF p.35) positions, Table 4.5 (PDF p.33-34) scale factors, converted
#: to SI (km -> m). Reserved bits per Table 4.12 are not listed (encoded as 0).
STRING_FIELDS: dict[object, tuple[Field, ...]] = {
    1: (
        Field("p1", 78, 77),
        Field("tk_h", 76, 72),
        Field("tk_m", 71, 66),
        Field("tk_30s", 65, 65),
        Field("vx", 64, 41, True, P2**-20 * _KM, "m/s"),
        Field("ax", 40, 36, True, P2**-30 * _KM, "m/s^2"),
        Field("x", 35, 9, True, P2**-11 * _KM, "m"),
    ),
    2: (
        Field("bn", 80, 78),
        Field("p2", 77, 77),
        Field("tb", 76, 70, False, 15 * 60.0, "s"),
        Field("vy", 64, 41, True, P2**-20 * _KM, "m/s"),
        Field("ay", 40, 36, True, P2**-30 * _KM, "m/s^2"),
        Field("y", 35, 9, True, P2**-11 * _KM, "m"),
    ),
    3: (
        Field("p3", 80, 80),
        Field("gamma_n", 79, 69, True, P2**-40, ""),
        Field("p", 67, 66),
        Field("ln", 65, 65),
        Field("vz", 64, 41, True, P2**-20 * _KM, "m/s"),
        Field("az", 40, 36, True, P2**-30 * _KM, "m/s^2"),
        Field("z", 35, 9, True, P2**-11 * _KM, "m"),
    ),
    4: (
        Field("tau_n", 80, 59, True, P2**-30, "s"),
        Field("delta_tau_n", 58, 54, True, P2**-30, "s"),
        Field("en", 53, 49, False, 1.0, "day"),
        Field("p4", 34, 34),
        Field("ft", 33, 30),
        Field("nt", 26, 16, False, 1.0, "day"),
        Field("n", 15, 11),
        Field("m_type", 10, 9),
    ),
    5: (
        Field("na", 80, 70, False, 1.0, "day"),
        Field("tau_c", 69, 38, True, P2**-31, "s"),  # GLONASS-M 32-bit form, Note 4
        Field("n4", 36, 32),
        Field("tau_gps", 31, 10, True, P2**-30, "s"),
        Field("ln", 9, 9),
    ),
    # Almanac, strings 6, 8, 10, 12, 14 (Table 4.11 PDF p.41, Table 4.9 PDF p.39-40)
    "alm_a": (
        Field("cn", 80, 80),
        Field("mn", 79, 78),
        Field("slot", 77, 73),
        Field("tau_a", 72, 63, True, P2**-18, "s"),
        Field("lambda_a", 62, 42, True, P2**-20, "semicircle"),
        Field("delta_i", 41, 24, True, P2**-20, "semicircle"),
        Field("eps", 23, 9, False, P2**-20, ""),
    ),
    # Almanac, strings 7, 9, 11, 13, 15
    "alm_b": (
        Field("omega", 80, 65, True, P2**-15, "semicircle"),
        Field("t_lambda", 64, 44, False, P2**-5, "s"),
        Field("delta_t", 43, 22, True, P2**-9, "s/orbit"),
        Field("delta_t_dot", 21, 15, True, P2**-14, "s/orbit^2"),
        Field("hn", 14, 10),
        Field("ln", 9, 9),
    ),
    # Frame 5, string 14 (= superframe string 74): B1, B2, KP; bits 9-57 reserved.
    "f5s14": (
        Field("b1", 80, 70, True, P2**-10, "s"),
        Field("b2", 69, 60, True, P2**-16, "s/msd"),
        Field("kp", 59, 58),
    ),
    # Frame 5, string 15 (= superframe string 75): bits 10-80 reserved, ln at bit 9.
    "f5s15": (Field("ln", 9, 9),),
}


def string_kind(m: int, frame: int | None = None) -> object:
    """Key into :data:`STRING_FIELDS` for string ``m`` of frame ``frame`` (1..5)."""
    if 1 <= m <= 5:
        return m
    if frame == 5 and m == 14:
        return "f5s14"
    if frame == 5 and m == 15:
        return "f5s15"
    if 6 <= m <= 15:
        return "alm_a" if m % 2 == 0 else "alm_b"
    raise ValueError(f"string number m={m} is not 1..15")


def h_to_channel(h: int) -> int:
    """H_n^A word -> FDMA channel k (Table 4.10 PDF p.40: 31 -> -1 ... 25 -> -7)."""
    return h - 32 if h >= 25 else h


def channel_to_h(k: int) -> int:
    return k + 32 if k < 0 else k


@dataclass
class NavString:
    """One decoded string.

    ``raw`` holds the integer field values (sign-magnitude already applied for signed
    words), ``values`` the same fields scaled to SI units (see :data:`STRING_FIELDS`;
    angles stay in semicircles). ``hamming`` is the verification outcome.
    ``polarity`` is the received idle chip c85 (0 = upright carrier phase, 1 =
    inverted). ``symbol_index`` is the index, in the stream given to
    :class:`StringAssembler`, of the string's first data symbol -- that instant is an
    even second of satellite time, ``string_end_time(tk, m) - 2`` s.
    ``time_mark_corr`` is the normalised correlation of the preceding time mark.
    """

    m: int
    kind: object
    word: int
    raw: dict[str, int]
    values: dict[str, float]
    hamming: HammingResult | None = None
    polarity: int | None = None
    frame: int | None = None
    symbol_index: int | None = None
    time_mark_corr: float | None = None

    @property
    def valid(self) -> bool:
        return self.hamming is None or self.hamming.valid


def unpack_string(word: int, frame: int | None = None) -> NavString:
    """Field extraction (no Hamming check) -- see :func:`decode_word`."""
    m = get_bits(word, M_FIELD.msb, M_FIELD.lsb)
    kind = string_kind(m, frame) if 1 <= m <= 15 else None
    raw: dict[str, int] = {"m": m}
    values: dict[str, float] = {"m": float(m)}
    for f in STRING_FIELDS.get(kind, ()):
        r = get_bits(word, f.msb, f.lsb)
        v = sm_decode(r, f.nbits) if f.signed else r
        raw[f.name] = v
        values[f.name] = v * f.scale
    if kind == 1:
        values["tk"] = raw["tk_h"] * 3600.0 + raw["tk_m"] * 60.0 + raw["tk_30s"] * 30.0
    if kind == "alm_b":
        values["channel"] = float(h_to_channel(raw["hn"]))
    return NavString(m, kind, word, raw, values, frame=frame)


def decode_word(word: int, frame: int | None = None) -> NavString:
    """Hamming-verify (and correct) a string word, then extract its fields."""
    h = hamming_decode(word)
    ns = unpack_string(h.word, frame)
    ns.hamming = h
    return ns


def decode_tx_bits(tx_bits, frame: int | None = None) -> NavString:
    """85 received (relative-code) bits -> decoded string. The main bit-level entry."""
    word, pol = relative_decode(tx_bits)
    ns = decode_word(word, frame)
    ns.polarity = pol
    return ns


def pack_string(m: int, values: dict, frame: int | None = None, *, raw: bool = False) -> int:
    """Fields -> string word with correct Hamming bits (idle bit 0, reserved 0).

    ``values`` maps field names to SI values (quantised to the nearest LSB) or, with
    ``raw=True``, to integer field values. Missing fields are encoded as 0. Values
    outside a field's range raise ``ValueError``.
    """
    kind = string_kind(m, frame)
    w = set_bits(0, M_FIELD.msb, M_FIELD.lsb, m)
    for f in STRING_FIELDS[kind]:
        if f.name not in values:
            continue
        v = values[f.name]
        iv = int(v) if raw else int(round(v / f.scale))
        if raw and iv != v:
            raise ValueError(f"{f.name}: raw value must be an integer, got {v!r}")
        enc = sm_encode(iv, f.nbits) if f.signed else iv
        if not f.signed and not 0 <= enc < (1 << f.nbits):
            raise ValueError(f"{f.name}={v!r} outside {f.nbits}-bit unsigned range")
        w = set_bits(w, f.msb, f.lsb, enc)
    return add_hamming(w)


# ==========================================================================
# Frame / time bookkeeping
# ==========================================================================
def split_tk(tk_s: float) -> tuple[int, int, int]:
    """tk seconds -> (hours, minutes, 30 s flag); tk must be a multiple of 30 s."""
    tk = int(round(tk_s))
    if tk % 30 or not 0 <= tk < 86400:
        raise ValueError(f"tk={tk_s} must be a multiple of 30 s within the day")
    return tk // 3600, (tk % 3600) // 60, (tk % 60) // 30


def frame_in_superframe(tk_s: float) -> int:
    """Frame number 1..5 from tk (superframe starts at GLONASS midnight, PDF p.30)."""
    return int(tk_s // 30) % FRAMES_PER_SUPERFRAME + 1


def string_end_time(tk_s: float, m: int) -> float:
    """Satellite time (s of day) of the trailing edge of string m's time mark.

    String 1 starts at tk (the frame start); each string lasts 2 s and its time-mark
    trailing edge lies on an even second (ICD PDF p.19, p.29).
    """
    return (tk_s + 2.0 * m) % 86400.0


def superframe_string_index(frame: int, m: int) -> int:
    """Unique string number 1..75 within the superframe (as used by Table 4.12)."""
    return (frame - 1) * STRINGS_PER_FRAME + m


def almanac_slot_for(frame: int, m: int) -> int | None:
    """Nominal slot whose almanac occupies string m of frame (Table 4.1 PDF p.27)."""
    if not 6 <= m <= 15 or (frame == 5 and m >= 14):
        return None
    return (frame - 1) * 5 + (m - 6) // 2 + 1


# ==========================================================================
# Ephemeris / almanac <-> strings
# ==========================================================================
@dataclass(frozen=True)
class AlmanacEntry:
    """Non-immediate data for one satellite (strings 6-15, Table 4.9 PDF p.39-40)."""

    slot: int
    channel: int
    healthy: bool  # C_n^A (1 = operable)
    m_type: int
    tau_a_s: float
    lambda_sc: float  # longitude of first ascending node in N^A day, semicircles
    t_lambda_s: float
    delta_i_sc: float
    delta_t_s: float
    delta_t_dot: float
    eps: float
    omega_sc: float
    na: int | None = None

    @property
    def lambda_rad(self) -> float:
        return self.lambda_sc * math.pi

    @property
    def inclination_rad(self) -> float:
        """Mean inclination 63 deg + delta_i (ICD PDF p.37)."""
        return math.radians(63.0) + self.delta_i_sc * math.pi

    @property
    def draconic_period_s(self) -> float:
        """Mean Draconian period 43200 s + delta_T (ICD PDF p.37)."""
        return 43200.0 + self.delta_t_s

    @property
    def omega_rad(self) -> float:
        return self.omega_sc * math.pi


def ephemeris_to_strings(
    eph: Ephemeris,
    *,
    tk_s: float | None = None,
    tau_c_s: float = 0.0,
    tau_gps_s: float = 0.0,
    na: int | None = None,
) -> list[int]:
    """Encode strings 1-5 (immediate data + time parameters) of one frame."""
    tk = eph.tk_s if tk_s is None else tk_s
    if tk is None:
        tk = max(0.0, eph.tb_s - 900.0)
    h, mi, s30 = split_tk(tk)
    tb_raw = int(round(eph.tb_s / 900.0))
    if abs(tb_raw * 900.0 - eph.tb_s) > 1e-6:
        raise ValueError(f"tb_s={eph.tb_s} is not a multiple of 15 min")
    nt, n4 = eph.nt_day, eph.n4
    if (nt is None or n4 is None) and eph.date is not None:
        nt_d, n4_d = date_to_nt_n4(eph.date)
        nt = nt_d if nt is None else nt
        n4 = n4_d if n4 is None else n4
    nt = 1 if nt is None else nt
    n4 = 1 if n4 is None else n4
    s1 = pack_string(1, {"p1": eph.p1, "tk_h": h, "tk_m": mi, "tk_30s": s30,
                         "vx": eph.vel_mps[0], "ax": eph.acc_mps2[0], "x": eph.pos_m[0]})
    s2 = pack_string(2, {"bn": eph.health, "p2": eph.p2, "tb": tb_raw * 900.0,
                         "vy": eph.vel_mps[1], "ay": eph.acc_mps2[1], "y": eph.pos_m[1]})
    s3 = pack_string(3, {"p3": eph.p3, "gamma_n": eph.gamma_n, "p": eph.p, "ln": eph.ln,
                         "vz": eph.vel_mps[2], "az": eph.acc_mps2[2], "z": eph.pos_m[2]})
    s4 = pack_string(4, {"tau_n": eph.tau_n_s, "delta_tau_n": eph.delta_tau_n_s,
                         "en": eph.age_days, "p4": eph.p4, "ft": eph.ft, "nt": nt,
                         "n": eph.slot, "m_type": eph.m_type})
    s5 = pack_string(5, {"na": nt if na is None else na, "tau_c": tau_c_s, "n4": n4,
                         "tau_gps": tau_gps_s, "ln": eph.ln})
    return [s1, s2, s3, s4, s5]  # fmt: skip


def ephemeris_from_strings(strings: dict[int, NavString], freq_num: int | None = None) -> Ephemeris:
    """Assemble an :class:`Ephemeris` from decoded strings 1-4 (5 optional).

    The caller must ensure the strings belong to the same frame (see
    :class:`NavDecoder`). ``freq_num`` comes from the tracking channel or almanac.
    """
    for m in (1, 2, 3, 4):
        if m not in strings:
            raise ValueError(f"string {m} missing")
    v1, v2, v3, v4 = (strings[m].values for m in (1, 2, 3, 4))
    r1, r2, r3, r4 = (strings[m].raw for m in (1, 2, 3, 4))
    v5 = strings[5].values if 5 in strings else None
    r5 = strings[5].raw if 5 in strings else None
    date = None
    if r5 is not None and 1 <= r4["nt"] <= 1461 and 1 <= r5["n4"] <= 31:
        date = nt_n4_to_date(r4["nt"], r5["n4"])
    return Ephemeris(
        slot=r4["n"],
        tb_s=v2["tb"],
        pos_m=(v1["x"], v2["y"], v3["z"]),
        vel_mps=(v1["vx"], v2["vy"], v3["vz"]),
        acc_mps2=(v1["ax"], v2["ay"], v3["az"]),
        tau_n_s=v4["tau_n"],
        gamma_n=v3["gamma_n"],
        freq_num=freq_num,
        delta_tau_n_s=v4["delta_tau_n"],
        health=r2["bn"],
        ln=r3["ln"],
        age_days=r4["en"],
        p=r3["p"],
        p1=r1["p1"],
        p2=r2["p2"],
        p3=r3["p3"],
        p4=r4["p4"],
        ft=r4["ft"],
        m_type=r4["m_type"],
        nt_day=r4["nt"],
        n4=r5["n4"] if r5 else None,
        tk_s=v1["tk"],
        tau_c_s=v5["tau_c"] if v5 else None,
        tau_gps_s=v5["tau_gps"] if v5 else None,
        date=date,
    )


def almanac_to_strings(a: AlmanacEntry, ln: int = 0) -> tuple[int, int]:
    """Encode one satellite's almanac as the (even-numbered, odd-numbered) pair.

    ``ln`` is bit 9 of the second string: the health flag of the *transmitting*
    satellite (Table 4.6 lists l_n in strings 5, 7, ..., 15 as immediate data), not
    of the almanac satellite. The returned words carry placeholder string numbers
    6 and 7; use :func:`with_string_number`.
    """
    va = {"cn": int(a.healthy), "mn": a.m_type, "slot": a.slot, "tau_a": a.tau_a_s,
          "lambda_a": a.lambda_sc, "delta_i": a.delta_i_sc, "eps": a.eps}
    vb = {"omega": a.omega_sc, "t_lambda": a.t_lambda_s, "delta_t": a.delta_t_s,
          "delta_t_dot": a.delta_t_dot, "hn": channel_to_h(a.channel), "ln": ln}
    return pack_string(6, va), pack_string(7, vb)  # fmt: skip


def with_string_number(word: int, m: int) -> int:
    return add_hamming(set_bits(word, M_FIELD.msb, M_FIELD.lsb, m))


def almanac_from_strings(sa: NavString, sb: NavString, na: int | None = None) -> AlmanacEntry:
    ra, va, rb, vb = sa.raw, sa.values, sb.raw, sb.values
    return AlmanacEntry(
        slot=ra["slot"],
        channel=h_to_channel(rb["hn"]),
        healthy=bool(ra["cn"]),
        m_type=ra["mn"],
        tau_a_s=va["tau_a"],
        lambda_sc=va["lambda_a"],
        t_lambda_s=vb["t_lambda"],
        delta_i_sc=va["delta_i"],
        delta_t_s=vb["delta_t"],
        delta_t_dot=vb["delta_t_dot"],
        eps=va["eps"],
        omega_sc=vb["omega"],
        na=na,
    )


def encode_frame(
    frame: int,
    eph: Ephemeris,
    almanac: dict[int, AlmanacEntry] | None = None,
    *,
    tk_s: float,
    tau_c_s: float = 0.0,
    tau_gps_s: float = 0.0,
    na: int | None = None,
    b1_s: float = 0.0,
    b2: float = 0.0,
    kp: int = 0,
) -> list[int]:
    """15 string words of frame ``frame`` (1..5) starting at satellite time ``tk_s``.

    Almanac entries missing from ``almanac`` are sent as all-zero almanac strings
    with the nominal slot number (a real satellite would send C_n^A = 0).
    """
    almanac = almanac or {}
    p3 = 0 if frame == 5 else 1
    words = ephemeris_to_strings(eph.with_(p3=p3), tk_s=tk_s, tau_c_s=tau_c_s,
                                 tau_gps_s=tau_gps_s, na=na)  # fmt: skip
    for m in range(6, 16, 2):
        slot = almanac_slot_for(frame, m)
        if slot is None:  # frame 5, strings 14-15
            words.append(pack_string(14, {"b1": b1_s, "b2": b2, "kp": kp}, 5))
            words.append(pack_string(15, {"ln": eph.ln}, 5))
            continue
        a = almanac.get(slot)
        if a is None:
            wa = pack_string(m, {"slot": slot})
            wb = pack_string(m + 1, {"ln": eph.ln})
        else:
            wa, wb = almanac_to_strings(a, eph.ln)
        words += [with_string_number(wa, m), with_string_number(wb, m + 1)]
    return words


def encode_superframe(eph: Ephemeris, almanac=None, *, superframe_start_s: float, **kw) -> list[int]:
    """75 string words of one superframe. ``superframe_start_s`` must be a multiple of 150 s."""
    if superframe_start_s % 150:
        raise ValueError("superframes start at multiples of 150 s after GLONASS midnight")
    out: list[int] = []
    for f in range(1, 6):
        out += encode_frame(f, eph, almanac, tk_s=superframe_start_s + 30.0 * (f - 1), **kw)
    return out


def words_to_data_bits(words) -> np.ndarray:
    """String words -> ``(n, 85)`` relative-coded bits for ``Satellite(data_bits=...)``."""
    return np.stack([relative_encode(w) for w in words])


def simulator_data_bits(eph: Ephemeris, almanac=None, *, start_s: float, n_strings: int, **kw) -> np.ndarray:
    """ICD-valid transmitted bits for :mod:`glonass.simulate`.

    Returns ``(n_strings, 85)`` bits starting with the string that begins at satellite
    time ``start_s`` (a multiple of 2 s). Use as ``Satellite(k, data_bits=...)`` and
    ``simulate(..., modulate_data=True)``; the simulator adds the meander and time mark.
    With ``symbol_offset_s=0`` capture sample 0 is then satellite time ``start_s``
    (the simulator repeats the rows cyclically if the capture is longer).
    """
    if start_s % 2:
        raise ValueError("strings start on even seconds")
    sf0 = (start_s // 150) * 150
    words: list[int] = []
    sf = sf0
    while len(words) < (start_s - sf0) / 2 + n_strings:
        words += encode_superframe(eph, almanac, superframe_start_s=sf % 86400, **kw)
        sf += 150
    first = int((start_s - sf0) // 2)
    return words_to_data_bits(words[first : first + n_strings])


# ==========================================================================
# Symbol stream -> strings
# ==========================================================================
def time_mark_correlation(symbols) -> np.ndarray:
    """Normalised correlation of a bipolar symbol stream with the time mark.

    ``out[j]`` correlates ``symbols[j : j + 30]``; +1 is a perfect upright match, -1 a
    perfect inverted match. Soft inputs are normalised by their mean magnitude.
    """
    s = np.asarray(symbols, dtype=np.float64).ravel()
    if s.size < TIME_MARK_LEN:
        return np.zeros(0)
    num = np.correlate(s, TIME_MARK_BIPOLAR, mode="valid")
    den = np.convolve(np.abs(s), np.ones(TIME_MARK_LEN), mode="valid")
    return num / np.maximum(den, 1e-30)


@dataclass
class StringAssembler:
    """Incremental 10 ms symbol stream -> decoded strings.

    Feed prompt-correlator signs or soft values (one per 10 ms symbol, bipolar;
    positive = 0) with :meth:`push`. The assembler searches for the 30-chip time mark
    and locks to the 200-symbol string period. The time mark also gives bit sync: the
    first data symbol of a string is the one right after a time mark.

    A lock is *confirmed* only when two time marks 200 symbols apart both correlate
    above ``threshold``; a first hit that is not followed by a second one is treated
    as a false alarm and the search resumes just after it. Once confirmed, a string is
    emitted when at least one of its two bracketing time marks is good, and the lock
    is dropped after more than ``max_misses`` consecutive weak time marks. A string is
    therefore emitted only once the following time mark has arrived (0.3 s latency).

    ``threshold`` is on the normalised correlation (:func:`time_mark_correlation`);
    0.8 = at most 3 of 30 hard chips wrong. Manchester-coded data cannot contain the
    time mark's 5-chip run, so data never reaches that level.
    """

    threshold: float = 0.8
    max_misses: int = 3
    _buf: np.ndarray = field(default_factory=lambda: np.zeros(0))
    _base: int = 0  # absolute symbol index of _buf[0]
    _lock: int | None = None  # absolute index of the first data symbol of next string
    _confirmed: bool = False
    _misses: int = 0

    @property
    def locked(self) -> bool:
        return self._lock is not None and self._confirmed

    def _tm_corr(self, end: int) -> float:
        """Time-mark correlation of the 30 buffered symbols ending before ``end``."""
        c = time_mark_correlation(self._buf[end - TIME_MARK_LEN : end])
        return float(c[0]) if c.size else 0.0

    def push(self, symbols) -> list[NavString]:
        self._buf = np.concatenate([self._buf, np.asarray(symbols, dtype=np.float64).ravel()])
        out: list[NavString] = []
        while True:
            if self._lock is None and not self._acquire():
                break
            start = self._lock - self._base
            end = start + DATA_SYMBOLS + TIME_MARK_LEN
            if end > self._buf.size:
                break
            q_prev = self._tm_corr(start)
            q_next = self._tm_corr(end)
            good_prev = abs(q_prev) >= self.threshold
            good_next = abs(q_next) >= self.threshold
            if not self._confirmed:
                if not (good_prev and good_next):
                    # false acquisition: forget it and search again after that hit
                    drop = start - TIME_MARK_LEN + 1
                    self._buf = self._buf[drop:]
                    self._base += drop
                    self._lock = None
                    continue
                self._confirmed = True
            self._misses = 0 if good_next else self._misses + 1
            if good_prev or good_next:
                # Decode without polarity correction: the relative code is immune to
                # a sign flip, and the raw c85 then reports the carrier polarity.
                tx, _soft = symbols_to_tx_bits(self._buf[start : start + DATA_SYMBOLS])
                ns = decode_tx_bits(tx)
                ns.symbol_index = self._lock
                ns.time_mark_corr = q_prev
                out.append(ns)
            self._lock += STRING_SYMBOLS
            self._trim()
            if self._misses > self.max_misses:
                self._lock = None
                self._confirmed = False
        return out

    def _acquire(self) -> bool:
        corr = time_mark_correlation(self._buf)
        hits = np.flatnonzero(np.abs(corr) >= self.threshold)
        if hits.size == 0:
            keep = TIME_MARK_LEN - 1
            if self._buf.size > keep:
                self._base += self._buf.size - keep
                self._buf = self._buf[-keep:]
            return False
        j = int(hits[0])
        # take the best peak in a small neighbourhood (soft inputs)
        win = slice(j, min(j + 3, corr.size))
        j = win.start + int(np.argmax(np.abs(corr[win])))
        self._lock = self._base + j + TIME_MARK_LEN
        self._confirmed = False
        self._misses = 0
        return True

    def _trim(self) -> None:
        keep_from = self._lock - self._base - TIME_MARK_LEN
        if keep_from > 0:
            self._buf = self._buf[keep_from:]
            self._base += keep_from


def strings_from_symbols(symbols, **kw) -> list[NavString]:
    """One-shot convenience wrapper around :class:`StringAssembler`."""
    return StringAssembler(**kw).push(symbols)


# ==========================================================================
# Frame-level decoder
# ==========================================================================
def _eph_key(e: Ephemeris) -> tuple:
    return (e.slot, e.tb_s, e.pos_m, e.vel_mps, e.acc_mps2, e.tau_n_s, e.gamma_n, e.health)


@dataclass
class NavDecoder:
    """Collects decoded strings of one satellite into ephemerides and almanac.

    Strings must be pushed in reception order. Strings 1-4 are combined only when they
    were received consecutively within one frame (so they share one tb). The frame
    number within the superframe is taken from tk of string 1.
    """

    freq_num: int | None = None
    ephemeris: Ephemeris | None = None
    almanac: dict[int, AlmanacEntry] = field(default_factory=dict)
    time_params: dict[str, float] = field(default_factory=dict)
    frame: int | None = None
    tk_s: float | None = None
    _cur: dict[int, NavString] = field(default_factory=dict)
    _last_m: int | None = None
    _pending_alm: NavString | None = None
    n_erased: int = 0

    def push(self, ns: NavString) -> Ephemeris | None:
        """Add one string; returns a new Ephemeris when one has just been completed."""
        if not ns.valid:
            self.n_erased += 1
            self._last_m = None
            self._pending_alm = None
            return None
        m = ns.m
        if not 1 <= m <= STRINGS_PER_FRAME:
            self._last_m = None
            return None
        if m == 1:
            self._cur = {}
            self.tk_s = ns.values["tk"]
            self.frame = frame_in_superframe(self.tk_s)
        elif self._last_m is None or m != self._last_m + 1:
            # a gap: this string can no longer be tied to a known frame
            self._cur = {}
            self.frame = None
        self._last_m = m
        if self.frame == 5 and m in (14, 15):
            h = ns.hamming
            ns = unpack_string(ns.word, 5)
            ns.hamming = h
        ns.frame = self.frame
        self._cur[m] = ns
        new = None
        if m <= 5:
            if m == 5:
                self.time_params.update({k: ns.values[k] for k in ("na", "tau_c", "n4", "tau_gps")})
            if m in (4, 5) and all(k in self._cur for k in (1, 2, 3, 4)):
                eph = ephemeris_from_strings(self._cur, self.freq_num)
                if self.ephemeris is None or _eph_key(eph) != _eph_key(self.ephemeris) or (
                    m == 5 and self.ephemeris.date is None and eph.date is not None
                ):
                    new = eph
                self.ephemeris = eph
        elif ns.kind == "alm_a":
            self._pending_alm = ns
        elif ns.kind == "alm_b" and self._pending_alm is not None and self._pending_alm.m == m - 1:
            a = almanac_from_strings(self._pending_alm, ns, na=int(self.time_params.get("na", 0)) or None)
            self.almanac[a.slot] = a
            self._pending_alm = None
        elif ns.kind == "f5s14":
            self.time_params.update({k: ns.values[k] for k in ("b1", "b2", "kp")})
        return new
