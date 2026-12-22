"""On-disk and on-wire format for MAX2769B 2-bit sign/magnitude I/Q captures.

This is the one place that knows how the RF module's four ADC pins become bytes, how bytes
become complex samples, and how a synthetic float capture is turned into the same
bytes, so the acquisition pipeline can be graded on quantised data without a board. The
gateware (``adc_capture.v``, ``sample_hub.v``) and the host tools (``scripts/acquire_live.py``,
``scripts/acquire_assisted.py``) follow the conventions defined here.

Format ``glonass-2bit-sm-v1``
-----------------------------
One 4-bit nibble per complex sample, two samples per byte::

    bit 3  I1  I sign       (1 = negative)
    bit 2  I0  I magnitude  (1 = outer level, |I| = 3; 0 = inner level, |I| = 1)
    bit 1  Q1  Q sign
    bit 0  Q0  Q magnitude

    byte[k] bits[3:0] = sample 2k,  bits[7:4] = sample 2k+1

Bytes are stored in order, so the stream is simply the nibble sequence little-end
first. An odd sample count leaves the top nibble of the last byte as padding (written
as 0); the sidecar's ``n_samples`` says how many nibbles are real.

Why the nibble means that -- MAX2769B datasheet 19-5875 Rev 2, read locally
---------------------------------------------------------------------------
* p.15, "ADC": *"The sampled output is provided in a 2-bit format (1-bit magnitude and
  1-bit sign) by default ... MSB bits are output at I1 or Q1 pins and LSB bits are
  output at I0 or Q0 pins, for I or Q channel, respectively."* So ``I1``/``Q1`` carry
  the sign and ``I0``/``Q0`` the magnitude (FW-7).
* p.14, Table 2 "Output Data Format", sign/magnitude 2b column: integer values +7/+5
  -> ``01``, +3/+1 -> ``00``, -1/-3 -> ``10``, -5/-7 -> ``11``. The first (MSB) bit is
  the sign with **1 = negative**, the second (LSB) is the magnitude.
* p.15, Figure 2: *"The variable T = 1 designates the location of the magnitude
  threshold for the 2-bit case"* -- the reconstruction levels are +/-1 and +/-3 with the
  magnitude decision at |x| = 1. That is the ``LEVELS`` table below.
* p.13, "Automatic Gain Control (AGC)": *"An algorithm operates by counting the number
  of magnitude bits over 512 ADC clock cycles and comparing the magnitude bit count to
  the reference value provided through a control word (GAINREF) ... to achieve the
  magnitude bit density of 33%, which is optimal for a 2-bit converter, program the
  GAINREF to 170, so that 170/512 = 33%."* The default :func:`quantise` reproduces
  exactly this: the threshold is placed so 170/512 of the samples set the magnitude
  bit. Table 8 (p.20) gives GAINREF POR = 170d and AGCMODE 00 = "independent I and Q",
  which is why the threshold is chosen per channel.
* p.20, Table 8: FORMAT ``01`` = sign and magnitude (POR), BITS ``010`` = 2 bits
  (POR), DRVCFG ``00`` = CMOS logic (POR). The design keeps all three (see
  :func:`glonass.max2769b.conf2`), so this module never has to handle the unsigned or
  two's-complement encodings.

Spectral convention of real captures
------------------------------------
The real MAX2769B stream is spectrally MIRRORED versus the software convention (channel k
appears at -k, Doppler f at -f; measured with an earlier development board). Captures of the
raw pins (capture source 0; ``"source": "adc"`` in the sidecar) keep the pins as they are, so
they are mirrored: conjugate them (``np.conj``) before processing, or search the "mirror"
convention of the host acquisition tools. The receiver SoC conjugates the LIVE source
in ``sample_hub.v`` (``LIVE_Q_INVERT``: the Q sign bit flipped, which is exactly conj() in
sign/magnitude), so the correlator and the firmware's acquisition snapshot (capture source 3
= the hub stream) are already in the software convention.
"""

from __future__ import annotations

import json
from dataclasses import asdict, dataclass, field, fields
from pathlib import Path
from typing import Any

import numpy as np

FORMAT_NAME = "glonass-2bit-sm-v1"
SIDECAR_SUFFIX = ".json"

DEFAULT_FS_HZ = 19.2e6  # CLKOUT_19M2: the MAX2769B reference passed through (REFDIV = 11)
DEFAULT_F_CENTER_HZ = 1602e6  # zero-IF LO, glonass.max2769b.F_LO_HZ

# Nibble bit positions -- FW-7 / INTERFACE.md, from the p.15 pin-to-bit statement.
BIT_I1 = 3  # I sign
BIT_I0 = 2  # I magnitude
BIT_Q1 = 1  # Q sign
BIT_Q0 = 0  # Q magnitude

# Reconstruction levels indexed by the magnitude bit (Figure 2, p.15: T = 1).
LEVELS = (1.0, 3.0)
MAGNITUDE_THRESHOLD = 1.0  # |x| > T sets the magnitude bit, in units where T = 1

# AGC target: GAINREF / 512 with GAINREF = 170 (p.13 prose; Table 8 p.20 POR 170d).
AGC_GAINREF = 170
AGC_COUNTER_LENGTH = 512
AGC_MAGNITUDE_DENSITY = AGC_GAINREF / AGC_COUNTER_LENGTH  # 0.332


# --------------------------------------------------------------------------
# Nibble <-> byte packing
# --------------------------------------------------------------------------
def _as_nibbles(nibbles) -> np.ndarray:
    n = np.asarray(nibbles)
    if n.ndim != 1:
        raise ValueError(f"nibble array must be 1-D, got shape {n.shape}")
    if n.size and (n.min() < 0 or n.max() > 15):
        raise ValueError("nibble values must be in 0..15")
    return n.astype(np.uint8)


def pack_nibbles(nibbles) -> bytes:
    """Pack 4-bit values two per byte: element ``2k`` in bits[3:0], ``2k+1`` in bits[7:4].

    An odd count is padded with one zero nibble in the top half of the last byte.
    """
    n = _as_nibbles(nibbles)
    if n.size % 2:
        n = np.concatenate([n, np.zeros(1, dtype=np.uint8)])
    lo = n[0::2]
    hi = n[1::2]
    return (lo | (hi << 4)).astype(np.uint8).tobytes()


def unpack_nibbles(data: bytes | bytearray | memoryview | np.ndarray, n_samples: int | None = None) -> np.ndarray:
    """Inverse of :func:`pack_nibbles`. Returns ``uint8`` nibbles in sample order.

    ``n_samples`` trims the padding nibble of an odd-length capture; it must be either
    ``2 * len(data)`` or ``2 * len(data) - 1``.
    """
    b = np.frombuffer(data, dtype=np.uint8) if not isinstance(data, np.ndarray) else data.astype(np.uint8, copy=False)
    out = np.empty(2 * b.size, dtype=np.uint8)
    out[0::2] = b & 0x0F
    out[1::2] = b >> 4
    if n_samples is not None:
        if not (out.size - 1 <= n_samples <= out.size):
            raise ValueError(
                f"n_samples={n_samples} inconsistent with {b.size} bytes "
                f"({out.size} nibbles); expected {out.size - 1} or {out.size}"
            )
        out = out[:n_samples]
    return out


# --------------------------------------------------------------------------
# Nibble <-> complex level
# --------------------------------------------------------------------------
def decode_levels(nibbles) -> np.ndarray:
    """FW-7 decode: ``I = (-1 if I1 else +1) * (3 if I0 else 1)``, same for Q.

    Returns ``complex64`` with real and imaginary parts in ``{-3, -1, +1, +3}``.
    """
    n = _as_nibbles(nibbles)
    i_sign = np.where((n >> BIT_I1) & 1, -1.0, 1.0)
    i_mag = np.where((n >> BIT_I0) & 1, LEVELS[1], LEVELS[0])
    q_sign = np.where((n >> BIT_Q1) & 1, -1.0, 1.0)
    q_mag = np.where((n >> BIT_Q0) & 1, LEVELS[1], LEVELS[0])
    return (i_sign * i_mag + 1j * (q_sign * q_mag)).astype(np.complex64)


def encode_levels(iq) -> np.ndarray:
    """Inverse of :func:`decode_levels`: complex samples already on the ``{+/-1, +/-3}``
    grid become nibbles. Raises if any component is off-grid -- use :func:`quantise`
    for arbitrary float data."""
    x = np.asarray(iq)
    if x.ndim != 1:
        raise ValueError(f"iq must be 1-D, got shape {x.shape}")
    re = np.real(x).astype(np.float64)
    im = np.imag(x).astype(np.float64)
    for name, comp in (("I", re), ("Q", im)):
        mag = np.abs(comp)
        if x.size and not np.all((mag == LEVELS[0]) | (mag == LEVELS[1])):
            raise ValueError(
                f"{name} component has values off the {{+/-1, +/-3}} grid; "
                "quantise() first"
            )
    i1 = (re < 0).astype(np.uint8)
    i0 = (np.abs(re) > MAGNITUDE_THRESHOLD).astype(np.uint8)
    q1 = (im < 0).astype(np.uint8)
    q0 = (np.abs(im) > MAGNITUDE_THRESHOLD).astype(np.uint8)
    return (i1 << BIT_I1) | (i0 << BIT_I0) | (q1 << BIT_Q1) | (q0 << BIT_Q0)


def pack(iq) -> bytes:
    """Complex samples on the ``{+/-1, +/-3}`` grid -> packed bytes."""
    return pack_nibbles(encode_levels(iq))


def unpack(data, n_samples: int | None = None) -> np.ndarray:
    """Packed bytes -> ``complex64`` samples (FW-7 decode)."""
    return decode_levels(unpack_nibbles(data, n_samples))


# --------------------------------------------------------------------------
# 2-bit sign/magnitude ADC model
# --------------------------------------------------------------------------
def agc_threshold(x, density: float = AGC_MAGNITUDE_DENSITY) -> float:
    """Magnitude threshold that makes a fraction ``density`` of ``|x|`` exceed it.

    This is what the chip's AGC converges to: it counts magnitude bits over 512 clocks
    and steers the PGA until the count matches GAINREF (p.13). Here the gain is
    implicit -- the threshold moves instead of the signal, which is the same decision.
    """
    x = np.asarray(x, dtype=np.float64)
    if x.size == 0:
        raise ValueError("cannot choose a threshold for an empty capture")
    if not 0.0 < density < 1.0:
        raise ValueError("density must be in (0, 1)")
    return float(np.quantile(np.abs(x), 1.0 - density))


def quantise_levels(iq, gain: float | None = None, density: float = AGC_MAGNITUDE_DENSITY):
    """2-bit sign/magnitude ADC model. Returns ``(levels, (t_i, t_q))``.

    ``levels`` is ``complex64`` on the ``{+/-1, +/-3}`` grid. The sign bit is
    ``x < 0`` (exact zero counts as positive). The magnitude bit is ``|x| > T``:

    * ``gain=None`` (default): AGC mode. ``T`` is chosen per channel so that
      ``density`` (default 170/512) of the samples set the magnitude bit -- the
      MAX2769B GAINREF target. I and Q get independent thresholds (Table 8 p.20,
      AGCMODE 00 = independent I and Q).
    * ``gain=g``: fixed gain. The converter sees ``g * x`` and its threshold sits at
      ``T = 1`` (Figure 2 p.15), so the magnitude bit is ``|x| > 1/g``.
    """
    x = np.asarray(iq)
    if x.ndim != 1:
        raise ValueError(f"iq must be 1-D, got shape {x.shape}")
    re = np.real(x).astype(np.float64)
    im = np.imag(x).astype(np.float64)

    if gain is None:
        t_i = agc_threshold(re, density)
        t_q = agc_threshold(im, density)
    else:
        if gain <= 0:
            raise ValueError("gain must be positive")
        t_i = t_q = MAGNITUDE_THRESHOLD / float(gain)

    i = np.where(re < 0, -1.0, 1.0) * np.where(np.abs(re) > t_i, LEVELS[1], LEVELS[0])
    q = np.where(im < 0, -1.0, 1.0) * np.where(np.abs(im) > t_q, LEVELS[1], LEVELS[0])
    return (i + 1j * q).astype(np.complex64), (t_i, t_q)


def quantise(iq, gain: float | None = None, density: float = AGC_MAGNITUDE_DENSITY) -> bytes:
    """Float complex baseband -> packed 2-bit sign/magnitude bytes. See :func:`quantise_levels`."""
    levels, _ = quantise_levels(iq, gain=gain, density=density)
    return pack(levels)


def magnitude_bit_density(data_or_levels) -> tuple[float, float]:
    """Fraction of samples with the magnitude bit set, ``(I, Q)``. Bench check against
    170/512: a healthy AGC lands within a few percent of 0.33 on both channels."""
    x = np.asarray(data_or_levels)
    if x.dtype.kind in "iu" and x.ndim == 1 and not np.iscomplexobj(x):
        n = _as_nibbles(x)
        return float(np.mean((n >> BIT_I0) & 1)), float(np.mean((n >> BIT_Q0) & 1))
    if np.iscomplexobj(x):
        return float(np.mean(np.abs(np.real(x)) > MAGNITUDE_THRESHOLD)), float(
            np.mean(np.abs(np.imag(x)) > MAGNITUDE_THRESHOLD)
        )
    raise TypeError("expected a uint8 nibble array or a complex level array")


# --------------------------------------------------------------------------
# Test pattern (CONTROL bit1 = 1): a free-running 4-bit counter in the nibble slot
# --------------------------------------------------------------------------
def make_pattern(n: int, start: int = 0) -> np.ndarray:
    """``n`` nibbles of the gateware's test pattern: ``(start + k) mod 16``."""
    return ((np.arange(n, dtype=np.int64) + start) % 16).astype(np.uint8)


def pattern_discontinuities(nibbles) -> np.ndarray:
    """Indices ``i`` where ``nibbles[i+1] != (nibbles[i] + 1) mod 16``.

    Zero length means the counter never skipped: no sample was dropped in this
    capture. Any starting value is accepted.
    """
    n = _as_nibbles(nibbles)
    if n.size < 2:
        return np.zeros(0, dtype=np.int64)
    step = (n[1:].astype(np.int16) - n[:-1].astype(np.int16)) % 16
    return np.flatnonzero(step != 1).astype(np.int64)


# --------------------------------------------------------------------------
# Sidecar metadata
# --------------------------------------------------------------------------
@dataclass
class CaptureMeta:
    """What a ``.iq`` file cannot say about itself. Serialised as ``<file>.iq.json``.

    ``timestamp`` is a string supplied by the caller (the library never reads the
    clock, so writing is deterministic). ``capture_len`` is the CAPTURE_LEN_SAMPLES
    register value requested; ``n_samples`` is how many nibbles are real in the file.
    """

    n_samples: int
    capture_len: int
    board: str
    timestamp: str
    fs: float = DEFAULT_FS_HZ
    f_center: float = DEFAULT_F_CENTER_HZ
    format: str = FORMAT_NAME
    source: str = "adc"  # "adc" | "pattern" | "simulated"
    extra: dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        d = asdict(self)
        extra = d.pop("extra")
        d.update(extra)  # flatten so the JSON is one level
        return d

    @classmethod
    def from_dict(cls, d: dict[str, Any]) -> "CaptureMeta":
        known = {f.name for f in fields(cls)} - {"extra"}
        kwargs = {k: d[k] for k in known if k in d}
        missing = {"n_samples", "capture_len", "board", "timestamp"} - set(kwargs)
        if missing:
            raise ValueError(f"sidecar missing required keys: {sorted(missing)}")
        extra = {k: v for k, v in d.items() if k not in known}
        meta = cls(**kwargs, extra=extra)
        if meta.format != FORMAT_NAME:
            raise ValueError(f"unsupported capture format {meta.format!r}; expected {FORMAT_NAME!r}")
        return meta

    @property
    def n_bytes(self) -> int:
        return (self.n_samples + 1) // 2

    @property
    def duration_s(self) -> float:
        return self.n_samples / self.fs


def sidecar_path(iq_path) -> Path:
    return Path(str(iq_path) + SIDECAR_SUFFIX)


def dumps_sidecar(meta: CaptureMeta) -> str:
    """Deterministic JSON text (sorted keys, 2-space indent, trailing newline)."""
    return json.dumps(meta.to_dict(), indent=2, sort_keys=True) + "\n"


def loads_sidecar(text: str) -> CaptureMeta:
    return CaptureMeta.from_dict(json.loads(text))


def write_sidecar(iq_path, meta: CaptureMeta) -> Path:
    p = sidecar_path(iq_path)
    p.write_text(dumps_sidecar(meta), encoding="utf-8")
    return p


def read_sidecar(iq_path) -> CaptureMeta:
    p = sidecar_path(iq_path)
    if not p.exists():
        raise FileNotFoundError(f"no sidecar {p}")
    return loads_sidecar(p.read_text(encoding="utf-8"))


def write_capture(iq_path, data: bytes, meta: CaptureMeta) -> tuple[Path, Path]:
    """Write the packed bytes and the sidecar. Checks the byte count against ``n_samples``."""
    if len(data) != meta.n_bytes:
        raise ValueError(f"{len(data)} bytes but n_samples={meta.n_samples} needs {meta.n_bytes}")
    p = Path(iq_path)
    p.write_bytes(bytes(data))
    return p, write_sidecar(p, meta)


def read_capture(iq_path) -> tuple[np.ndarray, CaptureMeta]:
    """Read ``.iq`` + sidecar -> ``(complex64 samples, meta)``."""
    p = Path(iq_path)
    meta = read_sidecar(p)
    data = p.read_bytes()
    if len(data) != meta.n_bytes:
        raise ValueError(f"{p}: {len(data)} bytes on disk, sidecar says {meta.n_bytes}")
    return unpack(data, meta.n_samples), meta


def read_capture_nibbles(iq_path) -> tuple[np.ndarray, CaptureMeta | None]:
    """Read raw nibbles (for the test pattern). Tolerates a missing sidecar."""
    p = Path(iq_path)
    data = p.read_bytes()
    try:
        meta = read_sidecar(p)
    except FileNotFoundError:
        return unpack_nibbles(data), None
    return unpack_nibbles(data, meta.n_samples), meta


__all__ = [
    "FORMAT_NAME",
    "DEFAULT_FS_HZ",
    "DEFAULT_F_CENTER_HZ",
    "BIT_I1",
    "BIT_I0",
    "BIT_Q1",
    "BIT_Q0",
    "LEVELS",
    "AGC_MAGNITUDE_DENSITY",
    "pack_nibbles",
    "unpack_nibbles",
    "decode_levels",
    "encode_levels",
    "pack",
    "unpack",
    "agc_threshold",
    "quantise_levels",
    "quantise",
    "magnitude_bit_density",
    "make_pattern",
    "pattern_discontinuities",
    "CaptureMeta",
    "sidecar_path",
    "dumps_sidecar",
    "loads_sidecar",
    "write_sidecar",
    "read_sidecar",
    "write_capture",
    "read_capture",
    "read_capture_nibbles",
]
