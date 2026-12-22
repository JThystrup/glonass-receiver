"""Long, realistic 2-bit captures built from :func:`glonass.simulate.simulate`.

:func:`glonass.simulate.simulate` generates one complex array in one go and shares
one symbol timing between all satellites. Tracking tests need seconds of 19.2 MSPS
data (57.6 M samples per 3 s -- too much as complex128) and, like the real signal,
each satellite's 10 ms symbols must start on *its own* code epochs. This module
drives ``simulate`` block by block, one satellite at a time with the noise turned
off, advancing each satellite's code phase, carrier phase and symbol offset to the
block start, then adds seeded noise and quantises through
:mod:`glonass.capture_format` exactly like the MAX2769B ADC (2-bit sign/magnitude,
AGC magnitude density 170/512). The result is FW-7 nibbles -- the same bytes the
FPGA captures.

Satellite timing model: ``tx(t) = tx_time_s + t * (1 + doppler / f_k)`` is the
satellite time being received at receiver time ``t``, counted from the start of
string 0 of ``data_bits``. The code phase is ``511000 * tx mod 511`` chips and the
symbol index is ``floor(tx / 10 ms)``, so code epochs, symbol edges and the string
boundary (end of the time mark) coincide, as in the ICD.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
from scipy.special import erfcinv

from .capture_format import AGC_MAGNITUDE_DENSITY, encode_levels, quantise_levels
from .constants import (
    CODE_CHIPS,
    CODE_RATE_HZ,
    L1_BASE_HZ,
    STRING_DATA_BITS,
    STRING_S,
    channel_frequency,
)
from .simulate import Satellite, simulate


@dataclass
class SimSatellite:
    """One satellite for :func:`synth_capture`.

    ``tx_time_s`` is the satellite (transmit) time at receiver ``t = 0`` measured from
    the start of string 0; it fixes both the code phase and the position in the
    navigation frame. ``data_bits`` is ``(n_strings, 85)``; string ``m`` uses row
    ``m % n_strings`` (the tiling :func:`glonass.simulate.nav_symbols` applies).
    """

    k: int
    cn0_dbhz: float = 45.0
    doppler_hz: float = 0.0
    tx_time_s: float = 0.0
    carrier_phase_rad: float = 0.0
    data_bits: np.ndarray | None = None

    @property
    def rate_scale(self) -> float:
        return 1.0 + self.doppler_hz / channel_frequency(self.k)

    @property
    def code_rate_hz(self) -> float:
        return CODE_RATE_HZ * self.rate_scale

    def tx_time(self, t):
        return self.tx_time_s + np.asarray(t, dtype=np.float64) * self.rate_scale

    def code_phase_chips(self, t):
        """True code phase (chips, 0..511) of the received signal at receiver time ``t``."""
        return np.mod(self.tx_time(t) * CODE_RATE_HZ, CODE_CHIPS)

    def string_boundary_times(self, t0: float, t1: float) -> tuple[np.ndarray, np.ndarray]:
        """Receiver times in ``[t0, t1]`` where a string ends (end of the time mark),
        and the index ``m`` of the string that *starts* there."""
        m0 = int(np.ceil(self.tx_time(t0) / STRING_S))
        m1 = int(np.floor(self.tx_time(t1) / STRING_S))
        m = np.arange(m0, m1 + 1)
        t = (m * STRING_S - self.tx_time_s) / self.rate_scale
        return t, m

    def bits_of_string(self, m: int) -> np.ndarray:
        bits = np.atleast_2d(np.asarray(self.data_bits))
        return bits[m % bits.shape[0]].astype(np.int8)


@dataclass
class SimCapture:
    nibbles: np.ndarray  # uint8, one FW-7 nibble per sample
    fs: float
    f_center: float
    satellites: list[SimSatellite]
    threshold: float
    seed: int
    meta: dict = field(default_factory=dict)

    @property
    def n_samples(self) -> int:
        return int(self.nibbles.size)

    @property
    def duration_s(self) -> float:
        return self.n_samples / self.fs


def agc_threshold_for(satellites: list[SimSatellite], fs: float,
                      density: float = AGC_MAGNITUDE_DENSITY) -> float:
    """Magnitude threshold a settled AGC converges to (per I or Q component).

    Each component is Gaussian with variance ``0.5 + sum(A^2) / 2`` (unit-power
    complex noise plus the satellites, ``A^2 = 10^(CN0/10) / fs`` as in
    :mod:`glonass.simulate`), and ``P(|x| > T) = erfc(T / (sigma sqrt 2)) = density``.
    Deterministic, unlike a per-block quantile.
    """
    p_sig = sum(10.0 ** (s.cn0_dbhz / 10.0) / fs for s in satellites)
    sigma = np.sqrt(0.5 + p_sig / 2.0)
    return float(sigma * np.sqrt(2.0) * erfcinv(density))


def synth_capture(
    satellites: list[SimSatellite],
    duration_s: float,
    fs: float = 19.2e6,
    f_center: float = L1_BASE_HZ,
    seed: int = 0,
    block_s: float = 0.02,
    noise: bool = True,
) -> SimCapture:
    """Simulate, add noise, quantise to FW-7 nibbles. Fully deterministic in ``seed``."""
    n_total = int(round(duration_s * fs))
    block_n = int(round(block_s * fs))
    out = np.empty(n_total, dtype=np.uint8)

    sats = []
    for i, s in enumerate(satellites):
        if s.data_bits is None:
            rng = np.random.default_rng([seed, 1000 + i])
            n_str = int(np.ceil((s.tx_time_s + duration_s * s.rate_scale) / STRING_S)) + 2
            s = SimSatellite(**{**s.__dict__, "data_bits": rng.integers(0, 2, (n_str, STRING_DATA_BITS))})
        sats.append(s)

    thr = agc_threshold_for(sats, fs)
    for b, n0 in enumerate(range(0, n_total, block_n)):
        n = min(block_n, n_total - n0)
        t0 = n0 / fs
        if noise:
            rng = np.random.default_rng([seed, b])
            x = (rng.standard_normal(n) + 1j * rng.standard_normal(n)) / np.sqrt(2.0)
        else:
            x = np.zeros(n, dtype=np.complex128)
        for s in sats:
            df = channel_frequency(s.k) - f_center + s.doppler_hz
            cyc0 = (df * n0 / fs) % 1.0
            sat = Satellite(
                k=s.k,
                cn0_dbhz=s.cn0_dbhz,
                doppler_hz=s.doppler_hz,
                code_phase_chips=float(s.code_phase_chips(t0)),
                carrier_phase_rad=s.carrier_phase_rad + 2.0 * np.pi * cyc0,
                data_bits=s.data_bits,
            )
            x += simulate([sat], n / fs, fs, f_center=f_center, noise=False,
                          symbol_offset_s=float(s.tx_time(t0)))
        levels, _ = quantise_levels(x, gain=1.0 / thr)
        out[n0:n0 + n] = encode_levels(levels)
    return SimCapture(nibbles=out, fs=fs, f_center=f_center, satellites=sats,
                      threshold=thr, seed=seed)


__all__ = ["SimSatellite", "SimCapture", "agc_threshold_for", "synth_capture"]
