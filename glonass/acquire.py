"""Acquisition: parallel code-phase search across the 14 FDMA channels.

Because every satellite shares one 511-chip code, this searches *frequency
channels* rather than PRNs. Per channel the search is
``Doppler bins x 511 code phases``, and the code phase dimension is done in one
shot by circular correlation in the frequency domain.

Note on adjacent channels: neighbours sit only 562.5 kHz away and carry the
identical code, but 1 ms coherent integration is a sinc with nulls every 1 kHz,
so at that offset the envelope is ``1/(pi*562.5)`` = -65 dB. The decimation
filter here therefore only has to prevent aliasing, not reject the neighbour.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy.signal import resample_poly

from .code import sample_code
from .constants import (
    CHANNELS,
    CODE_CHIPS,
    CODE_RATE_HZ,
    L1_BASE_HZ,
    MAX_DOPPLER_HZ,
    channel_frequency,
)

DEFAULT_THRESHOLD = 2.5
GUARD_CHIPS = 2.0


@dataclass
class AcquisitionResult:
    """Outcome of searching one FDMA channel."""

    k: int
    detected: bool
    metric: float  # peak / second peak, outside a +/-2 chip guard
    doppler_hz: float
    code_phase_chips: float
    cn0_dbhz: float
    carrier_hz: float
    peak_to_mean: float = 0.0
    """Peak over the off-peak mean, i.e. ``1 + SNR_post``.

    ``metric`` (peak/second-peak) drives ``detected`` because it is implicitly
    CFAR -- it needs no knowledge of the dwell length. But it saturates on long
    noncoherent dwells: as M grows the noise bins are chi-square with 2M degrees
    of freedom and concentrate around their mean (relative sigma ~ 1/sqrt(M)),
    so the second peak creeps up towards the peak. ``peak_to_mean`` does not
    saturate, and is the more informative statistic for a weak signal that a
    verification or tracking stage will confirm anyway.
    """

    def __str__(self) -> str:
        flag = "ACQ " if self.detected else "  . "
        return (
            f"{flag}k={self.k:+d}  f={self.carrier_hz / 1e6:9.4f} MHz  "
            f"metric={self.metric:5.2f}  fd={self.doppler_hz:+8.1f} Hz  "
            f"phase={self.code_phase_chips:7.2f} chip  C/N0={self.cn0_dbhz:5.1f} dB-Hz"
        )


def choose_decimation(fs: float, min_rate: float = 2.0e6) -> int:
    """Largest integer decimation keeping >= ``min_rate`` and a whole number of
    samples per 1 ms code period.

    The whole-samples-per-millisecond constraint is what lets the correlation be
    a plain circular FFT with no fractional resampling.
    """
    for d in range(int(fs // min_rate), 0, -1):
        rate = fs / d
        spms = rate * 1e-3
        if rate >= min_rate and abs(spms - round(spms)) < 1e-9:
            return d
    raise ValueError(
        f"no integer decimation of fs={fs} Hz gives >={min_rate} Hz with a whole "
        "number of samples per millisecond; resample the capture first"
    )


def acquire_channel(
    iq: np.ndarray,
    fs: float,
    k: int,
    f_center: float = L1_BASE_HZ,
    doppler_range: tuple[float, float] = (-MAX_DOPPLER_HZ, MAX_DOPPLER_HZ),
    doppler_step: float | None = None,
    coherent_ms: int = 1,
    noncoherent: int = 10,
    decim: int | None = None,
    threshold: float = DEFAULT_THRESHOLD,
) -> AcquisitionResult:
    """Search one FDMA channel.

    Parameters
    ----------
    doppler_range
        Widen this to cover SDR local-oscillator error. A stock Pluto TCXO at
        +/-25 ppm is +/-40 kHz at 1602 MHz -- eight times the real Doppler
        range, and the usual reason a first acquisition attempt finds nothing.
    doppler_step
        Defaults to ``1/(2*T_coh)``, i.e. 500 Hz for a 1 ms dwell.
    coherent_ms
        Coherent dwell in milliseconds. Capped at 10 by the meander; above 1 ms
        an unknown symbol boundary can straddle the dwell and cancel the peak.
    noncoherent
        Number of coherent dwells summed in power. Insensitive to data sign.
    """
    if coherent_ms < 1:
        raise ValueError("coherent_ms must be >= 1")
    if coherent_ms > 10:
        raise ValueError("coherent_ms > 10 exceeds the 100 Hz meander symbol period")

    if decim is None:
        decim = choose_decimation(fs)
    fs_dec = fs / decim
    spms = int(round(fs_dec * 1e-3))
    samples_per_chip = fs_dec / CODE_RATE_HZ

    coherent_s = coherent_ms * 1e-3
    if doppler_step is None:
        doppler_step = 1.0 / (2.0 * coherent_s)

    n_needed = int(round(coherent_ms * noncoherent * 1e-3 * fs))
    if iq.size < n_needed:
        raise ValueError(
            f"need {n_needed} samples for {coherent_ms} ms x {noncoherent} dwells "
            f"at fs={fs / 1e6:g} MHz, got {iq.size}"
        )

    # 1. Mix this channel's carrier down to DC.
    x = np.asarray(iq[:n_needed], dtype=np.complex128)
    f_off = channel_frequency(k) - f_center
    t = np.arange(x.size, dtype=np.float64) / fs
    x = x * np.exp(-2j * np.pi * f_off * t)

    # 2. Anti-alias and decimate. resample_poly compensates its own FIR delay,
    #    so output sample i still corresponds to input sample i*decim.
    if decim > 1:
        x = resample_poly(x, 1, decim)

    block = coherent_ms * spms
    n_blocks = x.size // block
    if n_blocks == 0:
        raise ValueError("capture too short for one coherent dwell after decimation")
    blocks = x[: n_blocks * block].reshape(n_blocks, block)

    # 3. Local replica, zero code phase. One replica serves every satellite.
    replica_fft_conj = np.conj(np.fft.fft(sample_code(block, fs_dec)))

    # 4. Doppler search; code phase falls out of the circular correlation.
    dopplers = np.arange(
        doppler_range[0], doppler_range[1] + doppler_step / 2, doppler_step
    )
    t_block = np.arange(block, dtype=np.float64) / fs_dec
    power = np.empty((dopplers.size, block), dtype=np.float64)
    for i, fd in enumerate(dopplers):
        wiped = blocks * np.exp(-2j * np.pi * fd * t_block)
        corr = np.fft.ifft(np.fft.fft(wiped, axis=1) * replica_fft_conj, axis=1)
        power[i] = np.sum(corr.real**2 + corr.imag**2, axis=0)

    # 5. Peak, and a second peak outside a guard band for the detection metric.
    di, mi = np.unravel_index(np.argmax(power), power.shape)
    peak = power[di, mi]

    guard = int(np.ceil(GUARD_CHIPS * samples_per_chip))
    # Equivalent code phases repeat every spms samples when coherent_ms > 1, so
    # the guard must be applied in the modulo-spms domain.
    offset = (np.arange(block) % spms) - (mi % spms)
    offset = (offset + spms // 2) % spms - spms // 2  # wrap to +/- spms/2
    outside = np.abs(offset) > guard

    if not outside.any():
        raise ValueError("guard band covers the whole code period")
    off_peak = power[:, outside]
    second = off_peak.max()
    noise_mean = off_peak.mean()

    metric = float(peak / second) if second > 0 else np.inf
    snr = max(peak / noise_mean - 1.0, 1e-12)
    cn0 = 10.0 * np.log10(snr / coherent_s)

    # Reported phase matches simulate.Satellite.code_phase_chips: the code phase
    # present at the first sample of the analysed block.
    phase_chips = (CODE_CHIPS - (mi % spms) / samples_per_chip) % CODE_CHIPS

    return AcquisitionResult(
        k=k,
        detected=metric >= threshold,
        metric=metric,
        doppler_hz=float(dopplers[di]),
        code_phase_chips=float(phase_chips),
        cn0_dbhz=float(cn0),
        carrier_hz=channel_frequency(k),
        peak_to_mean=float(peak / noise_mean),
    )


def acquire(
    iq: np.ndarray,
    fs: float,
    f_center: float = L1_BASE_HZ,
    channels: tuple[int, ...] = CHANNELS,
    **kwargs,
) -> list[AcquisitionResult]:
    """Search every FDMA channel. Returns results sorted strongest first.

    The stage-1 gate is not "some peaks appeared" -- it is that the detected set
    of ``k`` matches the IAC slot/channel table for the satellites above the
    horizon per TLE at the capture epoch. Anything else is an artifact.
    """
    results = [acquire_channel(iq, fs, k, f_center=f_center, **kwargs) for k in channels]
    return sorted(results, key=lambda r: r.metric, reverse=True)
