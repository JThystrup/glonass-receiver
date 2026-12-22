"""Synthetic GLONASS L1OF signal generator.

Exists so that acquisition, tracking and nav decode can be graded against exact
ground truth without any hardware, and so that a regression in those stages
fails in a test rather than on a roof.

Signal model, at complex baseband centred on ``f_center``::

    s(t) = sum_i A_i * code(t - tau_i) * sym_i(t) * exp(j(2*pi*df_i*t + phi_i)) + n(t)

with ``df_i = f_k(i) - f_center + doppler_i``. Noise is unit-power complex
Gaussian, so ``E|n|^2 = 1`` and the noise PSD is ``N0 = 1/fs``. Amplitude then
follows from the requested C/N0 as ``A = sqrt(10^(CN0/10) / fs)``.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .code import sample_code
from .constants import (
    CODE_RATE_HZ,
    L1_BASE_HZ,
    STRING_DATA_BITS,
    STRING_S,
    STRING_SYMBOLS,
    SYMBOL_S,
    TIME_MARK_BITS,
    channel_frequency,
)


@dataclass
class Satellite:
    """One simulated satellite.

    Attributes
    ----------
    k
        FDMA channel number, -7..+6.
    cn0_dbhz
        Carrier-to-noise density. 38-48 dB-Hz is a realistic rooftop range.
    doppler_hz
        Carrier Doppler. Also scales the chip rate, so code Doppler is modelled.
    code_phase_chips
        Code phase at t = 0, in chips. This is the quantity acquisition recovers.
    carrier_phase_rad
        Initial carrier phase.
    data_bits
        ``(n_strings, 85)`` or ``(85,)`` of 0/1 navigation data. ``None`` draws
        random bits. The time mark is appended automatically.
    """

    k: int
    cn0_dbhz: float = 45.0
    doppler_hz: float = 0.0
    code_phase_chips: float = 0.0
    carrier_phase_rad: float = 0.0
    data_bits: np.ndarray | None = None


def string_symbols(data_bits: np.ndarray) -> np.ndarray:
    """One 2 s string as 200 bipolar symbols at 100 sym/s.

    170 meander symbols carrying 85 data bits (Manchester: bit ``b`` becomes the
    pair ``b, 1-b``), then the 30-chip time mark transmitted with the meander
    OFF. Mapping is 0 -> +1, 1 -> -1.
    """
    bits = np.asarray(data_bits, dtype=np.int8).ravel()
    if bits.size != STRING_DATA_BITS:
        raise ValueError(f"a string carries {STRING_DATA_BITS} bits, got {bits.size}")

    meander = np.empty(2 * STRING_DATA_BITS, dtype=np.int8)
    meander[0::2] = bits
    meander[1::2] = 1 - bits

    symbols = np.concatenate([meander, TIME_MARK_BITS])
    assert symbols.size == STRING_SYMBOLS
    return 1.0 - 2.0 * symbols.astype(np.float64)


def nav_symbols(
    n_strings: int,
    data_bits: np.ndarray | None = None,
    rng: np.random.Generator | None = None,
) -> np.ndarray:
    """``n_strings * 200`` bipolar symbols at 100 sym/s."""
    if data_bits is None:
        rng = rng or np.random.default_rng()
        data_bits = rng.integers(0, 2, size=(n_strings, STRING_DATA_BITS))
    data_bits = np.atleast_2d(np.asarray(data_bits))
    if data_bits.shape[0] < n_strings:
        reps = int(np.ceil(n_strings / data_bits.shape[0]))
        data_bits = np.tile(data_bits, (reps, 1))
    return np.concatenate([string_symbols(row) for row in data_bits[:n_strings]])


def simulate(
    satellites: list[Satellite],
    duration_s: float,
    fs: float,
    f_center: float = L1_BASE_HZ,
    noise: bool = True,
    seed: int | None = None,
    symbol_offset_s: float = 0.0,
    modulate_data: bool = True,
) -> np.ndarray:
    """Generate a complex-baseband capture.

    Parameters
    ----------
    duration_s, fs
        Capture length and sample rate. ``fs`` must exceed ~8.9 MHz to hold the
        whole FDMA span; use a narrower span of ``k`` values to test at less.
    f_center
        RF frequency mapped to DC. Defaults to 1602 MHz (band centre).
    symbol_offset_s
        Shifts the string boundary relative to t = 0, so time-mark detection can
        be tested against a non-trivial alignment.
    modulate_data
        Set False to transmit an unmodulated code, which isolates acquisition
        bugs from meander-handling bugs.

    Returns
    -------
    ndarray of complex128, shape ``(int(duration_s * fs),)``
    """
    n = int(round(duration_s * fs))
    rng = np.random.default_rng(seed)

    if noise:
        out = (rng.standard_normal(n) + 1j * rng.standard_normal(n)) / np.sqrt(2.0)
    else:
        out = np.zeros(n, dtype=np.complex128)

    t = np.arange(n, dtype=np.float64) / fs

    if modulate_data:
        n_strings = int(np.ceil((duration_s + symbol_offset_s) / STRING_S)) + 1
        symbol_idx = np.floor((t + symbol_offset_s) / SYMBOL_S).astype(np.int64)

    for sat in satellites:
        carrier_hz = channel_frequency(sat.k)
        amplitude = np.sqrt(10.0 ** (sat.cn0_dbhz / 10.0) / fs)

        # Code Doppler: the chip rate scales with the same ratio as the carrier.
        chip_rate = CODE_RATE_HZ * (1.0 + sat.doppler_hz / carrier_hz)
        code = sample_code(n, fs, phase_chips=sat.code_phase_chips, chip_rate=chip_rate)

        if modulate_data:
            syms = nav_symbols(n_strings, sat.data_bits, rng)
            data = syms[symbol_idx % syms.size]
        else:
            data = 1.0

        df = carrier_hz - f_center + sat.doppler_hz
        carrier = np.exp(1j * (2.0 * np.pi * df * t + sat.carrier_phase_rad))

        out += amplitude * code * data * carrier

    return out


def expected_acquisition_snr_db(cn0_dbhz: float, coherent_s: float) -> float:
    """Post-correlation SNR for a coherent dwell, as a sanity bound on tests."""
    return cn0_dbhz + 10.0 * np.log10(coherent_s)
