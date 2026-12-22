"""GLONASS L1OF ranging code generation and sampling.

Every GLONASS satellite transmits the *same* 511-chip m-sequence; satellites are
distinguished by carrier frequency, not by code. So unlike a GPS receiver there
is exactly one replica to generate, and acquisition searches frequency channels
rather than PRNs.
"""

from __future__ import annotations

import numpy as np

from .constants import (
    CODE_CHIPS,
    CODE_LFSR_INIT,
    CODE_LFSR_OUTPUT_STAGE,
    CODE_LFSR_STAGES,
    CODE_LFSR_TAPS,
    CODE_RATE_HZ,
)


def generate_code_bits() -> np.ndarray:
    """Generate the 511-chip ranging code as 0/1 bits.

    9-stage LFSR, generating polynomial ``1 + x^5 + x^9``, output taken from
    stage 7, initial state all ones (ICD 5.1). ``x^9 + x^5 + 1`` is the
    reciprocal of the primitive polynomial ``x^9 + x^4 + 1`` and is therefore
    itself primitive, so the register runs the full 2^9 - 1 = 511 states.

    Returns
    -------
    ndarray of int8, shape (511,), values in {0, 1}
    """
    # reg[i] holds ICD stage i+1, so reg[0] is stage 1.
    reg = [(CODE_LFSR_INIT >> i) & 1 for i in range(CODE_LFSR_STAGES)]
    out = np.empty(CODE_CHIPS, dtype=np.int8)

    tap_idx = [t - 1 for t in CODE_LFSR_TAPS]
    out_idx = CODE_LFSR_OUTPUT_STAGE - 1

    for i in range(CODE_CHIPS):
        out[i] = reg[out_idx]
        feedback = 0
        for t in tap_idx:
            feedback ^= reg[t]
        # Shift towards higher stage numbers; feedback enters stage 1.
        reg = [feedback] + reg[:-1]

    return out


def generate_code(bipolar: bool = True) -> np.ndarray:
    """The 511-chip ranging code.

    With ``bipolar`` (default) the code is mapped 0 -> +1, 1 -> -1 as float64,
    ready to multiply into a baseband signal. Otherwise 0/1 int8 bits.
    """
    bits = generate_code_bits()
    if not bipolar:
        return bits
    return (1.0 - 2.0 * bits).astype(np.float64)


# Generated once; the sequence is a constant of the system.
CODE_BITS = generate_code_bits()
CODE_BIPOLAR = generate_code(bipolar=True)
CODE_BIPOLAR.flags.writeable = False
CODE_BITS.flags.writeable = False


def lfsr_states() -> np.ndarray:
    """All register states visited, for verifying maximal period. Shape (511,)."""
    reg = CODE_LFSR_INIT
    mask = (1 << CODE_LFSR_STAGES) - 1
    tap_idx = [t - 1 for t in CODE_LFSR_TAPS]
    states = np.empty(CODE_CHIPS, dtype=np.int32)
    for i in range(CODE_CHIPS):
        states[i] = reg
        feedback = 0
        for t in tap_idx:
            feedback ^= (reg >> t) & 1
        reg = ((reg << 1) | feedback) & mask
    return states


def sample_code(
    n: int,
    fs: float,
    phase_chips: float = 0.0,
    chip_rate: float = CODE_RATE_HZ,
    start_sample: int = 0,
) -> np.ndarray:
    """Sample the bipolar ranging code onto a sample grid.

    Parameters
    ----------
    n
        Number of samples to produce.
    fs
        Sample rate in Hz.
    phase_chips
        Code phase at ``start_sample``, in chips. May be fractional and may be
        negative; wraps modulo 511.
    chip_rate
        Effective chip rate. Scale by ``(1 + doppler/carrier)`` to model code
        Doppler, which matters over long dwells.
    start_sample
        Sample index offset, so long signals can be generated in blocks without
        recomputing the phase by hand.

    Returns
    -------
    ndarray of float64, shape (n,), values in {-1.0, +1.0}
    """
    t_idx = np.arange(start_sample, start_sample + n, dtype=np.float64)
    chips = phase_chips + t_idx * (chip_rate / fs)
    # floor, not truncation: phase_chips may be negative.
    idx = np.floor(chips).astype(np.int64) % CODE_CHIPS
    return CODE_BIPOLAR[idx]


def periodic_autocorrelation(code: np.ndarray | None = None) -> np.ndarray:
    """Circular autocorrelation of the bipolar code at all 511 integer lags.

    For a maximal-length sequence this is exactly ``[511, -1, -1, ..., -1]``,
    which is the definitive test that the generator is correct.
    """
    if code is None:
        code = CODE_BIPOLAR
    spectrum = np.fft.fft(code)
    return np.real(np.fft.ifft(spectrum * np.conj(spectrum)))
