"""Signal, constellation and datum constants for GLONASS L1OF.

Normative source is the GLONASS ICD, L1/L2 navigational radiosignal, Edition 5.1
(2008), unless noted otherwise. Values are SI unless the name says otherwise.
"""

from __future__ import annotations

import numpy as np

# --------------------------------------------------------------------------
# Carrier plan (FDMA)
# --------------------------------------------------------------------------
# f_k = 1602 MHz + k * 0.5625 MHz. Operational satellites use k = -7 .. +6.
# Antipodal satellites within an orbital plane share a k; see note below.
L1_BASE_HZ = 1602e6
L1_CHANNEL_SPACING_HZ = 0.5625e6
K_MIN = -7
K_MAX = 6
CHANNELS = tuple(range(K_MIN, K_MAX + 1))  # 14 channels

# --------------------------------------------------------------------------
# Ranging code
# --------------------------------------------------------------------------
# A single 511-chip m-sequence, identical on every satellite. The constellation
# is separated in frequency, not in code -- this is the whole architectural
# difference from a CDMA system like GPS.
CODE_CHIPS = 511
CODE_RATE_HZ = 511_000.0
CODE_PERIOD_S = CODE_CHIPS / CODE_RATE_HZ  # exactly 1 ms

# 9-stage LFSR, generating polynomial 1 + x^5 + x^9, output tap at stage 7,
# initial state all ones. Stage numbers are 1-based as written in the ICD.
CODE_LFSR_STAGES = 9
CODE_LFSR_TAPS = (5, 9)
CODE_LFSR_OUTPUT_STAGE = 7
CODE_LFSR_INIT = 0b111111111

# --------------------------------------------------------------------------
# Data modulation
# --------------------------------------------------------------------------
# 50 bps data, modulo-2 added with a 100 Hz meander. The meander chips are
# 10 ms each and a 20 ms data bit spans exactly two of them -- i.e. Manchester.
# The resulting symbol rate is 100 sym/s, which is what caps coherent
# integration at 10 ms (GPS gets 20 ms because it has no meander).
DATA_RATE_BPS = 50.0
DATA_BIT_S = 1.0 / DATA_RATE_BPS  # 20 ms
MEANDER_RATE_HZ = 100.0
SYMBOL_S = 1.0 / MEANDER_RATE_HZ  # 10 ms
MAX_COHERENT_S = SYMBOL_S  # 10 ms

# --------------------------------------------------------------------------
# Frame structure
# --------------------------------------------------------------------------
# Each 2.000 s string is 1.7 s of data (85 bits at 50 bps = 170 meander
# symbols) followed by a 0.3 s time mark (30 chips at 100 Hz, meander OFF).
# Uniformly 200 symbols of 10 ms, which makes symbol-rate handling trivial.
STRING_S = 2.0
STRING_DATA_BITS = 85
STRING_DATA_S = 1.7
STRING_SYMBOLS = 200

TIME_MARK_S = 0.3
TIME_MARK_CHIPS = 30
# Fixed, meander-free, transmitted at the end of every string. This is a hard
# correlation-detectable sync word every 2 s -- far easier than hunting a GPS
# preamble with a parity check.
TIME_MARK_BITS = np.array(
    [int(c) for c in "111110001101110101000010010110"], dtype=np.int8
)

STRINGS_PER_FRAME = 15
FRAME_S = 30.0
FRAMES_PER_SUPERFRAME = 5
SUPERFRAME_S = 150.0  # 2.5 min -- full almanac

EPHEMERIS_STRINGS = (1, 2, 3, 4)
EPHEMERIS_INTERVAL_S = 1800.0  # t_b every 30 min
EPHEMERIS_VALIDITY_S = 900.0  # +/- 15 min

# --------------------------------------------------------------------------
# PZ-90.11 datum and gravity model
# --------------------------------------------------------------------------
# Used by the ephemeris integrator. PZ-90.11 (all broadcasts since 2013-12) is
# aligned to ITRF2008 at cm level, so at 5-10 m SPP no datum transform to
# WGS-84 is required.
PZ90_MU = 3.986004418e14  # m^3/s^2
PZ90_AE = 6378136.0  # m
PZ90_C20 = -1082.62575e-6
PZ90_J2 = -PZ90_C20
PZ90_OMEGA_E = 7.292115e-5  # rad/s

# --------------------------------------------------------------------------
# Orbit (nominal, for sanity-checking decoded ephemerides)
# --------------------------------------------------------------------------
ORBIT_SEMI_MAJOR_M = 25_510_000.0
ORBIT_INCLINATION_DEG = 64.8
ORBIT_PERIOD_S = 11 * 3600 + 15 * 60 + 44  # 40544 s, 8/17 ground-track resonance

# --------------------------------------------------------------------------
# Misc
# --------------------------------------------------------------------------
C = 299_792_458.0  # m/s
MAX_DOPPLER_HZ = 5000.0  # static ground user at L1, generous bound
GLONASS_UTC_OFFSET_S = 3 * 3600  # GLONASS time = UTC(SU) + 3 h (leap seconds included)


def channel_frequency(k: int) -> float:
    """Carrier frequency in Hz for FDMA channel number ``k``."""
    if not K_MIN <= k <= K_MAX:
        raise ValueError(f"channel k={k} outside operational range {K_MIN}..{K_MAX}")
    return L1_BASE_HZ + k * L1_CHANNEL_SPACING_HZ


def channel_frequencies() -> dict[int, float]:
    """All 14 operational carrier frequencies, keyed by ``k``."""
    return {k: channel_frequency(k) for k in CHANNELS}


def band_edges(include_main_lobe: bool = True) -> tuple[float, float]:
    """Occupied band. With ``include_main_lobe`` the +/-511 kHz null is included."""
    lo = channel_frequency(K_MIN)
    hi = channel_frequency(K_MAX)
    if include_main_lobe:
        lo -= CODE_RATE_HZ
        hi += CODE_RATE_HZ
    return lo, hi
