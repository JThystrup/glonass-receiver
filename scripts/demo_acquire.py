"""End-to-end acquisition demo against a simulated constellation.

Models a realistic capture: seven satellites at rooftop C/N0, spread Doppler,
random code phases, and a 14 ppm receiver local-oscillator error on top. Run it
to see the stage-1 output format and to feel how long a wide Doppler search
takes before committing to one on real data.

    python scripts/demo_acquire.py
"""

from __future__ import annotations

import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from glonass.acquire import acquire  # noqa: E402
from glonass.constants import L1_BASE_HZ, channel_frequency  # noqa: E402
from glonass.simulate import Satellite, simulate  # noqa: E402

FS = 10e6
DURATION_S = 0.010
LO_ERROR_PPM = 14.0  # a stock SDR TCXO; +/-25 ppm is the usual spec

# k -> (line-of-sight Doppler Hz, code phase chips, C/N0 dB-Hz)
VISIBLE = {
    -7: (2450.0, 12.3, 46.0),
    -5: (-3800.0, 301.7, 41.0),
    -1: (900.0, 455.0, 47.5),
    0: (-1500.0, 88.2, 43.0),
    2: (3950.0, 210.9, 39.5),
    4: (-250.0, 377.4, 44.5),
    6: (-4400.0, 133.1, 38.0),
}


def main() -> int:
    sats = []
    for k, (doppler, phase, cn0) in VISIBLE.items():
        # An LO error is a fractional frequency error, so it lands as a slightly
        # different absolute offset on each channel.
        lo_offset = channel_frequency(k) * LO_ERROR_PPM * 1e-6
        sats.append(
            Satellite(
                k=k,
                cn0_dbhz=cn0,
                doppler_hz=doppler + lo_offset,
                code_phase_chips=phase,
            )
        )

    print(f"Simulating {len(sats)} satellites, {DURATION_S * 1e3:.0f} ms at {FS / 1e6:g} MSPS")
    print(f"LO error {LO_ERROR_PPM:g} ppm -> ~{L1_BASE_HZ * LO_ERROR_PPM * 1e-6 / 1e3:.1f} kHz\n")
    iq = simulate(sats, DURATION_S, FS, seed=2024)

    print("Narrow search, +/-5 kHz (what you would try first):")
    t0 = time.perf_counter()
    narrow = acquire(iq, FS)
    dt_narrow = time.perf_counter() - t0
    n_found = sum(r.detected for r in narrow)
    print(f"  found {n_found}/{len(VISIBLE)} in {dt_narrow:.1f} s -- the LO error hid them\n")

    print("Wide search, +/-45 kHz:")
    t0 = time.perf_counter()
    wide = acquire(iq, FS, doppler_range=(-45_000.0, 45_000.0))
    dt_wide = time.perf_counter() - t0

    for r in wide:
        print("  " + str(r))

    detected = {r.k for r in wide if r.detected}
    print(f"\n  {len(detected)}/{len(VISIBLE)} acquired in {dt_wide:.1f} s")

    missed = set(VISIBLE) - detected
    false_alarms = detected - set(VISIBLE)
    if missed:
        print(f"  missed:       {sorted(missed)} (weakest links)")
    if false_alarms:
        print(f"  FALSE ALARMS: {sorted(false_alarms)}")

    # Residual Doppler after removing the known LO error should be the true
    # line-of-sight Doppler. On real data this comparison is against TLEs, and
    # it is the check that separates a real satellite from an artifact.
    print("\n  Doppler check (measured - LO error vs truth):")
    for r in sorted((r for r in wide if r.detected), key=lambda r: r.k):
        lo_offset = r.carrier_hz * LO_ERROR_PPM * 1e-6
        residual = r.doppler_hz - lo_offset
        truth = VISIBLE[r.k][0]
        print(
            f"    k={r.k:+d}  {residual:+8.1f} Hz  vs  {truth:+8.1f} Hz  "
            f"(err {residual - truth:+6.1f})"
        )

    return 0 if not false_alarms else 1


if __name__ == "__main__":
    raise SystemExit(main())
