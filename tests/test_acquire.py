"""Acquisition tests, graded against simulator ground truth.

Sample rate is 10 MHz throughout: the occupied band is 1597.55-1605.89 MHz, so
centred on 1602 MHz the needed span is +/-4.45 MHz and 10 MHz complex covers it
with margin. Decimation then lands on 2.0 MHz = 2000 samples per code period.
"""

import numpy as np
import pytest

from glonass.acquire import acquire, acquire_channel, choose_decimation
from glonass.constants import CHANNELS, CODE_CHIPS, L1_BASE_HZ, channel_frequency
from glonass.simulate import Satellite, simulate

FS = 10e6
# Correlation grid is one sample = 511000/2e6 = 0.2555 chips, so ~0.3 chips is
# the best any peak-picking can do without interpolation.
PHASE_TOL_CHIPS = 0.6
DOPPLER_TOL_HZ = 300.0


def chip_error(a: float, b: float) -> float:
    """Circular difference between two code phases, in chips."""
    d = (a - b) % CODE_CHIPS
    return min(d, CODE_CHIPS - d)


class TestChooseDecimation:
    @pytest.mark.parametrize(
        "fs, expected_rate",
        [
            (10e6, 2.0e6),  # decim 5
            (20e6, 2.0e6),  # decim 10
            (16.368e6, 2.046e6),  # MAX2769B native rate, decim 8
            (4e6, 2.0e6),  # decim 2
        ],
    )
    def test_yields_whole_samples_per_millisecond(self, fs, expected_rate):
        d = choose_decimation(fs)
        rate = fs / d
        assert rate == pytest.approx(expected_rate)
        assert rate >= 2.0e6
        spms = rate * 1e-3
        assert spms == pytest.approx(round(spms))

    def test_rejects_rates_with_no_valid_factor(self):
        with pytest.raises(ValueError, match="no integer decimation"):
            choose_decimation(2.0e6 + 1.0)


class TestSingleSatellite:
    def test_noise_free_unmodulated(self):
        """Cleanest possible case: recover k, Doppler and code phase exactly."""
        sat = Satellite(k=3, doppler_hz=1500.0, code_phase_chips=200.0)
        iq = simulate([sat], 0.010, FS, noise=False, modulate_data=False, seed=1)

        r = acquire_channel(iq, FS, k=3)

        assert r.detected
        assert r.doppler_hz == pytest.approx(1500.0, abs=DOPPLER_TOL_HZ)
        assert chip_error(r.code_phase_chips, 200.0) < PHASE_TOL_CHIPS

    @pytest.mark.parametrize("k", [-7, -3, 0, 4, 6])
    def test_every_channel_position(self, k):
        """Band edges included -- k=-7 and k=+6 are where a too-narrow front end
        or a wrong decimation filter first shows up."""
        sat = Satellite(k=k, cn0_dbhz=45.0, doppler_hz=-2000.0, code_phase_chips=77.0)
        iq = simulate([sat], 0.010, FS, seed=2)

        r = acquire_channel(iq, FS, k=k)

        assert r.detected, f"k={k} metric {r.metric:.2f}"
        assert r.doppler_hz == pytest.approx(-2000.0, abs=DOPPLER_TOL_HZ)
        assert chip_error(r.code_phase_chips, 77.0) < PHASE_TOL_CHIPS

    @pytest.mark.parametrize("phase", [0.0, 128.25, 255.5, 510.0])
    def test_code_phase_recovery(self, phase):
        sat = Satellite(k=-2, cn0_dbhz=48.0, code_phase_chips=phase)
        iq = simulate([sat], 0.010, FS, seed=3)

        r = acquire_channel(iq, FS, k=-2)

        assert r.detected
        assert chip_error(r.code_phase_chips, phase) < PHASE_TOL_CHIPS

    def test_cn0_estimate(self):
        sat = Satellite(k=1, cn0_dbhz=44.0, code_phase_chips=42.0)
        iq = simulate([sat], 0.020, FS, seed=4)

        r = acquire_channel(iq, FS, k=1, noncoherent=20)

        assert r.cn0_dbhz == pytest.approx(44.0, abs=3.0)

    def test_survives_a_symbol_transition_mid_dwell(self):
        """Meander symbols are 10 ms; offsetting the string boundary puts a sign
        flip inside the noncoherent accumulation."""
        sat = Satellite(k=2, cn0_dbhz=45.0, code_phase_chips=300.0)
        iq = simulate([sat], 0.010, FS, seed=5, symbol_offset_s=5e-3)

        r = acquire_channel(iq, FS, k=2)

        assert r.detected
        assert chip_error(r.code_phase_chips, 300.0) < PHASE_TOL_CHIPS

    def test_weak_signal_peak_is_right_but_metric_saturates(self):
        """At 35 dB-Hz over 40 ms the peak is in exactly the right place, yet
        peak/second-peak falls under threshold.

        This is the detector saturating, not the correlator failing. With M
        noncoherent sums the noise bins are chi-square with 2M dof and tighten
        as 1/sqrt(M), so the second peak climbs towards the peak while
        peak-to-mean holds at 1 + SNR_post. Pin both so a future change to the
        detection statistic is a deliberate decision.
        """
        sat = Satellite(k=0, cn0_dbhz=35.0, code_phase_chips=150.0)
        iq = simulate([sat], 0.040, FS, seed=6)

        r = acquire_channel(iq, FS, k=0, noncoherent=40)

        # The correlator is right regardless of what the detector concluded.
        assert chip_error(r.code_phase_chips, 150.0) < PHASE_TOL_CHIPS
        assert r.doppler_hz == pytest.approx(0.0, abs=DOPPLER_TOL_HZ)
        assert r.cn0_dbhz == pytest.approx(35.0, abs=2.0)

        # 1 + SNR_post for 35 dB-Hz over a 1 ms dwell is about 4.2.
        assert r.peak_to_mean == pytest.approx(4.2, rel=0.35)
        assert not r.detected  # peak/second-peak has saturated
        assert 1.8 < r.metric < 2.5

    def test_strong_signal_clears_both_statistics(self):
        sat = Satellite(k=0, cn0_dbhz=45.0, code_phase_chips=150.0)
        iq = simulate([sat], 0.040, FS, seed=6)

        r = acquire_channel(iq, FS, k=0, noncoherent=40)

        assert r.detected
        assert r.peak_to_mean > r.metric
        assert chip_error(r.code_phase_chips, 150.0) < PHASE_TOL_CHIPS


class TestEmptyChannels:
    def test_pure_noise_is_not_detected(self):
        iq = simulate([], 0.010, FS, seed=7)
        for k in (-7, -1, 0, 5, 6):
            r = acquire_channel(iq, FS, k=k)
            assert not r.detected, f"false alarm on empty k={k}: {r.metric:.2f}"

    def test_adjacent_channel_does_not_leak(self):
        """The neighbour is 562.5 kHz away carrying the identical code, but 1 ms
        coherent integration puts it at 1/(pi*562.5) = -65 dB. This is the
        assumption the whole decimation-filter budget rests on."""
        strong = Satellite(k=0, cn0_dbhz=55.0, code_phase_chips=100.0)
        iq = simulate([strong], 0.010, FS, seed=8)

        assert acquire_channel(iq, FS, k=0).detected
        for neighbour in (-1, 1):
            r = acquire_channel(iq, FS, k=neighbour)
            assert not r.detected, f"leaked into k={neighbour}: {r.metric:.2f}"


class TestFullBandSearch:
    def test_finds_exactly_the_transmitted_channels(self):
        """The whole search in miniature: the detected k-set must equal the
        transmitted k-set, with nothing extra."""
        truth = {
            -7: (2500.0, 10.0),
            -4: (-1000.0, 480.0),
            0: (0.0, 255.0),
            2: (3500.0, 128.0),
            6: (-4500.0, 400.0),
        }
        sats = [
            Satellite(k=k, cn0_dbhz=44.0, doppler_hz=fd, code_phase_chips=ph)
            for k, (fd, ph) in truth.items()
        ]
        iq = simulate(sats, 0.010, FS, seed=9)

        results = acquire(iq, FS)
        detected = {r.k: r for r in results if r.detected}

        assert set(detected) == set(truth)
        for k, (fd, ph) in truth.items():
            assert detected[k].doppler_hz == pytest.approx(fd, abs=DOPPLER_TOL_HZ)
            assert chip_error(detected[k].code_phase_chips, ph) < PHASE_TOL_CHIPS

    def test_results_sorted_by_metric(self):
        sats = [
            Satellite(k=-5, cn0_dbhz=50.0),
            Satellite(k=1, cn0_dbhz=40.0),
        ]
        iq = simulate(sats, 0.010, FS, seed=10)

        results = acquire(iq, FS)

        metrics = [r.metric for r in results]
        assert metrics == sorted(metrics, reverse=True)
        assert results[0].k == -5


class TestLocalOscillatorOffset:
    def test_default_search_misses_a_realistic_tcxo_error(self):
        """A low-cost SDR's TCXO at +/-25 ppm is +/-40 kHz at 1602 MHz, eight times
        the real Doppler range. This is the classic first-capture failure, so
        pin the behaviour: the default +/-5 kHz search must miss it, and
        widening the search must find it."""
        lo_error = 22_000.0
        sat = Satellite(k=-6, cn0_dbhz=48.0, doppler_hz=lo_error, code_phase_chips=64.0)
        iq = simulate([sat], 0.010, FS, seed=11)

        assert not acquire_channel(iq, FS, k=-6).detected

        wide = acquire_channel(iq, FS, k=-6, doppler_range=(-45_000.0, 45_000.0))
        assert wide.detected
        assert wide.doppler_hz == pytest.approx(lo_error, abs=DOPPLER_TOL_HZ)
        assert chip_error(wide.code_phase_chips, 64.0) < PHASE_TOL_CHIPS


class TestGuards:
    def test_rejects_coherent_dwell_past_the_meander(self):
        iq = simulate([Satellite(k=0)], 0.020, FS, seed=12)
        with pytest.raises(ValueError, match="meander"):
            acquire_channel(iq, FS, k=0, coherent_ms=11)

    def test_rejects_capture_shorter_than_the_dwell(self):
        iq = simulate([Satellite(k=0)], 0.002, FS, seed=13)
        with pytest.raises(ValueError, match="need"):
            acquire_channel(iq, FS, k=0, noncoherent=10)

    def test_rejects_channel_outside_operational_range(self):
        with pytest.raises(ValueError, match="outside operational range"):
            channel_frequency(7)
