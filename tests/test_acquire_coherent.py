"""Coherent short-capture acquisition (glonass.acquire_coherent), graded on simulator truth.

Captures come from glonass.sim_capture.synth_capture: per-satellite glonass.simulate,
symbol edges on the satellite's own code epochs, MAX2769B-style 2-bit quantisation. Most
tests run at 4 MHz (decimation 2 -> 2000 samples per ms) over a narrow Doppler span to stay
fast; the sensitivity case runs at the receiver's rate, 19.2 MHz.
"""

from __future__ import annotations

import importlib.util
import sys
from pathlib import Path

import numpy as np
import pytest

from glonass import acquire_coherent as ac
from glonass import capture_format as cf
from glonass.acquire import acquire_channel
from glonass.constants import CODE_CHIPS, STRING_DATA_BITS
from glonass.sim_capture import SimSatellite, synth_capture

ROOT = Path(__file__).resolve().parents[1]
FS = 4e6
DUR = 0.008
ZERO_BITS = np.zeros((4, STRING_DATA_BITS), dtype=np.int8)  # meander alone: every 10 ms edge flips


def chip_err(a, b):
    d = (a - b) % CODE_CHIPS
    return min(d, CODE_CHIPS - d)


def capture(sats, fs=FS, seed=0, noise=True):
    cap = synth_capture(sats, DUR, fs, seed=seed, noise=noise)
    return cf.decode_levels(cap.nibbles), cap


@pytest.fixture(scope="module")
def flip_capture():
    """k=+2, 45 dB-Hz, Doppler +1234 Hz. Transmit time 0.1153 s puts the 0.12 s symbol edge
    (a sign flip, data bits all zero) 4.70 ms into the capture."""
    sat = SimSatellite(k=2, cn0_dbhz=45.0, doppler_hz=1234.0, tx_time_s=0.1153, data_bits=ZERO_BITS)
    iq, _ = capture([sat], seed=3)
    return iq, sat


class TestCoherentSearch:
    def test_recovers_doppler_phase_and_flip(self, flip_capture):
        iq, sat = flip_capture
        r = ac.acquire_channel_coherent(iq, FS, 2, doppler_range=(-3000, 3000))
        assert r.detected and r.margin_db > 6
        assert r.doppler_hz == pytest.approx(1234.0, abs=30.0)  # 50 Hz grid
        assert chip_err(r.code_phase_chips, float(sat.code_phase_chips(0.0))) < 0.6
        edge_ms = (0.12 - 0.1153) / sat.rate_scale * 1e3
        assert r.transition_ms == pytest.approx(edge_ms, abs=0.05)

    def test_flip_search_recovers_the_energy_a_flip_cancels(self, flip_capture):
        iq, _ = flip_capture
        with_flip = ac.acquire_channel_coherent(iq, FS, 2, doppler_range=(-3000, 3000))
        no_flip = ac.acquire_channel_coherent(iq, FS, 2, doppler_range=(-3000, 3000), transition=False)
        assert no_flip.transition_ms is None
        assert no_flip.z < 0.7 * with_flip.z

    def test_no_flip_window_reports_none(self):
        sat = SimSatellite(k=-1, cn0_dbhz=45.0, doppler_hz=-800.0, tx_time_s=0.1010, data_bits=ZERO_BITS)
        iq, _ = capture([sat], seed=4)  # window 0.1010 .. 0.1090 s: inside one symbol
        r = ac.acquire_channel_coherent(iq, FS, -1, doppler_range=(-2000, 2000))
        assert r.detected
        assert r.transition_ms is None
        assert r.doppler_hz == pytest.approx(-800.0, abs=30.0)

    def test_grouped_mode(self, flip_capture):
        iq, sat = flip_capture
        r = ac.acquire_channel_coherent(iq, FS, 2, doppler_range=(-3000, 3000), coherent_ms=4)
        assert r.groups == 2 and r.group_ms == 4
        assert r.detected
        assert chip_err(r.code_phase_chips, float(sat.code_phase_chips(0.0))) < 0.6

    def test_noise_only_stays_under_threshold(self):
        iq, _ = capture([], seed=11)
        res = ac.acquire_coherent(iq, FS, channels=(-6, -1, 0, 4), doppler_range=(-3000, 3000))
        assert not any(r.detected for r in res), [str(r) for r in res]
        assert max(r.z for r in res) < res[0].threshold

    def test_weak_signal_found_where_the_legacy_search_is_not(self):
        """38 dB-Hz over 8 ms at the receiver's rate: the coherent search clears its P_FA = 1 %
        (14-channel) threshold with ~3.7 dB to spare; glonass.acquire's 8 x 1 ms
        peak/second-peak rule stays under 2.5. Over 50 trials per point
        (scripts/acq_sensitivity.py) the coherent search detects 98 % at 38 dB-Hz, the
        legacy rule 4 %; it needs ~4.5 dB less C/N0 for 50 % detection."""
        fs = 19.2e6
        sat = SimSatellite(k=1, cn0_dbhz=38.0, doppler_hz=2100.0, tx_time_s=0.4567)
        iq, _ = capture([sat], fs=fs, seed=21)
        r = ac.acquire_channel_coherent(iq, fs, 1, doppler_range=(-5000, 5000))
        assert r.detected and r.margin_db > 2.0, str(r)
        assert chip_err(r.code_phase_chips, float(sat.code_phase_chips(0.0))) < 1.0
        assert r.doppler_hz == pytest.approx(2100.0, abs=60.0)
        old = acquire_channel(iq, fs, 1, doppler_range=(-5000, 5000), noncoherent=8)
        assert not old.detected


class TestMirror:
    def test_conjugation_maps_k_to_minus_k(self, flip_capture):
        """Conjugating the capture moves channel k to -k and Doppler f to -f, so the
        direct search at -k and the mirror search at +k see the same correlation."""
        iq, _ = flip_capture
        res = ac.acquire_coherent(np.conj(iq), FS, channels=(-2, 2), conventions=("direct", "mirror"),
                                  doppler_range=(-3000, 3000))
        by = {(r.convention, r.k): r for r in res}
        m, d = by[("mirror", 2)], by[("direct", -2)]
        assert m.detected and d.detected
        assert m.doppler_hz == pytest.approx(1234.0, abs=30.0)
        assert d.doppler_hz == pytest.approx(-m.doppler_hz, abs=1e-6)
        assert d.z == pytest.approx(m.z, rel=1e-3)
        assert not by[("direct", 2)].detected and not by[("mirror", -2)].detected

    def test_edge_channel_only_in_its_own_convention(self):
        """k=-7 has no operational mirror image (+7), so a mirrored capture of it is found
        only by the mirror search."""
        sat = SimSatellite(k=-7, cn0_dbhz=45.0, doppler_hz=500.0, tx_time_s=0.2)
        iq, _ = capture([sat], seed=5)
        res = ac.acquire_coherent(np.conj(iq), FS, channels=(-7, 6), conventions=("direct", "mirror"),
                                  doppler_range=(-2000, 2000))
        det = [(r.convention, r.k) for r in res if r.detected]
        assert det == [("mirror", -7)]


class TestThreshold:
    def test_monotone(self):
        t = ac.threshold(0.01, 405, 1, 8, True, 14)
        assert ac.threshold(0.001, 405, 1, 8, True, 14) > t
        assert ac.threshold(0.01, 405, 1, 8, True, 28) > t
        assert ac.threshold(0.01, 405, 1, 8, False, 14) < t
        assert ac.threshold(0.01, 81, 8, 1, False, 14) > 20  # Gamma(8): mean 8

    def test_pfa_roundtrip(self):
        for pfa in (0.001, 0.01, 0.1):
            z = ac.threshold(pfa, 405, 1, 8, True, 14)
            assert ac.pfa_of(z, 405, 1, 8, True, 14) == pytest.approx(pfa, rel=1e-3)

    def test_plan_validation(self):
        with pytest.raises(ValueError, match="divide"):
            ac.make_plan(FS, int(DUR * FS), coherent_ms=3)
        with pytest.raises(ValueError, match="whole ms"):
            ac.make_plan(FS, int(DUR * FS), n_ms=9)
        p = ac.make_plan(FS, int(DUR * FS), doppler_range=(-1000, 1000))
        assert p.n_blocks == 8 and p.groups == 1 and p.transition
        assert np.allclose(np.diff(p.dopplers), 50.0)  # 0.4 / 8 ms


class TestExcision:
    def test_cw_removed_signal_kept(self):
        n = int(DUR * FS)
        rng = np.random.default_rng(9)
        sat = SimSatellite(k=3, cn0_dbhz=47.0, doppler_hz=-600.0, tx_time_s=0.3)
        clean, _ = capture([sat], seed=9)
        t = np.arange(n) / FS
        x = clean.astype(np.complex128) + 3.0 * np.exp(2j * np.pi * 1.80e6 * t + 1j * rng.uniform(0, 6.28))
        y, info = ac.excise_lines(x)
        assert info["n_lines_bins"] >= 1
        f = info["line_freqs_norm"][0] * FS
        assert f == pytest.approx(1.80e6, abs=2 * FS / n)
        assert info["removed_power_fraction"] > 0.5
        r = ac.acquire_channel_coherent(y, FS, 3, doppler_range=(-2000, 2000))
        assert r.detected and r.doppler_hz == pytest.approx(-600.0, abs=30.0)

    def test_clean_capture_untouched(self):
        iq, _ = capture([SimSatellite(k=0, cn0_dbhz=48.0)], seed=12)
        _, info = ac.excise_lines(iq)
        assert info["n_lines_bins"] == 0


def _load_script(name):
    spec = importlib.util.spec_from_file_location(name, ROOT / "scripts" / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope="module")
def capture_file(tmp_path_factory, flip_capture):
    _, sat = flip_capture
    cap = synth_capture([sat], DUR, FS, seed=3)
    p = tmp_path_factory.mktemp("acq") / "sim.iq"
    meta = cf.CaptureMeta(n_samples=cap.n_samples, capture_len=cap.n_samples, board="sim",
                          timestamp="2026-10-25T05:40:00+00:00", fs=FS, source="simulated")
    cf.write_capture(p, cf.pack_nibbles(cap.nibbles), meta)
    return p


class TestCli:
    def test_acquire_live_two_captures(self, capture_file, capsys):
        live = _load_script("acquire_live")
        rc = live.main([str(capture_file), str(capture_file), "--channels", "2", "--conventions", "direct",
                        "--doppler-range", "2000"])
        out = capsys.readouterr().out
        assert rc == 0
        assert "REPEATS" in out and "k=+2" in out
