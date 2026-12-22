"""glonass/acquire_fw_model.py against the float reference glonass/acquire.py.

Both engines see the same 2-bit captures (sim_capture, and the bit-exact virtual front
end frontend_sim). The firmware model must make the same detection decisions, land in
the same Doppler bin (within one 500 Hz bin) and within 0.5 chip of the reference,
and must not detect anything on noise. All randomness is seeded.

Run:  .venv/Scripts/python -m pytest -q -o addopts="" tests/test_acquire_fw_model.py
"""

from __future__ import annotations

import numpy as np
import pytest

from glonass import acquire_fw_model as m
from glonass import frontend_sim as fs
from glonass.acquire import acquire_channel
from glonass.capture_format import decode_levels, unpack
from glonass.constants import CODE_CHIPS, CODE_RATE_HZ, L1_BASE_HZ, L1_CHANNEL_SPACING_HZ
from glonass.sim_capture import SimSatellite, synth_capture

FS = 19.2e6
P = m.P1024


def _wrap_chips(d):
    return (d + CODE_CHIPS / 2) % CODE_CHIPS - CODE_CHIPS / 2


def _compare(nib, start, k, truth, n_ms, fd_range=5000):
    """Run both engines on the same samples; return (fw result, reference result)."""
    blocks = m.decimate(nib, start, k, P, max_blocks=n_ms)
    assert len(blocks) == n_ms
    fw = m.search(blocks, k, -fd_range, fd_range, 500, P)
    ref = acquire_channel(decode_levels(nib[: n_ms * 19200]), FS, k, doppler_range=(-fd_range, fd_range),
                          noncoherent=n_ms)
    return fw, ref


# ---------------------------------------------------------------------------
# tables / primitives
# ---------------------------------------------------------------------------
def test_tables_pinned():
    t = m.tables(P)
    assert t.tw.shape == (512, 2) and t.tw[0].tolist() == [32767, 0]
    assert t.tw[256].tolist() == [0, -32767]  # W_{N/4} = -j
    assert t.tw[128].tolist() == [23170, -23170]  # W_{N/8}
    assert np.abs(t.code).max() <= 32767 and np.abs(t.code).max() > 10000
    assert t.rot.shape == (64, 2) and np.abs(t.rot).max() == P.rot_amp
    # the box-averaged replica has unit peak, mean-square energy about 0.83 (2 bins/chip)
    c = m.box_averaged_code(P.n)
    assert abs(np.abs(c).max() - 1.0) < 1e-12
    assert 0.80 < np.mean(c * c) < 0.86


def test_bin_grid_covers_each_millisecond_exactly():
    b = np.arange(P.n + 1)
    s = m.bin_start(b, P.n)
    assert s[0] == 0 and s[-1] == 19200
    lens = np.diff(s)
    assert set(lens.tolist()) == {18, 19} and lens.sum() == 19200
    r = np.arange(19200)
    assert np.array_equal((r * P.n) // 19200, np.searchsorted(s, r, side="right") - 1)


def test_ms_grid_offset_64bit():
    for g in (0, 19199, 19200, 2**32, 2**32 + 5, 2**40 + 12345):
        assert m.ms_grid_offset(g) == g % 19200


def test_fft_against_numpy():
    rng = np.random.default_rng(0)
    re = rng.normal(0, 800, P.n).round().astype(np.int64)
    im = rng.normal(0, 800, P.n).round().astype(np.int64)
    fr, fi = m.fft16(re, im, P)
    ref = np.fft.fft(re + 1j * im) / 32
    assert np.abs((fr + 1j * fi) - ref).std() / np.abs(ref).std() < 0.005
    br, bi = m.fft16(fr, fi, P, inverse=True)
    back = np.fft.ifft(np.fft.fft(re + 1j * im))  # = input
    # forward then inverse: 10 shifts in total -> x * N / 2^10 = x for N = 1024
    assert np.abs((br + 1j * bi) - back).std() / np.abs(back).std() < 0.01


def test_log_helpers():
    rng = np.random.default_rng(1)
    for _ in range(500):
        num, den = (int(v) for v in rng.integers(1, 2**45, 2))
        assert abs(m.ratio_db_x10(num, den) - round(100 * np.log10(num / den))) <= 1


# ---------------------------------------------------------------------------
# against acquire.py: sim_capture (float simulate + AGC quantiser)
# ---------------------------------------------------------------------------
SATS = [
    SimSatellite(k=-7, cn0_dbhz=48.0, doppler_hz=-4321.0, tx_time_s=0.0123),
    SimSatellite(k=0, cn0_dbhz=44.0, doppler_hz=2750.0, tx_time_s=0.4567),
    SimSatellite(k=3, cn0_dbhz=41.0, doppler_hz=-250.0, tx_time_s=0.789),
    SimSatellite(k=6, cn0_dbhz=38.0, doppler_hz=4990.0, tx_time_s=1.111),
]


def _same_decision(fw: m.FwAcqResult, ref, margin=0.4):
    """Decisions must agree unless either metric sits within ``margin`` of the 2.5
    threshold: the two peak/second statistics differ slightly by construction (box-averaged
    replica, per-bin guards), so a borderline case may legitimately fall either side."""
    borderline = abs(fw.metric - 2.5) < margin or abs(ref.metric - 2.5) < margin
    return fw.detected == ref.detected or borderline


def test_same_decisions_as_reference_3ms():
    """3 ms: 48 dB-Hz found by both, 44 borderline, 41 and 38 by neither (peak/second < 2.5)."""
    start = 12345
    cap = synth_capture(SATS, 0.0035 + start / FS, seed=11)
    nib = cap.nibbles[start:]
    for k in (-7, 0, 3, 6, -3, 5):
        fw, ref = _compare(nib, start, k, None, 3)
        assert _same_decision(fw, ref), (k, str(fw), str(ref))
        assert abs(fw.metric - ref.metric) <= 0.25 * ref.metric + 0.1, (str(fw), str(ref))
        truth = next((s for s in SATS if s.k == k), None)
        if truth is None:
            assert not fw.detected_ptm
            continue
        # even below threshold the peak is the satellite: check estimates against truth
        rr = m.to_acquisition_result(fw, at_sample=start)
        tp = float(truth.code_phase_chips(start / FS))
        assert abs(_wrap_chips(rr.code_phase_chips - tp)) < 0.25, str(fw)
        assert abs(_wrap_chips(rr.code_phase_chips - ref.code_phase_chips)) < 0.5
        assert abs(fw.doppler_hz - ref.doppler_hz) <= 500
        assert abs(fw.doppler_fine_hz - truth.doppler_hz) <= 250
        assert abs(fw.cn0_x10 / 10 - ref.cn0_dbhz) < 1.5
        assert fw.metric_q8 / 256 > 0.8 * ref.metric


def test_weak_signals_with_more_blocks():
    """41 dB-Hz needs 6 ms and 38 dB-Hz 10 ms; the reference agrees, and the
    non-saturating peak-to-mean rule fires where peak/second saturates."""
    cases = [(3, 41.0, -250.0, 6), (6, 38.0, 4990.0, 10)]
    for k, cn0, fd, n_ms in cases:
        sat = SimSatellite(k=k, cn0_dbhz=cn0, doppler_hz=fd, tx_time_s=0.3)
        cap = synth_capture([sat], n_ms * 1e-3 + 100 / FS, seed=40 + k)
        fw, ref = _compare(cap.nibbles, 0, k, sat, n_ms)
        tp = float(sat.code_phase_chips(0.0))
        assert abs(_wrap_chips(fw.code_phase_chips - tp)) < 0.3, str(fw)
        assert abs(fw.doppler_fine_hz - fd) <= 250
        assert abs(_wrap_chips(ref.code_phase_chips - tp)) < 0.5
        assert fw.detected_ptm, str(fw)
        assert _same_decision(fw, ref), (str(fw), str(ref))


def test_false_alarm_on_noise():
    for seed in range(4):
        cap = synth_capture([], 0.0036, seed=500 + seed)
        for k in (-7 + 4 * seed,):
            fw = m.search(m.decimate(cap.nibbles, 0, k, P), k, -8000, 8000, 500, P)
            ref = acquire_channel(decode_levels(cap.nibbles[:57600]), FS, k, doppler_range=(-8000, 8000),
                                  noncoherent=3)
            assert not fw.detected and not fw.detected_ptm and not ref.detected, (str(fw), str(ref))
            assert fw.metric_q8 / 256 < 1.6


def test_snapshot_start_offset_independence():
    """The same signal captured from different start samples gives the same phase at the
    grid reference (within interpolation noise), whatever the snapshot's grid offset."""
    sat = SimSatellite(k=2, cn0_dbhz=47.0, doppler_hz=1234.0, tx_time_s=0.05)
    cap = synth_capture([sat], 0.03, seed=60)
    phases = []
    for start in (0, 7, 18, 19, 4096, 19199, 19200 + 3, 2 * 19200 + 9999):
        blocks = m.decimate(cap.nibbles[start:start + 57700], start, 2, P)
        assert len(blocks) == 3
        fw = m.search(blocks, 2, -5000, 5000, 500, P)
        assert fw.detected
        rr = m.to_acquisition_result(fw, at_sample=0)  # propagate back to sample 0
        phases.append(rr.code_phase_chips)
    tp = float(sat.code_phase_chips(0.0))
    for ph in phases:
        assert abs(_wrap_chips(ph - tp)) < 0.1, phases


def test_two_snapshots_combine_with_code_doppler_shift():
    sats = [SimSatellite(k=-7, cn0_dbhz=42.0, doppler_hz=-4800.0, tx_time_s=0.5)]
    cap = synth_capture(sats, 1.0035, seed=61)
    g_b = 19_200_000 + 777
    a = cap.nibbles[:57700]
    b = cap.nibbles[g_b:g_b + 57700]
    pa = m.decimate(a, 0, -7, P)
    pb = m.decimate(b, g_b, -7, P, ref_sample=pa[0].ref_sample)
    assert pb[0].t_offset == 19_200_000
    assert m.code_doppler_shift_bins(-4800, pb[0].t_offset, -7, P) == -3
    only_a = m.search(pa, -7, -5000, 5000, 500, P)
    both = m.search(pa + pb, -7, -5000, 5000, 500, P)
    tp = float(sats[0].code_phase_chips(0.0))
    assert both.ptm_q8 > only_a.ptm_q8 and both.detected
    assert abs(_wrap_chips(both.code_phase_chips - tp)) < 0.2, str(both)


# ---------------------------------------------------------------------------
# against acquire.py on the bit-exact virtual front end (what the FPGA will replay)
# ---------------------------------------------------------------------------
FE_CFG = [  # (frontend channel, k, doppler, code phase at n0, C/N0)
    (0, -7, 3000.0, 100.25, 46.0),
    (1, 0, -4321.0, 0.0, 44.0),
    (2, 4, 1234.0, 510.6, 48.0),
]


def test_frontend_sim_capture():
    n0 = 1024
    sim = fs.FrontendSim(seed_i=5, seed_q=6)
    for slot, (ch, k, dop, cp, cn0) in enumerate(FE_CFG):
        at = 64 * (slot + 1) + ch
        rate = CODE_RATE_HZ * (1.0 + dop / (L1_BASE_HZ + k * L1_CHANNEL_SPACING_HZ))
        cp_at = cp - rate * (n0 - at) / FS
        cph = -(k * L1_CHANNEL_SPACING_HZ + dop) * (n0 - at) / FS
        sim.push_record(fs.static_channel_record(ch, at, k, dop, cp_at, cph, cn0, epoch=slot))
        sim.push_symbols(ch, np.random.default_rng(ch).integers(0, 2, 8), at_sample=0)
    sim.run(n0)
    nib = sim.run(57700)
    iq = unpack(fs.nibbles_to_bytes(nib))
    for ch, k, dop, cp, cn0 in FE_CFG:
        blocks = m.decimate(nib, n0, k, P)
        fw = m.search(blocks, k, -5000, 5000, 500, P)
        ref = acquire_channel(iq[:57600], FS, k, doppler_range=(-5000, 5000), noncoherent=3)
        assert fw.detected and ref.detected, (str(fw), str(ref))
        rr = m.to_acquisition_result(fw, at_sample=n0)
        assert abs(_wrap_chips(rr.code_phase_chips - cp)) < 0.25, str(fw)
        assert abs(_wrap_chips(rr.code_phase_chips - ref.code_phase_chips)) < 0.5
        assert abs(fw.doppler_hz - ref.doppler_hz) <= 500
        assert abs(fw.doppler_fine_hz - dop) <= 250
        loss = fs.quantiser_efficiency("ih4")["loss_db"]
        assert abs(fw.cn0_x10 / 10 - (cn0 - loss)) < 3.0, str(fw)


def test_n2048_more_sensitive_than_n1024():
    """4 bins/chip: about 1 dB more peak-to-mean at the same C/N0 (finer code grid, narrower box)."""
    sat = SimSatellite(k=1, cn0_dbhz=44.0, doppler_hz=-3210.0, tx_time_s=0.77)
    cap = synth_capture([sat], 0.0036, seed=70)
    ptm = {}
    for p in (m.P1024, m.P2048):
        fw = m.search(m.decimate(cap.nibbles, 0, 1, p), 1, -5000, 5000, 500, p)
        assert fw.detected
        tp = float(sat.code_phase_chips(0.0))
        assert abs(_wrap_chips(fw.code_phase_chips - tp)) < 0.2, str(fw)
        ptm[p.n] = fw.ptm_q8 / 256
    assert ptm[2048] > ptm[1024]
