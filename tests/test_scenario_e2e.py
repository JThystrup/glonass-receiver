"""Pure-software end-to-end receiver proof on a real-ephemeris scenario.

The chain under test is exactly the receiver's:

    glonass.scenario (truth from IGS broadcast ephemeris, tests/data/README.md)
      -> glonass.frontend_fast / frontend_sim  (bit-exact model of the FPGA virtual
         front end: 2-bit sign/magnitude nibbles at 19.2 MSPS, all satellites + noise)
      -> glonass.acquire      (FFT acquisition of every FDMA channel, 20 ms snapshot)
      -> glonass.track        (integer correlator model = the RTL, FLL/PLL/DLL, symbol
                               sync, time marks, Manchester bits), streamed block-wise
      -> glonass.navmsg       (Hamming, strings 1-5 -> ephemeris, slot, date)
      -> glonass.observables  (time recovery + pseudorange formation, the C-port spec)
      -> glonass.pvt          (WLS with light time, Sagnac, troposphere)

Receiver: Wettzell (49.1442 N, 12.8789 E, 666 m), 2026-09-20 ~21:10 Moscow time,
broadcast ephemerides tb = 21:15 MT (tests/data/glonass_brdc_2026263_1815_all.rnx),
9 healthy satellites above 10 deg. Receiver TCXO +0.42 ppm (-673 Hz at 1602 MHz),
coarse clock +0.37 s.

Tiers
-----
slow     ``test_e2e_default``: 6 satellites, 6 s of signal. Acquires all 6, tracks all
         6, decodes >= 1 complete string per channel (30 s ambiguity resolved with the
         coarse clock), pseudoranges + PVT with the scenario's (string-quantised)
         ephemerides standing in for a stored set. ~50-60 s on a PC. (On the default tier
         the firmware's own end-to-end check, tests/test_fw_gnss_host.py, runs instead.)
slow     ``test_e2e_cold_start``: 9 satellites, 6 tracked, 32 s of signal. Cold start:
         ephemeris, slot, date and time all from the decoded strings 1-5 (frame starts
         10 s into the run), then PVT. ~5 min; run with -m slow or GLONASS_SLOW=1.

Run:  .venv/Scripts/python -m pytest -m slow tests/test_scenario_e2e.py
"""

from __future__ import annotations

import datetime as dt
import math
import os
import time
from pathlib import Path

import numpy as np
import pytest

from glonass import frontend_sim as fsim
from glonass import observables as ob
from glonass import pvt
from glonass import scenario as sc
from glonass.acquire import acquire
from glonass.capture_format import decode_levels
from glonass.constants import C, CHANNELS, CODE_RATE_HZ, L1_BASE_HZ, channel_frequency
from glonass.correlator_model import nibbles_to_iq
from glonass.frontend_fast import FastFrontendSim, FastNoiseGen
from glonass.rinex_nav import read_glonass_nav
from glonass.track import ChannelInit, ChannelTracker, NibbleSource

REPO = Path(__file__).resolve().parents[1]
RINEX = REPO / "tests" / "data" / "glonass_brdc_2026263_1815_all.rnx"
DATE = dt.date(2026, 9, 20)  # Moscow date of the GLONASS day
WTZR = sc.ReceiverSpec(49.1442, 12.8789, 666.0, clock_offset_s=0.37, clock_ppm=0.42)
FS = fsim.FS_HZ


def _slow_enabled(config) -> bool:
    if os.environ.get("GLONASS_SLOW") == "1":
        return True
    expr = config.getoption("-m") or ""
    return "slow" in expr and "not slow" not in expr


@pytest.fixture(autouse=True)
def _gate_slow(request):
    if request.node.get_closest_marker("slow") and not _slow_enabled(request.config):
        pytest.skip("slow: run with -m slow or GLONASS_SLOW=1")


@pytest.fixture(scope="module")
def rinex():
    return read_glonass_nav(RINEX)


# --------------------------------------------------------------------------
# streaming receiver
# --------------------------------------------------------------------------
class RollingSource(NibbleSource):
    """A NibbleSource fed block by block; keeps only what the trackers still need."""

    def __init__(self, fs: float = FS, f_center: float = L1_BASE_HZ):
        self.fs = fs
        self.f_center = f_center
        self._buf = np.zeros(0, dtype=np.uint8)
        self._base = 0
        self._total = 0

    @property
    def size(self) -> int:
        return self._total

    def append(self, nib: np.ndarray) -> None:
        self._buf = np.concatenate([self._buf, nib])
        self._total += int(nib.size)

    def drop_before(self, sample: int) -> None:
        cut = sample - self._base
        if cut > 0:
            self._buf = self._buf[cut:]
            self._base = sample

    def iq(self, start: int, n: int):
        rel = start - self._base
        if rel < 0:
            raise IndexError("sample already dropped from the rolling buffer")
        return nibbles_to_iq(self._buf[rel : rel + n])


def run_receiver(scn: sc.Scenario, *, n_track: int, block_s: float = 0.5, acq_start_s: float = 0.02,
                 acq_ms: int = 20, log=print) -> dict:
    """Generate the scenario block by block and run acquisition + tracking on it."""
    fs = scn.spec.fs
    timing = {}
    t0 = time.perf_counter()
    sim = scn.make_frontend(fast=True)
    src = RollingSource(fs)
    n_total = scn.n_samples
    block = int(round(block_s * fs))
    nib = sim.run(min(block, n_total), chunk=1 << 20)
    src.append(nib)
    timing["gen"] = time.perf_counter() - t0

    # acquisition on a 20 ms snapshot, all 14 FDMA channels
    t1 = time.perf_counter()
    n_acq = int(round(acq_start_s * fs))
    n_snap = int(round(acq_ms * 1e-3 * fs))
    iq = decode_levels(nib[n_acq : n_acq + n_snap])
    acq = acquire(iq, fs, channels=CHANNELS, doppler_range=(-6000.0, 6000.0), noncoherent=acq_ms)
    timing["acq"] = time.perf_counter() - t1
    for r in acq:
        log("   " + str(r))
    detected = [r for r in acq if r.detected]
    chosen = sorted(detected, key=lambda r: -r.peak_to_mean)[:n_track]

    # hand-off: propagate the code phase to the first sample after the snapshot
    start = n_acq + n_snap
    trackers = {}
    for r in chosen:
        rate = CODE_RATE_HZ * (1.0 + r.doppler_hz / channel_frequency(r.k))
        phase = (r.code_phase_chips + (start - n_acq) * rate / fs) % 511
        init = ChannelInit(k=r.k, doppler_hz=r.doppler_hz, code_phase_chips=phase, start_sample=start)
        trackers[r.k] = ChannelTracker(src, init, mode="int")

    t_trk = 0.0
    while True:
        t2 = time.perf_counter()
        for tr in trackers.values():
            while tr.step():
                pass
        t_trk += time.perf_counter() - t2
        src.drop_before(min(tr.pos for tr in trackers.values()) - 65536)
        if src.size >= n_total:
            break
        t3 = time.perf_counter()
        nib = sim.run(min(block, n_total - src.size), chunk=1 << 20)
        src.append(nib)
        timing["gen"] += time.perf_counter() - t3
    timing["track"] = t_trk
    results = {k: tr.result() for k, tr in trackers.items()}
    timing["total"] = time.perf_counter() - t0
    return {"acq": acq, "detected": detected, "chosen": chosen, "results": results, "timing": timing,
            "start_sample": start}


def solve_epoch(scn, results, *, coarse_time=None, stored_ephemerides=None, window_s=1.0, log=print):
    """Decode, anchor, form observations at the common epoch and solve PVT."""
    fs = scn.spec.fs
    chans = {k: ob.decode_channel(res, k, fs) for k, res in results.items()}
    ob.anchor_all(results, chans, fs, coarse_time=coarse_time)
    n_epoch = int(min(res.epoch_sample[-1] for res in results.values()))
    obs, meas, ephs = ob.form_epoch(results, chans, n_epoch, fs, stored_ephemerides, window_s)
    sol = pvt.solve_pvt(obs, ephs, scn.clock_reading(n_epoch), date=scn.spec.date)
    enu = pvt.enu_matrix(scn.lat_rad, scn.lon_rad) @ (sol.ecef_m - scn.rx_ecef)
    out = {
        "chans": chans, "n_epoch": n_epoch, "obs": obs, "meas": meas, "sol": sol, "enu_m": enu,
        "horizontal_m": float(math.hypot(enu[0], enu[1])), "vertical_m": float(abs(enu[2])),
        "clock_bias_err_s": float(sol.clock_bias_s - scn.clock_bias(n_epoch)),
        "time_err_s": float(pvt.wrap_day_delta(sol.time_s - scn.true_time(n_epoch))),
    }
    # per-channel transmit-time truth
    tsv_err = {}
    for k, m in meas.items():
        ch = scn.satellite(k=k).ch
        tsv_err[k] = (pvt.wrap_day_delta(m.transmit_time_s - scn.transmit_time(ch, n_epoch)) * C,
                      pvt.wrap_day_delta(m.single_dump_transmit_time_s - scn.transmit_time(ch, n_epoch)) * C)
    out["tsv_err_m"] = tsv_err
    log(f"   epoch sample {n_epoch} ({n_epoch / fs:.3f} s): {len(obs)} observations, "
        f"ENU error {enu[0]:+.2f} {enu[1]:+.2f} {enu[2]:+.2f} m, PDOP {sol.pdop:.2f}, "
        f"clock bias err {out['clock_bias_err_s'] * 1e9:+.1f} ns, time err {out['time_err_s'] * 1e9:+.1f} ns")
    for k, (e_fit, e_one) in sorted(tsv_err.items()):
        m = meas[k]
        log(f"   k={k:+d} slot {m.slot:2d}: t_sv err fit {e_fit:+7.2f} m (single dump {e_one:+7.2f} m), "
            f"fit rms {m.fit_rms_m:5.2f} m over {m.n_dumps} dumps, C/N0 {m.cn0_dbhz:.1f}, "
            f"resid {sol.residuals_m.get(m.slot, float('nan')):+6.2f} m, "
            f"anchor {'abs' if chans[k].anchor_absolute else 'coarse'} m={chans[k].anchor_m}")
    if sol.velocity_mps is not None:
        log(f"   velocity {np.linalg.norm(sol.velocity_mps):.3f} m/s, clock drift {sol.clock_drift:.3e} "
            f"(truth d = {scn.clock_d:.3e})")
    return out


def _spec(t0_s: float, duration_s: float, max_channels: int, ephs, tau_c: float, seed: int) -> sc.ScenarioSpec:
    return sc.ScenarioSpec(receiver=WTZR, t0_s=t0_s, date=DATE, duration_s=duration_s, ephemerides=ephs,
                           tau_c_s=tau_c, seed=seed, max_channels=max_channels)


# --------------------------------------------------------------------------
# fast model is the model
# --------------------------------------------------------------------------
def test_fast_frontend_bit_exact():
    for L, k in (fsim.LFSR_I, fsim.LFSR_Q):
        a, b = fsim.NoiseGen(L, k, 77), FastNoiseGen(L, k, 77)
        for n in (1, 8, 9, 3000, 70000, 3):
            assert np.array_equal(a.uniforms(n), b.uniforms(n))
            assert np.array_equal(a.state, b.state)
    w = 2 * math.pi / 3000.0
    trs = [fsim.satellite_truth(3, -5, 400, lambda t: 2.0e7 - 770.0 * t + 11400.0 * math.sin(w * t + 0.5),
                                clock_offset_hz=150.0, code_offset_chips=2.0e5, symbol=lambda i: i & 1),
           fsim.satellite_truth(0, 6, 400, lambda t: 2.3e7 + 760.0 * t, clock_ppm=0.3,
                                code_offset_chips=2.0e5, symbol=lambda i: (i * 7) % 3 == 0)]
    sched = fsim.schedule(trs, 0.0, 0.3, update_hz=20.0)

    def make(cls):
        s = cls(n_ch=4, seed_i=9, seed_q=8)
        extra = [fsim.Record(apply_at=90001, ch=1, mask=fsim.M_AMP, A=300, en=1),
                 fsim.Record(apply_at=120000, ch=1, mask=fsim.M_CODE, Ci=100, Cf=0, E=3, sym=1),
                 fsim.Record(apply_at=150000, ch=1, mask=fsim.M_FREQ | fsim.M_CRATE, F=fsim.freq_word(1.0e6),
                             RF=500, CR=fsim.code_rate_word(CODE_RATE_HZ), CRR=-3000)]
        for r in sorted(sched.records + extra, key=lambda r: r.apply_at):  # FIFO order
            s.push_record(r)
        for tr in trs:
            f = sched.first_symbol_index[tr.ch]
            s.push_symbols(tr.ch, [tr.symbol(i) for i in range(f, f + 40)], at_sample=0)
        s.push_symbols(1, [1, 0, 1, 1], at_sample=0)
        return s

    n = int(0.25 * FS)
    ref = make(fsim.FrontendSim).run(n)
    fast = make(FastFrontendSim).run(n, chunk=1 << 20)
    s = make(FastFrontendSim)
    split = np.concatenate([s.run(12345), s.run(1), s.run(n - 12346, chunk=4099)])
    assert np.array_equal(ref, fast) and np.array_equal(ref, split)


# --------------------------------------------------------------------------
# scenario: truth consistency and file format
# --------------------------------------------------------------------------
def test_scenario_truth_and_file(rinex, tmp_path):
    hdr, ephs = rinex
    scn = sc.build_scenario(_spec(76190.0, 20.0, 12, ephs, hdr.tau_c_s, seed=5))
    assert [s.slot for s in scn.satellites] == [10, 11, 20, 1, 19, 8, 9, 2, 21]
    assert len(set(scn.channels)) == 9
    # quantised ephemeris re-encodes to identical strings and equals the RINEX to LSB/2
    for s in scn.satellites:
        e0 = next(e for e in ephs if e.slot == s.slot and e.tb_s == s.eph.tb_s)
        assert np.all(np.abs(np.subtract(s.eph.pos_m, e0.pos_m)) <= 2**-11 * 1000 / 2 + 1e-9)
        assert s.eph.date == DATE and s.eph.freq_num == e0.freq_num
        assert sc.quantise_ephemeris(s.eph, hdr.tau_c_s).pos_m == s.eph.pos_m
    # scheduler reproduces the truth
    chk = scn.schedule.check(scn.truths, points_per_interval=2)
    assert max(m["max_code_chip"] for m in chk.values()) < 1e-4
    assert max(m["max_carrier_cyc"] for m in chk.values()) < 1e-3
    # symbol grid <-> satellite time: the code phase truth and the delay budget agree
    tr, s = scn.truths[0], scn.satellites[0]
    for n in (0, 12345678, scn.n_samples - 1):
        tau = float(scn.tau_of_sample(n))
        t_from_chips = (scn.t_ref_cs / 100.0 + tr.code_chips(n / FS) / CODE_RATE_HZ) % 86400
        assert abs(t_from_chips - s.transmit_time(tau)) < 1e-9
        terms = s.terms(tau)
        assert abs(terms["rho_m"] - np.linalg.norm(terms["sat_pos_rot"] - scn.rx_ecef)) < 1e-6
    # symbol bits are the ICD strings: symbol index -> string boundary on even seconds
    i0 = scn.schedule.first_symbol_index[0]
    sat_cs = (scn.t_ref_cs + i0) % 8_640_000
    first_string_start = ((sat_cs // 200) + 2) * 200  # a string boundary >= 200 symbols in
    bits = scn.symbols[0]
    j = first_string_start - sat_cs
    import glonass.navmsg as nm
    tm = bits[j - 30 : j]  # the 30 symbols before a boundary are the time mark
    assert np.array_equal(tm, np.asarray(nm.TIME_MARK_BITS)) or np.array_equal(tm, 1 - np.asarray(nm.TIME_MARK_BITS))
    # the string starting there decodes (Hamming ok) and has the right m / tk
    string_bits = bits[j : j + 170]
    tx, _ = nm.symbols_to_tx_bits(1.0 - 2.0 * string_bits.astype(float))
    ns = nm.decode_tx_bits(tx)
    assert ns.valid
    m_expect = (first_string_start % 3000) // 200 + 1
    assert ns.m == m_expect
    # receiver clock truth
    assert abs(scn.clock_bias(0) - 0.37) < 1e-12
    assert abs(scn.clock_reading(FS) - scn.true_time(FS) - scn.clock_bias(FS)) < 1e-9
    # binary file round trip
    p = tmp_path / "wtzr.glsc"
    sc.write_scenario_file(p, scn)
    f = sc.read_scenario_file(p)
    assert f.n_ch == 9 and f.t0_s == 76190.0 and f.date == DATE and f.n_samples == scn.n_samples
    assert [r.to_words() for r in f.records] == [r.to_words() for r in scn.schedule.records]
    assert all(np.array_equal(f.symbols[c], scn.symbols[c]) for c in scn.symbols)
    assert [c["slot"] for c in f.channels] == [s.slot for s in scn.satellites]
    # the file-driven generator is the scenario's generator
    a = scn.make_frontend().run(200_000, chunk=1 << 20)
    b = f.make_frontend().run(200_000, chunk=1 << 20)
    assert np.array_equal(a, b)
    rec = scn.truth_record(step_s=5.0)
    assert len(rec["satellites"]) == 9 and len(rec["true_time_s"]) == 5


# --------------------------------------------------------------------------
# end to end
# --------------------------------------------------------------------------
def _check_position(out, *, horizontal_m: float, vertical_m: float, clock_us: float = 1.0):
    assert out["horizontal_m"] < horizontal_m, out["enu_m"]
    assert out["vertical_m"] < vertical_m, out["enu_m"]
    assert abs(out["clock_bias_err_s"]) < clock_us * 1e-6
    assert abs(out["time_err_s"]) < clock_us * 1e-6


@pytest.mark.slow  # ~50 s Python-only run; the default tier checks the firmware end to end instead
def test_e2e_default(rinex):
    """6 satellites, 6 s: acquisition of every simulated satellite, tracking, >= 1
    decoded string per channel, coarse-time anchor, pseudoranges, PVT."""
    hdr, ephs = rinex
    # t0 just after an even satellite second: first time marks ~1.2 s in, strings
    # m = 2, 3 complete at ~3.3 s and ~5.3 s; no string 1 (frame start at 76200)
    scn = sc.build_scenario(_spec(76200.8, 6.0, 6, ephs, hdr.tau_c_s, seed=11))
    assert len(scn.satellites) == 6
    rx = run_receiver(scn, n_track=6)
    print("timing", {k: round(v, 1) for k, v in rx["timing"].items()})
    assert {r.k for r in rx["detected"]} == set(scn.channels)  # all and only the simulated satellites
    for r in rx["detected"]:
        s = scn.satellite(k=r.k)
        assert abs(r.cn0_dbhz - s.cn0_dbhz) < 3.0
    assert len(rx["results"]) == 6
    for k, res in rx["results"].items():
        assert res.locked[-1], f"k={k} not locked at the end"
        assert len(res.time_marks) >= 2, f"k={k}: {len(res.time_marks)} time marks"
    out = solve_epoch(scn, rx["results"], coarse_time=scn.clock_reading,
                      stored_ephemerides=scn.ephemerides, window_s=1.0)
    for k, ch in out["chans"].items():
        assert ch.anchored and len(ch.strings) >= 1 and ch.n_erased == 0, k
        assert not ch.anchor_absolute  # no string 1 in 6 s: coarse-clock path exercised
    assert len(out["obs"]) == 6
    for k, (e_fit, _e_one) in out["tsv_err_m"].items():
        assert abs(e_fit) < 8.0, (k, e_fit)
    _check_position(out, horizontal_m=10.0, vertical_m=15.0)


@pytest.mark.slow
def test_e2e_cold_start(rinex):
    """9 satellites, 6 tracked, 32 s: everything (ephemeris, slot, date, time) from the
    decoded navigation message. The frame starts 10 s into the run, so strings 1-5 are
    in hand at ~20.3 s (TTFF-equivalent)."""
    hdr, ephs = rinex
    scn = sc.build_scenario(_spec(76190.0, 32.0, 12, ephs, hdr.tau_c_s, seed=7))
    assert len(scn.satellites) == 9
    rx = run_receiver(scn, n_track=6)
    print("timing", {k: round(v, 1) for k, v in rx["timing"].items()})
    assert {r.k for r in rx["detected"]} == set(scn.channels)
    assert len(rx["results"]) == 6
    fs = scn.spec.fs
    out = solve_epoch(scn, rx["results"], coarse_time=None, stored_ephemerides=None, window_s=1.0)
    ttff = 0.0
    for k, ch in out["chans"].items():
        s = scn.satellite(k=k)
        assert ch.ephemeris is not None, f"k={k}: no ephemeris decoded"
        assert ch.anchored and ch.anchor_absolute, k
        assert ch.slot == s.slot
        e, t = ch.ephemeris, s.eph
        assert (e.tb_s, e.pos_m, e.vel_mps, e.acc_mps2, e.tau_n_s, e.gamma_n) == (
            t.tb_s, t.pos_m, t.vel_mps, t.acc_mps2, t.tau_n_s, t.gamma_n)
        assert e.date == DATE and e.health == t.health
        assert ch.n_erased == 0
        ttff = max(ttff, ch.ephemeris_ready_sample / fs)
    print(f"TTFF-equivalent (strings 1-5 of every tracked satellite in hand): {ttff:.2f} s")
    assert ttff < 22.0
    assert len(out["obs"]) == 6
    for k, (e_fit, _e_one) in out["tsv_err_m"].items():
        assert abs(e_fit) < 8.0, (k, e_fit)
    _check_position(out, horizontal_m=10.0, vertical_m=15.0)
    sol = out["sol"]
    assert sol.velocity_mps is not None and np.linalg.norm(sol.velocity_mps) < 1.0
    assert abs(sol.clock_drift - scn.clock_d) < 5e-9
