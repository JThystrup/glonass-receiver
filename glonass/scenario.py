"""Test-harness scenarios: real ephemeris -> virtual-front-end register schedule + truth.

A *scenario* is everything the virtual front end (:mod:`glonass.frontend_sim`,
``gateware/rtl/sim_frontend.v``) needs to replay a static receiver watching the
real GLONASS constellation for one to a few minutes, plus the truth the receiver under
test is graded against. It is built from a REAL broadcast ephemeris file
(``tests/data/*.rnx`` via :mod:`glonass.rinex_nav`) for a chosen receiver position and
epoch, and it is deterministic in its seed.

What is modelled (and what is not)
----------------------------------
* Satellite motion: :func:`glonass.ephemeris.sat_state` (ICD 5.1 A.3.1.2 RK4) of the
  ephemeris *as the receiver will decode it*: the RINEX record is encoded into strings
  1-5 and decoded back, so position/velocity/acceleration/tau_n/gamma_n carry exactly
  the broadcast LSBs (Table 4.5, PDF p.33-34). States are evaluated on a 1 s grid and
  interpolated with a cubic Hermite spline (position and velocity), error < 1e-9 m.
* Signal delay: light-time iteration with Earth rotation (Sagnac) exactly as
  :mod:`glonass.pvt` models it, Saastamoinen troposphere (the same function PVT
  removes), satellite clock ``dt_sv = -tau_n + gamma_n (t - tb)``. No ionosphere
  (GLONASS L1OF has no broadcast model and PVT leaves it in the residuals), no
  multipath, no antenna pattern beyond an elevation-dependent C/N0.
* Receiver clock: one TCXO drives LO and sampler (:func:`frontend_sim.satellite_truth`
  coherent model). ``clock_ppm`` is its fractional frequency error (positive = fast);
  ``clock_offset_s`` is the reading of the receiver's coarse clock (RTC) at sample 0
  minus true GLONASS time. Sample ``n`` is taken at true GLONASS time
  ``t0_s + (n / fs) / (1 + eps)`` and the receiver clock reads ``t0_s +
  clock_offset_s + n / fs`` (:meth:`Scenario.true_time`, :meth:`Scenario.clock_reading`).
* Navigation message: ICD-valid strings from :func:`glonass.navmsg.encode_frame` with
  the correct tk/tb/N_T/N_4; string boundaries on even seconds of the satellite clock,
  frames on multiples of 30 s, superframes on multiples of 150 s from GLONASS midnight
  (ICD PDF p.19, p.29, p.30). Almanac strings are zero-filled with the nominal slot
  numbers (no almanac data in the RINEX source).
* Visibility: every healthy satellite above ``elevation_mask_deg`` throughout the run
  (from the same ephemeris), highest first, at most ``max_channels``; the FDMA channel
  ``k`` is the RINEX frequency number. Two visible satellites on one ``k`` cannot be
  separated by an FDMA receiver, so the lower one is dropped (never happens in the
  fixtures; antipodal pairs are never both visible).

Outputs
-------
(a) :attr:`Scenario.schedule` -- :class:`frontend_sim.ScheduleResult` (sample-exact
    register records with error feedback) and :attr:`Scenario.symbols` -- the
    navigation symbol bits per channel starting at ``schedule.first_symbol_index``;
    :meth:`Scenario.make_frontend` returns a loaded generator.
(b) :func:`write_scenario_file` / :func:`read_scenario_file` -- the compact binary
    ``GLSC`` file (format below) the FPGA firmware can replay from flash.
(c) :meth:`Scenario.truth_record` -- JSON-able truth (receiver position/clock, per
    satellite ranges, satellite clock, transmit times, Doppler at 1 Hz) and the exact
    per-sample truth functions :meth:`Scenario.transmit_time` and
    :meth:`Scenario.true_time` for tests.

=====================================================================================
RECEIVER-SIDE SPECIFICATION: time recovery and pseudorange formation (for the C port)
=====================================================================================
Reference implementation: :mod:`glonass.observables`; proof:
``tests/test_scenario_e2e.py``. Inputs per tracked channel are the 1 ms epoch
records of the correlator (:class:`glonass.correlator_model.EpochRecord`) as logged by
:class:`glonass.track.ChannelTracker`: for dump ``j`` the sample index ``n_j`` =
``epoch_sample`` (first sample of the next period), the replica prompt code phase at
that sample ``phi_j = code_frac / 2^32`` chips (0 <= phi_j < 1), the code NCO rate
``R_j`` (chips per second of receiver time) in effect for period ``j``, plus the
symbol/time-mark/string decoding of :class:`glonass.track.NavDecoder`.

1. **String decoding.** A complete string (all 85 Manchester pairs observed) is
   Hamming-verified with :func:`glonass.navmsg.decode_tx_bits`; erased strings are
   dropped. Strings 1-4 (+5) received consecutively in one frame give the ephemeris,
   slot number (string 4) and date (N_T string 4, N_4 string 5) through
   :class:`glonass.navmsg.NavDecoder`.
2. **Anchor.** A decoded string ``m`` whose first data symbol starts at sample
   ``n_a`` (a code epoch: ``n_a = epoch_sample[j_a]`` for some dump ``j_a``) anchors the
   channel: the satellite clock read ``T_a`` at the *code epoch* ``n_a`` is
   ``T_a = tk + 2 (m - 1)`` seconds of day, where ``tk`` is the frame start (string 1
   carries it). Hence ``t_sv[j_a] = T_a + phi_{j_a} / 511000`` is the satellite time of
   the signal present at sample ``n_a`` (the replica had already advanced ``phi``
   chips past the epoch). If the channel has not decoded string 1, ``T_a`` is known
   modulo 30 s: ``T_a = 2 (m - 1) + 30 q`` and ``q`` is the integer that puts ``T_a``
   nearest a coarse estimate of the satellite time at ``n_a`` (from another channel
   that has an absolute anchor -- transit-time differences are < 20 ms -- or from the
   receiver's coarse clock minus a nominal 70 ms; either is far inside +-15 s).
3. **Satellite time at any dump.** Every dump spans exactly 511 replica chips =
   1.000 ms of satellite time, so ``t_sv[j] = t_sv[j_a] + (j - j_a) 1e-3 + (phi_j -
   phi_{j_a}) / 511000``, and inside period ``j+1`` (samples ``n_j <= n < n_{j+1}``)
   ``t_sv(n) = t_sv[j] + (n - n_j) R_{j+1} / (511000 fs)``. All in the satellite's own
   clock, seconds of day modulo 86400.
4. **Measurement epoch.** One receiver sample ``N`` common to all channels (the test
   uses the latest dump boundary every channel has reached). Each channel's
   ``t_sv(N)`` is the PVT ``Observation.transmit_time_s``; the receiver clock reading
   ``t_clk(N) = t_clk(0) + N / fs`` is ``receiver_time_s`` (a coarse clock is enough:
   the solver's clock term absorbs it and reports ``time_s``, the true GLONASS time of
   sample ``N``). The pseudorange is then ``P = c wrap(t_clk(N) - t_sv(N))``, formed
   inside :func:`glonass.pvt.solve_pvt`. To beat the DLL's thermal noise (about
   1.7 m at 45 dB-Hz with a 1 Hz loop), ``t_sv(N)`` is not taken from the single
   dump at ``N``: the code-derived quantity ``q_j = t_sv[j] - n_j / fs`` (satellite
   time minus receiver sample time) is fitted with a straight line over the last
   ``W`` = 1 s of dumps and evaluated at ``N`` (range acceleration <= 0.2 m/s^2 biases
   the end of a 1 s linear fit by < 0.1 m). Doppler for the velocity solution is the
   mean tracked Doppler over the same window.
5. **Slot and ephemeris.** The slot is the ``n`` field of string 4. With a stored
   ephemeris set (previous fix / almanac) but no string 4 yet, the slot is the stored
   ephemeris whose ``freq_num`` is the channel's ``k`` (unique among visible
   satellites).

Binary scenario file ``GLSC`` (little-endian)
---------------------------------------------
::

    header (64 bytes)
      0  4s   magic "GLSC"
      4  u16  version = 1
      6  u16  header length = 64
      8  u32  fs_hz
     12  u32  n_samples             samples to generate
     16  u16  n_ch                  generator channels used (0..n_ch-1)
     18  u16  flags                 bit 0 noise_en
     20  u32  seed_i
     24  u32  seed_q
     28  u32  thresh                quantiser THRESH register
     32  f64  t0_s                  true GLONASS time (s of day) of sample 0
     40  u16  year, u8 month, u8 day  Moscow-time date of that GLONASS day
     44  u32  n_records
     48  u32  channel table offset  (= 64)
     52  u32  records offset
     56  u32  symbols offset
     60  u32  file length
    channel table: n_ch x 32 bytes
      0  u8 slot, 1 i8 k, 2 u16 amplitude, 4 u32 first_symbol_index, 8 u32 n_symbols,
     12  u32 symbols byte offset (from symbols offset), 16 f32 cn0_dbhz, 20 f32 el_deg,
     24  f32 az_deg, 28 u32 reserved
    records: n_records x 44 bytes, each the 11 x u32 bus words of
      :meth:`frontend_sim.Record.to_words` (word 0 = apply_at), sorted by apply_at;
      the firmware writes each record into the record FIFO before sample apply_at - 16.
    symbols: per channel ceil(n_symbols / 8) bytes, bit 0 of byte 0 = symbol
      first_symbol_index (0 -> +1, 1 -> -1); the firmware pushes them 16 at a time
      (SYM_PUSH) keeping the two-word FIFO fed >= SYM_GUARD samples ahead.
"""

from __future__ import annotations

import datetime as _dt
import functools
import math
import struct
from dataclasses import dataclass, field
from typing import Callable, Sequence

import numpy as np
from scipy.interpolate import CubicHermiteSpline

from . import frontend_sim as fsim
from . import navmsg as nm
from .constants import C, CODE_CHIPS, CODE_RATE_HZ, PZ90_OMEGA_E, channel_frequency
from .ephemeris import Ephemeris, clock_bias, sat_state, wrap_day_delta
from .pvt import azel, ecef_to_geodetic, geodetic_to_ecef, rot_earth, tropo_saastamoinen

SECONDS_PER_DAY = 86400.0
SYMBOL_S = 0.01
CHIPS_PER_SYMBOL = 10 * CODE_CHIPS  # 5110
FILE_MAGIC = b"GLSC"
FILE_VERSION = 1
HEADER_LEN = 64
CHAN_ENTRY_LEN = 32
REC_ENTRY_LEN = 4 * fsim.REC_WORDS  # 44


def default_cn0_model(el_deg: float) -> float:
    """Rooftop patch antenna: ~38 dB-Hz at the horizon rising to 47 dB-Hz at zenith."""
    return 37.0 + 10.0 * math.sin(math.radians(max(0.0, el_deg)))


@dataclass(frozen=True)
class ReceiverSpec:
    lat_deg: float
    lon_deg: float
    height_m: float  # WGS-84 ellipsoidal
    clock_offset_s: float = 0.0  # coarse-clock reading minus GLONASS time at sample 0
    clock_ppm: float = 0.0  # TCXO fractional frequency error x 1e6 (positive = fast)
    elevation_mask_deg: float = 10.0


@dataclass(frozen=True)
class ScenarioSpec:
    receiver: ReceiverSpec
    t0_s: float  # true GLONASS time (seconds of day) at receiver sample 0
    date: _dt.date  # Moscow-time date of that GLONASS day
    duration_s: float
    ephemerides: Sequence[Ephemeris]  # RINEX records (one or more per slot)
    tau_c_s: float = 0.0
    cn0_model: Callable[[float], float] = default_cn0_model
    seed: int = 1
    max_channels: int = fsim.N_CH_DEFAULT
    update_hz: float = 10.0
    include_unhealthy: bool = False
    fs: float = fsim.FS_HZ
    thresh: int = fsim.DEFAULT_THRESH
    grid_step_s: float = 1.0


@dataclass(eq=False)  # identity hash: lru_cache on methods needs a hashable self
class SatelliteTruth:
    """One simulated satellite: quantised ephemeris, geometry and truth functions.

    ``range_m(tau)`` (``tau`` = true seconds since sample 0) is the effective range
    ``rho + T_tropo - c dt_sv`` that :func:`frontend_sim.satellite_truth` turns into
    code and carrier phase; ``transmit_time(tau)`` is the satellite clock reading of
    the signal received at ``tau`` (seconds of day).
    """

    ch: int
    slot: int
    k: int
    eph: Ephemeris  # string-quantised
    el0_deg: float
    az0_deg: float
    cn0_dbhz: float
    amplitude: int
    _spline: CubicHermiteSpline = field(repr=False)
    _scn: "Scenario" = field(repr=False)

    def _light_time(self, t_rx: float) -> tuple[float, np.ndarray, np.ndarray, float]:
        """(tau_lt, rotated sat pos, sat vel, el_rad) for GLONASS reception time t_rx."""
        rx = self._scn.rx_ecef
        lt = 0.07
        for _ in range(6):
            pos = self._spline(t_rx - lt)
            rot = rot_earth(pos, PZ90_OMEGA_E * lt)
            lt_new = float(np.linalg.norm(rot - rx)) / C
            if abs(lt_new - lt) < 1e-16:
                lt = lt_new
                break
            lt = lt_new
        pos = self._spline(t_rx - lt)
        vel = self._spline(t_rx - lt, 1)
        rot = rot_earth(pos, PZ90_OMEGA_E * lt)
        d = rot - rx
        _az, el = azel(self._scn.lat_rad, self._scn.lon_rad, d / np.linalg.norm(d))
        return lt, rot, vel, el

    @functools.lru_cache(maxsize=4096)
    def terms(self, tau: float) -> dict:
        """Exact delay budget at true time ``tau`` (s since sample 0)."""
        t_rx = self._scn.spec.t0_s + tau
        lt, rot, vel, el = self._light_time(t_rx)
        tropo = tropo_saastamoinen(self._scn.lat_rad, self._scn.h_m, el)
        t_tx = t_rx - lt - tropo / C
        dt_sv = clock_bias(self.eph, t_tx)
        return {
            "t_rx": t_rx, "rho_m": C * lt, "tropo_m": tropo, "dt_sv": dt_sv,
            "t_tx": t_tx, "t_sv": t_tx + dt_sv, "el_deg": math.degrees(el),
            "sat_pos_rot": rot, "sat_vel": vel,
        }  # fmt: skip

    def range_m(self, tau: float) -> float:
        t = self.terms(float(tau))
        return t["rho_m"] + t["tropo_m"] - C * t["dt_sv"]

    def transmit_time(self, tau: float) -> float:
        """Satellite clock reading (s of day) of the signal received at true time tau."""
        return self.terms(float(tau))["t_sv"] % SECONDS_PER_DAY

    def symbol(self, i: int) -> int:
        """Navigation symbol bit for symbol index ``i`` (satellite time T_ref + 0.01 i)."""
        return self._scn._symbol_bit(self, i)


@dataclass
class Scenario:
    spec: ScenarioSpec
    satellites: list[SatelliteTruth]
    rx_ecef: np.ndarray
    lat_rad: float
    lon_rad: float
    h_m: float
    t_ref_cs: int  # symbol grid origin, satellite time in 10 ms units of the day
    n_samples: int
    seed_i: int
    seed_q: int
    truths: list[fsim.ChannelTruth] = field(default_factory=list, repr=False)
    schedule: fsim.ScheduleResult | None = field(default=None, repr=False)
    symbols: dict[int, np.ndarray] = field(default_factory=dict, repr=False)
    _frames: dict = field(default_factory=dict, repr=False)

    # -- receiver clock ---------------------------------------------------
    @property
    def eps(self) -> float:
        return self.spec.receiver.clock_ppm * 1e-6

    @property
    def clock_d(self) -> float:
        """d = eps / (1 + eps): receiver-clock rate error (s of clock per s of true time)."""
        return self.eps / (1.0 + self.eps)

    def true_time(self, n) -> np.ndarray | float:
        """True GLONASS time (s of day) at which sample ``n`` is taken."""
        return (self.spec.t0_s + np.asarray(n, dtype=np.float64) / self.spec.fs / (1.0 + self.eps)) % SECONDS_PER_DAY

    def clock_reading(self, n) -> np.ndarray | float:
        """The receiver's coarse clock at sample ``n``."""
        return (self.spec.t0_s + self.spec.receiver.clock_offset_s + np.asarray(n, dtype=np.float64) / self.spec.fs) % SECONDS_PER_DAY

    def clock_bias(self, n) -> np.ndarray | float:
        """clock_reading - true_time (what PVT solves for), without day wrap."""
        return self.spec.receiver.clock_offset_s + np.asarray(n, dtype=np.float64) / self.spec.fs * self.clock_d

    def tau_of_sample(self, n) -> np.ndarray | float:
        return np.asarray(n, dtype=np.float64) / self.spec.fs / (1.0 + self.eps)

    def transmit_time(self, ch: int, n) -> float:
        """Truth: satellite clock time (s of day) of channel ``ch``'s signal at sample n."""
        return self.satellites[ch].transmit_time(float(self.tau_of_sample(n)))

    def satellite(self, *, ch: int | None = None, slot: int | None = None, k: int | None = None) -> SatelliteTruth:
        for s in self.satellites:
            if (ch is None or s.ch == ch) and (slot is None or s.slot == slot) and (k is None or s.k == k):
                return s
        raise KeyError((ch, slot, k))

    @property
    def channels(self) -> list[int]:
        return sorted(s.k for s in self.satellites)

    @property
    def ephemerides(self) -> dict[int, Ephemeris]:
        return {s.slot: s.eph for s in self.satellites}

    # -- navigation message -------------------------------------------------
    def _frame_words(self, sat: SatelliteTruth, tk_s: float) -> list[int]:
        key = (sat.slot, tk_s)
        w = self._frames.get(key)
        if w is None:
            frame = nm.frame_in_superframe(tk_s)
            w = nm.encode_frame(frame, sat.eph, None, tk_s=tk_s, tau_c_s=self.spec.tau_c_s)
            self._frames[key] = w
        return w

    def _symbol_bit(self, sat: SatelliteTruth, i: int) -> int:
        s_cs = (self.t_ref_cs + int(i)) % 8_640_000  # satellite time, 10 ms units of day
        tk_cs = (s_cs // 3000) * 3000  # frame start (30 s)
        m = (s_cs - tk_cs) // 200 + 1  # string 1..15
        pos = s_cs % 200  # symbol within the string
        words = self._frame_words(sat, tk_cs / 100.0)
        syms = self._string_symbols(words[m - 1])
        return int(syms[pos])

    @staticmethod
    @functools.lru_cache(maxsize=2048)
    def _string_symbols(word: int) -> np.ndarray:
        bip = nm.bits_to_symbols(nm.relative_encode(word))  # 200 x (+1/-1)
        bits = (bip < 0).astype(np.int8)
        bits.flags.writeable = False
        return bits

    # -- generator ------------------------------------------------------------
    def make_frontend(self, fast: bool = True, noise_en: bool = True):
        """A loaded generator: all records pushed, all symbols queued (model FIFO is
        unbounded; the firmware feeds the 2-word hardware FIFO incrementally)."""
        if fast:
            from .frontend_fast import FastFrontendSim as Sim
        else:
            Sim = fsim.FrontendSim
        sim = Sim(n_ch=len(self.satellites), seed_i=self.seed_i, seed_q=self.seed_q,
                  thresh=self.spec.thresh, noise_en=noise_en)  # fmt: skip
        for r in self.schedule.records:
            sim.push_record(r)
        for ch, bits in self.symbols.items():
            sim.push_symbols(ch, bits, at_sample=0)
        return sim

    # -- truth record ---------------------------------------------------------
    def truth_record(self, step_s: float = 1.0) -> dict:
        r = self.spec.receiver
        ts = np.arange(0.0, self.spec.duration_s + 1e-9, step_s)
        ns = np.rint(ts * self.spec.fs).astype(np.int64)
        out = {
            "format": "glonass-scenario-truth-v1",
            "fs_hz": self.spec.fs,
            "date": self.spec.date.isoformat(),
            "t0_glonass_s": self.spec.t0_s,
            "duration_s": self.spec.duration_s,
            "n_samples": self.n_samples,
            "seed": self.spec.seed,
            "receiver": {
                "lat_deg": r.lat_deg, "lon_deg": r.lon_deg, "height_m": r.height_m,
                "ecef_m": [float(v) for v in self.rx_ecef],
                "clock_offset_s": r.clock_offset_s, "clock_ppm": r.clock_ppm,
                "clock_rate_d": self.clock_d, "elevation_mask_deg": r.elevation_mask_deg,
            },  # fmt: skip
            "sample_time_s": [float(v) for v in ts],
            "true_time_s": [float(v) for v in self.true_time(ns)],
            "clock_reading_s": [float(v) for v in self.clock_reading(ns)],
            "satellites": [],
        }
        for s in self.satellites:
            rows = [s.terms(float(self.tau_of_sample(n))) for n in ns]
            f_rf = channel_frequency(s.k)
            tr = self.truths[s.ch]
            dop = [(tr.carrier_cycles(t + 0.05) - tr.carrier_cycles(t - 0.05)) / 0.1 - s.k * 562.5e3
                   for t in ns / self.spec.fs]
            out["satellites"].append({
                "ch": s.ch, "slot": s.slot, "k": s.k, "f_rf_hz": f_rf, "cn0_dbhz": s.cn0_dbhz,
                "amplitude": s.amplitude, "el0_deg": s.el0_deg, "az0_deg": s.az0_deg,
                "eph_tb_s": s.eph.tb_s, "eph_tau_n_s": s.eph.tau_n_s, "eph_gamma_n": s.eph.gamma_n,
                "geometric_range_m": [x["rho_m"] for x in rows],
                "tropo_m": [x["tropo_m"] for x in rows],
                "sat_clock_s": [x["dt_sv"] for x in rows],
                "transmit_time_s": [x["t_sv"] % SECONDS_PER_DAY for x in rows],
                "elevation_deg": [x["el_deg"] for x in rows],
                "doppler_hz": [float(v) for v in dop],  # as seen by the receiver (incl. clock)
                "first_symbol_index": self.schedule.first_symbol_index[s.ch],
            })  # fmt: skip
        return out


# --------------------------------------------------------------------------
# Builder
# --------------------------------------------------------------------------
def quantise_ephemeris(eph: Ephemeris, tau_c_s: float = 0.0) -> Ephemeris:
    """The ephemeris as decoded from its own strings 1-5 (broadcast LSBs)."""
    words = nm.ephemeris_to_strings(eph, tau_c_s=tau_c_s)
    strs = {i + 1: nm.decode_word(w) for i, w in enumerate(words)}
    q = nm.ephemeris_from_strings(strs, eph.freq_num)
    return q.with_(extra=dict(eph.extra))


def _select_ephemeris(ephs: Sequence[Ephemeris], slot: int, t_s: float) -> Ephemeris | None:
    best, age = None, math.inf
    for e in ephs:
        if e.slot == slot:
            a = abs(wrap_day_delta(t_s - e.tb_s))
            if a < age:
                best, age = e, a
    return best


def build_scenario(spec: ScenarioSpec) -> Scenario:
    """Select satellites, build truth functions, schedule the generator, make symbols."""
    r = spec.receiver
    lat, lon = math.radians(r.lat_deg), math.radians(r.lon_deg)
    rx = geodetic_to_ecef(lat, lon, r.height_m)
    lat_g, lon_g, h_g = ecef_to_geodetic(rx)  # PVT's own geodetic (consistent tropo)
    n_samples = int(round(spec.duration_s * spec.fs))
    # symbol-grid origin: a 10 ms multiple 0.2..0.21 s before t0 so code phase >= 0
    t_ref_cs = int(math.floor((spec.t0_s - 0.2) * 100.0))
    rng = np.random.default_rng(spec.seed)
    seed_i = int(rng.integers(1, 1 << 32))
    seed_q = int(rng.integers(1, 1 << 32))
    scn = Scenario(spec=spec, satellites=[], rx_ecef=rx, lat_rad=lat_g, lon_rad=lon_g, h_m=h_g,
                   t_ref_cs=t_ref_cs, n_samples=n_samples, seed_i=seed_i, seed_q=seed_q)  # fmt: skip

    # candidate satellites: nearest-tb ephemeris per slot, quantised through the strings
    slots = sorted({e.slot for e in spec.ephemerides})
    t_mid = spec.t0_s + 0.5 * spec.duration_s
    cands = []
    for slot in slots:
        e = _select_ephemeris(spec.ephemerides, slot, t_mid)
        if e is None or e.freq_num is None:
            continue
        if not spec.include_unhealthy and not e.healthy():
            continue
        eq = quantise_ephemeris(e, spec.tau_c_s)
        # visibility over the whole run (coarse: instantaneous geometry, no light time)
        els = []
        for t in (spec.t0_s, t_mid, spec.t0_s + spec.duration_s):
            pos, _v, _c = sat_state(eq, t)
            d = pos - rx
            az, el = azel(lat_g, lon_g, d / np.linalg.norm(d))
            els.append((math.degrees(el), math.degrees(az)))
        if min(e_ for e_, _ in els) < r.elevation_mask_deg:
            continue
        cands.append((els[0][0], els[0][1], eq))
    cands.sort(key=lambda c: -c[0])
    chosen: list[tuple[float, float, Ephemeris]] = []
    used_k: set[int] = set()
    for el0, az0, eq in cands:
        if eq.freq_num in used_k:
            continue  # FDMA: one satellite per channel; the higher one wins
        if len(chosen) >= spec.max_channels:
            break
        used_k.add(eq.freq_num)
        chosen.append((el0, az0, eq))
    if not chosen:
        raise ValueError("no visible healthy satellite for this position/epoch")

    # satellite trajectories on a grid -> Hermite splines; truth functions
    margin = 1.0
    grid = np.arange(spec.t0_s - margin, spec.t0_s + spec.duration_s + margin + spec.grid_step_s, spec.grid_step_s)
    for ch, (el0, az0, eq) in enumerate(chosen):
        pos = np.empty((grid.size, 3))
        vel = np.empty((grid.size, 3))
        for i, t in enumerate(grid):
            pos[i], vel[i], _ = sat_state(eq, float(t))
        spline = CubicHermiteSpline(grid, pos, vel, axis=0)
        cn0 = float(spec.cn0_model(el0))
        sat = SatelliteTruth(ch=ch, slot=eq.slot, k=eq.freq_num, eph=eq, el0_deg=el0, az0_deg=az0,
                             cn0_dbhz=cn0, amplitude=fsim.amplitude_for_cn0(cn0, spec.fs),
                             _spline=spline, _scn=scn)  # fmt: skip
        scn.satellites.append(sat)
        code_offset = CODE_RATE_HZ * (spec.t0_s - t_ref_cs / 100.0)
        scn.truths.append(fsim.satellite_truth(
            ch, sat.k, sat.amplitude, sat.range_m, clock_ppm=r.clock_ppm or None,
            code_offset_chips=code_offset, symbol=sat.symbol))
    # schedule + symbols
    scn.schedule = fsim.schedule(scn.truths, 0.0, spec.duration_s + 0.3, update_hz=spec.update_hz, fs=spec.fs)
    for sat, tr in zip(scn.satellites, scn.truths):
        first = scn.schedule.first_symbol_index[sat.ch]
        last = int(math.floor(tr.code_chips(spec.duration_s + 0.3) / CHIPS_PER_SYMBOL)) + 2
        scn.symbols[sat.ch] = np.array([sat.symbol(i) for i in range(first, last + 1)], dtype=np.uint8)
    return scn


# --------------------------------------------------------------------------
# Binary scenario file
# --------------------------------------------------------------------------
def scenario_to_bytes(scn: Scenario) -> bytes:
    n_ch = len(scn.satellites)
    recs = scn.schedule.records
    chan_off = HEADER_LEN
    rec_off = chan_off + n_ch * CHAN_ENTRY_LEN
    sym_off = rec_off + len(recs) * REC_ENTRY_LEN
    sym_blob = bytearray()
    chan = bytearray()
    for s in scn.satellites:
        bits = scn.symbols[s.ch]
        packed = np.packbits(bits, bitorder="little").tobytes()
        chan += struct.pack("<BbHIIIfffI", s.slot, s.k, s.amplitude, scn.schedule.first_symbol_index[s.ch],
                            bits.size, len(sym_blob), s.cn0_dbhz, s.el0_deg, s.az0_deg, 0)
        sym_blob += packed
    rec_blob = bytearray()
    for r in recs:
        rec_blob += struct.pack("<11I", *r.to_words())
    total = sym_off + len(sym_blob)
    d = scn.spec.date
    hdr = struct.pack("<4sHHIIHHIIIdHBBIIIII", FILE_MAGIC, FILE_VERSION, HEADER_LEN, int(scn.spec.fs),
                      scn.n_samples, n_ch, 1, scn.seed_i, scn.seed_q, scn.spec.thresh, scn.spec.t0_s,
                      d.year, d.month, d.day, len(recs), chan_off, rec_off, sym_off, total)
    assert len(hdr) == HEADER_LEN
    return bytes(hdr) + bytes(chan) + bytes(rec_blob) + bytes(sym_blob)


@dataclass
class ScenarioFile:
    """Decoded ``GLSC`` content -- what the firmware replays."""

    fs: float
    n_samples: int
    n_ch: int
    noise_en: bool
    seed_i: int
    seed_q: int
    thresh: int
    t0_s: float
    date: _dt.date
    channels: list[dict]
    records: list[fsim.Record]
    symbols: dict[int, np.ndarray]

    def make_frontend(self, fast: bool = True):
        if fast:
            from .frontend_fast import FastFrontendSim as Sim
        else:
            Sim = fsim.FrontendSim
        sim = Sim(n_ch=self.n_ch, seed_i=self.seed_i, seed_q=self.seed_q, thresh=self.thresh, noise_en=self.noise_en)
        for r in self.records:
            sim.push_record(r)
        for ch, bits in self.symbols.items():
            sim.push_symbols(ch, bits, at_sample=0)
        return sim


def scenario_from_bytes(data: bytes) -> ScenarioFile:
    (magic, ver, hlen, fs, n_samples, n_ch, flags, seed_i, seed_q, thresh, t0, y, mo, dd, n_rec,
     chan_off, rec_off, sym_off, total) = struct.unpack_from("<4sHHIIHHIIIdHBBIIIII", data, 0)
    if magic != FILE_MAGIC or ver != FILE_VERSION or hlen != HEADER_LEN:
        raise ValueError("not a GLSC v1 scenario file")
    if total != len(data):
        raise ValueError(f"file length {len(data)} != header {total}")
    chans, syms = [], {}
    for c in range(n_ch):
        (slot, k, amp, first, nsym, soff, cn0, el, az, _res) = struct.unpack_from(
            "<BbHIIIfffI", data, chan_off + c * CHAN_ENTRY_LEN)
        chans.append(dict(ch=c, slot=slot, k=k, amplitude=amp, first_symbol_index=first, n_symbols=nsym,
                          cn0_dbhz=cn0, el_deg=el, az_deg=az))
        nbytes = (nsym + 7) // 8
        raw = np.frombuffer(data, dtype=np.uint8, count=nbytes, offset=sym_off + soff)
        syms[c] = np.unpackbits(raw, bitorder="little")[:nsym].astype(np.uint8)
    recs = []
    for i in range(n_rec):
        w = struct.unpack_from("<11I", data, rec_off + i * REC_ENTRY_LEN)
        recs.append(fsim.Record.from_words(list(w)))
    return ScenarioFile(fs=float(fs), n_samples=n_samples, n_ch=n_ch, noise_en=bool(flags & 1),
                        seed_i=seed_i, seed_q=seed_q, thresh=thresh, t0_s=t0, date=_dt.date(y, mo, dd),
                        channels=chans, records=recs, symbols=syms)  # fmt: skip


def write_scenario_file(path, scn: Scenario) -> None:
    from pathlib import Path

    Path(path).write_bytes(scenario_to_bytes(scn))


def read_scenario_file(path) -> ScenarioFile:
    from pathlib import Path

    return scenario_from_bytes(Path(path).read_bytes())


# --------------------------------------------------------------------------
# The scenario in the board's flash, and helpers for scripts/make_scenarios.py
# --------------------------------------------------------------------------
# The flash's scenario region (glonass/boards.py CARRIER, docs/fpga/memory-map.md): one GLSC file
# at 0x110000, up to the end of the 2 MiB W25Q16RV.
SCENARIO_FLASH_OFFSET = 0x0011_0000
SCENARIO_FLASH_END = 0x0020_0000  # exclusive
SCENARIO_FLASH_MAX = SCENARIO_FLASH_END - SCENARIO_FLASH_OFFSET  # 960 KiB
SCENARIO_FLASH_ERASE_BLOCK = 0x0001_0000
GLONASS_MINUS_UTC_S = 3 * 3600.0  # GLONASS time = UTC(SU) + 3 h (ICD 3.3.3), tau_c neglected


@dataclass(frozen=True)
class SineCn0Model:
    """``lo + (hi - lo) sin(el)`` dB-Hz (el clipped at 0): a picklable C/N0 model.
    ``SineCn0Model(37, 47)`` equals :func:`default_cn0_model`; ``SineCn0Model(36, 40)`` is the
    weak-signal scenario."""

    lo_dbhz: float
    hi_dbhz: float

    def __call__(self, el_deg: float) -> float:
        return self.lo_dbhz + (self.hi_dbhz - self.lo_dbhz) * math.sin(math.radians(max(0.0, el_deg)))


def scenario_flash_fit(nbytes: int, offset: int = SCENARIO_FLASH_OFFSET) -> dict:
    """Does a GLSC image of ``nbytes`` fit the flash scenario region?  JSON-able."""
    end = offset + nbytes
    blocks = -(-nbytes // SCENARIO_FLASH_ERASE_BLOCK)
    return {
        "offset": f"0x{offset:06X}", "end": f"0x{end:06X}", "bytes": nbytes,
        "region_max_bytes": SCENARIO_FLASH_END - offset, "erase_blocks_64k": blocks,
        "fits": bool(offset % SCENARIO_FLASH_ERASE_BLOCK == 0 and offset >= SCENARIO_FLASH_OFFSET
                     and 0 < nbytes and end <= SCENARIO_FLASH_END),
        "fill_pct": 100.0 * nbytes / (SCENARIO_FLASH_END - offset),
    }  # fmt: skip


def read_scenario_header(data: bytes) -> dict:
    """The 64-byte GLSC header as a dict (no record/symbol decoding; ValueError if not GLSC v1)."""
    if len(data) < HEADER_LEN:
        raise ValueError("shorter than a GLSC header")
    (magic, ver, hlen, fs, n_samples, n_ch, flags, seed_i, seed_q, thresh, t0, y, mo, dd, n_rec,
     chan_off, rec_off, sym_off, total) = struct.unpack_from("<4sHHIIHHIIIdHBBIIIII", data, 0)
    if magic != FILE_MAGIC or ver != FILE_VERSION or hlen != HEADER_LEN:
        raise ValueError("not a GLSC v1 scenario file")
    return {"fs_hz": fs, "n_samples": n_samples, "n_ch": n_ch, "noise_en": bool(flags & 1),
            "seed_i": seed_i, "seed_q": seed_q, "thresh": thresh, "t0_s": t0,
            "date": _dt.date(y, mo, dd).isoformat(), "n_records": n_rec, "chan_off": chan_off,
            "rec_off": rec_off, "sym_off": sym_off, "file_length": total,
            "duration_s": n_samples / fs if fs else 0.0}  # fmt: skip


def utc_of_glonass(t_s: float, date: _dt.date) -> _dt.datetime:
    """UTC (naive datetime) of GLONASS time ``t_s`` seconds of the Moscow-time day ``date``."""
    return _dt.datetime(date.year, date.month, date.day) + _dt.timedelta(seconds=t_s - GLONASS_MINUS_UTC_S)


__all__ = [
    "ReceiverSpec", "ScenarioSpec", "SatelliteTruth", "Scenario", "ScenarioFile",
    "default_cn0_model", "quantise_ephemeris", "build_scenario",
    "scenario_to_bytes", "scenario_from_bytes", "write_scenario_file", "read_scenario_file",
    "SCENARIO_FLASH_OFFSET", "SCENARIO_FLASH_END", "SCENARIO_FLASH_MAX", "SineCn0Model",
    "scenario_flash_fit", "read_scenario_header", "utc_of_glonass",
]


def _main(argv=None) -> int:
    """``python -m glonass.scenario RINEX OUT.glsc [options]`` -- write the binary
    scenario and ``OUT.truth.json``; ``--nibbles N`` also writes the first N seconds of
    generator output as packed FW-7 bytes (``OUT.iq``) for a hardware A/B comparison."""
    import argparse
    import json
    from pathlib import Path

    from .capture_format import pack_nibbles
    from .rinex_nav import read_glonass_nav

    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("rinex")
    ap.add_argument("out", help="output .glsc path; .truth.json is written beside it")
    ap.add_argument("--lat", type=float, default=49.1442)
    ap.add_argument("--lon", type=float, default=12.8789)
    ap.add_argument("--height", type=float, default=666.0)
    ap.add_argument("--t0", type=float, default=76190.0, help="GLONASS s of day at sample 0")
    ap.add_argument("--date", default="2026-09-20", help="Moscow-time date of that GLONASS day")
    ap.add_argument("--duration", type=float, default=32.0)
    ap.add_argument("--clock-offset", type=float, default=0.37, help="coarse clock error, s")
    ap.add_argument("--clock-ppm", type=float, default=0.42)
    ap.add_argument("--mask", type=float, default=10.0)
    ap.add_argument("--max-channels", type=int, default=fsim.N_CH_DEFAULT)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--nibbles", type=float, default=0.0, help="seconds of generator output to write")
    a = ap.parse_args(argv)
    hdr, ephs = read_glonass_nav(a.rinex)
    spec = ScenarioSpec(
        receiver=ReceiverSpec(a.lat, a.lon, a.height, a.clock_offset, a.clock_ppm, a.mask),
        t0_s=a.t0, date=_dt.date.fromisoformat(a.date), duration_s=a.duration, ephemerides=ephs,
        tau_c_s=hdr.tau_c_s or 0.0, seed=a.seed, max_channels=a.max_channels)  # fmt: skip
    scn = build_scenario(spec)
    out = Path(a.out)
    write_scenario_file(out, scn)
    truth = out.with_suffix(".truth.json")
    truth.write_text(json.dumps(scn.truth_record(), indent=1) + "\n", encoding="ascii")
    print(f"{out}: {out.stat().st_size} bytes, {len(scn.satellites)} satellites, "
          f"{len(scn.schedule.records)} records, {scn.n_samples} samples")
    for s in scn.satellites:
        print(f"  ch{s.ch} slot {s.slot:2d} k={s.k:+d} el {s.el0_deg:5.1f} az {s.az0_deg:5.1f} "
              f"C/N0 {s.cn0_dbhz:.1f} A={s.amplitude}")
    print(f"{truth}")
    if a.nibbles > 0:
        n = int(round(a.nibbles * spec.fs))
        nib = scn.make_frontend().run(n, chunk=1 << 20)
        iq = out.with_suffix(".iq")
        iq.write_bytes(pack_nibbles(nib))
        print(f"{iq}: {n} samples")
    return 0


if __name__ == "__main__":  # pragma: no cover
    raise SystemExit(_main())
