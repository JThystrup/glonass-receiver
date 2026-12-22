"""Receiver-side observables: satellite time recovery and pseudorange formation.

Reference implementation of the procedure specified in :mod:`glonass.scenario`
("RECEIVER-SIDE SPECIFICATION"), which the firmware's C port must reproduce. Input is
what the tracking channel produces (:class:`glonass.track.TrackResult`: 1 ms epoch
records, symbol/time-mark/string decoding); output is a list of
:class:`glonass.pvt.Observation` for one measurement epoch.

Nothing here knows the truth; the only "prior" a channel may use is a coarse
receiver time (RTC or another channel's absolute time) to resolve the 30 s ambiguity
of a string number when string 1 (which carries tk) has not been decoded yet.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Callable, Mapping

import numpy as np

from . import navmsg as nm
from .constants import C, CODE_RATE_HZ
from .ephemeris import Ephemeris
from .pvt import Observation
from .track import TrackResult

SECONDS_PER_DAY = 86400.0
STRING_S = 2.0
FRAME_S = 30.0
DUMP_S = 1e-3


@dataclass
class ChannelObservables:
    """Decoded navigation content and the time anchor of one tracked channel."""

    k: int
    slot: int | None = None
    ephemeris: Ephemeris | None = None
    strings: list[nm.NavString] = field(default_factory=list)  # valid, in reception order
    n_erased: int = 0
    anchor_sample: int | None = None  # n_a: code epoch where the anchor string starts
    anchor_dump: int | None = None  # j_a: epoch_sample[j_a] == n_a
    anchor_m: int | None = None
    anchor_residue_s: float | None = None  # 2 (m - 1): T_a mod 30 s
    anchor_time_s: float | None = None  # T_a, satellite clock s of day (absolute)
    anchor_absolute: bool = False  # True when derived from a decoded string 1 (tk)
    ephemeris_ready_sample: int | None = None  # ~sample at which strings 1-4 were in hand
    first_string_sample: int | None = None

    @property
    def anchored(self) -> bool:
        return self.anchor_time_s is not None


def decode_channel(res: TrackResult, k: int, fs: float) -> ChannelObservables:
    """Steps 1-2 of the specification: Hamming-verify the complete strings, assemble
    the ephemeris, and anchor the channel on its most recent valid string."""
    out = ChannelObservables(k=k)
    dec = nm.NavDecoder(freq_num=k)
    tk_ref: tuple[int, float] | None = None  # (first_symbol of a string 1, its tk)
    ordered = sorted(res.strings, key=lambda s: s.first_symbol)
    epochs = res.epoch_sample
    for s in ordered:
        if not s.complete or s.start_sample is None:
            continue
        ns = nm.decode_tx_bits(s.bits)
        ns.symbol_index = s.first_symbol
        if not ns.valid:
            out.n_erased += 1
            dec.push(ns)  # breaks the frame continuity, as it should
            continue
        new = dec.push(ns)
        out.strings.append(ns)
        if out.first_string_sample is None:
            out.first_string_sample = int(s.start_sample)
        if ns.m == 1:
            tk_ref = (s.first_symbol, float(ns.values["tk"]))
        if new is not None and out.ephemeris_ready_sample is None:
            # the string that completed the set is in hand once its own time mark
            # has arrived: 200 symbols after its start
            out.ephemeris_ready_sample = int(s.start_sample) + int(round(STRING_S * fs))
        # anchor on this (latest) string
        j = int(np.searchsorted(epochs, s.start_sample))
        if j < epochs.size and epochs[j] == s.start_sample:
            out.anchor_sample = int(s.start_sample)
            out.anchor_dump = j
            out.anchor_m = ns.m
            out.anchor_residue_s = STRING_S * (ns.m - 1)
            if tk_ref is not None:
                out.anchor_time_s = (tk_ref[1] + (s.first_symbol - tk_ref[0]) * 0.01) % SECONDS_PER_DAY
                out.anchor_absolute = True
            else:
                out.anchor_time_s = None
                out.anchor_absolute = False
    if dec.ephemeris is not None:
        out.ephemeris = dec.ephemeris
        out.slot = dec.ephemeris.slot
    return out


def resolve_anchor(obs: ChannelObservables, coarse_sat_time_s: float) -> None:
    """Step 2, ambiguous case: pick T_a = 2 (m - 1) + 30 q nearest the coarse estimate
    of the satellite time at the anchor sample (|error| must be < 15 s)."""
    if obs.anchored or obs.anchor_residue_s is None:
        return
    r = obs.anchor_residue_s
    q = round((coarse_sat_time_s - r) / FRAME_S)
    obs.anchor_time_s = (r + FRAME_S * q) % SECONDS_PER_DAY
    obs.anchor_absolute = False


def satellite_time_at_dumps(res: TrackResult, obs: ChannelObservables) -> np.ndarray:
    """Step 3: t_sv[j] = T_a + (j - j_a) 1 ms + phi_j / 511000 for every dump."""
    if not obs.anchored:
        raise ValueError("channel is not anchored")
    j = np.arange(res.epoch_sample.size, dtype=np.float64)
    return obs.anchor_time_s + (j - obs.anchor_dump) * DUMP_S + res.replica_code_phase / CODE_RATE_HZ


@dataclass
class EpochMeasurement:
    k: int
    slot: int | None
    transmit_time_s: float
    fit_rms_m: float
    n_dumps: int
    doppler_hz: float
    cn0_dbhz: float
    single_dump_transmit_time_s: float


def transmit_time_at(res: TrackResult, obs: ChannelObservables, n: int, fs: float,
                     window_s: float = 1.0) -> EpochMeasurement:
    """Steps 3-4: the satellite clock time of the signal at receiver sample ``n``.

    ``window_s = 0`` uses only the dump containing ``n`` (interpolated with the code
    rate); otherwise a straight line through ``q_j = t_sv[j] - n_j / fs`` over the
    dumps in ``(n - window, n]`` is evaluated at ``n``.
    """
    ep = res.epoch_sample
    t_sv = satellite_time_at_dumps(res, obs)
    j = int(np.searchsorted(ep, n, side="right")) - 1  # ep[j] <= n < ep[j+1]
    if j < 0:
        raise ValueError("epoch before the first dump")
    rate = res.code_rate_hz[min(j + 1, ep.size - 1)]
    single = t_sv[j] + (n - ep[j]) * rate / (CODE_RATE_HZ * fs)
    if window_s <= 0:
        sel = slice(j, j + 1)
        est = single
        rms = 0.0
    else:
        lo = int(np.searchsorted(ep, n - window_s * fs, side="right"))
        sel = slice(lo, j + 1)
        x = (ep[sel] - n) / fs
        q = t_sv[sel] - ep[sel] / fs
        if x.size >= 3:
            a, b = np.polyfit(x, q, 1)
            est = b + n / fs
            rms = float(np.sqrt(np.mean((q - (a * x + b)) ** 2)))
        else:
            est, rms = single, 0.0
    dop = float(np.mean(res.doppler_hz[sel]))
    cn0 = float(np.nanmean(res.cn0_dbhz[sel]))
    return EpochMeasurement(k=obs.k, slot=obs.slot, transmit_time_s=est % SECONDS_PER_DAY,
                            fit_rms_m=rms * C, n_dumps=int(sel.stop - sel.start), doppler_hz=dop,
                            cn0_dbhz=cn0, single_dump_transmit_time_s=single % SECONDS_PER_DAY)  # fmt: skip


def anchor_all(results: Mapping[int, TrackResult], chans: Mapping[int, ChannelObservables], fs: float,
               coarse_time: Callable[[int], float] | None = None) -> None:
    """Resolve every channel's anchor: channels with string 1 are absolute; the others
    take the coarse satellite time from an absolute channel at their anchor sample
    (transit-time differences < 20 ms), else from ``coarse_time(sample)`` (a coarse
    GLONASS time of that sample, e.g. RTC; a nominal 70 ms transit is subtracted)."""
    abs_ch = [k for k, o in chans.items() if o.anchored and o.anchor_absolute]
    for k, o in chans.items():
        if o.anchored or o.anchor_residue_s is None:
            continue
        if abs_ch:
            ref = chans[abs_ch[0]]
            coarse = transmit_time_at(results[abs_ch[0]], ref, o.anchor_sample, fs, window_s=0.0).transmit_time_s
        elif coarse_time is not None:
            coarse = coarse_time(o.anchor_sample) - 0.07
        else:
            continue
        resolve_anchor(o, coarse)


def form_epoch(results: Mapping[int, TrackResult], chans: Mapping[int, ChannelObservables], n: int, fs: float,
               stored_ephemerides: Mapping[int, Ephemeris] | None = None, window_s: float = 1.0,
               ) -> tuple[list[Observation], dict[int, EpochMeasurement], dict[int, Ephemeris]]:
    """Step 4-5: observations for PVT at receiver sample ``n``.

    Returns ``(observations, per-channel measurements, ephemerides to use)``. The
    ephemeris set is the decoded ones, completed from ``stored_ephemerides`` (keyed by
    slot) for channels that have not finished strings 1-4; such a channel's slot is the
    stored ephemeris with its ``k``.
    """
    obs_list: list[Observation] = []
    meas: dict[int, EpochMeasurement] = {}
    ephs: dict[int, Ephemeris] = {}
    by_k = {e.freq_num: e for e in (stored_ephemerides or {}).values()}
    for k, o in chans.items():
        if not o.anchored:
            continue
        res = results[k]
        if res.epoch_sample[0] > n or res.epoch_sample[-1] < n:
            continue
        m = transmit_time_at(res, o, n, fs, window_s)
        eph = o.ephemeris
        slot = o.slot
        if eph is None:
            eph = by_k.get(k)
            if eph is None:
                continue
            slot = eph.slot
        m.slot = slot
        ephs[slot] = eph
        meas[k] = m
        obs_list.append(Observation(slot=slot, k=k, transmit_time_s=m.transmit_time_s,
                                    cn0_dbhz=m.cn0_dbhz, doppler_hz=m.doppler_hz))
    return obs_list, meas, ephs


__all__ = [
    "ChannelObservables", "EpochMeasurement", "decode_channel", "resolve_anchor",
    "satellite_time_at_dumps", "transmit_time_at", "anchor_all", "form_epoch",
]
