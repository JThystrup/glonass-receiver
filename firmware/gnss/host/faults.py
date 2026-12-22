"""Fault injection for the host-compiled receiver firmware (host/gnss_host.py) -- no hardware.

Three kinds of fault, every one deterministic (seeded RNGs):

* Machine faults (``Fault`` subclasses), time-windowed and optionally per correlator channel, applied
  at the seams of the harness and of the HAL model (hal_host.c) through ``FaultPlan``, which is the
  ``faults=`` object of ``HostHarness``:
    correlator records   lost / duplicated / reordered / torn (seqlock word 15) / I-Q corrupted /
                         no interrupt (overrun in the per-record mode)
    strobes              LOAD / COMMIT / DISABLE lost or late; CM_PENDING stuck (commit skipped)
    sample stream        samples dropped (STATUS.SAMPLE_DROP, clk96 CDC counter), noise burst, CW
                         tone, a stuck ADC bit, I/Q swapped, Q sign inverted
    SoC                  correlator bridge without clk96 (0xDEADC10C), stream fault counters, capture
                         that stalls / is lost (a start pulse) / ends with the error bit / reports a
                         wrong start sample, a PPS arm that reaches the core late
    time                 missed 1 kHz ticks (optionally delivered late, all at once), main loop
                         stalled, a slower CPU than declared, sample clock against the sys clock
    front end (harness)  VFE record / symbol writes lost or late
    UART                 RX bytes corrupted, RX FIFO overflow (interrupt held off), TX at a real baud
                         (64-byte FIFO), TX bytes corrupted
    RF clocks (live)     CLKOUT / PLL96 / clk96 absent
    firmware state       the receiver clock's anchor aged (the 32-bit wrap), the clock jumping, a
                         channel's transmit time off (host_clock_age / host_clock_jump / host_anchor_shift)
* Scenario faults: mutators of a built ``glonass.scenario.Scenario`` (before ``scenario_to_bytes``):
  satellite dropout / fade, navigation symbol errors, a wrong tk in string 1, a wrong or unhealthy
  broadcast ephemeris, a pseudorange bias / ramp, a zero-IF mirror image at -k, real almanac H_n, a TCXO
  frequency step, and time-shifted ephemerides for the midnight scenarios.
* Everything a fault did is logged in ``FaultPlan.log`` (time, fault, event) for the reports.

Times are seconds of stream (``clock="stream"``, the default: h.S / fs) or of the firmware's 1 kHz tick
(``clock="tick"``: h.ms / 1000, for faults while no sample flows, e.g. the live build waiting for CLKOUT).
A fault is active for t0 <= t < t1 (t1 None: to the end of the run).
"""

from __future__ import annotations

import ctypes
import dataclasses
import math
from typing import Iterable

import numpy as np

from gnss_host import (CMD_COMMIT, CMD_DISABLE, CMD_LOAD, EV_RECORD, EV_SYM, FS, MS)

from glonass import frontend_sim as fsim
from glonass import navmsg as nm
from glonass.constants import CODE_RATE_HZ

# nibble bits (glonass/capture_format.py, FW-7 order {I1, I0, Q1, Q0})
BIT_I1, BIT_I0, BIT_Q1, BIT_Q0 = 3, 2, 1, 0


def _chans(ch) -> frozenset | None:
    if ch is None:
        return None
    return frozenset([ch]) if isinstance(ch, int) else frozenset(ch)


# ================================================================================================
# machine faults
# ================================================================================================
class Fault:
    """A time-windowed machine fault.  Subclasses override the hooks they need; the plan calls a hook
    only on the faults that define it, and the per-record / per-command hooks only while active."""

    kind = "fault"

    def __init__(self, t0: float = 0.0, t1: float | None = None, *, ch=None, clock: str = "stream", seed: int = 1):
        self.t0, self.t1, self.ch, self.clock = t0, t1, _chans(ch), clock
        self.rng = np.random.default_rng(seed)
        self.on = False
        self.count = 0      # events injected (records lost, strobes dropped, ...)
        self.plan: FaultPlan | None = None

    def __repr__(self) -> str:
        w = f"{self.t0:g}..{'' if self.t1 is None else f'{self.t1:g}'}"
        ch = f" ch{sorted(self.ch)}" if self.ch is not None else ""
        return f"{self.kind}({w}{ch})"

    def now(self, h) -> float:
        return h.S / FS if self.clock == "stream" else h.ms / 1000.0

    def active(self, h) -> bool:
        t = self.now(h)
        return t >= self.t0 and (self.t1 is None or t < self.t1)

    def match(self, c: int) -> bool:
        return self.ch is None or c in self.ch

    def note(self, h, event: str) -> None:
        self.plan.log.append((round(h.S / FS, 4), h.ms, self.kind, event))

    # transitions and per-millisecond work (called every millisecond, active or not)
    def enter(self, h) -> None: ...
    def leave(self, h) -> None: ...
    def every_ms(self, h) -> None: ...
    # contributions to the HAL fault state while active (FaultPlan writes the changes)
    def hal(self, h, st: dict) -> None: ...


class _OneShot(Fault):
    """Applied once, at the first millisecond at or after t0 at which ``fire`` succeeds."""

    def __init__(self, at: float, **kw):
        super().__init__(at, None, **kw)
        self.done = False

    def every_ms(self, h) -> None:
        if not self.done and self.on and self.fire(h):
            self.done = True
            self.count += 1
            self.note(h, "applied")

    def fire(self, h) -> bool:
        return True


# ---- correlator records ----------------------------------------------------------------------------
class RecordLoss(Fault):
    """A record of a selected channel never reaches the mailbox (probability p)."""
    kind = "rec_loss"

    def __init__(self, t0, t1, p: float = 1.0, **kw):
        super().__init__(t0, t1, **kw)
        self.p = p

    def record(self, h, c, words):
        if self.match(c) and self.rng.random() < self.p:
            self.count += 1
            return []
        return None


class RecordDup(Fault):
    """The record is delivered twice (a repeated bus write)."""
    kind = "rec_dup"

    def __init__(self, t0, t1, p: float = 1.0, **kw):
        super().__init__(t0, t1, **kw)
        self.p = p

    def record(self, h, c, words):
        if self.match(c) and self.rng.random() < self.p:
            self.count += 1
            return [words, words]
        return None


class RecordReorder(Fault):
    """A record is held back and delivered after the next one of its channel."""
    kind = "rec_reorder"

    def __init__(self, t0, t1, p: float = 0.5, **kw):
        super().__init__(t0, t1, **kw)
        self.p = p
        self.held: dict[int, list] = {}

    def record(self, h, c, words):
        if c in self.held:
            return [words, self.held.pop(c)]
        if self.match(c) and self.rng.random() < self.p:
            self.held[c] = words
            self.count += 1
            return []
        return None

    def leave(self, h) -> None:
        self.held.clear()  # what is still held is lost


class RecordTorn(Fault):
    """The record is read while its bank is rewritten: word 15's seq is not word 0's (seqlock)."""
    kind = "rec_torn"

    def __init__(self, t0, t1, p: float = 0.2, **kw):
        super().__init__(t0, t1, **kw)
        self.p = p

    def record(self, h, c, words):
        if self.match(c) and self.rng.random() < self.p:
            self.count += 1
            w = list(words)
            w[15] = (w[15] & 0xFFFF0000) | (((w[0] >> 16) ^ 0x5A5A) & 0xFFFF)
            return [w]
        return None


class RecordCorrupt(Fault):
    """Corrupted record words: mode 'iq' adds large random values to the six correlator sums (words
    1-6), 'zero' clears them, 'bitflip' flips one random bit of words 1-14 (the seqlock words 0 / 15
    stay intact, so the firmware cannot tell)."""
    kind = "rec_corrupt"

    def __init__(self, t0, t1, p: float = 1.0, mode: str = "iq", **kw):
        super().__init__(t0, t1, **kw)
        self.p, self.mode = p, mode
        self.kind = f"rec_corrupt_{mode}"

    def record(self, h, c, words):
        if not (self.match(c) and self.rng.random() < self.p):
            return None
        self.count += 1
        w = list(words)
        if self.mode == "iq":
            for k in range(1, 7):
                v = (w[k] if w[k] < 1 << 31 else w[k] - (1 << 32)) + int(self.rng.normal(0.0, 2.0e5))
                w[k] = v & 0xFFFFFFFF
        elif self.mode == "zero":
            for k in range(1, 7):
                w[k] = 0
        else:
            k = int(self.rng.integers(1, 15))
            w[k] ^= 1 << int(self.rng.integers(0, 32))
        return [w]


class RecordNoIrq(Fault):
    """Per-record interrupt mode (GNSS_CORR_COALESCE=0): the interrupt for a record does not run
    before the next record of its channel lands -- DUMP_OVERRUN."""
    kind = "rec_no_irq"

    def __init__(self, t0, t1, p: float = 0.5, **kw):
        super().__init__(t0, t1, **kw)
        self.p = p

    def record_irq(self, h, c) -> bool:
        if self.match(c) and self.rng.random() < self.p:
            self.count += 1
            return False
        return True


class ChannelBlank(Fault):
    """The correlator channel sees no satellite (gnss_host.HostHarness.blank: the samples
    time-reversed): a signal loss of one channel."""
    kind = "ch_blank"

    def enter(self, h) -> None:
        for c in self.ch or ():
            h.blank[c] = self.t0

    def leave(self, h) -> None:
        for c in self.ch or ():
            h.blank.pop(c, None)


# ---- strobes -----------------------------------------------------------------------------------------
_OPS = {"load": CMD_LOAD, "commit": CMD_COMMIT, "disable": CMD_DISABLE}


class CommandLoss(Fault):
    """A LOAD / COMMIT / DISABLE strobe is not executed (probability p, at most n of them)."""

    def __init__(self, t0, t1, op: str = "commit", p: float = 1.0, n: int | None = None, **kw):
        super().__init__(t0, t1, **kw)
        self.op, self.p, self.n = _OPS[op], p, n
        self.kind = f"{op}_loss"

    def command(self, h, op, c, w) -> bool:
        if op == self.op and self.match(c) and (self.n is None or self.count < self.n) and self.rng.random() < self.p:
            self.count += 1
            self.note(h, f"ch{c} dropped")
            return False
        return True


class CommandDelay(Fault):
    """A strobe is executed `delay_ms` later than written (strobes of the channel stay in order)."""

    def __init__(self, t0, t1, op: str = "commit", delay_ms: int = 5, n: int | None = None, **kw):
        super().__init__(t0, t1, **kw)
        self.op, self.delay, self.n = _OPS[op], delay_ms, n
        self.kind = f"{op}_late"
        self.queue: list = []

    def command(self, h, op, c, w) -> bool:
        if (self.on and op == self.op and self.match(c) and (self.n is None or self.count < self.n)) or \
                any(q[2] == c for q in self.queue):
            if op == self.op:
                self.count += 1
            self.queue.append((h.ms + self.delay, op, c, list(w)))
            return False
        return True

    def every_ms(self, h) -> None:
        while self.queue and self.queue[0][0] <= h.ms:
            _due, op, c, w = self.queue.pop(0)
            h.apply_command(op, c, w)


class CommitStuck(Fault):
    """CM_PENDING stays set for the selected channels: the commit fetch hangs, every commit is skipped
    (GH_COMMIT_SKIP) and the channel's NCOs run open loop."""
    kind = "commit_stuck"

    def hal(self, h, st) -> None:
        mask = 0xFFFF if self.ch is None else sum(1 << c for c in self.ch)
        st["cm_stuck"] = st.get("cm_stuck", 0) | mask


# ---- sample stream -------------------------------------------------------------------------------------
class SampleDrop(_OneShot):
    """n samples lost on the way to the correlator at t (behind the sample hub: the clk96 CDC FIFO or the
    correlator's input): every channel's code and carrier jump by n samples, and g falls n behind the
    hub count the PPS core counts (host_pps_hub_skip).  flag: the correlator's STATUS.SAMPLE_DROP is set
    (GH_SAMPLE_DROP); cdc: the clk96 CDC drop counter counts them (GH_SOC_STREAM)."""
    kind = "sample_drop"

    def __init__(self, at: float, n: int = 1, flag: bool = True, cdc: bool = False, **kw):
        super().__init__(at, **kw)
        self.n, self.flag, self.cdc = n, flag, cdc
        self.pending = 0

    def every_ms(self, h) -> None:
        if not self.done and self.on:
            self.done = True
            self.pending = self.n

    def extra_samples(self, h) -> int:
        return self.pending

    def samples(self, h, nib, n):
        if self.pending:
            d, self.pending = self.pending, 0
            nib = nib[d:]
            h.L.host_pps_hub_skip(d)
            if self.flag:
                h.L.host_corr_sample_drop()
            if self.cdc:
                h.L.host_stream_fault_add(1, d)
            self.count += 1
            self.note(h, f"{d} samples dropped")
        return nib


class _SampleMod(Fault):
    """Post-processing of the generated nibbles while active (the ADC / the stream path)."""

    def samples(self, h, nib, n):
        return self.modify(h, nib) if self.on else nib


class NoiseBurst(_SampleMod):
    """Random 2-bit samples (an impulse / broadband jammer that captures the ADC)."""
    kind = "noise_burst"

    def modify(self, h, nib):
        self.count += 1
        return self.rng.integers(0, 16, nib.size, dtype=np.uint8)


class FrontEndConfigLost(_SampleMod):
    """The MAX2769B reset in a glitch (seen on hardware): its clock keeps running, but the samples hold no satellite
    until the firmware sends the configuration again (host_spi_writes moves)."""
    kind = "fe_config_lost"

    def active(self, h) -> bool:
        if not super().active(h):
            return False
        if not hasattr(self, "writes"):
            self.writes = h.L.host_spi_writes()
        return h.L.host_spi_writes() == self.writes

    def modify(self, h, nib):
        self.count += 1
        return self.rng.integers(0, 16, nib.size, dtype=np.uint8)


class FrontEndTones(_SampleMod):
    """A bad power-up of the RF chip, seen once on the first board: CLKOUT runs, but the front end puts out CW tones
    and no satellite (on the board 7 channels "tracked" at 50 - 100 dB-Hz on k -4, +4, +1, -1, -6 and no string passed
    for 18 h; the firmware sent the configuration 41 times without effect, a power cycle cleared it).  Here the state lasts until the
    firmware cycles the MAX2769B's CHIPEN (host_spi_cycles moves); sending the configuration (host_spi_writes) does
    not end it.  The samples: unit-variance noise plus a CW of amplitude `level` at each k's carrier (baseband
    k * 562.5 kHz, as CwTone), re-quantised."""
    kind = "fe_tones_chipen"
    KS = (-4, 4, 1, -1, -6)

    def __init__(self, t0, t1=None, ks=KS, level: float = 0.7, **kw):
        super().__init__(t0, t1, **kw)
        self.ks, self.level = tuple(ks), level

    def active(self, h) -> bool:
        if not super().active(h):
            return False
        if not hasattr(self, "cycles"):
            self.cycles = h.L.host_spi_cycles()
        return h.L.host_spi_cycles() == self.cycles

    def modify(self, h, nib):
        self.count += 1
        t = (h.S + np.arange(nib.size)) / FS
        i = self.rng.standard_normal(nib.size)
        q = self.rng.standard_normal(nib.size)
        for k in self.ks:
            ph = 2.0 * math.pi * k * 562.5e3 * t
            i += self.level * np.cos(ph)
            q += self.level * np.sin(ph)
        u8 = np.uint8
        return (((i < 0).astype(u8) << BIT_I1) | ((np.abs(i) > 1.0).astype(u8) << BIT_I0) |
                ((q < 0).astype(u8) << BIT_Q1) | ((np.abs(q) > 1.0).astype(u8) << BIT_Q0))


class CwTone(_SampleMod):
    """An in-band CW tone at baseband frequency f_hz, amplitude `level` in units of the quantiser
    threshold (~1 noise sigma), added to the reconstruction levels and re-quantised (an approximate
    model: the 2-bit stream is all that exists after the ADC)."""
    kind = "cw_tone"

    def __init__(self, t0, t1, f_hz: float, level: float = 3.0, **kw):
        super().__init__(t0, t1, **kw)
        self.f, self.level = f_hz, level

    def modify(self, h, nib):
        self.count += 1
        n0 = h.S
        ph = 2.0 * math.pi * self.f * (n0 + np.arange(nib.size)) / FS
        i = np.where(nib & (1 << BIT_I0), 1.5, 0.5) * np.where(nib & (1 << BIT_I1), -1.0, 1.0) + self.level * np.cos(ph)
        q = np.where(nib & (1 << BIT_Q0), 1.5, 0.5) * np.where(nib & (1 << BIT_Q1), -1.0, 1.0) + self.level * np.sin(ph)
        u8 = np.uint8
        return (((i < 0).astype(u8) << BIT_I1) | ((np.abs(i) > 1.0).astype(u8) << BIT_I0) |
                ((q < 0).astype(u8) << BIT_Q1) | ((np.abs(q) > 1.0).astype(u8) << BIT_Q0))


class StuckBit(_SampleMod):
    """One ADC output bit stuck at `value` (bit: 'I1' 'I0' 'Q1' 'Q0')."""

    def __init__(self, t0, t1, bit: str = "I0", value: int = 0, **kw):
        super().__init__(t0, t1, **kw)
        self.mask = 1 << {"I1": BIT_I1, "I0": BIT_I0, "Q1": BIT_Q1, "Q0": BIT_Q0}[bit]
        self.value = value
        self.kind = f"stuck_{bit}_{value}"

    def modify(self, h, nib):
        self.count += 1
        return (nib | np.uint8(self.mask)) if self.value else (nib & np.uint8(0xF ^ self.mask))


class IqSwap(_SampleMod):
    """I and Q exchanged (a pin swap): the spectrum mirrored about 0 Hz and rotated."""
    kind = "iq_swap"

    def modify(self, h, nib):
        self.count += 1
        return (((nib & 0x3) << 2) | ((nib >> 2) & 0x3)).astype(np.uint8)


class QInvert(_SampleMod):
    """The Q sign inverted (the complex conjugate: k -> -k, Doppler mirrored: what the
    live stream would be without sample_hub.v LIVE_Q_INVERT)."""
    kind = "q_invert"

    def modify(self, h, nib):
        self.count += 1
        return (nib ^ (1 << BIT_Q1)).astype(np.uint8)


# ---- SoC -------------------------------------------------------------------------------------------------
class BusDead(Fault):
    """clk96 stops: the correlator bridge answers every access with 0xDEADC10C at once (one timeout
    counted per outage: corr_timeouts, GH_SOC_STREAM); the correlator itself keeps running (harness
    clocking) -- in the live build use RfClockLoss, which also stops the samples."""
    kind = "bus_dead"

    def hal(self, h, st) -> None:
        st["bus_dead"] = 1


class StreamFaultCount(_OneShot):
    """The SoC stream fault counters count (0 bridge timeouts, 1 clk96 CDC drops, 2 live-ADC drops)."""
    kind = "stream_count"

    def __init__(self, at: float, which: int = 2, n: int = 1, **kw):
        super().__init__(at, **kw)
        self.which, self.n = which, n

    def fire(self, h) -> bool:
        h.L.host_stream_fault_add(self.which, self.n)
        return True


class CaptureStuck(Fault):
    """A capture requested while active never completes (the stream feeding the capture engine stalled,
    or a bad base: nothing started, glonass.py capture_status).  error: the status ERROR bit is set."""
    kind = "capture_stuck"

    def __init__(self, t0, t1, error: bool = False, **kw):
        super().__init__(t0, t1, **kw)
        self.error = error
        if error:
            self.kind = "capture_error"

    def capture(self, h, start, packed):
        self.count += 1
        h.cap_start = h.S  # nothing stored: the request stays open, no buffer kept for it
        return None

    def hal(self, h, st) -> None:
        if self.error:
            st["cap_error"] = 1


class CaptureLost(Fault):
    """The next n capture requests from t0 on vanish (a lost start pulse): the engine idles -- neither
    busy nor done -- until the firmware starts a new capture."""
    kind = "capture_lost"

    def __init__(self, t0: float, n: int = 1, **kw):
        super().__init__(t0, None, **kw)
        self.n = n

    def every_ms(self, h) -> None:
        c = ctypes.c_uint32()
        if self.on and self.count < self.n and h.L.host_capture_poll(ctypes.byref(c)):
            h.L.host_capture_drop()
            h.cap_start = None
            self.count += 1
            self.note(h, "request dropped")


class CaptureShift(Fault):
    """A capture reports a start sample `shift` samples off the one it stored from."""
    kind = "capture_shift"

    def __init__(self, t0, t1, shift: int = 1000, **kw):
        super().__init__(t0, t1, **kw)
        self.shift = shift

    def capture(self, h, start, packed):
        self.count += 1
        return start + self.shift, packed


class PpsArmDelay(Fault):
    """While active, a PPS arm reaches the core `delay_ms` after the firmware wrote it (a stalled bus):
    an edge armed closer than that is LATE (no pulse) and the firmware must arm the next second."""
    kind = "pps_arm_late"

    def __init__(self, t0, t1, delay_ms: float = 30.0, **kw):
        super().__init__(t0, t1, **kw)
        self.delay = int(round(delay_ms * MS))

    def enter(self, h) -> None:
        h.L.host_pps_arm_delay(self.delay)
        self.note(h, f"arm delay {self.delay} samples")

    def leave(self, h) -> None:
        h.L.host_pps_arm_delay(0)


# ---- time ------------------------------------------------------------------------------------------------
class TickMiss(Fault):
    """No 1 kHz tick interrupt while active (interrupts masked, a stuck timer).  catch_up: the missed
    ticks are delivered all at once when the fault ends (a long masked section) instead of lost."""
    kind = "tick_miss"

    def __init__(self, t0, t1, catch_up: bool = False, **kw):
        super().__init__(t0, t1, **kw)
        self.catch_up = catch_up
        self.missed = 0
        if catch_up:
            self.kind = "tick_late"

    def ticks(self, h, n: int) -> int:
        if self.on:
            self.missed += n
            self.count += n
            return 0
        if self.missed and self.catch_up:
            n, self.missed = n + self.missed, 0
        return n


class CpuStall(Fault):
    """The main loop does not run while active (a long blocking step); the interrupts do."""
    kind = "cpu_stall"

    def on_poll(self, h) -> bool:
        if self.on:
            self.count += 1
            return False
        return True


class CpuSlow(Fault):
    """Realistic time: every declared main-loop cost is `factor` times longer (a slower CPU / flash)."""
    kind = "cpu_slow"

    def __init__(self, t0, t1, factor: float = 2.0, **kw):
        super().__init__(t0, t1, **kw)
        self.factor = factor

    def cost(self, h, us: int) -> int:
        return int(us * self.factor) if self.on else us


class SampleClockSkew(_OneShot):
    """The sample clock runs `ppm` off against the sys clock (fast-CPU mode; set once)."""
    kind = "sample_clock"

    def __init__(self, ppm: float, at: float = 0.0, **kw):
        super().__init__(at, clock="tick", **kw)
        self.ppm = ppm

    def fire(self, h) -> bool:
        h.set_sample_clock_ppm(self.ppm)
        return True


# ---- front end (harness: the scenario player's VFE writes) ----------------------------------------------
def _vfe_ch(typ: int, w: list) -> int:
    return (w[1] & 0xF) if typ == EV_RECORD else ((w[0] >> 24) & 0xF)


class VfeLoss(Fault):
    """A VFE record (typ 'record') or symbol word ('sym') write is lost on the bus."""

    def __init__(self, t0, t1, typ: str = "record", p: float = 1.0, n: int | None = None, **kw):
        super().__init__(t0, t1, **kw)
        self.typ = EV_RECORD if typ == "record" else EV_SYM
        self.p, self.n = p, n
        self.kind = f"vfe_{typ}_loss"

    def vfe_event(self, h, typ, w, at) -> bool:
        if typ == self.typ and self.match(_vfe_ch(typ, w)) and (self.n is None or self.count < self.n) and \
                self.rng.random() < self.p:
            self.count += 1
            self.note(h, f"ch{_vfe_ch(typ, w)} dropped")
            return False
        return True


class VfeDelay(Fault):
    """VFE writes reach the generator `delay_ms` late (the generator applies a late record at the next
    opportunity and sets STATUS.LATE; the harness reports it)."""

    def __init__(self, t0, t1, typ: str = "record", delay_ms: int = 150, n: int | None = None, **kw):
        super().__init__(t0, t1, **kw)
        self.typ = EV_RECORD if typ == "record" else EV_SYM
        self.delay, self.n = delay_ms, n
        self.kind = f"vfe_{typ}_late"
        self.queue: list = []

    def vfe_event(self, h, typ, w, at) -> bool:
        if (self.on and typ == self.typ and self.match(_vfe_ch(typ, w)) and (self.n is None or self.count < self.n)) \
                or (self.queue and typ == self.typ):
            self.count += 1
            self.queue.append((h.ms + self.delay, typ, list(w), at))
            return False
        return True

    def every_ms(self, h) -> None:
        while self.queue and self.queue[0][0] <= h.ms:
            _due, typ, w, at = self.queue.pop(0)
            h.apply_vfe_event(typ, w, at)


# ---- UART --------------------------------------------------------------------------------------------------
class UartRxCorrupt(Fault):
    """Bytes from the host corrupted on the line: each byte replaced by a random one with probability
    p, or (bitflip=True) one random bit of it flipped."""
    kind = "uart_rx_corrupt"

    def __init__(self, t0, t1, p: float = 0.05, bitflip: bool = False, **kw):
        super().__init__(t0, t1, **kw)
        self.p, self.bitflip = p, bitflip

    def uart_rx(self, h, data: bytes) -> bytes:
        if not self.on or not data:
            return data
        b = bytearray(data)
        hit = self.rng.random(len(b)) < self.p
        for i in np.flatnonzero(hit):
            b[i] = (b[i] ^ (1 << int(self.rng.integers(0, 8)))) if self.bitflip else int(self.rng.integers(0, 256))
        self.count += int(hit.sum())
        return bytes(b)


class UartRxGarbage(_OneShot):
    """n random bytes from the host at t (line noise / a wrong-baud host), sync bytes included."""
    kind = "uart_rx_garbage"

    def __init__(self, at: float, n: int = 300, **kw):
        super().__init__(at, **kw)
        self.n = n

    def fire(self, h) -> bool:
        junk = self.rng.integers(0, 256, self.n, dtype=np.uint8).tobytes()
        junk = junk[:self.n // 2] + b"\xa5\x5a\x03\x40" + junk[self.n // 2:]  # a sync + header cut short
        h.send(junk)
        return True


class UartRxHeld(Fault):
    """The UART RX interrupt is held off: bytes beyond the hardware FIFO (`fifo` deep) are lost.  When
    the fault ends the interrupt drains what the FIFO kept."""
    kind = "uart_rx_overflow"

    def __init__(self, t0, t1, fifo: int = 16, **kw):
        super().__init__(t0, t1, **kw)
        self.fifo = fifo

    def uart_rx_held(self, h) -> bool:
        return self.on

    def enter(self, h) -> None:
        h.L.host_uart_rx_depth(self.fifo)

    def leave(self, h) -> None:
        if h.L.host_irq_enabled() & 4:
            h.L.gnss_isr_uart()
        h.L.host_uart_rx_depth(0)


class UartTxLine(Fault):
    """The UART TX line at a real baud (8N1): the 64-byte FIFO drains baud / 10 bytes per second, so the
    firmware's TX ring backs up behind it (the harness default is an infinitely fast line)."""
    kind = "uart_tx_line"

    def __init__(self, t0=0.0, t1=None, baud: int = 115200, **kw):
        super().__init__(t0, t1, **kw)
        self.per_ms = baud / 10.0 / 1000.0
        self.acc = 0.0

    def hal(self, h, st) -> None:
        st["tx_limit"] = 1

    def every_ms(self, h) -> None:
        if self.on:
            self.acc += self.per_ms
            n = int(self.acc)
            self.acc -= n
            h.L.host_uart_tx_line(n)


class UartTxCorrupt(Fault):
    """Bytes to the host corrupted on the line: each bit flipped with probability `ber`."""
    kind = "uart_tx_corrupt"

    def __init__(self, t0, t1, ber: float = 1e-4, **kw):
        super().__init__(t0, t1, **kw)
        self.ber = ber

    def uart_tx(self, h, data: bytes) -> bytes:
        if not self.on or not data:
            return data
        bits = np.unpackbits(np.frombuffer(data, dtype=np.uint8))
        hit = self.rng.random(bits.size) < self.ber
        if not hit.any():
            return data
        self.count += int(hit.sum())
        return np.packbits(bits ^ hit.astype(np.uint8)).tobytes()


# ---- RF clocks (live build) -----------------------------------------------------------------------------
class RfClockLoss(Fault):
    """Live build: the MAX2769B CLKOUT absent (RF board unpowered / unplugged): no PLL96 lock, no clk96,
    no ADC samples, every correlator access answers 0xDEADC10C (HostHarness.set_rf_clock)."""
    kind = "clkout_loss"

    def enter(self, h) -> None:
        h.set_rf_clock(False)

    def leave(self, h) -> None:
        h.set_rf_clock(True)


# ---- firmware state (clock-wrap regression tests) ----------------------------------------------------------
class ClockAge(_OneShot):
    """The receiver clock's anchor moved `samples` back on the same time line (as if set that long
    ago): with samples near 2^31 the next epochs cross the 32-bit wrap of n - n0 unless the clock is
    rebased every epoch (fix.c pvt_rx_time_rebase)."""
    kind = "clock_age"

    def __init__(self, at: float, samples: int = (1 << 31) - int(1.5 * FS), **kw):
        super().__init__(at, **kw)
        self.samples = samples

    def fire(self, h) -> bool:
        return bool(h.L.host_clock_age(self.samples))


class ClockJump(_OneShot):
    """The receiver clock jumps by `s` seconds (the 32-bit sample counter's wrap: -223.696 s)."""
    kind = "clock_jump"

    def __init__(self, at: float, s: float = -223.696, **kw):
        super().__init__(at, **kw)
        self.s = s

    def fire(self, h) -> bool:
        return bool(h.L.host_clock_jump(self.s))


class TimeShift(_OneShot):
    """Every anchored channel's transmit times off by `s` seconds at once (host_time_shift): a common-mode
    time error -- each solution keeps its position and takes the error into its clock, so RAIM and the
    plausibility gate pass it; only the clock filter's gate (timing.c) can refuse it."""
    kind = "time_shift"

    def __init__(self, at: float, s: float = 3e-6, **kw):
        super().__init__(at, **kw)
        self.s = s

    def fire(self, h) -> bool:
        return h.L.host_time_shift(self.s) > 0


class AnchorShift(_OneShot):
    """Channel `ch`'s anchor (and so every transmit time it gives) off by `s` seconds."""
    kind = "anchor_shift"

    def __init__(self, at: float, ch: int = 0, s: float = 210.0, **kw):
        super().__init__(at, ch=ch, **kw)
        self.s = s

    def fire(self, h) -> bool:
        return all(h.L.host_anchor_shift(c, self.s) for c in self.ch)


# ================================================================================================
# the plan
# ================================================================================================
_HOOKS = ("record", "record_irq", "command", "vfe_event", "capture", "cost", "uart_rx", "uart_rx_held",
          "uart_tx", "on_poll", "ticks", "extra_samples", "samples", "enter", "leave", "every_ms", "hal")
_HAL_ZERO = {"cm_stuck": 0, "bus_dead": 0, "cap_error": 0, "tx_limit": 0}


class FaultPlan:
    """The ``faults=`` object of HostHarness: dispatches every seam to the faults that handle it."""

    def __init__(self, faults: Iterable[Fault]):
        self.faults = list(faults)
        self.log: list[tuple] = []
        self.hal_state = dict(_HAL_ZERO)
        self.by_hook = {name: [f for f in self.faults if getattr(type(f), name, None) is not getattr(Fault, name, None)]
                        for name in _HOOKS}
        for f in self.faults:
            f.plan = self

    def summary(self) -> list[dict]:
        return [{"fault": repr(f), "kind": f.kind, "count": f.count} for f in self.faults]

    # -- per millisecond --------------------------------------------------------------------------
    def boot(self, h) -> None:
        """Before gnss_init: the machine state of the faults active at time 0 (no one-shot actions)."""
        self._transitions(h)

    def on_ms(self, h) -> int:
        self._transitions(h)
        for f in self.by_hook["every_ms"]:
            f.every_ms(h)
        n = 1
        for f in self.by_hook["ticks"]:
            n = f.ticks(h, n)
        return n

    def _transitions(self, h) -> None:
        for f in self.faults:
            was, f.on = f.on, f.active(h)
            if f.on and not was:
                f.note(h, "start")
                f.enter(h)
            elif was and not f.on:
                f.note(h, "end")
                f.leave(h)
        st = dict(_HAL_ZERO)
        for f in self.by_hook["hal"]:
            if f.on:
                f.hal(h, st)
        if st != self.hal_state:
            L = h.L
            if st["cm_stuck"] != self.hal_state["cm_stuck"]:
                L.host_fault_commit_stuck(st["cm_stuck"])
            if st["bus_dead"] != self.hal_state["bus_dead"]:
                L.host_fault_bus_dead(st["bus_dead"])
            if st["cap_error"] != self.hal_state["cap_error"]:
                L.host_fault_capture_error(st["cap_error"])
            if st["tx_limit"] != self.hal_state["tx_limit"]:
                L.host_uart_tx_limit(st["tx_limit"])
            self.hal_state = st

    def on_poll(self, h) -> bool:
        ok = True
        for f in self.by_hook["on_poll"]:
            ok = f.on_poll(h) and ok
        return ok

    # -- samples ---------------------------------------------------------------------------------------
    def extra_samples(self, h) -> int:
        return sum(f.extra_samples(h) for f in self.by_hook["extra_samples"])

    def samples(self, h, nib, n):
        for f in self.by_hook["samples"]:
            nib = f.samples(h, nib, n)
        return nib[:n]

    # -- correlator ------------------------------------------------------------------------------------
    def record(self, h, c, words):
        out, changed = [words], False
        for f in self.by_hook["record"]:
            if f.on or getattr(f, "held", None):
                nxt = []
                for w in out:
                    got = f.record(h, c, w)
                    if got is None:
                        nxt.append(w)
                    else:
                        nxt.extend(got)
                        changed = True
                out = nxt
        return out if changed else None

    def record_irq(self, h, c) -> bool:
        return all(f.record_irq(h, c) for f in self.by_hook["record_irq"] if f.on)

    def command(self, h, op, c, w) -> bool:
        for f in self.by_hook["command"]:
            if (f.on or getattr(f, "queue", None)) and not f.command(h, op, c, w):
                return False
        return True

    def vfe_event(self, h, typ, w, at) -> bool:
        for f in self.by_hook["vfe_event"]:
            if (f.on or getattr(f, "queue", None)) and not f.vfe_event(h, typ, w, at):
                return False
        return True

    def capture(self, h, start, packed):
        for f in self.by_hook["capture"]:
            if f.on:
                got = f.capture(h, start, packed)
                if got is None:
                    return None
                start, packed = got
        return start, packed

    def cost(self, h, us: int) -> int:
        for f in self.by_hook["cost"]:
            us = f.cost(h, us)
        return us

    # -- UART --------------------------------------------------------------------------------------------
    def uart_rx(self, h, data: bytes) -> bytes:
        for f in self.by_hook["uart_rx"]:
            data = f.uart_rx(h, data)
        return data

    def uart_rx_held(self, h) -> bool:
        return any(f.uart_rx_held(h) for f in self.by_hook["uart_rx_held"])

    def uart_tx(self, h, data: bytes) -> bytes:
        for f in self.by_hook["uart_tx"]:
            data = f.uart_tx(h, data)
        return data


# ================================================================================================
# scenario faults (mutate a freshly built Scenario before scenario_to_bytes)
# ================================================================================================
def _sym_time_index(scn, ch: int, t: float) -> int:
    """Index into scn.symbols[ch] of the symbol the generator plays at stream second t."""
    tr = scn.truths[ch]
    s = (tr.code_chips(t) / (10 * 511.0))
    return int(math.floor(s)) - scn.schedule.first_symbol_index[ch]


def _sym_span(scn, ch: int) -> range:
    first = scn.schedule.first_symbol_index[ch]
    return range(first, first + scn.symbols[ch].size)


def _regenerate_symbols(scn, ch: int) -> None:
    sat = scn.satellites[ch]
    scn.symbols[ch] = np.array([sat.symbol(i) for i in _sym_span(scn, ch)], dtype=np.uint8)


def _frame_keys(scn, ch: int) -> list[float]:
    """The frame start times (tk, satellite seconds of day, as Scenario._symbol_bit keys them) of the
    frames channel ch's symbols come from."""
    keys = []
    for i in _sym_span(scn, ch)[::100]:
        tk = ((scn.t_ref_cs + i) % 8_640_000 // 3000 * 3000) / 100.0
        if tk not in keys:
            keys.append(tk)
    last = _sym_span(scn, ch)[-1]
    tk = ((scn.t_ref_cs + last) % 8_640_000 // 3000 * 3000) / 100.0
    if tk not in keys:
        keys.append(tk)
    return keys


def _stream_time_of_tk(scn, tk: float) -> float:
    """Approximate stream second at which a frame starting at satellite time tk is received."""
    d = (tk - scn.spec.t0_s + 43200.0) % 86400.0 - 43200.0
    return d + 0.07


def _reencode(scn, ch: int, fn, t0: float | None = None, t1: float | None = None) -> int:
    """Replace the frame words of channel ch's satellite for the frames received in [t0, t1) by
    fn(sat, tk, words) and regenerate its symbols.  Returns the frames changed."""
    sat = scn.satellites[ch]
    n = 0
    for tk in _frame_keys(scn, ch):
        ts = _stream_time_of_tk(scn, tk)
        if (t0 is not None and ts + 30.0 <= t0) or (t1 is not None and ts >= t1):
            continue
        words = list(scn._frame_words(sat, tk))
        scn._frames[(sat.slot, tk)] = fn(sat, tk, words)
        n += 1
    _regenerate_symbols(scn, ch)
    return n


def sat_dropout(scn, ch: int, t0: float, t1: float | None, fade_db: float | None = None):
    """Satellite `ch` blocked (fade_db None: amplitude 0) or faded by fade_db dB from t0 to t1, through
    the amplitude group (M_AMP) of its own 10 Hz generator records -- no new record, so the record
    spacing (frontend_sim REC_MIN_GAP) is kept.  The change lands at the first record at or after t0
    (<= 100 ms later)."""
    sat = scn.satellites[ch]
    fs = scn.spec.fs
    a_on = sat.amplitude
    a_low = 0 if fade_db is None else int(round(a_on * 10.0 ** (-fade_db / 20.0)))
    restored = False
    for r in scn.schedule.records:
        if r.ch != ch or r.apply_at < t0 * fs:
            continue
        if t1 is None or r.apply_at < t1 * fs:
            r.mask |= fsim.M_AMP
            r.A, r.en = a_low, int(a_low > 0)
        elif not restored:
            r.mask |= fsim.M_AMP
            r.A, r.en = a_on, 1
            restored = True
    return scn


def nav_symbol_errors(scn, ch: int, t0: float, t1: float, p: float = 0.02, seed: int = 1):
    """Navigation symbols of satellite `ch` flipped with probability p from t0 to t1 (p = 0.5:
    erasure -- the strings fail their parity)."""
    rng = np.random.default_rng(seed)
    bits = scn.symbols[ch]
    i0, i1 = max(0, _sym_time_index(scn, ch, t0)), min(bits.size, _sym_time_index(scn, ch, t1))
    if i1 > i0:
        flip = rng.random(i1 - i0) < p
        bits[i0:i1] ^= flip.astype(np.uint8)
    return scn


def wrong_tk(scn, ch: int, dt_s: float, t0: float | None = None, t1: float | None = None):
    """Satellite `ch` broadcasts tk + dt_s (a multiple of 30 s) in string 1 of the frames received in
    [t0, t1); the rest of the frame is unchanged."""
    def fn(sat, tk, words):
        words[0] = nm.ephemeris_to_strings(sat.eph, tk_s=(tk + dt_s) % 86400.0, tau_c_s=scn.spec.tau_c_s)[0]
        return words

    _reencode(scn, ch, fn, t0, t1)
    return scn


def broadcast_ephemeris(scn, ch: int, t0: float | None = None, t1: float | None = None, **changes):
    """Satellite `ch` broadcasts an ephemeris with `changes` (Ephemeris fields, e.g. health=4 for the
    B_n malfunction bit, ln=1, pos_m=(...)) in the frames received in [t0, t1); its signal still follows
    the true orbit."""
    def fn(sat, tk, words):
        bad = sat.eph.with_(**changes)
        return nm.encode_frame(nm.frame_in_superframe(tk), bad, None, tk_s=tk, tau_c_s=scn.spec.tau_c_s)

    _reencode(scn, ch, fn, t0, t1)
    return scn


def ephemeris_offset(scn, ch: int, d_m: tuple[float, float, float], **kw):
    """broadcast_ephemeris with the position at tb moved by d_m (metres, PZ-90 x/y/z)."""
    p = scn.satellites[ch].eph.pos_m
    return broadcast_ephemeris(scn, ch, pos_m=tuple(p[i] + d_m[i] for i in range(3)), **kw)


def _reschedule(scn, ch: int, truth) -> None:
    """Replace channel `ch`'s generator records by a schedule of `truth` (same 10 Hz grid)."""
    spec = scn.spec
    res = fsim.schedule([truth], 0.0, spec.duration_s + 0.3, update_hz=spec.update_hz, fs=spec.fs)
    recs = [r for r in scn.schedule.records if r.ch != ch] + res.records
    recs.sort(key=lambda r: r.apply_at)
    scn.schedule.records[:] = recs
    scn.schedule.intervals[ch] = res.intervals[truth.ch]
    if truth.ch < len(scn.truths):
        scn.truths[truth.ch] = truth
    else:
        scn.truths.append(truth)
    scn.schedule.first_symbol_index[truth.ch] = res.first_symbol_index[truth.ch]


def _truth_with_range(scn, ch: int, range_m):
    sat = scn.satellites[ch]
    r = scn.spec.receiver
    code_offset = CODE_RATE_HZ * (scn.spec.t0_s - scn.t_ref_cs / 100.0)
    return fsim.satellite_truth(ch, sat.k, sat.amplitude, range_m, clock_ppm=r.clock_ppm or None,
                                code_offset_chips=code_offset, symbol=sat.symbol)


def pseudorange_bias(scn, ch: int, bias_m: float = 0.0, t0: float = 0.0, ramp_mps: float = 0.0):
    """Satellite `ch`'s signal delayed by bias_m + ramp_mps (t - t0) metres from t0 on (code and
    carrier alike: a satellite clock fault).  The receiver's truth position is unchanged."""
    sat = scn.satellites[ch]
    base = sat.range_m

    def rng(tau, base=base):
        d = tau - t0
        return base(tau) + (bias_m + ramp_mps * d if d >= 0.0 else 0.0)

    first = scn.schedule.first_symbol_index[ch]
    _reschedule(scn, ch, _truth_with_range(scn, ch, rng))
    if scn.schedule.first_symbol_index[ch] != first:
        raise ValueError("bias at t=0 moved the first symbol; start the bias later")
    return scn


def mirror_image(scn, ch: int, atten_db: float = 10.0):
    """The zero-IF image of satellite `ch` (its complex conjugate: channel -k, mirrored Doppler, same
    code and data) on a new generator channel, atten_db weaker (I/Q imbalance)."""
    sat = scn.satellites[ch]
    if -sat.k in {s.k for s in scn.satellites}:
        raise ValueError(f"channel {-sat.k} is taken: no room for the image of k={sat.k}")
    n = len(scn.satellites)
    tr = scn.truths[ch]
    amp = int(round(sat.amplitude * 10.0 ** (-atten_db / 20.0)))
    image = fsim.ChannelTruth(ch=n, code_chips=tr.code_chips, carrier_cycles=lambda t, f=tr.carrier_cycles: -f(t),
                              amplitude=amp, symbol=tr.symbol)
    scn.satellites.append(dataclasses.replace(sat, ch=n, k=-sat.k, amplitude=amp))
    scn.symbols[n] = scn.symbols[ch].copy()
    _reschedule(scn, n, image)
    return scn


def with_almanac(scn, k_by_slot: dict[int, int] | None = None):
    """Almanac strings 6-15 of every frame carry real frequency numbers H_n (k_by_slot, default: every
    scenario satellite's own k) instead of the scenario's zero-filled almanac (H_n = 0 -> k = 0)."""
    if k_by_slot is None:
        k_by_slot = {}
        for s in scn.satellites:  # the real satellite comes before its mirror image (mirror_image)
            k_by_slot.setdefault(s.slot, s.k)
    alm = {slot: nm.AlmanacEntry(slot=slot, channel=k, healthy=True, m_type=1, tau_a_s=0.0, lambda_sc=0.1,
                                 t_lambda_s=1000.0, delta_i_sc=0.01, delta_t_s=-100.0, delta_t_dot=0.0,
                                 eps=0.001, omega_sc=0.2)
           for slot, k in k_by_slot.items()}

    def fn(sat, tk, words):
        return nm.encode_frame(nm.frame_in_superframe(tk), sat.eph, alm, tk_s=tk, tau_c_s=scn.spec.tau_c_s)

    seen = set()
    for ch, sat in enumerate(scn.satellites):
        if sat.slot in seen:  # a mirror image: same slot, same frames
            scn.symbols[ch] = scn.symbols[next(c for c, s in enumerate(scn.satellites) if s.slot == sat.slot)].copy()
            continue
        seen.add(sat.slot)
        _reencode(scn, ch, fn)
    return scn


def clock_step(scn, t_step: float, ppm_after: float):
    """The receiver TCXO's frequency steps from the scenario's clock_ppm to ppm_after at t_step (true
    seconds): every channel's code and carrier follow the coherent clock model of
    frontend_sim.satellite_truth with a piecewise rate, and the scenario's true_time / clock_bias /
    tau_of_sample follow too (for the invariants)."""
    from glonass.constants import C, L1_BASE_HZ, L1_CHANNEL_SPACING_HZ

    e0 = scn.spec.receiver.clock_ppm * 1e-6
    e1 = ppm_after * 1e-6
    d0, d1 = e0 / (1.0 + e0), e1 / (1.0 + e1)
    t_sw = t_step * (1.0 + e0)  # generator-clock time (t = n / fs) of the step

    def lag(t):  # D(t) = integral of d: tau = t - D(t)
        return d0 * t if t < t_sw else d0 * t_sw + d1 * (t - t_sw)

    code_offset = CODE_RATE_HZ * (scn.spec.t0_s - scn.t_ref_cs / 100.0)
    for ch, sat in enumerate(scn.satellites):
        f_rf = L1_BASE_HZ + sat.k * L1_CHANNEL_SPACING_HZ
        f_bb = sat.k * L1_CHANNEL_SPACING_HZ

        def carrier(t, f_rf=f_rf, f_bb=f_bb, r=sat.range_m):
            D = lag(t)
            return f_bb * t - f_rf * D - f_rf * r(t - D) / C

        def code(t, r=sat.range_m):
            tau = t - lag(t)
            return CODE_RATE_HZ * (tau - r(tau) / C) + code_offset

        tr = fsim.ChannelTruth(ch=ch, code_chips=code, carrier_cycles=carrier, amplitude=sat.amplitude,
                               symbol=sat.symbol)
        _reschedule(scn, ch, tr)
    fs = scn.spec.fs

    def tau_of_sample(n):
        t = np.asarray(n, dtype=np.float64) / fs
        return np.where(t < t_sw, t - d0 * t, t - d0 * t_sw - d1 * (t - t_sw))

    scn.tau_of_sample = tau_of_sample
    scn.true_time = lambda n: (scn.spec.t0_s + tau_of_sample(n)) % 86400.0
    scn.clock_bias = lambda n: scn.spec.receiver.clock_offset_s + np.asarray(n, dtype=np.float64) / fs - tau_of_sample(n)
    return scn


def shift_ephemerides(ephs, dt_s: float):
    """The broadcast ephemerides relabelled dt_s later (tb and its Moscow date; the PZ-90 states
    unchanged): the same sky at another time of day, e.g. across GLONASS midnight or the UTC day
    boundary.  tb keeps to the 15-minute grid when dt_s is a multiple of 900 s."""
    import datetime as _dt

    out = []
    for e in ephs:
        t = e.tb_s + dt_s
        days, tb = divmod(t, 86400.0)
        date = e.date + _dt.timedelta(days=int(days)) if e.date is not None else None
        out.append(e.with_(tb_s=tb, date=date, nt_day=None, n4=None, tk_s=None))
    return out


__all__ = [
    "Fault", "FaultPlan", "RecordLoss", "RecordDup", "RecordReorder", "RecordTorn", "RecordCorrupt", "RecordNoIrq",
    "ChannelBlank", "CommandLoss", "CommandDelay", "CommitStuck", "SampleDrop", "NoiseBurst", "CwTone", "StuckBit",
    "IqSwap", "QInvert", "BusDead", "StreamFaultCount", "CaptureStuck", "CaptureLost", "CaptureShift", "PpsArmDelay",
    "TickMiss",
    "CpuStall",
    "CpuSlow", "SampleClockSkew", "VfeLoss", "VfeDelay", "UartRxCorrupt", "UartRxGarbage", "UartRxHeld",
    "UartTxLine", "UartTxCorrupt", "RfClockLoss", "ClockAge", "ClockJump", "TimeShift", "AnchorShift",
    "sat_dropout", "nav_symbol_errors", "wrong_tk", "broadcast_ephemeris", "ephemeris_offset", "pseudorange_bias",
    "mirror_image", "with_almanac", "clock_step", "shift_ephemerides", "MS",
]
