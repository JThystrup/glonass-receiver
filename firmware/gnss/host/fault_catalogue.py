"""The fault catalogue: named fault cases (scenario + faults + expectations) and their runner.

    from fault_catalogue import CASES, run_case
    res = run_case(CASES["rec_loss"])      # -> dict: invariants (host/invariants.py) + metrics + fault log

Used by tests/test_fault_injection.py (each case asserts its expectations) and scripts/fault_matrix.py
(the resilience matrix).  Scenarios are the Wettzell scenario of tests/test_fw_gnss_host.py (real IGS
broadcast ephemerides, t0 = 76198.2 so the frame at 76200 gives the first fix at 10 s) with 6, 5 or 3
satellites, and time-shifted copies across GLONASS midnight and the UTC day boundary.  The default
machine is the fast-CPU harness build; a case may set HostHarness options (live build, per-record
interrupts, realistic time, firmware defines).

PPS cases (``pps_*``) run with the PPS core model (HostHarness pps=True) and are graded on the pps invariant
too (host/invariants.py): no edge while the clock filter is invalid, every edge within the bound of the true
UTC(SU) second.

Expectations are what the receiver must do under each fault.  A weakness found and not fixed (one that
needs a design change, not a minimal fix) is documented in the case's ``known`` field: the case is
expected to fail, the matrix reports it as KNOWN (and as KNOWN-FIXED, a failure, once it passes).
"""

from __future__ import annotations

import datetime as dt
import struct
import time
from dataclasses import dataclass, field
from functools import lru_cache
from pathlib import Path
from typing import Callable

import faults as F
import gnss_host as G
import invariants as I
import numpy as np

from glonass import scenario as sc
from glonass.rinex_nav import read_glonass_nav

REPO = Path(__file__).resolve().parents[3]
RINEX = REPO / "tests" / "data" / "glonass_brdc_2026263_1815_all.rnx"
DATE = dt.date(2026, 9, 20)
WTZR = sc.ReceiverSpec(49.1442, 12.8789, 666.0, clock_offset_s=0.37, clock_ppm=0.42)
FS = G.FS

# health bits (gnss.h GH_*)
GH = {"overrun": 1 << 0, "sample_drop": 1 << 1, "seq_gap": 1 << 2, "vfe_late": 1 << 3, "vfe_sym_ovf": 1 << 4,
      "vfe_underflow": 1 << 5, "strq_drop": 1 << 6, "uart_drop": 1 << 7, "commit_skip": 1 << 8,
      "rec_lead": 1 << 9, "soc_stream": 1 << 10, "late_load": 1 << 11}


def gh(*names: str) -> int:
    v = 0
    for n in names:
        v |= GH[n]
    return v


# ------------------------------------------------------------------------------------------------
# scenarios
# ------------------------------------------------------------------------------------------------
@lru_cache(maxsize=1)
def rinex():
    return read_glonass_nav(RINEX)


SCENARIOS = {
    # name: (t0, max_channels, seed, ephemeris shift s, Moscow date of the day at t0)
    "wtzr6": (76198.2, 6, 11, 0.0, DATE),
    "wtzr5": (76198.2, 5, 11, 0.0, DATE),
    "wtzr3": (76198.2, 3, 11, 0.0, DATE),
    # GLONASS midnight at 31.8 s (first fix at 10 s from the frame at 86370): the 21:15 / 21:45
    # ephemerides relabelled 23:45 / 00:15 (+9000 s); the 23:45 one is broadcast throughout
    "midnight": (86368.2, 6, 11, 9000.0, DATE),
    # the UTC day boundary (GLONASS 03:00) at 31.8 s: relabelled 02:45 / 03:15 of the next day (+19800 s)
    "utcday": (10768.2, 6, 11, 19800.0, DATE + dt.timedelta(days=1)),
}


def build_scenario(name: str, duration: float):
    t0, n_ch, seed, shift, date = SCENARIOS[name]
    hdr, ephs = rinex()
    if shift:
        ephs = F.shift_ephemerides(ephs, shift)
    return sc.build_scenario(sc.ScenarioSpec(receiver=WTZR, t0_s=t0, date=date, duration_s=duration, ephemerides=ephs,
                                             tau_c_s=hdr.tau_c_s, seed=seed, max_channels=n_ch))


# ------------------------------------------------------------------------------------------------
# cases
# ------------------------------------------------------------------------------------------------
@dataclass
class Case:
    """One fault class.  faults() / mutate(scn) build fresh fault objects / a mutated scenario for each
    run; actions(h) is an extra on_step hook (register writes at given times)."""

    name: str
    title: str
    faults: Callable[[], list] = list
    expect: I.Expect = field(default_factory=I.Expect)
    scenario: str = "wtzr6"
    duration: float = 20.0       # stream seconds (clock "tick": the firmware's tick seconds)
    mutate: Callable | None = None
    harness: dict = field(default_factory=dict)
    actions: Callable | None = None
    check: Callable | None = None  # check(res, h) -> list of failure messages (case-specific invariants)
    glsc: Callable | None = None   # glsc(bytes) -> bytes: the scenario file as written to the flash
    clock: str = "stream"
    note: str = ""
    known: str = ""                # a weakness found and not fixed: the case is expected to fail (why)


def _alt_hold(at: float, cm: int):
    """on_step: register 0x59 ALT_HOLD_CM written at stream second `at` (height aiding for 3 sats)."""
    state = {"done": False}

    def act(h):
        if not state["done"] and h.S / FS >= at:
            state["done"] = True
            h.send(G.frame(0x02, struct.pack("<BI", 0x59, cm & 0xFFFFFFFF)))
    return act


TRUE_CM = int(round(WTZR.height_m * 100.0))


def _nsat_after(t: float, n: int):
    """check: there are fixes after stream second t, and each uses n satellites."""
    def check(res, h):
        nsat = [(f["t"], f["nsat"]) for f in res["fix_rows"] if f["t"] is not None and f["t"] > t]
        bad = [x for x in nsat if x[1] != n]
        out = [f"fixes after {t} s with other than {n} satellites: {bad[:6]}"] if bad else []
        if not nsat:
            out.append(f"no fix after {t} s")
        return out
    return check


def _tracks(k: int):
    """check: in the last $PGLNS,C report the channel on FDMA k is TRACKING."""
    def check(res, h):
        last: dict[int, str] = {}
        for _off, ln in I.uart_split(bytes(h.tx))[0]:
            if ln.startswith("$PGLNS,C,"):
                f = ln.split("*")[0].split(",")
                for i, v in enumerate(f[3:]):
                    last[int(f[2]) + i] = v
        ok = any(len(v) > 2 and v[:2] == f"{k:+d}"[:2] and v[2] == "T" for v in last.values())
        return [] if ok else [f"k={k:+d} not tracking at the end: {last}"]
    return check


def _boot_flags(set_bits: int = 0, clear_bits: int = 0):
    """check: register 0x4F BOOT_FLAGS (read over the protocol after the run) has set_bits set and
    clear_bits clear."""
    def check(res, h):
        start = len(h.tx)
        h.send(G.frame(0x03, b"\x4f"))
        h.run_ms(20)
        _, frames = G.split_uart(bytes(h.tx[start:]))
        v = [struct.unpack_from("<I", p, 1)[0] for t, p in frames if t == 0x83 and p[0] == 0x4F]
        if not v:
            return ["no BOOT_FLAGS reply"]
        bad = (set_bits & ~v[0]) | (clear_bits & v[0])
        return [f"BOOT_FLAGS 0x{v[0]:X}: bits 0x{bad:X} wrong"] if bad else []
    return check


def _mode_after(mode: str, before: str):
    """check: the $PGLNS,S mode letter `mode` appears after `before` (e.g. a new search after tracking)."""
    def check(res, h):
        modes = [ln.split(",")[3][:1] for _o, ln in I.uart_split(bytes(h.tx))[0] if ln.startswith("$PGLNS,S,")]
        i = modes.index(before) if before in modes else None
        ok = i is not None and mode in modes[i:]
        return [] if ok else [f"no {mode} after {before}: {''.join(modes)}"]
    return check


def _fix_with_sats(n: int):
    """check: some fix used at least n satellites (GGA field 7)."""
    def check(res, h):
        most = max((f["nsat"] or 0 for f in res["fix_rows"]), default=0)
        return [] if most >= n else [f"at most {most} satellites in a fix, wanted {n}"]
    return check


def _fe_writes(n: int):
    """check: this many MAX2769B configuration frames sent in the run (8 = only the FPGA's own at start-up)."""
    def check(res, h):
        x = h.L.host_spi_writes()
        return [] if x == n else [f"{x} MAX2769B frames sent, wanted {n}"]
    return check


def _fe_cycles(n: int):
    """check: this many MAX2769B CHIPEN cycles requested by the firmware in the run (the CLKOUT watchdog's)."""
    def check(res, h):
        x = h.L.host_spi_cycles()
        return [] if x == n else [f"{x} CHIPEN cycles, wanted {n}"]
    return check


def _all(*checks):
    def check(res, h):
        return [m for c in checks for m in c(res, h)]
    return check


def _each_sat(scn, fn):
    for k in range(len(scn.satellites)):
        fn(scn, k)
    return scn


def _image_unused(k: int, after_s: float):
    """check: no observation on channel k ($PGLNS,O) is handed to the solver after tick second after_s."""
    def check(res, h):
        used = []
        for _off, ln in I.uart_split(bytes(h.tx))[0]:
            if ln.startswith("$PGLNS,O,"):
                f = ln.split("*")[0].split(",")
                if int(f[2]) > after_s * 1000.0 and int(f[4]) == k:
                    used.append(int(f[2]))
        return [f"channel {k} observed at {used[:4]} ms"] if used else []
    return check


def _garble_records(t0: float, p: float = 0.3, seed: int = 3):
    """glsc: the generator records applying from t0 on have their payload words (2-10: phase, code
    phase, amplitude, frequency and code-rate words) XORed with random bits (probability p per record):
    a scenario region the flash holds corrupted.  Words 0-1 (apply_at, channel / mask) stay, so the
    player's ordering holds and the damage reaches the generator."""
    def garble(glsc: bytes) -> bytes:
        b = bytearray(glsc)
        n_rec, rec_off = struct.unpack_from("<I", b, 44)[0], struct.unpack_from("<I", b, 52)[0]
        rng = np.random.default_rng(seed)
        for i in range(n_rec):
            o = rec_off + 44 * i
            if struct.unpack_from("<I", b, o)[0] >= t0 * FS and rng.random() < p:
                for w in range(2, 11):
                    v = struct.unpack_from("<I", b, o + 4 * w)[0] ^ int(rng.integers(0, 1 << 32))
                    struct.pack_into("<I", b, o + 4 * w, v)
        return bytes(b)
    return garble


def _code_losses(n_min: int = 1):
    """check: the tracker's code-lock test gave at least n_min channels up (rx.code_losses)."""
    def check(res, h):
        n = res["metrics"]["code_losses"]
        return [] if n >= n_min else [f"code-lock losses {n} < {n_min}"]
    return check


def _refused(n_min: int, after_s: float = 0.0):
    """check: at least n_min epochs after stream second after_s where the solver refused the fix as
    inconsistent ($PGLNS,Q status 5 = RESIDUALS) -- the integrity tests acted, it was not a fix lost
    some other way."""
    def check(res, h):
        ep = set()
        for _off, ln in I.uart_split(bytes(h.tx))[0]:
            if ln.startswith("$PGLNS,Q,"):
                f = ln.split("*")[0].split(",")
                if int(f[3]) == 5 and int(f[2]) > after_s * 1000.0:
                    ep.add(int(f[2]) // 1000)
        return [] if len(ep) >= n_min else [f"{len(ep)} RESIDUALS refusals after {after_s} s < {n_min}"]
    return check


def _reg_write(at: float, addr: int, value: int):
    """on_step: register `addr` written with `value` at stream second `at`."""
    state = {"done": False}

    def act(h):
        if not state["done"] and h.S / FS >= at:
            state["done"] = True
            h.send(G.frame(0x02, struct.pack("<BI", addr, value & 0xFFFFFFFF)))
    return act


def _pin_edges(res):
    return [r for r in I.pps_edges_graded(res["_h"], res["_scn"], res["_pps_offset"]) if r["out"]]


def _pps_continuous(t0: float, t1: float):
    """check: the pin made an edge in every second from t0 to t1 (no gap over 1.05 s, none missing at the
    ends)."""
    def check(res, h):
        ts = [r["t"] for r in _pin_edges(res) if t0 - 1.0 <= r["t"] <= t1 + 1.0]
        inside = [t for t in ts if t0 <= t <= t1]
        gaps = [round(b - a, 3) for a, b in zip(ts, ts[1:]) if b - a > 1.05]
        out = [f"PPS gaps {gaps}"] if gaps else []
        if not inside or inside[0] > t0 + 1.05 or inside[-1] < t1 - 1.05:
            out.append(f"PPS edges {inside[:3]}..{inside[-3:]} do not cover {t0}..{t1} s")
        return out
    return check


def _pps_counter(key: str, n_min: int):
    """check: the firmware's counter (timing_cfg_t: lates / rejects) reached n_min."""
    def check(res, h):
        v = int(h.timing_state()[key])
        return [] if v >= n_min else [f"{key} {v} < {n_min}"]
    return check


def _time_states(lines):
    """[(tx offset, $PGLNS,T state letter)] of the run."""
    return [(off, ln.split(",")[2][:1]) for off, ln in lines if ln.startswith("$PGLNS,T,")]


def _time_state_seen(letter: str):
    """check: some epoch's $PGLNS,T reports time state `letter` (e.g. H holdover, F stream fault)."""
    def check(res, h):
        st = "".join(x for _o, x in _time_states(I.uart_split(bytes(h.tx))[0]))
        return [] if letter in st else [f"time state {letter} never reported: {st}"]
    return check


def _zda_while_valid():
    """check: every epoch whose $PGLNS,T says the time is valid (V / H) began with a ZDA -- holdover epochs
    included (gpsd keeps numbering PPS edges from it)."""
    def check(res, h):
        missing, zda = 0, False
        for _off, ln in I.uart_split(bytes(h.tx))[0]:
            if ln[3:6] == "ZDA":
                zda = True
            elif ln.startswith("$PGLNS,T,"):
                if ln.split(",")[2][:1] in "VH" and not zda:
                    missing += 1
                zda = False
        return [f"{missing} valid epochs without a ZDA"] if missing else []
    return check


def _pps_stops(after: float, limit_ns: int):
    """check: the pin made edges after `after` (holdover) and then stopped before the end of the run, and
    every pin edge had a predicted uncertainty within limit_ns."""
    def check(res, h):
        pin = _pin_edges(res)
        out = []
        if not [r for r in pin if r["t"] > after]:
            out.append(f"no PPS edge after {after} s")
        if pin and pin[-1]["t"] > res["stream_s"] - 2.0:
            out.append(f"PPS still on at the end ({pin[-1]['t']} s)")
        over = [r for r in pin if r["unc_ns"] > limit_ns]
        if over:
            out.append(f"edges over the {limit_ns} ns limit: {over[:3]}")
        return out
    return check


def _no_fix_at(*ts: float, rejects: int = 1):
    """check: no fix at the given epochs, and the plausibility gate refused at least `rejects`."""
    def check(res, h):
        out = [f"fix at {t} s" for t in ts if t in res["fix_times"]]
        if res["metrics"]["rejects"] < rejects:
            out.append(f"rejects {res['metrics']['rejects']} < {rejects}")
        return out
    return check


def run_case(case: Case, log=print) -> dict:
    """Build the scenario, run the firmware with the case's faults, grade the invariants."""
    t_wall = time.perf_counter()
    scn = build_scenario(case.scenario, case.duration + 0.5)
    if case.mutate is not None:
        scn = case.mutate(scn) or scn
    glsc = sc.scenario_to_bytes(scn)
    if case.glsc is not None:
        glsc = case.glsc(glsc)
    plan = F.FaultPlan(case.faults())
    h = G.HostHarness(glsc, strict=False, faults=plan, **case.harness)
    obs = I.Observer(h, extra=case.actions)
    if case.clock == "tick":
        h.run_until(1e6, max_ms=int(case.duration * 1000) - h.ms, on_step=obs)
    else:
        h.run_until(case.duration, on_step=obs)
    res = I.evaluate(h, scn, obs, case.expect)
    res.update({"_h": h, "_scn": scn, "_pps_offset": case.expect.pps_offset_ns})  # (for the checks; not JSON)
    extra = case.check(res, h) if case.check is not None else []
    del res["_scn"], res["_pps_offset"]
    res["check"] = {"pass": not extra, "failures": extra}
    res["pass"] = res["pass"] and not extra
    res.update({"case": case.name, "title": case.title, "scenario": case.scenario, "note": case.note,
                "known": case.known, "faults": plan.summary(), "fault_log": plan.log[:40],
                "wall_s": round(time.perf_counter() - t_wall, 1), "errors": h.errors[:8]})
    pps = res.get("pps")
    pps_s = (f", PPS {pps['pin_edges']} edges mean/rms/max {pps['mean_ns']}/{pps['rms_ns']}/{pps['max_ns']} ns"
             if pps else "")
    log(f"{case.name}: {'PASS' if res['pass'] else 'FAIL'}  fixes {res['metrics']['fixes']} "
        f"max err {res['integrity']['max_err_m']} m, recovery {res['recovery']['after_s']} s, health "
        f"{res['health']['seen']}{pps_s}, wall {res['wall_s']} s")
    res["_h"] = h  # the harness, for a test's own extra checks (not JSON)
    return res


# ------------------------------------------------------------------------------------------------
# the catalogue
# ------------------------------------------------------------------------------------------------
def _cases() -> list[Case]:
    E = I.Expect
    c: list[Case] = []
    add = c.append
    # ---- correlator records (6 satellites, first fix at 10 s, fault 11..13 s) ---------------------
    add(Case("rec_loss", "30 % of channel 0's records lost for 2 s",
             lambda: [F.RecordLoss(11.0, 13.0, p=0.3, ch=0)],
             E(fault_end=13.0, recover_s=3.0, health_set=gh("seq_gap"))))
    add(Case("rec_dup", "every record delivered twice for 2 s (all channels)",
             lambda: [F.RecordDup(11.0, 13.0)], E(fault_end=13.0, recover_s=2.0)))
    add(Case("rec_reorder", "records of every channel reordered for 2 s",
             lambda: [F.RecordReorder(11.0, 13.0, p=0.3)],
             E(fault_end=13.0, recover_s=3.0, health_ok=gh("seq_gap")),
             note="the 14 s epoch takes a 3D attempt and a height-aided retry: two full rounds of solver debug lines "
                  "plus the epoch would overflow the 1 KiB TX ring and drop its last $PGLNS,C (GH_UART_DROP).  So an "
                  "earlier attempt logs its Q line only and the solver lines yield to the epoch output (nmea_out.c "
                  "epoch_tx_bound): no drop"))
    add(Case("rec_torn", "20 % torn reads (seqlock) for 2 s (all channels)",
             lambda: [F.RecordTorn(11.0, 13.0, p=0.2)], E(fault_end=13.0, recover_s=3.0, health_set=gh("seq_gap"))))
    add(Case("rec_corrupt_iq", "channel 1's correlator sums corrupted for 0.3 s",
             lambda: [F.RecordCorrupt(11.0, 11.3, mode="iq", ch=1)], E(fault_end=11.3, recover_s=3.0)))
    add(Case("rec_bitflip", "one bit flipped in 0.2 % of the records (words 1-14) for 2 s, all channels",
             lambda: [F.RecordCorrupt(11.0, 13.0, p=0.002, mode="bitflip")],
             E(fault_end=13.0, recover_s=4.0, health_ok=gh("seq_gap")),
             note="the seqlock cannot see these: the fit residual and the fault exclusion must"))
    add(Case("rec_overrun_irq", "per-record interrupts: 30 % of the interrupts late (DUMP_OVERRUN)",
             lambda: [F.RecordNoIrq(11.0, 13.0, p=0.3)],
             E(fault_end=13.0, recover_s=3.0, health_set=gh("overrun"), health_ok=gh("seq_gap")),
             harness={"defines": {"GNSS_CORR_COALESCE": 0}}))
    add(Case("tick_miss", "no 1 kHz tick for 50 ms (records pile up in the two-bank mailbox)",
             lambda: [F.TickMiss(11.0, 11.05)], E(fault_end=11.05, recover_s=3.0, health_set=gh("seq_gap"))))
    add(Case("tick_late", "the tick held off 30 ms, then 30 ticks at once",
             lambda: [F.TickMiss(11.0, 11.03, catch_up=True)],
             E(fault_end=11.03, recover_s=3.0, health_ok=gh("seq_gap"))))
    # ---- strobes ----------------------------------------------------------------------------------
    add(Case("commit_stuck", "CM_PENDING stuck on channel 2 for 0.5 s (commits skipped, open loop)",
             lambda: [F.CommitStuck(11.0, 11.5, ch=2)], E(fault_end=11.5, recover_s=3.0, health_set=gh("commit_skip"))))
    add(Case("commit_loss", "every COMMIT of channel 3 lost for 0.3 s",
             lambda: [F.CommandLoss(11.0, 11.3, op="commit", ch=3)], E(fault_end=11.3, recover_s=3.0)))
    add(Case("commit_late", "COMMITs executed 3 ms late for 2 s (all channels)",
             lambda: [F.CommandDelay(11.0, 13.0, op="commit", delay_ms=3)], E(fault_end=13.0, recover_s=3.0)))
    add(Case("load_loss", "channel 4's first LOAD strobe lost at the hand-off",
             lambda: [F.CommandLoss(0.0, None, op="load", ch=4, n=1)], E(min_fixes=3), duration=14.0,
             check=_tracks(3),
             note="the silent channel is given up after 1 s and its satellite (k=+3) loaded again; it locks "
                  "after string 1 of the frame at 76200 began, so it joins the fix with the next frame"))
    # ---- sample stream / SoC --------------------------------------------------------------------------
    add(Case("sample_drop_1", "one sample lost on the way to the correlator (STATUS.SAMPLE_DROP)",
             lambda: [F.SampleDrop(11.0, n=1)], E(fault_end=11.0, recover_s=2.0, health_set=gh("sample_drop"))))
    add(Case("sample_drop_1ms", "19200 samples (1 ms) lost at the clk96 CDC FIFO",
             lambda: [F.SampleDrop(11.0, n=19200, flag=False, cdc=True)],
             E(fault_end=11.0, recover_s=3.0, health_set=gh("soc_stream"), health_ok=gh("seq_gap"))))
    add(Case("bus_timeout", "correlator bridge without clk96 for 20 ms (0xDEADC10C)",
             lambda: [F.BusDead(11.0, 11.02)],
             E(fault_end=11.02, recover_s=3.0, health_set=gh("soc_stream"), health_ok=gh("seq_gap"))))
    add(Case("noise_burst", "200 ms of random samples (impulse jammer)",
             lambda: [F.NoiseBurst(11.0, 11.2)], E(fault_end=11.2, recover_s=3.0, health_ok=gh("seq_gap"))))
    add(Case("cw_tone", "strong CW at channel 0's carrier for 2 s",
             lambda: [F.CwTone(11.0, 13.0, f_hz=-7 * 562.5e3, level=3.0)],
             E(fault_end=13.0, recover_s=6.0, health_ok=gh("seq_gap")), check=_code_losses(1),
             note="the CW captures channel 0's carrier loop (a 1 kHz line of the code-modulated CW, Doppler "
                  "-1719 -> -1000 Hz) with the code unlocked (|E| = |P| = |L|).  The tracker's code-lock test "
                  "(prompt against early / late power per C/N0 block) gives it up 2 blocks after the false lock; "
                  "without it the channel stays TRACKING and the 13 s fix is 818 m off"))
    add(Case("stuck_i0", "the I magnitude bit stuck at 0 for 3 s (1-bit I)",
             lambda: [F.StuckBit(11.0, 14.0, bit="I0", value=0)], E(fault_end=14.0, recover_s=2.0)))
    add(Case("stuck_i1", "the I sign bit stuck at 1 for 1 s",
             lambda: [F.StuckBit(11.0, 12.0, bit="I1", value=1)],
             E(fault_end=12.0, recover_s=6.0, health_ok=gh("seq_gap"))))
    add(Case("iq_swap", "I and Q swapped from the start (pin swap): every satellite mirrored",
             lambda: [F.IqSwap(0.0, None)], E(min_fixes=0), duration=14.0,
             note="a mirrored stream: integrity must hold whatever is tracked"))
    add(Case("capture_stuck", "captures stall for 0.5 s during the search",
             lambda: [F.CaptureStuck(0.2, 0.7)], E(fault_end=0.7, recover_s=10.0), duration=11.5,
             note="the search goes on where it waited; the channels still lock before the frame at 1.8 s"))
    add(Case("capture_lost", "one capture request lost during the search (the engine idles)",
             lambda: [F.CaptureLost(0.3, n=1)], E(fault_end=0.3, recover_s=10.5), duration=11.5))
    add(Case("capture_shift", "captures report a start sample 600 samples late for the whole search",
             lambda: [F.CaptureShift(0.0, 1.5, shift=600)], E(min_fixes=0), duration=12.0,
             harness={"defines": {"GNSS_ALL_LOST_RESTART_MS": 3000}}, check=_mode_after("A", "T"),
             note="every hand-off misplaced by 16 chips: no lock, no fix; the all-lost watchdog (3 s) searches "
                  "again"))
    # ---- time ----------------------------------------------------------------------------------------
    add(Case("cpu_stall", "main loop blocked for 1.5 s (no protocol, no fix work)",
             lambda: [F.CpuStall(11.0, 12.5)], E(fault_end=12.5, recover_s=2.0)))
    add(Case("sample_clock", "sample clock 1 % slow against the sys clock",
             lambda: [F.SampleClockSkew(-10000.0)], E(min_fixes=3), duration=13.0,
             check=_boot_flags(set_bits=0x40, clear_bits=0x20),
             note="the check measures 19.0 MHz: GB_SAMPLE_CLOCK_OK clear, the receiver otherwise unaffected"))
    # ---- front end (harness only) -------------------------------------------------------------------
    add(Case("vfe_record_late", "VFE record writes 150 ms late for 1 s",
             lambda: [F.VfeDelay(11.0, 12.0, typ="record", delay_ms=150)],
             E(fault_end=12.0, recover_s=6.0, health_ok=gh("vfe_late", "seq_gap", "rec_lead"),
               errors=("too late for apply_at", "VFE record rejected"))))
    add(Case("glsc_garbled", "30 % of the scenario file's generator records from 11 s on garbled in the flash",
             expect=E(min_fixes=1, health_ok=gh("seq_gap", "vfe_late", "rec_lead", "vfe_underflow"),
                      errors=("VFE record rejected",)),
             duration=16.0, glsc=_garble_records(11.0, p=0.3),
             note="signals with random frequency / phase / amplitude words: whatever is lost, nothing wrong"))
    add(Case("vfe_symbol_loss", "one symbol word of channel 5 lost (its nav data 160 ms early)",
             lambda: [F.VfeLoss(11.0, None, typ="sym", ch=5, n=1)],
             E(fault_end=11.0, recover_s=5.0, health_ok=gh("vfe_underflow"))))
    # ---- satellites (scenario faults) ----------------------------------------------------------------
    add(Case("sat_dropout", "satellite on channel 0 blocked from 11 s to 15 s",
             mutate=lambda s: F.sat_dropout(s, 0, 11.0, 15.0), expect=E(fault_end=15.0, recover_s=2.0), duration=19.0))
    add(Case("sat_fade", "satellite on channel 5 faded by 8 dB from 11 s to 16 s",
             mutate=lambda s: F.sat_dropout(s, 5, 11.0, 16.0, fade_db=8.0), expect=E(fault_end=16.0, recover_s=2.0)))
    add(Case("all_blocked", "every satellite blocked for 3 s (tunnel)",
             mutate=lambda s: _each_sat(s, lambda s, k: F.sat_dropout(s, k, 11.0, 14.0)),
             expect=E(fault_end=14.0, recover_s=45.0), duration=60.0,
             harness={"defines": {"GNSS_ALL_LOST_RESTART_MS": 3000}},
             note="the all-lost watchdog (shortened to 3 s) restarts the cold search"))
    add(Case("nav_bit_errors", "2 % navigation symbol errors on channel 2 from the start",
             mutate=lambda s: F.nav_symbol_errors(s, 2, 0.0, 30.0, p=0.02), expect=E(min_fixes=3), duration=14.0))
    add(Case("wrong_tk", "channel 3's satellite broadcasts tk + 30 s in string 1",
             mutate=lambda s: F.wrong_tk(s, 3, 30.0), expect=E(min_fixes=3), duration=14.0))
    add(Case("unhealthy_eph", "channel 1's satellite flags B_n = 4 (unhealthy)",
             mutate=lambda s: F.broadcast_ephemeris(s, 1, health=4), expect=E(min_fixes=3), duration=14.0,
             note="excluded from the fix: 5 used"))
    _amb = ("in this geometry slots 8 and 19 have the same fault signature: leaving out either gives a fully "
            "consistent 5-satellite fix (weighted SSE 0.00), 1 km apart -- no test can say which is wrong, so "
            "the receiver must refuse rather than flip a coin.  Dropping the largest residual would drop slot 8 in "
            "both cases: right by luck for this one, a 1.06 km fix for the other")
    add(Case("wrong_eph", "slot 8's broadcast ephemeris 2 km off (x)",
             mutate=lambda s: F.ephemeris_offset(s, 5, (2000.0, 0.0, 0.0)), expect=E(min_fixes=0), duration=14.0,
             check=_refused(3), note="detected (chi-square), not identifiable: refused -- " + _amb))
    add(Case("wrong_eph_hidden", "slot 19's broadcast ephemeris 2 km off (x): a high-leverage satellite",
             mutate=lambda s: F.ephemeris_offset(s, 4, (2000.0, 0.0, 0.0)), expect=E(min_fixes=0), duration=14.0,
             check=_refused(3),
             note="its residual stays 12.6 m (slot 8 shows 84 m) but the weighted SSE 73 is over the dof-2 limit 61: "
                  "detected, not identifiable: refused -- " + _amb))
    add(Case("wrong_eph_alt", "slot 8's ephemeris 2 km off, the height known (ALT_HOLD at 0.5 s)",
             mutate=lambda s: F.ephemeris_offset(s, 5, (2000.0, 0.0, 0.0)), expect=E(min_fixes=3), duration=14.0,
             actions=_alt_hold(0.5, TRUE_CM), check=_all(_refused(1), _nsat_after(9.5, 5)),
             note="the 3D fix is refused (ambiguous) and the height-aided retry has the redundancy to tell slots 8 "
                  "and 19 apart: slot 8 left out, 5 satellites + the height"))
    add(Case("wrong_eph_hidden_alt", "slot 19's ephemeris 2 km off, the height known (ALT_HOLD at 0.5 s)",
             mutate=lambda s: F.ephemeris_offset(s, 4, (2000.0, 0.0, 0.0)), expect=E(min_fixes=3), duration=14.0,
             actions=_alt_hold(0.5, TRUE_CM), check=_all(_refused(1), _nsat_after(9.5, 5)),
             note="as wrong_eph_alt: with the height slot 19 is singled out"))
    add(Case("alt_stale_eph_4sat", "4 satellites from 20 s, the height known (ALT_HOLD at 0.5 s); from its frame at "
             "31.8 s channel 0 broadcasts an ephemeris 45 min old (tb - 2700 s; its strings 1-4 are in by ~40 s)",
             mutate=lambda s: F.broadcast_ephemeris(_drop_plan(([2, 3], 20.0),)(s), 0, t0=32.0,
                                                    tb_s=(s.satellites[0].eph.tb_s - 2700.0) % 86400.0),
             expect=E(min_fixes=8), duration=50.0, actions=_alt_hold(0.5, TRUE_CM),
             check=_nsat_after(42.0, 3),
             note="the age check drops the stale satellite and leaves 3: the solver says EPHEMERIS_AGE, and the "
                  "height-aided retry solves with the 3 and the height.  Without EPHEMERIS_AGE among the retry's "
                  "statuses there is no fix at all from 32 s on, where the same 3 satellites alone give aided fixes"))
    add(Case("pr_ramp", "channel 2's pseudorange ramps 40 m/s from 11 s (a satellite clock running off)",
             mutate=lambda s: F.pseudorange_bias(s, 2, 0.0, t0=11.0, ramp_mps=40.0), expect=E(min_fixes=8),
             duration=20.0, check=_nsat_after(12.5, 5),
             note="code and carrier ramp together (a satellite clock): the 40 m/s range-rate error trips the velocity "
                  "test at once and identifies slot 20 -- where the position test alone finds slots 20 and 10 "
                  "equally plausible -- so it is left out and the 5 others fix.  Dropping the largest residual "
                  "instead removes a healthy satellite and the error grows to 451 m by 19 s"))
    add(Case("pr_ramp_5sat", "the same ramp with 5 satellites (no exclusion possible)",
             mutate=lambda s: F.pseudorange_bias(s, 2, 0.0, t0=11.0, ramp_mps=40.0),
             expect=E(min_fixes=1), scenario="wtzr5", duration=20.0, check=_refused(5, 12.5),
             note="one redundancy: the velocity test detects the 40 m/s range-rate error at once but cannot name the "
                  "satellite, so every epoch after it is refused (without it no residual reaches 100 m and the fix "
                  "drifts to 385 m at 19 s, with a 47 m/s speed)"))
    add(Case("mirror_image", "5 satellites + the zero-IF image of slot 1 (k=+1) at -1, 2 dB weaker; slot 1's almanac "
             "H_n heard at 15.8 s", scenario="wtzr5",
             mutate=lambda s: F.with_almanac(F.mirror_image(s, 3, atten_db=2.0)), expect=E(min_fixes=6),
             duration=19.0, check=_all(_code_losses(1), _image_unused(-1, 0.0)),
             note="the image's carrier Doppler is mirrored (+1812 Hz on k=-1) but its code Doppler is slot 1's "
                  "(-1812 Hz): the carrier-aided DLL runs 1.16 chip/s off and lags ~0.29 chip (a ~170 m late "
                  "pseudorange).  The code-lock test gives it up within ~1 s, before it decodes anything, so the "
                  "mirrored Doppler never reaches the fix or the velocity; behind it stand the stronger-channel and "
                  "almanac rules"))
    add(Case("almanac_zero", "the scenario's zero-filled almanac (H_n = 0) for slot 1 (k=+1) heard at 15.8 s",
             expect=E(min_fixes=7), duration=18.0, check=_nsat_after(9.5, 6),
             note="an almanac k that is not the mirror must not drop the satellite"))
    add(Case("almanac_wrong", "slot 1's almanac says k=+5 (it is on +1)",
             mutate=lambda s: F.with_almanac(s, {1: 5}), expect=E(min_fixes=7), duration=18.0,
             check=_nsat_after(9.5, 6)))
    add(Case("clock_step", "TCXO frequency step +0.42 -> +0.9 ppm at 11 s",
             mutate=lambda s: F.clock_step(s, 11.0, 0.9), expect=E(fault_end=11.0, recover_s=4.0), duration=17.0))
    add(Case("midnight", "GLONASS midnight at 31.8 s (day wrap of every time of day)",
             expect=E(fault_end=31.8, recover_s=1.5, min_fixes=24), scenario="midnight", duration=36.0))
    add(Case("utc_day", "the UTC day boundary at 31.8 s (NMEA date roll)",
             expect=E(fault_end=31.8, recover_s=1.5, min_fixes=24), scenario="utcday", duration=36.0))
    # ---- UART ----------------------------------------------------------------------------------------
    add(Case("uart_rx_corrupt", "5 % of the host's bytes corrupted for 3 s",
             lambda: [F.UartRxCorrupt(11.0, 14.0, p=0.05)], E(fault_end=14.0, recover_s=2.0)))
    add(Case("uart_rx_overflow", "UART RX interrupt held off 300 ms (16-byte FIFO overflows)",
             lambda: [F.UartRxHeld(11.0, 11.3)], E(fault_end=11.3, recover_s=2.0, liveness_s=2.0)))
    add(Case("uart_tx_115200", "TX at the real 115200 baud (64-byte FIFO) for the whole run",
             lambda: [F.UartTxLine(0.0, None, baud=115200)], E(min_fixes=3), duration=14.0))
    add(Case("uart_tx_corrupt", "bit errors (1e-4) on the receiver -> host line for 3 s",
             lambda: [F.UartTxCorrupt(11.0, 14.0, ber=1e-4)], E(fault_end=14.0, recover_s=2.0)))
    # ---- live build --------------------------------------------------------------------------------------
    add(Case("live_clkout_boot", "live build: CLKOUT absent for 7 s after boot, then present",
             lambda: [F.RfClockLoss(0.0, 7.0, clock="tick")],
             E(fault_end=7.0, recover_s=13.0, min_fixes=2, clock="tick"), duration=20.5, clock="tick",
             harness={"live": True}, note="BOOT -> FAULT (5 s) -> 1 s retries -> stream -> fixes"))
    add(Case("live_clkout_loss", "live build: CLKOUT lost for 2 s while tracking",
             lambda: [F.RfClockLoss(11.5, 13.5, clock="tick")],
             E(fault_end=13.5, recover_s=14.0, health_ok=gh("soc_stream"), clock="tick"),
             harness={"live": True}, duration=29.0, clock="tick"))
    # ---- the MAX2769B losing its configuration (seen on hardware: 23 h without a satellite) ----------------
    add(Case("fe_lost_clock_glitch", "live: the MAX2769B resets in a 200 ms clock glitch while tracking; the firmware "
             "sends the configuration when the clocks return",
             lambda: [F.RfClockLoss(11.5, 11.7, clock="tick"), F.FrontEndConfigLost(11.5, clock="tick")],
             E(fault_end=11.7, recover_s=14.0, health_ok=gh("soc_stream"), clock="tick"),
             harness={"live": True}, duration=29.0, clock="tick", check=_fe_writes(16)))
    add(Case("fe_lost_silent", "live: the MAX2769B resets with no clock event at all; no navigation string for 20 s "
             "(5 min on the target): the firmware sends the configuration and the satellites come back",
             lambda: [F.FrontEndConfigLost(11.5, clock="tick")],
             E(fault_end=31.5, recover_s=30.0, clock="tick"), duration=62.0, clock="tick",
             harness={"live": True, "defines": {"GNSS_FE_RESEND_NOSIG_MS": 20000}}, check=_fe_writes(16)))
    add(Case("fe_tones_chipen", "live: the front end puts out CW tones until CHIPEN cycles (faults.FrontEndTones); no "
             "string for 20 s (5 min on the target): the plain send fails, the second firing cycles CHIPEN and the "
             "satellites come back",
             lambda: [F.FrontEndTones(11.5, clock="tick")],
             E(fault_end=51.5, recover_s=30.0, clock="tick"), duration=82.0, clock="tick",
             harness={"live": True, "defines": {"GNSS_FE_RESEND_NOSIG_MS": 20000}},
             check=_all(_fe_writes(32), _fe_cycles(1)),
             note="8 frames at start-up + 8 (plain, 31.5 s) + 16 (the cycle and its confirming sequence, 51.5 s); "
                  "the model does not reset the CPU as the carrier does: the firmware itself drops what it tracked"))
    add(Case("fe_stream_fault", "live: CDC drops with the clocks up: the configuration goes once, the fix carries on",
             lambda: [F.StreamFaultCount(11.5, which=1, n=1000)],
             E(fault_end=11.5, recover_s=3.0, health_ok=gh("soc_stream")), harness={"live": True}, duration=20.0,
             check=_fe_writes(16)))
    # ---- the receiver clock: the 32-bit wrap, jumps, wrong anchors ---------------------------------------
    add(Case("clock_wrap", "receiver-clock anchor aged to 1.5 s before the 32-bit wrap at 11.2 s",
             lambda: [F.ClockAge(11.2)], E(fault_end=11.2, recover_s=1.5, min_fixes=5), duration=16.0))
    add(Case("gate_clock_jump_3sat", "3 satellites + held height: receiver clock jumps -223.696 s at 11.5 s",
             lambda: [F.ClockJump(11.5)], E(fault_end=11.5, recover_s=3.0), scenario="wtzr3", duration=15.0,
             actions=_alt_hold(2.0, TRUE_CM), check=_no_fix_at(12.0),
             note="bias 223.7 s: refused, the clock re-anchored on the transmit times"))
    add(Case("gate_anchor_3sat", "3 satellites + held height: channel 1's transmit time 1 ms off (code-epoch ambiguity) at 12.3 s",
             lambda: [F.AnchorShift(12.3, ch=1, s=0.001)], E(fault_end=13.9, recover_s=1.5, min_fixes=3),
             scenario="wtzr3", duration=15.5, actions=_alt_hold(2.0, TRUE_CM), check=_no_fix_at(13.0),
             note="300 km of pseudorange still solves (no redundancy): the gate refuses the jump; the next "
                  "string (13.87 s) re-anchors the channel"))
    add(Case("gate_anchor210_3sat", "3 satellites + held height: channel 1's transmit time 210 s off at 12.3 s",
             lambda: [F.AnchorShift(12.3, ch=1, s=210.0)], E(fault_end=13.9, recover_s=1.5, min_fixes=3),
             scenario="wtzr3", duration=15.5, actions=_alt_hold(2.0, TRUE_CM), check=_no_fix_at(13.0, rejects=0),
             note="the magnitude of a wrong frame: the solver itself finds no geometry for it (every satellite below "
                  "the mask at the wild point) before the gate"))
    add(Case("aided_faults_3sat", "3 satellites + held height: record loss, torn reads, commit skips",
             lambda: [F.RecordLoss(10.5, 11.5, p=0.2), F.RecordTorn(11.5, 12.5, p=0.2), F.CommitStuck(12.5, 12.8, ch=0)],
             E(fault_end=12.8, recover_s=3.0, health_set=gh("seq_gap", "commit_skip")), scenario="wtzr3",
             duration=16.0, actions=_alt_hold(2.0, TRUE_CM)))
    # ---- PPS (the PPS core model, firmware/gnss/timing.c; first edge 12.8 s: valid after the 12 s epoch) ----
    P = {"pps": True}
    add(Case("pps_clock_steps", "PPS running: receiver clock +2 ms at 16.3 s (steered), anchor aged to the wrap at 19.2 s",
             lambda: [F.ClockJump(16.3, s=0.002), F.ClockAge(19.2)],
             E(fault_end=19.2, recover_s=1.5, pps=True, pps_min_edges=10), duration=24.0, harness=P,
             check=_all(_pps_continuous(13.0, 23.0), _zda_while_valid()),
             note="fix.c's receiver clock jumps / is steered / rebased; the clock filter works on (sample, "
                  "UTC) pairs and never sees it"))
    add(Case("pps_holdover", "PPS running: every satellite blocked 16-22 s (fix loss -> holdover, 10 us limit)",
             mutate=lambda s: _each_sat(s, lambda s, k: F.sat_dropout(s, k, 16.0, 22.0)),
             expect=E(pps=True, pps_min_edges=12), duration=26.0, harness=P,
             check=_all(_pps_continuous(13.0, 25.0), _time_state_seen("H"), _zda_while_valid()),
             note="no fix from 16 s; the PPS and the ZDA go on from the clock filter's prediction"))
    add(Case("pps_holdover_limit", "PPS_LIMIT_NS 30: every satellite blocked from 16 s; the output stops at the limit",
             mutate=lambda s: _each_sat(s, lambda s, k: F.sat_dropout(s, k, 16.0, None)),
             expect=E(pps=True, pps_min_edges=3, min_fixes=3), duration=40.0, harness=P,
             actions=_reg_write(1.0, 0x5E, 30), check=_all(_pps_stops(16.0, 30), _time_state_seen("H")),
             note="the holdover uncertainty (TCXO model) passes 30 ns some 10 s into the outage: OUTPUT_EN off, "
                  "the edges stay scheduled"))
    add(Case("pps_gate", "PPS running: every transmit time 3 us off at 17.65 s until the next strings re-anchor them (19.6 s)",
             lambda: [F.TimeShift(17.65, s=3e-6)],
             E(fault_end=19.6, recover_s=1.5, pps=True, pps_min_edges=8), duration=25.0, harness=P,
             check=_all(_pps_counter("rejects", 2), _pps_continuous(21.0, 24.0)),
             note="a common-mode time error keeps the position: RAIM and the plausibility gate pass both "
                  "solutions (17.8, 18.8 s), the clock filter's gate refuses them; the PPS is off after the second "
                  "refusal in a row, back with the next accepted solution.  (The strings decoded at ~x.57 s every "
                  "2 s re-anchor every channel.)"))
    add(Case("pps_missed_arm", "PPS running: main loop blocked 16-19 s, the core's period re-arm keeps the pulse",
             lambda: [F.CpuStall(16.0, 19.0)],
             E(fault_end=19.0, recover_s=3.0, health_ok=gh("strq_drop"), liveness_s=4.0, pps=True, pps_min_edges=10),
             duration=24.0, harness=P, check=_pps_continuous(13.0, 23.0),
             note="no main-loop pass arms the 16.8 / 17.8 / 18.8 s edges: the core re-arms itself at last + "
                  "period; the strings the interrupt queued meanwhile overflow the queue (STRQ_DROP)"))
    add(Case("pps_arm_late", "PPS arms reach the core 1.2 s late until 15 s: LATE, re-armed, no pulse lost after",
             lambda: [F.PpsArmDelay(0.0, 15.0, delay_ms=1200.0)],
             E(pps=True, pps_min_edges=5), duration=21.0, harness=P,
             check=_all(_pps_counter("lates", 2), _pps_continuous(16.0, 20.0)),
             note="each arm lands after its target: no pulse, LATE; the firmware arms the next second"))
    add(Case("pps_cdc_drop", "PPS running: 19200 samples lost at the clk96 CDC FIFO at 18.3 s: output off, never shifted",
             lambda: [F.SampleDrop(18.3, n=19200, flag=False, cdc=True)],
             E(fault_end=18.3, recover_s=3.0, health_set=gh("soc_stream"), health_ok=gh("seq_gap"), pps=True,
               pps_min_edges=5, pps_off_after=18.3), duration=23.0, harness=P, check=_time_state_seen("F"),
             note="g is 1 ms behind the PPS core's hub count from then on: every edge would be 1 ms early; the "
                  "time is invalid until the next stream restart"))
    return c


# ------------------------------------------------------------------------------------------------
# time from a held position (firmware/gnss/fix.h "held position" / "time-only epochs")
# ------------------------------------------------------------------------------------------------
WTZR_E7 = (int(round(WTZR.lat_deg * 1e7)), int(round(WTZR.lon_deg * 1e7)))


def _hold_pos(at: float, north_m: float = 0.0, sigma_cm: int = 200, up_m: float = 0.0):
    """on_step: a held position written at stream second `at` -- POS_LAT_E7 / POS_LON_E7 / POS_HGT_CM staged,
    POS_SIGMA_CM commits it -- the scenario's truth moved north_m north and up_m up, with 1-sigma sigma_cm."""
    state = {"done": False}
    lat = WTZR_E7[0] + int(round(north_m / 111195.0 * 1e7))
    regs = [(0x64, lat), (0x65, WTZR_E7[1]), (0x66, TRUE_CM + int(round(up_m * 100.0))), (0x67, sigma_cm)]

    def act(h):
        if not state["done"] and h.S / FS >= at:
            state["done"] = True
            for a, v in regs:
                h.send(G.frame(0x02, struct.pack("<BI", a, v & 0xFFFFFFFF)))
    return act


def _drop_plan(*plan):
    """mutate: for each (channels, t0) every satellite on those channels blocked from stream second t0 on."""
    def mutate(scn):
        for chans, t0 in plan:
            for k in chans:
                F.sat_dropout(scn, k, t0, None)
        return scn
    return mutate


def _t_lines(h):
    """[(stream second the line left, fields)] of every $PGLNS,T line (h.tx_marks: where each burst arrived)."""
    marks = sorted(h.tx_marks)
    offs = [m[0] for m in marks]
    out = []
    for off, ln in I.uart_split(bytes(h.tx))[0]:
        if ln.startswith("$PGLNS,T,"):
            k = int(np.searchsorted(offs, off, side="right")) - 1
            out.append((marks[k][1] / FS if k >= 0 else 0.0, ln.split("*")[0].split(",")))
    return out


def _time_src(t0: float, t1: float, allowed: str, need: str = ""):
    """check: every $PGLNS,T between stream seconds t0 and t1 names a time source (its last field) whose first
    letter is in `allowed`, and each source in `need` (e.g. "P2 P1") is seen there."""
    def check(res, h):
        src = [(round(t, 1), f[-1]) for t, f in _t_lines(h) if t0 <= t <= t1]
        bad = [x for x in src if x[1][:1] not in allowed]
        out = [f"time sources {bad[:6]} not in '{allowed}' between {t0} and {t1} s"] if bad else []
        for n in need.split():
            if n not in {s for _t, s in src}:
                out.append(f"time source {n} never seen between {t0} and {t1} s: {sorted({s for _t, s in src})}")
        return out
    return check


def _time_state(t0: float, t1: float, allowed: str):
    """check: every $PGLNS,T between stream seconds t0 and t1 reports a time state in `allowed` (e.g. "V")."""
    def check(res, h):
        st = [(round(t, 1), f[2]) for t, f in _t_lines(h) if t0 <= t <= t1]
        bad = [x for x in st if x[1] not in allowed]
        return [f"time states {bad[:6]} not in '{allowed}' between {t0} and {t1} s"] if bad or not st else []
    return check


def _edges_inside_sigma(k: float = 3.0, q_ns: float = 30.0):
    """check: every pin edge within k x the firmware's predicted 1-sigma at that edge + q_ns (the edge sits on an
    integer sample: +-26 ns of quantisation) of the true UTC(SU) second -- the stated sigma is honest."""
    def check(res, h):
        bad = [r for r in _pin_edges(res) if abs(r["err_ns"]) > k * r["unc_ns"] + q_ns]
        return [f"edges outside {k} sigma: {bad[:4]}"] if bad else []
    return check


def _reg_bits(addr: int, set_bits: int = 0, clear_bits: int = 0):
    """check: register `addr` (read over the protocol after the run) has set_bits set and clear_bits clear."""
    def check(res, h):
        start = len(h.tx)
        h.send(G.frame(0x03, bytes([addr])))
        h.run_ms(20)
        v = [struct.unpack_from("<I", p, 1)[0] for t, p in G.split_uart(bytes(h.tx[start:]))[1]
             if t == 0x83 and p[0] == addr]
        if not v:
            return [f"no reply for register 0x{addr:02X}"]
        bad = (set_bits & ~v[0]) | (clear_bits & v[0])
        return [f"register 0x{addr:02X} = 0x{v[0]:X}: bits 0x{bad:X} wrong"] if bad else []
    return check


def _u_status_seen(status: int, after_s: float):
    """check: a time-only attempt ($PGLNS,U) after stream second after_s ended with PVT status `status`."""
    def check(res, h):
        seen = [ln for _o, ln in I.uart_split(bytes(h.tx))[0] if ln.startswith("$PGLNS,U,")
                and int(ln.split(",")[2]) > after_s * 1000.0 and int(ln.split(",")[3]) == status]
        return [] if seen else [f"no time-only attempt with status {status} after {after_s} s"]
    return check


def _cases_time_only() -> list[Case]:
    """Time from a held position: the receiver keeps its time (and the PPS) from 1-2 satellites when the antenna
    position is known.  The wtzr6 scenario (first fix 10 s, first edge 12.8 s), channels by elevation: 0 slot 10
    (63 deg), 1 slot 11 (46 deg), 2 slot 20, 3 slot 1, 4 slot 19, 5 slot 8 (20 deg)."""
    E = I.Expect
    P = {"pps": True}
    c: list[Case] = []
    add = c.append
    add(Case("time_hold_621", "held position at the truth (register, 2 m): 6 -> 2 satellites at 20 s -> 1 at 30 s; "
             "single-satellite cap shortened to 12 s",
             expect=E(pps=True, pps_min_edges=30, min_fixes=8), duration=46.0,
             mutate=_drop_plan(([2, 3, 4, 5], 20.0), ([1], 30.0)), actions=_hold_pos(1.0),
             harness={**P, "defines": {"GNSS_TO_SINGLE_MAX_S": 12}},
             check=_all(_pps_continuous(13.0, 45.0), _time_state(13.0, 40.5, "V"), _time_src(21.5, 29.5, "P", "P2"),
                        _time_src(31.5, 40.5, "P", "P1"), _time_src(43.0, 46.0, "-"), _time_state(43.0, 46.0, "H"),
                        _edges_inside_sigma(), _zda_while_valid()),
             note="time-only at the held position keeps the time measured (state V) through 2 and 1 satellites; the "
                  "single-satellite run is capped 12 s after the last cross-check (the 2-satellite solution at ~29.9 s), "
                  "then holdover keeps the PPS (default cap: GNSS_TO_SINGLE_MAX_S = 3600 s)"))
    add(Case("time_hold_50m", "held position 50 m off with an honest 50 m sigma; 2 satellites from 20 s",
             expect=E(pps=True, pps_min_edges=15, min_fixes=8, pps_tol_ns=400.0), duration=32.0,
             mutate=_drop_plan(([2, 3, 4, 5], 20.0),), actions=_hold_pos(1.0, north_m=50.0, sigma_cm=5000),
             harness=P, check=_all(_pps_continuous(13.0, 31.0), _time_src(21.5, 31.0, "P"), _edges_inside_sigma()),
             note="the position error on the two lines of sight goes into the time, inside the stated sigma (the prior "
                  "on the held position is in the solution's covariance)"))
    add(Case("time_hold_1km_refused", "held position 1 km off claiming 2 m: the 6-satellite fixes refuse it before the "
             "drop to 2 satellites at 22 s (GNSS_HOLD_BAD_FIXES 5)",
             expect=E(pps=True, pps_min_edges=15, min_fixes=8), duration=34.0,
             mutate=_drop_plan(([2, 3, 4, 5], 22.0),), actions=_hold_pos(1.0, north_m=1000.0, sigma_cm=200),
             harness={**P, "defines": {"GNSS_HOLD_BAD_FIXES": 5}},
             check=_all(_reg_bits(0x68, set_bits=0x0A, clear_bits=0x04), _time_src(23.0, 34.0, "-"),
                        _time_state(23.5, 34.0, "H")),
             note="five accepted fixes in a row 1 km (>> 5 sigma) from it: refused (POS_STATE bit 3), no time-only "
                  "epoch; holdover from the drop.  Without any fix (one satellite from a cold start) a wrong held "
                  "position cannot be seen"))
    add(Case("time_hold_bias_single", "1 satellite at the held position from 24 s; its pseudorange runs off at 100 m/s from "
             "30 s (a satellite clock fault: 1 us after 3 s): the clock filter refuses, the PPS stops, the filter is "
             "never restarted from it",
             expect=E(pps=True, pps_min_edges=12, min_fixes=8, pps_off_after=33.5), duration=40.0,
             mutate=lambda s: F.pseudorange_bias(_drop_plan(([1, 2, 3, 4, 5], 24.0),)(s), 0, 0.0, t0=30.0,
                                                 ramp_mps=100.0),
             actions=_hold_pos(1.0), harness=P,
             check=_all(_pps_counter("rejects", 5), _time_src(25.0, 29.5, "P", "P1"), _time_state(33.0, 40.0, "H")),
             note="one satellite has nothing to cross-check: only the filter's 5 sigma / 500 ns gate stands between a "
                  "faulty satellite and the PPS; a refused single-satellite solution never restarts a valid filter "
                  "(6+ refusals here), so the receiver stays in holdover.  An error under ~500 ns passes the gate (the "
                  "first epoch of the ramp, 0.08 of it taken): the documented single-satellite limit.  (A ramp, not "
                  "a step: the generator's chirp word cannot make a range step)"))
    add(Case("time_hold_bias_2sat", "2 satellites at the held position from 20 s; slot 11's pseudorange runs off at 100 m/s "
             "from 26 s",
             expect=E(pps=True, pps_min_edges=15, min_fixes=8), duration=34.0,
             mutate=lambda s: F.pseudorange_bias(_drop_plan(([2, 3, 4, 5], 20.0),)(s), 1, 0.0, t0=26.0,
                                                 ramp_mps=100.0),
             actions=_hold_pos(1.0), harness=P,
             check=_all(_u_status_seen(5, 26.5), _time_src(27.5, 34.0, "-"), _pps_continuous(13.0, 33.0)),
             note="the two satellites disagree -- the range rates at once, the pseudoranges within seconds (one "
                  "redundancy: detection only): every time-only attempt is refused (RESIDUALS), the PPS goes on in "
                  "holdover"))
    add(Case("time_hold_stale_eph", "1 satellite at the held position from 24 s; from its frame at 31.8 s it broadcasts an "
             "ephemeris 45 min old (tb - 2700 s): the age check drops it",
             expect=E(pps=True, pps_min_edges=12, min_fixes=8), duration=46.0,
             mutate=lambda s: F.broadcast_ephemeris(_drop_plan(([1, 2, 3, 4, 5], 24.0),)(s), 0, t0=32.0,
                                                    tb_s=(s.satellites[0].eph.tb_s - 2700.0) % 86400.0),
             actions=_hold_pos(1.0), harness=P,
             check=_all(_time_src(25.0, 31.0, "P", "P1"), _time_src(42.0, 46.0, "-"), _u_status_seen(4, 36.0),
                        _pps_continuous(13.0, 45.0)),
             note="the decoded ephemeris is 2700 s from the transmit time (limit 1800 s): EPHEMERIS_AGE, no time-only "
                  "solution, holdover"))
    add(Case("time_hold_research", "2 satellites at the held position from 20 s, re-search on (GNSS_RESEARCH_NOFIX_MS 40 s): "
             "the search drops both channels, holdover bridges until the ephemerides are read again",
             expect=E(pps=True, pps_min_edges=50, min_fixes=8), duration=76.0,
             mutate=_drop_plan(([2, 3, 4, 5], 20.0),), actions=_hold_pos(1.0),
             harness={**P, "defines": {"GNSS_RESEARCH_NOFIX_MS": 40000}},
             check=_all(_pps_continuous(13.0, 75.0), _time_src(21.5, 38.5, "P", "P2"), _mode_after("A", "T"),
                        _time_src(71.5, 76.0, "P")),
             note="a time-only epoch is no position fix (fix.valid stays 0), so the live re-search rule (< 4 satellites, "
                  "no fix) still fires; the time-only solutions resume once the frame at 61.8 s gives the ephemerides "
                  "again (strings 1-4: ~70 s).  With the re-search off (the harness default) see time_hold_621"))
    add(Case("time_hold_rehandoff", "live build, 2 satellites at the held position from 20 s, no-fix re-search 12 s after "
             "each hand-off with the re-hand-off and the nav cache (GNSS_REHANDOFF, GNSS_NAV_CACHE: the XIP builds)",
             expect=E(pps=True, pps_min_edges=25, min_fixes=8), duration=46.0,
             mutate=_drop_plan(([2, 3, 4, 5], 20.0),), actions=_hold_pos(1.0),
             harness={**P, "live": True, "defines": {"GNSS_RESEARCH_NOFIX_MS": 12000}},
             check=_all(_pps_continuous(13.0, 45.0), _mode_after("A", "T"), _time_src(21.5, 46.0, "P-", "P2"),
                        lambda res, h: _stats(researches=(">=", 2), rehandoffs=(">=", 2))(res, h)),
             note="the pair is handed back from its saved state with its ephemerides (nav cache) a few seconds after each "
                  "sweep: the time-only solutions resume at once instead of after the next frame's strings 1-4; holdover "
                  "bridges the sweeps.  (_stats is defined further down -- called at run time)"))
    add(Case("time_hold_survey", "survey-in from the 6-satellite fixes (4 s windows), then 1 satellite from 26 s",
             expect=E(pps=True, pps_min_edges=20, min_fixes=8), duration=40.0,
             mutate=_drop_plan(([1, 2, 3, 4, 5], 26.0),), harness={**P, "defines": {"GNSS_SURVEY_WIN_S": 4,
                                                                                     "GNSS_SURVEY_WIN_MIN_FIXES": 3}},
             check=_all(_reg_bits(0x68, set_bits=0x05, clear_bits=0x1A), _time_src(27.5, 40.0, "P", "P1"),
                        _pps_continuous(13.0, 39.0), _edges_inside_sigma()),
             note="windows of 4 s of fixes merged into the survey (sigma: the mean window sigma, never below / sqrt(16)); "
                  "used after 2 windows; the single satellite then keeps the time"))
    return c


CASES: dict[str, Case] = {c.name: c for c in _cases() + _cases_time_only()}

__all__ = ["Case", "CASES", "SCENARIOS", "build_scenario", "run_case", "gh", "GH", "TRUE_CM", "WTZR"]


# ------------------------------------------------------------------------------------------------
# searching while tracking.  bg_*: the background search of the SDRAM builds (GNSS_BG_SEARCH; the live build, as
# the SDRAM image is); rehandoff_*: the XIP builds' re-search that keeps the tracked satellites (live build,
# GNSS_REHANDOFF); live_sample_clock: the settled check.
# ------------------------------------------------------------------------------------------------
def _search_stats(h) -> dict:
    import search_scenarios as SS  # (gnss_search_stat of the firmware)
    return SS.search_stats(h)


def _stats(**want):
    """check: gnss_search_stat values, name=(op, value) with op '==', '>=' or '<='."""
    def check(res, h):
        st = _search_stats(h)
        out = []
        for n, (op, v) in want.items():
            x = st.get(n)
            ok = x is not None and {"==": x == v, ">=": x >= v, "<=": x <= v}[op]
            if not ok:
                out.append(f"{n} = {x}, wanted {op} {v}")
        return out
    return check


def _fix_every_epoch(t0: float, t1: float):
    """check: a fix at every epoch from t0 to t1 (no gap over 1.5 s): nothing was dropped for a search."""
    def check(res, h):
        ts = [t for t in res["fix_times"] if t0 - 1.0 <= t <= t1 + 1.0]
        gaps = [(a, b) for a, b in zip(ts, ts[1:]) if b - a > 1.5]
        out = [f"fix gaps {gaps[:4]}"] if gaps else []
        if not ts or ts[0] > t0 + 1.0 or ts[-1] < t1 - 1.0:
            out.append(f"fixes {ts[:2]}..{ts[-2:]} do not cover {t0}..{t1} s")
        return out
    return check


def _status_modes(h):
    """[(stream second, $PGLNS,S mode letter)] of the run (the burst each status line left in)."""
    import bisect
    offs = [o for o, _s in h.tx_marks]
    out = []
    for off, ln in I.uart_split(bytes(h.tx))[0]:
        if ln.startswith("$PGLNS,S,"):
            i = bisect.bisect_right(offs, off) - 1
            out.append((h.tx_marks[i][1] / FS if i >= 0 else 0.0, ln.split(",")[3][:1]))
    return out


def _research_to_fix(max_s: float, n_min: int = 1):
    """check: at least n_min re-searches (mode A after T / F) and a fix within max_s of each one starting."""
    def check(res, h):
        starts, prev = [], None
        for t, m in _status_modes(h):
            if m == "A" and prev in ("T", "F"):
                starts.append(t)
            prev = m
        out = [] if len(starts) >= n_min else [f"{len(starts)} re-searches < {n_min}"]
        for t in starts:
            nxt = next((f for f in res["fix_times"] if f > t), None)
            if nxt is None or nxt - t > max_s:
                out.append(f"re-search at {t:.1f} s: next fix {nxt}")
        return out
    return check


def _first_fix_before(t: float):
    def check(res, h):
        ft = res["fix_times"]
        return [] if ft and ft[0] <= t else [f"first fix {ft[:1]} not by {t} s"]
    return check


def _sample_rate(hz: float, tol_hz: float):
    """check: SAMPLE_RATE_HZ (register 0x51) within tol_hz of hz, and BOOT_FLAGS sample clock OK + checked."""
    def check(res, h):
        start = len(h.tx)
        h.send(G.frame(0x03, b"\x51") + G.frame(0x03, b"\x4f"))
        h.run_ms(20)
        regs = {p[0]: struct.unpack_from("<I", p, 1)[0] for t, p in G.split_uart(bytes(h.tx[start:]))[1] if t == 0x83}
        out = []
        if abs(regs.get(0x51, 0) - hz) > tol_hz:
            out.append(f"SAMPLE_RATE_HZ {regs.get(0x51)} not within {tol_hz} Hz of {hz:.1f}")
        if regs.get(0x4F, 0) & 0x60 != 0x60:
            out.append(f"BOOT_FLAGS 0x{regs.get(0x4F, 0):X}: sample clock not OK + checked")
        return out
    return check


def _code_losses_max(n_max: int):
    def check(res, h):
        n = res["metrics"]["code_losses"]
        return [] if n <= n_max else [f"code-lock losses {n} > {n_max}: the image was handed off again"]
    return check


def _cases_search() -> list[Case]:
    E = I.Expect
    # the live build (GNSS_HARNESS 0, nav cache on), as the SDRAM image is.  The hidden satellite is slot 8 of wtzr6:
    # wtzr5 less slot 19 leaves slots 10/11/20/1, which give PVT_SINGULAR_GEOMETRY at every epoch without a held height
    BG = {"live": True, "defines": {"GNSS_BG_SEARCH": 1}}
    c: list[Case] = []
    add = c.append
    add(Case("bg_rise", "background search: wtzr6 with slot 8 (k=+6) hidden until 12 s, found while the 5 others keep "
             "the fix", mutate=lambda s: F.sat_dropout(s, 5, 0.0, 12.0), expect=E(min_fixes=12),
             duration=24.0, harness=BG,
             check=_all(_tracks(6), _fix_every_epoch(10.5, 23.5), _stats(ch_drops=("==", 0), bg_found=(">=", 1))),
             note="every k but the 5 tracked is searched over and over in the time the main loop has left; k=+6 is "
                  "verified and handed to the 6th channel, nothing else stops.  (Not wtzr5 less slot 19: its other 4, "
                  "slots 10/11/20/1, give PVT_SINGULAR_GEOMETRY at every epoch without a held height)"))
    add(Case("bg_dropout_cache", "background search: slot 10 (k=-7) blocked 11-21 s (LOST, its restart fails too), "
             "re-found by the search, its ephemeris from the nav cache", mutate=lambda s: F.sat_dropout(s, 0, 11.0, 21.0),
             expect=E(fault_end=21.0, recover_s=1.5, min_fixes=15), duration=31.0, harness=BG,
             check=_all(_tracks(-7), _nsat_after(27.5, 6), _stats(nav_restored=(">=", 1), ch_drops=("==", 0))),
             note="back in the fix from 28 s (search, pull-in, symbol sync, one string to anchor it); without the cache it "
                  "would wait for the frame at 31.8 s (strings 1-4: ~40 s)"))
    add(Case("bg_image", "background search: 5 satellites + the zero-IF image of slot 1 (k=+1) at -1, 2 dB weaker",
             scenario="wtzr5", mutate=lambda s: F.with_almanac(F.mirror_image(s, 3, atten_db=2.0)),
             expect=E(min_fixes=6), duration=19.0, harness=BG,
             check=_all(_image_unused(-1, 0.0), _code_losses_max(1), _stats(bg_images=(">=", 1), ch_drops=("==", 0))),
             note="the cold search hands the image off once and the code-lock test drops it (mirror_image); the "
                  "background search then finds it on k=-1 again and again and leaves it: mirrored Doppler and the "
                  "same code phase as the satellite tracked on +1 (rx_is_image)"))
    add(Case("bg_rise_fix", "background search: wtzr6 with slot 8 (k=+6) hidden until 12 s: once its ephemeris is in, the "
             "satellite the search found is in the fix", mutate=lambda s: F.sat_dropout(s, 5, 0.0, 12.0),
             expect=E(min_fixes=12), duration=60.0, harness=BG,
             check=_all(_tracks(6), _fix_every_epoch(10.5, 59.5), _stats(ch_drops=("==", 0), bg_found=(">=", 1)),
                        _fix_with_sats(6)),
             note="bg_rise's tracking, then up to a frame of navigation data for the new channel (rise4_2d at the target's "
                  "CPU time ends before this point: a GLSC holds 223 s)"))
    add(Case("bg_capture_stuck", "background search: captures stall 12-14 s while it looks for slot 8 (hidden until 12 s)",
             lambda: [F.CaptureStuck(12.0, 14.0)], mutate=lambda s: F.sat_dropout(s, 5, 0.0, 12.0),
             expect=E(min_fixes=12), duration=24.0, harness=BG,
             check=_all(_tracks(6), _fix_every_epoch(10.5, 23.5), _stats(ch_drops=("==", 0)))))
    add(Case("bg_epochs_realistic", "background search at the target CPU time (+ the tick share): slot 8 hidden until "
             "62 s; no step runs into a fix epoch", mutate=lambda s: F.sat_dropout(s, 5, 0.0, 62.0),
             expect=E(min_fixes=12, utc_tol_s=1.05), duration=90.0,
             harness={**BG, "realistic_time": True, "isr_load_base": 0.035, "isr_load_per_ch": 0.089},
             check=_all(_fix_every_epoch(72.0, 89.5), _stats(ch_drops=("==", 0), bg_late=("==", 0), bg_steps=(">=", 200))),
             note="cold search ~58 s, then the background search in slices that end 5 ms before the next fix epoch by "
                  "the longest time each kind of step took recently.  utc_tol_s 1.05: at realistic time the cold first fix "
                  "(~1.3 s with the tick share) lets two epochs complete within one harness step, and invariants.Observer "
                  "marks only the later one, so the first GGA is graded against the next epoch's truth (1.0 s; the fix "
                  "list shows that epoch twice) -- a grading artefact"))
    add(Case("rehandoff_2d", "live, 3 satellites + held height: the 2D re-search (after 15 s here) hands the tracked "
             "satellites back from their saved state, ephemerides kept", scenario="wtzr3", duration=26.0,
             expect=E(min_fixes=12), actions=_alt_hold(2.0, TRUE_CM),
             harness={"live": True, "defines": {"GNSS_RESEARCH_2D_MS": 15000}},
             check=_all(_research_to_fix(6.0), _stats(rehandoffs=("==", 3), nav_restored=(">=", 3), researches=("==", 1))),
             note="without the re-hand-off the re-search drops everything and the fix comes back with the next frame's "
                  "strings 1-4 (31.8 + 8 s)"))
    add(Case("rehandoff_nofix_coarse", "live, 3 satellites, no fix: the no-fix re-search (12 s here) hands them back; the "
             "height held from 14 s gives the first fix at once (the satellite time carried over the search)",
             scenario="wtzr3", duration=24.0, expect=E(min_fixes=4), actions=_alt_hold(14.0, TRUE_CM),
             harness={"live": True, "defines": {"GNSS_RESEARCH_NOFIX_MS": 12000}},
             check=_all(_first_fix_before(20.0), _stats(rehandoffs=("==", 3), researches=(">=", 1))),
             note="no fix before the search, so no receiver clock: the strings after the hand-back are anchored from the "
                  "satellite time saved when it started (rx_coarse_save), not from the next string 1 (31.8 s)"))
    add(Case("rehandoff_clkout", "live: CLKOUT lost during a no-fix re-search's sweep -- the restarted stream hands back nothing",
             lambda: [F.RfClockLoss(12.75, 13.75, clock="tick")], scenario="wtzr3", duration=26.0, clock="tick",
             expect=E(fault_end=13.75, recover_s=None, min_fixes=0, health_ok=gh("soc_stream"), clock="tick"),
             harness={"live": True, "defines": {"GNSS_RESEARCH_NOFIX_MS": 12000}},
             check=_stats(rehandoffs=("==", 0), researches=("==", 1)),
             note="the re-search starts at ~12.6 s and sweeps ~0.4 s; the saved channel states refer to the old stream's "
                  "sample counter (cleared at the stream restart); the run ends before the next re-search (~27 s)"))
    add(Case("live_sample_clock", "live: sample clock -11.7 ppm against the sys clock (a measured CLKOUT)",
             lambda: [F.SampleClockSkew(-11.7)], scenario="wtzr3", duration=4.0, expect=E(min_fixes=0),
             harness={"live": True}, check=_sample_rate(48e6 * round(2_000_000 * (1.0 - 11.7e-6)) / 5_000_000, 1.0),
             note="the window opens 0.5 s after the stream start and lasts 2 s, both ends read with interrupts masked; "
                  "the host model runs the ratio 5e6 / round(2e6 r) (-11.5 ppm here): 19,199,779.2 Hz expected"))
    return c


CASES.update({c.name: c for c in _cases_search()})
