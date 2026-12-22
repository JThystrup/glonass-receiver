"""Cycle cost of firmware/lib/track on the target, measured with rv32sim.py and its cache model.

Two measurements, both on the real record stream of satellite k=-7 from the test capture
(tests/test_fw_track.py::E2E_SATS[0]: hand-off 150 Hz / 0.4 chip off, lock at ~124 ms,
symbol sync at ~0.3 s, time mark at ~1.05 s followed by the 9-dump string decode, C/N0 block
close every 100 ms, false-lock test every 200 ms):

* ``single``: one channel through the HAL path (``bench_service``: mailbox read + seqlock, epoch,
  commit) for ``n_epochs`` consecutive records with the 4 KiB direct-mapped I- and D-caches warm
  across epochs.  Reports cycles per channel-epoch including miss penalties, by state.
* ``multi``: ``n_ch`` channels started from the same hand-off, each millisecond handing the same
  record to every channel (what trk_manager_service does), so 14 different trk_channel_t stream
  through the D-cache.  Reports cycles per millisecond for the whole set, optionally with both
  caches flushed at the start of every millisecond (the slow path -- nav, ephemeris, PVT from
  flash -- having evicted everything in between: the worst case for the first channel).

Run as a script for the README table::

    "<venv>/python" firmware/host_tests/trk_cycles.py [n_epochs] [n_ch] [n_ms]
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
for p in (str(REPO), str(HERE), str(REPO / "tests")):
    if p not in sys.path:
        sys.path.insert(0, p)

import rv32sim  # noqa: E402
import track_build as fwbuild  # noqa: E402

ICACHE_SETS = 128  # 4 KiB / 32 B (gateware/litex/soc.py: VexRiscv standard)
DCACHE_SETS = 128
F_CPU_HZ = 48_000_000
BUDGET_CYCLES = 60 * 48  # 60 us per channel-epoch: 14 channels in 0.84 ms


def records_for_channel0(n_seconds: float | None = None) -> tuple[list, dict, object, object]:
    """The k=-7 record stream (HAL path through the host DLL) and the run log."""
    import test_fw_track as T

    lib = T.load_lib()
    nib, sats = T.capture_cached(T.E2E_SATS, T.E2E_SECONDS, seed=2026)
    sat, errs = sats[0], T.E2E_ERRS[0]
    init = T.init_from_truth(sat, *errs)
    trk = T.CTracker(lib)
    sink: list = []
    try:
        until = None if n_seconds is None else int(n_seconds * T.FS)
        log = T.run_c_tracker(trk, 0, nib, init, until_sample=until, record_sink=sink)
    finally:
        trk.close()
    return sink, log, sat, init


def make_sim(n_ch: int, sat, init, icache_sets: int = ICACHE_SETS, dcache_sets: int = DCACHE_SETS):
    import test_fw_track as T

    rv = fwbuild.build_rv()
    sim = rv32sim.RV32Sim(rv["elf"], rv["nm"], icache_sets=icache_sets, dcache_sets=dcache_sets)
    ph = T.CTracker.phase_q32(init.code_phase_chips)
    sim.call("bench_init", [sat.k & 0xFFFFFFFF, int(round(init.doppler_hz * 1000)), ph & 0xFFFFFFFF,
                            ph >> 32, 0, n_ch])
    return sim, rv


def measure_single(sim, records: list, n_epochs: int, flush_each: bool = False) -> dict:
    """HAL path, one channel, caches warm across epochs (or flushed before each)."""
    rec_addr, cmd_addr = sim.sym("bench_recs"), sim.sym("bench_cmd")
    sim.flush_caches()
    rows, cmds = [], []
    for w in records[:n_epochs]:
        sim.write_words(rec_addr, w)
        if flush_each:
            sim.flush_caches()
        st = sim.call("bench_service", [1])
        rows.append((st.cycles, st.core_cycles, st.imisses, st.dmisses, st.instructions, st.divs, len(st.lines)))
        cmds.append(tuple(sim.read_words(cmd_addr, 2)))
    r = np.array(rows, dtype=np.int64)
    return {"cycles": r[:, 0], "core": r[:, 1], "imiss": r[:, 2], "dmiss": r[:, 3], "instr": r[:, 4],
            "divs": r[:, 5], "lines": r[:, 6], "cmds": cmds}


def measure_multi(sim, records: list, n_ch: int, n_ms: int, flush_each: bool, stagger: int = 1) -> dict:
    """HAL path, n_ch channels per millisecond; channel c receives record n - stagger * c in
    millisecond n (staggered hand-offs), so the channels' 10 / 100 / 200 ms events are spread over
    different milliseconds.  Rows cover the milliseconds in which every channel has a record."""
    rec_addr = sim.sym("bench_recs")
    sim.flush_caches()
    rows = []
    first_full = stagger * (n_ch - 1)
    for n in range(min(n_ms, len(records))):
        pending = 0
        for c in range(n_ch):
            k = n - stagger * c
            if k >= 0:
                sim.write_words(rec_addr + 64 * c, records[k])
                pending |= 1 << c
        if flush_each:
            sim.flush_caches()
        st = sim.call("bench_service", [pending])
        if n >= first_full:
            rows.append((st.cycles, st.core_cycles, st.imisses, st.dmisses, st.instructions))
    r = np.array(rows, dtype=np.int64)
    return {"cycles": r[:, 0], "core": r[:, 1], "imiss": r[:, 2], "dmiss": r[:, 3], "instr": r[:, 4]}


def hot_section_lines(rv) -> tuple[int, int]:
    """(hot, cold) section sizes in 32-byte lines from the bench ELF symbols."""
    import subprocess
    out = subprocess.run([str(rv["nm"]), str(rv["elf"])], capture_output=True, text=True, check=True).stdout
    syms = {l.split()[2]: int(l.split()[0], 16) for l in out.splitlines() if len(l.split()) == 3}
    hot = (syms["_trk_hot_end"] - syms["_trk_hot_start"] + 31) // 32
    cold = (syms["_trk_cold_end"] - syms["_trk_hot_end"] + 31) // 32
    return hot, cold


def _us(c: float) -> float:
    return c / (F_CPU_HZ / 1e6)


def summarize_single(m: dict, log: dict, lock_epoch: int, mark_epochs: list[int]) -> str:
    cy, core, im, dm = m["cycles"], m["core"], m["imiss"], m["dmiss"]
    n = cy.size
    idx = np.arange(n)
    regions = [("HANDOFF+PULLIN (0..lock)", idx < lock_epoch),
               ("TRACKING, no mark", (idx >= lock_epoch) & ~np.isin(idx, [e for e in mark_epochs])),
               ("time-mark epochs", np.isin(idx, mark_epochs)),
               ("decode chunks (mark+1..+9)", np.isin(idx, [e + k for e in mark_epochs for k in range(1, 10)])),
               ("all", idx >= 0)]
    lines = [f"single channel, HAL path, {n} epochs, caches warm across epochs (I 4 KiB / D 4 KiB direct-mapped):"]
    for name, sel in regions:
        if not sel.any():
            continue
        lines.append(f"  {name:28s} cycles mean {cy[sel].mean():6.0f} max {cy[sel].max():6d} "
                     f"(core {core[sel].mean():5.0f}/{core[sel].max():5d}; I-miss {im[sel].mean():4.1f}/{im[sel].max():3d}; "
                     f"D-miss {dm[sel].mean():4.1f}/{dm[sel].max():3d}) = {_us(cy[sel].mean()):.1f}/{_us(cy[sel].max()):.1f} us")
    over = idx[cy > BUDGET_CYCLES]
    lines.append(f"  epochs over the {BUDGET_CYCLES}-cycle (60 us) budget: {over.size} {over[:12].tolist()}")
    return "\n".join(lines)


def summarize_multi(m: dict, n_ch: int, flushed: bool, skip: int = 0) -> str:
    cy, core, im, dm = m["cycles"][skip:], m["core"][skip:], m["imiss"][skip:], m["dmiss"][skip:]
    head = f"{n_ch} channels per ms (hand-offs 1 ms apart), {cy.size} ms" + (", caches flushed every ms" if flushed else ", caches warm")
    return (f"{head}: cycles/ms mean {cy.mean():.0f} max {cy.max()} = {_us(cy.mean()):.0f}/{_us(cy.max()):.0f} us "
            f"of 1000 (core {core.mean():.0f}; I-miss {im.mean():.1f}/{im.max()}; D-miss {dm.mean():.1f}/{dm.max()} per ms); "
            f"per channel-epoch {cy.mean() / n_ch:.0f} mean / {cy.max() / n_ch:.0f} max cycles")


def main(argv: list[str]) -> None:
    n_epochs = int(argv[1]) if len(argv) > 1 else 1300
    n_ch = int(argv[2]) if len(argv) > 2 else 14
    n_ms = int(argv[3]) if len(argv) > 3 else 300
    records, log, sat, init = records_for_channel0()
    lock = int(np.flatnonzero(log["locked"])[0])
    mark_ends = {m["end"] for m in log["marks"]}
    marks = [i for i, e in enumerate(log["epoch_sample"]) if e in mark_ends]
    print(f"records {len(records)}, lock at epoch {lock}, time marks at epochs {marks}, symbol boundary {log['final']['boundary']}")
    sim, rv = make_sim(1, sat, init)
    hot, cold = hot_section_lines(rv)
    print(f"hot section {hot} lines ({hot * 32} B), cold {cold} lines; library .text {rv['lib_text']} B")
    m1 = measure_single(sim, records, n_epochs)
    print(summarize_single(m1, log, lock, marks))
    for flushed in (False, True):
        simn, _ = make_sim(n_ch, sat, init)
        mm = measure_multi(simn, records, n_ch, n_ms, flushed)
        print(summarize_multi(mm, n_ch, flushed))


if __name__ == "__main__":
    main(sys.argv)
