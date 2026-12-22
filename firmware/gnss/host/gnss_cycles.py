"""CPU load of the receiver firmware's interrupt paths on the target, measured in rv32sim.py.

What runs: the rv32im build of the UNCHANGED firmware (gnss.c, rx.c, corr.c, player.c, vfe.c,
uart.c, firmware/lib) linked with host/gnss_bench.c (a RAM-backed register file instead of the SoC)
and laid out like the target (block-RAM code first, trk_hot at a 4 KiB boundary, so the 4 KiB
direct-mapped I-cache sees the same conflicts).  Input: the real record stream of a host run of the
same firmware on a scenario (6 satellites: the default Wettzell case; 9 satellites: a cold-start
case), channels started from the host run's own acquisition results, so the rv32 firmware must
produce the host DLL's commits word for word (checked for every record).

Reported per scenario, in steady tracking (the last 1.2 s of the recorded run):
  * the 1 kHz tick of the default build (GNSS_CORR_COALESCE: correlator service of every channel +
    batched measurement fit + scenario player refill + UART drain), fed per millisecond with exactly
    the records the host run's tick found in the mailbox (both banks when a channel had two) and the
    real player refill pattern; caches warm, and flushed before every tick (the slow path from flash
    evicts both in between); the distinct I-cache sets one tick touches;
  * the 1 Hz fix from a model calibrated on hardware (pvt_solve_prop + nav_report_fix + NMEA, 8 satellites,
    code in a quad flash at 24 MHz: about 370 ms) and what the tick does to it: fewer cycles per
    millisecond left, and I-cache sets evicted once per millisecond that the PVT re-fetches from that
    flash at 249 cycles each (bounded: none / half / all of them were live PVT lines).
The cycle model is rv32sim's (uncalibrated for this code: +-15 % for block-RAM code).  The trap
entry's register save/restore runs in the bench's trampolines (same section as on the SoC); the
isr() dispatch (~30 instructions) is added as a constant.

    "<venv>/python" firmware/gnss/host/gnss_cycles.py [--seconds 2.5] [--json out.json]
    ... --channels 6,7,8,10   one case per channel count on a 10-satellite sky (45-47 dB-Hz, Wettzell, 3 deg
                              mask): the tick part of the carrier CPU budget (docs/CARRIER_BRINGUP.md); the
                              closed-loop measurement on the real images is gnss_soc_sim.py
"""

from __future__ import annotations

import argparse
import ctypes as C
import datetime as dt
import json
import struct
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
GNSS = HERE.parent
REPO = GNSS.parents[1]
for p in (str(REPO), str(HERE), str(REPO / "firmware" / "host_tests")):
    if p not in sys.path:
        sys.path.insert(0, p)
from glonass import devpaths  # noqa: E402  (build root + toolchain locations, env-overridable)

import gnss_host as G  # noqa: E402
import rv32sim  # noqa: E402

RV_BIN = devpaths.riscv_gcc_bin()
RV_GCC = RV_BIN / "riscv-none-elf-gcc.exe"
RV_OBJCOPY = RV_BIN / "riscv-none-elf-objcopy.exe"
RV_NM = RV_BIN / "riscv-none-elf-nm.exe"
OUT = G.BUILD.parent / "bench"
F_CPU = 48_000_000
CYC_PER_MS = F_CPU // 1000
TRAP_OVERHEAD = 40       # isr() dispatch + mret (the trap entry's save/restore runs in bench_isr)
FLASH_REFILL = 249       # sys cycles per 32-byte I-cache refill from a quad flash at 24 MHz (1-1-4 reads)
PVT_MS_QUAD = 370.0      # 1 Hz pvt_solve_prop + NMEA with the code in that flash
PVT_CORE_MS = 51.0       # of which core cycles (the rest is I-miss refills)
TRK_HOT_FUNCS = ["trk_channel_process", "trk_bitlen32", "trk_bitlen64", "trk_isqrt32",
                 "trk_atan_q29", "trk_ratio_q15", "trk_nav_push", "trk_code_fcw_for"]
RV_FLAGS = ["-march=rv32im", "-mabi=ilp32", "-Os", "-std=gnu99", "-ffunction-sections", "-fdata-sections",
            "-fwrapv", "-ffp-contract=off", "-fno-builtin", "-Wall", "-Wno-unused-parameter",
            "-DGNSS_HAL_BENCH_INLINE", "-DGNSS_HARNESS=1", "-DGNSS_MAX_CH=10", "-DTRK_MAX_CHANNELS=10", "-DACQ_LOG2N=10",
            "-DGNSS_SRAM_SIZE=0xb000", "-DGNSS_TRACK_MAX=10", "-DGNSS_TRACK_MAX_BENCH=1"]
# the benches measure n channels on purpose, above the firmware's GNSS_TRACK_MAX cap
BENCH_DEFINES = {"GNSS_TRACK_MAX": 10, "GNSS_TRACK_MAX_BENCH": 1}


def build_bench() -> Path:
    OUT.mkdir(parents=True, exist_ok=True)
    elf = OUT / "gnss_bench.elf"
    srcs = [GNSS / s for s in G.APP_SOURCES] + [HERE / "gnss_bench.c"]
    for d, files in G.LIB_SOURCES.items():
        srcs += [G.LIB / d / f for f in files]
    deps = srcs + [HERE / "gnss_bench.ld"] + list(GNSS.glob("*.h")) + [h for d in G.LIB_SOURCES for h in (G.LIB / d).glob("*.h")]
    if elf.exists() and elf.stat().st_mtime >= max(p.stat().st_mtime for p in deps):
        return elf
    inc = [f"-I{GNSS}"] + [f"-I{G.LIB / d}" for d in G.LIB_SOURCES]
    objs = []
    for s in srcs:
        o = OUT / (s.stem + ".o")
        extra = ["-DTRK_HOT="] if s.parent.name == "track" else []
        r = subprocess.run([str(RV_GCC), *RV_FLAGS, *extra, *inc, "-c", str(s), "-o", str(o)], capture_output=True,
                           text=True)
        if r.returncode:
            raise RuntimeError(r.stdout + r.stderr)
        if extra:  # as firmware/gnss/Makefile: exactly the per-epoch functions into .ramtext.trk_hot
            ren = []
            for f in TRK_HOT_FUNCS:
                ren += ["--rename-section", f".text.{f}=.ramtext.trk_hot"]
            subprocess.run([str(RV_OBJCOPY), *ren, str(o)], check=True)
        if s.stem == "meas_fit":  # as firmware/gnss/Makefile: the per-record part into block RAM
            subprocess.run([str(RV_OBJCOPY), "--rename-section", ".text.meas_fit_push=.ramtext.meas",
                            "--rename-section", ".text.meas_fit_reset=.ramtext.meas", str(o)], check=True)
        objs.append(str(o))
    r = subprocess.run([str(RV_GCC), "-march=rv32im", "-mabi=ilp32", "-nostartfiles", "-T", str(HERE / "gnss_bench.ld"),
                        "-Wl,--gc-sections", *[f"-Wl,--undefined={e}" for e in ("bench_setup", "bench_isr",
                        "bench_player_setup", "bench_tick", "bench_tick_trap", "bench_cand", "bench_scn",
                        "bench_scn_len")],
                        *objs, "-o", str(elf), "-lm", "-lc", "-lgcc"], capture_output=True, text=True)
    if r.returncode:
        raise RuntimeError(r.stdout + r.stderr)
    return elf


class AcqResult(C.Structure):
    _fields_ = [("k", C.c_int8), ("detected", C.c_uint8), ("detected_ptm", C.c_uint8), ("n_blocks", C.c_uint8),
                ("n_bins", C.c_uint16), ("peak_idx", C.c_uint16), ("metric_q8", C.c_int32), ("ptm_q8", C.c_int32),
                ("doppler_hz", C.c_int32), ("doppler_fine_hz", C.c_int32), ("code_phase_q16", C.c_uint32),
                ("code_phase_fine_q16", C.c_uint32), ("cn0_x10", C.c_int32), ("input_power", C.c_uint32),
                ("ref_sample", C.c_uint64)]


class AcqSummary(C.Structure):
    _fields_ = [("res", AcqResult * 14), ("searched", C.c_uint8), ("n_cand", C.c_uint8), ("cand", C.c_int8 * 14),
                ("cand_used", C.c_uint8 * 14), ("passes", C.c_uint32)]


def host_records(scn, seconds: float) -> dict:
    """Run the host firmware on the scenario; log what each tick found and committed, the loads and
    the acquisition candidates."""
    from glonass import scenario as sc

    h = G.HostHarness(sc.scenario_to_bytes(scn), defines=BENCH_DEFINES)
    h.tick_log = []
    h.run_until(seconds)
    summ = AcqSummary.in_dll(h.L, "acq_summary")
    cands = [summ.res[summ.cand[i] + 7] for i in range(summ.n_cand)]
    first_load = {}
    for c, w, _s in h.load_log:
        first_load.setdefault(c, w)
    now = (first_load[0][7] - 2 * G.MS) & 0xFFFFFFFF
    # ticks from the one that serviced the first records on
    first = next(i for i, (recs, _c) in enumerate(h.tick_log) if recs)
    return {"ticks": h.tick_log[first - 1:], "cands": cands, "now": now, "n_ch": len(first_load)}


def measure(elf: Path, run: dict, glsc: bytes, flush: bool, last_ms: int = 1200) -> dict:
    """The default build's 1 kHz tick, millisecond by millisecond."""
    sim = rv32sim.RV32Sim(elf, RV_NM, icache_sets=128, dcache_sets=128, flash_miss_cycles=FLASH_REFILL)
    # code in .text runs from the flash on an XIP SoC -- charge its refills
    sim.flash_text = (sim.sym("_ftext"), sim.sym("_etext"))
    n_ch = run["n_ch"]
    cand = []
    for r in run["cands"][:n_ch]:
        cand += [r.k, r.doppler_fine_hz, r.code_phase_fine_q16, r.ref_sample & 0xFFFFFFFF]
    sim.write_words(sim.sym("bench_cand"), [v & 0xFFFFFFFF for v in cand])
    buf = glsc + b"\0" * (-len(glsc) % 4)
    sim.write_words(sim.sym("bench_scn"), list(struct.unpack("<%dI" % (len(buf) // 4), buf)))
    sim.write_u32(sim.sym("bench_scn_len"), len(glsc))
    assert sim.call("bench_player_setup").cycles > 0
    sim.call("bench_setup", [n_ch, run["now"]])
    corr = sim.sym("bench_corr")
    rq, sq = sim.sym("bench_vfe_rec_queued"), sim.sym("bench_vfe_sym_queued")
    ticks = run["ticks"]
    rows, checked, mismatches, doubles = [], 0, 0, 0
    sim.flush_caches()
    for m, (recs, commits) in enumerate(ticks):
        # the stream moved 1 ms; the player's FIFOs drain as the generator consumes them
        sim.write_u32(corr + 4 * 0x004, (m + 1) * G.MS)
        if m % 100 == 50:
            sim.write_u32(rq, max(0, sim.read_u32(rq) - n_ch))
        for c in range(n_ch):
            if m % 160 == (16 * c) % 160:
                sim.write_u32(sq + 4 * c, max(0, sim.read_u32(sq + 4 * c) - 1))
        per_ch = {}
        for c, words in recs:
            bank = (words[0] >> 16) & 1
            sim.write_words(corr + 4 * (0x200 + 32 * c + 16 * bank), words)
            bankreg = sim.read_u32(corr + 4 * 0x009)
            sim.write_u32(corr + 4 * 0x009, (bankreg & ~(1 << c)) | (bank << c))
            sim.write_u32(corr + 4 * 0x006, sim.read_u32(corr + 4 * 0x006) | (1 << c))
            per_ch[c] = per_ch.get(c, 0) + 1
        doubles += sum(1 for v in per_ch.values() if v > 1)
        for c in range(n_ch):
            sim.write_u32(corr + 4 * (0x100 + 16 * c + 12), 0)
        if flush:
            sim.flush_caches()
        f0 = sim.imisses_flash
        st = sim.call("bench_tick_trap")
        fr = sim.imisses_flash - f0
        for c, (w0, w1, _mask) in commits.items():
            checked += 1
            got = sim.read_words(corr + 4 * (0x100 + 16 * c + 8), 2)
            if sim.read_u32(corr + 4 * (0x100 + 16 * c + 12)) != 4 or tuple(got) != (w0, w1):
                mismatches += 1
        if recs:
            rows.append((st.cycles + TRAP_OVERHEAD, len({ln & 127 for ln in st.lines}), len(recs), fr))
    rows = rows[-last_ms:]
    cyc = sorted(r[0] for r in rows)
    return {"n_ch": n_ch, "flush": flush, "ms_measured": len(rows), "mean_cycles": sum(cyc) / len(cyc),
            "p99_cycles": cyc[int(0.99 * (len(cyc) - 1))], "max_cycles": cyc[-1],
            "mean_sets_touched": sum(r[1] for r in rows) / len(rows), "max_sets_touched": max(r[1] for r in rows),
            "records_per_ms": sum(r[2] for r in rows) / len(rows), "double_record_services": doubles,
            "commits_checked": checked, "commit_mismatches": mismatches,
            "flash_refills_per_tick_mean": sum(r[3] for r in rows) / len(rows),
            "flash_refills_per_tick_max": max(r[3] for r in rows)}


def report(name: str, warm: dict, cold: dict) -> dict:
    tick_pct = 100.0 * cold["mean_cycles"] / CYC_PER_MS
    pvt_pct = PVT_MS_QUAD / 10.0
    avail = CYC_PER_MS - cold["mean_cycles"]
    pvt_cycles = PVT_MS_QUAD * CYC_PER_MS
    wall = {}
    for label, frac in (("none", 0.0), ("half", 0.5), ("all", 1.0)):
        progress = avail - frac * cold["mean_sets_touched"] * FLASH_REFILL
        wall[label] = pvt_cycles / progress if progress > 0 else float("inf")
    out = {"scenario": name, "tick_warm": warm, "tick_flushed": cold, "tick_pct": tick_pct, "pvt_pct": pvt_pct,
           "total_pct": tick_pct + pvt_pct, "fix_wall_ms_by_evicted_lines_live": wall,
           "per_record_cycles_flushed": cold["mean_cycles"] / max(cold["records_per_ms"], 1e-9)}
    print(f"\n== {name}: {cold['n_ch']} channels ({cold['records_per_ms']:.2f} records/ms) ==")
    print(f"  1 kHz tick (correlator service + fit batch + player + UART): warm {warm['mean_cycles']:.0f} "
          f"(p99 {warm['p99_cycles']}) cycles/ms; caches flushed every ms {cold['mean_cycles']:.0f} "
          f"(p99 {cold['p99_cycles']}, max {cold['max_cycles']}) = {tick_pct:.1f} % CPU; "
          f"I-cache sets touched per tick {cold['mean_sets_touched']:.0f} of 128")
    print(f"  commits bit-exact vs the host DLL: {cold['commits_checked'] - cold['commit_mismatches']}"
          f"/{cold['commits_checked']} (double-record services: {cold['double_record_services']})")
    print(f"  1 Hz fix (model, quad flash): {PVT_MS_QUAD:.0f} ms = {pvt_pct:.0f} %; TOTAL {out['total_pct']:.0f} %")
    print("  fix wall time with the tick running: " + ", ".join(
        f"{k} evicted lines live {v:.0f} ms" for k, v in wall.items()))
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--seconds", type=float, default=2.5, help="seconds of host run to record")
    ap.add_argument("--json", default=str(G.BUILD.parent / "cycles.json"))
    ap.add_argument("--channels", default="",
                    help="e.g. 6,7,8,10: one case per channel count on the 10-satellite sky (Wettzell, t0 77100 s, "
                         "3 deg mask: the carrier CPU budget, docs/CARRIER_BRINGUP.md) instead of the two default cases")
    a = ap.parse_args(argv)
    from glonass import scenario as sc
    from glonass.rinex_nav import read_glonass_nav

    t0 = time.perf_counter()
    elf = build_bench()
    hdr, ephs = read_glonass_nav(REPO / "tests" / "data" / "glonass_brdc_2026263_1815_all.rnx")
    rx = sc.ReceiverSpec(49.1442, 12.8789, 666.0, clock_offset_s=0.37, clock_ppm=0.42)
    cases = [("wettzell-6", 76198.2, 6, 11), ("wettzell-9", 76190.0, 9, 7)]
    extra = {}
    if a.channels:
        import math

        rx = sc.ReceiverSpec(49.1442, 12.8789, 666.0, clock_offset_s=0.37, clock_ppm=0.42, elevation_mask_deg=3.0)
        cases = [(f"wettzell10-{n}", 77100.0, n, 11) for n in (int(x) for x in a.channels.split(","))]
        # 45-47 dB-Hz: every satellite above the cold search's CFAR threshold (the tick's cost does not depend on it)
        extra = {"cn0_model": lambda el: 45.0 + 2.0 * math.sin(math.radians(max(0.0, el)))}
    results = []
    for name, t_0, nmax, seed in cases:
        scn = sc.build_scenario(sc.ScenarioSpec(receiver=rx, t0_s=t_0, date=dt.date(2026, 9, 20),
                                                duration_s=a.seconds + 0.5, ephemerides=ephs,
                                                tau_c_s=hdr.tau_c_s, seed=seed, max_channels=nmax, **extra))
        run = host_records(scn, a.seconds)
        glsc = sc.scenario_to_bytes(scn)
        warm = measure(elf, run, glsc, flush=False)
        cold = measure(elf, run, glsc, flush=True)
        results.append(report(name, warm, cold))
    Path(a.json).write_text(json.dumps({"elf": str(elf), "results": results,
                                        "wall_s": time.perf_counter() - t0}, indent=1), encoding="utf-8")
    print(f"\n{a.json} ({time.perf_counter() - t0:.0f} s)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
