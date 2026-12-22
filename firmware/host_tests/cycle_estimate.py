"""Measured cycle estimate for the nav slow path (ephemeris + PVT + NMEA) on the VexRiscv, rv32im,
no FPU.

    python firmware/host_tests/cycle_estimate.py [--sats 8] [--json out.json]

Nothing here runs on hardware, but nothing is a static count either: firmware/lib/nav is
cross-compiled for rv32im (-Os, newlib libm + libgcc soft double, -fstack-usage) together with
nav_bench.c and the RK4 kernel of rk4_kernel.c, and the ELF is *executed* by rv32sim.py with the SoC's
caches modelled (4 KiB direct-mapped I-cache and D-cache, 32-byte lines, as gateware/litex/soc.py).
The simulator's cycle model (1 cycle/instruction, +3 per taken branch, +1 load-use, +1 mul, +33 div,
+29 per cache miss from block RAM) is then calibrated on that kernel, which was timed on hardware: an
earlier development board with the same CPU, clock and caches, its code in block RAM and in SPI flash.
The simulator links and runs the kernel too (its result matches the board's checksum word):

    cycles_bram  = a * core_cycles + k * imisses * 29        + dmisses * 29
    cycles_flash = a * core_cycles + k * imisses * miss_flash + dmisses * 29

Two unknowns, solved from two board timings of the same warm kernel step -- 65,844 cycles from
BRAM and 840,861 from flash at 12 MHz (miss_flash = 1090 cycles there, 568 at 24 MHz: 1 KiB of
straight-line code run cold from flash took 35,136 / 18,442 cycles for its 32 lines, minus 269
warm): the difference gives the kernel's real miss count m = 731 per step, then
a = (65,844 - 731 x 29) / core_sim = 0.69 (VexRiscv 'standard' predicts branches; the model's flat
3-cycle taken-branch penalty is pessimistic) and k = m / imisses_sim = 0.68 (a direct-mapped
cache's conflict misses depend on where the linker put each function; this ELF is not laid out
like the board image, and k is the best available correction -- it is applied to the nav code
too, whose layout in the real firmware image is yet another one).  The two remaining board
points check the fit: flash at 24 MHz predicted 459k vs 468k measured (-1.8%), and the cold BRAM step
68.1k vs 68.4k (-0.4%).  Sensitivity: 21 cycles per BRAM refill (the straight-line code's figure)
instead of 29 moves the fit to a = 0.78 and the cold-fix BRAM total by -4%.

The "flash" columns are that board's flash.  The carrier refills a cache line faster: 377 cycles from its
flash in the XIP fallback, less from the SDRAM of the primary image (docs/CARRIER_BRINGUP.md "CPU budget").

Measured per epoch (real IGS ephemerides, Wettzell, 10 min from tb, N satellites): the cold fix
(pvt_solve, Earth-centre start), the two warm starts (x0 = last fix, with and without the coarse
phase) and the real 1 Hz steady state (pvt_solve_prop: incremental RK4 + x0 + skip_coarse), plus
nav_report_fix + nmea_epoch; also the stack high-water mark (the stack is pre-filled with a pattern)
and the -fstack-usage static frames.  Every "per fix" measurement starts with cold caches: the
tracking loop runs in between and owns the caches.  Results are checked against the host DLL
(same ECEF to the bit) so the numbers belong to a correct solve.
"""
from __future__ import annotations

import ctypes as C
import json
import math
import re
import struct
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(REPO))
import build_nav_dll as b  # noqa: E402
import fwnav as F  # noqa: E402
import rv32sim  # noqa: E402

CPU_HZ = 48e6
BUDGET_MS = 300.0
BOARD = {  # measured on an earlier development board: the same VexRiscv at 48 MHz, 4 KiB caches
    "rk4_step_bram": 65844,      # rk4_glonass, 30 s step, warm (average of 10 after a warm-up step)
    "rk4_cold_bram": 68375,      # first step after an I-cache flush
    "rk4_step_flash12": 840861,  # same, code executing in place from SPI flash, 12 MHz flash clock
    "rk4_step_flash24": 467621,  # 24 MHz flash clock (div=2 row)
    "miss_bram": 29,             # I-cache refill from block RAM
    "miss_flash12": (35136 - 269) // 32,  # 1090: 1 KiB of straight-line code, cold - warm, 32 lines
    "miss_flash24": (18442 - 269) // 32,  # 568
}
KERNEL_X0 = ([-14081.752701, 18358.958252, 10861.302124, -1.02576358, 1.08672147, -3.15985936],
             [-2.79396772e-9, 3.72529030e-9, 1.86264515e-9])  # the state the kernel started from
KERNEL_CHK = 0xF01DE78F  # dbits(x[0]) ^ dbits(x[5]) after 1 + 10 steps, printed by the board
STACK_FILL_BYTES = 64 * 1024
ICACHE_SETS = 128  # 4 KiB / 32 B
DCACHE_SETS = 128

OUT = b.OUT_DIR / "rv_nav"


# --------------------------------------------------------------------------------------------
# build
# --------------------------------------------------------------------------------------------
def build_bench_elf(force: bool = False) -> Path:
    """rv32im/ilp32 -Os ELF of the nav library + nav_bench.c + the calibration kernel, with .su files."""
    OUT.mkdir(parents=True, exist_ok=True)
    elf = OUT / "nav_bench.elf"
    srcs = [b.NAV_DIR / s for s in b.LIB_SOURCES] + [HERE / "nav_bench.c", HERE / "rk4_kernel.c"]
    deps = srcs + sorted(b.NAV_DIR.glob("*.h")) + [HERE / "nav_bench.ld", HERE / "rk4_kernel.h"]
    if not force and elf.exists() and all(d.stat().st_mtime < elf.stat().st_mtime for d in deps):
        return elf
    if not b.RISCV_GCC.exists():
        raise FileNotFoundError(b.RISCV_GCC)
    base = [str(b.RISCV_GCC), "-march=rv32im", "-mabi=ilp32", "-Os", "-ffreestanding", "-fno-builtin-printf",
            "-fstack-usage", "-I", str(b.NAV_DIR)]
    objs = []
    for s in srcs:
        obj = OUT / (s.stem + ".o")
        flags = ["-std=c99", "-Wall"] if s.parent == b.NAV_DIR else []
        b._run(base + flags + ["-c", str(s), "-o", str(obj)])
        objs.append(obj)
    b._run([str(b.RISCV_GCC), "-march=rv32im", "-mabi=ilp32", "-nostartfiles", "-T", str(HERE / "nav_bench.ld")]
           + [str(o) for o in objs] + ["-o", str(elf), "-lm", "-lc", "-lgcc"])
    return elf


def static_frames() -> dict[str, int]:
    """-fstack-usage frames (bytes) of the nav functions, from the .su files next to the objects."""
    frames: dict[str, int] = {}
    for su in OUT.glob("*.su"):
        for ln in su.read_text(encoding="utf-8", errors="replace").splitlines():
            m = re.match(r"^.*?:\d+:\d+:(\S+)\s+(\d+)\s+(\w+)", ln)
            if m:
                frames[m.group(1)] = int(m.group(2))
    return frames


# --------------------------------------------------------------------------------------------
# simulator helpers
# --------------------------------------------------------------------------------------------
class Bench:
    def __init__(self, elf: Path, cache: bool = True):
        self.sim = rv32sim.RV32Sim(elf, b.RISCV_NM, icache_sets=ICACHE_SETS if cache else 0,
                                   dcache_sets=DCACHE_SETS if cache else 0)
        sizes = self.sim.read_words(self.sim.sym("bench_sizes"), 9)
        host = [C.sizeof(s) for s in (F.PvtObs, F.GloEph, F.PvtConfig, F.PvtSolution, F.NmeaFix, F.ReportSat,
                                      F.GloProp, F.PvtSatInfo)] + [9 * 8]
        assert sizes == host, f"target struct sizes {sizes} != host mirrors {host}: raw copies would be invalid"

    def put(self, sym: str, obj) -> None:
        raw = bytes(obj)
        off = self.sim.sym(sym) - self.sim.base
        self.sim.mem[off:off + len(raw)] = raw

    def get(self, sym: str, ctype):
        off = self.sim.sym(sym) - self.sim.base
        return ctype.from_buffer_copy(bytes(self.sim.mem[off:off + C.sizeof(ctype)]))

    def put_double(self, sym: str, v: float) -> None:
        self.put(sym, C.c_double(v))

    def stack_fill(self) -> None:
        top = self.sim.stack_top - self.sim.base
        self.sim.mem[top - STACK_FILL_BYTES:top + 16] = b"\xa5" * (STACK_FILL_BYTES + 16)

    def stack_high_water(self) -> int:
        top = self.sim.stack_top - self.sim.base
        region = self.sim.mem[top - STACK_FILL_BYTES:top]
        for i, byte in enumerate(region):
            if byte != 0xA5:
                return STACK_FILL_BYTES - i
        return 0

    def run(self, entry: str, cold: bool, max_instr: int = 400_000_000) -> dict:
        """Call an entry point; cold = caches flushed first.  Returns the simulator stats."""
        if cold:
            self.sim.flush_caches()
        st = self.sim.call(entry, max_instr=max_instr)
        assert self.sim.pc == rv32sim.RV32Sim.SENTINEL, f"{entry} did not return normally"
        d = st.as_dict()
        d.setdefault("core_cycles", d["cycles"])
        d.setdefault("imisses", 0)
        d.setdefault("dmisses", 0)
        return d


def dbits(d: float) -> int:
    lo, hi = struct.unpack("<II", struct.pack("<d", d))
    return lo ^ hi


# --------------------------------------------------------------------------------------------
# the epoch (same as the reference vectors' Wettzell case, 10 min from tb)
# --------------------------------------------------------------------------------------------
def make_epoch(n_sats: int):
    from glonass import pvt
    from glonass.rinex_nav import read_glonass_nav

    L = F.lib()
    ephall = read_glonass_nav(REPO / "tests" / "data" / "glonass_brdc_2026263_1815_all.rnx")[1]
    t_true = 77100.0  # 10 min after the 18:15 UTC records' tb (76500 s)
    site = pvt.geodetic_to_ecef(math.radians(49.1442), math.radians(12.8789), 666.0)
    ephs = {s: pvt.select_ephemeris(ephall, s, t_true) for s in {e.slot for e in ephall}}
    epoch = pvt.synthesize_observations(ephs, site, t_true, rx_clock_bias_s=1e-4, elevation_mask_deg=10.0)
    obs_py = sorted(epoch.observations, key=lambda o: -epoch.truth[o.slot]["el_deg"])[:n_sats]
    assert len(obs_py) == n_sats, f"only {len(obs_py)} satellites above the mask"
    day = L.glo_ymd_to_day(2026, 9, 20)
    obs_c = [F.obs_from_py(o) for o in obs_py]
    eph_c = [F.eph_from_py(ephs[o.slot]) for o in obs_py]
    for e in eph_c:
        e.day = day
    cfg = F.PvtConfig()
    L.pvt_config_default(cfg)
    return {"obs": obs_c, "eph": eph_c, "cfg": cfg, "t_rx": epoch.receiver_time_s, "day": day, "site": site,
            "t_true": t_true}


# --------------------------------------------------------------------------------------------
# estimate
# --------------------------------------------------------------------------------------------
def estimate(n_sats: int = 8, cache: bool = True, verbose: bool = False) -> dict:
    t_wall = time.time()
    elf = build_bench_elf()
    bench = Bench(elf, cache)
    L = F.lib()
    ep = make_epoch(n_sats)
    obs_c, eph_c, cfg = ep["obs"], ep["eph"], ep["cfg"]

    def log(msg):
        if verbose:
            print(msg, file=sys.stderr)

    # ---- 1. calibration on the kernel timed on hardware -------------------------------------------
    bench.put("bench_kernel", (C.c_double * 9)(*KERNEL_X0[0], *KERNEL_X0[1]))
    k_cold = bench.run("bench_kernel_step", cold=True)
    steps = [bench.run("bench_kernel_step", cold=False) for _ in range(10)]
    xs = bench.get("bench_kernel", C.c_double * 9)
    chk = dbits(xs[0]) ^ dbits(xs[5])
    k_warm = {k: sum(s[k] for s in steps) / 10.0 for k in ("cycles", "core_cycles", "imisses", "dmisses", "instructions")}
    # two-point calibration (see the module docstring): real misses m from BRAM vs flash@12 timings
    m_real = (BOARD["rk4_step_flash12"] - BOARD["rk4_step_bram"]) / (BOARD["miss_flash12"] - BOARD["miss_bram"])
    a = (BOARD["rk4_step_bram"] - m_real * BOARD["miss_bram"]) / k_warm["core_cycles"]
    k = m_real / k_warm["imisses"]
    pred24 = a * k_warm["core_cycles"] + m_real * BOARD["miss_flash24"]
    pred_cold = a * k_cold["core_cycles"] + k * k_cold["imisses"] * BOARD["miss_bram"] + k_cold["dmisses"] * BOARD["miss_bram"]
    calibration = {
        "kernel_chk_ok": chk == KERNEL_CHK, "kernel_chk": "%08x" % chk,
        "sim_warm_step": k_warm, "sim_cold_step": k_cold,
        "real_misses_per_warm_step": m_real, "a_core_scale": a, "k_imiss_scale": k,
        "flash24_step_predicted_vs_measured": [pred24, BOARD["rk4_step_flash24"]],
        "bram_cold_step_predicted_vs_measured": [pred_cold, BOARD["rk4_cold_bram"]],
    }
    log(f"calibration: a = {a:.3f}, k = {k:.3f}, checks flash24 {pred24 / BOARD['rk4_step_flash24']:.3f}, "
        f"cold {pred_cold / BOARD['rk4_cold_bram']:.3f}")

    def ms(d: dict, kk: float = k) -> dict:
        core = a * d["core_cycles"] + d["dmisses"] * BOARD["miss_bram"]
        return {"bram": (core + kk * d["imisses"] * BOARD["miss_bram"]) / CPU_HZ * 1e3,
                "flash24": (core + kk * d["imisses"] * BOARD["miss_flash24"]) / CPU_HZ * 1e3,
                "flash12": (core + kk * d["imisses"] * BOARD["miss_flash12"]) / CPU_HZ * 1e3}

    def rec(d: dict, **extra) -> dict:
        r = {key: d[key] for key in ("instructions", "cycles", "core_cycles", "imisses", "dmisses", "icache_lines") if key in d}
        r["ms"] = ms(d)
        r["ms_uncorrected_misses"] = ms(d, 1.0)  # k = 1: every simulated miss taken at face value (pessimistic)
        r["ms_core_only"] = {"bram": a * d["core_cycles"] / CPU_HZ * 1e3}  # no misses at all (optimistic)
        r.update(extra)
        return r

    meas: dict[str, dict] = {}

    # ---- 2. glo_rk4_step (60 s) and glo_sat_state from tb, warm ----------------------------
    e0 = eph_c[0]
    bench.put("bench_state", (C.c_double * 6)(*list(e0.pos), *list(e0.vel)))
    bench.put("bench_acc", (C.c_double * 3)(*list(e0.acc)))
    bench.put_double("bench_h", 60.0)
    bench.run("bench_rk4_step", cold=True)
    bench.put("bench_state", (C.c_double * 6)(*list(e0.pos), *list(e0.vel)))
    d = bench.run("bench_rk4_step", cold=False)
    s_host = (C.c_double * 6)(*list(e0.pos), *list(e0.vel))
    L.glo_rk4_step(s_host, (C.c_double * 3)(*list(e0.acc)), 60.0)
    s_tgt = bench.get("bench_state", C.c_double * 6)
    meas["glo_rk4_step_60s_warm"] = rec(d, max_diff_vs_host=max(abs(x - y) for x, y in zip(s_tgt, s_host)))

    bench.put("bench_eph", (F.GloEph * n_sats)(*eph_c))
    bench.put("bench_cfg", cfg)
    bench.put("bench_n", C.c_uint32(n_sats))
    bench.put_double("bench_t", ep["t_true"])
    bench.run("bench_sat_state", cold=True)
    d = bench.run("bench_sat_state", cold=False)
    meas["glo_sat_state_10min_1sat_warm"] = rec(d)

    # ---- 3. cold fix ---------------------------------------------------------------------------
    sol_host = F.solve(obs_c, eph_c, ep["t_rx"], ep["day"], cfg)
    assert sol_host.status == 0, sol_host.status
    bench.put("bench_obs", (F.PvtObs * n_sats)(*obs_c))
    bench.put_double("bench_t_rx", ep["t_rx"])
    bench.put("bench_day", C.c_int32(ep["day"]))

    def solve(entry: str, config: F.PvtConfig) -> tuple[dict, F.PvtSolution]:
        bench.put("bench_cfg", config)
        bench.stack_fill()
        dd = bench.run(entry, cold=True)
        sol = bench.get("bench_sol", F.PvtSolution)
        status = bench.get("bench_status", C.c_int32).value
        assert status == 0 and sol.status == 0, (entry, status)
        dd["stack_high_water"] = bench.stack_high_water()
        return dd, sol

    t0 = time.time()
    d, sol = solve("bench_solve", cfg)
    log(f"cold solve simulated in {time.time() - t0:.1f} s")
    err_host = math.dist(list(sol_host.ecef_m), ep["site"])
    meas["cold_fix_pvt_solve"] = rec(d, iterations=sol.iterations, stack_high_water=d["stack_high_water"],
                                     fix_error_m=math.dist(list(sol.ecef_m), ep["site"]), host_fix_error_m=err_host,
                                     target_minus_host_m=math.dist(list(sol.ecef_m), list(sol_host.ecef_m)))
    assert meas["cold_fix_pvt_solve"]["target_minus_host_m"] < 1e-6

    # ---- 4. warm starts: x0 = last fix, reference behaviour and skip_coarse ------------------------
    cfg_w = F.PvtConfig.from_buffer_copy(cfg)
    cfg_w.has_x0 = 1
    for i in range(3):
        cfg_w.x0[i] = sol_host.ecef_m[i]
    d, sol = solve("bench_solve", cfg_w)
    meas["warm_x0_coarse_and_fine"] = rec(d, iterations=sol.iterations, stack_high_water=d["stack_high_water"],
                                          vs_cold_m=math.dist(list(sol.ecef_m), list(sol_host.ecef_m)))
    cfg_s = F.PvtConfig.from_buffer_copy(cfg_w)
    cfg_s.skip_coarse = 1
    d, sol = solve("bench_solve", cfg_s)
    meas["warm_x0_skip_coarse"] = rec(d, iterations=sol.iterations, stack_high_water=d["stack_high_water"],
                                      vs_cold_m=math.dist(list(sol.ecef_m), list(sol_host.ecef_m)))

    # ---- 5. steady state: propagators primed at the previous fix, x0 + skip_coarse ---------------
    bench.put_double("bench_t", ep["t_true"] - 1.0 - 0.07)  # previous epoch's transmit times
    bench.run("bench_prop_prime", cold=True)
    d, sol = solve("bench_solve_prop", cfg_s)
    meas["steady_state_pvt_solve_prop"] = rec(d, iterations=sol.iterations, stack_high_water=d["stack_high_water"],
                                              vs_cold_m=math.dist(list(sol.ecef_m), list(sol_host.ecef_m)))
    bench.put_double("bench_t", ep["t_true"] + 1.0)
    d = bench.run("bench_sat_state_incr", cold=False)
    meas["glo_sat_state_incremental_1s_warm"] = rec(d)

    # ---- 6. nav_report_fix + nmea_epoch on the cold solution -----------------------------------------
    solve("bench_solve", cfg)
    view = (F.ReportSat * n_sats)(*[F.ReportSat(o.slot, 1, 45.0) for o in obs_c])
    bench.put("bench_view", view)
    bench.stack_fill()
    d = bench.run("bench_report", cold=True)
    n = bench.get("bench_nmea_len", C.c_int32).value
    off = bench.sim.sym("bench_nmea") - bench.sim.base
    text = bytes(bench.sim.mem[off:off + n]).decode("ascii")
    fix_host = F.NmeaFix()
    L.nav_report_fix(sol_host, ep["day"], 0.0, view, n_sats, fix_host)
    buf = C.create_string_buffer(1024)
    n_host = L.nmea_epoch(fix_host, buf, 1024)
    text_host = buf.raw[:n_host].decode("ascii")
    meas["nav_report_and_nmea_epoch"] = rec(d, bytes=n, stack_high_water=bench.stack_high_water(),
                                            same_as_host=text == text_host)

    # ---- 7. stack frames ------------------------------------------------------------------------------
    frames = static_frames()
    stack = {"high_water_cold_fix": meas["cold_fix_pvt_solve"]["stack_high_water"],
             "high_water_steady_state": meas["steady_state_pvt_solve_prop"]["stack_high_water"],
             "high_water_report": meas["nav_report_and_nmea_epoch"]["stack_high_water"],
             "static_frames": {k: frames[k] for k in ("pvt_solve_prop", "pvt_solve", "normal_solve", "evaluate",
                                                      "glo_rk4_step", "glo_sat_state", "nav_report_fix", "nmea_epoch")
                               if k in frames}}

    # ---- 8. table --------------------------------------------------------------------------------------
    m = meas
    steady = m["steady_state_pvt_solve_prop"]["ms"]
    report = m["nav_report_and_nmea_epoch"]["ms"]
    rows = [
        ("RK4 kernel, 30 s step, warm (calibration)", ms({**k_warm})),
        ("glo_rk4_step, 60 s, warm", m["glo_rk4_step_60s_warm"]["ms"]),
        (f"glo_sat_state from tb (10 min), 1 satellite", m["glo_sat_state_10min_1sat_warm"]["ms"]),
        (f"COLD FIX pvt_solve, {n_sats} sats, {m['cold_fix_pvt_solve']['iterations']} it", m["cold_fix_pvt_solve"]["ms"]),
        (f"warm x0, coarse+fine (reference), {m['warm_x0_coarse_and_fine']['iterations']} it",
         m["warm_x0_coarse_and_fine"]["ms"]),
        (f"warm x0, skip_coarse, {m['warm_x0_skip_coarse']['iterations']} it", m["warm_x0_skip_coarse"]["ms"]),
        (f"STEADY STATE pvt_solve_prop (incremental RK4 + x0 + skip_coarse), "
         f"{m['steady_state_pvt_solve_prop']['iterations']} it", steady),
        ("glo_sat_state_incremental, +1 s, 1 satellite", m["glo_sat_state_incremental_1s_warm"]["ms"]),
        ("nav_report_fix + nmea_epoch", report),
        ("1 Hz STEADY STATE incl. NMEA", {k: steady[k] + report[k] for k in steady}),
    ]
    result = {
        "board": BOARD, "cache_modelled": cache, "calibration": calibration,
        "epoch": {"n_sats": n_sats, "t_true": ep["t_true"], "site": "Wettzell 49.1442N 12.8789E 666 m",
                  "iterations_cold": m["cold_fix_pvt_solve"]["iterations"]},
        "measurements": meas, "stack": stack,
        "table": [{"phase": name, **v} for name, v in rows],
        "cold_fix_ms": m["cold_fix_pvt_solve"]["ms"],
        "steady_state_ms": rows[-1][1],
        "budget_ms": BUDGET_MS,
        "wall_s": time.time() - t_wall,
    }
    return result


def fmt(r: dict) -> str:
    c = r["calibration"]
    w = c["sim_warm_step"]
    lines = [
        f"nav slow path on rv32im, {r['epoch']['n_sats']} satellites ({r['epoch']['site']}), caches "
        f"{'modelled (4 KiB I + 4 KiB D, direct-mapped)' if r['cache_modelled'] else 'NOT modelled'}",
        f"calibration on the RK4 kernel timed on hardware: sim {w['instructions']:.0f} instr, "
        f"{w['core_cycles']:.0f} core cycles, {w['imisses']:.0f} I-miss / {w['dmisses']:.0f} D-miss per warm step; "
        f"board {r['board']['rk4_step_bram']} cycles BRAM / {r['board']['rk4_step_flash12']} flash@12 -> real misses "
        f"{c['real_misses_per_warm_step']:.0f}, a = {c['a_core_scale']:.3f}, k = {c['k_imiss_scale']:.3f}; kernel result "
        f"{'matches' if c['kernel_chk_ok'] else 'DIFFERS FROM'} the board's checksum",
        "  checks (predicted / measured): flash@24 warm step %.0f / %d, cold BRAM step %.0f / %d"
        % (*c["flash24_step_predicted_vs_measured"], *c["bram_cold_step_predicted_vs_measured"]),
        "",
        f"{'phase':78s} {'BRAM ms':>9s} {'flash@24':>9s} {'flash@12':>9s}",
    ]
    for row in r["table"]:
        lines.append(f"{row['phase']:78s} {row['bram']:9.1f} {row['flash24']:9.1f} {row['flash12']:9.1f}")
    m = r["measurements"]
    cf = m["cold_fix_pvt_solve"]
    lines.append(f"bounds for the cold fix from BRAM: core only {cf['ms_core_only']['bram']:.0f} ms, "
                 f"all simulated misses {cf['ms_uncorrected_misses']['bram']:.0f} ms")
    lines.append(f"budget {BUDGET_MS:.0f} ms per fix.  cold fix: {m['cold_fix_pvt_solve']['icache_lines']} distinct I-cache "
                 f"lines ({m['cold_fix_pvt_solve']['icache_lines'] * 32 / 1024:.0f} KB of code) against a 4 KiB I-cache, "
                 f"{m['cold_fix_pvt_solve']['imisses']:,} I-misses")
    s = r["stack"]
    lines.append(f"stack high-water: cold fix {s['high_water_cold_fix']} B, steady state {s['high_water_steady_state']} B, "
                 f"report {s['high_water_report']} B; static frames {s['static_frames']}")
    lines.append(f"target vs host DLL: cold fix ECEF differ by {m['cold_fix_pvt_solve']['target_minus_host_m']:.1e} m, "
                 f"NMEA text identical: {m['nav_report_and_nmea_epoch']['same_as_host']}; "
                 f"steady state vs cold fix {m['steady_state_pvt_solve_prop']['vs_cold_m'] * 1e3:.2f} mm "
                 f"({r['wall_s']:.0f} s wall)")
    return "\n".join(lines)


def main(argv):
    n = int(argv[argv.index("--sats") + 1]) if "--sats" in argv else 8
    out = Path(argv[argv.index("--json") + 1]) if "--json" in argv else b.OUT_DIR / "cycle_estimate.json"
    r = estimate(n, cache="--no-cache" not in argv, verbose=True)
    print(fmt(r))
    out.write_text(json.dumps(r, indent=1), encoding="utf-8")
    print("written", out)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
