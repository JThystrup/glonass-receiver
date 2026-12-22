"""The PPS output's firmware side: firmware/gnss/timing.c (clock filter, scheduler, NMEA labels), hal_litex_pps.h
and the PPS core model of firmware/gnss/host/hal_host.c (interface v1.1).

  HAL model    the core model against interface v1.1: LATE by the 48-bit modular rule, the edge on its sample,
               the period re-arm, replace before the edge, OUTPUT_EN and the spurious mid-pulse edge, RUNNING,
               the 48-bit wrap, a delayed arm, a post-hub drop
  hal_litex    hal_litex_pps.h compiled on the host against a mock csr.h (a SoC build generates the real one):
               CSR write order, target bits 63..48 dropped, a torn status / last read retried, the stubs
  filter       timing_measure fed synthetic (sample, UTC) pairs: converges to the truth, refuses an outlier,
               starts again after a run of refusals, the holdover uncertainty is the TCXO model's (10 us after
               ~15 min), and on a simulated TCXO the errors match the predicted sigma
  end to end   the Wettzell scenario with the PPS core model: every edge against the scenario's true UTC(SU)
               second, no edge before the filter is valid, the offset register shifts the edges, each ZDA names
               the second the edge before it marked, the epochs move to the UTC second, the registers, $PGLNS,T
The catalogue's PPS cases (host/fault_catalogue.py pps_*: steering / rebase, holdover, the holdover limit, a
refused solution, a missed arm, LATE arms, a CDC drop) run in the slow tier and the fault matrix.
"""

from __future__ import annotations

import ctypes as C
import math
import os
import struct
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[1]
HOST = REPO / "firmware" / "gnss" / "host"
sys.path.insert(0, str(HOST))

import fault_catalogue as FC  # noqa: E402
import faults as F  # noqa: E402
import gnss_host as G  # noqa: E402
import invariants as I  # noqa: E402

FS = G.FS
M48 = (1 << 48) - 1
TCXO_SF, TCXO_SG = 1.0e-19, 3.95e-19  # timing.c TM_SF / TM_SG
ST_NONE, ST_INIT, ST_VALID = 0, 1, 2
WIDTH = FS // 10


def _need_mingw():
    if not G.MINGW_GCC.exists():
        pytest.skip("mingw-w64 gcc not installed (MINGW_GCC_DIR)")


def _dll():
    _need_mingw()
    L = G.load_dll(G.build_dll())
    u32p, u64p = C.POINTER(C.c_uint32), C.POINTER(C.c_uint64)
    sig = {
        "hal_pps_arm": (None, [C.c_uint64, C.c_uint32, C.c_uint32]),
        "hal_pps_ctrl": (None, [C.c_uint32]),
        "hal_pps_status": (None, [u32p, u64p]),
        "hal_pps_present": (C.c_int, []),
        "timing_reset": (None, []),
        "timing_measure": (C.c_int, [C.c_uint64, C.c_double, C.c_int32, C.c_double, C.c_double, C.c_int,
                                     C.c_double, C.c_double]),
        "timing_label_get": (C.c_int, [C.c_uint64, C.c_void_p]),
        "timing_unc_reg": (C.c_uint32, []),
        "timing_valid": (C.c_int, []),
    }
    for name, (res, args) in sig.items():
        f = getattr(L, name)
        f.restype, f.argtypes = res, args
    return L


# ================================================================================================
# the PPS core model (hal_host.c)
# ================================================================================================
class Core:
    """hal_host.c's PPS model driven directly: the stream position, the HAL calls, the edge log."""

    def __init__(self):
        self.L = _dll()
        self.L.host_pps_present(1)
        self.n = 0

    def at(self, n: int):  # the stream (and the firmware's counter) reached sample n
        self.n = n
        self.L.host_set_sample(n)
        self.L.host_pps_advance(n)

    def arm(self, target: int, width: int = WIDTH, period: int = 0):
        self.L.hal_pps_arm(target & ((1 << 64) - 1), width, period)

    def status(self):
        st, last = C.c_uint32(), C.c_uint64()
        self.L.hal_pps_status(C.byref(st), C.byref(last))
        return st.value, last.value

    def edges(self):
        out = []
        smp, fl, unc = C.c_uint64(), C.c_uint32(), C.c_uint32()
        for i in range(self.L.host_pps_n_edges()):
            self.L.host_pps_edge(i, C.byref(smp), C.byref(fl), C.byref(unc))
            out.append((smp.value, fl.value))
        return out


ARMED, LATE, RUNNING = 1, 2, 4


def test_model_late_rule_is_the_48_bit_modular_one():
    c = Core()
    base = 1_000_000
    c.at(base)
    for target, future in [(base, False), (base - 5, False), (base + 1, True), (base + (1 << 47) - 1, True),
                           (base + (1 << 47), False), (base + (1 << 47) + 1, False)]:
        c.arm(target)
        st, _ = c.status()
        assert bool(st & ARMED) == future and bool(st & LATE) == (not future), (target - base, hex(st))
    assert c.L.host_pps_n_edges() == 0  # a LATE arm makes no pulse


def test_model_edge_on_its_sample_and_period_rearm():
    c = Core()
    c.at(5_000)
    c.arm(5_001 + (0xABCD << 48), width=100, period=19_200_008)  # bits 63..48 are ignored
    for n in (5_000 + 1, 5_000 + 3 * 19_200_008):
        c.at(n)
    e = c.edges()
    assert [s for s, _f in e] == [5_001 + k * 19_200_008 for k in range(3)]
    assert [bool(f & G.PPS_EV_PERIOD) for _s, f in e] == [False, True, True]
    st, last = c.status()
    assert st >> 8 == 3 and last == 5_001 + 2 * 19_200_008 and st & ARMED  # still armed (period)
    assert not any(f & G.PPS_EV_OUT for _s, f in e)  # OUTPUT_EN 0: the pin stayed low


def test_model_rearm_before_the_edge_replaces_the_target():
    c = Core()
    c.at(100)
    c.arm(10_000)
    c.at(5_000)
    c.arm(8_000)          # earlier
    c.at(9_000)
    c.arm(12_000)         # later
    c.at(20_000)
    assert [s for s, _f in c.edges()] == [8_000, 12_000]


def test_model_output_enable_and_the_spurious_mid_pulse_edge():
    c = Core()
    c.at(100)
    c.arm(1_000, width=500, period=10_000)
    c.at(1_200)                       # the pulse is high (1000..1500), the pin held low
    c.L.hal_pps_ctrl(1)               # switched on mid-pulse: the pin rises now, at no target
    c.at(11_200)                      # the next edge with the output on
    e = c.edges()
    assert [(s, bool(f & G.PPS_EV_OUT), bool(f & G.PPS_EV_SPURIOUS)) for s, f in e] == \
        [(1_000, False, False), (1_200, True, True), (11_000, True, False)]
    c.L.hal_pps_ctrl(0)
    c.at(15_000)
    c.L.hal_pps_ctrl(1)               # between pulses: no edge
    assert len(c.edges()) == 3


def test_model_running_bit_and_a_stopped_clock():
    c = Core()
    c.at(10)
    c.arm(1_000)
    assert c.status()[0] & RUNNING
    c.L.host_pps_running(0)
    c.at(5_000)                       # the CLKOUT domain stands still: no count, no edge
    st, _ = c.status()
    assert not st & RUNNING and st & ARMED and not c.edges()
    c.L.host_pps_running(1)
    c.at(6_000)                       # it runs again (and here catches up with g): the edge on its sample
    assert [s for s, _f in c.edges()] == [1_000]


def test_model_48_bit_wrap():
    c = Core()
    n0 = (1 << 48) - 10
    c.at(n0)
    c.arm((1 << 48) + 5)              # = 5 modulo 2^48: future
    st, _ = c.status()
    assert st & ARMED
    c.at((1 << 48) + 100)
    e = c.edges()
    st, last = c.status()
    assert [s for s, _f in e] == [(1 << 48) + 5] and last == 5  # last_hi keeps bits 47..32 only


def test_model_delayed_arm_lands_late():
    c = Core()
    c.at(1_000)
    c.L.host_pps_arm_delay(30_000)
    c.arm(20_000)                     # lands at 31_000: past the target
    c.at(10_000)
    st, _ = c.status()
    assert st & ARMED and not st & LATE  # on its way: ARMED 1, LATE 0 (as pps_gen.v)
    c.at(40_000)
    st, _ = c.status()
    assert st & LATE and not st & ARMED and not c.edges()
    c.L.host_pps_arm_delay(0)
    c.arm(50_000)
    c.at(60_000)
    assert [s for s, _f in c.edges()] == [50_000]


def test_model_post_hub_drop_moves_g_behind_the_hub_count():
    c = Core()
    c.at(1_000)
    c.arm(10_000)                     # meant for g = 10000
    c.L.host_pps_hub_skip(700)        # 700 samples counted by the hub never reached g
    c.at(9_400)                       # g = 9400 = hub 10100: the edge came at hub 10000 = g 9300
    assert [s for s, _f in c.edges()] == [10_000]


# ================================================================================================
# hal_litex_pps.h against a mock csr.h
# ================================================================================================
MOCK = HOST / "mock_csr"
REG = {"target_lo": 0, "target_hi": 1, "width": 2, "period": 3, "ctrl": 4, "arm": 5, "status": 6, "last_lo": 7,
       "last_hi": 8}


def _mock_dll(no_pps: bool):
    _need_mingw()
    out = G.BUILD / ("pps_mock_nopps.dll" if no_pps else "pps_mock.dll")
    srcs = [MOCK / "pps_mock.c", MOCK / "generated" / "csr.h", REPO / "firmware" / "gnss" / "hal_litex_pps.h",
            REPO / "firmware" / "gnss" / "hal.h"]
    if not out.exists() or out.stat().st_mtime < max(p.stat().st_mtime for p in srcs):
        G.BUILD.mkdir(parents=True, exist_ok=True)
        cmd = [str(G.MINGW_GCC), "-std=c99", "-O2", "-Wall", "-Wextra", "-Werror", "-shared", "-static-libgcc",
               f"-I{MOCK}", f"-I{REPO / 'firmware' / 'gnss'}", *(["-DMOCK_NO_PPS"] if no_pps else []),
               "-o", str(out), str(MOCK / "pps_mock.c")]
        r = subprocess.run(cmd, capture_output=True, text=True)
        assert r.returncode == 0, r.stdout + r.stderr
    if hasattr(os, "add_dll_directory"):
        os.add_dll_directory(str(G.MINGW_BIN))
    L = C.CDLL(str(out))
    L.pps_arm.argtypes = [C.c_uint64, C.c_uint32, C.c_uint32]
    L.pps_ctrl.argtypes = [C.c_uint32]
    L.pps_status.argtypes = [C.POINTER(C.c_uint32), C.POINTER(C.c_uint64)]
    if not no_pps:
        L.mock_script.argtypes = [C.c_int, C.POINTER(C.c_uint32), C.c_uint32]
        L.mock_log.argtypes = [C.c_uint32, C.POINTER(C.c_uint32), C.POINTER(C.c_uint32)]
        L.mock_log.restype = C.c_uint32
        L.mock_reads.restype = C.c_uint32
    return L


def _writes(L):
    r, v = C.c_uint32(), C.c_uint32()
    n = L.mock_log(0, C.byref(r), C.byref(v))
    out = []
    for i in range(n):
        L.mock_log(i, C.byref(r), C.byref(v))
        out.append((r.value, v.value))
    return out


def test_hal_litex_arm_writes_the_csrs_in_order():
    L = _mock_dll(False)
    L.mock_reset()
    assert L.pps_present() == 1
    L.pps_arm((0xBEEF << 48) | (0x1234 << 32) | 0x89ABCDEF, 1_920_000, 19_200_008)
    assert _writes(L) == [(REG["target_lo"], 0x89ABCDEF), (REG["target_hi"], 0x1234), (REG["width"], 1_920_000),
                          (REG["period"], 19_200_008), (REG["arm"], 1)]  # the arm write last: it latches
    L.mock_reset()
    L.pps_ctrl(0xFFFFFFFF)
    assert _writes(L) == [(REG["ctrl"], 3)]  # OUTPUT_EN | INVERT only


def test_hal_litex_status_read_is_consistent_across_an_edge():
    L = _mock_dll(False)
    L.mock_reset()

    def script(name, vals):
        a = (C.c_uint32 * len(vals))(*vals)
        L.mock_script(REG[name], a, len(vals))

    # an edge lands between the first status read and the last_* reads: FIRED 7 -> 8, last moves on
    script("status", [7 << 8 | 5, 8 << 8 | 5, 8 << 8 | 5, 8 << 8 | 5])
    script("last_hi", [0xFFFF_0001, 0xFFFF_0001])
    script("last_lo", [0x2222_0000, 0x2222_0000])
    st, last = C.c_uint32(), C.c_uint64()
    L.pps_status(C.byref(st), C.byref(last))
    assert st.value >> 8 == 8 and last.value == (1 << 32) | 0x2222_0000  # last_hi bits 47..32 only
    assert L.mock_reads() == 10  # read twice: the first pass saw FIRED change


def test_hal_litex_without_the_core_builds_stubs():
    L = _mock_dll(True)
    assert L.pps_present() == 0
    L.pps_arm(123, 4, 5)
    L.pps_ctrl(1)
    st, last = C.c_uint32(7), C.c_uint64(7)
    L.pps_status(C.byref(st), C.byref(last))
    assert st.value == 0 and last.value == 0


# ================================================================================================
# the clock filter (timing.c) on synthetic measurements
# ================================================================================================
class TimingLabel(C.Structure):  # timing_label_t (firmware/gnss/timing.h)
    _fields_ = [("utc_cs", C.c_uint32), ("year", C.c_uint16), ("month", C.c_uint8), ("day", C.c_uint8),
                ("has_date", C.c_uint8)]


class Clock:
    """A receiver clock against UTC(SU) and the filter fed one solution per epoch.  The counter runs at
    fs (1 + eps + y) (y: the TCXO's frequency noise, a random walk of intensity sg; sf: white frequency noise
    as a phase random walk); x is its accumulated phase error (s).  Epochs on the counter's 1 s grid from
    10 s, as fix.c's; UTC second u0 falls on sample 0."""

    def __init__(self, eps=0.42e-6, u0=65_398.2, seed=1, sf=0.0, sg=0.0):
        self.L = _dll()
        self.L.timing_reset()
        self.eps, self.u0, self.sf, self.sg = eps, u0, sf, sg
        self.rng = np.random.default_rng(seed)
        self.k, self.x, self.y = 0, 0.0, 0.0

    def n(self) -> int:
        return (10 + self.k) * FS

    def u_true(self, n: float) -> float:
        """True UTC (s of day) at counter sample n, with the clock's present phase error."""
        return self.u0 + n / (FS * (1.0 + self.eps)) - self.x

    def step(self):
        if self.sg:
            self.y += self.rng.normal(0.0, math.sqrt(self.sg))
        if self.sf:
            self.x += self.rng.normal(0.0, math.sqrt(self.sf))
        self.x += self.y
        self.k += 1

    def measure(self, err_s=0.0, sigma=150e-9, sigma_d=3e-9, noise=True):
        n = self.n()
        u = self.u_true(n) + err_s + (self.rng.normal(0.0, sigma) if noise else 0.0)
        d = self.eps + self.y + (self.rng.normal(0.0, sigma_d) if noise else 0.0)
        return self.L.timing_measure(n, (u + 10_800.0) % 86_400.0, 11_220, 0.0, sigma, 1, d, sigma_d)

    def state(self):
        o = (C.c_double * 20)()
        self.L.host_timing_get(o)
        return dict(zip(G.TIMING_FIELDS, list(o)))

    def pred_error_ns(self) -> float:
        """The predicted sample of UTC second ref_s, as a time error against the truth (ns, + = late)."""
        s = self.state()
        return (self.u_true(s["ref_n"] + s["x0"]) - s["ref_s"]) * 1e9

    def unc_at(self, n: int):
        """The uncertainty register after labelling epoch n, and the label (has_time: the filter labels it)."""
        f = TimingLabel()
        has_time = self.L.timing_label_get(n, C.byref(f))
        return self.L.timing_unc_reg(), SimpleNamespace(has_time=bool(has_time), has_date=bool(f.has_date),
                                                        year=f.year, month=f.month, day=f.day, utc_cs=f.utc_cs)


def _converged(c: Clock, epochs: int):
    for _ in range(epochs):
        c.measure()
        c.step()


def test_filter_converges_to_the_truth():
    c = Clock()
    states = []
    for _ in range(60):
        assert c.measure() == 1
        states.append(c.state()["state"])
        c.step()
    assert states[:3] == [ST_INIT, ST_INIT, ST_VALID]
    s = c.state()
    assert abs(s["x1"] / FS - 0.42e-6) < 2e-9                     # drift within 2 ppb
    assert abs(c.pred_error_ns()) < 60.0                          # the UTC second within 60 ns
    unc, f = c.unc_at(c.n())
    assert 5 < unc < 60 and f.has_time and f.has_date and (f.year, f.month, f.day) == (2026, 9, 20)
    assert f.utc_cs % 100 == 20                                   # epoch 0.2 s after the second (u0 = .2)


def test_filter_gate_refuses_an_outlier_and_restarts_after_a_run():
    c = Clock()
    _converged(c, 20)
    before = c.pred_error_ns()
    assert c.measure(err_s=3e-6) == 0                             # a 3 us common-mode error: refused
    s = c.state()
    assert s["rejects"] == 1 and s["rej_run"] == 1 and s["state"] == ST_VALID
    assert abs(c.pred_error_ns() - before) < 20.0                 # and not applied
    c.step()
    assert c.measure() == 1 and c.state()["rej_run"] == 0         # the next good one is taken
    for _ in range(8):                                            # a lasting 5 us step: the filter is wrong
        c.step()
        c.measure(err_s=5e-6)
    s = c.state()
    assert s["state"] == ST_INIT and s["n_acc"] == 1 and s["rejects"] == 9  # started again from the 8th
    for _ in range(2):
        c.step()
        c.measure(err_s=5e-6)
    # (+5 us in the solutions: UTC comes 5 us earlier in the counter than the truth says)
    assert c.state()["state"] == ST_VALID and abs(c.pred_error_ns() + 5000.0) < 200.0


def test_filter_initialisation_needs_consistent_solutions():
    """While initialising, a solution the gate refuses starts the filter again from it: valid only after
    GNSS_TIME_INIT_N mutually consistent ones (a bad first solution costs two epochs, not eight)."""
    c = Clock()
    c.measure(err_s=20e-6)        # a bad first solution
    c.step()
    assert c.measure() == 0 and c.state()["state"] == ST_INIT and c.state()["n_acc"] == 1
    for _ in range(2):
        c.step()
        c.measure()
    assert c.state()["state"] == ST_VALID and abs(c.pred_error_ns()) < 300.0


def test_filter_holdover_uncertainty_is_the_tcxo_model():
    c = Clock()
    _converged(c, 300)
    s = c.state()

    def model_ns(k):
        v = s["p00"] + 2 * k * s["p01"] + k * k * s["p11"] + FS * FS * (TCXO_SF * k + TCXO_SG * k ** 3 / 3.0)
        return math.sqrt(v) / FS * 1e9

    for t in (1.0, 60.0, 600.0, 3000.0):
        n = int(s["ref_n"] + s["x0"] + t * (FS + s["x1"]))
        k = (n - s["ref_n"] - s["x0"]) / (FS + s["x1"])
        unc, f = c.unc_at(n)
        assert f.has_time and abs(unc - model_ns(k)) <= 1.0 + 1e-3 * model_ns(k), (t, unc, model_ns(k))

    def crossing(limit):
        lo, hi = 1.0, 50_000.0
        for _ in range(60):
            mid = 0.5 * (lo + hi)
            lo, hi = (mid, hi) if model_ns(mid) < limit else (lo, mid)
        return lo
    # the 10 us default limit is reached after ~15 min of holdover, the 100 us validity after ~70 min
    assert 600.0 < crossing(10_000) < 1500.0 and 3000.0 < crossing(100_000) < 6000.0
    n = int(s["ref_n"] + s["x0"] + 1.1 * crossing(100_000) * (FS + s["x1"]))
    assert not c.unc_at(n)[1].has_time                            # expired: no time label


def test_filter_errors_match_the_predicted_sigma_on_a_simulated_tcxo():
    """A TCXO with the model's own noise (timing.c's Sf / Sg) and 150 ns solutions: after 100 s the predicted
    time of each UTC second scatters as the filter says (normalised RMS within 0.6 .. 1.6 over 1100 epochs)."""
    c = Clock(sf=TCXO_SF, sg=TCXO_SG, seed=7)
    z = []
    for i in range(1200):
        c.measure()
        if i >= 100:
            s = c.state()
            unc, _f = c.unc_at(int(s["ref_n"]))
            z.append(c.pred_error_ns() / max(unc, 1))
        c.step()
    rms = float(np.sqrt(np.mean(np.square(z))))
    assert 0.6 < rms < 1.6, rms


# ================================================================================================
# end to end: the Wettzell scenario with the PPS core model
# ================================================================================================
OFFSET_AT, OFFSET_NS = 15.4, 1500
E2E_S = 18.5


@pytest.fixture(scope="module")
def e2e():
    _need_mingw()
    scn = FC.build_scenario("wtzr6", E2E_S + 0.5)
    h = G.HostHarness(FC.sc.scenario_to_bytes(scn), strict=False, pps=True)
    act = FC._reg_write(OFFSET_AT, 0x5D, OFFSET_NS)
    h.run_until(E2E_S, on_step=act)
    regs = {}
    start = len(h.tx)
    for a in range(0x5C, 0x64):
        h.send(G.frame(0x03, bytes([a])))
    h.run_ms(30)
    for t, p in G.split_uart(bytes(h.tx[start:]))[1]:
        if t == 0x83:
            regs[p[0]] = struct.unpack_from("<I", p, 1)[0]
    lines = I.uart_split(bytes(h.tx))[0]
    return {"h": h, "scn": scn, "regs": regs, "lines": lines}


def _graded(e2e):
    """Pin edges with their error against the true UTC second + the offset in force (ns)."""
    rows = []
    for r in I.pps_edges_graded(e2e["h"], e2e["scn"], 0.0):
        if r["out"]:
            off = OFFSET_NS if r["t"] > OFFSET_AT + 0.1 else 0
            rows.append({**r, "err_ns": round(r["err_ns"] - off, 1), "offset": off})
    return rows


def test_e2e_edges_track_true_utc(e2e):
    rows = _graded(e2e)
    st = I.pps_stats([r["err_ns"] for r in rows])
    print(f"\nPPS edges vs the true UTC(SU) second: {st}")
    assert st["n"] >= 5 and all(not r["spurious"] for r in rows)
    assert st["max_ns"] <= 150.0 and st["rms_ns"] <= 60.0, rows


def test_e2e_no_edge_before_the_filter_is_valid(e2e):
    h = e2e["h"]
    edges = h.pps_edges()
    assert edges and all(e["fw_valid"] for e in edges)       # none at all (pin or not) before validity
    assert edges[0]["sample"] / FS > 12.0                    # first fix 10 s, valid with the third (12 s)
    first_v = next(off for off, ln in e2e["lines"] if ln.startswith("$PGLNS,T,V"))
    zda_before = [ln for off, ln in e2e["lines"] if ln[3:6] == "ZDA" and off < first_v]
    assert len(zda_before) <= 3                              # the fixes' own times before that, as before


def test_e2e_offset_register_shifts_the_edges(e2e):
    rows = _graded(e2e)
    before = [r for r in rows if r["offset"] == 0]
    after = [r for r in rows if r["offset"] == OFFSET_NS]
    assert len(before) >= 2 and len(after) >= 2
    assert all(abs(r["err_ns"]) <= 150.0 for r in after)     # i.e. OFFSET_NS later than the second


def test_e2e_zda_names_the_second_the_preceding_edge_marked(e2e):
    h, scn = e2e["h"], e2e["scn"]
    pin = [r for r in I.pps_edges_graded(h, scn, 0.0) if r["out"]]
    marks = sorted(h.tx_marks)
    checked = 0
    for off, ln in e2e["lines"]:
        if ln[3:6] != "ZDA":
            continue
        k = max(i for i, (o, _s) in enumerate(marks) if o <= off)
        t_sent = marks[k][1] / FS                            # stream second the ZDA left the receiver
        prev = [r for r in pin if r["t"] <= t_sent]
        if not prev or t_sent - prev[-1]["t"] > 1.0:
            continue
        u = I.truth_utc_sod(scn, int(round(prev[-1]["t"] * FS)))
        hh, mm, ss = int(ln[7:9]), int(ln[9:11]), float(ln[11:16])
        assert hh * 3600 + mm * 60 + ss == round(u) % 86400, (ln, u)
        checked += 1
    assert checked >= 4


def test_e2e_epochs_move_to_the_utc_second(e2e):
    gga = [ln for _o, ln in e2e["lines"] if ln[3:6] == "GGA" and ln.split(",")[6] not in ("", "0")]
    times = [ln.split(",")[1] for ln in gga]
    assert len(gga) >= 8, times                              # a fix every epoch from 10 s, none lost to the move
    assert all(t.endswith(".00") for t in times[-5:]), times


def test_e2e_registers(e2e):
    r = e2e["regs"]
    assert r[0x5C] == 0x5 and r[0x5D] == OFFSET_NS and r[0x5E] == 10_000, r
    assert r[0x5F] & 0x7 == ST_VALID and r[0x5F] & 0xF0 == 0xF0, hex(r[0x5F])  # core, output on, armed, running
    assert r[0x5F] >> 8 == 0                                 # no holdover
    assert r[0x60] >= 5 and r[0x61] == 0 and r[0x62] < 100 and r[0x63] == 0, r


def test_e2e_timing_sentence(e2e):
    t = [ln for _o, ln in e2e["lines"] if ln.startswith("$PGLNS,T,")]
    assert all(len(x) <= 80 for x in t)
    f = t[-1].split("*")[0].split(",")
    assert f[2] == "V" and int(f[3]) < 100 and abs(int(f[5]) - 420_000) < 3_000, t[-1]  # drift +0.42 ppm
    assert f[7] == "O" and int(f[8]) == e2e["regs"][0x60] and int(f[10]) == OFFSET_NS and int(f[11]) == 0, t[-1]


# ================================================================================================
# slow tier: long statistics, height-aided solutions
# ================================================================================================
def _run(scenario: str, seconds: float, actions=None, faults=None):
    scn = FC.build_scenario(scenario, seconds + 0.5)
    plan = F.FaultPlan(faults or [])
    h = G.HostHarness(FC.sc.scenario_to_bytes(scn), strict=False, pps=True, faults=plan)
    h.run_until(seconds, on_step=actions)
    return h, scn


@pytest.mark.slow
def test_pps_error_statistics_60s():
    """60 s of the 6-satellite scenario: the PPS edges against the true UTC second (an integer sample grid:
    +-0.5 sample = +-26 ns of the error is the edge's quantisation)."""
    h, scn = _run("wtzr6", 60.0)
    rows = [r for r in I.pps_edges_graded(h, scn) if r["out"]]
    st = I.pps_stats([r["err_ns"] for r in rows])
    print(f"\nPPS 60 s, 6 satellites: {st}")
    assert st["n"] >= 45 and st["max_ns"] <= 100.0 and st["rms_ns"] <= 40.0 and abs(st["mean_ns"]) <= 30.0


@pytest.mark.slow
def test_pps_from_height_aided_solutions():
    """3 satellites and a held height (part of the sky blocked): every solution is height-aided, and they feed the
    clock filter as well (larger TDOP: a looser bound)."""
    h, scn = _run("wtzr3", 30.0, actions=FC._alt_hold(2.0, FC.TRUE_CM))
    rows = [r for r in I.pps_edges_graded(h, scn) if r["out"]]
    st = I.pps_stats([r["err_ns"] for r in rows])
    print(f"\nPPS 30 s, 3 satellites + held height: {st}")
    assert st["n"] >= 10 and st["max_ns"] <= 300.0
