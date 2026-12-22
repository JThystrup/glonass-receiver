"""Time from a held position: firmware/gnss/fix.c "held position" / "time-only epochs", the measurement classes
of timing.c, the NMEA conventions of firmware/lib/nav/nmea.c, registers 0x64-0x6B.

  classes      timing_measure_src: a single-satellite measurement starts the filter but a run of refused ones
               never restarts a valid filter; cross-checked ones (and PVT solutions) do after GNSS_TIME_REJECT_RUN
  NMEA         a time-only record: GGA quality 7 at the held position, no HDOP; RMC A / M; GSA fix type 1 with the
               satellites used, no DOPs; VTG N -- and scripts/nmea_map.py (the parser the live tools use) reads it
  registers    staging, commit, read-back, the range checks, clear, the configuration bits
  end to end   (default tier, ~18 s of the Wettzell scenario with the PPS core model) the held position at the
               truth, every satellite but one blocked at 13 s: the time stays measured from one satellite (source
               P1), every edge within 150 ns of the true UTC(SU) second, the records and registers say so
The scenario cases (6 -> 2 -> 1 satellites, held position 50 m / 1 km off, a biased satellite alone and one of
two, a stale ephemeris, the re-search cycle, the survey-in) are host/fault_catalogue.py time_hold_*: slow tier
here and the fault matrix.
"""
from __future__ import annotations

import ctypes as C
import math
import struct
import sys
from pathlib import Path

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[1]
HOST = REPO / "firmware" / "gnss" / "host"
sys.path.insert(0, str(HOST))
sys.path.insert(0, str(REPO / "firmware" / "host_tests"))
sys.path.insert(0, str(REPO / "scripts"))

import fault_catalogue as FC  # noqa: E402
import gnss_host as G  # noqa: E402
import invariants as I  # noqa: E402

FS = G.FS
ST_NONE, ST_INIT, ST_VALID = 0, 1, 2
MEAS_FIX, MEAS_CHECKED, MEAS_SINGLE = 0, 1, 2


def _need_mingw():
    if not G.MINGW_GCC.exists():
        pytest.skip("mingw-w64 gcc not installed (MINGW_GCC_DIR)")


# ================================================================================================
# measurement classes (timing.c)
# ================================================================================================
class Clock:
    """The clock filter fed synthetic (sample, UTC) pairs of one class (as tests/test_fw_pps.py's Clock)."""

    def __init__(self, eps=0.42e-6, u0=65_398.2, seed=1):
        _need_mingw()
        self.L = G.load_dll(G.build_dll())
        f = self.L.timing_measure_src
        f.restype = C.c_int
        f.argtypes = [C.c_uint64, C.c_double, C.c_int32, C.c_double, C.c_double, C.c_int, C.c_double, C.c_double,
                      C.c_double, C.c_int]
        self.L.timing_reset.restype = None
        self.L.timing_reset()
        self.eps, self.u0 = eps, u0
        self.rng = np.random.default_rng(seed)
        self.k = 0

    def n(self):
        return (10 + self.k) * FS

    def measure(self, cls, err_s=0.0, sigma=150e-9, corr=0.0):
        n = self.n()
        u = self.u0 + n / (FS * (1.0 + self.eps)) + err_s + self.rng.normal(0.0, sigma)
        r = self.L.timing_measure_src(n, (u + 10_800.0) % 86_400.0, 11_220, 0.0, sigma, 1, self.eps, 3e-9, corr, cls)
        self.k += 1
        return r

    def state(self):
        o = (C.c_double * 20)()
        self.L.host_timing_get(o)
        return dict(zip(G.TIMING_FIELDS, list(o)))


def test_single_satellite_measurements_start_the_filter():
    c = Clock()
    for _ in range(3):
        assert c.measure(MEAS_SINGLE) == 1
    assert c.state()["state"] == ST_VALID


def test_a_run_of_refused_single_satellite_measurements_never_restarts_a_valid_filter():
    c = Clock()
    for _ in range(20):
        c.measure(MEAS_FIX)
    for _ in range(30):                      # a satellite (or the held position) 5 us off, alone
        assert c.measure(MEAS_SINGLE, err_s=5e-6) == 0
    s = c.state()
    assert s["state"] == ST_VALID and s["rejects"] == 30 and s["rej_run"] >= 8  # refused, never restarted
    assert c.measure(MEAS_SINGLE) == 1 and c.state()["rej_run"] == 0             # a good one is taken again


@pytest.mark.parametrize("cls", [MEAS_FIX, MEAS_CHECKED])
def test_cross_checked_measurements_restart_the_filter_after_the_run(cls):
    c = Clock()
    for _ in range(20):
        c.measure(MEAS_FIX)
    for _ in range(8):
        c.measure(cls, err_s=5e-6)
    s = c.state()
    assert s["state"] == ST_INIT and s["n_acc"] == 1 and s["rejects"] == 8


def test_correlated_floor_keeps_the_held_positions_share():
    """60 time-only measurements of 160 ns of which 150 ns is the held position's (the same every epoch): without
    the floor the filter claims ~20 ns; with it the time variance stays >= (150 ns)^2."""
    for corr, lo, hi in ((0.0, 5.0, 40.0), (150e-9, 149.0, 170.0)):
        c = Clock()
        for _ in range(60):
            c.measure(MEAS_CHECKED, sigma=160e-9, corr=corr)
        s = c.state()
        ns = math.sqrt(s["p00"]) / FS * 1e9
        assert lo <= ns <= hi, (corr, ns)


def test_singles_after_a_run_let_the_next_cross_checked_one_restart_at_once():
    """Refused singles count toward the run: a cross-checked measurement that disagrees too then restarts at once
    (the filter, not the satellites, is the odd one out)."""
    c = Clock()
    for _ in range(20):
        c.measure(MEAS_FIX)
    for _ in range(10):
        c.measure(MEAS_SINGLE, err_s=5e-6)
    assert c.state()["state"] == ST_VALID
    c.measure(MEAS_CHECKED, err_s=5e-6)
    assert c.state()["state"] == ST_INIT


# ================================================================================================
# NMEA conventions (firmware/lib/nav/nmea.c) and the live tools' parser
# ================================================================================================
@pytest.fixture(scope="module")
def nav(mingw_gcc):
    import fwnav

    return fwnav


def _manual_fix(F):
    f = F.NmeaFix()
    f.valid, f.quality, f.fix_type, f.has_time, f.has_date = 1, 7, 1, 1, 1
    f.utc_cs, f.year, f.month, f.day = 6_543_210, 2026, 10, 29
    f.lat_e7, f.lon_e7, f.alt_msl_cm, f.geoid_sep_cm = 491_442_000, 128_789_000, 62_050, 4_544
    f.hdop_x100 = f.pdop_x100 = f.vdop_x100 = 0
    f.has_velocity = 0
    f.n_used = 1
    f.used_slots[0] = 17
    f.n_view = 1
    f.view[0].slot, f.view[0].el_deg, f.view[0].az_deg, f.view[0].cn0_dbhz = 17, 41, 63, 44
    return f


def test_time_only_record_sentences(nav):
    F = nav
    f = _manual_fix(F)
    gga = F.sentence("nmea_gga", f).split("*")[0].split(",")
    rmc = F.sentence("nmea_rmc", f).split("*")[0].split(",")
    gsa = F.sentence("nmea_gsa", f).split("*")[0].split(",")
    vtg = F.sentence("nmea_vtg", f).split("*")[0].split(",")
    assert gga[6] == "7" and gga[7] == "01" and gga[8] == "" and gga[2].startswith("4908.") and gga[9] == "620.5"
    assert rmc[2] == "A" and rmc[7] == "" and rmc[8] == "" and rmc[12] == "M" and rmc[9] == "291026"
    assert gsa[2] == "1" and gsa[3] == "81" and gsa[15:18] == ["", "", ""]
    assert vtg[9] == "N" and vtg[5] == "" and vtg[7] == ""
    # an ordinary fix keeps its DOPs and mode letters
    f.quality, f.fix_type, f.hdop_x100, f.pdop_x100, f.vdop_x100 = 1, 2, 150, 250, 190
    gga = F.sentence("nmea_gga", f).split("*")[0].split(",")
    rmc = F.sentence("nmea_rmc", f).split("*")[0].split(",")
    gsa = F.sentence("nmea_gsa", f).split("*")[0].split(",")
    assert gga[6] == "1" and gga[8] == "1.5" and rmc[12] == "A" and gsa[2] == "2" and gsa[15] == "2.5"


def test_time_only_record_through_the_live_parser(nav):
    import nmea_map

    F = nav
    buf = C.create_string_buffer(1024)
    n = F.lib().nmea_epoch(_manual_fix(F), buf, 1024)
    lines = buf.raw[:n].decode("ascii").split("\r\n")
    st = nmea_map.NmeaState()
    for ln in lines:
        if ln:
            st.feed_line(ln)
    fx = st.snapshot()["fix"]
    assert fx["quality"] == 7 and fx["status"] == "A" and fx["mode"] == "M" and fx["fix_type"] == 1
    assert abs(fx["lat"] - 49.1442) < 1e-6 and abs(fx["lon"] - 12.8789) < 1e-6 and fx["hdop"] is None
    assert fx["quality_text"] and fx["utc_date"]


# ================================================================================================
# registers (proto.c / fix.c), no stream needed
# ================================================================================================
def _wr(h, a, v):
    h.send(G.frame(0x02, struct.pack("<BI", a, v & 0xFFFFFFFF)))


def _rd(h, addrs):
    start = len(h.tx)
    for a in addrs:
        h.send(G.frame(0x03, bytes([a])))
    h.run_ms(20)
    out = {}
    for t, p in G.split_uart(bytes(h.tx[start:]))[1]:
        if t == 0x83:
            out[p[0]] = struct.unpack_from("<I", p, 1)[0]
    return out


def _i32(v):
    return v - (1 << 32) if v >> 31 else v


def test_held_position_registers():
    _need_mingw()
    h = G.HostHarness(None)
    h.run_ms(20)
    r = _rd(h, range(0x64, 0x6C))
    assert r[0x64] == r[0x65] == r[0x66] == 0x80000000 and r[0x67] == 0xFFFFFFFF
    assert r[0x68] == 0x20 and r[0x69] == 0x7 and r[0x6A] == 0xFFFFFF00 and r[0x6B] == 0  # none; survey on
    _wr(h, 0x64, 392_061_700)
    _wr(h, 0x65, -1_202_181_600)
    _wr(h, 0x67, 2_500)                                  # height not staged yet: nothing committed
    assert _rd(h, [0x68])[0x68] & 3 == 0
    _wr(h, 0x66, 185_300)
    _wr(h, 0x67, 0)                                      # sigma 0: ignored
    assert _rd(h, [0x68])[0x68] & 3 == 0
    _wr(h, 0x67, 2_500)
    r = _rd(h, range(0x64, 0x69))
    assert abs(_i32(r[0x64]) - 392_061_700) <= 1 and abs(_i32(r[0x65]) + 1_202_181_600) <= 1
    assert abs(_i32(r[0x66]) - 185_300) <= 1 and r[0x67] == 2_500
    assert r[0x68] & 0x1F == 0x06                        # register, used for timing
    _wr(h, 0x67, 40_000)                                 # sigma over GNSS_HOLD_SIGMA_MAX_CM: held, not used
    assert _rd(h, [0x68])[0x68] & 0x1F == 0x02
    _wr(h, 0x67, 2_500)
    _wr(h, 0x69, 0x6)                                    # TIME_ONLY off: not used
    assert _rd(h, [0x68])[0x68] & 0x1F == 0x02
    _wr(h, 0x69, 0xFF)
    assert _rd(h, [0x69])[0x69] == 0x7                   # (masked to the defined bits)
    _wr(h, 0x64, 950_000_000)                            # latitude out of range: the commit is ignored
    _wr(h, 0x67, 100)
    assert _rd(h, [0x67])[0x67] == 2_500
    _wr(h, 0x68, 1)                                      # only 0 clears
    assert _rd(h, [0x68])[0x68] & 3 == 2
    _wr(h, 0x68, 0)
    r = _rd(h, [0x64, 0x67, 0x68])
    assert r[0x64] == 0x80000000 and r[0x67] == 0xFFFFFFFF and r[0x68] & 0x1F == 0


# ================================================================================================
# end to end (default tier): one satellite at a held position keeps the time
# ================================================================================================
E2E_S = 17.5
DROP_S = 13.0


@pytest.fixture(scope="module")
def e2e():
    _need_mingw()
    scn = FC.build_scenario("wtzr6", E2E_S + 0.5)
    scn = FC._drop_plan(([1, 2, 3, 4, 5], DROP_S))(scn)
    h = G.HostHarness(FC.sc.scenario_to_bytes(scn), strict=False, pps=True)
    obs = I.Observer(h, extra=FC._hold_pos(1.0))
    h.run_until(E2E_S, on_step=obs)
    regs = _rd(h, range(0x64, 0x6C))
    lines = I.uart_split(bytes(h.tx))[0]
    return {"h": h, "scn": scn, "obs": obs, "regs": regs, "lines": lines, "tl": FC._t_lines(h)}


def test_e2e_time_source_moves_from_the_fix_to_one_satellite(e2e):
    src = [(round(t, 1), f[-1], f[2]) for t, f in e2e["tl"]]
    before = [s for t, s, _st in src if 11.0 <= t <= DROP_S - 0.2]
    after = [(s, st) for t, s, st in src if t >= DROP_S + 1.5]
    assert before and all(s == "F" for s in before), src
    assert len(after) >= 2 and all(s == "P1" and st == "V" for s, st in after), src


def test_e2e_edges_track_true_utc_through_the_single_satellite(e2e):
    rows = [r for r in I.pps_edges_graded(e2e["h"], e2e["scn"], 0.0) if r["out"]]
    st = I.pps_stats([r["err_ns"] for r in rows])
    late = [r for r in rows if r["t"] > DROP_S + 1.0]
    print(f"\nPPS edges, held position + 1 satellite from {DROP_S} s: {st}; after the drop "
          f"{I.pps_stats([r['err_ns'] for r in late])}, sigma {[r['unc_ns'] for r in late]}")
    assert st["n"] >= 4 and len(late) >= 2 and all(not r["spurious"] and r["valid"] for r in rows)
    assert st["max_ns"] <= 150.0
    gaps = [b["t"] - a["t"] for a, b in zip(rows, rows[1:])]
    assert max(gaps) < 1.05


def test_e2e_time_only_records(e2e):
    lines = [ln for _o, ln in e2e["lines"]]
    gga7 = [ln.split("*")[0].split(",") for ln in lines if ln[3:6] == "GGA" and ln.split(",")[6] == "7"]
    rmc_m = [ln for ln in lines if ln[3:6] == "RMC" and ln.split("*")[0].endswith(",M")]
    gsa1 = [ln.split("*")[0].split(",") for ln in lines if ln[3:6] == "GSA" and ln.split(",")[2] == "1"
            and ln.split(",")[3]]
    assert len(gga7) >= 2 and len(rmc_m) >= 2 and len(gsa1) >= 2, lines[-30:]
    for f in gga7:
        assert f[7] == "01" and f[8] == "" and f[2].startswith("4908.") and f[4].startswith("01252.")
    assert all(f[3] and not f[4] for f in gsa1)          # one satellite used, the rest empty
    u = [ln for ln in lines if ln.startswith("$PGLNS,U,")]
    assert u and all(ln.split(",")[4] in "01" for ln in u)
    # the integrity invariant grades a quality-7 GGA as a position: the held one is the truth here
    fixes = I.fixes_from(e2e["lines"], e2e["obs"].markers, e2e["scn"])
    assert max(f["err3d"] for f in fixes) < 30.0 and all(abs(f["utc_err"]) < 0.1 for f in fixes if f["utc_err"])


def test_e2e_registers(e2e):
    r = e2e["regs"]
    assert r[0x68] & 0x1F == 0x06 and r[0x67] == 200
    assert r[0x6A] & 7 == 4 and (r[0x6A] >> 4) & 15 == 1  # one satellite at the held position
    assert (r[0x6A] >> 8) < 10                            # the last cross-check (a fix) seconds ago
    assert r[0x6B] & 0xFFFF >= 2 and r[0x6B] >> 16 == 0


# ================================================================================================
# slow tier: the catalogue's time_hold_* cases
# ================================================================================================
@pytest.mark.slow
@pytest.mark.parametrize("name", [n for n in FC.CASES if n.startswith("time_hold_")])
def test_time_hold_case(name):
    _need_mingw()
    res = FC.run_case(FC.CASES[name])
    pps = res.get("pps") or {}
    print(f"\n{name}: PPS {pps.get('pin_edges')} edges mean/rms/max {pps.get('mean_ns')}/{pps.get('rms_ns')}/"
          f"{pps.get('max_ns')} ns, max sigma {pps.get('max_unc_ns')} ns, max gap {pps.get('max_gap_s')} s")
    assert res["pass"], {k: res[k] for k in ("integrity", "recovery", "liveness", "health", "check") if k in res} | \
        {"pps": pps}
