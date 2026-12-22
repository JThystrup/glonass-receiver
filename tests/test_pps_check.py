"""scripts/pps_check.py (the Pi-side PPS edge check): the analysis and the log parsing, on synthetic edges.
The capture itself needs libgpiod on the Pi and is not run here."""
from __future__ import annotations

import importlib.util
import random
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
NS = 1_000_000_000
T0 = 1_793_000_000 * NS  # some UTC second in 2026


@pytest.fixture(scope="module")
def pc():
    spec = importlib.util.spec_from_file_location("pps_check", ROOT / "scripts" / "pps_check.py")
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def edges(n, offset_ns=150_000, ppm=0.0, jitter_ns=0, width_ns=100_000_000, skip=(), seed=1):
    """n pulses as the Pi would timestamp them: its clock runs ppm fast, plus latency jitter."""
    rnd = random.Random(seed)
    ev = []
    for i in range(n):
        if i in skip:
            continue
        t = T0 + i * NS + offset_ns
        t += int(i * NS * ppm * 1e-6)
        t += rnd.randint(0, jitter_ns) if jitter_ns else 0
        ev += [(t, True), (t + width_ns, False)]
    return ev


def by_name(checks):
    return {n: (ok, text) for n, ok, text in checks}


def test_clean_pps_passes_and_measures_the_pi_clock(pc):
    st, checks = pc.analyse(edges(60, ppm=3.5, jitter_ns=40_000))
    c = by_name(checks)
    assert all(ok for ok, _ in c.values()), checks
    assert st["edges"] == 60 and st["missing"] == 0
    assert st["rate_ppm"] == pytest.approx(3.5, abs=0.3)  # 40 us of jitter over 60 edges: ~0.09 ppm 1-sigma
    assert st["scatter_rms_ns"] < 20_000
    assert st["offset_mean_ns"] == pytest.approx(150_000 + 20_000 + 103_250, abs=20_000)


def test_a_missing_edge_is_counted_without_failing_the_period(pc):
    st, checks = pc.analyse(edges(30, skip={10}))
    assert st["missing"] == 1
    assert by_name(checks)["period"][0]
    assert st["rate_ppm"] == pytest.approx(0, abs=0.01)  # the fit uses whole-second indices


def test_wrong_period_width_and_runts_fail(pc):
    ev = edges(20)
    ev[10] = (ev[10][0] + 5_000_000, True)  # one edge 5 ms late
    _, checks = pc.analyse(ev)
    assert not by_name(checks)["period"][0]
    _, checks = pc.analyse(edges(20, width_ns=200_000_000))
    assert not by_name(checks)["width"][0]
    ev = edges(20)
    ev += [(T0 + 5 * NS + 500_000_000, True), (T0 + 5 * NS + 500_010_000, False)]  # a 10 us glitch
    st, checks = pc.analyse(sorted(ev))
    assert st["runts"] == 1
    assert not by_name(checks)["width"][0] and not by_name(checks)["period"][0]


def test_offset_from_the_utc_second(pc):
    assert pc.offset_from_second_ns(T0 + 3_000_000) == 3_000_000
    assert pc.offset_from_second_ns(T0 - 3_000_000) == -3_000_000
    _, checks = pc.analyse(edges(10, offset_ns=-35_000_000))
    assert not by_name(checks)["utc"][0]
    _, checks = pc.analyse(edges(10, offset_ns=-35_000_000), max_offset_ns=50_000_000)
    assert by_name(checks)["utc"][0]


def test_too_few_edges(pc):
    _, checks = pc.analyse(edges(2))
    assert checks == [("edges", False, "2 rising edges (need >= 3 to judge)")]


def test_t_sentence_and_log_tail(pc, tmp_path):
    line = "2026-10-28T23:51:26.494 $PGLNS,T,V,18,116790394,-1172019,0,O,15852,0,0,0*33"
    t = pc.parse_t_sentence(line)
    assert t == {"iso": "2026-10-28T23:51:26.494", "time": "V", "unc_ns": 18, "pps": "O", "edges": 15852,
                 "lates": 0, "offset_ns": 0}
    assert pc.parse_t_sentence(line.replace("*33", ",G,1*00"))["edges"] == 15852  # extra fields ignored
    assert pc.parse_t_sentence("2026-10-28T23:51:26 $PGLNS,S,1,F*00") is None
    log = tmp_path / "monitor.log"
    log.write_text(line + "\n" + line.replace("15852", "15853") + "\n"
                   + "2026-10-28T23:51:28.000 REG up=1\n")
    assert pc.last_t_state(str(log))["edges"] == 15853
    assert pc.last_t_state(str(tmp_path / "none.log")) is None
