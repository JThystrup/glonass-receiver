"""Fault injection on the host-compiled receiver firmware (firmware/gnss/host: faults.py, invariants.py,
fault_catalogue.py; the matrix report is scripts/fault_matrix.py).

Every fault run is graded on the system invariants of host/invariants.py: integrity (no fix farther than
max(300 m, 50 x HDOP) from the truth, UTC within 0.1 s, a static speed), recovery (fixes resume within
the stated time after the fault), liveness (an ID request answered within 2 s throughout, no unexpected
harness error) and health (the expected $PGLNS,S bits, no others).

Default tier (smoke, about 3 min):
  * the HAL fault model through the binary protocol, no stream: the SoC stream fault counters
    (registers 0x55-0x58), the correlator bridge without clk96 (0xDEADC10C; the protocol still
    answers), the sys clock running on without samples;
  * corrupt GLSC files: each player_open error -- the receiver stops with the fault LED and answers;
  * the UART host link: garbage, bad CRCs, oversized and truncated frames, the RX ring and the RX FIFO
    overflowing, bit errors in every frame of a register write (none executed);
  * the live build (GNSS_HARNESS=0) without CLKOUT: BOOT, FAULT after 5 s, retries once a second, the
    stream and the search start once the clocks run, the sample clock is checked;
  * one 3-satellite, height-aided run (an antenna that sees one side of the sky) with record loss, torn
    reads, the 32-bit receiver-clock wrap (the anchor aged to 1.5 s before 2^31 samples) and
    a channel transmit time 1 ms off (for the plausibility gate): every fix within the bound,
    the gate counts its refusal, height-aided fixes before and after.
Slow tier (-m slow or GLONASS_SLOW=1): the whole catalogue through the matrix runner in parallel worker
processes, and the wrap and the wild fix with their negative checks (clock rebase off: the wrap is seen;
plausibility gate off: the wild fix is reported).
Needs the mingw-w64 gcc (MINGW_GCC_DIR); skips without it.

Run:  .venv/Scripts/python -m pytest tests/test_fault_injection.py -s          (smoke)
      .venv/Scripts/python -m pytest -m slow tests/test_fault_injection.py -s  (the catalogue and the rest)
"""

from __future__ import annotations

import ctypes
import json
import os
import struct
import sys
from pathlib import Path

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[1]
for p in (REPO, REPO / "firmware" / "gnss" / "host", REPO / "scripts"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import fault_catalogue as FC  # noqa: E402
import faults as F  # noqa: E402
import gnss_host as G  # noqa: E402
import invariants as I  # noqa: E402

from glonass import devpaths  # noqa: E402
from glonass import scenario as sc  # noqa: E402
from glonass import status_led as SL  # noqa: E402

pytestmark = pytest.mark.skipif(not G.MINGW_GCC.exists(), reason="mingw-w64 gcc not installed (MINGW_GCC_DIR)")
FS = G.FS


def _slow_enabled(config) -> bool:
    if os.environ.get("GLONASS_SLOW") == "1":
        return True
    expr = config.getoption("-m") or ""
    return "slow" in expr and "not slow" not in expr


@pytest.fixture(autouse=True)
def _gate_slow(request):
    if request.node.get_closest_marker("slow") and not _slow_enabled(request.config):
        pytest.skip("slow: run with -m slow or GLONASS_SLOW=1")


def reg_frame(addr: int) -> bytes:
    return G.frame(0x03, bytes([addr]))


def reg_reads(h, addrs, ms: int = 20) -> dict[int, int]:
    """Register reads over the binary protocol, answered by the firmware's main loop."""
    start = len(h.tx)
    h.send(b"".join(reg_frame(a) for a in addrs))
    h.run_ms(ms)
    _, frames = G.split_uart(bytes(h.tx[start:]))
    return {p[0]: struct.unpack_from("<I", p, 1)[0] for t, p in frames if t == 0x83}


def id_answered(h, ms: int = 20) -> bool:
    start = len(h.tx)
    h.send(G.frame(0x01))
    h.run_ms(ms)
    _, frames = G.split_uart(bytes(h.tx[start:]))
    return any(t == 0x81 for t, _p in frames)


def status_fields(h, start: int = 0) -> list[list[str]]:
    lines, _ = G.split_uart(bytes(h.tx[start:]))
    return [ln.split("*")[0].split(",") for ln in lines if ln.startswith("$PGLNS,S,")]


# ------------------------------------------------------------------------------------------------
# the HAL fault model (no stream)
# ------------------------------------------------------------------------------------------------
def test_hal_fault_model_through_the_protocol():
    """The settable hardware faults of hal_host.c as the firmware sees them: the three SoC stream
    fault counters (0x55-0x57, and their sum against 0x58 -- GH_SOC_STREAM only once a stream ran),
    the correlator bridge without clk96 (SAMPLE_LO / HI read 0xDEADC10C, one timeout counted per
    outage, the protocol keeps answering), and the sys clock (hal_ticks) running on without a stream."""
    h = G.HostHarness(None)
    h.run_ms(50)
    r = reg_reads(h, (0x55, 0x56, 0x57, 0x58))
    assert r == {0x55: 0, 0x56: 0, 0x57: 0, 0x58: 0}
    h.L.host_stream_fault_add(1, 3)
    h.L.host_stream_fault_add(2, 5)
    r = reg_reads(h, (0x55, 0x56, 0x57, 0x58))
    assert r == {0x55: 0, 0x56: 3, 0x57: 5, 0x58: 0}
    h.run_ms(1100)  # a health update: no stream ever ran, so no GH_SOC_STREAM
    assert reg_reads(h, (0x44,))[0x44] & FC.GH["soc_stream"] == 0
    # clk96 stops: every correlator access answers 0xDEADC10C, one timeout for the outage
    h.L.host_fault_bus_dead(1)
    r = reg_reads(h, (0x46, 0x47, 0x00))
    assert r[0x46] == 0xDEADC10C and r[0x47] == 0xC10C and r[0x00] == 0x474C0300
    assert id_answered(h)
    assert h.L.host_stream_fault_get(0) == 1
    h.L.host_fault_bus_dead(0)
    assert reg_reads(h, (0x46,))[0x46] == 0 and reg_reads(h, (0x55,))[0x55] == 1
    # hal_ticks(): the 48 MHz sys clock runs on without samples (the UART inter-byte timeout needs it)
    h.L.hal_ticks.restype = ctypes.c_uint32
    t0 = h.L.hal_ticks()
    h.run_ms(10)
    assert h.L.hal_ticks() - t0 == 10 * 48_000
    assert not h.errors


# ------------------------------------------------------------------------------------------------
# corrupt scenario files
# ------------------------------------------------------------------------------------------------
@pytest.fixture(scope="module")
def short_glsc():
    return sc.scenario_to_bytes(FC.build_scenario("wtzr3", 1.0))


def _corrupt(glsc: bytes, kind: str) -> bytes:
    b = bytearray(glsc)
    if kind == "magic":
        b[0:4] = b"GLSX"
    elif kind == "version":
        struct.pack_into("<H", b, 4, 2)
    elif kind == "fs":
        struct.pack_into("<I", b, 8, 16_368_000)
    elif kind == "length":
        struct.pack_into("<I", b, 60, len(b) + 4096)        # the header promises more than the flash holds
    elif kind == "channels":
        struct.pack_into("<H", b, 16, 13)                    # more channels than the VFE synthesises
    elif kind == "records":
        struct.pack_into("<I", b, 44, struct.unpack_from("<I", b, 44)[0] + 1)  # record count vs offsets
    elif kind == "symbols":
        n_ch = struct.unpack_from("<H", b, 16)[0]
        struct.pack_into("<I", b, 64 + 32 * (n_ch - 1) + 8, 1 << 24)  # a channel's symbols past the end
    elif kind == "truncated":
        b = b[:len(b) // 2]
    return bytes(b)


@pytest.mark.parametrize("kind,err", [("magic", -2), ("version", -4), ("fs", -4), ("length", -3), ("channels", -5),
                                      ("records", -4), ("symbols", -4), ("truncated", -3)])
def test_corrupt_scenario_file_stops_with_fault(short_glsc, kind, err):
    """player_open rejects the file: no stream, mode X with player state N, the scenario status reply
    names the error, the status LED shows the fault (4 Hz blink after the lamp test), the protocol
    answers, and SCN_START on the same bad file changes nothing."""
    h = G.HostHarness(_corrupt(short_glsc, kind), strict=False)
    h.run_ms(2300)
    assert h.S == 0 and not h.errors
    st = status_fields(h)
    assert st and all(f[3] == "X" and f[9].startswith("N") for f in st), st[-1:]
    start = len(h.tx)
    h.send(G.frame(0x20, b"\x01"))  # SCN_START: player_open fails again
    h.run_ms(20)
    _, frames = G.split_uart(bytes(h.tx[start:]))
    rep = [p for t, p in frames if t == 0xA0][-1]
    state, error = rep[1], struct.unpack("<b", rep[2:3])[0]
    assert (state, error) == (0, err), (kind, state, error)
    assert h.S == 0 and id_answered(h)
    edges = [(ms, SL.single_seen(v)) for ms, _s, v in h.led_log()[2:]]  # after the lamp test's two writes
    assert [c for _ms, c in edges[:3]] == ["on", "off", "on"], edges
    assert edges[1][0] - edges[0][0] == 130 and edges[2][0] - edges[0][0] == 250, edges  # 125 ms on the 10 ms grid


# ------------------------------------------------------------------------------------------------
# the UART host link
# ------------------------------------------------------------------------------------------------
def test_uart_rx_garbage_and_broken_frames_never_wedge_the_parser():
    """proto.c resynchronises after anything: random bytes with sync patterns in them, a bad CRC,
    an oversized length, a frame cut short and then a gap (> 10 ms) -- after each a valid request is
    answered.  A frame cut short and followed at once by a valid one swallows that one (its bytes are
    the missing payload), and the request after it is answered again."""
    h = G.HostHarness(None, faults=F.FaultPlan([F.UartRxGarbage(0.01, n=400, clock="tick")]))
    h.run_ms(40)
    assert id_answered(h)
    bad = bytearray(G.frame(0x03, b"\x00"))
    bad[-1] ^= 0x40
    start = len(h.tx)
    h.send(bytes(bad))
    h.run_ms(20)
    assert not G.split_uart(bytes(h.tx[start:]))[1]  # nothing answered for the bad CRC
    assert id_answered(h)
    h.send(b"\xa5\x5a\x03\xff\x7f" + bytes(40))       # length 32767 > PROTO_MAX_PAYLOAD
    h.run_ms(5)
    assert id_answered(h)
    h.send(G.frame(0x03, b"\x00")[:6])                 # cut short, then the line idles
    h.run_ms(30)
    assert reg_reads(h, (0x00,)) == {0x00: 0x474C0300}
    start = len(h.tx)
    h.send(G.frame(0x03, b"\x40\x00\x00\x00\x00")[:7] + G.frame(0x01))  # cut short, valid frame at once
    h.run_ms(20)
    _, frames = G.split_uart(bytes(h.tx[start:]))
    assert not any(t == 0x81 for t, _p in frames)
    assert id_answered(h, ms=40)
    assert not h.errors


def test_uart_bit_errors_never_execute_a_corrupted_write():
    """200 copies of a NMEA_CFG register write, every one with a random bit error: the CRC-16 rejects
    each, so NMEA_CFG keeps its boot value; the clean frame after them is executed."""
    h = G.HostHarness(None)
    h.run_ms(20)
    cfg0 = reg_reads(h, (0x45,))[0x45]
    good = G.frame(0x02, struct.pack("<BI", 0x45, 0x7F))
    rng = np.random.default_rng(7)
    for _ in range(200):
        b = bytearray(good)
        i = int(rng.integers(0, len(b)))
        b[i] ^= 1 << int(rng.integers(0, 8))
        h.send(bytes(b))
        h.run_ms(1)
    h.run_ms(20)
    assert reg_reads(h, (0x45,))[0x45] == cfg0
    h.send(good)
    h.run_ms(5)
    assert reg_reads(h, (0x45,))[0x45] == 0x7F


def test_uart_rx_overflows_lose_bytes_not_the_link():
    """A 1 KiB burst in one interrupt overflows the firmware's 256-byte RX ring (uart_rx_overrun) and,
    with the RX interrupt held off (faults.UartRxHeld), the 16-byte hardware FIFO drops all but 16
    bytes -- the requests in the lost bytes go unanswered, the next ones are answered."""
    h = G.HostHarness(None, faults=F.FaultPlan([F.UartRxHeld(0.1, 0.3, fifo=16, clock="tick")]))
    h.run_ms(20)
    burst = b"".join(reg_frame(0x07) for _ in range(150))  # 150 x 7 B
    start = len(h.tx)
    h.send(burst)
    h.run_ms(40)
    _, frames = G.split_uart(bytes(h.tx[start:]))
    n_ok = sum(1 for t, _p in frames if t == 0x83)
    assert 0 < n_ok < 150
    assert id_answered(h)
    h.run_ms(150 - h.ms)  # inside the hold (100..300 ms of tick time)
    for _ in range(10):  # interrupt held: 10 x 7 B into a 16-byte FIFO
        h.send(reg_frame(0x07))
    assert h.L.host_uart_rx_lost() > 0 and h.L.host_uart_rx_level() == 16
    h.run_ms(330 - h.ms)  # the fault ends: the interrupt drains the FIFO
    assert h.L.host_uart_rx_level() == 0
    assert id_answered(h)
    assert not h.errors


# ------------------------------------------------------------------------------------------------
# the live build without CLKOUT
# ------------------------------------------------------------------------------------------------
def test_live_build_waits_for_clkout_then_starts():
    """GNSS_HARNESS=0 with the MAX2769B CLKOUT absent from power-up: the receiver stays in BOOT (no
    correlator access: the bridge would time out), reports FAULT after GNSS_CLK_WAIT_MS (5 s) and keeps
    retrying once a second, answering the protocol throughout; once CLKOUT / PLL96 / clk96 run it
    probes the correlator, checks the front end (MAX2769B words, CLKOUT 19.2 MHz), starts the stream
    and the cold search, and measures the sample clock at 19.2 MHz (boot flags 0x39 + checked)."""
    scn = FC.build_scenario("wtzr3", 4.0)
    plan = F.FaultPlan([F.RfClockLoss(0.0, 6.5, clock="tick")])
    h = G.HostHarness(sc.scenario_to_bytes(scn), live=True, strict=False, faults=plan)
    h.run_ms(4500)
    st = status_fields(h)
    assert st and all(f[3] == "B" and f[9] == "-" for f in st), st[-1:]
    r = reg_reads(h, (0x40, 0x4F, 0x1D))
    assert r[0x40] == 0 and r[0x4F] & 1 == 0 and not r[0x1D] & (1 << 4)  # BOOT, no CORR_OK, not harness
    assert h.L.host_stream_fault_get(0) == 0  # BOOT never touched the correlator
    h.run_ms(1500)
    assert reg_reads(h, (0x40,))[0x40] == 4  # GM_FAULT after 5 s
    assert id_answered(h)
    t_on = 6500
    h.run_ms(t_on - h.ms)
    assert h.S == 0  # no ADC clock, no sample
    h.run_ms(1100)   # the next retry finds the clocks
    assert h.S > 0
    r = reg_reads(h, (0x40, 0x4F))
    assert r[0x40] in (1, 2), r
    h.run_ms(2600)  # the sample-clock check: 2 s window from 0.5 s after the stream start (gnss_cfg.h)
    r = reg_reads(h, (0x4F, 0x51))
    assert r[0x4F] & 0x79 == 0x79, hex(r[0x4F])  # CORR, MAX2769, CLKOUT, SAMPLE_CLOCK OK + checked
    assert abs(r[0x51] - 19_200_000) < 20_000
    assert not h.errors, h.errors[:4]


# ------------------------------------------------------------------------------------------------
# the smoke run: 3 satellites, height aiding, the clock-wrap and wrong-anchor regressions
# ------------------------------------------------------------------------------------------------
SMOKE_FAULTS = lambda: [F.ClockAge(10.3), F.RecordLoss(10.4, 10.7, p=0.3), F.RecordTorn(10.7, 10.9, p=0.2),  # noqa: E731
                         F.AnchorShift(12.3, ch=1, s=0.001)]


def smoke_case(defines: dict | None = None) -> FC.Case:
    """wtzr3 (3 satellites: one side of the sky), height held at the truth from 2 s (register
    0x59), first fix at 10 s: the receiver clock's anchor aged to 1.5 s before the 2^31-sample wrap at
    10.3 s (without the per-epoch rebase the 12 s epoch wraps), record loss 10.4-10.7 s and torn reads
    10.7-10.9 s (the 11 s epoch has a channel short: no fix), channel 1's transmit time 1 ms off (a
    code-epoch ambiguity: 300 km) at 12.3 s, which the 13 s epoch uses."""
    return FC.Case("smoke", "3-satellite smoke run", SMOKE_FAULTS,
                   I.Expect(fault_end=10.9, recover_s=1.5, min_fixes=2, health_set=FC.gh("seq_gap")),
                   scenario="wtzr3", duration=13.25, actions=FC._alt_hold(2.0, FC.TRUE_CM),
                   harness={"defines": defines} if defines else {})


@pytest.fixture(scope="module")
def smoke_run():
    return FC.run_case(smoke_case())


def test_smoke_invariants(smoke_run):
    r = smoke_run
    assert r["integrity"]["pass"], r["integrity"]
    assert r["liveness"]["pass"], r["liveness"]
    assert r["health"]["pass"], r["health"]
    assert r["recovery"]["pass"], (r["recovery"], r["fix_times"])


def test_smoke_clock_wrap_regression(smoke_run):
    """The receiver-clock wrap: the anchor aged to 2^31 - 1.5 s worth of samples at 10.3 s; the epoch at 11 s
    rebases it (fix_step, every epoch), so the 12 s epoch -- past the wrap of n - n0 otherwise -- gives
    an on-time fix in place, and nothing is refused before the 13 s epoch."""
    r = smoke_run
    assert 12.0 in r["fix_times"], r["fix_times"]
    assert "clock_age" in [k for _t, _ms, k, _e in r["fault_log"]]
    assert r["integrity"]["max_utc_err_s"] < 0.02


def test_smoke_plausibility_gate_and_height_aided_fixes(smoke_run):
    """Regressions b and c: 3 satellites and a held height leave no redundancy, so channel 1's
    transmit time 1 ms off (300 km) still "solves" -- the plausibility gate (fix.c) refuses the jump: no
    fix at 13 s, fix.rejects counts it; every fix of the run is height-aided (3 satellites), within the
    bound.  (210 s off, a wrong frame, the solver refuses on its own: fault_catalogue
    gate_anchor210_3sat.)"""
    r = smoke_run
    assert 13.0 not in r["fix_times"] and r["metrics"]["rejects"] >= 1, (r["fix_times"], r["metrics"])
    assert r["integrity"]["pass"] and not r["integrity"]["bad_fixes"], r["integrity"]
    assert r["metrics"]["fixes_2d"] == r["metrics"]["fixes_fw"] >= 2, r["metrics"]
    assert r["metrics"]["nsat_max"] == 3


# ------------------------------------------------------------------------------------------------
# slow tier: the regressions' negative checks, the catalogue
# ------------------------------------------------------------------------------------------------
@pytest.mark.slow
def test_clock_wrap_is_seen_without_the_rebase():
    """The negative check of the receiver-clock wrap: the smoke run's faults with the per-epoch clock rebase
    compiled out (GNSS_CLOCK_REBASE=0).  The 12 s epoch is past the 32-bit wrap of n - n0: the receiver
    clock jumps back 223.696 s, the solution needs a clock bias of +223.7 s and the plausibility gate
    refuses it -- the fix the rebase keeps is missing."""
    r = FC.run_case(smoke_case({"GNSS_CLOCK_REBASE": 0}))
    assert 12.0 not in r["fix_times"], r["fix_times"]
    assert r["metrics"]["rejects"] >= 2, r["metrics"]  # 12 s (the wrap) and 13 s (the 1 ms anchor)
    assert r["integrity"]["pass"], r["integrity"]


@pytest.mark.slow
def test_fe_tones_need_the_chipen_cycle():
    """The negative check of the no-signal rule's CHIPEN escalation, fault case fe_tones_chipen: with it off
    (GNSS_FE_CHIPEN_EVERY=0) the rule only sends the configuration, which does not end the front end's tones (it did not on
    the first board either), and no fix comes back after the fault."""
    import dataclasses

    case = FC.CASES["fe_tones_chipen"]
    defines = dict(case.harness["defines"], GNSS_FE_CHIPEN_EVERY=0)
    r = FC.run_case(dataclasses.replace(case, harness=dict(case.harness, defines=defines)))
    assert not r["pass"]
    assert "0 CHIPEN cycles, wanted 1" in r["check"]["failures"], r["check"]
    assert max(r["fix_times"], default=0.0) < 12.0, r["fix_times"]


@pytest.mark.slow
def test_wild_fix_is_reported_without_the_gate():
    """The negative check of the plausibility gate: the smoke run's faults with the plausibility gate compiled
    out (GNSS_FIX_GATE=0): channel 1's transmit time 1 ms off solves to a position far outside the
    integrity bound, and that fix is reported -- what the gate prevents (without it, a live receiver has reported
    fixes 500-7000 km off)."""
    r = FC.run_case(smoke_case({"GNSS_FIX_GATE": 0}))
    assert not r["integrity"]["pass"] and r["integrity"]["bad_fixes"], r["integrity"]
    assert r["integrity"]["max_err_m"] > 2000.0
    assert r["metrics"]["rejects"] == 0


@pytest.mark.slow
def test_cw_capture_layers():
    """The negative checks of the tracker's code-lock test, fault case cw_tone.  With it and the PVT's
    chi-square tests compiled out (GNSS_CODE_LOCK=0, GNSS_RAIM=0) the CW captures channel 0's carrier
    loop on a line of the code-modulated CW, the channel stays TRACKING with its code free-running, and
    its fix is reported hundreds of metres off (818 m).  With the code-lock test out but the PVT tests
    in, the second layer holds: the captured channel's range rate is 135 m/s off and the velocity test
    keeps it out of the fix."""
    import dataclasses

    base = FC.CASES["cw_tone"]
    r = FC.run_case(dataclasses.replace(base, check=None,
                                        harness={"defines": {"GNSS_CODE_LOCK": 0, "GNSS_RAIM": 0}}))
    assert r["metrics"]["code_losses"] == 0
    assert not r["integrity"]["pass"] and r["integrity"]["max_err_m"] > 300.0, r["integrity"]
    r = FC.run_case(dataclasses.replace(base, check=None, harness={"defines": {"GNSS_CODE_LOCK": 0}}))
    assert r["metrics"]["code_losses"] == 0
    assert r["integrity"]["pass"], r["integrity"]


@pytest.mark.slow
def test_ramp_is_reported_without_the_raim():
    """The negative check of the PVT's integrity tests: fault case pr_ramp_5sat (one satellite's
    clock running off at 40 m/s, 5 satellites) with the chi-square tests compiled out (GNSS_RAIM=0): no
    residual reaches 100 m, the ramp is absorbed into the position and the velocity, and the fix is
    reported far outside the integrity bound."""
    import dataclasses

    r = FC.run_case(dataclasses.replace(FC.CASES["pr_ramp_5sat"], harness={"defines": {"GNSS_RAIM": 0}},
                                        expect=dataclasses.replace(FC.CASES["pr_ramp_5sat"].expect,
                                                                   health_ok=FC.CASES["pr_ramp_5sat"].expect.health_ok
                                                                   | 0x80)))
    assert not r["integrity"]["pass"], r["integrity"]
    assert r["integrity"]["max_err_m"] > 300.0 or r["integrity"]["max_speed_mps"] > 20.0, r["integrity"]


@pytest.mark.slow
def test_fault_catalogue_meets_expectations():
    """Every case of host/fault_catalogue.py through scripts/fault_matrix.py's runner (one worker
    process per case, in parallel): each must meet its expectations.  The matrix is written to
    <build-root>/fault_reports/pytest_latest.{json,md}."""
    import fault_matrix as M

    names = list(FC.CASES)
    jobs = int(os.environ.get("GLONASS_FAULT_JOBS", "0")) or max(1, min(6, (os.cpu_count() or 2) // 2))
    out = devpaths.build("fault_reports")
    results = M.run_matrix(names, jobs, out / "work_pytest")
    md = M.markdown(results, "pytest", 0.0)
    out.mkdir(parents=True, exist_ok=True)
    (out / "pytest_latest.json").write_text(json.dumps(results, indent=1, default=str), encoding="utf-8")
    (out / "pytest_latest.md").write_text(md, encoding="utf-8")
    known = [r["case"] for r in results if M.verdict(r) == "KNOWN"]
    if known:
        print(f"\nknown weaknesses (documented, expected to fail): {known}")
    bad = [r["case"] for r in results if M.verdict(r) in ("FAIL", "KNOWN-FIXED")]
    assert not bad, f"{bad}: see {out / 'pytest_latest.md'} (KNOWN-FIXED: a known weakness now passes -- drop its flag)"
