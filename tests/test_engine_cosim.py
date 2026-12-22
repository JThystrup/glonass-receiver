"""The position engine on the STM32 against the engine in the receiver.

The receiver firmware's host build in GNSS_ENGINE 1 runs with a host build of the STM32's engine
(firmware/stm32/host/engine_host.py: firmware/stm32/src/engine_port.c, the link's engine channel moved every
millisecond), and the same scenario runs with the engine in the receiver (GNSS_ENGINE 0).  Every sentence of the
local run must come out of the pair -- the receiver's console plus the engine's sentences -- with the fixes in the
same order.  The one allowed difference: solver debug lines ($PGLNS,O) the local run skipped because its UART ring was
nearly full (they yield to the epoch's sentences); the STM32's sentence queue had the room.  $PGLNS,P (the profile:
wall times) is left out, and of $PGLNS,T two fields sampled when the line is printed: the uncertainty at the pending
PPS edge and the PPS output letter -- with the engine on the STM32 the epoch ends a message round trip (2 ms) later.
The clock filter's own fields (state, bias, drift, holdover, edges, time source) and the PPS edges must agree.

Every run: the receiver dropped no message (its send queue full: fix.c fe.tx_dropped).  Default tier: the Wettzell
scenario, 6 satellites; and every channel's ephemeris announced at once behind a link eight times slower than the
real one (16 bytes a millisecond) with a 512-byte send queue -- the burst a new frame brings (every channel decodes it
at the same string boundary).  Slow tier: the GLONASS midnight, and a time-only run at a held position written over the
protocol (the engine's registers through CFG messages) down to one satellite.
"""
from __future__ import annotations

import math
import struct
import sys
from collections import Counter
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(REPO / "firmware" / "gnss" / "host"), str(REPO / "firmware" / "stm32" / "host"), str(REPO)]

import fault_catalogue as FC  # noqa: E402
import gnss_host as G  # noqa: E402

from glonass import scenario as sc  # noqa: E402

DEBUG = {"GNSS_DEBUG_NMEA": 1}


def _norm(ln: str) -> str:
    """$PGLNS,T without the print-time fields (the uncertainty, the PPS letter) and its checksum."""
    if not ln.startswith("$PGLNS,T,"):
        return ln
    f = ln.split("*")[0].split(",")
    f[3] = f[7] = ""
    return ",".join(f)


def _compare(local: list[str], fpga: list[str], eng: list[str]) -> None:
    skip = ("$PGLNS,P",)
    a = Counter(_norm(ln) for ln in local if not ln.startswith(skip))
    b = Counter(_norm(ln) for ln in fpga + eng if not ln.startswith(skip))
    missing, extra = a - b, b - a
    assert not missing, f"{sum(missing.values())} sentences of the local run missing: {list(missing)[:5]}"
    assert all(ln.startswith("$PGLNS,O,") for ln in extra), [ln for ln in extra if not ln.startswith("$PGLNS,O,")][:5]
    for kind in ("GGA", "RMC", "GSA", "ZDA"):
        assert [ln for ln in local if ln[3:6] == kind] == [ln for ln in eng if ln[3:6] == kind], kind
    assert not any(ln[3:6] in ("GGA", "RMC", "GSA", "GSV", "VTG", "ZDA") for ln in fpga)  # the engine's alone


def _nav_model(m: int, then=None):
    """on_step: register NAV_MODEL (0x75) written at the first step, before any epoch (the receiver keeps it and the
    STM32's engine gets it as a CFG message; the local engine has no filter and ignores it), then `then`."""
    state = {"done": False}

    def step(h):
        if not state["done"]:
            state["done"] = True
            h.send(G.frame(0x02, struct.pack("<BI", 0x75, m)))
        if then is not None:
            then(h)
    return step


def _both(glsc: bytes, seconds: float, defines: dict, actions=None, nav_model: int = 0, **harness):
    """actions: a factory of a fresh on_step action per run (fault_catalogue's keep their own state).  nav_model: the
    STM32 engine's navigation filter, 0 (the default here) = the snapshot solver, which must match the local engine."""
    import engine_host as E

    def act():
        return _nav_model(nav_model, actions() if actions else None)

    h0 = G.HostHarness(glsc, defines=defines, **harness)
    h0.run_until(seconds, on_step=act())
    local, _ = G.split_uart(bytes(h0.tx))
    fpga, eng, h1, e = E.cosim(glsc, seconds, defines=defines, on_step=act(), **harness)
    assert not h0.errors and not h1.errors, (h0.errors, h1.errors)
    assert e.counter(2) == 0 and e.counter(3) == 0, "engine messages refused"
    assert h1.L.fix_engine_reg(2) == 0, "messages dropped by the receiver's send queue"
    if harness.get("pps"):
        assert h0.pps_edges() == h1.pps_edges() and h0.pps_edges(), "PPS edges differ"
    return local, fpga, eng, e


def test_engine_on_the_stm32_gives_the_receivers_fixes(mingw_gcc):
    glsc = sc.scenario_to_bytes(FC.build_scenario("wtzr6", 15.0))
    local, fpga, eng, e = _both(glsc, 14.5, DEBUG)
    assert sum(ln[3:6] == "GGA" and ln.split(",")[6] != "0" for ln in eng) >= 4  # fixes, not only epochs
    assert e.counter(0) >= 10  # epochs answered
    _compare(local, fpga, eng)


def test_engine_on_the_stm32_after_an_ephemeris_burst(mingw_gcc):
    """Every channel's ephemeris announced at once (as at a new frame: 6 x 160 bytes and 4 empty ones into a 512-byte
    send queue, behind a link 16 bytes a millisecond): the receiver keeps them pending and sends each as room appears,
    before the next EPOCH -- nothing dropped, no epoch lost, the fixes go on.  (The engine's propagators restart with
    every EPH, so its numbers are not compared with the local run's.)"""
    import engine_host as E

    glsc = sc.scenario_to_bytes(FC.build_scenario("wtzr6", 15.0))
    state = {"done": False}

    def burst(h):
        if not state["done"] and h.S / G.FS >= 12.0:
            state["done"] = True
            for c in range(10):
                h.L.fix_eph_changed(c)

    _fpga, eng, h, e = E.cosim(glsc, 14.5, defines={**DEBUG, "HOST_ENG_TX_FIFO": 16, "FIX_ENG_TXQ": "512u"},
                               on_step=burst)
    assert state["done"] and not h.errors, h.errors
    assert e.counter(2) == 0 and e.counter(3) == 0, "engine messages refused"
    assert h.L.fix_engine_reg(2) == 0, "messages dropped by the receiver's send queue"
    assert h.L.fix_engine_reg(3) == 0, "epochs lost"
    gga = [ln for ln in eng if ln[3:6] == "GGA"]
    assert len(gga) >= 10 and all(ln.split(",")[6] != "0" for ln in gga[-2:])  # still fixing after the burst


def _gga_ll(ln: str) -> tuple[float, float]:
    f = ln.split(",")
    lat = int(f[2][:2]) + float(f[2][2:]) / 60.0
    lon = int(f[4][:3]) + float(f[4][3:]) / 60.0
    return (-lat if f[3] == "S" else lat), (-lon if f[5] == "W" else lon)


def test_navigation_filter_on_the_stm32_keeps_a_fix_on_one_satellite(mingw_gcc):
    """NAV_MODEL 1 (static, the default): the filter starts from the first snapshot fix and every epoch after it is
    its fix ($PGLNS,K).  The satellites drop to 2 at 20 s and to 1 at 25 s: the local engine has no fix any more
    (GGA quality 0), the filter keeps one (quality 1) within 30 m of the local run's last fix.  KF_STATUS (0x76)
    reaches the receiver; nothing dropped, no epoch lost."""
    import ctypes

    import engine_host as E

    scn = FC.build_scenario("wtzr6", 30.5)
    scn = FC._drop_plan(([2, 3, 4, 5], 20.0), ([1], 25.0))(scn) or scn
    glsc = sc.scenario_to_bytes(scn)
    h0 = G.HostHarness(glsc, defines=DEBUG)
    h0.run_until(30.0)
    local, _ = G.split_uart(bytes(h0.tx))
    fpga, eng, h, e = E.cosim(glsc, 30.0, defines=DEBUG, on_step=_nav_model(1))
    assert not h0.errors and not h.errors, (h0.errors, h.errors)
    assert e.counter(2) == 0 and e.counter(3) == 0, "engine messages refused"
    assert h.L.fix_engine_reg(2) == 0 and h.L.fix_engine_reg(3) == 0, "messages dropped or epochs lost"
    k = [ln.split("*")[0].split(",") for ln in eng if ln.startswith("$PGLNS,K,")]
    assert k and all(f[3] == "1" for f in k)  # NAV_MODEL 1
    assert any(f[4] == "1" and f[5] == "1" for f in k), "a fix from one pseudorange"
    gga_l = [ln for ln in local if ln[3:6] == "GGA"]
    gga_e = [ln for ln in eng if ln[3:6] == "GGA"]
    assert gga_l[-1].split(",")[6] == "0" and gga_e[-1].split(",")[6] == "1"
    la0, lo0 = _gga_ll([ln for ln in gga_l if ln.split(",")[6] == "1"][-1])
    la1, lo1 = _gga_ll(gga_e[-1])
    d = 6371000.0 * math.hypot(math.radians(la1 - la0), math.radians(lo1 - lo0) * math.cos(math.radians(la0)))
    assert d < 30.0, d
    h.L.fix_kf_status.restype = ctypes.c_uint32
    st = h.L.fix_kf_status()
    assert st >> 28 == 1 and (st >> 24) & 15 == 1 and (st & 0xFFFF) < 500, hex(st)
    # $PGLNS,S "used": the satellites of the epoch's fix, here the filter's one -- not the 6 of the snapshot solver's
    # last solve, 10 s ago
    s = [ln.split("*")[0].split(",") for ln in fpga if ln.startswith("$PGLNS,S,")]
    assert (s[-1][6], s[-1][7]) == ("1", "1"), s[-1]


def _reg(h, addr: int) -> int:
    """Register `addr` read over the binary protocol (20 ms of the harness's time, the engine channel not moved)."""
    start = len(h.tx)
    h.send(G.frame(0x03, bytes([addr])))
    h.run_ms(20)
    v = [struct.unpack_from("<I", p, 1)[0] for t, p in G.split_uart(bytes(h.tx[start:]))[1] if t == 0x83 and p[0] == addr]
    assert v, f"no reply for register 0x{addr:02X}"
    return v[0]


def _write(h, addr: int, value: int) -> None:
    h.send(G.frame(0x02, struct.pack("<BI", addr, value & 0xFFFFFFFF)))


def _engine_settings(eng) -> dict:
    """What the STM32's engine holds of the registers it owns (its own accessors, engine.h)."""
    import ctypes

    eng.L.engine_alt_hold.restype = ctypes.c_int32
    return {0x59: eng.L.engine_alt_hold(), 0x69: eng.L.engine_hold_cfg(), 0x75: eng.L.engine_nav_model()}


# ALT_HOLD_CM (the scenario's own height), TIME_SRC_CFG (time-only and prefer, no survey), NAV_MODEL (walking)
SETTINGS = {0x59: 66600, 0x69: 0x5, 0x75: 2}


def test_a_receiver_restart_takes_over_the_engines_settings(mingw_gcc):
    """The FPGA's CPU restarts alone (register REBOOT, SW1, a CHIPEN cycle) while the STM32 runs on.  The engine
    keeps what was written to it.  The restarted receiver says HELLO, the engine answers with its settings and its
    own HELLO, and the receiver's registers read them again: ALT_HOLD_CM 0x59, TIME_SRC_CFG 0x69, NAV_MODEL 0x75 and
    NMEA_CFG 0x45.  ENGINE 0x73 bit 0 is set, and the fixes go on with nothing dropped and no epoch lost.  (Without
    the HELLO its registers would read their boot values while the engine goes on with the old settings.)"""
    import engine_host as E

    glsc = sc.scenario_to_bytes(FC.build_scenario("wtzr6", 15.0))
    h1, eng, move = E.attach(glsc, DEBUG)
    h1.run_until(1.0, on_step=move)
    want = {**SETTINGS, 0x45: _reg(h1, 0x45) & ~0x10}  # NMEA_CFG without VTG
    for a, v in want.items():
        _write(h1, a, v)
    h1.run_until(3.0, on_step=move)
    assert {a: _reg(h1, a) for a in want} == want and _engine_settings(eng) == SETTINGS
    assert h1.L.fix_engine_reg(0) & 1, "ENGINE bit 0 after a start from power-on"

    _fpga, sent, h2, _ = E.cosim(glsc, 14.5, defines=DEBUG, engine=eng)  # a new receiver, the same engine
    assert not h2.errors, h2.errors
    assert h2.L.fix_engine_reg(0) & 1, "ENGINE bit 0: the engine answers the restarted receiver"
    assert {a: _reg(h2, a) for a in want} == want, "the registers read the engine's settings"
    assert _engine_settings(eng) == SETTINGS, "and the engine still has them"
    assert h2.L.fix_engine_reg(2) == 0 and h2.L.fix_engine_reg(3) == 0, "messages dropped or epochs lost"
    assert eng.counter(2) == 0 and eng.counter(3) == 0, "engine messages refused"
    gga = [ln for ln in sent if ln[3:6] == "GGA"]
    assert gga and gga[-1].split(",")[6] == "1" and not any(ln[3:6] == "VTG" for ln in sent)


def test_a_register_written_right_after_a_restart_wins(mingw_gcc):
    """The same restart, and ALT_HOLD_CM written in the restarted receiver's first millisecond, before the engine's
    answer to its HELLO is in: the new value stands on both sides (the engine's older copy does not come back)."""
    import engine_host as E

    glsc = sc.scenario_to_bytes(FC.build_scenario("wtzr6", 15.0))
    h1, eng, move = E.attach(glsc, DEBUG)
    h1.run_until(1.0, on_step=move)
    for a, v in SETTINGS.items():
        _write(h1, a, v)
    h1.run_until(3.0, on_step=move)
    h2, _, move = E.attach(glsc, DEBUG, eng)
    _write(h2, 0x59, 66700)
    h2.run_until(3.0, on_step=move)
    assert _reg(h2, 0x59) == 66700 and _engine_settings(eng) == {**SETTINGS, 0x59: 66700}
    assert _reg(h2, 0x75) == SETTINGS[0x75]  # (the settings not written come from the engine, as above)


def test_a_shadow_run_compares_again_after_a_receiver_restart(mingw_gcc):
    """GNSS_ENGINE 2 (both engines, compared: ENGINE_SHADOW 0x74).  The receiver's own engine is the reference, so
    after its restart it does not take the STM32's settings: it says HELLO, gets the engine's, sends its own
    settings and goes on comparing, without a difference."""
    import engine_host as E

    glsc = sc.scenario_to_bytes(FC.build_scenario("wtzr6", 15.0))
    shadow = {**DEBUG, "GNSS_ENGINE": 2}
    h1, eng, move = E.attach(glsc, shadow)
    h1.run_until(12.5, on_step=move)
    assert h1.L.fix_engine_reg(4) >= 8 and h1.L.fix_engine_reg(5) == 0, "epochs compared, none different"
    h2, _, move = E.attach(glsc, shadow, eng)
    h2.run_until(14.5, on_step=move)
    assert not h2.errors, h2.errors
    assert h2.L.fix_engine_reg(0) & 1, "ENGINE bit 0"
    assert h2.L.fix_engine_reg(4) >= 10 and h2.L.fix_engine_reg(5) == 0, "compared again, none different"
    assert h2.L.fix_engine_reg(2) == 0 and eng.counter(2) == 0 and eng.counter(3) == 0, "dropped or refused"


def test_an_engine_restart_gets_the_receivers_settings_again(mingw_gcc):
    """The other way round: the STM32 restarts (a new engine at 5 s) while the receiver runs on.  Its HELLO makes the
    receiver send everything the engine keeps: the settings, and every channel's ephemeris, so the fixes come back."""
    import engine_host as E

    glsc = sc.scenario_to_bytes(FC.build_scenario("wtzr6", 20.0))
    h, eng, move = E.attach(glsc, DEBUG)
    h.run_until(1.0, on_step=move)
    for a, v in SETTINGS.items():
        _write(h, a, v)
    h.run_until(13.0, on_step=move)
    assert _engine_settings(eng) == SETTINGS
    eng2 = E.Engine(dict(DEBUG))
    h.run_until(19.5, on_step=lambda hh: E.pump(hh, eng2))
    assert _engine_settings(eng2) == SETTINGS, "the new engine has the receiver's settings"
    assert h.L.fix_engine_reg(0) & 1 and h.L.fix_engine_reg(2) == 0, "ENGINE bit 0, nothing dropped"
    assert h.L.fix_engine_reg(3) <= 1, "at most the epoch in flight was lost"
    assert eng2.counter(2) == 0 and eng2.counter(3) <= 1, "engine messages refused (a VERDICT without its EPOCH at most)"
    gga = [ln for ln in eng2.nmea.decode("ascii", "replace").splitlines() if ln[3:6] == "GGA"]
    assert gga and gga[-1].split(",")[6] == "1", "fixes again from the new engine"


def test_a_power_cycle_keeps_the_settings(mingw_gcc):
    """Both sides lose power and start again together (the board's USB power cycled): a new receiver and a new
    engine, the engine with the flash the old one left (firmware/stm32/src/settings.h).  The receiver's registers
    read the settings written before -- through the engine's answer to the receiver's HELLO, although the receiver
    first meets the engine's own start-up HELLO and sends it its boot values -- and the engine ends with them too.
    (A receiver that sees few satellites needs its held height again after a power cut: without it, no fix.)"""
    import engine_host as E

    glsc = sc.scenario_to_bytes(FC.build_scenario("wtzr6", 15.0))
    defs = {**DEBUG, "ENGINE_SETTINGS_SETTLE_MS": 500}
    h1, eng, move = E.attach(glsc, DEBUG, E.Engine(defs))
    h1.run_until(1.0, on_step=move)
    want = {**SETTINGS, 0x45: _reg(h1, 0x45) & ~0x10}  # NMEA_CFG without VTG
    for a, v in want.items():
        _write(h1, a, v)
    h1.run_until(4.0, on_step=move)
    assert eng.L.settings_counter(0) == 1, "one record written once the settings stood"

    eng2 = E.Engine(defs, flash=eng.flash_image())
    _fpga, sent, h2, _ = E.cosim(glsc, 14.5, defines=DEBUG, engine=eng2)
    assert not h2.errors, h2.errors
    assert {a: _reg(h2, a) for a in want} == want, "the registers read the kept settings"
    assert _engine_settings(eng2) == SETTINGS, "and the engine solves with them"
    assert h2.L.fix_engine_reg(2) == 0 and eng2.counter(2) == 0 and eng2.counter(3) == 0, "dropped or refused"
    assert eng2.L.settings_counter(0) == 0, "the boot values passing through were not written"
    gga = [ln for ln in sent if ln[3:6] == "GGA"]
    assert gga and gga[-1].split(",")[6] == "1" and not any(ln[3:6] == "VTG" for ln in sent)


def test_a_silent_engine_gives_no_coarse_time(mingw_gcc):
    """The STM32 stops answering (halted over SWD, say) while the receiver runs on: its epochs go unanswered, and the
    engine's receiver clock, no longer rebased by an OUT, stops being the receiver's coarse time (fix.c
    fix_coarse_rx_time: -1, as before the first fix).  The next OUT brings it back.  (Left in use, its
    signed 32-bit sample difference would wrap 111.8 s after the last OUT: a coarse time 223.696 s off for every
    channel that anchors on it.)"""
    import ctypes

    import engine_host as E

    glsc = sc.scenario_to_bytes(FC.build_scenario("wtzr6", 20.0))
    h, eng, move = E.attach(glsc, DEBUG)
    h.L.fix_coarse_rx_time.argtypes, h.L.fix_coarse_rx_time.restype = [ctypes.c_uint32], ctypes.c_double
    coarse = lambda: h.L.fix_coarse_rx_time(h.S & 0xFFFFFFFF)  # noqa: E731
    h.run_until(12.0, on_step=move)
    assert coarse() > 0.0, "a coarse time from the engine's clock after the first fixes"
    h.run_until(15.0)  # the engine silent: nothing moves on the channel
    assert h.L.fix_engine_reg(3) >= 1, "epochs lost"
    assert coarse() == -1.0, "the engine's clock is no coarse time while it is silent"
    h.run_until(19.0, on_step=move)
    assert coarse() > 0.0, "back with the engine's next OUT"


def test_fix_count_and_ttff_start_again_with_the_stream(mingw_gcc):
    """NAV_MODEL 1 (the filter, the STM32's default): FIXES 0x42 and TTFF_MS 0x4B belong to the stream.  A stream
    restart (SCN_STATE: fix_reset, the engine's RESET) puts FIXES back to 0, TTFF_MS reads 0 until the new stream's
    first fix and then that fix's time, about the first stream's: the filter's own fix count starts again too."""
    import engine_host as E

    glsc = sc.scenario_to_bytes(FC.build_scenario("wtzr6", 15.0))
    h, _eng, move = E.attach(glsc, DEBUG)
    h.run_until(14.0, on_step=_nav_model(1, move))
    fixes1, ttff1 = _reg(h, 0x42), _reg(h, 0x4B)
    assert fixes1 >= 3 and 8000 < ttff1 < 12000, (fixes1, ttff1)
    _write(h, 0x48, 1)  # SCN_STATE = start: the playback and the cold start again
    while h.S >= G.FS:  # (the main loop takes the write: the stream position goes back to 0)
        h.step()
        move(h)
    h.run_until(4.0, on_step=move)
    assert (_reg(h, 0x42), _reg(h, 0x4B)) == (0, 0), "no fix yet in the new stream"
    h.run_until(14.0, on_step=move)
    fixes2, ttff2 = _reg(h, 0x42), _reg(h, 0x4B)
    assert 3 <= fixes2 <= fixes1 + 1 and abs(ttff2 - ttff1) <= 1000, (fixes1, ttff1, fixes2, ttff2)


def test_profile_times_from_the_stm32_read_as_microseconds(mingw_gcc):
    """$PGLNS,P: the solver's and the report's time of an epoch solved on the STM32.  The engine measures them with
    its own cycle counter (here 144 MHz, and 14,400 cycles = 100 us between two reads); the line must give
    microseconds whatever the receiver's own tick rate (48 MHz) is."""
    import engine_host as E

    glsc = sc.scenario_to_bytes(FC.build_scenario("wtzr6", 15.0))
    h, eng, move = E.attach(glsc, DEBUG)
    eng.L.host_engine_cycles(14400, 144_000_000)
    h.run_until(14.5, on_step=move)
    lines, _ = G.split_uart(bytes(h.tx))
    p = [ln.split("*")[0].split(",") for ln in lines if ln.startswith("$PGLNS,P,")]
    solved = [(int(f[4]), int(f[5])) for f in p if int(f[4])]  # (pvt us, report us) of the epochs with a solve
    assert len(solved) >= 4 and set(solved) == {(100, 100)}, solved[:5]


@pytest.mark.slow
def test_engine_on_the_stm32_across_glonass_midnight(mingw_gcc):
    glsc = sc.scenario_to_bytes(FC.build_scenario("midnight", 21.0))
    _compare(*_both(glsc, 20.0, DEBUG)[:3])


@pytest.mark.slow
def test_engine_on_the_stm32_time_only_at_a_held_position(mingw_gcc):
    """FC time_hold_621: the held position written at 1 s (CFG messages to the engine), 6 -> 2 satellites at 20 s,
    1 at 30 s: the time-only epochs (GGA quality 7) and the PPS come out the same."""
    scn = FC.build_scenario("wtzr6", 36.5)
    scn = FC._drop_plan(([2, 3, 4, 5], 20.0), ([1], 30.0))(scn) or scn
    glsc = sc.scenario_to_bytes(scn)
    local, fpga, eng, _e = _both(glsc, 36.0, {**DEBUG, "GNSS_TO_SINGLE_MAX_S": 12}, actions=lambda: FC._hold_pos(1.0),
                                 pps=True)
    _compare(local, fpga, eng)
    gga = [ln for ln in eng if ln[3:6] == "GGA"]
    assert any(ln.split(",")[6] == "7" for ln in gga)  # time-only epochs: GGA quality 7 at the held position
