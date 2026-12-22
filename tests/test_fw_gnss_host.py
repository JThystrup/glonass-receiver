"""End-to-end test of the ACTUAL receiver firmware (firmware/gnss) on the host.

The firmware's C code -- main loop, interrupt handlers, scenario player, correlator / VFE / capture
drivers, acquisition state machine, channel manager, tracking, navigation decoding, measurement
formation, PVT, NMEA and the binary host protocol -- is compiled unchanged into a DLL with a
register-level host HAL (firmware/gnss/host/hal_host.c).  firmware/gnss/host/gnss_host.py is the
machine around it: the virtual front end is glonass/frontend_fast.py fed only by the player's
register writes from the GLSC file, the correlator is glonass/correlator_model.py (bit-exact with
the RTL) driven record by record through the emulated mailbox and the firmware's interrupt, the UART
bytes are captured.  The NMEA is judged with scripts/nmea_map.py's parser against the scenario truth.

Default tier (~2 min, one shared ~86 s run): the default Wettzell scenario (real IGS ephemeris,
t0 = 76198.2, 6 satellites, seed 11, 15 s): cold start, all six acquired and tracked, strings 1-5
decoded, fixes every second from 10 s (strings 1-4 of the frame at 76200 in hand at ~9.9 s); the
average position over the fixes after the first is within 10 m horizontal / 15 m vertical (every
fix reported), UTC within the 10 ms print resolution; no VFE lateness / underflow, no record
overrun; the binary protocol answers in the middle of the NMEA stream; PARK / reboot; the player
never leaks truth (a file with every non-generator field scrambled gives the same UART bytes); the
status LED (led_status.c through the host HAL's ledctl log) shows the boot lamp test, tracking, a blink
per fix, the scenario end, and after a restart the acquisition blink; the led-test hold (register 0x54
write) holds it, expires after 8 s and never trips the main-loop watchdog.
Slow tier (-m slow or GLONASS_SLOW=1): scenario stop / restart, the per-record interrupt mode, and
the same firmware with the target's CPU time charged for every slow main-loop step (acquisition
~21 s, cold fix 0.9 s, warm fix 0.29 s) on a 60 s scenario.
Needs the mingw-w64 gcc (MINGW_GCC_DIR); skips without it.

Run:  .venv/Scripts/python -m pytest tests/test_fw_gnss_host.py -s          (default tier)
      .venv/Scripts/python -m pytest -m slow tests/test_fw_gnss_host.py -s  (slow tier)
"""

from __future__ import annotations

import datetime as dt
import math
import os
import struct
import sys
import time
from pathlib import Path

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[1]
for p in (REPO, REPO / "firmware" / "gnss" / "host", REPO / "scripts"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import gnss_host as G  # noqa: E402
import nmea_map  # noqa: E402

from glonass import status_led as SL  # noqa: E402

from glonass import scenario as sc  # noqa: E402
from glonass.rinex_nav import read_glonass_nav  # noqa: E402

RINEX = REPO / "tests" / "data" / "glonass_brdc_2026263_1815_all.rnx"
DATE = dt.date(2026, 9, 20)
WTZR = sc.ReceiverSpec(49.1442, 12.8789, 666.0, clock_offset_s=0.37, clock_ppm=0.42)
FS = 19.2e6

pytestmark = pytest.mark.skipif(not G.MINGW_GCC.exists(), reason="mingw-w64 gcc not installed (MINGW_GCC_DIR)")


def _slow_enabled(config) -> bool:
    if os.environ.get("GLONASS_SLOW") == "1":
        return True
    expr = config.getoption("-m") or ""
    return "slow" in expr and "not slow" not in expr


@pytest.fixture(autouse=True)
def _gate_slow(request):
    if request.node.get_closest_marker("slow") and not _slow_enabled(request.config):
        pytest.skip("slow: run with -m slow or GLONASS_SLOW=1")


@pytest.fixture(scope="module")
def rinex():
    return read_glonass_nav(RINEX)


def make_scenario(rinex, t0=76198.2, duration=15.0, max_channels=6, seed=11):
    hdr, ephs = rinex
    return sc.build_scenario(sc.ScenarioSpec(receiver=WTZR, t0_s=t0, date=DATE, duration_s=duration, ephemerides=ephs,
                                             tau_c_s=hdr.tau_c_s, seed=seed, max_channels=max_channels))


# ------------------------------------------------------------------------------------------------
# NMEA evaluation (scripts/nmea_map.py's parser)
# ------------------------------------------------------------------------------------------------
def gga_fixes(lines):
    """Every GGA with a fix: dict(utc, lat, lon, alt, sep, h, nsat, hdop, talker)."""
    out = []
    for ln in lines:
        parsed = nmea_map.split_sentence(ln)
        if not parsed or parsed[1] != "GGA":
            continue
        talker, _t, f = parsed
        q = nmea_map._i(f[5])
        if not q:
            continue
        lat = nmea_map.parse_latlon(f[1], f[2])
        lon = nmea_map.parse_latlon(f[3], f[4])
        alt, sep = nmea_map._f(f[8]), nmea_map._f(f[10])
        out.append({"utc": nmea_map.parse_utc_time(f[0]), "lat": lat, "lon": lon, "alt": alt, "sep": sep,
                    "h": alt + sep, "nsat": nmea_map._i(f[6]), "hdop": nmea_map._f(f[7]), "talker": talker})
    return out


def fix_errors(fixes, truth=WTZR):
    rows = []
    for f in fixes:
        e, n = nmea_map.enu_offset(f["lat"], f["lon"], truth.lat_deg, truth.lon_deg)
        rows.append((e, n, f["h"] - truth.height_m))
    return np.array(rows)


def evaluate(fixes, log=print):
    """Per-fix errors and the error of the average position over the fixes after the first."""
    err = fix_errors(fixes)
    for f, (e, n, u) in zip(fixes, err):
        log(f"   fix {nmea_map.format_utc_time(f['utc'])} UTC: E {e:+6.2f} N {n:+6.2f} U {u:+6.2f} m "
            f"(H {math.hypot(e, n):5.2f}), {f['nsat']} sats, HDOP {f['hdop']}")
    after = fixes[1:] if len(fixes) > 1 else fixes
    lat = np.mean([f["lat"] for f in after])
    lon = np.mean([f["lon"] for f in after])
    h = np.mean([f["h"] for f in after])
    e, n = nmea_map.enu_offset(lat, lon, WTZR.lat_deg, WTZR.lon_deg)
    avg = {"h_err": math.hypot(e, n), "v_err": h - WTZR.height_m, "n": len(after),
           "mean_h_of_fixes": float(np.mean(np.hypot(err[1:, 0], err[1:, 1]))) if len(err) > 1 else float("nan"),
           "rms_v_of_fixes": float(np.sqrt(np.mean(err[1:, 2] ** 2))) if len(err) > 1 else float("nan")}
    log(f"   average of {avg['n']} fixes after the first: H {avg['h_err']:.2f} m, V {avg['v_err']:+.2f} m "
        f"(mean per-fix H {avg['mean_h_of_fixes']:.2f} m, rms V {avg['rms_v_of_fixes']:.2f} m)")
    return err, avg


def reg_read(addr: int) -> bytes:
    return G.frame(0x03, bytes([addr]))


# ------------------------------------------------------------------------------------------------
# the default run
# ------------------------------------------------------------------------------------------------
@pytest.fixture(scope="module")
def default_run(rinex):
    scn = make_scenario(rinex)
    assert len(scn.satellites) == 6
    glsc = sc.scenario_to_bytes(scn)
    t = time.perf_counter()
    h = G.HostHarness(glsc)
    sent = {}

    def on_step(hh):
        s = hh.S / FS
        if "mid" not in sent and s >= 5.0:
            sent["mid"] = len(hh.tx)
            hh.send(G.frame(0x01) + reg_read(0x00) + reg_read(0x1D) + reg_read(0x40) + G.frame(0x20, b"\x00")
                    + G.frame(0x21))
        if "late" not in sent and s >= 13.05:
            sent["late"] = len(hh.tx)
            hh.send(reg_read(0x42) + reg_read(0x4C) + reg_read(0x4F) + reg_read(0x44) + reg_read(0x45) + G.frame(0x21)
                    + G.frame(0x20, b"\x00"))
        if "talker" not in sent and s >= 13.6:
            sent["talker"] = len(hh.tx)
            hh.send(G.frame(0x02, struct.pack("<BI", 0x45, 0x7F)))  # NMEA_CFG: all sentences, talker GL

    h.run_until(14.95, on_step=on_step)
    wall = time.perf_counter() - t
    lines, frames = G.split_uart(bytes(h.tx))
    print(f"\nhost run: {h.S / FS:.2f} s of stream in {wall:.1f} s wall; stats {h.stats}")
    # snapshots: led_run and test_park_and_reboot_commands continue the same harness afterwards
    return {"scn": scn, "h": h, "lines": lines, "frames": frames, "sent": sent, "wall": wall,
            "stats": dict(h.stats), "errors": list(h.errors), "end_ms": h.ms}


def test_max2769b_design_words_match_python():
    from glonass import max2769b

    c = max2769b.design_configuration()
    src = (REPO / "firmware" / "gnss" / "gnss.c").read_text()
    for v in (c.conf1, c.conf2, c.pllconf, c.div, c.fdiv):
        assert f"0x{v:08X}u" in src, hex(v)


def test_harness_ran_clean(default_run):
    st = default_run["stats"]
    assert not default_run["errors"], default_run["errors"]
    assert st["late_records"] == 0 and st["sym_race"] == 0 and st["load_in_past"] == 0
    assert st["loads"] == 6 and st["disables"] == 0          # six channels, none lost
    assert st["records"] > 6 * 12000
    assert st["isr_corr"] == 0  # GNSS_CORR_COALESCE: the 1 kHz tick services the mailbox, no per-record IRQ
    # 2 snapshots per FDMA channel, then 2 more per candidate in the hand-off verification (acqmgr.h)
    assert st["captures"] == 14 * 2 + 6 * 2
    assert st["max_rec_queued"] <= 16


def test_nmea_stream_parses_with_talkers(default_run):
    lines = default_run["lines"]
    stt = nmea_map.NmeaState(truth=(WTZR.lat_deg, WTZR.lon_deg))
    for ln in lines:
        stt.feed_line(ln)
    snap = stt.snapshot()
    c = snap["counters"]
    assert c["bad_checksum"] == 0 and c["malformed"] == 0 and c["non_nmea"] == 0, c
    per = c["per_type"]
    for t in ("GNGGA", "GNRMC", "GNGSA", "GNVTG", "GNZDA", "GLGSV"):
        assert per.get(t, 0) >= 3, (t, per)
    assert per.get("PGLNS", 0) >= 15
    # the talker switch (NMEA_CFG written at 13.6 s) took effect: the last epoch is all GL
    assert per.get("GLGGA", 0) >= 1 and lines[-1].startswith("$PGLNS")
    last_gga = [ln for ln in lines if ln[3:6] == "GGA"][-1]
    assert last_gga.startswith("$GLGGA")
    for ln in lines:  # NMEA 0183 length limit
        assert len(ln) + 2 <= 82, ln
    # one epoch a second from the first second of stream (no-fix epochs before the first fix)
    assert per.get("GNGGA", 0) + per.get("GLGGA", 0) >= 14


def test_acquired_set_equals_scenario(default_run):
    scn, lines = default_run["scn"], default_run["lines"]
    gsv_ids = set()
    for ln in lines:
        p = nmea_map.split_sentence(ln)
        if p and p[1] == "GSV":
            f = p[2]
            for i in range(3, len(f) - 3, 4):
                if f[i]:
                    gsv_ids.add(int(f[i]))
    assert gsv_ids == {64 + s.slot for s in scn.satellites}
    # $PGLNS channel list: the six k values, all TRACKING with ephemeris + anchor + slot at the end
    ch = [ln for ln in lines if ln.startswith("$PGLNS,C,")][-2:]
    fields = [f for ln in ch for f in ln.split("*")[0].split(",")[3:] if f != "-"]
    ks = sorted(int(f[:2]) for f in fields)
    assert ks == sorted(s.k for s in scn.satellites)
    assert all(f[2] == "T" and f.endswith("EAS") for f in fields), fields


def test_fix_accuracy_against_truth(default_run):
    scn, lines = default_run["scn"], default_run["lines"]
    fixes = gga_fixes(lines)
    print(f"\n{len(fixes)} fixes")
    err, avg = evaluate(fixes)
    assert len(fixes) >= 4
    # first fix at the 10 s grid instant: strings 1-4 of every channel decoded by ~9.9 s
    assert fixes[0]["nsat"] == 6
    assert abs(fixes[0]["utc"] + 10800.0 - scn.spec.tau_c_s - (scn.spec.t0_s + 10.0)) < 0.01
    assert avg["h_err"] < 10.0 and abs(avg["v_err"]) < 15.0, avg
    # single fixes: the noise-limited spread (1 s fit of a 1 Hz DLL, VDOP 2.8)
    assert np.all(np.hypot(err[:, 0], err[:, 1]) < 10.0) and np.all(np.abs(err[:, 2]) < 25.0)
    # UTC = GLONASS - 3 h + tau_c at the fix sample N = k fs (10 ms resolution)
    t0 = scn.spec.t0_s
    for f in fixes:
        glo = f["utc"] + 10800.0 - scn.spec.tau_c_s
        k = round((glo - t0) * (1 + scn.eps))
        truth = scn.true_time(int(k * FS)) - 10800.0 + scn.spec.tau_c_s
        assert abs(f["utc"] - truth) < 0.006, (f["utc"], truth)


def test_status_and_health(default_run):
    lines = default_run["lines"]
    st = [ln for ln in lines if ln.startswith("$PGLNS,S,")]
    last = st[-1].split("*")[0].split(",")
    assert last[3] == "F" and last[6] == "6" and last[7] == "6"
    assert int(last[8], 16) == 0, f"health flags {last[8]}"
    assert last[9].startswith("G")  # player running
    # acquisition progress was reported while searching, then T (tracking), then F (fix)
    modes = [s.split(",")[3] for s in st]
    assert modes[-1] == "F" and "T" in modes


# ------------------------------------------------------------------------------------------------
# the status LED (firmware/gnss/led_status.c) in the whole receiver
# ------------------------------------------------------------------------------------------------
LIT, DARK = 0x3, 0x1  # ledctl_control: bit 0 override, bit 1 the LED (led_status.h)
LAMP = [(10, "on"), (1500, "off")]  # the boot lamp test from the first tick: on 1.5 s, off 0.5 s


def led_seen(log):
    """hal_leds writes (tick ms, sample, value) -> [(tick ms, stream s, "on" / "off")].  Every write must carry
    the firmware-override bit (without it the gateware's heartbeat would show)."""
    out = []
    for ms, smp, v in log:
        assert v in (LIT, DARK), f"ledctl_control at {ms} ms: {v:#x}"
        out.append((ms, smp / FS, SL.single_seen(v)))
    return out


@pytest.fixture(scope="module")
def led_run(default_run):
    """default_run continued on the same harness: past the scenario end (15.0 s of stream), then
    SCN_START (playback from the beginning, cold start, no lamp test) until it tracks again."""
    h = default_run["h"]
    h.run_ms(300)                        # the stream stops at 15.0 s; ticks go on
    restart_ms = h.ms
    h.send(G.frame(0x20, b"\x01"))       # SCN_START
    h.run_ms(1500)
    lines, _ = G.split_uart(bytes(h.tx))
    return {"log": h.led_log(), "restart_ms": restart_ms, "errors": list(h.errors), "lines": lines}


def test_status_led_sequence(default_run, led_run):
    """The status LED as the real firmware drives it: lamp test at boot (on 1.5 s, off 0.5 s), a 100 ms flash a
    second once tracking, one 150 ms off-blink per fix (one per GGA fix) on a steady light, the stopped
    pattern when the scenario ends, and after SCN_START the even 1 Hz acquisition blink (no lamp test), then
    the tracking flash again.  In the fast-CPU host mode the cold search ends inside the boot lamp test, so
    the boot run shows no acquisition blink (test_realistic_cpu_time_60s sees ~58 s of it)."""
    assert not led_run["errors"], led_run["errors"]
    col = led_seen(led_run["log"])
    assert all(ms % 10 == 0 for ms, _, _ in col)                 # the tick's 10 ms grid
    assert all(a[2] != b[2] for a, b in zip(col, col[1:]))        # written only on a change
    assert [(ms, c) for ms, _, c in col[:2]] == LAMP
    boot = [x for x in col[2:] if x[0] <= default_run["end_ms"]]
    # fix phase: exactly one off-blink per fix, 150 ms each, at the 1 s fix instants from 10 s
    fixes = gga_fixes(default_run["lines"])
    fx = boot[-2 * len(fixes):]
    assert [c for _, _, c in fx] == ["off", "on"] * len(fixes), fx
    assert all(g[0] - o[0] == 150 for o, g in zip(fx[0::2], fx[1::2]))
    assert [round(s) for _, s, _ in fx[0::2]] == list(range(10, 10 + len(fixes)))
    assert all(s - round(s) < 0.1 for _, s, _ in fx[0::2])
    # before it: the tracking flash, 100 ms once a second from the end of the lamp test
    flash = boot[:-2 * len(fixes)]
    assert [ms for ms, _, c in flash if c == "on"] == list(range(2000, fx[0][0], 1000)), flash
    assert [ms for ms, _, c in flash if c == "off"] == list(range(2100, fx[0][0], 1000)), flash
    # scenario end at 15.0 s of stream: the stopped pattern (2 s on / 2 s off on the tick's phase: dark there)
    tail = [x for x in col if default_run["end_ms"] < x[0] <= led_run["restart_ms"]]
    assert [c for _, _, c in tail] == ["off"] and abs(tail[0][1] - 15.0) < 1e-6 and tail[0][0] % 4000 >= 2000, tail
    # restart: the 1 Hz blink (500 ms on the tick's phase) while searching, no lamp test, then the flash
    rs = [x for x in col if x[0] > led_run["restart_ms"]]
    assert rs[0][2] == "on" and rs[0][0] - led_run["restart_ms"] <= 10, rs
    assert all(ms % 1000 == 0 for ms, _, c in rs[1:] if c == "on"), rs
    offs = [ms % 1000 for ms, _, c in rs if c == "off"]
    assert offs == sorted(offs, reverse=True) and set(offs) == {500, 100}, rs  # searching, then tracking
    # the $PGLNS,S modes agree: stopped (X) after the scenario end, tracking (T) after the restart
    modes = [ln.split(",")[3] for ln in led_run["lines"] if ln.startswith("$PGLNS,S,")]
    assert "X" in modes and modes[-1] == "T"
    print(f"\nLED: {len(col)} writes; {len(flash) // 2} tracking flashes, {len(fixes)} fix blinks, restart {rs}")


def _reg_reads(h, addrs) -> dict[int, int]:
    """Register reads through the binary protocol, answered by the firmware's main loop."""
    start = len(h.tx)
    h.send(b"".join(G.frame(0x03, bytes([a])) for a in addrs))
    h.run_ms(20)
    _, frames = G.split_uart(bytes(h.tx[start:]))
    return {p[0]: struct.unpack_from("<I", p, 1)[0] for t, p in frames if t == 0x83}


def test_led_fault_without_scenario_and_lamp_test_on_every_start():
    """No scenario in the flash (harness build, player_open fails): the receiver stops, and the LED says fault
    (4 Hz), not "scenario finished".  gnss_init run a second time on the same DLL -- a firmware start without
    crt0 re-zeroing .bss, gnss.ms far from 0 -- replays the lamp test from that tick (the led_status_boot call
    in gnss_init; without it the lamp test only ran because the zeroed .bss happened to match tick 0).
    Register 0x54 reads the LED register back, 0x52 / 0x53 (stack) are 0 on the host, and PARK hands the LED
    to the gateware."""
    h = G.HostHarness(None)                    # no VFE, no scenario
    h.run_ms(2000)
    lines, _ = G.split_uart(bytes(h.tx))
    st = [ln.split("*")[0].split(",") for ln in lines if ln.startswith("$PGLNS,S,")]
    assert st and all(f[3] == "X" and f[9].startswith("N") for f in st), st  # stopped, player: none
    h.run_ms(1000)                             # the lamp test takes 2 s now
    col = led_seen(h.led_log())
    assert [(ms, c) for ms, _, c in col[:2]] == LAMP
    fault = col[2:]
    # 2000 ms is a multiple of the 250 ms fault period: the blink starts lit
    assert [c for _, _, c in fault] == ["on", "off"] * (len(fault) // 2) + ["on"] * (len(fault) % 2), fault
    assert fault[0][0] == 2000 and all(ms % 250 == (0 if c == "on" else 130) for ms, _, c in fault), fault
    assert len(fault) >= 6                     # 4 Hz: 125 ms on, 125 ms off (on the 10 ms grid)
    # the LED register reads back the value last written + the two constant bits; no hold; no painted stack on
    # the host
    regs = _reg_reads(h, (0x54, 0x52, 0x53))
    assert regs[0x54] == h.led_log()[-1][2] | SL.REG_GW_FIXED | SL.REG_SINGLE, regs
    assert SL.single_seen(regs[0x54]) in ("on", "off")
    assert regs[0x52] == 0 and regs[0x53] == 0
    # a second gnss_init at a tick far from 0: the lamp test again, from that tick
    while h.ms % 250:                          # (on the fault blink's phase)
        h.step()
    restart = h.ms
    n0 = len(h.led_log())
    h.L.gnss_init()
    h.run_ms(1500)
    h.run_ms(1000)
    again = led_seen(h.led_log()[n0:])
    assert restart > 2000
    assert [(ms - restart, c) for ms, _, c in again[:2]] == LAMP, again
    assert (again[2][0] - restart, again[2][2]) == (2000, "on") and len(again) >= 5  # the fault blink again
    # PARK: the LED goes back to the gateware (0: no override bit) before the CPU would spin
    n1 = len(h.led_log())
    h.send(G.frame(0x02, struct.pack("<BI", 0x1E, 0x5041524B)))
    assert h.L.host_parks() == 1
    assert [v for _, _, v in h.led_log()[n1:]] == [0]  # 0: the gateware's own default
    assert SL.single_seen(0) == "gateware default"
    assert _reg_reads(h, (0x54,))[0x54] & 0xF in (0, LIT, DARK)  # host model keeps running (fault blink)


def test_led_test_hold_in_the_running_receiver():
    """The led-test hold through the binary protocol (register 0x54 write), in the whole firmware: a write
    without the magic is ignored; a hold shows at once and replaces the fault blink; register 0x54 reports it;
    the main loop keeps running (status line every second); 8 s after the last command the blink is back; a raw
    value is written as it is; the release write ends a hold at once."""
    h = G.HostHarness(None)
    h.run_ms(2600)                                   # lamp test over, fault blink (4 Hz)

    def write54(v):
        h.send(G.frame(0x02, struct.pack("<BI", 0x54, v)))

    cfg = SL.default_config()
    n0 = len(h.led_log())
    write54(0x2)                                     # no magic: ignored
    write54(cfg.hold_magic | (7 << 8) | 0x2)         # unknown op: ignored
    h.run_ms(300)
    assert {v for _, _, v in h.led_log()[n0:]} == {LIT, DARK}
    assert not _reg_reads(h, (0x54,))[0x54] & SL.REG_HOLD
    while h.ms % 250:                                # the blink's lit half starts here, and 8 s later
        h.step()
    t_hold = h.ms
    n1 = len(h.led_log())
    write54(SL.hold_command(cfg, cfg.op_set, 0))     # hold it dark
    h.run_ms(40)
    held = h.led_log()[n1:]
    assert [v for _, _, v in held] == [DARK] and held[0][0] - t_hold <= 30, held
    reg = _reg_reads(h, (0x54,))[0x54]
    assert reg & SL.REG_HOLD and reg & 0xF == DARK and SL.single_seen(reg) == "off", hex(reg)
    tx0 = len(h.tx)
    h.run_ms(7000)                                   # still held; the main loop keeps noting
    assert h.led_log()[n1:] == held
    lines, _ = G.split_uart(bytes(h.tx[tx0:]))
    assert sum(1 for ln in lines if ln.startswith("$PGLNS,S,")) >= 6   # once a second of tick time
    n2 = len(h.led_log())
    h.run_ms(1500)                                   # 8 s after the command: the fault blink again
    back = led_seen(h.led_log()[n2:])
    assert len(back) >= 3 and back[0][2] == "on"
    assert 8000 <= back[0][0] - t_hold <= 8020, back[0][0] - t_hold
    assert not _reg_reads(h, (0x54,))[0x54] & SL.REG_HOLD
    # raw hold (op 2): written as it is, even a value without the override bit
    n3 = len(h.led_log())
    write54(SL.hold_command(cfg, cfg.op_raw, 0x0))
    h.run_ms(300)
    assert [v for _, _, v in h.led_log()[n3:]] == [0x0]
    # release: the blink at once
    n4 = len(h.led_log())
    write54(SL.hold_command(cfg, cfg.op_release))
    h.run_ms(300)
    assert {v for _, _, v in h.led_log()[n4:]} == {LIT, DARK}
    assert not h.errors


def test_binary_protocol_mid_stream(default_run):
    frames = default_run["frames"]
    by_type = {}
    for t, p in frames:
        by_type.setdefault(t, []).append(p)
    assert by_type[0x81][0].decode() == "GLONASS-L1 carrier fw v3.0 GNSS harness"
    regs = {}
    for p in by_type[0x83]:
        regs.setdefault(p[0], []).append(struct.unpack_from("<I", p, 1)[0])
    assert regs[0x00][0] == 0x474C0300
    assert regs[0x1D][0] & (1 << 3) and regs[0x1D][0] & (1 << 4)  # BF_GNSS | BF_HARNESS
    assert regs[0x40][0] == 2                                     # tracking at 5 s
    assert regs[0x42][0] >= 2                                     # fixes by 13 s
    assert abs(struct.unpack("<i", struct.pack("<I", regs[0x4C][0]))[0] / 1e7 - WTZR.lat_deg) < 1e-3
    assert regs[0x4F][0] & 0x7 == 0x7                             # correlator, VFE, scenario OK
    assert regs[0x4F][0] & (1 << 5)                               # sample clock measured 19.2 MHz
    assert regs[0x44][0] == 0                                     # health
    scn_status = by_type[0xA0]
    op, state, err, n_ch, sample, n_samples, next_rec, n_rec, min_lead, max_gap, late, sticky, ufl = struct.unpack(
        "<BBbBIIIIiIIII", scn_status[-1])
    assert state == 3 and err == 0 and n_ch == 6 and late == 0 and sticky == 0 and ufl == 0
    assert min_lead > 1_000_000        # records pushed > 50 ms ahead of their apply sample
    assert max_gap <= 2 * 19200        # the tick refills every millisecond
    assert n_samples == int(15.0 * FS) and 0 < next_rec <= n_rec
    rx = by_type[0xA1][-1]
    mode, trk, used, valid, fixes = struct.unpack_from("<BBBBI", rx, 0)
    assert (mode, trk, used, valid) == (2, 6, 6, 1) and fixes >= 2
    # frames and NMEA shared the UART without corrupting each other (checked in the NMEA test too)
    assert len(frames) == 1 + 3 + 1 + 1 + 5 + 1 + 1


def test_a_frame_split_across_a_long_main_loop_pass():
    """The gap rule (more than 10 ms between two bytes restarts the frame parser) goes by the bytes' arrival, not by
    the main loop's: a frame whose second half arrives while one long pass runs (an acquisition step, a fix) is
    answered; a frame with a real gap in it is not."""
    h = G.HostHarness(None)
    for _ in range(5):
        h.step()
    req = reg_read(0x00)
    start = len(h.tx)
    h.send(req[:4])
    h.L.gnss_poll()        # the pass that sees the first half ...
    h._after_firmware()
    h.send(req[4:])        # ... the rest arrives while that pass is still busy
    for _ in range(60):    # 60 ms before the next pass
        h._millisecond()
    h.step()
    h._pop_tx()
    _, frames = G.split_uart(bytes(h.tx[start:]))
    assert any(t == 0x83 and p[0] == 0x00 and struct.unpack_from("<I", p, 1)[0] == 0x474C0300 for t, p in frames), frames
    start = len(h.tx)
    h.send(req[:4])
    for _ in range(30):
        h.step()
    h.send(req[4:])
    for _ in range(5):
        h.step()
    _, frames = G.split_uart(bytes(h.tx[start:]))
    assert not any(t == 0x83 for t, p in frames), frames


def test_at_most_track_max_channels_on_nine_satellites(rinex):
    """GNSS_TRACK_MAX (6 in this build): nine satellites in the sky, six channels started, never more."""
    scn = make_scenario(rinex, duration=5.0, max_channels=9)
    assert len(scn.satellites) == 9
    h = G.HostHarness(sc.scenario_to_bytes(scn))  # fast CPU: the cold search ends within 1-2 s of stream
    h.run_until(4.0)
    most = 0
    for _ in range(200):
        h.step()
        most = max(most, len(h.chans))
    loaded = {c for c, _w, _s in h.load_log}
    assert most == 6 and len(loaded) == 6, (most, loaded)


def test_park_and_reboot_commands(default_run):
    """PARK acts in the receive interrupt itself, so no busy main loop can delay it, and says so on the UART."""
    h = default_run["h"]
    h.send(G.frame(0x02, struct.pack("<BI", 0x1E, 0x12345678)))  # wrong magic: ignored
    h.step()
    assert h.L.host_parks() == 0
    start = len(h.tx)
    h.send(G.frame(0x02, struct.pack("<BI", 0x1E, 0x5041524B)))
    h._pop_tx()  # no main-loop pass in between
    assert h.L.host_parks() == 1 and b"PARKED" in bytes(h.tx[start:])
    h.send(G.frame(0x02, struct.pack("<BI", 0x1F, 0x5245424F)))
    h.step()
    assert h.L.host_reboots() == 1


def _scramble_truth_fields(glsc: bytes) -> bytes:
    """Overwrite every byte the generator does not need (t0, date, slot, k, amplitude,
    first_symbol_index, C/N0, elevation, azimuth) with garbage."""
    b = bytearray(glsc)
    struct.pack_into("<dHBB", b, 32, 12345.678, 1999, 1, 2)
    n_ch = struct.unpack_from("<H", b, 16)[0]
    rng = np.random.default_rng(99)
    for c in range(n_ch):
        e = 64 + 32 * c
        b[e:e + 8] = rng.integers(0, 256, 8, dtype=np.uint8).tobytes()      # slot, k, amp, first_symbol
        b[e + 16:e + 32] = rng.integers(0, 256, 16, dtype=np.uint8).tobytes()  # cn0, el, az, reserved
    return bytes(b)


def _three_satellite_run(rinex, alt_hold_cm):
    """A 3-satellite scenario (an antenna that sees only one side of the sky), optionally with
    register 0x59 ALT_HOLD_CM written before the first fix."""
    scn = make_scenario(rinex, duration=14.0, max_channels=3)
    assert len(scn.satellites) == 3
    h = G.HostHarness(sc.scenario_to_bytes(scn))
    sent = {}

    def on_step(hh):
        if alt_hold_cm is not None and "alt" not in sent and hh.S / FS >= 2.0:
            sent["alt"] = 1
            hh.send(G.frame(0x02, struct.pack("<BI", 0x59, alt_hold_cm & 0xFFFFFFFF)) + reg_read(0x59))

    h.run_until(13.95, on_step=on_step)
    lines, frames = G.split_uart(bytes(h.tx))
    return scn, h, lines, frames


def test_three_satellites_height_aided_fix(rinex):
    """fix.c height aiding: 3 satellites + the held height (register 0x59) give a 2D fix (GSA mode 2,
    $PGLNS,Q aided flag) near the truth; a held height 100 m off moves it by tens of metres, not km;
    without a held height 3 satellites give no fix."""
    true_cm = int(round(WTZR.height_m * 100.0))
    scn, h, lines, frames = _three_satellite_run(rinex, true_cm)
    assert not h.errors, h.errors
    replies = [(p[0], struct.unpack_from("<I", p, 1)[0]) for t, p in frames if t == 0x83]
    assert (0x59, true_cm) in replies
    fixes = gga_fixes(lines)
    print(f"\n3 satellites, height held at the truth: {len(fixes)} fixes")
    err, _avg = evaluate(fixes)
    assert len(fixes) >= 3 and all(f["nsat"] == 3 for f in fixes)
    assert np.all(np.hypot(err[:, 0], err[:, 1]) < 30.0), err
    assert np.all(np.abs(err[:, 2]) < 1.0)  # the held height, exactly (3 satellites + 1 row)
    gsa = [ln for ln in lines if "GSA," in ln and ",2," in ln.split("*")[0][:12]]
    assert gsa, "no GSA with fix mode 2"
    q = [ln.split("*")[0].split(",") for ln in lines if ln.startswith("$PGLNS,Q,")]
    assert q and all(f[12] == "1" for f in q if f[3] == "0"), q[:3]  # status OK -> aided

    _scn, h2, lines2, _f = _three_satellite_run(rinex, true_cm + 10000)
    err2, _ = evaluate(gga_fixes(lines2))
    assert len(err2) >= 3 and np.all(np.hypot(err2[:, 0], err2[:, 1]) < 200.0), err2

    _scn, h3, lines3, _f = _three_satellite_run(rinex, None)
    assert not gga_fixes(lines3)


def test_no_truth_leakage(rinex):
    """The receiver's output depends only on what the generator produces."""
    scn = make_scenario(rinex, duration=1.8)
    glsc = sc.scenario_to_bytes(scn)
    outs = []
    for data in (glsc, _scramble_truth_fields(glsc)):
        h = G.HostHarness(data)
        h.run_until(1.7)
        outs.append(bytes(h.tx))
        assert not h.errors
    assert outs[0] == outs[1] and b"$PGLNS,C,0," in outs[0]
    # and statically: only the player reads the scenario region
    gnss = REPO / "firmware" / "gnss"
    for f in gnss.glob("*.c"):
        text = f.read_text()
        if f.name not in ("player.c", "hal_litex.c"):
            assert "hal_scenario_base" not in text, f.name
        if f.name in ("rx.c", "fix.c", "acqmgr.c", "corr.c"):
            assert "player" not in text, f.name


@pytest.mark.slow  # its own ~20 s host-firmware run (keeps the default tier near 5 min)
def test_scenario_stop_and_restart(rinex):
    scn = make_scenario(rinex, duration=2.6)
    h = G.HostHarness(sc.scenario_to_bytes(scn))
    h.run_until(1.3)
    lines, _ = G.split_uart(bytes(h.tx))
    assert [ln for ln in lines if ln.startswith("$PGLNS,S,")][-1].split(",")[3] == "T"
    h.send(G.frame(0x20, b"\x02"))                  # stop
    h.run_ms(1500)                                  # no samples flow; status once a second of tick time
    n_stopped = h.S
    lines, frames = G.split_uart(bytes(h.tx))
    assert h.S == n_stopped and frames[-1][0] == 0xA0 and frames[-1][1][1] == 5  # PL_STOPPED
    assert [ln for ln in lines if ln.startswith("$PGLNS,S,")][-1].split(",")[3] == "X"
    h.send(G.frame(0x20, b"\x01"))                  # restart from the beginning: cold start again
    h.step()
    assert h.S < 19200 * 3
    h.run_until(1.3)
    lines, frames = G.split_uart(bytes(h.tx))
    last = [ln for ln in lines if ln.startswith("$PGLNS,S,")][-1].split(",")
    assert last[3] == "T" and last[6] == "6", last
    assert frames[-1][0] == 0xA0 and frames[-1][1][1] == 3  # PL_RUNNING after the restart
    assert not h.errors


@pytest.mark.slow  # its own ~20 s host-firmware run (keeps the default tier near 5 min)
def test_per_record_interrupt_mode(rinex):
    """GNSS_CORR_COALESCE=0: one correlator interrupt per record instead of the tick service; the
    same channels acquire and track (the records and commits are identical in this run)."""
    scn = make_scenario(rinex, duration=1.8)
    h = G.HostHarness(sc.scenario_to_bytes(scn), defines={"GNSS_CORR_COALESCE": 0})
    h.run_until(1.7)
    assert not h.errors and h.stats["isr_corr"] > 0.9 * h.stats["records"] > 5000
    lines, _ = G.split_uart(bytes(h.tx))
    ch = [f for ln in [ln for ln in lines if ln.startswith("$PGLNS,C,")][-2:]
          for f in ln.split("*")[0].split(",")[3:] if f != "-"]
    assert sorted(int(f[:2]) for f in ch) == sorted(s.k for s in scn.satellites)
    assert all(f[2] == "T" for f in ch)


@pytest.mark.slow
def test_realistic_cpu_time_60s(rinex):
    """Target CPU time charged for every slow main-loop step, where it is spent: the acquisition
    takes the 4 s per k measured on hardware (a 56 s sweep of 14 channels x 33 bins) plus ~2.8 s of
    hand-off verification, so with t0 = 76165 the channels start ~6 s before the frame at 76230 and
    the fix follows its strings 1-4 (~73 s).  9 satellites, the 6 strongest tracked."""
    scn = make_scenario(rinex, t0=76165.0, duration=82.0, max_channels=9, seed=7)
    h = G.HostHarness(sc.scenario_to_bytes(scn), realistic_time=True)
    h.run_until(81.9)
    lines, _ = G.split_uart(bytes(h.tx))
    fixes = gga_fixes(lines)
    print(f"\nrealistic time: {h.stats}")
    err, avg = evaluate(fixes)
    assert not h.errors
    assert len(fixes) >= 3
    assert avg["h_err"] < 10.0 and abs(avg["v_err"]) < 15.0, avg
    # status LED at the target's acquisition speed: lamp test, ~58 s of even 1 Hz blink, then the tracking
    # flash and one 150 ms off-blink per fix (the first fix may find the LED dark already)
    col = led_seen(h.led_log())
    assert [(ms, c) for ms, _, c in col[:2]] == LAMP
    run = col[2:]
    acq = next(i for i, (ms, _, _) in enumerate(run) if ms % 500)  # the first edge off the blink's 500 ms grid
    assert acq >= 100, run[:acq + 1]
    if not _health_or(lines) & ~0x80:                              # (a health warning inverts the LED now and then)
        dark = [b[0] - a[0] for a, b in zip(run, run[1:]) if a[2] == "off"]
        assert len(fixes) - 1 <= dark.count(150) <= len(fixes), dark


# ------------------------------------------------------------------------------------------------
# the hand-off from acquisition to tracking, at the acquisition speed measured on hardware
# ------------------------------------------------------------------------------------------------
def _gate_scenario(duration_s: float):
    """a6_wtzr_gate of scripts/make_scenarios.py (same satellites, clock, seed), shortened."""
    from dataclasses import replace

    import make_scenarios as MS

    return MS.build(replace(MS.SCENARIOS["a6_wtzr_gate"], duration_s=duration_s))


def _last_channel_states(lines) -> dict[int, str]:
    """{correlator channel: '<k><state>...'} from the last $PGLNS,C sentences."""
    out: dict[int, str] = {}
    for ln in lines:
        if ln.startswith("$PGLNS,C,"):
            f = ln.split("*")[0].split(",")
            first = int(f[2])
            for i, v in enumerate(f[3:]):
                out[first + i] = v
    return out


def _run_hardware_speed(defines: dict | None, duration_s: float, scenario=None, blank: dict | None = None):
    import handoff_truth as HT

    scn, glsc = scenario if scenario is not None else _gate_scenario(duration_s)
    h = G.HostHarness(glsc, realistic_time=True, strict=False, defines=defines)
    h.blank = dict(blank or {})
    h.run_until(duration_s - 0.1)
    lines, _ = G.split_uart(bytes(h.tx))
    log = "\n".join(lines)
    tmp = Path(os.environ.get("TMP", ".")) / f"handoff_{os.getpid()}.log"
    tmp.write_text(log)
    truth = HT.Truth(None, scn=scn, glsc=glsc)
    res = HT.analyse(HT.parse_log(tmp), truth)
    tmp.unlink()
    print(f"\nhardware-speed run {defines}: {h.stats}")
    HT.report(res)
    return h, lines, res


@pytest.mark.slow
def test_handoff_at_hardware_acquisition_speed():
    """The a6_wtzr_gate scenario with the acquisition cost measured on hardware (4.0 s per k: a 56 s
    sweep) charged where it is spent (hal_cost_hint advances the stream mid-pass, the counter keeps
    its sub-millisecond carry): the channels start at a start_sample still ahead of the counter, the
    verification pass hands off fresh results, the LOAD words are within a fraction of a chip of the
    truth at the moment the channel really starts, and every satellite reaches TRACKING."""
    h, lines, res = _run_hardware_speed(None, 70.0)
    assert h.stats["load_in_past"] == 0, h.errors[:6]
    assert not h.errors, h.errors[:6]  # no late record / rejected VFE record either
    assert not _health_or(lines) & 0x800  # no GH_LATE_LOAD with the declared ~1 ms LOAD cost
    sweep = [a for a in res["acq"] if not a["det"] & 4]
    ver = [a for a in res["acq"] if a["det"] & 4 and not a["det"] & 16]
    assert sweep and sweep[-1]["k"] == 6 and sweep[-1]["ms"] >= 50000  # the sweep at that speed
    assert len(ver) == 6 and all(not a["det"] & 8 for a in ver), ver
    first = res["handoff"][:6]
    assert len(first) == 6
    for ho in first:
        assert ho["late_samples"] < 0, ho                        # start_sample ahead at the strobe
        assert ho["age_s"] < 4.0, ho                             # a fresh (verified) result
        assert abs(ho["code_err_at_actual_start_chips"]) < 0.5, ho
        assert abs(ho["doppler_err_hz"]) < 150, ho
    st = _last_channel_states(lines)
    tracked = {v[:2] for v in st.values() if len(v) > 2 and v[2] == "T"}
    assert tracked == {"-7", "+0", "+1", "+2", "+3", "+6"}, st


@pytest.mark.slow
def test_stale_handoff_start_fails():
    """The negative check: a stale hand-off (GNSS_HANDOFF_FRESH_START=0: the start sample from the
    counter read BEFORE the last ~120 ms acquisition step; no verification).  The time model must show
    what hardware showed with it -- every LOAD late by ~120 ms, the code off by tens of chips at the
    real start, and no channel in TRACKING."""
    h, lines, res = _run_hardware_speed({"GNSS_HANDOFF_FRESH_START": 0, "GNSS_ACQ_VERIFY_BINS": 0}, 62.0)
    assert h.stats["load_in_past"] == 6
    assert h.errors and all("LOAD with start_sample" in e for e in h.errors), h.errors[:6]
    first = res["handoff"][:6]
    assert all(100 < ho["late_ms"] < 160 for ho in first), first
    assert sum(abs(ho["code_err_at_actual_start_chips"]) > 2.0 for ho in first) >= 5, first
    st = _last_channel_states(lines)
    assert sum(1 for v in st.values() if len(v) > 2 and v[2] == "T") <= 1, st


def _health_or(lines) -> int:
    """OR of the $PGLNS,S health fields."""
    v = 0
    for ln in lines:
        if ln.startswith("$PGLNS,S,"):
            v |= int(ln.split("*")[0].split(",")[8], 16)
    return v


@pytest.mark.slow
def test_late_load_is_redone_and_reported():
    """The LOAD margin itself under test.  trk_channel_start is declared to cost 2.5 ms
    of target time between the counter read and the strobe (GNSS_LOAD_COST_US), more than the 2 ms
    margin: every first LOAD is late (the time model sees it), start_channel detects it with its
    post-strobe counter read, redoes the LOAD once with the 4 ms margin, counts it (health bit
    GH_LATE_LOAD 0x800 in $PGLNS,S), and the channels still start on time and track."""
    h, lines, res = _run_hardware_speed({"GNSS_LOAD_COST_US": 2500}, 66.0)
    assert h.stats["load_in_past"] == 6, h.errors[:8]
    assert all("LOAD with start_sample" in e for e in h.errors), h.errors[:8]
    assert _health_or(lines) & 0x800
    first = res["handoff"][:6]
    assert len(first) == 6 and all(ho["late_samples"] < 0 for ho in first), first  # the redone LOADs
    assert all(abs(ho["code_err_at_actual_start_chips"]) < 0.5 for ho in first), first
    st = _last_channel_states(lines)
    assert sum(1 for v in st.values() if len(v) > 2 and v[2] == "T") == 6, st


@pytest.mark.slow
def test_freed_channel_never_gets_a_stale_candidate(rinex):
    """8 satellites at the hardware's acquisition speed, 6 channels.  The 6 strongest
    are verified and handed off; the other 2 keep their sweep results (tens of seconds old).  At 68 s
    correlator channel 0 loses its signal (the harness correlates it time-reversed): it goes LOST,
    is restarted once from its loop state (it had reached TRACKING), is LOST again, and then must NOT
    be loaded with an unverified candidate older than GNSS_ACQ_MAX_AGE_MS (10 s): no LOAD hands off a
    result older than 10 s, channel 0 ends idle, and the other 5 keep tracking."""
    scn = make_scenario(rinex, t0=76165.0, duration=90.0, max_channels=8, seed=7)
    glsc = sc.scenario_to_bytes(scn)
    h, lines, res = _run_hardware_speed(None, 90.0, scenario=(scn, glsc), blank={0: 68.0})
    assert not h.errors, h.errors[:6]
    hos = res["handoff"]
    assert len({ho["k"] for ho in hos}) == 6, hos       # no 7th satellite was ever loaded
    assert all(ho["age_s"] < 10.0 for ho in hos), hos
    ch0 = [ho for ho in hos if ho["ch"] == 0]
    assert len(ch0) == 2 and ch0[1]["k"] == ch0[0]["k"], ch0  # hand-off + one loop-state restart
    st = _last_channel_states(lines)
    v0 = st.get(0, "-")
    assert v0 == "-" or (len(v0) > 2 and v0[2] in "IL"), st
    assert sum(1 for c, v in st.items() if c != 0 and len(v) > 2 and v[2] == "T") == 5, st


def test_max2769b_configuration_register():
    """Register 0x72 FE_WRITES (live build): reads the frames sent since FPGA configuration, 8 per sequence, and the
    magic sends the configuration again, any other value does not.  What sends it by itself (the clocks returning,
    stream faults, no navigation string): the catalogue's fe_* cases.  Harness build: 0, no such path."""
    h = G.HostHarness(None, live=True, strict=False)
    h.run_ms(50)
    assert _reg_reads(h, (0x72,))[0x72] == 8
    h.send(G.frame(0x02, struct.pack("<BI", 0x72, 0x12345678)))
    assert _reg_reads(h, (0x72,))[0x72] == 8
    h.send(G.frame(0x02, struct.pack("<BI", 0x72, 0x46455253)))  # FE_RESEND_MAGIC
    assert _reg_reads(h, (0x72,))[0x72] == 16 and h.L.host_spi_writes() == 16
    proto_h = (REPO / "firmware" / "gnss" / "proto.h").read_text()
    assert "#define FE_RESEND_MAGIC 0x46455253u" in proto_h and "#define PR_FE_WRITES 0x72" in proto_h
    harness = G.HostHarness(None)
    harness.run_ms(50)
    assert _reg_reads(harness, (0x72,))[0x72] == 0


def test_max2769b_chipen_cycle_registers():
    """Registers 0x77 FE_CYCLES / 0x78 FE_WDOG (live build): the magic 'CHIP' asks the CLKOUT watchdog for a CHIPEN
    cycle (16 frames: the cycle's sequence and the confirming one; on the carrier the CPU then reboots, the host
    model runs on), other values do nothing; without the watchdog the configuration is sent instead.  The no-signal
    rule's escalation (plain, CHIPEN, ...): the catalogue's fe_tones_chipen.  Harness build: 0."""
    h = G.HostHarness(None, live=True, strict=False)
    h.run_ms(50)
    r = _reg_reads(h, (0x77, 0x78))
    assert r[0x77] == 0 and r[0x78] == 0
    h.send(G.frame(0x02, struct.pack("<BI", 0x77, 0x46455253)))  # the 0x72 magic: not this register's
    assert _reg_reads(h, (0x77,))[0x77] == 0 and h.L.host_spi_writes() == 8
    h.send(G.frame(0x02, struct.pack("<BI", 0x77, 0x43484950)))  # FE_CYCLE_MAGIC
    assert _reg_reads(h, (0x77,))[0x77] & 0xFFFF == 1 and h.L.host_spi_cycles() == 1
    assert _reg_reads(h, (0x72,))[0x72] == 24
    h.L.host_set_spi_wdog(0)                                      # a SoC without the watchdog
    h.send(G.frame(0x02, struct.pack("<BI", 0x77, 0x43484950)))
    assert h.L.host_spi_cycles() == 1 and _reg_reads(h, (0x72,))[0x72] == 32
    assert _reg_reads(h, (0x77,))[0x77] & 0xFFFF == 0
    proto_h = (REPO / "firmware" / "gnss" / "proto.h").read_text()
    assert "#define FE_CYCLE_MAGIC 0x43484950u" in proto_h and "#define PR_FE_CYCLES 0x77" in proto_h
    assert "#define PR_FE_WDOG 0x78" in proto_h
    cfg = (REPO / "firmware" / "gnss" / "gnss_cfg.h").read_text()
    assert "#define GNSS_FE_CHIPEN_EVERY 2u\n" in cfg.replace("\r\n", "\n")
    harness = G.HostHarness(None)
    harness.run_ms(50)
    assert _reg_reads(harness, (0x77, 0x78)) == {0x77: 0, 0x78: 0}
