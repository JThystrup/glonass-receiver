"""The carrier's one status LED: firmware/gnss/led_status.c compiled for the host and driven via ctypes, and
glonass/status_led.py's decoder and polarity check.

The blink codes (led_status.h): lamp test on 1.5 s / off 0.5 s, booting on, searching an even 1 Hz blink,
tracking a 100 ms flash per second, fix on with a 150 ms off-blink per new fix, stopped 2 s / 2 s, fault 4 Hz, a
stalled main loop dark, a latched health warning inverts the LED for 100 ms every 4 s.  The gateware drives the
pad with the board's polarity, so a set bit lights the LED.

Also checked: the mode -> state mapping, that the interrupt-side updater writes the CSR only on a change, that
what the tick shows (the blink descriptor the main loop publishes) always equals the pure led_pattern() of the
state the main loop noted, the tick's main-loop watchdog (dark after LED_STALL_MS without a note), the led-test
hold (register 0x54 write: magic, ops, expiry, release) and the 32-bit tick's wraps.  The whole receiver with the
LED is tests/test_fw_gnss_host.py::test_status_led_sequence.
"""

from __future__ import annotations

import ctypes
import os
import subprocess
from pathlib import Path

import pytest

from glonass import boards
from glonass import status_led as SL

REPO = Path(__file__).resolve().parents[1]
SRC = REPO / "firmware" / "gnss" / "led_status.c"
OVR, ON = 0x1, 0x2  # ledctl_control bit 0 override, bit 1 the LED (led_status.h LED_BIT_OVERRIDE, LED_ON)
LIT, DARK = OVR | ON, OVR
LS_BOOT, LS_ACQ, LS_TRACK, LS_FIX, LS_STOPPED, LS_FAULT = range(6)
NONE = 0xFFFFFFFF
CFG = SL.default_config()
MAGIC, OP_REL, OP_SET, OP_RAW = CFG.hold_magic, CFG.op_release, CFG.op_set, CFG.op_raw

STUB = r"""
#include <stdint.h>
__declspec(dllexport) uint32_t led_writes[4096];
__declspec(dllexport) uint32_t led_nwrites;
__declspec(dllexport) uint32_t irq_saves;
void hal_leds(uint32_t v) { if (led_nwrites < 4096) led_writes[led_nwrites] = v; led_nwrites++; }
uint32_t hal_leds_read(void) { return led_nwrites ? led_writes[(led_nwrites - 1) % 4096] & 0x3u : 0u; }
uint32_t hal_irq_save(void) { irq_saves++; return 1; }
void hal_irq_restore(uint32_t s) { (void)s; }
"""


@pytest.fixture(scope="module")
def led(mingw_gcc, tmp_path_factory):
    d = tmp_path_factory.mktemp("led")
    (d / "stub.c").write_text(STUB)
    dll = d / "led.dll"
    subprocess.run(
        [str(mingw_gcc), "-std=c99", "-O2", "-Wall", "-Wextra", "-Werror", "-shared", "-static-libgcc",
         "-o", str(dll), str(SRC), str(d / "stub.c"), f"-I{SRC.parent}", "-Wl,--export-all-symbols"],
        check=True, capture_output=True, text=True)
    os.add_dll_directory(str(Path(mingw_gcc).parent))
    lib = ctypes.CDLL(str(dll))
    lib.led_state_from.restype = ctypes.c_int
    lib.led_state_from.argtypes = [ctypes.c_uint8] * 4
    lib.led_pattern.restype = ctypes.c_uint32
    lib.led_pattern.argtypes = [ctypes.c_int] + [ctypes.c_uint32] * 4
    lib.led_status_note.argtypes = [ctypes.c_int, ctypes.c_uint32, ctypes.c_uint32, ctypes.c_uint32]
    lib.led_status_isr.argtypes = [ctypes.c_uint32]
    lib.led_status_boot.argtypes = [ctypes.c_uint32]
    lib.led_status_hold.restype = ctypes.c_int
    lib.led_status_hold.argtypes = [ctypes.c_uint32, ctypes.c_uint32]
    lib.led_status_reg.restype = ctypes.c_uint32
    return lib


def pat(lib, s, ms, boot=0, edge=NONE, health=0):
    return lib.led_pattern(s, ms, boot, edge, health)


def lit_ms(lib, s, t0, t1, step=10, **kw):
    """Milliseconds the LED is lit in [t0, t1) (sampled every ``step`` ms)."""
    return sum(step for t in range(t0, t1, step) if pat(lib, s, t, **kw) == LIT)


class Writes:
    """The stub's record of hal_leds() values."""

    def __init__(self, lib):
        self.n = ctypes.c_uint32.in_dll(lib, "led_nwrites")
        self.arr = (ctypes.c_uint32 * 4096).in_dll(lib, "led_writes")

    def reset(self):
        self.n.value = 0

    def raw(self, start=0):
        return [self.arr[i] for i in range(start, min(self.n.value, 4096))]

    def last(self):
        return self.arr[min(self.n.value, 4096) - 1]


def run(led, t0, t1, state=LS_TRACK, note=True):
    """Main loop and tick from t0 to t1, a note and a tick every 10 ms (gnss.c)."""
    for ms in range(t0, t1, 10):
        if note:
            led.led_status_note(state, 0, 0, ms)
        led.led_status_isr(ms)


# -------------------------------------------------------------------------------------- blink codes
def test_mode_mapping(led):
    # gnss.h: GM_BOOT 0, GM_ACQ 1, GM_TRACK 2, GM_STOPPED 3, GM_FAULT 4; (mode, fix valid, a channel
    # in TRACKING, scenario done)
    assert led.led_state_from(0, 0, 0, 0) == LS_BOOT
    assert led.led_state_from(1, 0, 0, 0) == LS_ACQ
    assert led.led_state_from(2, 0, 1, 0) == LS_TRACK
    assert led.led_state_from(2, 1, 1, 0) == LS_FIX
    assert led.led_state_from(3, 0, 0, 0) == LS_STOPPED
    assert led.led_state_from(4, 0, 0, 0) == LS_FAULT
    assert led.led_state_from(2, 1, 1, 1) == LS_STOPPED  # scenario finished beats a stale fix
    assert led.led_state_from(1, 0, 0, 1) == LS_STOPPED
    # tracking mode with no channel in TRACKING (pull-in after the hand-off, or all lost until the
    # 15 s restart): still searching, never "tracking"
    assert led.led_state_from(2, 0, 0, 0) == LS_ACQ
    assert led.led_state_from(2, 0, 0, 1) == LS_STOPPED


def test_only_the_led_bit_and_the_override_are_ever_set(led):
    for s in range(6):
        for t in range(2000, 12000, 7):
            assert pat(led, s, t, health=0x1) in (LIT, DARK), (s, t)


def test_lamp_test_on_one_and_a_half_seconds_then_off(led):
    b = 100_000
    assert [pat(led, LS_ACQ, b + t, boot=b) for t in (0, 499, 500, 1499)] == [LIT] * 4
    assert [pat(led, LS_ACQ, b + t, boot=b) for t in (1500, 1999)] == [DARK] * 2
    assert pat(led, LS_BOOT, b + 2500, boot=b) == LIT  # booting after the lamp test: on


def test_state_codes(led):
    t0 = 10_000
    assert lit_ms(led, LS_ACQ, t0, t0 + 1000) == 500  # even 1 Hz
    assert [pat(led, LS_ACQ, t0 + d) for d in (0, 499, 500, 999)] == [LIT, LIT, DARK, DARK]
    assert lit_ms(led, LS_TRACK, t0, t0 + 1000) == 100  # a 100 ms flash per second
    assert lit_ms(led, LS_STOPPED, t0, t0 + 4000) == 2000 and pat(led, LS_STOPPED, 12_000) == LIT
    assert lit_ms(led, LS_FAULT, t0, t0 + 1000, step=5) == 500 and pat(led, LS_FAULT, t0 + 125) == DARK  # 4 Hz
    # fix: on, dark for 150 ms after each new fix
    edge = 20_000
    assert pat(led, LS_FIX, edge + 10, edge=edge) == DARK and pat(led, LS_FIX, edge + 149, edge=edge) == DARK
    assert pat(led, LS_FIX, edge + 150, edge=edge) == LIT and pat(led, LS_FIX, edge + 900, edge=edge) == LIT
    assert pat(led, LS_FIX, edge, edge=NONE) == LIT  # no fix edge yet: steadily on


def test_the_codes_are_distinct(led):
    """Each state must look different from every other over 4 s (there is one LED to read)."""
    def trace(s, **kw):
        return tuple(pat(led, s, t, **kw) for t in range(10_000, 14_000, 25))

    traces = {s: trace(s) for s in (LS_BOOT, LS_ACQ, LS_TRACK, LS_STOPPED, LS_FAULT)}
    traces[LS_FIX] = tuple(pat(led, LS_FIX, t, edge=10_000 + 1000 * ((t - 10_000) // 1000)) for t in range(10_000, 14_000, 25))
    assert len(set(traces.values())) == len(traces)
    assert set(traces[LS_BOOT]) == {LIT}  # the stall (dark) is not one of these, checked below


def test_health_warning_inverts_the_led(led):
    t = 40_000  # t % 4000 == 0: inside the 100 ms window
    for s in (LS_ACQ, LS_TRACK, LS_FIX, LS_STOPPED):
        base = pat(led, s, t + 200, edge=NONE)  # outside the window (period phases chosen: all 0 at t)
        assert pat(led, s, t, edge=NONE, health=0x1) == (pat(led, s, t, edge=NONE) ^ ON), s
        assert pat(led, s, t + 200, edge=NONE, health=0x1) == base, s
    # no overlay while booting or in a fault; a host-side UART drop (bit 7) never raises it
    assert pat(led, LS_FAULT, t, health=0x1) == pat(led, LS_FAULT, t)
    assert pat(led, LS_BOOT, t, health=0x1) == LIT
    assert pat(led, LS_TRACK, t, health=0x80) == pat(led, LS_TRACK, t)


# -------------------------------------------------------------------------------- the tick's writes
def test_isr_writes_only_on_change(led):
    w = Writes(led)
    w.reset()
    boot = 1_000_000
    led.led_status_boot(boot)
    # boot + lamp test, then acquisition for 3 s, then tracking, then a fix with 3 new fixes
    for ms in range(boot, boot + 2000):
        led.led_status_isr(ms)
    assert w.raw() == [LIT, DARK]
    led.led_status_note(LS_ACQ, 0, 0, boot + 2000)
    n0 = w.n.value
    for ms in range(boot + 2000, boot + 5000):
        led.led_status_isr(ms)
    assert w.raw(n0) == [LIT, DARK] * 3  # 3 s of 1 Hz blink: one write per change
    led.led_status_note(LS_TRACK, 0, 0, boot + 5000)
    n1 = w.n.value
    for ms in range(boot + 5000, boot + 7000):
        led.led_status_isr(ms)
    assert w.raw(n1) == [LIT, DARK] * 2  # a flash a second
    n2 = w.n.value
    t = boot + 7000
    for fixes in (1, 2, 3):
        led.led_status_note(LS_FIX, fixes, 0, t)
        for ms in range(t, t + 1000):
            led.led_status_isr(ms)
        t += 1000
    assert w.raw(n2) == [LIT, DARK, LIT, DARK, LIT]  # dark already at the first fix; one short blink per new fix
    led.led_status_note(LS_FAULT, 3, 0, t)
    n3 = w.n.value
    for ms in range(t, t + 1000):
        led.led_status_isr(ms)
    assert w.raw(n3) == [DARK, LIT] * 3 + [DARK]  # 4 Hz (lit already at t)


def test_tick_matches_led_pattern_through_state_changes(led):
    """Main loop noting every ms, tick every 10 ms (as gnss.c): after each tick the last value written
    equals led_pattern() of the noted state -- state, health and new-fix changes all reach the tick's
    descriptor."""
    w = Writes(led)
    saves = ctypes.c_uint32.in_dll(led, "irq_saves")
    w.reset()
    boot = 2_000_000
    led.led_status_boot(boot)
    # (from ms after boot, state, fixes, health)
    script = [(0, LS_BOOT, 0, 0), (40, LS_ACQ, 0, 0), (3_000, LS_ACQ, 0, 1), (5_300, LS_TRACK, 0, 1),
              (6_000, LS_TRACK, 0, 0), (9_010, LS_FIX, 1, 0), (10_010, LS_FIX, 2, 0), (10_500, LS_TRACK, 2, 0),
              (11_010, LS_FIX, 3, 1 << 7), (12_010, LS_FIX, 4, 1 << 9), (17_000, LS_STOPPED, 4, 1 << 9),
              (19_000, LS_FAULT, 4, 1 << 9), (21_000, LS_ACQ, 0, 0)]
    edge, last_fixes, i, state, fixes, health = NONE, 0, 0, LS_BOOT, 0, 0
    n0 = saves.value
    for dt in range(0, 23_000):
        ms = boot + dt
        while i < len(script) and script[i][0] <= dt:
            _, state, fixes, health = script[i]
            i += 1
        if fixes != last_fixes:
            last_fixes, edge = fixes, ms
        led.led_status_note(state, fixes, health, ms)
        if ms % 10 == 0:
            led.led_status_isr(ms)
            want = led.led_pattern(state, ms, boot, edge, health)
            assert w.n.value and w.last() == want, (dt, state, hex(want))
    assert w.n.value < 4096
    assert all(v in (LIT, DARK) for v in w.raw())
    # the descriptor is rebuilt (interrupts masked) only when something changed, not every pass
    assert 0 < saves.value - n0 <= 2 * len(script)


def test_tick_goes_dark_on_a_stall(led):
    """The tick keeps running when the main loop hangs or loops in the trap handler; without a watchdog the
    LED would go on with its last pattern.  After LED_STALL_MS (5 s) without led_status_note it goes dark
    (solid on would read as a fix), and the next note brings the real state back."""
    w = Writes(led)
    w.reset()
    led.led_status_boot(0)
    for ms in range(0, 2000, 10):
        led.led_status_isr(ms)
    assert w.raw() == [LIT, DARK]  # lamp test
    led.led_status_note(LS_ACQ, 0, 0, 2000)
    w.reset()
    for ms in range(2000, 7010, 10):  # 5.000 s without a note: not stalled yet
        led.led_status_isr(ms)
    assert w.raw() == [LIT, DARK] * 5 + [LIT]
    for ms in range(7010, 12000, 10):  # > 5 s: dark, written once
        led.led_status_isr(ms)
    assert w.raw()[-1] == DARK and w.n.value == 12
    led.led_status_note(LS_FIX, 0, 0, 12_000)  # the main loop runs again
    run(led, 12_000, 12_100, LS_FIX)
    assert w.last() == LIT and w.n.value == 13


# ------------------------------------------------------------------------ led-test hold (register 0x54 write)
def test_hold_magic_ops_and_release(led):
    """Op 1 sets the LED (bit 1) with the override on, op 2 writes a raw value as it is, op 0 releases at once;
    values without the magic, with bits 7..4 set or an unknown op are ignored."""
    w = Writes(led)
    w.reset()
    boot = 4_000_000
    led.led_status_boot(boot)
    t = boot + 2200  # past the 2 s lamp test and the first tracking flash (dark until boot + 3000)
    run(led, boot, t)
    assert led.led_status_reg() == DARK | SL.REG_GW_FIXED | SL.REG_SINGLE
    for bad in (ON, 0x1234_0102, MAGIC | 0x10, MAGIC | (3 << 8) | ON, MAGIC | (OP_SET << 8) | 0x80,
                (MAGIC ^ 0x0100_0000) | (OP_SET << 8) | ON):
        assert led.led_status_hold(bad, t) == -1, hex(bad)
    n0 = w.n.value
    run(led, t, t + 100)
    assert w.n.value == n0  # nothing changed
    assert led.led_status_hold(MAGIC | (OP_SET << 8) | ON, t + 100) == 0
    run(led, t + 100, t + 1500)  # over the next flash (boot + 3000 .. 3100) and beyond
    assert w.raw(n0) == [LIT]
    reg = led.led_status_reg()
    assert reg == LIT | SL.REG_HOLD | SL.REG_GW_FIXED | SL.REG_SINGLE
    assert SL.single_seen(reg) == "on" and "hold active" in SL.single_describe(reg)
    # op 1 takes bit 1 only: every other bit of the value is ignored, the override stays set
    assert led.led_status_hold(MAGIC | (OP_SET << 8) | 0xD, t + 1500) == 0
    run(led, t + 1500, t + 1600)
    assert w.last() == DARK
    # op 2: the raw value itself, even one without the override bit (the gateware's heartbeat)
    assert led.led_status_hold(MAGIC | (OP_RAW << 8) | 0x3, t + 1600) == 0
    run(led, t + 1600, t + 1700)
    assert w.last() == 0x3
    assert led.led_status_hold(MAGIC | (OP_RAW << 8) | 0x0, t + 1700) == 0
    run(led, t + 1700, t + 1800)
    assert w.last() == 0x0 and SL.single_seen(led.led_status_reg()) == "gateware default"
    # release: the status pattern at once
    assert led.led_status_hold(MAGIC | (OP_REL << 8), t + 1800) == 0
    run(led, t + 1800, t + 1810)
    assert w.last() == led.led_pattern(LS_TRACK, t + 1800, boot, NONE, 0) == LIT  # inside a flash
    assert not led.led_status_reg() & SL.REG_HOLD
    # the host's command builder produces exactly these values
    assert SL.hold_command(CFG, OP_SET, ON) == MAGIC | (OP_SET << 8) | ON


def test_hold_expires_after_8_s_and_each_command_restarts_it(led):
    w = Writes(led)
    w.reset()
    boot = 5_000_000
    led.led_status_boot(boot)
    t = boot + 2100  # past the 2 s lamp test
    run(led, boot, t, LS_ACQ)
    led.led_status_hold(MAGIC | (OP_SET << 8) | ON, t)
    n0 = w.n.value
    run(led, t, t + 7990, LS_ACQ)  # the search blink hidden for the whole hold
    assert w.raw(n0) == [] and w.last() == LIT  # (lit already: nothing to write)
    led.led_status_hold(MAGIC | (OP_SET << 8) | ON, t + 7990)  # renewed at 7.99 s
    run(led, t + 7990, t + 15_980, LS_ACQ)
    assert w.raw(n0) == []
    assert led.led_status_reg() & SL.REG_HOLD
    run(led, t + 15_980, t + 18_000, LS_ACQ)  # 8 s after the renewal: the search blink again
    after = w.raw(n0)
    assert after and after == ([DARK, LIT] * len(after))[:len(after)], after
    assert not led.led_status_reg() & SL.REG_HOLD


def test_hold_expiry_is_wrap_safe(led):
    """A hold commanded 3 s before the 32-bit tick wraps still ends 8 s later (5 s after the wrap), and once
    ended it cannot come back when the tick passes the same values again."""
    w = Writes(led)
    w.reset()
    boot = 0xFFFF_0000
    led.led_status_boot(boot)
    t = 0xFFFF_F448  # 3000 ms before the wrap, on the 10 ms grid
    run(led, boot, t, LS_FIX)
    assert w.last() == LIT  # the fix state without a fix edge: steadily on
    led.led_status_hold(MAGIC | (OP_SET << 8), t)  # held dark
    n0 = w.n.value
    ms = t
    for _ in range(1200):  # 12 s across the wrap
        led.led_status_note(LS_FIX, 0, 0, ms)
        led.led_status_isr(ms)
        ms = (ms + 10) & 0xFFFF_FFFF
    assert w.raw(n0) == [DARK, LIT]  # held across the wrap, then released once
    assert not led.led_status_reg() & SL.REG_HOLD
    led.led_status_note(LS_FIX, 0, 0, t)  # the tick back at the command's value: no revival
    led.led_status_isr(t)
    assert not led.led_status_reg() & SL.REG_HOLD and w.raw(n0) == [DARK, LIT]


def test_hold_expiry_tick(led):
    """The hold ends at the first note >= LED_HOLD_MS after the command (main-loop resolution)."""
    boot = 6_000_000
    led.led_status_boot(boot)
    t = boot + 2000
    led.led_status_hold(MAGIC | (OP_SET << 8) | ON, t)
    led.led_status_note(LS_TRACK, 0, 0, t + CFG.hold_ms - 1)
    assert led.led_status_reg() & SL.REG_HOLD
    led.led_status_note(LS_TRACK, 0, 0, t + CFG.hold_ms)
    assert not led.led_status_reg() & SL.REG_HOLD


def test_hold_does_not_trip_the_watchdog_but_a_real_stall_still_shows(led):
    """The main loop keeps noting while a hold shows: 20 s of holds renewed every 4 s never turn the LED dark.
    If the main loop really stops, the watchdog's dark replaces the held LED after 5 s."""
    w = Writes(led)
    w.reset()
    boot = 7_000_000
    led.led_status_boot(boot)
    t = boot + 2200  # past the 2 s lamp test and the first tracking flash
    run(led, boot, t)
    n0 = w.n.value
    for k in range(5):
        led.led_status_hold(MAGIC | (OP_SET << 8) | ON, t + 4000 * k)
        run(led, t + 4000 * k, t + 4000 * (k + 1))
    assert w.raw(n0) == [LIT]
    t2 = t + 20_000
    led.led_status_hold(MAGIC | (OP_SET << 8) | ON, t2)
    led.led_status_note(LS_TRACK, 0, 0, t2)
    run(led, t2, t2 + 7000, note=False)  # main loop gone
    assert w.raw(n0) == [LIT, DARK]


def test_boot_clears_the_hold_and_the_lamp_test_wins(led):
    w = Writes(led)
    boot = 8_000_000
    led.led_status_boot(boot)
    led.led_status_hold(MAGIC | (OP_SET << 8), boot + 100)  # held dark
    w.reset()
    run(led, boot + 100, boot + 2000, LS_FIX)
    assert w.raw() == [LIT, DARK]  # the lamp test hides the hold ...
    assert led.led_status_reg() & SL.REG_HOLD
    run(led, boot + 2000, boot + 2100, LS_FIX)
    assert w.raw() == [LIT, DARK]  # ... which shows once it is over (dark: the fix state would be on)
    led.led_status_boot(boot + 3000)  # a restart of the firmware ends it
    assert not led.led_status_reg() & SL.REG_HOLD


# ------------------------------------------------------------------------------- wraps of the 32-bit tick
def test_lamp_test_does_not_replay_when_the_tick_wraps(led):
    """49.7 days after boot the 32-bit tick passes the boot value again.  The main loop pins the end of the lamp
    test on every note, so the tick does not replay it (a lamp test in the middle of a run means a restart)."""
    w = Writes(led)
    boot = 9_000_000
    led.led_status_boot(boot)
    run(led, boot, boot + 2100, LS_FIX)
    n0 = w.n.value
    assert w.last() == LIT  # steadily on: the lamp test's dark half second would show
    ms = boot + 2100
    for _ in range(64):  # once round the clock, a note every 2^26 ms
        ms = (ms + (1 << 26)) & 0xFFFF_FFFF
        led.led_status_note(LS_FIX, 0, 0, ms)
        led.led_status_isr(ms)
    assert ms == boot + 2100
    start = (boot - 100) & 0xFFFF_FFFF
    for k in range(260):  # the tick through boot .. boot + 2.5 s again
        t = (start + 10 * k) & 0xFFFF_FFFF
        led.led_status_note(LS_FIX, 0, 0, t)
        led.led_status_isr(t)
    assert w.n.value == n0, w.raw(n0)  # nothing written


def test_an_old_fix_edge_does_not_blink_again(led):
    """The fix blink is a one-shot of period 2^31 ms.  In the fix state with no new fix for 24.8 days the tick
    would blink off once more; the main loop forgets an edge 2^30 ms old instead."""
    w = Writes(led)
    boot = 10_000_000
    led.led_status_boot(boot)
    run(led, boot, boot + 2100, LS_TRACK)
    edge = boot + 3000
    led.led_status_note(LS_FIX, 777, 0, edge)  # a new fix: 150 ms dark, then on
    for ms in range(edge, edge + 300, 10):
        led.led_status_note(LS_FIX, 777, 0, ms)
        led.led_status_isr(ms)
    n0 = w.n.value
    assert w.last() == LIT
    for ms in range(edge + (1 << 31) - 100, edge + (1 << 31) + 300, 10):
        led.led_status_note(LS_FIX, 777, 0, ms & 0xFFFF_FFFF)
        led.led_status_isr(ms & 0xFFFF_FFFF)
    assert w.n.value == n0, w.raw(n0)  # no second off-blink
    led.led_status_note(LS_FIX, 778, 0, edge + (1 << 31) + 400)  # the next real fix still blinks
    led.led_status_isr(edge + (1 << 31) + 400)
    assert w.raw(n0) == [DARK]


# ------------------------------------------------------------------------------ the SoC side, the decoder
def test_a_soc_without_the_one_straight_led_is_refused(mingw_gcc, tmp_path):
    """led_status.h stops the build when the SoC's soc.h does not describe one LED driven with the board's
    polarity."""
    (tmp_path / "hal_stub.h").write_text("#define GNSS_HAL_H\n#include <stdint.h>\nvoid hal_leds(uint32_t v);\n"
                                         "uint32_t hal_leds_read(void);\nuint32_t hal_irq_save(void);\n"
                                         "void hal_irq_restore(uint32_t s);\n")

    def build(*defines):
        return subprocess.run([str(mingw_gcc), "-std=c99", "-c", "-DGNSS_HAL_LITEX_INLINE", *(f"-D{x}" for x in defines),
                               "-include", str(tmp_path / "hal_stub.h"), f"-I{SRC.parent}", str(SRC),
                               "-o", str(tmp_path / "x.o")], capture_output=True, text=True)

    # exactly what soc.py writes into soc.h (gateware/litex/soc.py, cores/glonass.py)
    assert build("GLONASS_LED_SINGLE=1", "GLONASS_LED_ACTIVE_HIGH_FIXED=1").returncode == 0
    for defines in ((), ("GLONASS_LED_SINGLE=1",), ("GLONASS_LED_ACTIVE_HIGH_FIXED=1",)):
        r = build(*defines)
        assert r.returncode != 0 and "does not describe one LED" in r.stderr, defines


def test_decoder():
    assert [SL.single_seen(v) for v in (0x0, 0x1, 0x3)] == ["gateware default", "off", "on"]
    assert SL.single_seen(0x3 | SL.REG_HOLD | SL.REG_GW_FIXED | SL.REG_SINGLE) == "on"
    assert "heartbeat" in SL.single_describe(SL.REG_SINGLE) and "1.43 Hz" in SL.single_describe(0)
    assert SL.single_describe(0x3).startswith("on") and "hold" not in SL.single_describe(0x3)


def test_polarity_check_finds_the_polarity():
    sched = dict(SL.single_schedule())
    assert sched == {"off": DARK, "on": LIT}
    assert SL.single_infer([(DARK, "off"), (LIT, "on")]) == [False]  # the profile (netlist) is right
    assert SL.single_infer([(DARK, "on"), (LIT, "off")]) == [True]  # it is not: the LED is active-low
    assert SL.single_infer([(DARK, "on"), (LIT, "on")]) == []  # stuck on: wiring, not polarity
    assert SL.single_diagnosis(False)["changes"] == []
    assert "active_high" in SL.single_diagnosis(True)["changes"][0]
    assert SL.single_parse_answer(" On ") == "on" and SL.single_parse_answer("dark") == "off"
    assert SL.single_parse_answer("maybe") is None


def test_profile_gateware_and_firmware_agree_on_the_led():
    led = boards.CARRIER.leds[0]
    assert (led.csr_bit, led.colour) == (1, "green") and ON == 1 << led.csr_bit == 1 << SL.SINGLE_BIT
    core = (REPO / "gateware" / "litex" / "cores" / "glonass.py").read_text(encoding="utf-8")
    assert 'CSRField("override", size=1), CSRField("led", size=1)' in core  # bit 0 override, bit 1 the LED
    hdr = (REPO / "firmware" / "gnss" / "led_status.h").read_text(encoding="utf-8")
    assert "#define LED_BIT_OVERRIDE (1u << 0)" in hdr and "#define LED_ON (1u << 1)" in hdr
    for name, bit in (("HOLD", SL.REG_HOLD), ("GW_FIXED", SL.REG_GW_FIXED), ("SINGLE", SL.REG_SINGLE)):
        assert f"#define LED_REG_{name} (1u << {bit.bit_length() - 1})" in hdr
