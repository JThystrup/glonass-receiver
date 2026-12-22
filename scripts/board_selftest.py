"""Read-only self-test of a running receiver (the live build): one verdict per hardware block.

    python scripts/board_selftest.py --port COMx                            (on a PC)
    python3 scripts/board_selftest.py --port /dev/ttyACM0 --pause-monitor   (on a Raspberry Pi, logger running)

Everything comes from registers the live firmware already serves (firmware/gnss/proto.h), so the receiver
keeps running; nothing is written.  The blocks and what proves each:

  host link / CPU    the ID string answers and UPTIME advances (main loop alive)
  MAX2769B config    BOOT_FLAGS GB_MAX2769_OK and CONF1..FDIV (0x08-0x0C) == glonass/max2769b.py design words
  CLKOUT input       GB_CLKOUT_OK and SAMPLE_RATE_HZ within --ppm of 19.2 MHz (the sample counter vs the sys
                     clock; sys itself is derived from CLKOUT, so this only proves that the counter runs)
  sample clock check GB_SAMPLE_CLOCK_CHECKED and GB_SAMPLE_CLOCK_OK
  clk96 / correlator GB_CORR_OK, no bridge timeouts / CDC drops / live-ADC drops since the stream started
                     (STREAM_* 0x55-0x57 sum == STREAM_FAULTS_BASE 0x58) and HEALTH GH_SOC_STREAM clear
  receiver health    HEALTH bits decoded (any set bit is a WARN: latched since boot or the last clear)
  firmware margins   stack peak vs size, ISR max vs the 1 ms tick, CPU load
  receiver state     mode, tracked channels, fixes (information only)
  time / PPS         the clock filter and the PPS output (PPS_STATE 0x5F ff.): PASS with the pin driven, WARN
                     after a stream fault (no time until a stream restart) or LATE arms, else information (no
                     PPS core in the SoC, or no valid time yet -- normal right after boot)
  held position      the antenna position the receiver holds for time-only solutions (POS_* 0x64-0x68) and the
                     time source of the last epoch (TIME_SRC 0x6A): information, WARN when a register position
                     was refused because the fixes disagreed with it

--pause-monitor: on the Pi, scripts/pi_monitor.py holds the port; this touches ~/glonassl1/PAUSE, waits for
it to let go, and removes PAUSE again at the end.  Exit status 1 if any block FAILs.
"""
from __future__ import annotations

import argparse
import os
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, os.path.expanduser("~/glonassl1"))
from glonass import host_proto as HP  # noqa: E402

# firmware/gnss/gnss.h (tests/test_board_selftest.py keeps these in step with it)
GB = {"CORR_OK": 0, "VFE_OK": 1, "SCENARIO_OK": 2, "MAX2769_OK": 3, "CLKOUT_OK": 4, "SAMPLE_CLOCK_OK": 5,
      "SAMPLE_CLOCK_CHECKED": 6}
GH = {"DUMP_OVERRUN": 0, "SAMPLE_DROP": 1, "SEQ_GAP": 2, "VFE_LATE": 3, "VFE_SYM_OVF": 4, "VFE_UNDERFLOW": 5,
      "STRQ_DROP": 6, "UART_DROP": 7, "COMMIT_SKIP": 8, "REC_LEAD": 9, "SOC_STREAM": 10, "LATE_LOAD": 11}
MODES = {0: "boot", 1: "acquisition", 2: "tracking", 3: "stopped", 4: "FAULT"}
REG = {"ID": 0x00, "UPTIME_S": 0x07, "CONF1": 0x08, "UART_BAUD": 0x1B, "BUILD_ID": 0x1C, "BUILD_FLAGS": 0x1D,
       "MODE": 0x40, "TRACKED": 0x41, "FIXES": 0x42, "CPU_PERMILLE": 0x43, "HEALTH": 0x44, "ISR_MAX_US": 0x4A,
       "BOOT_FLAGS": 0x4F, "SAMPLE_RATE_HZ": 0x51, "STACK_PEAK": 0x52, "STACK_SIZE": 0x53,
       "STREAM_TIMEOUTS": 0x55, "STREAM_CDC_DROPS": 0x56, "STREAM_LIVE_DROPS": 0x57, "STREAM_FAULTS_BASE": 0x58,
       "ALT_HOLD_CM": 0x59, "FIXES_2D": 0x5A, "CODE_LOSSES": 0x5B, "PPS_CFG": 0x5C, "PPS_OFFSET_NS": 0x5D,
       "PPS_LIMIT_NS": 0x5E, "PPS_STATE": 0x5F, "PPS_EDGES": 0x60, "PPS_LATES": 0x61, "TIME_UNC_NS": 0x62,
       "TIME_REJECTS": 0x63, "POS_LAT_E7": 0x64, "POS_LON_E7": 0x65, "POS_HGT_CM": 0x66, "POS_SIGMA_CM": 0x67,
       "POS_STATE": 0x68, "TIME_SRC_CFG": 0x69, "TIME_SRC": 0x6A, "TIME_ONLY_COUNT": 0x6B, "CH_DROPS": 0x6C,
       "RESEARCHES": 0x6D, "HANDBACKS": 0x6E, "BG_CPU_PERMILLE": 0x6F, "BG_SEARCH": 0x70, "BG_LATE": 0x71,
       "FE_WRITES": 0x72}
# PPS_STATE bits 0..2 (firmware/gnss/timing.h TM_*)
TIME_STATES = {0: "none", 1: "initialising", 2: "valid", 3: "holdover", 4: "STREAM FAULT", 5: "expired"}
# POS_STATE bits 0..1 (firmware/lib/engine/engine.h HOLD_*) and TIME_SRC bits 0..2 (engine.h TS_*)
HOLD_SOURCES = {0: "none", 1: "survey-in", 2: "register"}
TIME_SOURCES = {0: "none", 1: "3D fix", 2: "height-aided fix", 3: "held position", 4: "held position, 1 satellite"}
FS_HZ = 19_200_000
PASS, WARN, FAIL, INFO = "PASS", "WARN", "FAIL", "info"


class Link:
    """Register reads over the binary protocol on any object with read(n) / write(b) (pyserial or a fake)."""

    def __init__(self, port, timeout_s: float = 1.5):
        self.port, self.timeout_s, self.dec = port, timeout_s, HP.FrameDecoder()

    def _wait(self, want_type, match=lambda p: True):
        t0 = time.monotonic()
        while time.monotonic() - t0 < self.timeout_s:
            for fr in self.dec.feed(self.port.read(512)):
                if fr.type == want_type and match(fr.payload):
                    return fr.payload
        return None

    def ident(self):
        self.port.write(HP.encode_id_request())
        p = self._wait(HP.TYPE_ID_REPLY)
        return HP.parse_id_reply(p) if p is not None else None

    def reg(self, addr: int, tries: int = 3):
        for _ in range(tries):
            self.port.write(HP.encode_reg_read(addr))
            p = self._wait(HP.TYPE_REG_READ_REPLY, lambda p: p[0] == addr)
            if p is not None:
                return HP.parse_reg_read_reply(p)[1]
        return None


def design_words():
    from glonass import max2769b
    c = max2769b.design_configuration()
    return [c.conf1, c.conf2, c.pllconf, c.div, c.fdiv]


def bits(value: int, table: dict) -> list[str]:
    return [name for name, b in table.items() if value >> b & 1]


def run_checks(link: Link, ppm: float = 100.0, uptime_wait_s: float = 1.2):
    """[(block, verdict, detail)] and the raw register values."""
    out, r = [], {}
    ident = link.ident()
    for name, a in REG.items():
        r[name] = link.reg(a)
    conf = [link.reg(REG["CONF1"] + i) for i in range(5)]
    if ident is None and all(v is None for v in r.values()):
        return [("host link / CPU", FAIL, "no reply to ID or register reads (port, baud 115200, or no firmware)")], r
    time.sleep(uptime_wait_s)
    up2 = link.reg(REG["UPTIME_S"])
    alive = r["UPTIME_S"] is not None and up2 is not None and up2 > r["UPTIME_S"]
    live = ident is not None and "live" in ident
    out.append(("host link / CPU", PASS if alive and ident else FAIL,
                f"ID '{ident}', uptime {r['UPTIME_S']} -> {up2} s, BUILD_ID 0x{(r['BUILD_ID'] or 0):08X}"))
    if not live:
        out.append(("build", WARN, "not a live build: the RF blocks below are not exercised"))
    bf = r["BOOT_FLAGS"] or 0
    want = design_words()
    conf_ok = conf == want
    out.append(("MAX2769B config", PASS if bf >> GB["MAX2769_OK"] & 1 and conf_ok else FAIL,
                "CONF1..FDIV " + " ".join(f"{v:07X}" if v is not None else "?" for v in conf)
                + ("" if conf_ok else "  != design " + " ".join(f"{v:07X}" for v in want))
                # 8 frames per sequence, the FPGA's own first: more means the firmware re-sent it (a fault, or no signal)
                + ("" if not r["FE_WRITES"] else f", sent {r['FE_WRITES'] // 8} time(s)")))
    rate = r["SAMPLE_RATE_HZ"] or 0
    err_ppm = (rate - FS_HZ) / FS_HZ * 1e6 if rate else float("nan")
    rate_ok = rate and abs(err_ppm) <= ppm
    clk_verdict = PASS if bf >> GB["CLKOUT_OK"] & 1 and rate_ok else FAIL
    out.append(("CLKOUT input", clk_verdict, f"SAMPLE_RATE_HZ {rate} ({err_ppm:+.1f} ppm, limit {ppm:g}); sys is "
                                             "derived from CLKOUT, so this only proves the counter runs"))
    checked, ok = bf >> GB["SAMPLE_CLOCK_CHECKED"] & 1, bf >> GB["SAMPLE_CLOCK_OK"] & 1
    out.append(("sample clock check", PASS if checked and ok else (WARN if not checked else FAIL),
                "checked and OK" if checked and ok else ("not checked yet" if not checked else "checked: OUT OF RANGE")))
    faults = [r[k] for k in ("STREAM_TIMEOUTS", "STREAM_CDC_DROPS", "STREAM_LIVE_DROPS")]
    base = r["STREAM_FAULTS_BASE"]
    health = r["HEALTH"] or 0
    stream_clean = None not in faults and base is not None and sum(faults) == base
    out.append(("clk96 / correlator", PASS if bf >> GB["CORR_OK"] & 1 and stream_clean
                and not health >> GH["SOC_STREAM"] & 1 else FAIL,
                f"GB_CORR_OK {bf >> GB['CORR_OK'] & 1}, timeouts/CDC/live drops {faults} (at stream start {base})"))
    hb = bits(health, GH)
    out.append(("receiver health", PASS if not hb else WARN, "HEALTH 0x%X %s" % (health, " ".join(hb) or "clean")))
    peak, size = r["STACK_PEAK"] or 0, r["STACK_SIZE"] or 0
    isr, cpu = r["ISR_MAX_US"] or 0, r["CPU_PERMILLE"] or 0
    margin_ok = size and size - peak >= 512
    out.append(("firmware margins", PASS if margin_ok and isr < 1000 else WARN,
                f"stack {peak}/{size} B (headroom {size - peak}), ISR max {isr} us, CPU {cpu / 10:.1f} %"))
    alt = r["ALT_HOLD_CM"]
    alt_s = "none" if alt in (None, 0x80000000) else f"{(alt - (1 << 32) if alt >> 31 else alt) / 100:.0f} m"
    out.append(("receiver state", INFO,
                f"mode {MODES.get(r['MODE'], r['MODE'])}, tracked {r['TRACKED']}, fixes {r['FIXES']} "
                f"({r['FIXES_2D']} height-aided), altitude hold {alt_s}, code-lock losses {r['CODE_LOSSES']}"))
    out.append(time_pps(r))
    out.append(held_position(r))
    out.append(search_stats(r))
    return out, r


def time_pps(r: dict) -> tuple[str, str, str]:
    """The time / PPS verdict from PPS_STATE (0x5F) and its neighbours."""
    st = r.get("PPS_STATE")
    if st is None:
        return ("time / PPS", INFO, "no PPS_STATE reply (firmware before the PPS registers)")
    time_s = TIME_STATES.get(st & 7, f"state {st & 7}")
    unc = r.get("TIME_UNC_NS")
    unc_s = "-" if unc in (None, 0xFFFFFFFF) else f"{unc} ns"
    off = r.get("PPS_OFFSET_NS") or 0
    off = off - (1 << 32) if off >> 31 else off
    hold = f", holdover {st >> 8} s" if st & 7 == 3 else ""
    if not st >> 4 & 1:
        return ("time / PPS", INFO, f"no PPS core in this SoC; time {time_s}{hold}, uncertainty {unc_s}, "
                                    f"filter refusals {r.get('TIME_REJECTS')}")
    on = bool(st >> 5 & 1)
    detail = (f"time {time_s}{hold}, uncertainty {unc_s} (limit {r.get('PPS_LIMIT_NS')} ns), output "
              f"{'on' if on else 'off'}, armed {st >> 6 & 1}, running {st >> 7 & 1}, edges {r.get('PPS_EDGES')}, "
              f"late arms {r.get('PPS_LATES')}, offset {off} ns, filter refusals {r.get('TIME_REJECTS')}")
    if st & 7 == 4 or (r.get("PPS_LATES") or 0) > 0:
        return ("time / PPS", WARN, detail)
    return ("time / PPS", PASS if on else INFO, detail)


def held_position(r: dict) -> tuple[str, str, str]:
    """The held position and the time source (POS_* 0x64-0x68, TIME_SRC 0x6A, TIME_ONLY_COUNT 0x6B): information,
    WARN when a register position was refused (the fixes disagreed with it)."""
    st = r.get("POS_STATE")
    if st is None:
        return ("held position", INFO, "no POS_STATE reply (firmware before the held-position registers)")

    def i32(v):
        return None if v is None or v == 0x80000000 else (v - (1 << 32) if v >> 31 else v)

    src = HOLD_SOURCES.get(st & 3, f"source {st & 3}")
    lat, lon, hgt = i32(r.get("POS_LAT_E7")), i32(r.get("POS_LON_E7")), i32(r.get("POS_HGT_CM"))
    sig = r.get("POS_SIGMA_CM")
    pos = (f"{lat / 1e7:.6f}, {lon / 1e7:.6f}, h {hgt / 100:.1f} m, sigma "
           f"{'-' if sig in (None, 0xFFFFFFFF) else f'{sig / 100:.1f} m'}" if lat is not None and lon is not None
           and hgt is not None else "no position yet")
    ts = r.get("TIME_SRC") or 0
    cnt = r.get("TIME_ONLY_COUNT") or 0
    since = ts >> 8
    detail = (f"{src}: {pos}, used for timing {st >> 2 & 1}, survey windows {st >> 8 & 0xFF}"
              f"{', REFUSED (fixes disagree)' if st >> 3 & 1 else ''}; time source "
              f"{TIME_SOURCES.get(ts & 7, ts & 7)} ({ts >> 4 & 15} sat), last cross-check "
              f"{'never' if since == 0xFFFFFF else f'{since} s ago'}, time-only fed {cnt & 0xFFFF} / refused {cnt >> 16}")
    return ("held position", WARN if st >> 3 & 1 else INFO, detail)


def search_stats(r: dict) -> tuple[str, str, str]:
    """The satellite search counters (CH_DROPS .. BG_LATE, 0x6C-0x71): information, WARN when a background step
    overran its fix epoch (BG_LATE should stay 0)."""
    if r.get("CH_DROPS") is None:
        return ("satellite search", INFO, "no CH_DROPS reply (firmware before the search registers)")
    rs, hb, bg = r.get("RESEARCHES") or 0, r.get("HANDBACKS") or 0, r.get("BG_SEARCH") or 0
    late = r.get("BG_LATE") or 0
    detail = (f"channels stopped for a search {r['CH_DROPS']}, re-searches {rs & 0xFFFF}"
              f"{f' (2D rule every {rs >> 16} min)' if rs >> 16 else ''}, handed back {hb & 0xFFFF}, "
              f"cached ephemerides used {hb >> 16}")
    if bg & 0xFF != 0xFF or bg >> 8:
        detail += (f"; background search {'resting' if bg & 0xFF == 0xFF else f'on k {(bg & 0xFF) - 7:+d}'}, "
                   f"{bg >> 16} k searched, {bg >> 8 & 0xFF} found, CPU {(r.get('BG_CPU_PERMILLE') or 0) / 10:.1f} %, "
                   f"late steps {late}")
    return ("satellite search", WARN if late else INFO, detail)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True)
    ap.add_argument("--board", default="carrier", choices=("carrier",), help="the board (glonass/boards.py)")
    ap.add_argument("--ppm", type=float, default=100.0, help="tolerance of the sample-rate register")
    ap.add_argument("--pause-monitor", action="store_true", help="release scripts/pi_monitor.py's port meanwhile")
    a = ap.parse_args(argv)
    pause = Path(os.path.expanduser("~/glonassl1/PAUSE"))
    if a.pause_monitor:
        pause.touch()
        time.sleep(3.0)
    try:
        import serial
        port = serial.Serial(a.port, 115200, timeout=0.05)
        try:
            results, _r = run_checks(Link(port), a.ppm)
        finally:
            port.close()
    finally:
        if a.pause_monitor:
            pause.unlink(missing_ok=True)
    w = max(len(b) for b, _v, _d in results)
    for block, verdict, detail in results:
        print(f"{verdict:4s}  {block:{w}s}  {detail}")
    failed = [b for b, v, _d in results if v == FAIL]
    print("RESULT:", "FAIL (" + ", ".join(failed) + ")" if failed else "PASS")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
