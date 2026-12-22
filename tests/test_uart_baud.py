"""The receiver's UART at 115,200 baud, without hardware.

  * one number everywhere: gnss_cfg.h GNSS_UART_BAUD, glonass/host_proto.py RECEIVER_BAUD, the SoC's reset baud (the
    LiteX BIOS), the board profile, and the default of every tool that opens the port
  * the PHY's tuning word, and where the firmware writes it, reads it back and waits for it
  * the sidecar of every built image names its baud
  * the transmit ring: the busiest seconds of a recorded run, replayed through a model of firmware/gnss/uart.c with the
    sizes of gnss_cfg.h, lose no fix sentence

tests/test_carrier_boot.py checks the tuning word in the built images, on a model of the SoC.
"""

from __future__ import annotations

import datetime as dt
import importlib.util
import inspect
import re
import sys
from pathlib import Path

import pytest

from glonass import boards, devpaths, flash_update
from glonass import host_proto as proto

REPO = Path(__file__).resolve().parents[1]
GNSS = REPO / "firmware" / "gnss"
if str(REPO / "scripts") not in sys.path:
    sys.path.insert(0, str(REPO / "scripts"))

BAUD = proto.RECEIVER_BAUD


def _load(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    spec.loader.exec_module(mod)
    return mod


MEMMAP = _load("memmap_baudtest", REPO / "gateware" / "litex" / "memmap.py")


def _cfg_define(name: str) -> int:
    m = re.search(rf"^#define {name} (\d+)u?\b", (GNSS / "gnss_cfg.h").read_text(encoding="utf-8"), re.M)
    assert m, f"{name} not in gnss_cfg.h"
    return int(m.group(1))


# ------------------------------------------------------------------------------ one number everywhere
def test_the_baud_is_one_number_everywhere():
    import nmea_bridge as B
    import nmea_map as NM

    assert BAUD == 115_200 == _cfg_define("GNSS_UART_BAUD") == MEMMAP.UART_BAUD
    assert {link.baud for link in boards.CARRIER.host_links} == {BAUD}
    assert inspect.signature(flash_update.SerialTransport).parameters["baud"].default == BAUD
    assert NM.DEFAULT_BAUD == NM.build_parser().parse_args([]).baud == BAUD
    assert B.DEFAULT_BAUD == B.build_parser().parse_args([]).baud == BAUD
    # these build their parser inside main(), or have no option at all
    text = {f: (REPO / f).read_text(encoding="utf-8") for f in (
        "scripts/uart_capture.py", "scripts/regread.py", "scripts/pi_monitor.py", "scripts/board_selftest.py",
        "gateware/litex/bios_console.py", "examples/read_nmea.py", "examples/read_registers.py")}
    assert '"--baud", type=int, default=host_proto.RECEIVER_BAUD' in text["scripts/uart_capture.py"]
    assert "HP.RECEIVER_BAUD, timeout=" in text["scripts/regread.py"]
    assert '"--baud", type=int, default=115_200' in text["gateware/litex/bios_console.py"]
    for f in ("scripts/pi_monitor.py", "scripts/board_selftest.py", "examples/read_nmea.py", "examples/read_registers.py"):
        assert re.search(r"serial\.Serial\([^)\n]+, 115200, timeout=", text[f]), f


# -------------------------------------------------------------------------------------- tuning word
def test_tuning_word():
    """LiteX's UART PHY adds a 32-bit phase increment every sys clock: baud * 2^32 / 48 MHz."""
    assert MEMMAP.uart_tuning_word(BAUD) == round(BAUD * 2**32 / 48e6) == 10_307_922
    for b in (230_400, 460_800, 921_600, 1_000_000, 1_500_000, 2_000_000, 3_000_000):
        tw = MEMMAP.uart_tuning_word(b)
        assert abs(tw * 48e6 / 2**32 - b) / b < 1e-6
        assert tw < 2**31  # at least 2 clocks per bit
    assert (MEMMAP.UART_BAUD_MIN, MEMMAP.UART_BAUD_MAX) == (proto.UART_BAUD_MIN, proto.UART_BAUD_MAX)


def test_the_firmware_sets_and_reports_the_baud():
    hal = (GNSS / "hal_litex.c").read_text(encoding="utf-8")
    # hal_init writes the tuning word (same rounding as memmap.uart_tuning_word) once the BIOS's FIFO is out
    assert "uart_phy_tuning_word_write(UART_TUNING_WORD)" in hal
    assert "(((uint64_t)GNSS_UART_BAUD << 32) + CONFIG_CLOCK_FREQUENCY / 2u) / CONFIG_CLOCK_FREQUENCY" in hal
    init = hal[hal.index("void hal_init(void)"):]
    init = init[:init.index("\n}\n")]
    assert init.index("timer0_en_write(1)") < init.index("uart_switch_baud()")
    # register 0x1B reads the live rate back from the PHY
    assert "uart_phy_tuning_word_read()" in hal
    for f in ("host/hal_host.c", "host/gnss_bench.c"):  # the PC builds report the configured one
        assert "uint32_t hal_uart_baud(void) { return GNSS_UART_BAUD; }" in (GNSS / f).read_text(encoding="utf-8")


def test_park_and_reboot_let_the_last_bytes_out():
    hal = (GNSS / "hal_litex.c").read_text(encoding="utf-8")
    # interrupts are off in hal_park: hal_ticks() stands still there, so its FIFO waits count polls instead
    park = hal[hal.index("void hal_park(void)"):]
    park = re.sub(r"/\*.*?\*/", "", park[:park.index("\n}\n")], flags=re.S)  # code only
    assert "hal_ticks" not in park and "UART_FIFO_POLLS" in park
    # a build whose receiver baud is not the BIOS's holds the reset long enough for a host to follow; every REBOOT
    # drains the TX ring with interrupts masked (the tick is the other consumer of tx_tail)
    assert "GNSS_REBOOT_DELAY_MS" in hal and _cfg_define("GNSS_REBOOT_DELAY_MS") >= 100
    pc = (GNSS / "proto.c").read_text(encoding="utf-8")
    i = pc.index("case PR_REBOOT:")
    reboot = pc[i:pc.index("case PR_HEALTH:", i)]
    assert "hal_irq_save()" in reboot and "hal_irq_restore(ie)" in reboot


def test_built_images_record_their_baud():
    """The Makefile writes the baud into <image>.soc; every image that has been built has the receiver's."""
    mk = (GNSS / "Makefile").read_text(encoding="utf-8")
    assert 'echo "uart_baud=$(UART_BAUD_EFF)"' in mk and "-DGNSS_UART_BAUD=$(UART_BAUD)u" in mk
    sides = sorted(devpaths.build_root().glob("carrier_gnss_*/gnss.bin.soc"))
    if not sides:
        pytest.skip("no firmware/gnss images built")
    for side in sides:
        kv = dict(l.split("=", 1) for l in side.read_text(encoding="utf-8").splitlines() if "=" in l)
        assert kv.get("app") == "gnss" and int(kv.get("uart_baud", 0)) == BAUD, (side, kv)


# ---------------------------------------------------------------------------------- the transmit ring
DBG = ("$PGLNS,A", "$PGLNS,H", "$PGLNS,D", "$PGLNS,P")  # queued only above GNSS_DBG_TX_RESERVE (dbg_room)


def _ring_replay(lines, baud, ring, reserve, max_sentence, fifo=64):
    """Replay (t_ms, sentence) through a model of firmware/gnss/uart.c: every 1 ms tick the UART FIFO
    (``fifo`` bytes) is refilled from the ring and the line drains baud/10 bytes per second; a debug line is
    queued only while free >= reserve + max_sentence (nmea_out.c dbg_room), any other sentence is dropped
    (uart_tx_dropped) if it does not fit.  Returns (peak ring bytes, debug skipped, non-debug dropped)."""
    per_ms = baud / 10.0 / 1000.0
    occ, fl, peak, skipped, dropped, tick = 0, 0.0, 0, 0, 0, 0
    for t, s in lines:
        while tick <= t:
            fl = max(0.0, fl - per_ms)
            mv = min(occ, int(fifo - fl))
            occ -= mv
            fl += mv
            tick += 1
        n, free = len(s) + 2, ring - 1 - occ
        if s.startswith(DBG):
            if free < reserve + max_sentence:
                skipped += 1
            else:
                occ += n
        elif n > free:
            dropped += 1
        else:
            occ += n
        peak = max(peak, occ)
    return peak, skipped, dropped


def _handoff_log():
    out = []
    for ln in (REPO / "tests" / "data" / "uart_handoff.nmea").read_text(encoding="ascii").splitlines():
        if ln.startswith("#") or "\t" not in ln:
            continue
        ts, s = ln.split("\t", 1)
        out.append((dt.datetime.strptime(ts, "%Y-%m-%dT%H:%M:%S.%fZ").timestamp(), s))
    t0 = out[0][0]
    return [((t - t0) * 1000.0, s) for t, s in out]


def test_tx_ring_keeps_every_fix_sentence_through_the_handoff_burst():
    """The burst at the hand-off from acquisition to tracking (6 H + ~21 D lines + A + that second's epoch, ~2.2 kB
    in ~120 ms), replayed with the ring sizes of gnss_cfg.h: no fix sentence is dropped, only a few debug lines are
    skipped (their reserve works), the ring never fills."""
    lines = _handoff_log()
    assert len(lines) == 292 and sum(s.startswith("$PGLNS,H") for _, s in lines) == 6
    ring, reserve = _cfg_define("GNSS_UART_TX_LEN"), _cfg_define("GNSS_DBG_TX_RESERVE")
    m = re.search(r"#define NMEA_MAX_SENTENCE (\d+)", (REPO / "firmware" / "lib" / "nav" / "nmea.h").read_text())
    peak, skipped, dropped = _ring_replay(lines, BAUD, ring, reserve, int(m.group(1)))
    assert dropped == 0 and skipped <= 10 and peak < ring - 1, (peak, skipped, dropped)
    # the model reacts to its inputs: at 1 Mbaud nothing is skipped at all, and a much bigger reserve starves the
    # debug lines
    assert _ring_replay(lines, 1_000_000, ring, reserve, int(m.group(1)))[1:] == (0, 0)
    assert _ring_replay(lines, BAUD, ring, 768, int(m.group(1)))[1] > skipped
