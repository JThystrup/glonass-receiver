"""Carrier boot model: the receiver images boot to NMEA in an RV32IM model of their SoC exactly as the carrier's
BIOS hands over to them -- firmware/gnss/host/gnss_soc_sim.py ``run_carrier``.

What is modelled (docs/CARRIER_BRINGUP.md 'CPU budget', 'SDRAM: what the image does'):
  * the BIOS's flash boot (litex bios/boot.c flashboot): check_image_in_flash on the image carrier_load writes,
    then for the SDRAM SoC the copy to main RAM and boot(0, 0, 0, MAIN_RAM_BASE), for the XIP SoC the jump to
    the image in place; boot()'s state (interrupts masked, I/D caches flushed, flush_l2_cache's L2 content);
  * code and read-only data from the SDRAM through the 8 KiB L2 (SdramL2: gateware/litex/sim_sdram.py's refill
    costs), or from the 1-1-2 flash at 24 MHz; interrupt code, data and stack in block RAM;
  * the RF module fitted (clock monitor, MAX2769B words, the live hub stream), the test-point UART at 115200 or
    the STM32 SPI link (cores/mculink.py) draining a 64-byte TX FIFO, the PPS core.

Default tier: the model's unit checks, the BIOS hand-off of the built images, the fast interpreter against
the reference one, the firmware / SoC pairs, and the console image (carrier_gnss_live48_sdram) to its first NMEA
epoch (~20-30 s).  Slow tier: every built image to NMEA, a harness build with its scenario player, and sim_sdram's
measured refill against the L2 model.  Tests that need build outputs (docs/firmware/build.md) skip when they are
missing.

    "<venv>/python" -m pytest -q -o addopts="" tests/test_carrier_boot.py [-m slow]
"""

from __future__ import annotations

import datetime as dt
import importlib.util
import os
import re
import subprocess
import sys
import zlib
from pathlib import Path

import pytest

from glonass import devpaths

REPO = Path(__file__).resolve().parents[1]
BUILD = devpaths.build_root()
SIM_PATH = REPO / "firmware" / "gnss" / "host" / "gnss_soc_sim.py"


def _load(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope="module")
def sim():
    return _load("gnss_soc_sim_carrier", SIM_PATH)


@pytest.fixture(autouse=True)
def no_hardware(monkeypatch):
    def boom(*a, **k):
        raise AssertionError("a test tried to touch real hardware (COM port / USB inventory)")

    try:
        import serial
        import serial.tools.list_ports as lp

        monkeypatch.setattr(serial, "Serial", boom)
        monkeypatch.setattr(lp, "comports", boom)
    except ImportError:  # pragma: no cover
        pass
    yield


# firmware dir -> SoC build, as gnss_soc_sim.CARRIER_IMAGES (kept literal here so a rename is noticed)
IMAGES = {
    "carrier_gnss_live48_sdram": "carrier_live48_sdram",
    "carrier_gnss_live48_sdram_mcu": "carrier_live48_sdram_mcu",
    "carrier_gnss_live_sdram": "carrier_live_sdram",
    "carrier_gnss_live48": "carrier_live48",
    "carrier_gnss_live48_t5": "carrier_live48",
}
CONSOLE = "carrier_gnss_live48_sdram"  # firmware in the SDRAM, UART on the test points
# a virtual front end instead of the RF module: soc.py --target harness --main-ram sdram --xip-sram-size 0xC000,
# make HARNESS=1
HARNESS = ("carrier_gnss_harness48_sdram", "carrier_harness48_sdram")


def _have(fw: str) -> bool:
    return (BUILD / IMAGES[fw] / "csr.csv").exists() and (BUILD / fw / "gnss.bin").exists()


def _ident(soc: str) -> str:
    h = (BUILD / soc / "software" / "include" / "generated" / "soc.h").read_text(encoding="utf-8")
    return re.search(r'#define CONFIG_IDENTIFIER "(.*)"', h).group(1)


# ------------------------------------------------------------------ the memory model
def test_images_table_matches_the_model(sim):
    assert sim.CARRIER_IMAGES == IMAGES


def test_sdram_l2_model_reproduces_sim_sdram(sim):
    """SdramL2 against gateware/litex/sim_sdram.py's measured 32-byte refill from the L2's CPU side (16 cycles on
    an L2 hit, 50 on a miss in an open row, 53 with a row change; docs/CARRIER_BRINGUP.md) + the 13 cycles of
    CPU-side bus a block-RAM refill shows (29 measured on an earlier development board)."""
    side = sim.SDRAM_CPU_SIDE
    assert side == 29 - 16
    l2 = sim.SdramL2(8192)
    base = 0x40000000 + 64 * 1024  # row 16 of bank 0 (ROW_BANK_COL: 1 KiB per row and bank)
    now = 10  # inside one refresh interval
    l2.refill32(base, now)  # opens the row
    assert l2.refill32(base + 32, now) - side == 50  # L2 miss, row open
    assert l2.refill32(base + 32, now) - side == 16  # L2 hit
    assert l2.refill32(base + 4 * 1024 * 4, now) - side == 53  # same bank, another row
    # a refresh (every 375 clocks) closes every row: the next miss pays the ACTIVATE again
    assert l2.refill32(base + 4 * 1024 * 4 + 64, now + sim.SDRAM_TREFI) - side == 53
    # write-back: a store dirties its L2 line; evicting it costs one more SDRAM access
    l2b = sim.SdramL2(8192)
    l2b.store(0x40000000, 0)
    assert l2b.writebacks == 0 and l2b.dirty[0]
    l2b.refill32(0x40000000 + 8192, 1)
    assert l2b.writebacks == 1


def test_flash_refill_cycles(sim):
    """The XIP refill cost from the read mode and clock: 1-1-4 at 24 MHz 249 (measured on an earlier development
    board, the model's calibration), the carrier's 1-1-2 at 24 MHz 377 and at 36 MHz 265 (docs/CARRIER_BRINGUP.md
    'CPU budget')."""
    assert sim.flash_refill_cycles(48_000_000, 24_000_000, 4) == 249
    assert sim.flash_refill_cycles(48_000_000, 24_000_000, 2) == 377 == sim.MISS_FLASH
    assert sim.flash_refill_cycles(48_000_000, 36_000_000, 2) == 265


def test_bios_handoff_l2_state(sim):
    """boot(): flush_l2_cache reads 2 x L2_SIZE from MAIN_RAM_BASE, so the L2 holds the second 8 KiB, clean."""
    l2 = sim.SdramL2(8192)
    l2.bios_handoff(0x40000000, 8192)
    assert l2.refill32(0x40002000, 0) == sim.SDRAM_CPU_SIDE + 2 * sim.SDRAM_L2_HIT
    assert l2.refill32(0x40000000, 0) > sim.SDRAM_CPU_SIDE + 2 * sim.SDRAM_L2_HIT
    assert not any(l2.dirty)


# ------------------------------------------------------------------ the BIOS hand-off of the built images
@pytest.mark.parametrize("fw", sorted(IMAGES))
def test_bios_handoff_of_the_installed_image(sim, fw):
    if not _have(fw):
        pytest.skip(f"{fw} / {IMAGES[fw]} not built on this machine")
    regs, consts, mems = sim.read_csr_csv(BUILD / IMAGES[fw])
    data = (BUILD / fw / "gnss.bin").read_bytes()
    ho = sim.bios_handoff(consts, mems, data)
    assert ho["error"] is None and ho["slot_is_boot_address"] and ho["length"] == len(data)
    flash_base = mems["spiflash"][0]
    assert ho["flash_boot_address"] == flash_base + 0x0D0000  # glonass/boards.py CARRIER: firmware slot
    if consts.get("glonass_main_ram_sdram") == "1":
        base, mram = ho["main_ram"]
        assert ho["entry"] == base == 0x40000000 and bytes(mram[:len(data)]) == data
    else:
        assert ho["main_ram"] is None and ho["entry"] == int(consts["glonass_xip_fw_entry"], 0)
    # boot.c check_image_in_flash on a flash copy with one bit changed: the BIOS refuses it
    flash = bytearray(ho["flash"])
    flash[ho["flash_boot_address"] - flash_base + 8 + 100] ^= 0x01
    err, n = sim.flash_boot_check(consts, mems, flash)
    bad = zlib.crc32(bytes(flash[ho["flash_boot_address"] - flash_base + 8:][:n])) & 0xFFFFFFFF
    assert n == len(data) and err == f"CRC failed (expected {zlib.crc32(data) & 0xFFFFFFFF:08x}, got {bad:08x})"


def test_bios_handoff_refusals(sim):
    fw = CONSOLE
    if not _have(fw):
        pytest.skip(f"{fw} not built on this machine")
    regs, consts, mems = sim.read_csr_csv(BUILD / IMAGES[fw])
    tiny = sim.bios_handoff(consts, mems, b"\x13" * 32)
    assert tiny["error"] is None
    with pytest.raises(ValueError):  # memmap.flash_image: larger than the 256 KiB slot
        sim.bios_handoff(consts, mems, b"\x13" * (256 * 1024))
    consts2 = dict(consts, flash_boot_max_size="64")
    assert sim.bios_handoff(consts2, mems, b"\x13" * 128)["error"].startswith("Error: invalid image length")


@pytest.mark.parametrize("fw", sorted(IMAGES))
def test_installed_firmware_belongs_to_its_soc(fw):
    """carrier_load.py flashes these pairs: the firmware's sidecar must name the SoC build's CONFIG_IDENTIFIER,
    or main_litex.c hands control back to the BIOS at boot (what the boot model shows)."""
    if not _have(fw):
        pytest.skip(f"{fw} / {IMAGES[fw]} not built on this machine")
    side = dict(l.split("=", 1) for l in (BUILD / fw / "gnss.bin.soc").read_text(encoding="utf-8").splitlines()
                if "=" in l)
    want = _ident(IMAGES[fw])
    assert side["identifier"] == want, (
        f"{fw}/gnss.bin was built against '{side['identifier']}' but {IMAGES[fw]} is now '{want}': rebuild the "
        f"firmware (make -C firmware/gnss HARNESS=0 BUILD_DIR=<build-root>/{IMAGES[fw]} OUT=<build-root>/{fw})")
    assert side["xip"] == ("0" if "sdram" in IMAGES[fw] else "1") and side["harness"] == "0"


# ------------------------------------------------------------------ the interpreter
def test_fast_interpreter_matches_the_reference(sim):
    """run() (decode cache, inline block-RAM access) gives cycle for cycle the state run_reference() gives: 1.5 M
    cycles of the console image's boot (crt0 from SDRAM, main, hal_init, the stream start, the first search)."""
    fw = CONSOLE
    if not _have(fw):
        pytest.skip(f"{fw} not built on this machine")
    build = BUILD / IMAGES[fw]
    regs, consts, mems = sim.read_csr_csv(build)
    states = []
    for meth in ("run_reference", "run"):
        ho = sim.bios_handoff(consts, mems, (BUILD / fw / "gnss.bin").read_bytes())
        soc = sim.SocModel(build, live_rf=True, uart_fifo={"depth": 64, "bytes_per_cycle": 11520 / 48e6, "preload": 63})
        l2 = sim.SdramL2(8192)
        l2.bios_handoff(ho["main_ram"][0], 8192)
        soc.capbuf = memoryview(ho["main_ram"][1])[0x400000:0x408000]
        s = sim.SocSim(soc, ho["flash"], *mems["sram"], ho["entry"], soc.capbuf, main_ram=ho["main_ram"], l2=l2)
        s.regs[13] = ho["entry"]
        getattr(s, meth)(1_500_000, stop=lambda _s: None, poll_every=5000)
        states.append((s.cycles, s.instructions, s.pc, list(s.regs), dict(s.csr), list(s.isr_log), s.imiss_sram,
                       s.imiss_mram, s.dmiss_sram, s.dmiss_mram, bytes(soc.tx), list(soc.log), l2.stats(),
                       list(s.itags), list(s.dtags)))
    assert states[0] == states[1]
    assert states[0][7] > 0  # code really ran from the SDRAM


# ------------------------------------------------------------------ boots
def _check_boot(res: dict, fw: str) -> None:
    assert res["result"] == "wanted output seen", (res["result"], res.get("uart_lines"))
    m = res["milestones_cycles"]
    assert m["identifier_check"] < m["hal_init_timer0_on"] < m["corr_id_read"] < m["stream_run"] < m["first_gga"]
    assert m["first_gga"] < 1.5 * 48_000_000  # the first 1 Hz epoch, while the cold search runs
    sdram = "sdram" in fw
    c = res["cache"]
    if sdram:
        assert res["handoff"]["entry"] == 0x40000000 and c["imiss_sdram"] > 0 and c["imiss_flash"] == 0
        # data and stack stay in block RAM; a store into main RAM may only land past the image (the background
        # search's .sdram_bss scratch), never over the code / read-only data the BIOS copied
        if c["sdram_stores"]:
            assert int(c["sdram_store_range"][0], 16) >= 0x40000000 + res["handoff"]["length"], c
        assert c["dcache_flushes"] >= 1  # hal_capture_buf_sync before reading a snapshot
    else:
        assert c["imiss_flash"] > 0 and c["imiss_sdram"] == 0
    p = res["peripherals"]
    assert p["unknown_csr_accesses"] == {} and p["csr_defaulted_reads"] == [], p
    assert p["reboots"] == 0 and p["corr_ctrl"] == 1 and p["captures"] >= 1
    assert p["hub_control"] == (3 if res["kind"]["harness"] else 1)  # run, source: virtual front end / live ADC
    # the MCU link image touches the link only through the LiteX UART's register names, and an ENGINE=mcu firmware
    # through the engine channel's
    uart = {"uart_rxtx", "uart_txfull", "uart_txempty", "uart_rxempty", "uart_ev_pending", "uart_ev_enable"}
    if res["sidecar"].get("engine", "local") != "local":
        uart |= {"uart_eng_rxtx", "uart_eng_rxpop", "uart_eng_status"}
    assert {n for n in p["csr_read"] + p["csr_written"] if n.startswith("uart_")} <= uart, p
    assert res["uart"]["overflows"] == 0
    st = res["status"][0]
    assert st["mode"].startswith("A") and st["health"] == "0"  # searching, no health flag
    assert any(l.startswith("$GNGGA") for l in res["uart_lines"])


def test_console_sdram_image_boots_to_nmea(sim):
    """carrier_gnss_live48_sdram on carrier_live48_sdram (docs/CARRIER_BRINGUP.md step 8): BIOS copy, crt0 from
    SDRAM, identity check, live boot (clocks, MAX2769B check), stream start, the first NMEA epoch at ~1.1 s."""
    fw = CONSOLE
    if not _have(fw):
        pytest.skip(f"{fw} not built on this machine")
    res = sim.run_carrier(BUILD / IMAGES[fw], BUILD / fw / "gnss.bin", seconds=1.6)
    _check_boot(res, fw)
    assert res["kind"]["sdram"] and res["uart"]["link"] == "uart"
    assert res["stack_used_bytes"] < 9000


@pytest.mark.slow
@pytest.mark.parametrize("fw", sorted(IMAGES))
def test_installed_carrier_image_boots_to_nmea(sim, fw, request):
    expr = request.config.getoption("-m") or ""
    if os.environ.get("GLONASS_SLOW") != "1" and not ("slow" in expr and "not slow" not in expr):
        pytest.skip("slow: run with -m slow or GLONASS_SLOW=1")
    if not _have(fw):
        pytest.skip(f"{fw} / {IMAGES[fw]} not built on this machine")
    res = sim.run_carrier(BUILD / IMAGES[fw], BUILD / fw / "gnss.bin", seconds=1.6)
    _check_boot(res, fw)


@pytest.mark.slow
def test_harness_image_plays_its_scenario(sim, request):
    """A harness build on the SoC model: the player finds the scenario in the flash region of the memory map, primes
    the virtual front end (records in its FIFO) and starts the stream in the documented order; the status LED's boot
    lamp test (on from the first tick, off at 1.5 s: led_status.h) in the real RV32 code."""
    expr = request.config.getoption("-m") or ""
    if os.environ.get("GLONASS_SLOW") != "1" and not ("slow" in expr and "not slow" not in expr):
        pytest.skip("slow: run with -m slow or GLONASS_SLOW=1")
    fw, soc = HARNESS
    if not (BUILD / soc / "csr.csv").exists() or not (BUILD / fw / "gnss.bin").exists():
        pytest.skip(f"{fw} / {soc} not built on this machine")
    from glonass import scenario as sc
    from glonass.rinex_nav import read_glonass_nav

    hdr, ephs = read_glonass_nav(REPO / "tests" / "data" / "glonass_brdc_2026263_1815_all.rnx")
    rx = sc.ReceiverSpec(49.1442, 12.8789, 666.0, clock_offset_s=0.37, clock_ppm=0.42)
    glsc = sc.scenario_to_bytes(sc.build_scenario(sc.ScenarioSpec(
        receiver=rx, t0_s=76198.2, date=dt.date(2026, 9, 20), duration_s=5.0, ephemerides=ephs, tau_c_s=hdr.tau_c_s,
        seed=11, max_channels=6)))
    # min_seconds: past the first NMEA epoch (~1.2 s) to the end of the lamp test
    res = sim.run_carrier(BUILD / soc, BUILD / fw / "gnss.bin", glsc, seconds=2.0, min_seconds=1.56)
    _check_boot(res, fw)
    m, p = res["milestones_cycles"], res["peripherals"]
    assert m["corr_id_read"] < m["vfe_id_read"] < m["stream_run"]
    assert p["vfe_ctrl"] == 3 and p["vfe_records_pushed"] >= 16
    io = [e.split(": ", 1)[1] for e in res["io_log"]]
    assert io.index("vfe SOFT_RESET") < io.index("hub clear") < io.index("corr CTRL = 0x00000001") < \
        io.index("samplehub_control = 0x03") < io.index("vfe CTRL = 0x3")
    assert any(ln.startswith("$PGLNS,S,") and (",G1*" in ln or ",G0*" in ln) for ln in res["uart_lines"])  # playing
    leds = p["led_writes_ms"][:2]
    assert [v for _, v in leds] == ["0x3", "0x1"] and abs(leds[1][0] - leds[0][0] - 1490) < 1.0, p["led_writes_ms"]


@pytest.mark.slow
def test_sim_sdram_refill_is_the_l2_model(sim, request):
    """gateware/litex/sim_sdram.py's measured refills (LiteX venv) are the numbers SdramL2 is built from."""
    expr = request.config.getoption("-m") or ""
    if os.environ.get("GLONASS_SLOW") != "1" and not ("slow" in expr and "not slow" not in expr):
        pytest.skip("slow: run with -m slow or GLONASS_SLOW=1")
    py = devpaths.litex_python()
    if not py.exists():
        pytest.skip("LiteX venv not installed (LITEX_ENV)")
    env = dict(os.environ)
    env.pop("PYTHONHOME", None)
    r = subprocess.run([str(py), str(REPO / "gateware" / "litex" / "sim_sdram.py")], capture_output=True, text=True,
                       env=env, timeout=900)
    refill = {k: int(v) for k, v in re.findall(r"line refill, (\w+): (\d+) sys cycles", r.stdout + r.stderr)}
    assert refill == {"l2_hit": 2 * sim.SDRAM_L2_HIT, "l2_miss_row_open": 2 * sim.SDRAM_L2_MISS_OPEN,
                      "l2_miss_row_change": sim.SDRAM_L2_MISS_ACT + sim.SDRAM_L2_MISS_OPEN}, r.stdout[-2000:]
