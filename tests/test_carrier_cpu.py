"""Carrier CPU budget: the pieces the closed-loop measurement rests on, and the channel cap that depends on the
image.

The measurement itself (docs/CARRIER_BRINGUP.md 'CPU budget') runs the real images in
firmware/gnss/host/gnss_soc_sim.py with a scenario played as the live ADC stream -- 40-90 min of
wall time per image, so it is a script run, not a test.  What is tested here:
  * LiveLoop, the closed loop: the corr_top map v2 register file in front of glonass.correlator_model (records
    when the stream passes their dump, the two-bank mailbox, DUMP_PENDING / DUMP_OVERRUN, a COMMIT that lands
    where the CPU wrote it), bit-exact against one Channel run over the same stream in one piece; captures are
    the stream's nibbles; the stream buffer keeps only what is still needed;
  * the GNSS_TRACK_MAX guard (gnss_cfg.h): 7 for every XIP image, GNSS_TRACK_MAX_LIMIT for the carrier's SDRAM
    images (the Makefile passes GNSS_CODE_IN_SDRAM=1 for linker_sdram.ld builds);
    the Makefile's default: 8 for the primary image (ENGINE=mcu on SDRAM, the solve on the STM32), 6 for the rest;
  * the engine channel in the model: an ENGINE=mcu firmware gets the STM32's engine (its host build);
  * the built images: the interrupt path, which runs from block RAM, calls nothing outside it (check_ramtext.py).

    "<venv>/python" -m pytest -q -o addopts="" tests/test_carrier_cpu.py
"""

from __future__ import annotations

import datetime as dt
import importlib.util
import re
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

from glonass import devpaths

REPO = Path(__file__).resolve().parents[1]
GNSS = REPO / "firmware" / "gnss"
RV_GCC = devpaths.riscv_gcc_bin() / "riscv-none-elf-gcc.exe"


def _load(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope="module")
def sim():
    return _load("gnss_soc_sim_cpu", GNSS / "host" / "gnss_soc_sim.py")


@pytest.fixture(scope="module")
def glsc():
    """2.5 s, 3 satellites (Wettzell, the carrier CPU runs' sky)."""
    from glonass import scenario as sc
    from glonass.rinex_nav import read_glonass_nav

    hdr, ephs = read_glonass_nav(REPO / "tests" / "data" / "glonass_brdc_2026263_1815_all.rnx")
    rx = sc.ReceiverSpec(49.1442, 12.8789, 666.0, clock_offset_s=0.37, clock_ppm=0.42, elevation_mask_deg=3.0)
    scn = sc.build_scenario(sc.ScenarioSpec(receiver=rx, t0_s=77100.0, date=dt.date(2026, 9, 20), duration_s=2.5,
                                            ephemerides=ephs, tau_c_s=hdr.tau_c_s, seed=11, max_channels=3))
    return sc.scenario_to_bytes(scn)


MS = 19200


def _cfg_words(cm, start: int, carr_hz: float, phase_chips: float) -> list[int]:
    cfg = cm.ChannelConfig.from_physical(carr_hz, 511000.0 * (1 + 2.0e-7), phase_chips, start_sample=start)
    return [cfg.carr_phase, cfg.carr_fcw, cfg.code_chip, cfg.code_frac, cfg.code_fcw, cfg.half_spacing,
            cfg.dump_epochs, start & 0xFFFFFFFF], cfg


def test_live_loop_records_are_the_correlator_models(sim, glsc):
    from glonass import correlator_model as cm
    from glonass.scenario import scenario_from_bytes

    loop = sim.LiveLoop(glsc)
    loop.clear()
    loop.write(0x002, 1, 0)  # CTRL.EN
    start = 3 * MS + 123
    words, cfg = _cfg_words(cm, start, -1500.0, 100.25)
    for w, v in enumerate(words):
        loop.write(0x100 + w, v, 1000)  # channel 0 staging words
    loop.write(0x100 + 12, 1, 1000)  # LOAD
    assert loop.ch_enabled == 1 and loop.stats["loads"] == 1 and loop.stats["late_loads"] == 0

    # reference: the same stream in one piece, the same commit at the same sample
    nib = scenario_from_bytes(glsc).make_frontend().run(60 * MS, chunk=1 << 20)
    ref = cm.Channel(cfg)
    commit_at = 20 * MS + 777
    i, q = cm.nibbles_to_iq(nib[:commit_at])
    want = ref.process(i, q, 0)
    ref.write_carr_fcw(cm.carrier_fcw(-1480.0))
    i, q = cm.nibbles_to_iq(nib[commit_at:])
    want += ref.process(i, q, commit_at)

    got, seen = [], set()
    rng = np.random.default_rng(1)
    now = 2000
    while now < 60 * MS - 2 * MS:
        now += int(rng.integers(MS // 3, MS + MS // 2))  # the CPU reads at irregular times
        if now >= commit_at and "c" not in seen:
            loop.write(0x100 + 8, cm.carrier_fcw(-1480.0), commit_at)  # SH_CARR_FCW
            loop.write(0x100 + 12, 4, commit_at)  # COMMIT
            seen.add("c")
        pend = loop.read(0x006, now)
        if pend & 1:
            b = (loop.read(0x009, now) & 1)
            rec = [loop.read(0x200 + 16 * b + w, now) for w in range(16)]
            ov = loop.read(0x007, now)
            loop.write(0x006, 1, now)  # RW1C
            if ov:
                loop.write(0x007, 1, now)
            got.append((rec, ov))
    assert loop.stats["commits"] == 1 and loop.stats["records"] >= 50
    # every record the CPU found is the reference's, in order; overruns only where two dumps fell between reads
    ref_words = [r.to_words() for r in want]
    seqs = [w[0] >> 16 for w, _ in got]
    for w, ov in got:
        assert w == ref_words[w[0] >> 16], w[0] >> 16
    gaps = [b - a for a, b in zip(seqs, seqs[1:])]
    assert all(g in (1, 2) for g in gaps)
    assert sum(1 for _, ov in got if ov) == sum(1 for g in gaps if g == 2)
    # the buffer keeps only what the channel still needs
    assert loop.base > 40 * MS and len(loop.buf) < 4 * loop.GEN_CHUNK + (1 << 21)


def test_live_loop_capture_and_late_load(sim, glsc):
    from glonass import correlator_model as cm
    from glonass.capture_format import pack_nibbles
    from glonass.scenario import scenario_from_bytes

    loop = sim.LiveLoop(glsc)
    loop.clear()
    nib = scenario_from_bytes(glsc).make_frontend().run(10 * MS, chunk=1 << 20)
    loop.hold = 5 * MS
    assert loop.capture(5 * MS, 65536) == pack_nibbles(nib[5 * MS:5 * MS + 65536])
    assert loop.capture(5 * MS + 1, 1000) == pack_nibbles(nib[5 * MS + 1:5 * MS + 1001])
    loop.write(0x002, 1, 0)
    words, _ = _cfg_words(cm, 2 * MS, 0.0, 0.0)  # start sample already past at the strobe
    for w, v in enumerate(words):
        loop.write(0x100 + w, v, 6 * MS)
    loop.write(0x100 + 12, 1, 6 * MS)
    assert loop.stats["late_loads"] == 1 and loop.chans[0]["model"].start_sample == 6 * MS
    loop.write(0x002, 0x80000000, 7 * MS)  # SOFT_RESET
    assert loop.chans == {} and loop.ctrl == 0 and loop.ch_enabled == 0


def test_closed_loop_run_resumes_from_its_pickle(sim, glsc, tmp_path):
    """The long closed-loop runs save the whole machine (run_carrier save=) and go on with resume_carrier: the
    resumed run reaches the same state, cycle for cycle, as an uninterrupted one (SDRAM image: main RAM, the L2,
    the capture-buffer view, the live stream and correlator)."""
    build = devpaths.build_root() / "carrier_live48_sdram"
    fw = devpaths.build_root() / "carrier_gnss_live48_sdram" / "gnss.bin"
    if not (build / "csr.csv").exists() or not fw.exists():
        pytest.skip("carrier_live48_sdram / its firmware not built on this machine")
    save = tmp_path / "run.pkl"
    a = sim.run_carrier(build, fw, glsc, seconds=0.03, save=save, save_every_s=1e9)  # saved at its end
    assert a["result"] == "cycle budget" and save.exists()
    b = sim.resume_carrier(save, seconds=0.06)
    c = sim.run_carrier(build, fw, glsc, seconds=0.06)
    assert b["resumed"] == 1
    for k in ("sim_cycles", "instructions", "cache", "milestones_cycles", "uart_bytes", "peripherals"):
        assert b[k] == c[k], k


# ------------------------------------------------------------------ the engine channel (ENGINE=mcu firmware)
def _em_frame(typ: int, payload: bytes) -> bytes:
    """firmware/lib/engine/engine_msg.c em_frame: A5 5A, type, length, payload, CRC-16/CCITT-FALSE little-endian."""
    import binascii

    body = bytes([typ, len(payload) & 0xFF, len(payload) >> 8]) + payload
    crc = binascii.crc_hqx(body, 0xFFFF)
    return b"\xa5\x5a" + body + bytes([crc & 0xFF, crc >> 8])


def test_engine_channel_has_the_stm32_engine(sim, tmp_path, mingw_gcc):
    """The link's engine channel in the model: without attach_engine present and silent; with it, the STM32's engine
    (firmware/stm32/host/engine_host.py) says HELLO when it starts and answers the receiver's HELLO through
    uart_eng_rxtx / rxpop / status; the model still pickles (a resumed run starts a new engine)."""
    import pickle

    (tmp_path / "csr.csv").write_text("csr_register,uart_eng_rxtx,0xf0001040,1,rw\n"
                                      "csr_register,uart_eng_rxpop,0xf0001044,1,rw\n"
                                      "csr_register,uart_eng_status,0xf0001048,1,ro\n", encoding="utf-8")
    rxtx, pop, status = 0xF0001040, 0xF0001044, 0xF0001048
    soc = sim.SocModel(tmp_path)
    assert soc.csr_read(status) == 0b1010  # txfull 0, rxempty 1, peer_erxrdy 0, erxrdy 1

    def drain() -> bytes:
        got = bytearray()
        while not soc.csr_read(status) & 2:
            got.append(soc.csr_read(rxtx))
            soc.csr_write(pop, 1)
        return bytes(got)

    soc.attach_engine()
    e_hello = _em_frame(0x81, bytes([2, 1]))  # EM_E_HELLO: version 2, role engine
    assert soc.csr_read(status) & 0b1101 == 0b1100  # peer_erxrdy, erxrdy, never full
    assert drain() == e_hello
    for b in _em_frame(0x01, bytes([2, 0])):  # the receiver's HELLO (role 0: it gets the engine's HELLO alone)
        soc.csr_write(rxtx, b)
    assert drain() == e_hello
    assert soc.eng_stats == {"to_engine": 9, "from_engine": 18, "nmea_bytes": 0, "starts": 1}
    back = pickle.loads(pickle.dumps(soc))
    assert back.eng is None and back.eng_on


# ------------------------------------------------------------------ the channel cap (gnss_cfg.h)
def _limit_compiles(n: int, sdram: bool) -> bool:
    src = '#include "gnss_cfg.h"\nint x = GNSS_TRACK_MAX_LIMIT;\n'
    args = [str(RV_GCC), "-march=rv32im", "-mabi=ilp32", "-E", "-x", "c", "-", f"-I{GNSS}",
            f"-DGNSS_TRACK_MAX={n}", "-DGNSS_MAX_CH=10", "-DGNSS_HARNESS=0"] + (["-DGNSS_CODE_IN_SDRAM=1"] if sdram else [])
    r = subprocess.run(args, input=src, capture_output=True, text=True)
    return r.returncode == 0


@pytest.mark.skipif(not RV_GCC.exists(), reason="RISC-V cross compiler not installed (RISCV_GCC_DIR)")
def test_track_max_guard_depends_on_the_image():
    cfg = (GNSS / "gnss_cfg.h").read_text(encoding="utf-8")
    m = re.search(r"#if defined\(GNSS_CODE_IN_SDRAM\) && GNSS_CODE_IN_SDRAM\n#define GNSS_TRACK_MAX_LIMIT (\d+)\n#else\n"
                  r"#define GNSS_TRACK_MAX_LIMIT 7\n#endif", cfg)
    assert m, "the GNSS_TRACK_MAX_LIMIT block"
    sdram_limit = int(m.group(1))
    assert 7 <= sdram_limit <= 10
    # default 6; XIP: 1..7; SDRAM: 1..limit; never above GNSS_MAX_CH
    assert re.search(r"#ifndef GNSS_TRACK_MAX\n#define GNSS_TRACK_MAX 6\n#endif", cfg)
    assert _limit_compiles(7, False) and not _limit_compiles(8, False)
    assert _limit_compiles(sdram_limit, True) and not _limit_compiles(sdram_limit + 1, True)
    assert not _limit_compiles(11, True) and not _limit_compiles(0, True)


def test_primary_image_tracks_eight_by_default():
    """With the solve on the STM32 the primary image (ENGINE=mcu, SDRAM) has the SDRAM limit as its
    default -- 8 channels at 59-61 % CPU in the closed-loop model; every other image keeps 6."""
    mk = (GNSS / "Makefile").read_text(encoding="utf-8")
    assert "TRACK_MAX ?= $(if $(and $(filter mcu,$(ENGINE)),$(filter 0,$(XIP))),8,6)" in mk
    assert "-DGNSS_TRACK_MAX=$(TRACK_MAX)" in mk


def test_makefile_passes_the_sdram_flag_only_for_sdram_builds():
    mk = (GNSS / "Makefile").read_text(encoding="utf-8")
    assert "$(if $(filter 0,$(XIP)),-DGNSS_CODE_IN_SDRAM=1)" in mk
    assert re.search(r"XIP\s+:= \$\(if \$\(filter linker\.ld,\$\(LDSCRIPT\)\),1,0\)", mk)


def test_the_interrupt_path_calls_nothing_outside_block_ram():
    """firmware/gnss/check_ramtext.py on every built image: a call from block RAM into the slow memory costs a cache
    line refill (377 cycles from the SPI flash) on every tick.  The Makefile runs the same check after each link and
    deletes an image that fails it."""
    elfs = sorted(devpaths.build_root().glob("carrier_gnss_*/gnss.elf"))
    objdump = devpaths.riscv_gcc_bin() / "riscv-none-elf-objdump.exe"
    make = (GNSS / "Makefile").read_text(encoding="utf-8")
    assert "$(PYTHON) check_ramtext.py $(TARGET_PREFIX)objdump $@ || (rm -f $@; exit 1)" in make
    if not elfs or not objdump.exists():
        pytest.skip(f"carrier firmware not built in {devpaths.build_root()}, or RISC-V objdump not installed (RISCV_GCC_DIR)")
    check = _load("check_ramtext", GNSS / "check_ramtext.py").check
    assert {str(e): check(str(objdump), str(e)) for e in elfs} == {str(e): [] for e in elfs}
