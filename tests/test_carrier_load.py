"""scripts/carrier_load.py (J-Link + openFPGALoader programming of the carrier), against a stubbed
subprocess: the exact openFPGALoader command lines, the carrier flash map offsets, --dry-run, and every
refusal (another board's bitstream, FW-9 / timing, another flash layout, firmware of another SoC build,
images that do not fit).  Nothing here touches a probe or a board.
"""

from __future__ import annotations

import importlib.util
import json
import struct
import sys
import zlib
from pathlib import Path

import pytest

from glonass import boards

REPO = Path(__file__).resolve().parents[1]
CARRIER = boards.CARRIER
IDENT = "GLONASS-L1 LiteX SoC on carrier live sram48k seed 1 2026-10-26 17:55:20"


@pytest.fixture()
def cl(monkeypatch):
    spec = importlib.util.spec_from_file_location("carrier_load_test", REPO / "scripts" / "carrier_load.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules["carrier_load_test"] = mod
    spec.loader.exec_module(mod)
    calls = []

    class Done:
        def __init__(self, rc):
            self.returncode = rc

    def fake_run(cmd, env=None, **kw):
        calls.append(list(cmd))
        # the tool's DLLs: the OSS CAD Suite's bin AND lib on PATH (gateware/build.py setup_toolchain)
        ocs = mod.devpaths.oss_cad_suite()
        assert env["PATH"].split(mod.os.pathsep)[:2] == [str(ocs / "bin"), str(ocs / "lib")]
        return Done(mod._next_rc.pop(0) if mod._next_rc else 0)

    mod._next_rc = []
    mod.calls = calls
    monkeypatch.setattr(mod.subprocess, "run", fake_run)
    # FW-9 / timing of a real build are tests/test_fw9_clocks.py's and test_soc_build.py's business: pass here
    monkeypatch.setattr(mod.soc_build, "check_bitstream", lambda bit, board="carrier": [])
    monkeypatch.setattr(mod, "confirm", lambda what, yes: True)
    return mod


def _soc(tmp_path: Path, board: str = "carrier", bios_offset: int = 0x0C0000, fw_offset: int = 0x0D0000,
         bit_bytes: int = 700_000, sdram: bool = False) -> Path:
    """A fake SoC build: the XIP SoC, or with ``sdram`` the SDRAM SoC (BIOS in the flash + main RAM)."""
    soc = tmp_path / f"{board}_live" / ("sdram" if sdram else "xip")
    (soc / "gateware").mkdir(parents=True)
    (soc / "software" / "bios").mkdir(parents=True)
    rows = [f"constant,config_identifier,{IDENT},,",
            "memory_region,spiflash,0x02000000,2097152,cached",
            f"memory_region,rom,0x{0x02000000 + bios_offset:08x},65536,cached+linker",
            f"constant,glonass_xip_bios_offset,{bios_offset},,", "constant,glonass_xip_bios_max,65536,,",
            f"constant,glonass_xip_fw_offset,{fw_offset},,", "constant,glonass_xip_fw_max,262144,,"]
    if board:
        rows.insert(0, f"constant,glonass_board,{board},,")
    if sdram:
        rows.append("memory_region,main_ram,0x40000000,33554432,cached")
    (soc / "csr.csv").write_text("\n".join(rows) + "\n", encoding="utf-8")
    (soc / "gateware" / "glonass_soc.bit").write_bytes(b"\xff" * bit_bytes)
    (soc / "software" / "bios" / "bios.bin").write_bytes(b"\x13" * 24_124)
    return soc


def _fw(tmp_path: Path, ident: str = IDENT, size: int = 119_128, xip: bool = True, engine: str | None = None) -> Path:
    fw = tmp_path / "gnss" / "gnss.bin"
    fw.parent.mkdir(parents=True, exist_ok=True)
    fw.write_bytes(bytes(range(256)) * (size // 256) + b"\0" * (size % 256))
    (tmp_path / "gnss" / "gnss.bin.soc").write_text(f"identifier={ident}\nxip={int(xip)}\napp=gnss\nharness=0\n"
                                                   + (f"engine={engine}\n" if engine else ""), encoding="utf-8")
    return fw


def _ofl(cmd):
    return Path(cmd[0]).name.lower().startswith("openfpgaloader")


# --------------------------------------------------------------------------------------------- commands
def test_detect_and_sram_commands(cl, tmp_path):
    assert cl.main(["detect"]) == 0
    soc = _soc(tmp_path)
    bit = soc / "gateware" / "glonass_soc.bit"
    assert cl.main(["--cable", "jlink_base", "--freq", "1000000", "sram", "--bit", str(bit)]) == 0
    d, s = cl.calls
    assert _ofl(d) and d[1:] == ["-c", "jlink", "--freq", "2000000", "--detect"]
    assert s[1:] == ["-c", "jlink_base", "--freq", "1000000", "-m", str(bit.resolve())]
    assert cl.main(["detect", "--flash"]) == 0 and cl.calls[-1][-2:] == ["--detect", "-f"]


def test_cable_must_be_a_jlink(cl):
    with pytest.raises(SystemExit, match="jlink"):
        cl.main(["--cable", "ft2232", "detect"])
    assert {c for c, _, _ in CARRIER.programmer.cables} == {"jlink", "jlink_base"}


def test_full_flash_writes_the_carrier_map(cl, tmp_path):
    soc, fw = _soc(tmp_path), _fw(tmp_path)
    assert cl.main(["--yes", "flash", "--soc", str(soc), "--fw", str(fw)]) == 0
    assert len(cl.calls) == 3
    offs = [c[c.index("-o") + 1] for c in cl.calls]
    assert offs == ["0x000000", "0x0C0000", "0x0D0000"] == [f"0x{CARRIER.flash.region(r).offset:06X}"
                                                             for r in ("bitstream", "bios", "firmware")]
    for c in cl.calls:
        assert _ofl(c) and c[1:5] == ["-c", "jlink", "--freq", "2000000"] and "-f" in c and "--verify" in c
    assert cl.calls[0][5:] == ["-f", "-o", "0x000000", "--verify", "--skip-reset",
                               str(soc / "gateware" / "glonass_soc.bit")]  # a .bit: openFPGALoader parses it
    assert cl.calls[1][5:] == ["-f", "-o", "0x0C0000", "--verify", "--file-type", "bin", "--skip-reset",
                               str(soc / "software" / "bios" / "bios.bin")]
    assert cl.calls[2][5:-1] == ["-f", "-o", "0x0D0000", "--verify", "--file-type", "bin"]
    # only the last write reconfigures the FPGA from the flash
    assert ["--skip-reset" in c for c in cl.calls] == [True, True, False]
    # the firmware region gets the LiteX flash-boot image: <u32 len><u32 crc32><image>
    img = Path(cl.calls[2][-1]).read_bytes()
    data = fw.read_bytes()
    assert img[8:] == data and struct.unpack("<II", img[:8]) == (len(data), zlib.crc32(data) & 0xFFFFFFFF)
    rec = json.loads((soc / cl.FLASHED_JSON).read_text(encoding="utf-8"))
    assert rec["board"] == "carrier" and rec["identifier"] == IDENT
    assert [rec["regions"][r]["offset"] for r in ("bitstream", "bios", "firmware")] == offs


def test_dry_run_runs_nothing_and_records_nothing(cl, tmp_path, capsys):
    soc, fw = _soc(tmp_path), _fw(tmp_path)
    assert cl.main(["--dry-run", "flash", "--soc", str(soc), "--fw", str(fw)]) == 0
    assert cl.calls == [] and not (soc / cl.FLASHED_JSON).exists()
    out = capsys.readouterr().out
    assert out.count("$ ") == 3 and "-o 0x0D0000" in out and "--skip-reset" in out


def test_region_subsets_and_the_scenario(cl, tmp_path):
    soc, fw = _soc(tmp_path), _fw(tmp_path)
    assert cl.main(["--yes", "flash", "--soc", str(soc), "--fw", str(fw), "--regions", "firmware"]) == 0
    assert len(cl.calls) == 1 and "-o" in cl.calls[0] and cl.calls[0][cl.calls[0].index("-o") + 1] == "0x0D0000"
    assert "--skip-reset" not in cl.calls[0]
    cl.calls.clear()
    scn = tmp_path / "s.glsc"
    scn.write_bytes(b"GLSC" + bytes(1000))
    assert cl.main(["--yes", "flash", "--soc", str(soc), "--regions", "scenario", "--scenario", str(scn)]) == 0
    assert cl.calls[0][cl.calls[0].index("-o") + 1] == "0x110000"
    cl.calls.clear()
    # a bitstream alone (the self-test image): the bitstream region only
    bit = soc / "gateware" / "glonass_soc.bit"
    assert cl.main(["--yes", "flash", "--bit", str(bit)]) == 0
    assert len(cl.calls) == 1 and cl.calls[0][cl.calls[0].index("-o") + 1] == "0x000000"


def test_dump_reads_a_whole_region(cl, tmp_path):
    out = tmp_path / "bios.bin"
    assert cl.main(["dump", "--region", "bios", "--out", str(out)]) == 0
    c = cl.calls[0]
    assert c[c.index("--dump-flash") + 1:] == ["-o", "0x0C0000", "--file-size", "65536", str(out.resolve())]


def test_a_failing_write_stops_the_rest(cl, tmp_path):
    soc, fw = _soc(tmp_path), _fw(tmp_path)
    cl._next_rc = [0, 1]
    assert cl.main(["--yes", "flash", "--soc", str(soc), "--fw", str(fw)]) == 1
    assert len(cl.calls) == 2 and not (soc / cl.FLASHED_JSON).exists()


def test_no_confirmation_writes_nothing(cl, tmp_path, monkeypatch):
    soc, fw = _soc(tmp_path), _fw(tmp_path)
    monkeypatch.setattr(cl, "confirm", lambda what, yes: False)
    assert cl.main(["flash", "--soc", str(soc), "--fw", str(fw)]) == 1 and cl.calls == []


# --------------------------------------------------------------------------------------------- refusals
def test_refuses_another_boards_bitstream(cl, tmp_path, capsys):
    other = _soc(tmp_path, board="another_board")
    assert cl.main(["sram", "--bit", str(other / "gateware" / "glonass_soc.bit")]) == 2
    assert cl.calls == [] and "built for board 'another_board'" in capsys.readouterr().out
    # a build that does not say which board it is for is refused too
    unknown = _soc(tmp_path, board="")
    assert cl.main(["sram", "--bit", str(unknown / "gateware" / "glonass_soc.bit")]) == 2
    assert cl.calls == [] and "not recognisably a carrier build" in capsys.readouterr().out


def test_refuses_what_the_fw9_timing_check_refuses(cl, tmp_path, monkeypatch, capsys):
    soc, fw = _soc(tmp_path), _fw(tmp_path)
    seen = []

    def check(bit, board="carrier"):
        seen.append(board)
        return ["FW-9 gate FAILED for x"]

    monkeypatch.setattr(cl.soc_build, "check_bitstream", check)
    assert cl.main(["--yes", "flash", "--soc", str(soc), "--fw", str(fw)]) == 2
    assert cl.calls == [] and seen == ["carrier"] and "FW-9 gate FAILED" in capsys.readouterr().out


def test_the_selftest_image_is_checked_as_its_own_fw9_board(cl, tmp_path, monkeypatch):
    st = tmp_path / "carrier_selftest"
    (st / "gateware").mkdir(parents=True)
    (st / "board.txt").write_text("carrier\n", encoding="utf-8")
    bit = st / "gateware" / "carrier_selftest.bit"
    bit.write_bytes(b"\xff" * 582_369)
    seen = []
    monkeypatch.setattr(cl.soc_build, "check_bitstream", lambda b, board="carrier": seen.append(board) or [])
    assert cl.main(["sram", "--bit", str(bit)]) == 0 and seen == ["carrier_selftest"]


def test_refuses_another_flash_layout(cl, tmp_path, capsys):
    soc, fw = _soc(tmp_path, bios_offset=0x180000, fw_offset=0x200000), _fw(tmp_path)
    assert cl.main(["--yes", "flash", "--soc", str(soc), "--fw", str(fw)]) == 2
    assert cl.calls == [] and "the carrier map says 0x0C0000" in capsys.readouterr().out


def test_refuses_firmware_of_another_soc_build_or_not_xip(cl, tmp_path, capsys):
    soc = _soc(tmp_path)
    assert cl.main(["--yes", "flash", "--soc", str(soc), "--fw", str(_fw(tmp_path, ident="another SoC"))]) == 2
    assert "built for SoC 'another SoC'" in capsys.readouterr().out
    assert cl.main(["--yes", "flash", "--soc", str(soc), "--fw", str(_fw(tmp_path, xip=False))]) == 2
    assert "xip=1" in capsys.readouterr().out and cl.calls == []


def test_the_sdram_soc_takes_its_own_firmware(cl, tmp_path, capsys):
    """soc.py --main-ram sdram: the same map and regions as the XIP SoC (the BIOS executes in
    place and copies the firmware into the SDRAM); its firmware says xip=0 (linker_sdram.ld), and the two
    kinds of firmware are never crossed."""
    soc = _soc(tmp_path, sdram=True)
    assert cl.soc_kind(soc) == "sdram" and cl.soc_kind(_soc(tmp_path)) == "xip"
    assert cl.main(["--yes", "flash", "--soc", str(soc), "--fw", str(_fw(tmp_path, xip=False))]) == 0
    assert [c[c.index("-o") + 1] for c in cl.calls] == ["0x000000", "0x0C0000", "0x0D0000"]
    assert json.loads((soc / cl.FLASHED_JSON).read_text(encoding="utf-8"))["kind"] == "sdram"
    cl.calls.clear()
    assert cl.main(["--yes", "flash", "--soc", str(soc), "--fw", str(_fw(tmp_path, xip=True))]) == 2
    assert "needs xip=0" in capsys.readouterr().out and cl.calls == []
    # the bram self-test SoC has no BIOS in the flash at all
    bram = _soc(tmp_path / "bram", bios_offset=0)
    (bram / "csr.csv").write_text((bram / "csr.csv").read_text(encoding="utf-8").replace(
        "memory_region,rom,0x02000000", "memory_region,rom,0x00000000"), encoding="utf-8")
    assert cl.soc_kind(bram) is None
    assert cl.main(["--yes", "flash", "--soc", str(bram), "--fw", str(_fw(tmp_path))]) == 2
    assert "no BIOS in the flash" in capsys.readouterr().out and cl.calls == []


def test_refuses_images_that_do_not_fit(cl, tmp_path, capsys):
    big = _soc(tmp_path, bit_bytes=CARRIER.flash.region("bitstream").size + 1)
    assert cl.main(["sram", "--bit", str(big / "gateware" / "glonass_soc.bit")]) == 2
    assert "more than the bitstream region" in capsys.readouterr().out
    soc = _soc(tmp_path / "b")
    fw = _fw(tmp_path / "b", size=CARRIER.flash.region("firmware").size)  # + 8 header bytes > the slot
    assert cl.main(["--yes", "flash", "--soc", str(soc), "--fw", str(fw), "--regions", "firmware"]) == 2
    assert "firmware slot is 0x40000" in capsys.readouterr().out
    scn = tmp_path / "x.glsc"
    scn.write_bytes(b"NOPE" + bytes(16))
    assert cl.main(["--yes", "flash", "--soc", str(soc), "--regions", "scenario", "--scenario", str(scn)]) == 2
    assert "not a GLSC" in capsys.readouterr().out and cl.calls == []


def test_an_engine_on_the_stm32_needs_the_engine_channel(cl, tmp_path, capsys):
    """Firmware built ENGINE=mcu / shadow (the position engine on the STM32) runs only on a SoC whose STM32 link has the
    engine channel (link v2: uart_eng_rxtx in csr.csv); ENGINE=local runs anywhere."""
    soc = _soc(tmp_path, sdram=True)
    for engine in ("mcu", "shadow"):
        assert cl.main(["--yes", "flash", "--soc", str(soc), "--fw", str(_fw(tmp_path, xip=False, engine=engine))]) == 2
        assert "no engine channel" in capsys.readouterr().out and cl.calls == []
    assert cl.main(["--yes", "flash", "--soc", str(soc), "--fw", str(_fw(tmp_path, xip=False, engine="local"))]) == 0
    cl.calls.clear()
    with open(soc / "csr.csv", "a", encoding="utf-8") as f:
        f.write("csr_register,uart_eng_rxtx,0xf0001040,1,rw\n")
    assert cl.main(["--yes", "flash", "--soc", str(soc), "--fw", str(_fw(tmp_path, xip=False, engine="mcu"))]) == 0


def test_flash_needs_a_build_for_the_xip_regions(cl, tmp_path):
    soc = _soc(tmp_path)
    with pytest.raises(SystemExit):
        cl.main(["flash"])
    assert cl.main(["--yes", "flash", "--bit", str(soc / "gateware" / "glonass_soc.bit"), "--regions", "bios"]) == 2
    assert cl.main(["--yes", "flash", "--soc", str(soc), "--regions", "firmware"]) == 2  # no --fw
    assert cl.main(["--yes", "flash", "--soc", str(soc), "--regions", "everything"]) == 2
    assert cl.calls == []


# ---------------------------------------------------------------------------- --backend segger
def _sim(cl, monkeypatch, **kw):
    """A simulated board behind the J-Link (tests/test_ecp5_jtag.py), in place of SEGGER's library."""
    from test_ecp5_jtag import Clock, SimEcp5, SimFlash

    from glonass import ecp5_jtag
    monkeypatch.setattr(ecp5_jtag, "time", Clock())  # the driver's waits don't depend on this PC's load
    sim = SimEcp5(SimFlash(**{k: v for k, v in kw.items() if k != "vtref"}), vtref=kw.get("vtref", 3341))
    monkeypatch.setattr(cl, "segger_probe", lambda args: sim)
    return sim


def _small_soc(tmp_path):
    """The fake SoC with an 8 KiB bitstream that the simulated FPGA boots (the preamble in its first bytes)."""
    soc = _soc(tmp_path)
    bit = b"\xff\x00LSCC header\x00\xff\xff\xff\xbd\xb3" + bytes((i * 13) & 0xFF for i in range(8192))
    (soc / "gateware" / "glonass_soc.bit").write_bytes(bit)
    return soc, bit


def test_segger_backend_writes_the_carrier_map_and_boots(cl, tmp_path, monkeypatch, capsys):
    sim = _sim(cl, monkeypatch)
    soc, bit = _small_soc(tmp_path)
    fw = _fw(tmp_path, size=4096)
    assert cl.main(["--backend", "segger", "--yes", "flash", "--soc", str(soc), "--fw", str(fw)]) == 0
    assert cl.calls == []  # no openFPGALoader
    mem = sim.flash.mem
    img = (soc / "carrier_flash" / "firmware.img").read_bytes()
    bios = (soc / "software" / "bios" / "bios.bin").read_bytes()
    for name, data in (("bitstream", bit), ("bios", bios), ("firmware", img)):
        off = CARRIER.flash.region(name).offset
        assert mem[off:off + len(data)] == data, name
    assert sim.done and sim.closed and sim.flash.ignored == 0
    rec = json.loads((soc / cl.FLASHED_JSON).read_text(encoding="utf-8"))
    assert rec["backend"] == "segger" and list(rec["regions"]) == ["bitstream", "bios", "firmware"]
    out = capsys.readouterr().out
    assert "VTref 3.341 V" in out and "loaded itself from the flash" in out


def test_segger_detect_reads_both_ids(cl, monkeypatch, capsys):
    _sim(cl, monkeypatch)
    assert cl.main(["--backend", "segger", "detect", "--flash"]) == 0
    out = capsys.readouterr().out
    assert "IDCODE 0x41111043 (LFE5U-25F, as expected)" in out and "JEDEC ID EF 40 15" in out
    assert "first 256 B blank" in out and "no DONE after the refresh" in out  # a blank flash boots nothing


def test_segger_sram_load(cl, tmp_path, monkeypatch, capsys):
    sim = _sim(cl, monkeypatch)
    soc, bit = _small_soc(tmp_path)
    assert cl.main(["--backend", "segger", "sram", "--bit", str(soc / "gateware" / "glonass_soc.bit")]) == 0
    assert sim.loaded == bit and sim.done and "SRAM loaded" in capsys.readouterr().out


def test_segger_needs_the_target_voltage(cl, monkeypatch):
    sim = _sim(cl, monkeypatch, vtref=40)
    with pytest.raises(SystemExit, match="VTref 0.040 V"):
        cl.main(["--backend", "segger", "detect"])
    assert sim.closed


def test_segger_refuses_another_flash_chip_before_erasing(cl, tmp_path, monkeypatch):
    sim = _sim(cl, monkeypatch, jedec=0xEF4016)
    soc, _ = _small_soc(tmp_path)
    assert cl.main(["--backend", "segger", "--yes", "flash", "--bit", str(soc / "gateware" / "glonass_soc.bit")]) == 3
    assert sim.flash.log == [] and not (soc / cl.FLASHED_JSON).exists()


def test_segger_dry_run_opens_no_probe(cl, tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(cl, "segger_probe", lambda args: pytest.fail("the dry run opened the probe"))
    soc, fw = _soc(tmp_path), _fw(tmp_path)
    assert cl.main(["--backend", "segger", "--dry-run", "flash", "--soc", str(soc), "--fw", str(fw)]) == 0
    assert cl.main(["--backend", "segger", "--dry-run", "detect", "--flash"]) == 0
    out = capsys.readouterr().out
    assert "(dry run) bitstream: erase" in out and "(dry run) firmware: erase" in out and cl.calls == []


def test_segger_dump_reads_a_region_back(cl, tmp_path, monkeypatch):
    sim = _sim(cl, monkeypatch)
    off = CARRIER.flash.region("bios").offset
    sim.flash.mem[off:off + 5] = b"BIOS!"
    out = tmp_path / "bios.bin"
    assert cl.main(["--backend", "segger", "dump", "--region", "bios", "--out", str(out)]) == 0
    data = out.read_bytes()
    assert len(data) == CARRIER.flash.region("bios").size and data[:5] == b"BIOS!"
