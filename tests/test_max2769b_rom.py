"""The generated Verilog ROM header must never drift from the Python register authority.

``gateware/rtl/max2769b_regs.vh`` is produced by ``gateware/tools/gen_max2769b_rom.py`` from
``glonass/max2769b.py``. These tests regenerate it into a temporary file and require the
committed copy to be byte-identical, then parse the committed copy and check every value
against the authority and against the pinned golden words. If the datasheet-driven Python
changes, the committed header must be regenerated or this fails; if someone hand-edits the
header, this fails.

The last test compiles and runs the RTL testbench under Icarus Verilog when it is available
(on PATH, or via ``OSS_CAD_SUITE``), and is skipped otherwise.
"""

from __future__ import annotations

import importlib.util
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

from glonass import devpaths
from glonass import max2769b as m

REPO = Path(__file__).resolve().parents[1]
GENERATOR = REPO / "gateware" / "tools" / "gen_max2769b_rom.py"
VH = REPO / "gateware" / "rtl" / "max2769b_regs.vh"
RTL = REPO / "gateware" / "rtl" / "max2769b_spi.v"
TB = REPO / "gateware" / "sim" / "tb_max2769b_spi.v"

# The exact wire frames, (word << 4) | addr, pinned so the ROM cannot change silently.
# Words from tests/test_max2769b.py::TestWriteOrder::test_golden_words; addresses Table 5 p.18.
GOLDEN_FRAMES = [0xA29B80D0, 0x855028C1, 0x9EC00003, 0x00A60084, 0x70000705, 0xEAFF1DC2, 0x80000006, 0x10061B27]
GOLDEN_WRITES = [
    (0b0000, 0xA29B80D),  # CONF1
    (0b0001, 0x855028C),  # CONF2
    (0b0011, 0x9EC0000),  # PLLCONF
    (0b0100, 0x00A6008),  # DIV
    (0b0101, 0x7000070),  # FDIV
    (0b0010, 0xEAFF1DC),  # CONF3: power-on value (Table 6 p.19; FW-10) + PGAQEN D12
    (0b0110, 0x8000000),  # STRM, power-on value
    (0b0111, 0x10061B2),  # CLK, power-on value
]
N_WRITES = 8  # FW-10: every functional register, never TEST1 / TEST2


def _load_generator():
    spec = importlib.util.spec_from_file_location("gen_max2769b_rom", GENERATOR)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


@pytest.fixture(scope="module")
def gen():
    return _load_generator()


_LOCALPARAM = re.compile(
    r"^localparam\s+(?:integer\s+)?(?:\[\d+:\d+\]\s+)?(\w+)\s*=\s*(.+?);\s*$", re.MULTILINE
)
_SIZED = re.compile(r"^(\d+)'([hbd])([0-9A-Fa-f_]+)$")


def _parse_localparams(text: str) -> dict[str, int]:
    """Resolve every scalar localparam (sized literals, integers, aliases) to an int."""
    values: dict[str, int] = {}
    for name, rhs in _LOCALPARAM.findall(text):
        rhs = rhs.strip()
        if rhs.startswith("{"):
            continue  # concatenations are checked structurally elsewhere
        sized = _SIZED.match(rhs)
        if sized:
            width, base, digits = sized.groups()
            value = int(digits.replace("_", ""), {"h": 16, "b": 2, "d": 10}[base])
            assert value < (1 << int(width)), f"{name}: {rhs} does not fit its width"
            values[name] = value
        elif rhs.isdigit():
            values[name] = int(rhs)
        elif rhs in values:
            values[name] = values[rhs]  # alias
        else:
            raise AssertionError(f"unparsed localparam {name} = {rhs}")
    return values


@pytest.fixture(scope="module")
def committed_text() -> str:
    assert VH.is_file(), f"{VH} missing -- run python {GENERATOR.relative_to(REPO)}"
    return VH.read_text(encoding="ascii")


@pytest.fixture(scope="module")
def params(committed_text) -> dict[str, int]:
    return _parse_localparams(committed_text)


class TestNoDrift:
    def test_committed_header_is_byte_identical_to_a_fresh_generation(self, gen, tmp_path):
        fresh_path = tmp_path / "max2769b_regs.vh"
        gen.write(fresh_path)
        fresh = fresh_path.read_bytes()
        assert VH.is_file(), f"{VH} missing -- run python {GENERATOR.relative_to(REPO)}"
        committed = VH.read_bytes()
        if committed != fresh and committed.replace(b"\r\n", b"\n") == fresh:
            pytest.fail(
                "max2769b_regs.vh differs from the generator only in line endings (CRLF). The "
                "generator writes LF and gateware/.gitattributes pins *.vh to LF; regenerate "
                "with `python gateware/tools/gen_max2769b_rom.py` and re-add the file."
            )
        assert committed == fresh, (
            "gateware/rtl/max2769b_regs.vh is stale or hand-edited -- regenerate with "
            "`python gateware/tools/gen_max2769b_rom.py`"
        )

    def test_check_mode_agrees(self, gen, capsys):
        assert gen.main(["--check"]) == 0
        assert gen.check(VH)

    def test_check_mode_detects_a_stale_file(self, gen, tmp_path):
        path = tmp_path / "stale.vh"
        gen.write(path)
        data = bytearray(path.read_bytes())
        # flip one hex digit inside the CONF1 word
        idx = data.index(b"28'hA29B80D")
        data[idx + 4 : idx + 5] = b"B"
        path.write_bytes(bytes(data))
        assert gen.main(["--check", "-o", str(path)]) == 1
        assert gen.main(["--check", "-o", str(tmp_path / "missing.vh")]) == 1

    def test_generation_is_deterministic_ascii_lf(self, gen):
        a = gen.render_bytes()
        b = gen.render_bytes()
        assert a == b
        assert b"\r" not in a
        a.decode("ascii")  # raises on any non-ASCII byte
        assert a.endswith(b"\n")

    def test_gitattributes_pin_the_header_to_lf(self):
        """A CRLF checkout (core.autocrlf=true is set on this machine) would break the
        byte-identity test; gateware/.gitattributes prevents it."""
        attrs = (REPO / "gateware" / ".gitattributes").read_text()
        assert re.search(r"^\*\.vh\s+text\s+eol=lf", attrs, re.MULTILINE)


class TestHeaderContent:
    def test_header_names_generator_and_forbids_hand_edits(self, committed_text):
        head = committed_text.splitlines()[0:6]
        assert "GENERATED" in head[0] and "DO NOT HAND-EDIT" in head[0]
        assert any("gateware/tools/gen_max2769b_rom.py" in line for line in head)
        assert any("glonass/max2769b.py" in line for line in head)

    def test_header_is_includable_inside_a_module(self, committed_text):
        assert "module" not in committed_text.split("\n", 1)[0]
        assert not re.search(r"^\s*module\b", committed_text, re.MULTILINE)
        assert not re.search(r"^\s*(parameter|reg|wire|assign)\b", committed_text, re.MULTILINE)

    def test_counts_and_widths(self, params):
        assert params["MAX2769B_NUM_WRITES"] == N_WRITES == len(m.design_configuration().as_writes())
        assert params["MAX2769B_FRAME_BITS"] == m.SERIAL_FRAME_BITS == 32
        assert params["MAX2769B_DATA_BITS"] == m.SERIAL_DATA_BITS == 28
        assert params["MAX2769B_ADDR_BITS"] == m.SERIAL_ADDR_BITS == 4

    def test_every_write_matches_the_authority(self, params):
        cfg = m.design_configuration()
        for i, ((addr, word), frame) in enumerate(zip(cfg.as_writes(), cfg.as_frames())):
            assert params[f"MAX2769B_ADDR_{i}"] == addr
            assert params[f"MAX2769B_WORD_{i}"] == word
            assert params[f"MAX2769B_FRAME_{i}"] == frame

    def test_frames_are_word_then_address(self, params):
        for i in range(N_WRITES):
            addr = params[f"MAX2769B_ADDR_{i}"]
            word = params[f"MAX2769B_WORD_{i}"]
            frame = params[f"MAX2769B_FRAME_{i}"]
            assert frame == (word << 4) | addr == m.serial_frame(addr, word)
            # bit 31 of the frame is D27, sent first (p.17); bits 3:0 are A3:A0, sent last
            assert (frame >> 4) == word
            assert frame & 0xF == addr

    def test_golden_frames_pinned(self, params):
        assert [params[f"MAX2769B_FRAME_{i}"] for i in range(N_WRITES)] == GOLDEN_FRAMES
        assert [(params[f"MAX2769B_ADDR_{i}"], params[f"MAX2769B_WORD_{i}"]) for i in range(N_WRITES)] == GOLDEN_WRITES

    def test_write_order_and_named_aliases(self, params):
        """CONF1, CONF2, PLLCONF, DIV, FDIV, CONF3, STRM, CLK -- PLLCONF before DIV/FDIV (INT_PLL
        clear first); the three power-on rewrites appended (FW-10)."""
        addrs = [params[f"MAX2769B_ADDR_{i}"] for i in range(N_WRITES)]
        assert addrs == [m.ADDR_CONF1, m.ADDR_CONF2, m.ADDR_PLLCONF, m.ADDR_DIV, m.ADDR_FDIV,
                         m.ADDR_CONF3, m.ADDR_STRM, m.ADDR_CLK]
        assert params["MAX2769B_CONF1"] == params["MAX2769B_WORD_0"]
        assert params["MAX2769B_CONF2"] == params["MAX2769B_WORD_1"]
        assert params["MAX2769B_PLLCONF"] == params["MAX2769B_WORD_2"]
        assert params["MAX2769B_DIV"] == params["MAX2769B_WORD_3"]
        assert params["MAX2769B_FDIV"] == params["MAX2769B_WORD_4"]
        assert params["MAX2769B_CONF3"] == params["MAX2769B_WORD_5"]
        assert params["MAX2769B_STRM"] == params["MAX2769B_WORD_6"]
        assert params["MAX2769B_CLK"] == params["MAX2769B_WORD_7"]

    def test_concatenations_put_write_0_in_the_msbs(self, committed_text):
        frames = re.search(r"localparam \[255:0\] MAX2769B_FRAMES = \{(.+?)\};", committed_text)
        words = re.search(r"localparam \[223:0\] MAX2769B_WORDS = \{(.+?)\};", committed_text)
        addrs = re.search(r"localparam \[31:0\] MAX2769B_ADDRS = \{(.+?)\};", committed_text)
        assert frames and words and addrs
        assert [s.strip() for s in frames.group(1).split(",")] == [f"MAX2769B_FRAME_{i}" for i in range(N_WRITES)]
        assert [s.strip() for s in words.group(1).split(",")] == [f"MAX2769B_WORD_{i}" for i in range(N_WRITES)]
        assert [s.strip() for s in addrs.group(1).split(",")] == [f"MAX2769B_ADDR_{i}" for i in range(N_WRITES)]

    def test_the_three_register_traps_are_fixed_on_the_wire(self, params):
        """FW-3/FW-4/FW-6 as seen by the FPGA ROM rather than by the Python module."""
        conf1 = params["MAX2769B_CONF1"]
        conf2 = params["MAX2769B_CONF2"]
        pll = params["MAX2769B_PLLCONF"]
        assert (conf1 >> m.CONF1_FBW) & 0b11 == m.FBW_9M66 == 0b01  # Table 7 p.19, not Reserved 11
        assert (conf2 >> m.CONF2_IQEN) & 1 == 1  # Table 8 p.20
        assert (pll >> m.PLLCONF_INT_PLL) & 1 == 0  # Table 10 p.22
        assert (pll >> m.PLLCONF_RESERVED_18_14) & 0x1F == 0b10000  # Table 10 p.21
        assert (conf1 >> m.CONF1_LNAMODE) & 0b11 == m.LNAMODE_LNA2_ACTIVE  # FW-2

    def test_sdata_bit_comments_match_frame_bits(self, committed_text):
        """The human-readable bit strings in the comments are the frame_bits() order."""
        cfg = m.design_configuration()
        for i, (addr, word) in enumerate(cfg.as_writes()):
            pattern = rf"// write {i}: .*\n//   SDATA, first bit on the left: ([01 ]+)\n"
            found = re.search(pattern, committed_text)
            assert found, f"bit comment for write {i} missing"
            bits = [int(c) for c in found.group(1).replace(" ", "")]
            assert bits == m.frame_bits(addr, word)


# ----------------------------------------------------------------------------
# RTL simulation (optional: needs Icarus Verilog)
# ----------------------------------------------------------------------------
def _tool_dirs() -> list[Path]:
    dirs = [devpaths.oss_cad_suite() / "bin"]  # OSS_CAD_SUITE, glonass/devpaths.py
    return [d for d in dirs if d.is_dir()]


def _find_tool(name: str) -> tuple[Path | None, dict[str, str]]:
    env = dict(os.environ)
    found = shutil.which(name)
    if found:
        return Path(found), env
    for d in _tool_dirs():
        for candidate in (d / name, d / f"{name}.exe"):
            if candidate.is_file():
                # The OSS CAD Suite DLLs live in ../lib; both must be on PATH on Windows.
                env["PATH"] = os.pathsep.join([str(d), str(d.parent / "lib"), env.get("PATH", "")])
                return candidate, env
    return None, env


def test_rtl_testbench_passes_against_the_generated_rom(tmp_path):
    iverilog, env = _find_tool("iverilog")
    if iverilog is None:
        pytest.skip("iverilog not installed (OSS_CAD_SUITE, or on the PATH)")
    vvp, _ = _find_tool("vvp")
    assert vvp is not None, "iverilog found but vvp is not"

    out = tmp_path / "tb_max2769b_spi.vvp"
    compile_cmd = [
        str(iverilog), "-g2005", "-Wall", "-o", str(out), "-I", str(VH.parent), str(RTL), str(TB),
    ]
    compiled = subprocess.run(compile_cmd, capture_output=True, text=True, env=env)
    assert compiled.returncode == 0, f"iverilog failed:\n{compiled.stdout}\n{compiled.stderr}"
    assert "error" not in compiled.stderr.lower(), compiled.stderr

    ran = subprocess.run([str(vvp), "-n", str(out)], capture_output=True, text=True, env=env, timeout=600)
    assert ran.returncode == 0, ran.stdout + ran.stderr
    lines = [ln for ln in ran.stdout.splitlines() if ln.strip()]
    assert lines, "testbench produced no output"
    assert not any(ln.startswith("FAIL") for ln in lines), ran.stdout
    # vvp appends its own "$finish called at ..." line, so look for the verdict line rather
    # than requiring it to be last.
    assert sum(ln.startswith("PASS tb_max2769b_spi") for ln in lines) == 1, ran.stdout
    # the slave decoded 40 frames (5 sequences of 8) and every one matched the ROM
    assert "frames received 40, bad 0, writes_done 40" in ran.stdout, ran.stdout
