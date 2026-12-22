"""FW-9 enforcement: no gateware clock may put a harmonic in the digitised band.

hardware/FIRMWARE_REQUIRED.md FW-9 says the intended enforcement is "a pytest
that greps the synthesis constraints for 96 vs 100 and the PLL attributes for
the VCO value". This is that test. It needs no FPGA toolchain: it parses text.

Rule (hardware/DESIGN.md "Clocking"): the exclusion window is the MAX2769B
ADC's complex Nyquist zone, 1602 +/- 9.6 MHz = 1592.4 .. 1611.6 MHz. A clock
at f MHz is a jammer if some integer n puts n*f inside the window. The ECP5
PLL VCO counts even though it never leaves the die.

What is checked
  * every FREQUENCY / PERIOD constraint in gateware/boards/*.lpf
  * every EHXPLLL instance under gateware/rtl/: VCO recomputed as
    FREQUENCY_PIN_CLKI / CLKI_DIV * CLKFB_DIV * <feedback-path divider>, plus
    each enabled output = VCO / <its divider>
  * nothing is exactly 100 MHz (100 x 16 = 1600.0); no VCO is 800 MHz
    (800 x 2 = 1600.0); every VCO is inside the EHXPLLL's 400..800 MHz range
  * every frequency with a harmonic in the window is on ALLOWLIST, and each
    ALLOWLIST justification names the offending harmonic(s) correctly
  * gateware/rtl/pll_96.v exists and recomputes to VCO 576 MHz / CLKOP 96 MHz
    with matching FREQUENCY_PIN attributes (so the suite cannot pass
    vacuously)
  * gateware/build.py's gate, which runs on the netlist of every real build:
    what it refuses, and that a LiteX build cannot slip past it

Deterministic: pure text parsing with exact rational arithmetic.
"""

from __future__ import annotations

import math
import re
from dataclasses import dataclass
from fractions import Fraction
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[1]
BOARDS_DIR = REPO_ROOT / "gateware" / "boards"
RTL_DIR = REPO_ROOT / "gateware" / "rtl"
PLL_96 = RTL_DIR / "pll_96.v"

# --------------------------------------------------------------------------
# The rule
# --------------------------------------------------------------------------
WINDOW_LO_MHZ = Fraction("1592.4")  # 1602 - 9.6 : ADC complex Nyquist zone, low edge
WINDOW_HI_MHZ = Fraction("1611.6")  # 1602 + 9.6 : high edge

ECP5_VCO_MIN_MHZ = Fraction(400)  # EHXPLLL legal VCO range (Lattice ECP5 sysCLOCK PLL)
ECP5_VCO_MAX_MHZ = Fraction(800)

# Exact values that FW-9 names as forbidden, independent of the window test.
FORBIDDEN_EXACT_MHZ = {
    Fraction(100): "100 x 16 = 1600.0 MHz -- FW-9: the correlator/SDRAM clock is 96 MHz (19.2 x 5), never 100",
    Fraction(800): "800 x 2 = 1600.0 MHz -- FW-9: the ECP5 PLL VCO must never sit at 800 MHz",
}


@dataclass(frozen=True)
class Allowed:
    """A frequency with a harmonic in the window that the project accepts anyway."""

    harmonics: tuple[int, ...]  # the n for which n*f lands in the window (checked)
    why: str  # written justification (checked non-trivial)
    only_in: str | None = None  # regex on the repo-relative POSIX path; None = anywhere


ALLOWLIST: dict[Fraction, Allowed] = {
    Fraction("19.2"): Allowed(
        harmonics=(83,),
        why=(
            "MAX2769B reference TCXO / CLKOUT_19M2 -- the single clock comb the whole design "
            "is built around (DESIGN.md: one clock domain on the board, one harmonic comb). "
            "19.2 x 83 = 1593.6 MHz sits in the Nyquist zone but outside the occupied band "
            "(1597.55 .. 1605.89 MHz) and aliases to -8.4 MHz at baseband, beyond the "
            "+/-4.83 MHz corner of the 9.66 MHz IF filter (max2769b.py FBW_9M66). It is the "
            "MAX2769B reference itself and is not removable; every derived clock is checked."
        ),
    ),
    Fraction(12): Allowed(
        harmonics=(133, 134),
        why=(
            "FT2232H OSCI feed is forced to exactly 12.000 MHz by its datasheet (FW-9 row 3, "
            "= 96 / 8). 12 x 133 = 1596.0 and 12 x 134 = 1608.0 MHz. hardware/DESIGN.md "
            "\"Clocking\": the carrier's forced clocks are handled by shielding and by the distance "
            "to the RF module, not by frequency choice. Carrier board only."
        ),
        only_in=r"carrier",
    ),
}


def harmonics_in_window(f_mhz: Fraction) -> list[int]:
    """All integers n >= 1 with n*f inside [WINDOW_LO_MHZ, WINDOW_HI_MHZ] (inclusive)."""
    f_mhz = Fraction(f_mhz)
    if f_mhz <= 0:
        raise ValueError(f"frequency must be positive, got {f_mhz}")
    n_lo = max(1, math.ceil(WINDOW_LO_MHZ / f_mhz))
    n_hi = math.floor(WINDOW_HI_MHZ / f_mhz)
    return list(range(n_lo, n_hi + 1))


def fmt_mhz(f: Fraction) -> str:
    return f"{float(f):g} MHz"


# --------------------------------------------------------------------------
# LPF parsing
# --------------------------------------------------------------------------
@dataclass(frozen=True)
class Constraint:
    path: Path
    line_no: int
    text: str
    f_mhz: Fraction

    @property
    def rel(self) -> str:
        return self.path.relative_to(REPO_ROOT).as_posix() if self.path.is_relative_to(REPO_ROOT) else str(self.path)

    def __str__(self) -> str:
        return f"{self.rel}:{self.line_no}: {self.text}  ({fmt_mhz(self.f_mhz)})"


_LPF_COMMENT_RE = re.compile(r"#[^\n]*|//[^\n]*|/\*.*?\*/", re.S)
_LPF_FREQUENCY_RE = re.compile(
    r"""\bFREQUENCY\s+(?:PORT|NET)\s+"?[^"\s;]+"?\s+([0-9]*\.?[0-9]+)\s*(MHz|KHz|Hz)?\s*;""",
    re.I,
)
_LPF_PERIOD_RE = re.compile(
    r"""\bPERIOD\s+(?:PORT|NET)\s+"?[^"\s;]+"?\s+([0-9]*\.?[0-9]+)\s*(ns|ps|us)?\s*;""",
    re.I,
)

_FREQ_UNIT = {"mhz": Fraction(1), "khz": Fraction(1, 1000), "hz": Fraction(1, 1_000_000)}
_PERIOD_UNIT_TO_MHZ = {"ns": Fraction(1000), "ps": Fraction(1_000_000), "us": Fraction(1)}


def _blank_comments(text: str, comment_re: re.Pattern[str]) -> str:
    """Replace comments with spaces, keeping newlines so line numbers survive."""
    return comment_re.sub(lambda m: re.sub(r"[^\n]", " ", m.group(0)), text)


def parse_lpf_constraints(path: Path) -> list[Constraint]:
    """Every FREQUENCY/PERIOD constraint in an LPF file, as MHz."""
    text = _blank_comments(path.read_text(encoding="utf-8", errors="replace"), _LPF_COMMENT_RE)
    out: list[Constraint] = []
    for m in _LPF_FREQUENCY_RE.finditer(text):
        unit = (m.group(2) or "MHz").lower()
        f = Fraction(m.group(1)) * _FREQ_UNIT[unit]
        out.append(Constraint(path, text.count("\n", 0, m.start()) + 1, " ".join(m.group(0).split()), f))
    for m in _LPF_PERIOD_RE.finditer(text):
        unit = (m.group(2) or "ns").lower()
        f = _PERIOD_UNIT_TO_MHZ[unit] / Fraction(m.group(1))
        out.append(Constraint(path, text.count("\n", 0, m.start()) + 1, " ".join(m.group(0).split()), f))
    return sorted(out, key=lambda c: (c.rel, c.line_no))


def collect_lpf_constraints() -> list[Constraint]:
    if not BOARDS_DIR.is_dir():
        return []
    out: list[Constraint] = []
    for lpf in sorted(BOARDS_DIR.glob("*.lpf")):
        out.extend(parse_lpf_constraints(lpf))
    return out


# --------------------------------------------------------------------------
# EHXPLLL parsing
# --------------------------------------------------------------------------
_VERILOG_COMMENT_RE = re.compile(r"//[^\n]*|/\*.*?\*/", re.S)
_PARAM_RE = re.compile(r"\.\s*(\w+)\s*\(\s*([^()]*?)\s*\)")
_ATTR_BLOCK_RE = re.compile(r"\(\*(.*?)\*\)", re.S)
_ATTR_KV_RE = re.compile(r'(\w+)\s*=\s*"([^"]*)"')

_OUTPUTS = ("CLKOP", "CLKOS", "CLKOS2", "CLKOS3")
_OUTPUT_ENABLE_DEFAULT = {"CLKOP": "ENABLED", "CLKOS": "DISABLED", "CLKOS2": "DISABLED", "CLKOS3": "DISABLED"}
_FEEDBACK_DIVIDER = {  # FEEDBK_PATH -> which divider closes the loop
    "CLKOP": "CLKOP_DIV", "CLKOS": "CLKOS_DIV", "CLKOS2": "CLKOS2_DIV", "CLKOS3": "CLKOS3_DIV",
    "INT_OP": "CLKOP_DIV", "INT_OS": "CLKOS_DIV", "INT_OS2": "CLKOS2_DIV", "INT_OS3": "CLKOS3_DIV",
}


@dataclass(frozen=True)
class PllInstance:
    path: Path
    line_no: int
    name: str
    attrs: dict[str, str]
    params: dict[str, str]

    @property
    def rel(self) -> str:
        return self.path.relative_to(REPO_ROOT).as_posix() if self.path.is_relative_to(REPO_ROOT) else str(self.path)

    @property
    def where(self) -> str:
        return f"{self.rel}:{self.line_no} EHXPLLL {self.name}"

    def param_int(self, key: str, default: int) -> int:
        raw = self.params.get(key)
        if raw is None:
            return default
        raw = raw.strip().replace("_", "")
        m = re.fullmatch(r"(?:\d+'[dD])?(\d+)", raw)
        if not m:
            raise AssertionError(f"{self.where}: parameter {key}={raw!r} is not a plain integer literal")
        return int(m.group(1))

    def param_str(self, key: str, default: str) -> str:
        raw = self.params.get(key)
        return default if raw is None else raw.strip().strip('"')

    @property
    def clki_mhz(self) -> Fraction:
        raw = self.attrs.get("FREQUENCY_PIN_CLKI")
        if raw is None:
            raise AssertionError(
                f'{self.where}: no (* FREQUENCY_PIN_CLKI="..." *) attribute -- the VCO cannot be '
                f"verified (FW-9). State the input frequency explicitly."
            )
        return Fraction(raw)

    @property
    def feedback_div(self) -> int:
        path = self.param_str("FEEDBK_PATH", "CLKOP")
        key = _FEEDBACK_DIVIDER.get(path)
        if key is None:
            raise AssertionError(
                f"{self.where}: FEEDBK_PATH={path!r} -- VCO not derivable from the dividers (FW-9 "
                f"requires an explicitly pinned VCO); use CLKOP/CLKOS*/INT_* feedback."
            )
        return self.param_int(key, 8)

    @property
    def vco_mhz(self) -> Fraction:
        return self.clki_mhz / self.param_int("CLKI_DIV", 1) * self.param_int("CLKFB_DIV", 1) * self.feedback_div

    def outputs_mhz(self) -> dict[str, Fraction]:
        """Enabled output clocks: name -> MHz."""
        vco = self.vco_mhz
        out: dict[str, Fraction] = {}
        for name in _OUTPUTS:
            if self.param_str(f"{name}_ENABLE", _OUTPUT_ENABLE_DEFAULT[name]).upper() == "ENABLED":
                out[name] = vco / self.param_int(f"{name}_DIV", 8)
        return out


def _matching_paren(text: str, open_idx: int) -> int:
    depth = 0
    for i in range(open_idx, len(text)):
        if text[i] == "(":
            depth += 1
        elif text[i] == ")":
            depth -= 1
            if depth == 0:
                return i
    raise AssertionError("unbalanced parentheses in EHXPLLL parameter block")


def parse_ehxplll_instances(path: Path) -> list[PllInstance]:
    """Every EHXPLLL instantiation in a Verilog file (comments ignored)."""
    text = _blank_comments(path.read_text(encoding="utf-8", errors="replace"), _VERILOG_COMMENT_RE)
    out: list[PllInstance] = []
    for m in re.finditer(r"\bEHXPLLL\b", text):
        if re.search(r"\bmodule\s*$", text[: m.start()]):
            continue  # `module EHXPLLL` -- a cell-library definition, not an instance
        head = re.compile(r"\s*#\s*\(").match(text, m.end())
        if head is None:
            raise AssertionError(
                f"{path.name}: EHXPLLL instantiated without a #(...) parameter block -- "
                f"CLKI_DIV/CLKFB_DIV/CLKOP_DIV must be explicit (FW-9)."
            )
        open_idx = head.end() - 1
        close_idx = _matching_paren(text, open_idx)
        params = {k: v for k, v in _PARAM_RE.findall(text[open_idx + 1 : close_idx])}
        name_m = re.compile(r"\s*(\w+)").match(text, close_idx + 1)
        name = name_m.group(1) if name_m else "?"
        prev_semicolon = text.rfind(";", 0, m.start())
        attrs: dict[str, str] = {}
        for block in _ATTR_BLOCK_RE.findall(text[prev_semicolon + 1 : m.start()]):
            attrs.update(dict(_ATTR_KV_RE.findall(block)))
        out.append(PllInstance(path, text.count("\n", 0, m.start()) + 1, name, attrs, params))
    return out


def collect_pll_instances() -> list[PllInstance]:
    if not RTL_DIR.is_dir():
        return []
    out: list[PllInstance] = []
    for v in sorted(RTL_DIR.rglob("*.v")):
        out.extend(parse_ehxplll_instances(v))
    return out


# --------------------------------------------------------------------------
# Shared assertion
# --------------------------------------------------------------------------
def assert_frequency_ok(f_mhz: Fraction, where: str, rel_path: str) -> None:
    """The FW-9 verdict for one frequency at one location."""
    if f_mhz in FORBIDDEN_EXACT_MHZ:
        raise AssertionError(f"{where}: {fmt_mhz(f_mhz)} is forbidden outright: {FORBIDDEN_EXACT_MHZ[f_mhz]}")
    harmonics = harmonics_in_window(f_mhz)
    if not harmonics:
        return
    landing = ", ".join(f"{n} x {float(f_mhz):g} = {float(n * f_mhz):.4f}" for n in harmonics)
    allowed = ALLOWLIST.get(f_mhz)
    if allowed is None:
        raise AssertionError(
            f"{where}: {fmt_mhz(f_mhz)} puts a harmonic inside 1592.4..1611.6 MHz ({landing} MHz) "
            f"and is not on ALLOWLIST in {Path(__file__).name}. Pick another frequency (FW-9), or "
            f"add it to ALLOWLIST with a written justification."
        )
    if allowed.only_in is not None and re.search(allowed.only_in, rel_path) is None:
        raise AssertionError(
            f"{where}: {fmt_mhz(f_mhz)} ({landing} MHz) is allowlisted only for paths matching "
            f"/{allowed.only_in}/, not for {rel_path}. Justification on file: {allowed.why}"
        )


# --------------------------------------------------------------------------
# Tests: the rule itself
# --------------------------------------------------------------------------
@pytest.mark.parametrize(
    "f_mhz, expected",
    [
        ("100", [16]),  # 1600.0 -- the naive SDRAM clock
        ("800", [2]),  # 1600.0 -- the naive PLL VCO
        ("96", []),  # 1536 / 1632
        ("576", []),  # 1152 / 1728
        ("768", []),  # FW-9's example VCO
        ("25", [64]),  # 1600.0 -- a common board oscillator
        ("19.2", [83]),  # 1593.6
        ("12", [133, 134]),  # 1596.0 / 1608.0 (FT2232H)
        ("16", [100]),  # STM32 HSI16, FW-8
        ("16.368", [98]),  # the conventional GPS TCXO, 1604.064
        ("2.4", list(range(664, 672))),  # ECP5 boot MCLK, eight harmonics
        ("60", []),  # FT2232H sync FIFO clock, between 26th and 27th
        ("168", []),  # STM32 SYSCLK (FW-8)
        ("336", []),  # STM32 PLL VCO (FW-8)
        ("1592.4", [1]),  # window edges are inclusive
        ("1611.6", [1]),
        ("1611.7", []),
    ],
)
def test_harmonics_in_window_examples(f_mhz, expected):
    assert harmonics_in_window(Fraction(f_mhz)) == expected


def test_window_is_the_adc_complex_nyquist_zone():
    assert WINDOW_LO_MHZ == Fraction(1602) - Fraction("9.6")
    assert WINDOW_HI_MHZ == Fraction(1602) + Fraction("9.6")


def test_allowlist_justifications_are_accurate():
    """Each allowlisted frequency really lands where its justification says, and says why."""
    for f, allowed in ALLOWLIST.items():
        assert harmonics_in_window(f) == list(allowed.harmonics), (
            f"ALLOWLIST[{fmt_mhz(f)}] documents harmonics {allowed.harmonics} but the window "
            f"computation gives {harmonics_in_window(f)}"
        )
        assert allowed.harmonics, f"ALLOWLIST[{fmt_mhz(f)}] has no harmonic in the window -- it does not belong here"
        assert len(allowed.why) >= 80, f"ALLOWLIST[{fmt_mhz(f)}] needs a real written justification"


def test_allowlist_never_blesses_the_forbidden_values():
    for f in FORBIDDEN_EXACT_MHZ:
        assert f not in ALLOWLIST


def test_assert_frequency_ok_rejects_100_and_800_even_if_someone_allowlists_them(monkeypatch):
    monkeypatch.setitem(ALLOWLIST, Fraction(100), Allowed((16,), "x" * 100))
    with pytest.raises(AssertionError, match="forbidden outright"):
        assert_frequency_ok(Fraction(100), "test", "anything")
    with pytest.raises(AssertionError, match="forbidden outright"):
        assert_frequency_ok(Fraction(800), "test", "anything")


def test_assert_frequency_ok_scope_restriction():
    assert_frequency_ok(Fraction(12), "test", "gateware/boards/carrier.lpf")
    with pytest.raises(AssertionError, match="allowlisted only for paths"):
        assert_frequency_ok(Fraction(12), "test", "gateware/boards/another_board.lpf")
    for f in (25, 50):  # 25 x 64 = 50 x 32 = 1600
        with pytest.raises(AssertionError, match="not on ALLOWLIST"):
            assert_frequency_ok(Fraction(f), "test", "gateware/boards/carrier.lpf")
    assert_frequency_ok(Fraction(96), "test", "anywhere")
    assert_frequency_ok(Fraction(576), "test", "anywhere")
    assert_frequency_ok(Fraction("19.2"), "test", "anywhere")


# --------------------------------------------------------------------------
# Tests: the LPF constraint files
# --------------------------------------------------------------------------
def test_lpf_parser(tmp_path):
    lpf = tmp_path / "x.lpf"
    lpf.write_text(
        '# comment FREQUENCY PORT "nope" 100 MHz;\n'
        'LOCATE COMP "clk25" SITE "A1";\n'
        'FREQUENCY PORT "clk25" 25.000000 MHz;\n'
        'FREQUENCY NET "clk96" 96 MHz; // trailing\n'
        'FREQUENCY NET "slow" 19200 KHz;\n'
        'PERIOD PORT "clk_adc" 52.083333 ns;\n',
        newline="\n",
    )
    got = parse_lpf_constraints(lpf)
    assert [(c.line_no, c.f_mhz) for c in got] == [
        (3, Fraction(25)),
        (4, Fraction(96)),
        (5, Fraction("19.2")),
        (6, Fraction(1000) / Fraction("52.083333")),
    ]


def test_no_lpf_constraint_is_100_mhz():
    """FW-9 row 1: the SDRAM/correlator clock is 96 MHz. A 100 MHz constraint anywhere fails."""
    offenders = [str(c) for c in collect_lpf_constraints() if c.f_mhz == 100]
    assert not offenders, "100 MHz (x16 = 1600.0 MHz) constraint(s) found:\n  " + "\n  ".join(offenders)


def test_lpf_constraints_clear_of_window_or_allowlisted():
    problems = []
    for c in collect_lpf_constraints():
        try:
            assert_frequency_ok(c.f_mhz, f"{c.rel}:{c.line_no} `{c.text}`", c.rel)
        except AssertionError as e:  # collect them all, then fail once
            problems.append(str(e))
    assert not problems, "\n".join(problems)


# --------------------------------------------------------------------------
# Tests: the PLL instances
# --------------------------------------------------------------------------
def test_ehxplll_parser(tmp_path):
    v = tmp_path / "p.v"
    v.write_text(
        "// EHXPLLL #( .CLKI_DIV(99) ) commented_out ( );\n"
        "module m(input c, output o, output l);\n"
        '(* FREQUENCY_PIN_CLKI="25" *) (* FREQUENCY_PIN_CLKOP="100" *)\n'
        'EHXPLLL #(.CLKI_DIV(1), .CLKFB_DIV(4), .CLKOP_DIV(8), .CLKOS_ENABLE("ENABLED"),\n'
        '          .CLKOS_DIV(16), .FEEDBK_PATH("CLKOP")) pll_i (.CLKI(c), .CLKOP(o), .LOCK(l));\n'
        "endmodule\n",
        newline="\n",
    )
    (inst,) = parse_ehxplll_instances(v)
    assert inst.name == "pll_i"
    assert inst.line_no == 4
    assert inst.clki_mhz == 25
    assert inst.vco_mhz == 800  # the classic mistake: 25 -> 100 MHz via an 800 MHz VCO
    assert inst.outputs_mhz() == {"CLKOP": Fraction(100), "CLKOS": Fraction(50)}
    with pytest.raises(AssertionError, match="forbidden outright"):
        assert_frequency_ok(inst.vco_mhz, inst.where, "x")
    with pytest.raises(AssertionError, match="forbidden outright"):
        assert_frequency_ok(inst.outputs_mhz()["CLKOP"], inst.where, "x")
    with pytest.raises(AssertionError, match="not on ALLOWLIST"):
        assert_frequency_ok(inst.outputs_mhz()["CLKOS"], inst.where, "x")  # 50 x 32 = 1600


def test_ehxplll_parser_skips_cell_library_definitions(tmp_path):
    v = tmp_path / "cells.v"
    v.write_text("module EHXPLLL(CLKI, CLKOP);\n parameter CLKI_DIV = 1;\n input CLKI; output CLKOP;\nendmodule\n", newline="\n")
    assert parse_ehxplll_instances(v) == []


def test_ehxplll_parser_requires_explicit_parameters(tmp_path):
    v = tmp_path / "bare.v"
    v.write_text("module m(input c, output o); EHXPLLL pll_i (.CLKI(c), .CLKOP(o)); endmodule\n", newline="\n")
    with pytest.raises(AssertionError, match="without a #"):
        parse_ehxplll_instances(v)


def test_ehxplll_parser_requires_frequency_pin_clki(tmp_path):
    v = tmp_path / "noattr.v"
    v.write_text("module m(input c, output o); EHXPLLL #(.CLKI_DIV(1)) pll_i (.CLKI(c), .CLKOP(o)); endmodule\n", newline="\n")
    (inst,) = parse_ehxplll_instances(v)
    with pytest.raises(AssertionError, match="FREQUENCY_PIN_CLKI"):
        _ = inst.vco_mhz


def test_no_pll_vco_is_800_mhz():
    """FW-9 row 2: 800 x 2 = 1600.0 MHz. The VCO is an emitter even though it never leaves the die."""
    offenders = [f"{p.where}: VCO {fmt_mhz(p.vco_mhz)}" for p in collect_pll_instances() if p.vco_mhz == 800]
    assert not offenders, "\n".join(offenders)


def test_every_pll_vco_is_inside_the_ecp5_legal_range():
    for p in collect_pll_instances():
        vco = p.vco_mhz
        assert ECP5_VCO_MIN_MHZ <= vco <= ECP5_VCO_MAX_MHZ, (
            f"{p.where}: VCO {fmt_mhz(vco)} outside the EHXPLLL 400..800 MHz range -- the PLL will not lock"
        )


def test_pll_vco_and_outputs_clear_of_window_or_allowlisted():
    problems = []
    for p in collect_pll_instances():
        checks = {"CLKI": p.clki_mhz, "VCO": p.vco_mhz, **p.outputs_mhz()}
        for what, f in checks.items():
            try:
                assert_frequency_ok(f, f"{p.where} {what}", p.rel)
            except AssertionError as e:
                problems.append(str(e))
    assert not problems, "\n".join(problems)


def test_pll_frequency_pin_attributes_match_the_dividers():
    """nextpnr times the PLL outputs from FREQUENCY_PIN_*; a stale attribute hides a real frequency."""
    for p in collect_pll_instances():
        for name, f in p.outputs_mhz().items():
            attr = p.attrs.get(f"FREQUENCY_PIN_{name}")
            if attr is not None:
                assert Fraction(attr) == f, (
                    f'{p.where}: FREQUENCY_PIN_{name}="{attr}" but the dividers give {fmt_mhz(f)}'
                )


def test_pll_96_is_present_and_pinned_to_576_mhz_vco():
    """Positive anchor: the design's PLL exists and recomputes to exactly what FW-9 wants."""
    assert PLL_96.is_file(), f"{PLL_96} missing"
    instances = parse_ehxplll_instances(PLL_96)
    assert len(instances) == 1, "pll_96.v must contain exactly one EHXPLLL"
    (p,) = instances
    assert p.clki_mhz == Fraction("19.2")
    assert p.param_int("CLKI_DIV", 1) == 1
    assert p.param_int("CLKFB_DIV", 1) == 5
    assert p.param_int("CLKOP_DIV", 8) == 6
    assert p.param_str("FEEDBK_PATH", "CLKOP") == "CLKOP"
    assert p.param_str("PLLRST_ENA", "DISABLED") == "ENABLED"  # its reference appears late and can drop out
    assert p.vco_mhz == 576
    assert p.outputs_mhz() == {"CLKOP": Fraction(96)}
    assert p.attrs.get("FREQUENCY_PIN_CLKOP") == "96"
    assert harmonics_in_window(p.vco_mhz) == []
    assert harmonics_in_window(Fraction(96)) == []
    header = PLL_96.read_text(encoding="utf-8")
    assert "576" in header and "FW-9" in header, "pll_96.v header must state the VCO (576 MHz) and cite FW-9"


def test_pll_instances_are_collected_from_rtl():
    """The RTL scan is not vacuous: it finds pll_96 (and whatever else lands)."""
    names = {p.rel for p in collect_pll_instances()}
    assert "gateware/rtl/pll_96.v" in names


# --------------------------------------------------------------------------
# Tests: build.py's netlist-level FW-9 gate (the check that runs on every real build)
# --------------------------------------------------------------------------
BUILD_PY = REPO_ROOT / "gateware" / "build.py"


@pytest.fixture(scope="module")
def buildpy():
    import importlib.util
    import sys

    spec = importlib.util.spec_from_file_location("gw_build", BUILD_PY)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = mod
    spec.loader.exec_module(mod)
    return mod


def _netlist(pll_name="u_pll.pll_i", clki_attr="19.2", clkop_attr="96", clki_div=1, clkfb_div=5, clkop_div=6,
             feedbk="CLKOP", extra_params=None, with_pll=True):
    def bits(n):
        return format(n, "032b")

    params = {"CLKI_DIV": bits(clki_div), "CLKFB_DIV": bits(clkfb_div), "CLKOP_DIV": bits(clkop_div),
              "CLKOP_ENABLE": "ENABLED", "FEEDBK_PATH": feedbk, "PLLRST_ENA": "ENABLED"}
    params.update(extra_params or {})
    attrs = {"src": "x.v:1"}
    if clki_attr is not None:
        attrs["FREQUENCY_PIN_CLKI"] = clki_attr
    if clkop_attr is not None:
        attrs["FREQUENCY_PIN_CLKOP"] = clkop_attr
    cells = {pll_name: {"type": "EHXPLLL", "parameters": params, "attributes": attrs, "connections": {}}} if with_pll else {}
    cells["u_ff"] = {"type": "TRELLIS_FF", "parameters": {}, "attributes": {}, "connections": {}}
    return {"creator": "test", "modules": {"top": {"cells": cells, "netnames": {}}}}


GOOD_LOG = (
    "Info: Generating derived timing constraints...\n"
    "Info:     Input frequency of PLL 'u_pll.pll_i' is constrained to 19.2 MHz\n"
    "Info:     Derived frequency constraint of 96.0 MHz for net clk96\n"
)


def test_buildpy_fw9_parses_nextpnr_log(buildpy):
    inputs, derived = buildpy.fw9_parse_nextpnr(GOOD_LOG)
    assert inputs == {"u_pll.pll_i": Fraction("19.2")}
    assert derived == [("clk96", Fraction(96))]


def test_buildpy_fw9_accepts_the_real_design_shape(buildpy):
    for board in buildpy.FW9_BOARDS:
        assert buildpy.fw9_check(board, _netlist(), GOOD_LOG) == []


def test_buildpy_fw9_catches_clki_rebound_to_25_mhz(buildpy):
    """What the text tests cannot see: the PLL fed from another clock with the attribute still saying 19.2.
    nextpnr reports the truth; the attribute must match it."""
    log = GOOD_LOG.replace("19.2 MHz", "25 MHz").replace("96.0 MHz", "125.0 MHz")
    problems = buildpy.fw9_check("carrier", _netlist(), log)
    assert any('FREQUENCY_PIN_CLKI="19.2"' in p and "constrained to 25 MHz" in p for p in problems), problems
    assert any("FREQUENCY_PIN_CLKOP" in p and "125" in p for p in problems), problems


def test_buildpy_fw9_catches_800_mhz_vco_and_100_mhz_output(buildpy):
    log = ("Info:     Input frequency of PLL 'p' is constrained to 25 MHz\n"
           "Info:     Derived frequency constraint of 100.0 MHz for net clk100\n")
    problems = buildpy.fw9_check("carrier", _netlist(pll_name="p", clki_attr="25", clkop_attr="100",
                                                           clkfb_div=4, clkop_div=8), log)
    joined = "\n".join(problems)
    assert "VCO: 800 MHz is forbidden outright" in joined
    assert "CLKOP: 100 MHz is forbidden outright" in joined
    assert "net clk100: 100 MHz is forbidden outright" in joined


def test_buildpy_fw9_rejects_in_window_harmonics_and_board_scope(buildpy):
    # 50 MHz derived net: 50 x 32 = 1600.0 -> not allowlisted
    problems = buildpy.fw9_check("carrier", _netlist(), GOOD_LOG + "Info:     Derived frequency constraint of 50.0 MHz for net x\n")
    assert any("net x" in p and "harmonic inside" in p for p in problems), problems
    # 2.42 MHz, the FPGA's on-chip oscillator, is tolerated in the self-test image only
    osc = "Info:     Derived frequency constraint of 2.42 MHz for net y\n"
    assert buildpy.fw9_check("carrier_selftest", _netlist(with_pll=False), osc) == []
    assert any("is accepted only on board 'carrier_selftest', not 'carrier'" in p
               for p in buildpy.fw9_check("carrier", _netlist(with_pll=False), osc))


def test_buildpy_fw9_accepts_the_gated_clkout_watchdog_oscillator_only(buildpy):
    """The carrier's CLKOUT watchdog (gateware/rtl/max2769b_wdog.v) runs on the OSCG through a DCCA: its two
    nets pass on board 'carrier' when a DCCA with a driven CE exists -- no other net, board or netlist."""
    log = ("Info: constraining clock net 'max2769b_wdog_osc' to 2.42 MHz\n"
           "Info:     Derived frequency constraint of 2.4 MHz for net max2769b_wdog_clk\n")

    def with_dcca(ce):
        n = _netlist()
        n["modules"]["top"]["cells"]["DCCA"] = {"type": "DCCA", "parameters": {}, "attributes": {},
                                                "connections": {"CLKI": [10], "CE": ce, "CLKO": [11]}}
        return n

    assert buildpy.fw9_check("carrier", with_dcca([12]), GOOD_LOG + log) == []
    # no DCCA, or one whose CE is tied: the clock tree would run all the time
    for n in (_netlist(), with_dcca(["1"])):
        problems = buildpy.fw9_check("carrier", n, GOOD_LOG + log)
        assert len(problems) == 2 and all("2.4" in p for p in problems), problems
    # another board, or another net at the same rate
    assert len(buildpy.fw9_check("some_other_board", with_dcca([12]), GOOD_LOG + log)) == 2
    other = "Info: constraining clock net 'some_osc' to 2.42 MHz\n"
    assert len(buildpy.fw9_check("carrier", with_dcca([12]), GOOD_LOG + other)) == 1
    # the self-test image keeps its own allowance
    assert buildpy.fw9_check("carrier_selftest", _netlist(), GOOD_LOG + other) == []


def test_buildpy_fw9_requires_a_constrained_pll_input(buildpy):
    """A PLL whose CLKI net carries no FREQUENCY constraint cannot be verified -- hard fail, not a warning."""
    problems = buildpy.fw9_check("carrier", _netlist(pll_name="diag.pll"), "Info: nothing derived\n")
    assert len(problems) == 1 and "derived no input-frequency constraint" in problems[0]


def test_buildpy_fw9_decodes_yosys_parameter_encodings(buildpy):
    assert buildpy._yosys_param("00000000000000000000000000000110") == 6
    assert buildpy._yosys_param(6) == 6
    assert buildpy._yosys_param("ENABLED") == "ENABLED"
    assert buildpy._yosys_param("1 ") == "1"  # yosys marks a binary-looking STRING with a trailing space


# --------------------------------------------------------------------------
# Tests: build.py --fw9-check <litex_build_dir> (standalone gate for LiteX SoC builds)
# --------------------------------------------------------------------------
def _litex_sys_pll(name="glonass_sys_pll", clki_div=1, clkfb_div=5, fb="INT_OS3", fb_div=6, op_div=12,
                   os_div=6, attrs=None):
    """The shape gateware/litex/cores/crg.py emits: 19.2 MHz PFD, feedback CLKOS3/6 (96 MHz) / 5 -> VCO 576,
    CLKOP = 48 MHz, CLKOS = 96 MHz."""
    def bits(n):
        return format(n, "032b")

    params = {"CLKI_DIV": bits(clki_div), "CLKFB_DIV": bits(clkfb_div), "FEEDBK_PATH": fb,
              "CLKOP_ENABLE": "ENABLED", "CLKOP_DIV": bits(op_div),
              "CLKOS_ENABLE": "ENABLED", "CLKOS_DIV": bits(os_div),
              "CLKOS3_ENABLE": "ENABLED", "CLKOS3_DIV": bits(fb_div)}
    a = {"FREQUENCY_PIN_CLKI": "19.2", "FREQUENCY_PIN_CLKOP": "48", "FREQUENCY_PIN_CLKOS": "96",
         "FREQUENCY_PIN_CLKOS3": "96"}
    a.update(attrs or {})
    return name, {"type": "EHXPLLL", "parameters": params, "attributes": a, "connections": {}}


def _write_litex_build(tmp_path, cells, log_text, json_name="glonass_soc.json", log_name="build.log"):
    import json

    gw = tmp_path / "gateware"
    gw.mkdir(parents=True, exist_ok=True)
    netlist = {"creator": "Yosys (test)", "modules": {"glonass_soc": {"cells": dict(cells), "netnames": {}}}}
    (gw / json_name).write_text(json.dumps(netlist), encoding="utf-8")
    (tmp_path / "csr.json").write_text('{"csr_bases": {}}', encoding="utf-8")  # must be ignored
    (gw / log_name).write_text(log_text, encoding="utf-8")
    return tmp_path


SOC_LOG = (
    "Info: constraining clock net 'j1_clkout_19m2' to 19.20 MHz\n"
    "Info:     Input frequency of PLL 'glonass_sys_pll' is constrained to 19.2 MHz\n"
    "Info:     Derived frequency constraint of 48.0 MHz for net carriercrg2\n"
    "Info:     Derived frequency constraint of 96.0 MHz for net carriercrg3\n"
    "Info:     Derived frequency constraint of 96.0 MHz for net carriercrg4\n"
    "Info: Max frequency for clock '$glbnet$carriercrg2': 60.00 MHz (PASS at 48.00 MHz)\n"
)


def _soc_cells():
    return [_litex_sys_pll()]


def test_buildpy_fw9_litex_mode_passes_the_soc_clock_plan(buildpy, tmp_path, capsys):
    d = _write_litex_build(tmp_path, _soc_cells(), SOC_LOG)
    assert buildpy.main(["--fw9-check", str(d), "--board", "carrier"]) == 0
    out = capsys.readouterr().out
    assert "EHXPLLL glonass_sys_pll: CLKI 19.2 MHz (nextpnr), VCO 576.0 MHz, CLKOP 48.0 MHz" in out and "FW-9 OK" in out


def test_buildpy_fw9_litex_mode_finds_inputs_and_ignores_csr_json(buildpy, tmp_path):
    d = _write_litex_build(tmp_path, _soc_cells(), SOC_LOG)
    (d / "gateware" / "nextpnr_report.json").write_text("{}", encoding="utf-8")
    netlist, log = buildpy.fw9_find_litex_inputs(d)
    assert netlist.name == "glonass_soc.json" and log.name == "build.log"
    # pointing at the gateware/ subdirectory works too
    netlist2, log2 = buildpy.fw9_find_litex_inputs(d / "gateware")
    assert netlist2 == netlist and log2 == log


def test_buildpy_fw9_litex_mode_rejects_the_litex_default_50mhz_clocking(buildpy, tmp_path, capsys):
    """What stock LiteX makes from a 25 MHz oscillator at its 50 MHz default: VCO 800 (x2 = 1600.0) and sys 50 MHz
    (x32 = 1600.0) -- every one of them must be reported."""
    pll = _litex_sys_pll(name="EHXPLLL", clki_div=1, clkfb_div=2, fb="INT_OS2", fb_div=16, op_div=16, os_div=16,
                         attrs={"FREQUENCY_PIN_CLKI": "25.0", "FREQUENCY_PIN_CLKOP": "50.0",
                                "FREQUENCY_PIN_CLKOS": "50.0", "FREQUENCY_PIN_CLKOS3": "50.0"})
    pll[1]["parameters"].update({"CLKOS2_ENABLE": "ENABLED", "CLKOS2_DIV": format(16, "032b")})
    log = ("Info:     Input frequency of PLL 'EHXPLLL' is constrained to 25.0 MHz\n"
           "Info:     Derived frequency constraint of 50.0 MHz for net main_crg_clkout0\n"
           "Info: Max frequency for clock 'x': 70.00 MHz (PASS at 50.00 MHz)\n")
    d = _write_litex_build(tmp_path, [pll], log)
    assert buildpy.main(["--fw9-check", str(d)]) == 1
    out = capsys.readouterr().out
    assert "VCO: 800 MHz is forbidden outright" in out
    assert "net main_crg_clkout0: 50 MHz puts a harmonic inside" in out
    assert "CLKOP: 50 MHz puts a harmonic inside" in out


def test_buildpy_fw9_litex_mode_catches_requested_vs_achieved_labels(buildpy, tmp_path, capsys):
    """LiteX's own ECP5PLL from 25 MHz at sys 48e6 lands on 625/13 = 48.0769 MHz but labels it "48.0"."""
    pll = _litex_sys_pll(name="EHXPLLL", clki_div=1, clkfb_div=25, fb="INT_OS2", fb_div=1, op_div=13, os_div=13,
                         attrs={"FREQUENCY_PIN_CLKI": "25.0", "FREQUENCY_PIN_CLKOP": "48.0",
                                "FREQUENCY_PIN_CLKOS": "48.0", "FREQUENCY_PIN_CLKOS3": "625"})
    pll[1]["parameters"].update({"CLKOS2_ENABLE": "ENABLED", "CLKOS2_DIV": format(1, "032b"),
                                 "CLKOS3_ENABLE": "DISABLED"})
    log = ("Info:     Input frequency of PLL 'EHXPLLL' is constrained to 25.0 MHz\n"
           "Info: Max frequency for clock 'x': 70.00 MHz (PASS at 48.08 MHz)\n")
    d = _write_litex_build(tmp_path, [pll], log)
    assert buildpy.main(["--fw9-check", str(d)]) == 1
    assert 'FREQUENCY_PIN_CLKOP="48.0" but the dividers give 48.0769' in capsys.readouterr().out


def test_buildpy_fw9_litex_mode_needs_both_inputs(buildpy, tmp_path, capsys):
    d = _write_litex_build(tmp_path, _soc_cells(), "Info: yosys only, no timing report\n", log_name="yosys.log")
    assert buildpy.main(["--fw9-check", str(d)]) == 2
    assert "no nextpnr log" in capsys.readouterr().err
    empty = tmp_path / "empty"
    empty.mkdir()
    assert buildpy.main(["--fw9-check", str(empty)]) == 2


def test_buildpy_fw9_litex_mode_explicit_paths(buildpy, tmp_path):
    d = _write_litex_build(tmp_path, _soc_cells(), SOC_LOG, log_name="elsewhere.txt")
    assert buildpy.main(["--fw9-check", str(d), "--fw9-log", str(d / "gateware" / "elsewhere.txt")]) == 0


def test_buildpy_fw9_litex_mode_prefers_the_builds_own_log(buildpy, tmp_path):
    """A newer nextpnr log in the (shared) parent directory must not outrank the build's own."""
    import os
    import time

    d = _write_litex_build(tmp_path / "soc", _soc_cells(), SOC_LOG)
    other = tmp_path / "other_build.log"
    other.write_text(SOC_LOG.replace("48.0 MHz for net carriercrg2", "50.0 MHz for net carriercrg2"),
                     encoding="utf-8")
    t = time.time() + 100
    os.utime(other, (t, t))
    _, log = buildpy.fw9_find_litex_inputs(d)
    assert log == d / "gateware" / "build.log"


def test_buildpy_fw9_fails_when_the_log_names_a_pll_the_netlist_lacks(buildpy):
    """A stale / wrong netlist without the EHXPLLL cells nextpnr placed must not pass."""
    problems = buildpy.fw9_check("carrier", _netlist(with_pll=False), GOOD_LOG)
    assert len(problems) == 1 and "u_pll.pll_i" in problems[0] and "absent from the netlist" in problems[0]
    # one of two PLLs missing
    probs = buildpy.fw9_check("carrier", _netlist(), GOOD_LOG + SOC_LOG)
    assert len(probs) == 1 and "glonass_sys_pll" in probs[0] and "absent" in probs[0], probs


def test_buildpy_fw9_litex_mode_rejects_a_log_older_than_the_netlist(buildpy, tmp_path, capsys):
    import os
    import time

    d = _write_litex_build(tmp_path, _soc_cells(), SOC_LOG)
    t = time.time()
    os.utime(d / "gateware" / "build.log", (t - 100, t - 100))
    os.utime(d / "gateware" / "glonass_soc.json", (t, t))
    assert buildpy.main(["--fw9-check", str(d)]) == 2
    assert "not from the same build" in capsys.readouterr().err


def test_buildpy_fw9_litex_mode_ignores_logs_in_the_shared_parent(buildpy, tmp_path):
    """<build-root> is shared by every build; a log there is never used."""
    d = _write_litex_build(tmp_path / "soc", _soc_cells(), "Info: yosys only\n", log_name="yosys.log")
    (tmp_path / "other_build.log").write_text(SOC_LOG, encoding="utf-8")
    assert buildpy.fw9_find_litex_inputs(d)[1] is None
