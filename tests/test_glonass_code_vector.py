"""The RTL reference vector for the GLONASS ranging code is in step with glonass/code.py.

Chain of custody for the code generator:

    glonass.code.CODE_BITS (authority, tested in tests/test_code.py)
        -> gateware/tools/gen_code_vector.py renders gateware/sim/glonass_code_vector.hex
        -> gateware/sim/tb_glonass_code.v checks gateware/rtl/glonass_code.v against it

This file guards the first arrow (the committed vector equals a fresh render and
is a correct m-sequence) and, when iverilog is available, runs the second.
It also carries a Python model of the RTL bit conventions so a wrong tap index
in glonass_code.v is caught without a simulator.
"""

from __future__ import annotations

import os
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

from glonass import devpaths
from glonass.code import CODE_BITS, generate_code_bits, periodic_autocorrelation
from glonass.constants import CODE_CHIPS, CODE_LFSR_INIT, CODE_LFSR_OUTPUT_STAGE, CODE_LFSR_TAPS

REPO_ROOT = Path(__file__).resolve().parents[1]
TOOLS_DIR = REPO_ROOT / "gateware" / "tools"
VECTOR = REPO_ROOT / "gateware" / "sim" / "glonass_code_vector.hex"
RTL = REPO_ROOT / "gateware" / "rtl" / "glonass_code.v"
TB = REPO_ROOT / "gateware" / "sim" / "tb_glonass_code.v"

sys.path.insert(0, str(TOOLS_DIR))
import gen_code_vector  # noqa: E402


# --------------------------------------------------------------------------
# The committed vector
# --------------------------------------------------------------------------
def test_vector_file_is_committed_and_up_to_date():
    assert VECTOR.is_file(), f"{VECTOR} missing -- run gateware/tools/gen_code_vector.py"
    # Universal-newline read so core.autocrlf checkouts compare equal.
    assert VECTOR.read_text(encoding="ascii") == gen_code_vector.render(), (
        "gateware/sim/glonass_code_vector.hex is stale -- rerun gateware/tools/gen_code_vector.py"
    )


def test_check_mode_agrees():
    assert gen_code_vector.main(["--check"]) == 0


def test_regenerate_to_tmp_is_byte_identical(tmp_path):
    out = tmp_path / "v.hex"
    assert gen_code_vector.main(["--out", str(out)]) == 0
    assert out.read_bytes() == gen_code_vector.render().encode("ascii")
    assert b"\r" not in out.read_bytes(), "vector must be written with LF line endings"
    # Second run is a no-op and still exits 0.
    assert gen_code_vector.main(["--out", str(out)]) == 0
    assert gen_code_vector.main(["--out", str(out), "--check"]) == 0


def test_check_mode_detects_stale_and_missing(tmp_path):
    out = tmp_path / "v.hex"
    assert gen_code_vector.main(["--out", str(out), "--check"]) == 1  # missing
    bits = CODE_BITS.copy()
    bits[100] ^= 1
    out.write_text(gen_code_vector.render(bits), encoding="ascii", newline="\n")
    assert gen_code_vector.main(["--out", str(out), "--check"]) == 1  # stale


def test_render_is_deterministic():
    assert gen_code_vector.render() == gen_code_vector.render()
    for token in ("GENERATED", "DO NOT EDIT", "glonass.code.CODE_BITS", "gen_code_vector.py"):
        assert token in gen_code_vector.render()


def test_render_rejects_bad_input():
    with pytest.raises(ValueError):
        gen_code_vector.render(np.zeros(510, dtype=np.int8))
    with pytest.raises(ValueError):
        gen_code_vector.render(np.full(CODE_CHIPS, 2, dtype=np.int8))


# --------------------------------------------------------------------------
# What the file says, read back the way the simulator reads it
# --------------------------------------------------------------------------
@pytest.fixture(scope="module")
def vector_bits() -> np.ndarray:
    return gen_code_vector.parse(VECTOR.read_text(encoding="ascii"))


def test_parsed_vector_matches_code_bits(vector_bits):
    assert vector_bits.shape == (CODE_CHIPS,) == (511,)
    assert set(np.unique(vector_bits)) <= {0, 1}
    np.testing.assert_array_equal(vector_bits, CODE_BITS)
    np.testing.assert_array_equal(vector_bits, generate_code_bits())


def test_parsed_vector_opens_with_icd_initial_condition(vector_bits):
    """Seven ones then a zero: pins the all-ones init and stage-7 output tap (tests/test_code.py)."""
    assert "".join(map(str, vector_bits[:8].tolist())) == "11111110"
    assert "".join(map(str, vector_bits[:30].tolist())) == "111111100000111101111100010111"


def test_parsed_vector_is_balanced(vector_bits):
    assert int(vector_bits.sum()) == 256
    assert int((1 - vector_bits).sum()) == 255


def test_parsed_vector_periodic_autocorrelation_is_511_minus_1(vector_bits):
    """The definitive m-sequence test: exactly 511 at lag 0 and exactly -1 at every other lag."""
    bipolar = (1.0 - 2.0 * vector_bits).astype(np.float64)
    ac = periodic_autocorrelation(bipolar)
    assert ac[0] == pytest.approx(511.0)
    np.testing.assert_allclose(ac[1:], -1.0, atol=1e-9)


def test_parser_ignores_comments_and_whitespace():
    text = "// c\n/* block\n comment */ 1 0\n\n1\t0 // tail\n"
    np.testing.assert_array_equal(gen_code_vector.parse(text), [1, 0, 1, 0])
    with pytest.raises(ValueError):
        gen_code_vector.parse("@000\n1\n")


# --------------------------------------------------------------------------
# Python model of the RTL bit conventions (gateware/rtl/glonass_code.v)
# --------------------------------------------------------------------------
def rtl_model(n_cycles: int) -> tuple[list[int], list[int], list[int]]:
    """Cycle-exact model of glonass_code.v with chip_en held high.

    Mirrors the Verilog literally:  lfsr[0] = stage 1 ... lfsr[8] = stage 9,
    feedback = lfsr[4] ^ lfsr[8], code = lfsr[6], lfsr <= {lfsr[7:0], feedback},
    chip_idx wraps 510 -> 0 with a one-cycle epoch pulse.
    Returns (code, chip_idx, epoch) per cycle, cycle 0 = reset state.
    """
    lfsr = 0x1FF
    idx = 0
    epoch = 0
    code, idxs, epochs = [], [], []
    for _ in range(n_cycles):
        code.append((lfsr >> 6) & 1)
        idxs.append(idx)
        epochs.append(epoch)
        fb = ((lfsr >> 4) ^ (lfsr >> 8)) & 1
        lfsr = ((lfsr << 1) | fb) & 0x1FF
        epoch = int(idx == 510)
        idx = 0 if idx == 510 else idx + 1
    return code, idxs, epochs


def test_rtl_bit_conventions_match_the_icd_constants():
    """The Verilog hard-codes lfsr[4]^lfsr[8] and lfsr[6]; those are stages 5, 9 and 7."""
    assert CODE_LFSR_TAPS == (5, 9)
    assert CODE_LFSR_OUTPUT_STAGE == 7
    assert CODE_LFSR_INIT == 0x1FF
    src = RTL.read_text(encoding="utf-8")
    assert "lfsr[4] ^ lfsr[8]" in src
    assert "assign code       = lfsr[6]" in src
    assert "{lfsr[7:0], feedback}" in src


def test_rtl_model_is_bit_exact_over_two_periods():
    code, idxs, epochs = rtl_model(2 * CODE_CHIPS + 1)
    np.testing.assert_array_equal(code[:CODE_CHIPS], CODE_BITS)
    np.testing.assert_array_equal(code[CODE_CHIPS : 2 * CODE_CHIPS], CODE_BITS)
    assert idxs[:CODE_CHIPS] == list(range(CODE_CHIPS))
    assert idxs[CODE_CHIPS] == 0 and idxs[2 * CODE_CHIPS] == 0
    assert [i for i, e in enumerate(epochs) if e] == [CODE_CHIPS, 2 * CODE_CHIPS]


# --------------------------------------------------------------------------
# Run the Verilog testbench when iverilog is available
# --------------------------------------------------------------------------
def _find_oss_cad_suite_bin() -> Path | None:
    """PATH first, then the OSS CAD Suite of glonass/devpaths.py (OSS_CAD_SUITE)."""
    exe = shutil.which("iverilog")
    if exe:
        return Path(exe).parent
    c = devpaths.oss_cad_suite() / "bin"
    if (c / "iverilog.exe").exists() or (c / "iverilog").exists():
        return c
    return None


def test_verilog_testbench_passes(tmp_path):
    bin_dir = _find_oss_cad_suite_bin()
    if bin_dir is None:
        pytest.skip("iverilog not installed (OSS_CAD_SUITE, or on the PATH)")
    env = dict(os.environ)
    # The OSS CAD Suite DLLs live in ../lib and must be on PATH on Windows.
    env["PATH"] = os.pathsep.join([str(bin_dir), str(bin_dir.parent / "lib"), env.get("PATH", "")])
    vvp_file = tmp_path / "tb_glonass_code.vvp"
    compile_ = subprocess.run(
        [str(bin_dir / "iverilog"), "-g2005", "-Wall", "-o", str(vvp_file), str(RTL), str(TB)],
        capture_output=True, text=True, env=env, cwd=str(REPO_ROOT), timeout=120,
    )
    assert compile_.returncode == 0, f"iverilog failed:\n{compile_.stdout}\n{compile_.stderr}"
    assert "warning" not in compile_.stderr.lower(), f"iverilog warnings:\n{compile_.stderr}"
    run = subprocess.run(
        [str(bin_dir / "vvp"), "-n", str(vvp_file), f"+vector={VECTOR.as_posix()}"],
        capture_output=True, text=True, env=env, cwd=str(REPO_ROOT), timeout=120,
    )
    assert run.returncode == 0, f"vvp failed:\n{run.stdout}\n{run.stderr}"
    pass_lines = [ln for ln in run.stdout.splitlines() if ln.startswith("PASS tb_glonass_code")]
    assert pass_lines, f"no PASS line:\n{run.stdout}\n{run.stderr}"
    assert "FAIL" not in run.stdout
