#!/usr/bin/env python
"""Dump the GLONASS L1OF ranging code to a $readmemh vector for the RTL testbench.

Source of truth is ``glonass.code.CODE_BITS`` (glonass/code.py, ICD 5.1). The
output, ``gateware/sim/glonass_code_vector.hex``, is what
``gateware/sim/tb_glonass_code.v`` compares ``gateware/rtl/glonass_code.v``
against, so the chain is: Python authority -> this file -> RTL, bit for bit.

``tests/test_glonass_code_vector.py`` re-renders the vector in memory and fails
if the committed file differs, so a change to code.py cannot silently leave the
RTL testbench checking a stale sequence.

Format: one chip per line (hex digit 0 or 1), chip 0 first, 511 lines, preceded
by ``//`` comment lines (legal in $readmemh files). Deterministic: no
timestamps, LF line endings.

Usage (from the repo root)::

    .venv/Scripts/python gateware/tools/gen_code_vector.py            # write default path
    .venv/Scripts/python gateware/tools/gen_code_vector.py --check    # exit 1 if stale
    .venv/Scripts/python gateware/tools/gen_code_vector.py -o out.hex
"""

from __future__ import annotations

import argparse
import re
import sys
from pathlib import Path

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_OUT = REPO_ROOT / "gateware" / "sim" / "glonass_code_vector.hex"

if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from glonass.code import CODE_BITS  # noqa: E402
from glonass.constants import (  # noqa: E402
    CODE_CHIPS,
    CODE_LFSR_INIT,
    CODE_LFSR_OUTPUT_STAGE,
    CODE_LFSR_STAGES,
    CODE_LFSR_TAPS,
)

HEADER_LINES = (
    "// glonass_code_vector.hex -- GENERATED FILE, DO NOT EDIT",
    "// Source   : glonass.code.CODE_BITS (glonass/code.py; GLONASS ICD 5.1 L1OF ranging code)",
    "// Generator: gateware/tools/gen_code_vector.py",
    "//            regenerate: .venv/Scripts/python gateware/tools/gen_code_vector.py",
    "// Guard    : tests/test_glonass_code_vector.py fails if this file differs from a fresh render",
    "// Consumer : gateware/sim/tb_glonass_code.v ($readmemh) checking gateware/rtl/glonass_code.v",
    "// Format   : one chip (0/1) per line, chip 0 first, {chips} chips, {ones} ones / {zeros} zeros",
    "// LFSR     : {stages} stages, taps at stages {taps} XOR -> stage 1, output stage {out}, "
    "init {init:#011b}, shift toward higher stages",
)


def render(bits: np.ndarray | None = None) -> str:
    """Return the complete vector file text (LF line endings, trailing newline)."""
    if bits is None:
        bits = CODE_BITS
    bits = np.asarray(bits).astype(int)
    if bits.ndim != 1 or bits.size != CODE_CHIPS:
        raise ValueError(f"expected {CODE_CHIPS} chips, got shape {bits.shape}")
    if not np.all((bits == 0) | (bits == 1)):
        raise ValueError("chips must be 0/1")
    ones = int(bits.sum())
    fmt = {
        "chips": int(bits.size),
        "ones": ones,
        "zeros": int(bits.size) - ones,
        "stages": CODE_LFSR_STAGES,
        "taps": " & ".join(str(t) for t in CODE_LFSR_TAPS),
        "out": CODE_LFSR_OUTPUT_STAGE,
        "init": CODE_LFSR_INIT,
    }
    lines = [line.format(**fmt) for line in HEADER_LINES]
    lines.extend(f"{b:x}" for b in bits.tolist())
    return "\n".join(lines) + "\n"


_COMMENT_RE = re.compile(r"//[^\n]*|/\*.*?\*/", re.S)


def parse(text: str) -> np.ndarray:
    """Parse a $readmemh-style vector file back into an int8 0/1 array.

    Handles ``//`` and ``/* */`` comments and arbitrary whitespace, i.e. what
    the Verilog simulator itself accepts. Address markers (``@hhh``) are not
    emitted by :func:`render` and are rejected here.
    """
    body = _COMMENT_RE.sub(" ", text)
    tokens = body.split()
    values = []
    for tok in tokens:
        if tok.startswith("@"):
            raise ValueError(f"address marker {tok!r} not supported")
        values.append(int(tok, 16))
    return np.asarray(values, dtype=np.int8)


def read_existing(path: Path) -> str | None:
    """Current file text with universal newlines, or None if absent."""
    if not path.exists():
        return None
    return path.read_text(encoding="ascii")


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument(
        "-o", "--out", type=Path, default=DEFAULT_OUT,
        help=f"output path (default {DEFAULT_OUT.relative_to(REPO_ROOT).as_posix()})",
    )
    ap.add_argument(
        "--check", action="store_true",
        help="do not write; exit 1 if the file is missing or differs from a fresh render",
    )
    args = ap.parse_args(argv)

    text = render()
    existing = read_existing(args.out)

    if args.check:
        if existing is None:
            print(f"MISSING {args.out}", file=sys.stderr)
            return 1
        if existing != text:
            print(f"STALE   {args.out} -- rerun without --check", file=sys.stderr)
            return 1
        print(f"OK      {args.out} ({CODE_CHIPS} chips)")
        return 0

    if existing == text:
        print(f"unchanged {args.out}")
        return 0
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(text, encoding="ascii", newline="\n")
    print(f"wrote {args.out} ({CODE_CHIPS} chips)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
