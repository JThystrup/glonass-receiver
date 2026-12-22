#!/usr/bin/env python
"""Post-link check of firmware/gnss: the interrupt path must not call into the flash.

    python check_ramtext.py <objdump> <gnss.elf>

gnss_cfg.h / linker.ld put everything the interrupts run into block RAM (.data = .ramtext + data),
but nothing in the linker checks that the code there does not CALL code in the XIP flash: a
'static inline' helper the compiler emitted out of line, a struct copy lowered to memcpy, a 64-bit
divide (__udivdi3) -- each is an I-cache refill from the flash (377 cycles per line) on the tick, and it
evicts a PVT line.  This disassembles .data and fails if a direct call / jump target (jal, j, and
the auipc + jalr / jr pairs objdump annotates with '# <addr> <sym>') lies outside the .data section,
except for the rare paths in ALLOW.
"""

from __future__ import annotations

import re
import subprocess
import sys

# Called from block RAM on purpose or only on rare paths (not per record / per tick):
ALLOW = {
    "hal_park": "the RX-interrupt PARK (never returns; flash traffic ends there by design)",
    "trk_nav_reset": "tail call from trk_nav_skip after a record gap (rare)",
    "vfe_run": "player_service at the end of the scenario (once)",
}

SEC_RE = re.compile(r"^\s*\d+\s+(\S+)\s+([0-9a-fA-F]+)\s+([0-9a-fA-F]+)\s")
DIRECT_RE = re.compile(r"^\s*([0-9a-f]+):\s+[0-9a-f]+\s+(jal|j)\s+(?:[a-z0-9]+,)?([0-9a-f]+)\s+<([^>]+)>")
ANNOT_RE = re.compile(r"^\s*([0-9a-f]+):\s+[0-9a-f]+\s+(jalr|jr)\s+.*#\s*([0-9a-f]+)\s+<([^>]+)>")


def check(objdump: str, elf: str) -> list[str]:
    hdr = subprocess.run([objdump, "-h", elf], capture_output=True, text=True, check=True).stdout
    lo = hi = None
    for line in hdr.splitlines():
        m = SEC_RE.match(line)
        if m and m.group(1) == ".data":
            size, vma = int(m.group(2), 16), int(m.group(3), 16)
            lo, hi = vma, vma + size
    if lo is None:
        return [f"{elf}: no .data section"]
    dis = subprocess.run([objdump, "-d", "-j", ".data", elf], capture_output=True, text=True, check=True).stdout
    probs, func = [], "?"
    for line in dis.splitlines():
        fm = re.match(r"^([0-9a-f]+) <([^>]+)>:", line)
        if fm:
            func = fm.group(2)
            continue
        m = DIRECT_RE.match(line) or ANNOT_RE.match(line)
        if not m:
            continue
        target, sym = int(m.group(3), 16), m.group(4).split("+")[0]
        if lo <= target < hi or sym in ALLOW:
            continue
        probs.append(f"{func} @0x{int(m.group(1), 16):08x}: {m.group(2)} -> 0x{target:08x} <{m.group(4)}> "
                     f"(outside block RAM .data 0x{lo:08x}..0x{hi:08x})")
    return probs


def main(argv: list[str]) -> int:
    if len(argv) != 3:
        print(__doc__)
        return 2
    probs = check(argv[1], argv[2])
    if probs:
        print("check_ramtext: the interrupt path (.ramtext in block RAM) calls into the XIP flash:")
        for p in probs:
            print("  " + p)
        print("  fix: always_inline / GNSS_ISR_TEXT the callee, avoid struct copies and 64-bit divides, "
              "or add a RARE path to check_ramtext.py ALLOW with its reason")
        return 1
    print(f"check_ramtext: {argv[2]}: no flash calls from block RAM (allowed rare paths: {', '.join(sorted(ALLOW))})")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
