"""Memory map and static stack depth of the RISC-V receiver image (firmware/gnss).

    "<venv>/python" firmware/gnss/host/gnss_map.py [ELF] [--json out.json]

Reads the linked gnss.elf (default <build-root>/carrier_gnss_live48_sdram_mcu/gnss.elf, the primary image):
  * sram (block RAM) use: .ramtext (tracking hot / cold / the rest of the interrupt path), .data,
    .bss (largest objects: the acquisition/tracking union, rings), and the stack left to the top of
    the region; flash: .text + .rodata + the .data load image against the XIP slot of the build
    (GLONASS_XIP_FW_MAX of its soc.h: 256 KiB on the carrier);
  * worst-case stack: every function's frame from its prologue (addi sp,sp,-N) in the disassembly,
    the call graph from jal / jalr (auipc+jalr far calls resolved by objdump's annotation) plus the
    indirect calls the code makes through function pointers (the tracking HAL and nav sink ->
    corr_* / rx_on_*), deepest path from main() plus the deepest interrupt (isr()) on top, since the
    trap handler runs on the same stack.  Recursion is not present (checked: a cycle raises).
"""

from __future__ import annotations

import argparse
import json
import re
import subprocess
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))
from glonass import devpaths  # noqa: E402  (build root + toolchain locations, env-overridable)

RV_BIN = devpaths.riscv_gcc_bin()
OBJDUMP = RV_BIN / "riscv-none-elf-objdump.exe"
NM = RV_BIN / "riscv-none-elf-nm.exe"
DEFAULT_ELF = devpaths.build("carrier_gnss_live48_sdram_mcu", "gnss.elf")
TRAP_FRAME = 64  # crt0.S trap_entry: 16 registers

# calls through function pointers (trk_hal_t / trk_nav_sink_t set up in rx.c)
INDIRECT = {
    "trk_channel_process": ["rx_on_symbol", "rx_on_string"],
    "trk_channel_start": ["corr_load"],
    "trk_channel_stop": ["corr_disable"],
    "trk_manager_service": ["corr_read_record", "corr_commit", "corr_disable"],
    "trap_entry": ["isr"],
}


def symbols(elf: Path) -> dict[str, int]:
    out = subprocess.run([str(NM), str(elf)], capture_output=True, text=True, check=True).stdout
    syms = {}
    for ln in out.splitlines():
        p = ln.split()
        if len(p) == 3:
            syms[p[2]] = int(p[0], 16)
    return syms


def sections(elf: Path) -> dict[str, dict]:
    out = subprocess.run([str(OBJDUMP), "-h", str(elf)], capture_output=True, text=True, check=True).stdout
    secs = {}
    for ln in out.splitlines():
        p = ln.split()
        if len(p) >= 7 and p[0].isdigit():
            secs[p[1]] = {"size": int(p[2], 16), "vma": int(p[3], 16), "lma": int(p[4], 16)}
    return secs


def xip_slot(elf: Path) -> int:
    """Bytes the image may take in the XIP firmware slot of the SoC it was built for: GLONASS_XIP_FW_MAX
    of that build's soc.h (the gnss.bin.soc sidecar beside the ELF names the build dir) less the 8-byte
    <len><crc32> header; the carrier's 256 KiB slot when unknown."""
    try:
        side = (elf.parent / "gnss.bin.soc").read_text(encoding="utf-8")
        build = next(ln.split("=", 1)[1].strip() for ln in side.splitlines() if ln.startswith("build_dir="))
        soc_h = (Path(build) / "software" / "include" / "generated" / "soc.h").read_text(encoding="utf-8")
        return int(re.search(r"#define GLONASS_XIP_FW_MAX (\w+)", soc_h).group(1), 0) - 8
    except (OSError, StopIteration, AttributeError, ValueError):
        return 0x40000 - 8


def call_graph(elf: Path):
    out = subprocess.run([str(OBJDUMP), "-d", "--no-show-raw-insn", str(elf)], capture_output=True, text=True,
                         check=True).stdout
    frames, calls, cur = {}, {}, None
    head = re.compile(r"^[0-9a-f]+ <([^>]+)>:$")
    for ln in out.splitlines():
        m = head.match(ln.strip())
        if m:
            cur = m.group(1)
            frames.setdefault(cur, 0)
            calls.setdefault(cur, set())
            continue
        if cur is None or ":" not in ln:
            continue
        ins = ln.split(":", 1)[1].strip()
        m = re.match(r"addi\s+sp,sp,-(\d+)", ins)
        if m and frames[cur] == 0:
            frames[cur] = int(m.group(1))
        m = re.match(r"(jal|jalr|j|tail|call)\b.*<([^>+]+)(\+0x[0-9a-f]+)?>", ins)
        if m and m.group(2) != cur and not m.group(3):
            calls[cur].add(m.group(2))
    for f, cs in INDIRECT.items():
        calls.setdefault(f, set()).update(cs)
    # -fstack-usage frames of everything compiled here (large frames are set up in two steps, which
    # the prologue scan above does not add up); library code (libm, compiler_rt) keeps the scan
    for su in elf.parent.glob("*.su"):
        for ln in su.read_text(errors="replace").splitlines():
            parts = ln.split("	")
            if len(parts) >= 2 and parts[1].strip().isdigit():
                name = parts[0].rsplit(":", 1)[-1]
                size = int(parts[1])
                for f in [n for n in frames if n == name or n.startswith(name + ".")]:
                    frames[f] = max(frames[f], size)
    return frames, calls


def deepest(root: str, frames, calls, memo=None, stack=()) -> tuple[int, list[str]]:
    memo = {} if memo is None else memo
    if root in memo:
        return memo[root]
    if root in stack:
        raise RuntimeError("recursion: " + " -> ".join(stack + (root,)))
    best, path = 0, []
    for c in calls.get(root, ()):
        d, p = deepest(c, frames, calls, memo, stack + (root,))
        if d > best:
            best, path = d, p
    res = (frames.get(root, 0) + best, [root] + path)
    memo[root] = res
    return res


def analyse(elf: Path) -> dict:
    syms, secs = symbols(elf), sections(elf)
    sram_origin, sram_end = syms["_fdata"], syms["_fstack"]
    ramtext = syms["_eramtext"] - syms["_framtext"]
    hot = syms["_trk_hot_end"] - syms["_trk_hot_start"]
    rec_end = syms.get("_rec_end", syms["_trk_hot_end"])
    rec = rec_end - syms["_trk_hot_end"]
    cold = syms["_trk_cold_end"] - rec_end
    data = syms["_edata"] - syms["_eramtext"]
    bss = syms["_ebss"] - syms["_fbss"]
    stack = sram_end - syms["_ebss"]
    flash = secs[".text"]["size"] + secs[".rodata"]["size"] + secs[".data"]["size"]
    frames, calls = call_graph(elf)
    main_d, main_p = deepest("main", frames, calls)
    isr_d, isr_p = deepest("isr", frames, calls)
    out = {
        "elf": str(elf),
        "sram_bytes": sram_end - sram_origin,
        "ramtext": {"total": ramtext, "trk_hot": hot, "per_record_other": rec, "trk_cold": cold,
                    "tick_and_rest": ramtext - hot - rec - cold, "per_record_total": hot + rec},
        "data": data, "bss": bss, "sram_used": ramtext + data + bss, "stack_available": stack,
        "flash": {"text": secs[".text"]["size"], "rodata": secs[".rodata"]["size"],
                  "data_load_image": secs[".data"]["size"], "image_total": flash, "xip_slot": xip_slot(elf)},
        "stack_main_worst": main_d, "stack_main_path": main_p,
        "stack_isr_worst": isr_d + TRAP_FRAME, "stack_isr_path": ["trap_entry"] + isr_p,
    }
    out["stack_worst_total"] = out["stack_main_worst"] + out["stack_isr_worst"]
    out["stack_headroom"] = stack - out["stack_worst_total"]
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("elf", nargs="?", default=str(DEFAULT_ELF))
    ap.add_argument("--json")
    a = ap.parse_args(argv)
    r = analyse(Path(a.elf))
    print(f"{r['elf']}")
    rt = r["ramtext"]
    print(f"  sram {r['sram_bytes']} B: .ramtext {rt['total']} (trk_hot {rt['trk_hot']} + per-record service "
          f"{rt['per_record_other']} = {rt['per_record_total']} per record; trk_cold {rt['trk_cold']}; tick and "
          f"rest {rt['tick_and_rest']}) "
          f"+ .data {r['data']} + .bss {r['bss']} = {r['sram_used']} B; stack {r['stack_available']} B")
    fit = "" if r["flash"]["image_total"] <= r["flash"]["xip_slot"] else "  -- DOES NOT FIT"
    print(f"  flash image {r['flash']['image_total']} B (.text {r['flash']['text']}, .rodata {r['flash']['rodata']}, "
          f".data image {r['flash']['data_load_image']}) of the {r['flash']['xip_slot']} B XIP slot{fit}")
    print(f"  worst stack: main {r['stack_main_worst']} B + interrupt {r['stack_isr_worst']} B = "
          f"{r['stack_worst_total']} B -> headroom {r['stack_headroom']} B")
    print("    main: " + " > ".join(r["stack_main_path"]))
    print("    isr:  " + " > ".join(r["stack_isr_path"]))
    if a.json:
        Path(a.json).write_text(json.dumps(r, indent=1), encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main())
