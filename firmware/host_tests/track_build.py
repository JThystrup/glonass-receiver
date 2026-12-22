"""Build helpers for the firmware/lib/track host tests (named track_build to stay clear of the
PyPI ``build`` package).

* :func:`build_dll` -- compiles firmware/lib/track + track_host.c into a Windows DLL with the
  xPack mingw-w64 gcc (C99, -O2, -fwrapv, no FP contraction) for ctypes.
* :func:`build_rv`  -- cross-compiles the module for rv32im (-Os) with the xPack RISC-V gcc,
  reports .text/.data/.bss per object, and links the bare-metal bench ELF for rv32sim.py.

Outputs go to <build-root>/host_tests (no spaces in the path; the repo path has
one, so every source is passed as a separate argv element).  Run as a script for a size report::

    python firmware/host_tests/track_build.py
"""

from __future__ import annotations

import os
import subprocess
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))
from glonass import devpaths  # noqa: E402  (build root + toolchain locations, env-overridable)
LIB = REPO / "firmware" / "lib" / "track"
HOST = REPO / "firmware" / "host_tests"
BUILD = Path(os.environ.get("GLONASS_HOST_TESTS_BUILD") or devpaths.build("host_tests"))

MINGW_BIN = devpaths.mingw_gcc_bin()
MINGW_GCC = MINGW_BIN / "x86_64-w64-mingw32-gcc.exe"
RV_BIN = devpaths.riscv_gcc_bin()
RV_GCC = RV_BIN / "riscv-none-elf-gcc.exe"
RV_SIZE = RV_BIN / "riscv-none-elf-size.exe"
RV_NM = RV_BIN / "riscv-none-elf-nm.exe"

LIB_SRCS = ["track.c", "trk_math.c", "trk_nav.c", "trk_nco.c"]
LIB_HDRS = ["track.h", "trk_math.h", "trk_nav.h", "trk_nco.h"]
COMMON_CFLAGS = ["-std=c99", "-Wall", "-Wextra", "-Wshadow", "-fwrapv", "-ffp-contract=off"]
RV_ARCH = ["-march=rv32im", "-mabi=ilp32"]


def _newer(out: Path, deps: list[Path]) -> bool:
    if not out.exists():
        return True
    t = out.stat().st_mtime
    return any(d.stat().st_mtime > t for d in deps)


def _run(cmd: list, **kw) -> subprocess.CompletedProcess:
    r = subprocess.run([str(c) for c in cmd], capture_output=True, text=True, **kw)
    if r.returncode != 0:
        raise RuntimeError("command failed:\n%s\n%s%s" % (" ".join(str(c) for c in cmd), r.stdout, r.stderr))
    if r.stderr.strip():
        print(r.stderr, file=sys.stderr)
    return r


def build_dll(force: bool = False) -> Path:
    out_dir = BUILD / "track_host"
    out_dir.mkdir(parents=True, exist_ok=True)
    dll = out_dir / "track_host.dll"
    deps = [LIB / s for s in LIB_SRCS + LIB_HDRS] + [HOST / "track_host.c", Path(__file__)]
    if force or _newer(dll, deps):
        _run([MINGW_GCC, *COMMON_CFLAGS, "-O2", "-shared", "-static-libgcc", "-o", dll,
              HOST / "track_host.c", *[LIB / s for s in LIB_SRCS]])
    return dll


def _sizes(files: list[Path]) -> dict[str, tuple[int, int, int]]:
    out = _run([RV_SIZE, *files]).stdout.splitlines()[1:]
    res = {}
    for line in out:
        parts = line.split()
        res[Path(parts[5]).name] = (int(parts[0]), int(parts[1]), int(parts[2]))
    return res


def build_rv(force: bool = False, opt: str = "-Os") -> dict:
    out_dir = BUILD / "rv"
    out_dir.mkdir(parents=True, exist_ok=True)
    objs = []
    hdrs = [LIB / h for h in LIB_HDRS]
    for s in LIB_SRCS:
        o = out_dir / (Path(s).stem + ".o")
        if force or _newer(o, [LIB / s, *hdrs, Path(__file__)]):
            _run([RV_GCC, *COMMON_CFLAGS, opt, *RV_ARCH, "-ffreestanding", "-fno-builtin", "-c",
                  LIB / s, "-o", o])
        objs.append(o)
    elf = out_dir / "rv_bench.elf"
    if force or _newer(elf, objs + [HOST / "rv_bench.c", HOST / "rv_bench.ld"]):
        _run([RV_GCC, *COMMON_CFLAGS, opt, *RV_ARCH, "-ffreestanding", "-fno-builtin", "-nostdlib",
              "-nostartfiles", "-Wl,-T," + str(HOST / "rv_bench.ld").replace("\\", "/"),
              "-Wl,--undefined=bench_init", "-Wl,--undefined=bench_step",
              "-Wl,--undefined=bench_service", "-Wl,--no-warn-rwx-segments",
              "-o", elf, HOST / "rv_bench.c", *objs, "-lgcc"])
    sizes = _sizes(objs + [elf])
    lib_text = sum(sizes[o.name][0] for o in objs)
    return {"objects": objs, "elf": elf, "sizes": sizes, "lib_text": lib_text, "nm": RV_NM}


def main() -> None:
    dll = build_dll(force="--force" in sys.argv)
    print("host DLL:", dll)
    rv = build_rv(force="--force" in sys.argv)
    print("rv32im -Os sizes (text data bss):")
    for name, (t, d, b) in rv["sizes"].items():
        print("  %-14s %6d %5d %6d" % (name, t, d, b))
    print("  library .text total: %d bytes" % rv["lib_text"])


if __name__ == "__main__":
    main()
