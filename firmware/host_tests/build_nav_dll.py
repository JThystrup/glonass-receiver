"""Build firmware/lib/nav as a host DLL for the ctypes tests (mingw-w64), and optionally the
RISC-V object files for size reporting.

    python firmware/host_tests/build_nav_dll.py            # -> <build-root>/host_tests/fwnav.dll
    python firmware/host_tests/build_nav_dll.py --riscv    # also the rv32im size build (.o + size table)

The repo path contains a space, so every output goes to OUT_DIR (no spaces).  Rebuilds only when
a source is newer than the DLL.  Import ``dll_path()`` from tests.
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
NAV_DIR = REPO / "firmware" / "lib" / "nav"
HOST_DIR = REPO / "firmware" / "host_tests"
OUT_DIR = Path(os.environ.get("GLONASS_HOST_TESTS_BUILD") or devpaths.build("host_tests"))
MINGW_BIN = devpaths.mingw_gcc_bin()
MINGW_GCC = MINGW_BIN / "x86_64-w64-mingw32-gcc.exe"
RISCV_BIN = devpaths.riscv_gcc_bin()
RISCV_GCC = RISCV_BIN / "riscv-none-elf-gcc.exe"
RISCV_SIZE = RISCV_BIN / "riscv-none-elf-size.exe"
RISCV_NM = RISCV_BIN / "riscv-none-elf-nm.exe"

LIB_SOURCES = ["navmsg.c", "ephemeris.c", "pvt.c", "geoid.c", "nmea.c", "nav_report.c"]
# in the DLL only: the navigation filter runs on the STM32, never on the rv32 (no size audit for it here)
DLL_ONLY_SOURCES = ["nav_kf.c"]
HOST_SOURCES = ["host_api.c"]
WARN = ["-std=c99", "-Wall", "-Wextra", "-Wshadow", "-Wconversion", "-Wno-sign-conversion",
        "-Wdouble-promotion", "-Wstrict-prototypes", "-pedantic"]


def _run(cmd: list[str], cwd: Path | None = None) -> str:
    r = subprocess.run(cmd, cwd=str(cwd) if cwd else None, capture_output=True, text=True)
    if r.returncode != 0:
        raise RuntimeError("command failed (%d): %s\n%s\n%s" % (r.returncode, " ".join(cmd), r.stdout, r.stderr))
    return r.stdout + r.stderr


def _newer(target: Path, sources: list[Path]) -> bool:
    if not target.exists():
        return False
    t = target.stat().st_mtime
    return all(s.stat().st_mtime < t for s in sources)


def dll_path(force: bool = False) -> Path:
    """Build (if needed) and return the host DLL path."""
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    dll = OUT_DIR / "fwnav.dll"
    srcs = [NAV_DIR / s for s in LIB_SOURCES + DLL_ONLY_SOURCES] + [HOST_DIR / s for s in HOST_SOURCES]
    hdrs = sorted(NAV_DIR.glob("*.h"))
    if not force and _newer(dll, srcs + hdrs):
        return dll
    if not MINGW_GCC.exists():
        raise FileNotFoundError(MINGW_GCC)
    cmd = [str(MINGW_GCC), "-shared", "-O2", "-g", "-static-libgcc", "-Wl,--export-all-symbols", "-I", str(NAV_DIR)] + WARN
    cmd += ["-Werror"]  # warnings are errors for the firmware sources
    cmd += [str(s) for s in srcs] + ["-o", str(dll), "-lm"]
    log = _run(cmd)
    (OUT_DIR / "fwnav_build.log").write_text(log, encoding="utf-8")
    return dll


def load_dll():
    """ctypes.CDLL of the built library (adds the mingw runtime directory)."""
    import ctypes

    path = dll_path()
    if hasattr(os, "add_dll_directory"):
        os.add_dll_directory(str(MINGW_BIN))
    return ctypes.CDLL(str(path))


def riscv_sizes(opt: str = "-Os") -> dict[str, dict[str, int]]:
    """Cross-compile each module for rv32im/ilp32 and return {module: {text, data, bss}} (bytes).
    Also links a whole-library test image (with libm/libgcc) to report the total footprint."""
    if not RISCV_GCC.exists():
        raise FileNotFoundError(RISCV_GCC)
    out = OUT_DIR / "riscv"
    out.mkdir(parents=True, exist_ok=True)
    base = [str(RISCV_GCC), "-march=rv32im", "-mabi=ilp32", opt, "-ffunction-sections", "-fdata-sections",
            "-ffreestanding", "-fno-builtin-printf", "-std=c99", "-Wall", "-I", str(NAV_DIR)]
    sizes: dict[str, dict[str, int]] = {}
    objs = []
    for s in LIB_SOURCES:
        obj = out / (Path(s).stem + ".o")
        _run(base + ["-c", str(NAV_DIR / s), "-o", str(obj)])
        objs.append(obj)
        txt = _run([str(RISCV_SIZE), str(obj)]).splitlines()[1].split()
        sizes[Path(s).stem] = {"text": int(txt[0]), "data": int(txt[1]), "bss": int(txt[2])}
        # soft-float symbol usage per module (the audit)
        nm = _run([str(RISCV_NM), "-u", str(obj)])
        sizes[Path(s).stem]["softfloat_refs"] = sorted({ln.split()[-1] for ln in nm.splitlines()
                                                        if ln.strip() and ("df" in ln.split()[-1] or "sf" in ln.split()[-1])
                                                        and ln.split()[-1].startswith("__")})
        sizes[Path(s).stem]["libm_refs"] = sorted({ln.split()[-1] for ln in nm.splitlines()
                                                   if ln.strip() and ln.split()[-1] in
                                                   ("sqrt", "sin", "cos", "atan", "atan2", "asin", "exp", "pow",
                                                    "fmod", "floor", "ceil", "fabs", "log")})
    # whole-library link: pulls in libgcc soft-float and libm; a stub main references everything.
    stub = out / "size_main.c"
    stub.write_text(
        '#include "navmsg.h"\n#include "ephemeris.h"\n#include "pvt.h"\n#include "nmea.h"\n'
        '#include "nav_report.h"\n#include "geoid.h"\n'
        "static nav_asm_t A; static nav_decoder_t D; static nav_almanac_t AL; static glo_eph_t E[24];\n"
        "static pvt_obs_t O[14]; static pvt_config_t C; static pvt_solution_t S; static nmea_fix_t F;\n"
        "static char BUF[1024]; static pvt_meas_snapshot_t M; static pvt_rx_clock_t RC; static glo_prop_t P;\n"
        "static nav_string_t NS; static nav_report_sat_t RS[14];\n"
        "int main(void){ const glo_eph_t* by[25]={0}; uint32_t si; int32_t q; double pos[3],vel[3],clk; int i;\n"
        " nav_asm_init(&A); nav_decoder_init(&D,&AL); nav_asm_push(&A,1,&NS,&si,&q); nav_decoder_push(&D,&NS);\n"
        " for(i=0;i<24;i++){glo_eph_from_raw(&D.eph,0,&E[i]); by[i+1]=&E[i];}\n"
        " glo_sat_state(&E[0],1.0,60.0,pos,vel,&clk); glo_sat_state_incremental(&P,&E[0],2.0,1.0,120.0,pos,vel,&clk);\n"
        " pvt_config_default(&C); pvt_obs_from_snapshot(&M,0,PVT_FS_NOMINAL_HZ,&RC,&O[0]);\n"
        " pvt_rx_time_init(&RC,&O[0].transmit_time_s,1,0,PVT_FS_NOMINAL_HZ); pvt_rx_time_steer(&RC,0.0);\n"
        " pvt_solve(O,14,by,pvt_rx_time_s(&RC,0),GLO_DAY_UNKNOWN,&C,&S);\n"
        " nav_report_fix(&S,GLO_DAY_UNKNOWN,0.0,RS,14,&F); return nmea_epoch(&F,BUF,sizeof BUF) + geoid_egm96_cm(q,q);}\n",
        encoding="ascii")
    elf = out / "fwnav_size.elf"
    _run(base + ["-nostartfiles", "-Wl,--gc-sections", "-Wl,-e,main", str(stub)] + [str(o) for o in objs]
         + ["-o", str(elf), "-lm", "-lgcc"])
    txt = _run([str(RISCV_SIZE), str(elf)]).splitlines()[1].split()
    sizes["TOTAL_linked(lib+libm+libgcc)"] = {"text": int(txt[0]), "data": int(txt[1]), "bss": int(txt[2])}
    # per-symbol sizes of the soft-float / libm parts pulled in
    nm = _run([str(RISCV_NM), "-S", "--size-sort", str(elf)])
    lib = 0
    for ln in nm.splitlines():
        parts = ln.split()
        if len(parts) >= 4 and parts[2].lower() in ("t", "w"):
            name = parts[3]
            if name.startswith("__") or name in ("sqrt", "sin", "cos", "atan", "atan2", "asin", "exp", "pow",
                                                  "fmod", "floor", "ceil", "fabs", "__ieee754_sqrt"):
                lib += int(parts[1], 16)
    sizes["libgcc+libm_text_estimate"] = {"text": lib, "data": 0, "bss": 0}
    return sizes


def main(argv: list[str]) -> int:
    p = dll_path(force="--force" in argv)
    print("host DLL:", p)
    if "--riscv" in argv:
        import json

        s = riscv_sizes()
        print(json.dumps(s, indent=1))
        (OUT_DIR / "riscv_sizes.json").write_text(json.dumps(s, indent=1), encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
