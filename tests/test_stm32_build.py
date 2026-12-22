"""Cross-build of firmware/stm32 (arm-none-eabi-gcc, TinyUSB, CMSIS) and checks on the image:

* the build succeeds with -Werror for the G474 (default), the G473 fall-back (FW-13), CLOCK_PLAN=168 and BMS=1 (the
  battery + e-paper top board: no ENA on PA3, the gauge code linked in);
* flash / RAM / CCM use (reported; flash < 512 KiB, RAM leaves the 4 KiB stack);
* FW-13: Reset_Handler sets PWR_CR3.UCPD_DBDIS before its first branch (before the C runtime is set up);
* the NSS interrupt path lives in CCM SRAM and never reaches into the flash (its 20 us budget must not depend on
  flash wait states): its vector points into CCM and no CCM literal / branch target is a flash address;
* the status block sits at 0x20000000 (README: J-Link "mem32 0x20000000 1F");
* nothing touches the HRTIM (absent on the G473, FW-13).

Skips (listed as lost coverage by conftest.py) when the toolchain, GNU make or the deps are missing:
glonass/devpaths.py ARM_GCC_DIR / STM32_DEPS_DIR / XPACK_BUILD_TOOLS_DIR, scripts/fetch_stm32_deps.py.
"""

from __future__ import annotations

import os
import re
import subprocess
from pathlib import Path

import pytest

from glonass import devpaths

REPO = Path(__file__).resolve().parents[1]
STM32 = REPO / "firmware" / "stm32"
GCC_BIN = devpaths.arm_gcc_bin()
GCC = GCC_BIN / "arm-none-eabi-gcc.exe"
DEPS = devpaths.stm32_deps_dir()
MAKE = devpaths.xpack_make_bin() / "make.exe"
DEP_DIRS = ("tinyusb-0.21.0", "cmsis-device-g4-1.2.6", "CMSIS_6-6.4.0")

# test-level skips (not a module-level skip): conftest.py lists them as lost coverage
pytestmark = [
    pytest.mark.skipif(not GCC.exists(), reason="arm-none-eabi-gcc not installed (ARM_GCC_DIR)"),
    pytest.mark.skipif(not all((DEPS / d).is_dir() for d in DEP_DIRS),
                       reason="STM32 deps not installed (STM32_DEPS_DIR; scripts/fetch_stm32_deps.py)"),
    pytest.mark.skipif(not MAKE.exists(), reason="GNU make not installed (XPACK_BUILD_TOOLS_DIR)"),
]

VARIANTS = {"g474": {}, "g473": {"MCU": "G473"}, "plan168": {"CLOCK_PLAN": "168"}, "bms": {"BMS": "1"}}
_built: dict[str, Path] = {}


def build(variant: str) -> Path:
    if variant in _built:
        return _built[variant]
    out = devpaths.build("stm32", f"test_{variant}")
    env = dict(os.environ)
    env["PATH"] = os.pathsep.join([str(devpaths.xpack_make_bin()), str(GCC_BIN), env.get("PATH", "")])
    args = [f"{k}={v}" for k, v in VARIANTS[variant].items()]
    cmd = [str(MAKE), "-C", str(STM32), "-j8", f"OUT={out.as_posix()}", f"ARM_GCC_DIR={GCC_BIN.parent.as_posix()}",
           f"STM32_DEPS_DIR={DEPS.as_posix()}", *args]
    r = subprocess.run(cmd, capture_output=True, text=True, env=env, timeout=600)
    (out.parent / f"test_{variant}.log").write_text(" ".join(cmd) + "\n" + r.stdout + r.stderr, encoding="utf-8")
    assert r.returncode == 0, (r.stdout + r.stderr)[-4000:]
    elf = out / "stm32_bridge.elf"
    assert elf.exists() and (out / "stm32_bridge.bin").exists() and (out / "stm32_bridge.hex").exists()
    _built[variant] = elf
    return elf


def tool(name: str, *args) -> str:
    r = subprocess.run([str(GCC_BIN / f"arm-none-eabi-{name}.exe"), *map(str, args)], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    return r.stdout


def sections(elf: Path) -> dict[str, tuple[int, int, int, bool]]:
    """name -> (size, vma, lma, loaded) of the allocated sections (loaded: has contents in the image)."""
    out = {}
    pat = r"^\s*\d+\s+(\S+)\s+([0-9a-f]{8})\s+([0-9a-f]{8})\s+([0-9a-f]{8})\s+\S+\s+\S+\n\s+([A-Z, ]+)$"
    for m in re.finditer(pat, tool("objdump", "-h", elf), re.M):
        out[m.group(1)] = (int(m.group(2), 16), int(m.group(3), 16), int(m.group(4), 16), "LOAD" in m.group(5))
    return out


def memory_use(elf: Path) -> dict[str, int]:
    s = sections(elf)
    flash = sum(size for size, vma, lma, load in s.values() if load and 0x08000000 <= lma < 0x08080000)
    ram = sum(size for size, vma, lma, load in s.values() if 0x20000000 <= vma < 0x20018000)
    ccm = sum(size for size, vma, lma, load in s.values() if 0x10000000 <= vma < 0x10008000)
    return {"flash": flash, "ram": ram, "ccm": ccm}


def symbols(elf: Path) -> dict[str, int]:
    out = {}
    for line in tool("nm", elf).splitlines():
        p = line.split()
        if len(p) == 3:
            out[p[2]] = int(p[0], 16)
    return out


@pytest.mark.parametrize("variant", list(VARIANTS))
def test_cross_build(variant):
    elf = build(variant)
    use = memory_use(elf)
    print(f"\nfirmware/stm32 {variant}: flash {use['flash']} B of 512 KiB, RAM {use['ram']} B of 96 KiB "
          f"(+ 4 KiB stack), CCM {use['ccm']} B of 32 KiB")
    # the USB bridge with the position engine (firmware/lib/engine + the solver + libm, ~85 KB): far below the 512 KiB
    assert 8_000 < use["flash"] < 160 * 1024
    assert use["ram"] + 4096 <= 96 * 1024 and use["ccm"] < 32 * 1024
    s = sections(elf)
    assert s[".isr_vector"][1] == 0x08000000 and s[".status"][1] == 0x20000000


def test_vectors_and_nss_path_in_ccm():
    elf = build("g474")
    sym = symbols(elf)
    raw = tool("objdump", "-s", "-j", ".isr_vector", elf)
    words = []
    for line in raw.splitlines():
        m = re.match(r"^ ([0-9a-f]{7,8}) ((?:[0-9a-f]{8} ?){1,4})", line)
        if m:
            words += [int.from_bytes(bytes.fromhex(w), "little") for w in m.group(2).split()]
    assert words[0] == 0x20018000  # stack top: the end of SRAM1 + SRAM2
    assert words[1] == sym["Reset_Handler"] | 1
    exti4, usb_lp, usb_hp = 16 + 10, 16 + 20, 16 + 19  # stm32g474xx.h IRQn
    assert words[exti4] == sym["EXTI4_IRQHandler"] | 1 and 0x10000000 <= words[exti4] < 0x10008000
    assert words[usb_lp] == sym["USB_LP_IRQHandler"] | 1 and words[usb_hp] == sym["USB_HP_IRQHandler"] | 1
    assert all(words[16:16 + 102]), "an IRQ vector is 0"
    assert sym["g_status"] == 0x20000000
    for f in ("link_take_frame", "link_build_frame", "crc8_hot", "crc8_t", "EXTI4_IRQHandler"):
        assert 0x10000000 <= sym[f] < 0x10008000, f
    # nothing in CCM refers to the flash: no literal, no branch target (the NSS path's timing is flash-free)
    dis = tool("objdump", "-d", "-j", ".ramfunc", elf)
    lits = [int(m.group(1), 16) for m in re.finditer(r"\.word\s+0x([0-9a-f]{8})", dis)]
    targets = [int(m.group(1), 16) for m in re.finditer(r"\sb(?:l|lx)?(?:\.[nw])?\s+([0-9a-f]{8})\s", dis)]
    assert lits and not [hex(a) for a in lits + targets if 0x08000000 <= a < 0x08080000]


def test_reset_handler_disables_dead_battery_first():
    """FW-13: PWR_CR3.UCPD_DBDIS (bit 14 at PWR 0x40007000 + 8) is set before Reset_Handler's first branch."""
    dis = tool("objdump", "-d", f"--disassemble=Reset_Handler", build("g474"))
    body = dis[dis.index("<Reset_Handler>:"):]
    first_branch = re.search(r"\t(b|bl|blx|bx|cb[n]?z|b[a-z]{2})(\.[nw])?\s", body)
    prefix = body[:first_branch.start()]
    assert "#16384" in prefix and re.search(r"str\s+r\d+, \[r\d+, #8\]", prefix)
    assert re.search(r"str\s+r\d+, \[r\d+, #88\]", prefix)  # RCC_APB1ENR1 (0x58): PWREN first
    pool = [int(m.group(1), 16) for m in re.finditer(r"\.word\s+0x([0-9a-f]{8})", body)]
    assert 0x40007000 in pool and 0x40021000 in pool


def test_bms_build_has_no_ena():
    """BMS=1: PA3 is the MAX17048's open-drain ALRT# on the top board, so the reset handler must not drive it (the
    breakout build makes it a low output there: GPIOA = 0x48000000, an immediate, then MODER bits 7:6 = 01) and
    nothing may call epd_power().  The UCPD dead-battery disable still comes first (FW-13, PB4 / PB6 are PGOOD# and
    the gauge's SCL)."""
    gpioa = {}
    for variant in ("g474", "bms"):
        dis = tool("objdump", "-d", "--disassemble=Reset_Handler", build(variant))
        body = dis[dis.index("<Reset_Handler>:"):]
        pool = [int(m.group(1), 16) for m in re.finditer(r"\.word\s+0x([0-9a-f]{8})", body)]
        gpioa[variant] = "#1207959552" in body or 0x48000000 in pool
        first_branch = re.search(r"\t(b|bl|blx|bx|cb[n]?z|b[a-z]{2})(\.[nw])?\s", body)
        assert "#16384" in body[:first_branch.start()], variant  # PWR_CR3.UCPD_DBDIS before the first branch
    assert gpioa == {"g474": True, "bms": False}
    sym = symbols(build("bms"))
    assert "epd_power" not in sym and "epd_power" in symbols(build("g474"))
    assert {"battery_init", "battery_poll", "battery_view"} <= sym.keys()


def test_no_hrtim():
    src = "".join(p.read_text(encoding="utf-8") for p in (STM32 / "src").glob("*.[ch]"))
    assert not re.search(r"HRTIM\w*(->|_)", src)  # no HRTIM register or bit name in the code (comments may say it)
    assert not any(k.startswith("HRTIM") for k in symbols(build("g474")))


def test_nav_bench_builds(mingw_gcc):
    """The position-solver bench (bench/nav_bench.c, `make bench`): the nav library and libm for the M4F, linked
    with the bridge's start-up and clock code, its result block where the status block is.  On the first
    board (firmware/stm32/host/nav_bench.py) it ran bit-identical to the host build: cold fix 49.3 ms, warm 33.6 ms,
    1 Hz steady state 17.9 ms at 144 MHz; the navigation filter bit-identical too, its 1 Hz epoch 28.3 ms with 8
    satellites."""
    import sys

    sys.path.insert(0, str(STM32 / "host"))
    import nav_bench

    out = devpaths.build("stm32", "test_nav_bench")
    assert nav_bench.main(["--write-epoch", "--epoch", str(out / "epoch.c")]) == 0
    env = dict(os.environ)
    env["PATH"] = os.pathsep.join([str(devpaths.xpack_make_bin()), str(GCC_BIN), env.get("PATH", "")])
    cmd = [str(MAKE), "-C", str(STM32), "MCU=G473", f"OUT={out.as_posix()}/fw", f"BENCH_OUT={out.as_posix()}/bench",
           f"BENCH_EPOCH={(out / 'epoch.c').as_posix()}", f"ARM_GCC_DIR={GCC_BIN.parent.as_posix()}",
           f"STM32_DEPS_DIR={DEPS.as_posix()}", "bench"]
    r = subprocess.run(cmd, capture_output=True, text=True, env=env, timeout=600)
    assert r.returncode == 0, (r.stdout + r.stderr)[-4000:]
    elf = out / "bench" / "nav_bench.elf"
    assert (out / "bench" / "nav_bench.hex").exists()
    assert symbols(elf)["g_bench"] == 0x20000000  # read over SWD at the status block's address
    assert memory_use(elf)["flash"] < 64 * 1024
