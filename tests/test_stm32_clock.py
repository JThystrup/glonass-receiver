"""The STM32G474 clock plan (firmware/stm32/src/clock_plan.h, hardware/FIRMWARE_REQUIRED.md FW-8 / FW-9).

The register words the firmware writes (RCC_PLLCFGR, RCC_CFGR during and after the switch, RCC_CCIPR CLK48SEL,
FLASH_ACR, PWR_CR5.R1MODE) come from the host build of clock_plan.h (the same inline function src/clock.c calls);
they are decoded here with RM0440's field layout, written out independently, and every clock that results is
run through gateware/build.py's FW-9 rule.  src/clock.c checks the field positions against the CMSIS header at
compile time (tests/test_stm32_build.py builds it).
"""

from __future__ import annotations

import importlib.util
import re
import sys
from fractions import Fraction
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[1]
STM32 = REPO / "firmware" / "stm32"
MHZ = Fraction(1_000_000)


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    spec.loader.exec_module(mod)
    return mod


H = _load("stm32_host_clock_tests", STM32 / "host" / "stm32_host.py")
BUILD = _load("glonass_gateware_build_stm32", REPO / "gateware" / "build.py")


@pytest.fixture(scope="module")
def lib(mingw_gcc):
    return H.load(H.build_dll())


# RM0440 field layouts (independent of clock_plan.h's CP_* macros)
_HPRE = {8: 2, 9: 4, 10: 8, 11: 16, 12: 64, 13: 128, 14: 256, 15: 512}
_PPRE = {4: 2, 5: 4, 6: 8, 7: 16}


def decode(w: dict) -> dict:
    pll = w["pllcfgr"]
    d = {"src": pll & 3, "m": ((pll >> 4) & 0xF) + 1, "n": (pll >> 8) & 0x7F, "pen": (pll >> 16) & 1,
         "qen": (pll >> 20) & 1, "q": 2 * (((pll >> 21) & 3) + 1), "ren": (pll >> 24) & 1,
         "r": 2 * (((pll >> 25) & 3) + 1), "pdiv": pll >> 27}
    hse = Fraction(w["hse_hz"])
    d["hse"] = hse
    d["pfd"] = hse / d["m"]
    d["vco"] = d["pfd"] * d["n"]
    d["pllr"] = d["vco"] / d["r"]
    d["pllq"] = d["vco"] / d["q"] if d["qen"] else None
    for key, cfgr in (("final", w["cfgr_final"]), ("step", w["cfgr_step"])):
        sw = cfgr & 3
        sysclk = {3: d["pllr"], 2: hse, 1: Fraction(16_000_000)}[sw]
        hclk = sysclk / _HPRE.get((cfgr >> 4) & 0xF, 1)
        d[key] = {"sw": sw, "sysclk": sysclk, "hclk": hclk, "pclk1": hclk / _PPRE.get((cfgr >> 8) & 7, 1),
                  "pclk2": hclk / _PPRE.get((cfgr >> 11) & 7, 1)}
    sel = (w["ccipr_clk48"] >> 26) & 3
    d["clk48sel"] = sel
    d["usb"] = {2: d["pllq"], 0: Fraction(48_000_000)}.get(sel)
    d["latency"] = w["flash_acr"] & 0xF
    d["prften"], d["icen"], d["dcen"] = (w["flash_acr"] >> 8) & 1, (w["flash_acr"] >> 9) & 1, (w["flash_acr"] >> 10) & 1
    d["dbg_swen"] = (w["flash_acr"] >> 18) & 1
    d["boost"] = w["r1mode"] == 0
    d["hsi48"] = bool(w["hsi48_on"])
    return d


def required_ws(hclk: Fraction, boost: bool) -> int:
    """RM0440 Table 9: range 1 boost 34 MHz per wait state (<= 170 MHz), range 1 normal 30 MHz (<= 150 MHz)."""
    step = Fraction(34 if boost else 30) * MHZ
    return -(-hclk // step) - 1


def enabled_clocks(d: dict) -> dict[str, Fraction]:
    """Every clock the plan runs once the switch is done (steady state)."""
    c = {"HSE (MCU_CLK_19M2, PF0 bypass)": d["hse"], "PLL input / PFD (HSE / M)": d["pfd"], "PLL VCO": d["vco"],
         "PLLR = SYSCLK": d["pllr"], "HCLK": d["final"]["hclk"], "PCLK1": d["final"]["pclk1"],
         "PCLK2 (SPI1 kernel)": d["final"]["pclk2"], "USB 48 MHz": d["usb"]}
    if d["qen"]:
        c["PLLQ"] = d["pllq"]
    if d["pen"]:
        c["PLLP"] = d["vco"] / max(2, d["pdiv"])
    if d["hsi48"]:
        c["HSI48 (CRS-trimmed)"] = Fraction(48_000_000)
    return c


def fw9(clocks: dict[str, Fraction]) -> dict[str, str]:
    out = {}
    for name, f in clocks.items():
        v = BUILD.fw9_verdict(f / MHZ, name, "carrier")
        if v:
            out[name] = v
    return out


def test_default_plan_is_144_and_meets_fw8(lib):
    assert lib.cp_default_plan() == 144
    mk = (STM32 / "Makefile").read_text(encoding="utf-8")
    assert re.search(r"^CLOCK_PLAN\s+\?= 144$", mk, re.M)
    d = decode(H.clock_words(lib, 144))
    # FW-8: the PLL from the HSE in bypass mode (19.2 MHz from the FPGA), M = 2
    assert d["src"] == 3 and d["hse"] == 19_200_000 and d["m"] == 2
    assert (d["n"], d["r"], d["q"], d["qen"], d["ren"], d["pen"]) == (30, 2, 6, 1, 1, 0)
    assert d["final"]["sysclk"] == 144_000_000 == d["final"]["hclk"] == d["final"]["pclk1"] == d["final"]["pclk2"]
    assert d["final"]["sw"] == 3
    # USB from PLLQ, exactly 48 MHz (USB FS: +/-0.25 %; this one is as good as the TCXO)
    assert d["clk48sel"] == 2 and d["usb"] == 48_000_000 and not d["hsi48"]
    # STM32G4 PLL limits (RM0440 RCC_PLLCFGR): input 2.66..16 MHz, VCO 96..344 MHz, N 8..127; range 1 normal
    assert Fraction(266, 100) * MHZ <= d["pfd"] <= 16 * MHZ
    assert 96 * MHZ <= d["vco"] <= 344 * MHZ and 8 <= d["n"] <= 127
    assert not d["boost"] and d["final"]["sysclk"] <= 150 * MHZ
    assert d["latency"] == 4 == required_ws(d["final"]["hclk"], False) and d["prften"] and d["icen"] and d["dcen"]
    # the switch transient: AHB / 2 while SYSCLK moves to the PLL (RM0440, targets above 80 MHz)
    assert d["step"]["sw"] == 3 and d["step"]["hclk"] == 72_000_000


def test_default_plan_fw9(lib):
    """Every clock of plan 144 against FW-9: all clean except the PLL's 9.6 MHz PFD, which no M avoids."""
    d = decode(H.clock_words(lib, 144))
    clocks = enabled_clocks(d)
    bad = fw9(clocks)
    assert set(bad) == {"PLL input / PFD (HSE / M)"}, bad
    assert BUILD.fw9_harmonics(d["pfd"] / MHZ) == [166, 167]  # 1593.6 and 1603.2 MHz (k = +2 is 1603.125)
    # the 19.2 MHz HSE is the allowlisted reference itself (x83 = 1593.6 MHz); everything else has no harmonic
    # in 1592.4 .. 1611.6 MHz at all
    assert BUILD.fw9_harmonics(d["hse"] / MHZ) == [83]
    for name, f in clocks.items():
        if name.startswith(("PLL input", "HSE")):
            continue
        assert BUILD.fw9_harmonics(f / MHZ) == [], name
    # the 1 us switch transient (HCLK 72 MHz) is clean too
    assert BUILD.fw9_harmonics(d["step"]["hclk"] / MHZ) == []


def test_pfd_line_is_unavoidable():
    """The PLL input must be 2.66..16 MHz; with a 19.2 MHz HSE every legal M gives a PFD below 19.2 MHz, and every
    frequency below 19.2 MHz (the window's width) has a harmonic in it.  M = 2 (FW-8) and M = 3 both put exactly
    one line in the occupied span (1603.2 MHz, 75 kHz from k = +2 / 1600.0 MHz, inside k = -4 and k = -3);
    M >= 4 put two or more there."""
    hse = Fraction(19_200_000)
    legal = [m for m in range(1, 17) if Fraction(266, 100) * MHZ <= hse / m <= 16 * MHZ]
    assert legal[0] == 2
    occupied = {}
    for m in legal:
        harm = BUILD.fw9_flash_harmonics(hse / m / MHZ)
        assert harm, m
        occupied[m] = [float(h) for n, h, clear in harm if clear <= 0]
    assert occupied[2] == [1603.2] and occupied[3] == [1600.0]
    assert all(len(v) >= 2 for m, v in occupied.items() if m >= 4)


def test_fw8_literal_plan_168(lib):
    """CLOCK_PLAN=168: FW-8's numbers (M 2, N 35, R 2, 168 MHz, range 1 boost).  The STM32G4's PLLQ divides by
    2 / 4 / 6 / 8 only, so VCO 336 MHz cannot give USB its 48 MHz: this plan takes it from HSI48 + CRS."""
    d = decode(H.clock_words(lib, 168))
    assert (d["m"], d["n"], d["r"]) == (2, 35, 2) and d["final"]["sysclk"] == 168_000_000 and d["boost"]
    assert d["vco"] == 336_000_000 and all(d["vco"] / q != 48_000_000 for q in (2, 4, 6, 8))
    assert not d["qen"] and d["clk48sel"] == 0 and d["hsi48"] and d["usb"] == 48_000_000
    # FW-8 asks for 8 wait states at 168 MHz; RM0440 Table 9 needs 4 in boost mode -- 8 is safe, only slower
    assert d["latency"] == 8 and required_ws(d["final"]["hclk"], True) == 4
    bad = fw9(enabled_clocks(d))
    assert set(bad) == {"PLL input / PFD (HSE / M)"}, bad
    # its switch transient: HCLK 84 MHz for ~1 us, x19 = 1596.0 MHz (in the window, 1.55 MHz below the occupied span)
    assert BUILD.fw9_harmonics(d["step"]["hclk"] / MHZ) == [19]
    # HSI48 stays clean only near 48 MHz: x33 reaches the window at +0.53 %, x34 at -1.25 %
    assert float(BUILD.FW9_WINDOW_LO_MHZ / 33 / 48 - 1) == pytest.approx(0.0053, abs=1e-4)
    assert float(1 - BUILD.FW9_WINDOW_HI_MHZ / 34 / 48) == pytest.approx(0.0125, abs=1e-4)


@pytest.mark.parametrize("plan", [144, 168])
def test_flash_acr_keeps_the_debugger(lib, plan):
    """src/clock.c writes FLASH_ACR whole.  Its DBG_SWEN bit (18, reset 1) must stay set: without it the SWD port on
    J5 goes dead a few ms after every reset, and a J-Link can attach only under reset (seen on the first board)."""
    assert decode(H.clock_words(lib, plan))["dbg_swen"] == 1


@pytest.mark.parametrize("plan", [144, 168])
def test_cycle_counter_is_tim2_at_hclk(lib, plan):
    """The timeouts and the ms clock count TIM2 at its APB1 timer clock, taken as HCLK: true while APB1 is undivided
    (PPRE1 = 1), across the switch too.  Not the DWT's CYCCNT: a J-Link clears DEMCR.TRCENA when it disconnects,
    and that counter stops (seen on the first board)."""
    d = decode(H.clock_words(lib, plan))
    assert d["step"]["pclk1"] == d["step"]["hclk"] and d["final"]["pclk1"] == d["final"]["hclk"]
    allsrc = "".join(p.read_text(encoding="utf-8") for p in (STM32 / "src").glob("*.c"))
    assert "TIM2->CNT" in allsrc and "DWT->" not in allsrc and "CoreDebug->" not in allsrc


def test_why_not_168_with_usb_from_the_pll():
    """No VCO gives both 168 MHz (R in 2/4/6/8) and 48 MHz (Q in 2/4/6/8): 168 / 48 = 3.5 = Q / R has no
    solution.  With the 19.2 MHz HSE, the fastest SYSCLK that has a 48 MHz Q is 144 MHz (VCO 288)."""
    best = 0
    for m in range(2, 8):
        pfd = Fraction(19_200_000, m)
        if not Fraction(266, 100) * MHZ <= pfd <= 16 * MHZ:
            continue
        for n in range(8, 128):
            vco = pfd * n
            if not 96 * MHZ <= vco <= 344 * MHZ:
                continue
            if any(vco / q == 48 * MHZ for q in (2, 4, 6, 8)):
                for r in (2, 4, 6, 8):
                    sys_ = vco / r
                    if sys_ <= 170 * MHZ and not BUILD.fw9_harmonics(sys_ / MHZ):
                        best = max(best, sys_)
                        assert sys_ != 168 * MHZ
    assert best == 144 * MHZ


def test_clock_sequence_order():
    """FW-8's order in src/clock.c: HSEBYP before HSEON; PLLCFGR before PLLON; AHB /2 and boost before the
    switch; SWS confirmed before HSI16 goes off; CSS armed; never a periodic timer (no SysTick)."""
    src = (STM32 / "src" / "clock.c").read_text(encoding="utf-8")
    body = src[src.index("void clock_init(void)"):]
    assert body.index("RCC->CR |= RCC_CR_HSEBYP;") < body.index("RCC->CR |= RCC_CR_HSEON;")
    sp = src[src.index("static void start_pll(void)"):src.index("static void switch_to_pll(void)")]
    assert sp.index("RCC_CR_CSSON") < sp.index("RCC->PLLCFGR = w[CPW_PLLCFGR];") < sp.index("RCC_CR_PLLON")
    sw = src[src.index("static void switch_to_pll(void)"):src.index("static void after_css(void)")]
    order = ["RCC_CFGR_HPRE_DIV2", "PWR_CR5_R1MODE", "w[CPW_CFGR_STEP]", "RCC_CFGR_SWS_PLL", "clock_delay_us(2u)",
             "w[CPW_CFGR_FINAL]", "RCC->CR &= ~RCC_CR_HSION;"]
    pos = [sw.index(s) for s in order]
    assert pos == sorted(pos)
    allsrc = "".join(p.read_text(encoding="utf-8") for p in (STM32 / "src").glob("*.c"))
    for used in ("SysTick_Config", "SysTick->", "IWDG->", "RCC_CSR_LSION", "RCC_BDCR_LSEON", "RCC_CFGR_MCOSEL"):
        assert used not in allsrc, used  # no LSI / LSE / MCO / periodic tick: no extra clock for FW-9 (PLLP: words)
