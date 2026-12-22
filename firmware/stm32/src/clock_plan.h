/* The STM32G474 clock plan (hardware/FIRMWARE_REQUIRED.md FW-8, FW-9): the numbers and the register words
 * src/clock.c writes, in one host-compilable header (no CMSIS: host/link_dll.c exports clock_plan_words() so
 * tests/test_stm32_clock.py decodes the words with RM0440's field layout and runs every resulting clock through
 * gateware/build.py's FW-9 rule; src/clock.c checks these bit positions against the CMSIS device header at
 * compile time).
 *
 * Start on HSI16 (reset default; 16 x 100 = 1600.000 MHz, inside channels k = -4 / -3, so it must stop),
 * wait for MCU_CLK_19M2 from the FPGA on PF0 (HSE bypass), PLL from the HSE, switch, then HSI16 OFF.
 *
 * CLOCK_PLAN 144 (default; firmware/stm32/README.md "Clock plan"):
 *   HSE 19.2 MHz / M 2 = PFD 9.6 MHz, x N 30 = VCO 288 MHz, / R 2 = SYSCLK 144 MHz, / Q 6 = 48 MHz USB.
 *   The fastest SYSCLK whose VCO also gives the USB's 48 MHz with this HSE: the STM32G4's PLLQ divides by 2, 4,
 *   6 or 8 only (RM0440 RCC_PLLCFGR PLLQ[1:0]), so VCO = 9.6 x N in 96..344 MHz has to be one of
 *   48 x {2,4,6,8} = 96 / 192 / 288 / 384 -> 288 with R 2.  It is range 1 NORMAL (<= 150 MHz): no boost.
 * CLOCK_PLAN 168 -- N 35, VCO 336, 168 MHz, range 1 boost.  336 / 48 = 7 is no PLLQ divider, so USB runs from
 *   HSI48, trimmed by the CRS to the host's SOF (48 x 33 = 1584.0, x 34 = 1632.0 MHz: clean while the CRS holds
 *   it near 48 MHz).
 *
 * FW-9 (any n x f inside 1592.4 .. 1611.6 MHz is a jammer), every clock either plan enables:
 *   HSE 19.2 MHz        x83 = 1593.6        allowlisted (the MAX2769B reference itself, gateware/build.py)
 *   PFD 9.6 MHz         x166 = 1593.6, x167 = 1603.2   NOT clean; unavoidable: the PLL input must be
 *                       2.66 .. 16 MHz, every f < 19.2 MHz has an in-window harmonic, and M = 2 is the best M
 *                       (M = 3: 6.4 x 250 = 1600.0; M = 4: 4.8 x 333 = 1598.4 and x334 = 1603.2) -- flagged
 *   VCO 288 (336) MHz   x5 = 1440 / x6 = 1728   (x4 = 1344 / x5 = 1680)   clean
 *   SYSCLK = HCLK = PCLK1 = PCLK2 144 (168) MHz   x11 = 1584 / x12 = 1728   (x9 = 1512 / x10 = 1680)   clean;
 *                       the APB prescalers stay /1 (144 / 2 = 72 is clean, but 168 / 2 = 84 has x19 = 1596.0)
 *   USB 48 MHz          x33 = 1584.0 / x34 = 1632.0   clean
 *   switch transient    HCLK = SYSCLK / 2 for >= 1 us (RM0440: AHB /2 when switching above 80 MHz):
 *                       72 MHz clean (x22 = 1584 / x23 = 1656); plan 168: 84 MHz, x19 = 1596.0 for 1 us
 *   HSI16               until the switch (and after a CSS fall-back, i.e. while the FPGA drives no clock)
 * Off for good: LSI (no IWDG), LSE (not fitted), PLLP, MCO, HSI48 in plan 144. */
#ifndef STM32_CLOCK_PLAN_H
#define STM32_CLOCK_PLAN_H

#include <stdint.h>

#ifndef CLOCK_PLAN
#define CLOCK_PLAN 144
#endif

#define CP_HSE_HZ   19200000u /* MCU_CLK_19M2, a copy of the MAX2769B CLKOUT (gateware cores/crg.py) */
#define CP_HSI16_HZ 16000000u

/* RM0440 field positions (checked against stm32g474xx.h in src/clock.c) */
#define CP_PLLCFGR_PLLSRC_HSE  (3u << 0)
#define CP_PLLCFGR_PLLM_POS    4u
#define CP_PLLCFGR_PLLN_POS    8u
#define CP_PLLCFGR_PLLPEN      (1u << 16)
#define CP_PLLCFGR_PLLQEN      (1u << 20)
#define CP_PLLCFGR_PLLQ_POS    21u
#define CP_PLLCFGR_PLLREN      (1u << 24)
#define CP_PLLCFGR_PLLR_POS    25u
#define CP_CFGR_SW_PLL         3u
#define CP_CFGR_HPRE_POS       4u
#define CP_CFGR_HPRE_DIV2      8u /* HPRE 1000b */
#define CP_CCIPR_CLK48SEL_POS  26u
#define CP_CLK48SEL_HSI48      0u
#define CP_CLK48SEL_PLLQ       2u
#define CP_FLASH_ACR_PRFTEN    (1u << 8)
#define CP_FLASH_ACR_ICEN      (1u << 9)
#define CP_FLASH_ACR_DCEN      (1u << 10)
#define CP_FLASH_ACR_DBG_SWEN  (1u << 18) /* reset 1; 0 disables the SWD port (J5) */

/* one plan */
typedef struct {
    uint32_t sysclk_hz;
    uint32_t pllm, plln, pllr, pllq; /* pllq 0: Q output off */
    uint32_t boost;                  /* 1: range 1 boost (PWR_CR5.R1MODE = 0), required above 150 MHz */
    uint32_t flash_ws;
    uint32_t usb_from_pllq;          /* 1: USB from PLLQ, 0: USB from HSI48 + CRS */
} clock_plan_t;

/* plan 144: 144 MHz range 1 normal -> 4 wait states (RM0440 Table 9: range 1 normal, 120 < HCLK <= 150 MHz).
 * plan 168: 168 MHz range 1 boost; FW-8 asks for 8 wait states ("RM0440 6.1.5 -- 8 WS at 168 MHz").  RM0440
 * Table 9 asks for 4 WS up to 170 MHz in boost mode; 8 follows FW-8 (more wait states are always safe, only
 * slower) until the two are reconciled. */
#define CLOCK_PLAN_144_INIT {144000000u, 2u, 30u, 2u, 6u, 0u, 4u, 1u}
#define CLOCK_PLAN_168_INIT {168000000u, 2u, 35u, 2u, 0u, 1u, 8u, 0u}

static inline clock_plan_t clock_plan_get(int plan)
{
    static const clock_plan_t p144 = CLOCK_PLAN_144_INIT, p168 = CLOCK_PLAN_168_INIT;
    return plan == 168 ? p168 : p144;
}

/* the register words, in this order (host/link_dll.c and tests/test_stm32_clock.py use the indices) */
enum {
    CPW_PLLCFGR = 0,  /* RCC_PLLCFGR, written with the PLL off */
    CPW_CFGR_STEP,    /* RCC_CFGR during the switch: SW = PLL, HPRE = /2 */
    CPW_CFGR_FINAL,   /* RCC_CFGR after >= 1 us: SW = PLL, HPRE = PPRE1 = PPRE2 = /1 */
    CPW_CCIPR_CLK48,  /* RCC_CCIPR CLK48SEL field (in place) */
    CPW_FLASH_ACR,    /* FLASH_ACR: latency + prefetch + caches, set before the switch */
    CPW_R1MODE,       /* PWR_CR5.R1MODE: 1 = range 1 normal, 0 = boost */
    CPW_HSE_HZ,
    CPW_SYSCLK_HZ,
    CPW_HSI48_ON,     /* 1: HSI48 + CRS run (plan 168) */
    CPW_COUNT
};

static inline void clock_plan_words(int plan, uint32_t w[CPW_COUNT])
{
    clock_plan_t p = clock_plan_get(plan);
    uint32_t pll = CP_PLLCFGR_PLLSRC_HSE | ((p.pllm - 1u) << CP_PLLCFGR_PLLM_POS) | (p.plln << CP_PLLCFGR_PLLN_POS) |
                   CP_PLLCFGR_PLLREN | ((p.pllr / 2u - 1u) << CP_PLLCFGR_PLLR_POS);
    if (p.pllq)
        pll |= CP_PLLCFGR_PLLQEN | ((p.pllq / 2u - 1u) << CP_PLLCFGR_PLLQ_POS);
    w[CPW_PLLCFGR] = pll;
    w[CPW_CFGR_STEP] = CP_CFGR_SW_PLL | (CP_CFGR_HPRE_DIV2 << CP_CFGR_HPRE_POS);
    w[CPW_CFGR_FINAL] = CP_CFGR_SW_PLL;
    w[CPW_CCIPR_CLK48] = (p.usb_from_pllq ? CP_CLK48SEL_PLLQ : CP_CLK48SEL_HSI48) << CP_CCIPR_CLK48SEL_POS;
    /* DBG_SWEN kept: without it a J-Link on J5 can attach only under reset (seen on the first board) */
    w[CPW_FLASH_ACR] = p.flash_ws | CP_FLASH_ACR_PRFTEN | CP_FLASH_ACR_ICEN | CP_FLASH_ACR_DCEN | CP_FLASH_ACR_DBG_SWEN;
    w[CPW_R1MODE] = p.boost ? 0u : 1u;
    w[CPW_HSE_HZ] = CP_HSE_HZ;
    w[CPW_SYSCLK_HZ] = p.sysclk_hz;
    w[CPW_HSI48_ON] = p.usb_from_pllq ? 0u : 1u;
}

#endif
