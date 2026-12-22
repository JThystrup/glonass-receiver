/* FW-8: HSI16 at reset -> HSE bypass (MCU_CLK_19M2 from the FPGA on PF0) -> PLL -> SYSCLK -> HSI16 OFF.
 *
 * The MCU has no HSE until the ECP5 is configured (0.3 - 1 s after +3V3_DIG, longer with a blank flash or while
 * the FPGA is reprogrammed): the main loop polls; an absent HSE is not a fault, and the firmware never settles
 * for HSI16.  After the switch the clock security system (CSS) watches the HSE: when the FPGA stops driving it
 * (reconfiguration), the hardware falls back to HSI16 and raises an NMI; the state machine then waits for the
 * HSE again and repeats the sequence, so HSI16 runs only while the FPGA is not configured -- i.e. while no RF
 * sampling can be going on.
 *
 * Register words: src/clock_plan.h (shared with the host tests); the switch follows RM0440's rule for targets
 * above 80 MHz (AHB /2 across the switch for at least 1 us) and, for plan 168, enters range 1 boost first. */
#include "clock.h"

#include "clock_plan.h"
#include "status.h"
#include "stm32g4xx.h"

/* the host-side words use RM0440's layout written out by hand: check it against the device header */
_Static_assert(CP_PLLCFGR_PLLSRC_HSE == (RCC_PLLCFGR_PLLSRC_0 | RCC_PLLCFGR_PLLSRC_1), "PLLSRC HSE");
_Static_assert(CP_PLLCFGR_PLLM_POS == RCC_PLLCFGR_PLLM_Pos, "PLLM");
_Static_assert(CP_PLLCFGR_PLLN_POS == RCC_PLLCFGR_PLLN_Pos, "PLLN");
_Static_assert(CP_PLLCFGR_PLLPEN == RCC_PLLCFGR_PLLPEN, "PLLPEN");
_Static_assert(CP_PLLCFGR_PLLQEN == RCC_PLLCFGR_PLLQEN, "PLLQEN");
_Static_assert(CP_PLLCFGR_PLLQ_POS == RCC_PLLCFGR_PLLQ_Pos, "PLLQ");
_Static_assert(CP_PLLCFGR_PLLREN == RCC_PLLCFGR_PLLREN, "PLLREN");
_Static_assert(CP_PLLCFGR_PLLR_POS == RCC_PLLCFGR_PLLR_Pos, "PLLR");
_Static_assert(CP_CFGR_SW_PLL == RCC_CFGR_SW_PLL, "SW");
_Static_assert((CP_CFGR_HPRE_DIV2 << CP_CFGR_HPRE_POS) == RCC_CFGR_HPRE_DIV2, "HPRE");
_Static_assert(CP_CCIPR_CLK48SEL_POS == RCC_CCIPR_CLK48SEL_Pos, "CLK48SEL");
_Static_assert(CP_FLASH_ACR_PRFTEN == FLASH_ACR_PRFTEN && CP_FLASH_ACR_ICEN == FLASH_ACR_ICEN &&
                   CP_FLASH_ACR_DCEN == FLASH_ACR_DCEN && CP_FLASH_ACR_DBG_SWEN == FLASH_ACR_DBG_SWEN, "FLASH_ACR");

uint32_t SystemCoreClock = CP_HSI16_HZ; /* CMSIS name; HCLK */

static uint32_t w[CPW_COUNT];
static volatile uint32_t css_flag;
static uint32_t state = CLK_BOOT, t0, css_events, pll_timeouts;
static uint32_t ms_last_cyc, ms_frac, ms_count;

#define HSE_SETTLE_MS 2u /* HSERDY seen: let the FPGA's clock run 2 ms before the PLL uses it */
#define PLL_LOCK_MS   5u /* PLLRDY within 5 ms or the HSE is restarted (the datasheet's lock time is ~0.1 ms) */

uint32_t clock_cycles(void)
{
    return TIM2->CNT;
}

uint32_t clock_sysclk_hz(void)
{
    return SystemCoreClock;
}

uint32_t clock_css_events(void)
{
    return css_events;
}

uint32_t clock_pll_timeouts(void)
{
    return pll_timeouts;
}

uint32_t clock_millis(void)
{
    uint32_t now = TIM2->CNT, per_ms = SystemCoreClock / 1000u;
    ms_frac += now - ms_last_cyc;
    ms_last_cyc = now;
    if (ms_frac >= per_ms) {
        ms_count += ms_frac / per_ms;
        ms_frac %= per_ms;
    }
    return ms_count;
}

void clock_delay_us(uint32_t us)
{
    uint32_t start = TIM2->CNT, n = us * (SystemCoreClock / 1000000u);
    while (TIM2->CNT - start < n) {
    }
}

static int wait_bits(volatile uint32_t *reg, uint32_t mask, uint32_t want, uint32_t max_cycles)
{
    uint32_t start = TIM2->CNT;
    while ((*reg & mask) != want)
        if (TIM2->CNT - start > max_cycles)
            return 0;
    return 1;
}

void clock_init(void)
{
    clock_plan_words(CLOCK_PLAN, w);
    /* the cycle counter: timeouts and the ms clock without a periodic timer interrupt.  TIM2 (32 bits) counts HCLK:
     * APB1 is never divided (PPRE1 = 1), so its timer clock is HCLK.  Not the DWT's CYCCNT: a J-Link clears
     * DEMCR.TRCENA when it disconnects, which stopped that counter and every timeout with it (seen on the first
     * board). */
    RCC->APB1ENR1 |= RCC_APB1ENR1_TIM2EN;
    (void)RCC->APB1ENR1;
    TIM2->PSC = 0;
    TIM2->ARR = 0xFFFFFFFFu;
    TIM2->EGR = TIM_EGR_UG; /* loads PSC, CNT = 0 */
    TIM2->CR1 = TIM_CR1_CEN;
    /* the final wait states now: more than 16 MHz needs is harmless, and the switch never outruns the flash */
    FLASH->ACR = w[CPW_FLASH_ACR];
    while ((FLASH->ACR & FLASH_ACR_LATENCY_Msk) != (w[CPW_FLASH_ACR] & FLASH_ACR_LATENCY_Msk)) {
    }
    /* FW-8 step 2: HSE in bypass mode (HSEBYP is writable only while the HSE is off) */
    RCC->CR &= ~RCC_CR_HSEON;
    RCC->CR |= RCC_CR_HSEBYP;
    RCC->CR |= RCC_CR_HSEON;
    state = CLK_WAIT_HSE;
}

static void hse_restart(void)
{
    RCC->CR &= ~(RCC_CR_PLLON | RCC_CR_CSSON);
    (void)wait_bits(&RCC->CR, RCC_CR_PLLRDY, 0, 100000u);
    RCC->CR &= ~RCC_CR_HSEON;
    (void)wait_bits(&RCC->CR, RCC_CR_HSERDY, 0, 100000u);
    RCC->CR |= RCC_CR_HSEON;
    state = CLK_WAIT_HSE;
}

static void start_pll(void)
{
    /* FW-8 step 3 (the PLL is off: PLLCFGR is writable) */
    RCC->CR |= RCC_CR_CSSON; /* the HSE is ready: from now on a lost HSE is an NMI, not a hang */
    RCC->PLLCFGR = w[CPW_PLLCFGR];
    RCC->CR |= RCC_CR_PLLON;
    t0 = TIM2->CNT;
    state = CLK_PLL_LOCK;
}

static void switch_to_pll(void)
{
    /* FW-8 step 4.  RM0440: to go above 80 MHz, HCLK = SYSCLK / 2 across the switch, then /1 after >= 1 us;
     * range 1 boost (R1MODE = 0) before SYSCLK exceeds 150 MHz; the wait states are already set. */
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_HPRE_Msk) | RCC_CFGR_HPRE_DIV2;
    if (w[CPW_R1MODE] == 0u)
        PWR->CR5 &= ~PWR_CR5_R1MODE;
    RCC->CFGR = (RCC->CFGR & ~(RCC_CFGR_SW_Msk | RCC_CFGR_HPRE_Msk | RCC_CFGR_PPRE1_Msk | RCC_CFGR_PPRE2_Msk)) |
                w[CPW_CFGR_STEP];
    if (!wait_bits(&RCC->CFGR, RCC_CFGR_SWS_Msk, RCC_CFGR_SWS_PLL, 1000000u)) {
        /* never seen on a G4; back to HSI16 and start over */
        RCC->CFGR = (RCC->CFGR & ~(RCC_CFGR_SW_Msk | RCC_CFGR_HPRE_Msk)) | RCC_CFGR_SW_HSI;
        (void)wait_bits(&RCC->CFGR, RCC_CFGR_SWS_Msk, RCC_CFGR_SWS_HSI, 1000000u);
        pll_timeouts++;
        hse_restart();
        return;
    }
    SystemCoreClock = w[CPW_SYSCLK_HZ] / 2u;
    clock_delay_us(2u);
    RCC->CFGR = (RCC->CFGR & ~(RCC_CFGR_SW_Msk | RCC_CFGR_HPRE_Msk)) | w[CPW_CFGR_FINAL];
    SystemCoreClock = w[CPW_SYSCLK_HZ];
    /* FW-8 step 5: HSI16 off -- the step that matters (16 x 100 = 1600.000 MHz) */
    RCC->CR &= ~RCC_CR_HSION;
    (void)wait_bits(&RCC->CR, RCC_CR_HSIRDY, 0, 100000u);
    /* the USB kernel clock source (plan 144: PLLQ, now running) */
    RCC->CCIPR = (RCC->CCIPR & ~RCC_CCIPR_CLK48SEL_Msk) | w[CPW_CCIPR_CLK48];
    state = CLK_RUN;
}

/* CSS: the hardware has already switched SYSCLK to HSI16 (HSION forced on), turned the HSE off and, if it fed
 * SYSCLK, the PLL.  Back to waiting for the FPGA's clock. */
static void after_css(void)
{
    css_events++;
    SystemCoreClock = CP_HSI16_HZ;
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_HPRE_Msk); /* HCLK = SYSCLK */
    hse_restart();
}

int clock_poll(void)
{
    if (css_flag) {
        css_flag = 0;
        after_css();
    }
    switch (state) {
    case CLK_WAIT_HSE:
        if (RCC->CR & RCC_CR_HSERDY) {
            t0 = TIM2->CNT;
            state = CLK_HSE_SETTLE;
        }
        break;
    case CLK_HSE_SETTLE:
        if (TIM2->CNT - t0 >= HSE_SETTLE_MS * (CP_HSI16_HZ / 1000u))
            start_pll();
        break;
    case CLK_PLL_LOCK:
        if (RCC->CR & RCC_CR_PLLRDY)
            switch_to_pll();
        else if (TIM2->CNT - t0 >= PLL_LOCK_MS * (CP_HSI16_HZ / 1000u)) {
            pll_timeouts++;
            hse_restart();
        }
        break;
    default:
        break;
    }
    return (int)state;
}

int clock_usb_ready(void)
{
    if (w[CPW_HSI48_ON])
        return (RCC->CRRCR & RCC_CRRCR_HSI48RDY) != 0u;
    return state == CLK_RUN;
}

void clock_usb_hsi48(int on)
{
    if (!w[CPW_HSI48_ON])
        return; /* plan 144: HSI48 never runs */
    if (on) {
        RCC->CRRCR |= RCC_CRRCR_HSI48ON;
        (void)wait_bits(&RCC->CRRCR, RCC_CRRCR_HSI48RDY, RCC_CRRCR_HSI48RDY, 1000000u);
        RCC->APB1ENR1 |= RCC_APB1ENR1_CRSEN;
        (void)RCC->APB1ENR1;
        /* CRS_CFGR reset value = USB SOF sync, RELOAD 47999, FELIM 34: the USB defaults */
        CRS->CR |= CRS_CR_AUTOTRIMEN | CRS_CR_CEN;
        RCC->CCIPR = (RCC->CCIPR & ~RCC_CCIPR_CLK48SEL_Msk) | w[CPW_CCIPR_CLK48];
    } else {
        CRS->CR &= ~CRS_CR_CEN;
        RCC->CRRCR &= ~RCC_CRRCR_HSI48ON;
    }
}

/* NMI: the clock security system (HSE lost), or an ECC double error while the settings area is read (a record cut
 * off as it was written: that read fails, src/settings_flash.c).  Anything else (flash ECC double error elsewhere,
 * SRAM2 parity) resets. */
extern void fault_record(uint32_t *frame);
extern int sf_nmi(void);
void NMI_Handler(void)
{
    if (RCC->CIFR & RCC_CIFR_CSSF) {
        RCC->CICR = RCC_CICR_CSSC;
        css_flag = 1;
        return;
    }
    if (sf_nmi())
        return;
    fault_record(0);
}
