/* Vector table and reset handler of the STM32G474 (G473) bridge firmware.
 *
 * FW-13: the very first thing after reset is PWR_CR3.UCPD_DBDIS = 1, before the C runtime is set up, so the
 * UCPD1 dead-battery 5.1k pull-downs leave PB6 / PB4 (EXP_PB6 / EXP_PB4 on J6) within microseconds of reset. */
#include <stdint.h>

#include "stm32g4xx.h"

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss, _siramfunc, _sramfunc, _eramfunc;
extern int main(void);

/* survives a reset (section .noinit is never initialised): the last fault, for the status block */
struct noinit_rec {
    uint32_t magic;
    uint32_t fault_pc;
    uint32_t fault_ipsr;
};
__attribute__((section(".noinit"))) struct noinit_rec g_noinit;
#define NOINIT_MAGIC 0xFA017EC0u

void Reset_Handler(void);
void Default_Handler(void);
void HardFault_Handler(void);
void fault_record(uint32_t *frame);

#define WEAK_DEFAULT __attribute__((weak, alias("Default_Handler")))
void NMI_Handler(void) WEAK_DEFAULT;
void MemManage_Handler(void) WEAK_DEFAULT;
void BusFault_Handler(void) WEAK_DEFAULT;
void UsageFault_Handler(void) WEAK_DEFAULT;
void SVC_Handler(void) WEAK_DEFAULT;
void DebugMon_Handler(void) WEAK_DEFAULT;
void PendSV_Handler(void) WEAK_DEFAULT;
void SysTick_Handler(void) WEAK_DEFAULT;
void EXTI4_IRQHandler(void) WEAK_DEFAULT;
void USB_HP_IRQHandler(void) WEAK_DEFAULT;
void USB_LP_IRQHandler(void) WEAK_DEFAULT;

#define N_IRQ (FMAC_IRQn + 1) /* 102 on the G474 and the G473 */
typedef void (*vector_t)(void);

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Woverride-init"
__attribute__((section(".isr_vector"), used)) const vector_t g_vectors[16 + N_IRQ] = {
    [0] = (vector_t)(uintptr_t)&_estack,
    [1] = Reset_Handler,
    [2] = NMI_Handler,
    [3] = HardFault_Handler,
    [4] = MemManage_Handler,
    [5] = BusFault_Handler,
    [6] = UsageFault_Handler,
    [11] = SVC_Handler,
    [12] = DebugMon_Handler,
    [14] = PendSV_Handler,
    [15] = SysTick_Handler,
    [16 ... 16 + N_IRQ - 1] = Default_Handler,
    [16 + EXTI4_IRQn] = EXTI4_IRQHandler,
    [16 + USB_HP_IRQn] = USB_HP_IRQHandler,
    [16 + USB_LP_IRQn] = USB_LP_IRQHandler,
};
#pragma GCC diagnostic pop

__attribute__((noreturn, optimize("no-tree-loop-distribute-patterns"))) void Reset_Handler(void)
{
    /* FW-13 first: PWR clock on, then the dead-battery disable (RM0440 6.4.3: "recommended in all cases") */
    RCC->APB1ENR1 |= RCC_APB1ENR1_PWREN;
    (void)RCC->APB1ENR1; /* the enable takes effect before the PWR access */
    PWR->CR3 |= PWR_CR3_UCPD_DBDIS;
    /* BMS=1 (the battery + e-paper top board): PA3 is the MAX17048's open-drain ALRT# (through R28 1k), an input only.
     * It stays in its reset state (analog, not driven) until battery_init() makes it an input; the panel is powered
     * with the carrier from +3V3_DIG, so there is no ENA to hold low (src/battery.h, src/epd.h). */
#if !defined(NO_EPD) && !defined(BMS_BOARD)
    /* The e-ink breakout's ENA (PA3, J6 32) low before anything else: the breakout must stay unpowered through the
     * board's power-up (src/epd.h).  Its regulator (AP2112K) needs ~2.5 V in; the MCU leaves reset at ~1.7 V on the
     * same rising rail, so this wins the race even without the 10k pull-down that makes it certain.  display.c
     * switches it on once the FPGA's clock has run 2 s. */
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN;
    (void)RCC->AHB2ENR;
    GPIOA->BSRR = 1u << (3u + 16u);
    GPIOA->MODER = (GPIOA->MODER & ~(3u << 6)) | (1u << 6);
#endif

    SCB->VTOR = (uint32_t)(uintptr_t)g_vectors;
    SCB->CPACR |= (3u << 20) | (3u << 22); /* FPU (the build is hard-float) */
    __DSB();
    __ISB();

    uint32_t *src = &_sidata, *dst = &_sdata;
    while (dst < &_edata)
        *dst++ = *src++;
    for (dst = &_sbss; dst < &_ebss;)
        *dst++ = 0;
    src = &_siramfunc; /* NSS-interrupt code and the CRC table into CCM SRAM */
    for (dst = &_sramfunc; dst < &_eramfunc;)
        *dst++ = *src++;
    __DSB();
    __ISB();

    main();
    NVIC_SystemReset();
    for (;;) {
    }
}

/* any fault or unexpected interrupt: note where, then reset (the host sees the CDC port re-enumerate; the
 * status block shows fault_pc) */
void fault_record(uint32_t *frame)
{
    g_noinit.magic = NOINIT_MAGIC;
    g_noinit.fault_pc = frame ? frame[6] : 0xFFFFFFFFu;
    g_noinit.fault_ipsr = __get_IPSR();
    NVIC_SystemReset();
}

__attribute__((naked)) void HardFault_Handler(void)
{
    __asm volatile("tst lr, #4    \n"
                   "ite eq        \n"
                   "mrseq r0, msp \n"
                   "mrsne r0, psp \n"
                   "b fault_record\n");
}

void Default_Handler(void)
{
    fault_record(0);
}

/* the record of the previous run's fault, or 0 (main copies it into the status block) */
uint32_t startup_last_fault_pc(void)
{
    uint32_t pc = g_noinit.magic == NOINIT_MAGIC ? g_noinit.fault_pc : 0u;
    g_noinit.magic = 0;
    return pc;
}
