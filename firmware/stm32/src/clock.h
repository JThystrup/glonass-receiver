/* FW-8 clock sequence (src/clock_plan.h has the numbers and the FW-9 analysis). */
#ifndef STM32_CLOCK_H
#define STM32_CLOCK_H

#include <stdint.h>

void clock_init(void);          /* at reset, on HSI16: flash wait states, cycle counter, HSE bypass on */
int clock_poll(void);           /* the state machine (main loop); returns enum clock_state (status.h) */
int clock_usb_ready(void);      /* the USB kernel clock runs (plan 144: PLLQ, i.e. CLK_RUN; plan 168: HSI48) */
void clock_usb_hsi48(int on);   /* plan 168 only: HSI48 + CRS (SOF sync) on / off */
uint32_t clock_sysclk_hz(void);
uint32_t clock_cycles(void);    /* TIM2, free-running at HCLK (the CPU clock) */
uint32_t clock_millis(void);    /* since reset; call at least every 25 s (the main loop does) */
void clock_delay_us(uint32_t us);
uint32_t clock_css_events(void);
uint32_t clock_pll_timeouts(void);

#endif
