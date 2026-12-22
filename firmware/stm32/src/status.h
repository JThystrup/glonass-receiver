/* The bridge's state for the bring-up, at a fixed address: the linker script puts section .status first in
 * SRAM1, so with a J-Link on J5
 *     J-Link> mem32 0x20000000 1F
 * shows it without a map file (firmware/stm32/README.md "Status block" lists the words).  Refreshed by the main
 * loop; the link counters are copies of link_t's. */
#ifndef STM32_STATUS_H
#define STM32_STATUS_H

#include <stdint.h>

#define STATUS_MAGIC   0x314D4C47u /* "GLM1" */
#define STATUS_VERSION 0x00010000u /* firmware 1.0 */

enum clock_state {
    CLK_BOOT = 0,      /* HSI16, nothing started yet */
    CLK_WAIT_HSE = 1,  /* HSE bypass on, waiting for MCU_CLK_19M2 (the FPGA is not configured yet) */
    CLK_HSE_SETTLE = 2,
    CLK_PLL_LOCK = 3,
    CLK_RUN = 4,       /* SYSCLK from the PLL, HSI16 off */
};

enum usb_state {
    USBS_OFF = 0,       /* no USB clock yet (plan 144: before the PLL) */
    USBS_NO_VBUS = 1,   /* clock ok, no host on J4 (PA8 low): D+ pull-up off */
    USBS_ATTACHED = 2,  /* pull-up on, not configured by a host yet */
    USBS_MOUNTED = 3,   /* configured, port closed (DTR 0): link bytes dropped, RXRDY kept 1 */
    USBS_OPEN = 4,      /* a host has the port open (DTR 1): USB_UP = 1, bytes forwarded */
    USBS_SUSPENDED = 5,
};

typedef struct {
    uint32_t magic;         /* 0x00 STATUS_MAGIC */
    uint32_t version;       /* 0x04 */
    uint32_t clock_plan;    /* 0x08 144 or 168 */
    uint32_t clock_state;   /* 0x0C enum clock_state */
    uint32_t sysclk_hz;     /* 0x10 */
    uint32_t css_events;    /* 0x14 HSE lost after the switch (clock security system -> back to HSI16) */
    uint32_t pll_timeouts;  /* 0x18 PLL did not lock within 5 ms of HSERDY (HSE restarted) */
    uint32_t usb_state;     /* 0x1C enum usb_state */
    uint32_t vbus;          /* 0x20 PA8 debounced */
    uint32_t link_running;  /* 0x24 SPI1 armed */
    uint32_t link_up;       /* 0x28 a good frame within the last 16 */
    uint32_t peer_rxrdy;    /* 0x2C */
    uint32_t isr_last_cyc;  /* 0x30 NSS interrupt duration, CPU cycles (budget: the 20 us NSS gap) */
    uint32_t isr_max_cyc;   /* 0x34 */
    uint32_t late_rearm;    /* 0x38 NSS was low again when the re-arm finished (frame lost) */
    uint32_t resets;        /* 0x3C RCC_CSR reset flags at boot (bit 31 LPWR .. bit 25 OBL) */
    uint32_t fault_pc;      /* 0x40 PC of the last HardFault before the reset that followed (0: none) */
    uint32_t uptime_ms;     /* 0x44 */
    uint32_t counters[11];  /* 0x48 link_counters_t: frames_tx frames_rx bad_magic bad_crc seq_gaps tx_nolink
                                    rx_overrun short_frames rx_dropped_closed tx_payload rx_payload */
    uint32_t rx_queued;     /* 0x74 bytes waiting for the USB host */
    uint32_t tx_queued;     /* 0x78 bytes waiting for the FPGA */
} bridge_status_t;

extern volatile bridge_status_t g_status;

#endif
