/* firmware/stm32: the carrier's USB bridge.  Bytes pass unchanged between the USB CDC port on J4 and the SPI
 * link to the ECP5 (docs/MCU_LINK.md); the FPGA is the SPI master.
 *
 * Main loop, no RTOS, no periodic timer interrupt:
 *   clock_poll()   FW-8 sequence: HSI16 -> wait for MCU_CLK_19M2 -> PLL -> HSI16 off; CSS fall-back
 *   SPI link       started once the PLL runs (a 12 MHz slave SCK needs PCLK2 >= 24 MHz), stopped on a CSS event
 *   USB            the D+ pull-up only while J4 has VBUS (PA8) and the USB clock runs; tud_task()
 *   bridge_poll()  CDC OUT -> link tx queue, link rx queue -> CDC IN; USB_UP = mounted && DTR; the position
 *                  engine's sentences in between whole console units (src/merge.c)
 *   engine_poll()  the link's engine channel <-> the position engine (src/engine_port.c, firmware/lib/engine)
 *   engine_port_poll() the engine's settings into the flash once they stand, so they outlive a power cycle
 *                  (src/settings.c; the page erase runs in the background)
 *   display_poll() the e-ink status screen on J6 (src/display.c, src/epd.c; build with EPD=0 to leave J6 alone)
 *   battery_poll() BMS=1 only: the top board's fuel gauge, PGOOD# and ALRT# (src/battery.c), before display_poll
 * Interrupts: EXTI4 (NSS rising edge, priority 0, src/spi_link.c), USB_HP / USB_LP (priority 2), NMI (CSS, and an
 * ECC error while the settings are read: src/settings_flash.c). */
#ifdef BMS_BOARD
#include "battery.h"
#endif
#include "board.h"
#include "clock.h"
#include "clock_plan.h"
#include "display.h"
#include "engine_port.h"
#include "merge.h"
#include "spi_link.h"
#include "status.h"
#include "stm32g4xx.h"
#include "tusb.h"

volatile bridge_status_t g_status __attribute__((section(".status")));
_Static_assert(sizeof(bridge_status_t) == 31u * 4u, "README / make status read 31 words");
_Static_assert(__builtin_offsetof(bridge_status_t, isr_max_cyc) == 0x34u, "status layout (README table)");
_Static_assert(__builtin_offsetof(bridge_status_t, counters) == 0x48u, "status layout (README table)");
_Static_assert(sizeof(((bridge_status_t *)0)->counters) == sizeof(link_counters_t), "status counters = link_counters_t");

extern uint32_t startup_last_fault_pc(void);

#define VBUS_DEBOUNCE_MS 20u

static int usb_inited, usb_connected, vbus;
static uint32_t vbus_since;
static cunit_t console_unit;   /* where the console stream stands (src/merge.c) */
static uint32_t console_ms;     /* the last console byte to the port */

/* -------------------------------------------------------------------------------------------------- tinyusb */
void USB_HP_IRQHandler(void)
{
    tud_int_handler(0);
}

void USB_LP_IRQHandler(void)
{
    tud_int_handler(0);
}

uint32_t tusb_time_millis_api(void)
{
    return clock_millis();
}

/* A break from the host (CDC SEND_BREAK; pyserial send_break(), scripts/carrier_update.py recover) resets the FPGA's
 * SoC through the link's reset frame (docs/MCU_LINK.md "Reset request"): the BIOS starts again, whatever the
 * receiver firmware is doing, and its serialboot window answers the host.  wValue 0 ends a break: ignored. */
void tud_cdc_send_break_cb(uint8_t itf, uint16_t duration_ms)
{
    (void)itf;
    if (duration_ms != 0u)
        link_request_fpga_reset(&g_link);
}

/* ------------------------------------------------------------------------------------------------- watchdog */
/* WWDG from PCLK1 (no oscillator of its own: LSI / IWDG would be one more clock to clear against FW-9).  4096 x
 * 128 x 64 PCLK1 cycles: 233 ms at 144 MHz, 2.1 s on HSI16.  The window is open (W = 0x7F); frozen while a
 * debugger halts the core. */
static void wdg_init(void)
{
#ifndef NO_WATCHDOG
    DBGMCU->APB1FZR1 |= DBGMCU_APB1FZR1_DBG_WWDG_STOP;
    RCC->APB1ENR1 |= RCC_APB1ENR1_WWDGEN;
    (void)RCC->APB1ENR1;
    WWDG->CFR = (7u << WWDG_CFR_WDGTB_Pos) | 0x7Fu;
    WWDG->CR = WWDG_CR_WDGA | 0x7Fu;
#endif
}

static inline void wdg_kick(void)
{
#ifndef NO_WATCHDOG
    WWDG->CR = 0x7Fu;
#endif
}

/* ----------------------------------------------------------------------------------------------------- GPIO */
static void gpio_init(void)
{
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN | RCC_AHB2ENR_GPIOBEN;
    (void)RCC->AHB2ENR;
    /* PA8 VBUS sense: input, no pull (R59 / R60 divider) */
    GPIOA->PUPDR &= ~(3u << (PIN_VBUS * 2u));
    GPIOA->MODER &= ~(3u << (PIN_VBUS * 2u));
    /* PA11 / PA12: input, no pull -- the USB peripheral takes them over when enabled */
    GPIOA->PUPDR &= ~((3u << (PIN_USB_DM * 2u)) | (3u << (PIN_USB_DP * 2u)));
    GPIOA->MODER &= ~((3u << (PIN_USB_DM * 2u)) | (3u << (PIN_USB_DP * 2u)));
    /* everything else keeps its reset state: analog (PA9 too, FW-13; PA10 is tied to GND and never an
     * output); PA13 / PA14 / PB3 SWD + SWO; PA15 / PB4 JTAG pulls (PB4 = EXP_PB4 on J6) */
}

static int vbus_poll(uint32_t now)
{
    int raw = (GPIOA->IDR >> PIN_VBUS) & 1u;
    if (raw == vbus)
        vbus_since = now;
    else if (now - vbus_since >= VBUS_DEBOUNCE_MS)
        vbus = raw;
    return vbus;
}

/* ------------------------------------------------------------------------------------------------------ USB */
static void usb_start(void)
{
    RCC->APB1ENR1 |= RCC_APB1ENR1_USBEN;
    (void)RCC->APB1ENR1;
    NVIC_SetPriority(USB_HP_IRQn, 2);
    NVIC_SetPriority(USB_LP_IRQn, 2);
    tusb_rhport_init_t init = {.role = TUSB_ROLE_DEVICE, .speed = TUSB_SPEED_FULL};
    tusb_init(BOARD_TUD_RHPORT, &init); /* connects (D+ pull-up) */
    usb_inited = usb_connected = 1;
}

static void bridge_poll(void)
{
    uint8_t buf[64];
    int up = usb_inited && tud_mounted() && !tud_suspended() && tud_cdc_connected();
    if (up != (int)g_link.usb_up) {
        link_set_usb_up(&g_link, up); /* down: the queue is flushed and the link drops what arrives */
        if (!up && usb_inited)
            tud_cdc_write_clear();
    }
    if (!usb_inited || !tud_mounted())
        return;
    /* PC -> FPGA: whatever the host writes (also without DTR), as long as the link queue has room; otherwise it
     * stays in TinyUSB's FIFO and the OUT endpoint NAKs the host */
    for (;;) {
        uint32_t room = link_tx_free(&g_link);
        if (room == 0u || tud_cdc_available() == 0u)
            break;
        uint32_t n = tud_cdc_read(buf, room < sizeof(buf) ? room : sizeof(buf));
        if (n == 0u)
            break;
        (void)link_tx_write(&g_link, buf, n);
    }
    /* FPGA -> PC, and the position engine's sentences between whole console units */
    if (!up) {
        engine_port_nmea_drop();
        return;
    }
    for (;;) {
        uint32_t space = tud_cdc_write_available(), n, k = 0;
        if (space == 0u)
            break;
        if (cunit_boundary(&console_unit) && engine_port_nmea_used()) {
            n = engine_port_nmea_read(buf, space < sizeof(buf) ? space : sizeof(buf));
            (void)tud_cdc_write(buf, n);
            continue;
        }
        n = link_rx_used(&g_link);
        if (n == 0u)
            break;
        n = link_rx_peek(&g_link, buf, n < space ? (n < sizeof(buf) ? n : sizeof(buf)) : (space < sizeof(buf) ? space : sizeof(buf)));
        while (k < n) { /* up to the next unit's end if a sentence waits */
            cunit_feed(&console_unit, buf[k++]);
            if (cunit_boundary(&console_unit) && engine_port_nmea_used())
                break;
        }
        (void)link_rx_read(&g_link, buf, k);
        (void)tud_cdc_write(buf, k);
        console_ms = clock_millis();
    }
    if (engine_port_nmea_used() && clock_millis() - console_ms > MERGE_IDLE_MS)
        cunit_idle(&console_unit); /* a quiet console's partial line (the BIOS prompt) is a whole unit */
    (void)tud_cdc_write_flush();
}

static int usb_poll(uint32_t now)
{
    int v = vbus_poll(now);
#if CLOCK_PLAN == 168
    if (v && !(RCC->CRRCR & RCC_CRRCR_HSI48ON))
        clock_usb_hsi48(1);
    else if (!v && !usb_connected && (RCC->CRRCR & RCC_CRRCR_HSI48ON))
        clock_usb_hsi48(0); /* FW-9: HSI48 only while a host can send the SOFs the CRS trims it to */
#endif
    if (!clock_usb_ready()) {
        if (usb_connected) { /* plan 144 after a CSS event: the USB clock (PLLQ) is gone */
            tud_disconnect();
            usb_connected = 0;
        }
        if (g_link.usb_up)
            link_set_usb_up(&g_link, 0);
        return USBS_OFF;
    }
    if (v) {
        if (!usb_inited)
            usb_start();
        else if (!usb_connected) {
            tud_connect();
            usb_connected = 1;
        }
    } else if (usb_connected) {
        tud_disconnect();
        usb_connected = 0;
    }
    if (usb_inited)
        tud_task();
    bridge_poll();
    if (!usb_connected)
        return USBS_NO_VBUS;
    if (tud_suspended())
        return USBS_SUSPENDED;
    if (!tud_mounted())
        return USBS_ATTACHED;
    return g_link.usb_up ? USBS_OPEN : USBS_MOUNTED;
}

/* ---------------------------------------------------------------------------------------------------- engine */
uint32_t engine_port_cycles(void)
{
    return clock_cycles();
}

uint32_t engine_port_cycle_hz(void)
{
    return clock_sysclk_hz(); /* TIM2 counts HCLK = SYSCLK (clock_plan.h) */
}

/* the link's engine channel both ways (the position engine solves in here: <= 50 ms, bench/nav_bench.c) */
static void engine_poll(void)
{
    uint8_t buf[64];
    uint32_t n;
    while ((n = link_eng_rx_read(&g_link, buf, sizeof(buf))) != 0u)
        engine_port_feed(buf, n);
    for (;;) {
        uint32_t room = link_eng_tx_free(&g_link);
        if (room == 0u || engine_port_take_used() == 0u)
            break;
        n = engine_port_take(buf, room < sizeof(buf) ? room : sizeof(buf));
        (void)link_eng_tx_write(&g_link, buf, n);
    }
}

/* --------------------------------------------------------------------------------------------------- status */
static void status_init(uint32_t csr)
{
    volatile uint32_t *p = (volatile uint32_t *)&g_status;
    for (uint32_t i = 0; i < sizeof(g_status) / 4u; i++)
        p[i] = 0;
    g_status.magic = STATUS_MAGIC;
    g_status.version = STATUS_VERSION;
    g_status.clock_plan = CLOCK_PLAN;
    g_status.resets = csr & 0xFE000000u;
    g_status.fault_pc = startup_last_fault_pc();
}

static void status_update(int clk, int usb, uint32_t now)
{
    g_status.clock_state = (uint32_t)clk;
    g_status.sysclk_hz = clock_sysclk_hz();
    g_status.css_events = clock_css_events();
    g_status.pll_timeouts = clock_pll_timeouts();
    g_status.usb_state = (uint32_t)usb;
    g_status.vbus = (uint32_t)vbus;
    g_status.link_running = (uint32_t)spi_link_running();
    g_status.link_up = (uint32_t)link_up(&g_link);
    g_status.peer_rxrdy = g_link.peer_rxrdy;
    g_status.isr_last_cyc = spi_link_isr_last();
    g_status.isr_max_cyc = spi_link_isr_max();
    g_status.late_rearm = spi_link_late();
    g_status.uptime_ms = now;
    const uint32_t *c = (const uint32_t *)&g_link.c;
    for (uint32_t i = 0; i < LINK_NCOUNTERS && i < sizeof(g_status.counters) / 4u; i++)
        g_status.counters[i] = c[i];
    g_status.rx_queued = link_rx_used(&g_link);
    g_status.tx_queued = link_tx_used(&g_link);
}

/* ----------------------------------------------------------------------------------------------------- main */
int main(void)
{
    uint32_t csr = RCC->CSR;
    RCC->CSR |= RCC_CSR_RMVF;
    gpio_init();
    clock_init();
    status_init(csr);
    link_init(&g_link, LINK_RX_RING);
    cunit_init(&console_unit);
    engine_port_init();
#ifdef BMS_BOARD
    battery_init();
#endif
#ifndef NO_EPD
    display_init();
#endif
    wdg_init();
    for (;;) {
        wdg_kick();
        int clk = clock_poll();
        if (clk == CLK_RUN && !spi_link_running())
            spi_link_start();
        else if (clk != CLK_RUN && spi_link_running())
            spi_link_stop();
        uint32_t now = clock_millis();
        if (clk == CLK_RUN)
            engine_poll();
        engine_port_poll(now); /* the settings into the flash once they stand (src/settings.h) */
        int usb = usb_poll(now);
#ifdef BMS_BOARD
        battery_poll(now);
#endif
#ifndef NO_EPD
        display_poll(now, clk == CLK_RUN, link_up(&g_link));
#endif
        status_update(clk, usb, now);
    }
}
