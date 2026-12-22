/* display.h -- the e-ink status screen: position and key receiver figures on the 296 x 128 panel (src/epd.h).
 *
 * display_poll (main loop) renders the screen once a second from the engine's last epoch (engine_port_view) and the
 * STM32's own state, and starts a panel update only when the picture changed and
 *   - the state (the header's word: NO FPGA CLOCK ... 3D FIX) changed and held DISPLAY_SETTLE_MS, at most one update
 *     per DISPLAY_MIN_GAP_MS, or
 *   - DISPLAY_PERIOD_MS passed since the last update (the clock and the position move on).
 * Every update is a full refresh (it flashes for ~2-3 s).  The screen keeps its picture without power, so it shows
 * the time it was drawn ("UTC"), and the uptime: a frozen screen is not a live one.
 *
 * The renderer (display_category, display_render) has no hardware access: firmware/stm32/host/display_preview.c
 * draws sample screens with it on the PC.
 *
 * BMS=1 (-DBMS_BOARD): the battery + e-paper top board's 264 x 176 panel (src/epd.h): the same figures in a taller
 * layout, the battery's charge in the header and a battery line at the bottom (src/battery.h), and a BATTERY LOW
 * screen before the board's 3.17 V cut-off (the e-paper keeps it after the power is gone).  A change of BATTERY LOW or
 * of USB power counts like a change of the header's state word.  There is no ENA: DISPLAY_POWER_MS / DISPLAY_NOCLK_MS
 * then only hold back the first refresh (the panel's booster load) until the board is up, as with the breakout. */
#ifndef STM32_DISPLAY_H
#define STM32_DISPLAY_H

#include <stdint.h>

#include "engine_port.h"

#ifdef BMS_BOARD
#include "battery.h"
#define DISPLAY_W 264
#define DISPLAY_H 176
#else
#define DISPLAY_W 296
#define DISPLAY_H 128
#endif

#ifndef DISPLAY_PERIOD_MS
#define DISPLAY_PERIOD_MS 60000u
#endif
#define DISPLAY_MIN_GAP_MS 10000u
#define DISPLAY_SETTLE_MS 5000u
#define DISPLAY_FIRST_MS 4000u   /* the first picture after reset, at the earliest */
#define DISPLAY_POWER_MS 2000u   /* the breakout is switched on (ENA) this long after the FPGA's clock arrives */
#define DISPLAY_NOCLK_MS 30000u  /* ... or after this long without it (then it shows NO FPGA CLOCK) */
#define DISPLAY_SETTLE_PWR_MS 300u /* from switching it on to the first panel reset */
#define DISPLAY_STALE_MS 5000u   /* no epoch for this long: NO EPOCHS */

/* DISPLAY_ROTATE 0 or 1: the two landscape orientations (180 degrees apart) */
#ifndef DISPLAY_ROTATE
#define DISPLAY_ROTATE 0
#endif

enum display_cat {
    DCAT_NO_CLOCK = 0, /* the STM32 runs on HSI16: the FPGA does not drive MCU_CLK_19M2 */
    DCAT_NO_LINK,      /* no good SPI frame from the FPGA lately */
    DCAT_NO_EPOCHS,    /* the link runs, the engine gets no epochs */
    DCAT_SEARCHING,    /* epochs, nothing tracked */
    DCAT_TRACKING,     /* tracked, no fix, no time-only solution */
    DCAT_TIME_ONLY,    /* time from the held position */
    DCAT_COAST,        /* the navigation filter coasts (an estimate, not a fix) */
    DCAT_FIX2D,        /* height-aided or < 4 pseudoranges */
    DCAT_FIX3D,
};

typedef struct {
    uint32_t now_ms;   /* STM32 uptime */
    uint8_t clk_run, link_up, stale;
#ifdef BMS_BOARD
    battery_view_t bat;
#endif
} display_env_t;

typedef struct {       /* the last position fix, shown while there is none */
    uint8_t has, has_utc;
    int32_t lat_e7, lon_e7, alt_msl_cm;
    uint32_t utc_cs;
} display_last_t;

int display_category(const engine_port_view_t *v, const display_env_t *env);
void display_render(uint8_t *fb, const engine_port_view_t *v, const display_env_t *env, const display_last_t *last);
int display_pixel(const uint8_t *fb, int x, int y); /* 1 = black (the host preview) */

void display_init(void);
void display_poll(uint32_t now_ms, int clk_run, int link_up);

#endif
