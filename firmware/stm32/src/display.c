/* display.c -- see display.h. */
#include "display.h"

#include <string.h>

#include "engine.h"
#include "epd.h"
#include "epd_font.h"

/* ---- pixels ------------------------------------------------------------------------------------------------
 * The panel's memory is 296 gate lines of 128 source pixels (8 per byte, MSB first, 1 = white); the screen is
 * landscape, so screen x runs along the gates. */
static int px_index(int x, int y, int *bit)
{
#if DISPLAY_ROTATE == 0
    int sx = (int)EPD_SRC - 1 - y, gy = x;
#else
    int sx = y, gy = (int)EPD_GATES - 1 - x;
#endif
    *bit = 0x80 >> (sx & 7);
    return gy * (int)(EPD_SRC / 8u) + (sx >> 3);
}

static void px(uint8_t *fb, int x, int y, int black)
{
    int bit, i;
    if (x < 0 || y < 0 || x >= DISPLAY_W || y >= DISPLAY_H)
        return;
    i = px_index(x, y, &bit);
    if (black)
        fb[i] &= (uint8_t)~bit;
    else
        fb[i] |= (uint8_t)bit;
}

int display_pixel(const uint8_t *fb, int x, int y)
{
    int bit;
    if (x < 0 || y < 0 || x >= DISPLAY_W || y >= DISPLAY_H)
        return 0;
    return !(fb[px_index(x, y, &bit)] & bit);
}

static void fill(uint8_t *fb, int x, int y, int w, int h, int black)
{
    int i, j;
    for (j = y; j < y + h; j++)
        for (i = x; i < x + w; i++)
            px(fb, i, j, black);
}

static int text(uint8_t *fb, const epd_font_t *f, int x, int y, const char *s, int black)
{
    for (; *s; s++, x += f->w) {
        unsigned c = (uint8_t)*s - f->first, r, k;
        const uint8_t *g;
        if (c >= f->count)
            c = (unsigned)('?' - f->first);
        g = f->bits + c * f->h * f->stride;
        for (r = 0; r < f->h; r++)
            for (k = 0; k < f->w; k++)
                if (g[r * f->stride + (k >> 3)] & (0x80u >> (k & 7u)))
                    px(fb, x + (int)k, y + (int)r, black);
    }
    return x;
}

static void text_right(uint8_t *fb, const epd_font_t *f, int right, int y, const char *s, int black)
{
    text(fb, f, right - (int)strlen(s) * f->w, y, s, black);
}

/* ---- text --------------------------------------------------------------------------------------------------- */
typedef struct {
    char s[48];
    uint32_t n;
} sb_t;

static void sb_c(sb_t *b, char c)
{
    if (b->n < sizeof b->s - 1u)
        b->s[b->n++] = c;
    b->s[b->n] = 0;
}

static void sb_s(sb_t *b, const char *t)
{
    while (*t)
        sb_c(b, *t++);
}

static void sb_u(sb_t *b, uint32_t v, int width, char pad)
{
    char t[10];
    int n = 0;
    do {
        t[n++] = (char)('0' + v % 10u);
        v /= 10u;
    } while (v && n < 10);
    while (n < width && n < 10)
        t[n++] = pad;
    while (n)
        sb_c(b, t[--n]);
}

static const char *sb_reset(sb_t *b)
{
    b->n = 0;
    b->s[0] = 0;
    return b->s;
}

/* " 37.12345° N": degrees right-aligned to 3 digits so the points line up */
static void fmt_deg(sb_t *b, int32_t e7, char pos, char neg)
{
    uint32_t a = e7 < 0 ? (uint32_t)(-(int64_t)e7) : (uint32_t)e7;
    uint32_t r = (a + 50u) / 100u; /* 1e-5 degree */
    sb_u(b, r / 100000u, 3, ' ');
    sb_c(b, '.');
    sb_u(b, r % 100000u, 5, '0');
    sb_s(b, EPD_DEG " ");
    sb_c(b, e7 < 0 ? neg : pos);
}

static void fmt_m(sb_t *b, int32_t cm) /* metres, rounded */
{
    int32_t m = cm >= 0 ? (cm + 50) / 100 : -((-cm + 50) / 100);
    if (m < 0)
        sb_c(b, '-');
    sb_u(b, (uint32_t)(m < 0 ? -m : m), 1, ' ');
}

static void fmt_hhmm(sb_t *b, uint32_t utc_cs)
{
    uint32_t min = utc_cs / 6000u;
    sb_u(b, (min / 60u) % 24u, 2, '0');
    sb_c(b, ':');
    sb_u(b, min % 60u, 2, '0');
}

static void fmt_uptime(sb_t *b, uint32_t ms)
{
    uint32_t m = ms / 60000u;
    if (m < 60u) {
        sb_u(b, m, 1, ' ');
        sb_c(b, 'm');
    } else if (m < 24u * 60u) {
        sb_u(b, m / 60u, 1, ' ');
        sb_c(b, 'h');
        sb_u(b, m % 60u, 2, '0');
        sb_c(b, 'm');
    } else {
        sb_u(b, m / 1440u, 1, ' ');
        sb_c(b, 'd');
        sb_u(b, (m / 60u) % 24u, 2, '0');
        sb_c(b, 'h');
    }
}

/* ---- the screen --------------------------------------------------------------------------------------------- */
static const char *const cat_word[] = {
    "NO FPGA CLOCK", "NO FPGA LINK", "NO EPOCHS", "SEARCHING", "TRACKING", "TIME ONLY", "COASTING", "2D FIX", "3D FIX",
};

static const char *const cat_hint[] = {
    "The FPGA drives no MCU clock.", "No frames from the FPGA.", "The receiver sends no epochs.",
    "Searching for satellites.", "Tracking, no fix yet.", "", "", "", "",
};

int display_category(const engine_port_view_t *v, const display_env_t *env)
{
    uint32_t q = (v->kf_status >> 24) & 15u;
    if (!env->clk_run)
        return DCAT_NO_CLOCK;
    if (!env->link_up)
        return DCAT_NO_LINK;
    if (env->stale || v->seq == 0u)
        return DCAT_NO_EPOCHS;
    if (v->valid)
        return v->fix_type >= 3u ? DCAT_FIX3D : DCAT_FIX2D;
    if (q == 6u)
        return DCAT_COAST;
    if (v->ts == TS_HOLD || v->ts == TS_HOLD_SINGLE)
        return DCAT_TIME_ONLY;
    return v->n_tracked ? DCAT_TRACKING : DCAT_SEARCHING;
}

#ifndef BMS_BOARD
void display_render(uint8_t *fb, const engine_port_view_t *v, const display_env_t *env, const display_last_t *last)
{
    const epd_font_t *sm = &epd_font_small, *bg = &epd_font_big;
    int cat = display_category(v, env), live = cat >= DCAT_SEARCHING;
    int cur = cat >= DCAT_TIME_ONLY && live;   /* the epoch's record is a position */
    int32_t lat = 0, lon = 0, alt = 0;
    int have_pos = 0;
    uint32_t sig_dm = v->kf_status & 0xFFFFu;
    sb_t b;
    const int rx = 204;                        /* the right column */

    memset(fb, 0xFF, EPD_FB_BYTES);

    /* header */
    fill(fb, 0, 0, DISPLAY_W, 18, 1);
    text(fb, sm, 4, 2, "GLONASS L1", 0);
    text_right(fb, sm, DISPLAY_W - 4, 2, cat_word[cat], 0);

    if (cur) {
        lat = v->lat_e7;
        lon = v->lon_e7;
        alt = v->alt_msl_cm;
        have_pos = 1;
    } else if (last->has) {
        lat = last->lat_e7;
        lon = last->lon_e7;
        alt = last->alt_msl_cm;
        have_pos = 1;
    }

    /* position, large */
    if (have_pos) {
        sb_reset(&b);
        fmt_deg(&b, lat, 'N', 'S');
        text(fb, bg, 4, 21, b.s, 1);
        sb_reset(&b);
        fmt_deg(&b, lon, 'E', 'W');
        text(fb, bg, 4, 50, b.s, 1);
    } else {
        text(fb, bg, 4, 21, "NO FIX", 1);
        text(fb, sm, 4, 55, cat_hint[cat], 1);
    }

    /* right column: satellites, geometry, the filter's sigma, signal */
    if (live) {
        sb_reset(&b);
        sb_s(&b, "SAT ");
        sb_u(&b, v->n_used, 1, ' ');
        sb_c(&b, '/');
        sb_u(&b, v->n_tracked, 1, ' ');
        text(fb, sm, rx, 22, b.s, 1);
        sb_reset(&b);
        sb_s(&b, "PDOP ");
        if (v->pdop_x100 && v->valid) {
            uint32_t p = (v->pdop_x100 + 5u) / 10u;
            sb_u(&b, p / 10u, 1, ' ');
            sb_c(&b, '.');
            sb_u(&b, p % 10u, 1, ' ');
        } else
            sb_s(&b, "--");
        text(fb, sm, rx, 36, b.s, 1);
        sb_reset(&b);
        sb_s(&b, EPD_PM);
        if (sig_dm != 0xFFFFu && (cur || cat == DCAT_COAST)) {
            sb_u(&b, (sig_dm + 5u) / 10u, 1, ' ');
            sb_s(&b, " m");
        } else
            sb_s(&b, "-- m");
        text(fb, sm, rx, 50, b.s, 1);
        sb_reset(&b);
        sb_s(&b, "CN0 ");
        if (v->n_tracked)
            sb_u(&b, v->cn0_max, 1, ' ');
        else
            sb_s(&b, "--");
        text(fb, sm, rx, 64, b.s, 1);
    }

    fill(fb, 0, 80, DISPLAY_W, 1, 1);

    /* altitude, and what the position is */
    sb_reset(&b);
    if (have_pos) {
        sb_s(&b, "ALT ");
        fmt_m(&b, alt);
        sb_s(&b, " m");
        text(fb, sm, 4, 83, b.s, 1);
    }
    sb_reset(&b);
    if (cat == DCAT_TIME_ONLY)
        sb_s(&b, "HELD POSITION");
    else if (cat == DCAT_COAST)
        sb_s(&b, "ESTIMATE");
    else if (!cur && have_pos) {
        sb_s(&b, "LAST FIX");
        if (last->has_utc) {
            sb_c(&b, ' ');
            fmt_hhmm(&b, last->utc_cs);
            sb_c(&b, 'Z');
        }
    } else if (live) {
        sb_s(&b, "FIXES ");
        sb_u(&b, v->fixes, 1, ' ');
    }
    text_right(fb, sm, DISPLAY_W - 4, 83, b.s, 1);

    /* the time this picture was drawn, and the date */
    sb_reset(&b);
    sb_s(&b, "UTC ");
    if (live && v->has_utc) {
        fmt_hhmm(&b, v->utc_cs);
        if (v->has_date) {
            sb_s(&b, "  ");
            sb_u(&b, v->year, 4, '0');
            sb_c(&b, '-');
            sb_u(&b, v->month, 2, '0');
            sb_c(&b, '-');
            sb_u(&b, v->day, 2, '0');
        }
    } else
        sb_s(&b, "--:--");
    text(fb, sm, 4, 98, b.s, 1);
    sb_reset(&b);
    sb_s(&b, "UP ");
    fmt_uptime(&b, env->now_ms);
    text_right(fb, sm, DISPLAY_W - 4, 98, b.s, 1);

    /* the time source (the PPS runs while the time is valid) */
    sb_reset(&b);
    if (live && v->has_utc) {
        sb_s(&b, "TIME VALID");
        if (v->ts == TS_FIX)
            sb_s(&b, " (FIX)");
        else if (v->ts == TS_FIX_AIDED)
            sb_s(&b, " (AIDED FIX)");
        else if (v->ts == TS_HOLD || v->ts == TS_HOLD_SINGLE) {
            sb_s(&b, " (HELD, ");
            sb_u(&b, v->ts_n, 1, ' ');
            sb_s(&b, " SAT)");
        }
    } else
        sb_s(&b, "TIME NOT VALID");
    text(fb, sm, 4, 113, b.s, 1);
}
#else /* BMS_BOARD: the 264 x 176 screen of the battery + e-paper top board */

/*   y   0  header (inverted): GLONASS L1, battery icon and charge, the state word
 *   y  20  latitude, or NO FIX (big)
 *   y  48  longitude (big), or the hint
 *   y  77  rule
 *   y  80  ALT | what the position is
 *   y  94  SAT          PDOP
 *   y 108  sigma        CN0
 *   y 122  UTC and date | uptime
 *   y 136  the time source
 *   y 153  rule
 *   y 158  the battery: voltage, rate, USB | CHARGING / DISCHARGING / ...
 * BATTERY LOW: under the ALT line only UTC / uptime, then a black band with BATTERY LOW. */
static const char *const bat_word[] = {"NO GAUGE", "IDLE", "USB POWER", "CHARGING", "DISCHARGING", "BATTERY LOW"};

/* the battery in the black header: white outline, white fill for the charge */
static void bat_icon(uint8_t *fb, int x, int y, const battery_view_t *bt)
{
    fill(fb, x, y, 22, 12, 0);
    fill(fb, x + 1, y + 1, 20, 10, 1);
    fill(fb, x + 22, y + 3, 2, 6, 0);
    if (bt->present)
        fill(fb, x + 2, y + 2, (int)(battery_percent(bt->soc_x256) * 18u + 50u) / 100, 8, 0);
}

static void fmt_volts(sb_t *b, uint32_t mv) /* "3.95 V" */
{
    uint32_t cv = (mv + 5u) / 10u;
    sb_u(b, cv / 100u, 1, ' ');
    sb_c(b, '.');
    sb_u(b, cv % 100u, 2, '0');
    sb_s(b, " V");
}

static void fmt_rate(sb_t *b, int16_t crate) /* "+24%/h", "-25%/h", "0%/h"; at most 999 */
{
    int32_t r = battery_rate_pph(crate);
    if (r > 0)
        sb_c(b, '+');
    else if (r < 0)
        sb_c(b, '-');
    r = r < 0 ? -r : r;
    sb_u(b, (uint32_t)(r > 999 ? 999 : r), 1, ' ');
    sb_s(b, "%/h");
}

static void fmt_date_time(sb_t *b, const engine_port_view_t *v, int live)
{
    sb_s(b, "UTC ");
    if (live && v->has_utc) {
        fmt_hhmm(b, v->utc_cs);
        if (v->has_date) {
            sb_s(b, "  ");
            sb_u(b, v->year, 4, '0');
            sb_c(b, '-');
            sb_u(b, v->month, 2, '0');
            sb_c(b, '-');
            sb_u(b, v->day, 2, '0');
        }
    } else
        sb_s(b, "--:--");
}

void display_render(uint8_t *fb, const engine_port_view_t *v, const display_env_t *env, const display_last_t *last)
{
    const epd_font_t *sm = &epd_font_small, *bg = &epd_font_big;
    const battery_view_t *bt = &env->bat;
    int cat = display_category(v, env), live = cat >= DCAT_SEARCHING;
    int cur = cat >= DCAT_TIME_ONLY && live;   /* the epoch's record is a position */
    int bst = battery_state(bt);
    int32_t lat = 0, lon = 0, alt = 0;
    int have_pos = 0;
    uint32_t sig_dm = v->kf_status & 0xFFFFu;
    sb_t b;
    const int cx = 136;                        /* the second column */

    memset(fb, 0xFF, EPD_FB_BYTES);

    /* header: name, battery, state */
    fill(fb, 0, 0, DISPLAY_W, 18, 1);
    text(fb, sm, 4, 2, "GLONASS L1", 0);
    bat_icon(fb, 90, 3, bt);
    sb_reset(&b);
    if (bt->present) {
        sb_u(&b, battery_percent(bt->soc_x256), 1, ' ');
        sb_c(&b, '%');
    } else
        sb_s(&b, "--");
    text(fb, sm, 118, 2, b.s, 0);
    text_right(fb, sm, DISPLAY_W - 4, 2, cat_word[cat], 0);

    if (cur) {
        lat = v->lat_e7;
        lon = v->lon_e7;
        alt = v->alt_msl_cm;
        have_pos = 1;
    } else if (last->has) {
        lat = last->lat_e7;
        lon = last->lon_e7;
        alt = last->alt_msl_cm;
        have_pos = 1;
    }

    /* position, large */
    if (have_pos) {
        sb_reset(&b);
        fmt_deg(&b, lat, 'N', 'S');
        text(fb, bg, 4, 20, b.s, 1);
        sb_reset(&b);
        fmt_deg(&b, lon, 'E', 'W');
        text(fb, bg, 4, 48, b.s, 1);
    } else {
        text(fb, bg, 4, 20, "NO FIX", 1);
        text(fb, sm, 4, 54, cat_hint[cat], 1);
    }

    fill(fb, 0, 77, DISPLAY_W, 1, 1);

    /* altitude, and what the position is */
    sb_reset(&b);
    if (have_pos) {
        sb_s(&b, "ALT ");
        fmt_m(&b, alt);
        sb_s(&b, " m");
        text(fb, sm, 4, 80, b.s, 1);
    }
    sb_reset(&b);
    if (cat == DCAT_TIME_ONLY)
        sb_s(&b, "HELD POSITION");
    else if (cat == DCAT_COAST)
        sb_s(&b, "ESTIMATE");
    else if (!cur && have_pos) {
        sb_s(&b, "LAST FIX");
        if (last->has_utc) {
            sb_c(&b, ' ');
            fmt_hhmm(&b, last->utc_cs);
            sb_c(&b, 'Z');
        }
    } else if (live) {
        sb_s(&b, "FIXES ");
        sb_u(&b, v->fixes, 1, ' ');
    }
    text_right(fb, sm, DISPLAY_W - 4, 80, b.s, 1);

    if (bst == BAT_LOW) {
        /* the time it was drawn (the board switches itself off soon after), then the warning */
        sb_reset(&b);
        fmt_date_time(&b, v, live);
        text(fb, sm, 4, 94, b.s, 1);
        sb_reset(&b);
        sb_s(&b, "UP ");
        fmt_uptime(&b, env->now_ms);
        text_right(fb, sm, DISPLAY_W - 4, 94, b.s, 1);
        fill(fb, 0, 110, DISPLAY_W, DISPLAY_H - 110, 1);
        text(fb, bg, (DISPLAY_W - 11 * bg->w) / 2, 116, "BATTERY LOW", 0);
        sb_reset(&b);
        fmt_volts(&b, bt->vcell_mv);
        sb_s(&b, "  CHARGE OR SWITCH OFF");
        text(fb, sm, (DISPLAY_W - (int)b.n * sm->w) / 2, 152, b.s, 0);
        return;
    }

    /* satellites, geometry, the filter's sigma, signal */
    if (live) {
        sb_reset(&b);
        sb_s(&b, "SAT ");
        sb_u(&b, v->n_used, 1, ' ');
        sb_c(&b, '/');
        sb_u(&b, v->n_tracked, 1, ' ');
        text(fb, sm, 4, 94, b.s, 1);
        sb_reset(&b);
        sb_s(&b, "PDOP ");
        if (v->pdop_x100 && v->valid) {
            uint32_t p = (v->pdop_x100 + 5u) / 10u;
            sb_u(&b, p / 10u, 1, ' ');
            sb_c(&b, '.');
            sb_u(&b, p % 10u, 1, ' ');
        } else
            sb_s(&b, "--");
        text(fb, sm, cx, 94, b.s, 1);
        sb_reset(&b);
        sb_s(&b, EPD_PM);
        if (sig_dm != 0xFFFFu && (cur || cat == DCAT_COAST)) {
            sb_u(&b, (sig_dm + 5u) / 10u, 1, ' ');
            sb_s(&b, " m");
        } else
            sb_s(&b, "-- m");
        text(fb, sm, 4, 108, b.s, 1);
        sb_reset(&b);
        sb_s(&b, "CN0 ");
        if (v->n_tracked)
            sb_u(&b, v->cn0_max, 1, ' ');
        else
            sb_s(&b, "--");
        text(fb, sm, cx, 108, b.s, 1);
    }

    /* the time this picture was drawn, and the date */
    sb_reset(&b);
    fmt_date_time(&b, v, live);
    text(fb, sm, 4, 122, b.s, 1);
    sb_reset(&b);
    sb_s(&b, "UP ");
    fmt_uptime(&b, env->now_ms);
    text_right(fb, sm, DISPLAY_W - 4, 122, b.s, 1);

    /* the time source (the PPS runs while the time is valid) */
    sb_reset(&b);
    if (live && v->has_utc) {
        sb_s(&b, "TIME VALID");
        if (v->ts == TS_FIX)
            sb_s(&b, " (FIX)");
        else if (v->ts == TS_FIX_AIDED)
            sb_s(&b, " (AIDED FIX)");
        else if (v->ts == TS_HOLD || v->ts == TS_HOLD_SINGLE) {
            sb_s(&b, " (HELD, ");
            sb_u(&b, v->ts_n, 1, ' ');
            sb_s(&b, " SAT)");
        }
    } else
        sb_s(&b, "TIME NOT VALID");
    text(fb, sm, 4, 136, b.s, 1);

    /* the battery */
    fill(fb, 0, 153, DISPLAY_W, 1, 1);
    sb_reset(&b);
    if (bt->present) {
        fmt_volts(&b, bt->vcell_mv);
        sb_s(&b, "  ");
        fmt_rate(&b, bt->crate);
    } else
        sb_s(&b, "BAT --");
    if (bt->usb && (bst == BAT_NONE || bst == BAT_DISCHARGING)) /* USB power the word does not already say */
        sb_s(&b, "  USB");
    text(fb, sm, 4, 158, b.s, 1);
    text_right(fb, sm, DISPLAY_W - 4, 158, bat_word[bst], 1);
}
#endif

/* ---- the update policy (the STM32 only) --------------------------------------------------------------------- */
#ifndef DISPLAY_RENDER_ONLY
static uint8_t fb_new[EPD_FB_BYTES], fb_shown[EPD_FB_BYTES];
static struct {
    uint32_t seq, seq_ms, render_ms, refresh_ms, cat_since;
    uint32_t clk_ms;   /* STM32 uptime when the FPGA's clock first ran (0: not yet) -- the boot timing, over SWD */
    uint32_t power_ms; /* when the breakout was switched on (0: still off) */
    uint8_t rendered, tried, failed, cat, shown_cat, pending_cat;
    display_last_t last;
} d;

void display_init(void)
{
    memset(&d, 0, sizeof d);
    memset(fb_shown, 0xFF, sizeof fb_shown); /* unknown: taken as white */
    d.shown_cat = 0xFFu;
    epd_init();
}

void display_poll(uint32_t now, int clk_run, int link_up)
{
    const engine_port_view_t *v = engine_port_view();
    display_env_t env;
    int cat, r;

    epd_poll(now);
    r = epd_take_result();
    if (r != EPD_RES_NONE) {
        d.refresh_ms = now;
        d.failed = r != EPD_RES_OK;
        if (r == EPD_RES_OK) {
            memcpy(fb_shown, fb_new, sizeof fb_shown);
            d.shown_cat = d.pending_cat;
        }
    }
    if (clk_run && d.clk_ms == 0u)
        d.clk_ms = now ? now : 1u;
    /* the breakout stays unpowered until the board is up: DISPLAY_POWER_MS after the FPGA's clock, or
     * DISPLAY_NOCLK_MS without it (the power-up has failed by then anyway; the screen says so) */
    if (!d.power_ms && ((d.clk_ms && now - d.clk_ms >= DISPLAY_POWER_MS) || now >= DISPLAY_NOCLK_MS)) {
#ifndef BMS_BOARD
        epd_power(1);
#endif
        d.power_ms = now ? now : 1u; /* BMS: the panel is powered with the carrier; this only gates the first refresh */
    }
    if (!epd_idle())
        return; /* fb_new is on its way to the panel */
    if (v->seq != d.seq) {
        d.seq = v->seq;
        d.seq_ms = now;
    }
    if (d.rendered && now - d.render_ms < 1000u)
        return;
    d.rendered = 1;
    d.render_ms = now;

    env.now_ms = now;
    env.clk_run = (uint8_t)clk_run;
    env.link_up = (uint8_t)link_up;
    env.stale = (uint8_t)(d.seq == 0u || now - d.seq_ms > DISPLAY_STALE_MS);
#ifdef BMS_BOARD
    env.bat = *battery_view();
#endif
    cat = display_category(v, &env);
    if (cat == DCAT_FIX2D || cat == DCAT_FIX3D) {
        d.last.has = 1;
        d.last.lat_e7 = v->lat_e7;
        d.last.lon_e7 = v->lon_e7;
        d.last.alt_msl_cm = v->alt_msl_cm;
        d.last.has_utc = v->has_utc;
        d.last.utc_cs = v->utc_cs;
    }
#ifdef BMS_BOARD
    /* from here on cat is the change key: BATTERY LOW and USB power redraw like the state word does (after
     * DISPLAY_SETTLE_MS, at most once per DISPLAY_MIN_GAP_MS), so the warning is on the panel before the cut-off */
    cat |= (battery_state(&env.bat) == BAT_LOW) << 4 | env.bat.usb << 5;
#endif
    if (cat != d.cat) {
        d.cat = (uint8_t)cat;
        d.cat_since = now;
    }
    display_render(fb_new, v, &env, &d.last);

    /* the first update: the breakout powered and settled (its regulator, the panel's own power-on reset) */
    if (now < DISPLAY_FIRST_MS || !d.power_ms || now - d.power_ms < DISPLAY_SETTLE_PWR_MS ||
        memcmp(fb_new, fb_shown, sizeof fb_new) == 0)
        return;
    /* a failed update (no panel, a loose wire) is tried again after DISPLAY_MIN_GAP_MS */
    if (d.tried && !((d.failed || (cat != d.shown_cat && now - d.cat_since >= DISPLAY_SETTLE_MS)) &&
                     now - d.refresh_ms >= DISPLAY_MIN_GAP_MS) &&
        now - d.refresh_ms < DISPLAY_PERIOD_MS)
        return;
    if (epd_start(fb_shown, fb_new, now)) {
        d.tried = 1;
        d.pending_cat = (uint8_t)cat;
    }
}
#endif
