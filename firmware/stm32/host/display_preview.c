/* display_preview.c -- the e-ink status screen (src/display.c) drawn on the PC: one PBM per sample state.
 *
 *   gcc -std=gnu11 -DDISPLAY_RENDER_ONLY -Isrc -I../lib/engine -I../lib/nav -I../gnss \
 *       host/display_preview.c src/display.c src/epd_font.c -o display_preview && ./display_preview <out dir>
 *
 * With -DBMS_BOARD it draws the battery + e-paper top board's 264 x 176 screens: the same five states, each with a
 * battery, and two BATTERY LOW screens.
 *
 * tests/test_stm32_display.py builds and runs it (both flavours); firmware/stm32/tools/display_png.py builds it too
 * and turns the PBMs into PNGs (the pictures in docs/guides/status-display.md).  The sample position, height, date
 * and time are the test scenario's (Wettzell, as in docs/firmware/nmea.md). */
#include <stdio.h>
#include <string.h>

#include "display.h"
#include "engine.h"
#include "epd.h"

static uint8_t fb[EPD_FB_BYTES];

#ifdef BMS_BOARD
/* the gauge's figures as src/battery.c hands them over */
static void bat(display_env_t *env, int present, int usb, int low, uint32_t mv, uint32_t pct, int16_t crate)
{
    env->bat.present = (uint8_t)present;
    env->bat.usb = (uint8_t)usb;
    env->bat.low = (uint8_t)low;
    env->bat.alert = 0;
    env->bat.vcell_mv = (uint16_t)mv;
    env->bat.soc_x256 = (uint16_t)(pct * 256u);
    env->bat.crate = crate;
}
#define BAT(...) bat(&env, __VA_ARGS__)
#else
#define BAT(...) ((void)0)
#endif

static int write_pbm(const char *dir, const char *name)
{
    char path[512];
    FILE *f;
    int x, y;
    snprintf(path, sizeof path, "%s/%s.pbm", dir, name);
    f = fopen(path, "w");
    if (!f)
        return -1;
    fprintf(f, "P1\n%d %d\n", DISPLAY_W, DISPLAY_H);
    for (y = 0; y < DISPLAY_H; y++) {
        for (x = 0; x < DISPLAY_W; x++)
            fputc(display_pixel(fb, x, y) ? '1' : '0', f);
        fputc('\n', f);
    }
    fclose(f);
    return 0;
}

int main(int argc, char **argv)
{
    const char *dir = argc > 1 ? argv[1] : ".";
    engine_port_view_t v;
    display_env_t env = {.now_ms = 3u * 3600000u + 12u * 60000u, .clk_run = 1, .link_up = 1, .stale = 0};
    display_last_t last = {0};
    int black = 0, i, screens = 5;

    /* 3D fix, filter running */
    memset(&v, 0, sizeof v);
    v.seq = 1234;
    v.lat_e7 = 491442090;
    v.lon_e7 = 128788721;
    v.alt_msl_cm = 62830;
    v.fixes = 5512;
    v.kf_status = 172u | 1u << 24 | 1u << 28; /* sigma_h 17.2 m, quality 1, static */
    v.pdop_x100 = 231;
    v.valid = 1;
    v.fix_type = 3;
    v.n_used = 6;
    v.ts = TS_FIX;
    v.n_view = 9;
    v.n_tracked = 9;
    v.cn0_max = 44;
    v.has_utc = v.has_date = 1;
    v.utc_cs = (18u * 3600u + 10u * 60u + 8u) * 100u;
    v.year = 2026;
    v.month = 9;
    v.day = 20;
    BAT(1, 0, 0, 3920, 76, -120); /* on battery, -25 %/h */
    display_render(fb, &v, &env, &last);
    if (write_pbm(dir, "fix3d"))
        return 1;
    for (i = 0; i < (int)EPD_FB_BYTES; i++)
        black += fb[i] != 0xFF;

    /* the fix lost: tracking, the last fix shown */
    last.has = last.has_utc = 1;
    last.lat_e7 = v.lat_e7;
    last.lon_e7 = v.lon_e7;
    last.alt_msl_cm = v.alt_msl_cm;
    last.utc_cs = (18u * 3600u + 3u * 60u) * 100u;
    v.valid = 0;
    v.fix_type = 1;
    v.kf_status = 0xFFFFu | 1u << 28;
    v.n_used = 0;
    v.n_tracked = 3;
    v.ts = TS_NONE;
    BAT(1, 1, 0, 4050, 81, 115); /* USB, charging +24 %/h */
    display_render(fb, &v, &env, &last);
    if (write_pbm(dir, "tracking_last"))
        return 1;

    /* time-only at the held position */
    v.ts = TS_HOLD_SINGLE;
    v.ts_n = 1;
    BAT(1, 1, 0, 4180, 100, 1); /* USB, full */
    display_render(fb, &v, &env, &last);
    if (write_pbm(dir, "time_only"))
        return 1;

    /* boot: the FPGA gives no clock yet */
    memset(&v, 0, sizeof v);
    memset(&last, 0, sizeof last);
    env.now_ms = 5000;
    env.clk_run = 0;
    BAT(0, 1, 0, 0, 0, 0); /* the gauge does not answer; USB power */
    display_render(fb, &v, &env, &last);
    if (write_pbm(dir, "no_clock"))
        return 1;

    /* southern / eastern hemisphere, 2D */
    memset(&v, 0, sizeof v);
    env.clk_run = 1;
    env.now_ms = 2u * 86400000u + 5u * 3600000u;
    v.seq = 9;
    v.lat_e7 = -338688000;
    v.lon_e7 = 1512093000;
    v.alt_msl_cm = 5800;
    v.valid = 1;
    v.fix_type = 2;
    v.n_used = 3;
    v.n_tracked = 4;
    v.cn0_max = 38;
    v.pdop_x100 = 1250;
    v.kf_status = 4531u | 1u << 24 | 1u << 28;
    v.ts = TS_FIX_AIDED;
    v.has_utc = 1;
    v.utc_cs = 23u * 360000u + 59u * 6000u;
    BAT(1, 0, 0, 3700, 35, -1); /* on battery, the gauge hibernating: no rate */
    display_render(fb, &v, &env, &last);
    if (write_pbm(dir, "fix2d_south_east"))
        return 1;

#ifdef BMS_BOARD
    /* BATTERY LOW with a fix: the picture the panel keeps after the cut-off */
    BAT(1, 0, 1, 3410, 3, -130);
    display_render(fb, &v, &env, &last);
    if (write_pbm(dir, "bat_low"))
        return 1;
    /* ... and without one */
    memset(&v, 0, sizeof v);
    env.clk_run = 0;
    env.now_ms = 40u * 60000u;
    display_render(fb, &v, &env, &last);
    if (write_pbm(dir, "bat_low_nofix"))
        return 1;
    screens += 2;
#endif

    printf("display_preview: %d screens, %d bytes with ink in the first: PASS\n", screens, black);
    return black > 100 && black < (int)EPD_FB_BYTES ? 0 : 2;
}
