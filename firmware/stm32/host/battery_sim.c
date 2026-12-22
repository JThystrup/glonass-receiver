/* battery_sim.c -- the BMS=1 build's gauge code (src/battery.c) on the PC, against a bus-level model of the MAX17048:
 * open-drain SCL / SDA (wired AND), START / STOP / repeated START, ACK / NACK, MSB first, the word read and write
 * protocols of the data sheet ("I2C Command Protocols"), the registers the firmware uses, and the ALRT pin.
 *
 *   gcc -std=gnu11 -DBATTERY_HOST -Isrc host/battery_sim.c src/battery.c -o battery_sim && ./battery_sim
 *
 * tests/test_stm32_battery.py builds and runs it.  It checks the values read, RI and alert clearing, the
 * low-battery warning's hysteresis, a missing gauge, the bus recovery from a gauge left mid-read, and the bus time one
 * main-loop pass takes. */
#include <stdio.h>
#include <string.h>

#include "battery.h"

/* ---- the bus ------------------------------------------------------------------------------------------------- */
static int m_scl = 1, m_sda = 1; /* the master's outputs: 1 = released */
static int s_sda = 1;            /* the gauge's SDA output */
static int prev_scl = 1, prev_sda = 1;
static int pgood_n = 1;
static uint64_t bus_us;          /* time the master spent in delays */
static unsigned starts, stops;

/* the gauge */
enum { SL_IDLE = 0, SL_IGNORE, SL_ADDR, SL_ADDR_ACK, SL_REG, SL_REG_ACK, SL_WDATA, SL_WDATA_ACK, SL_RDATA,
       SL_RDATA_ACK };
static struct {
    int present;
    int st, bit, rw, idx, ack;
    uint8_t shift, ptr, out, wbuf[2];
    uint16_t word;
    uint16_t vcell, soc, crate, status, config, version;
    unsigned reads, writes, config_writes, status_writes;
} g;

static uint16_t reg_read(uint8_t r)
{
    g.reads++;
    switch (r) {
    case MAX17048_VCELL: return g.vcell;
    case MAX17048_SOC: return g.soc;
    case MAX17048_VERSION: return g.version;
    case MAX17048_CONFIG: return g.config;
    case MAX17048_CRATE: return g.crate;
    case MAX17048_STATUS: return g.status;
    default: return 0xFFFFu;
    }
}

static void reg_write(uint8_t r, uint16_t v)
{
    g.writes++;
    if (r == MAX17048_CONFIG) {
        g.config = v;
        g.config_writes++;
    } else if (r == MAX17048_STATUS) {
        g.status = (uint16_t)(v & 0x7F00u);
        g.status_writes++;
    }
}

static int line_sda(void)
{
    return m_sda && s_sda;
}

static void load_out(void) /* the next byte the gauge sends: the word's MSB, then its LSB */
{
    g.out = g.idx == 0 ? (uint8_t)(g.word >> 8) : g.idx == 1 ? (uint8_t)g.word : 0xFFu;
    g.bit = 0;
    s_sda = (g.out >> 7) & 1;
}

static void slave_rise(int sda)
{
    switch (g.st) {
    case SL_ADDR:
    case SL_REG:
    case SL_WDATA:
        g.shift = (uint8_t)((g.shift << 1) | sda);
        g.bit++;
        break;
    case SL_RDATA:
        g.bit++;
        break;
    case SL_RDATA_ACK:
        g.ack = !sda;
        break;
    default:
        break;
    }
}

static void slave_fall(void)
{
    switch (g.st) {
    case SL_ADDR:
        if (g.bit == 8) {
            if (g.present && (g.shift >> 1) == MAX17048_ADDR) {
                g.rw = g.shift & 1;
                s_sda = 0;
                g.st = SL_ADDR_ACK;
            } else
                g.st = SL_IGNORE;
        }
        break;
    case SL_ADDR_ACK:
        s_sda = 1;
        if (g.rw) {
            g.word = reg_read(g.ptr);
            g.idx = 0;
            g.st = SL_RDATA;
            load_out();
        } else {
            g.st = SL_REG;
            g.bit = 0;
            g.shift = 0;
        }
        break;
    case SL_REG:
        if (g.bit == 8) {
            g.ptr = g.shift;
            g.idx = 0;
            s_sda = 0;
            g.st = SL_REG_ACK;
        }
        break;
    case SL_REG_ACK:
    case SL_WDATA_ACK:
        s_sda = 1;
        g.st = SL_WDATA;
        g.bit = 0;
        g.shift = 0;
        break;
    case SL_WDATA:
        if (g.bit == 8) {
            g.wbuf[g.idx & 1] = g.shift;
            if (++g.idx == 2)
                reg_write(g.ptr, (uint16_t)(g.wbuf[0] << 8 | g.wbuf[1]));
            s_sda = 0;
            g.st = SL_WDATA_ACK;
        }
        break;
    case SL_RDATA:
        if (g.bit < 8)
            s_sda = (g.out >> (7 - g.bit)) & 1;
        else {
            s_sda = 1; /* the master's ACK / NACK */
            g.st = SL_RDATA_ACK;
        }
        break;
    case SL_RDATA_ACK:
        if (g.ack) {
            g.idx++;
            g.st = SL_RDATA;
            load_out();
        } else {
            s_sda = 1;
            g.st = SL_IGNORE;
        }
        break;
    default:
        break;
    }
}

static void bus_eval(void)
{
    int scl = m_scl, sda = line_sda();
    if (scl && prev_scl && sda != prev_sda) {
        if (!sda) { /* START (or repeated START) */
            starts++;
            g.st = SL_ADDR;
            g.bit = 0;
            g.shift = 0;
            s_sda = 1;
        } else { /* STOP */
            stops++;
            g.st = SL_IDLE;
            s_sda = 1;
        }
    } else if (scl && !prev_scl)
        slave_rise(sda);
    else if (!scl && prev_scl)
        slave_fall();
    prev_scl = scl;
    prev_sda = line_sda();
}

/* the hooks src/battery.c calls under BATTERY_HOST */
void bh_scl(int released)
{
    m_scl = released;
    bus_eval();
}

void bh_sda(int released)
{
    m_sda = released;
    bus_eval();
}

int bh_scl_in(void)
{
    return m_scl;
}

int bh_sda_in(void)
{
    return line_sda();
}

int bh_pgood_n(void)
{
    return pgood_n;
}

int bh_alrt_n(void)
{
    return !(g.config & MAX17048_CFG_ALRT);
}

void bh_delay_us(uint32_t us)
{
    bus_us += us;
}

/* ---- the checks ---------------------------------------------------------------------------------------------- */
static int fails;
static uint32_t now_ms;

#define CHECK(c, ...)                                                                                              \
    do {                                                                                                           \
        if (!(c)) {                                                                                                \
            printf("FAIL line %d: ", __LINE__);                                                                    \
            printf(__VA_ARGS__);                                                                                   \
            printf("\n");                                                                                          \
            fails++;                                                                                               \
        }                                                                                                          \
    } while (0)

static uint16_t raw_mv(uint32_t mv) /* VCELL raw for mv (78.125 uV per LSB) */
{
    return (uint16_t)(mv * 64u / 5u);
}

/* the main loop for ms milliseconds, a pass every 10 ms; returns the longest bus time of one pass (us) */
static unsigned busy_after; /* passes after which SCL or SDA was still low */
static uint64_t worst_all;  /* the most bus time one battery_poll call took (us of delays) */

static uint64_t run(uint32_t ms)
{
    uint64_t worst = 0;
    uint32_t end = now_ms + ms;
    for (; now_ms < end; now_ms += 10u) {
        uint64_t t0 = bus_us;
        battery_poll(now_ms);
        if (bus_us - t0 > worst)
            worst = bus_us - t0;
        if (!m_scl || !line_sda())
            busy_after++;
    }
    if (worst > worst_all)
        worst_all = worst;
    return worst;
}

int main(void)
{
    const battery_view_t *v = battery_view();
    const battery_status_t *st = battery_status();

    /* the pure conversions */
    CHECK(battery_mv(raw_mv(3920)) == 3920, "VCELL 3920 mV -> %u", (unsigned)battery_mv(raw_mv(3920)));
    CHECK(battery_mv(0xFFFFu) == 5120, "VCELL full scale %u", (unsigned)battery_mv(0xFFFFu));
    CHECK(battery_rate_pph(-120) == -25 && battery_rate_pph(115) == 24 && battery_rate_pph(2) == 0,
          "CRATE %d %d %d", (int)battery_rate_pph(-120), (int)battery_rate_pph(115), (int)battery_rate_pph(2));
    CHECK(battery_percent(76u * 256u) == 76 && battery_percent(0xFFFFu) == 100, "SOC");
    for (int c = -40; c <= 40; c++) { /* the word (BAT_RATE_MIN) and the number on the screen agree */
        int32_t r = battery_rate_pph((int16_t)c);
        CHECK((r != 0) == (c >= BAT_RATE_MIN || c <= -BAT_RATE_MIN), "CRATE %d -> %d %%/h", c, (int)r);
    }

    /* a gauge fresh from its power-up (RI set), left in the middle of a read by an STM32 reset: SDA held low */
    memset(&g, 0, sizeof g);
    g.present = 1;
    g.vcell = raw_mv(3920);
    g.soc = 76u * 256u;
    g.crate = (uint16_t)-120;
    g.status = MAX17048_ST_RI;
    g.config = 0x971Cu;
    g.version = 0x0012u;
    g.st = SL_RDATA;
    g.word = 0x0000u;
    g.idx = 0;
    g.out = 0x00u;
    g.bit = 3;
    s_sda = 0;
    prev_sda = line_sda();
    battery_init();
    CHECK(st->version == 0x0012u, "VERSION after the bus recovery: 0x%04x", (unsigned)st->version);
    CHECK(m_scl && line_sda(), "the bus is released after battery_init");

    run(3000);
    CHECK(v->present && v->vcell_mv == 3920 && v->soc_x256 == 76u * 256u && v->crate == -120,
          "values: present %d %u mV soc %u crate %d", v->present, v->vcell_mv, v->soc_x256, v->crate);
    CHECK(!v->usb && !v->low && battery_state(v) == BAT_DISCHARGING, "state %d", battery_state(v));
    CHECK(!(g.status & MAX17048_ST_RI) && st->gauge_resets == 1, "RI cleared (status 0x%04x, resets %u)",
          (unsigned)g.status, (unsigned)st->gauge_resets);
    CHECK(st->errors == 0, "errors %u", (unsigned)st->errors);

    /* USB power, charging */
    pgood_n = 0;
    g.crate = 115;
    run(2000);
    CHECK(v->usb && battery_state(v) == BAT_CHARGING, "charging: usb %d state %d", v->usb, battery_state(v));
    g.crate = 1;
    run(2000);
    CHECK(battery_state(v) == BAT_USB, "USB, not charging: state %d", battery_state(v));
    pgood_n = 1;

    /* an empty alert (HD) holds ALRT low: cleared, and CONFIG keeps its other bits */
    g.status = 0x1000u;
    g.config = 0x971Cu | MAX17048_CFG_ALRT;
    run(2000);
    CHECK(!(g.config & MAX17048_CFG_ALRT) && g.config == 0x971Cu && g.status == 0 && st->alerts == 1,
          "alert: config 0x%04x status 0x%04x alerts %u", (unsigned)g.config, (unsigned)g.status,
          (unsigned)st->alerts);
    CHECK(st->last_status == 0x1000u, "last status 0x%04x", (unsigned)st->last_status);

    /* low battery: three readings below 3.45 V in a row, cleared at 3.60 V, never with USB power */
    g.crate = (uint16_t)-130;
    g.vcell = raw_mv(3440);
    run(1000);
    CHECK(!v->low, "one reading low");
    run(1000);
    CHECK(!v->low, "two readings low");
    run(1000);
    CHECK(v->low && battery_state(v) == BAT_LOW, "three readings low: %d", v->low);
    g.vcell = raw_mv(3550);
    run(3000);
    CHECK(v->low, "3.55 V keeps the warning");
    g.vcell = raw_mv(3600);
    run(1000);
    CHECK(!v->low, "3.60 V clears it");
    g.vcell = raw_mv(3300);
    run(2000);
    g.vcell = raw_mv(3500);
    run(1000);
    g.vcell = raw_mv(3300);
    run(2000);
    CHECK(!v->low, "a reading above 3.45 V restarts the count");
    run(1000);
    CHECK(v->low, "then three in a row");
    pgood_n = 0;
    run(1000);
    CHECK(!v->low && battery_state(v) != BAT_LOW, "USB power clears it");
    pgood_n = 1;

    /* the gauge stops answering (the top board unplugged, a broken line): NACKs, then absent */
    g.present = 0;
    run(1000);
    CHECK(st->errors > 0, "NACK counted");
    run((uint32_t)BAT_STALE_MS + 1000u);
    CHECK(!v->present && battery_state(v) == BAT_NONE, "absent after %u ms", (unsigned)BAT_STALE_MS);
    g.present = 1;
    g.vcell = raw_mv(4000);
    run(2000);
    CHECK(v->present && v->vcell_mv == 4000, "back: present %d %u mV", v->present, v->vcell_mv);
    CHECK(st->recoveries > 0, "bus recovered after the errors");
    CHECK(busy_after == 0, "the bus was left held after %u main-loop passes", busy_after);

    CHECK(worst_all <= 1100, "one main-loop pass spends %u us on the bus", (unsigned)worst_all);
    printf("battery_sim: %u reads, %u starts, longest pass %u us on the bus\n", (unsigned)st->reads, starts,
           (unsigned)worst_all);
    if (fails) {
        printf("battery_sim: %d checks FAILED\n", fails);
        return 1;
    }
    printf("battery_sim: PASS\n");
    return 0;
}
