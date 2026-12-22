/* battery.c -- see battery.h.  Bit-banged I2C master (open drain, MSB first, 7-bit address; NXP UM10204 standard
 * mode, the MAX17048's "I2C Bus System" section), the gauge's read cycle, PGOOD# and ALRT#.
 *
 * BATTERY_HOST: the same code on the PC (host/battery_sim.c): the pins and the delay are that file's functions,
 * which model the bus and a MAX17048. */
#include "battery.h"

#ifdef BATTERY_HOST
void bh_scl(int released);
void bh_sda(int released);
int bh_scl_in(void);
int bh_sda_in(void);
int bh_pgood_n(void);
int bh_alrt_n(void);
void bh_delay_us(uint32_t us);
#define SCL_REL() bh_scl(1)
#define SCL_LOW() bh_scl(0)
#define SDA_REL() bh_sda(1)
#define SDA_LOW() bh_sda(0)
#define SCL_IN() bh_scl_in()
#define SDA_IN() bh_sda_in()
#define PGOOD_N() bh_pgood_n()
#define ALRT_N() bh_alrt_n()
#define DELAY_US(n) bh_delay_us(n)
#else
#include "clock.h"
#include "stm32g4xx.h"

#define SCL_PORT GPIOB
#define SCL_PIN 6u
#define SDA_PORT GPIOB
#define SDA_PIN 11u
#define PGOOD_PORT GPIOB
#define PGOOD_PIN 4u
#define ALRT_PORT GPIOA
#define ALRT_PIN 3u
#define SCL_REL() (SCL_PORT->BSRR = 1u << SCL_PIN)
#define SCL_LOW() (SCL_PORT->BSRR = 1u << (SCL_PIN + 16u))
#define SDA_REL() (SDA_PORT->BSRR = 1u << SDA_PIN)
#define SDA_LOW() (SDA_PORT->BSRR = 1u << (SDA_PIN + 16u))
#define SCL_IN() ((int)((SCL_PORT->IDR >> SCL_PIN) & 1u))
#define SDA_IN() ((int)((SDA_PORT->IDR >> SDA_PIN) & 1u))
#define PGOOD_N() ((int)((PGOOD_PORT->IDR >> PGOOD_PIN) & 1u))
#define ALRT_N() ((int)((ALRT_PORT->IDR >> ALRT_PIN) & 1u))
#define DELAY_US(n) clock_delay_us(n)
#endif

#define I2C_HALF_US 5u      /* 100 kHz; the gauge takes up to 400 kHz */
#define I2C_STRETCH_US 1000u /* longest clock stretch accepted (the MAX17048 data sheet names none) */

/* the read cycle, one register per battery_poll call (~0.5 ms of bus time; B_CONFIG reads and writes: ~1 ms).
 * B_CONFIG / B_CLEAR only after RI or an alert: CONFIG.ALRT cleared (releases the ALRT pin), then the STATUS flags. */
enum { B_WAIT = 0, B_VCELL, B_SOC, B_CRATE, B_STATUS, B_CONFIG, B_CLEAR, B_END };

static struct {
    uint8_t step, recover, cycled;
    uint32_t t_cycle, t_good;
    uint16_t status;
    battery_low_t lowf;
    battery_view_t v;
    battery_status_t st;
} b;

/* ---- the bus -------------------------------------------------------------------------------------------------- */
static inline void hdelay(void)
{
    DELAY_US(I2C_HALF_US);
}

/* release SCL and wait for it to be high (a slave may hold it: clock stretching) */
static int scl_high(void)
{
    uint32_t n = 0;
    SCL_REL();
    while (!SCL_IN()) {
        if (++n > I2C_STRETCH_US)
            return -1;
        DELAY_US(1u);
    }
    return 0;
}

/* START, or a repeated START from SCL low: SDA falls while SCL is high; returns with SCL low */
static int i2c_start(void)
{
    SDA_REL();
    hdelay();
    if (scl_high())
        return -1;
    hdelay();
    if (!SDA_IN())
        return -1; /* a slave holds SDA low */
    SDA_LOW();
    hdelay();
    SCL_LOW();
    hdelay();
    return 0;
}

/* STOP: SDA rises while SCL is high; from SCL low (or high: SCL goes low first) */
static void i2c_stop(void)
{
    SCL_LOW();
    SDA_LOW();
    hdelay();
    (void)scl_high();
    hdelay();
    SDA_REL();
    hdelay();
}

/* one byte out, MSB first; 0 when the slave acknowledged */
static int i2c_write(uint8_t v)
{
    int i, ack;
    for (i = 7; i >= 0; i--) {
        if ((v >> i) & 1u)
            SDA_REL();
        else
            SDA_LOW();
        hdelay();
        if (scl_high())
            return -1;
        hdelay();
        SCL_LOW();
    }
    SDA_REL();
    hdelay();
    if (scl_high())
        return -1;
    hdelay();
    ack = !SDA_IN();
    SCL_LOW();
    return ack ? 0 : -1;
}

/* one byte in, MSB first, then ACK (more to come) or NACK (the last byte); the byte, or -1 */
static int i2c_read(int ack)
{
    int i, v = 0;
    SDA_REL();
    for (i = 0; i < 8; i++) {
        hdelay();
        if (scl_high())
            return -1;
        hdelay();
        v = (v << 1) | SDA_IN();
        SCL_LOW();
    }
    if (ack)
        SDA_LOW();
    hdelay();
    if (scl_high())
        return -1;
    hdelay();
    SCL_LOW();
    SDA_REL();
    return v;
}

/* a slave left in the middle of a transfer (an STM32 reset during a read) may hold SDA low: nine clocks with SDA
 * released finish its byte and give it a NACK, then a STOP (UM10204 3.1.16) */
static void i2c_recover(void)
{
    int i;
    SDA_REL();
    for (i = 0; i < 9; i++) {
        SCL_LOW();
        hdelay();
        (void)scl_high();
        hdelay();
    }
    i2c_stop();
    b.st.recoveries++;
}

/* the MAX17048's word protocol ("I2C Command Protocols"):
 *   read:  S SAddr W A MAddr A Sr SAddr R A Data0 A Data1 N P
 *   write: S SAddr W A MAddr A Data0 A Data1 A P          (Data0 = the MSB) */
static int gauge_read(uint8_t reg, uint16_t *out)
{
    int hi, lo = -1;
    if (i2c_start() == 0 && i2c_write(MAX17048_ADDR << 1) == 0 && i2c_write(reg) == 0 && i2c_start() == 0 &&
        i2c_write((MAX17048_ADDR << 1) | 1u) == 0) {
        hi = i2c_read(1);
        if (hi >= 0)
            lo = i2c_read(0);
        if (lo >= 0) {
            i2c_stop();
            *out = (uint16_t)((hi << 8) | lo);
            b.st.reads++;
            return 0;
        }
    }
    i2c_stop();
    b.st.errors++;
    b.recover = 1;
    return -1;
}

static int gauge_write(uint8_t reg, uint16_t v)
{
    int ok = i2c_start() == 0 && i2c_write(MAX17048_ADDR << 1) == 0 && i2c_write(reg) == 0 &&
             i2c_write((uint8_t)(v >> 8)) == 0 && i2c_write((uint8_t)v) == 0;
    i2c_stop();
    if (ok)
        return 0;
    b.st.errors++;
    b.recover = 1;
    return -1;
}


/* ---- the low-battery warning (pure) ------------------------------------------------------------------------- */
int battery_low_update(battery_low_t *s, uint32_t vcell_mv, int usb)
{
    if (usb) {
        s->below = 0;
        s->low = 0;
    } else if (vcell_mv < BAT_LOW_MV) {
        if (s->below < BAT_LOW_N)
            s->below++;
        if (s->below >= BAT_LOW_N)
            s->low = 1;
    } else {
        s->below = 0;
        if (vcell_mv >= BAT_CLEAR_MV)
            s->low = 0;
    }
    return s->low;
}

/* ---- the cycle ------------------------------------------------------------------------------------------------ */
void battery_init(void)
{
    uint16_t ver;
#ifndef BATTERY_HOST
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN | RCC_AHB2ENR_GPIOBEN;
    (void)RCC->AHB2ENR;
    /* SCL / SDA: open-drain outputs, released (high through the 4.7k pull-ups; the weak internal pull-ups only keep
     * the lines defined without the top board) */
    SCL_REL();
    SDA_REL();
    SCL_PORT->OTYPER |= 1u << SCL_PIN;
    SDA_PORT->OTYPER |= 1u << SDA_PIN;
    SCL_PORT->OSPEEDR &= ~(3u << (SCL_PIN * 2u));
    SDA_PORT->OSPEEDR &= ~(3u << (SDA_PIN * 2u));
    SCL_PORT->PUPDR = (SCL_PORT->PUPDR & ~(3u << (SCL_PIN * 2u))) | (1u << (SCL_PIN * 2u));
    SDA_PORT->PUPDR = (SDA_PORT->PUPDR & ~(3u << (SDA_PIN * 2u))) | (1u << (SDA_PIN * 2u));
    SCL_PORT->MODER = (SCL_PORT->MODER & ~(3u << (SCL_PIN * 2u))) | (1u << (SCL_PIN * 2u));
    SDA_PORT->MODER = (SDA_PORT->MODER & ~(3u << (SDA_PIN * 2u))) | (1u << (SDA_PIN * 2u));
    /* PB4 PGOOD# and PA3 ALRT#: inputs (pull-ups as above).  PA3 is never an output in this build. */
    PGOOD_PORT->PUPDR = (PGOOD_PORT->PUPDR & ~(3u << (PGOOD_PIN * 2u))) | (1u << (PGOOD_PIN * 2u));
    PGOOD_PORT->MODER &= ~(3u << (PGOOD_PIN * 2u));
    ALRT_PORT->PUPDR = (ALRT_PORT->PUPDR & ~(3u << (ALRT_PIN * 2u))) | (1u << (ALRT_PIN * 2u));
    ALRT_PORT->MODER &= ~(3u << (ALRT_PIN * 2u));
#endif
    b.step = B_WAIT;
    b.cycled = 0;
    b.recover = 0;
    i2c_recover(); /* the gauge may be mid-read from before an STM32 reset */
    b.st.recoveries = 0;
    if (gauge_read(MAX17048_VERSION, &ver) == 0)
        b.st.version = ver;
}

void battery_poll(uint32_t now_ms)
{
    uint16_t r;
    switch (b.step) {
    case B_WAIT:
        if (b.cycled && now_ms - b.t_cycle < BAT_PERIOD_MS)
            return;
        b.cycled = 1;
        b.t_cycle = now_ms;
        b.st.cycles++;
        b.v.usb = (uint8_t)!PGOOD_N();
        b.v.alert = (uint8_t)!ALRT_N();
        if (b.recover) {
            b.recover = 0;
            i2c_recover();
        }
        b.step = B_VCELL;
        return;
    case B_VCELL:
        if (gauge_read(MAX17048_VCELL, &r)) {
            b.step = B_END;
            return;
        }
        b.v.vcell_mv = (uint16_t)battery_mv(r);
        b.step = B_SOC;
        return;
    case B_SOC:
        if (gauge_read(MAX17048_SOC, &r)) {
            b.step = B_END;
            return;
        }
        b.v.soc_x256 = r;
        b.step = B_CRATE;
        return;
    case B_CRATE:
        if (gauge_read(MAX17048_CRATE, &r)) {
            b.step = B_END;
            return;
        }
        b.v.crate = (int16_t)r;
        b.t_good = now_ms;
        b.v.present = 1;
        (void)battery_low_update(&b.lowf, b.v.vcell_mv, b.v.usb);
        b.v.low = b.lowf.low;
        b.step = B_STATUS;
        return;
    case B_STATUS:
        b.step = B_END;
        if (gauge_read(MAX17048_STATUS, &r) == 0 && ((r & (MAX17048_ST_RI | MAX17048_ST_ALERTS)) || b.v.alert)) {
            b.status = r;
            b.st.last_status = r;
            if (r & MAX17048_ST_RI)
                b.st.gauge_resets++; /* the gauge powered up (the cell was off, or the DW01A tripped) */
            b.step = B_CONFIG;
        }
        return;
    case B_CONFIG:
        b.step = B_END;
        if (gauge_read(MAX17048_CONFIG, &r))
            return;
        if (r & MAX17048_CFG_ALRT) {
            b.st.alerts++;
            if (gauge_write(MAX17048_CONFIG, (uint16_t)(r & ~MAX17048_CFG_ALRT)))
                return;
        }
        b.step = B_CLEAR;
        return;
    case B_CLEAR:
        (void)gauge_write(MAX17048_STATUS, (uint16_t)(b.status & ~(MAX17048_ST_RI | MAX17048_ST_ALERTS)));
        b.step = B_END;
        return;
    default: /* B_END */
        if (!b.v.present || now_ms - b.t_good > BAT_STALE_MS)
            b.v.present = 0;
        b.step = B_WAIT;
        return;
    }
}

const battery_view_t *battery_view(void)
{
    return &b.v;
}

const battery_status_t *battery_status(void)
{
    return &b.st;
}
