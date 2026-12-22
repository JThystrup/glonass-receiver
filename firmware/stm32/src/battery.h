/* battery.h -- the battery + e-paper top board's (hardware/bms_display, rev A) power side, read by the STM32 in the
 * BMS=1 build (-DBMS_BOARD): the MAX17048 fuel gauge, the charger's PGOOD#, and the low-battery warning.
 *
 *   J6 pin  STM32  top board          use
 *    35     PB6    FG_SCL (U4 SCL)    bit-banged I2C clock, open drain; R14 4.7k pull-up to +3V3_DIG
 *    40     PB11   FG_SDA (U4 SDA)    bit-banged I2C data, open drain; R15 4.7k pull-up to +3V3_DIG
 *    32     PA3    FG_ALRT_N          the gauge's open-drain ALRT (through R28 1k, R16 10k pull-up): an INPUT only
 *    33     PB4    PGOOD_N            BQ24074 PGOOD, open drain (R10 10k pull-up): low = a valid USB input on the top
 *                                     board's J1; polled (EXTI line 4 is PA4's, the SPI link's NSS)
 * No hardware I2C pair reaches the free J6 pins, hence the bit-banging (~100 kHz, one register per main-loop pass).
 * PB4 and PB6 are UCPD1's dead-battery pins: startup.c switches their pull-downs off first thing after reset (FW-13).
 *
 * The gauge (Maxim MAX17048 data sheet, "Register Summary", Table 2 and Figures 8-13), I2C address 0x36, 16-bit
 * registers MSB first:
 *   VCELL  0x02  78.125 uV per LSB; it measures the cell to P- (the board's GND), so it reads 30-50 mV low under load
 *   SOC    0x04  1/256 % per LSB (ModelGauge with the IC's ROM model; no custom model is loaded)
 *   CRATE  0x16  signed, 0.208 %/h per LSB ("not for conversion to ampere")
 *   STATUS 0x1A  RI (bit 8) set at the gauge's power-up; the alert flags VH VL VR HD SC (bits 9-13)
 *   CONFIG 0x0C  ALRT (bit 5): set with an alert, holds the ALRT pin low until it is written 0
 * The firmware only reads, and clears RI and the alerts; everything else stays at its power-up value (RCOMP 0x97,
 * empty alert at 4 % SOC, automatic hibernate).
 *
 * BATTERY LOW: the board's comparator cuts the 5 V boost when VSYS falls below 3.17 V, and the e-paper keeps the last
 * picture.  On battery VSYS is the gauge's VCELL less the charger's battery FET drop (~25 mV at 0.5 A), so the cut
 * comes at about VCELL 3.20 V, up to ~0.1 V higher with the comparator's and dividers' tolerances.  The warning comes
 * at VCELL < BAT_LOW_MV for BAT_LOW_N readings in a row (one a second), never with USB power present (VSYS is then
 * held up from USB and nothing cuts off), and clears at BAT_CLEAR_MV (the cut-off's own restart level is 3.59 V). */
#ifndef STM32_BATTERY_H
#define STM32_BATTERY_H

#include <stdint.h>

#define BAT_LOW_MV 3450u
#define BAT_CLEAR_MV 3600u
#define BAT_LOW_N 3u
#define BAT_PERIOD_MS 1000u  /* one read of the gauge's registers */
#define BAT_STALE_MS 5000u   /* no good read for this long: the gauge counts as absent */
#define BAT_RATE_MIN 3       /* |CRATE| >= 3 LSB (0.62 %/h, the least shown as 1 %/h): charging or discharging */

/* MAX17048 */
#define MAX17048_ADDR 0x36u
#define MAX17048_VCELL 0x02u
#define MAX17048_SOC 0x04u
#define MAX17048_VERSION 0x08u
#define MAX17048_CONFIG 0x0Cu
#define MAX17048_CRATE 0x16u
#define MAX17048_STATUS 0x1Au
#define MAX17048_ST_RI 0x0100u
#define MAX17048_ST_ALERTS 0x3E00u /* VH VL VR HD SC */
#define MAX17048_CFG_ALRT 0x0020u

/* what the screen shows: the word in the battery line */
enum bat_state { BAT_NONE = 0, BAT_IDLE, BAT_USB, BAT_CHARGING, BAT_DISCHARGING, BAT_LOW };

typedef struct {
    uint8_t present;   /* a good read within BAT_STALE_MS */
    uint8_t usb;       /* PGOOD# low */
    uint8_t low;       /* the BATTERY LOW warning */
    uint8_t alert;     /* ALRT# was low at the last read */
    uint16_t vcell_mv;
    uint16_t soc_x256; /* 1/256 % */
    int16_t crate;     /* 0.208 %/h per LSB */
} battery_view_t;

typedef struct {       /* for SWD reads (map file), like epd.c's e.st */
    uint32_t cycles;        /* read cycles started */
    uint32_t reads;         /* register reads that worked */
    uint32_t errors;        /* transactions without ACK, or a bus held low */
    uint32_t recoveries;    /* bus recoveries (9 clocks + STOP) */
    uint32_t gauge_resets;  /* STATUS.RI seen (the gauge powered up: the cell was off, or the DW01A tripped) */
    uint32_t alerts;        /* alerts cleared */
    uint32_t last_status;   /* STATUS as read before the last clearing */
    uint32_t version;       /* VERSION (0x0008) read at start-up, 0 if the gauge did not answer */
} battery_status_t;

typedef struct {
    uint8_t low, below;
} battery_low_t;

/* the hardware side (src/battery.c, the STM32; host/battery_sim.c drives the same code through BATTERY_HOST) */
void battery_init(void);
void battery_poll(uint32_t now_ms);
const battery_view_t *battery_view(void);
const battery_status_t *battery_status(void);

/* the pure parts (battery.c, also on the host) */
int battery_low_update(battery_low_t *s, uint32_t vcell_mv, int usb);

static inline uint32_t battery_mv(uint16_t vcell_raw)      /* 78.125 uV = 5/64 mV */
{
    return ((uint32_t)vcell_raw * 5u + 32u) >> 6;
}

static inline int32_t battery_rate_pph(int16_t crate_raw) /* %/h, rounded: raw x 0.208 */
{
    int32_t t = (int32_t)crate_raw * 208;
    return t >= 0 ? (t + 500) / 1000 : -((-t + 500) / 1000);
}

static inline uint32_t battery_percent(uint16_t soc_x256)  /* rounded, at most 100 (the ROM model can pass 100 %) */
{
    uint32_t p = ((uint32_t)soc_x256 + 128u) >> 8;
    return p > 100u ? 100u : p;
}

static inline int battery_state(const battery_view_t *b)
{
    if (!b->present)
        return BAT_NONE;
    if (b->low)
        return BAT_LOW;
    if (b->crate >= BAT_RATE_MIN)
        return BAT_CHARGING;
    if (b->crate <= -BAT_RATE_MIN)
        return BAT_DISCHARGING;
    return b->usb ? BAT_USB : BAT_IDLE;
}

#endif
