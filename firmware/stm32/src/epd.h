/* epd.h -- the e-ink status display's panel driver: an Adafruit eInk Breakout Friend with the flexible 2.9" 296 x 128
 * monochrome panel (UC8151D) on J6, driven from the STM32 (firmware/stm32/README.md "E-ink status display").
 *
 *   J6 pin  STM32  breakout  use
 *    27     --     VIN       +3V3_DIG: the breakout's 100k pull-ups (ENA, ECS, SRCS, RST) then never lift a J6 pin
 *                            above the STM32's supply (from +5V_SW they back-feed it at power-up)
 *    28     --     GND
 *    32     PA3    ENA       the breakout's regulator (AP2112K): plus 10k from ENA to GND, so the breakout stays off
 *                            through the power-up (powered, it left the board without the FPGA clock in 4 of 6 cold
 *                            starts); the STM32 turns it on once the clock runs (display.c)
 *    34     PB5    SCK       USART2_CK (AF7): USART2 in synchronous master mode is the SPI master (no SPI SCK reaches
 *                            J6: SPI1/2/3 SCK are only on PA5, PB3, PB13, PF1, PC10; SPI1 is the FPGA link)
 *    31     PA2    MOSI      USART2_TX (AF7)
 *    29     PA0    ECS       chip select, GPIO, active low
 *    30     PA1    D/C       0 command, 1 data
 *    36     PB7    RST       panel reset, active low
 *    38     PB10   BUSY      UC8151D BUSY_N: low while the panel works; pull-down here, so no panel reads "busy"
 *                            and the driver times out instead of writing to nothing
 *   SRCS has the breakout's own 100k pull-up (its SRAM stays deselected); MISO is open.
 *
 * One update is a state machine stepped from the main loop (epd_poll): reset, init, power on, the old and the new
 * frame (chunked, so no loop pass takes more than ~1.5 ms), refresh (2-4 s, polled: the WWDG allows 233 ms), power
 * off, deep sleep.  Every update starts from a hardware reset, so a glitched panel recovers by itself.  The full
 * refresh uses the panel's own (OTP) waveform: it flashes, and it needs no look-up tables of ours.
 *
 * BMS=1 (-DBMS_BOARD): the battery + e-paper top board (hardware/bms_display, SPEC.md sections 2 and 4) instead of the
 * breakout: a Good Display GDEY027T91, 2.7" 264 x 176, SSD1680 controller, 4-wire SPI (BS1 tied low on the board).
 * The same six J6 lines and the same USART2 transport; the panel and its booster run from +3V3_DIG, so they power
 * up with the carrier and there is no ENA (PA3 is the fuel gauge's ALRT# on that board, src/battery.h).
 *
 *   J6 pin  STM32  panel (J4)  use
 *    29     PA0    CS#  (12)   chip select, R25 100k pull-up on the board
 *    30     PA1    D/C# (11)   0 command, 1 data
 *    31     PA2    SDA  (14)   USART2_TX (AF7)
 *    34     PB5    SCL  (13)   USART2_CK (AF7)
 *    36     PB7    RES# (10)   reset, active low
 *    38     PB10   BUSY (9)    SSD1680 BUSY: HIGH while the controller works (the UC8151D's is the opposite); a
 *                              pull-up here, so a missing panel reads "busy" and the driver times out
 *
 * The SSD1680 update, from Good Display's GDEY027T91 data sheet section 14 ("Typical Operating Sequence") and its
 * command table (section 7), and Solomon Systech's SSD1680 data sheet (Rev 0.14, section 9.1 and the command table):
 * hardware reset, SW reset (0x12), the gate count / RAM window / data entry / border, the internal temperature sensor
 * and the OTP waveform loaded (0x18, 0x22 + 0x20), the frame into the B/W RAM (0x24), the display update (0x22 +
 * 0x20: the full refresh, ~3 s, it flashes), deep sleep (0x10).  The next update wakes it with a hardware reset.  As
 * with the UC8151D, the old frame is not needed: a black / white SSD1680 display ignores the red RAM (SSD1680
 * Table 6-5: LUT2 = LUT0, LUT3 = LUT1), so only the new frame is sent. */
#ifndef STM32_EPD_H
#define STM32_EPD_H

#include <stdint.h>

#ifdef BMS_BOARD
#define EPD_SRC 176u                        /* SSD1680 sources S0..S175 (pixels per gate line) */
#define EPD_GATES 264u                      /* gate lines G0..G263 of the 296 */
#else
#define EPD_SRC 128u                        /* sources (pixels per gate line) */
#define EPD_GATES 296u                      /* gate lines */
#endif
#define EPD_FB_BYTES (EPD_SRC / 8u * EPD_GATES) /* 4736 (BMS: 5808): one bit per pixel, 1 = white */

enum { EPD_RES_NONE = 0, EPD_RES_OK = 1, EPD_RES_FAIL = 2 };
/* the step that timed out (epd_status_t.last_fault) */
enum { EPD_F_NONE = 0, EPD_F_NO_PANEL = 1, EPD_F_PON = 2, EPD_F_REFRESH = 3, EPD_F_POF = 4, EPD_F_USART = 5,
       EPD_F_IGNORED = 6, /* BUSY never went low after the refresh command: the panel did not take the SPI bytes (the
                           * reset and BUSY wires work, check SCK / MOSI / ECS / D/C).  SSD1680: BUSY never went high
                           * after the display update command */
       EPD_F_SWRESET = 7, /* SSD1680: BUSY stayed high after the SW reset (0x12) */
       EPD_F_LUT = 8      /* SSD1680: BUSY stayed high after the temperature / waveform load (0x22 0xB1, 0x20) */ };

typedef struct {
    uint32_t refreshes;      /* finished updates */
    uint32_t faults;
    uint32_t last_fault;     /* EPD_F_* */
    uint32_t refresh_ms;     /* the last refresh's BUSY time */
    uint32_t brr;            /* USART2 BRR of the last update */
    uint32_t rst_busy_low_us;  /* BUSY low after RST went low (0xFFFF: not within 1 ms) */
    uint32_t rst_busy_high_us; /* BUSY high after RST went high (0xFFFF: not within 5 ms) */
    uint32_t powered;          /* ENA driven high (BMS: always 0, there is no ENA) */
} epd_status_t;

void epd_init(void);                       /* pins and USART2; the breakout stays unpowered (ENA low) */
#ifndef BMS_BOARD
void epd_power(int on);                    /* the breakout's regulator (ENA, PA3); not in the BMS build */
#endif
int epd_idle(void);
/* Starts an update; both frames must stay unchanged until epd_take_result() returns non-zero.  old_fb is what the
 * panel shows now (the waveform's old data), new_fb what it will show.  Returns 0 if an update is still running. */
int epd_start(const uint8_t *old_fb, const uint8_t *new_fb, uint32_t now_ms);
void epd_poll(uint32_t now_ms);
int epd_take_result(void);                 /* EPD_RES_*: once per update */
const epd_status_t *epd_status(void);

#endif
