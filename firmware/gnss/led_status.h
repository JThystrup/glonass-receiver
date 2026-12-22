/* led_status.h -- the board's one status LED (green DS1 on ball B5) as a receiver status light.
 *
 *   on 1.5 s, off 0.5 s               boot lamp test (confirms the LED and its polarity)
 *   on                                booting after the lamp test (live: until the sample clocks run)
 *   even 1 Hz blink                   searching for satellites: cold acquisition, or tracking mode with no
 *                                     channel in TRACKING (pull-in, all lost)
 *   100 ms flash once a second        at least one satellite tracked, no position fix yet
 *   on, 150 ms off-blink per fix      position fix (the blink shows fixes are still arriving)
 *   slow blink, 2 s on / 2 s off      receiver stopped / harness scenario finished
 *   fast blink 4 Hz                   fault: no correlator, no sample clocks, no valid scenario (harness)
 *   dark                              the main loop has not run for LED_STALL_MS (hang, trap loop)
 *   + the LED inverted for 100 ms every 4 s: a health warning is latched ($PGLNS,S health field)
 * A parked CPU and a reboot hand the LED back to the gateware (hal_park / hal_reboot write 0): its own
 * default is a 1.43 Hz heartbeat.
 *
 * Hardware: gateware/litex/cores/glonass.py LedOverride, CSR ledctl_control: bit 0 = firmware override,
 * bit 1 = the LED.  The gateware drives the pad with the board's polarity (glonass/boards.py), so a set
 * bit lights it.
 *
 * Split so the blink keeps running while the main loop is busy (a PVT solve from flash can take
 * over 2 s): the main loop records the state (led_status_note, flash) and turns it into a small
 * blink descriptor when it changes; the 1 kHz tick calls led_status_isr every 10 ms (block RAM, no
 * flash calls -- check_ramtext.py), which evaluates that descriptor and writes the CSR only on a
 * change.  led_pattern() is the same computation as a pure function (host-tested). */
#ifndef LED_STATUS_H
#define LED_STATUS_H

#include <stdint.h>

#include "hal.h" /* on the SoC (GNSS_HAL_LITEX_INLINE) it brings the build's generated/soc.h */

#if defined(GNSS_HAL_LITEX_INLINE) && !(defined(GLONASS_LED_SINGLE) && GLONASS_LED_SINGLE && \
                                        defined(GLONASS_LED_ACTIVE_HIGH_FIXED))
#error "led_status.h: the SoC's soc.h does not describe one LED whose pad the gateware drives with the board polarity"
#endif

/* ledctl_control, and the register-0x54 values made from it */
#define LED_BIT_OVERRIDE (1u << 0) /* the firmware drives the LED (0: the gateware's heartbeat) */
#define LED_ON (1u << 1)
#define LED_OFF 0u

#define LED_TRACK_PERIOD_MS 1000u /* tracking = an LED_TRACK_ON_MS flash once a period */
#define LED_TRACK_ON_MS 100u
#define LED_STOP_PERIOD_MS 4000u /* stopped = on for the first half of every period */
#define LED_STOP_ON_MS 2000u

/* health bits that raise the warning flicker: everything except a host-side UART drop (bit 7),
 * which a PC opening the port mid-sentence can cause and which says nothing about the receiver */
#ifndef LED_HEALTH_MASK
#define LED_HEALTH_MASK (~(1u << 7))
#endif

#define LED_LAMP_STEP_MS 500u  /* lamp test: 4 steps, on on on off */
#define LED_BOOT_MS (4u * LED_LAMP_STEP_MS)
#define LED_ISR_PERIOD_MS 10u /* the tick evaluates the pattern every 10 ms (gnss_isr_tick gates the call) */
#define LED_FIX_BLINK_MS 150u
#define LED_WARN_PERIOD_MS 4000u
#define LED_WARN_MS 100u
#define LED_FAULT_PERIOD_MS 250u /* 4 Hz: on for the first half of every period */
#define LED_FAULT_ON_MS 125u
/* main-loop watchdog: the tick turns the LED dark once led_status_note has not been called for
 * this long.  Above the longest main-loop pass (a cold PVT solve from flash: ~2.1 s measured; one
 * acquisition step: ~0.12 s). */
#define LED_STALL_MS 5000u

/* ---- led-test hold: a register write to 0x54 (proto.c) = LED_HOLD_MAGIC | op << 8 | value --------
 * Holds the LED for LED_HOLD_MS after the write (each write restarts it), or until an op-0 write.
 * Any other value written to 0x54 is ignored (bits 31..16 must be the magic, bits 7..4 zero).
 *   op 0  release: back to the status pattern now
 *   op 1  on when bit 1 of the value is set, else off
 *   op 2  raw ledctl_control value in bits 0..3, written as it is (bit 0 = 0: the gateware's default)
 * The main loop keeps noting its state during a hold, so the watchdog stays fed; a real stall still
 * turns the LED dark.  Not shown during the boot lamp test. */
#define LED_HOLD_MAGIC 0x4C540000u /* 'LT' */
#define LED_HOLD_RELEASE 0u
#define LED_HOLD_SET 1u
#define LED_HOLD_RAW 2u
#define LED_HOLD_MS 8000u
/* register 0x54 read (led_status_reg): bits 0..3 = ledctl_control read back from the SoC, plus */
#define LED_REG_HOLD (1u << 8)     /* a led-test hold is pending: shown, except while the boot lamp test
                                    * or the watchdog's dark covers it (bits 0..3 tell) */
#define LED_REG_GW_FIXED (1u << 9) /* always 1: a set bit 1 lights the LED, whatever the pad's polarity */
#define LED_REG_SINGLE (1u << 11)  /* always 1: the board has one LED, bit 1 (bits 2, 3 and 10 are 0) */

typedef enum {
	LS_BOOT = 0,
	LS_ACQ = 1,
	LS_TRACK = 2,  /* tracking, no fix */
	LS_FIX = 3,
	LS_STOPPED = 4,
	LS_FAULT = 5
} led_state_t;

/* Pure: receiver mode -> LED state.  gm_mode uses gnss.h's GM_* values (BOOT 0, ACQ 1, TRACK 2,
 * STOPPED 3, FAULT 4); tracking = some channel is in TRACKING (rx_n_tracking() != 0: tracking mode
 * without it -- the pull-in after the hand-off, or every channel lost until the all-lost restart --
 * shows the search blink); harness_done = the scenario player reports DONE or STOPPED. */
led_state_t led_state_from(uint8_t gm_mode, uint8_t fix_valid, uint8_t tracking, uint8_t harness_done);

/* Pure: the ledctl_control value (override bit set, LED_ON or LED_OFF) for a state at time ms.  boot_ms =
 * tick when the lamp test started; fix_edge_ms = tick of the last new fix (0xFFFFFFFF = none); health =
 * gnss.health. */
uint32_t led_pattern(led_state_t s, uint32_t ms, uint32_t boot_ms, uint32_t fix_edge_ms, uint32_t health);

/* Main loop: record the current state; a change in `fixes` (the valid-fix counter) marks a new
 * fix for the off-blink.  Cheap (one store and a few compares) unless something changed; then it
 * rebuilds the tick's blink descriptor with interrupts masked for a few stores.  Call once per
 * main-loop pass: every call also feeds the tick's main-loop watchdog (LED_STALL_MS), ends an
 * expired led-test hold, and pins the end of the lamp test (a wrap of the 32-bit tick after 49.7
 * days does not replay it) and of an old fix blink (none again 24.8 days after the last fix). */
void led_status_note(led_state_t s, uint32_t fixes, uint32_t health, uint32_t ms);

/* Interrupt context, block RAM: evaluate the pattern at tick ms (dark instead once the main loop has
 * not noted for LED_STALL_MS) and write it through hal_leds() if the value changed.  gnss_isr_tick
 * calls it every LED_ISR_PERIOD_MS ticks (the other 9 ticks in 10 do not touch its I-cache line);
 * any rate works.  hal_leds must also live in block RAM (hal_litex.c GNSS_ISR_TEXT; check_ramtext.py
 * checks that nothing here calls into flash). */
void led_status_isr(uint32_t ms);

/* Start the boot lamp test now (call once at start-up; gnss_init calls it on every start, so a
 * restart of the firmware without a reset of the SoC replays the lamp test too).  Ends a hold. */
void led_status_boot(uint32_t ms);

/* Main loop (register 0x54 write): the led-test hold above.  0 = done, -1 = not a hold command
 * (ignored). */
int led_status_hold(uint32_t v, uint32_t ms);

/* Main loop (register 0x54 read): the LED register as described at LED_REG_*. */
uint32_t led_status_reg(void);

#endif
