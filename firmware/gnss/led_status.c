/* led_status.c -- see led_status.h for the blink codes and the main-loop / interrupt split.
 *
 * Block RAM is scarce (it holds .ramtext, .bss and the stack: every byte of interrupt code is a byte
 * of stack), so the tick's part is kept small: the main loop turns the state into a blink
 * descriptor (two values, a period and an on-time from a reference tick, and the health-warning
 * flicker length) whenever something changes, and the tick only evaluates that descriptor.  The pure
 * function led_pattern() is the same two steps, so the host tests of led_pattern() test exactly what
 * the tick computes.  The led-test hold is main-loop only: it replaces the descriptor, so it costs the
 * tick nothing. */
#include "led_status.h"

#include "gnss_cfg.h" /* GNSS_ISR_TEXT: .ramtext.gnss_isr on the target, empty on the host */
#include "hal.h"      /* hal_leds (block RAM on the target), hal_irq_save / hal_irq_restore */

/* the lamp test, one byte per LED_LAMP_STEP_MS step: on, on, on, off */
#define LED_LAMP_SEQ (LED_ON | (LED_ON << 8) | (LED_ON << 16) | (LED_OFF << 24))

typedef struct {
	uint32_t ref;     /* value a while (ms - ref) % period < on, else value b */
	uint32_t period;  /* >= 1 */
	uint32_t on;
	uint32_t warn_ms; /* inverted for the first warn_ms of every LED_WARN_PERIOD_MS (0: no warning) */
	uint32_t a, b;    /* ledctl_control values, override bit included */
} led_desc_t;

/* ---- pure functions (no state; host-testable) --------------------------------------------- */

led_state_t led_state_from(uint8_t gm_mode, uint8_t fix_valid, uint8_t tracking, uint8_t harness_done)
{
	switch (gm_mode) {
	case 0: return LS_BOOT;
	case 1: return harness_done ? LS_STOPPED : LS_ACQ;
	case 2: return harness_done ? LS_STOPPED : (fix_valid ? LS_FIX : (tracking ? LS_TRACK : LS_ACQ));
	case 3: return LS_STOPPED;
	default: return LS_FAULT;
	}
}

/* state -> descriptor (main loop, flash) */
static void led_desc_for(led_state_t s, uint32_t fix_edge_ms, uint32_t health, led_desc_t *d)
{
	d->ref = 0;
	d->period = 1;
	d->on = 0;
	d->warn_ms = (health & LED_HEALTH_MASK) ? LED_WARN_MS : 0u;
	d->a = LED_BIT_OVERRIDE | LED_ON;
	d->b = LED_BIT_OVERRIDE | LED_OFF;
	switch (s) {
	case LS_ACQ: /* even 1 Hz blink */
		d->period = 1000u;
		d->on = 500u;
		break;
	case LS_TRACK: /* a short flash once a second */
		d->period = LED_TRACK_PERIOD_MS;
		d->on = LED_TRACK_ON_MS;
		break;
	case LS_FIX: /* on, off for LED_FIX_BLINK_MS after each new fix */
		d->ref = fix_edge_ms;
		d->period = 0x80000000u; /* one-shot: (ms - edge) is < 2^31 for 24 days */
		d->on = fix_edge_ms != 0xFFFFFFFFu ? LED_FIX_BLINK_MS : 0u;
		d->a = LED_BIT_OVERRIDE | LED_OFF;
		d->b = LED_BIT_OVERRIDE | LED_ON;
		break;
	case LS_STOPPED: /* slow blink */
		d->period = LED_STOP_PERIOD_MS;
		d->on = LED_STOP_ON_MS;
		break;
	case LS_FAULT: /* fast 4 Hz blink, no warning overlay */
		d->period = LED_FAULT_PERIOD_MS;
		d->on = LED_FAULT_ON_MS;
		d->warn_ms = 0;
		break;
	default: /* LS_BOOT after the lamp test: on, no warning overlay */
		d->b = d->a;
		d->warn_ms = 0;
		break;
	}
}

/* descriptor + time -> ledctl_control value.  This is the whole interrupt-side computation:
 * always_inline (a plain 'static inline' used twice may be emitted out of line in .text = flash,
 * which check_ramtext.py rejects), no calls, remainders / quotients by registers or constants only
 * (rv32im remu / divu, no libgcc helper), no switch (no jump table in .rodata = flash). */
static inline __attribute__((always_inline)) uint32_t led_desc_eval(const volatile led_desc_t *d, uint32_t ms,
                                                                    uint32_t boot_ms)
{
	uint32_t v, t = ms - boot_ms; /* wraps correctly (unsigned) */
	if (t < LED_BOOT_MS)
		return LED_BIT_OVERRIDE | ((LED_LAMP_SEQ >> (8u * (t / LED_LAMP_STEP_MS))) & 0xFFu);
	v = ((ms - d->ref) % d->period) < d->on ? d->a : d->b;
	if ((ms % LED_WARN_PERIOD_MS) < d->warn_ms)
		v ^= LED_ON;
	return v;
}

uint32_t led_pattern(led_state_t s, uint32_t ms, uint32_t boot_ms, uint32_t fix_edge_ms, uint32_t health)
{
	led_desc_t d;
	led_desc_for(s, fix_edge_ms, health, &d);
	return led_desc_eval(&d, ms, boot_ms);
}

/* ---- state shared between the main loop and the tick ------------------------------------ */

static volatile led_desc_t led_desc = {0, 1u, 0, 0, 0xFu, 0xFu}; /* led_status_boot() fills it before the first tick */
static volatile uint32_t led_boot_ms;
static volatile uint32_t led_note_ms; /* tick of the last led_status_note (main-loop watchdog) */
static uint32_t led_last_value = 0xFFFFFFFFu; /* tick only: the last value written; forces the first write */
/* main loop only: the inputs of the current descriptor, and the led-test hold (led_hold: 1 while it
 * shows led_hold_v; led_hold_ms: tick of the command) */
static uint8_t led_state = LS_BOOT, led_warn, led_hold, led_hold_v;
static uint32_t led_last_fixes, led_fix_edge_ms = 0xFFFFFFFFu, led_hold_ms;

static void led_publish(void)
{
	led_desc_t d;
	uint32_t irq;
	led_desc_for((led_state_t)led_state, led_fix_edge_ms, led_warn ? LED_HEALTH_MASK : 0u, &d);
	if (led_hold) { /* led-test: steady, no warning flicker */
		d.warn_ms = 0;
		d.a = d.b = led_hold_v;
	}
	irq = hal_irq_save(); /* the tick must not see half a descriptor */
	led_desc.ref = d.ref;
	led_desc.period = d.period;
	led_desc.on = d.on;
	led_desc.warn_ms = d.warn_ms;
	led_desc.a = d.a;
	led_desc.b = d.b;
	hal_irq_restore(irq);
}

void led_status_boot(uint32_t ms)
{
	led_boot_ms = ms;
	led_note_ms = ms;
	led_state = LS_BOOT;
	led_hold = 0;
	led_last_value = 0xFFFFFFFFu;
	led_publish();
}

void led_status_note(led_state_t s, uint32_t fixes, uint32_t health, uint32_t ms)
{
	uint8_t warn = (health & LED_HEALTH_MASK) != 0u;
	int changed = (uint8_t)s != led_state || warn != led_warn;
	led_note_ms = ms; /* one aligned word store: the tick reads it whole */
	/* lamp test over: keep its reference exactly LED_BOOT_MS behind, so the tick's ms - boot_ms never
	 * drops below LED_BOOT_MS again, not even when the 32-bit tick wraps (49.7 days).  Costs the tick
	 * nothing; the tick's ms is never behind this ms (same counter, read later). */
	if (ms - led_boot_ms >= LED_BOOT_MS)
		led_boot_ms = ms - LED_BOOT_MS;
	if (fixes != led_last_fixes) {
		led_last_fixes = fixes;
		led_fix_edge_ms = ms;
		changed = 1;
	}
	/* the fix blink is a one-shot of period 2^31 ms: forget an edge 2^30 ms (12.4 days) old, so a
	 * receiver stuck in the fix state without new fixes does not blink again 24.8 days later */
	if (led_fix_edge_ms != 0xFFFFFFFFu && ms - led_fix_edge_ms >= 0x40000000u) {
		led_fix_edge_ms = 0xFFFFFFFFu;
		changed = 1;
	}
	/* the hold ends LED_HOLD_MS after its command (unsigned difference: wrap-safe; the flag is cleared
	 * here once, so a wrap of the tick 49.7 days later cannot bring it back) */
	if (led_hold && ms - led_hold_ms >= LED_HOLD_MS) {
		led_hold = 0;
		changed = 1;
	}
	if (changed) {
		led_state = (uint8_t)s;
		led_warn = warn;
		led_publish();
	}
}

int led_status_hold(uint32_t v, uint32_t ms)
{
	uint32_t op = (v >> 8) & 0xFFu, c = v & 0xFu;
	if ((v & 0xFFFF00F0u) != LED_HOLD_MAGIC || op > LED_HOLD_RAW)
		return -1;
	led_hold = op != LED_HOLD_RELEASE;
	led_hold_ms = ms;
	led_hold_v = (uint8_t)(op == LED_HOLD_SET ? (LED_BIT_OVERRIDE | (c & LED_ON)) : c);
	led_publish();
	return 0;
}

uint32_t led_status_reg(void)
{
	return (hal_leds_read() & 0xFu) | (led_hold ? LED_REG_HOLD : 0u) | LED_REG_GW_FIXED | LED_REG_SINGLE;
}

GNSS_ISR_TEXT void led_status_isr(uint32_t ms)
{
	uint32_t v = led_desc_eval(&led_desc, ms, led_boot_ms);
	/* main-loop watchdog: the descriptor would keep showing the last state after a hang or a trap
	 * loop (the tick still runs); go dark instead (unsigned: ms >= led_note_ms).  Dark, not the
	 * fault blink: 6 instructions of block RAM instead of 13, and a hang stays distinguishable from a
	 * fault the firmware itself detected; steadily on would read as a fix. */
	if (ms - led_note_ms > LED_STALL_MS)
		v = LED_BIT_OVERRIDE | LED_OFF;
	if (v != led_last_value) {
		led_last_value = v;
		hal_leds(v);
	}
}
