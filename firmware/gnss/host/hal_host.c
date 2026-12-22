/* hal_host.c -- hal.h on the PC, for the end-to-end test of the real firmware (host/gnss_host.py).
 *
 * The peripherals are emulated at REGISTER level, so the firmware's own drivers (corr.c, vfe.c,
 * player.c, acqmgr.c) run unchanged:
 *   correlator  corr_top.v map v2: ID/CAPS/CTRL/STATUS/SAMPLE/DUMP_PENDING (RW1C)/DUMP_OVERRUN (RW1C)/
 *               IRQ_MASK/DUMP_BANK/CH_ENABLED/LD|CM|DIS_PENDING, per-channel staging words + CH_CTRL
 *               strobes, the two-bank mailbox.  The sample engine (glonass/correlator_model.py) runs
 *               in Python: it delivers records with host_corr_deliver() and executes the strobes it
 *               pops with host_corr_pop_cmd() (LOAD / COMMIT / DISABLE / SOFT_RESET / CTRL).
 *   VFE         sim_frontend.v map: CTRL/STATUS/STATUS_CLR/THRESH/SEEDs/SAMPLE_CNT/REC_PUSH (11 words)/
 *               REC_ABORT/SYM_PUSH/SYM_FLUSH/SYM_UFL/ID/SYM_STATUS with the 16-deep record FIFO and the
 *               2-word symbol FIFOs (overflow -> REC_OVF / SYM_OVF, write dropped, as the RTL).  Every
 *               write that reaches the generator is queued with the sample index at which it was made
 *               (host_vfe_pop_event); Python (glonass/frontend_fast.py) applies them and reports FIFO
 *               occupancy, LATE and UNDERFLOW back (host_vfe_set_state).
 *   capture     a request is served by Python from the generated stream (host_capture_poll/fill).
 *   UART        byte queues; flash scenario region = a buffer the test provides; ticks = 2.5 per
 *               sample (48 MHz / 19.2 MHz).
 *   status LED  every hal_leds() write (the ledctl_control value; glonass/status_led.py decodes it) is
 *               logged with the firmware's 1 kHz tick count (gnss.ms = the harness's millisecond) and the
 *               stream sample index: host_led_count / host_led_get (a ring of the last LEDQ writes).
 *   sample hub  live build (GNSS_HARNESS=0, no VFE): hal_stream() is queued as an event (EV_STREAM) and
 *               Python's generator plays the scenario as the ADC stream from the CLEAR on.
 * Fault injection (host/faults.py): the hardware misbehaviour the SoC can show is settable -- a stuck
 * commit fetch (CM_PENDING), the correlator bridge without clk96 (every access answers 0xDEADC10C,
 * one timeout counted per outage, glonass_map.md 1), the SoC stream fault counters (bridge timeouts,
 * clk96 CDC drops, live-ADC drops), a capture that never completes or ends with the error bit, the
 * sys / sample clock ratio behind hal_ticks(), a UART TX line at a real baud (64-byte FIFO drained by
 * Python every millisecond) and an RX FIFO of limited depth.  host_clock_* / host_anchor_shift reach
 * into the firmware's state for the clock-wrap regression tests (an anchor 2^31 samples old, a clock
 * jump of 223.696 s, a channel transmit time off by 210 s).
 *   PPS core    PPSGen, interface v1.1 (hal.h), modelled exactly per sample index: the 48-bit hub count
 *               (= g + the samples a post-hub drop took from g: host_pps_hub_skip), arm / LATE by the
 *               modular rule, the edge when the count reaches the target, the period re-arm, FIRED / last,
 *               OUTPUT_EN / INVERT, RUNNING; every edge is logged with the pin state and the firmware's
 *               time state at that moment (host_pps_edge), and so is a pin that rose because OUTPUT_EN was
 *               switched on mid-pulse (flag PPS_EV_SPURIOUS).  Python advances it with the stream
 *               (host_pps_advance); an access first brings it to the counter the firmware sees (+ sub).
 * Single-threaded: Python calls the firmware's interrupt entry points between main-loop passes, so
 * hal_irq_save/restore have nothing to do.  Not part of any target image.
 */
#include <stdint.h>
#include <string.h>

#include "../corr.h"
#include "../fix.h"
#include "../gnss.h"
#include "../hal.h"
#include "../rx.h"
#include "../timing.h"
#include "../vfe.h"

#define EXPORT __declspec(dllexport)
#define NCH 16
#define CMDQ 1024
#define EVQ 4096
#define TXQ (1u << 20)
#define RXQ 4096
#define LEDQ 4096

enum { CMD_LOAD = 1, CMD_DISABLE = 2, CMD_COMMIT = 3, CMD_SOFT_RESET = 4, CMD_CTRL = 5 };
enum { EV_RECORD = 1, EV_SYM = 2, EV_CTRL = 3, EV_SOFT_RESET = 4, EV_SYM_FLUSH = 5, EV_STREAM = 6 };
#define DEAD_WORD 0xDEADC10Cu /* corr_wb.v: the answer to an abandoned access */
#define UART_TX_FIFO 64u      /* the LiteX UART PHY's TX FIFO (gnss_cfg.h GNSS_UART_TX_LEN) */

typedef struct {
	uint8_t op, ch;
	uint32_t w[8];
} cmd_t;

typedef struct {
	uint32_t type;
	uint32_t w[11];
	uint64_t at;
} ev_t;

static struct {
	uint64_t sample;
	uint32_t n_ch;
	/* correlator */
	uint32_t ctrl, irq_mask, pending, overrun, bank, ch_enabled, status_drop, hi_latch;
	uint32_t mbox[NCH][2][16];
	uint32_t cfg[NCH][12];
	uint32_t sh_mask[NCH];
	cmd_t cmd[CMDQ];
	uint32_t cmd_head, cmd_tail;
	/* VFE */
	int vfe_present;
	uint32_t vctrl, vthresh, vseed_i, vseed_q, vsticky, vufl, v_hi_latch;
	uint32_t rec_w[11], rec_n;
	uint32_t rec_queued;
	uint32_t sym_queued[NCH];
	ev_t ev[EVQ];
	uint32_t ev_head, ev_tail, ev_lost;
	/* capture */
	uint32_t cap_req, cap_state, cap_bytes;
	uint64_t cap_start;
	uint8_t capbuf[65536];
	/* uart */
	uint8_t tx[TXQ];
	uint32_t tx_head, tx_tail;
	uint8_t rx[RXQ];
	uint32_t rx_head, rx_tail;
	/* flash, irq, cost */
	const uint8_t *scn;
	uint32_t scn_len;
	uint32_t irq_en;
	uint64_t cost_us;
	uint32_t spi_words[5], spi_status, clk_status, clkout_hz, spi_writes;
	uint32_t spi_cycles, spi_no_wdog; /* firmware CHIPEN cycles; 1: the SoC has no CLKOUT watchdog */
	uint32_t reboots, parks;
	uint32_t sub; /* realistic time: samples the CPU is into the current millisecond (SAMPLE_LO) */
	/* status LED writes (ring: write n at n % LEDQ) */
	uint32_t led_n, led_v[LEDQ], led_ms[LEDQ];
	uint64_t led_sample[LEDQ];
	/* fault injection (all 0 = the healthy machine) */
	uint32_t cm_stuck;          /* CM_PENDING reads: these channels' commit fetch never completes */
	uint32_t bus_dead;          /* clk96 stopped: the correlator bridge answers DEAD_WORD */
	uint32_t bus_outstanding;   /* the abandoned access of this outage (counted once) */
	uint32_t stream_cnt[3];     /* corr_timeouts, corr_cdc_drops, samplehub_live_drops */
	uint32_t cap_error;         /* capture status: ERROR set */
	uint32_t tick_num, tick_den; /* hal_ticks() = sample * num / den (5 / 2: 48 MHz / 19.2 MHz) ... */
	uint64_t tick_off;           /* ... + the sys-clock time that passed while no sample flowed */
	uint32_t tx_limited, tx_fifo; /* UART TX at a real baud: FIFO level, drained by host_uart_tx_line */
	uint32_t rx_depth, rx_lost; /* UART RX FIFO depth (0: unlimited) and the bytes it dropped */
} H;

/* ================================================================================================
 * host control API (ctypes)
 * ============================================================================================== */
EXPORT void host_reset(uint32_t n_corr_ch, int vfe_present, uint32_t capture_bytes)
{
	memset(&H, 0, sizeof H);
	H.spi_writes = 8u; /* the FPGA's own sequence after configuration */
	H.n_ch = n_corr_ch;
	H.vfe_present = vfe_present;
	H.cap_bytes = capture_bytes > sizeof H.capbuf ? (uint32_t)sizeof H.capbuf : capture_bytes;
	H.vthresh = 2415200u;
	H.vctrl = VFE_CTRL_NOISE_EN;
	H.tick_num = 5u;
	H.tick_den = 2u;
}

EXPORT void host_set_sample(uint64_t n) { H.sample = n; }
/* Realistic time charges CPU cost with sub-millisecond carry: the correlator's SAMPLE_LO (what the
 * firmware reads as "now") then runs that many samples ahead of the harness's 1 ms grid, so a stale
 * "now" is stale by a non-integer number of code periods, as on the hardware. */
EXPORT void host_set_sub(uint32_t n) { H.sub = n; }
EXPORT uint64_t host_get_sample(void) { return H.sample; }
EXPORT void host_set_scenario(const uint8_t *p, uint32_t n)
{
	H.scn = p;
	H.scn_len = n;
}
EXPORT void host_set_rf(const uint32_t *words, uint32_t spi_status, uint32_t clk_status, uint32_t clkout_hz)
{
	memcpy(H.spi_words, words, sizeof H.spi_words);
	H.spi_status = spi_status;
	H.clk_status = clk_status;
	H.clkout_hz = clkout_hz;
}

/* correlator */
EXPORT void host_corr_deliver(uint32_t c, const uint32_t *w)
{
	uint32_t b = (w[0] >> 16) & 1u, bit = 1u << c;
	memcpy(H.mbox[c][b], w, 16 * sizeof(uint32_t));
	H.bank = (H.bank & ~bit) | (b << c);
	if (H.pending & bit)
		H.overrun |= bit;
	H.pending |= bit;
}
EXPORT int host_corr_irq(void) { return (H.irq_en & HAL_IRQ_CORR) && (H.pending & H.irq_mask) != 0; }
EXPORT uint32_t host_corr_ctrl(void) { return H.ctrl; }
EXPORT void host_corr_sample_drop(void) { H.status_drop = 1; }
EXPORT int host_corr_pop_cmd(uint8_t *op, uint8_t *ch, uint32_t *w)
{
	cmd_t *c;
	if (H.cmd_tail == H.cmd_head)
		return 0;
	c = &H.cmd[H.cmd_tail];
	*op = c->op;
	*ch = c->ch;
	memcpy(w, c->w, sizeof c->w);
	H.cmd_tail = (H.cmd_tail + 1u) % CMDQ;
	return 1;
}
EXPORT void host_corr_set_enabled(uint32_t mask) { H.ch_enabled = mask; }

/* VFE */
EXPORT int host_vfe_pop_event(uint32_t *type, uint32_t *w, uint64_t *at)
{
	ev_t *e;
	if (H.ev_tail == H.ev_head)
		return 0;
	e = &H.ev[H.ev_tail];
	*type = e->type;
	memcpy(w, e->w, sizeof e->w);
	*at = e->at;
	H.ev_tail = (H.ev_tail + 1u) % EVQ;
	return 1;
}
EXPORT void host_vfe_set_state(uint32_t rec_queued, const uint32_t *sym_queued, uint32_t sticky_or, uint32_t ufl_or)
{
	uint32_t c;
	H.rec_queued = rec_queued;
	for (c = 0; c < NCH; c++)
		H.sym_queued[c] = sym_queued[c];
	H.vsticky |= sticky_or;
	H.vufl |= ufl_or;
}
EXPORT uint32_t host_vfe_lost_events(void) { return H.ev_lost; }

/* capture */
EXPORT int host_capture_poll(uint32_t *n_samples)
{
	if (H.cap_state != 1)
		return 0;
	*n_samples = H.cap_req;
	return 1;
}
EXPORT void host_capture_fill(const uint8_t *packed, uint32_t nbytes, uint64_t start)
{
	if (nbytes > H.cap_bytes)
		nbytes = H.cap_bytes;
	memcpy(H.capbuf, packed, nbytes);
	H.cap_start = start;
	H.cap_state = 2;
}

/* UART */
EXPORT void host_uart_rx_push(const uint8_t *p, uint32_t n)
{
	uint32_t i;
	for (i = 0; i < n; i++) {
		uint32_t nh = (H.rx_head + 1u) % RXQ, level = (H.rx_head - H.rx_tail + RXQ) % RXQ;
		if (nh == H.rx_tail || (H.rx_depth && level >= H.rx_depth)) {
			H.rx_lost++; /* the FIFO is full: the byte is lost (UART overrun) */
			continue;
		}
		H.rx[H.rx_head] = p[i];
		H.rx_head = nh;
	}
}
EXPORT uint32_t host_uart_tx_pop(uint8_t *p, uint32_t cap)
{
	uint32_t n = 0;
	while (H.tx_tail != H.tx_head && n < cap) {
		p[n++] = H.tx[H.tx_tail];
		H.tx_tail = (H.tx_tail + 1u) % TXQ;
	}
	return n;
}

/* the link's engine channel (hal_eng_*): the Python side moves the bytes to and from an engine (a host build of
 * the STM32's, firmware/stm32/host) -- or nothing, and the channel stays absent */
#define EQ 4096u
#ifndef HOST_ENG_TX_FIFO
#define HOST_ENG_TX_FIFO (EQ - 1u) /* bytes the TX side holds between two moves (the gateware's FIFO: 128) */
#endif
static uint8_t eng_tx[EQ], eng_rx[EQ];
static uint32_t eng_tx_head, eng_tx_tail, eng_rx_head, eng_rx_tail, eng_on;
EXPORT void host_eng_enable(uint32_t on) { eng_on = on; }
EXPORT uint32_t host_eng_tx_pop(uint8_t *p, uint32_t cap)
{
	uint32_t n = 0;
	while (eng_tx_tail != eng_tx_head && n < cap) {
		p[n++] = eng_tx[eng_tx_tail];
		eng_tx_tail = (eng_tx_tail + 1u) % EQ;
	}
	return n;
}
EXPORT uint32_t host_eng_rx_push(const uint8_t *p, uint32_t n)
{
	uint32_t i;
	for (i = 0; i < n; i++) {
		uint32_t nh = (eng_rx_head + 1u) % EQ;
		if (nh == eng_rx_tail)
			return i;
		eng_rx[eng_rx_head] = p[i];
		eng_rx_head = nh;
	}
	return n;
}
int hal_eng_present(void) { return eng_on != 0; }
int hal_eng_putc(uint8_t c)
{
	uint32_t nh = (eng_tx_head + 1u) % EQ;
	if (!eng_on || nh == eng_tx_tail || (eng_tx_head + EQ - eng_tx_tail) % EQ >= HOST_ENG_TX_FIFO)
		return 0;
	eng_tx[eng_tx_head] = c;
	eng_tx_head = nh;
	return 1;
}
int hal_eng_getc(void)
{
	int c;
	if (!eng_on || eng_rx_tail == eng_rx_head)
		return -1;
	c = eng_rx[eng_rx_tail];
	eng_rx_tail = (eng_rx_tail + 1u) % EQ;
	return c;
}

EXPORT uint32_t host_irq_enabled(void) { return H.irq_en; }
EXPORT uint64_t host_take_cost_us(void)
{
	uint64_t c = H.cost_us;
	H.cost_us = 0;
	return c;
}
EXPORT uint32_t host_reboots(void) { return H.reboots; }
EXPORT uint32_t host_parks(void) { return H.parks; }
/* LED writes since host_reset; host_led_get(i) returns 1 and write number i while it is still in
 * the ring (i >= count - LEDQ), else 0 */
EXPORT uint32_t host_led_count(void) { return H.led_n; }
EXPORT int host_led_get(uint32_t i, uint32_t *value, uint32_t *ms, uint64_t *sample)
{
	if (i >= H.led_n || H.led_n - i > LEDQ)
		return 0;
	*value = H.led_v[i % LEDQ];
	*ms = H.led_ms[i % LEDQ];
	*sample = H.led_sample[i % LEDQ];
	return 1;
}

/* ---- fault injection (host/faults.py) ---------------------------------------------------------- */
EXPORT void host_fault_commit_stuck(uint32_t mask) { H.cm_stuck = mask; }
/* clk96 stops (1) / runs again (0): while it is stopped every correlator access answers DEAD_WORD at
 * once and writes are dropped, and the first access of the outage counts one bridge timeout (it stays
 * outstanding until the clock is back; glonass_map.md 1) */
EXPORT void host_fault_bus_dead(uint32_t dead)
{
	H.bus_dead = dead;
	if (!dead)
		H.bus_outstanding = 0;
}
EXPORT void host_stream_fault_add(uint32_t which, uint32_t n)
{
	if (which < 3)
		H.stream_cnt[which] += n;
}
EXPORT uint32_t host_stream_fault_get(uint32_t which) { return which < 3 ? H.stream_cnt[which] : 0u; }
EXPORT void host_fault_capture_error(uint32_t on) { H.cap_error = on; }
/* the pending capture request vanishes (a lost start pulse): the engine idles, neither busy nor done */
EXPORT void host_capture_drop(void) { H.cap_state = 0; }
/* hal_ticks() per sample = num / den: the sys clock against the sample clock (5 / 2 nominal) */
EXPORT void host_set_tick_ratio(uint32_t num, uint32_t den)
{
	H.tick_num = num;
	H.tick_den = den ? den : 1u;
}
/* sys-clock ticks that passed without a sample (no stream: the 48 MHz clock runs on) */
EXPORT void host_ticks_advance(uint32_t n) { H.tick_off += n; }
/* UART TX at a real line rate: limited = 1 gives the 64-byte TX FIFO; the line takes `bytes` out of it
 * (Python calls this every millisecond with the bytes the baud rate moves in it) */
EXPORT void host_uart_tx_limit(uint32_t limited) { H.tx_limited = limited; H.tx_fifo = 0; }
EXPORT void host_uart_tx_line(uint32_t bytes) { H.tx_fifo = bytes >= H.tx_fifo ? 0u : H.tx_fifo - bytes; }
/* UART RX FIFO depth (0: unlimited): host_uart_rx_push drops what does not fit (hardware overrun) */
EXPORT void host_uart_rx_depth(uint32_t n) { H.rx_depth = n; }
EXPORT uint32_t host_uart_rx_lost(void) { return H.rx_lost; }
EXPORT uint32_t host_uart_rx_level(void) { return (H.rx_head - H.rx_tail + RXQ) % RXQ; }

/* Firmware-state faults for the clock-wrap regression tests.  host_clock_age: the receiver clock's
 * anchor moved `samples` back on the same time line, as if pvt_rx_time_init / the last rebase had run
 * that long ago (t_rx(n) unchanged while n - n0 < 2^31).  host_clock_jump: the receiver clock jumps by
 * `s` seconds (what the 32-bit wrap did: -223.696 s).  host_anchor_shift: channel c's anchor (the
 * satellite time of its string) off by `s` seconds, i.e. its transmit times.  Return 1 if applied. */
EXPORT int host_clock_age(uint32_t samples)
{
#if GNSS_ENGINE == 1
	(void)samples;
	return 0;
#else
	pvt_rx_clock_t *clk = engine_diag_clock();
	if (!clk->valid)
		return 0;
	clk->n0 -= samples;
	clk->t0.frac -= (double)samples / clk->fs_hz;
	pvt_time_split_normalize(&clk->t0);
	return 1;
#endif
}
EXPORT int host_clock_jump(double s)
{
#if GNSS_ENGINE == 1
	(void)s;
	return 0;
#else
	pvt_rx_clock_t *clk = engine_diag_clock();
	if (!clk->valid)
		return 0;
	clk->t0.frac += s;
	pvt_time_split_normalize(&clk->t0);
	return 1;
#endif
}
EXPORT int host_anchor_shift(uint32_t c, double s)
{
	if (!rx.t || c >= rx.n_hw || !rx.t->ch[c].anchored)
		return 0;
	rx.t->ch[c].anchor_t += s;
	while (rx.t->ch[c].anchor_t >= 86400.0)
		rx.t->ch[c].anchor_t -= 86400.0;
	while (rx.t->ch[c].anchor_t < 0.0)
		rx.t->ch[c].anchor_t += 86400.0;
	return 1;
}
/* Tracker state of channel c for the fault tests / diagnostics: state, locked, cn0_cdb, code_d, code_n,
 * code_bad, lost_reason, de_q29, n_dumps, seq_gaps (0 when not tracking). */
EXPORT int host_trk_channel(uint32_t c, int32_t *out)
{
	const trk_channel_t *t;
	if (!rx.t || c >= TRK_MAX_CHANNELS)
		return 0;
	t = &rx.t->trk.ch[c];
	out[0] = t->state;
	out[1] = t->locked;
	out[2] = t->cn0_cdb;
	out[3] = t->code_d;
	out[4] = (int32_t)t->code_n;
	out[5] = t->code_bad;
	out[6] = t->lost_reason;
	out[7] = t->de_q29;
	out[8] = (int32_t)t->n_dumps;
	out[9] = t->seq_gaps;
	return 1;
}

/* fix-state values the fault checks read (host/invariants.py FIX_*): rejects, reject_run, fixes,
 * fixes_2d, have_ref, clk.valid, clk.n0, epochs, last_epoch_sample (low, high word), rx.code_losses */
EXPORT uint32_t host_fix_counter(uint32_t which)
{
	switch (which) {
	case 0: return fix.rejects;
#if GNSS_ENGINE != 1
	case 1: return engine_diag(ENGINE_DIAG_REJECT_RUN);
	case 2: return fix.fixes;
	case 3: return fix.fixes_2d;
	case 4: return engine_diag(ENGINE_DIAG_HAVE_REF);
	case 5: return engine_diag(ENGINE_DIAG_CLK_VALID);
	case 6: return engine_diag(ENGINE_DIAG_CLK_N0);
#endif
	case 7: return fix.epochs;
	case 8: return (uint32_t)fix.last_epoch_sample;
	case 9: return (uint32_t)(fix.last_epoch_sample >> 32);
	case 10: return rx.code_losses;
	default: return 0;
	}
}

/* ================================================================================================
 * hal.h
 * ============================================================================================== */
void hal_init(void) {}
uint32_t hal_build_id(void) { return 0x484F5354u; /* 'HOST' */ }
uint32_t hal_build_flags(void) { return 0x2u; /* BF_PARK */ }
uint32_t hal_ticks(void) { return (uint32_t)(H.sample * H.tick_num / H.tick_den + H.tick_off); }
static void pps_restart(void);
/* The sample counter restarts from 0 (VFE SOFT_RESET, hub CLEAR); the sys clock does not. */
static void sample_restart(void)
{
	H.tick_off += H.sample * H.tick_num / H.tick_den;
	H.sample = 0;
	pps_restart();
}
uint32_t hal_cycles(void) { return 0; }
/* the bridge without clk96: one timeout per outage (the abandoned access stays outstanding) */
static uint32_t bus_timeout(void)
{
	if (!H.bus_outstanding) {
		H.bus_outstanding = 1;
		H.stream_cnt[0]++;
	}
	return DEAD_WORD;
}
static const uint32_t dead_mbox[16] = {
	DEAD_WORD, DEAD_WORD, DEAD_WORD, DEAD_WORD, DEAD_WORD, DEAD_WORD, DEAD_WORD, DEAD_WORD,
	DEAD_WORD, DEAD_WORD, DEAD_WORD, DEAD_WORD, DEAD_WORD, DEAD_WORD, DEAD_WORD, DEAD_WORD,
};
const volatile uint32_t *hal_corr_mbox(uint32_t c, uint32_t b)
{
	if (H.bus_dead) {
		bus_timeout();
		return dead_mbox;
	}
	return H.mbox[c & 15u][b & 1u];
}
void hal_reboot(void)
{
	hal_leds(0); /* as hal_litex.c: the LED back to the gateware */
	H.reboots++;
}
void hal_park(void)
{
	static const char ack[] = HAL_PARK_ACK; /* as hal_litex.c (the host model does not spin) */
	const char *s;
	hal_leds(0); /* as hal_litex.c: the LED back to the gateware while parked */
	for (s = ack; *s; s++)
		if (hal_uart_tx_ready())
			hal_uart_putc((uint8_t)*s);
	H.parks++;
}
void hal_leds(uint32_t v)
{
	uint32_t k = H.led_n % LEDQ;
	H.led_v[k] = v;
	H.led_ms[k] = gnss.ms;
	H.led_sample[k] = H.sample;
	H.led_n++;
}
/* the register as the SoC would read it back (CSRStorage of 4 bits) */
uint32_t hal_leds_read(void) { return H.led_n ? H.led_v[(H.led_n - 1u) % LEDQ] & 0xFu : 0u; }
uint32_t hal_stack_peak(void) { return 0; } /* no painted stack on the host */
uint32_t hal_stack_size(void) { return 0; }
void hal_irq_enable(uint32_t sources) { H.irq_en = sources; }
uint32_t hal_irq_save(void) { return 0; }
void hal_irq_restore(uint32_t s) { (void)s; }
/* The declared target CPU time of the main-loop work just done.  Without a callback it accumulates
 * (host_take_cost_us: the harness charges it after the pass); with one (realistic time) the harness
 * advances the machine -- stream, tick interrupt, correlator -- right here, in the middle of the pass,
 * exactly as the hardware's samples keep flowing while the CPU computes: a sample index the firmware
 * read before this work is that much older afterwards. */
typedef void (*host_cost_cb_t)(uint32_t us);
static host_cost_cb_t cost_cb;
EXPORT void host_set_cost_cb(host_cost_cb_t cb) { cost_cb = cb; }
void hal_cost_hint(uint32_t us)
{
	if (cost_cb)
		cost_cb(us);
	else
		H.cost_us += us;
}

int hal_uart_getc(void)
{
	int c;
	if (H.rx_tail == H.rx_head)
		return -1;
	c = H.rx[H.rx_tail];
	H.rx_tail = (H.rx_tail + 1u) % RXQ;
	return c;
}
int hal_uart_tx_ready(void)
{
	if (H.tx_limited && H.tx_fifo >= UART_TX_FIFO)
		return 0; /* the line has not taken the FIFO's bytes yet */
	return ((H.tx_head + 1u) % TXQ) != H.tx_tail;
}
void hal_uart_putc(uint8_t c)
{
	H.tx[H.tx_head] = c;
	H.tx_head = (H.tx_head + 1u) % TXQ;
	if (H.tx_limited)
		H.tx_fifo++;
}
uint32_t hal_uart_baud(void) { return GNSS_UART_BAUD; } /* as the SoC after hal_init */

static void cmd_push(uint8_t op, uint8_t ch, const uint32_t *w, uint32_t n)
{
	cmd_t *c = &H.cmd[H.cmd_head];
	memset(c, 0, sizeof *c);
	c->op = op;
	c->ch = ch;
	if (w)
		memcpy(c->w, w, n * sizeof(uint32_t));
	H.cmd_head = (H.cmd_head + 1u) % CMDQ;
}

uint32_t hal_corr_rd(uint32_t a)
{
	if (H.bus_dead)
		return bus_timeout();
	if (a < 0x020) {
		switch (a) {
		case CORR_A_ID: return CORR_ID_VALUE;
		case CORR_A_CAPS: return H.n_ch | (3u << 8) | (5u << 12) | (24u << 16) | (4u << 24);
		case CORR_A_CTRL: return H.ctrl;
		case CORR_A_STATUS: return H.status_drop ? CORR_STATUS_SAMPLE_DROP : 0u;
		case CORR_A_SAMPLE_LO:
			H.hi_latch = (uint32_t)((H.sample + H.sub) >> 32) & 0xFFFFu;
			return (uint32_t)(H.sample + H.sub);
		case CORR_A_SAMPLE_HI: return H.hi_latch;
		case CORR_A_PENDING: return H.pending;
		case CORR_A_OVERRUN: return H.overrun;
		case CORR_A_IRQ_MASK: return H.irq_mask;
		case CORR_A_BANK: return H.bank;
		case CORR_A_CH_ENABLED: return H.ch_enabled;
		case CORR_A_CM_PENDING: return H.cm_stuck & H.ch_enabled; /* fault: a commit fetch hangs */
		default: return 0; /* LD/CM/DIS_PENDING: strobes are executed before the next record */
		}
	}
	if (a >= 0x100 && a < 0x200) {
		uint32_t c = (a - 0x100) >> 4, w = a & 15u;
		if (c >= H.n_ch)
			return 0;
		return w == 13 ? H.sh_mask[c] : 0u; /* staging words are write-only */
	}
	if (a >= 0x200 && a < 0x400) {
		uint32_t c = (a - 0x200) >> 5, b = (a >> 4) & 1u, w = a & 15u;
		return c < H.n_ch ? H.mbox[c][b][w] : 0u;
	}
	return 0;
}

void hal_corr_wr(uint32_t a, uint32_t v)
{
	if (H.bus_dead) {
		bus_timeout(); /* dropped */
		return;
	}
	if (a < 0x020) {
		switch (a) {
		case CORR_A_CTRL:
			if (v & CORR_CTRL_SOFT_RESET) {
				H.ctrl = 0;
				H.pending = H.overrun = H.bank = H.ch_enabled = 0;
				memset(H.sh_mask, 0, sizeof H.sh_mask);
				H.status_drop = 0;
				cmd_push(CMD_SOFT_RESET, 0, 0, 0);
			} else {
				H.ctrl = v & CORR_CTRL_EN;
				cmd_push(CMD_CTRL, 0, &H.ctrl, 1);
			}
			break;
		case CORR_A_STATUS: H.status_drop = 0; break;
		case CORR_A_PENDING: H.pending &= ~v; break;
		case CORR_A_OVERRUN: H.overrun &= ~v; break;
		case CORR_A_IRQ_MASK: H.irq_mask = v; break;
		default: break;
		}
		return;
	}
	if (a >= 0x100 && a < 0x200) {
		uint32_t c = (a - 0x100) >> 4, w = a & 15u;
		if (c >= H.n_ch)
			return;
		if (w < 12) {
			H.cfg[c][w] = v;
			if (w >= 8)
				H.sh_mask[c] |= 1u << (w - 8);
		} else if (w == 12) {
			if (v & CORR_CH_LOAD) {
				cmd_push(CMD_LOAD, (uint8_t)c, H.cfg[c], 8);
				H.sh_mask[c] = 0;
				H.ch_enabled |= 1u << c;
			} else if (v & CORR_CH_DISABLE) {
				cmd_push(CMD_DISABLE, (uint8_t)c, 0, 0);
				H.sh_mask[c] = 0;
				H.ch_enabled &= ~(1u << c);
			} else if (v & CORR_CH_COMMIT) {
				uint32_t w3[3] = {H.cfg[c][8], H.cfg[c][9], H.sh_mask[c]};
				cmd_push(CMD_COMMIT, (uint8_t)c, w3, 3);
				H.sh_mask[c] = 0;
			}
		}
	}
}

static void ev_push(uint32_t type, const uint32_t *w, uint32_t n)
{
	uint32_t nh = (H.ev_head + 1u) % EVQ;
	ev_t *e;
	if (nh == H.ev_tail) {
		H.ev_lost++;
		return;
	}
	e = &H.ev[H.ev_head];
	memset(e, 0, sizeof *e);
	e->type = type;
	if (w)
		memcpy(e->w, w, n * sizeof(uint32_t));
	e->at = H.sample;
	H.ev_head = nh;
}

int hal_vfe_present(void) { return H.vfe_present; }

uint32_t hal_vfe_rd(uint32_t a)
{
	uint32_t c, v = 0;
	switch (a) {
	case VFE_A_CTRL: return H.vctrl;
	case VFE_A_STATUS:
		v = (H.rec_queued == 0 ? VFE_ST_REC_EMPTY : 0u) | (H.rec_queued >= VFE_REC_FIFO_DEPTH ? VFE_ST_REC_FULL : 0u) |
		    (H.rec_queued ? VFE_ST_REC_PENDING : 0u) | (H.vsticky & (VFE_ST_STICKY | VFE_ST_UNDERFLOW)) |
		    ((H.vufl ? VFE_ST_UNDERFLOW : 0u)) | ((H.rec_queued & 0x1Fu) << 8);
		return v;
	case VFE_A_THRESH: return H.vthresh;
	case VFE_A_SAMPLE_LO:
		H.v_hi_latch = (uint32_t)(H.sample >> 32) & 0xFFFFu;
		return (uint32_t)H.sample;
	case VFE_A_SAMPLE_HI: return H.v_hi_latch;
	case VFE_A_SYM_UFL: return H.vufl;
	case VFE_A_ID: return (VFE_ID_MAGIC << 16) | (12u << 8) | (2u << 4) | 1u;
	case VFE_A_SYM_STATUS:
		for (c = 0; c < NCH; c++)
			v |= (H.sym_queued[c] & 3u) << (2u * c);
		return v;
	default: return 0;
	}
}

void hal_vfe_wr(uint32_t a, uint32_t v)
{
	uint32_t c;
	switch (a) {
	case VFE_A_CTRL:
		if (v & VFE_CTRL_SOFT_RESET) {
			uint32_t w[4] = {v, H.vseed_i, H.vseed_q, H.vthresh};
			H.vctrl = v & VFE_CTRL_NOISE_EN;
			H.rec_queued = 0;
			H.rec_n = 0;
			memset(H.sym_queued, 0, sizeof H.sym_queued);
			H.vsticky = 0;
			H.vufl = 0;
			sample_restart();
			ev_push(EV_SOFT_RESET, w, 4);
		} else {
			H.vctrl = v & (VFE_CTRL_RUN | VFE_CTRL_NOISE_EN);
			ev_push(EV_CTRL, &H.vctrl, 1);
		}
		break;
	case VFE_A_STATUS_CLR: H.vsticky &= ~v; break;
	case VFE_A_THRESH: H.vthresh = v; break;
	case VFE_A_SEED_I: H.vseed_i = v; break;
	case VFE_A_SEED_Q: H.vseed_q = v; break;
	case VFE_A_REC_PUSH:
		H.rec_w[H.rec_n++] = v;
		if (H.rec_n == VFE_REC_WORDS) {
			H.rec_n = 0;
			if (H.rec_queued >= VFE_REC_FIFO_DEPTH) {
				H.vsticky |= VFE_ST_REC_OVF;
			} else {
				H.rec_queued++;
				ev_push(EV_RECORD, H.rec_w, 11);
			}
		}
		break;
	case VFE_A_REC_ABORT: H.rec_n = 0; break;
	case VFE_A_SYM_PUSH:
		c = (v >> 24) & 0xFu;
		if (H.sym_queued[c] >= 2u) {
			H.vsticky |= VFE_ST_SYM_OVF;
		} else {
			H.sym_queued[c]++;
			ev_push(EV_SYM, &v, 1);
		}
		break;
	case VFE_A_SYM_FLUSH:
		for (c = 0; c < NCH; c++)
			if (v & (1u << c))
				H.sym_queued[c] = 0;
		ev_push(EV_SYM_FLUSH, &v, 1);
		break;
	case VFE_A_SYM_UFL: H.vufl &= ~v; break;
	default: break;
	}
}

void hal_capture_start(uint32_t n_samples)
{
	H.cap_req = n_samples;
	H.cap_state = 1;
}
uint32_t hal_capture_status(void)
{
	uint32_t st = H.cap_state == 1 ? HAL_CAP_BUSY : (H.cap_state == 2 ? HAL_CAP_DONE : 0u);
	return st | (H.cap_error ? HAL_CAP_ERROR : 0u);
}
uint64_t hal_capture_start_sample(void) { return H.cap_start; }
uint32_t hal_capture_buf_samples(void) { return 2u * H.cap_bytes; }
const uint8_t *hal_capture_buf(void) { return H.capbuf; }
void hal_capture_buf_sync(void) {}

/* No sample hub: the VFE model feeds the correlator model directly (hal.h).  The live build (no VFE)
 * has Python's generator play the scenario as the ADC stream: it restarts at the CLEAR (sample 0). */
void hal_stream(uint32_t op)
{
	if (!H.vfe_present) {
		if (op == HAL_STREAM_CLEAR)
			sample_restart();
		ev_push(EV_STREAM, &op, 1);
	}
}
uint32_t hal_stream_faults(void) { return H.stream_cnt[0] + H.stream_cnt[1] + H.stream_cnt[2]; }
uint32_t hal_stream_fault_counter(int which) { return which >= 0 && which < 3 ? H.stream_cnt[which] : 0u; }
const uint8_t *hal_scenario_base(void) { return H.scn; }
uint32_t hal_scenario_max(void) { return H.scn_len; }

uint32_t hal_clk_status(void) { return H.clk_status; }
uint32_t hal_clkout_freq(void) { return H.clkout_hz; }
uint32_t hal_spi_status(void) { return H.spi_status; }
uint32_t hal_spi_word(int i) { return (i >= 0 && i < 5) ? H.spi_words[i] : 0u; }
void hal_spi_resend(void) { H.spi_writes += 8u; }
uint32_t hal_spi_writes(void) { return H.spi_writes; }
EXPORT uint32_t host_spi_writes(void) { return H.spi_writes; }
/* The CLKOUT watchdog's CHIPEN cycle (gateware/rtl/max2769b_wdog.v): the cycle's eight frames and the confirming
 * eight.  The model does NOT reset the CPU as the carrier does (CLKOUT stops for ~14 ms there): the firmware runs on
 * and must drop what it tracked by itself -- the harder of the two ways back. */
int hal_spi_cycle(void)
{
	if (H.spi_no_wdog)
		return -1;
	H.spi_cycles++;
	H.spi_writes += 16u;
	return 0;
}
uint32_t hal_spi_cycles(void) { return H.spi_no_wdog ? 0u : H.spi_cycles; }
uint32_t hal_spi_wdog(void) { return 0u; }
uint32_t hal_spi_wdog_last(void) { return 0u; }
EXPORT uint32_t host_spi_cycles(void) { return H.spi_cycles; }
EXPORT void host_set_spi_wdog(int present) { H.spi_no_wdog = present ? 0u : 1u; }

/* ================================================================================================
 * PPS core model (PPSGen, interface v1.1; hal.h)
 * ============================================================================================== */
#define M48 0xFFFFFFFFFFFFull
#define PPSQ 8192
#define PPS_EV_OUT (1u << 0)      /* OUTPUT_EN was on: the pin made this edge */
#define PPS_EV_INVERT (1u << 1)
#define PPS_EV_PERIOD (1u << 2)   /* the target came from the core's own re-arm (last + period) */
#define PPS_EV_FW_VALID (1u << 3) /* the firmware's clock filter was valid (timing_valid) */
#define PPS_EV_SPURIOUS (1u << 4) /* not a target: OUTPUT_EN switched on while the pulse was high */

typedef struct {
	uint64_t sample; /* hub count at the edge (= the stream's sample index while no sample was lost before the hub) */
	uint32_t flags;
	uint32_t fw_unc_ns;
} pps_edge_t;

static struct {
	int present, running;
	uint64_t count;     /* hub count, 64-bit here (the core compares modulo 2^48) */
	uint64_t hub_extra; /* samples the hub counted that g did not (post-hub drops) */
	uint64_t target;    /* latched, 48-bit */
	uint32_t width, period, ctrl;
	int armed, late, high, by_period;
	uint32_t fired;     /* 24 bits */
	uint64_t last;      /* 48-bit */
	uint64_t pulse_end;
	uint32_t arm_delay; /* fault: an arm takes effect this many samples after its write */
	int arm_pend;
	uint64_t arm_at, arm_target;
	uint32_t arm_w, arm_p;
	uint32_t n_arms, n_late, n_spurious, n_edges;
	pps_edge_t edge[PPSQ];
} P = {.running = 1};

static void pps_log(uint64_t at, uint32_t flags)
{
	pps_edge_t *e = &P.edge[P.n_edges % PPSQ];
	e->sample = at;
	e->flags = flags | (P.ctrl & HAL_PPS_INVERT ? PPS_EV_INVERT : 0u) | (timing_valid() ? PPS_EV_FW_VALID : 0u);
	e->fw_unc_ns = tm.unc_ns;
	P.n_edges++;
}

static void pps_latch(uint64_t target, uint32_t width, uint32_t period)
{
	uint64_t d;
	P.target = target & M48;
	P.width = width;
	P.period = period;
	P.late = 0;
	P.by_period = 0;
	d = (P.target - (P.count & M48)) & M48;
	P.armed = d >= 1u && d < (1ull << 47);
	if (!P.armed) {
		P.late = 1; /* not in the future on arrival: no pulse, ARMED clear, LATE until the next arm */
		P.n_late++;
	}
}

/* Advance the hub count to `to`, producing every edge (and a delayed arm) on its sample. */
static void pps_run(uint64_t to)
{
	while (P.count < to) {
		uint64_t step = to - P.count, d;
		if (P.armed) {
			d = (P.target - (P.count & M48)) & M48; /* the count reaches the target in d samples */
			if (d < step)
				step = d;
		}
		if (P.arm_pend && P.arm_at - P.count < step)
			step = P.arm_at - P.count;
		P.count += step;
		if (P.high && P.count >= P.pulse_end)
			P.high = 0;
		if (P.arm_pend && P.count >= P.arm_at) {
			P.arm_pend = 0;
			pps_latch(P.arm_target, P.arm_w, P.arm_p);
		}
		if (P.armed && (P.count & M48) == P.target) {
			pps_log(P.count, (P.ctrl & HAL_PPS_OUTPUT_EN ? PPS_EV_OUT : 0u) | (P.by_period ? PPS_EV_PERIOD : 0u));
			P.last = P.count & M48;
			P.fired = (P.fired + 1u) & 0xFFFFFFu;
			P.high = 1;
			P.pulse_end = P.count + P.width;
			if (P.period) {
				P.target = (P.count + P.period) & M48; /* the core re-arms itself at last + period */
				P.by_period = 1;
			} else {
				P.armed = 0;
			}
		}
	}
	if (P.high && P.count >= P.pulse_end)
		P.high = 0;
}

/* bring the model to the counter the firmware sees now */
static void pps_sync(void)
{
	if (P.running)
		pps_run(H.sample + H.sub + P.hub_extra);
}

static void pps_restart(void)
{
	P.count = 0; /* the hub count is cleared with the hub; an armed target stays armed */
	P.hub_extra = 0;
	P.high = 0;
	P.arm_pend = 0;
}

EXPORT void host_pps_present(int on) { P.present = on; }
EXPORT void host_pps_running(int on) { P.running = on; }
/* the stream reached sample s (Python, after each generated block) */
EXPORT void host_pps_advance(uint64_t s)
{
	if (P.present && P.running)
		pps_run(s + P.hub_extra);
}
/* n samples counted by the hub never reached the correlator (CDC / sample drop): g falls behind for good */
EXPORT void host_pps_hub_skip(uint32_t n) { P.hub_extra += n; }
EXPORT void host_pps_arm_delay(uint32_t samples) { P.arm_delay = samples; }
EXPORT uint32_t host_pps_n_edges(void) { return P.n_edges; }
EXPORT int host_pps_edge(uint32_t i, uint64_t *sample, uint32_t *flags, uint32_t *unc)
{
	if (i >= P.n_edges || P.n_edges - i > PPSQ)
		return 0;
	*sample = P.edge[i % PPSQ].sample;
	*flags = P.edge[i % PPSQ].flags;
	*unc = P.edge[i % PPSQ].fw_unc_ns;
	return 1;
}
/* ctrl, armed, late, fired, last lo, last hi, target lo, target hi, width, period, arms, lates, spurious,
 * count lo, count hi, high */
EXPORT void host_pps_get(uint32_t *o)
{
	o[0] = P.ctrl;
	o[1] = (uint32_t)P.armed;
	o[2] = (uint32_t)P.late;
	o[3] = P.fired;
	o[4] = (uint32_t)P.last;
	o[5] = (uint32_t)(P.last >> 32);
	o[6] = (uint32_t)P.target;
	o[7] = (uint32_t)(P.target >> 32);
	o[8] = P.width;
	o[9] = P.period;
	o[10] = P.n_arms;
	o[11] = P.n_late;
	o[12] = P.n_spurious;
	o[13] = (uint32_t)P.count;
	o[14] = (uint32_t)(P.count >> 32);
	o[15] = (uint32_t)P.high;
}
/* the firmware's clock filter for the tests: x0, x1, p00, p01, p11, ref_n, ref_s, ref_day, state, n_acc,
 * fault, unc_ns, out_on, core_target, period, rej_run, edges, lates, rejects, cfg */
EXPORT void host_timing_get(double *o)
{
	o[0] = tm.x0;
	o[1] = tm.x1;
	o[2] = tm.p00;
	o[3] = tm.p01;
	o[4] = tm.p11;
	o[5] = (double)tm.ref_n;
	o[6] = tm.ref_s;
	o[7] = tm.ref_day;
	o[8] = tm.state;
	o[9] = tm.n_acc;
	o[10] = tm.fault;
	o[11] = tm.unc_ns;
	o[12] = tm.out_on;
	o[13] = (double)tm.core_target;
	o[14] = tm.period;
	o[15] = tm.rej_run;
	o[16] = tm_cfg.edges;
	o[17] = tm_cfg.lates;
	o[18] = tm_cfg.rejects;
	o[19] = tm_cfg.cfg;
}
/* A common-mode time error: every anchored channel's transmit times off by s seconds (the solutions keep
 * their position and take the error into the receiver clock -- what a bad solution looks like to the
 * clock filter).  Returns the channels shifted. */
EXPORT uint32_t host_time_shift(double s)
{
	uint32_t c, n = 0;
	if (!rx.t)
		return 0;
	for (c = 0; c < rx.n_hw; c++)
		if (rx.t->ch[c].anchored) {
			rx.t->ch[c].anchor_t += s;
			n++;
		}
	return n;
}

int hal_pps_present(void) { return P.present; }
void hal_pps_arm(uint64_t target, uint32_t width, uint32_t period)
{
	if (!P.present)
		return;
	pps_sync();
	P.n_arms++;
	if (P.arm_delay) { /* fault: the core latches the write later (a slow bus); a second write replaces it */
		P.arm_pend = 1;
		P.arm_at = P.count + P.arm_delay;
		P.arm_target = target;
		P.arm_w = width;
		P.arm_p = period;
		return;
	}
	pps_latch(target, width, period);
}
void hal_pps_ctrl(uint32_t ctrl)
{
	if (!P.present)
		return;
	pps_sync();
	ctrl &= HAL_PPS_OUTPUT_EN | HAL_PPS_INVERT;
	if (P.high && (ctrl & HAL_PPS_OUTPUT_EN) && !(P.ctrl & HAL_PPS_OUTPUT_EN)) {
		P.n_spurious++; /* the pin rises mid-pulse: an edge at no target */
		pps_log(P.count, PPS_EV_OUT | PPS_EV_SPURIOUS);
	}
	P.ctrl = ctrl;
}
void hal_pps_status(uint32_t *status, uint64_t *last48)
{
	if (!P.present) {
		*status = 0;
		*last48 = 0;
		return;
	}
	pps_sync();
	/* an arm still on its way to the core reads ARMED 1, LATE 0 (pps_gen.v: until a snapshot reflects it) */
	*status = (P.armed || P.arm_pend ? HAL_PPS_ARMED : 0u) | (P.late && !P.arm_pend ? HAL_PPS_LATE : 0u) |
	          (P.running ? HAL_PPS_RUNNING : 0u) | P.fired << HAL_PPS_FIRED_SHIFT;
	*last48 = P.last;
}

/* ================================================================================================
 * the SPI configuration flash behind the SoC's LiteSPI master (update.c): a W25Q16RV model
 *   9F JEDEC ID, 05 status 1 (WIP bit 0, WEL bit 1), 06 write enable, 04 write disable, 02 page program (AND into
 *   the array, the address wrapping inside its 256-byte page as the part does, WEL first), D8 64 KiB block erase (WEL
 *   first), 03 read; while busy only 05 is answered (everything else is ignored and reads 0xFF, as the part).
 *   Busy lasts host_flash_timing's number of status reads after a program / an erase (stuck_busy: an erase
 *   that never ends).  Every other command is
 *   counted in host_flash_stats(.., 3) -- the tests require none.  Fault injection: a stuck-at-0 byte, a part that
 *   stays busy, no part at all (JEDEC reads 0xFF).
 * ============================================================================================== */
#define FLASH_MAX (2u << 20)
static struct {
	int present;
	uint32_t size, jedec;
	uint8_t mem[FLASH_MAX];
	uint32_t wel, busy, pp_polls, be_polls, stuck_busy, wel_dead;
	int64_t stuck_addr;
	uint32_t cmds, programs, erases, foreign, last_foreign;
} F;

EXPORT void host_flash_setup(int present, uint32_t size, uint32_t jedec)
{
	memset(&F, 0, sizeof F);
	F.present = present;
	F.size = size > FLASH_MAX ? FLASH_MAX : size;
	F.jedec = jedec;
	memset(F.mem, 0xFF, sizeof F.mem);
	F.pp_polls = 1u;
	F.be_polls = 20u;
	F.stuck_addr = -1;
}
EXPORT void host_flash_timing(uint32_t pp_polls, uint32_t be_polls, uint32_t stuck_busy)
{
	F.pp_polls = pp_polls;
	F.be_polls = be_polls;
	F.stuck_busy = stuck_busy;
}
EXPORT void host_flash_stuck(int64_t addr) { F.stuck_addr = addr; }
EXPORT void host_flash_wel_dead(uint32_t on) { F.wel_dead = on; } /* WREN ignored: a protected part */
EXPORT void host_flash_load(uint32_t off, const uint8_t *d, uint32_t n)
{
	if (off < F.size && n <= F.size - off)
		memcpy(F.mem + off, d, n);
}
EXPORT void host_flash_get(uint32_t off, uint8_t *d, uint32_t n)
{
	if (off < F.size && n <= F.size - off)
		memcpy(d, F.mem + off, n);
}
/* 0 commands, 1 page programs, 2 block erases, 3 commands outside the set update.h allows, 4 the last of those */
EXPORT uint32_t host_flash_stats(uint32_t which)
{
	switch (which) {
	case 0: return F.cmds;
	case 1: return F.programs;
	case 2: return F.erases;
	case 3: return F.foreign;
	case 4: return F.last_foreign;
	default: return 0;
	}
}

int hal_flash_present(void) { return F.present; }

void hal_flash_cmd(const uint8_t *out, uint32_t n_out, uint8_t *in, uint32_t n_in)
{
	uint32_t i, a = 0;
	uint8_t op;
	for (i = 0; i < n_in; i++)
		in[i] = 0xFFu;
	if (!F.present || n_out == 0u)
		return;
	F.cmds++;
	op = out[0];
	if (n_out >= 4u)
		a = (uint32_t)out[1] << 16 | (uint32_t)out[2] << 8 | out[3];
	if (op == 0x05u) {
		uint8_t sr = (uint8_t)((F.busy ? 1u : 0u) | (F.wel ? 2u : 0u));
		for (i = 0; i < n_in; i++)
			in[i] = sr;
		if (F.busy && F.busy != 0xFFFFFFFFu)
			F.busy--;
		return;
	}
	if (F.busy)
		return; /* ignored while busy */
	switch (op) {
	case 0x9Fu:
		for (i = 0; i < n_in && i < 3u; i++)
			in[i] = (uint8_t)(F.jedec >> (16 - 8 * i));
		break;
	case 0x06u: F.wel = F.wel_dead ? 0u : 1u; break;
	case 0x04u: F.wel = 0; break;
	case 0x03u:
		for (i = 0; i < n_in; i++)
			in[i] = F.mem[(a + i) % F.size];
		break;
	case 0x02u:
		if (!F.wel || n_out < 5u)
			break;
		F.wel = 0;
		F.programs++;
		for (i = 4; i < n_out; i++) {
			uint32_t x = (a & ~0xFFu) | ((a + i - 4u) & 0xFFu);
			if ((int64_t)x == F.stuck_addr)
				continue; /* a byte that never programs */
			if (x < F.size)
				F.mem[x] &= out[i];
		}
		F.busy = F.pp_polls;
		break;
	case 0xD8u:
		if (!F.wel || n_out < 4u)
			break;
		F.wel = 0;
		F.erases++;
		a &= ~0xFFFFu;
		if (a < F.size)
			memset(F.mem + a, 0xFF, 0x10000u);
		F.busy = F.stuck_busy ? 0xFFFFFFFFu : F.be_polls; /* stuck: an erase that never ends */
		break;
	default:
		F.foreign++;
		F.last_foreign = op;
		break;
	}
}
