/* hal_litex.c -- hal.h on the GLONASS LiteX SoC (gateware/litex/soc.py, VexRiscv, SDRAM or XIP build).
 *
 * What it uses of the SoC (gateware/litex/glonass_map.md) comes from the build's generated csr.h / mem.h /
 * soc.h; the fallbacks only keep the file building against a SoC without that block:
 *   CORR_BASE        mem.h region 'corr' 0x82000000 (corr_wb.v around corr_top.v, word addressed).
 *   VFE_BASE         mem.h region 'vfe' 0x82001000 (vfe_wb.v around sim_frontend.v), harness only.
 *   CORR_INTERRUPT   soc.h, line 2 (level, DUMP_PENDING & IRQ_MASK): used only with
 *                    GNSS_CORR_COALESCE=0; the default services the correlator from the 1 kHz tick.
 *   samplehub_*      the one stream + counter (hal_stream: source VFE / live ADC, clear, run).
 *   capture_start_sample_lo/hi  hub index of the first stored sample (hi bit 31 = valid).
 *                    Fallback: SAMPLE_LO read just before the start pulse.
 *   GLONASS_CAPTURE_SRC_STREAM  capture_control source 3 = the hub stream.
 *   pps_*            the PPS output (PPSGen, interface v1.1): hal_litex_pps.h; without CSR_PPS_BASE stubs.
 * Every function on the interrupt path is placed in block RAM by linker.ld / linker_sdram.ld (.ramtext).
 *
 * soc.py also writes the board's facts (glonass/boards.py) into soc.h: GLONASS_SCENARIO_FLASH_OFFSET / _MAX
 * (used below), GLONASS_BOARD_ID_TAG (proto.h), GLONASS_LED_SINGLE (led_status.h).  The SDRAM SoC captures
 * into the SDRAM (GLONASS_CAPTURE_RAM_SDRAM, below); with --host-link mcu_spi its "uart" is the STM32 link,
 * which has the LiteX UART's CSRs and no baud PHY (UART_SWITCH is then 0 by itself).
 */
#include <generated/csr.h>
#include <generated/mem.h>
#include <generated/soc.h>
#include <irq.h>
#include <system.h>

#include "gnss.h"
#include "gnss_cfg.h"
#include "hal.h"
#include "proto.h"
#include "uart.h"

#ifndef GLONASS_CAPTURE_SRC_STREAM
#define GLONASS_CAPTURE_SRC_STREAM 3 /* capture_control source 3 = the sample hub's stream (glonass_map.md 3) */
#endif
#ifndef GLONASS_CAPTURE_BUF_SIZE
#define GLONASS_CAPTURE_BUF_SIZE 0x8000
#endif
/* The capture buffer: block RAM in the XIP SoCs (mem.h CAPTURE_BUF_BASE, GLONASS_CAPTURE_BUF_SIZE 32 KiB); the
 * SDRAM capture area in the SDRAM SoC (GLONASS_CAPTURE_BASE, written by LiteDRAM DMA past the L2
 * cache, 28 MiB).  One acquisition snapshot stays 32 KiB = 65,536 samples (3.4 ms): acqmgr.c is sized for it. */
#if !defined(CAPTURE_BUF_BASE) && defined(GLONASS_CAPTURE_RAM_SDRAM)
#define CAPTURE_BUF_BASE GLONASS_CAPTURE_BASE
#endif
#define CAPTURE_SNAPSHOT_BYTES (GLONASS_CAPTURE_BUF_SIZE < 0x8000 ? GLONASS_CAPTURE_BUF_SIZE : 0x8000)

#define UART_EV_RX_BIT 0x2
#define TICK_RELOAD (CONFIG_CLOCK_FREQUENCY / 1000u - 1u)

/* hal.h counts hal_ticks() at a fixed HAL_TICK_HZ: the SoC runs sys at 48 MHz, made from CLKOUT_19M2
 * (gateware/litex/cores/crg.py CarrierCRG) */
#if CONFIG_CLOCK_FREQUENCY != HAL_TICK_HZ
#error "the SoC's sys clock (CONFIG_CLOCK_FREQUENCY) is not hal.h's HAL_TICK_HZ"
#endif

/* ---- UART baud ------------------------------------------------------------------------------------
 * The SoC resets at GLONASS_UART_BAUD (soc.py --uart-baud, 115200 on the carrier): the BIOS talks at it.  The
 * receiver talks at GNSS_UART_BAUD (gnss_cfg.h, 115200: the rate GNSS viewers open).  When the two differ,
 * hal_init() rewrites the PHY's runtime tuning word (uart_with_dynamic_baudrate) right after the BIOS; every
 * reset (power-up, REBOOT, the BIOS 'reboot') brings the reset baud back; hal_park keeps GNSS_UART_BAUD.  A
 * SoC without the CSR keeps the reset baud. */
#if defined(CSR_UART_PHY_TUNING_WORD_ADDR) && defined(GLONASS_UART_BAUD)
#define UART_SWITCH (GNSS_UART_BAUD != GLONASS_UART_BAUD)
#else
#define UART_SWITCH 0
#endif
#if UART_SWITCH && defined(GLONASS_UART_BAUD_MIN) && defined(GLONASS_UART_BAUD_MAX) && \
    (GNSS_UART_BAUD < GLONASS_UART_BAUD_MIN || GNSS_UART_BAUD > GLONASS_UART_BAUD_MAX)
#error "GNSS_UART_BAUD is outside this SoC's GLONASS_UART_BAUD_MIN..MAX"
#endif
/* phase increment per sys clock (memmap.uart_tuning_word): round(baud * 2^32 / f_sys) = 10,307,922 at 115200 */
#define UART_TUNING_WORD \
	((uint32_t)((((uint64_t)GNSS_UART_BAUD << 32) + CONFIG_CLOCK_FREQUENCY / 2u) / CONFIG_CLOCK_FREQUENCY))
/* polls of a UART status CSR (>= 2 cycles each) that cover 64 characters leaving the TX FIFO at the receiver
 * baud with room to spare: the bound of the FIFO waits.  A loop count, not hal_ticks(): hal_park runs them
 * with interrupts off, where hal_ticks() cannot count whole milliseconds (the tick interrupt does that). */
#define UART_FIFO_POLLS (64u * 11u * (CONFIG_CLOCK_FREQUENCY / GNSS_UART_BAUD) / 2u + 100000u)
/* one character (11 bit times incl. margin) at the receiver baud, in hal_ticks(): txempty only says the FIFO
 * is empty, the shift register still sends its last character (96 us at 115200) */
#define UART_CHAR_TICKS (HAL_TICK_HZ / (GNSS_UART_BAUD / 11u) + 1u)

static uint32_t build_id;
static volatile uint32_t tick_ms; /* timer interrupts seen */
static uint32_t irq_sources;

static uint32_t crc32_str(const char *s)
{
	uint32_t c = 0xFFFFFFFFu;
	int k;
	while (*s) {
		c ^= (uint8_t)*s++;
		for (k = 0; k < 8; k++)
			c = (c & 1u) ? (c >> 1) ^ 0xEDB88320u : c >> 1;
	}
	return ~c;
}

#if UART_SWITCH
/* sys-clock cycles since the last call, from timer0's down-counter (one wrap per ms): valid while polled at
 * least once per millisecond, with interrupts off (hal_ticks() needs the tick interrupt) */
static uint32_t timer0_delta(uint32_t *v0)
{
	uint32_t v, d;
	timer0_update_value_write(1);
	v = timer0_value_read();
	d = v <= *v0 ? *v0 - v : *v0 + (TICK_RELOAD + 1u) - v;
	*v0 = v;
	return d;
}

/* Right after the BIOS (main_litex.c has checked the SoC identity; interrupts off, timer0 just started):
 * move the UART from the BIOS's GLONASS_UART_BAUD to GNSS_UART_BAUD.  The BIOS's last line ('Liftoff!')
 * may still be in the 64-byte TX FIFO (its uart_sync only waits for room): wait until the FIFO has been
 * empty for 100 us (the last character leaves the shift register: 10 us at 1 Mbaud), at most the time 64
 * characters take at the BIOS baud + 1 ms, then write the tuning word.  ~2 ms after the BIOS's jump,
 * ~1.2 s before the first NMEA sentence; a host at GNSS_UART_BAUD sees the BIOS text as a short burst of
 * junk before it. */
#define UART_BIOS_DRAIN_CYCLES (64u * 10u * (CONFIG_CLOCK_FREQUENCY / GLONASS_UART_BAUD) + CONFIG_CLOCK_FREQUENCY / 1000u)
#define UART_SETTLE_CYCLES (CONFIG_CLOCK_FREQUENCY / 10000u)
static void uart_switch_baud(void)
{
	uint32_t v0, el = 0, busy = 0;
	timer0_update_value_write(1);
	v0 = timer0_value_read();
	while (el < UART_BIOS_DRAIN_CYCLES + UART_SETTLE_CYCLES) {
		el += timer0_delta(&v0);
		if (!uart_txempty_read())
			busy = el;
		else if (el - busy >= UART_SETTLE_CYCLES)
			break;
	}
	uart_phy_tuning_word_write(UART_TUNING_WORD);
}
#endif

void hal_init(void)
{
#ifdef CONFIG_IDENTIFIER
	build_id = crc32_str(CONFIG_IDENTIFIER);
#endif
	/* No uart_ev_pending_write() here or in hal_irq_enable: writing the RX pending bit pops a byte from
	 * the RX FIFO (see isr()), and a host's first request may arrive right at boot. */
	uart_ev_enable_write(0);
	/* timer0: periodic 1 kHz tick (reload = f_sys / 1000 - 1); hal_ticks() = ms * f_sys/1000 + phase */
	timer0_en_write(0);
	timer0_reload_write(TICK_RELOAD);
	timer0_load_write(TICK_RELOAD);
	timer0_ev_pending_write(1);
	timer0_ev_enable_write(1);
	timer0_en_write(1);
#if UART_SWITCH
	uart_switch_baud(); /* the BIOS's baud -> GNSS_UART_BAUD (interrupts are still off) */
#endif
}

uint32_t hal_build_id(void) { return build_id; }

uint32_t hal_build_flags(void)
{
	uint32_t f = BF_PARK;
#if defined(GLONASS_XIP) && GLONASS_XIP
	f |= BF_XIP;
#endif
	return f;
}

GNSS_ISR_TEXT uint32_t hal_ticks(void)
{
	uint32_t ms, v, again;
	do {
		ms = tick_ms;
		timer0_update_value_write(1);
		v = timer0_value_read();
		again = tick_ms != ms;
	} while (again);
	/* a wrap whose interrupt has not run yet (called with interrupts masked) */
	if (timer0_ev_pending_read() && v > TICK_RELOAD / 2u)
		ms++;
	return ms * (TICK_RELOAD + 1u) + (TICK_RELOAD - v);
}

/* The status LED (led_status.c): called from the 1 kHz tick, so block RAM.  ledctl_control
 * (gateware/litex/cores/glonass.py LedOverride): bit 0 = firmware override, bit 1 = the LED (ball B5).  0
 * hands the LED back to the gateware's own default, the heartbeat. */
GNSS_ISR_TEXT void hal_leds(uint32_t v)
{
#ifdef CSR_LEDCTL_BASE
	ledctl_control_write(v);
#else
	(void)v;
#endif
}

/* The CSR read back (CSRStorage: the 4 bits the gateware drives the pads from). */
uint32_t hal_leds_read(void)
{
#ifdef CSR_LEDCTL_BASE
	return ledctl_control_read();
#else
	return 0;
#endif
}

/* Stack high-water mark: crt0.S fills _ebss.._fstack with STACK_PAINT before main; the lowest word no
 * longer holding it is the deepest the stack has reached since boot (interrupts included: they run
 * on the same stack).  Main loop, on request only (register STACK_PEAK): scans up from _ebss, a few
 * thousand sram loads at most.  A frame that never writes its lowest words hides them from this
 * measurement, so it is a lower bound of the true peak; host/gnss_map.py gives the static worst case. */
#define STACK_PAINT 0x5354434Bu /* crt0.S */
extern uint32_t _ebss[], _fstack[];
uint32_t hal_stack_peak(void)
{
	const volatile uint32_t *p = _ebss;
	while (p < _fstack && *p == STACK_PAINT)
		p++;
	return (uint32_t)((uintptr_t)_fstack - (uintptr_t)p);
}
uint32_t hal_stack_size(void) { return (uint32_t)((uintptr_t)_fstack - (uintptr_t)_ebss); }

/* The TX FIFO empty (a bounded poll: also used with interrupts off, see UART_FIFO_POLLS).  At 115200 the
 * 64-byte FIFO takes up to 5.6 ms. */
static void wait_uart_idle(void)
{
	uint32_t n;
	for (n = 0; n < UART_FIFO_POLLS && !uart_txempty_read(); n++)
		;
}

/* hal_ticks()-timed wait, interrupts ON (the tick counts the milliseconds) */
static void wait_ticks(uint32_t ticks)
{
	uint32_t t0 = hal_ticks();
	while ((uint32_t)(hal_ticks() - t0) < ticks)
		;
}

static void wait_max2769b_idle(void)
{
#ifdef CSR_MAX2769B_BASE
	uint32_t t0 = hal_ticks();
	while ((max2769b_status_read() & HAL_SPI_BUSY) && (uint32_t)(hal_ticks() - t0) < HAL_TICK_HZ / 200u)
		;
#endif
}

void hal_reboot(void)
{
	wait_uart_idle();
	wait_ticks(UART_CHAR_TICKS); /* the last character leaves the shift register */
	wait_max2769b_idle();
#if UART_SWITCH && GNSS_REBOOT_DELAY_MS
	/* the BIOS comes back at GLONASS_UART_BAUD: a host that sent REBOOT at GNSS_UART_BAUD closes and
	 * re-opens its port at the BIOS baud meanwhile, so it reads the BIOS from its first line.  The tick
	 * keeps running; the TX ring is empty. */
	wait_ticks(GNSS_REBOOT_DELAY_MS * (HAL_TICK_HZ / 1000u));
#endif
	hal_leds(0); /* the gateware's own default until the firmware runs again (its lamp test) */
	ctrl_reset_write(1);
	for (;;)
		;
}

/* PARK: no instruction or data fetch from the SPI flash until the FPGA is configured again
 * (the spin loop is in .ramtext, see linker.ld; everything it reads is in sram).
 *
 * The parked CPU still answers on the UART by polling it (IRQs are off): the PARK frame again gets
 * the PARKED acknowledgement, the ID request gets an ID reply (" parked" appended).  So a host whose
 * first PARKED line got lost on the link can simply PARK again and get its proof, instead of total
 * silence, which proves nothing about the flash. */
#define PARK_ID_MAX (5u + 48u + 2u)
static uint8_t park_ack[sizeof(HAL_PARK_ACK)];
static uint8_t park_idq[7], park_idr[PARK_ID_MAX];
static uint32_t park_idr_len;

static void __attribute__((section(".ramtext.park"), always_inline)) inline park_send(const uint8_t *d, uint32_t n)
{
	uint32_t i;
	for (i = 0; i < n; i++) {
		while (uart_txfull_read())
			;
		uart_rxtx_write(d[i]);
	}
}

static void __attribute__((noinline, section(".ramtext.park"))) park_spin(const uint8_t *pk)
{
	uint32_t pp = 0, ip = 0;
	for (;;) {
		uint8_t c;
		if (uart_rxempty_read())
			continue;
		c = (uint8_t)uart_rxtx_read();
		uart_ev_pending_write(UART_EV_RX_BIT); /* pops the byte (LiteX UART, see isr()) */
		pp = c == pk[pp] ? pp + 1u : (c == pk[0] ? 1u : 0u);
		ip = c == park_idq[ip] ? ip + 1u : (c == park_idq[0] ? 1u : 0u);
		if (pp == UART_PARK_FRAME_LEN) {
			park_send(park_ack, sizeof(park_ack) - 1u);
			pp = 0;
		}
		if (ip == sizeof(park_idq)) {
			park_send(park_idr, park_idr_len);
			ip = 0;
		}
	}
}

/* ID request / reply frames for the parked responder, built while flash code may still run. */
static void park_prepare(void)
{
	static const char id[] = GNSS_ID_STRING " parked";
	uint16_t crc;
	uint32_t i, n = sizeof(id) - 1u;
	for (i = 0; i < sizeof(park_ack); i++)
		park_ack[i] = (uint8_t)HAL_PARK_ACK[i];
	park_idq[0] = 0xA5;
	park_idq[1] = 0x5A;
	park_idq[2] = PT_ID_REQ;
	park_idq[3] = 0;
	park_idq[4] = 0;
	crc = proto_crc16(park_idq + 2, 3, 0xFFFFu);
	park_idq[5] = (uint8_t)crc;
	park_idq[6] = (uint8_t)(crc >> 8);
	if (n > PARK_ID_MAX - 7u)
		n = PARK_ID_MAX - 7u;
	park_idr[0] = 0xA5;
	park_idr[1] = 0x5A;
	park_idr[2] = PT_ID_REP;
	park_idr[3] = (uint8_t)n;
	park_idr[4] = 0;
	for (i = 0; i < n; i++)
		park_idr[5 + i] = (uint8_t)id[i];
	crc = proto_crc16(park_idr + 2, 3u + n, 0xFFFFu);
	park_idr[5 + n] = (uint8_t)crc;
	park_idr[6 + n] = (uint8_t)(crc >> 8);
	park_idr_len = 7u + n;
}

/* The PARK acknowledgement: a host may take the flash as idle only after it has read this line, never on
 * silence.  Written straight into the UART FIFO (behind whatever the TX ring had already handed it), then
 * the UART is let drain before the spin. */
void hal_park(void)
{
	static const char ack[] = HAL_PARK_ACK;
	const char *s;
	irq_setie(0);
	/* the tick stops here: hand the LED back to the gateware, whose own default means "the receiver
	 * firmware is not running" (the 1.43 Hz heartbeat; one CSR store, block RAM).  Otherwise the LED would
	 * freeze on or off, which can look like a status. */
	hal_leds(0);
	park_prepare();
	/* behind up to 64 queued bytes: 5.6 ms at 115200.  Bounded polls, not hal_ticks() (interrupts are off
	 * now: hal_ticks() jumps back by a millisecond every half period, so a wait timed with it ends early and
	 * writes into a full FIFO, a lost ack byte: at 115200 a byte takes 87 us to leave) */
	for (s = ack; *s; s++) {
		uint32_t n;
		for (n = 0; n < UART_FIFO_POLLS && uart_txfull_read(); n++)
			;
		uart_rxtx_write((uint8_t)*s);
	}
	wait_uart_idle();
	wait_max2769b_idle();
	irq_setmask(0);
	park_spin(uart_park_frame());
}

/* ---- interrupts ---------------------------------------------------------------------------------- */
static uint32_t cpu_mask(uint32_t sources)
{
	uint32_t m = 0;
	if (sources & HAL_IRQ_TICK)
		m |= 1u << TIMER0_INTERRUPT;
	if (sources & HAL_IRQ_UART)
		m |= 1u << UART_INTERRUPT;
#ifdef CORR_INTERRUPT
	if (sources & HAL_IRQ_CORR)
		m |= 1u << CORR_INTERRUPT;
#endif
	return m;
}

void hal_irq_enable(uint32_t sources)
{
	irq_sources = sources;
	if (sources & HAL_IRQ_UART)
		uart_ev_enable_write(UART_EV_RX_BIT); /* level event: pending while the FIFO holds a byte */
	irq_setmask(cpu_mask(sources));
	irq_setie(1);
}

uint32_t hal_irq_save(void)
{
	uint32_t ie = irq_getie();
	irq_setie(0);
	return ie;
}

void hal_irq_restore(uint32_t state) { irq_setie(state); }

void hal_cost_hint(uint32_t us) { (void)us; }

/* The trap handler (crt0.S trap_entry -> isr).  Correlator first (the tracking loops have the
 * tightest deadline: the next record 1 ms later), then the UART RX FIFO (64 bytes = 5.6 ms at
 * 115200, soc.py uart_fifo_depth), then the tick.  Exceptions are not expected; they return. */
void isr(void);
GNSS_ISR_TEXT void isr(void)
{
	uint32_t p = irq_pending() & irq_getmask();
#ifdef CORR_INTERRUPT
	if (p & (1u << CORR_INTERRUPT))
		gnss_isr_corr();
#endif
	/* No uart_ev_pending_write() here: the LiteX UART's RX event is level-triggered (EventSourceLevel,
	 * pending = RX FIFO non-empty) and writing its pending bit is the FIFO's POP strobe
	 * (rx_fifo.source.ready = ev.rx.clear) -- hal_uart_getc pops each byte it read that way.  An extra
	 * write after the drain loop discarded, unread, any byte that arrived in between: host frames lost
	 * bytes whenever they trickled in during the ISR (register reads timed out, writes were ignored). */
	if (p & (1u << UART_INTERRUPT))
		gnss_isr_uart();
	if (p & (1u << TIMER0_INTERRUPT)) {
		timer0_ev_pending_write(1);
		tick_ms++;
#if !defined(CORR_INTERRUPT) && !GNSS_CORR_COALESCE
		if (irq_sources & HAL_IRQ_CORR)
			gnss_isr_corr(); /* no IRQ line: poll the correlator every millisecond */
#endif
		gnss_isr_tick();
	}
}

/* ---- UART ---------------------------------------------------------------------------------------- */
GNSS_ISR_TEXT int hal_uart_getc(void)
{
	int c;
	if (uart_rxempty_read())
		return -1;
	c = (int)(uart_rxtx_read() & 0xFF);
	uart_ev_pending_write(UART_EV_RX_BIT);
	return c;
}
GNSS_ISR_TEXT int hal_uart_tx_ready(void) { return !uart_txfull_read(); }
GNSS_ISR_TEXT void hal_uart_putc(uint8_t c) { uart_rxtx_write(c); }

/* ---- the engine channel (gateware/litex/cores/mculink.py engine=True: eng_rxtx, eng_rxpop, eng_status) ------ */
#if defined(CSR_UART_ENG_RXTX_ADDR)
int hal_eng_present(void) { return 1; }
int hal_eng_putc(uint8_t c)
{
	if (uart_eng_status_read() & 1u) /* txfull */
		return 0;
	uart_eng_rxtx_write(c);
	return 1;
}
int hal_eng_getc(void)
{
	int c;
	if (uart_eng_status_read() & 2u) /* rxempty */
		return -1;
	c = (int)(uart_eng_rxtx_read() & 0xFF);
	uart_eng_rxpop_write(1);
	return c;
}
#else
int hal_eng_present(void) { return 0; }
int hal_eng_putc(uint8_t c) { (void)c; return 0; }
int hal_eng_getc(void) { return -1; }
#endif
/* The live baud (register UART_BAUD 0x1B): read back from the PHY's tuning word, baud = tw * f_sys / 2^32
 * rounded -- 115200 after hal_init (GNSS_UART_BAUD), the SoC's reset baud before it. */
uint32_t hal_uart_baud(void)
{
#if defined(CSR_UART_PHY_TUNING_WORD_ADDR)
	return (uint32_t)(((uint64_t)uart_phy_tuning_word_read() * CONFIG_CLOCK_FREQUENCY + (1ull << 31)) >> 32);
#elif defined(GLONASS_UART_BAUD)
	return GLONASS_UART_BAUD;
#else
	return 115200u;
#endif
}

/* ---- correlator / VFE (Wishbone, word addressed): inline accessors in hal_litex_regs.h ---------- */

#if GNSS_HARNESS && !defined(GNSS_VFE_BASE_PLACEHOLDER)
int hal_vfe_present(void) { return 1; }
#elif GNSS_HARNESS
int hal_vfe_present(void) { return 1; } /* placeholder base: the ID check in vfe_probe decides */
#else
int hal_vfe_present(void) { return 0; }
#endif

/* ---- sample hub ---------------------------------------------------------------------------------- */
#ifdef CSR_SAMPLEHUB_BASE
#if GNSS_HARNESS
#define HUB_SRC 1u /* virtual front end */
#else
#define HUB_SRC 0u /* live ADC */
#endif
#define HUB_RUN 1u
#define HUB_CLEAR 8u
void hal_stream(uint32_t op)
{
	uint32_t v = HUB_SRC << 1;
	if (op == HAL_STREAM_CLEAR) {
		uint32_t t0;
		samplehub_control_write(v);             /* run = 0 first: clear is given with the stream stopped */
		samplehub_control_write(v | HUB_CLEAR); /* pulse: count = 0, correlator reset, FIFO flush */
		samplehub_control_write(v);
		t0 = hal_ticks();                       /* >= 1 us for the reset to cross into clk96 */
		while ((uint32_t)(hal_ticks() - t0) < HAL_TICK_HZ / 250000u)
			;
	} else {
		samplehub_control_write(v | (op == HAL_STREAM_RUN ? HUB_RUN : 0u));
	}
}
uint32_t hal_stream_faults(void)
{
	return corr_timeouts_read() + corr_cdc_drops_read() + samplehub_live_drops_read();
}
uint32_t hal_stream_fault_counter(int which)
{
	return which == 0 ? corr_timeouts_read() : which == 1 ? corr_cdc_drops_read() : which == 2 ? samplehub_live_drops_read() : 0u;
}
#else
void hal_stream(uint32_t op) { (void)op; } /* a SoC without the sample hub: no correlator either */
uint32_t hal_stream_faults(void) { return 0; }
uint32_t hal_stream_fault_counter(int which) { (void)which; return 0; }
#endif

/* ---- PPS output (PPSGen, interface v1.1, hal.h): hal_litex_pps.h (tests/test_fw_pps.py compiles it on the
 * host against a mock csr.h) ---- */
#include "hal_litex_pps.h"

/* ---- capture ------------------------------------------------------------------------------------- */
static uint64_t cap_start_fallback;

void hal_capture_start(uint32_t n_samples)
{
	uint32_t src = GLONASS_CAPTURE_SRC_STREAM;
	capture_control_write(2u | (src << 2)); /* stop pulse: abort a running capture */
	capture_control_write(src << 2);
	capture_length_write(n_samples);
	capture_base_write(CAPTURE_BUF_BASE);
	{
		uint32_t lo = hal_corr_rd(0x004); /* SAMPLE_LO latches SAMPLE_HI */
		cap_start_fallback = ((uint64_t)(hal_corr_rd(0x005) & 0xFFFFu) << 32) | lo;
	}
	capture_control_write(1u | (src << 2));
}

uint32_t hal_capture_status(void) { return capture_status_read(); }

uint64_t hal_capture_start_sample(void)
{
#ifdef CSR_CAPTURE_START_SAMPLE_LO_ADDR
	/* hub builds: the hub index latched at the first stored sample (hi bit 31 = valid) */
	uint32_t lo = capture_start_sample_lo_read(), hi = capture_start_sample_hi_read();
	if (!(hi & 0x80000000u))
		return cap_start_fallback;
	return ((uint64_t)(hi & 0xFFFFu) << 32) | lo;
#else
	return cap_start_fallback;
#endif
}

uint32_t hal_capture_buf_samples(void) { return 2u * CAPTURE_SNAPSHOT_BYTES; }
const uint8_t *hal_capture_buf(void) { return (const uint8_t *)CAPTURE_BUF_BASE; }
void hal_capture_buf_sync(void)
{
	flush_cpu_dcache();
#ifdef CONFIG_L2_SIZE
	flush_l2_cache(); /* SDRAM SoC: the DMA wrote past the L2 cache, which may hold the previous snapshot */
#endif
}

/* ---- flash scenario region: the board's (soc.h, from glonass/boards.py), else gnss_cfg.h's --------- */
#ifdef GLONASS_SCENARIO_FLASH_OFFSET
#define SCENARIO_FLASH_OFFSET GLONASS_SCENARIO_FLASH_OFFSET
#define SCENARIO_FLASH_MAX GLONASS_SCENARIO_FLASH_MAX
#else
#define SCENARIO_FLASH_OFFSET GNSS_SCENARIO_FLASH_OFFSET
#define SCENARIO_FLASH_MAX GNSS_SCENARIO_MAX_BYTES
#endif
const uint8_t *hal_scenario_base(void) { return (const uint8_t *)(SPIFLASH_BASE + SCENARIO_FLASH_OFFSET); }
uint32_t hal_scenario_max(void) { return SCENARIO_FLASH_MAX; }

/* ---- the flash master (update.c) ------------------------------------------------------------------
 * LiteSPI's CSR master (litespi/core/master.py), one byte per transfer as liblitespi does: phyconfig = 8 bits,
 * width 1, DQ0 driven; rxtx write = send, rxtx read = the byte that came back; status bit 0 TX ready, bit 1 RX
 * ready.  Its clk_divisor stays 0, the reset value: the PHY's divisor then, the one the boot reads run at (FW-9).
 * Never on an XIP SoC: the CPU's own instruction fetches would wait behind (or break) a held chip select. */
#if defined(CSR_SPIFLASH_MASTER_CS_ADDR) && defined(GLONASS_FLASH_MASTER) && !(defined(GLONASS_XIP) && GLONASS_XIP)
#define HAL_FLASH_MASTER 1
#else
#define HAL_FLASH_MASTER 0
#endif

/* A byte takes ~1 us; a wait past FLASH_WAIT_SPINS status reads (~2 ms) means the master never answered: the
 * service is switched off for good (hal_flash_present 0, update.c then answers NO_FLASH) -- the receiver must never
 * hang on it, least of all at boot (update_init reads the JEDEC ID). */
#define FLASH_WAIT_SPINS 20000u
static int flash_dead;

int hal_flash_present(void) { return HAL_FLASH_MASTER && !flash_dead; }

#if HAL_FLASH_MASTER
static int flash_wait(uint32_t bit)
{
	uint32_t n = 0;
	while (!(spiflash_master_status_read() & (1u << bit)))
		if (++n > FLASH_WAIT_SPINS) {
			flash_dead = 1;
			return 0;
		}
	return 1;
}

static uint8_t flash_xfer_byte(uint8_t b)
{
	if (flash_dead || !flash_wait(CSR_SPIFLASH_MASTER_STATUS_TX_READY_OFFSET))
		return 0xFFu;
	spiflash_master_rxtx_write(b);
	if (!flash_wait(CSR_SPIFLASH_MASTER_STATUS_RX_READY_OFFSET))
		return 0xFFu;
	return (uint8_t)spiflash_master_rxtx_read();
}
#endif

void hal_flash_cmd(const uint8_t *out, uint32_t n_out, uint8_t *in, uint32_t n_in)
{
	uint32_t i;
#if HAL_FLASH_MASTER
	for (i = 0; i < 4u && (spiflash_master_status_read() & (1u << CSR_SPIFLASH_MASTER_STATUS_RX_READY_OFFSET)); i++)
		(void)spiflash_master_rxtx_read(); /* nothing stale in the RX FIFO (depth 1) */
	spiflash_master_phyconfig_write(8u << CSR_SPIFLASH_MASTER_PHYCONFIG_LEN_OFFSET |
	                                1u << CSR_SPIFLASH_MASTER_PHYCONFIG_WIDTH_OFFSET |
	                                1u << CSR_SPIFLASH_MASTER_PHYCONFIG_MASK_OFFSET);
	spiflash_master_cs_write(1);
	for (i = 0; i < n_out; i++)
		(void)flash_xfer_byte(out[i]);
	for (i = 0; i < n_in; i++)
		in[i] = flash_xfer_byte(0);
	spiflash_master_cs_write(0);
#else
	(void)out;
	(void)n_out;
	for (i = 0; i < n_in; i++)
		in[i] = 0xFFu;
#endif
}

/* ---- RF front end / clocks ------------------------------------------------------------------------ */
uint32_t hal_clk_status(void) { return clkmon_status_read(); }
uint32_t hal_clkout_freq(void) { return clkmon_clkout_freq_read(); }
uint32_t hal_spi_status(void) { return max2769b_status_read(); }
uint32_t hal_spi_writes(void) { return max2769b_writes_done_read(); }
void hal_spi_resend(void)
{
	max2769b_control_write(1);
	wait_max2769b_idle();
}
#ifdef CSR_MAX2769B_WDOG_CYCLES_ADDR
int hal_spi_cycle(void)
{
	uint32_t t0 = hal_ticks();
	max2769b_control_write(1u << CSR_MAX2769B_CONTROL_CYCLE_OFFSET);
	/* CHIPEN = 0 stops CLKOUT within ~0.1 ms and with it the sys PLL: the CPU is held in reset and boots again.
	 * Should LOCK not fall, the cycle takes ~21 ms (13.5 ms off, two sequences, 6.8 ms for CLKOUT to settle). */
	while ((max2769b_status_read() & HAL_SPI_BUSY) && (uint32_t)(hal_ticks() - t0) < HAL_TICK_HZ / 20u)
		;
	return 0;
}
uint32_t hal_spi_cycles(void) { return max2769b_wdog_cycles_read() & 0xFFFFu; }
uint32_t hal_spi_wdog(void) { return max2769b_wdog_events_read(); }
uint32_t hal_spi_wdog_last(void) { return max2769b_wdog_status_read() & 0xFFu; }
#else
int hal_spi_cycle(void) { return -1; }
uint32_t hal_spi_cycles(void) { return 0; }
uint32_t hal_spi_wdog(void) { return 0; }
uint32_t hal_spi_wdog_last(void) { return 0; }
#endif
uint32_t hal_spi_word(int i)
{
	switch (i) {
	case 0: return max2769b_conf1_read();
	case 1: return max2769b_conf2_read();
	case 2: return max2769b_pllconf_read();
	case 3: return max2769b_div_read();
	default: return max2769b_fdiv_read();
	}
}
