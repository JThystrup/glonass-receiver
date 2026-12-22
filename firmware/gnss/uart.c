/* uart.c -- see uart.h. */
#include "uart.h"

#include "corr.h" /* CORR_HOT: the tick and UART interrupt paths live in block RAM */
#include "gnss_cfg.h"
#include "hal.h"
#include "proto.h"

static uint8_t txb[GNSS_UART_TX_LEN];
static volatile uint32_t tx_head, tx_tail; /* head: main loop writes; tail: tick reads */
/* the RX ring: in the SDRAM where it is 1 KiB (gnss_cfg.h; .sdram_bss is not zeroed: uart_init clears rxgap, rxb is
 * written before it is read) -- the UART interrupt's few accesses go through the D-cache */
#if defined(__riscv) && GNSS_UART_RX_LEN > 256
#define UART_RX_BSS __attribute__((section(".sdram_bss")))
#else
#define UART_RX_BSS
#endif
static uint8_t rxb[GNSS_UART_RX_LEN] UART_RX_BSS;
static uint32_t rxgap[(GNSS_UART_RX_LEN + 31u) / 32u] UART_RX_BSS; /* bit i: rxb[i] arrived after an idle gap */
static volatile uint32_t rx_head, rx_tail;
uint32_t uart_tx_dropped, uart_rx_overrun;
volatile uint32_t uart_rx_last_tick; /* hal_ticks() of the last received byte */
volatile uint32_t uart_park_taken;   /* the RX interrupt parked for this frame already (host model only:
                                      * on the SoC hal_park never returns) -- proto.c then skips it */

/* The PARK frame (A5 5A | REG_WR | len 5 | 0x1E 'K' 'R' 'A' 'P' | CRC) is a constant: the RX interrupt
 * matches it byte by byte and parks at once, whatever the main loop is doing -- a
 * position fix or an acquisition step can hold the main loop (which parses every other frame) for
 * seconds, and a host must never have to guess from silence that the flash is idle. */
static uint8_t park_frame[UART_PARK_FRAME_LEN];
static uint32_t park_pos;

void uart_init(void)
{
	static const uint8_t body[8] = {PT_REG_WR, 5u, 0u, PR_PARK, (uint8_t)PARK_MAGIC, (uint8_t)(PARK_MAGIC >> 8),
	                                (uint8_t)(PARK_MAGIC >> 16), (uint8_t)(PARK_MAGIC >> 24)};
	uint16_t crc = proto_crc16(body, sizeof body, 0xFFFFu);
	uint32_t i;
	tx_head = tx_tail = rx_head = rx_tail = 0;
	for (i = 0; i < sizeof rxgap / sizeof rxgap[0]; i++)
		rxgap[i] = 0;
	park_frame[0] = 0xA5;
	park_frame[1] = 0x5A;
	for (i = 0; i < sizeof body; i++)
		park_frame[2 + i] = body[i];
	park_frame[10] = (uint8_t)crc;
	park_frame[11] = (uint8_t)(crc >> 8);
	park_pos = 0;
	uart_rx_last_tick = hal_ticks();
}

const uint8_t *uart_park_frame(void) { return park_frame; }

uint32_t uart_tx_free(void) { return GNSS_UART_TX_LEN - 1u - ((tx_head - tx_tail) % GNSS_UART_TX_LEN); }

int uart_tx_msg(const void *buf, uint32_t len)
{
	const uint8_t *p = (const uint8_t *)buf;
	uint32_t h = tx_head, i;
	if (len > uart_tx_free()) {
		uart_tx_dropped++;
		return 0;
	}
	for (i = 0; i < len; i++) {
		txb[h] = p[i];
		h = (h + 1u) % GNSS_UART_TX_LEN;
	}
	tx_head = h; /* publish after the bytes */
	return 1;
}

int uart_tx_empty(void) { return tx_head == tx_tail; }

CORR_HOT void uart_tx_drain(void)
{
	uint32_t t = tx_tail;
	while (t != tx_head && hal_uart_tx_ready()) {
		hal_uart_putc(txb[t]);
		t = (t + 1u) % GNSS_UART_TX_LEN;
	}
	tx_tail = t;
}

CORR_HOT void uart_rx_isr(void)
{
	int c;
	uint32_t now = hal_ticks();
	/* one timestamp per interrupt: the bytes of one call left the host within one RX FIFO (64 B =
	 * 5.6 ms at 115200, far below PROTO_TIMEOUT_TICKS); a gap is judged between bytes, not between
	 * main-loop passes */
	uint32_t gap = (uint32_t)(now - uart_rx_last_tick) > PROTO_TIMEOUT_TICKS;
	while ((c = hal_uart_getc()) >= 0) {
		uint32_t nh = (rx_head + 1u) % GNSS_UART_RX_LEN, h = rx_head;
		uart_rx_last_tick = now;
		if ((uint8_t)c == park_frame[park_pos]) {
			if (++park_pos == UART_PARK_FRAME_LEN)
				hal_park(); /* acks "PARKED" on the UART, then never returns (hal_litex.c) */
		} else {
			park_pos = (uint8_t)c == park_frame[0] ? 1u : 0u;
		}
		if (park_pos >= UART_PARK_FRAME_LEN) { /* host build: hal_park returned */
			park_pos = 0;
			uart_park_taken++;
		}
		if (nh == rx_tail) {
			uart_rx_overrun++;
			continue;
		}
		rxb[h] = (uint8_t)c;
		if (gap)
			rxgap[h >> 5] |= 1u << (h & 31u);
		else
			rxgap[h >> 5] &= ~(1u << (h & 31u));
		gap = 0;
		rx_head = nh;
	}
}

int uart_rx_get(void) { return uart_rx_get_gap(0); }

int uart_rx_get_gap(int *after_gap)
{
	int c;
	uint32_t t = rx_tail;
	if (t == rx_head)
		return -1;
	c = rxb[t];
	if (after_gap)
		*after_gap = (int)((rxgap[t >> 5] >> (t & 31u)) & 1u);
	rx_tail = (t + 1u) % GNSS_UART_RX_LEN;
	return c;
}

int uart_rx_empty(void) { return rx_tail == rx_head; }
