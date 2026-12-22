/* uart.h -- UART rings shared by NMEA output and the binary host protocol.
 *
 * TX: the main loop enqueues WHOLE messages (an NMEA sentence or a protocol frame) or nothing, so a
 * host that reads NMEA never sees a sentence cut by a frame and vice versa; the 1 kHz tick drains
 * the ring into the UART FIFO (the main loop may be busy for ~300 ms in a fix).  RX: the UART
 * interrupt moves received bytes into a ring; the protocol parser reads it from the main loop.
 * Both rings are single-producer / single-consumer (no lock needed).
 */
#ifndef GNSS_UART_H
#define GNSS_UART_H

#include <stdint.h>

void uart_init(void);
int uart_tx_msg(const void *buf, uint32_t len); /* 1 queued, 0 dropped (no room for all of it) */
uint32_t uart_tx_free(void);
void uart_tx_drain(void);                       /* tick: ring -> UART while the FIFO takes bytes */
int uart_tx_empty(void);
void uart_rx_isr(void);                         /* UART RX interrupt: FIFO -> ring */
int uart_rx_get(void);                          /* main loop: next byte or -1 */
/* next byte or -1; *after_gap = 1 if it arrived more than PROTO_TIMEOUT_TICKS after the byte before
 * it (measured in the RX interrupt) */
int uart_rx_get_gap(int *after_gap);
int uart_rx_empty(void);
/* The constant 12-byte PARK frame the RX interrupt acts on directly (register write 0x1E PARK_MAGIC). */
#define UART_PARK_FRAME_LEN 12u
const uint8_t *uart_park_frame(void);

extern uint32_t uart_tx_dropped, uart_rx_overrun;
extern volatile uint32_t uart_rx_last_tick;
extern volatile uint32_t uart_park_taken;

#endif
