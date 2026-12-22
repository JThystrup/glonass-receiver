/* The MCU side of the FPGA <-> STM32 SPI link (docs/MCU_LINK.md), without any hardware access.
 *
 * The C form of glonass/mcu_link.py's Endpoint(fpga=False): frame encode / decode, CRC-8 (polynomial 0x07,
 * init 0, "CRC-8/SMBUS"), the RXRDY flow control (RXRDY = 1 promises 2 x 59 = 118 bytes of room; after a bad
 * frame the peer's RXRDY counts as 0), sequence numbers and the counters.  The same source is compiled for the
 * STM32 (src/spi_link.c calls it from the NSS rising-edge interrupt) and for the host (host/link_dll.c: the
 * tests run it against the Python model and inside gateware/litex/sim_mculink.py's testbench).
 *
 * Byte queues, each a single-producer / single-consumer ring with free-running 32-bit indices:
 *   rx  FPGA -> USB: filled by link_take_frame() (the frame side, an ISR), emptied by link_rx_read() (main loop)
 *   tx  USB -> FPGA: filled by link_tx_write() (main loop), emptied by link_build_frame() (the frame side)
 *   erx / etx  the same for the ENGINE channel (link v2, docs/MCU_LINK.md "Two channels"): the position engine's
 *       messages, with their own flow control (flag ERXRDY), never dropped for USB; a frame carries one channel's
 *       payload (flag ENGINE) and the channels alternate when both have bytes to send.
 * The frame side owns every other field except usb_up, which the main loop sets with link_set_usb_up().
 *
 * MCU rule beyond the model (docs/MCU_LINK.md): while no host has the CDC port open
 * (usb_up == 0) RXRDY stays 1 and the payload received is dropped (counted in rx_dropped_closed), so a closed
 * port never stalls the FPGA; the USB_UP flag reports the port state. */
#ifndef STM32_LINK_H
#define STM32_LINK_H

#include <stdint.h>

#define LINK_FRAME_LEN      64u
#define LINK_HEADER_LEN     4u
#define LINK_PAYLOAD_MAX    59u
#define LINK_MAGIC_FPGA     0xA5u /* FPGA -> MCU (MOSI) */
#define LINK_MAGIC_MCU      0x5Au /* MCU -> FPGA (MISO) */
#define LINK_FLAG_RXRDY     0x01u
#define LINK_FLAG_USB_UP    0x02u /* MCU -> FPGA only */
#define LINK_FLAG_ENGINE    0x04u /* the payload is the engine channel's (v2) */
#define LINK_FLAG_ERXRDY    0x08u /* the engine channel's RXRDY (v2) */
/* MCU -> FPGA: reset the FPGA's SoC, only in a frame without payload whose bytes 4..7 are "BOOT"
 * (gateware/litex/cores/mculink.py; docs/MCU_LINK.md "Reset request") */
#define LINK_FLAG_RESET     0x10u
#define LINK_RESET_MAGIC    "BOOT"
#define LINK_RXRDY_ROOM     (2u * LINK_PAYLOAD_MAX) /* 118 */
#define LINK_TIMEOUT_FRAMES 16u   /* frames without a good one before the link counts as down */

/* ring sizes: powers of two; link_init()'s rx_capacity may be smaller (the tests use the model's sizes) */
#ifndef LINK_RX_RING
#define LINK_RX_RING 4096u
#endif
#ifndef LINK_TX_RING
#define LINK_TX_RING 4096u
#endif
#if (LINK_RX_RING & (LINK_RX_RING - 1u)) || (LINK_TX_RING & (LINK_TX_RING - 1u))
#error "LINK_RX_RING / LINK_TX_RING must be powers of two"
#endif
#if LINK_RX_RING < LINK_RXRDY_ROOM
#error "LINK_RX_RING must hold the 118 bytes RXRDY promises"
#endif
#ifndef LINK_ERX_RING
#define LINK_ERX_RING 1024u
#endif
#ifndef LINK_ETX_RING
#define LINK_ETX_RING 1024u
#endif
#if (LINK_ERX_RING & (LINK_ERX_RING - 1u)) || (LINK_ETX_RING & (LINK_ETX_RING - 1u)) || LINK_ERX_RING < LINK_RXRDY_ROOM
#error "LINK_ERX_RING / LINK_ETX_RING: powers of two, the RX one >= 118"
#endif

/* code that runs in the NSS interrupt: in CCM SRAM on the STM32 (no flash wait states), plain on the host */
#if defined(__arm__) && !defined(LINK_HOST)
#define LINK_HOT __attribute__((section(".ramfunc"), noinline, long_call))
#define LINK_BARRIER() __asm volatile("dmb" ::: "memory")
#else
#define LINK_HOT
#define LINK_BARRIER() __atomic_thread_fence(__ATOMIC_SEQ_CST)
#endif

enum link_result {
    LINK_OK = 0,
    LINK_BAD_MAGIC = 1,
    LINK_BAD_CRC = 2,
    LINK_BAD_LENGTH = 3, /* N > 59 with a good CRC; counted in bad_crc like the gateware and the model */
    LINK_SHORT = 4,      /* NSS rose before 64 bytes were clocked (MCU only; not in the model) */
};

/* the model's Counters first (same names, same order), then the MCU's own */
typedef struct {
    uint32_t frames_tx;   /* frames built (one per exchange) */
    uint32_t frames_rx;   /* good frames received */
    uint32_t bad_magic;
    uint32_t bad_crc;     /* a wrong CRC or N above 59 */
    uint32_t seq_gaps;    /* good frames whose sequence number was not the last one + 1 */
    uint32_t tx_nolink;   /* always 0 here: the link-down rule is the FPGA's (kept for the model's layout) */
    uint32_t rx_overrun;  /* payload bytes dropped for want of room (the FPGA broke flow control) */
    uint32_t short_frames;      /* NSS rose before 64 bytes: dropped, counted as a bad frame */
    uint32_t rx_dropped_closed; /* payload bytes dropped because no host had the CDC port open */
    uint32_t tx_payload;        /* payload bytes sent towards the FPGA */
    uint32_t rx_payload;        /* payload bytes queued towards the USB host */
} link_counters_t;

#define LINK_NCOUNTERS ((uint32_t)(sizeof(link_counters_t) / sizeof(uint32_t)))

typedef struct {
    /* FPGA -> USB */
    uint8_t rx_buf[LINK_RX_RING];
    volatile uint32_t rx_head; /* written by the frame side */
    volatile uint32_t rx_tail; /* written by the USB side */
    uint32_t rx_capacity;      /* bytes the RXRDY rule looks at, <= LINK_RX_RING */
    /* USB -> FPGA */
    uint8_t tx_buf[LINK_TX_RING];
    volatile uint32_t tx_head; /* written by the USB side */
    volatile uint32_t tx_tail; /* written by the frame side */
    /* the engine channel: FPGA -> engine, engine -> FPGA */
    uint8_t erx_buf[LINK_ERX_RING];
    volatile uint32_t erx_head; /* written by the frame side */
    volatile uint32_t erx_tail; /* written by the engine */
    uint32_t erx_capacity;      /* bytes the ERXRDY rule looks at, <= LINK_ERX_RING */
    uint8_t etx_buf[LINK_ETX_RING];
    volatile uint32_t etx_head; /* written by the engine */
    volatile uint32_t etx_tail; /* written by the frame side */
    /* frame state (frame side only) */
    uint8_t seq;         /* sequence number of the next frame built */
    uint8_t peer_rxrdy;  /* RXRDY of the last GOOD frame (0 after a bad one) */
    uint8_t peer_usb_up; /* bit 1 of the last good frame's flags (the FPGA sends 0) */
    uint8_t peer_erxrdy; /* ERXRDY of the last good frame (0 after a bad one) */
    uint8_t last_engine; /* the last frame built carried engine payload */
    uint8_t have_rx_seq; /* a good frame has been seen since link_init / link_restart */
    uint8_t last_rx_seq;
    uint32_t frames_since_good;
    volatile uint8_t usb_up; /* a host has the CDC port open (set by the USB side) */
    link_counters_t c;
    volatile uint8_t reset_req; /* the next frame built asks the FPGA for a SoC reset (link_request_fpga_reset) */
    uint32_t resets_sent;       /* reset frames built since link_init */
} link_t;

uint8_t link_crc8(const uint8_t *data, uint32_t n);
void link_init(link_t *l, uint32_t rx_capacity);
/* forget the peer (a new FPGA configuration): peer RXRDY 0, no last sequence number; counters and queues stay */
void link_restart(link_t *l);

/* the frame side: build the next MISO frame / take the MOSI frame of the exchange just finished */
LINK_HOT void link_build_frame(link_t *l, uint8_t out[LINK_FRAME_LEN]);
LINK_HOT int link_take_frame(link_t *l, const uint8_t in[LINK_FRAME_LEN]);
LINK_HOT void link_short_frame(link_t *l);

/* the USB side */
void link_set_usb_up(link_t *l, int up); /* up -> 0 also empties the rx queue (stale data is not kept) */
uint32_t link_tx_free(const link_t *l);
uint32_t link_tx_used(const link_t *l);
uint32_t link_tx_write(link_t *l, const uint8_t *data, uint32_t n); /* returns the bytes queued */
uint32_t link_rx_used(const link_t *l);
uint32_t link_rx_read(link_t *l, uint8_t *out, uint32_t n);       /* returns the bytes taken */
uint32_t link_rx_peek(const link_t *l, uint8_t *out, uint32_t n); /* copy without taking */
uint32_t link_tx_peek(const link_t *l, uint8_t *out, uint32_t n);
int link_up(const link_t *l); /* a good frame within the last LINK_TIMEOUT_FRAMES frames */
/* the next frame is the reset frame: no payload (the queued bytes wait for the frame after it), FLAG_RESET and
 * "BOOT" -- the FPGA resets its SoC as its REBOOT register does (the BIOS starts again) */
void link_request_fpga_reset(link_t *l);

/* the engine's side of the engine channel */
void link_set_erx_capacity(link_t *l, uint32_t capacity); /* default LINK_ERX_RING (the tests use the model's) */
uint32_t link_eng_tx_free(const link_t *l);
uint32_t link_eng_tx_write(link_t *l, const uint8_t *data, uint32_t n); /* returns the bytes queued */
uint32_t link_eng_rx_used(const link_t *l);
uint32_t link_eng_rx_read(link_t *l, uint8_t *out, uint32_t n);         /* returns the bytes taken */

/* frame helpers (the tests compare them with the model's encode / decode) */
void link_encode(uint8_t out[LINK_FRAME_LEN], uint8_t magic, uint8_t seq, uint8_t flags, const uint8_t *payload,
                 uint32_t n);
int link_decode(const uint8_t in[LINK_FRAME_LEN], uint8_t magic); /* LINK_OK or the error kind */

#endif
