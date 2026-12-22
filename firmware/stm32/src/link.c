/* The MCU side of the FPGA <-> STM32 SPI link: framing, CRC-8, flow control, counters (see link.h).
 * Portable C99 without hardware access; the rules are glonass/mcu_link.py's Endpoint(fpga=False). */
#include "link.h"

#include "crc8_tables.h"

#if !defined(__BYTE_ORDER__) || __BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__
#error "link.c reads 32-bit words of bytes: little-endian only (Cortex-M4, x86)"
#endif

/* The NSS interrupt has the 20 us NSS gap for two CRCs over 63 bytes and two payload copies: word-wide loops
 * (unaligned 32-bit loads / stores are fine on the Cortex-M4 and on the host), the CRC four bytes at a time
 * (crc8_tables.h, in CCM SRAM on the STM32).  The helpers are always inlined: they then live wherever their
 * caller does (CCM SRAM for the frame side). */
#define ALWAYS_INLINE static inline __attribute__((always_inline))

ALWAYS_INLINE uint32_t load32(const uint8_t *p)
{
    uint32_t w;
    __builtin_memcpy(&w, p, 4);
    return w;
}

ALWAYS_INLINE void store32(uint8_t *p, uint32_t w)
{
    __builtin_memcpy(p, &w, 4);
}

LINK_HOT static uint8_t crc8_hot(const uint8_t *p, uint32_t n)
{
    uint32_t c = 0;
    for (; n >= 4u; n -= 4u, p += 4) {
        uint32_t w = load32(p) ^ c;
        c = (uint32_t)crc8_t[3][w & 0xFFu] ^ crc8_t[2][(w >> 8) & 0xFFu] ^ crc8_t[1][(w >> 16) & 0xFFu] ^
            crc8_t[0][w >> 24];
    }
    while (n--)
        c = crc8_t[0][c ^ *p++];
    return (uint8_t)c;
}

ALWAYS_INLINE void copy_bytes(uint8_t *d, const uint8_t *s, uint32_t n)
{
    for (; n >= 4u; n -= 4u, d += 4, s += 4)
        store32(d, load32(s));
    while (n--)
        *d++ = *s++;
}

ALWAYS_INLINE void zero_bytes(uint8_t *d, uint32_t n)
{
    for (; n >= 4u; n -= 4u, d += 4)
        store32(d, 0u);
    while (n--)
        *d++ = 0u;
}

uint8_t link_crc8(const uint8_t *data, uint32_t n)
{
    return crc8_hot(data, n);
}

void link_init(link_t *l, uint32_t rx_capacity)
{
    uint8_t *p = (uint8_t *)l;
    for (uint32_t i = 0; i < sizeof(*l); i++)
        p[i] = 0;
    if (rx_capacity == 0 || rx_capacity > LINK_RX_RING)
        rx_capacity = LINK_RX_RING;
    l->rx_capacity = rx_capacity;
    l->erx_capacity = LINK_ERX_RING;
}

void link_set_erx_capacity(link_t *l, uint32_t capacity)
{
    l->erx_capacity = capacity == 0 || capacity > LINK_ERX_RING ? LINK_ERX_RING : capacity;
}

void link_restart(link_t *l)
{
    l->reset_req = 0; /* a break that came while the link was stopped resets nothing later (the host asks again) */
    l->peer_rxrdy = 0;
    l->peer_erxrdy = 0;
    l->peer_usb_up = 0;
    l->have_rx_seq = 0;
    l->frames_since_good = 0;
}

int link_up(const link_t *l)
{
    return l->frames_since_good < LINK_TIMEOUT_FRAMES;
}

void link_request_fpga_reset(link_t *l)
{
    l->reset_req = 1; /* the frame side builds the reset frame next (one byte: no tearing with the NSS interrupt) */
}

/* ---------------------------------------------------------------------------------------------- frame side */

LINK_HOT void link_build_frame(link_t *l, uint8_t out[LINK_FRAME_LEN])
{
    if (l->reset_req) { /* the reset frame: no payload this time (glonass/mcu_link.py Endpoint.next_frame) */
        uint32_t used = l->rx_head - l->rx_tail, eused = l->erx_head - l->erx_tail;
        uint32_t spare = used < l->rx_capacity ? l->rx_capacity - used : 0;
        uint32_t espare = eused < l->erx_capacity ? l->erx_capacity - eused : 0;
        uint8_t up = l->usb_up;
        l->reset_req = 0;
        zero_bytes(out + LINK_HEADER_LEN, LINK_FRAME_LEN - 1u - LINK_HEADER_LEN);
        out[4] = (uint8_t)LINK_RESET_MAGIC[0];
        out[5] = (uint8_t)LINK_RESET_MAGIC[1];
        out[6] = (uint8_t)LINK_RESET_MAGIC[2];
        out[7] = (uint8_t)LINK_RESET_MAGIC[3];
        out[0] = LINK_MAGIC_MCU;
        out[1] = 0;
        out[2] = l->seq;
        out[3] = (uint8_t)(((!up || spare >= LINK_RXRDY_ROOM) ? LINK_FLAG_RXRDY : 0u) | (up ? LINK_FLAG_USB_UP : 0u) |
                           (espare >= LINK_RXRDY_ROOM ? LINK_FLAG_ERXRDY : 0u) | LINK_FLAG_RESET);
        out[LINK_FRAME_LEN - 1u] = crc8_hot(out, LINK_FRAME_LEN - 1u);
        l->seq = (uint8_t)(l->seq + 1u);
        l->c.frames_tx++;
        l->resets_sent++;
        return;
    }
    /* the FPGA's last good RXRDY / ERXRDY: room for this frame's payload and the next one's */
    uint32_t cav = l->peer_rxrdy ? l->tx_head - l->tx_tail : 0u, eav = l->peer_erxrdy ? l->etx_head - l->etx_tail : 0u;
    int use_e = eav && (!cav || !l->last_engine); /* both waiting: the channels alternate */
    uint32_t avail = use_e ? eav : cav, n = avail < LINK_PAYLOAD_MAX ? avail : LINK_PAYLOAD_MAX;
    LINK_BARRIER(); /* the bytes behind the head are written before the head moved */
    if (use_e) {
        uint32_t t = l->etx_tail, at = t & (LINK_ETX_RING - 1u), first = LINK_ETX_RING - at;
        if (first > n)
            first = n;
        copy_bytes(out + LINK_HEADER_LEN, l->etx_buf + at, first);
        copy_bytes(out + LINK_HEADER_LEN + first, l->etx_buf, n - first);
        LINK_BARRIER();
        l->etx_tail = t + n;
    } else {
        uint32_t t = l->tx_tail, at = t & (LINK_TX_RING - 1u), first = LINK_TX_RING - at;
        if (first > n)
            first = n;
        copy_bytes(out + LINK_HEADER_LEN, l->tx_buf + at, first);
        copy_bytes(out + LINK_HEADER_LEN + first, l->tx_buf, n - first);
        LINK_BARRIER();
        l->tx_tail = t + n;
    }
    zero_bytes(out + LINK_HEADER_LEN + n, LINK_FRAME_LEN - 1u - LINK_HEADER_LEN - n);
    if (n)
        l->last_engine = (uint8_t)use_e;

    /* RXRDY: 118 bytes free behind the rx queue -- or no host: the payload is dropped, never a stall.  ERXRDY: the
     * same for the engine queue, which no USB rule drops */
    uint32_t used = l->rx_head - l->rx_tail;
    uint32_t spare = used < l->rx_capacity ? l->rx_capacity - used : 0;
    uint32_t eused = l->erx_head - l->erx_tail;
    uint32_t espare = eused < l->erx_capacity ? l->erx_capacity - eused : 0;
    uint8_t up = l->usb_up;
    uint8_t flags = (uint8_t)(((!up || spare >= LINK_RXRDY_ROOM) ? LINK_FLAG_RXRDY : 0u) | (up ? LINK_FLAG_USB_UP : 0u) |
                              (espare >= LINK_RXRDY_ROOM ? LINK_FLAG_ERXRDY : 0u) | (n && use_e ? LINK_FLAG_ENGINE : 0u));

    out[0] = LINK_MAGIC_MCU;
    out[1] = (uint8_t)n;
    out[2] = l->seq;
    out[3] = flags;
    out[LINK_FRAME_LEN - 1u] = crc8_hot(out, LINK_FRAME_LEN - 1u);
    l->seq = (uint8_t)(l->seq + 1u);
    l->c.frames_tx++;
    if (!use_e)
        l->c.tx_payload += n;
}

LINK_HOT static int frame_dropped(link_t *l, int kind)
{
    l->frames_since_good++;
    l->peer_rxrdy = 0; /* unknown: send nothing until a good frame says otherwise */
    l->peer_erxrdy = 0;
    return kind;
}

LINK_HOT int link_take_frame(link_t *l, const uint8_t in[LINK_FRAME_LEN])
{
    if (in[0] != LINK_MAGIC_FPGA) {
        l->c.bad_magic++;
        return frame_dropped(l, LINK_BAD_MAGIC);
    }
    if (crc8_hot(in, LINK_FRAME_LEN - 1u) != in[LINK_FRAME_LEN - 1u]) {
        l->c.bad_crc++;
        return frame_dropped(l, LINK_BAD_CRC);
    }
    uint32_t n = in[1];
    if (n > LINK_PAYLOAD_MAX) {
        l->c.bad_crc++;
        return frame_dropped(l, LINK_BAD_LENGTH);
    }
    l->frames_since_good = 0;
    l->c.frames_rx++;
    if (l->have_rx_seq && in[2] != (uint8_t)(l->last_rx_seq + 1u))
        l->c.seq_gaps++;
    l->last_rx_seq = in[2];
    l->have_rx_seq = 1;
    l->peer_rxrdy = in[3] & LINK_FLAG_RXRDY;
    l->peer_usb_up = (in[3] & LINK_FLAG_USB_UP) ? 1u : 0u;
    l->peer_erxrdy = (in[3] & LINK_FLAG_ERXRDY) ? 1u : 0u;
    if (n == 0)
        return LINK_OK;
    if (in[3] & LINK_FLAG_ENGINE) { /* the engine's: whether or not a host has the port open */
        uint32_t h = l->erx_head;
        uint32_t used = h - l->erx_tail;
        uint32_t room = used < l->erx_capacity ? l->erx_capacity - used : 0;
        uint32_t k = n < room ? n : room, at = h & (LINK_ERX_RING - 1u), first = LINK_ERX_RING - at;
        if (first > k)
            first = k;
        copy_bytes(l->erx_buf + at, in + LINK_HEADER_LEN, first);
        copy_bytes(l->erx_buf, in + LINK_HEADER_LEN + first, k - first);
        LINK_BARRIER(); /* the bytes are in the ring before erx_head says so */
        l->erx_head = h + k;
        l->c.rx_overrun += n - k;
        return LINK_OK;
    }
    if (!l->usb_up) {
        l->c.rx_dropped_closed += n;
        return LINK_OK;
    }
    uint32_t h = l->rx_head;
    uint32_t used = h - l->rx_tail;
    uint32_t room = used < l->rx_capacity ? l->rx_capacity - used : 0;
    uint32_t k = n < room ? n : room, at = h & (LINK_RX_RING - 1u), first = LINK_RX_RING - at;
    if (first > k)
        first = k;
    copy_bytes(l->rx_buf + at, in + LINK_HEADER_LEN, first);
    copy_bytes(l->rx_buf, in + LINK_HEADER_LEN + first, k - first);
    LINK_BARRIER(); /* the bytes are in the ring before rx_head says so */
    l->rx_head = h + k;
    l->c.rx_payload += k;
    l->c.rx_overrun += n - k;
    return LINK_OK;
}

LINK_HOT void link_short_frame(link_t *l)
{
    l->c.short_frames++;
    (void)frame_dropped(l, LINK_SHORT);
}

/* ------------------------------------------------------------------------------------------------ USB side */

void link_set_usb_up(link_t *l, int up)
{
    l->usb_up = up ? 1u : 0u;
    if (!up) { /* the consumer's flush: everything queued so far is stale for the next host */
        LINK_BARRIER();
        l->rx_tail = l->rx_head;
    }
}

uint32_t link_tx_used(const link_t *l)
{
    return l->tx_head - l->tx_tail;
}

uint32_t link_tx_free(const link_t *l)
{
    return LINK_TX_RING - (l->tx_head - l->tx_tail);
}

uint32_t link_tx_write(link_t *l, const uint8_t *data, uint32_t n)
{
    uint32_t room = link_tx_free(l);
    if (n > room)
        n = room;
    uint32_t h = l->tx_head;
    for (uint32_t i = 0; i < n; i++)
        l->tx_buf[(h + i) & (LINK_TX_RING - 1u)] = data[i];
    LINK_BARRIER();
    l->tx_head = h + n;
    return n;
}

uint32_t link_rx_used(const link_t *l)
{
    return l->rx_head - l->rx_tail;
}

uint32_t link_rx_peek(const link_t *l, uint8_t *out, uint32_t n)
{
    uint32_t t = l->rx_tail;
    uint32_t avail = l->rx_head - t;
    if (n > avail)
        n = avail;
    LINK_BARRIER();
    for (uint32_t i = 0; i < n; i++)
        out[i] = l->rx_buf[(t + i) & (LINK_RX_RING - 1u)];
    return n;
}

uint32_t link_rx_read(link_t *l, uint8_t *out, uint32_t n)
{
    n = link_rx_peek(l, out, n);
    LINK_BARRIER();
    l->rx_tail += n;
    return n;
}

uint32_t link_tx_peek(const link_t *l, uint8_t *out, uint32_t n)
{
    uint32_t t = l->tx_tail;
    uint32_t avail = l->tx_head - t;
    if (n > avail)
        n = avail;
    for (uint32_t i = 0; i < n; i++)
        out[i] = l->tx_buf[(t + i) & (LINK_TX_RING - 1u)];
    return n;
}

/* --------------------------------------------------------------------------------------------- engine side */

uint32_t link_eng_tx_free(const link_t *l)
{
    return LINK_ETX_RING - (l->etx_head - l->etx_tail);
}

uint32_t link_eng_tx_write(link_t *l, const uint8_t *data, uint32_t n)
{
    uint32_t room = link_eng_tx_free(l);
    if (n > room)
        n = room;
    uint32_t h = l->etx_head;
    for (uint32_t i = 0; i < n; i++)
        l->etx_buf[(h + i) & (LINK_ETX_RING - 1u)] = data[i];
    LINK_BARRIER();
    l->etx_head = h + n;
    return n;
}

uint32_t link_eng_rx_used(const link_t *l)
{
    return l->erx_head - l->erx_tail;
}

uint32_t link_eng_rx_read(link_t *l, uint8_t *out, uint32_t n)
{
    uint32_t t = l->erx_tail;
    uint32_t avail = l->erx_head - t;
    if (n > avail)
        n = avail;
    LINK_BARRIER();
    for (uint32_t i = 0; i < n; i++)
        out[i] = l->erx_buf[(t + i) & (LINK_ERX_RING - 1u)];
    LINK_BARRIER();
    l->erx_tail = t + n;
    return n;
}

/* ------------------------------------------------------------------------------------------------- helpers */

void link_encode(uint8_t out[LINK_FRAME_LEN], uint8_t magic, uint8_t seq, uint8_t flags, const uint8_t *payload,
                 uint32_t n)
{
    if (n > LINK_PAYLOAD_MAX)
        n = LINK_PAYLOAD_MAX;
    out[0] = magic;
    out[1] = (uint8_t)n;
    out[2] = seq;
    out[3] = flags;
    for (uint32_t i = 0; i < LINK_FRAME_LEN - 1u - LINK_HEADER_LEN; i++)
        out[LINK_HEADER_LEN + i] = i < n ? payload[i] : 0u;
    out[LINK_FRAME_LEN - 1u] = crc8_hot(out, LINK_FRAME_LEN - 1u);
}

int link_decode(const uint8_t in[LINK_FRAME_LEN], uint8_t magic)
{
    if (in[0] != magic)
        return LINK_BAD_MAGIC;
    if (crc8_hot(in, LINK_FRAME_LEN - 1u) != in[LINK_FRAME_LEN - 1u])
        return LINK_BAD_CRC;
    if (in[1] > LINK_PAYLOAD_MAX)
        return LINK_BAD_LENGTH;
    return LINK_OK;
}
