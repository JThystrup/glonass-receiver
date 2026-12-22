/* Host build of the STM32 link module (src/link.c) and the clock plan (src/clock_plan.h) as a DLL for ctypes:
 * firmware/stm32/host/stm32_host.py builds it with the mingw-w64 gcc and wraps it; the tests compare it with
 * glonass/mcu_link.py and run it inside gateware/litex/sim_mculink.py's testbench (host/cosim_mculink.py). */
#include <stdlib.h>

#include "clock_plan.h"
#include "link.h"

#define EXPORT __declspec(dllexport)

EXPORT uint32_t lk_sizeof(void) { return (uint32_t)sizeof(link_t); }
EXPORT uint32_t lk_rx_ring(void) { return LINK_RX_RING; }
EXPORT uint32_t lk_tx_ring(void) { return LINK_TX_RING; }
EXPORT uint32_t lk_ncounters(void) { return LINK_NCOUNTERS; }

EXPORT link_t *lk_new(uint32_t rx_capacity)
{
    link_t *l = (link_t *)malloc(sizeof(link_t));
    if (l)
        link_init(l, rx_capacity);
    return l;
}

EXPORT void lk_free(link_t *l) { free(l); }
EXPORT void lk_restart(link_t *l) { link_restart(l); }
EXPORT void lk_build(link_t *l, uint8_t *out) { link_build_frame(l, out); }
EXPORT int lk_take(link_t *l, const uint8_t *in) { return link_take_frame(l, in); }
EXPORT void lk_short(link_t *l) { link_short_frame(l); }
EXPORT void lk_set_usb_up(link_t *l, int up) { link_set_usb_up(l, up); }
EXPORT uint32_t lk_tx_write(link_t *l, const uint8_t *d, uint32_t n) { return link_tx_write(l, d, n); }
EXPORT uint32_t lk_tx_used(link_t *l) { return link_tx_used(l); }
EXPORT uint32_t lk_tx_free(link_t *l) { return link_tx_free(l); }
EXPORT uint32_t lk_tx_peek(link_t *l, uint8_t *out, uint32_t n) { return link_tx_peek(l, out, n); }
EXPORT uint32_t lk_rx_used(link_t *l) { return link_rx_used(l); }
EXPORT uint32_t lk_rx_read(link_t *l, uint8_t *out, uint32_t n) { return link_rx_read(l, out, n); }
EXPORT uint32_t lk_rx_peek(link_t *l, uint8_t *out, uint32_t n) { return link_rx_peek(l, out, n); }
EXPORT uint32_t lk_rx_capacity(link_t *l) { return l->rx_capacity; }
EXPORT int lk_link_up(link_t *l) { return link_up(l); }
EXPORT void lk_request_reset(link_t *l) { link_request_fpga_reset(l); }
EXPORT uint32_t lk_resets_sent(link_t *l) { return l->resets_sent; }

EXPORT void lk_counters(link_t *l, uint32_t *out)
{
    const uint32_t *c = (const uint32_t *)&l->c;
    for (uint32_t i = 0; i < LINK_NCOUNTERS; i++)
        out[i] = c[i];
}

/* seq, peer_rxrdy, peer_usb_up, have_rx_seq, last_rx_seq, frames_since_good, usb_up, peer_erxrdy, last_engine */
EXPORT void lk_state(link_t *l, uint32_t *out)
{
    out[0] = l->seq;
    out[1] = l->peer_rxrdy;
    out[2] = l->peer_usb_up;
    out[3] = l->have_rx_seq;
    out[4] = l->last_rx_seq;
    out[5] = l->frames_since_good;
    out[6] = l->usb_up;
    out[7] = l->peer_erxrdy;
    out[8] = l->last_engine;
}

/* the engine channel (link v2) */
EXPORT void lk_set_erx_capacity(link_t *l, uint32_t n) { link_set_erx_capacity(l, n); }
EXPORT uint32_t lk_erx_capacity(link_t *l) { return l->erx_capacity; }
EXPORT uint32_t lk_eng_tx_write(link_t *l, const uint8_t *d, uint32_t n) { return link_eng_tx_write(l, d, n); }
EXPORT uint32_t lk_eng_tx_free(link_t *l) { return link_eng_tx_free(l); }
EXPORT uint32_t lk_eng_tx_used(link_t *l) { return l->etx_head - l->etx_tail; }
EXPORT uint32_t lk_eng_rx_used(link_t *l) { return link_eng_rx_used(l); }
EXPORT uint32_t lk_eng_rx_read(link_t *l, uint8_t *out, uint32_t n) { return link_eng_rx_read(l, out, n); }

EXPORT uint8_t lk_crc8(const uint8_t *d, uint32_t n) { return link_crc8(d, n); }
EXPORT void lk_encode(uint8_t *out, uint8_t magic, uint8_t seq, uint8_t flags, const uint8_t *p, uint32_t n)
{
    link_encode(out, magic, seq, flags, p, n);
}
EXPORT int lk_decode(const uint8_t *in, uint8_t magic) { return link_decode(in, magic); }

EXPORT uint32_t cp_count(void) { return CPW_COUNT; }
EXPORT void cp_words(int plan, uint32_t *out) { clock_plan_words(plan, out); }
EXPORT int cp_default_plan(void) { return CLOCK_PLAN; }
