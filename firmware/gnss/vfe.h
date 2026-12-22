/* vfe.h -- driver for the virtual front end (gateware/rtl/sim_frontend.v register bus).
 *
 * Word addresses and bit fields exactly as the sim_frontend.v header; glonass/frontend_sim.py is
 * the normative model.  Only the scenario player (player.c) calls these: the receiver never sees
 * the front end it is fed by.
 */
#ifndef GNSS_VFE_H
#define GNSS_VFE_H

#include <stdint.h>

#define VFE_A_CTRL 0x00u
#define VFE_A_STATUS 0x01u
#define VFE_A_STATUS_CLR 0x02u
#define VFE_A_THRESH 0x03u
#define VFE_A_SEED_I 0x04u
#define VFE_A_SEED_Q 0x05u
#define VFE_A_SAMPLE_LO 0x06u
#define VFE_A_SAMPLE_HI 0x07u
#define VFE_A_REC_PUSH 0x08u
#define VFE_A_REC_ABORT 0x09u
#define VFE_A_SYM_PUSH 0x0Au
#define VFE_A_SYM_FLUSH 0x0Bu
#define VFE_A_SYM_UFL 0x0Cu
#define VFE_A_ID 0x0Du
#define VFE_A_SYM_STATUS 0x10u

#define VFE_CTRL_RUN 1u
#define VFE_CTRL_NOISE_EN 2u
#define VFE_CTRL_SOFT_RESET 0x80000000u

#define VFE_ST_REC_EMPTY (1u << 0)
#define VFE_ST_REC_FULL (1u << 1)
#define VFE_ST_REC_PENDING (1u << 2)
#define VFE_ST_LATE (1u << 3)
#define VFE_ST_REC_OVF (1u << 4)
#define VFE_ST_SYM_OVF (1u << 5)
#define VFE_ST_UNDERFLOW (1u << 6)
#define VFE_ST_EN_ERR (1u << 7)
#define VFE_ST_STICKY (VFE_ST_LATE | VFE_ST_REC_OVF | VFE_ST_SYM_OVF | VFE_ST_EN_ERR)
#define VFE_ST_QUEUED(st) (((st) >> 8) & 0x1Fu)

#define VFE_ID_MAGIC 0x5346u /* ID[31:16] */
#define VFE_REC_WORDS 11u
#define VFE_REC_FIFO_DEPTH 16u
#define VFE_SYM_WORD_SYMBOLS 16u

/* ID check; returns the channel count (ID[15:8]) or 0 when absent. */
uint32_t vfe_probe(void);
/* Seeds and threshold are applied at the SOFT_RESET that follows them (sim_frontend.v). */
void vfe_configure(uint32_t seed_i, uint32_t seed_q, uint32_t thresh);
void vfe_soft_reset(int noise_en);
void vfe_run(int run, int noise_en);
uint32_t vfe_status(void);
void vfe_clear_sticky(uint32_t bits);
uint64_t vfe_sample_now(void);
void vfe_push_record(const uint32_t w[VFE_REC_WORDS]);
/* {ch[27:24], count-1[19:16], symbols[15:0] bit 0 first} */
void vfe_push_symbols(uint32_t ch, uint32_t count, uint32_t bits);
uint32_t vfe_sym_status(void);          /* 2 bits per channel: words queued (0..2) */
uint32_t vfe_take_underflow(void);      /* per-channel sticky UNDERFLOW, cleared */

#endif
