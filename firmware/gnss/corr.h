/* corr.h -- driver for the correlator core (gateware/rtl/corr_top.v, register map v2).
 *
 * Word addresses (corr_top.v header): globals 0x000-0x010, snapshot 0x040 + 4c + j, per-channel
 * staging 0x100 + 16c + w, mailbox 0x200 + 32c + 16b + w.  Reads are side-effect free except
 * SAMPLE_LO (latches SAMPLE_HI) and SNAP_LO; DUMP_PENDING / DUMP_OVERRUN are write-1-to-clear.
 * Everything that runs per record is CORR_HOT (block RAM on the XIP SoC).
 */
#ifndef GNSS_CORR_H
#define GNSS_CORR_H

#include <stdint.h>

#include "track.h"

#define CORR_ID_VALUE 0x434F5202u

#define CORR_A_ID 0x000u
#define CORR_A_CAPS 0x001u
#define CORR_A_CTRL 0x002u
#define CORR_A_STATUS 0x003u
#define CORR_A_SAMPLE_LO 0x004u
#define CORR_A_SAMPLE_HI 0x005u
#define CORR_A_PENDING 0x006u
#define CORR_A_OVERRUN 0x007u
#define CORR_A_IRQ_MASK 0x008u
#define CORR_A_BANK 0x009u
#define CORR_A_SNAP 0x00Au
#define CORR_A_CH_ENABLED 0x00Du
#define CORR_A_LD_PENDING 0x00Eu
#define CORR_A_CM_PENDING 0x00Fu
#define CORR_A_DIS_PENDING 0x010u
#define CORR_A_CFG(c, w) (0x100u + 16u * (uint32_t)(c) + (uint32_t)(w))
#define CORR_A_MBOX(c, b) (0x200u + 32u * (uint32_t)(c) + 16u * (uint32_t)(b))

#define CORR_W_LD_CARR_PHASE 0
#define CORR_W_SH_CARR_FCW 8
#define CORR_W_SH_CODE_FCW 9
#define CORR_W_CH_CTRL 12
#define CORR_CH_LOAD 1u
#define CORR_CH_DISABLE 2u
#define CORR_CH_COMMIT 4u

#define CORR_CTRL_EN 1u
#define CORR_CTRL_SOFT_RESET 0x80000000u
#define CORR_STATUS_SAMPLE_DROP (1u << 1)
#define CORR_STATUS_FIFO_OVF (1u << 2)

#include "gnss_cfg.h"
#define CORR_HOT GNSS_ISR_TEXT

typedef struct {
	uint32_t n_ch;          /* CAPS[7:0] */
	uint32_t commit_skips;  /* COMMIT_REQ not written because CM_PENDING was still set */
	uint32_t torn_reads;    /* seqlock failures */
	uint32_t overrun_bits;  /* DUMP_OVERRUN bits seen (sticky OR, cleared by the health read) */
} corr_stats_t;

extern corr_stats_t corr_stats;

/* 0 if the ID does not match, else the channel count of the core. */
uint32_t corr_probe(void);
/* SOFT_RESET (channels disabled, g = 0), EN as requested afterwards. */
void corr_reset(int enable);
void corr_enable(int enable);
/* g of the next sample the core accepts (48 bits; the LO read latches HI). */
uint64_t corr_sample_now(void);
uint32_t corr_sample_lo(void);

void corr_set_irq_mask(uint32_t mask);
uint32_t corr_irq_mask(void);
uint32_t corr_pending(void);
/* DUMP_OVERRUN and STATUS.SAMPLE_DROP since the last call (both cleared). */
uint32_t corr_take_overrun(void);
int corr_take_sample_drop(void);
/* STATUS.SAMPLE_DROP set (not cleared: health_update takes it) -- the PPS stops at once (timing.c) */
int corr_sample_drop_pending(void);

/* The HAL the tracking library calls (trk_hal_t), plus the same functions for direct use. */
int corr_read_record(void *ctx, uint8_t c, trk_record_t *rec);
void corr_load(void *ctx, uint8_t c, const trk_load_t *ld);
void corr_commit(void *ctx, uint8_t c, uint32_t carr_fcw, uint32_t code_fcw);
void corr_disable(void *ctx, uint8_t c);

#endif
