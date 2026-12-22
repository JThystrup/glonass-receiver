/* acqmgr.h -- cold-start acquisition as a main-loop state machine over firmware/lib/acq.
 *
 * Per FDMA channel k = -7..6: GNSS_ACQ_SNAPSHOTS capture-buffer snapshots (each a fresh capture of
 * the stream that feeds the correlator, 3 whole 1 ms blocks) are decimated onto the absolute sample
 * grid (acq_decimate appends; the code-Doppler shift between snapshots is applied by the search),
 * then every Doppler bin of +-GNSS_ACQ_FD_MAX_HZ is correlated -- ONE bin per acqmgr_step() call
 * (~10 ms x blocks on the target), so the main loop keeps serving the host protocol between bins --
 * and acq_finish() gives the result.  This is exactly acq_search() split at its bin loop (the same
 * acq_correlate_bin / acq_summarize_bin / acq_finish calls, bit-identical results).
 *
 * Candidates: results with detected_ptm (the CFAR peak-to-mean rule of
 * docs/reference/ACQUISITION_DESIGN.md 6), strongest first.  A false candidate is weeded out by the
 * tracker (pull-in timeout -> LOST).
 *
 * Verification (fresh hand-off): a full sweep takes ~56 s from the flash (XIP: 4 s per k), and the
 * tracker's code phase is propagated from the acquisition's ref_sample with the acquisition Doppler,
 * whose error (up to ~85 Hz measured) drifts the code by err * 511e3 / f_k * age: ~1.2 chips after
 * 56 s, the edge of the DLL pull-in.  So the first GNSS_TRACK_MAX candidates are searched again, one
 * after the other right before the hand-off, each on 2 fresh snapshots over GNSS_ACQ_VERIFY_BINS
 * bins GNSS_ACQ_VERIFY_STEP_HZ apart around its fine Doppler (~0.45 s each); a verified result
 * replaces the sweep's (fresh ref_sample, finer Doppler).  A candidate that fails verification
 * GNSS_ACQ_VERIFY_TRIES times is rejected and the next candidate is verified in its place, until
 * GNSS_TRACK_MAX are verified or the list ends.  acqmgr_take_candidate never hands
 * out a result older than GNSS_ACQ_MAX_AGE_MS (the unverified tail of the list, taken when a channel
 * is freed later): the tracking state overlays the acquisition scratch, so it cannot be re-verified.
 * The block store and the FFT work area are borrowed from the sram union (gnss.c): they are dead
 * once tracking starts.
 */
#ifndef GNSS_ACQMGR_H
#define GNSS_ACQMGR_H

#include <stdint.h>

#include "acq.h"
#include "gnss_cfg.h"

#define ACQMGR_N_K 14

typedef struct {
	acq_result_t res[ACQMGR_N_K];   /* index k + 7 */
	uint8_t searched;               /* channels finished */
	uint8_t n_cand;
	int8_t cand[ACQMGR_N_K];        /* k of each candidate, strongest first */
	uint8_t cand_used[ACQMGR_N_K];  /* handed to a correlator channel already */
	uint32_t passes;                /* completed cold searches */
	/* verification (see above): each candidate handed to a channel is searched again on a FRESH
	 * capture just before the hand-off, over a narrow Doppler window around its first result */
	uint8_t n_verify, verified, verify_failed;
	/* the latest finished result (search or verification) for the $PGLNS,A debug line */
	uint32_t events;                /* bumped per finished result */
	acq_result_t last;
	uint8_t last_flags;             /* ACQ_EV_VERIFY: a verification; ACQ_EV_RETRY: it failed, tried again;
	                                 * ACQ_EV_KEPT: it failed for good -- the candidate is REJECTED */
	uint8_t cand_state[ACQMGR_N_K]; /* ACQ_CAND_* of each candidate (index as cand) */
	uint8_t stale_skipped;          /* candidates dropped at take time for age (GNSS_ACQ_MAX_AGE_MS) */
	uint8_t capture_retries;        /* snapshots started again: not done within ACQ_CAPTURE_TIMEOUT_TICKS */
#if GNSS_BG_SEARCH
	/* the background search (acqmgr_bg_step) */
	int8_t bg_k;                    /* k being searched, 99 = resting (nothing to search / no room) */
	uint32_t bg_searched;           /* k searches finished */
	uint32_t bg_found;              /* verified detections handed to the channel manager */
	uint32_t bg_images;             /* detections dropped as the zero-IF image of a tracked satellite */
	uint32_t bg_steps;              /* steps run */
	uint32_t last_ms[ACQMGR_N_K];   /* gnss.ms when each k was last searched (0 = never) */
	uint32_t est_us[2];             /* longest recent decimation / bin-block step, us */
#endif
} acq_summary_t;

#define ACQ_EV_VERIFY 4u
#define ACQ_EV_KEPT 8u   /* name kept (handoff_truth.py bit 8): verification failed, candidate rejected */
#define ACQ_EV_RETRY 16u
#define ACQ_EV_BG 32u    /* from the background search (the receiver kept tracking) */
enum { ACQ_CAND_SWEEP = 0, ACQ_CAND_VERIFIED = 1, ACQ_CAND_REJECTED = 2 };

extern acq_summary_t acq_summary;

/* Start a full cold search using the given scratch (blocks[GNSS_ACQ_MAX_BLOCKS], one work area). */
void acqmgr_start(acq_block_t *blocks, acq_work_t *work);
/* One bounded step.  Returns 1 while the search runs, 0 when it is complete (candidates ready). */
int acqmgr_step(void);
int acqmgr_busy(void);
int acqmgr_current_k(void); /* channel being searched (for status), 99 when idle */
/* Next unused candidate whose result is at most GNSS_ACQ_MAX_AGE_MS old at sample `now`: fills *r and
 * marks it used (older ones are marked used and skipped); 0 when none is left. */
int acqmgr_take_candidate(acq_result_t *r, uint64_t now);
/* Candidate k back to the unused ones (a channel it was handed to never delivered a record: rx.c
 * silent channels); it is handed off again while its result is still fresh.  Rejected ones stay out. */
void acqmgr_return_candidate(int k);

#if GNSS_REHANDOFF
/* A re-search that keeps the tracked satellites (gnss_cfg.h GNSS_REHANDOFF): sweep only the k in k_mask
 * (bit k + 7; the others' results are not candidates), then verify at most GNSS_TRACK_MAX - reserve
 * candidates (reserve = the channels the re-handed-off satellites take).  An empty mask completes at once. */
void acqmgr_start_partial(acq_block_t *blocks, acq_work_t *work, uint32_t k_mask, unsigned reserve);
#endif

#if GNSS_BG_SEARCH
/* The background search (gnss_cfg.h GNSS_BG_SEARCH), on its own scratch: blocks[GNSS_BG_SNAPSHOTS x 3 or
 * more], a work area and pw_acc[ACQ_N] (a Doppler bin's power summed block by block: one block per step,
 * the same sums as acq_correlate_bin over all blocks).  acqmgr_bg_init when tracking starts (the k the
 * search before covered count as searched now); acqmgr_bg_step once per main-loop pass while tracking:
 * one step -- capture, decimation, one bin of one block, verification -- if its estimate (the longest it
 * took recently, acq_summary.est_us) fits avail_us; k in skip_mask (bit k + 7: the active channels') are
 * not searched, a k under way whose satellite got a channel is dropped.  A verified detection becomes a
 * candidate (acqmgr_take_candidate).  Returns 1 when it ran a step. */
void acqmgr_bg_init(acq_block_t *blocks, acq_work_t *work, uint32_t *pw_acc, uint32_t now_ms);
int acqmgr_bg_step(uint32_t skip_mask, int32_t avail_us, uint32_t now_ms);
#endif

#endif
