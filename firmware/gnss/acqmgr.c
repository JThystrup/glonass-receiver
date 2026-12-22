/* acqmgr.c -- see acqmgr.h. */
#include "acqmgr.h"

#include "hal.h"
#if GNSS_BG_SEARCH
#include "rx.h"
#endif

acq_summary_t acq_summary;

enum { A_IDLE = 0, A_CAPTURE, A_CAPTURE_WAIT, A_BINS, A_DONE };

/* Target cost of one step, reported to the host time model through hal_cost_hint().  MEASURED on the
 * hardware of an earlier development board (XIP from its quad SPI flash, $PGLNS,A timestamps): 4016
 * ms per channel k = 2 decimations + 33 bins x 6 blocks, i.e. ~19.8 ms per (bin, block) and ~47 ms
 * per decimation -- about twice the cycle estimate of docs/reference/ACQUISITION_DESIGN.md section 7
 * (9.7 ms / 23 ms). */
#define ACQ_COST_BIN_BLOCK_US 19800u
#define ACQ_COST_DECIMATE_US 47000u
/* A snapshot (hal_capture_buf_samples(): 65536 samples) takes 3.4 ms of stream.  One not done after
 * this long is started again: a lost start would leave the search waiting for good (found by fault
 * injection). */
#define ACQ_CAPTURE_TIMEOUT_TICKS (HAL_TICK_HZ / 10u)

static struct {
	uint8_t state;
	int8_t k;
	uint8_t snap;
	uint8_t bin;
	uint8_t verifying;   /* 1: the verification pass (acqmgr.h) */
	uint8_t vi;          /* candidate being verified (index into acq_summary.cand) */
	uint8_t vtry;        /* verification attempts of candidate vi so far */
	int32_t vcentre;     /* its window centre (Hz) */
	int n_have;
	uint64_t ref;
	uint32_t cap_t0;     /* hal_ticks() when the pending capture was started */
	acq_block_t *blocks;
	acq_work_t *work;
#if GNSS_REHANDOFF
	uint32_t todo;       /* k still to sweep in this pass (bit k + 7) */
	uint32_t swept;      /* k this pass sweeps: only their results are candidates */
	uint8_t reserve;     /* channels the re-handed-off satellites take (fewer verifications) */
#endif
#if GNSS_BG_SEARCH
	uint8_t blk;         /* block of the current Doppler bin (one per step) */
	uint32_t *pw;        /* that bin's power summed over its blocks so far */
	uint32_t ms;         /* gnss.ms of the current step */
#endif
} a;

void acqmgr_start(acq_block_t *blocks, acq_work_t *work)
{
	unsigned i;
	a.blocks = blocks;
	a.work = work;
	a.k = -7;
	a.snap = 0;
	a.bin = 0;
	a.n_have = 0;
	a.ref = 0;
	a.verifying = 0;
	a.vi = 0;
	a.vtry = 0;
	acq_summary.searched = 0;
	acq_summary.n_cand = 0;
	acq_summary.n_verify = acq_summary.verified = acq_summary.verify_failed = 0;
	for (i = 0; i < ACQMGR_N_K; i++) {
		acq_summary.cand_used[i] = 0;
		acq_summary.cand_state[i] = ACQ_CAND_SWEEP;
	}
	acq_summary.stale_skipped = 0;
#if GNSS_REHANDOFF
	a.todo = a.swept = (1u << ACQMGR_N_K) - 1u;
	a.reserve = 0;
#endif
	a.state = A_CAPTURE;
}

int acqmgr_busy(void) { return a.state != A_IDLE && a.state != A_DONE; }
int acqmgr_current_k(void) { return acqmgr_busy() ? a.k : 99; }

static void publish(const acq_result_t *r, uint8_t flags)
{
	acq_summary.last = *r;
	acq_summary.last_flags = flags;
	acq_summary.events++;
}

/* Start verifying candidate a.vi; 0 when the verification pass is over: GNSS_TRACK_MAX candidates
 * verified (a channel each), or every candidate tried.  A candidate that fails GNSS_ACQ_VERIFY_TRIES
 * times is rejected (never handed off) and the next one is verified in its place. */
static int verify_next(void)
{
#if GNSS_REHANDOFF
	if (acq_summary.verified + a.reserve >= GNSS_TRACK_MAX || a.vi >= acq_summary.n_cand)
		return 0;
#else
	if (acq_summary.verified >= GNSS_TRACK_MAX || a.vi >= acq_summary.n_cand)
		return 0;
#endif
	a.k = acq_summary.cand[a.vi];
	a.vcentre = acq_summary.res[a.k + 7].doppler_fine_hz;
	a.verifying = 1;
	a.snap = 0;
	a.n_have = 0;
	a.state = A_CAPTURE;
	return 1;
}

static void finish_all(void)
{
	/* candidates: detected_ptm, sorted by ptm_q8 (insertion sort, 14 entries) */
	unsigned i, j, n = 0;
	for (i = 0; i < ACQMGR_N_K; i++) {
		const acq_result_t *r = &acq_summary.res[i];
#if GNSS_REHANDOFF
		if (!r->detected_ptm || !((a.swept >> i) & 1u))
			continue;
#else
		if (!r->detected_ptm)
			continue;
#endif
		for (j = n; j > 0 && acq_summary.res[acq_summary.cand[j - 1] + 7].ptm_q8 < r->ptm_q8; j--)
			acq_summary.cand[j] = acq_summary.cand[j - 1];
		acq_summary.cand[j] = (int8_t)r->k;
		n++;
	}
	acq_summary.n_cand = (uint8_t)n;
	a.vi = 0;
	a.vtry = 0;
	if (GNSS_ACQ_VERIFY_BINS > 0 && verify_next())
		return;
	acq_summary.passes++;
	a.state = A_DONE;
}

/* The verification of candidate a.vi is complete: a detection replaces the sweep result (fresh
 * ref_sample, finer Doppler); a failure is retried on new snapshots (GNSS_ACQ_VERIFY_TRIES), then the
 * candidate is REJECTED -- never handed off with its stale sweep result.
 * Returns 1 while more verification follows, 0 when the search is complete. */
static int verify_done(void)
{
	acq_result_t v;
	acq_result_t *r = &acq_summary.res[a.k + 7];
	if (a.n_have > 0) {
		acq_finish(a.work->bins, GNSS_ACQ_VERIFY_BINS, a.blocks, a.n_have, a.k, ACQ_DEFAULT_THRESHOLD_Q8, &v);
		v.ref_sample = a.ref;
	} else {
		v = *r;
		v.detected = v.detected_ptm = 0;
	}
	acq_summary.n_verify++;
	a.vtry++;
	if (v.detected_ptm) {
		*r = v;
		acq_summary.verified++;
		acq_summary.cand_state[a.vi] = ACQ_CAND_VERIFIED;
		publish(&v, ACQ_EV_VERIFY);
		a.vi++;
		a.vtry = 0;
	} else if (a.vtry < GNSS_ACQ_VERIFY_TRIES) {
		publish(&v, ACQ_EV_VERIFY | ACQ_EV_RETRY); /* the same candidate again, on new snapshots */
	} else {
		acq_summary.verify_failed++;
		acq_summary.cand_state[a.vi] = ACQ_CAND_REJECTED;
		acq_summary.cand_used[a.vi] = 1; /* never handed off */
		publish(&v, ACQ_EV_VERIFY | ACQ_EV_KEPT);
		a.vi++;
		a.vtry = 0;
	}
	if (verify_next())
		return 1;
	a.verifying = 0;
	acq_summary.passes++;
	a.state = A_DONE;
	return 0;
}

int acqmgr_step(void)
{
	switch (a.state) {
	case A_CAPTURE:
		hal_capture_start(hal_capture_buf_samples());
		a.cap_t0 = hal_ticks();
		a.state = A_CAPTURE_WAIT;
		return 1;
	case A_CAPTURE_WAIT: {
		uint32_t st = hal_capture_status();
		if (!(st & HAL_CAP_DONE) || (st & HAL_CAP_BUSY)) {
			if (hal_ticks() - a.cap_t0 > ACQ_CAPTURE_TIMEOUT_TICKS) {
				acq_summary.capture_retries++;
				a.state = A_CAPTURE;
			}
			return 1;
		}
		hal_capture_buf_sync();
		a.n_have = acq_decimate(hal_capture_buf(), hal_capture_buf_samples(), hal_capture_start_sample(), a.k,
		                        a.blocks, a.n_have, a.n_have + GNSS_ACQ_BLOCKS_PER_SNAPSHOT, &a.ref);
		hal_cost_hint(ACQ_COST_DECIMATE_US);
		a.snap++;
		if (a.snap < GNSS_ACQ_SNAPSHOTS) {
			a.state = A_CAPTURE;
		} else {
			a.bin = 0;
			a.state = A_BINS;
		}
		return 1;
	}
	case A_BINS: {
		int32_t fd = -GNSS_ACQ_FD_MAX_HZ + (int32_t)a.bin * GNSS_ACQ_FD_STEP_HZ;
		acq_result_t *r = &acq_summary.res[a.k + 7];
		if (a.verifying) {
			fd = a.vcentre + ((int32_t)a.bin - (GNSS_ACQ_VERIFY_BINS - 1) / 2) * GNSS_ACQ_VERIFY_STEP_HZ;
			if (a.n_have > 0) {
				acq_correlate_bin(a.blocks, a.n_have, a.k, fd, a.work);
				acq_summarize_bin(a.work->pw, fd, &a.work->bins[a.bin]);
				hal_cost_hint(ACQ_COST_BIN_BLOCK_US * (uint32_t)a.n_have);
			}
			a.bin++;
			if (a.bin < GNSS_ACQ_VERIFY_BINS)
				return 1;
			return verify_done();
		}
		if (a.n_have > 0) {
			acq_correlate_bin(a.blocks, a.n_have, a.k, fd, a.work);
			acq_summarize_bin(a.work->pw, fd, &a.work->bins[a.bin]);
			hal_cost_hint(ACQ_COST_BIN_BLOCK_US * (uint32_t)a.n_have);
		}
		a.bin++;
		if (a.bin < GNSS_ACQ_N_BINS)
			return 1;
		if (a.n_have > 0) {
			acq_finish(a.work->bins, GNSS_ACQ_N_BINS, a.blocks, a.n_have, a.k, ACQ_DEFAULT_THRESHOLD_Q8, r);
			r->ref_sample = a.ref;
		} else {
			r->k = a.k;
			r->detected = r->detected_ptm = 0;
		}
		acq_summary.searched++;
		publish(r, 0);
#if GNSS_REHANDOFF
		a.todo &= ~(1u << (a.k + 7));
		if (!a.todo) {
			finish_all();
			return a.state == A_DONE ? 0 : 1;
		}
		while (!((a.todo >> (a.k + 7)) & 1u))
			a.k++;
#else
		if (a.k == 6) {
			finish_all();
			return a.state == A_DONE ? 0 : 1;
		}
		a.k++;
#endif
		a.snap = 0;
		a.n_have = 0;
		a.state = A_CAPTURE;
		return 1;
	}
	default:
		return 0;
	}
}

int acqmgr_take_candidate(acq_result_t *r, uint64_t now)
{
	unsigned i;
	for (i = 0; i < acq_summary.n_cand; i++) {
		const acq_result_t *c;
		if (acq_summary.cand_used[i])
			continue;
		acq_summary.cand_used[i] = 1;
		c = &acq_summary.res[acq_summary.cand[i] + 7];
#if GNSS_ACQ_MAX_AGE_MS > 0
		/* The code phase is propagated from ref_sample with the acquisition Doppler; its error (<= ~85 Hz
		 * sweep, ~40 Hz verified) drifts the code 0.013-0.027 chip/s, and the 32-bit propagation
		 * (trk_code_phase_advance) wraps after 2^32 samples = 223.7 s.  An old result (an unverified
		 * candidate: >= ~59 s by the hand-off) is dropped, not handed off; the acquisition scratch is gone
		 * while tracking (sram union), so it cannot be re-verified here -- the all-lost watchdog (gnss.c)
		 * starts a new search. */
		if (now - c->ref_sample > (uint64_t)GNSS_ACQ_MAX_AGE_MS * GNSS_SAMPLES_PER_MS) {
			acq_summary.stale_skipped++;
			continue;
		}
#else
		(void)now;
#endif
		*r = *c;
		return 1;
	}
	return 0;
}

void acqmgr_return_candidate(int k)
{
	unsigned i;
	for (i = 0; i < acq_summary.n_cand; i++)
		if (acq_summary.cand[i] == k && acq_summary.cand_state[i] != ACQ_CAND_REJECTED)
			acq_summary.cand_used[i] = 0;
}

#if GNSS_REHANDOFF
void acqmgr_start_partial(acq_block_t *blocks, acq_work_t *work, uint32_t k_mask, unsigned reserve)
{
	acqmgr_start(blocks, work);
	a.todo = a.swept = k_mask & ((1u << ACQMGR_N_K) - 1u);
	a.reserve = (uint8_t)(reserve < GNSS_TRACK_MAX ? reserve : GNSS_TRACK_MAX);
	if (!a.todo) {
		finish_all(); /* nothing to sweep: no candidate, complete (A_DONE) */
		return;
	}
	a.k = -7;
	while (!((a.todo >> (a.k + 7)) & 1u))
		a.k++;
}
#endif

#if GNSS_BG_SEARCH
enum { E_DEC = 0, E_BIN = 1 };

/* The step just run took hal_ticks() - t0: the estimate follows a longer one at once, a shorter one by 1/8. */
static void bg_note(int e, uint32_t t0)
{
	uint32_t us = (hal_ticks() - t0) / (HAL_TICK_HZ / 1000000u), *est = &acq_summary.est_us[e];
	*est = us >= *est ? us : *est - (*est - us) / 8u;
}

void acqmgr_bg_init(acq_block_t *blocks, acq_work_t *work, uint32_t *pw_acc, uint32_t now_ms)
{
	unsigned i;
	a.blocks = blocks;
	a.work = work;
	a.pw = pw_acc;
	a.state = A_IDLE;
	a.verifying = 0;
	acq_summary.bg_k = 99;
	for (i = 0; i < ACQMGR_N_K; i++) /* the search before tracking covered every k just now */
		acq_summary.last_ms[i] = now_ms;
	if (!acq_summary.est_us[E_DEC]) {
		acq_summary.est_us[E_DEC] = ACQ_COST_DECIMATE_US;
		acq_summary.est_us[E_BIN] = ACQ_COST_BIN_BLOCK_US;
	}
}

/* A verified detection on k waits for a channel. */
static int bg_pending(int k)
{
	unsigned i;
	for (i = 0; i < acq_summary.n_cand; i++)
		if (acq_summary.cand[i] == k && !acq_summary.cand_used[i])
			return 1;
	return 0;
}

/* The next k: not skipped, nothing waiting for it, searched longest ago (ties: the lower k). */
static int bg_pick(uint32_t skip)
{
	int k, best = 99;
	uint32_t best_age = 0;
	for (k = -7; k <= 6; k++) {
		uint32_t age = a.ms - acq_summary.last_ms[k + 7];
		if (((skip >> (k + 7)) & 1u) || bg_pending(k))
			continue;
		if (best == 99 || age > best_age) {
			best = k;
			best_age = age;
		}
	}
	return best;
}

static void bg_cand_add(int k)
{
	unsigned i;
	for (i = 0; i < acq_summary.n_cand && acq_summary.cand[i] != k; i++)
		;
	if (i == acq_summary.n_cand) {
		if (i >= ACQMGR_N_K)
			return;
		acq_summary.cand[i] = (int8_t)k;
		acq_summary.n_cand++;
	}
	acq_summary.cand_used[i] = 0;
	acq_summary.cand_state[i] = ACQ_CAND_VERIFIED;
}

static void bg_new_snapshots(void)
{
	a.snap = 0;
	a.n_have = 0;
	a.state = A_CAPTURE;
}

/* The k (or its verification) has all its bins: the result, then verification, a candidate, or the next k. */
static void bg_k_done(void)
{
	acq_result_t v;
	acq_result_t *r = &acq_summary.res[a.k + 7];
	int image;
	if (a.n_have > 0) {
		acq_finish(a.work->bins, a.verifying ? GNSS_ACQ_VERIFY_BINS : GNSS_ACQ_N_BINS, a.blocks, a.n_have, a.k,
		           ACQ_DEFAULT_THRESHOLD_Q8, &v);
		v.ref_sample = a.ref;
	} else {
		v = *r;
		v.k = a.k;
		v.detected = v.detected_ptm = 0;
	}
	image = v.detected_ptm && rx_is_image(a.k, v.doppler_fine_hz, v.code_phase_fine_q16, v.ref_sample);
	if (image)
		acq_summary.bg_images++;
	if (!a.verifying) {
		acq_summary.last_ms[a.k + 7] = a.ms;
		acq_summary.bg_searched++;
		*r = v;
		publish(r, ACQ_EV_BG);
		if (v.detected_ptm && !image) {
			a.verifying = 1;
			a.vcentre = v.doppler_fine_hz;
			a.vtry = 0;
			bg_new_snapshots();
		} else {
			a.state = A_IDLE;
		}
		return;
	}
	acq_summary.n_verify++;
	a.vtry++;
	if (v.detected_ptm && !image) {
		*r = v;
		acq_summary.verified++;
		acq_summary.bg_found++;
		bg_cand_add(a.k);
		publish(&v, ACQ_EV_VERIFY | ACQ_EV_BG);
		a.state = A_IDLE;
	} else if (!image && a.vtry < GNSS_ACQ_VERIFY_TRIES) {
		publish(&v, ACQ_EV_VERIFY | ACQ_EV_RETRY | ACQ_EV_BG);
		bg_new_snapshots();
	} else {
		acq_summary.verify_failed++;
		publish(&v, ACQ_EV_VERIFY | ACQ_EV_KEPT | ACQ_EV_BG);
		a.state = A_IDLE;
	}
}

/* One block of the current Doppler bin into the bin's power sum (acq_correlate_bin of one block = that
 * block's term of the full call's sum: uint32 adds, so the same sums in any grouping). */
static void bg_bin_block(void)
{
	int32_t fd = a.verifying ? a.vcentre + ((int32_t)a.bin - (GNSS_ACQ_VERIFY_BINS - 1) / 2) * GNSS_ACQ_VERIFY_STEP_HZ
	                         : -GNSS_ACQ_FD_MAX_HZ + (int32_t)a.bin * GNSS_ACQ_FD_STEP_HZ;
	uint32_t i;
	const uint32_t *pw = a.work->pw;
	acq_correlate_bin(&a.blocks[a.blk], 1, a.k, fd, a.work);
	if (a.blk == 0)
		for (i = 0; i < ACQ_N; i++)
			a.pw[i] = pw[i];
	else
		for (i = 0; i < ACQ_N; i++)
			a.pw[i] += pw[i];
	hal_cost_hint(ACQ_COST_BIN_BLOCK_US);
	if (++a.blk < a.n_have)
		return;
	a.blk = 0;
	acq_summarize_bin(a.pw, fd, &a.work->bins[a.bin]);
	if (++a.bin < (a.verifying ? GNSS_ACQ_VERIFY_BINS : GNSS_ACQ_N_BINS))
		return;
	bg_k_done();
}

int acqmgr_bg_step(uint32_t skip_mask, int32_t avail_us, uint32_t now_ms)
{
	uint32_t t0;
	a.ms = now_ms;
	if (a.state == A_IDLE || a.state == A_DONE) {
		int k = bg_pick(skip_mask);
		acq_summary.bg_k = (int8_t)k;
		if (k > 6)
			return 0;
		a.k = (int8_t)k;
		a.verifying = 0;
		a.ref = 0;
		bg_new_snapshots();
	} else if ((skip_mask >> (a.k + 7)) & 1u) {
		a.state = A_IDLE; /* its satellite got a channel meanwhile */
		return 0;
	}
	switch (a.state) {
	case A_CAPTURE:
		hal_capture_start(hal_capture_buf_samples());
		a.cap_t0 = hal_ticks();
		a.state = A_CAPTURE_WAIT;
		acq_summary.bg_steps++;
		return 1;
	case A_CAPTURE_WAIT: {
		uint32_t st = hal_capture_status();
		if (!(st & HAL_CAP_DONE) || (st & HAL_CAP_BUSY)) {
			if (hal_ticks() - a.cap_t0 > ACQ_CAPTURE_TIMEOUT_TICKS) {
				acq_summary.capture_retries++;
				a.state = A_CAPTURE;
			}
			return 0;
		}
		if ((int32_t)acq_summary.est_us[E_DEC] > avail_us)
			return 0; /* the snapshot waits in the capture buffer */
		t0 = hal_ticks();
		hal_capture_buf_sync();
		a.n_have = acq_decimate(hal_capture_buf(), hal_capture_buf_samples(), hal_capture_start_sample(), a.k,
		                        a.blocks, a.n_have, a.n_have + GNSS_ACQ_BLOCKS_PER_SNAPSHOT, &a.ref);
		hal_cost_hint(ACQ_COST_DECIMATE_US);
		bg_note(E_DEC, t0);
		acq_summary.bg_steps++;
		if (++a.snap < GNSS_BG_SNAPSHOTS) {
			a.state = A_CAPTURE;
		} else {
			a.bin = 0;
			a.blk = 0;
			a.state = A_BINS;
		}
		return 1;
	}
	case A_BINS:
		if (a.n_have <= 0) { /* no whole block in the snapshots (not seen): nothing on this k this time */
			bg_k_done();
			return 0;
		}
		if ((int32_t)acq_summary.est_us[E_BIN] > avail_us)
			return 0;
		t0 = hal_ticks();
		bg_bin_block();
		bg_note(E_BIN, t0);
		acq_summary.bg_steps++;
		return 1;
	default:
		a.state = A_IDLE;
		return 0;
	}
}
#endif
