/* rx.h -- receiver channels: the 1 kHz correlator service, the ISR -> main-loop hand-offs, the
 * channel manager, navigation-message decoding and the measurement anchors.
 *
 * Per correlator channel c the ISR keeps the running dump index j (records + records lost, from the
 * 16-bit seq), feeds firmware/lib/track (trk_channel_process) and, after the loops, the measurement
 * fit of the current 1 s block (meas_fit_push).  The block closes at the first record whose
 * EPOCH_SAMPLE is past the fix boundary N = k * fs; the closed block is handed to the main loop,
 * which evaluates it at N (meas_fit_solve) for the fix.  Symbols give the (symbol index, dump index)
 * reference that turns a string's first symbol into its anchor dump j_a; complete strings go through
 * a small queue to the main loop, where nav_decode_tx_bits -> nav_decoder_push -> glo_eph_from_raw
 * run and the anchor (j_a, T_a) is set -- exactly the bookkeeping of firmware/host_tests/e2e_chain.py.
 */
#ifndef GNSS_RX_H
#define GNSS_RX_H

#include <stdint.h>

#include "ephemeris.h"
#include "gnss_cfg.h"
#include "meas_fit.h"
#include "navmsg.h"
#include "pvt.h"
#include "track.h"

#if TRK_MAX_CHANNELS != GNSS_MAX_CH
#error "build with -DTRK_MAX_CHANNELS=GNSS_MAX_CH (the tracking manager is sized by it)"
#endif

/* application-side channel state (main loop view) */
enum { CH_IDLE = 0, CH_ACTIVE = 1 };

/* String-1 time of a channel (OPEN_SOURCE_REVIEW B): tk_s is satellite time at symbol `sym` (the first
 * data symbol of a string 1).  A decode is trusted at once only if its parity was clean (Hamming OK or
 * a check-bit error), no tk is held yet and no other channel / the receiver clock disagrees by > 1 s;
 * otherwise it waits as the candidate until a second string 1 agrees with it (tk + symbols / 100).  A
 * decode that agrees with the held tk only re-bases it, so one bad decode never moves a held tk. */
typedef struct {
	uint8_t have;       /* tk_s / sym anchor this channel's strings */
	uint8_t have_cand;  /* an unconfirmed decode waiting for a second one that agrees */
	uint32_t tk_s, sym;
	uint32_t cand_s, cand_sym;
} rx_tk_t;

typedef struct {
	/* ---- written by the ISR (per record) -------------------------------------------------- */
	uint32_t j;              /* running dump index of the last record */
	uint32_t last_epoch;     /* EPOCH_SAMPLE of the last record */
	uint16_t last_seq;
	uint8_t have_seq;
	uint8_t blk_ok;          /* every record of the current block in TRACKING, no seq gap */
	uint32_t boundary;       /* sample (low 32 bits) that closes the current block (tick) */
	/* per-record measurement hand-off: the correlator interrupt queues (j, EPOCH_SAMPLE, CODE_FRAC,
	 * Doppler word, usable); the 1 kHz tick feeds them to meas_fit_push in a batch, so the fit code
	 * runs once per millisecond instead of inside every record's interrupt (I-cache: see README) */
	struct {
		uint32_t j, epoch, frac;
		int32_t dop;
		uint8_t ok;
	} mq[GNSS_MQ_LEN];
	volatile uint8_t mq_head, mq_tail;
	uint8_t mq_overflow;
	meas_fit_t fit;
	int64_t dop_sum;         /* sum of doppler_fcw over the block (carrier LSB) */
	uint32_t dop_n;
	/* symbol reference: symbol sym_idx ended with dump sym_j (so symbol s ends at sym_j + 10 (s - sym_idx)) */
	uint32_t sym_idx, sym_j, sym_first;
	uint8_t have_sym;
	uint8_t gen;             /* bumped at every (re)start: stale queue entries are dropped */
	/* ---- closed block, handed to the main loop (read with interrupts masked) -------------- */
	uint8_t done_valid, done_ok;
	uint32_t done_boundary;
	meas_fit_t done_fit;
	int64_t done_dop_sum;
	uint32_t done_dop_n;
	int32_t done_cn0_cdb;
	/* ---- main loop ---------------------------------------------------------------------- */
	uint8_t state;           /* CH_* */
	int8_t k;
	uint8_t restarts;
	uint8_t was_tracking;    /* reached TRK_TRACKING since the last start (restart-from-loop-state rule) */
	uint8_t have_eph, anchored, anchor_abs; /* anchored/anchor_abs: also cleared by the ISR (re-sync) */
	uint8_t slot;
	rx_tk_t tk;              /* tk.have/have_cand: also cleared by the ISR at a symbol re-sync */
	uint32_t anchor_j;
	double anchor_t;
	uint16_t n_strings, n_erased, n_partial;
	uint32_t start_sample;
	uint32_t seen_j, seen_n; /* silent-channel watch (rx_manage): j when it last moved, the sample then */
	uint16_t dbg_last, dbg_next; /* $PGLNS,D sampling (rx_dbg_records) */
	uint8_t dbg_on;
	nav_decoder_t dec;
	glo_eph_t eph;
	glo_prop_t prop;
} gch_t;

/* The tracking-phase view of the sram union (gnss.c). */
typedef struct {
	trk_manager_t trk;
	gch_t ch[GNSS_MAX_CH];
	pvt_solution_t sol;          /* 2 KiB: only needed while tracking */
	pvt_obs_t obs[GNSS_MAX_CH];
#if GNSS_REHANDOFF
	/* Doppler-rate estimate per channel (rx_manage, main loop): the loop Doppler sampled every
	 * RX_RATE_BASE_S while TRACKING; rate = the change over the last interval.  At the end, so no field the
	 * interrupt touches moves (the D-cache layout of ch[]). */
	struct {
		int32_t ref_mhz;     /* Doppler at sample ref_n */
		uint32_t ref_n;      /* 0 = no reference yet */
		int32_t rate_mhz_s;  /* 0 = unknown */
	} dop[GNSS_MAX_CH];
#endif
} rx_track_t;

/* ---- searching while tracking (gnss_cfg.h GNSS_REHANDOFF / GNSS_NAV_CACHE / GNSS_BG_SEARCH) ---------------
 * What a re-search must not lose lives outside the tracking view (gnss.c places it: the sram union's unused
 * tail on the XIP SoCs, SDRAM on the SDRAM SoCs): the saved state of each TRACKING channel (hint) and the
 * ephemeris per k (nav). */
typedef struct {
	int8_t k;
	uint8_t valid;
	uint8_t pad[2];
	int32_t dop_mhz;     /* loop Doppler at the save */
	int32_t rate_mhz_s;  /* its rate (0 = unknown) */
	uint32_t epoch;      /* the last record's EPOCH_SAMPLE (low 32 bits) ... */
	uint32_t code_frac;  /* ... and the replica code phase there (chip 0, 2^-32 chip) */
} rx_hint_t;

typedef struct {
	int8_t k;
	uint8_t used;
	uint8_t pad[2];
	uint32_t ms;         /* gnss.ms when it was saved */
	nav_eph_raw_t eph;   /* the channel's g->dec.eph (g->eph = glo_eph_from_raw of it) */
} rx_nav_entry_t;

#if GNSS_REHANDOFF || GNSS_NAV_CACHE
typedef struct {
#if GNSS_REHANDOFF
	rx_hint_t hint[GNSS_TRACK_MAX];
#endif
#if GNSS_NAV_CACHE
	rx_nav_entry_t nav[14]; /* index k + 7 */
#endif
} rx_keep_t;
#endif

typedef struct {
	rx_track_t *t;               /* NULL while acquiring (the union holds the acquisition scratch) */
	uint32_t n_hw;               /* correlator channels usable (min(CAPS, GNSS_MAX_CH)) */
	volatile uint32_t active;    /* channels the ISR services (= IRQ_MASK) */
	volatile uint32_t lost;      /* channels that went LOST (set by the ISR, cleared by the manager) */
	uint64_t fix_next;           /* next fix boundary (sample index: k fs, or the UTC second + 1 ms while the
	                              * PPS runs, timing_align) */
	uint32_t strq_drops, isr_records, seq_gaps;
	uint32_t doubles;            /* services that found two records of one channel (both processed) */
	uint32_t late_loads;         /* LOADs whose start_sample had passed when the strobe was written
	                              * (each is redone once with a larger margin): health GH_LATE_LOAD */
	uint32_t tracking_since_ms;  /* for the all-lost watchdog */
	uint32_t code_losses;        /* channels given up by the tracker's code-lock test (TRK_LOST_CODE) */
#if GNSS_REHANDOFF || GNSS_NAV_CACHE
	rx_keep_t *keep;             /* gnss.c's storage (survives the acquisition phase) */
	uint32_t nav_restored;       /* channels started with a cached ephemeris */
#endif
#if GNSS_REHANDOFF
	uint32_t rehandoffs;         /* satellites handed back from their saved state after a re-search */
	uint32_t coarse_n;           /* rx_coarse_save: satellite time coarse_t at sample coarse_n (low 32 bits) */
	double coarse_t;             /* < 0: none */
	uint32_t coarse_ms;          /* gnss.ms of the save */
#endif
} rx_t;

extern rx_t rx;

/* Enter the tracking phase: the union now holds rx_track_t.  now = current sample index. */
void rx_begin(rx_track_t *t, uint32_t n_hw, uint64_t now);
void rx_end(void);   /* stop every channel, IRQ off: back to acquisition */

/* 1 kHz correlator service (interrupt context). */
void rx_isr_service(void);
/* Tick (interrupt context, after the correlator): queued records -> fit blocks, block closing. */
void rx_tick_measure(void);

/* main loop */
int rx_manage(uint64_t now);            /* LOST handling, candidate assignment; returns channels active */
int rx_process_strings(void);           /* decode queued strings; returns strings processed */
int rx_start_from_acq(uint8_t c, uint64_t now); /* next acquisition candidate on channel c */
uint32_t rx_n_tracking(void);
void rx_dbg_records(void);              /* $PGLNS,D: sampled first records of each started channel */
uint32_t rx_n_active(void);
char rx_state_letter(uint8_t c);        /* PGLNS channel state */
int32_t rx_cn0_cdb(uint8_t c);

/* Move the next fix instant and every channel's open block boundary to `next` (timing_align). */
void rx_move_fix_next(uint64_t next);

/* Coarse satellite time at sample n from any absolutely anchored channel (-1 if none). */
double rx_coarse_time(uint32_t n);

/* One string-1 decode (tk_s at symbol sym).  clean: parity OK without a data-bit
 * correction; veto: another channel / the receiver clock disagrees with it by more than 1 s.
 * Returns 1 when t->have now holds this tk (accepted or re-based), 0 when it became the candidate. */
int rx_tk_update(rx_tk_t *t, uint32_t tk_s, uint32_t sym, int clean, int veto);

/* Almanac frequency numbers as heard.  rx_alm_note (before nav_decoder_push of ns) records
 * H_n of an almanac pair (strings 6+7 .. 14+15) received consecutively in a known frame with clean
 * parity and the slot field matching its position; rx_alm_k gives the slot's k when known. */
void rx_alm_note(const nav_decoder_t *d, const nav_string_t *ns);
int rx_alm_k(uint8_t slot, int *k);

/* The tracking layer's symbol callback (interrupt context; exported for the host tests). */
void rx_on_symbol(void *ctx, uint8_t c, const trk_symbol_t *s);

#if GNSS_REHANDOFF || GNSS_NAV_CACHE
void rx_keep_init(rx_keep_t *keep);     /* gnss_init: where hints / nav cache live (zeroed at boot) */
#endif
#if GNSS_REHANDOFF
/* A re-search starts (before rx_end): every TRACKING channel's state into the hints; returns their k set
 * (bit k + 7).  rx_coarse_save keeps one satellite time against the sample counter for the anchors after
 * the hand-off.  rx_coarse_clear (a stream restart) forgets both: they refer to the old sample counter. */
uint32_t rx_save_hints(uint64_t now);
void rx_coarse_save(uint64_t now);
void rx_coarse_clear(void);
/* After rx_begin: each hint younger than GNSS_REHANDOFF_MAX_MS onto a free channel, from its state
 * extrapolated to now (Doppler + rate x t, code phase advanced at the mean Doppler).  Returns how many. */
int rx_rehandoff(uint64_t now);
#endif
#if GNSS_BG_SEARCH
uint32_t rx_active_k_mask(void);       /* bit k + 7 for every active channel */
/* A detection on k (Doppler fd_hz, code phase code_q16 at sample ref) is the zero-IF image of a TRACKING
 * satellite on -k: mirrored Doppler (within GNSS_BG_IMAGE_HZ) and the same code phase (within 2 chips). */
int rx_is_image(int k, int32_t fd_hz, uint32_t code_q16, uint64_t ref);
#endif

#endif
