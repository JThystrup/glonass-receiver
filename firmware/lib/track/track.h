/* track.h -- per-channel GLONASS L1OF tracking for the soft CPU (C99, integer-only hot path).
 *
 * Mirror of glonass/track.py (the verified Python reference) on the epoch records of the FPGA
 * correlator described in docs/reference/CORRELATOR_SPEC.md and modelled by glonass/correlator_model.py.
 * One call to trk_channel_process() per 1 ms record does, in this order:
 *
 *   discriminators   Costas atan(Q_P/I_P); two-quadrant FLL atan(cross/dot) of consecutive prompts
 *                    (the phase advance per dump, rad); normalised early-minus-late envelope
 *                    (1 - d/2)(|E| - |L|)/(|E| + |L|) in chips
 *   lock detectors   phase-lock metric sum(I^2 - Q^2)/sum(I^2 + Q^2) over a 20-dump ring; M2M4
 *                    C/N0 over 100-dump blocks; false-frequency-lock test on consecutive prompts;
 *                    code-lock test (prompt against early/late power) on the same blocks
 *   carrier loop     2nd-order PLL + 1st-order FLL assist (Kaplan & Hegarty 2nd ed. Fig. 5.20a):
 *                    vel += K_int ep + K_fll dphi ; w = (vel + vel_prev)/2 + K_prop ep
 *                    with the state in carrier-NCO LSB (fs/2^32 Hz) and 16 fractional bits
 *   code loop        carrier-aided 1st-order DLL: code_fcw = nominal + doppler * 511000/f_k
 *                    + K_dll * e_code, in code-NCO LSB with 8 fractional bits
 *   NCO words        carr_fcw / code_fcw for the shadow registers (committed at the next dump, in
 *                    effect two periods later -- the loops assume exactly this latency)
 *   nav symbols      trk_nav (symbol sync, 10 ms symbols, time marks, bits) on the prompt arms
 *   state machine    HANDOFF -> PULLIN -> TRACKING, PROBE for the +-500 Hz false lock, LOST
 *                    (pull-in timeout, or the code-lock test failing while TRACKING)
 *
 * Code-lock test.  The phase-lock detector only says that the carrier loop holds a steady
 * phasor -- an in-band CW does that too: wiped off by the replica code it leaves the code's
 * 1 kHz spectral lines, the loop locks onto the nearest one (found by fault injection: C/N0
 * 51 dB-Hz, Doppler dragged -1719 -> -1000 Hz, the code free-running on carrier aiding, an 818 m
 * fix).  A CW line has the same magnitude at every code offset, so |E| = |P| = |L|, while a
 * code-locked signal has |E| = |L| = (1 - d/2) |P| (0.75 for d = 0.5 chip).  Per C/N0 block:
 *     g = (S2 - SEL) / (n Ps),   S2 = sum |P|^2,  SEL = sum (|E|^2 + |L|^2) / 2,
 * n Ps the block's M2M4 signal power (noise enters S2 and SEL alike and cancels): g = 1 - (1 -
 * d/2)^2 = 0.44 for a centred replica (0.29 at 0.1 chip off), 0 for a CW or for noise.  Decided
 * only when the block's C/N0 >= code_lock_min_cdb (35 dB-Hz: there sigma(g) < 0.05, so a
 * locked code passes the threshold 0.15 by > 5 sigma).  code_lock_blocks consecutive failing
 * blocks while TRACKING are a failure: the first one only re-runs pull-in (the wide DLL pulls a
 * transient code error back -- the commits held for 300 ms drift the replica 0.2 chip, fault
 * case aided_faults_3sat), a second one within TRK_CODE_STRIKE_BLOCKS decided good blocks ->
 * LOST with lost_reason TRK_LOST_CODE (re-acquire: the loop state is the interferer's; a CW line
 * or a zero-IF image -- mirrored carrier Doppler, true code Doppler: the 1 Hz DLL lags ~0.3 chip
 * -- fails again right after the re-lock).  Measured on the correlator model (tests/test_fw_track.py TestCodeLock):
 * locked 0.36..0.52 at 36-45 dB-Hz, CW-captured -0.01..+0.04.
 *
 * Records are indexed by the correlator's 16-bit `seq`: a gap (a mailbox record overwritten
 * before it was read) is counted in ch->seq_gaps, advances the dump index and the nav decoder by
 * the number of lost dumps (trk_nav_skip), and skips the FLL for that epoch.
 *
 * Arithmetic and overflow (details in README.md): accumulators are 24-bit (|acc| <= 21 * 32768 *
 * n_epochs by the correlator's FCW clamp; the loops run on 1 ms dumps, |acc| < 2^20); products
 * of two accumulators fit int64 with > 20 bits to spare; angles/chips are Q29 (|x| <= pi);
 * gains are Q16 (<= 32767 LSB per rad -- PLL bandwidth <= 60 Hz, FLL <= 100 Hz, DLL <= 35 Hz);
 * the carrier state |vel| <= fs/2 in LSB * 2^16 < 2^47; every product gain * angle < 2^57.
 * Doubles are not used anywhere.  float (single) is used only when a configuration is
 * converted into integer gains (trk_gains_from_bw), never per epoch.
 *
 * Cost on the target (rv32im -Os, VexRiscv 48 MHz, measured with firmware/host_tests/rv32sim.py
 * over a 1.3 s window with the 4 KiB direct-mapped I- and D-caches modelled; numbers in
 * firmware/lib/track/README.md "Cost on the target"): the per-epoch path is in TRK_HOT functions (< 4 KiB together,
 * to be linked contiguously into block RAM); the rare work (C/N0 block close every 100 ms,
 * false-lock test every 200 ms, probe, time-mark handling, string decode spread over 9 dumps)
 * is TRK_COLD and out of line so it does not sit in the hot working set.
 */
#ifndef TRK_TRACK_H
#define TRK_TRACK_H

#include <stdint.h>

#include "trk_math.h"
#include "trk_nav.h"
#include "trk_nco.h"

#ifndef TRK_MAX_CHANNELS
#define TRK_MAX_CHANNELS 15 /* CORR_CAPS: 3 engines x 5 slots */
#endif
#define TRK_PLD_WINDOW 20 /* dumps in the phase-lock detector ring (TrackConfig.pld_window_ms) */

#define TRK_FLAG_FIRST 0x1  /* record flags (CORRELATOR_SPEC.md section 7.3) */
#define TRK_FLAG_COMMIT 0x2
#define TRK_RECORD_WORDS 16

/* ---- the correlator interface --------------------------------------------------------------- */

typedef struct {
	uint16_t seq;
	uint8_t n_epochs, flags;
	int32_t ei, eq, pi, pq, li, lq;
	uint32_t epoch_sample; /* first sample of the next period (the code epoch) */
	uint32_t code_frac;    /* replica code phase at epoch_sample, 2^-32 chip (prompt chip is 0) */
	uint32_t carr_phase;
	uint32_t n_samples;
	uint32_t carr_fcw, code_fcw; /* words in effect for this period */
} trk_record_t;

/* Parse the 16-word mailbox record; 0 if the seqlock check (w[0] >> 16 == w[15]) fails. */
int trk_record_from_words(const uint32_t w[TRK_RECORD_WORDS], trk_record_t *rec);

typedef struct {
	uint32_t carr_phase, carr_fcw, code_chip, code_frac, code_fcw, half_spacing, dump_epochs,
	    start_sample;
} trk_load_t;

/* HAL: everything the tracker needs from the SoC, as callbacks so the same code runs on the
 * target (CSR accesses) and on the host (queues in a test harness). */
typedef struct {
	void *ctx;
	int (*read_record)(void *ctx, uint8_t ch, trk_record_t *rec); /* 1 = a new record was read */
	void (*load)(void *ctx, uint8_t ch, const trk_load_t *ld);    /* LD_* words + LOAD strobe */
	void (*commit)(void *ctx, uint8_t ch, uint32_t carr_fcw, uint32_t code_fcw); /* SH_* + COMMIT_REQ */
	void (*disable)(void *ctx, uint8_t ch);
	/* optional (may be NULL) */
	void (*on_symbol)(void *ctx, uint8_t ch, const trk_symbol_t *s);
	void (*on_mark)(void *ctx, uint8_t ch, const trk_mark_t *m); /* time mark = string boundary */
	void (*on_string)(void *ctx, uint8_t ch, const trk_string_t *s);
	void (*on_state)(void *ctx, uint8_t ch, uint8_t from, uint8_t to);
} trk_hal_t;

/* ---- configuration -------------------------------------------------------------------------- */

typedef struct {
	/* loop bandwidths (Hz) -- TrackConfig */
	float pll_bw_hz, pll_bw_pullin_hz, fll_bw_hz, dll_bw_hz, dll_bw_pullin_hz;
	uint32_t el_spacing_q16; /* early-late spacing in chips, Q16 (0.5 chip = 32768) */
	uint16_t pullin_min_ms;  /* 100: earliest lock declaration */
	int32_t pld_lock_q15;    /* 0.6 -> 19661 */
	int32_t pld_unlock_q15;  /* 0.3 -> 9830 */
	uint8_t unlock_ms;       /* 50 dumps below pld_unlock -> back to pull-in */
	uint8_t cn0_window_ms;   /* 100: C/N0 block length (<= 128) */
	uint16_t false_lock_check_ms; /* 200 */
	uint16_t false_lock_step_mhz; /* 500 Hz = 1/(2T): the Costas/FLL alias (milli-Hz / 1000) */
	uint8_t probe_dumps;          /* 20 per candidate (1..255) */
	uint16_t pullin_timeout_ms;   /* pull-in longer than this -> LOST (needs re-acquisition) */
	int32_t code_lock_q15;        /* code-lock test threshold on g (0.15 -> 4915) */
	int32_t code_lock_min_cdb;    /* the test decides only at block C/N0 >= this (3500) */
	uint8_t code_lock_blocks;     /* failing blocks in a row while TRACKING -> LOST (2; 0 = off) */
	trk_nav_cfg_t nav;
} trk_config_t;

void trk_config_default(trk_config_t *cfg);

/* Integer loop gains for one bandwidth set (Q16 NCO-LSB per rad / per chip). */
typedef struct {
	int32_t k_int;  /* T w0p^2 / 2pi * 2^32/fs      (PLL integrator, per rad of phase error) */
	int32_t k_fll;  /* w0f / 2pi * 2^32/fs          (FLL, per rad of phase advance per dump) */
	int32_t k_prop; /* a2 w0p / 2pi * 2^32/fs       (PLL proportional) */
	int32_t k_dll;  /* B_dll/0.25 * 2^32/fs         (per chip) */
} trk_gains_t;

/* Kaplan Table 5.6: w0p = B/0.53 (2nd order, a2 = 1.414), w0f = B/0.25, DLL 1st order B/0.25.
 * Single precision only; called at configuration time. */
void trk_gains_from_bw(trk_gains_t *g, float pll_bw_hz, float fll_bw_hz, float dll_bw_hz,
                       float t_s, uint32_t fs_hz);

/* ---- channel state -------------------------------------------------------------------------- */

enum trk_state {
	TRK_IDLE = 0,
	TRK_HANDOFF,  /* LOAD issued, waiting for the first (partial) record */
	TRK_PULLIN,   /* FLL-assisted PLL, wide DLL */
	TRK_PROBE,    /* false-lock probe of f +- 500 Hz */
	TRK_TRACKING, /* phase locked, narrow loops, FLL off */
	TRK_LOST      /* gave up: channel disabled, re-acquisition needed */
};

#define TRK_CODE_STRIKE_BLOCKS 20 /* code-lock: a first failure re-runs pull-in, a second one within this
                                     many decided good blocks gives the channel up (header notes) */
#define TRK_LOST_PULLIN 1 /* lost_reason: pull-in timeout */
#define TRK_LOST_CODE 2   /* lost_reason: carrier locked, code not (code-lock test, e.g. an in-band CW) */

typedef struct {
	int8_t k;                       /* FDMA channel -7..6 */
	int32_t doppler_mhz;            /* Doppler estimate, milli-Hz */
	uint64_t code_phase_q32;        /* code phase (chips * 2^32) of the signal at ref_sample */
	uint32_t ref_sample;            /* global sample index the phase refers to */
	uint32_t start_sample;          /* first sample to integrate (>= ref_sample) */
	uint32_t carr_phase;            /* initial carrier NCO phase word (0 is fine) */
} trk_init_t;

/* Field order = D-cache order: everything the common epoch touches comes first (about 200 B,
 * 7 lines), then the phase-lock ring (one line touched per epoch as the head advances), then the
 * rarely used probe state, then the nav decoder (its own hot head first, the 400 B symbol
 * history last). */
typedef struct {
	/* identity and flags */
	uint8_t state, idx, locked, pullin;
	int8_t k;
	uint8_t skip_fll, prev_valid, have_seq;
	uint8_t ring_head, ring_n, cn0_n;
	uint8_t lost_reason; /* TRK_LOST_PULLIN, TRK_LOST_CODE */
	uint16_t last_seq;   /* seq of the last record processed */
	uint16_t seq_gaps;   /* records the correlator produced but the CPU never saw (saturating) */
	int32_t f_if_fcw;    /* f_k - f_center in carrier LSB */
	uint32_t aid_q32;    /* 511000 * 2^32 / f_k */
	/* carrier loop */
	int64_t vel_q16, w_q16;
	int32_t doppler_fcw; /* NCO command minus f_if, carrier LSB */
	int32_t prev_pi, prev_pq;
	uint32_t el_acc;     /* sum over the C/N0 block of (|E|^2 + |L|^2) / 2^10 (code-lock test; it
	                        fills padding: see the note on the layout below) */
	/* phase-lock sums and C/N0 accumulators */
	int64_t s_diff, s_sum;
	int64_t m2_acc, m4_acc;
	int32_t pld_q15;
	int32_t cn0_cdb; /* centi-dB-Hz; INT32_MIN = not yet estimated */
	/* lock state machine */
	uint32_t n_dumps, pullin_dumps;
	uint16_t lock_run, unlock_run, since_check;
	uint16_t false_locks;
	/* outputs of the last epoch */
	uint32_t carr_fcw_cmd, code_fcw_cmd;
	uint32_t epoch_sample, code_frac; /* the last record's code epoch and replica phase there */
	int32_t ep_q29, dphi_q29, de_q29;
	/* phase-lock ring */
	int32_t ring_i[TRK_PLD_WINDOW], ring_q[TRK_PLD_WINDOW];
	/* probe (cold) */
	uint8_t probe_i;
	uint8_t code_bad; /* consecutive decided code-lock blocks with g < code_lock_q15 while TRACKING */
	int16_t probe_n;
	int32_t probe_f[2];
	uint64_t probe_acc, probe_pow0;
	/* the last C/N0 block's code-lock numbers, g = code_d / code_n (written at the block close).  Mind
	 * the layout when a field is added: the 4 KiB direct-mapped D-cache is sensitive to where the hot
	 * fields sit (which is why code_bad and el_acc fill padding), and block RAM is short on the
	 * 48 KiB SoCs */
	int32_t code_d;   /* (S2 - SEL) / 2^s, saturated to int32 */
	uint32_t code_n;  /* n Ps / 2^s (0 when M2M4 saw no signal) */
	trk_nav_t nav;
	uint8_t code_strikes; /* decided good blocks left in which a second code-lock failure gives the channel up
	                         (cold, at the end: no hot field moves) */
} trk_channel_t;

typedef struct {
	trk_config_t cfg;
	trk_gains_t g_pullin, g_track;
	uint32_t fs_hz, f_center_hz;
	uint32_t half_spacing;
	int32_t dll_scale_q29; /* 1 - d/2 */
	int32_t step_fcw;      /* false-lock step in carrier LSB */
	int64_t code_nominal_q8;
	const trk_hal_t *hal;
	trk_nav_sink_t nav_sink; /* the HAL's symbol/mark/string callbacks, built once */
	uint32_t active;         /* bit c: channel c is not IDLE/LOST (the service loop reads only
	                            this word instead of 15 channel states = 15 D-cache lines) */
	trk_channel_t ch[TRK_MAX_CHANNELS];
} trk_manager_t;

/* ---- API ------------------------------------------------------------------------------------ */

int trk_manager_init(trk_manager_t *m, const trk_config_t *cfg, uint32_t fs_hz,
                     uint32_t f_center_hz, const trk_hal_t *hal);

/* LOAD words for an acquisition result (also used by trk_channel_start). */
void trk_load_words(const trk_manager_t *m, const trk_init_t *init, trk_load_t *ld);

/* Start tracking channel `c` from an acquisition result: computes the LOAD words, resets the
 * loops, calls hal->load and enters HANDOFF. Returns 0, or -1 for a bad channel / k. */
int trk_channel_start(trk_manager_t *m, uint8_t c, const trk_init_t *init);
/* Stop (hal->disable) and return to IDLE. */
void trk_channel_stop(trk_manager_t *m, uint8_t c);

/* The per-epoch update on one record (pure: no HAL calls except the nav callbacks and
 * on_state). Afterwards ch->carr_fcw_cmd / code_fcw_cmd hold the words to commit. */
void trk_channel_process(trk_manager_t *m, uint8_t c, const trk_record_t *rec);

/* Poll the HAL for new records on every active channel, process them and commit the NCO words;
 * disables channels that went LOST. Returns the number of records processed. */
int trk_manager_service(trk_manager_t *m);

/* Bit c set for every channel in TRK_LOST (the re-acquisition trigger for the channel manager). */
uint32_t trk_manager_lost_mask(const trk_manager_t *m);

/* Convenience: current Doppler estimate in milli-Hz. */
int32_t trk_channel_doppler_mhz(const trk_manager_t *m, uint8_t c);

#endif
