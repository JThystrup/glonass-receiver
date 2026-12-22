/* timing.h -- the receiver's UTC(SU) clock: a clock filter on the sample counter, the PPS output and the
 * NMEA time labels.  Main loop only (XIP flash); nothing here runs in an interrupt.
 *
 * CLOCK FILTER.  The receiver's clock is the sample counter (hub count = correlator g, 19.2 MHz from the
 * front end's TCXO).  Its relation to UTC(SU) is a straight line kept by a two-state Kalman filter in
 * sample-index terms: UTC second ref_s (of UTC day ref_day) falls on sample ref_n + x0 (ref_n an integer,
 * x0 a few samples at most), and fs + x1 samples make one UTC second (x1 = fs x the TCXO's fractional
 * frequency error: +8.1 samples/s at +0.42 ppm).  The state is the sample clock's bias and drift against
 * UTC(SU) in samples; fix.c's receiver clock (t0, its per-epoch rebase, its 1 ms steering) never enters:
 * the filter is fed (epoch sample, UTC(SU) time of that sample) pairs.
 *   Measurements: every PVT solution fix.c accepts -- 3D or height-aided, after RAIM and the plausibility
 *   gate -- gives the GLONASS time of its epoch sample: UTC(SU) = t_GLO + tau_c - 3 h (ICD 5.1, as
 *   nav_report.c), 1-sigma TDOP x 2 sigma_m x max(1, sigma0) / c (the 5 m zenith sigma doubled for the
 *   elevation mix: ~150 ns at TDOP 3 / sigma0 1.5, the noise the live solutions show); and the solved
 *   clock drift (Doppler) measures x1, 1-sigma TDOP x 1 m/s x max(1, sigma0) / c.  Each passes its own
 *   gate: an innovation over 5 sigma (and over 500 ns for the time) is refused, and GNSS_TIME_REJECT_RUN
 *   refusals in a row mean the filter, not the solutions, is wrong: it starts again from the next one.
 *   Process noise: the TCXO as the two-state clock model of Brown & Hwang (white FM + random-walk FM),
 *   Sf = h0 / 2 = 1e-19 s, Sg = 2 pi^2 h_-2 = 3.95e-19 1/s with their compensated-crystal (TCXO) values
 *   h0 = 2e-19, h_-2 = 2e-20 (Allan deviation 5e-10 at 1 s, 1.2e-8 at 1000 s).  Without measurements the
 *   time variance grows by Sf d + Sg d^3 / 3 + d^2 var(x1) over d seconds: a converged filter reaches
 *   10 us after ~15 min of holdover, 100 us after ~70 min.
 *   Valid: after GNSS_TIME_INIT_N accepted solutions, while no stream fault happened since the stream
 *   started (a clk96 CDC / sample drop puts g behind the PPS core's hub count for good -- every predicted
 *   edge would be off by the samples lost, hal.h), and while the predicted 1-sigma error stays <= 100 us
 *   (the NMEA second labels then hold).  A stream restart (fix_reset) starts the filter again.
 * PPS (hal.h, interface v1.1).  While valid, every UTC second S gets an edge at sample
 *   round(ref_n + x0 + (S - ref_s)(fs + x1) + PPS_OFFSET_NS (fs + x1) / 1e9), armed from the main loop:
 *   timing_poll runs at the top of every pass -- before fix_step's solver, which blocks the loop for up to
 *   ~1 s -- and arms the next second as soon as the previous edge fired, with period = round(fs + x1), so
 *   a pass that comes too late still gets the edge from the core's own re-arm (within 0.5 sample per
 *   missed arm).  A filter update re-arms the pending edge when it moved by a sample or more.  OUTPUT_EN
 *   only while valid, enabled (PPS_CFG), the core RUNNING, and the predicted 1-sigma error at the edge
 *   <= PPS_LIMIT_NS; it is switched on only between pulses (a rising pin mid-pulse would be an edge at
 *   the wrong time) and off at once (a stream fault, the limit).
 * NMEA.  While valid, the epoch's UTC time and date come from the filter (holdover epochs included: ZDA,
 *   GGA and RMC keep their time), and with the PPS running the fix instants are moved to
 *   GNSS_EPOCH_ALIGN_SAMPLES after the UTC second (timing_align), so an epoch's time is the second the
 *   preceding edge marked and its sentences go out before the next edge.  ZDA is held back (timing_zda_ok)
 *   when the last edge before it marked another second.
 * TIME-ONLY MEASUREMENTS (fix.c).  A time-only solution from >= 1 satellite at a held position
 *   (registers or survey-in, fix.h) gives the same (sample, UTC time, sigma) measurement through
 *   timing_measure_src with its class: TM_MEAS_FIX (a PVT solution) and TM_MEAS_CHECKED (time-only from >= 2
 *   satellites that passed the consistency test) have the same rights; TM_MEAS_SINGLE (one satellite: nothing
 *   cross-checked it) may start the filter (from TM_NONE, and restart it while initialising) and update it
 *   through the gate, but a run of refused single-satellite measurements never restarts a valid filter --
 *   GNSS_TIME_REJECT_RUN refusals in a row mean "the filter is wrong" only when the refused measurements were
 *   cross-checked; a single satellite (or the held position) gone wrong looks the same and must not steer the
 *   time.  Two refusals in a row switch the PPS off whatever the class.
 *   CORRELATED FLOOR.  sigma_corr_s is the part of sigma_t_s that is the same in every epoch -- for a time-only
 *   solution the held position's error on the lines of sight (pvt_time_t sigma_pos_s): the filter would average
 *   it down as if it were white (host harness, held position 50 m off: 21 ns claimed from 149 ns solutions), so
 *   after an accepted update the time variance p00 is kept >= sigma_corr_s^2.  (A floor on p00 alone keeps P
 *   positive definite.)  PVT solutions pass 0: no floor.
 */
#ifndef GNSS_TIMING_H
#define GNSS_TIMING_H

#include <stdint.h>

#include "nmea.h"

/* time state (register PPS_STATE bits 0..2, $PGLNS,T) */
enum { TM_NONE = 0, TM_INIT = 1, TM_VALID = 2, TM_HOLD = 3, TM_FAULT = 4, TM_EXPIRED = 5 };

/* register PPS_CFG */
#define TM_CFG_ENABLE (1u << 0) /* drive the pin while the time is good */
#define TM_CFG_INVERT (1u << 1) /* the core's INVERT (see the remark in nmea_out.h $PGLNS,T) */
#define TM_CFG_ALIGN (1u << 2)  /* move the fix instants to the UTC second while the PPS runs */
#define TM_CFG_DEFAULT (TM_CFG_ENABLE | TM_CFG_ALIGN)
#define TM_CFG_MASK 0x7u

#define GNSS_TIME_INIT_N 3u        /* accepted solutions before the filter is valid */
#define GNSS_TIME_REJECT_RUN 8u    /* consecutive gate refusals: start again */
#define GNSS_TIME_VALID_MAX_NS 100000u

/* The filter and the scheduler: zeroed at every stream (re)start.  State and covariance are stored as
 * float (block RAM is short on the 48 KiB harness SoCs) and computed in double: |x0| <= 0.5 sample after
 * every re-reference (float: 3e-8 sample), x1 ~ 10 samples/s (5e-7 samples/s: 0.1 ns after an hour). */
typedef struct {
	uint64_t ref_n;      /* sample index of UTC second ref_s, integer part (x0 the rest) */
	uint64_t core_target; /* the edge the core holds: ours, or last + period after an edge */
	float x0, x1;        /* samples; fs + x1 = samples per UTC second */
	float p00, p01, p11; /* covariance: samples^2, samples^2 / s, (samples / s)^2 */
	uint32_t ref_s;      /* UTC second of day of the reference (the last measured second) */
	int32_t ref_day;     /* its UTC day (days since 1996-01-01), GLO_DAY_UNKNOWN */
	uint32_t period;     /* period armed with it */
	uint32_t fired;      /* the core's FIRED count at the last poll */
	uint32_t unc_ns;     /* predicted 1-sigma error at the last epoch / armed edge (register TIME_UNC_NS) */
	uint8_t state;       /* TM_NONE / TM_INIT / TM_VALID (TM_HOLD / TM_FAULT / TM_EXPIRED are derived) */
	uint8_t n_acc;       /* accepted measurements since (re)initialisation */
	uint8_t rej_run;     /* consecutive time-gate refusals */
	uint8_t fault;       /* a stream fault since the stream started */
	uint8_t out_on;      /* OUTPUT_EN as written */
	uint8_t late_seen;   /* the LATE of the current arm is counted */
	uint8_t retarget;    /* the filter / offset changed: recompute the pending edge */
	uint8_t has_target;  /* core_target is ours (armed in this stream) */
} timing_t;

/* Configuration and counters: kept across stream restarts (counters since boot). */
typedef struct {
	uint32_t cfg;        /* TM_CFG_* */
	int32_t offset_ns;   /* PPS_OFFSET_NS */
	uint32_t limit_ns;   /* PPS_LIMIT_NS */
	uint32_t edges;      /* edges produced with the output on */
	uint32_t lates;      /* arms the core refused as LATE */
	uint32_t rejects;    /* solutions the time gate refused */
} timing_cfg_t;

extern timing_t tm;
extern timing_cfg_t tm_cfg;

void timing_reset(void); /* new stream (fix_reset): filter and scheduler forgotten, output off */
/* One measurement: UTC(SU) of epoch sample n from a solution's GLONASS time glo_sod of GLONASS day
 * glo_day (GLO_DAY_UNKNOWN allowed), tau_c (s), 1-sigma sigma_t_s; drift (s/s, 1-sigma sigma_d) when
 * has_drift.  Returns 1 if the time was accepted. */
int timing_measure(uint64_t n, double glo_sod, int32_t glo_day, double tau_c, double sigma_t_s, int has_drift,
                   double drift, double sigma_d);
/* measurement classes (above, TIME-ONLY MEASUREMENTS); timing_measure is TM_MEAS_FIX */
enum { TM_MEAS_FIX = 0, TM_MEAS_CHECKED = 1, TM_MEAS_SINGLE = 2 };
int timing_measure_src(uint64_t n, double glo_sod, int32_t glo_day, double tau_c, double sigma_t_s, int has_drift,
                       double drift, double sigma_d, double sigma_corr_s, int cls);
void timing_stream_fault(void);          /* health_update saw a sample drop / SoC stream fault */
/* Every main-loop pass: fault watch, the PPS scheduler, OUTPUT_EN.  now = the pass's plausible sample
 * counter, streaming = 0 when there is none (no stream: output off). */
void timing_poll(uint64_t now, int streaming);
/* After an epoch: move the next fix instant to the UTC second + GNSS_EPOCH_ALIGN_SAMPLES (PPS running). */
void timing_align(uint64_t now);
int timing_valid(void);                  /* labels and edges may be used */
/* The epoch record's UTC time / date from the filter for epoch sample n.  Returns 0 while the filter is not valid
 * (the epoch keeps the solution's time). */
typedef struct {
	uint32_t utc_cs;   /* UTC, centiseconds of day */
	uint16_t year;
	uint8_t month, day;
	uint8_t has_date;  /* the filter knows the day */
} timing_label_t;
int timing_label_get(uint64_t n, timing_label_t *l);
/* 0 when the PPS runs and its last edge did not mark the second of epoch n (ZDA held back). */
int timing_zda_ok(uint64_t n);
/* registers */
uint32_t timing_state_reg(void);
uint32_t timing_unc_reg(void);
void timing_set_cfg(uint32_t v);
void timing_set_offset(int32_t ns);
void timing_set_limit(uint32_t ns);
/* $PGLNS,T fields */
typedef struct {
	char state, pps;         /* N I V H F E / - O A D X */
	uint8_t has_clock;       /* bias / drift known */
	uint32_t unc_ns;         /* capped */
	int32_t bias_ns;         /* the UTC second's place in the counter's nominal second, (-5e8, 5e8] */
	int32_t drift_ppt;       /* 1e-12 s/s */
	uint32_t holdover_s;
} timing_report_t;
void timing_report(timing_report_t *r);

#endif
