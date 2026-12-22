/* fix.h -- the 1 Hz measurement epoch: closed fit blocks -> transmit times -> the position engine -> NMEA.
 *
 * Fix instants are the sample grid N = k * fs (rx.fix_next) -- while a PPS runs, moved to 1 ms after the
 * UTC second (timing.h timing_align).  At N every usable channel (TRACKING for
 * the whole block, ephemeris decoded, anchored) gives t_sv(N) = meas_fit_solve(block, N, j_a, T_a), and the
 * Doppler for the velocity is the block mean of the tracker's NCO Doppler.  The position engine
 * (firmware/lib/engine/engine.h) takes these: the first fix initialises the receiver clock (pvt_rx_time_init:
 * t_sv_max + 68 ms) and runs the reference solver pvt_solve; later fixes run pvt_solve_prop (one RK4 step per
 * satellite, warm start from the last fix, skip_coarse) and steer the clock when |bias| > 1 ms; nav_report_fix
 * makes the NMEA record (UTC = GLONASS - 3 h + tau_c from string 5, MSL = h - EGM96 N, rx_day rule of
 * nav_report.h).  This file is the engine's platform side: the measurements, the clock filter's part of the
 * epoch (timing.h), the engine_hook_* functions, and the registers' way to the engine.
 */
#ifndef GNSS_FIX_H
#define GNSS_FIX_H

#include <limits.h>
#include <stdint.h>

#include "engine.h"

/* The last epoch as the rest of the firmware sees it (registers, LED, $PGLNS lines, the coarse receiver time).
 * (fields grouped by size: no padding -- block RAM is short on the 48 KiB harness SoCs) */
typedef struct {
	uint64_t last_epoch_sample;
	uint64_t first_fix_sample; /* 0: none yet */
	uint32_t epochs;         /* NMEA epochs emitted */
	uint32_t fixes;          /* epochs with a valid fix (3D, or height-aided 2D) */
	uint32_t fixes_2d;       /* of those, height-aided */
	int32_t lat_e7, lon_e7, alt_msl_cm, geoid_cm; /* last fix */
	/* wall time of the last epoch's parts in hal_ticks (sys clock; interrupts included), for the
	 * $PGLNS,P profile line: form_measurements, the PVT solver, nav_report_fix */
	uint32_t t_meas, t_pvt, t_report;
	uint32_t rejects;        /* solutions refused by the plausibility gate (total) */
	uint16_t pdop_x100;
	uint8_t valid;           /* the last epoch had a fix (a time-only epoch is not one: GGA quality 7) */
	uint8_t fix_type;        /* the last epoch's GSA fix type: 1 none, 2 2D, 3 3D */
	uint8_t last_status;     /* PVT_* of the last solve (255: not enough measurements) */
	uint8_t last_n_obs, last_n_used;
	uint8_t last_iter;
	uint8_t ts, ts_n;        /* the last epoch's time source (TS_*, engine.h) and satellites of its time-only solution */
} fix_state_t;

extern fix_state_t fix;

/* Height aiding: register 0x59 ALT_HOLD_CM (engine.h).  Survives fix_reset. */
#define FIX_ALT_HOLD_NONE ENGINE_ALT_HOLD_NONE
int32_t fix_alt_hold(void);
void fix_set_alt_hold(int32_t cm);

/* The held position and time-only epochs (engine.h): the registers POS_* / TIME_SRC* (proto.h). */
void fix_hold_stage(int i, int32_t v);  /* 0 lat e7, 1 lon e7, 2 height cm */
void fix_hold_commit(uint32_t sigma_cm); /* POS_SIGMA_CM: the staged position with this 1-sigma (0: ignored) */
void fix_hold_clear(void);              /* forget the held position (a survey starts again) */
void fix_hold_set_cfg(uint32_t v);      /* TIME_SRC_CFG */
int32_t fix_hold_reg(int i);            /* the held position: 0 lat e7, 1 lon e7, 2 height cm (INT32_MIN: none) */
uint32_t fix_hold_sigma_reg(void);      /* register POS_SIGMA_CM */
uint32_t fix_hold_state_reg(void);      /* register POS_STATE */
uint32_t fix_hold_cfg(void);            /* register TIME_SRC_CFG */
uint32_t fix_time_only_count(void);     /* register TIME_ONLY_COUNT */
uint32_t fix_time_src_reg(void);        /* register TIME_SRC */

/* The STM32 engine's navigation filter (engine.h): registers NAV_MODEL / KF_STATUS (proto.h); 0 with the engine
 * here. */
uint32_t fix_nav_model(void);
void fix_set_nav_model(uint32_t v);
uint32_t fix_kf_status(void);

void fix_reset(void);        /* new stream: clock, day, warm start forgotten */
/* Runs the epoch at rx.fix_next once it is due.  Returns 1 when the engine holds a new epoch record
 * (nmea_out_epoch writes it). */
int fix_step(uint64_t now);
double fix_coarse_rx_time(uint32_t n); /* receiver clock at sample n after the first fix, else -1 */

/* The position engine on the STM32 (gnss_cfg.h GNSS_ENGINE 1 / 2): what it keeps follows the receiver's.  No-ops
 * with the engine here. */
void fix_eph_changed(uint32_t c);   /* channel c's ephemeris changed or went (its propagator restarts) */
void fix_nmea_cfg_changed(void);    /* register NMEA_CFG written */
uint32_t fix_engine_reg(int which); /* 0 alive | state << 1, 1 messages in, 2 dropped out, 3 lost epochs,
                                       4 shadow epochs compared, 5 shadow mismatches REQ | OUT << 16 */

#endif
