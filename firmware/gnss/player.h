/* player.h -- scenario player (harness build): GLSC file in flash -> virtual front end registers.
 *
 * File format: glonass/scenario.py docstring ("Binary scenario file GLSC").  The player reads only
 * what programs the generator -- sample count, generator channel count, noise flag, seeds, quantiser
 * threshold, the 11-word records and the per-channel symbol bit streams -- and ignores everything
 * else in the file (t0, date, slot, k, C/N0, elevation, azimuth, first_symbol_index).  Its only
 * outputs are VFE register writes (vfe.c) and the counters below; no receiver module reads the
 * file, so the receiver cannot learn anything the RF signal would not tell it.
 *
 * Refill rule and margin (the constants are in gnss_cfg.h):
 *   records  keep VFE_ST_QUEUED >= GNSS_PLAYER_REC_FILL (15 of 16); the file's records come in
 *            10 Hz rounds of n_ch records, so a full FIFO reaches >= 1 round (100 ms) ahead for
 *            n_ch <= 12 and >= 15/(10 n_ch) s in general;
 *   symbols  keep both 16-symbol words of every channel queued: >= 160 ms ahead;
 *   service  player_service() runs every 1 ms from the tick interrupt (at most
 *            GNSS_PLAYER_MAX_RECS_PER_TICK records per call), so the refill margin is >= 99 ms
 *            for records and >= 159 ms for symbols minus the longest interrupt-masked section.
 * The player measures what it achieves: the smallest record lead (apply_at - now at push time),
 * the largest gap between two services, and the VFE's LATE / SYM_OVF / UNDERFLOW flags.
 */
#ifndef GNSS_PLAYER_H
#define GNSS_PLAYER_H

#include <stdint.h>

enum {
	PL_NONE = 0,    /* no valid scenario in flash */
	PL_READY = 1,   /* header valid, stream stopped */
	PL_PRIMED = 2,  /* VFE reset, FIFOs primed, stream stopped (waiting for player_run) */
	PL_RUNNING = 3,
	PL_DONE = 4,    /* n_samples generated: stream stopped */
	PL_STOPPED = 5  /* stopped by command */
};

/* player_open() error codes (negative) */
#define PL_ERR_NO_VFE (-1)
#define PL_ERR_MAGIC (-2)
#define PL_ERR_LENGTH (-3)
#define PL_ERR_FORMAT (-4)
#define PL_ERR_CHANNELS (-5)

typedef struct {
	uint8_t state;
	int8_t error;          /* last player_open() result */
	uint8_t noise_en;
	uint8_t n_ch;
	uint32_t n_samples;    /* scenario length */
	uint32_t n_records, next_record;
	uint32_t symbols_pushed;
	uint64_t last_now;     /* sample index at the last service */
	uint32_t max_gap;      /* largest gap between two services, samples */
	int32_t min_lead;      /* smallest apply_at - now at push time, samples (INT32_MAX: none) */
	uint32_t late_pushes;  /* records pushed with a lead below 16 + SYM_GUARD samples */
	uint32_t vfe_sticky;   /* OR of VFE STATUS sticky bits seen while running */
	uint32_t underflow;    /* OR of per-channel SYM_UFL bits seen while running */
	uint32_t services;
} player_status_t;

extern player_status_t player;

int player_open(void);        /* validate the flash scenario; PL_READY or an error */
/* Stream stopped: configure + SOFT_RESET the VFE and prime its FIFOs from the beginning of the file.
 * The caller resets the correlator between player_prime() and player_run() so that both counters
 * start at sample 0 together. */
int player_prime(void);
void player_run(void);        /* RUN = 1 */
void player_stop(void);       /* RUN = 0, state STOPPED */
void player_service(void);    /* 1 kHz tick: refill, end-of-scenario, flags */
uint32_t player_progress_s(void); /* seconds of scenario generated */

#endif
