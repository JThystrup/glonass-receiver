/* gnss.h -- the receiver application: start-up, mode machine, main loop, interrupt entry points.
 *
 *   BOOT     probe the correlator (ID/CAPS), the virtual front end + scenario (harness) or the
 *            MAX2769B configuration and CLKOUT (live); reset the correlator and start the stream
 *            (harness: player_prime -> corr SOFT_RESET + EN -> player_run: both counters from 0);
 *            check that the sample counter runs at 19.2 MHz against the 48 MHz tick.
 *   ACQ      cold search (acqmgr, one Doppler bin per main-loop pass) in the acquisition view of
 *            the sram union; then rx_begin() switches the union to the tracking view and every
 *            correlator channel takes a candidate.
 *   TRACK    1 kHz correlator service in the interrupt (rx_isr_service); in the main loop the
 *            channel manager (LOST -> restart once -> next candidate), string decoding + anchors,
 *            the 1 Hz fix and NMEA; a new cold search when nothing has tracked for 15 s.
 *   STOPPED  harness: playback stopped by command (or the scenario ended): no samples flow.
 *   FAULT    live: the clocks are missing, at boot or later: retried once a second, and the stream restarts (with
 *            the MAX2769B configuration sent again) when they return.
 * NMEA epochs are emitted every second of sample time in every mode (no-fix records until a fix).
 */
#ifndef GNSS_GNSS_H
#define GNSS_GNSS_H

#include <stdint.h>

#include "gnss_cfg.h"

enum { GM_BOOT = 0, GM_ACQ = 1, GM_TRACK = 2, GM_STOPPED = 3, GM_FAULT = 4 };

/* the search statistics below exist in every build that can search while or for tracking (not in the
 * harness images: their block RAM is full) */
#define GNSS_SEARCH_STATS (!GNSS_HARNESS || GNSS_BG_SEARCH || GNSS_REHANDOFF)

/* health bits (sticky since boot; $PGLNS,S and register PR_HEALTH) */
#define GH_DUMP_OVERRUN (1u << 0)
#define GH_SAMPLE_DROP (1u << 1)
#define GH_SEQ_GAP (1u << 2)
#define GH_VFE_LATE (1u << 3)
#define GH_VFE_SYM_OVF (1u << 4)
#define GH_VFE_UNDERFLOW (1u << 5)
#define GH_STRQ_DROP (1u << 6)
#define GH_UART_DROP (1u << 7)
#define GH_COMMIT_SKIP (1u << 8)
#define GH_REC_LEAD (1u << 9)
#define GH_LATE_LOAD (1u << 11)  /* a channel LOAD was written after its start sample (rx.late_loads) */
#define GH_SOC_STREAM (1u << 10) /* SoC stream fault: corr bridge timeout / clk96 CDC drop / live-ADC drop */

/* boot checks (register PR_BOOT_FLAGS) */
#define GB_CORR_OK (1u << 0)
#define GB_VFE_OK (1u << 1)
#define GB_SCENARIO_OK (1u << 2)
#define GB_MAX2769_OK (1u << 3)
#define GB_CLKOUT_OK (1u << 4)
#define GB_SAMPLE_CLOCK_OK (1u << 5)
#define GB_SAMPLE_CLOCK_CHECKED (1u << 6)

typedef struct {
	uint8_t mode;
	uint8_t harness;
	uint32_t boot_flags;
	uint32_t health;
	uint32_t ms;               /* 1 kHz tick count */
	uint32_t cpu_permille;     /* interrupt + main-loop work over the last second */
	uint32_t isr_max_us;       /* longest correlator service, us */
	uint32_t sample_rate_hz;   /* measured sample-counter rate (0 until checked) */
	uint32_t streams;          /* stream (re)starts */
	uint32_t acq_passes;
	uint32_t last_track_ms;    /* tick when some channel was last TRACKING */
#if !GNSS_HARNESS
	uint32_t last_string_ms;   /* tick of the last navigation string that passed its Hamming check */
#endif
#if GNSS_SEARCH_STATS
	uint32_t ch_drops;         /* TRACKING channels stopped for a search (re-search rules, all-lost restart) */
	uint32_t researches;       /* searches started by the no-fix / 2D re-search rules */
	uint32_t research_2d_ms;   /* the 2D rule's interval now (GNSS_REHANDOFF: doubles after a fruitless search) */
	uint32_t bg_permille;      /* background-search CPU over the last second (NOT in cpu_permille) */
	uint32_t bg_late;          /* background-search steps that ended after the fix epoch they had to end before */
#endif
} gnss_state_t;

extern gnss_state_t gnss;

void gnss_init(void);
void gnss_poll(void);        /* one main-loop pass (bounded work) */
void gnss_isr_corr(void);
void gnss_isr_tick(void);
void gnss_isr_uart(void);

/* Scenario control (harness): SCN_STATUS / SCN_START (restart playback from the beginning, cold
 * start) / SCN_STOP.  Returns the player state. */
#define SCN_STATUS 0
#define SCN_START 1
#define SCN_STOP 2
int gnss_scenario_cmd(int op);
uint64_t gnss_sample_now(void);
uint32_t gnss_stream_faults_base(void); /* hal_stream_faults() when the stream last started (proto 0x58) */
#if !GNSS_HARNESS
void gnss_fe_resend(void);   /* send the MAX2769B configuration again (gnss_cfg.h GNSS_FE_RESEND_NOSIG_MS; proto 0x72) */
void gnss_fe_cycle(void);    /* CHIPEN 1 -> 0 -> 1 + the configuration (GNSS_FE_CHIPEN_EVERY; proto 0x77): the carrier reboots */
uint32_t gnss_fe_nosig_count(void); /* no-signal rule firings since boot */
#endif

#endif
