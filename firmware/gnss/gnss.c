/* gnss.c -- see gnss.h. */
#include "gnss.h"

#include <stddef.h>

#include "acqmgr.h"
#include "corr.h"
#include "fix.h"
#include "gnss_cfg.h"
#include "hal.h"
#include "led_status.h"
#include "nmea_out.h"
#include "player.h"
#include "proto.h"
#include "rx.h"
#include "timing.h"
#include "uart.h"
#include "update.h"
#include "vfe.h"

gnss_state_t gnss;

/* ---- the sram union: acquisition scratch XOR tracking state ----------------------------------- */
typedef struct {
	acq_block_t blocks[GNSS_ACQ_MAX_BLOCKS];
	acq_work_t work;
} acq_scratch_t;

#if GNSS_BG_SEARCH
/* The SDRAM SoCs (gnss_cfg.h GNSS_BG_SEARCH): ONE acquisition scratch for the cold and the background search,
 * with the bin power sum and the nav cache, in SDRAM (.sdram_bss, linker_sdram.ld: behind the image, before the
 * capture area; not zeroed at boot -- the scratch is written before it is read, gnss_init clears the cache);
 * the sram union keeps only the tracking state.  The host build: plain .bss. */
#define BG_BLOCKS (GNSS_BG_SNAPSHOTS * GNSS_ACQ_BLOCKS_PER_SNAPSHOT > GNSS_ACQ_MAX_BLOCKS \
                       ? GNSS_BG_SNAPSHOTS * GNSS_ACQ_BLOCKS_PER_SNAPSHOT : GNSS_ACQ_MAX_BLOCKS)
#if defined(__riscv) && GNSS_SDRAM
#define GNSS_SDRAM_BSS __attribute__((section(".sdram_bss")))
#else
#define GNSS_SDRAM_BSS
#endif
static struct {
	acq_block_t blocks[BG_BLOCKS];
	acq_work_t work;
	uint32_t pw[ACQ_N];
#if GNSS_NAV_CACHE
	rx_keep_t keep;
#endif
} bg_scratch GNSS_SDRAM_BSS;

static union {
	rx_track_t trk;
} work_union;
#define ACQ_BLOCKS bg_scratch.blocks
#define ACQ_WORK (&bg_scratch.work)
#else
#if GNSS_REHANDOFF || GNSS_NAV_CACHE
/* What a re-search must keep (rx_keep_t: the saved states of the tracked channels, the ephemeris per k) sits
 * behind what either view uses: the acquisition writes only GNSS_ACQ_N_BINS of acq_work_t's
 * ACQ_MAX_DOPPLER_BINS bin summaries, the tracking state is 20 KB, so on the 48 KiB SoCs the 1,240 B behind
 * both cost no block RAM (the union stays the acquisition's 23,136 B). */
#define WU_MAX(x, y) ((x) > (y) ? (x) : (y))
#define WU_USED WU_MAX(offsetof(acq_scratch_t, work.bins[GNSS_ACQ_N_BINS]), sizeof(rx_track_t))
typedef struct {
	uint8_t used[WU_USED];
	rx_keep_t keep;
} keep_view_t;
typedef char wu_verify_bins_in_sweep[(GNSS_ACQ_VERIFY_BINS <= GNSS_ACQ_N_BINS) ? 1 : -1];
#endif

static union {
	acq_scratch_t acq;
	rx_track_t trk;
#if GNSS_REHANDOFF || GNSS_NAV_CACHE
	keep_view_t kv;
#endif
} work_union;
#define ACQ_BLOCKS work_union.acq.blocks
#define ACQ_WORK (&work_union.acq.work)
#endif

/* MAX2769B design words (glonass.max2769b.design_configuration(), 28-bit data; checked against the
 * Python design by tests/test_fw_gnss_host.py) */
const uint32_t gnss_max2769b_design[5] = {0x0A29B80Du, 0x0855028Cu, 0x09EC0000u, 0x000A6008u, 0x07000070u};

static uint8_t trk_live;                   /* the last GM_TRACK pass saw a channel in TRACKING (status LED) */
static uint32_t isr_ticks, busy_ticks;     /* CPU accounting over the current second */
static volatile uint32_t isr_total;        /* interrupt time, monotonic (so a busy main-loop step does not count it twice) */
static uint32_t next_status_ms, next_health_ms;
static uint32_t rate_t0, rate_ms0;
static uint64_t rate_s0;
/* hal_stream_faults() when the stream last started: the hardware counters (correlator-bridge timeouts,
 * clk96 CDC drops, live-ADC drops) count from FPGA configuration, so anything counted before the stream
 * ran -- e.g. a correlator access while clk96 was still held in reset -- is not a stream fault. */
static uint32_t stream_faults_base;
static uint32_t track_start_ms; /* hand-off time of the current tracking session */
static uint64_t last_now;       /* the last plausible sample counter read (stream_now) ... */
static uint32_t last_now_ms;    /* ... and the tick it was read at */
#if !GNSS_HARNESS
static uint32_t clk_wait_ms0, clk_retry_ms;
static uint8_t sclk_open; /* the sample-clock check's window has its start (sample_clock_check) */
#endif
#if GNSS_BG_SEARCH
static uint32_t bg_ticks, bg_last; /* background-search time (interrupts excluded), running; at the last second */
#endif
#if GNSS_REHANDOFF && GNSS_RESEARCH_2D_MS
static uint32_t research_kept; /* k set the running re-search hands back (bit k + 7) ... */
static uint8_t research_2d;    /* ... and it was the 2D rule's */
#endif

#if !GNSS_HARNESS
static uint32_t fe_sent_ms;     /* gnss.ms of the last gnss_fe_resend / gnss_fe_cycle */
static uint32_t fe_faults_seen; /* hal_stream_faults() that live_fe_watch has answered */
static uint32_t fe_nosig_n;     /* firings of the no-signal rule since boot (proto 0x77 bits 16..31) */
#endif

uint64_t gnss_sample_now(void) { return corr_sample_now(); }
uint32_t gnss_stream_faults_base(void) { return stream_faults_base; }

#if GNSS_SEARCH_STATS
/* Search statistics for the host tests (firmware/gnss/host/search_scenarios.py); unreferenced on the target,
 * so --gc-sections drops it. */
uint32_t gnss_search_stat(int i)
{
	switch (i) {
	case 0: return gnss.ch_drops;
	case 1: return gnss.researches;
	case 2: return gnss.research_2d_ms;
	case 3: return gnss.bg_permille;
	case 4: return gnss.acq_passes;
#if GNSS_REHANDOFF || GNSS_NAV_CACHE
	case 5: return rx.nav_restored;
#endif
#if GNSS_REHANDOFF
	case 6: return rx.rehandoffs;
#endif
#if GNSS_BG_SEARCH
	case 7: return acq_summary.bg_searched;
	case 8: return acq_summary.bg_found;
	case 9: return acq_summary.bg_images;
	case 10: return (uint32_t)(int32_t)acq_summary.bg_k;
	case 11: return acq_summary.est_us[0];
	case 12: return acq_summary.est_us[1];
	case 13: return acq_summary.bg_steps;
#endif
	case 14: return gnss.cpu_permille;
	case 15: return gnss.sample_rate_hz;
	case 16: return gnss.boot_flags;
	case 17: return gnss.bg_late;
	default: return 0xFFFFFFFFu;
	}
}
#endif

/* The sample counter for this main-loop pass in *now; 0 when the read is not plausible.  A correlator
 * bridge without clk96 answers every access with 0xDEADC10C (glonass_map.md 1): such a "now" lies ~2^47
 * samples ahead, and one of them made fix_step skip every boundary up to it -- no NMEA epoch ever again
 * after a 20 ms outage (found by fault injection).  The counter only moves forward, and by at most
 * twice what the 1 kHz tick says (+ 100 ms) since the last plausible read. */
static int stream_now(uint64_t *now)
{
	uint64_t n = gnss_sample_now();
	uint64_t lim = 2ull * GNSS_SAMPLES_PER_MS * (uint64_t)(gnss.ms - last_now_ms + 100u);
	if (n < last_now || n - last_now > lim)
		return 0;
	last_now = *now = n;
	last_now_ms = gnss.ms;
	return 1;
}

static void check_front_end(void)
{
#if GNSS_HARNESS
	if (vfe_probe())
		gnss.boot_flags |= GB_VFE_OK;
	if (player_open() == 0)
		gnss.boot_flags |= GB_SCENARIO_OK;
#else
	uint32_t i, ok = (hal_spi_status() & HAL_SPI_DONE) != 0;
	for (i = 0; i < 5; i++)
		if ((hal_spi_word((int)i) & 0x0FFFFFFFu) != gnss_max2769b_design[i])
			ok = 0;
	if (ok)
		gnss.boot_flags |= GB_MAX2769_OK;
	if ((hal_clk_status() & HAL_CLK_CLKOUT_PRESENT) && hal_clkout_freq() > 19180000u &&
	    hal_clkout_freq() < 19220000u)
		gnss.boot_flags |= GB_CLKOUT_OK;
#endif
}

static void start_search(void)
{
#if GNSS_SEARCH_STATS
	gnss.ch_drops += rx_n_tracking();
#endif
	rx_end();
	acqmgr_start(ACQ_BLOCKS, ACQ_WORK);
	gnss.acq_passes++;
	gnss.mode = GM_ACQ;
}

#if GNSS_RESEARCH_NOFIX_MS || GNSS_RESEARCH_2D_MS
/* A re-search rule fired (GM_TRACK).  GNSS_REHANDOFF: the TRACKING channels' states are saved, the sweep
 * covers only the other k, and those satellites are handed straight back when it ends (rx_rehandoff); else
 * the plain cold search. */
static void research(uint64_t now, int is_2d)
{
#if GNSS_SEARCH_STATS
	gnss.researches++;
#endif
#if GNSS_REHANDOFF
	{
		uint32_t kept = rx_save_hints(now), m;
		unsigned n = 0;
		for (m = kept; m; m &= m - 1u)
			n++;
		rx_coarse_save(now);
		gnss.ch_drops += rx_n_tracking();
		rx_end();
		acqmgr_start_partial(ACQ_BLOCKS, ACQ_WORK, ((1u << ACQMGR_N_K) - 1u) & ~kept, n);
		gnss.acq_passes++;
		gnss.mode = GM_ACQ;
#if GNSS_RESEARCH_2D_MS
		research_kept = kept;
		research_2d = (uint8_t)is_2d;
		if (!is_2d)
			gnss.research_2d_ms = GNSS_RESEARCH_2D_MS; /* the fix was lost: the sky has changed */
#endif
	}
#else
	(void)now;
	(void)is_2d;
	start_search();
#endif
}
#endif

/* Restart the sample stream from 0 with both counters reset together, then a cold search. */
static void start_stream(void)
{
	rx_end();
	fix_reset();
	/* glonass_map.md 7: hub stopped -> VFE primed -> hub clear (count 0, correlator reset, FIFO
	 * flush) -> correlator SOFT_RESET + EN -> hub run -> VFE RUN: the hub emits exactly the VFE's
	 * samples, so VFE SAMPLE_CNT = hub count = correlator g from sample 0 on. */
	hal_stream(HAL_STREAM_STOP);
#if GNSS_HARNESS
	if (player_prime() != 0) {
		gnss.mode = GM_STOPPED;
		return;
	}
	hal_stream(HAL_STREAM_CLEAR);
	corr_reset(1); /* g = 0, EN: counts from the VFE's sample 0 */
	hal_stream(HAL_STREAM_RUN);
	player_run();
#else
	hal_stream(HAL_STREAM_CLEAR);
	corr_reset(1);
	hal_stream(HAL_STREAM_RUN);
#endif
	stream_faults_base = hal_stream_faults();
#if !GNSS_HARNESS
	fe_faults_seen = stream_faults_base;
#endif
	rx.fix_next = GNSS_FIX_PERIOD_SAMPLES;
	gnss.streams++;
	gnss.boot_flags &= ~(GB_SAMPLE_CLOCK_CHECKED | GB_SAMPLE_CLOCK_OK);
	rate_t0 = hal_ticks();
	rate_ms0 = gnss.ms;
	rate_s0 = gnss_sample_now();
	last_now = rate_s0 < GNSS_FS_HZ ? rate_s0 : 0u; /* just cleared: near 0 (anything else is a bad read) */
	last_now_ms = gnss.ms;
#if !GNSS_HARNESS
	sclk_open = 0;
#endif
#if GNSS_REHANDOFF
	rx_coarse_clear(); /* sample-counter references of the old stream: invalid */
#endif
	start_search();
}

void gnss_init(void)
{
#if GNSS_BG_SEARCH && GNSS_NAV_CACHE
	{ /* .sdram_bss is not zeroed by crt0 */
		uint8_t *p = (uint8_t *)&bg_scratch.keep;
		uint32_t i;
		for (i = 0; i < sizeof(bg_scratch.keep); i++)
			p[i] = 0;
	}
	rx_keep_init(&bg_scratch.keep);
#elif GNSS_REHANDOFF || GNSS_NAV_CACHE
	rx_keep_init(&work_union.kv.keep);
#endif
#if GNSS_SEARCH_STATS
	gnss.research_2d_ms = GNSS_RESEARCH_2D_MS;
#endif
	uart_init();
	proto_init();
	update_init();
	nmea_out_init();
	fix_reset();
	gnss.mode = GM_BOOT;
	gnss.harness = GNSS_HARNESS;
#if GNSS_HARNESS
	if (corr_probe())
		gnss.boot_flags |= GB_CORR_OK;
	check_front_end();
	led_status_boot(gnss.ms); /* lamp test from the first tick on (the tick drives the LED) */
	hal_irq_enable(HAL_IRQ_TICK | HAL_IRQ_UART | (GNSS_CORR_COALESCE ? 0u : HAL_IRQ_CORR));
	if (!(gnss.boot_flags & GB_CORR_OK)) {
		gnss.mode = GM_FAULT;
		return;
	}
	if ((gnss.boot_flags & GB_SCENARIO_OK) && GNSS_PLAYER_AUTOSTART)
		start_stream();
	else
		gnss.mode = GM_STOPPED;
#else
	/* Live: the correlator's clk96 comes from a PLL fed by the MAX2769B CLKOUT, held in reset until
	 * the clock monitor has seen CLKOUT -- up to a few seconds after configuration, while this code
	 * runs ~0.3 s after it.  So stay in GM_BOOT; live_boot_step() probes once the clocks run. */
	check_front_end();
	led_status_boot(gnss.ms); /* lamp test from the first tick on (the tick drives the LED) */
	hal_irq_enable(HAL_IRQ_TICK | HAL_IRQ_UART | (GNSS_CORR_COALESCE ? 0u : HAL_IRQ_CORR));
	clk_wait_ms0 = gnss.ms;
#endif
}

#if !GNSS_HARNESS
/* Probing the correlator at boot before clk96 runs fails (bridge timeouts: BOOT_FLAGS 0x08, HEALTH
 * 0x400) and would leave the receiver in GM_FAULT for good.  So: wait for CLKOUT + PLL lock + clk96,
 * then probe and start the stream.  After GNSS_CLK_WAIT_MS without clocks the receiver reports
 * GM_FAULT but keeps retrying once a second, so a front end that starts late (or is connected later)
 * still comes up without a reset. */
static int sample_clocks_running(void)
{
	const uint32_t need = HAL_CLK_CLKOUT_PRESENT | HAL_CLK_PLL96_LOCKED | HAL_CLK_CLK96_PRESENT;
	return (hal_clk_status() & need) == need;
}

static void live_boot_step(void)
{
	if (gnss.mode != GM_BOOT && gnss.mode != GM_FAULT)
		return;
	if (gnss.mode == GM_FAULT && (int32_t)(gnss.ms - clk_retry_ms) < 0)
		return;
	if (sample_clocks_running() && corr_probe()) {
		gnss.boot_flags |= GB_CORR_OK;
		if (gnss.mode == GM_FAULT)
			gnss_fe_resend(); /* the clocks were away: the chip may have reset (or started after the FPGA's sequence) */
		check_front_end(); /* re-read CLKOUT now that the monitor has measured it */
		start_stream();
		return;
	}
	if (gnss.mode == GM_BOOT && gnss.ms - clk_wait_ms0 >= GNSS_CLK_WAIT_MS)
		gnss.mode = GM_FAULT;
	if (gnss.mode == GM_FAULT)
		clk_retry_ms = gnss.ms + 1000u;
}

/* CLKOUT lost while streaming (the RF board's supply, a cable): no sample flows and every correlator
 * access answers 0xDEADC10C.  Stop the channels and report GM_FAULT; live_boot_step restarts the stream
 * once the clocks run again (without this the receiver stayed in tracking mode with frozen channels
 * and never came back: found by fault injection). */
static void live_clock_watch(void)
{
	if ((gnss.mode == GM_ACQ || gnss.mode == GM_TRACK) && !sample_clocks_running()) {
		rx_end();
		gnss.mode = GM_FAULT;
		clk_retry_ms = gnss.ms + 1000u;
	}
}

void gnss_fe_resend(void)
{
	hal_spi_resend();
	fe_sent_ms = gnss.ms;
}

/* CHIPEN 1 -> 0 -> 1 and the configuration (gnss_cfg.h GNSS_FE_CHIPEN_EVERY).  On the carrier CLKOUT stops and the
 * CPU is reset: this does not return there.  Without the CLKOUT watchdog the words are sent instead. */
void gnss_fe_cycle(void)
{
	fe_sent_ms = gnss.ms;
	if (hal_spi_cycle() != 0)
		gnss_fe_resend();
}

uint32_t gnss_fe_nosig_count(void) { return fe_nosig_n; }

/* The MAX2769B's configuration is sent again (gnss_cfg.h GNSS_FE_RESEND_NOSIG_MS) when the stream fault counters
 * moved -- a glitch too short for live_clock_watch to see -- and when no navigation string arrived for a long
 * time, whatever the cause; every GNSS_FE_CHIPEN_EVERY-th time the latter cycles CHIPEN first.  live_boot_step
 * sends it when the clocks return. */
static void live_fe_watch(void)
{
	if (!gnss.streams || (gnss.mode != GM_ACQ && gnss.mode != GM_TRACK))
		return;
	if (hal_stream_faults() != fe_faults_seen && gnss.ms - fe_sent_ms >= GNSS_FE_RESEND_FAULT_MIN_MS) {
		fe_faults_seen = hal_stream_faults();
		gnss_fe_resend();
	}
#if GNSS_FE_RESEND_NOSIG_MS
	if (gnss.ms - gnss.last_string_ms >= GNSS_FE_RESEND_NOSIG_MS && gnss.ms - fe_sent_ms >= GNSS_FE_RESEND_NOSIG_MS) {
		fe_nosig_n++;
		/* not while the flash is being rewritten (update.h): the cycle restarts this CPU */
		if (GNSS_FE_CHIPEN_EVERY && fe_nosig_n % GNSS_FE_CHIPEN_EVERY == 0u && !update_active())
			gnss_fe_cycle();
		else
			gnss_fe_resend();
	}
#endif
}
#endif

int gnss_scenario_cmd(int op)
{
#if GNSS_HARNESS
	if (op == SCN_START) {
		if (player_open() == 0) {
			gnss.boot_flags |= GB_SCENARIO_OK;
			start_stream();
		}
	} else if (op == SCN_STOP) {
		player_stop();
		hal_stream(HAL_STREAM_STOP);
		rx_end();
		gnss.mode = GM_STOPPED;
	}
#else
	(void)op;
#endif
	return player.state;
}

#if GNSS_HARNESS
static void sample_clock_check(void)
{
	uint32_t dt;
	if ((gnss.boot_flags & GB_SAMPLE_CLOCK_CHECKED) || gnss.ms - rate_ms0 < 200u)
		return;
	dt = hal_ticks() - rate_t0;
	if (dt) {
		uint64_t ds = gnss_sample_now() - rate_s0;
		uint64_t hz = ds * (uint64_t)HAL_TICK_HZ / dt;
		gnss.sample_rate_hz = (uint32_t)hz;
		if (hz > GNSS_FS_HZ - GNSS_FS_HZ / 1000u && hz < GNSS_FS_HZ + GNSS_FS_HZ / 1000u)
			gnss.boot_flags |= GB_SAMPLE_CLOCK_OK;
	}
	gnss.boot_flags |= GB_SAMPLE_CLOCK_CHECKED;
}
#else
/* Both counters of one end of the window, nothing in between (an interrupt between the two reads is up to
 * ~600 us: 300 ppm of a 2 s window). */
static void sclk_read(uint32_t *ticks, uint64_t *samples)
{
	uint32_t s = hal_irq_save();
	*ticks = hal_ticks();
	*samples = gnss_sample_now();
	hal_irq_restore(s);
}

/* The sample counter against hal_ticks() (gnss_cfg.h GNSS_SCLK_*): the window opens GNSS_SCLK_SETTLE_MS after
 * the stream started and closes GNSS_SCLK_WINDOW_MS later; SAMPLE_RATE_HZ rounded to 1 Hz (0.05 ppm),
 * GB_SAMPLE_CLOCK_OK within 0.1 %.  An implausible count (a dead correlator bridge) restarts the
 * window. */
static void sample_clock_check(void)
{
	uint32_t t;
	uint64_t s, ds;
	if (gnss.boot_flags & GB_SAMPLE_CLOCK_CHECKED)
		return;
	if (!sclk_open) {
		if (gnss.ms - rate_ms0 < GNSS_SCLK_SETTLE_MS)
			return;
		sclk_read(&rate_t0, &rate_s0);
		rate_ms0 = gnss.ms;
		sclk_open = 1;
		return;
	}
	if (gnss.ms - rate_ms0 < GNSS_SCLK_WINDOW_MS)
		return;
	sclk_read(&t, &s);
	t -= rate_t0;
	ds = s - rate_s0;
	if (s < rate_s0 || !t || ds > 2ull * GNSS_SCLK_WINDOW_MS * GNSS_SAMPLES_PER_MS) {
		sclk_open = 0; /* (rate_ms0 stays: the next pass opens a new window at once) */
		return;
	}
	{
		uint64_t hz = (ds * (uint64_t)HAL_TICK_HZ + t / 2u) / t;
		gnss.sample_rate_hz = (uint32_t)hz;
		if (hz > GNSS_FS_HZ - GNSS_FS_HZ / 1000u && hz < GNSS_FS_HZ + GNSS_FS_HZ / 1000u)
			gnss.boot_flags |= GB_SAMPLE_CLOCK_OK;
	}
	gnss.boot_flags |= GB_SAMPLE_CLOCK_CHECKED;
}
#endif

static void health_update(int corr_ok)
{
	/* DUMP_OVERRUN: a record completed before the previous one was read.  Per-record interrupts: a
	 * fault.  Coalesced: expected when a channel's period slips against the tick (both records are
	 * still read, rx.doubles); lost records show up as seq gaps either way.  The correlator's flags
	 * only while streaming with good reads (corr_ok): without clk96 every access times out on the bridge
	 * and its 0xDEADC10C would read as flags. */
	if (corr_ok && corr_take_overrun() && !GNSS_CORR_COALESCE)
		gnss.health |= GH_DUMP_OVERRUN;
	if (corr_ok && corr_take_sample_drop()) {
		gnss.health |= GH_SAMPLE_DROP;
		timing_stream_fault(); /* g has lost samples against the true sample count: no PPS, no time labels */
	}
	if (rx.seq_gaps)
		gnss.health |= GH_SEQ_GAP;
	if (rx.strq_drops)
		gnss.health |= GH_STRQ_DROP;
	if (uart_tx_dropped)
		gnss.health |= GH_UART_DROP;
	if (corr_stats.commit_skips)
		gnss.health |= GH_COMMIT_SKIP;
	if (gnss.streams && hal_stream_faults() != stream_faults_base) {
		gnss.health |= GH_SOC_STREAM;
		timing_stream_fault();
	}
	if (rx.late_loads)
		gnss.health |= GH_LATE_LOAD;
#if GNSS_HARNESS
	if (player.vfe_sticky & VFE_ST_LATE)
		gnss.health |= GH_VFE_LATE;
	if (player.vfe_sticky & VFE_ST_SYM_OVF)
		gnss.health |= GH_VFE_SYM_OVF;
	if ((player.vfe_sticky & VFE_ST_UNDERFLOW) || player.underflow)
		gnss.health |= GH_VFE_UNDERFLOW;
	if (player.late_pushes)
		gnss.health |= GH_REC_LEAD;
#endif
}

/* The status LED's state (led_status.h): the receiver mode, refined by what the mode alone does not
 * say -- tracking mode with no channel in TRACKING shows the acquisition blink, and in the harness a
 * stop because no valid scenario is in flash (player_open failed: no VFE, bad magic / format /
 * length; player.state PL_NONE) is a fault, not "scenario finished".  The live builds have no player. */
static led_state_t led_state_now(void)
{
#if GNSS_HARNESS
	uint8_t m = gnss.mode;
	if (m == GM_STOPPED && player.state == PL_NONE)
		m = GM_FAULT;
	return led_state_from(m, fix.valid, trk_live, player.state == PL_DONE || player.state == PL_STOPPED);
#else
	return led_state_from(gnss.mode, fix.valid, trk_live, 0);
#endif
}

void gnss_poll(void)
{
	uint32_t t0 = hal_ticks(), i0 = isr_total;
	int busy = 0, corr_ok = 0;
	uint64_t now = 0u;
#if GNSS_BG_SEARCH
	uint32_t bg0 = bg_ticks;
#endif
	busy |= proto_poll();
	busy |= update_poll(gnss.ms);
#if !GNSS_HARNESS
	live_boot_step();
	live_clock_watch();
	live_fe_watch();
#endif
	/* only while streaming: on the live SoC clk96 may still be held in reset (live_boot_step), and a
	 * correlator read then times out on the bridge; and only a plausible read (stream_now) -- after a
	 * bad one nothing that needs "now" runs in this pass */
	if (gnss.mode == GM_ACQ || gnss.mode == GM_TRACK)
		corr_ok = stream_now(&now);
	/* the PPS: arm the next edge now -- before fix_step's solver blocks this loop (period is the net) */
	timing_poll(now, corr_ok);
	if ((gnss.mode == GM_ACQ || gnss.mode == GM_TRACK) && !corr_ok)
		goto housekeeping;
	switch (gnss.mode) {
	case GM_ACQ: {
		uint32_t ev = acq_summary.events;
		int more;
		trk_live = 0;
		sample_clock_check();
		more = acqmgr_step();
		if (acq_summary.events != ev)
			nmea_out_dbg_acq(&acq_summary.last, acq_summary.last_flags);
		if (!more) {
			rx_begin(&work_union.trk, corr_stats.n_ch, now);
#if GNSS_REHANDOFF
			rx_rehandoff(now); /* the satellites a re-search kept first, from their saved state */
#if GNSS_RESEARCH_2D_MS
			if (research_2d) { /* found nothing new: the next 2D search waits twice as long */
				unsigned i, found = 0;
				for (i = 0; i < acq_summary.n_cand; i++)
					found |= acq_summary.cand_state[i] == ACQ_CAND_VERIFIED &&
					         !((research_kept >> (acq_summary.cand[i] + 7)) & 1u);
				gnss.research_2d_ms = found ? GNSS_RESEARCH_2D_MS
				                    : gnss.research_2d_ms >= GNSS_RESEARCH_2D_MAX_MS / 2u ? GNSS_RESEARCH_2D_MAX_MS
				                                                                          : 2u * gnss.research_2d_ms;
				research_2d = 0;
			}
#endif
#endif
			rx_manage(now);
#if GNSS_BG_SEARCH
			acqmgr_bg_init(ACQ_BLOCKS, ACQ_WORK, bg_scratch.pw, gnss.ms);
#endif
			gnss.mode = GM_TRACK;
			gnss.last_track_ms = gnss.ms;
			track_start_ms = gnss.ms;
		}
		busy = 1;
		break;
	}
	case GM_TRACK:
		busy |= rx_process_strings();
		rx_manage(now);
		rx_dbg_records();
#if !GNSS_HARNESS
		sample_clock_check(); /* (its window may outlast a short search) */
#endif
		trk_live = rx_n_tracking() != 0;
		if (trk_live)
			gnss.last_track_ms = gnss.ms;
		else if (gnss.ms - gnss.last_track_ms > GNSS_ALL_LOST_RESTART_MS)
			start_search();
#if GNSS_RESEARCH_NOFIX_MS
		/* Fewer than 4 satellites and no fix: no position is possible with this set, and the
		 * acquisition scratch shares sram with the tracking state, so the only way to pick up a
		 * satellite that rose (or that the sweep missed) is a new search.  Without GNSS_REHANDOFF the
		 * strong ones are found again and their ephemerides re-read (~30 s); with it they are handed back
		 * from their saved state, ephemerides kept.  Without this rule a receiver that tracked one satellite
		 * never looked again. */
		if (gnss.mode == GM_TRACK && !fix.valid && rx_n_tracking() < 4u &&
		    gnss.ms - track_start_ms > GNSS_RESEARCH_NOFIX_MS)
			research(now, 0);
#endif
#if GNSS_RESEARCH_2D_MS
		/* Only a height-aided fix (3 satellites, or a one-sided sky): look for risers now and then.  The
		 * search stops every channel (the sram union): without GNSS_REHANDOFF a fix outage of ~1.5 min
		 * (measured: 52 s sweep, first fix 77 s after a cold start); with it the sweep of the
		 * untracked k (~45 s) + a few seconds -- and only with fewer than 4 tracking, the interval doubling
		 * after a fruitless search (gnss_cfg.h). */
#if GNSS_REHANDOFF
		if (gnss.mode == GM_TRACK && fix.valid && fix.fix_type == 2 && rx_n_tracking() < 4u &&
		    gnss.ms - track_start_ms > gnss.research_2d_ms)
			research(now, 1);
#else
		if (gnss.mode == GM_TRACK && fix.valid && fix.fix_type == 2 &&
		    rx_n_tracking() < GNSS_TRACK_MAX && gnss.ms - track_start_ms > GNSS_RESEARCH_2D_MS)
			research(now, 1);
#endif
#endif
#if GNSS_BG_SEARCH
		/* the background search: one step, if it ends before the next fix epoch (gnss_cfg.h); its time is
		 * left out of the CPU load (it only takes what is left over) */
		if (gnss.mode == GM_TRACK && rx_n_active() < GNSS_TRACK_MAX) {
			uint64_t n2;
			if (stream_now(&n2) && n2 < rx.fix_next) {
				int64_t avail = (int64_t)((rx.fix_next - n2) * 1000000ull / GNSS_FS_HZ) - (int64_t)GNSS_BG_MARGIN_US;
				uint32_t tb = hal_ticks(), ib = isr_total, ev = acq_summary.events;
				if (avail > 0 && acqmgr_bg_step(rx_active_k_mask(), (int32_t)avail, gnss.ms)) {
					bg_ticks += (hal_ticks() - tb) - (isr_total - ib);
					if (stream_now(&n2) && n2 > rx.fix_next)
						gnss.bg_late++; /* the step ran into the fix epoch (the guard's own check) */
				}
				if (acq_summary.events != ev)
					nmea_out_dbg_acq(&acq_summary.last, acq_summary.last_flags);
			}
		}
#endif
		break;
	default:
		break;
	}
#if GNSS_HARNESS
	if (player.state == PL_DONE && (gnss.mode == GM_ACQ || gnss.mode == GM_TRACK)) {
		rx_end();
		gnss.mode = GM_STOPPED;
	}
#endif
	if (gnss.mode == GM_ACQ || gnss.mode == GM_TRACK) {
		uint32_t te = hal_ticks(), ie = isr_total;
		if (fix_step(now)) {
			uint32_t tn = hal_ticks();
			nmea_out_epoch();
			tn = hal_ticks() - tn;
			nmea_out_dbg_prof(tn, hal_ticks() - te, isr_total - ie);
			next_status_ms = gnss.ms + 1000u;
			busy = 1;
			if (stream_now(&now)) /* (a fresh count: the solver took up to ~1 s) */
				timing_align(now);
		}
	}
housekeeping:
	if ((int32_t)(gnss.ms - next_status_ms) >= 0 && (gnss.mode != GM_ACQ && gnss.mode != GM_TRACK)) {
		nmea_out_status(); /* no stream: status once a second of tick time */
		next_status_ms = gnss.ms + 1000u;
	}
	if ((int32_t)(gnss.ms - next_health_ms) >= 0) {
		health_update(corr_ok);
		next_health_ms = gnss.ms + 1000u;
#if GNSS_BG_SEARCH
		gnss.bg_permille = (bg_ticks - bg_last) / (HAL_TICK_HZ / 1000u);
		bg_last = bg_ticks;
#endif
	}
#if GNSS_BG_SEARCH
	if (busy)
		busy_ticks += (hal_ticks() - t0) - (isr_total - i0) - (bg_ticks - bg0);
#else
	if (busy)
		busy_ticks += (hal_ticks() - t0) - (isr_total - i0);
#endif
	/* status LED: record the state for the tick (a few stores; after the busy accounting on purpose,
	 * it is not receiver work) */
	led_status_note(led_state_now(), fix.fixes, gnss.health, gnss.ms);
}

/* gnss_isr_tick runs the once-a-second CPU-load block inside the status LED's 10 ms gate: 1000 must be
 * a multiple of LED_ISR_PERIOD_MS, else the block would run every lcm(period, 1000) ms and divide
 * that many ticks by one second (over-reported cpu_permille) */
typedef char cpu_block_on_led_grid[(1000u % LED_ISR_PERIOD_MS) == 0u ? 1 : -1];

/* always_inline: a plain 'static inline' was emitted out of line in .text (flash) and called twice
 * per tick from block RAM */
static inline __attribute__((always_inline)) uint32_t cycles_since(uint32_t t0)
{
	uint32_t t1 = hal_cycles();
	return t1 >= t0 ? t1 - t0 : t1 + HAL_CYCLES_PERIOD - t0;
}

GNSS_ISR_TEXT void gnss_isr_corr(void)
{
	uint32_t t0 = hal_cycles(), dt, us;
	rx_isr_service();
	dt = cycles_since(t0);
	isr_ticks += dt;
	isr_total += dt;
	us = dt / (HAL_TICK_HZ / 1000000u);
	if (us > gnss.isr_max_us)
		gnss.isr_max_us = us;
}

GNSS_ISR_TEXT void gnss_isr_tick(void)
{
	uint32_t t0 = hal_cycles();
	gnss.ms++;
#if GNSS_CORR_COALESCE
	rx_isr_service();
	{
		uint32_t us = cycles_since(t0) / (HAL_TICK_HZ / 1000000u);
		if (us > gnss.isr_max_us)
			gnss.isr_max_us = us;
	}
#endif
	rx_tick_measure();
#if GNSS_HARNESS
	player_service();
#endif
	uart_tx_drain();
	{
		uint32_t dt = cycles_since(t0);
		isr_ticks += dt;
		isr_total += dt;
	}
	/* every 10 ms (one remu per tick): the status LED (block RAM, ~100 cycles, outside the
	 * CPU accounting), and once a second the CPU load -- nested in the 10 ms gate (cpu_block_on_led_grid
	 * above checks that 1000 is a multiple of LED_ISR_PERIOD_MS) */
	if (gnss.ms % LED_ISR_PERIOD_MS == 0) {
		led_status_isr(gnss.ms);
		if (gnss.ms % 1000u == 0) {
			/* 32-bit divide (one divu): the 64-bit form called __udivdi3 in the flash from the tick;
			 * isr_ticks + busy_ticks <= ~1.1 s of ticks < 2^32 */
			gnss.cpu_permille = (isr_ticks + busy_ticks) / (HAL_TICK_HZ / 1000u);
			isr_ticks = busy_ticks = 0;
		}
	}
}

GNSS_ISR_TEXT void gnss_isr_uart(void) { uart_rx_isr(); }
