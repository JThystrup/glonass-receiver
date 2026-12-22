/* gnss_cfg.h -- build-time configuration of the GLONASS L1OF receiver application (firmware/gnss).
 *
 * Every number here is a design decision with its reason next to it; docs/firmware/configuration.md
 * lists them all, the library READMEs under firmware/lib have the rest.  Override on the compiler
 * command line (-DNAME=value).
 */
#ifndef GNSS_CFG_H
#define GNSS_CFG_H

/* ---- build variant ------------------------------------------------------------------------------
 * GNSS_HARNESS = 1: the harness build (virtual front end + scenario player, no RF board);
 *                0: the live-RF build (MAX2769B configuration check, ADC stream).            */
#ifndef GNSS_HARNESS
#define GNSS_HARNESS 1
#endif
/* GNSS_ENGINE: where the position engine (firmware/lib/engine) runs.  0 = here (the carrier's
 * fall-back images); 1 = on the carrier's STM32, over the link's engine channel (docs/MCU_LINK.md "Two channels"):
 * this firmware forms the measurements and runs the clock filter, the STM32 solves and writes the position
 * sentences; 2 = both, the STM32's results compared with these (register 0x74), for the move's check.  1 and 2
 * need a SoC with the engine channel (--host-link mcu_spi); the Makefile's ENGINE=local|mcu|shadow sets it. */
#ifndef GNSS_ENGINE
#define GNSS_ENGINE 0
#endif
#if GNSS_ENGINE < 0 || GNSS_ENGINE > 2
#error "GNSS_ENGINE: 0 here, 1 the STM32, 2 both"
#endif

/* Code on the interrupt path: block RAM on the XIP SoC (linker.ld collects .ramtext.*).
 * GNSS_REC_TEXT: what runs for EVERY correlator record (placed right after the tracking hot path,
 * together < ~4.3 KiB so the two share the 4 KiB I-cache with few conflicts); GNSS_ISR_TEXT: the
 * once-per-millisecond tick and the rare interrupt-side work. */
#if defined(__riscv)
#define GNSS_ISR_TEXT __attribute__((section(".ramtext.gnss_isr"), noinline))
#define GNSS_REC_TEXT __attribute__((section(".ramtext.gnss_rec"), noinline))
#else
#define GNSS_ISR_TEXT
#define GNSS_REC_TEXT
#endif

/* ---- channels -----------------------------------------------------------------------------------
 * Channels in the correlator and the most the sram union (gnss.c: acquisition scratch XOR tracking state)
 * holds.  TRK_MAX_CHANNELS (track.h) is forced to this value by the build so the tracking manager is sized
 * for it (888 B per channel). */
#ifndef GNSS_MAX_CH
#define GNSS_MAX_CH 10
#endif
/* Channels the manager may have ACTIVE at once.  GNSS_MAX_CH sizes the correlator bookkeeping; this is the
 * CPU budget: the firmware's own bench (host/gnss_cycles.py) puts the flushed 1 kHz tick of an XIP image at 9
 * channels at mean 34.9k / max 54.1k cycles of the 48k per ms -- the tick overruns, the timer re-arms inside
 * the ISR, the main loop (PVT, NMEA, the host protocol) is starved: no fixes AND no protocol replies.  6
 * channels fit (~90 % with the 1 Hz fix from flash); 7 is the most allowed.  Candidates are taken strongest
 * first, so the cap keeps the 6 best satellites.  Makefile: TRACK_MAX=<n> (its default: 8 for the carrier's
 * primary image, ENGINE=mcu on SDRAM, the solve on the STM32; 6 for every other). */
#ifndef GNSS_TRACK_MAX
#define GNSS_TRACK_MAX 6
#endif
/* GNSS_TRACK_MAX_LIMIT: the most channels the image's CPU budget allows.  Code executed in place from the SPI
 * flash (every XIP image): 7.  Code from the carrier's SDRAM (linker_sdram.ld; the Makefile passes
 * GNSS_CODE_IN_SDRAM=1): 8 -- measured on the SoC model with the real images tracking and fixing
 * (docs/CARRIER_BRINGUP.md 'CPU budget'): 8 channels + the 1 Hz fix 74-79 % CPU, the tick at most 0.87 ms; 10
 * channels: the tick reaches 2 ms in the fix epochs, records are lost (seq gaps) and fixes drop.  With the
 * solve on the STM32 (GNSS_ENGINE 1) the fix epoch costs next to nothing (8 channels: 59-61 % CPU) but the
 * tick is the same: at 9 it reaches 1.9 ms and records are lost, so 8 stays the limit. */
#if defined(GNSS_CODE_IN_SDRAM) && GNSS_CODE_IN_SDRAM
#define GNSS_TRACK_MAX_LIMIT 8
#else
#define GNSS_TRACK_MAX_LIMIT 7
#endif
/* GNSS_TRACK_MAX_BENCH: the CPU benches (host/gnss_cycles.py) measure 9 and 10 channels on purpose */
#if GNSS_TRACK_MAX < 1 || GNSS_TRACK_MAX > GNSS_MAX_CH || \
    (GNSS_TRACK_MAX > GNSS_TRACK_MAX_LIMIT && !defined(GNSS_TRACK_MAX_BENCH))
#error "GNSS_TRACK_MAX must be 1..GNSS_TRACK_MAX_LIMIT (CPU budget) and <= GNSS_MAX_CH"
#endif

/* ---- sample clock ------------------------------------------------------------------------------ */
#define GNSS_FS_HZ 19200000u           /* MAX2769B CLKOUT / VFE sample rate (exact) */
#define GNSS_FS_D 19200000.0
#define GNSS_SAMPLES_PER_MS 19200u
#define GNSS_F_CENTER_HZ 1602000000u   /* zero-IF LO: channel k sits at k * 562.5 kHz */

/* ---- acquisition (cold start) -------------------------------------------------------------------
 * One capture-buffer snapshot = 3 blocks of 1 ms (docs/reference/ACQUISITION_DESIGN.md 7).
 * GNSS_ACQ_SNAPSHOTS snapshots per channel are decimated onto the absolute grid and searched together: 1 =
 * the 3-block mode for a 44 KiB sram (40-42 dB-Hz with the CFAR rule), 2 = 6 blocks (41 dB-Hz at the CFAR
 * threshold; needs 6 KiB more union).  Doppler span +-GNSS_ACQ_FD_MAX_HZ in GNSS_ACQ_FD_STEP_HZ bins: +-5 kHz
 * geometry + a +-2 ppm TCXO (3.2 kHz) = 8.2 kHz: +-8000 Hz = 33 bins, the outermost bin edges at +-8250 Hz
 * (+-6000 would miss the b_syd_1p5ppm scenario's satellite at -6.66 kHz; ~+30 % cold-search time).
 * scripts/make_scenarios.py parses this value and flags a scenario whose acq_search_needed_hz lies outside
 * FD_MAX + FD_STEP/2.
 * Checked against the first RF module: its TCXO reads -1.68..-1.76 ppm, i.e. every apparent Doppler
 * +2.70..+2.82 kHz in the receiver's frame (the live hub stream is conjugated, sample_hub.v LIVE_Q_INVERT).
 * +5 kHz geometry + 2.82 kHz = +7.82 kHz lies inside the outer bin edge +8.25 kHz: kept at +-8000 (no
 * change).  If the offset grows past ~-2 ppm, widen this (or centre the search on the measured offset). */
#ifndef GNSS_ACQ_SNAPSHOTS
#if defined(GNSS_SRAM_SIZE) && GNSS_SRAM_SIZE < 0xC000
#define GNSS_ACQ_SNAPSHOTS 1 /* 44 KiB sram: the 3-block union */
#else
#define GNSS_ACQ_SNAPSHOTS 2 /* 48 KiB sram and the host build */
#endif
#endif
#define GNSS_ACQ_BLOCKS_PER_SNAPSHOT 3
#define GNSS_ACQ_MAX_BLOCKS (GNSS_ACQ_SNAPSHOTS * GNSS_ACQ_BLOCKS_PER_SNAPSHOT)
#ifndef GNSS_ACQ_FD_MAX_HZ
#define GNSS_ACQ_FD_MAX_HZ 8000
#endif
#define GNSS_ACQ_FD_STEP_HZ 500
#define GNSS_ACQ_N_BINS ((2 * GNSS_ACQ_FD_MAX_HZ) / GNSS_ACQ_FD_STEP_HZ + 1)
/* Hand-off verification (acqmgr.h): each candidate that will get a channel is searched again on a
 * fresh capture right before the hand-off, GNSS_ACQ_VERIFY_BINS bins GNSS_ACQ_VERIFY_STEP_HZ apart
 * centred on its fine Doppler (the true Doppler lies within ~+-100 Hz of it: 3 x 250 Hz covers it
 * with both parabola neighbours).  0: hand off the sweep results as they are. */
#ifndef GNSS_ACQ_VERIFY_BINS
#define GNSS_ACQ_VERIFY_BINS 3
#endif
#define GNSS_ACQ_VERIFY_STEP_HZ 250
/* Verification attempts per candidate before it is rejected (a 40 dB-Hz satellite sits near the CFAR
 * threshold on 6 blocks: one miss must not cost it its channel). */
#ifndef GNSS_ACQ_VERIFY_TRIES
#define GNSS_ACQ_VERIFY_TRIES 2
#endif
/* Oldest acquisition result handed to a channel: the drift at a ~85 Hz Doppler
 * error is ~0.027 chip/s, so 10 s keeps the code within ~0.3 chip (DLL pull-in +-1 chip).  Verified
 * results are 0.5-3 s old at the hand-off.  0: no limit (only with GNSS_ACQ_VERIFY_BINS = 0, the
 * unverified hand-off that the host regression test reproduces). */
#ifndef GNSS_ACQ_MAX_AGE_MS
#if GNSS_ACQ_VERIFY_BINS > 0
#define GNSS_ACQ_MAX_AGE_MS 10000u
#else
#define GNSS_ACQ_MAX_AGE_MS 0u
#endif
#endif
/* Samples between the moment the channel manager reads SAMPLE_LO and the LD_START_SAMPLE it writes:
 * the LOAD strobe is applied within ~20 clocks; 2 ms covers the CSR writes of all channels and a
 * pre-empting interrupt, and costs nothing (the phase is propagated). */
#define GNSS_LOAD_MARGIN_SAMPLES (2u * GNSS_SAMPLES_PER_MS)
/* A LOAD found late right after its strobe (the counter already past start_sample) is redone once
 * with this larger margin; every late LOAD counts in rx.late_loads = health bit GH_LATE_LOAD. */
#define GNSS_LOAD_RETRY_MARGIN_SAMPLES (4u * GNSS_SAMPLES_PER_MS)
/* Declared target cost of trk_channel_start (LOAD words + CSR writes, from XIP) between the counter
 * read and the strobe: a no-op on the target; the host time model advances the stream by it
 * (realistic time), so the margin itself is exercised.  ~1 ms: the counter moved on by 0.94 ms
 * from 'now' to just after the LOAD, measured on an earlier development board with the debug lines on. */
#ifndef GNSS_LOAD_COST_US
#define GNSS_LOAD_COST_US 1000u
#endif
/* 1: start_channel (rx.c) takes the start sample from the counter read right before the LOAD strobe.
 * 0: the caller's earlier "now", which starts every channel ~120 ms late -- only for the host
 * regression test that proves the time model catches it. */
#ifndef GNSS_HANDOFF_FRESH_START
#define GNSS_HANDOFF_FRESH_START 1
#endif

/* ---- tracking / measurements --------------------------------------------------------------------
 * A fit block is usable when every record in it was in TRACKING and it holds >= this many dumps
 * (a full block is 1000 at 1 Hz). */
#define GNSS_FIT_MIN_DUMPS 900u
#define GNSS_FIX_PERIOD_SAMPLES GNSS_FS_HZ  /* 1 Hz fixes on the sample grid n = k * fs */
/* The fix for boundary N waits until every tracked channel has closed its block at N or this many
 * samples have passed (a channel that stopped delivering records must not stall the fixes). */
#define GNSS_FIX_WAIT_SAMPLES (20u * GNSS_SAMPLES_PER_MS)
/* A LOST channel is restarted once from its last Doppler / code phase;
 * after that its correlator channel takes the next unused acquisition candidate. */
#ifndef GNSS_MAX_RESTARTS
#define GNSS_MAX_RESTARTS 1
#endif
/* No channel in TRACKING for this long after tracking had started: start a new cold search. */
#ifndef GNSS_ALL_LOST_RESTART_MS
#define GNSS_ALL_LOST_RESTART_MS 15000u
#endif
/* A channel whose correlator delivers no record for this long is given up as LOST (rx.c rx_manage): the
 * tracking loops only run on records, so a channel whose LOAD never took effect would otherwise sit in
 * hand-off for good (found by fault injection).  One record arrives per millisecond. */
#ifndef GNSS_SILENT_MS
#define GNSS_SILENT_MS 1000u
#endif
/* Warm-fix convergence tolerance (fix.c; pvt.h tol_m, reference 1e-4 m). */
#ifndef GNSS_PVT_WARM_TOL_M
#define GNSS_PVT_WARM_TOL_M 1e-2
#endif
/* Re-anchor the receiver clock (pvt_rx_time_steer) once |bias| exceeds this (pvt.h). */
#define GNSS_CLOCK_STEER_S 1e-3
/* 1: fix_step moves the receiver clock's anchor to every epoch (pvt_rx_time_rebase: the clock takes
 * n - n0 as int32 and would jump 223.696 s every 223.7 s).  1: the plausibility
 * gate of fix.c (clock bias, jump since the last fix).  0 for either only in the host regression tests
 * that prove their fault injection reproduces the live failure (tests/test_fault_injection.py). */
#ifndef GNSS_CLOCK_REBASE
#define GNSS_CLOCK_REBASE 1
#endif
#ifndef GNSS_FIX_GATE
#define GNSS_FIX_GATE 1
#endif
/* 1: the engine runs the navigation filter (firmware/lib/nav/nav_kf.h) after the snapshot solver and reports its
 * position (register NAV_MODEL 0x75 picks the motion model, 0 = the snapshot solver's fixes alone): the
 * carrier's STM32 engine (firmware/stm32/Makefile).  0: the snapshot solver only -- the FPGA's local engine
 * (the carrier's fall-back images), whose CPU and block RAM have no room for it. */
#ifndef GNSS_KF
#define GNSS_KF 0
#endif
/* 1: the PVT's chi-square fault detection / identification (pvt.h raim_scale; 0 = only the 100 m residual
 * test and the largest-residual exclusion).  1: the tracker's code-lock test
 * (track.h code_lock_blocks; 0 = off).  0 only in the host regression tests that show what each one
 * prevents (tests/test_fault_injection.py). */
#ifndef GNSS_RAIM
#define GNSS_RAIM 1
#endif
#ifndef GNSS_CODE_LOCK
#define GNSS_CODE_LOCK 1
#endif

/* ---- time keeping and the PPS output (timing.h) ---------------------------------------------------
 * GNSS_PPS_WIDTH_SAMPLES: pulse width, 100 ms.  GNSS_PPS_LIMIT_NS: the default of register PPS_LIMIT_NS --
 * the pin is driven only while the clock filter's predicted 1-sigma error at the edge is at or below it
 * (10 us: a hundred times better than chrony gets from internet NTP, and the TCXO model keeps a converged
 * filter under it for ~15 min of holdover).  GNSS_PPS_ARM_MARGIN_SAMPLES: an edge is never armed closer
 * than this to "now", and an armed edge this close is left alone (an interrupt between the counter read
 * and the arm write must not make it LATE).  GNSS_EPOCH_ALIGN_SAMPLES: while the PPS runs, the fix
 * instants sit this far after the UTC second (timing_align): the epoch's NMEA time is then the second the
 * preceding edge marked, and its sentences leave before the next edge (gpsd numbers PPS edges by the fix
 * time it last read). */
#define GNSS_PPS_WIDTH_SAMPLES (GNSS_FS_HZ / 10u)
#ifndef GNSS_PPS_LIMIT_NS
#define GNSS_PPS_LIMIT_NS 10000u
#endif
#define GNSS_PPS_ARM_MARGIN_SAMPLES (20u * GNSS_SAMPLES_PER_MS)
#define GNSS_EPOCH_ALIGN_SAMPLES GNSS_SAMPLES_PER_MS
#define GNSS_PPS_OFFSET_MAX_NS 500000 /* |PPS_OFFSET_NS| is clamped to this (< GNSS_EPOCH_ALIGN_SAMPLES) */

/* ---- time from a held position (fix.c "held position" / "time-only epochs", timing.h TIME-ONLY
 * MEASUREMENTS, docs/guides/held-position.md) -----------------------------------------------------------
 * GNSS_HOLD_SIGMA_MAX_CM: a held position (survey-in or the POS_* registers) is used for timing only while its
 *   1-sigma is at or below this (300 m: <= 1 us on any line of sight, a tenth of the PPS limit).
 * GNSS_TO_SINGLE_MIN_EL_DEG: a single-satellite time solution needs its satellite at least this high (multipath,
 *   troposphere and the held height's error on the line of sight grow toward the horizon); 2+ satellites use
 *   the PVT's 10 deg mask (they cross-check each other).
 * GNSS_TO_SINGLE_MAX_S: single-satellite time solutions feed the clock filter for at most this long after the
 *   last cross-check (an accepted PVT solution, or a consistent time solution from >= 2 satellites); from boot
 *   the clock starts with the first one.  Then holdover until a cross-check.
 * GNSS_SURVEY_WIN_S: survey-in window, slots of the uptime: the fixes inside one window are ONE sample (their
 *   errors persist over the geometry's time scale: height-aided fixes were seen 19-107 m off, ~1 us
 *   of time error that repeats over a whole fix window); GNSS_SURVEY_WIN_MIN_FIXES: a window with fewer
 *   accepted fixes is dropped; GNSS_SURVEY_MIN_WIN: windows before the survey is used; GNSS_SURVEY_NEFF_MAX:
 *   at most this many windows count as independent (the sigma never drops below the mean window sigma /
 *   sqrt of it: GLONASS ground tracks repeat every 8 sidereal days and a one-sided sky's errors with them);
 *   GNSS_SURVEY_SIGMA_MIN_CM: floor (unmodelled biases).
 * GNSS_HOLD_BAD_FIXES: this many accepted fixes in a row more than 5 sigma (fix and held position combined)
 *   from the held position: a register position is refused until it is written again, a survey restarts.
 * Host tests shorten the survey (-DGNSS_SURVEY_WIN_S=...). */
#ifndef GNSS_HOLD_SIGMA_MAX_CM
#define GNSS_HOLD_SIGMA_MAX_CM 30000u
#endif
#ifndef GNSS_TO_SINGLE_MIN_EL_DEG
#define GNSS_TO_SINGLE_MIN_EL_DEG 15.0
#endif
#ifndef GNSS_TO_SINGLE_MAX_S
#define GNSS_TO_SINGLE_MAX_S 3600u
#endif
#ifndef GNSS_SURVEY_WIN_S
#define GNSS_SURVEY_WIN_S 1800u
#endif
#ifndef GNSS_SURVEY_WIN_MIN_FIXES
#define GNSS_SURVEY_WIN_MIN_FIXES 60u
#endif
#ifndef GNSS_SURVEY_MIN_WIN
#define GNSS_SURVEY_MIN_WIN 2u
#endif
#ifndef GNSS_SURVEY_NEFF_MAX
#define GNSS_SURVEY_NEFF_MAX 16.0
#endif
#ifndef GNSS_SURVEY_SIGMA_MIN_CM
#define GNSS_SURVEY_SIGMA_MIN_CM 300u
#endif
#ifndef GNSS_HOLD_BAD_FIXES
#define GNSS_HOLD_BAD_FIXES 30u
#endif

/* ---- correlator service ------------------------------------------------------------------------
 * GNSS_CORR_COALESCE = 1: the 1 kHz tick services every channel's records in one pass (no correlator
 * interrupt).  The interrupt path then runs -- and evicts the flash-resident slow path's I-cache
 * lines -- once per millisecond instead of once per record (n_ch times per ms).
 * 0: one correlator interrupt per record (DUMP_PENDING & IRQ_MASK), lowest latency. */
#ifndef GNSS_CORR_COALESCE
#define GNSS_CORR_COALESCE 1
#endif

/* ---- UART ---------------------------------------------------------------------------------------
 * GNSS_UART_BAUD: the receiver's baud after boot, 8N1 -- NMEA and the binary host protocol alike.  115200:
 * the rate every GNSS viewer opens (docs/guides/map-viewer.md).  The SoC resets at GLONASS_UART_BAUD (soc.h:
 * the LiteX BIOS runs at it; 115200 too on the carrier); where the two differ hal_init() moves the UART to
 * this rate right after the BIOS (runtime tuning word, no bitstream change).  The stream averages
 * ~470 B/s (4 % of the 11.5 kB/s), the worst second ~3.7 kB/s (32 %: the harness debug burst at the
 * hand-off).  The host tools take it from glonass/host_proto.py RECEIVER_BAUD (tests/test_host_proto.py
 * pins the two equal) and from the gnss.bin.soc sidecar (uart_baud=).  Makefile: UART_BAUD=<n>.  Register
 * UART_BAUD (0x1B) is read-only and reports the live rate. */
#ifndef GNSS_UART_BAUD
#define GNSS_UART_BAUD 115200u
#endif
#if GNSS_UART_BAUD < 9600 || GNSS_UART_BAUD > 4000000
#error "GNSS_UART_BAUD must be 9600..4000000 (glonass/host_proto.py UART_BAUD_MIN..MAX)"
#endif
/* hal_reboot: once the UART is idle, hold the reset this long when GNSS_UART_BAUD differs from the reset
 * baud, so a host that wrote REBOOT at GNSS_UART_BAUD has re-opened its port at the BIOS baud before the
 * BIOS's first line (a Windows close + open takes tens of ms). */
#ifndef GNSS_REBOOT_DELAY_MS
#define GNSS_REBOOT_DELAY_MS 200u
#endif

/* ---- queues ------------------------------------------------------------------------------------ */
#define GNSS_MQ_LEN 4       /* per-channel records between two ticks (power of 2; 1-2 in practice) */
#define GNSS_STRQ_LEN 12    /* decoded-string hand-off ISR -> main loop (a string per 2 s per channel) */
/* TX ring: one NMEA epoch (~0.5 kB with a fix, ~0.65 kB with 10 channels incl. $PGLNS) + frames.  The tick
 * moves what fits into the 64-byte UART FIFO: at 115200 that is ~11.5 B/ms (64 B/ms at 1 Mbaud), so a full
 * epoch takes ~45 ms to leave.  No sram for more (static stack headroom ~320 B, host/gnss_map.py). */
#define GNSS_UART_TX_LEN 1024
/* RX ring: 256 B in block RAM; 1 KiB in the SDRAM where the update service runs (the carrier's live SDRAM images,
 * GNSS_FLASH_UPDATE below), whose 263-byte requests must fit whole however long a main-loop pass takes while one
 * arrives (uart.c) */
#ifndef GNSS_UART_RX_LEN
#if defined(GNSS_CODE_IN_SDRAM) && GNSS_CODE_IN_SDRAM && !GNSS_HARNESS && \
    !(defined(GNSS_FLASH_UPDATE) && !GNSS_FLASH_UPDATE)
#define GNSS_UART_RX_LEN 1024
#else
#define GNSS_UART_RX_LEN 256
#endif
#endif

/* ---- NMEA ---------------------------------------------------------------------------------------
 * GNSS_NMEA_GN_TALKER = 1: GGA/RMC/GSA/VTG/ZDA with talker GN, GSV with GL (satellite IDs 65..96);
 * 0: GL everywhere (firmware/lib/nav/nmea.c default).  Runtime register NMEA_CFG overrides. */
#ifndef GNSS_NMEA_GN_TALKER
#define GNSS_NMEA_GN_TALKER 1
#endif

/* ---- debug sentences ($PGLNS,A / H / D, nmea_out.h) ---------------------------------------------
 * GNSS_DEBUG_NMEA = 1: NMEA_CFG_DEBUG set at boot (the harness build: acquisition results, hand-off
 * LOAD words and sampled first records for scripts/handoff_truth.py); the NMEA_CFG register switches
 * them at run time.  A debug line is queued only while GNSS_DBG_TX_RESERVE bytes stay free in the TX
 * ring, so it never displaces a fix sentence or a protocol reply. */
#ifndef GNSS_DEBUG_NMEA
#define GNSS_DEBUG_NMEA 1 /* on in both builds */
#endif
/* Sized when the ring drained at 64 B/ms (1 Mbaud).  At 115200 the harness hand-off burst (6 H + ~21 D lines,
 * ~2 kB in ~120 ms) outruns the line for ~0.2 s: replaying 7 harness logs through a model of the ring skips
 * 1-8 debug lines per run and drops no fix sentence, ring peak 730 of 1023 B.  Keep 384: 640 or more would
 * skip the $PGLNS,P line after every epoch.  A drop that does happen sets HEALTH bit 7 (GH_UART_DROP).
 * The solver's $PGLNS,Q/R/O lines come just before the epoch's fix sentences, in the same pass: they keep
 * the whole epoch output free instead (nmea_out.c epoch_tx_bound, ~540 B at 6 satellites), and an
 * earlier attempt of the epoch logs its Q line only (its other lines would push the last $PGLNS,C out). */
#define GNSS_DBG_TX_RESERVE 384u
#define GNSS_DBG_REC_MS 4000u      /* D lines for the first 4 s of a channel ... */
#define GNSS_DBG_REC_EVERY 250u    /* ... one per 250 records after the first few */

/* ---- scenario player (harness) ------------------------------------------------------------------
 * The GLSC file (glonass/scenario.py) lives in the flash scenario region (docs/fpga/memory-map.md; soc.h
 * names it, these are the same numbers for a build without that header).
 * Refill rule: keep the record FIFO at GNSS_PLAYER_REC_FILL of its 16 entries and both symbol words of every
 * channel queued; the player runs from the 1 kHz tick, so its worst-case service gap is ~1 ms plus the
 * longest interrupt-masked section; the FIFO lead is >= 100 ms at <= 12 channels (records come in 10 Hz
 * rounds) and the symbol lead >= 160 ms. */
#define GNSS_SCENARIO_FLASH_OFFSET 0x110000u
#define GNSS_SCENARIO_MAX_BYTES (960u * 1024u)
#define GNSS_PLAYER_REC_FILL 15u
#define GNSS_PLAYER_MAX_RECS_PER_TICK 4u  /* bounds the tick-tail time (44 B flash reads each) */
#define GNSS_VFE_MAX_CH 12u               /* channels synthesised in sim_frontend.v (N_CH) */
#ifndef GNSS_PLAYER_AUTOSTART
#define GNSS_PLAYER_AUTOSTART 1           /* harness: start playback at boot */
#endif

/* Live build: how long gnss_poll waits after boot for CLKOUT + PLL96 lock + clk96 before reporting
 * GM_FAULT (it keeps retrying once a second after that).  The clock monitor asserts CLKOUT present
 * within about 3 s of power. */
#ifndef GNSS_CLK_WAIT_MS
#define GNSS_CLK_WAIT_MS 5000u
#endif

/* Live build: the sample-clock check (gnss.c sample_clock_check, BOOT_FLAGS bits 5 / 6, SAMPLE_RATE_HZ)
 * counts samples against hal_ticks() over GNSS_SCLK_WINDOW_MS, from GNSS_SCLK_SETTLE_MS after the stream
 * started, both ends read with interrupts masked.  A 200 ms window right at the stream start is too short:
 * a few us of start-up transient at either end is 10 ppm of 200 ms (-10.0 and -0.2 ppm were read for the same
 * oscillators), and an interrupt between the two reads of an end (~600 us) 3000 ppm.
 * 2 s from 0.5 s: 1 us of read jitter = 0.5 ppm, ready 2.5 s after the stream start (the cold search runs
 * ~60 s; the harness build keeps the 200 ms check -- its VFE stream has no CLKOUT start-up). */
#ifndef GNSS_SCLK_SETTLE_MS
#define GNSS_SCLK_SETTLE_MS 500u
#endif
#ifndef GNSS_SCLK_WINDOW_MS
#define GNSS_SCLK_WINDOW_MS 2000u
#endif

/* ---- searching while tracking (docs/firmware/receiver-flow.md) ---------------------------------------------
 * GNSS_SDRAM: the firmware runs from the carrier's SDRAM (= GNSS_CODE_IN_SDRAM, which the Makefile passes
 * for linker_sdram.ld images).
 * GNSS_BG_SEARCH = 1: new satellites are searched in the BACKGROUND while every channel keeps tracking
 * (acqmgr_bg_step): one bounded step per main-loop pass -- a capture, a decimation, or one Doppler bin of ONE
 * block -- started only if it ends GNSS_BG_MARGIN_US before the next fix epoch by the longest time that step
 * took recently, so the 1 Hz fix and the 1 kHz tick never wait for it; the k numbers of the active channels
 * (and of a satellite whose zero-IF image a detection is) are skipped, the oldest-searched k goes first; a
 * detection is verified on fresh snapshots and handed to a free channel.  Its scratch (GNSS_BG_SNAPSHOTS
 * snapshots per k) and the nav cache live in SDRAM (.sdram_bss), the sram union keeps only the tracking
 * state.  No channel is ever dropped for a search: the two re-search rules below are off.  Not on the XIP
 * SoCs: a search needs 17-23 KB of scratch beside the 20 KB tracking state, and the 48 KiB block RAM has
 * ~1.4 KB to spare. */
#ifndef GNSS_SDRAM
#if defined(GNSS_CODE_IN_SDRAM) && GNSS_CODE_IN_SDRAM
#define GNSS_SDRAM 1
#else
#define GNSS_SDRAM 0
#endif
#endif
#ifndef GNSS_BG_SEARCH
#define GNSS_BG_SEARCH (GNSS_SDRAM && !GNSS_HARNESS)
#endif
/* GNSS_FLASH_UPDATE = 1: the flash update service (update.h) and the protocol's 263-byte requests it needs
 * (proto.h PROTO_RX_MAX_PAYLOAD), their buffers in the SDRAM.  The carrier's live SDRAM builds only: an XIP
 * SoC executes from the flash it would rewrite, a harness build streams its scenario from the flash in an
 * interrupt (the master's held chip select would stall it).  Without a flash master in the SoC (soc.py
 * --flash-master) the service answers UPD_NO_FLASH. */
#ifndef GNSS_FLASH_UPDATE
#define GNSS_FLASH_UPDATE (GNSS_SDRAM && !GNSS_HARNESS)
#endif
/* Snapshots per k of the background search, 3 blocks each (at most 5: ACQ_MAX_BLOCKS).  4 = 12 blocks,
 * about 1.5 dB more sensitive than the cold search's 6 (CFAR thresholds acq_ptm_threshold_q8[6] / [12])
 * for twice its CPU per k: the background search has the time, and the satellites it is for are the weak
 * ones -- a riser low in the sky, a partly blocked one. */
#ifndef GNSS_BG_SNAPSHOTS
#define GNSS_BG_SNAPSHOTS 4
#endif
#if GNSS_BG_SNAPSHOTS < 1 || GNSS_BG_SNAPSHOTS * GNSS_ACQ_BLOCKS_PER_SNAPSHOT > 15
#error "GNSS_BG_SNAPSHOTS must be 1..5 (ACQ_MAX_BLOCKS)"
#endif
#ifndef GNSS_BG_MARGIN_US
#define GNSS_BG_MARGIN_US 5000u
#endif
/* A detection on k whose Doppler mirrors that of a satellite TRACKING on -k within this and whose code phase
 * matches it within 2 chips is that satellite's zero-IF image (the live stream shows a strong one):
 * dropped before verification -- the code-lock test would give its channel up again ~1 s after every hand-off. */
#define GNSS_BG_IMAGE_HZ 400
/* GNSS_REHANDOFF = 1 (live XIP builds with the 48 KiB sram): a re-search saves the state of
 * every TRACKING channel (k, Doppler and its rate over the last ~16 s, the last code epoch and replica
 * phase), sweeps only the other k, and afterwards hands those satellites straight back from that state
 * extrapolated to the hand-off -- no search for them, ephemeris restored from the nav cache, the satellite
 * time carried over (rx_coarse_save) so the first string re-anchors them: the fix resumes seconds after the
 * sweep instead of a frame collection (~30 s) later.  Up to GNSS_REHANDOFF_MAX_MS after the save (the
 * 32-bit code-phase propagation; the Doppler-rate extrapolation); an older state is searched for again.
 * Off in the 44 KiB SoCs (296 B of block RAM to spare). */
#ifndef GNSS_REHANDOFF
#if !GNSS_HARNESS && !GNSS_BG_SEARCH && !(defined(GNSS_SRAM_SIZE) && GNSS_SRAM_SIZE < 0xC000)
#define GNSS_REHANDOFF 1
#else
#define GNSS_REHANDOFF 0
#endif
#endif
#define GNSS_REHANDOFF_MAX_MS 100000u
/* GNSS_NAV_CACHE: the ephemeris (raw immediate data of strings 1-5) of a channel that stops -- LOST, a
 * re-search, a stream restart -- is kept per FDMA k and given to the next channel started on that k within
 * GNSS_NAV_CACHE_MS: the satellite on k is the same one (antipodal slots share k and are never both
 * visible; the other one rises ~50 min or more after this one sets), and 30 min is the solver's ephemeris
 * age limit (pvt.c max_eph_age_s).  A new string 1-4 set replaces it as usual.  14 entries x 80 B: in the
 * sram union's tail that neither view uses on the 48 KiB SoCs (gnss.c), in SDRAM on the SDRAM SoCs. */
#ifndef GNSS_NAV_CACHE
#if !GNSS_HARNESS && !(defined(GNSS_SRAM_SIZE) && GNSS_SRAM_SIZE < 0xC000 && !GNSS_SDRAM)
#define GNSS_NAV_CACHE 1
#else
#define GNSS_NAV_CACHE 0
#endif
#endif
#define GNSS_NAV_CACHE_MS 1800000u

/* GNSS_FE_RESEND_NOSIG_MS: the MAX2769B keeps its configuration in volatile registers, and the FPGA sends it
 * only once, after configuration (gateware max2769b_spi: power-on reset, a soft reset does not send it).  The
 * chip resetting in a supply or clock glitch left the receiver searching noise until the FPGA was configured
 * again (seen on an earlier development board: 104,216 CDC drops, then 23 h without a satellite; the
 * registers read back constants, so nothing showed it).  Live builds send the words again when the clocks
 * return after a loss, when the stream fault counters move, and when no navigation string has passed its
 * Hamming check for this long: the one proof that real signal arrives (noise and CW tones decode none: 19,800
 * channel reports of that outage show no ephemeris, anchor or slot).  0 disables the last rule.  Sending
 * costs ~300 us and is harmless to a front end that kept its configuration. */
#ifndef GNSS_FE_RESEND_NOSIG_MS
#define GNSS_FE_RESEND_NOSIG_MS 300000u
#endif
/* GNSS_FE_CHIPEN_EVERY: every n-th firing of that no-signal rule cycles the MAX2769B's CHIPEN (1 -> 0 -> 1, then
 * the configuration; hal_spi_cycle, the carrier's CLKOUT watchdog) instead of only sending the words.  Seen once
 * on the first carrier: a power-up with CLKOUT but a front end putting out CW tones (7 channels "tracked" at 50 -
 * 100 dB-Hz, no string for 18 h); the rule sent the words 41 times without effect, a power cycle cleared it.  The
 * datasheet has no reset command and SHDN / IDLE are tied high on the module, so CHIPEN is the nearest lever
 * (untested against that state).  2 (the default) alternates: plain, CHIPEN, plain, ... -- the plain send keeps
 * the CPU running and clears lost registers, while CHIPEN = 0 stops CLKOUT, so on the carrier the CPU is reset and
 * boots again (that also restarts this count: from boot the sequence is plain at 5 min, CHIPEN at 10 min, and so
 * on) and the STM32 runs on HSI16 for ~15 ms.  1 = CHIPEN every time, 0 = never (the plain send only).  SoCs
 * without the watchdog (--no-clkout-wdog) send the words instead.  Register 0x77 FE_CYCLES counts the cycles. */
#ifndef GNSS_FE_CHIPEN_EVERY
#define GNSS_FE_CHIPEN_EVERY 2u
#endif
#define GNSS_FE_RESEND_FAULT_MIN_MS 1000u /* a storm of stream faults sends at most this often */

/* Live build: with fewer than 4 satellites tracked and no fix for this long after a hand-off, start a
 * new search (gnss.c GM_TRACK).  0 disables it (the harness default: its scenarios have >= 6; and the
 * background search, which never drops a channel). */
#ifndef GNSS_RESEARCH_NOFIX_MS
#if GNSS_HARNESS || GNSS_BG_SEARCH
#define GNSS_RESEARCH_NOFIX_MS 0u
#else
#define GNSS_RESEARCH_NOFIX_MS 60000u /* short: more sweeps to catch 4 at once */
#endif
#endif
/* Live build: with only a height-aided (2D) fix and fewer than 4 channels tracking, a new search this long
 * after the hand-off (gnss.c GM_TRACK).  0 disables it (the harness, the background search).  With
 * GNSS_REHANDOFF: not with 4 or more TRACKING -- a 4th
 * satellite makes the fix 3D by itself once its ephemeris is in, and a search would have thrown it away;
 * and after a search that found no new satellite the next one waits twice as long, up to
 * GNSS_RESEARCH_2D_MAX_MS (a change in the tracked set brings the interval back): each costs the 2D fix for
 * the sweep (~45 s), and a rise into a window antenna's 120 deg of sky is a ~0.6 per hour event. */
#ifndef GNSS_RESEARCH_2D_MS
#if GNSS_HARNESS || GNSS_BG_SEARCH
#define GNSS_RESEARCH_2D_MS 0u
#else
#define GNSS_RESEARCH_2D_MS 900000u
#endif
#endif
#ifndef GNSS_RESEARCH_2D_MAX_MS
#define GNSS_RESEARCH_2D_MAX_MS (4u * GNSS_RESEARCH_2D_MS)
#endif

#endif
