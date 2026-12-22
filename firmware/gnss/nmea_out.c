/* nmea_out.c -- see nmea_out.h. */
#include "nmea_out.h"

#include "acqmgr.h"
#include "fix.h"
#include "gnss.h"
#include "gnss_cfg.h"
#include "hal.h"
#include "player.h"
#include "pvt.h"
#include "rx.h"
#include "timing.h"
#include "uart.h"

uint32_t nmea_cfg;

void nmea_out_init(void)
{
	nmea_cfg = NMEA_CFG_ALL | (GNSS_NMEA_GN_TALKER ? NMEA_CFG_TALKER_GN : 0u) | (GNSS_DEBUG_NMEA ? NMEA_CFG_DEBUG : 0u);
}

/* The epoch's sentences: the engine's position sentences (engine.h), then the $PGLNS lines. */
void nmea_out_epoch(void)
{
#if GNSS_ENGINE != 1 /* (GNSS_ENGINE 1: the STM32 writes them) */
	engine_emit_epoch();
#endif
	if (nmea_cfg & NMEA_CFG_PGLNS) {
		nmea_out_time();
		nmea_out_status();
	}
}

/* ---- $PGLNS ------------------------------------------------------------------------------------ */
static void finish(sbuf_t *s)
{
	nt_seal(s);
	uart_tx_msg(s->b, (uint32_t)s->n);
}

/* $PGLNS,T: the clock filter and the PPS (nmea_out.h).  Fields capped so the sentence stays <= 81 bytes. */
void nmea_out_time(void)
{
	timing_report_t r;
	sbuf_t s;
	timing_report(&r);
	s.n = 0;
	nt_s(&s, "$PGLNS,T,");
	nt_c(&s, r.state);
	nt_c(&s, ',');
	if (r.state == 'V' || r.state == 'H' || r.state == 'E')
		nt_u(&s, r.unc_ns);
	nt_c(&s, ',');
	if (r.has_clock)
		nt_i(&s, r.bias_ns);
	nt_c(&s, ',');
	if (r.has_clock)
		nt_i(&s, r.drift_ppt);
	nt_c(&s, ',');
	nt_u(&s, r.holdover_s);
	nt_c(&s, ',');
	nt_c(&s, r.pps);
	nt_c(&s, ',');
	nt_u(&s, tm_cfg.edges % 1000000u);
	nt_c(&s, ',');
	nt_u(&s, tm_cfg.lates > 9999u ? 9999u : tm_cfg.lates);
	nt_c(&s, ',');
	nt_i(&s, tm_cfg.offset_ns);
	nt_c(&s, ',');
	nt_u(&s, tm_cfg.rejects > 9999u ? 9999u : tm_cfg.rejects);
	nt_c(&s, ',');
	switch (fix.ts) { /* the epoch's time source (engine.h TS_*) */
	case TS_FIX: nt_c(&s, 'F'); break;
	case TS_FIX_AIDED: nt_c(&s, 'A'); break;
	case TS_HOLD:
	case TS_HOLD_SINGLE:
		nt_c(&s, 'P');
		nt_u(&s, fix.ts_n > 9u ? 9u : fix.ts_n);
		break;
	default: nt_c(&s, '-'); break;
	}
	finish(&s);
}

static char mode_letter(void)
{
	switch (gnss.mode) {
	case GM_BOOT: return 'B';
	case GM_ACQ: return 'A';
	case GM_TRACK: return fix.valid ? 'F' : 'T';
	case GM_STOPPED: return 'X';
	default: return 'E';
	}
}

static char player_letter(void)
{
	static const char L[] = "NRPGDS"; /* none ready primed running(Go) done stopped */
	return player.state < 6 ? L[player.state] : '?';
}

void nmea_out_status(void)
{
	sbuf_t s;
	uint32_t c, first;
	s.n = 0;
	nt_s(&s, "$PGLNS,S,");
	nt_u(&s, gnss.ms / 1000u);
	nt_c(&s, ',');
	nt_c(&s, mode_letter());
	if (gnss.mode == GM_ACQ && acqmgr_current_k() != 99) {
		int k = acqmgr_current_k();
		nt_c(&s, k < 0 ? '-' : '+');
		nt_u(&s, (uint32_t)(k < 0 ? -k : k));
	}
	nt_c(&s, ',');
	nt_u(&s, gnss.cpu_permille / 10u);
	nt_c(&s, ',');
	nt_u(&s, gnss.isr_max_us);
	nt_c(&s, ',');
	nt_u(&s, rx_n_tracking());
	nt_c(&s, ',');
	nt_u(&s, fix.valid ? fix.last_n_used : 0u);
	nt_c(&s, ',');
	nt_x(&s, gnss.health);
	nt_c(&s, ',');
	if (gnss.harness) {
		nt_c(&s, player_letter());
		nt_u(&s, player_progress_s());
	} else {
		nt_c(&s, '-');
	}
	finish(&s);
	if (!rx.t)
		return;
	for (first = 0; first < rx.n_hw; first += 5u) {
		s.n = 0;
		nt_s(&s, "$PGLNS,C,");
		nt_u(&s, first);
		for (c = first; c < first + 5u && c < rx.n_hw; c++) {
			const gch_t *g = &rx.t->ch[c];
			int32_t cdb = rx_cn0_cdb((uint8_t)c);
			nt_c(&s, ',');
			if (g->state != CH_ACTIVE && rx_state_letter((uint8_t)c) != 'L') {
				nt_c(&s, '-');
				continue;
			}
			nt_c(&s, g->k < 0 ? '-' : '+');
			nt_u(&s, (uint32_t)(g->k < 0 ? -g->k : g->k));
			nt_c(&s, rx_state_letter((uint8_t)c));
			nt_i(&s, cdb == INT32_MIN ? 0 : (cdb + 50) / 100);
			if (g->have_eph)
				nt_c(&s, 'E');
			if (g->anchored)
				nt_c(&s, 'A');
			if (g->slot)
				nt_c(&s, 'S');
		}
		finish(&s);
	}
}

/* ---- debug sentences (NMEA_CFG_DEBUG) ----------------------------------------------------------- */
uint32_t nmea_dbg_skipped; /* debug lines not queued (TX ring below the reserve) */

static int dbg_room(void)
{
	if (!(nmea_cfg & NMEA_CFG_DEBUG))
		return 0;
	if (uart_tx_free() < GNSS_DBG_TX_RESERVE + NMEA_MAX_SENTENCE) {
		nmea_dbg_skipped++;
		return 0;
	}
	return 1;
}

/* Upper bound of the epoch output nmea_out_epoch queues next: ZDA, GGA, RMC, GSA, VTG and $PGLNS,S at
 * their longest, one GSV per 4 satellites in view (fix.c build_view: active channels with a slot) and one
 * $PGLNS,C per 5 channels.  The solver's debug lines come out just before it, in the same main-loop pass
 * (found by fault injection: two solver attempts' Q/R/O lines, ~550 B, + the epoch's ~500 B overran the
 * 1023 B ring and dropped the last $PGLNS,C -- GH_UART_DROP; on the target the same happens at 115200 baud
 * from ~7 satellites, as the ring drains ~11 B/ms): they are queued only while this much stays free, so a
 * debug line yields to the fix sentences, never the other way round (skipped lines count in
 * nmea_dbg_skipped). */
uint32_t nmea_out_epoch_tx_bound(void)
{
	uint32_t n_view = 0, n_act = 0, c;
	if (rx.t)
		for (c = 0; c < rx.n_hw; c++) {
			n_act += rx.t->ch[c].state == CH_ACTIVE;
			n_view += rx.t->ch[c].state == CH_ACTIVE && rx.t->ch[c].slot;
		}
	if (n_view > 12u)
		n_view = 12u; /* (GSA's 12 fields; GSV is bounded by the channels anyway) */
	/* bytes incl. CRLF, at their longest: ZDA 38 + GGA 77 + RMC 76 + VTG 40 + $PGLNS,T 81 + $PGLNS,S 44 = 356;
	 * GSA 39 + 2 per used slot; GSV 20 per line (4 satellites) + 13 per satellite; $PGLNS,C 15 per line (5
	 * channels) + 9 per active channel + 2 per idle one.  (6 satellites: 614 B.) */
	return 356u + 39u + 2u * n_view + 20u * ((n_view + 3u) / 4u) + 13u * n_view + 15u * ((rx.n_hw + 4u) / 5u) +
	       9u * n_act + 2u * (rx.n_hw - n_act);
}

void nmea_out_dbg_acq(const acq_result_t *r, unsigned flags)
{
	sbuf_t s;
	if (!dbg_room())
		return;
	s.n = 0;
	nt_s(&s, "$PGLNS,A,");
	nt_u(&s, gnss.ms);
	nt_c(&s, ',');
	nt_k(&s, r->k);
	nt_c(&s, ',');
	nt_u(&s, (uint32_t)(r->detected_ptm ? 1u : 0u) | (r->detected ? 2u : 0u) | flags);
	nt_c(&s, ',');
	nt_i(&s, r->doppler_fine_hz);
	nt_c(&s, ',');
	nt_x(&s, r->code_phase_fine_q16);
	nt_c(&s, ',');
	nt_x(&s, (uint32_t)r->ref_sample);
	nt_c(&s, ',');
	nt_i(&s, r->ptm_q8);
	nt_c(&s, ',');
	nt_i(&s, r->cn0_x10);
	finish(&s);
}

void nmea_out_dbg_prof(uint32_t nmea_ticks, uint32_t epoch_ticks, uint32_t epoch_isr_ticks)
{
	sbuf_t s;
	const uint32_t us = HAL_TICK_HZ / 1000000u;
	if (!dbg_room())
		return;
	s.n = 0;
	nt_s(&s, "$PGLNS,P,");
	nt_u(&s, gnss.ms);
	nt_c(&s, ',');
	nt_u(&s, fix.t_meas / us);
	nt_c(&s, ',');
	nt_u(&s, fix.t_pvt / us);
	nt_c(&s, ',');
	nt_u(&s, fix.t_report / us);
	nt_c(&s, ',');
	nt_u(&s, nmea_ticks / us);
	nt_c(&s, ',');
	nt_u(&s, epoch_ticks / us);
	nt_c(&s, ',');
	nt_u(&s, epoch_isr_ticks / us);
	nt_c(&s, ',');
	nt_u(&s, fix.last_iter);
	nt_c(&s, ',');
	nt_u(&s, fix.last_n_obs);
	finish(&s);
}

void nmea_out_dbg_handoff(uint8_t c, int k, const trk_load_t *ld, uint32_t now_after, uint32_t ref_sample)
{
	sbuf_t s;
	if (!dbg_room())
		return;
	s.n = 0;
	nt_s(&s, "$PGLNS,H,");
	nt_u(&s, gnss.ms);
	nt_c(&s, ',');
	nt_u(&s, c);
	nt_c(&s, ',');
	nt_k(&s, k);
	nt_c(&s, ',');
	nt_x(&s, ld->start_sample);
	nt_c(&s, ',');
	nt_x(&s, now_after);
	nt_c(&s, ',');
	nt_u(&s, ld->code_chip);
	nt_c(&s, ',');
	nt_x(&s, ld->code_frac);
	nt_c(&s, ',');
	nt_x(&s, ld->carr_fcw);
	nt_c(&s, ',');
	nt_x(&s, ref_sample);
	finish(&s);
}

static uint32_t abs32u(int32_t v) { return v < 0 ? (uint32_t)(-v) : (uint32_t)v; }

void nmea_out_dbg_rec(uint8_t c, const volatile uint32_t *mb, char state)
{
	sbuf_t s;
	uint32_t w[16], i;
	if (!dbg_room())
		return;
	for (i = 0; i < 16; i++)
		w[i] = mb[i];
	if ((w[0] >> 16) != (w[15] & 0xFFFFu)) /* torn: being rewritten */
		return;
	s.n = 0;
	nt_s(&s, "$PGLNS,D,");
	nt_u(&s, c);
	nt_c(&s, ',');
	nt_u(&s, w[0] >> 16);
	nt_c(&s, ',');
	nt_x(&s, w[7]);
	nt_c(&s, ',');
	nt_x(&s, w[8]);
	nt_c(&s, ',');
	nt_i(&s, (int32_t)w[3]);
	nt_c(&s, ',');
	nt_i(&s, (int32_t)w[4]);
	nt_c(&s, ',');
	nt_u(&s, abs32u((int32_t)w[1]) + abs32u((int32_t)w[2]));
	nt_c(&s, ',');
	nt_u(&s, abs32u((int32_t)w[5]) + abs32u((int32_t)w[6]));
	nt_c(&s, ',');
	nt_x(&s, w[11]);
	nt_c(&s, ',');
	nt_c(&s, state);
	finish(&s);
}
