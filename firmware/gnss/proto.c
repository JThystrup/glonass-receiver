/* proto.c -- see proto.h. */
#include "proto.h"

#include "acqmgr.h"
#include "corr.h"
#include "fix.h"
#include "gnss.h"
#include "gnss_cfg.h"
#include "hal.h"
#include "led_status.h"
#include "nmea_out.h"
#include "player.h"
#include "rx.h"
#include "timing.h"
#include "uart.h"
#include "update.h"

uint32_t proto_frames, proto_bad_crc;

enum { S_SYNC0 = 0, S_SYNC1, S_TYPE, S_LEN0, S_LEN1, S_PAYLOAD, S_CRC0, S_CRC1 };

/* With the update service the 263-byte buffer lives in the SDRAM (.sdram_bss: not zeroed, proto_init sets the
 * state; the buffer is written before it is read) */
static struct {
	uint8_t state, type;
	uint16_t len, pos, crc_rx;
	uint8_t buf[PROTO_RX_MAX_PAYLOAD];
} p
#if defined(__riscv) && GNSS_FLASH_UPDATE
    __attribute__((section(".sdram_bss")))
#endif
    ;

void proto_init(void) { p.state = S_SYNC0; }

uint16_t proto_crc16(const uint8_t *d, uint32_t n, uint16_t crc)
{
	uint32_t i;
	int b;
	for (i = 0; i < n; i++) {
		crc ^= (uint16_t)((uint16_t)d[i] << 8);
		for (b = 0; b < 8; b++)
			crc = (uint16_t)((crc & 0x8000u) ? ((uint32_t)crc << 1) ^ 0x1021u : (uint32_t)crc << 1);
	}
	return crc;
}

static void put32(uint8_t *d, uint32_t v)
{
	d[0] = (uint8_t)v;
	d[1] = (uint8_t)(v >> 8);
	d[2] = (uint8_t)(v >> 16);
	d[3] = (uint8_t)(v >> 24);
}

static void send_frame(uint8_t type, const uint8_t *payload, uint16_t len)
{
	uint8_t f[5 + 64 + 2];
	uint16_t crc;
	uint32_t i;
	if (len > 64)
		return;
	f[0] = 0xA5;
	f[1] = 0x5A;
	f[2] = type;
	f[3] = (uint8_t)len;
	f[4] = (uint8_t)(len >> 8);
	for (i = 0; i < len; i++)
		f[5 + i] = payload[i];
	crc = proto_crc16(f + 2, 3u + len, 0xFFFFu);
	f[5 + len] = (uint8_t)crc;
	f[6 + len] = (uint8_t)(crc >> 8);
	uart_tx_msg(f, 7u + len);
}

void proto_send(uint8_t type, const uint8_t *payload, uint16_t len) { send_frame(type, payload, len); }

#if GNSS_SEARCH_STATS
static uint32_t sat16(uint32_t v) { return v > 0xFFFFu ? 0xFFFFu : v; }
#endif

static uint32_t reg_read(uint8_t a)
{
	uint64_t now;
	switch (a) {
	case PR_ID: return GNSS_ID_VALUE;
	case PR_UPTIME_S: return gnss.ms / 1000u;
	case PR_MAX2769B_CONF1:
	case PR_MAX2769B_CONF1 + 1:
	case PR_MAX2769B_CONF1 + 2:
	case PR_MAX2769B_CONF1 + 3:
	case PR_MAX2769B_CONF1 + 4: return hal_spi_word(a - PR_MAX2769B_CONF1) & 0x0FFFFFFFu;
	case PR_UART_BAUD: return hal_uart_baud();
	case PR_BUILD_ID: return hal_build_id();
	case PR_BUILD_FLAGS: return hal_build_flags() | BF_GNSS | (gnss.harness ? BF_HARNESS : 0u);
	case PR_MODE: return gnss.mode;
	case PR_TRACKED: return rx_n_tracking();
	case PR_FIXES: return fix.fixes;
	case PR_CPU_PERMILLE: return gnss.cpu_permille;
	case PR_HEALTH: return gnss.health;
	case PR_NMEA_CFG: return nmea_cfg;
	case PR_SAMPLE_LO: return (uint32_t)gnss_sample_now();
	case PR_SAMPLE_HI:
		now = gnss_sample_now();
		return (uint32_t)(now >> 32);
	case PR_SCN_STATE: return player.state;
	case PR_SCN_NEXT_RECORD: return player.next_record;
	case PR_ISR_MAX_US: return gnss.isr_max_us;
	case PR_TTFF_MS: return fix.first_fix_sample ? (uint32_t)(fix.first_fix_sample / GNSS_SAMPLES_PER_MS) : 0u;
	case PR_LAT_E7: return (uint32_t)fix.lat_e7;
	case PR_LON_E7: return (uint32_t)fix.lon_e7;
	case PR_ALT_MSL_CM: return (uint32_t)fix.alt_msl_cm;
	case PR_BOOT_FLAGS: return gnss.boot_flags;
	case PR_ACQ_CAND: {
		uint32_t m = 0, i;
		for (i = 0; i < acq_summary.n_cand; i++)
			m |= 1u << (acq_summary.cand[i] + 7);
		return m;
	}
	case PR_SAMPLE_RATE_HZ: return gnss.sample_rate_hz;
	case PR_STACK_PEAK: return hal_stack_peak();
	case PR_STACK_SIZE: return hal_stack_size();
	case PR_LED: return led_status_reg();
	case PR_STREAM_TIMEOUTS: return hal_stream_fault_counter(0);
	case PR_STREAM_CDC_DROPS: return hal_stream_fault_counter(1);
	case PR_STREAM_LIVE_DROPS: return hal_stream_fault_counter(2);
	case PR_STREAM_FAULTS_BASE: return gnss_stream_faults_base();
	case PR_ALT_HOLD_CM: return (uint32_t)fix_alt_hold();
	case PR_FIXES_2D: return fix.fixes_2d;
	case PR_CODE_LOSSES: return rx.code_losses;
	case PR_PPS_CFG: return tm_cfg.cfg;
	case PR_PPS_OFFSET_NS: return (uint32_t)tm_cfg.offset_ns;
	case PR_PPS_LIMIT_NS: return tm_cfg.limit_ns;
	case PR_PPS_STATE: return timing_state_reg();
	case PR_PPS_EDGES: return tm_cfg.edges;
	case PR_PPS_LATES: return tm_cfg.lates;
	case PR_TIME_UNC_NS: return timing_unc_reg();
	case PR_TIME_REJECTS: return tm_cfg.rejects;
	case PR_POS_LAT_E7: return (uint32_t)fix_hold_reg(0);
	case PR_POS_LON_E7: return (uint32_t)fix_hold_reg(1);
	case PR_POS_HGT_CM: return (uint32_t)fix_hold_reg(2);
	case PR_POS_SIGMA_CM: return fix_hold_sigma_reg();
	case PR_POS_STATE: return fix_hold_state_reg();
	case PR_TIME_SRC_CFG: return fix_hold_cfg();
	case PR_TIME_SRC: return fix_time_src_reg();
	case PR_TIME_ONLY_COUNT: return fix_time_only_count();
	case PR_NAV_MODEL: return fix_nav_model();
	case PR_KF_STATUS: return fix_kf_status();
#if !GNSS_HARNESS
	case PR_FE_WRITES: return hal_spi_writes();
	case PR_FE_CYCLES: {
		uint32_t n = gnss_fe_nosig_count();
		return (hal_spi_cycles() & 0xFFFFu) | (n > 0xFFFFu ? 0xFFFFu : n) << 16;
	}
	case PR_FE_WDOG: {
		uint32_t ev = hal_spi_wdog(), rec = ev >> 16, last = hal_spi_wdog_last();
		return (ev & 0xFFFFu) | (rec > 255u ? 255u : rec) << 16 | (last > 255u ? 255u : last) << 24;
	}
	case PR_ENGINE: return fix_engine_reg(0) | (fix_engine_reg(3) > 255u ? 255u : fix_engine_reg(3)) << 8 | fix_engine_reg(1) << 16;
	case PR_ENGINE_SHADOW: {
		uint32_t req = fix_engine_reg(5) & 0xFFFFu, out = fix_engine_reg(5) >> 16;
		return (fix_engine_reg(4) & 0xFFFFu) | (req > 255u ? 255u : req) << 16 | (out > 255u ? 255u : out) << 24;
	}
#endif
#if GNSS_SEARCH_STATS
	case PR_CH_DROPS: return gnss.ch_drops;
	case PR_RESEARCHES: return sat16(gnss.researches) | (gnss.research_2d_ms / 60000u) << 16;
#if GNSS_REHANDOFF
	case PR_HANDBACKS: return sat16(rx.rehandoffs) | sat16(rx.nav_restored) << 16;
#elif GNSS_NAV_CACHE
	case PR_HANDBACKS: return sat16(rx.nav_restored) << 16;
#endif
	case PR_BG_CPU_PERMILLE: return gnss.bg_permille;
#if GNSS_BG_SEARCH
	case PR_BG_SEARCH:
		return (acq_summary.bg_k == 99 ? 0xFFu : (uint32_t)(acq_summary.bg_k + 7) & 0xFFu) |
		       (acq_summary.bg_found > 0xFFu ? 0xFFu : acq_summary.bg_found) << 8 | sat16(acq_summary.bg_searched) << 16;
#else
	case PR_BG_SEARCH: return 0xFFu;
#endif
	case PR_BG_LATE: return gnss.bg_late;
#endif
	default: return 0;
	}
}

static void reg_write(uint8_t a, uint32_t v)
{
	switch (a) {
	case PR_PARK:
		if (v == PARK_MAGIC) {
			if (uart_park_taken) /* the RX interrupt acted on this very frame (uart.c) */
				uart_park_taken--;
			else
				hal_park(); /* never returns */
		}
		break;
	case PR_REBOOT:
		/* not while the flash is half-written (update.h "reset interlock"): the BIOS would boot a broken slot */
		if (v == REBOOT_MAGIC && !update_active()) {
			/* the last sentences out first (a full ring: ~90 ms at 115200).  Interrupts masked meanwhile:
			 * the tick's uart_tx_drain is the other consumer of tx_tail, and a reset follows anyway */
			uint32_t ie = hal_irq_save();
			while (!uart_tx_empty())
				uart_tx_drain();
			hal_irq_restore(ie);
			hal_reboot();
		}
		break;
	case PR_HEALTH: gnss.health &= ~v; break;
#if !GNSS_HARNESS
	case PR_FE_WRITES:
		if (v == FE_RESEND_MAGIC)
			gnss_fe_resend();
		break;
	case PR_FE_CYCLES:
		if (v == FE_CYCLE_MAGIC && !update_active()) /* the same interlock: the cycle resets this CPU */
			gnss_fe_cycle(); /* on the carrier the CPU is reset: no reply to this write */
		break;
#endif
	case PR_ALT_HOLD_CM: fix_set_alt_hold((int32_t)v); break;
	case PR_PPS_CFG: timing_set_cfg(v); break;
	case PR_PPS_OFFSET_NS: timing_set_offset((int32_t)v); break;
	case PR_PPS_LIMIT_NS: timing_set_limit(v); break;
	case PR_POS_LAT_E7: fix_hold_stage(0, (int32_t)v); break;
	case PR_POS_LON_E7: fix_hold_stage(1, (int32_t)v); break;
	case PR_POS_HGT_CM: fix_hold_stage(2, (int32_t)v); break;
	case PR_POS_SIGMA_CM: fix_hold_commit(v); break;
	case PR_POS_STATE:
		if (v == 0u)
			fix_hold_clear();
		break;
	case PR_TIME_SRC_CFG: fix_hold_set_cfg(v); break;
	case PR_NAV_MODEL: fix_set_nav_model(v); break;
	case PR_NMEA_CFG:
		nmea_cfg = v;
		fix_nmea_cfg_changed();
		break;
	case PR_SCN_STATE: gnss_scenario_cmd((int)v); break;
	case PR_ISR_MAX_US: gnss.isr_max_us = 0; break;
	case PR_LED: led_status_hold(v, gnss.ms); break; /* led-test (magic checked there) */
	default: break;
	}
}

static void scenario_reply(uint8_t op)
{
	uint8_t d[40];
	d[0] = op;
	d[1] = player.state;
	d[2] = (uint8_t)player.error;
	d[3] = player.n_ch;
	put32(d + 4, (uint32_t)gnss_sample_now());
	put32(d + 8, player.n_samples);
	put32(d + 12, player.next_record);
	put32(d + 16, player.n_records);
	put32(d + 20, (uint32_t)player.min_lead);
	put32(d + 24, player.max_gap);
	put32(d + 28, player.late_pushes);
	put32(d + 32, player.vfe_sticky);
	put32(d + 36, player.underflow);
	send_frame(PT_SCN_REP, d, sizeof d);
}

static void status_reply(void)
{
	uint8_t d[32];
	d[0] = gnss.mode;
	d[1] = (uint8_t)rx_n_tracking();
	d[2] = fix.valid ? fix.last_n_used : 0u;
	d[3] = fix.valid;
	put32(d + 4, fix.fixes);
	put32(d + 8, (uint32_t)fix.lat_e7);
	put32(d + 12, (uint32_t)fix.lon_e7);
	put32(d + 16, (uint32_t)fix.alt_msl_cm);
	put32(d + 20, gnss.health);
	put32(d + 24, gnss.cpu_permille);
	put32(d + 28, gnss.ms / 1000u);
	send_frame(PT_RX_STATUS_REP, d, sizeof d);
}

static void execute(void)
{
	uint8_t r[5];
	proto_frames++;
	switch (p.type) {
	case PT_ID_REQ: {
		static const char id[] = GNSS_ID_STRING;
		static const char h[] = " harness", l[] = " live";
		uint8_t s[sizeof id + sizeof h];
		uint32_t n = 0, i;
		for (i = 0; id[i]; i++)
			s[n++] = (uint8_t)id[i];
		for (i = 0; (gnss.harness ? h : l)[i]; i++)
			s[n++] = (uint8_t)(gnss.harness ? h : l)[i];
		send_frame(PT_ID_REP, s, (uint16_t)n);
		break;
	}
	case PT_REG_WR:
		if (p.len >= 5)
			reg_write(p.buf[0], (uint32_t)p.buf[1] | ((uint32_t)p.buf[2] << 8) | ((uint32_t)p.buf[3] << 16) |
			                        ((uint32_t)p.buf[4] << 24));
		break;
	case PT_REG_RD:
		if (p.len >= 1) {
			r[0] = p.buf[0];
			put32(r + 1, reg_read(p.buf[0]));
			send_frame(PT_REG_RD_REP, r, 5);
		}
		break;
	case PT_SCN_CTRL: {
		uint8_t op = p.len >= 1 ? p.buf[0] : 0;
		gnss_scenario_cmd(op);
		scenario_reply(op);
		break;
	}
	case PT_RX_STATUS: status_reply(); break;
	case PT_UPDATE: update_frame(p.buf, p.len, gnss.ms); break;
	default: break;
	}
}

int proto_poll(void)
{
	int c, n = 0, gap;
	/* The inter-byte timeout is measured by the RX interrupt (uart_rx_get_gap), not between two
	 * main-loop passes (a pass can last 58 ms -- an acquisition step -- or seconds -- a fix -- and the
	 * rest of a frame that arrived meanwhile must not be thrown away).  A partial frame is dropped
	 * only when its next byte came after a gap, or when nothing is waiting and the line has been idle
	 * for longer than the timeout. */
	if (p.state != S_SYNC0 && uart_rx_empty() &&
	    (uint32_t)(hal_ticks() - uart_rx_last_tick) > PROTO_TIMEOUT_TICKS)
		p.state = S_SYNC0;
	while ((c = uart_rx_get_gap(&gap)) >= 0) {
		uint8_t b = (uint8_t)c;
		if (gap)
			p.state = S_SYNC0;
		switch (p.state) {
		case S_SYNC0:
			if (b == 0xA5)
				p.state = S_SYNC1;
			break;
		case S_SYNC1: p.state = b == 0x5A ? S_TYPE : (b == 0xA5 ? S_SYNC1 : S_SYNC0); break;
		case S_TYPE:
			p.type = b;
			p.state = S_LEN0;
			break;
		case S_LEN0:
			p.len = b;
			p.state = S_LEN1;
			break;
		case S_LEN1:
			p.len = (uint16_t)(p.len | (b << 8));
			p.pos = 0;
			p.state = p.len > PROTO_RX_MAX_PAYLOAD ? S_SYNC0 : (p.len ? S_PAYLOAD : S_CRC0);
			break;
		case S_PAYLOAD:
			p.buf[p.pos++] = b;
			if (p.pos == p.len)
				p.state = S_CRC0;
			break;
		case S_CRC0:
			p.crc_rx = b;
			p.state = S_CRC1;
			break;
		case S_CRC1: {
			uint8_t h[3];
			uint16_t crc;
			p.crc_rx = (uint16_t)(p.crc_rx | (b << 8));
			h[0] = p.type;
			h[1] = (uint8_t)p.len;
			h[2] = (uint8_t)(p.len >> 8);
			crc = proto_crc16(p.buf, p.len, proto_crc16(h, 3, 0xFFFFu));
			p.state = S_SYNC0;
			if (crc == p.crc_rx) {
				execute();
				n++;
			} else {
				proto_bad_crc++;
			}
			break;
		}
		default: p.state = S_SYNC0; break;
		}
	}
	return n;
}
