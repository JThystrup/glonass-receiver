/* gnss_bench.c -- bare-metal rv32im bench of the receiver firmware's interrupt paths for
 * firmware/host_tests/rv32sim.py (host/gnss_cycles.py drives it).  Not part of any target image.
 *
 * A RAM-backed HAL: the correlator's registers (pending / bank / two-bank mailbox / staging words)
 * and the VFE's registers live in plain memory that the Python driver reads and writes between
 * calls; everything above the HAL is the unchanged firmware (gnss.c, rx.c, corr.c, player.c,
 * vfe.c, uart.c, firmware/lib).  Entry points (called by the simulator, no start-up code):
 *   bench_setup(n_ch, now)  candidates from bench_cand[] -> acq_summary; rx_begin + rx_manage start
 *                           the channels exactly as the firmware does after a cold search
 *   bench_isr()             the correlator interrupt (gnss_isr_corr -> rx_isr_service)
 *   bench_player_setup()    player_open + player_prime + player_run on the GLSC in bench_scn[]
 *   bench_tick()            the 1 kHz tick (gnss_isr_tick: player refill + UART drain)
 */
#include <stdint.h>

#include "../acqmgr.h"
#include "../corr.h"
#include "../gnss.h"
#include "../hal.h"
#include "../player.h"
#include "../rx.h"
#include "../vfe.h"
/* The HAL functions the interrupt path calls live in block RAM on the SoC (hal_litex.c GNSS_ISR_TEXT /
 * inline CSR accessors): here too, so rv32sim charges no flash refill for them. */

/* ---- RAM register files (the Python driver's view) ------------------------------------------- */
/* the correlator's whole 1024-word map, addressed exactly as on the SoC (a load / store per access);
 * DUMP_PENDING and DUMP_OVERRUN keep their write-1-to-clear behaviour */
volatile uint32_t bench_corr[1024];
volatile uint32_t bench_vfe_rec_queued, bench_vfe_sym_queued[16], bench_vfe_recs, bench_vfe_syms;
int32_t bench_cand[14 * 4]; /* per channel: k, doppler_fine_hz, code_phase_fine_q16, ref_sample */
uint8_t bench_scn[160 * 1024] __attribute__((aligned(4)));
uint32_t bench_scn_len;
static rx_track_t bench_trk;

int hal_vfe_present(void) { return 1; }
GNSS_ISR_TEXT uint32_t hal_vfe_rd(uint32_t a)
{
	uint32_t c, v = 0;
	switch (a) {
	case VFE_A_ID: return (VFE_ID_MAGIC << 16) | (12u << 8) | 0x21u;
	case VFE_A_STATUS: return (bench_vfe_rec_queued & 0x1Fu) << 8;
	case VFE_A_SAMPLE_LO: return bench_corr[CORR_A_SAMPLE_LO];
	case VFE_A_SYM_STATUS:
		for (c = 0; c < 16; c++)
			v |= (bench_vfe_sym_queued[c] & 3u) << (2u * c);
		return v;
	default: return 0;
	}
}
GNSS_ISR_TEXT void hal_vfe_wr(uint32_t a, uint32_t v)
{
	static uint32_t n;
	if (a == VFE_A_REC_PUSH && ++n == VFE_REC_WORDS) {
		n = 0;
		bench_vfe_rec_queued++;
		bench_vfe_recs++;
	} else if (a == VFE_A_SYM_PUSH) {
		bench_vfe_sym_queued[(v >> 24) & 15u]++;
		bench_vfe_syms++;
	} else if (a == VFE_A_CTRL && (v & VFE_CTRL_SOFT_RESET)) {
		bench_vfe_rec_queued = 0;
	}
}

void hal_init(void) {}
uint32_t hal_build_id(void) { return 0; }
uint32_t hal_build_flags(void) { return 0; }
GNSS_ISR_TEXT uint32_t hal_ticks(void) { return 0; }
void hal_reboot(void) {}
void hal_park(void) {}
GNSS_ISR_TEXT void hal_leds(uint32_t v) { (void)v; } /* called from the tick (led_status_isr) */
uint32_t hal_leds_read(void) { return 0; }
uint32_t hal_stack_peak(void) { return 0; }
uint32_t hal_stack_size(void) { return 0; }
void hal_irq_enable(uint32_t s) { (void)s; }
GNSS_ISR_TEXT uint32_t hal_irq_save(void) { return 0; }
GNSS_ISR_TEXT void hal_irq_restore(uint32_t s) { (void)s; }
void hal_cost_hint(uint32_t us) { (void)us; }
GNSS_ISR_TEXT int hal_uart_getc(void) { return -1; }
GNSS_ISR_TEXT int hal_uart_tx_ready(void) { return 1; }
GNSS_ISR_TEXT void hal_uart_putc(uint8_t c) { (void)c; }
uint32_t hal_uart_baud(void) { return GNSS_UART_BAUD; }
void hal_capture_start(uint32_t n) { (void)n; }
uint32_t hal_capture_status(void) { return 0; }
uint64_t hal_capture_start_sample(void) { return 0; }
uint32_t hal_capture_buf_samples(void) { return 65536u; }
const uint8_t *hal_capture_buf(void) { return bench_scn; }
void hal_capture_buf_sync(void) {}
/* no sample hub: the VFE model feeds the correlator model directly (hal.h) */
void hal_stream(uint32_t op) { (void)op; }
uint32_t hal_stream_faults(void) { return 0; }
uint32_t hal_stream_fault_counter(int which) { (void)which; return 0; }
const uint8_t *hal_scenario_base(void) { return bench_scn; }
uint32_t hal_scenario_max(void) { return bench_scn_len; }
uint32_t hal_clk_status(void) { return 0; }
uint32_t hal_clkout_freq(void) { return 0; }
uint32_t hal_spi_status(void) { return 0; }
uint32_t hal_spi_word(int i) { (void)i; return 0; }

/* newlib libm */
int *__errno(void);
int *__errno(void)
{
	static int e;
	return &e;
}

/* ---- entry points ------------------------------------------------------------------------------ */
void bench_setup(uint32_t n_ch, uint32_t now);
void bench_setup(uint32_t n_ch, uint32_t now)
{
	uint32_t i;
	bench_corr[CORR_A_ID] = CORR_ID_VALUE;
	bench_corr[CORR_A_CAPS] = 15u;
	corr_probe();
	for (i = 0; i < n_ch && i < 14; i++) {
		int k = bench_cand[4 * i];
		acq_result_t *r = &acq_summary.res[k + 7];
		r->k = (int8_t)k;
		r->detected = r->detected_ptm = 1;
		r->doppler_fine_hz = bench_cand[4 * i + 1];
		r->code_phase_fine_q16 = (uint32_t)bench_cand[4 * i + 2];
		r->ref_sample = (uint32_t)bench_cand[4 * i + 3];
		r->ptm_q8 = 100000 - (int32_t)i; /* keep the host run's channel order */
		acq_summary.cand[i] = (int8_t)k;
		acq_summary.cand_used[i] = 0;
	}
	acq_summary.n_cand = (uint8_t)i;
	rx_begin(&bench_trk, n_ch, now);
	rx_manage(now);
	gnss.mode = GM_TRACK;
}

/* The correlator interrupt as the trap handler runs it: crt0.S trap_entry's register save / restore
 * around the handler, in the same section (so the per-record I-cache footprint is the target's; the
 * isr() dispatch between them is ~30 instructions, added as a constant by gnss_cycles.py). */
void bench_isr(void);
__attribute__((naked, section(".ramtext.isr_entry"))) void bench_isr(void)
{
	__asm__ volatile("addi sp, sp, -64\n"
	                 "sw ra, 60(sp)\n"
	                 "sw t0, 56(sp)\n"
	                 "sw t1, 52(sp)\n"
	                 "sw t2, 48(sp)\n"
	                 "sw a0, 44(sp)\n"
	                 "sw a1, 40(sp)\n"
	                 "sw a2, 36(sp)\n"
	                 "sw a3, 32(sp)\n"
	                 "sw a4, 28(sp)\n"
	                 "sw a5, 24(sp)\n"
	                 "sw a6, 20(sp)\n"
	                 "sw a7, 16(sp)\n"
	                 "sw t3, 12(sp)\n"
	                 "sw t4, 8(sp)\n"
	                 "sw t5, 4(sp)\n"
	                 "sw t6, 0(sp)\n"
	                 "call gnss_isr_corr\n"
	                 "lw ra, 60(sp)\n"
	                 "lw t0, 56(sp)\n"
	                 "lw t1, 52(sp)\n"
	                 "lw t2, 48(sp)\n"
	                 "lw a0, 44(sp)\n"
	                 "lw a1, 40(sp)\n"
	                 "lw a2, 36(sp)\n"
	                 "lw a3, 32(sp)\n"
	                 "lw a4, 28(sp)\n"
	                 "lw a5, 24(sp)\n"
	                 "lw a6, 20(sp)\n"
	                 "lw a7, 16(sp)\n"
	                 "lw t3, 12(sp)\n"
	                 "lw t4, 8(sp)\n"
	                 "lw t5, 4(sp)\n"
	                 "lw t6, 0(sp)\n"
	                 "addi sp, sp, 64\n"
	                 "ret\n");
}

int bench_player_setup(void);
int bench_player_setup(void)
{
	int r = player_open();
	if (r)
		return r;
	player_prime();
	player_run();
	gnss.harness = 1;
	return 0;
}

void bench_tick(void);
void bench_tick(void) { gnss_isr_tick(); }

/* The 1 kHz tick as the trap handler runs it (default build: the correlator service is in here). */
void bench_tick_trap(void);
__attribute__((naked, section(".ramtext.isr_entry"))) void bench_tick_trap(void)
{
	__asm__ volatile("addi sp, sp, -64\n"
	                 "sw ra, 60(sp)\n"
	                 "sw t0, 56(sp)\n"
	                 "sw t1, 52(sp)\n"
	                 "sw t2, 48(sp)\n"
	                 "sw a0, 44(sp)\n"
	                 "sw a1, 40(sp)\n"
	                 "sw a2, 36(sp)\n"
	                 "sw a3, 32(sp)\n"
	                 "sw a4, 28(sp)\n"
	                 "sw a5, 24(sp)\n"
	                 "sw a6, 20(sp)\n"
	                 "sw a7, 16(sp)\n"
	                 "sw t3, 12(sp)\n"
	                 "sw t4, 8(sp)\n"
	                 "sw t5, 4(sp)\n"
	                 "sw t6, 0(sp)\n"
	                 "call gnss_isr_tick\n"
	                 "lw ra, 60(sp)\n"
	                 "lw t0, 56(sp)\n"
	                 "lw t1, 52(sp)\n"
	                 "lw t2, 48(sp)\n"
	                 "lw a0, 44(sp)\n"
	                 "lw a1, 40(sp)\n"
	                 "lw a2, 36(sp)\n"
	                 "lw a3, 32(sp)\n"
	                 "lw a4, 28(sp)\n"
	                 "lw a5, 24(sp)\n"
	                 "lw a6, 20(sp)\n"
	                 "lw a7, 16(sp)\n"
	                 "lw t3, 12(sp)\n"
	                 "lw t4, 8(sp)\n"
	                 "lw t5, 4(sp)\n"
	                 "lw t6, 0(sp)\n"
	                 "addi sp, sp, 64\n"
	                 "ret\n");
}
