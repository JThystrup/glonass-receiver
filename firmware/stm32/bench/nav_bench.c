/* nav_bench -- the receiver's position solver (firmware/lib/nav, the code the position engine runs) timed on
 * the carrier's STM32 and checked against the host build, bit for bit.  A separate image: `make bench
 * bench-flash` replaces the USB bridge until `make flash`.
 *
 * The epoch (host/nav_bench.py --write-epoch): real broadcast ephemerides, 8 satellites, Wettzell, 10 min from tb.
 * With the FPGA running (its MCU_CLK_19M2 on PF0) the clock comes up as in the bridge (src/clock.c: 144 MHz from the
 * PLL), else the bench runs on HSI16 and says so.  Three calls, timed with TIM2 at HCLK: a cold pvt_solve, a warm one
 * (x0 = the fix, skip_coarse) and the 1 Hz steady state (pvt_solve_prop with primed propagators); then the navigation
 * filter (nav_kf.c): its start from the cold fix and a 1 Hz epoch with the 8 satellites' pseudoranges and Dopplers
 * and their bias states (the fifth epoch on the same measurements, dt 1 s; satellite states from tb, as the host
 * reference).  The results go to the block at 0x20000000 (the bridge's status block address), read over SWD without
 * stopping the core: firmware/stm32/host/nav_bench.py compares every double with the host DLL.
 * No watchdog: a cold solve takes longer than the bridge's 233 ms window. */
#include <stdint.h>
#include <string.h>

#include "clock.h"
#include "ephemeris.h"
#include "nav_kf.h"
#include "pvt.h"
#include "status.h"
#include "stm32g4xx.h"

#define NB_MAGIC_RUN 0x304E424Eu  /* "NBN0": running */
#define NB_MAGIC_DONE 0x314E424Eu /* "NBN1": done */
#define NB_TESTS 5
#define NB_PAINT 0xA5A5A5A5u

typedef struct {
	uint32_t cycles;       /* TIM2 = HCLK cycles */
	int32_t status;        /* PVT_* */
	uint32_t iterations;
	uint32_t n_used;
	double ecef_m[3];
	double clock_bias_s;
	double time_s;
} nb_test_t;

typedef struct {
	uint32_t magic;
	uint32_t version;
	uint32_t sysclk_hz;    /* HCLK during the tests */
	uint32_t clock_state;  /* enum clock_state (status.h): 4 = PLL from the FPGA's clock */
	uint32_t n_sats;
	uint32_t sizes[3];     /* sizeof glo_eph_t, pvt_obs_t, pvt_config_t here (the host's are in epoch_sizes) */
	uint32_t sizes_ok;
	uint32_t stack_peak;   /* bytes of stack ever used */
	nb_test_t test[NB_TESTS]; /* pvt_cold, pvt_warm_skip_coarse, pvt_steady_1hz, kf_start, kf_epoch_1hz (status =
	                             quality, iterations = pseudoranges taken, n_used = range rates, time_s = sigma_h) */
} nav_bench_t;

volatile nav_bench_t g_bench __attribute__((section(".status")));

extern const uint32_t epoch_n;
extern const uint32_t epoch_sizes[3];
extern const double epoch_t_rx, epoch_t_true;
extern const int32_t epoch_day;
extern const unsigned char epoch_eph[], epoch_obs[], epoch_cfg[], epoch_cfg_steady[];
extern uint32_t _end, _estack;

static glo_eph_t eph[PVT_MAX_SATS];
static glo_prop_t prop[PVT_MAX_SATS];
static pvt_obs_t obs[PVT_MAX_SATS];
static pvt_config_t cfg, cfg_s;
static pvt_solution_t sol, sol_cold;
static nav_kf_t kf;
static nav_kf_config_t kc;
static nav_kf_out_t ko;
static const glo_eph_t *by[GLO_MAX_SLOT + 1];
static glo_prop_t *pr[GLO_MAX_SLOT + 1];

static void record(int i, uint32_t cycles, int status)
{
	volatile nb_test_t *t = &g_bench.test[i];
	t->cycles = cycles;
	t->status = status;
	t->iterations = sol.iterations;
	t->n_used = sol.n_used;
	t->ecef_m[0] = sol.ecef_m[0];
	t->ecef_m[1] = sol.ecef_m[1];
	t->ecef_m[2] = sol.ecef_m[2];
	t->clock_bias_s = sol.clock_bias_s;
	t->time_s = sol.time_s;
}

static void record_kf(int i, uint32_t cycles)
{
	volatile nb_test_t *t = &g_bench.test[i];
	t->cycles = cycles;
	t->status = ko.quality;
	t->iterations = ko.n_pr;
	t->n_used = ko.n_rr;
	t->ecef_m[0] = ko.ecef_m[0];
	t->ecef_m[1] = ko.ecef_m[1];
	t->ecef_m[2] = ko.ecef_m[2];
	t->clock_bias_s = ko.clock_bias_s;
	/* the trace of the position covariance, not sigma_h_m: that is rotated to ENU with sin / cos, which newlib and
	 * the host's CRT may round an ulp apart (the filter's own arithmetic is what the bench compares) */
	t->time_s = kf.P[0][0] + kf.P[1][1] + kf.P[2][2];
}

/* the stack below the current frame, painted (its low end is the first word that changed afterwards) */
static void paint_stack(void)
{
	volatile uint32_t *p = &_end;
	uint32_t *sp = (uint32_t *)__get_MSP();
	while (p < sp - 16)
		*p++ = NB_PAINT;
}

static uint32_t stack_peak(void)
{
	const uint32_t *p = &_end;
	while (p < &_estack && *p == NB_PAINT)
		p++;
	return (uint32_t)((uintptr_t)&_estack - (uintptr_t)p);
}

/* the propagators primed at the previous 1 Hz epoch (one RK4 step each to this one) */
static void prime_props(void)
{
	uint32_t i;
	for (i = 0; i < epoch_n; i++) {
		double pos[3], vel[3], clk;
		glo_prop_reset(&prop[i]);
		glo_sat_state_incremental(&prop[i], &eph[i], epoch_t_true - 1.0 - 0.07, cfg.step_s, PVT_PROP_MAX_GAP_S, pos,
		                          vel, &clk);
	}
}

int main(void)
{
	uint32_t t0, i;
	int st;
	g_bench.magic = NB_MAGIC_RUN;
	g_bench.version = 2u;
	clock_init();
	t0 = clock_cycles();
	while (clock_poll() != CLK_RUN && clock_cycles() - t0 < 2u * 16000000u) /* 2 s on HSI16 */
		;
	g_bench.sysclk_hz = clock_sysclk_hz();
	g_bench.clock_state = (uint32_t)clock_poll();
	g_bench.n_sats = epoch_n;
	g_bench.sizes[0] = sizeof(glo_eph_t);
	g_bench.sizes[1] = sizeof(pvt_obs_t);
	g_bench.sizes[2] = sizeof(pvt_config_t);
	g_bench.sizes_ok = epoch_sizes[0] == sizeof(glo_eph_t) && epoch_sizes[1] == sizeof(pvt_obs_t) &&
	                   epoch_sizes[2] == sizeof(pvt_config_t) && epoch_n <= PVT_MAX_SATS;
	if (g_bench.sizes_ok) {
		memcpy(eph, epoch_eph, epoch_n * sizeof(glo_eph_t));
		memcpy(obs, epoch_obs, epoch_n * sizeof(pvt_obs_t));
		memcpy(&cfg, epoch_cfg, sizeof cfg);
		memcpy(&cfg_s, epoch_cfg_steady, sizeof cfg_s);
		for (i = 0; i < epoch_n; i++) {
			by[eph[i].slot] = &eph[i];
			pr[eph[i].slot] = &prop[i];
		}
		paint_stack();
		/* 1. cold fix: pvt_solve from the Earth centre (satellite states from tb) */
		t0 = clock_cycles();
		st = pvt_solve(obs, (int)epoch_n, by, epoch_t_rx, epoch_day, &cfg, &sol);
		record(0, clock_cycles() - t0, st);
		memcpy(&sol_cold, &sol, sizeof sol);
		/* 2. warm start x0 = the fix, skip_coarse (satellite states from tb) */
		t0 = clock_cycles();
		st = pvt_solve(obs, (int)epoch_n, by, epoch_t_rx, epoch_day, &cfg_s, &sol);
		record(1, clock_cycles() - t0, st);
		/* 3. 1 Hz steady state: propagators primed at the previous epoch, one RK4 step each */
		prime_props();
		t0 = clock_cycles();
		st = pvt_solve_prop(obs, (int)epoch_n, by, pr, epoch_t_rx, epoch_day, &cfg_s, &sol);
		record(2, clock_cycles() - t0, st);
		/* 4. the navigation filter's start from the cold fix */
		nav_kf_init(&kf);
		nav_kf_config_default(&kc);
		t0 = clock_cycles();
		(void)nav_kf_step(&kf, &kc, &cfg, 1.0, obs, (int)epoch_n, by, 0, epoch_t_rx, epoch_day, &sol_cold, 0, 0.0, &ko);
		record_kf(3, clock_cycles() - t0);
		/* 5. its 1 Hz epoch as the engine runs it: the propagators primed at the previous epoch and moved on by
		 * pvt_solve_prop (the engine's solve()), then the filter on the same propagators; the fifth epoch on the
		 * same measurements (the bias states are in), timed */
		for (i = 0; i < 4; i++) {
			prime_props();
			(void)pvt_solve_prop(obs, (int)epoch_n, by, pr, epoch_t_rx, epoch_day, &cfg_s, &sol);
			t0 = clock_cycles();
			(void)nav_kf_step(&kf, &kc, &cfg, 1.0, obs, (int)epoch_n, by, pr, epoch_t_rx, epoch_day, 0, 0, 0.0, &ko);
		}
		record_kf(4, clock_cycles() - t0);
		g_bench.stack_peak = stack_peak();
	}
	g_bench.magic = NB_MAGIC_DONE;
	for (;;) /* (no WFI: in Sleep mode HCLK stops without DBG_SLEEP, and the SWD read with it) */
		;
}
