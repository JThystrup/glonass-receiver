/* nav_bench.c -- bare-metal rv32im harness for firmware/lib/nav, run by rv32sim.py from
 * cycle_estimate.py (and tests/test_fw_nav_rv32.py).
 *
 * No start-up code, no I/O: the simulator loads the ELF, writes the globals below, points sp at
 * the top of RAM, calls one of the bench_* entry points and reads the results back.  Linked with
 * newlib libm + libgcc (soft double), the same libraries the firmware image uses, so instruction
 * counts, I-cache footprint and stack depth are those of the real rv32im code.
 *
 * The RK4 kernel of rk4_kernel.c, which was timed on hardware, is linked in as well: it is the
 * calibration reference of the simulator's cycle model.
 */
#include <stdint.h>

#include "navmsg.h"
#include "ephemeris.h"
#include "pvt.h"
#include "nmea.h"
#include "nav_report.h"
#include "geoid.h"
#include "rk4_kernel.h"

pvt_obs_t bench_obs[PVT_MAX_SATS];
glo_eph_t bench_eph[PVT_MAX_SATS];
glo_prop_t bench_prop[PVT_MAX_SATS];
pvt_config_t bench_cfg;
pvt_solution_t bench_sol;
nmea_fix_t bench_fix;
nav_report_sat_t bench_view[PVT_MAX_SATS];
char bench_nmea[1024];
uint32_t bench_n;
double bench_t_rx;
int32_t bench_day;
int32_t bench_status;
int32_t bench_nmea_len;
double bench_state[6];
double bench_acc[3];
double bench_h;
double bench_pos[3], bench_vel[3], bench_clk;
double bench_t;
eph_state_t bench_kernel; /* the calibration kernel's state */

/* struct sizes on the target; the simulator checks them against the host ctypes mirrors before
 * copying raw bytes in and out */
const uint32_t bench_sizes[] = {
    sizeof(pvt_obs_t), sizeof(glo_eph_t), sizeof(pvt_config_t), sizeof(pvt_solution_t), sizeof(nmea_fix_t),
    sizeof(nav_report_sat_t), sizeof(glo_prop_t), sizeof(pvt_satinfo_t), sizeof(eph_state_t)};

static void slot_tables(const glo_eph_t *by[GLO_MAX_SLOT + 1], glo_prop_t *pr[GLO_MAX_SLOT + 1])
{
    uint32_t i;
    for (i = 0; i <= GLO_MAX_SLOT; i++) {
        by[i] = 0;
        pr[i] = 0;
    }
    for (i = 0; i < bench_n; i++) {
        by[bench_eph[i].slot] = &bench_eph[i];
        pr[bench_eph[i].slot] = &bench_prop[i];
    }
}

/* cold path: pvt_solve (glo_sat_state from tb for every satellite) */
void bench_solve(void)
{
    const glo_eph_t *by[GLO_MAX_SLOT + 1];
    glo_prop_t *pr[GLO_MAX_SLOT + 1];
    slot_tables(by, pr);
    bench_status = pvt_solve(bench_obs, (int)bench_n, by, bench_t_rx, bench_day, &bench_cfg, &bench_sol);
}

/* steady-state path: pvt_solve_prop with the incremental propagators primed by bench_prop_prime */
void bench_solve_prop(void)
{
    const glo_eph_t *by[GLO_MAX_SLOT + 1];
    glo_prop_t *pr[GLO_MAX_SLOT + 1];
    slot_tables(by, pr);
    bench_status = pvt_solve_prop(bench_obs, (int)bench_n, by, pr, bench_t_rx, bench_day, &bench_cfg, &bench_sol);
}

/* bring every propagator to bench_t (as the previous fix would have left it) */
void bench_prop_prime(void)
{
    uint32_t i;
    for (i = 0; i < bench_n; i++) {
        glo_prop_reset(&bench_prop[i]);
        glo_sat_state_incremental(&bench_prop[i], &bench_eph[i], bench_t, bench_cfg.step_s, PVT_PROP_MAX_GAP_S,
                                  bench_pos, bench_vel, &bench_clk);
    }
}

void bench_rk4_step(void)
{
    glo_rk4_step(bench_state, bench_acc, bench_h);
}

void bench_sat_state(void)
{
    glo_sat_state(&bench_eph[0], bench_t, bench_cfg.step_s, bench_pos, bench_vel, &bench_clk);
}

void bench_sat_state_incr(void)
{
    glo_sat_state_incremental(&bench_prop[0], &bench_eph[0], bench_t, bench_cfg.step_s, PVT_PROP_MAX_GAP_S, bench_pos,
                              bench_vel, &bench_clk);
}

void bench_report(void)
{
    nav_report_fix(&bench_sol, bench_day, 0.0, bench_view, (int)bench_n, &bench_fix);
    bench_nmea_len = nmea_epoch(&bench_fix, bench_nmea, (int)sizeof bench_nmea);
}

/* one 30-s step of the kernel timed on hardware (there: 10 steps after a warm-up step) */
void bench_kernel_step(void)
{
    rk4_glonass(&bench_kernel, 30.0, 1);
}
