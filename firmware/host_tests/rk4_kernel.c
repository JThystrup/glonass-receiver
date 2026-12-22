/* rk4_kernel.c -- the kernel whose run time on hardware calibrates the simulator's cycle model.
 *
 * rk4_glonass is the GLONASS ICD's ephemeris propagation (5.1, A.3.1.2): a 4th-order Runge-Kutta step in double
 * precision, i.e. libgcc's software floating point on rv32im.  It was timed on an earlier development board with the
 * same CPU, clock and caches as the carrier's SoC; cycle_estimate.py holds the figures and runs this code in
 * rv32sim.py to fit the model.  Do not change it: its instruction count and its result are the reference. */
#include "rk4_kernel.h"

#include <stdint.h>

#define GM 398600.4418
#define AE 6378.136
#define J20 1082625.75e-9
#define OMEGA 7.292115e-5

static double dsqrt(double v)
{
	if (v <= 0.0)
		return 0.0;
	union { double d; uint64_t u; } g = {v};
	g.u = (g.u >> 1) + 0x1FF8000000000000ull; /* exponent halved: within a factor ~1.5 */
	double r = g.d;
	for (int i = 0; i < 5; i++)
		r = 0.5 * (r + v / r);
	return r;
}

static void deriv(const double *x, const double *j, double *d)
{
	double r2 = x[0] * x[0] + x[1] * x[1] + x[2] * x[2];
	double r = dsqrt(r2);
	double gm = GM / r2;
	double xo = x[0] / r, yo = x[1] / r, zo = x[2] / r;
	double rho = AE / r;
	double k = 1.5 * J20 * gm * rho * rho;
	double z5 = 5.0 * zo * zo;
	double w2 = OMEGA * OMEGA;
	d[0] = x[3];
	d[1] = x[4];
	d[2] = x[5];
	d[3] = -gm * xo - k * xo * (1.0 - z5) + w2 * x[0] + 2.0 * OMEGA * x[4] + j[0];
	d[4] = -gm * yo - k * yo * (1.0 - z5) + w2 * x[1] - 2.0 * OMEGA * x[3] + j[1];
	d[5] = -gm * zo - k * zo * (3.0 - z5) + j[2];
}

void rk4_glonass(eph_state_t *s, double h, int nsteps)
{
	double k1[6], k2[6], k3[6], k4[6], t[6];
	for (int n = 0; n < nsteps; n++) {
		deriv(s->x, s->j, k1);
		for (int i = 0; i < 6; i++) t[i] = s->x[i] + 0.5 * h * k1[i];
		deriv(t, s->j, k2);
		for (int i = 0; i < 6; i++) t[i] = s->x[i] + 0.5 * h * k2[i];
		deriv(t, s->j, k3);
		for (int i = 0; i < 6; i++) t[i] = s->x[i] + h * k3[i];
		deriv(t, s->j, k4);
		for (int i = 0; i < 6; i++)
			s->x[i] += h / 6.0 * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
	}
}
