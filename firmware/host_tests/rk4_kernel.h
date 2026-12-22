/* rk4_kernel.h -- the calibration kernel of the cycle model (rk4_kernel.c). */
#ifndef RK4_KERNEL_H
#define RK4_KERNEL_H

typedef struct {
	double x[6]; /* PZ-90 x, y, z (km), vx, vy, vz (km/s) */
	double j[3]; /* luni-solar acceleration (km/s^2), constant over the step */
} eph_state_t;

void rk4_glonass(eph_state_t *s, double h, int nsteps);

#endif
