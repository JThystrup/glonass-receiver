/* pvt.c -- see pvt.h.  Double precision; port of glonass/pvt.py step by step (its module notes
 * are the algorithm description).  Slow path only.
 */
#include <math.h>
#include "pvt.h"

#define C_LIGHT SPEED_OF_LIGHT
#define DBL_EPS 2.220446049250313e-16
#define PI_D 3.14159265358979323846

/* ------------------------------------------------------------------------------------------ */
/* Config                                                                                       */
/* ------------------------------------------------------------------------------------------ */
void pvt_config_default(pvt_config_t *c)
{
    int i;
    c->elevation_mask_deg = 10.0;
    c->troposphere = 1;
    c->weighting = PVT_WEIGHT_ELEVATION;
    c->sigma_m = 5.0;
    c->has_ifb = 0;
    for (i = 0; i < GLO_N_CHANNELS; i++)
        c->ifb_m[i] = 0.0;
    c->max_eph_age_s = 1800.0;
    c->use_unhealthy = 0;
    c->max_residual_m = 100.0;
    c->max_pdop = 50.0;
    c->height_min_m = -1000.0;
    c->height_max_m = 100000.0;
    c->has_x0 = 0;
    c->x0[0] = c->x0[1] = c->x0[2] = 0.0;
    c->max_iter = 10;
    c->coarse_tol_m = 1.0;
    c->tol_m = 1e-4;
    c->step_s = GLO_EPH_DEFAULT_STEP_S;
    c->ellipsoid = PVT_ELL_WGS84;
    c->skip_coarse = 0;
    c->reuse_last_eval = 0;
    c->has_height_aid = 0;
    c->height_aid_m = 0.0;
    c->height_aid_sigma_m = 10.0;
    c->raim_scale = 3.3;
    c->sigma_rr_mps = 0.5;
    c->raim_ambiguity_m = 50.0;
    c->raim_ambiguity_mps = 2.0;
    c->height_aid_vsigma_mps = 1.0;
}

/* chi-square quantiles at 1 - 1e-4 for 1..16 degrees of freedom (scipy.stats.chi2.isf(1e-4, dof)) */
static const double chi2_1e4[16] = {15.137, 18.421, 21.108, 23.513, 25.745, 27.856, 29.878, 31.828,
                                    33.720, 35.564, 37.367, 39.134, 40.871, 42.579, 44.263, 45.925};

double pvt_raim_limit(const pvt_config_t *cfg, int dof)
{
    if (dof < 1)
        return 0.0;
    return cfg->raim_scale * chi2_1e4[(dof > 16 ? 16 : dof) - 1];
}

/* ------------------------------------------------------------------------------------------ */
/* Geodesy                                                                                       */
/* ------------------------------------------------------------------------------------------ */
static void ellipsoid_params(int ell, double *a, double *f)
{
    if (ell == PVT_ELL_PZ90) {
        *a = PZ90_ELL_A;
        *f = PZ90_ELL_F;
    } else {
        *a = WGS84_A;
        *f = WGS84_F;
    }
}

void pvt_ecef_to_geodetic(const double xyz[3], int ellipsoid, double *lat, double *lon, double *h)
{
    double a, f, e2, x = xyz[0], y = xyz[1], z0 = xyz[2], r2, z, zk, v;
    int i;
    ellipsoid_params(ellipsoid, &a, &f);
    e2 = f * (2.0 - f);
    r2 = x * x + y * y;
    z = z0;
    zk = 0.0;
    v = a;
    for (i = 0; i < 50; i++) {
        double sinp;
        if (fabs(z - zk) < 1e-4)
            break;
        zk = z;
        sinp = z / sqrt(r2 + z * z);
        v = a / sqrt(1.0 - e2 * sinp * sinp);
        z = z0 + v * e2 * sinp;
    }
    if (r2 > 1e-12) {
        *lat = atan(z / sqrt(r2));
        *lon = atan2(y, x);
    } else {
        *lat = z0 > 0.0 ? PI_D / 2.0 : -PI_D / 2.0;
        *lon = 0.0;
    }
    *h = sqrt(r2 + z * z) - v;
}

void pvt_geodetic_to_ecef(double lat, double lon, double h, int ellipsoid, double xyz[3])
{
    double a, f, e2, sl = sin(lat), cl = cos(lat), n;
    ellipsoid_params(ellipsoid, &a, &f);
    e2 = f * (2.0 - f);
    n = a / sqrt(1.0 - e2 * sl * sl);
    xyz[0] = (n + h) * cl * cos(lon);
    xyz[1] = (n + h) * cl * sin(lon);
    xyz[2] = (n * (1.0 - e2) + h) * sl;
}

static void enu_matrix(double lat, double lon, double R[3][3]) /* rows = east, north, up */
{
    double sl = sin(lat), cl = cos(lat), so = sin(lon), co = cos(lon);
    R[0][0] = -so;      R[0][1] = co;       R[0][2] = 0.0;
    R[1][0] = -sl * co; R[1][1] = -sl * so; R[1][2] = cl;
    R[2][0] = cl * co;  R[2][1] = cl * so;  R[2][2] = sl;
}

static void azel(double lat, double lon, const double los[3], double *az, double *el)
{
    double R[3][3], e, n, u;
    enu_matrix(lat, lon, R);
    e = R[0][0] * los[0] + R[0][1] * los[1] + R[0][2] * los[2];
    n = R[1][0] * los[0] + R[1][1] * los[1] + R[1][2] * los[2];
    u = R[2][0] * los[0] + R[2][1] * los[1] + R[2][2] * los[2];
    *az = atan2(e, n);
    if (*az < 0.0)
        *az += 2.0 * PI_D;
    if (u > 1.0)
        u = 1.0;
    if (u < -1.0)
        u = -1.0;
    *el = asin(u);
}

double pvt_tropo_saastamoinen(double lat, double h_m, double el)
{
    double hgt, pres, temp, e, sin_el, trph, trpw;
    const double humidity = 0.7;
    if (h_m < -100.0 || h_m > 1e4 || el <= 0.0)
        return 0.0;
    hgt = h_m > 0.0 ? h_m : 0.0;
    pres = 1013.25 * pow(1.0 - 2.2557e-5 * hgt, 5.2568);
    temp = 15.0 - 6.5e-3 * hgt + 273.16;
    e = 6.108 * humidity * exp((17.15 * temp - 4684.0) / (temp - 38.45));
    sin_el = sin(el);
    trph = 0.0022768 * pres / (1.0 - 0.00266 * cos(2.0 * lat) - 0.00028 * hgt / 1e3) / sin_el;
    trpw = 0.002277 * (1255.0 / temp + 0.05) * e / sin_el;
    return trph + trpw;
}

static void rot_earth(const double v[3], double angle, double out[3])
{
    double ca = cos(angle), sa = sin(angle);
    out[0] = ca * v[0] + sa * v[1];
    out[1] = -sa * v[0] + ca * v[1];
    out[2] = v[2];
}

static double norm3(const double v[3])
{
    return sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

static double dot3(const double a[3], const double b[3])
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

/* ------------------------------------------------------------------------------------------ */
/* 4x4 Cholesky                                                                                  */
/* ------------------------------------------------------------------------------------------ */
static int cholesky4(double N[4][4], double L[4][4])
{
    int i, j, k;
    double maxd = N[0][0], tol;
    for (i = 1; i < 4; i++)
        if (N[i][i] > maxd)
            maxd = N[i][i];
    if (maxd < 1.0)
        maxd = 1.0;
    tol = 1e3 * DBL_EPS * maxd;
    for (i = 0; i < 4; i++)
        for (j = 0; j < 4; j++)
            L[i][j] = 0.0;
    for (j = 0; j < 4; j++) {
        double s = 0.0;
        for (k = 0; k < j; k++)
            s += L[j][k] * L[j][k];
        s = N[j][j] - s;
        if (!(s > tol))
            return -1;
        L[j][j] = sqrt(s);
        for (i = j + 1; i < 4; i++) {
            double t = 0.0;
            for (k = 0; k < j; k++)
                t += L[i][k] * L[j][k];
            L[i][j] = (N[i][j] - t) / L[j][j];
        }
    }
    return 0;
}

static void chol_solve4(double L[4][4], const double b[4], double x[4])
{
    double y[4];
    int i, k;
    for (i = 0; i < 4; i++) {
        double s = 0.0;
        for (k = 0; k < i; k++)
            s += L[i][k] * y[k];
        y[i] = (b[i] - s) / L[i][i];
    }
    for (i = 3; i >= 0; i--) {
        double s = 0.0;
        for (k = i + 1; k < 4; k++)
            s += L[k][i] * x[k];
        x[i] = (y[i] - s) / L[i][i];
    }
}

static void chol_inverse4(double L[4][4], double inv[4][4])
{
    int i, j;
    for (j = 0; j < 4; j++) {
        double e[4] = {0, 0, 0, 0}, col[4];
        e[j] = 1.0;
        chol_solve4(L, e, col);
        for (i = 0; i < 4; i++)
            inv[i][j] = col[i];
    }
}

/* Weighted normal equations from rows g_i (4), residuals v_i and weights w_i. */
static int normal_solve(int n, double G[][4], const double *v, const double *w, double dx[4])
{
    double N[4][4], rhs[4], L[4][4];
    int i, j, k;
    for (i = 0; i < 4; i++) {
        rhs[i] = 0.0;
        for (j = 0; j < 4; j++)
            N[i][j] = 0.0;
    }
    for (k = 0; k < n; k++) {
        for (i = 0; i < 4; i++) {
            double gw = G[k][i] * w[k];
            rhs[i] += gw * v[k];
            for (j = 0; j < 4; j++)
                N[i][j] += gw * G[k][j];
        }
    }
    if (cholesky4(N, L))
        return -1;
    chol_solve4(L, rhs, dx);
    return 0;
}

/* Single-fault identification on a weighted linear model (rows G, residuals v, weights w; the first
 * n_cand rows are candidates -- satellites, never the height row after them).  Excluding candidate i
 * lowers the weighted SSE by r_i = w_i v_i^2 / (1 - h_i), h_i = w_i g_i' N^-1 g_i its leverage, and
 * moves the solution by dx_i = N^-1 g_i w_i v_i / (1 - h_i).  The best is the largest r_i; it is
 * returned unless another candidate whose exclusion would also restore consistency (sse - r_i <=
 * limit) moves the solution (dx[0..2]) more than dmax away from the best's move -- then -1: two
 * satellites explain the data and disagree.  Whether the best itself restores consistency is left to
 * the re-solve without it (the caller checks everything again): for a gross error (a mislabelled
 * ephemeris, 600 km) the linear prediction is far off while the exclusion is plainly right.
 * glonass/pvt.py _fde_pick is the same.
 * noinline and two passes without per-candidate arrays: the frame (~0.3 KB) stays off the solver's
 * deepest stack path (pvt_solve_prop > evaluate > libm, host/gnss_map.py). */
static __attribute__((noinline)) int fde_pick(int m, int n_cand, double G[][4], const double *v, const double *w,
                                              double sse, double limit, double dmax)
{
    double N[4][4], L[4][4], t[4], db[3] = {0.0, 0.0, 0.0}, rb = -1.0;
    int i, j, k, best = -1, pass;
    for (i = 0; i < 4; i++)
        for (j = 0; j < 4; j++) {
            N[i][j] = 0.0;
            for (k = 0; k < m; k++)
                N[i][j] += G[k][i] * w[k] * G[k][j];
        }
    if (cholesky4(N, L))
        return -1;
    for (pass = 0; pass < 2; pass++) {
        for (i = 0; i < n_cand; i++) {
            double h = 0.0, r, f;
            chol_solve4(L, G[i], t); /* N^-1 g_i */
            for (j = 0; j < 4; j++)
                h += G[i][j] * t[j];
            h *= w[i];
            if (!(1.0 - h > 1e-9))
                continue; /* a critical satellite: its fault does not show, its exclusion is no test */
            r = w[i] * v[i] * v[i] / (1.0 - h);
            f = w[i] * v[i] / (1.0 - h);
            if (pass == 0) {
                if (r > rb) {
                    rb = r;
                    best = i;
                    for (j = 0; j < 3; j++)
                        db[j] = t[j] * f;
                }
            } else if (i != best && sse - r <= limit) {
                double d2 = 0.0;
                for (j = 0; j < 3; j++)
                    d2 += (t[j] * f - db[j]) * (t[j] * f - db[j]);
                if (d2 > dmax * dmax)
                    return -1;
            }
        }
        if (pass == 0 && best < 0)
            return -1;
    }
    return best;
}

/* ------------------------------------------------------------------------------------------ */
/* Solver                                                                                        */
/* ------------------------------------------------------------------------------------------ */
typedef struct {
    const pvt_obs_t *obs;
    const glo_eph_t *eph;
    int has_k, k;
    double p_corr, t_tx, dt_sv, age;
    double pos[3], vel[3];
} prep_t;

typedef struct {
    int used;
    double el, az, v, tropo, rs_rot[3], e[3], wgt;
} eval_t;

/* The prep index of row `row` of the used rows (evaluate() writes them in prep order); -1 for -1. */
static int row_to_prep(const eval_t *ev, int np, int row)
{
    int i;
    for (i = 0; row >= 0 && i < np; i++)
        if (ev[i].used && row-- == 0)
            return i;
    return -1;
}

static double eph_age(const glo_eph_t *e, double t_s, int32_t day)
{
    if (day != GLO_DAY_UNKNOWN && e->day != GLO_DAY_UNKNOWN)
        return (double)(day - e->day) * GLO_SECONDS_PER_DAY + (t_s - e->tb_s);
    return glo_wrap_day_delta(t_s - e->tb_s);
}

static double ifb_for(const pvt_config_t *cfg, int has_k, int k)
{
    if (!cfg->has_ifb || !has_k)
        return 0.0;
    return cfg->ifb_m[k - GLO_K_MIN];
}

static double weight_of(const pvt_config_t *cfg, double el, const pvt_obs_t *o, int fine)
{
    double s, var;
    if (!fine || cfg->weighting == PVT_WEIGHT_EQUAL)
        return 1.0 / (cfg->sigma_m * cfg->sigma_m);
    s = sin(el);
    if (s < 1e-3)
        s = 1e-3;
    var = cfg->sigma_m * cfg->sigma_m / (s * s);
    if (cfg->weighting == PVT_WEIGHT_ELEVATION_CN0 && o->has_cn0)
        var *= pow(10.0, (45.0 - o->cn0_dbhz) / 10.0);
    return 1.0 / var;
}

/* Linearise at x.  Returns the number of used rows; fills G/v/w for them and ev for all.  pr[skip]
 * (the residual-excluded satellite, -1 = none) is evaluated but not used. */
static int evaluate(const prep_t *pr, int n, const double x[4], const pvt_config_t *cfg, int fine, int skip,
                    double G[][4], double *v, double *w, eval_t *ev, double geo[3])
{
    int i, rows = 0;
    double mask = cfg->elevation_mask_deg * PI_D / 180.0;
    if (fine || cfg->has_height_aid)
        pvt_ecef_to_geodetic(x, cfg->ellipsoid, &geo[0], &geo[1], &geo[2]);
    for (i = 0; i < n; i++) {
        const prep_t *p = &pr[i];
        eval_t *q = &ev[i];
        double d[3], tau, rho;
        int j, k;
        for (j = 0; j < 3; j++)
            d[j] = p->pos[j] - x[j];
        tau = norm3(d) / C_LIGHT;
        for (k = 0; k < 2; k++) {
            rot_earth(p->pos, PZ90_OMEGA_E * tau, q->rs_rot);
            for (j = 0; j < 3; j++)
                d[j] = q->rs_rot[j] - x[j];
            tau = norm3(d) / C_LIGHT;
        }
        rho = norm3(d);
        for (j = 0; j < 3; j++)
            q->e[j] = d[j] / rho;
        q->used = i != skip;
        q->tropo = 0.0;
        q->el = q->az = 0.0;
        if (fine) {
            azel(geo[0], geo[1], q->e, &q->az, &q->el);
            if (q->el < mask)
                q->used = 0;
            if (cfg->troposphere)
                q->tropo = pvt_tropo_saastamoinen(geo[0], geo[2], q->el);
        }
        q->v = p->p_corr - rho - x[3] - q->tropo;
        q->wgt = q->used ? weight_of(cfg, q->el, p->obs, fine) : 0.0;
        if (q->used) {
            G[rows][0] = -q->e[0];
            G[rows][1] = -q->e[1];
            G[rows][2] = -q->e[2];
            G[rows][3] = 1.0;
            v[rows] = q->v;
            w[rows] = q->wgt;
            rows++;
        }
    }
    if (cfg->has_height_aid) {
        /* height pseudo-measurement, the last row: d(h)/d(r) = the ellipsoid normal at r */
        double cl = cos(geo[0]);
        G[rows][0] = cl * cos(geo[1]);
        G[rows][1] = cl * sin(geo[1]);
        G[rows][2] = sin(geo[0]);
        G[rows][3] = 0.0;
        v[rows] = cfg->height_aid_m - geo[2];
        w[rows] = 1.0 / (cfg->height_aid_sigma_m * cfg->height_aid_sigma_m);
        rows++;
    }
    return rows;
}

/* DOPs of the final geometry (rows of G, unweighted; R = the ENU rotation at the solution).  -1 when the
 * normal matrix is singular.  noinline: its four matrices are then not on the stack while evaluate runs
 * (pvt_solve_prop > evaluate > libm is the firmware's deepest stack path, host/gnss_map.py). */
static __attribute__((noinline)) int dops(double G[][4], int rows, double R[3][3], pvt_solution_t *out)
{
    double N[4][4], L[4][4], Q[4][4], Qenu[3][3];
    int i, j, k;
    for (i = 0; i < 4; i++)
        for (j = 0; j < 4; j++) {
            N[i][j] = 0.0;
            for (k = 0; k < rows; k++)
                N[i][j] += G[k][i] * G[k][j];
        }
    if (cholesky4(N, L))
        return -1;
    chol_inverse4(L, Q);
    for (i = 0; i < 3; i++)
        for (j = 0; j < 3; j++) {
            double s = 0.0;
            int a, c2;
            for (a = 0; a < 3; a++)
                for (c2 = 0; c2 < 3; c2++)
                    s += R[i][a] * Q[a][c2] * R[j][c2];
            Qenu[i][j] = s;
        }
    out->gdop = sqrt(Q[0][0] + Q[1][1] + Q[2][2] + Q[3][3]);
    out->pdop = sqrt(Q[0][0] + Q[1][1] + Q[2][2]);
    out->hdop = sqrt(Qenu[0][0] + Qenu[1][1]);
    out->vdop = sqrt(Qenu[2][2]);
    out->tdop = sqrt(Q[3][3]);
    return 0;
}

static void clear_solution(pvt_solution_t *s)
{
    int i;
    uint8_t *p = (uint8_t *)s;
    for (i = 0; i < (int)sizeof(*s); i++)
        p[i] = 0;
}

int pvt_solve(const pvt_obs_t *obs, int n_obs, const glo_eph_t *const eph_by_slot[GLO_MAX_SLOT + 1],
              double receiver_time_s, int32_t day, const pvt_config_t *cfg, pvt_solution_t *out)
{
    return pvt_solve_prop(obs, n_obs, eph_by_slot, 0, receiver_time_s, day, cfg, out);
}

/* Steps 1-3 (screen, transmit time, satellite state, corrected pseudorange) for pvt_solve_prop and
 * pvt_solve_time: fills pr[] and out->sats[i].slot / k / excluded / clock / age / transmit time.  Returns the
 * number of prepared satellites, or -1 with out->status = PVT_BAD_INPUT. */
static int prepare(const pvt_obs_t *obs, int n_obs, const glo_eph_t *const eph_by_slot[GLO_MAX_SLOT + 1],
                   glo_prop_t *const prop_by_slot[GLO_MAX_SLOT + 1], double t_rx, int32_t day,
                   const pvt_config_t *cfg, pvt_solution_t *out, prep_t *pr)
{
    int np = 0, i;
    uint8_t seen[GLO_MAX_SLOT + 1];
    for (i = 0; i <= GLO_MAX_SLOT; i++)
        seen[i] = 0;
    for (i = 0; i < n_obs; i++) {
        const pvt_obs_t *o = &obs[i];
        const glo_eph_t *e;
        pvt_satinfo_t *si = &out->sats[i];
        double p, t_sv, dt1, t_tx, dt_sv, age;
        prep_t *q;
        si->slot = o->slot;
        si->has_k = o->has_k;
        si->k = o->k;
        if (o->slot < 1 || o->slot > GLO_MAX_SLOT || seen[o->slot]) {
            out->status = PVT_BAD_INPUT;
            out->error_slot = o->slot;
            return -1;
        }
        seen[o->slot] = 1;
        e = eph_by_slot[o->slot];
        if (!e || !e->valid) {
            si->excluded = PVT_EXCL_NO_EPHEMERIS;
            continue;
        }
        if (e->slot != o->slot) {
            out->status = PVT_BAD_INPUT;
            out->error_slot = o->slot;
            return -1;
        }
        q = &pr[np];
        q->obs = o;
        q->eph = e;
        q->has_k = o->has_k || e->has_freq;
        q->k = o->has_k ? o->k : (e->has_freq ? e->freq_num : 0);
        if (o->has_k && e->has_freq && o->k != e->freq_num) {
            out->status = PVT_BAD_INPUT;
            out->error_slot = o->slot;
            return -1;
        }
        si->has_k = (uint8_t)q->has_k;
        si->k = (int8_t)q->k;
        if (!cfg->use_unhealthy && !glo_eph_healthy(e)) {
            si->excluded = PVT_EXCL_UNHEALTHY;
            continue;
        }
        if (o->has_pseudorange == o->has_transmit_time) {
            out->status = PVT_BAD_INPUT;
            out->error_slot = o->slot;
            return -1;
        }
        p = o->has_pseudorange ? o->pseudorange_m : C_LIGHT * glo_wrap_day_delta(t_rx - o->transmit_time_s);
        t_sv = t_rx - p / C_LIGHT;
        dt1 = glo_clock_bias(e, t_sv);
        t_tx = t_sv - dt1;
        dt_sv = glo_clock_bias(e, t_tx);
        age = eph_age(e, t_tx, day);
        if (fabs(age) > cfg->max_eph_age_s) {
            /* stale for this epoch: drop this satellite only (as RTKLIB's selgeph); EPHEMERIS_AGE
             * below if that leaves fewer than 4 */
            si->excluded = PVT_EXCL_EPH_AGE;
            si->eph_age_s = age;
            continue;
        }
        if (prop_by_slot && prop_by_slot[o->slot])
            glo_sat_state_incremental(prop_by_slot[o->slot], e, t_tx, cfg->step_s, PVT_PROP_MAX_GAP_S, q->pos,
                                      q->vel, 0);
        else
            glo_sat_state(e, t_tx, cfg->step_s, q->pos, q->vel, 0);
        q->p_corr = p + C_LIGHT * dt_sv - ifb_for(cfg, q->has_k, q->k);
        q->t_tx = fmod(t_tx, GLO_SECONDS_PER_DAY);
        if (q->t_tx < 0.0)
            q->t_tx += GLO_SECONDS_PER_DAY;
        q->dt_sv = dt_sv;
        q->age = age;
        si->sat_clock_s = dt_sv;
        si->eph_age_s = age;
        si->transmit_time_s = q->t_tx;
        /* remember which satinfo this prep belongs to via the slot (unique) */
        np++;
    }
    return np;
}

/* fewer prepared satellites than needed: TOO_FEW_SATELLITES, or EPHEMERIS_AGE naming the first stale one */
static int too_few(pvt_solution_t *out, int n_obs)
{
    int i;
    out->status = PVT_TOO_FEW_SATELLITES;
    for (i = 0; i < n_obs; i++)
        if (out->sats[i].excluded == PVT_EXCL_EPH_AGE) {
            out->status = PVT_EPHEMERIS_AGE;
            out->error_slot = out->sats[i].slot;
            out->error_value = out->sats[i].eph_age_s;
            break;
        }
    return out->status;
}

int pvt_solve_prop(const pvt_obs_t *obs, int n_obs, const glo_eph_t *const eph_by_slot[GLO_MAX_SLOT + 1],
                   glo_prop_t *const prop_by_slot[GLO_MAX_SLOT + 1], double receiver_time_s, int32_t day,
                   const pvt_config_t *cfg, pvt_solution_t *out)
{
    prep_t pr[PVT_MAX_SATS];
    eval_t ev[PVT_MAX_SATS];
    double G[PVT_MAX_SATS + 1][4], v[PVT_MAX_SATS + 1], w[PVT_MAX_SATS + 1], geo[3] = {0, 0, 0}; /* + the height row */
    double x[4] = {0, 0, 0, 0};
    double t_rx = receiver_time_s;
    int np = 0, i, j, k, phase, phase0, iterations = 0, rows, n_used, conv_reuse, excl, pos_bad;
    double R[3][3], b;
    double sumwv2 = 0.0;
    int all_doppler = 1;
    const int aid = cfg->has_height_aid ? 1 : 0;

    clear_solution(out);
    if (n_obs > PVT_MAX_SATS)
        n_obs = PVT_MAX_SATS;
    out->n_sats = (uint8_t)n_obs;

    /* 1-3. screen, transmit time, satellite state, corrected pseudorange */
    np = prepare(obs, n_obs, eph_by_slot, prop_by_slot, t_rx, day, cfg, out, pr);
    if (np < 0)
        return out->status;
    if (np < 4 - aid)
        return too_few(out, n_obs);

    /* 4. Gauss-Newton, coarse then fine (fine only from a warm start with skip_coarse, pvt.h); after a
     *    residual exclusion (step 9) once more, fine only, from the current x */
    excl = -1;
    phase0 = (cfg->has_x0 && cfg->skip_coarse) ? 1 : 0;
    if (cfg->has_x0) {
        for (j = 0; j < 3; j++)
            x[j] = cfg->x0[j];
    } else if (aid) {
        /* the height row needs a point with a meaningful normal: start on the surface below the mean
         * satellite direction instead of at the Earth centre (glonass/pvt.py) */
        double u[3] = {0.0, 0.0, 0.0}, a, f, s;
        for (i = 0; i < np; i++)
            for (j = 0; j < 3; j++)
                u[j] += pr[i].pos[j];
        ellipsoid_params(cfg->ellipsoid, &a, &f);
        s = (a + cfg->height_aid_m) / norm3(u);
        for (j = 0; j < 3; j++)
            x[j] = u[j] * s;
    }
attempt:
    conv_reuse = 0;
    pos_bad = 0;
    for (phase = phase0; phase < 2; phase++) {
        int fine = phase;
        double tol = fine ? cfg->tol_m : cfg->coarse_tol_m;
        int it;
        for (it = 0;; it++) {
            double dx[4], nrm;
            if (it == cfg->max_iter) {
                out->status = PVT_NO_CONVERGENCE;
                goto fail;
            }
            rows = evaluate(pr, np, x, cfg, fine, excl, G, v, w, ev, geo);
            if (rows < 4) {
                out->status = PVT_TOO_FEW_SATELLITES;
                goto fail;
            }
            if (normal_solve(rows, G, v, w, dx)) {
                out->status = PVT_SINGULAR_GEOMETRY;
                goto fail;
            }
            for (j = 0; j < 4; j++)
                x[j] += dx[j];
            iterations++;
            nrm = sqrt(dx[0] * dx[0] + dx[1] * dx[1] + dx[2] * dx[2] + dx[3] * dx[3]);
            if (nrm < tol) {
                conv_reuse = fine && cfg->reuse_last_eval;
                break;
            }
        }
    }

    /* 9. final evaluation: post-fit residuals, DOPs (unweighted geometry), diagnostics
     *    (reuse_last_eval: the converged iteration's evaluation stands, only geo is redone at x) */
    if (conv_reuse)
        pvt_ecef_to_geodetic(x, cfg->ellipsoid, &geo[0], &geo[1], &geo[2]);
    else
        rows = evaluate(pr, np, x, cfg, 1, excl, G, v, w, ev, geo);
    if (rows < 4) {
        out->status = PVT_TOO_FEW_SATELLITES;
        goto fail;
    }
    enu_matrix(geo[0], geo[1], R);
    if (dops(G, rows, R, out)) {
        out->status = PVT_SINGULAR_GEOMETRY;
        goto fail;
    }

    n_used = 0;
    sumwv2 = 0.0;
    all_doppler = 1;
    for (i = 0; i < np; i++) {
        const prep_t *p = &pr[i];
        const eval_t *q = &ev[i];
        pvt_satinfo_t *si = 0;
        double d1[3], d2[3];
        for (k = 0; k < n_obs; k++)
            if (out->sats[k].slot == p->obs->slot) {
                si = &out->sats[k];
                break;
            }
        for (j = 0; j < 3; j++) {
            d1[j] = q->rs_rot[j] - x[j];
            d2[j] = p->pos[j] - x[j];
            si->sat_pos_m[j] = q->rs_rot[j];
        }
        si->used = (uint8_t)q->used;
        si->excluded = q->used ? PVT_EXCL_NONE : (i == excl ? PVT_EXCL_RESIDUAL : PVT_EXCL_BELOW_MASK);
        si->elevation_deg = q->el * 180.0 / PI_D;
        si->azimuth_deg = q->az * 180.0 / PI_D;
        si->residual_m = q->v;
        si->sagnac_m = norm3(d1) - norm3(d2);
        si->tropo_m = q->tropo;
        si->weight = q->wgt;
        if (q->used) {
            n_used++;
            sumwv2 += q->wgt * q->v * q->v;
            if (!p->obs->has_doppler)
                all_doppler = 0;
        }
    }
    if (aid) /* the height row (the last of the final evaluation) */
        sumwv2 += w[rows - 1] * v[rows - 1] * v[rows - 1];
    b = x[3];
    out->solution_valid = 1;
    for (j = 0; j < 3; j++)
        out->ecef_m[j] = x[j];
    out->clock_bias_s = b / C_LIGHT;
    out->lat_deg = geo[0] * 180.0 / PI_D;
    out->lon_deg = geo[1] * 180.0 / PI_D;
    out->height_m = geo[2];
    out->time_s = fmod(t_rx - b / C_LIGHT, GLO_SECONDS_PER_DAY);
    if (out->time_s < 0.0)
        out->time_s += GLO_SECONDS_PER_DAY;
    out->iterations = (uint8_t)iterations;
    out->n_used = (uint8_t)n_used;
    out->height_aided = (uint8_t)aid;
    if (n_used + aid > 4) {
        out->has_sigma0 = 1;
        out->sigma0_m = sqrt(sumwv2 / (double)(n_used + aid - 4));
    }

    if (out->pdop > cfg->max_pdop) {
        out->status = PVT_SINGULAR_GEOMETRY;
        goto fail;
    }
    if (n_used + aid > 4) {
        /* fault detection (pvt.h, PVT_FDE_MIN_USED): a raw residual over max_residual_m, or the weighted
         * SSE over the chi-square limit; one exclusion per epoch with >= 2 redundancies */
        const int dof = n_used + aid - 4;
        double worst = 0.0, best = -1.0;
        int ws = 0, pick = -1;
        for (i = 0; i < np; i++)
            if (ev[i].used) {
                double wv2 = ev[i].wgt * ev[i].v * ev[i].v;
                if (fabs(ev[i].v) > worst) {
                    worst = fabs(ev[i].v);
                    ws = pr[i].obs->slot;
                }
                if (wv2 > best) { /* raim_scale 0 (the tests off): the largest weighted residual */
                    best = wv2;
                    pick = i;
                }
            }
        if (worst > cfg->max_residual_m || (cfg->raim_scale > 0.0 && sumwv2 > pvt_raim_limit(cfg, dof))) {
            pos_bad = 1;
            if (excl < 0) {
                out->error_slot = (uint8_t)ws; /* the first error, kept if the exclusion fails */
                out->error_value = worst;
            }
            if (excl < 0 && dof >= 2) {
                if (cfg->raim_scale > 0.0)
                    pick = row_to_prep(ev, np, fde_pick(rows, rows - aid, G, v, w, sumwv2,
                                                        pvt_raim_limit(cfg, dof - 1), cfg->raim_ambiguity_m));
                if (pick >= 0) {
                    /* single-fault exclusion: re-run the fine phase from here without it, check the rest */
                    excl = pick;
                    phase0 = 1;
                    goto attempt;
                }
            }
            /* not identified here: the range rates may still name the satellite (a ramp's pseudorange error
             * spreads over a high-leverage geometry, its Doppler error does not: the fault case pr_ramp) --
             * unless this is already the re-solve after an exclusion, or the chi-square tests are off */
            if (excl >= 0 || cfg->raim_scale <= 0.0)
                goto fail_res;
        }
    }
    if (!pos_bad && !(cfg->height_min_m <= geo[2] && geo[2] <= cfg->height_max_m)) {
        out->status = PVT_IMPLAUSIBLE_SOLUTION;
        goto fail;
    }

    /* 10. velocity from Doppler: one linear WLS step on the final geometry.  Its rows reuse G / v / w
     *     (the final evaluation's are no longer read): 768 B less in this frame, which sits on the
     *     firmware's deepest stack path (fix_step > pvt_solve_prop > evaluate > libm; gnss_map.py) */
    if (all_doppler && n_used >= 4) {
        double (*Gv)[4] = G, *y = v, *wv = w, sv[4];
        int nv = 0;
        for (i = 0; i < np; i++) {
            const prep_t *p = &pr[i];
            const eval_t *q = &ev[i];
            double d[3], tau, ang, ca, sa, vs[3], drot[3], beta, pdot, g, fk, evs;
            if (!q->used)
                continue;
            if (!p->has_k) {
                if (pos_bad)
                    goto fail_res; /* (only asked for the identification: glonass/pvt.py the same) */
                out->status = PVT_BAD_INPUT;
                out->error_slot = p->obs->slot;
                return out->status;
            }
            for (j = 0; j < 3; j++)
                d[j] = q->rs_rot[j] - x[j];
            tau = norm3(d) / C_LIGHT;
            ang = PZ90_OMEGA_E * tau;
            rot_earth(p->vel, ang, vs);
            ca = cos(ang);
            sa = sin(ang);
            drot[0] = PZ90_OMEGA_E * (-sa * p->pos[0] + ca * p->pos[1]);
            drot[1] = PZ90_OMEGA_E * (-ca * p->pos[0] - sa * p->pos[1]);
            drot[2] = 0.0;
            evs = dot3(q->e, vs);
            beta = (dot3(q->e, drot) - evs) / C_LIGHT;
            fk = GLO_L1_BASE_HZ + (double)p->k * GLO_L1_SPACING_HZ;
            pdot = -C_LIGHT * p->obs->doppler_hz / fk;
            g = 1.0 / (1.0 - beta);
            Gv[nv][0] = -q->e[0] * g;
            Gv[nv][1] = -q->e[1] * g;
            Gv[nv][2] = -q->e[2] * g;
            Gv[nv][3] = 1.0;
            y[nv] = pdot + C_LIGHT * p->eph->gamma_n - evs * g;
            wv[nv] = q->wgt;
            nv++;
        }
        /* height-aided fix: the vertical velocity is held at 0 too (one more row, sigma
         * height_aid_vsigma_mps): the satellites alone are the geometry the height row was needed for
         * (seen live: 4-satellite height-aided fixes reported speeds of 4 m/s median, 486 m/s
         * at the 99th percentile, 10 km/s at worst, for an antenna that did not move) */
        const int vrow = aid && cfg->height_aid_vsigma_mps > 0.0;
        const double f = (cfg->sigma_m * cfg->sigma_m) / (cfg->sigma_rr_mps * cfg->sigma_rr_mps);
        if (vrow) {
            double cl = cos(geo[0]);
            Gv[nv][0] = cl * cos(geo[1]);
            Gv[nv][1] = cl * sin(geo[1]);
            Gv[nv][2] = sin(geo[0]);
            Gv[nv][3] = 0.0;
            y[nv] = 0.0;
            wv[nv] = 1.0 / (cfg->height_aid_vsigma_mps * cfg->height_aid_vsigma_mps * f); /* chi-square units / f */
        }
        if (normal_solve(nv + vrow, Gv, y, wv, sv)) {
            if (pos_bad)
                goto fail_res; /* (only asked for the identification) */
            out->status = PVT_SINGULAR_GEOMETRY;
            return out->status;
        }
        out->has_velocity = 1;
        for (j = 0; j < 3; j++)
            out->velocity_mps[j] = sv[j];
        out->clock_drift = sv[3] / C_LIGHT;
        {
            /* post-fit range-rate residuals (into y: no longer needed) and the velocity test (pvt.h):
             * SSE in the units of sigma_rr / sin(el) = the position weights * f, the vertical row's
             * included */
            double sse = 0.0, worst = 0.0;
            int ws = 0;
            for (k = 0; k < n_obs; k++) /* (an excluded satellite keeps none from the first pass) */
                out->sats[k].has_range_rate_residual = 0;
            nv = 0;
            for (i = 0; i < np; i++) {
                if (!ev[i].used)
                    continue;
                y[nv] -= Gv[nv][0] * sv[0] + Gv[nv][1] * sv[1] + Gv[nv][2] * sv[2] + Gv[nv][3] * sv[3];
                sse += wv[nv] * y[nv] * y[nv];
                if (fabs(y[nv]) > worst) {
                    worst = fabs(y[nv]);
                    ws = pr[i].obs->slot;
                }
                for (k = 0; k < n_obs; k++)
                    if (out->sats[k].slot == pr[i].obs->slot) {
                        out->sats[k].has_range_rate_residual = 1;
                        out->sats[k].range_rate_residual_mps = y[nv];
                    }
                nv++;
            }
            if (vrow) {
                y[nv] -= Gv[nv][0] * sv[0] + Gv[nv][1] * sv[1] + Gv[nv][2] * sv[2];
                sse += wv[nv] * y[nv] * y[nv];
            }
            if (nv + vrow > 4 && cfg->raim_scale > 0.0 && sse * f > pvt_raim_limit(cfg, nv + vrow - 4)) {
                if (excl < 0 && !pos_bad) {
                    out->error_slot = (uint8_t)ws;
                    out->error_value = worst; /* m/s */
                }
                if (excl < 0 && nv + vrow - 4 >= 2) {
                    int pick = row_to_prep(ev, np, fde_pick(nv + vrow, nv, Gv, y, wv, sse,
                                                            pvt_raim_limit(cfg, nv + vrow - 5) / f,
                                                            cfg->raim_ambiguity_mps));
                    if (pick >= 0) {
                        excl = pick;
                        phase0 = 1;
                        goto attempt;
                    }
                }
                goto fail_res;
            }
        }
    }
    if (pos_bad) /* the position test failed and the range rates named no satellite */
        goto fail_res;
    if (excl >= 0) { /* the exclusion gave a clean solution (position and velocity) */
        out->error_slot = 0;
        out->error_value = 0.0;
    }
    out->status = PVT_OK;
    return PVT_OK;
fail_res:
    out->status = PVT_RESIDUALS;
fail:
    if (excl >= 0) /* the re-solve after an exclusion failed a check: the first RESIDUALS error stands */
        out->status = PVT_RESIDUALS;
    return out->status;
}

#if PVT_LINEARIZE
/* ------------------------------------------------------------------------------------------ */
/* Linearisation for a navigation filter (pvt.h; glonass/pvt.py linearize)                       */
/* ------------------------------------------------------------------------------------------ */
static pvt_solution_t lin_scratch; /* prepare()'s satinfo and status, not reported (2 KiB off the stack) */

int pvt_linearize(const pvt_obs_t *obs, int n_obs, const glo_eph_t *const eph_by_slot[GLO_MAX_SLOT + 1],
                  glo_prop_t *const prop_by_slot[GLO_MAX_SLOT + 1], double receiver_time_s, int32_t day,
                  const pvt_config_t *cfg, const double x[4], pvt_lin_row_t *rows, double geo[3])
{
    pvt_config_t c = *cfg;
    prep_t pr[PVT_MAX_SATS];
    eval_t ev[PVT_MAX_SATS];
    double G[PVT_MAX_SATS][4], v[PVT_MAX_SATS], w[PVT_MAX_SATS];
    int np, i, j;
    c.has_height_aid = 0;
    clear_solution(&lin_scratch);
    if (n_obs > PVT_MAX_SATS)
        n_obs = PVT_MAX_SATS;
    np = prepare(obs, n_obs, eph_by_slot, prop_by_slot, receiver_time_s, day, &c, &lin_scratch, pr);
    if (np < 0)
        return -1;
    (void)evaluate(pr, np, x, &c, 1, -1, G, v, w, ev, geo);
    for (i = 0; i < np; i++) {
        const prep_t *p = &pr[i];
        const eval_t *q = &ev[i];
        pvt_lin_row_t *r = &rows[i];
        r->slot = p->obs->slot;
        r->has_k = (uint8_t)p->has_k;
        r->k = (int8_t)p->k;
        r->used = (uint8_t)q->used;
        r->elevation_rad = q->el;
        r->azimuth_rad = q->az;
        for (j = 0; j < 3; j++)
            r->los[j] = q->e[j];
        r->residual_m = q->v;
        r->weight = q->wgt;
        r->has_cn0 = p->obs->has_cn0;
        r->cn0_dbhz = p->obs->cn0_dbhz;
        r->has_rr = (uint8_t)(p->obs->has_doppler && p->has_k);
        r->rr_g = 1.0;
        r->rr_y = 0.0;
        if (r->has_rr) {
            /* step 10's row (pvt_solve_prop, glonass/pvt.py _rr_row) at x */
            double d[3], tau, ang, ca, sa, vs[3], drot[3], beta, evs, g;
            for (j = 0; j < 3; j++)
                d[j] = q->rs_rot[j] - x[j];
            tau = norm3(d) / C_LIGHT;
            ang = PZ90_OMEGA_E * tau;
            rot_earth(p->vel, ang, vs);
            ca = cos(ang);
            sa = sin(ang);
            drot[0] = PZ90_OMEGA_E * (-sa * p->pos[0] + ca * p->pos[1]);
            drot[1] = PZ90_OMEGA_E * (-ca * p->pos[0] - sa * p->pos[1]);
            drot[2] = 0.0;
            evs = dot3(q->e, vs);
            beta = (dot3(q->e, drot) - evs) / C_LIGHT;
            g = 1.0 / (1.0 - beta);
            r->rr_g = g;
            r->rr_y = -C_LIGHT * p->obs->doppler_hz / (GLO_L1_BASE_HZ + (double)p->k * GLO_L1_SPACING_HZ) +
                      C_LIGHT * p->eph->gamma_n - evs * g;
        }
    }
    return np;
}

int pvt_geometry_dops(const double G[][4], int rows, double lat_rad, double lon_rad, double dop[5])
{
    double R[3][3], Gc[PVT_MAX_SATS + 1][4];
    int i, j;
    if (rows > PVT_MAX_SATS + 1)
        rows = PVT_MAX_SATS + 1;
    for (i = 0; i < rows; i++)
        for (j = 0; j < 4; j++)
            Gc[i][j] = G[i][j];
    enu_matrix(lat_rad, lon_rad, R);
    if (dops(Gc, rows, R, &lin_scratch))
        return -1;
    dop[0] = lin_scratch.gdop;
    dop[1] = lin_scratch.pdop;
    dop[2] = lin_scratch.hdop;
    dop[3] = lin_scratch.vdop;
    dop[4] = lin_scratch.tdop;
    return 0;
}
#endif

/* ------------------------------------------------------------------------------------------ */
/* Time-only solution at a held position (pvt.h; glonass/pvt.py solve_time)                       */
/* ------------------------------------------------------------------------------------------ */
typedef struct {
    double x[4];          /* dx (3), b (m) */
    double sse, var_b;    /* SSE incl. the prior; var(b) under the stated weights */
    double d, sse_rr, sw; /* drift (m/s), its SSE (chi-square units), sum of its weights */
    double worst_v;       /* the worst |residual| (m, or m/s for a range-rate failure) */
    int worst;            /* its row (-1: no redundancy) */
    uint8_t bad_t, bad_r; /* the time / range-rate test failed */
} tattempt_t;

/* Normal equations of the time-only model over rows 0..m-1 except `skip`, weights 1 / (k/w5 + nv) (k = 1: the
 * solution's, 4: the stated ones), with the position prior 1/sp2 on the first three diagonal elements. */
static void time_normal(int m, double G[][4], const double *z, const double *w5, const double *nv, int skip,
                        double sp2, double kr, double N[4][4], double rhs[4])
{
    int i, j, k;
    for (i = 0; i < 4; i++) {
        rhs[i] = 0.0;
        for (j = 0; j < 4; j++)
            N[i][j] = 0.0;
    }
    for (i = 0; i < 3; i++)
        N[i][i] = 1.0 / sp2;
    for (k = 0; k < m; k++) {
        double w;
        if (k == skip)
            continue;
        w = 1.0 / (kr / w5[k] + nv[k]);
        for (i = 0; i < 4; i++) {
            double gw = G[k][i] * w;
            rhs[i] += gw * z[k];
            for (j = 0; j < 4; j++)
                N[i][j] += gw * G[k][j];
        }
    }
}

/* One linear solve over rows 0..m-1 except `skip` (glonass/pvt.py _time_lin / _drift_lin / attempt, the same
 * summation order).  G: rows [-e, 1]; z: Pc - rho - T at the held position; w5: the PVT weights; nv: the code
 * noise variances (solution weight 1 / (1/w5 + nv), stated 1 / (4/w5 + nv)); y: range-rate terms or NULL. */
static void time_attempt(int m, double G[][4], const double *z, const double *w5, const double *nv,
                         const double *y, int skip, double sp2, double f, const pvt_config_t *cfg, tattempt_t *a)
{
    double N[4][4], L[4][4], rhs[4], wmax = -1.0, swy = 0.0;
    int k, n = 0, dof, wr = -1;
    for (k = 0; k < m; k++)
        n += k != skip;
    time_normal(m, G, z, w5, nv, skip, sp2, 1.0, N, rhs);
    a->bad_t = a->bad_r = 0;
    a->worst = -1;
    a->worst_v = 0.0;
    a->d = a->sse_rr = a->sw = 0.0;
    /* the prior rows keep both matrices positive definite (cholesky4 fails only on non-finite input) */
    if (cholesky4(N, L)) {
        a->x[0] = a->x[1] = a->x[2] = a->x[3] = 0.0;
        a->sse = a->var_b = 1e300;
        a->bad_t = 1;
        return;
    }
    chol_solve4(L, rhs, a->x);
    time_normal(m, G, z, w5, nv, skip, sp2, 4.0, N, rhs); /* the stated weights: var(b) = (N^-1)[3][3] */
    if (cholesky4(N, L)) {
        a->var_b = 1e300;
    } else {
        double e3[4] = {0.0, 0.0, 0.0, 1.0};
        chol_solve4(L, e3, rhs);
        a->var_b = rhs[3];
    }
    a->sse = 0.0;
    for (k = 0; k < m; k++) {
        double v;
        if (k == skip)
            continue;
        v = z[k] - (G[k][0] * a->x[0] + G[k][1] * a->x[1] + G[k][2] * a->x[2] + G[k][3] * a->x[3]);
        a->sse += 1.0 / (1.0 / w5[k] + nv[k]) * v * v;
        if (fabs(v) > wmax) {
            wmax = fabs(v);
            wr = k;
        }
    }
    a->sse += (a->x[0] * a->x[0] + a->x[1] * a->x[1] + a->x[2] * a->x[2]) / sp2;
    dof = n - 1;
    if (dof >= 1) {
        a->worst = wr;
        a->worst_v = wmax;
        a->bad_t = (uint8_t)(wmax > cfg->max_residual_m || (cfg->raim_scale > 0.0 && a->sse > pvt_raim_limit(cfg, dof)));
    }
    if (y) {
        for (k = 0; k < m; k++)
            if (k != skip) {
                a->sw += w5[k];
                swy += w5[k] * y[k];
            }
        a->d = swy / a->sw;
        wmax = -1.0;
        wr = -1;
        for (k = 0; k < m; k++)
            if (k != skip) {
                double r = y[k] - a->d;
                a->sse_rr += w5[k] * r * r;
                if (fabs(r) > wmax) {
                    wmax = fabs(r);
                    wr = k;
                }
            }
        a->sse_rr *= f;
        if (dof >= 1 && cfg->raim_scale > 0.0 && a->sse_rr > pvt_raim_limit(cfg, dof)) {
            a->bad_r = 1;
            if (!a->bad_t) {
                a->worst = wr;
                a->worst_v = wmax;
            }
        }
    }
}

/* The part after the evaluation at the held position: noise variances, the range-rate terms, the test and the
 * single exclusion (pvt.h), the output.  noinline: its frame is never on the stack while evaluate() runs
 * (pvt_solve_prop > evaluate > libm is the firmware's deepest path, host/gnss_map.py); no libm call below it
 * but pow (the Earth-rotation angle of the range-rate model, ~5e-6 rad, takes its Taylor series: the terms
 * dropped are below 1e-22, so the result equals cos / sin in double). */
static __attribute__((noinline)) int time_finish(const prep_t *pr, const eval_t *ev, int np, int n_obs, int m,
                                                 double G[][4], const double *z, const double *w5, const double *geo,
                                                 const double *x, double sp2, double t_rx, const pvt_config_t *cfg,
                                                 pvt_solution_t *out, pvt_time_t *tt)
{
    double nv[PVT_TIME_MAX_SATS], y[PVT_TIME_MAX_SATS], b, s0;
    const double f = cfg->sigma_m * cfg->sigma_m / (cfg->sigma_rr_mps * cfg->sigma_rr_mps);
    tattempt_t best, first, a;
    int i, j, k, row, excl = -1, all_doppler = 1, kept, q;
    for (i = 0, row = 0; i < np; i++) {
        const prep_t *p = &pr[i];
        const eval_t *e = &ev[i];
        double d[3], tau, ang, ca, sa, vs[3], drot[3], beta, pdot, g, evs, s;
        if (!e->used)
            continue;
        s = PVT_TIME_NOISE_M *
            pow(10.0, (45.0 - (p->obs->has_cn0 ? p->obs->cn0_dbhz : PVT_TIME_NOISE_CN0_DEFAULT)) / 20.0);
        nv[row] = s * s;
        if (!p->obs->has_doppler || !p->has_k) {
            all_doppler = 0;
            row++;
            continue;
        }
        /* the PVT's step 10 with the receiver velocity 0 (a held position is a static antenna) */
        for (j = 0; j < 3; j++)
            d[j] = e->rs_rot[j] - x[j];
        tau = norm3(d) / C_LIGHT;
        ang = PZ90_OMEGA_E * tau;
        sa = ang * (1.0 - ang * ang / 6.0);
        ca = 1.0 - ang * ang / 2.0;
        vs[0] = ca * p->vel[0] + sa * p->vel[1];
        vs[1] = -sa * p->vel[0] + ca * p->vel[1];
        vs[2] = p->vel[2];
        drot[0] = PZ90_OMEGA_E * (-sa * p->pos[0] + ca * p->pos[1]);
        drot[1] = PZ90_OMEGA_E * (-ca * p->pos[0] - sa * p->pos[1]);
        drot[2] = 0.0;
        evs = dot3(e->e, vs);
        beta = (dot3(e->e, drot) - evs) / C_LIGHT;
        pdot = -C_LIGHT * p->obs->doppler_hz / (GLO_L1_BASE_HZ + (double)p->k * GLO_L1_SPACING_HZ);
        g = 1.0 / (1.0 - beta);
        y[row++] = pdot + C_LIGHT * p->eph->gamma_n - evs * g;
    }
    time_attempt(m, G, z, w5, nv, all_doppler ? y : 0, -1, sp2, f, cfg, &first);
    best = first;
    if (first.bad_t || first.bad_r) {
        double score, best_score = 0.0;
        excl = -2; /* inconsistent: not identified unless one single exclusion below is */
        for (q = 0; m >= 3 && q < m; q++) {
            time_attempt(m, G, z, w5, nv, all_doppler ? y : 0, q, sp2, f, cfg, &a);
            if (a.bad_t || a.bad_r)
                continue;
            score = a.sse + (all_doppler ? a.sse_rr : 0.0);
            if (excl < 0 || score < best_score) {
                excl = q;
                best_score = score;
                best = a;
            }
        }
        for (q = 0; excl >= 0 && q < m; q++) { /* another explanation that moves the bias / drift elsewhere */
            if (q == excl)
                continue;
            time_attempt(m, G, z, w5, nv, all_doppler ? y : 0, q, sp2, f, cfg, &a);
            if (a.bad_t || a.bad_r)
                continue;
            if (fabs(a.x[3] - best.x[3]) > cfg->raim_ambiguity_m ||
                (all_doppler && fabs(a.d - best.d) > cfg->raim_ambiguity_mps))
                excl = -2;
        }
        if (excl < 0)
            best = first;
    }
    /* the solution (also the fitted one a RESIDUALS refusal carries) */
    b = best.x[3];
    kept = m - (excl >= 0 ? 1 : 0);
    out->solution_valid = 1;
    for (j = 0; j < 3; j++) {
        out->ecef_m[j] = x[j];
        tt->dx_m[j] = best.x[j];
    }
    out->clock_bias_s = b / C_LIGHT;
    out->lat_deg = geo[0] * 180.0 / PI_D;
    out->lon_deg = geo[1] * 180.0 / PI_D;
    out->height_m = geo[2];
    out->time_s = fmod(t_rx - b / C_LIGHT, GLO_SECONDS_PER_DAY);
    if (out->time_s < 0.0)
        out->time_s += GLO_SECONDS_PER_DAY;
    out->n_used = (uint8_t)kept;
    tt->dof = (uint8_t)(kept - 1);
    tt->sse = best.sse;
    tt->sse_limit = pvt_raim_limit(cfg, kept - 1);
    s0 = kept > 1 ? best.sse / (double)(kept - 1) : 1.0;
    tt->sigma_s = sqrt(best.var_b * (s0 > 1.0 ? s0 : 1.0)) / C_LIGHT;
    /* the held position's share: var(b) less var(b) with the position known to PVT_TIME_POS_SIGMA_MIN_M */
    time_attempt(m, G, z, w5, nv, all_doppler ? y : 0, excl >= 0 ? excl : -1,
                 PVT_TIME_POS_SIGMA_MIN_M * PVT_TIME_POS_SIGMA_MIN_M, f, cfg, &a);
    tt->sigma_pos_s = best.var_b > a.var_b ? sqrt((best.var_b - a.var_b) * (s0 > 1.0 ? s0 : 1.0)) / C_LIGHT : 0.0;
    if (kept > 1) {
        out->has_sigma0 = 1;
        out->sigma0_m = sqrt(s0);
    }
    if (all_doppler) {
        double s0r = kept > 1 ? best.sse_rr / (double)(kept - 1) : 1.0;
        tt->has_drift = 1;
        tt->sse_rr = best.sse_rr;
        tt->sigma_drift = sqrt(4.0 / (f * best.sw) * (s0r > 1.0 ? s0r : 1.0)) / C_LIGHT;
        out->clock_drift = best.d / C_LIGHT;
    }
    tt->min_el_deg = 90.0;
    for (i = 0, row = 0; i < np; i++) {
        const prep_t *p = &pr[i];
        const eval_t *e = &ev[i];
        pvt_satinfo_t *si = &out->sats[0];
        const int in_sol = e->used && row != excl;
        double d1[3], d2[3];
        for (k = 0; k < n_obs; k++)
            if (out->sats[k].slot == p->obs->slot) {
                si = &out->sats[k];
                break;
            }
        for (j = 0; j < 3; j++) {
            d1[j] = e->rs_rot[j] - x[j];
            d2[j] = p->pos[j] - x[j];
            si->sat_pos_m[j] = e->rs_rot[j];
        }
        si->used = (uint8_t)in_sol;
        si->excluded = in_sol ? PVT_EXCL_NONE : (e->used ? PVT_EXCL_RESIDUAL : PVT_EXCL_BELOW_MASK);
        si->elevation_deg = e->el * 180.0 / PI_D;
        si->azimuth_deg = e->az * 180.0 / PI_D;
        si->residual_m = e->v + dot3(e->e, best.x) - b; /* z - (-e . dx + b) */
        si->sagnac_m = norm3(d1) - norm3(d2);
        si->tropo_m = e->tropo;
        si->weight = e->wgt;
        if (in_sol) {
            if (si->elevation_deg < tt->min_el_deg)
                tt->min_el_deg = si->elevation_deg;
            if (all_doppler) {
                si->has_range_rate_residual = 1;
                si->range_rate_residual_mps = y[row] - best.d;
            }
        }
        if (e->used) {
            if (row == excl)
                tt->excluded_slot = p->obs->slot;
            if (excl == -2 && row == first.worst) {
                out->error_slot = p->obs->slot;
                out->error_value = first.worst_v;
            }
            row++;
        }
    }
    out->status = excl == -2 ? PVT_RESIDUALS : PVT_OK;
    return out->status;
}

int pvt_solve_time(const pvt_obs_t *obs, int n_obs, const glo_eph_t *const eph_by_slot[GLO_MAX_SLOT + 1],
                   glo_prop_t *const prop_by_slot[GLO_MAX_SLOT + 1], double receiver_time_s, int32_t day,
                   const pvt_hold_t *hold, const pvt_config_t *cfg, pvt_solution_t *out, pvt_time_t *tt)
{
    prep_t pr[PVT_TIME_MAX_SATS];
    eval_t ev[PVT_TIME_MAX_SATS];
    double G[PVT_TIME_MAX_SATS][4], z[PVT_TIME_MAX_SATS], w5[PVT_TIME_MAX_SATS], geo[3] = {0, 0, 0}, x[4], sp;
    int np, i, rows;
    uint8_t *tp = (uint8_t *)tt;

    clear_solution(out);
    for (i = 0; i < (int)sizeof(*tt); i++)
        tp[i] = 0;
    if (n_obs > PVT_TIME_MAX_SATS)
        n_obs = PVT_TIME_MAX_SATS;
    out->n_sats = (uint8_t)n_obs;
    if (cfg->has_height_aid || !hold) {
        out->status = PVT_BAD_INPUT;
        return out->status;
    }
    sp = hold->sigma_m > PVT_TIME_POS_SIGMA_MIN_M ? hold->sigma_m : PVT_TIME_POS_SIGMA_MIN_M;
    np = prepare(obs, n_obs, eph_by_slot, prop_by_slot, receiver_time_s, day, cfg, out, pr);
    if (np < 0)
        return out->status;
    if (np < 1)
        return too_few(out, n_obs);
    for (i = 0; i < 3; i++)
        x[i] = hold->pos_m[i];
    x[3] = 0.0;
    rows = evaluate(pr, np, x, cfg, 1, -1, G, z, w5, ev, geo); /* z = Pc - rho - T (x[3] = 0) */
    if (rows < 1) {
        out->status = PVT_TOO_FEW_SATELLITES;
        return out->status;
    }
    return time_finish(pr, ev, np, n_obs, rows, G, z, w5, geo, x, sp * sp, receiver_time_s, cfg, out, tt);
}

/* ------------------------------------------------------------------------------------------ */
/* Measurement formation (see pvt.h)                                                             */
/* ------------------------------------------------------------------------------------------ */
#define TWO32 4294967296.0

static double wrap_sod(double t)
{
    t = fmod(t, GLO_SECONDS_PER_DAY);
    if (t < 0.0)
        t += GLO_SECONDS_PER_DAY;
    return t;
}

double pvt_transmit_time_s(const pvt_meas_snapshot_t *m, uint32_t n_meas)
{
    pvt_time_split_t t;
    pvt_transmit_time_split(m, n_meas, &t);
    return pvt_time_split_to_s(&t);
}

void pvt_time_split_normalize(pvt_time_split_t *t)
{
    double f = floor(t->frac);
    int32_t s = (int32_t)(t->sec % 86400u) + (int32_t)f;
    t->frac -= f;
    s %= 86400;
    if (s < 0)
        s += 86400;
    t->sec = (uint32_t)s;
}

double pvt_time_split_to_s(const pvt_time_split_t *t)
{
    return (double)t->sec + t->frac;
}

void pvt_transmit_time_split(const pvt_meas_snapshot_t *m, uint32_t n_meas, pvt_time_split_t *out)
{
    int32_t gap = (int32_t)(n_meas - m->epoch_sample); /* samples from the record to n_meas */
    double chips_at_g = (double)m->code_frac / TWO32;                /* replica phase at g, chips */
    double chips_gap = (double)gap * ((double)m->code_fcw / TWO32);  /* replica advance g -> n_meas */
    out->sec = m->string_start_s + m->ms_count / 1000u;
    out->frac = (double)(m->ms_count % 1000u) * 1e-3 + (chips_at_g + chips_gap) / GLO_CODE_RATE_HZ;
    pvt_time_split_normalize(out);
}

double pvt_pseudorange_m(const pvt_time_split_t *t_rx, const pvt_time_split_t *t_sv)
{
    int32_t ds = (int32_t)t_rx->sec - (int32_t)t_sv->sec;
    if (ds >= 43200)
        ds -= 86400;
    if (ds < -43200)
        ds += 86400;
    return C_LIGHT * ((double)ds + (t_rx->frac - t_sv->frac));
}

double pvt_doppler_from_fcw(int32_t carr_fcw, int k, double fs_hz)
{
    double f_nco = (double)carr_fcw / TWO32 * fs_hz;
    return f_nco - (double)k * GLO_L1_SPACING_HZ;
}

void pvt_obs_from_snapshot(const pvt_meas_snapshot_t *m, uint32_t n_meas, double fs_hz, const pvt_rx_clock_t *clk,
                           pvt_obs_t *o)
{
    pvt_time_split_t tsv;
    pvt_transmit_time_split(m, n_meas, &tsv);
    o->slot = m->slot;
    o->has_k = 1;
    o->k = m->k;
    o->has_pseudorange = 0;
    o->pseudorange_m = 0.0;
    o->has_transmit_time = 0;
    o->transmit_time_s = 0.0;
    if (clk && clk->valid) {
        pvt_time_split_t trx;
        pvt_rx_time_split(clk, n_meas, &trx);
        o->has_pseudorange = 1;
        o->pseudorange_m = pvt_pseudorange_m(&trx, &tsv);
    } else {
        o->has_transmit_time = 1;
        o->transmit_time_s = pvt_time_split_to_s(&tsv);
    }
    o->has_cn0 = 1;
    o->cn0_dbhz = m->cn0_dbhz;
    o->has_doppler = m->has_doppler;
    o->doppler_hz = m->has_doppler ? pvt_doppler_from_fcw(m->carr_fcw, m->k, fs_hz) : 0.0;
}

void pvt_rx_time_init(pvt_rx_clock_t *c, const double *tt, int n, uint32_t n_meas, double fs_hz)
{
    double ref, best = 0.0, t;
    int i;
    c->valid = 0;
    if (n <= 0)
        return;
    ref = tt[0];
    for (i = 1; i < n; i++) {
        double d = glo_wrap_day_delta(tt[i] - ref);
        if (d > best)
            best = d;
    }
    t = wrap_sod(ref + best + PVT_NOMINAL_FLIGHT_S);
    c->t0.sec = (uint32_t)floor(t);
    c->t0.frac = t - floor(t);
    c->n0 = n_meas;
    c->fs_hz = fs_hz;
    c->valid = 1;
}

void pvt_rx_time_split(const pvt_rx_clock_t *c, uint32_t n, pvt_time_split_t *out)
{
    int32_t dn = (int32_t)(n - c->n0);
    *out = c->t0;
    out->frac += (double)dn / c->fs_hz;
    pvt_time_split_normalize(out);
}

double pvt_rx_time_s(const pvt_rx_clock_t *c, uint32_t n)
{
    pvt_time_split_t t;
    pvt_rx_time_split(c, n, &t);
    return pvt_time_split_to_s(&t);
}

void pvt_rx_time_rebase(pvt_rx_clock_t *c, uint32_t n)
{
    pvt_time_split_t t;
    pvt_rx_time_split(c, n, &t);
    c->t0 = t;
    c->n0 = n;
}
void pvt_rx_time_steer(pvt_rx_clock_t *c, double clock_bias_s)
{
    c->t0.frac -= clock_bias_s;
    pvt_time_split_normalize(&c->t0);
}
