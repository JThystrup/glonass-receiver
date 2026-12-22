/* nav_kf.c -- see nav_kf.h.  Port of glonass/nav_kf.py step by step (its module notes are the algorithm
 * description); the arithmetic follows the Python's order so the two agree to rounding.
 */
#include <math.h>

#include "nav_kf.h"

#define C_LIGHT SPEED_OF_LIGHT
#define IB 6
#define ID 7

void nav_kf_config_default(nav_kf_config_t *c)
{
    c->model = NAV_KF_STATIC;
    c->check_min_used = 5;
    c->max_bias_states = 10;
    c->restart_reject_epochs = 10;
    c->check_epochs = 5;
    c->pr_scale = 0.4;
    c->sigma_rr_mps = 0.5;
    c->q_pos_static = 1e-3;
    c->q_acc_walking[0] = 0.5;
    c->q_acc_walking[1] = 0.05;
    c->q_acc_vehicle[0] = 5.0;
    c->q_acc_vehicle[1] = 0.5;
    c->q_clk_bias = 1e-2;
    c->q_clk_drift = 4e-2;
    c->gate = 5.0;
    c->height_sigma_m = 10.0;
    c->fix_sigma_m = 50.0;
    c->coast_s = 30.0;
    c->check_sigmas = 5.0;
    c->max_bias_s = 0.5;
    c->init_vel_sigma_mps[0] = 0.0;
    c->init_vel_sigma_mps[1] = 2.0;
    c->init_vel_sigma_mps[2] = 20.0;
    c->init_drift_sigma_mps = 100.0;
    c->bias_sigma_m = 30.0;
    c->bias_tau_s = 1200.0;
    c->bias_keep_s = 60.0;
}

/* ---- state ---------------------------------------------------------------------------------------------- */

void nav_kf_stop(nav_kf_t *kf)
{
    int i, j;
    kf->active = 0;
    kf->n = 8;
    for (i = 0; i < NAV_KF_N; i++) {
        kf->x[i] = 0.0;
        for (j = 0; j < NAV_KF_N; j++)
            kf->P[i][j] = 0.0;
    }
    for (i = 0; i < NAV_KF_MAX_BIAS; i++) {
        kf->slots[i] = 0;
        kf->unseen[i] = 0.0;
    }
    kf->since_update = HUGE_VAL;
    kf->reject_run = 0;
    kf->check_run = 0;
}

void nav_kf_init(nav_kf_t *kf)
{
    kf->restarts = 0;
    kf->refused = 0;
    nav_kf_stop(kf);
}

static void snap_sigma(const pvt_solution_t *sol, double sigma_m, double *sf, double *st, double *s0)
{
    double s = sol->has_sigma0 ? sol->sigma0_m : 0.0;
    *s0 = s > 1.0 ? s : 1.0;
    *sf = sol->pdop * 2.0 * sigma_m * *s0;
    *st = (sol->tdop > 0.5 ? sol->tdop : 0.5) * 2.0 * sigma_m * *s0;
}

void nav_kf_start(nav_kf_t *kf, const nav_kf_config_t *c, const pvt_config_t *pc, const pvt_solution_t *sol)
{
    double sf, st, s0, sv, sd;
    int i;
    snap_sigma(sol, pc->sigma_m, &sf, &st, &s0);
    nav_kf_stop(kf);
    for (i = 0; i < 3; i++) {
        kf->x[i] = sol->ecef_m[i];
        if (c->model != NAV_KF_STATIC && sol->has_velocity)
            kf->x[3 + i] = sol->velocity_mps[i];
    }
    kf->x[IB] = sol->clock_bias_s * C_LIGHT;
    kf->x[ID] = (sol->has_velocity ? sol->clock_drift : 0.0) * C_LIGHT;
    sv = c->init_vel_sigma_mps[c->model >= 1 && c->model <= 3 ? c->model - 1 : 0];
    sd = sol->has_velocity ? (sol->tdop > 0.5 ? sol->tdop : 0.5) * 1.0 * s0 : c->init_drift_sigma_mps;
    for (i = 0; i < 3; i++) {
        kf->P[i][i] = sf * sf;
        kf->P[3 + i][3 + i] = sv * sv;
    }
    kf->P[IB][IB] = st * st;
    kf->P[ID][ID] = sd * sd;
    kf->active = 1;
    kf->since_update = 0.0;
}

void nav_kf_steer(nav_kf_t *kf, double dbias_s)
{
    kf->x[IB] -= C_LIGHT * dbias_s;
}

static void bias_drop(nav_kf_t *kf, int i)
{
    const int s = 8 + i, n = kf->n;
    int a, b;
    for (a = s; a < n - 1; a++)
        kf->x[a] = kf->x[a + 1];
    for (a = 0; a < n; a++) /* column s out (every row) */
        for (b = s; b < n - 1; b++)
            kf->P[a][b] = kf->P[a][b + 1];
    for (a = s; a < n - 1; a++) /* then row s out */
        for (b = 0; b < n - 1; b++)
            kf->P[a][b] = kf->P[a + 1][b];
    for (a = 0; a < n; a++) {
        kf->P[a][n - 1] = 0.0;
        kf->P[n - 1][a] = 0.0;
    }
    kf->x[n - 1] = 0.0;
    for (a = i; a < kf->n - 9; a++) {
        kf->slots[a] = kf->slots[a + 1];
        kf->unseen[a] = kf->unseen[a + 1];
    }
    kf->n--;
}

static int bias_index(const nav_kf_t *kf, uint8_t slot)
{
    int i;
    for (i = 0; i < kf->n - 8; i++)
        if (kf->slots[i] == slot)
            return i;
    return -1;
}

/* A bias state for slot; when all are in use, the longest-unseen one of a satellite not in this epoch makes room
 * (current[] / n_cur: the slots with a pseudorange row this epoch) -- or, if every one is in it, slot gets none. */
static void bias_add(nav_kf_t *kf, const nav_kf_config_t *c, uint8_t slot, const uint8_t *current, int n_cur)
{
    int n, i, j, pick = -1;
    int cap = c->max_bias_states < NAV_KF_MAX_BIAS ? c->max_bias_states : NAV_KF_MAX_BIAS;
    if (kf->n - 8 >= cap) {
        for (i = 0; i < kf->n - 8; i++) {
            int in_cur = 0;
            for (j = 0; j < n_cur; j++)
                in_cur |= current[j] == kf->slots[i];
            if (!in_cur && (pick < 0 || kf->unseen[i] > kf->unseen[pick]))
                pick = i;
        }
        if (pick < 0)
            return;
        bias_drop(kf, pick);
    }
    n = kf->n;
    kf->x[n] = 0.0;
    for (i = 0; i <= n; i++) {
        kf->P[n][i] = 0.0;
        kf->P[i][n] = 0.0;
    }
    kf->P[n][n] = c->bias_sigma_m * c->bias_sigma_m;
    kf->slots[n - 8] = slot;
    kf->unseen[n - 8] = 0.0;
    kf->n++;
}

static void symmetrise(nav_kf_t *kf)
{
    int i, j;
    for (i = 0; i < kf->n; i++)
        for (j = i + 1; j < kf->n; j++) {
            double v = 0.5 * (kf->P[i][j] + kf->P[j][i]);
            kf->P[i][j] = v;
            kf->P[j][i] = v;
        }
}

/* ---- predict ------------------------------------------------------------------------------------------- */

void nav_kf_predict(nav_kf_t *kf, const nav_kf_config_t *c, double dt)
{
    const int n = kf->n, stat = c->model == NAV_KF_STATIC;
    double phi = 1.0, R[3][3], Qa[3][3], d[3], lat, lon, h, qb = c->q_clk_bias, qd = c->q_clk_drift;
    int i, j, k;
    if (n > 8) {
        phi = exp(-dt / c->bias_tau_s);
        for (i = 0; i < n - 8; i++)
            kf->unseen[i] += dt;
    }
    /* x = F x */
    if (!stat)
        for (i = 0; i < 3; i++)
            kf->x[i] = kf->x[i] + dt * kf->x[3 + i];
    kf->x[IB] = kf->x[IB] + dt * kf->x[ID];
    for (i = 8; i < n; i++)
        kf->x[i] = phi * kf->x[i];
    /* P = F P F': rows, then columns (F = I + the position-velocity and bias-drift couplings, phi on the biases) */
    for (j = 0; j < n; j++) {
        if (!stat)
            for (i = 0; i < 3; i++)
                kf->P[i][j] = kf->P[i][j] + dt * kf->P[3 + i][j];
        kf->P[IB][j] = kf->P[IB][j] + dt * kf->P[ID][j];
        for (i = 8; i < n; i++)
            kf->P[i][j] = phi * kf->P[i][j];
    }
    for (j = 0; j < n; j++) {
        if (!stat)
            for (i = 0; i < 3; i++)
                kf->P[j][i] = kf->P[j][i] + dt * kf->P[j][3 + i];
        kf->P[j][IB] = kf->P[j][IB] + dt * kf->P[j][ID];
        for (i = 8; i < n; i++)
            kf->P[j][i] = kf->P[j][i] * phi;
    }
    /* + Q */
    if (stat) {
        for (i = 0; i < 3; i++)
            kf->P[i][i] += c->q_pos_static * dt;
    } else {
        const double *q = c->model == NAV_KF_WALKING ? c->q_acc_walking : c->q_acc_vehicle;
        pvt_ecef_to_geodetic(kf->x, PVT_ELL_WGS84, &lat, &lon, &h);
        {
            double sl = sin(lat), cl = cos(lat), so = sin(lon), co = cos(lon);
            R[0][0] = -so;      R[0][1] = co;       R[0][2] = 0.0;
            R[1][0] = -sl * co; R[1][1] = -sl * so; R[1][2] = cl;
            R[2][0] = cl * co;  R[2][1] = cl * so;  R[2][2] = sl;
        }
        d[0] = q[0];
        d[1] = q[0];
        d[2] = q[1];
        for (i = 0; i < 3; i++)
            for (j = 0; j < 3; j++) {
                double s = 0.0;
                for (k = 0; k < 3; k++)
                    s += R[k][i] * d[k] * R[k][j];
                Qa[i][j] = s;
            }
        for (i = 0; i < 3; i++)
            for (j = 0; j < 3; j++) {
                kf->P[i][j] += Qa[i][j] * (dt * dt * dt) / 3.0;
                kf->P[i][3 + j] += Qa[i][j] * (dt * dt) / 2.0;
                kf->P[3 + i][j] += Qa[i][j] * (dt * dt) / 2.0;
                kf->P[3 + i][3 + j] += Qa[i][j] * dt;
            }
    }
    kf->P[IB][IB] += qb * dt + qd * (dt * dt * dt) / 3.0;
    kf->P[IB][ID] += qd * (dt * dt) / 2.0;
    kf->P[ID][IB] += qd * (dt * dt) / 2.0;
    kf->P[ID][ID] += qd * dt;
    for (i = 8; i < n; i++)
        kf->P[i][i] += c->bias_sigma_m * c->bias_sigma_m * (1.0 - phi * phi);
    if (stat) {
        for (i = 3; i < 6; i++) {
            kf->x[i] = 0.0;
            for (j = 0; j < n; j++) {
                kf->P[i][j] = 0.0;
                kf->P[j][i] = 0.0;
            }
        }
    }
    symmetrise(kf);
}

/* ---- update -------------------------------------------------------------------------------------------- */

/* One scalar measurement: h (n entries), innovation nu, variance r.  1 when taken, 0 when refused by the gate. */
static int scalar_update(nav_kf_t *kf, const nav_kf_config_t *c, const double *h, double nu, double r)
{
    const int n = kf->n;
    double PH[NAV_KF_N], K[NAV_KF_N], S = 0.0;
    int i, j;
    for (i = 0; i < n; i++) {
        double s = 0.0;
        for (j = 0; j < n; j++)
            s += kf->P[i][j] * h[j];
        PH[i] = s;
    }
    for (i = 0; i < n; i++)
        S += h[i] * PH[i];
    S += r;
    if (nu * nu > c->gate * c->gate * S)
        return 0;
    for (i = 0; i < n; i++) {
        K[i] = PH[i] / S;
        kf->x[i] = kf->x[i] + K[i] * nu;
    }
    /* Joseph form, expanded: P - K PH' - PH K' + S K K' */
    for (i = 0; i < n; i++)
        for (j = 0; j < n; j++)
            kf->P[i][j] = kf->P[i][j] - K[i] * PH[j] - PH[i] * K[j] + S * (K[i] * K[j]);
    symmetrise(kf);
    return 1;
}

static void enu_of(const double xyz[3], double *lat, double *lon, double *h, double R[3][3])
{
    double sl, cl, so, co;
    pvt_ecef_to_geodetic(xyz, PVT_ELL_WGS84, lat, lon, h);
    sl = sin(*lat);
    cl = cos(*lat);
    so = sin(*lon);
    co = cos(*lon);
    R[0][0] = -so;      R[0][1] = co;       R[0][2] = 0.0;
    R[1][0] = -sl * co; R[1][1] = -sl * so; R[1][2] = cl;
    R[2][0] = cl * co;  R[2][1] = cl * so;  R[2][2] = sl;
}

static void update(nav_kf_t *kf, const nav_kf_config_t *c, const pvt_config_t *pc, const pvt_obs_t *obs, int n_obs,
                   const glo_eph_t *const *eph_by_slot, glo_prop_t *const *prop_by_slot, double t_rx, int32_t day,
                   int has_height, double height_hold, nav_kf_out_t *out)
{
    pvt_lin_row_t rows[PVT_MAX_SATS];
    double x0[8], x4[4], geo[3], h[NAV_KF_N], G[PVT_MAX_SATS][4];
    uint8_t current[PVT_MAX_SATS];
    int nr, i, j, n_rows = 0, n_meas = 0, n_cur = 0, n_g = 0, n_pr_refused;
    for (i = 0; i < 8; i++)
        x0[i] = kf->x[i];
    x4[0] = x0[0];
    x4[1] = x0[1];
    x4[2] = x0[2];
    x4[3] = x0[IB];
    nr = pvt_linearize(obs, n_obs, eph_by_slot, prop_by_slot, t_rx, day, pc, x4, rows, geo);
    if (nr < 0)
        nr = 0;
    if (c->bias_sigma_m > 0.0) {
        for (i = 0; i < nr; i++)
            if (rows[i].used)
                current[n_cur++] = rows[i].slot;
        for (i = 0; i < nr; i++)
            if (rows[i].used && bias_index(kf, rows[i].slot) < 0)
                bias_add(kf, c, rows[i].slot, current, n_cur);
    }
    for (i = 0; i < nr; i++) {
        const pvt_lin_row_t *q = &rows[i];
        double r, nu, d;
        int bj;
        out->sat_slot[out->n_sat] = q->slot;
        out->sat_el_deg[out->n_sat] = q->elevation_rad * (180.0 / 3.14159265358979323846);
        out->sat_az_deg[out->n_sat++] = q->azimuth_rad * (180.0 / 3.14159265358979323846);
        if (!q->used)
            continue;
        n_rows++;
        for (j = 0; j < kf->n; j++)
            h[j] = 0.0;
        h[0] = -q->los[0];
        h[1] = -q->los[1];
        h[2] = -q->los[2];
        h[IB] = 1.0;
        r = c->pr_scale * c->pr_scale / q->weight;
        bj = bias_index(kf, q->slot);
        if (bj >= 0) {
            h[8 + bj] = 1.0;
            kf->unseen[bj] = 0.0;
        } else if (c->bias_sigma_m > 0.0) {
            r += c->bias_sigma_m * c->bias_sigma_m; /* no state left for it: its bias counted as noise */
        }
        d = 0.0;
        for (j = 0; j < 8; j++)
            d += h[j] * (kf->x[j] - x0[j]);
        nu = q->residual_m - d;
        d = 0.0;
        for (j = 8; j < kf->n; j++)
            d += h[j] * kf->x[j];
        nu = nu - d;
        out->innov_slot[out->n_innov] = q->slot;
        out->innov_m[out->n_innov++] = nu;
        if (scalar_update(kf, c, h, nu, r)) {
            out->n_pr++;
            out->used_slots[out->n_used++] = q->slot;
            G[n_g][0] = -q->los[0];
            G[n_g][1] = -q->los[1];
            G[n_g][2] = -q->los[2];
            G[n_g][3] = 1.0;
            n_g++;
        } else {
            out->n_refused++;
        }
        if (q->has_rr) {
            double s, sel = sin(q->elevation_rad);
            n_meas++;
            for (j = 0; j < kf->n; j++)
                h[j] = 0.0;
            h[3] = -q->rr_g * q->los[0];
            h[4] = -q->rr_g * q->los[1];
            h[5] = -q->rr_g * q->los[2];
            h[ID] = 1.0;
            s = c->sigma_rr_mps / (sel > 0.1 ? sel : 0.1);
            d = 0.0;
            for (j = 0; j < kf->n; j++)
                d += h[j] * kf->x[j];
            if (scalar_update(kf, c, h, q->rr_y - d, s * s))
                out->n_rr++;
            else
                out->n_refused++;
        }
    }
    if (n_rows < 4 && has_height) {
        double nv[3], cl = cos(geo[0]), vs = 0.0, dx = 0.0;
        int a, b;
        nv[0] = cl * cos(geo[1]);
        nv[1] = cl * sin(geo[1]);
        nv[2] = sin(geo[0]);
        for (a = 0; a < 3; a++) {
            double s = 0.0;
            for (b = 0; b < 3; b++)
                s += kf->P[a][b] * nv[b];
            vs += nv[a] * s;
        }
        if (sqrt(vs > 0.0 ? vs : 0.0) > c->height_sigma_m) {
            for (j = 0; j < kf->n; j++)
                h[j] = 0.0;
            for (a = 0; a < 3; a++) {
                h[a] = nv[a];
                dx += nv[a] * (kf->x[a] - x0[a]);
            }
            out->height_row = (uint8_t)scalar_update(kf, c, h, height_hold - geo[2] - dx,
                                                     c->height_sigma_m * c->height_sigma_m);
        }
    }
    kf->refused += out->n_refused;
    n_meas += n_rows;
    n_pr_refused = n_rows - out->n_pr;
    if ((n_rows && 2 * n_pr_refused > n_rows) || (n_meas && 2 * out->n_refused > n_meas))
        kf->reject_run++;
    else
        kf->reject_run = 0;
    if (n_g >= 4) {
        double lat, lon, hh, R[3][3], dop[5];
        enu_of(kf->x, &lat, &lon, &hh, R);
        if (pvt_geometry_dops((const double(*)[4])G, n_g, lat, lon, dop) == 0) {
            out->pdop = dop[1];
            out->hdop = dop[2];
            out->vdop = dop[3];
        }
    }
}

/* ---- one epoch ---------------------------------------------------------------------------------------------- */

static void restart(nav_kf_t *kf, nav_kf_out_t *out, uint8_t why)
{
    nav_kf_stop(kf);
    kf->restarts++;
    out->restarted = why;
}

static void started(nav_kf_t *kf, const nav_kf_config_t *c, const pvt_config_t *pc, const pvt_solution_t *snap,
                    nav_kf_out_t *out)
{
    nav_kf_start(kf, c, pc, snap);
    out->started = 1;
    out->n_pr = snap->n_used;
}

int nav_kf_step(nav_kf_t *kf, const nav_kf_config_t *c, const pvt_config_t *pc, double dt, const pvt_obs_t *obs,
                int n_obs, const glo_eph_t *const eph_by_slot[GLO_MAX_SLOT + 1],
                glo_prop_t *const prop_by_slot[GLO_MAX_SLOT + 1], double receiver_time_s, int32_t day,
                const pvt_solution_t *snapshot, int has_height, double height_hold, nav_kf_out_t *out)
{
    double R[3][3], M[3][3], Penu[3][3], lat, lon, hh, sh, sv;
    int i, j, k;
    {
        static const nav_kf_out_t none;
        *out = none;
    }
    if (kf->active && fabs(kf->x[IB] / C_LIGHT) > c->max_bias_s)
        restart(kf, out, NAV_KF_RESTART_CLOCK);
    if (!kf->active) {
        if (!snapshot)
            return out->quality;
        started(kf, c, pc, snapshot, out);
    } else {
        nav_kf_predict(kf, c, dt);
        if (n_obs > 0)
            update(kf, c, pc, obs, n_obs, eph_by_slot, prop_by_slot, receiver_time_s, day, has_height, height_hold,
                   out);
        for (i = kf->n - 9; i >= 0; i--)
            if (kf->unseen[i] > c->bias_keep_s)
                bias_drop(kf, i);
        if (kf->reject_run >= c->restart_reject_epochs) {
            restart(kf, out, NAV_KF_RESTART_REFUSED);
        } else if (snapshot && snapshot->n_used >= c->check_min_used && !snapshot->height_aided) {
            double sf, st, s0, d2 = 0.0, tr = 0.0, lim;
            snap_sigma(snapshot, pc->sigma_m, &sf, &st, &s0);
            for (i = 0; i < 3; i++) {
                double dd = kf->x[i] - snapshot->ecef_m[i];
                d2 += dd * dd;
                tr += kf->P[i][i];
            }
            lim = c->check_sigmas * c->check_sigmas * (tr + sf * sf);
            kf->check_run = (uint16_t)(d2 > lim ? kf->check_run + 1 : 0);
            if (kf->check_run >= c->check_epochs)
                restart(kf, out, NAV_KF_RESTART_CHECK);
        }
        if (!kf->active) {
            if (!snapshot)
                return out->quality;
            started(kf, c, pc, snapshot, out);
        } else if (out->n_pr) {
            kf->since_update = 0.0;
        } else {
            kf->since_update += dt;
        }
    }
    /* the epoch's output */
    enu_of(kf->x, &lat, &lon, &hh, R);
    for (i = 0; i < 3; i++)
        for (j = 0; j < 3; j++) {
            double s = 0.0;
            for (k = 0; k < 3; k++)
                s += R[i][k] * kf->P[k][j];
            M[i][j] = s;
        }
    for (i = 0; i < 3; i++)
        for (j = 0; j < 3; j++) {
            double s = 0.0;
            for (k = 0; k < 3; k++)
                s += M[i][k] * R[j][k];
            Penu[i][j] = s;
        }
    sh = Penu[0][0] + Penu[1][1];
    sv = Penu[2][2];
    out->sigma_h_m = sqrt(sh > 0.0 ? sh : 0.0);
    out->sigma_v_m = sqrt(sv > 0.0 ? sv : 0.0);
    for (i = 0; i < 3; i++) {
        out->ecef_m[i] = kf->x[i];
        out->velocity_mps[i] = kf->x[3 + i];
    }
    out->lat_deg = lat * (180.0 / 3.14159265358979323846);
    out->lon_deg = lon * (180.0 / 3.14159265358979323846);
    out->height_m = hh;
    out->clock_bias_s = kf->x[IB] / C_LIGHT;
    out->clock_drift = kf->x[ID] / C_LIGHT;
    out->valid = 1;
    if (out->started && snapshot) {
        out->hdop = snapshot->hdop;
        out->pdop = snapshot->pdop;
        out->vdop = snapshot->vdop;
        out->n_used = 0;
        for (i = 0; i < snapshot->n_sats && out->n_used < PVT_MAX_SATS; i++)
            if (snapshot->sats[i].used)
                out->used_slots[out->n_used++] = snapshot->sats[i].slot;
    }
    if (out->sigma_h_m < c->fix_sigma_m && (out->started || kf->reject_run == 0)) {
        if (out->n_pr)
            out->quality = NAV_KF_FIX;
        else if (kf->since_update <= c->coast_s)
            out->quality = NAV_KF_COAST;
    }
    return out->quality;
}
