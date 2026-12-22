/* nmea.c -- see nmea.h.  Integer-only, no libc. */
#include "nmea.h"

static const char TALKER[] = "GL";

/* ------------------------------------------------------------------------------------------ */
/* Primitives                                                                                    */
/* ------------------------------------------------------------------------------------------ */
int nmea_put_uint(char *buf, uint32_t v, int min_digits)
{
    char tmp[12];
    int n = 0, i;
    do {
        tmp[n++] = (char)('0' + v % 10u);
        v /= 10u;
    } while (v);
    while (n < min_digits && n < 11)
        tmp[n++] = '0';
    for (i = 0; i < n; i++)
        buf[i] = tmp[n - 1 - i];
    return n;
}

int nmea_put_fixed(char *buf, int64_t scaled, int decimals, int min_int_digits)
{
    int n = 0, i;
    int64_t div = 1;
    uint64_t mag;
    for (i = 0; i < decimals; i++)
        div *= 10;
    if (scaled < 0) {
        buf[n++] = '-';
        mag = (uint64_t)(-scaled);
    } else {
        mag = (uint64_t)scaled;
    }
    n += nmea_put_uint(buf + n, (uint32_t)(mag / (uint64_t)div), min_int_digits);
    if (decimals > 0) {
        buf[n++] = '.';
        n += nmea_put_uint(buf + n, (uint32_t)(mag % (uint64_t)div), decimals);
    }
    return n;
}

uint8_t nmea_checksum(const char *body, int len)
{
    uint8_t cs = 0;
    int i;
    for (i = 0; i < len; i++)
        cs ^= (uint8_t)body[i];
    return cs;
}

/* Sentence builder: body accumulates between '$' and '*'. */
typedef struct {
    char *buf;
    int cap, n, overflow;
} sb_t;

static void sb_init(sb_t *s, char *buf, int cap, const char *type)
{
    s->buf = buf;
    s->cap = cap;
    s->n = 0;
    s->overflow = 0;
    if (cap < 8) {
        s->overflow = 1;
        return;
    }
    buf[s->n++] = '$';
    buf[s->n++] = TALKER[0];
    buf[s->n++] = TALKER[1];
    while (*type)
        buf[s->n++] = *type++;
}

static void sb_room(sb_t *s, int need)
{
    if (s->n + need + 6 > s->cap) /* + "*CS\r\n\0" */
        s->overflow = 1;
}

static void sb_comma(sb_t *s)
{
    sb_room(s, 1);
    if (!s->overflow)
        s->buf[s->n++] = ',';
}

static void sb_char(sb_t *s, char c)
{
    sb_room(s, 1);
    if (!s->overflow)
        s->buf[s->n++] = c;
}

static void sb_str(sb_t *s, const char *t)
{
    while (*t)
        sb_char(s, *t++);
}

static void sb_uint(sb_t *s, uint32_t v, int min_digits)
{
    sb_room(s, 11);
    if (!s->overflow)
        s->n += nmea_put_uint(s->buf + s->n, v, min_digits);
}

static void sb_fixed(sb_t *s, int64_t scaled, int decimals, int min_int_digits)
{
    sb_room(s, 24);
    if (!s->overflow)
        s->n += nmea_put_fixed(s->buf + s->n, scaled, decimals, min_int_digits);
}

static int sb_finish(sb_t *s)
{
    uint8_t cs;
    static const char HEX[] = "0123456789ABCDEF";
    if (s->overflow || s->n + 6 > s->cap)
        return 0;
    cs = nmea_checksum(s->buf + 1, s->n - 1);
    s->buf[s->n++] = '*';
    s->buf[s->n++] = HEX[cs >> 4];
    s->buf[s->n++] = HEX[cs & 15];
    s->buf[s->n++] = '\r';
    s->buf[s->n++] = '\n';
    s->buf[s->n] = 0;
    return s->n;
}

/* ------------------------------------------------------------------------------------------ */
/* Field helpers                                                                                 */
/* ------------------------------------------------------------------------------------------ */
static void put_time(sb_t *s, const nmea_fix_t *f) /* hhmmss.ss or empty */
{
    uint32_t cs, h, m, sec;
    if (!f->has_time)
        return;
    cs = f->utc_cs % 8640000u;
    h = cs / 360000u;
    m = (cs / 6000u) % 60u;
    sec = cs % 6000u; /* centiseconds within the minute */
    sb_uint(s, h, 2);
    sb_uint(s, m, 2);
    sb_fixed(s, (int64_t)sec, 2, 2);
}

static void put_latlon(sb_t *s, int32_t v_e7, int is_lon)
{
    uint32_t mag = (uint32_t)(v_e7 < 0 ? -v_e7 : v_e7);
    uint32_t deg = mag / 10000000u;
    uint32_t frac = mag % 10000000u;           /* 1e-7 deg */
    uint32_t min_e6 = frac * 6u;               /* minutes in 1e-6 (1e-7 deg * 60 = 6e-6 min) */
    sb_uint(s, deg, is_lon ? 3 : 2);
    sb_fixed(s, (int64_t)min_e6, 6, 2);
    sb_comma(s);
    sb_char(s, is_lon ? (v_e7 < 0 ? 'W' : 'E') : (v_e7 < 0 ? 'S' : 'N'));
}

static void put_position(sb_t *s, const nmea_fix_t *f) /* lat,N,lon,E or ,,, */
{
    if (f->valid) {
        put_latlon(s, f->lat_e7, 0);
        sb_comma(s);
        put_latlon(s, f->lon_e7, 1);
    } else {
        sb_str(s, ",,,");
    }
}

static uint32_t knots_x100(uint32_t mmps) /* 1 knot = 1852/3600 m/s -> kn*100 = mmps*90/463 */
{
    return (uint32_t)(((uint64_t)mmps * 90u + 231u) / 463u);
}

static uint32_t kmh_x10(uint32_t mmps)
{
    return (uint32_t)(((uint64_t)mmps * 36u + 500u) / 1000u);
}

static uint32_t course_x10(uint32_t mdeg)
{
    return ((mdeg + 50u) / 100u) % 3600u;
}

/* a time-only epoch at a held position (nmea.h): position fields valid, no DOPs, no velocity */
static int manual(const nmea_fix_t *f)
{
    return f->valid && f->quality == NMEA_QUALITY_MANUAL;
}

/* RMC / VTG mode indicator: M manual (time only), E estimated (the filter coasting), A autonomous, N none */
static char mode_char(const nmea_fix_t *f)
{
    if (!f->valid)
        return 'N';
    return manual(f) ? 'M' : f->quality == NMEA_QUALITY_ESTIMATED ? 'E' : 'A';
}

static int course_known(const nmea_fix_t *f) /* NMEA_COURSE_MIN_MMPS, nmea.h */
{
    return f->valid && f->has_velocity && f->speed_mmps >= NMEA_COURSE_MIN_MMPS && f->quality != NMEA_QUALITY_MANUAL;
}

/* ------------------------------------------------------------------------------------------ */
/* Sentences                                                                                     */
/* ------------------------------------------------------------------------------------------ */
int nmea_gga(const nmea_fix_t *f, char *buf, int cap)
{
    sb_t s;
    sb_init(&s, buf, cap, "GGA");
    sb_comma(&s);
    put_time(&s, f);
    sb_comma(&s);
    put_position(&s, f);
    sb_comma(&s);
    sb_uint(&s, f->valid ? f->quality : 0u, 1);
    sb_comma(&s);
    sb_uint(&s, f->n_used, 2);
    sb_comma(&s);
    if (f->valid && !manual(f))
        sb_fixed(&s, (int64_t)(f->hdop_x100 + 5) / 10, 1, 1);
    sb_comma(&s);
    if (f->valid)
        sb_fixed(&s, ((int64_t)f->alt_msl_cm + (f->alt_msl_cm < 0 ? -5 : 5)) / 10, 1, 1);
    sb_str(&s, ",M,");
    if (f->valid)
        sb_fixed(&s, ((int64_t)f->geoid_sep_cm + (f->geoid_sep_cm < 0 ? -5 : 5)) / 10, 1, 1);
    sb_str(&s, ",M,,");
    return sb_finish(&s);
}

int nmea_rmc(const nmea_fix_t *f, char *buf, int cap)
{
    sb_t s;
    sb_init(&s, buf, cap, "RMC");
    sb_comma(&s);
    put_time(&s, f);
    sb_comma(&s);
    sb_char(&s, f->valid ? 'A' : 'V');
    sb_comma(&s);
    put_position(&s, f);
    sb_comma(&s);
    if (f->valid && f->has_velocity && !manual(f))
        sb_fixed(&s, knots_x100(f->speed_mmps), 2, 1);
    sb_comma(&s);
    if (course_known(f))
        sb_fixed(&s, course_x10(f->course_mdeg), 1, 1);
    sb_comma(&s);
    if (f->has_date) {
        sb_uint(&s, f->day, 2);
        sb_uint(&s, f->month, 2);
        sb_uint(&s, f->year % 100u, 2);
    }
    sb_str(&s, ",,,");
    sb_char(&s, mode_char(f));
    return sb_finish(&s);
}

int nmea_gsa(const nmea_fix_t *f, char *buf, int cap)
{
    sb_t s;
    int i;
    sb_init(&s, buf, cap, "GSA");
    sb_str(&s, ",A,");
    sb_uint(&s, manual(f) ? 1u : (f->valid ? (f->fix_type ? f->fix_type : 3u) : 1u), 1);
    for (i = 0; i < NMEA_MAX_USED; i++) {
        sb_comma(&s);
        if (f->valid && i < f->n_used)
            sb_uint(&s, 64u + f->used_slots[i], 2);
    }
    sb_comma(&s);
    if (f->valid && !manual(f))
        sb_fixed(&s, (int64_t)(f->pdop_x100 + 5) / 10, 1, 1);
    sb_comma(&s);
    if (f->valid && !manual(f))
        sb_fixed(&s, (int64_t)(f->hdop_x100 + 5) / 10, 1, 1);
    sb_comma(&s);
    if (f->valid && !manual(f))
        sb_fixed(&s, (int64_t)(f->vdop_x100 + 5) / 10, 1, 1);
    return sb_finish(&s);
}

int nmea_gsv_count(const nmea_fix_t *f)
{
    int n = (f->n_view + 3) / 4;
    return n < 1 ? 1 : n;
}

int nmea_gsv(const nmea_fix_t *f, int index, char *buf, int cap)
{
    sb_t s;
    int total = nmea_gsv_count(f), i;
    if (index < 0 || index >= total)
        return 0;
    sb_init(&s, buf, cap, "GSV");
    sb_comma(&s);
    sb_uint(&s, (uint32_t)total, 1);
    sb_comma(&s);
    sb_uint(&s, (uint32_t)index + 1u, 1);
    sb_comma(&s);
    sb_uint(&s, f->n_view, 2);
    for (i = 4 * index; i < 4 * index + 4 && i < f->n_view; i++) {
        const nmea_sat_t *v = &f->view[i];
        sb_comma(&s);
        sb_uint(&s, 64u + v->slot, 2);
        sb_comma(&s);
        if (v->el_deg >= 0)
            sb_uint(&s, (uint32_t)v->el_deg, 2);
        sb_comma(&s);
        /* unknown geometry (el < 0: no ephemeris / no solution): azimuth empty too, as NMEA 0183
         * wants for unknown values -- '000' would put the satellite at north on a sky plot */
        if (v->el_deg >= 0)
            sb_uint(&s, v->az_deg % 360u, 3);
        sb_comma(&s);
        if (v->cn0_dbhz >= 0)
            sb_uint(&s, (uint32_t)v->cn0_dbhz, 2);
    }
    return sb_finish(&s);
}

int nmea_vtg(const nmea_fix_t *f, char *buf, int cap)
{
    sb_t s;
    int vel = f->valid && f->has_velocity && !manual(f);
    sb_init(&s, buf, cap, "VTG");
    sb_comma(&s);
    if (course_known(f))
        sb_fixed(&s, course_x10(f->course_mdeg), 1, 1);
    sb_str(&s, ",T,,M,");
    if (vel)
        sb_fixed(&s, knots_x100(f->speed_mmps), 2, 1);
    sb_str(&s, ",N,");
    if (vel)
        sb_fixed(&s, kmh_x10(f->speed_mmps), 1, 1);
    sb_str(&s, ",K,");
    sb_char(&s, f->valid && !manual(f) ? mode_char(f) : 'N');
    return sb_finish(&s);
}

int nmea_zda(const nmea_fix_t *f, char *buf, int cap)
{
    sb_t s;
    sb_init(&s, buf, cap, "ZDA");
    sb_comma(&s);
    put_time(&s, f);
    sb_comma(&s);
    if (f->has_date)
        sb_uint(&s, f->day, 2);
    sb_comma(&s);
    if (f->has_date)
        sb_uint(&s, f->month, 2);
    sb_comma(&s);
    if (f->has_date)
        sb_uint(&s, f->year, 4);
    sb_str(&s, ",00,00");
    return sb_finish(&s);
}

int nmea_epoch(const nmea_fix_t *f, char *buf, int cap)
{
    int n = 0, k, i, total;
    k = nmea_zda(f, buf + n, cap - n); if (!k) return 0; n += k;
    k = nmea_gga(f, buf + n, cap - n); if (!k) return 0; n += k;
    k = nmea_rmc(f, buf + n, cap - n); if (!k) return 0; n += k;
    k = nmea_gsa(f, buf + n, cap - n); if (!k) return 0; n += k;
    total = nmea_gsv_count(f);
    for (i = 0; i < total; i++) {
        k = nmea_gsv(f, i, buf + n, cap - n);
        if (!k)
            return 0;
        n += k;
    }
    k = nmea_vtg(f, buf + n, cap - n); if (!k) return 0; n += k;
    return n;
}
