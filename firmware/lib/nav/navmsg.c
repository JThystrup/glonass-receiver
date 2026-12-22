/* navmsg.c -- GLONASS L1OF navigation message (integer-only).  See navmsg.h; the reference is
 * glonass/navmsg.py and the checks in tests/test_fw_nav.py compare the two bit for bit.
 */
#include "navmsg.h"

/* ------------------------------------------------------------------------------------------ */
/* Bit helpers                                                                                  */
/* ------------------------------------------------------------------------------------------ */
static int bit_get(const nav_word_t *w, int n) /* ICD bit n, 1..85 */
{
    return (int)((w->w[(n - 1) >> 5] >> ((n - 1) & 31)) & 1u);
}

static void bit_put(nav_word_t *w, int n, int v)
{
    uint32_t m = 1u << ((n - 1) & 31);
    if (v)
        w->w[(n - 1) >> 5] |= m;
    else
        w->w[(n - 1) >> 5] &= ~m;
}

uint32_t nav_get_bits(const nav_word_t *w, int msb, int lsb)
{
    uint32_t v = 0;
    int n;
    for (n = msb; n >= lsb; n--)
        v = (v << 1) | (uint32_t)bit_get(w, n);
    return v;
}

void nav_set_bits(nav_word_t *w, int msb, int lsb, uint32_t value)
{
    int n;
    for (n = lsb; n <= msb; n++) {
        bit_put(w, n, (int)(value & 1u));
        value >>= 1;
    }
}

int32_t nav_sm_decode(uint32_t raw, int nbits)
{
    uint32_t mag = raw & ((1u << (nbits - 1)) - 1u);
    return ((raw >> (nbits - 1)) & 1u) ? -(int32_t)mag : (int32_t)mag;
}

uint32_t nav_sm_encode(int32_t value, int nbits)
{
    if (value < 0)
        return (1u << (nbits - 1)) | (uint32_t)(-value);
    return (uint32_t)value;
}

int nav_word_equal(const nav_word_t *a, const nav_word_t *b)
{
    return a->w[0] == b->w[0] && a->w[1] == b->w[1] && a->w[2] == b->w[2];
}

static uint32_t parity32(uint32_t x)
{
    x ^= x >> 16;
    x ^= x >> 8;
    x ^= x >> 4;
    x ^= x >> 2;
    x ^= x >> 1;
    return x & 1u;
}

static uint32_t parity_masked(const nav_word_t *w, const uint32_t m[3])
{
    return parity32((w->w[0] & m[0]) ^ (w->w[1] & m[1]) ^ (w->w[2] & m[2]));
}

/* ------------------------------------------------------------------------------------------ */
/* Hamming code, ICD 5.1 section 4.7 / Table 4.13 (PDF p.42-43)                                */
/* ------------------------------------------------------------------------------------------ */
/* CHECK_MASK[k] = string bits summed into checksum C_(k+1): data bit i (9..85) sits at position
 * h(i) of a standard Hamming codeword (the non-power-of-two positions 3,5,6,7,9,... in order) and
 * belongs to C_k when bit (k-1) of h(i) is set.  Generated from glonass.navmsg._CHECK_MASKS and
 * verified against Table 4.13 by tests/test_fw_nav.py. */
static const uint32_t CHECK_MASK[7][3] = {
    {0xAAAD5B00u, 0x55555556u, 0x000AAAABu},
    {0x33366D00u, 0x9999999Bu, 0x000CCCCDu},
    {0xC3C78E00u, 0xE1E1E1E3u, 0x0010F0F1u},
    {0xFC07F000u, 0xFE01FE03u, 0x0000FF01u},
    {0xFFF80000u, 0xFFFE0003u, 0x001F0001u},
    {0x00000000u, 0xFFFFFFFCu, 0x00000001u},
    {0x00000000u, 0x00000000u, 0x001FFFFEu},
};
static const uint32_t DATA_MASK[3] = {0xFFFFFF00u, 0xFFFFFFFFu, 0x001FFFFFu}; /* bits 9..85 */

uint8_t nav_hamming_check_bits(const nav_word_t *w)
{
    uint32_t beta = 0;
    int k;
    for (k = 0; k < 7; k++)
        beta |= parity_masked(w, CHECK_MASK[k]) << k;
    beta |= (parity32(beta & 0x7Fu) ^ parity_masked(w, DATA_MASK)) << 7;
    return (uint8_t)beta;
}

void nav_add_hamming(nav_word_t *w)
{
    w->w[0] &= ~0xFFu;
    w->w[0] |= nav_hamming_check_bits(w);
}

int nav_hamming_decode(nav_word_t *w, int *corrected_bit)
{
    uint32_t cs[7], syn = 0, c_sigma;
    int k, n1 = 0, k_msb = 0;
    if (corrected_bit)
        *corrected_bit = 0;
    for (k = 0; k < 7; k++) {
        cs[k] = ((w->w[0] >> k) & 1u) ^ parity_masked(w, CHECK_MASK[k]);
        if (cs[k]) {
            n1++;
            syn |= 1u << k;
            k_msb = k + 1;
        }
    }
    c_sigma = parity32(w->w[0] & 0xFFu) ^ parity_masked(w, DATA_MASK);
    if (n1 == 0 && c_sigma == 0)
        return NAV_HAM_OK;
    if (n1 == 1 && c_sigma == 1)
        return NAV_HAM_CHECK_BIT;
    if (n1 >= 2 && c_sigma == 1) {
        int icor = (int)syn + 8 - k_msb;
        if (icor <= GLO_STRING_BITS) {
            bit_put(w, icor, !bit_get(w, icor));
            if (corrected_bit)
                *corrected_bit = icor;
            return NAV_HAM_CORRECTED;
        }
    }
    return NAV_HAM_ERASED;
}

/* ------------------------------------------------------------------------------------------ */
/* Relative code and bi-binary symbols (ICD 5.1 3.3.2.2 PDF p.18-19, Fig. 3.6 PDF p.21)          */
/* ------------------------------------------------------------------------------------------ */
const uint8_t NAV_TIME_MARK_BITS[GLO_TIME_MARK_LEN] = {1, 1, 1, 1, 1, 0, 0, 0, 1, 1, 0, 1, 1, 1, 0,
                                                       1, 0, 1, 0, 0, 0, 0, 1, 0, 0, 1, 0, 1, 1, 0};

void nav_relative_encode(const nav_word_t *w, uint8_t tx_bits[GLO_STRING_BITS])
{
    int i;
    uint8_t prev = (uint8_t)bit_get(w, GLO_STRING_BITS);
    tx_bits[0] = prev;
    for (i = 1; i < GLO_STRING_BITS; i++) {
        prev = (uint8_t)(bit_get(w, GLO_STRING_BITS - i) ^ prev);
        tx_bits[i] = prev;
    }
}

void nav_relative_decode(const uint8_t tx_bits[GLO_STRING_BITS], nav_word_t *w, int *polarity)
{
    int i;
    w->w[0] = w->w[1] = w->w[2] = 0;
    for (i = 1; i < GLO_STRING_BITS; i++)
        bit_put(w, GLO_STRING_BITS - i, (tx_bits[i] ^ tx_bits[i - 1]) & 1);
    if (polarity)
        *polarity = tx_bits[0] & 1;
}

void nav_symbols_to_tx_bits(const int8_t syms[GLO_DATA_SYMBOLS], uint8_t tx_bits[GLO_STRING_BITS],
                            int16_t soft[GLO_STRING_BITS])
{
    int k;
    for (k = 0; k < GLO_STRING_BITS; k++) {
        int16_t s = (int16_t)((int16_t)syms[2 * k] - (int16_t)syms[2 * k + 1]);
        tx_bits[k] = (uint8_t)(s < 0);
        if (soft)
            soft[k] = s;
    }
}

void nav_bits_to_symbols(const uint8_t tx_bits[GLO_STRING_BITS], int8_t syms[GLO_STRING_SYMBOLS])
{
    int k;
    for (k = 0; k < GLO_STRING_BITS; k++) {
        syms[2 * k] = (int8_t)(1 - 2 * (tx_bits[k] & 1));
        syms[2 * k + 1] = (int8_t)(-syms[2 * k]);
    }
    for (k = 0; k < GLO_TIME_MARK_LEN; k++)
        syms[GLO_DATA_SYMBOLS + k] = (int8_t)(1 - 2 * NAV_TIME_MARK_BITS[k]);
}

/* ------------------------------------------------------------------------------------------ */
/* Field tables (Table 4.6 PDF p.35, Table 4.11 PDF p.40-41; reserved bits are not listed)       */
/* ------------------------------------------------------------------------------------------ */
static const nav_field_t F_S1[] = {{78, 77, 0}, {76, 72, 0}, {71, 66, 0}, {65, 65, 0},
                                   {64, 41, 1}, {40, 36, 1}, {35, 9, 1}};
static const nav_field_t F_S2[] = {{80, 78, 0}, {77, 77, 0}, {76, 70, 0}, {64, 41, 1}, {40, 36, 1}, {35, 9, 1}};
static const nav_field_t F_S3[] = {{80, 80, 0}, {79, 69, 1}, {67, 66, 0}, {65, 65, 0},
                                   {64, 41, 1}, {40, 36, 1}, {35, 9, 1}};
static const nav_field_t F_S4[] = {{80, 59, 1}, {58, 54, 1}, {53, 49, 0}, {34, 34, 0},
                                   {33, 30, 0}, {26, 16, 0}, {15, 11, 0}, {10, 9, 0}};
static const nav_field_t F_S5[] = {{80, 70, 0}, {69, 38, 1}, {36, 32, 0}, {31, 10, 1}, {9, 9, 0}};
static const nav_field_t F_ALMA[] = {{80, 80, 0}, {79, 78, 0}, {77, 73, 0}, {72, 63, 1},
                                     {62, 42, 1}, {41, 24, 1}, {23, 9, 0}};
static const nav_field_t F_ALMB[] = {{80, 65, 1}, {64, 44, 0}, {43, 22, 1}, {21, 15, 1}, {14, 10, 0}, {9, 9, 0}};
static const nav_field_t F_F5S14[] = {{80, 70, 1}, {69, 60, 1}, {59, 58, 0}};
static const nav_field_t F_F5S15[] = {{9, 9, 0}};

const nav_field_t *nav_fields(int kind, int *count)
{
    switch (kind) {
    case NAV_KIND_S1: *count = NAV_S1_N; return F_S1;
    case NAV_KIND_S2: *count = NAV_S2_N; return F_S2;
    case NAV_KIND_S3: *count = NAV_S3_N; return F_S3;
    case NAV_KIND_S4: *count = NAV_S4_N; return F_S4;
    case NAV_KIND_S5: *count = NAV_S5_N; return F_S5;
    case NAV_KIND_ALM_A: *count = NAV_ALMA_N; return F_ALMA;
    case NAV_KIND_ALM_B: *count = NAV_ALMB_N; return F_ALMB;
    case NAV_KIND_F5S14: *count = NAV_F5S14_N; return F_F5S14;
    case NAV_KIND_F5S15: *count = NAV_F5S15_N; return F_F5S15;
    default: *count = 0; return 0;
    }
}

int nav_string_kind(int m, int frame)
{
    if (m >= 1 && m <= 5)
        return m;
    if (frame == 5 && m == 14)
        return NAV_KIND_F5S14;
    if (frame == 5 && m == 15)
        return NAV_KIND_F5S15;
    if (m >= 6 && m <= 15)
        return (m % 2 == 0) ? NAV_KIND_ALM_A : NAV_KIND_ALM_B;
    return NAV_KIND_NONE;
}

int nav_h_to_channel(int h)
{
    return h >= 25 ? h - 32 : h;
}

int nav_channel_to_h(int k)
{
    return k < 0 ? k + 32 : k;
}

void nav_unpack_string(const nav_word_t *w, int frame, nav_string_t *out)
{
    int i, n = 0;
    const nav_field_t *f;
    out->word = *w;
    out->m = (uint8_t)nav_get_bits(w, 84, 81);
    out->kind = (uint8_t)((out->m >= 1 && out->m <= 15) ? nav_string_kind(out->m, frame) : NAV_KIND_NONE);
    out->frame = (uint8_t)frame;
    out->tk_s = 0;
    f = nav_fields(out->kind, &n);
    out->nfields = (uint8_t)n;
    for (i = 0; i < NAV_MAX_FIELDS; i++)
        out->f[i] = 0;
    for (i = 0; i < n; i++) {
        uint32_t r = nav_get_bits(w, f[i].msb, f[i].lsb);
        out->f[i] = f[i].is_signed ? nav_sm_decode(r, f[i].msb - f[i].lsb + 1) : (int32_t)r;
    }
    if (out->kind == NAV_KIND_S1)
        out->tk_s = (uint32_t)out->f[NAV_S1_TK_H] * 3600u + (uint32_t)out->f[NAV_S1_TK_M] * 60u +
                    (uint32_t)out->f[NAV_S1_TK_30S] * 30u;
}

void nav_decode_word(const nav_word_t *w, int frame, nav_string_t *out)
{
    nav_word_t c = *w;
    int cb = 0;
    int st = nav_hamming_decode(&c, &cb);
    nav_unpack_string(&c, frame, out);
    out->hamming = (uint8_t)st;
    out->corrected_bit = (uint8_t)cb;
    out->valid = (uint8_t)(st != NAV_HAM_ERASED);
    out->polarity = 255;
}

void nav_decode_tx_bits(const uint8_t tx_bits[GLO_STRING_BITS], int frame, nav_string_t *out)
{
    nav_word_t w;
    int pol = 0;
    nav_relative_decode(tx_bits, &w, &pol);
    nav_decode_word(&w, frame, out);
    out->polarity = (uint8_t)pol;
}

int nav_pack_string(int m, int frame, const int32_t *values, int nvalues, nav_word_t *out)
{
    int i, n = 0, kind = nav_string_kind(m, frame);
    const nav_field_t *f = nav_fields(kind, &n);
    out->w[0] = out->w[1] = out->w[2] = 0;
    if (kind == NAV_KIND_NONE)
        return -1;
    nav_set_bits(out, 84, 81, (uint32_t)m);
    for (i = 0; i < n && i < nvalues; i++) {
        int nb = f[i].msb - f[i].lsb + 1;
        uint32_t enc;
        if (f[i].is_signed) {
            int32_t lim = (int32_t)((1u << (nb - 1)) - 1u);
            if (values[i] > lim || values[i] < -lim)
                return -1;
            enc = nav_sm_encode(values[i], nb);
        } else {
            if (values[i] < 0 || (nb < 32 && (uint32_t)values[i] >= (1u << nb)))
                return -1;
            enc = (uint32_t)values[i];
        }
        nav_set_bits(out, f[i].msb, f[i].lsb, enc);
    }
    nav_add_hamming(out);
    return 0;
}

/* ------------------------------------------------------------------------------------------ */
/* Frame / time bookkeeping (ICD 5.1 4.3 PDF p.25-30)                                          */
/* ------------------------------------------------------------------------------------------ */
uint32_t nav_frame_in_superframe(uint32_t tk_s)
{
    return (tk_s / 30u) % GLO_FRAMES_PER_SUPERFRAME + 1u;
}

uint32_t nav_string_start_time(uint32_t tk_s, int m)
{
    return (tk_s + 2u * (uint32_t)(m - 1)) % 86400u;
}

uint32_t nav_string_end_time(uint32_t tk_s, int m)
{
    return (tk_s + 2u * (uint32_t)m) % 86400u;
}

int nav_almanac_slot_for(int frame, int m)
{
    if (m < 6 || m > 15 || (frame == 5 && m >= 14))
        return 0;
    return (frame - 1) * 5 + (m - 6) / 2 + 1;
}

/* ------------------------------------------------------------------------------------------ */
/* Symbol stream -> strings (port of navmsg.StringAssembler, one symbol per push)                */
/* ------------------------------------------------------------------------------------------ */
void nav_time_mark_corr(const int8_t *syms, int32_t *num, int32_t *den)
{
    int32_t n = 0, d = 0;
    int k;
    for (k = 0; k < GLO_TIME_MARK_LEN; k++) {
        int32_t s = syms[k];
        n += NAV_TIME_MARK_BITS[k] ? -s : s; /* time mark 0 -> +1, 1 -> -1 */
        d += s < 0 ? -s : s;
    }
    *num = n;
    *den = d;
}

void nav_asm_init(nav_asm_t *a)
{
    a->size = 0;
    a->base = 0;
    a->lock = 0;
    a->locked = 0;
    a->confirmed = 0;
    a->misses = 0;
    a->thr_num = 4;
    a->thr_den = 5;
    a->max_misses = 3;
    a->n_pushed = 0;
    a->n_strings = 0;
    a->n_false_locks = 0;
}

static int asm_good(const nav_asm_t *a, int32_t num, int32_t den)
{
    int32_t an = num < 0 ? -num : num;
    return den > 0 && an * (int32_t)a->thr_den >= (int32_t)a->thr_num * den;
}

static void asm_drop(nav_asm_t *a, int n) /* remove the first n buffered symbols */
{
    int i, rest;
    if (n <= 0)
        return;
    if (n > a->size)
        n = a->size;
    rest = a->size - n;
    for (i = 0; i < rest; i++)
        a->buf[i] = a->buf[i + n];
    a->size = (uint16_t)rest;
    a->base += (uint32_t)n;
}

static int asm_acquire(nav_asm_t *a)
{
    int j, best = -1;
    int32_t bnum = 0, bden = 1, num, den;
    for (j = 0; j + GLO_TIME_MARK_LEN <= a->size; j++) {
        nav_time_mark_corr(&a->buf[j], &num, &den);
        if (asm_good(a, num, den)) {
            int k;
            best = j;
            bnum = num < 0 ? -num : num;
            bden = den;
            /* best peak within the next two positions (soft symbols) */
            for (k = j + 1; k <= j + 2 && k + GLO_TIME_MARK_LEN <= a->size; k++) {
                int32_t an;
                nav_time_mark_corr(&a->buf[k], &num, &den);
                an = num < 0 ? -num : num;
                if (den > 0 && (int64_t)an * bden > (int64_t)bnum * den) {
                    best = k;
                    bnum = an;
                    bden = den;
                }
            }
            break;
        }
    }
    if (best < 0) {
        if (a->size > GLO_TIME_MARK_LEN - 1)
            asm_drop(a, a->size - (GLO_TIME_MARK_LEN - 1));
        return 0;
    }
    asm_drop(a, best); /* the prefix before the hit is never used */
    a->lock = a->base + GLO_TIME_MARK_LEN;
    a->locked = 1;
    a->confirmed = 0;
    a->misses = 0;
    return 1;
}

int nav_asm_locked(const nav_asm_t *a)
{
    return a->locked && a->confirmed;
}

int nav_asm_push(nav_asm_t *a, int8_t sym, nav_string_t *out, uint32_t *symbol_index, int32_t *tm_corr)
{
    if (a->size >= NAV_ASM_BUF) /* cannot happen with the trimming below; stay safe */
        asm_drop(a, a->size - (NAV_ASM_BUF - 1));
    a->buf[a->size++] = sym;
    a->n_pushed++;
    for (;;) {
        int start, end, good_prev, good_next, emitted = 0;
        int32_t qp_num, qp_den, qn_num, qn_den;
        if (!a->locked && !asm_acquire(a))
            return 0;
        start = (int)(a->lock - a->base);
        end = start + GLO_DATA_SYMBOLS + GLO_TIME_MARK_LEN;
        if (end > a->size || start < GLO_TIME_MARK_LEN)
            return 0;
        nav_time_mark_corr(&a->buf[start - GLO_TIME_MARK_LEN], &qp_num, &qp_den);
        nav_time_mark_corr(&a->buf[end - GLO_TIME_MARK_LEN], &qn_num, &qn_den);
        good_prev = asm_good(a, qp_num, qp_den);
        good_next = asm_good(a, qn_num, qn_den);
        if (!a->confirmed) {
            if (!(good_prev && good_next)) {
                /* false acquisition: forget it and search again after that hit */
                asm_drop(a, start - GLO_TIME_MARK_LEN + 1);
                a->locked = 0;
                a->n_false_locks++;
                continue;
            }
            a->confirmed = 1;
        }
        a->misses = (uint8_t)(good_next ? 0 : a->misses + 1);
        if (good_prev || good_next) {
            uint8_t tx[GLO_STRING_BITS];
            nav_symbols_to_tx_bits(&a->buf[start], tx, 0);
            nav_decode_tx_bits(tx, 0, out);
            if (symbol_index)
                *symbol_index = a->lock;
            if (tm_corr)
                *tm_corr = qp_num;
            a->n_strings++;
            emitted = 1;
        }
        a->lock += GLO_STRING_SYMBOLS;
        asm_drop(a, (int)(a->lock - a->base) - GLO_TIME_MARK_LEN);
        if (a->misses > a->max_misses) {
            a->locked = 0;
            a->confirmed = 0;
        }
        if (emitted)
            return 1;
    }
}

/* ------------------------------------------------------------------------------------------ */
/* Frame-level collection (port of navmsg.NavDecoder)                                           */
/* ------------------------------------------------------------------------------------------ */
void nav_decoder_init(nav_decoder_t *d, nav_almanac_t *shared_almanac)
{
    int i;
    uint8_t *p = (uint8_t *)d;
    for (i = 0; i < (int)sizeof(*d); i++)
        p[i] = 0;
    d->almanac = shared_almanac;
    if (shared_almanac) {
        p = (uint8_t *)shared_almanac;
        for (i = 0; i < (int)sizeof(*shared_almanac); i++)
            p[i] = 0;
    }
}

static int eph_raw_same(const nav_eph_raw_t *a, const nav_eph_raw_t *b)
{
    /* the key of navmsg._eph_key: slot, tb, pos, vel, acc, tau_n, gamma_n, health */
    return a->slot == b->slot && a->tb_raw == b->tb_raw && a->x == b->x && a->y == b->y && a->z == b->z &&
           a->vx == b->vx && a->vy == b->vy && a->vz == b->vz && a->ax == b->ax && a->ay == b->ay &&
           a->az == b->az && a->tau_n == b->tau_n && a->gamma_n == b->gamma_n && a->health == b->health;
}

static void build_eph_raw(const nav_decoder_t *d, nav_eph_raw_t *e)
{
    nav_string_t s1, s2, s3, s4, s5;
    nav_unpack_string(&d->cur[1], d->frame, &s1);
    nav_unpack_string(&d->cur[2], d->frame, &s2);
    nav_unpack_string(&d->cur[3], d->frame, &s3);
    nav_unpack_string(&d->cur[4], d->frame, &s4);
    e->valid = 1;
    e->slot = (uint8_t)s4.f[NAV_S4_N_SLOT];
    e->tb_raw = (uint8_t)s2.f[NAV_S2_TB];
    e->x = s1.f[NAV_S1_X];
    e->y = s2.f[NAV_S2_Y];
    e->z = s3.f[NAV_S3_Z];
    e->vx = s1.f[NAV_S1_VX];
    e->vy = s2.f[NAV_S2_VY];
    e->vz = s3.f[NAV_S3_VZ];
    e->ax = (int8_t)s1.f[NAV_S1_AX];
    e->ay = (int8_t)s2.f[NAV_S2_AY];
    e->az = (int8_t)s3.f[NAV_S3_AZ];
    e->tau_n = s4.f[NAV_S4_TAU_N];
    e->gamma_n = s3.f[NAV_S3_GAMMA_N];
    e->delta_tau_n = (int8_t)s4.f[NAV_S4_DELTA_TAU_N];
    e->health = (uint8_t)s2.f[NAV_S2_BN];
    e->ln = (uint8_t)s3.f[NAV_S3_LN];
    e->age_days = (uint8_t)s4.f[NAV_S4_EN];
    e->p = (uint8_t)s3.f[NAV_S3_P];
    e->p1 = (uint8_t)s1.f[NAV_S1_P1];
    e->p2 = (uint8_t)s2.f[NAV_S2_P2];
    e->p3 = (uint8_t)s3.f[NAV_S3_P3];
    e->p4 = (uint8_t)s4.f[NAV_S4_P4];
    e->ft = (uint8_t)s4.f[NAV_S4_FT];
    e->m_type = (uint8_t)s4.f[NAV_S4_M_TYPE];
    e->nt = (uint16_t)s4.f[NAV_S4_NT];
    e->tk_s = s1.tk_s;
    e->has_s5 = (uint8_t)((d->cur_mask >> 5) & 1u);
    e->n4 = 0;
    e->na = 0;
    e->tau_c = 0;
    e->tau_gps = 0;
    if (e->has_s5) {
        nav_unpack_string(&d->cur[5], d->frame, &s5);
        e->n4 = (uint8_t)s5.f[NAV_S5_N4];
        e->na = (uint16_t)s5.f[NAV_S5_NA];
        e->tau_c = s5.f[NAV_S5_TAU_C];
        e->tau_gps = s5.f[NAV_S5_TAU_GPS];
    }
}

int nav_decoder_push(nav_decoder_t *d, const nav_string_t *s_in)
{
    nav_string_t ns;
    int m, is_new = 0;
    if (!s_in->valid) {
        d->n_erased++;
        d->last_m = 0;
        d->have_pending_alm = 0;
        return 0;
    }
    m = s_in->m;
    if (m < 1 || m > GLO_STRINGS_PER_FRAME) {
        d->last_m = 0;
        return 0;
    }
    if (m == 1) {
        d->cur_mask = 0;
        d->tk_s = s_in->tk_s;
        d->frame = (uint8_t)nav_frame_in_superframe(d->tk_s);
    } else if (d->last_m == 0 || m != d->last_m + 1) {
        d->cur_mask = 0; /* a gap: this string can no longer be tied to a known frame */
        d->frame = 0;
    }
    d->last_m = (uint8_t)m;
    ns = *s_in;
    if (d->frame == 5 && (m == 14 || m == 15)) {
        uint8_t h = s_in->hamming, cb = s_in->corrected_bit, pol = s_in->polarity;
        nav_unpack_string(&s_in->word, 5, &ns);
        ns.hamming = h;
        ns.corrected_bit = cb;
        ns.polarity = pol;
        ns.valid = 1;
    }
    ns.frame = d->frame;
    if (m <= 5) {
        d->cur[m] = ns.word;
        d->cur_mask |= (uint8_t)(1u << m);
        if (m == 5) {
            d->na = (uint16_t)ns.f[NAV_S5_NA];
            d->tau_c = ns.f[NAV_S5_TAU_C];
            d->n4 = (uint8_t)ns.f[NAV_S5_N4];
            d->tau_gps = ns.f[NAV_S5_TAU_GPS];
            d->have_time_params = 1;
        }
        if ((m == 4 || m == 5) && (d->cur_mask & 0x1Eu) == 0x1Eu) {
            nav_eph_raw_t e;
            build_eph_raw(d, &e);
            if (!d->eph.valid || !eph_raw_same(&e, &d->eph) || (m == 5 && !d->eph.has_s5 && e.has_s5))
                is_new = 1;
            d->eph = e;
            if (is_new)
                d->n_eph++;
        }
    } else if (ns.kind == NAV_KIND_ALM_A) {
        d->pending_alm = ns;
        d->have_pending_alm = 1;
    } else if (ns.kind == NAV_KIND_ALM_B && d->have_pending_alm && d->pending_alm.m == m - 1) {
        int slot = d->pending_alm.f[NAV_ALMA_SLOT];
        if (d->almanac && slot >= 1 && slot <= GLO_MAX_SLOT) {
            nav_alm_raw_t *a = &d->almanac->slot[slot];
            a->valid = 1;
            a->slot = (uint8_t)slot;
            a->cn = (uint8_t)d->pending_alm.f[NAV_ALMA_CN];
            a->mn = (uint8_t)d->pending_alm.f[NAV_ALMA_MN];
            a->tau_a = d->pending_alm.f[NAV_ALMA_TAU_A];
            a->lambda_a = d->pending_alm.f[NAV_ALMA_LAMBDA_A];
            a->delta_i = d->pending_alm.f[NAV_ALMA_DELTA_I];
            a->eps = (uint32_t)d->pending_alm.f[NAV_ALMA_EPS];
            a->omega = ns.f[NAV_ALMB_OMEGA];
            a->t_lambda = (uint32_t)ns.f[NAV_ALMB_T_LAMBDA];
            a->delta_t = ns.f[NAV_ALMB_DELTA_T];
            a->delta_t_dot = ns.f[NAV_ALMB_DELTA_T_DOT];
            a->hn = (uint8_t)ns.f[NAV_ALMB_HN];
            a->na = d->have_time_params ? d->na : 0;
        }
        d->have_pending_alm = 0;
    } else if (ns.kind == NAV_KIND_F5S14) {
        d->b1 = ns.f[NAV_F5S14_B1];
        d->b2 = ns.f[NAV_F5S14_B2];
        d->kp = (uint8_t)ns.f[NAV_F5S14_KP];
        d->have_b = 1;
    }
    return is_new;
}
