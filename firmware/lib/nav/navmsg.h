/* navmsg.h -- GLONASS L1OF navigation message: strings, Hamming code, relative code, fields,
 * symbol-stream string assembly and frame collection.  Integer-only port of glonass/navmsg.py
 * (the reference; ICD 5.1 page numbers below are PDF pages of ICD_GLONASS_5.1_(2008)_en.pdf).
 *
 * Bit numbering: a string word holds ICD bits 85..1; bit n lives at nav_word_t.w[(n-1)/32] bit
 * (n-1)%32, so bit 85 is w[2] bit 20 (the idle chip) and bits 1..8 are the Hamming check bits
 * beta1..beta8 (ICD 5.1 4.3.3 PDF p.29, 4.7 PDF p.42-43).  "Transmission order" arrays hold bit
 * 85 at index 0.
 *
 * Symbols: one 10 ms bi-binary symbol per push, bipolar (positive = 0).  Hard decisions are +1/-1;
 * soft values (e.g. the sign-corrected 10 ms prompt-I sum scaled to int8) work too and give the
 * coherent 20 ms Manchester decision of navmsg.symbols_to_tx_bits.
 */
#ifndef GLONASS_NAVMSG_H
#define GLONASS_NAVMSG_H

#include <stdint.h>
#include "nav_common.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------------------------------------------------------- string word */
typedef struct {
    uint32_t w[3]; /* bits 1..32, 33..64, 65..85 (upper 11 bits of w[2] are always 0) */
} nav_word_t;

uint32_t nav_get_bits(const nav_word_t *w, int msb, int lsb);        /* unsigned field, <= 32 bits */
void nav_set_bits(nav_word_t *w, int msb, int lsb, uint32_t value);  /* value must fit */
int32_t nav_sm_decode(uint32_t raw, int nbits);                        /* sign-magnitude -> int */
uint32_t nav_sm_encode(int32_t value, int nbits);                      /* int -> sign-magnitude */
int nav_word_equal(const nav_word_t *a, const nav_word_t *b);

/* ---------------------------------------------------------------- Hamming (ICD 5.1 4.7) */
enum {
    NAV_HAM_OK = 0,        /* all checksums zero */
    NAV_HAM_CHECK_BIT = 1, /* single error in beta1..beta7; data are good */
    NAV_HAM_CORRECTED = 2, /* single data-bit error inverted (see corrected_bit) */
    NAV_HAM_ERASED = 3     /* multiple errors -- discard the string */
};

uint8_t nav_hamming_check_bits(const nav_word_t *w); /* beta8..beta1 for bits 9..85, beta1 = LSB */
void nav_add_hamming(nav_word_t *w);                 /* replace bits 1..8 */
/* Verify and single-error-correct in place.  Returns NAV_HAM_*; *corrected_bit (may be NULL) gets
 * the ICD bit number that was inverted (0 if none). Rules as glonass.navmsg.hamming_decode. */
int nav_hamming_decode(nav_word_t *w, int *corrected_bit);

/* ---------------------------------------------------------------- relative code / symbols */
/* c85 = b85 (idle 0), c_k = b_k XOR c_(k+1).  tx_bits: 85 x 0/1, transmission order. */
void nav_relative_encode(const nav_word_t *w, uint8_t tx_bits[GLO_STRING_BITS]);
/* Inverse; *polarity = received c85 (0 upright, 1 inverted carrier phase); bit 85 of *w is 0. */
void nav_relative_decode(const uint8_t tx_bits[GLO_STRING_BITS], nav_word_t *w, int *polarity);
/* 170 bipolar data symbols -> 85 hard relative-code bits.  soft[k] = s[2k] - s[2k+1] (may be NULL);
 * bit = soft < 0.  Equivalent to navmsg.symbols_to_tx_bits with polarity +1. */
void nav_symbols_to_tx_bits(const int8_t syms[GLO_DATA_SYMBOLS], uint8_t tx_bits[GLO_STRING_BITS],
                            int16_t soft[GLO_STRING_BITS]);
/* 85 relative-code bits -> 200 bipolar symbols (meander pair (c, NOT c) then the time mark). */
void nav_bits_to_symbols(const uint8_t tx_bits[GLO_STRING_BITS], int8_t syms[GLO_STRING_SYMBOLS]);

extern const uint8_t NAV_TIME_MARK_BITS[GLO_TIME_MARK_LEN]; /* 111110001101110101000010010110 */

/* ---------------------------------------------------------------- fields */
enum {
    NAV_KIND_NONE = 0,
    NAV_KIND_S1 = 1, NAV_KIND_S2 = 2, NAV_KIND_S3 = 3, NAV_KIND_S4 = 4, NAV_KIND_S5 = 5,
    NAV_KIND_ALM_A = 6, /* strings 6, 8, 10, 12, 14 */
    NAV_KIND_ALM_B = 7, /* strings 7, 9, 11, 13, 15 */
    NAV_KIND_F5S14 = 8, /* frame 5 string 14: B1, B2, KP */
    NAV_KIND_F5S15 = 9  /* frame 5 string 15: ln only */
};

/* Field order of each kind (index into nav_string_t.f), identical to navmsg.STRING_FIELDS. */
enum { NAV_S1_P1, NAV_S1_TK_H, NAV_S1_TK_M, NAV_S1_TK_30S, NAV_S1_VX, NAV_S1_AX, NAV_S1_X, NAV_S1_N };
enum { NAV_S2_BN, NAV_S2_P2, NAV_S2_TB, NAV_S2_VY, NAV_S2_AY, NAV_S2_Y, NAV_S2_N };
enum { NAV_S3_P3, NAV_S3_GAMMA_N, NAV_S3_P, NAV_S3_LN, NAV_S3_VZ, NAV_S3_AZ, NAV_S3_Z, NAV_S3_N };
enum { NAV_S4_TAU_N, NAV_S4_DELTA_TAU_N, NAV_S4_EN, NAV_S4_P4, NAV_S4_FT, NAV_S4_NT, NAV_S4_N_SLOT,
       NAV_S4_M_TYPE, NAV_S4_N };
enum { NAV_S5_NA, NAV_S5_TAU_C, NAV_S5_N4, NAV_S5_TAU_GPS, NAV_S5_LN, NAV_S5_N };
enum { NAV_ALMA_CN, NAV_ALMA_MN, NAV_ALMA_SLOT, NAV_ALMA_TAU_A, NAV_ALMA_LAMBDA_A, NAV_ALMA_DELTA_I,
       NAV_ALMA_EPS, NAV_ALMA_N };
enum { NAV_ALMB_OMEGA, NAV_ALMB_T_LAMBDA, NAV_ALMB_DELTA_T, NAV_ALMB_DELTA_T_DOT, NAV_ALMB_HN,
       NAV_ALMB_LN, NAV_ALMB_N };
enum { NAV_F5S14_B1, NAV_F5S14_B2, NAV_F5S14_KP, NAV_F5S14_N };
enum { NAV_F5S15_LN, NAV_F5S15_N };
#define NAV_MAX_FIELDS 8

typedef struct {
    uint8_t msb, lsb, is_signed;
} nav_field_t;

/* Field layout of a kind: returns the descriptor array and writes its length (0 for NONE). */
const nav_field_t *nav_fields(int kind, int *count);
/* Kind of string number m (1..15) in frame 1..5 (0 = unknown frame: strings 14/15 are almanac). */
int nav_string_kind(int m, int frame);

/* Scale factors, SI per LSB (ICD 5.1 Table 4.5 PDF p.33-34, Table 4.9 PDF p.39-40), as doubles for
 * the slow path.  Kept as macros so that integer-only translation units can ignore them. */
#define NAV_SCALE_POS_M (1000.0 / 2048.0)               /* 2^-11 km */
#define NAV_SCALE_VEL_MPS (1000.0 / 1048576.0)          /* 2^-20 km/s */
#define NAV_SCALE_ACC_MPS2 (1000.0 / 1073741824.0)      /* 2^-30 km/s^2 */
#define NAV_SCALE_TB_S 900.0                            /* 15 min */
#define NAV_SCALE_GAMMA (1.0 / 1099511627776.0)         /* 2^-40 */
#define NAV_SCALE_TAU_N_S (1.0 / 1073741824.0)          /* 2^-30 */
#define NAV_SCALE_DELTA_TAU_S (1.0 / 1073741824.0)      /* 2^-30 */
#define NAV_SCALE_TAU_C_S (1.0 / 2147483648.0)          /* 2^-31 (GLONASS-M 32-bit form) */
#define NAV_SCALE_TAU_GPS_S (1.0 / 1073741824.0)        /* 2^-30 */
#define NAV_SCALE_TAU_A_S (1.0 / 262144.0)              /* 2^-18 */
#define NAV_SCALE_LAMBDA_SC (1.0 / 1048576.0)           /* 2^-20 semicircles */
#define NAV_SCALE_DELTA_I_SC (1.0 / 1048576.0)          /* 2^-20 semicircles */
#define NAV_SCALE_EPS (1.0 / 1048576.0)                 /* 2^-20 */
#define NAV_SCALE_OMEGA_SC (1.0 / 32768.0)              /* 2^-15 semicircles */
#define NAV_SCALE_T_LAMBDA_S (1.0 / 32.0)               /* 2^-5 */
#define NAV_SCALE_DELTA_T_S (1.0 / 512.0)               /* 2^-9 */
#define NAV_SCALE_DELTA_T_DOT (1.0 / 16384.0)           /* 2^-14 */
#define NAV_SCALE_B1_S (1.0 / 1024.0)                   /* 2^-10 */
#define NAV_SCALE_B2 (1.0 / 65536.0)                    /* 2^-16 */

/* One decoded string.  f[] holds the integer field values in nav_fields() order, sign-magnitude
 * already applied to signed words.  tk_s is derived for kind 1 (seconds of day, multiple of 30). */
typedef struct {
    uint8_t m;             /* string number 1..15 (raw bits 81-84, may be 0 or > 15 on garbage) */
    uint8_t kind;          /* NAV_KIND_* */
    uint8_t nfields;
    uint8_t hamming;       /* NAV_HAM_* */
    uint8_t polarity;      /* received c85, 0 upright / 1 inverted; 255 = not from symbols */
    uint8_t frame;         /* 1..5 when known, else 0 */
    uint8_t corrected_bit; /* ICD bit inverted by the Hamming decoder, 0 = none */
    uint8_t valid;         /* hamming != ERASED */
    uint32_t tk_s;         /* kind 1 only */
    int32_t f[NAV_MAX_FIELDS];
    nav_word_t word;       /* after Hamming correction */
} nav_string_t;

void nav_unpack_string(const nav_word_t *w, int frame, nav_string_t *out); /* no Hamming check */
void nav_decode_word(const nav_word_t *w, int frame, nav_string_t *out);   /* verify + unpack */
void nav_decode_tx_bits(const uint8_t tx_bits[GLO_STRING_BITS], int frame, nav_string_t *out);
/* Encoder (host tests and the virtual front end): fields -> word with Hamming bits.  values[] are
 * integer field values in nav_fields() order; returns 0 on success, -1 if a value does not fit. */
int nav_pack_string(int m, int frame, const int32_t *values, int nvalues, nav_word_t *out);
/* Channel mapping H_n^A <-> k (Table 4.10 PDF p.40). */
int nav_h_to_channel(int h);
int nav_channel_to_h(int k);

/* ---------------------------------------------------------------- frame / time bookkeeping */
uint32_t nav_frame_in_superframe(uint32_t tk_s);            /* 1..5 */
uint32_t nav_string_start_time(uint32_t tk_s, int m);       /* satellite time of the first data symbol */
uint32_t nav_string_end_time(uint32_t tk_s, int m);         /* trailing edge of the time mark */
int nav_almanac_slot_for(int frame, int m);                 /* 0 when the string carries no almanac */

/* ---------------------------------------------------------------- symbol stream -> strings */
/* Time-mark correlation of 30 symbols: *num = sum s*tm (+-), *den = sum |s|.  A hit is
 * |num| >= threshold * den (threshold 0.8 = at most 3 of 30 hard chips wrong). */
void nav_time_mark_corr(const int8_t *syms, int32_t *num, int32_t *den);

#define NAV_ASM_BUF 256 /* >= 230 symbols (string + trailing time mark) + peak search slack */

typedef struct {
    int8_t buf[NAV_ASM_BUF];
    uint16_t size;      /* symbols in buf */
    uint32_t base;      /* absolute index of buf[0] */
    uint32_t lock;      /* absolute index of the first data symbol of the next string */
    uint8_t locked;     /* lock valid */
    uint8_t confirmed;  /* two consecutive time marks seen */
    uint8_t misses;     /* consecutive weak time marks while confirmed */
    uint8_t thr_num, thr_den; /* threshold as a fraction, default 4/5 */
    uint8_t max_misses;       /* default 3 */
    uint32_t n_pushed;        /* total symbols pushed (absolute index of the next symbol) */
    uint32_t n_strings;       /* strings emitted */
    uint32_t n_false_locks;
} nav_asm_t;

void nav_asm_init(nav_asm_t *a);
/* Push one symbol.  Returns 1 when a string was completed: *out is decoded (Hamming + fields,
 * polarity = received c85) and *symbol_index is the absolute index of its first data symbol --
 * that instant is satellite time nav_string_start_time(tk, m).  *tm_corr (may be NULL) gets the
 * preceding time mark's correlation numerator (+-30 max for hard symbols, sign = polarity). */
int nav_asm_push(nav_asm_t *a, int8_t sym, nav_string_t *out, uint32_t *symbol_index, int32_t *tm_corr);
int nav_asm_locked(const nav_asm_t *a);

/* ---------------------------------------------------------------- frame-level collection */
/* Raw almanac of one satellite (strings 6-15 pair), integer fields; shared table for all channels. */
typedef struct {
    uint8_t valid, slot, cn, mn, hn;
    int32_t tau_a, lambda_a, delta_i, omega, delta_t, delta_t_dot;
    uint32_t eps, t_lambda;
    uint16_t na; /* N^A from string 5 at the time of reception (0 = unknown) */
} nav_alm_raw_t;

typedef struct {
    nav_alm_raw_t slot[GLO_MAX_SLOT + 1]; /* index = slot, [0] unused */
} nav_almanac_t;

/* Raw immediate data of one satellite (strings 1-5), integer fields; ephemeris.c converts to SI. */
typedef struct {
    uint8_t valid;   /* strings 1-4 of one frame collected */
    uint8_t has_s5;  /* string 5 of the same frame collected (n4, tau_c, tau_gps) */
    uint8_t slot, health, ln, age_days, p, p1, p2, p3, p4, ft, m_type, n4, tb_raw;
    uint16_t nt, na;
    uint32_t tk_s;
    int32_t x, y, z, vx, vy, vz;      /* 2^-11 km, 2^-20 km/s */
    int8_t ax, ay, az;                /* 2^-30 km/s^2 */
    int32_t tau_n, gamma_n, tau_c, tau_gps;
    int8_t delta_tau_n;
} nav_eph_raw_t;

typedef struct {
    nav_almanac_t *almanac;  /* shared, may be NULL */
    nav_eph_raw_t eph;       /* latest complete immediate data */
    nav_word_t cur[6];       /* words of strings 1..5 of the current frame ([0] unused) */
    uint8_t cur_mask;        /* bit m set when cur[m] is valid */
    uint8_t frame;           /* 1..5 or 0 */
    uint8_t last_m;          /* 0 = none / gap */
    uint8_t have_pending_alm;
    nav_string_t pending_alm;
    /* time parameters (string 5 / frame 5 string 14), raw */
    uint8_t have_time_params, have_b;
    uint16_t na;
    int32_t tau_c, tau_gps;
    uint8_t n4;
    int32_t b1, b2;
    uint8_t kp;
    uint32_t tk_s;
    uint32_t n_erased, n_eph;
} nav_decoder_t;

void nav_decoder_init(nav_decoder_t *d, nav_almanac_t *shared_almanac);
/* Push one decoded string (in reception order).  Returns 1 when d->eph was (re)completed with new
 * content -- strings 1-4 received consecutively in one frame, as glonass.navmsg.NavDecoder. */
int nav_decoder_push(nav_decoder_t *d, const nav_string_t *s);

#ifdef __cplusplus
}
#endif
#endif
