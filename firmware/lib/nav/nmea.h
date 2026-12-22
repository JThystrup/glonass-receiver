/* nmea.h -- NMEA 0183 sentence formatting for the GLONASS receiver (integer-only, no libc).
 *
 * Talker "GL"; satellite IDs 64 + slot (65..88, NMEA 0183 v2.3+/v4.10 GLONASS range 65..96);
 * sentences end with "*CS\r\n" where CS = XOR of the characters between '$' and '*'.  Field
 * definitions follow gpsd's "NMEA Revealed" as summarised in scripts/nmea_map.py, which is also
 * the parser the host tests run the output through.
 *
 * All inputs are fixed-point integers so that this module needs no floating point: positions in
 * 1e-7 degrees (1.1 cm), heights in centimetres, DOPs x100, speed in mm/s, course in millidegrees,
 * UTC as centiseconds of day.  pvt.c has the (double) conversion from a pvt_solution_t.
 *
 * Emitted per epoch (nmea_epoch), in this order: ZDA, GGA, RMC, GSA, GSV (1..N), VTG.
 *   GGA  $GLGGA,hhmmss.ss,ddmm.mmmmmm,N,dddmm.mmmmmm,E,q,nn,h.h,alt,M,sep,M,,*CS
 *   RMC  $GLRMC,hhmmss.ss,A,lat,N,lon,E,spd.ss,crs.c,ddmmyy,,,A*CS   (mode A / N; crs empty below
 *        NMEA_COURSE_MIN_MMPS, also in VTG)
 *   GSA  $GLGSA,A,f,id x12,pdop,hdop,vdop*CS
 *   GSV  $GLGSV,total,idx,inview,id,el,az,cn0 x<=4*CS
 *   VTG  $GLVTG,crs.c,T,,M,spd.ss,N,kmh.k,K,A*CS
 *   ZDA  $GLZDA,hhmmss.ss,dd,mm,yyyy,00,00*CS
 * Without a fix: GGA quality 0 with empty position fields, RMC status V, GSA fix type 1, VTG mode N.
 * Time only (quality NMEA_QUALITY_MANUAL with valid set: the receiver's time comes from a time-only solution at
 * a held -- surveyed or entered -- position, firmware/gnss/fix.h): GGA quality 7 "manual input" with the held
 * position, the satellites used and no HDOP; RMC status A with mode indicator M (manual input), no speed /
 * course; GSA fix type 1 (no GNSS position fix) with the satellites used and no DOPs; VTG mode N.  gpsd reads
 * GGA 7 and RMC mode M as STATUS_TIME ("time only, surveyed in"): it counts as a fix for its PPS / NTP-SHM
 * use (fixcnt) and takes the time from ZDA / RMC, while GSA keeps its mode at "no fix".
 * Estimated (quality NMEA_QUALITY_ESTIMATED with valid set: the navigation filter of the STM32 engine coasting
 * without satellites, firmware/lib/nav/nav_kf.h): GGA quality 6, RMC and VTG mode indicator E (estimated).
 */
#define NMEA_QUALITY_MANUAL 7
#define NMEA_QUALITY_ESTIMATED 6
#ifndef GLONASS_NMEA_H
#define GLONASS_NMEA_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define NMEA_MAX_USED 12
#define NMEA_MAX_VIEW 16
/* Below this speed over ground the course is meaningless (the direction of a few mm/s of
 * solver noise), so RMC field 8 and VTG field 1 are left empty, as receivers do at standstill. */
#define NMEA_COURSE_MIN_MMPS 100u /* 0.1 m/s */
#define NMEA_MAX_SENTENCE 96 /* longest sentence incl. CRLF and NUL: GSV with 4 sats ~ 70 */

typedef struct {
    uint8_t slot;      /* 1..24 */
    int8_t el_deg;     /* -90..90 (negative printed as empty) */
    uint16_t az_deg;   /* 0..359 */
    int8_t cn0_dbhz;   /* 0..99, -1 = not tracking (empty field) */
} nmea_sat_t;

typedef struct {
    uint8_t valid;       /* position fields valid (GGA quality > 0, RMC status A) */
    uint8_t quality;     /* GGA fix quality when valid: 1 = autonomous, 8 = simulation, ... */
    uint8_t fix_type;    /* GSA: 1 none, 2 2D, 3 3D */
    uint8_t has_time;    /* utc_cs valid */
    uint8_t has_date;    /* year/month/day valid */
    uint32_t utc_cs;     /* UTC, centiseconds of day (0 .. 8639999) */
    uint16_t year;
    uint8_t month, day;
    int32_t lat_e7, lon_e7;          /* 1e-7 degrees, + north / east */
    int32_t alt_msl_cm;              /* altitude above mean sea level */
    int32_t geoid_sep_cm;            /* ellipsoid minus geoid (N) */
    uint16_t hdop_x100, pdop_x100, vdop_x100;
    uint8_t has_velocity;
    uint32_t speed_mmps;             /* speed over ground */
    uint32_t course_mdeg;            /* course over ground, true, 0 .. 359999 */
    uint8_t n_used;
    uint8_t used_slots[NMEA_MAX_USED];
    uint8_t n_view;
    nmea_sat_t view[NMEA_MAX_VIEW];
} nmea_fix_t;

uint8_t nmea_checksum(const char *body, int len);
/* Each returns the sentence length written to buf (NUL-terminated, includes "\r\n"), or 0 if cap
 * is too small. */
int nmea_gga(const nmea_fix_t *f, char *buf, int cap);
int nmea_rmc(const nmea_fix_t *f, char *buf, int cap);
int nmea_gsa(const nmea_fix_t *f, char *buf, int cap);
int nmea_gsv_count(const nmea_fix_t *f);                         /* >= 1 */
int nmea_gsv(const nmea_fix_t *f, int index, char *buf, int cap); /* index 0 .. count-1 */
int nmea_vtg(const nmea_fix_t *f, char *buf, int cap);
int nmea_zda(const nmea_fix_t *f, char *buf, int cap);
/* All sentences of one epoch, concatenated. Returns total length or 0 if cap is too small. */
int nmea_epoch(const nmea_fix_t *f, char *buf, int cap);

/* Formatting primitives (exposed for tests): unsigned with at least min_digits, and a fixed-point
 * value = scaled / 10^decimals with at least min_int_digits before the point. Return chars written. */
int nmea_put_uint(char *buf, uint32_t v, int min_digits);
int nmea_put_fixed(char *buf, int64_t scaled, int decimals, int min_int_digits);

#ifdef __cplusplus
}
#endif
#endif
