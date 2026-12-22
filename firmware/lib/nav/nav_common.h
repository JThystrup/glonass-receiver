/* nav_common.h -- shared constants for the GLONASS L1OF navigation library (firmware/lib/nav).
 *
 * Freestanding C99: fixed-width integers only, no malloc, no printf.  Doubles are confined to
 * ephemeris.c and pvt.c (the slow path); navmsg.c, geoid.c and nmea.c are integer-only.
 * Values follow glonass/constants.py (PZ-90.11) -- that module is the reference.
 */
#ifndef GLONASS_NAV_COMMON_H
#define GLONASS_NAV_COMMON_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Constellation limits */
#define GLO_MAX_SLOT 32          /* orbital slots 1..24 operational; RINEX/almanac fields allow up to 31-32 (R25-R27 test satellites), NMEA IDs 65..96 */
#define GLO_K_MIN (-7)           /* FDMA channel numbers -7..+6 */
#define GLO_K_MAX 6
#define GLO_N_CHANNELS 14

/* Signal */
#define GLO_L1_BASE_HZ 1602000000.0
#define GLO_L1_SPACING_HZ 562500.0
#define GLO_CODE_CHIPS 511
#define GLO_CODE_RATE_HZ 511000.0 /* chips per second of satellite time */
#define GLO_SYMBOL_S 0.010        /* 10 ms meander symbol */
#define GLO_STRING_S 2.0
#define GLO_STRING_SYMBOLS 200
#define GLO_STRING_BITS 85
#define GLO_DATA_SYMBOLS 170
#define GLO_TIME_MARK_LEN 30
#define GLO_STRINGS_PER_FRAME 15
#define GLO_FRAMES_PER_SUPERFRAME 5

/* Time */
#define GLO_SECONDS_PER_DAY 86400.0
#define GLO_HALF_DAY_S 43200.0
#define GLO_UTC_OFFSET_S 10800.0 /* GLONASS time = UTC(SU) + 3 h */

/* PZ-90.11 (glonass/constants.py) */
#define PZ90_MU 3.986004418e14  /* m^3/s^2 */
#define PZ90_AE 6378136.0       /* m */
#define PZ90_J2 1082.62575e-6   /* -C20 */
#define PZ90_OMEGA_E 7.292115e-5 /* rad/s */

/* WGS-84 (geodetic output of the PVT, as glonass/pvt.py) */
#define WGS84_A 6378137.0
#define WGS84_F (1.0 / 298.257223563)
#define PZ90_ELL_A 6378136.0
#define PZ90_ELL_F (1.0 / 298.25784)

#define SPEED_OF_LIGHT 299792458.0

/* Days are counted from 1996-01-01 (N4 = 1, NT = 1), the origin of the GLONASS four-year
 * intervals (ICD 5.1 A.3.1.3, PDF p.57-58).  GLO_DAY_UNKNOWN marks "no date". */
#define GLO_DAY_UNKNOWN (-1)

#ifdef __cplusplus
}
#endif
#endif
