/* geoid.h -- coarse EGM96 geoid undulation (integer-only, slow path).
 *
 * N = geoid height above the WGS-84 ellipsoid; MSL altitude = ellipsoidal height - N.  The NMEA
 * GGA sentence carries both the MSL altitude (field 9) and N (field 11, "geoidal separation").
 * Bilinear interpolation of a 10 x 10 degree table (684 int16 values = 1368 bytes of rodata);
 * accuracy: RMS 4.6 m / max 14.1 m measured at 33 off-node check points (see geoid.c).
 */
#ifndef GLONASS_GEOID_H
#define GLONASS_GEOID_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* lat/lon in 1e-7 degree units (WGS-84), result in centimetres. */
int32_t geoid_egm96_cm(int32_t lat_e7, int32_t lon_e7);

#ifdef __cplusplus
}
#endif
#endif
