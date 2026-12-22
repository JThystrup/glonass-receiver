/* nmea_text.h -- building NMEA-style text lines: the position engine's sentences ($PGLNS,Q/R/O/U, the talker
 * change of the standard ones) and the FPGA firmware's own $PGLNS lines (firmware/gnss/nmea_out.c) share these. */
#ifndef GLONASS_NMEA_TEXT_H
#define GLONASS_NMEA_TEXT_H

#include <stdint.h>

#include "nmea.h"

/* register NMEA_CFG (proto.h): the sentences the receiver writes */
#define NMEA_CFG_GGA (1u << 0)
#define NMEA_CFG_RMC (1u << 1)
#define NMEA_CFG_GSA (1u << 2)
#define NMEA_CFG_GSV (1u << 3)
#define NMEA_CFG_VTG (1u << 4)
#define NMEA_CFG_ZDA (1u << 5)
#define NMEA_CFG_PGLNS (1u << 6)
#define NMEA_CFG_TALKER_GN (1u << 8)     /* fix sentences with talker GN (else GL) */
#define NMEA_CFG_GSV_GN (1u << 9)        /* GSV with talker GN (else GL) */
#define NMEA_CFG_DEBUG (1u << 10)        /* the debug sentences (firmware/gnss/nmea_out.h) */
#define NMEA_CFG_ALL 0x7Fu

typedef struct {
	char b[NMEA_MAX_SENTENCE];
	int n;
} sbuf_t;

char nt_hexd(unsigned v);
void nt_c(sbuf_t *s, char c);   /* (stops 6 bytes before the end: room for the checksum and CRLF) */
void nt_s(sbuf_t *s, const char *t);
void nt_u(sbuf_t *s, uint32_t v);
void nt_i(sbuf_t *s, int32_t v);
void nt_x(sbuf_t *s, uint32_t v); /* hex, no leading zeros */
void nt_k(sbuf_t *s, int k);      /* FDMA k with its sign: +0, -7 */
void nt_ns_split(sbuf_t *s, double t); /* seconds -> "s,nnnnnnnnn" */
int32_t nt_clamp_i32(double v);   /* rounded, clamped to +-2147483647 */
void nt_seal(sbuf_t *s);          /* checksum and CRLF */
/* A sentence's talker ID replaced by t0 t1 and its checksum redone ($GL... -> $GN...). */
void nmea_retalk(char *s, int len, char t0, char t1);

#endif
