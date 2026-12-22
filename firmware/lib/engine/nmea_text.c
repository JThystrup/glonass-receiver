/* nmea_text.c -- see nmea_text.h. */
#include "nmea_text.h"

char nt_hexd(unsigned v) { return (char)(v < 10u ? '0' + v : 'A' + v - 10u); }

void nt_c(sbuf_t *s, char c)
{
	if (s->n < (int)sizeof(s->b) - 6)
		s->b[s->n++] = c;
}

void nt_s(sbuf_t *s, const char *t)
{
	while (*t)
		nt_c(s, *t++);
}

void nt_u(sbuf_t *s, uint32_t v)
{
	char t[12];
	int n = 0;
	do {
		t[n++] = (char)('0' + v % 10u);
		v /= 10u;
	} while (v);
	while (n)
		nt_c(s, t[--n]);
}

void nt_i(sbuf_t *s, int32_t v)
{
	if (v < 0) {
		nt_c(s, '-');
		nt_u(s, (uint32_t)(-v));
	} else {
		nt_u(s, (uint32_t)v);
	}
}

void nt_x(sbuf_t *s, uint32_t v)
{
	int sh, started = 0;
	for (sh = 28; sh >= 0; sh -= 4) {
		unsigned d = (v >> sh) & 15u;
		if (d || started || sh == 0) {
			nt_c(s, nt_hexd(d));
			started = 1;
		}
	}
}

void nt_k(sbuf_t *s, int k)
{
	nt_c(s, k < 0 ? '-' : '+');
	nt_u(s, (uint32_t)(k < 0 ? -k : k));
}

void nt_ns_split(sbuf_t *s, double t)
{
	int64_t ns = (int64_t)(t * 1e9 + (t >= 0.0 ? 0.5 : -0.5));
	uint32_t sec, frac;
	char d[9];
	int i;
	if (ns < 0) {
		nt_c(s, '-');
		ns = -ns;
	}
	sec = (uint32_t)(ns / 1000000000LL);
	frac = (uint32_t)(ns % 1000000000LL);
	nt_u(s, sec);
	nt_c(s, ',');
	for (i = 8; i >= 0; i--) {
		d[i] = (char)('0' + frac % 10u);
		frac /= 10u;
	}
	for (i = 0; i < 9; i++)
		nt_c(s, d[i]);
}

int32_t nt_clamp_i32(double v)
{
	if (v > 2147483647.0)
		return 2147483647;
	if (v < -2147483647.0)
		return -2147483647;
	return (int32_t)(v + (v >= 0.0 ? 0.5 : -0.5));
}

void nt_seal(sbuf_t *s)
{
	uint8_t cs = 0;
	int i;
	for (i = 1; i < s->n; i++)
		cs ^= (uint8_t)s->b[i];
	s->b[s->n++] = '*';
	s->b[s->n++] = nt_hexd(cs >> 4);
	s->b[s->n++] = nt_hexd(cs & 15u);
	s->b[s->n++] = '\r';
	s->b[s->n++] = '\n';
}

void nmea_retalk(char *s, int len, char t0, char t1)
{
	int star = -1, i;
	uint8_t cs = 0;
	for (i = 1; i < len; i++)
		if (s[i] == '*') {
			star = i;
			break;
		}
	if (star < 0 || star + 2 >= len)
		return;
	s[1] = t0;
	s[2] = t1;
	for (i = 1; i < star; i++)
		cs ^= (uint8_t)s[i];
	s[star + 1] = nt_hexd(cs >> 4);
	s[star + 2] = nt_hexd(cs & 15u);
}
