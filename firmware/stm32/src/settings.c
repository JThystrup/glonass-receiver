/* settings.c -- see settings.h.  No hardware access: the flash is sf_* (src/settings_flash.c, host/engine_dll.c). */
#include "settings.h"

#define SET_MAGIC 0x31544553u /* "SET1" */
#define REC_WORDS (SETTINGS_RECORD / 4u)
#define ERASED 0xFFFFFFFFu
#define MAX_FAILS 4u          /* records in a row that would not write: the area is left alone until the next start */
_Static_assert(sizeof(settings_t) == 8u * 4u, "settings_t: eight words, no padding (pack / unpack)");
_Static_assert(SETTINGS_RECORD % 8u == 0u, "a record is whole double words");

static struct {
	uint8_t usable;
	uint8_t have;         /* a record is in force: found at the start, or written since */
	uint8_t page;         /* the page records go to */
	uint8_t erasing;      /* the other page is being erased for the next record */
	uint8_t pending;      /* `want` waits to be written */
	uint8_t fails;        /* failed records in a row */
	uint32_t next;        /* the next free slot of `page` (SETTINGS_SLOTS: full) */
	uint32_t seq;         /* the record in force's sequence number */
	settings_t cur;       /* and its settings */
	settings_t want;
	uint32_t c[SET_NCOUNTERS];
} st;

/* CRC-32 (IEEE, reflected) of n words, each as its four bytes little-endian */
static uint32_t crc32(const uint32_t *w, uint32_t n)
{
	uint32_t c = 0xFFFFFFFFu, i, k;
	for (i = 0; i < 4u * n; i++) {
		c ^= (w[i / 4u] >> (8u * (i % 4u))) & 0xFFu;
		for (k = 0; k < 8u; k++)
			c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
	}
	return ~c;
}

static void pack(uint32_t *r, uint32_t seq, const settings_t *s)
{
	r[0] = SET_MAGIC;
	r[1] = seq;
	r[2] = s->nmea_cfg;
	r[3] = (uint32_t)s->alt_hold;
	r[4] = s->hold_cfg;
	r[5] = s->nav_model;
	r[6] = (uint32_t)s->pos[0];
	r[7] = (uint32_t)s->pos[1];
	r[8] = (uint32_t)s->pos[2];
	r[9] = s->pos_sigma;
	r[10] = 0u; /* (spare) */
	r[11] = crc32(r, REC_WORDS - 1u);
}

static void unpack(const uint32_t *r, settings_t *s)
{
	s->nmea_cfg = r[2];
	s->alt_hold = (int32_t)r[3];
	s->hold_cfg = r[4];
	s->nav_model = r[5];
	s->pos[0] = (int32_t)r[6];
	s->pos[1] = (int32_t)r[7];
	s->pos[2] = (int32_t)r[8];
	s->pos_sigma = r[9];
}

static int same(const settings_t *a, const settings_t *b)
{
	return a->nmea_cfg == b->nmea_cfg && a->alt_hold == b->alt_hold && a->hold_cfg == b->hold_cfg &&
	       a->nav_model == b->nav_model && a->pos[0] == b->pos[0] && a->pos[1] == b->pos[1] && a->pos[2] == b->pos[2] &&
	       a->pos_sigma == b->pos_sigma;
}

/* slot k of page p: 1 a good record (*seq, *s), 0 erased, -1 anything else (a record cut off, an ECC error) */
static int read_slot(uint32_t p, uint32_t k, uint32_t *seq, settings_t *s)
{
	uint32_t r[REC_WORDS], i, off = p * SETTINGS_PAGE + k * SETTINGS_RECORD;
	int erased = 1;
	for (i = 0; i < REC_WORDS; i++) {
		if (sf_read(off + 4u * i, &r[i]) != 0) {
			st.c[SET_ECC]++;
			return -1;
		}
		if (r[i] != ERASED)
			erased = 0;
	}
	if (erased)
		return 0;
	if (r[0] != SET_MAGIC || r[REC_WORDS - 1u] != crc32(r, REC_WORDS - 1u))
		return -1;
	*seq = r[1];
	unpack(r, s);
	return 1;
}

int settings_load(settings_t *s)
{
	uint32_t p, k, seq, used[2] = {0u, 0u};
	settings_t t;
	st.usable = (uint8_t)(sf_usable() != 0);
	if (!st.usable)
		return 0;
	for (p = 0; p < 2u; p++)
		for (k = 0; k < SETTINGS_SLOTS; k++) {
			int r = read_slot(p, k, &seq, &t);
			if (r == 0)
				continue;
			used[p] = k + 1u; /* (records go in in order: the free slots are those after the last one used) */
			if (r > 0 && (!st.have || (int32_t)(seq - st.seq) > 0)) {
				st.have = 1;
				st.seq = seq;
				st.cur = t;
				st.page = (uint8_t)p;
			}
		}
	st.next = used[st.page];
	sf_scan_done();
	if (st.have)
		*s = st.cur;
	return st.have;
}

void settings_save(const settings_t *s)
{
	if (!st.usable)
		return;
	if (st.have && same(s, &st.cur)) {
		st.pending = 0; /* (back to what is kept: a record still waiting is not needed) */
		return;
	}
	st.want = *s;
	st.pending = 1;
}

int settings_pending(void)
{
	return st.pending;
}

void settings_poll(void)
{
	uint32_t r[REC_WORDS], off, i, seq;
	settings_t t;
	if (!st.usable)
		return;
	if (st.erasing) {
		if (sf_busy())
			return;
		st.erasing = 0;
		st.page ^= 1u;
		st.next = 0;
	}
	if (!st.pending)
		return;
	if (st.next >= SETTINGS_SLOTS) {
		/* the page is full: the other takes the next record.  The newest record stays where it is until the new one
		 * is in, so a cut-off erase or write costs nothing that was kept. */
		sf_erase_start(st.page ^ 1u);
		st.erasing = 1;
		st.c[SET_ERASES]++;
		return;
	}
	pack(r, st.have ? st.seq + 1u : 1u, &st.want);
	off = st.page * SETTINGS_PAGE + st.next * SETTINGS_RECORD;
	st.next++; /* (a slot that failed is not erased any more: never written again) */
	for (i = 0; i < REC_WORDS; i += 2u)
		if (sf_program(off + 4u * i, &r[i]) != 0)
			break;
	if (i < REC_WORDS || read_slot(st.page, st.next - 1u, &seq, &t) != 1 || seq != r[1] || !same(&t, &st.want)) {
		st.c[SET_ERRORS]++;
		if (++st.fails >= MAX_FAILS)
			st.usable = 0; /* (a flash that will not write: no more wear on it) */
		return;            /* (the next poll tries the next slot) */
	}
	st.fails = 0;
	st.have = 1;
	st.seq = r[1];
	st.cur = st.want;
	st.pending = 0;
	st.c[SET_WRITES]++;
}

uint32_t settings_counter(int which)
{
	return which >= 0 && which < SET_NCOUNTERS ? st.c[which] : 0u;
}
