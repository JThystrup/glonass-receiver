/* merge_selftest -- src/merge.c's console units (tests/test_stm32_merge.py builds and runs it). */
#include <stdio.h>
#include <string.h>

#include "merge.h"

static int fails;
#define CHECK(c)                                                       \
	do {                                                               \
		if (!(c)) {                                                    \
			printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c);         \
			fails++;                                                   \
		}                                                              \
	} while (0)

/* feed n bytes; returns the number of positions (after a byte) that were boundaries, the last one in *last */
static int feed(cunit_t *u, const uint8_t *p, int n, int *last)
{
	int i, k = 0;
	for (i = 0; i < n; i++) {
		cunit_feed(u, p[i]);
		if (cunit_boundary(u)) {
			k++;
			*last = i;
		}
	}
	return k;
}

int main(void)
{
	cunit_t u;
	int last = -1;
	static const char text[] = "$GNGGA,1,2*00\r\n$PGLNS,T,V*11\r\n";
	/* a binary frame whose payload holds '\n', A5 5A and a would-be header: no boundary inside it */
	uint8_t frame[] = {0xA5, 0x5A, 0x21, 0x06, 0x00, '\n', 0xA5, 0x5A, 0x21, 0xFF, '\n', 0x12, 0x34};
	uint8_t mixed[64];
	int n;
	cunit_init(&u);
	CHECK(cunit_boundary(&u));
	CHECK(feed(&u, (const uint8_t *)text, (int)strlen(text), &last) == 2 && last == (int)strlen(text) - 1);
	CHECK(feed(&u, frame, (int)sizeof frame, &last) == 1 && last == (int)sizeof frame - 1);
	/* frame then text in one go: boundaries after the frame and after the line only */
	memcpy(mixed, frame, sizeof frame);
	memcpy(mixed + sizeof frame, "abc\n", 4);
	n = (int)sizeof frame + 4;
	CHECK(feed(&u, mixed, n, &last) == 2 && last == n - 1);
	/* A5 not followed by 5A is text */
	CHECK(feed(&u, (const uint8_t *)"\xA5xyz\n", 5, &last) == 1 && last == 4);
	/* the BIOS prompt: no newline, so a boundary only once the console has been idle */
	CHECK(feed(&u, (const uint8_t *)"litex> ", 7, &last) == 0 && !cunit_boundary(&u));
	cunit_idle(&u);
	CHECK(cunit_boundary(&u));
	/* idle inside a frame does not end it */
	CHECK(feed(&u, frame, 7, &last) == 0);
	cunit_idle(&u);
	CHECK(!cunit_boundary(&u));
	CHECK(feed(&u, frame + 7, (int)sizeof frame - 7, &last) == 1 && last == (int)sizeof frame - 8);
	/* an impossible length is text again */
	CHECK(feed(&u, (const uint8_t *)"\xA5\x5A\x21\xFF\xFF", 5, &last) == 0);
	CHECK(feed(&u, (const uint8_t *)"zz\n", 3, &last) == 1);
	printf(fails ? "merge_selftest: %d FAIL\n" : "merge_selftest: PASS\n", fails);
	return fails != 0;
}
