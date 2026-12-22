/* merge.c -- see merge.h. */
#include "merge.h"

enum { CU_BOUNDARY = 0, CU_TEXT, CU_A5, CU_HEADER, CU_BODY };

void cunit_init(cunit_t *u)
{
	u->st = CU_BOUNDARY;
	u->nh = 0;
	u->need = 0;
}

void cunit_feed(cunit_t *u, uint8_t b)
{
	switch (u->st) {
	case CU_BOUNDARY:
		u->st = b == 0xA5 ? CU_A5 : b == '\n' ? CU_BOUNDARY : CU_TEXT;
		break;
	case CU_TEXT:
		if (b == '\n')
			u->st = CU_BOUNDARY;
		break;
	case CU_A5:
		if (b == 0x5A) {
			u->st = CU_HEADER;
			u->nh = 0;
		} else {
			u->st = b == '\n' ? CU_BOUNDARY : CU_TEXT; /* not a frame after all */
		}
		break;
	case CU_HEADER:
		u->hdr[u->nh++] = b;
		if (u->nh == 3) {
			uint32_t len = (uint32_t)u->hdr[1] | (uint32_t)u->hdr[2] << 8;
			if (len > MERGE_MAX_FRAME) {
				u->st = CU_TEXT;
			} else {
				u->need = len + 2u; /* payload and CRC */
				u->st = CU_BODY;
			}
		}
		break;
	default: /* CU_BODY */
		if (--u->need == 0u)
			u->st = CU_BOUNDARY;
		break;
	}
}

int cunit_boundary(const cunit_t *u)
{
	return u->st == CU_BOUNDARY;
}

void cunit_idle(cunit_t *u)
{
	if (u->st == CU_TEXT || u->st == CU_A5)
		u->st = CU_BOUNDARY; /* a frame stays a frame: its bytes are on their way */
}
