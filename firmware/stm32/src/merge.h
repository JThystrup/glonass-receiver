/* merge.h -- the receiver's console stream and the engine's position sentences share the USB port: an engine sentence
 * goes in only between two whole units of the console stream, never inside one.  A unit is a text line (up to its
 * '\n'), a binary protocol frame (A5 5A, type, length u16 LE, payload, CRC-16: firmware/gnss/proto.h), or -- after
 * the console has been quiet a while -- whatever partial line it left (the BIOS's prompt).  Portable C, no hardware
 * access (tests/test_stm32_merge.py runs it on the host). */
#ifndef STM32_MERGE_H
#define STM32_MERGE_H

#include <stdint.h>

#define MERGE_IDLE_MS 50u    /* a console quiet this long has finished its unit */
#define MERGE_MAX_FRAME 4096u /* a longer "frame" is not one: treated as text */

typedef struct {
	uint8_t st;
	uint8_t nh;
	uint8_t hdr[3];
	uint32_t need;
} cunit_t;

void cunit_init(cunit_t *u);
void cunit_feed(cunit_t *u, uint8_t b); /* one console byte, as it goes to the port */
int cunit_boundary(const cunit_t *u);   /* between two units: an engine sentence may go now */
void cunit_idle(cunit_t *u);            /* the console was quiet MERGE_IDLE_MS: a partial text line counts as whole */

#endif
