/* update.c -- see update.h. */
#include "update.h"

#include "gnss_cfg.h"
#include "hal.h"
#include "proto.h"

#if defined(GNSS_HAL_LITEX_INLINE)
#include <generated/soc.h>
#endif

#if GNSS_FLASH_UPDATE

/* The board's flash map: soc.h on the SoC (glonass/boards.py through soc.py), the carrier's in the host build. */
#if defined(GNSS_HAL_LITEX_INLINE)
#if !defined(GLONASS_XIP_FW_OFFSET) || !defined(GLONASS_XIP_FW_MAX) || !defined(GLONASS_SCENARIO_FLASH_OFFSET) || \
    !defined(GLONASS_SCENARIO_FLASH_MAX) || !defined(GLONASS_FLASH_SIZE)
#error "update.c: the SoC's soc.h lacks the flash map (GLONASS_XIP_FW_*, GLONASS_SCENARIO_FLASH_*, GLONASS_FLASH_SIZE)"
#endif
#else
#define GLONASS_XIP_FW_OFFSET 0x0D0000u
#define GLONASS_XIP_FW_MAX 0x040000u
#define GLONASS_SCENARIO_FLASH_OFFSET 0x110000u
#define GLONASS_SCENARIO_FLASH_MAX 0x0F0000u
#define GLONASS_FLASH_SIZE 0x200000u
#endif
/* every region on 64 KiB erase blocks (glonass/boards.py checks the map; a COPY's last erase relies on it) */
#if (GLONASS_XIP_FW_OFFSET % 0x10000) || (GLONASS_XIP_FW_MAX % 0x10000) || (GLONASS_SCENARIO_FLASH_OFFSET % 0x10000) || \
    (GLONASS_SCENARIO_FLASH_MAX % 0x10000)
#error "update.c: flash regions must lie on 64 KiB blocks"
#endif

/* W25Q16RV commands (the only ones this file sends; update.h) and its data-sheet maxima */
#define F_JEDEC 0x9Fu
#define F_RDSR1 0x05u
#define F_WREN 0x06u
#define F_PP 0x02u
#define F_BE64 0xD8u
#define F_READ 0x03u
#define SR1_WIP 0x01u
#define SR1_WEL 0x02u
#define JEDEC_WINBOND 0xEFu
#define T_PP_TICKS (HAL_TICK_HZ / 1000u * 5u) /* page program: 3 ms max, 5 ms allowed */
#define T_BE_MS 3000u                        /* 64 KiB block erase: 2 s max, 3 s allowed */

/* A COPY's work per update_poll pass: pages programmed (each ~0.7 ms typ., 3 ms max, + ~0.8 ms of master transfers at
 * ~1 us a byte) and bytes compared per side while verifying -- a few ms, like one step of the background search */
#define COPY_PAGES_PER_PASS 2u
#define COPY_VERIFY_PER_PASS 2048u

/* Buffers and state in the SDRAM (.sdram_bss, linker_sdram.ld; not zeroed: update_init sets what is read before it is
 * written), so the block RAM and the stack stay as they were.  GNSS_FLASH_UPDATE implies GNSS_SDRAM (gnss_cfg.h). */
#if defined(__riscv)
#define UPD_BSS __attribute__((section(".sdram_bss")))
#else
#define UPD_BSS
#endif

static const struct {
	uint32_t off, size, key;
} regions[UR_N] = {
	{GLONASS_XIP_FW_OFFSET, GLONASS_XIP_FW_MAX, UK_FIRMWARE},
	{GLONASS_SCENARIO_FLASH_OFFSET, GLONASS_SCENARIO_FLASH_MAX, UK_STAGING},
	{0u, GLONASS_XIP_FW_OFFSET, UK_GATEWARE},
};

static struct {
	uint8_t open;      /* UR_* or UR_NONE */
	uint8_t last;      /* result of the last ERASE / COPY */
	uint8_t erasing;   /* an ERASE was started: busy until WIP clears (or the timeout) */
	uint8_t copy;      /* UC_* */
	uint8_t dirty;     /* UD_*: the reset interlock (update.h) */
	uint8_t slot;      /* the FIRMWARE slot's last check: 0 invalid, 1 valid, 0xFF never checked */
	uint16_t last_seq; /* the seq of the ERASE / COPY 'last' belongs to */
	uint32_t jedec;    /* read at update_init; 0 = no (acceptable) answer: the service is off */
	uint32_t boot_len, boot_crc; /* the slot's header at update_init */
	uint32_t erase_ms; /* when the ERASE / the copy's block erase started */
	uint32_t last_ms;  /* the last update frame */
	uint32_t writes, erases;
	/* COPY */
	uint32_t c_src, c_dst, c_len, c_done, c_block;
	uint32_t c_crc_src, c_crc_dst;
} u UPD_BSS;

static uint8_t page_buf[UPD_PAGE] UPD_BSS;    /* a COPY's page */
static uint8_t cmd_buf[4 + UPD_PAGE] UPD_BSS; /* a page program command */
static uint8_t back_buf[UPD_PAGE] UPD_BSS;    /* read back / CRC */
static uint32_t crc_tab[256] UPD_BSS;         /* zlib's CRC-32, by byte (built in update_init) */

static uint32_t get16(const uint8_t *p) { return (uint32_t)p[0] | (uint32_t)p[1] << 8; }
static uint32_t get32(const uint8_t *p)
{
	return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}
static void put32(uint8_t *d, uint32_t v)
{
	d[0] = (uint8_t)v;
	d[1] = (uint8_t)(v >> 8);
	d[2] = (uint8_t)(v >> 16);
	d[3] = (uint8_t)(v >> 24);
}

static void crc_init(void)
{
	uint32_t i, c;
	int k;
	for (i = 0; i < 256u; i++) {
		c = i;
		for (k = 0; k < 8; k++)
			c = (c & 1u) ? (c >> 1) ^ 0xEDB88320u : c >> 1;
		crc_tab[i] = c;
	}
}

/* zlib's CRC-32 (reflected 0xEDB88320), continued from init as zlib.crc32(data, init) */
static uint32_t crc32_cont(uint32_t init, const uint8_t *p, uint32_t n)
{
	uint32_t c = ~init;
	while (n--)
		c = crc_tab[(c ^ *p++) & 0xFFu] ^ (c >> 8);
	return ~c;
}

/* ------------------------------------------------------------------------------------------ flash commands */
static uint8_t sr1(void)
{
	uint8_t c = F_RDSR1, r = 0xFFu;
	hal_flash_cmd(&c, 1u, &r, 1u);
	return r;
}

/* write enable, then check the latch: a part that did not take it (protected, gone) programs nothing */
static int wren(void)
{
	uint8_t c = F_WREN;
	hal_flash_cmd(&c, 1u, 0, 0u);
	return (sr1() & (SR1_WEL | SR1_WIP)) == SR1_WEL;
}

static void cmd_addr(uint8_t *c, uint8_t op, uint32_t a)
{
	c[0] = op;
	c[1] = (uint8_t)(a >> 16);
	c[2] = (uint8_t)(a >> 8);
	c[3] = (uint8_t)a;
}

static void flash_read(uint32_t a, uint8_t *d, uint32_t n)
{
	uint8_t c[4];
	cmd_addr(c, F_READ, a);
	hal_flash_cmd(c, 4u, d, n);
}

/* program n (<= the rest of a's page) bytes, wait for the flash, read them back */
static int page_program(uint32_t a, const uint8_t *d, uint32_t n)
{
	uint8_t *c = cmd_buf, *back = back_buf;
	uint32_t i, t0;
	cmd_addr(c, F_PP, a);
	for (i = 0; i < n; i++)
		c[4 + i] = d[i];
	if (!wren())
		return UPD_WEL;
	hal_flash_cmd(c, 4u + n, 0, 0u);
	u.writes++;
	t0 = hal_ticks();
	while (sr1() & SR1_WIP)
		if ((uint32_t)(hal_ticks() - t0) > T_PP_TICKS)
			return UPD_TIMEOUT;
	flash_read(a, back, n);
	for (i = 0; i < n; i++)
		if (back[i] != d[i])
			return UPD_VERIFY;
	return UPD_OK;
}

static int block_erase(uint32_t a, uint32_t now_ms)
{
	uint8_t c[4];
	cmd_addr(c, F_BE64, a);
	if (!wren())
		return UPD_WEL;
	hal_flash_cmd(c, 4u, 0, 0u);
	u.erases++;
	u.erase_ms = now_ms;
	return UPD_OK;
}

/* the flash is still erasing (or programming): 1.  Ends an ERASE when WIP clears; one past T_BE_MS ends with
 * UPD_TIMEOUT (and stays busy as long as the part says so) */
static int flash_busy(uint32_t now_ms)
{
	if (!(sr1() & SR1_WIP)) {
		if (u.erasing) {
			u.erasing = 0;
			u.last = UPD_OK;
		}
		return 0;
	}
	if (u.erasing && now_ms - u.erase_ms > T_BE_MS) {
		u.erasing = 0;
		u.last = UPD_TIMEOUT;
	}
	return 1;
}

static uint32_t flash_crc(uint32_t a, uint32_t n, uint32_t init)
{
	uint8_t *b = back_buf;
	while (n) {
		uint32_t k = n < UPD_PAGE ? n : UPD_PAGE;
		flash_read(a, b, k);
		init = crc32_cont(init, b, k);
		a += k;
		n -= k;
	}
	return init;
}

/* the FIRMWARE slot holds an image the BIOS accepts (boot.c check_image_in_flash: the length within the slot, the
 * CRC-32 over it as in the header) */
static int slot_valid(void)
{
	uint8_t h[8];
	uint32_t n, crc;
	flash_read(regions[UR_FIRMWARE].off, h, 8u);
	n = get32(h);
	crc = get32(h + 4);
	if (n < 32u || n > regions[UR_FIRMWARE].size - 8u)
		return 0;
	return flash_crc(regions[UR_FIRMWARE].off + 8u, n, 0u) == crc;
}

/* [a, a + n) inside region r (no wrap: every bound below 2^32 by far) */
static int inside(uint32_t r, uint32_t a, uint32_t n)
{
	return n <= regions[r].size && a >= regions[r].off && a - regions[r].off <= regions[r].size - n;
}

static void mark_dirty(uint32_t r)
{
	if (r == UR_FIRMWARE)
		u.dirty |= UD_FIRMWARE;
	else if (r == UR_GATEWARE)
		u.dirty |= UD_GATEWARE;
}

/* close the open region; a dirty FIRMWARE slot is checked here and stays dirty unless it is valid */
static void close_region(void)
{
	if (u.dirty & UD_FIRMWARE) {
		u.slot = (uint8_t)slot_valid();
		if (u.slot)
			u.dirty &= (uint8_t)~UD_FIRMWARE;
	}
	u.open = UR_NONE;
}

/* ------------------------------------------------------------------------------------------------- copy */
static void copy_fail(int st)
{
	u.copy = UC_IDLE;
	u.last = (uint8_t)st;
}

static void copy_step(uint32_t now_ms)
{
	uint32_t k, i;
	switch (u.copy) {
	case UC_ERASE:
		if (flash_busy(now_ms)) {
			if (now_ms - u.erase_ms > T_BE_MS)
				copy_fail(UPD_TIMEOUT);
			return;
		}
		u.copy = UC_PROG;
		/* fall through */
	case UC_PROG:
		for (k = 0; k < COPY_PAGES_PER_PASS; k++) {
			uint32_t end = u.c_block + UPD_BLOCK < u.c_len ? u.c_block + UPD_BLOCK : u.c_len;
			uint32_t n = end - u.c_done;
			int r;
			if (n == 0u) { /* this block is done: the next one, or the verify */
				if (end >= u.c_len) {
					u.copy = UC_VERIFY;
					u.c_done = 0;
					u.c_crc_src = u.c_crc_dst = 0;
					return;
				}
				u.c_block = end;
				r = block_erase(u.c_dst + u.c_block, now_ms);
				if (r != UPD_OK)
					copy_fail(r);
				else
					u.copy = UC_ERASE;
				return;
			}
			if (n > UPD_PAGE)
				n = UPD_PAGE; /* dst is block-aligned, so every piece is a whole page */
			flash_read(u.c_src + u.c_done, page_buf, n);
			for (i = 0; i < n && page_buf[i] == 0xFFu; i++)
				;
			if (i < n) { /* a page that is all 0xFF stays erased */
				r = page_program(u.c_dst + u.c_done, page_buf, n);
				if (r != UPD_OK) {
					copy_fail(r);
					return;
				}
			}
			u.c_done += n;
		}
		return;
	case UC_VERIFY: {
		uint32_t n = u.c_len - u.c_done;
		if (n > COPY_VERIFY_PER_PASS)
			n = COPY_VERIFY_PER_PASS;
		u.c_crc_src = flash_crc(u.c_src + u.c_done, n, u.c_crc_src);
		u.c_crc_dst = flash_crc(u.c_dst + u.c_done, n, u.c_crc_dst);
		u.c_done += n;
		if (u.c_done >= u.c_len) {
			u.copy = UC_IDLE;
			u.last = u.c_crc_src == u.c_crc_dst ? UPD_OK : UPD_VERIFY;
		}
		return;
	}
	default: return;
	}
}

/* ------------------------------------------------------------------------------------------------ frames */
void update_init(void)
{
	uint8_t c = F_JEDEC, id[3] = {0, 0, 0}, h[8];
	uint32_t n;
	crc_init();
	u.open = UR_NONE;
	u.last = UPD_OK;
	u.erasing = 0;
	u.copy = UC_IDLE;
	u.dirty = 0;
	u.slot = 0xFFu;
	u.last_seq = 0;
	u.jedec = 0;
	u.boot_len = 0xFFFFFFFFu;
	u.boot_crc = 0;
	u.erase_ms = u.last_ms = 0;
	u.writes = u.erases = 0;
	u.c_src = u.c_dst = u.c_len = u.c_done = u.c_block = 0;
	u.c_crc_src = u.c_crc_dst = 0;
	if (!hal_flash_present())
		return;
	hal_flash_cmd(&c, 1u, id, 3u);
	/* the board's part: a Winbond whose capacity code is the flash size (W25Q16: EF xx 15, 2^21 bytes) */
	if (id[0] != JEDEC_WINBOND || id[2] > 31u || (1u << id[2]) != GLONASS_FLASH_SIZE || !hal_flash_present())
		return;
	u.jedec = (uint32_t)id[0] << 16 | (uint32_t)id[1] << 8 | id[2];
	flash_read(regions[UR_FIRMWARE].off, h, 8u);
	n = get32(h);
	if (n >= 32u && n <= regions[UR_FIRMWARE].size - 8u) {
		u.boot_len = n;
		u.boot_crc = get32(h + 4);
	}
}

int update_active(void) { return u.open != UR_NONE || u.copy != UC_IDLE || u.erasing || u.dirty; }

int update_poll(uint32_t now_ms)
{
	if (u.jedec == 0u)
		return 0;
	if (u.copy != UC_IDLE) {
		u.last_ms = now_ms;
		copy_step(now_ms);
		return 1;
	}
	if (u.erasing) {
		(void)flash_busy(now_ms); /* ends the erase even if the host never asks again */
		return 0;
	}
	if (u.open != UR_NONE && now_ms - u.last_ms > UPD_IDLE_CLOSE_MS) {
		close_region();
		return 1;
	}
	return 0;
}

static void reply(uint8_t op, uint32_t seq, uint8_t st, const uint8_t *d, uint32_t n)
{
	uint8_t r[PROTO_MAX_PAYLOAD];
	uint32_t i;
	if (n > sizeof r - 4u)
		n = sizeof r - 4u;
	r[0] = op;
	r[1] = (uint8_t)seq;
	r[2] = (uint8_t)(seq >> 8);
	r[3] = st;
	for (i = 0; i < n; i++)
		r[4 + i] = d[i];
	proto_send(PT_UPDATE_REP, r, (uint16_t)(4u + n));
}

void update_frame(const uint8_t *p, uint32_t n, uint32_t now_ms)
{
	uint8_t op, d[PROTO_MAX_PAYLOAD - 4];
	uint32_t seq, a, len, i;
	int st = UPD_OK;
	uint32_t nd = 0;
	if (n < 3u)
		return; /* no seq to answer with */
	op = p[0];
	seq = get16(p + 1);
	p += 3;
	n -= 3u;
	u.last_ms = now_ms;
	if (!hal_flash_present() || u.jedec == 0u) {
		reply(op, seq, UPD_NO_FLASH, 0, 0u);
		return;
	}
	if (u.erasing)
		(void)flash_busy(now_ms);
	switch (op) {
	case UOP_INFO:
		d[0] = (uint8_t)UPD_SVC_VERSION;
		d[1] = (uint8_t)(UF_MASTER | (u.erasing || u.copy != UC_IDLE ? UF_BUSY : 0u) |
		                 (u.open != UR_NONE ? UF_OPEN : 0u) | (u.copy != UC_IDLE ? UF_COPY : 0u) |
		                 (u.dirty & UD_FIRMWARE ? UF_DIRTY_FW : 0u) | (u.dirty & UD_GATEWARE ? UF_DIRTY_GW : 0u) |
		                 (update_active() ? UF_HELD : 0u));
		d[2] = u.open;
		d[3] = (uint8_t)UPD_CHUNK_MAX;
		d[4] = (uint8_t)(UPD_CHUNK_MAX >> 8);
		put32(d + 5, u.jedec);
		put32(d + 9, GLONASS_FLASH_SIZE);
		d[13] = UR_N;
		for (i = 0; i < UR_N; i++) {
			put32(d + 14 + 8u * i, regions[i].off);
			put32(d + 18 + 8u * i, regions[i].size);
		}
		put32(d + 38, u.boot_len);
		put32(d + 42, u.boot_crc);
		nd = 46u;
		break;
	case UOP_OPEN:
		if (n < 5u) {
			st = UPD_BAD_ARG;
			break;
		}
		if (u.copy != UC_IDLE) {
			st = UPD_BUSY;
			break;
		}
		a = p[0];
		if (a >= UR_N || get32(p + 1) != regions[a].key) {
			st = UPD_KEY;
			break;
		}
		u.open = (uint8_t)a;
		break;
	case UOP_CLOSE:
		if (u.copy != UC_IDLE || u.erasing || (sr1() & SR1_WIP)) {
			st = UPD_BUSY;
			break;
		}
		close_region();
		d[0] = u.dirty;
		d[1] = u.slot;
		nd = 2u;
		break;
	case UOP_STATUS: {
		uint8_t s = sr1(); /* after flash_busy above, so 'busy' and 'last' agree */
		d[0] = (uint8_t)((s & SR1_WIP) || u.erasing || u.copy != UC_IDLE);
		d[1] = s;
		d[2] = u.last;
		d[3] = u.copy;
		put32(d + 4, u.c_done);
		put32(d + 8, u.c_len);
		put32(d + 12, u.writes);
		put32(d + 16, u.erases);
		d[20] = (uint8_t)u.last_seq;
		d[21] = (uint8_t)(u.last_seq >> 8);
		d[22] = u.dirty;
		d[23] = u.slot;
		nd = 24u;
		break;
	}
	case UOP_ERASE:
	case UOP_WRITE:
	case UOP_COPY:
		if (u.open == UR_NONE) {
			st = UPD_NOT_OPEN;
			break;
		}
		/* fall through */
	case UOP_CRC:
	case UOP_READ:
		if (u.copy != UC_IDLE || u.erasing || (sr1() & SR1_WIP)) {
			st = UPD_BUSY;
			break;
		}
		if (n < 4u) {
			st = UPD_BAD_ARG;
			break;
		}
		a = get32(p);
		if (op == UOP_ERASE) {
			if (a % UPD_BLOCK)
				st = UPD_BAD_ARG;
			else if (!inside(u.open, a, UPD_BLOCK))
				st = UPD_RANGE;
			else {
				mark_dirty(u.open);
				st = block_erase(a, now_ms);
				if (st == UPD_OK) {
					u.erasing = 1;
					u.last = UPD_BUSY;
					u.last_seq = (uint16_t)seq;
				}
			}
		} else if (op == UOP_WRITE) {
			len = n - 4u;
			if (len == 0u || len > UPD_CHUNK_MAX)
				st = UPD_BAD_ARG;
			else if (!inside(u.open, a, len))
				st = UPD_RANGE;
			else {
				const uint8_t *src = p + 4;
				mark_dirty(u.open);
				while (len && st == UPD_OK) {
					uint32_t k = UPD_PAGE - (a % UPD_PAGE);
					if (k > len)
						k = len;
					st = page_program(a, src, k);
					a += k;
					src += k;
					len -= k;
				}
			}
		} else if (op == UOP_CRC) {
			if (n < 12u || (len = get32(p + 4)) == 0u || len > UPD_CRC_MAX)
				st = UPD_BAD_ARG;
			else if (a > GLONASS_FLASH_SIZE - len)
				st = UPD_RANGE;
			else {
				put32(d, flash_crc(a, len, get32(p + 8)));
				nd = 4u;
			}
		} else if (op == UOP_READ) {
			if (n < 5u || (len = p[4]) == 0u || len > UPD_READ_MAX)
				st = UPD_BAD_ARG;
			else if (a > GLONASS_FLASH_SIZE - len)
				st = UPD_RANGE;
			else {
				flash_read(a, d, len);
				nd = len;
			}
		} else { /* COPY */
			uint32_t dst;
			if (n < 12u || (len = get32(p + 8)) == 0u || (dst = get32(p + 4)) % UPD_BLOCK)
				st = UPD_BAD_ARG;
			else if (u.open == UR_STAGING || !inside(UR_STAGING, a, len) || !inside(u.open, dst, len))
				st = UPD_RANGE;
			else {
				mark_dirty(u.open);
				st = block_erase(dst, now_ms);
				if (st == UPD_OK) {
					u.c_src = a;
					u.c_dst = dst;
					u.c_len = len;
					u.c_done = u.c_block = 0;
					u.copy = UC_ERASE;
					u.last = UPD_BUSY;
					u.last_seq = (uint16_t)seq;
				}
			}
		}
		break;
	default: st = UPD_BAD_OP; break;
	}
	reply(op, seq, (uint8_t)st, d, nd);
}

#else /* !GNSS_FLASH_UPDATE: the XIP SoCs, harness builds -- no service, and no block RAM spent on one */

void update_init(void) {}
int update_active(void) { return 0; }
int update_poll(uint32_t now_ms)
{
	(void)now_ms;
	return 0;
}
void update_frame(const uint8_t *p, uint32_t n, uint32_t now_ms)
{
	uint8_t r[4];
	(void)now_ms;
	if (n < 3u)
		return;
	r[0] = p[0];
	r[1] = p[1];
	r[2] = p[2];
	r[3] = UPD_NO_FLASH;
	proto_send(PT_UPDATE_REP, r, 4u);
}

#endif
