/* update.h -- rewriting the SPI configuration flash from the running firmware: the carrier's update path
 * (scripts/carrier_update.py; docs/guides/updating-the-receiver.md).
 *
 * The carrier's SDRAM SoC (soc.py --main-ram sdram) runs the firmware from the SDRAM and reads the flash only while
 * the BIOS boots.  Built with a LiteSPI master beside the memory-mapped port (soc.py --flash-master, the default for
 * its live builds; soc.h GLONASS_FLASH_MASTER), it lets this firmware erase, program and read the flash while the
 * receiver keeps running.  The next boot (register REBOOT 0x1F: the BIOS copies the firmware slot again) or the next
 * power-up (the bitstream) takes what was written.  Live builds only: a harness build streams its scenario from the
 * flash through the memory-mapped port in an interrupt, which would wait behind (and then read garbage past) a held
 * chip select.
 *
 * Only the flash master is used (no memory-mapped read at run time, so no D-cache question), and only these
 * commands: 9F JEDEC ID, 05 status 1, 06 write enable, 02 page program, D8 64 KiB block erase, 03 read.  Never a
 * status-register write, a chip erase or a security-register command.  The part must answer as a Winbond whose
 * capacity is the board's (soc.h GLONASS_FLASH_SIZE), and every write enable is checked (WEL) before the command.
 *
 * Regions (offsets from soc.h, the board's flash map in glonass/boards.py; the host build uses the carrier's):
 *   0 FIRMWARE  the firmware slot the BIOS boots (<u32 len><u32 crc32><image>, memmap.flash_image)  key 'FWUP'
 *   1 STAGING   the scenario region, unused by a live build: room for images before they are copied  key 'STAG'
 *   2 GATEWARE  the bitstream and the BIOS (0 up to the firmware slot): a bad write here leaves a board  key 'GATE'
 *               that only the JTAG header J2 brings back
 * Erasing or programming needs the region OPEN with its key (one at a time; OPEN switches); reading and CRCs work
 * anywhere in the flash.
 *
 * The reset interlock.  Anything that restarts this CPU while the flash is half-written is dangerous: the BIOS would
 * boot a broken slot, or (after a gateware write, before the power cycle) run a new BIOS on the old SoC.  So
 * update_active() is true while a region is open, an erase or a copy runs, or a region is DIRTY: FIRMWARE from its
 * first erase / write / copy until a CLOSE finds the slot valid (a header and a CRC the BIOS accepts), GATEWARE from
 * its first erase / write / copy until the next power-up (nothing here can check a bitstream).  While it is true the
 * no-signal CHIPEN rule sends the words instead of cycling (gnss.c), and REBOOT (0x1F) and the CHIPEN cycle register
 * (0x77) are refused (proto.c).  Only the link's reset request (a USB break, docs/MCU_LINK.md) and the CLKOUT
 * watchdog still reset the CPU.  A session with no update frame for UPD_IDLE_CLOSE_MS closes itself (after a running
 * erase ends) -- with the same check, so a host that vanished mid-write leaves the resets held, not released.
 *
 * Frames (proto.h): PT_UPDATE 0x30, payload: op u8, seq u16, then the op's arguments; every request is answered with
 * PT_UPDATE_REP 0xB0: op u8, seq u16 (echoed), status u8 (UPD_*), then the op's data.  All values little-endian,
 * addresses absolute flash offsets.
 *   0x00 INFO    -> svc u8 (UPD_SVC_VERSION), flags u8 (bit 0 flash master, bit 1 busy, bit 2 a region open, bit 3 copy
 *                   running, bit 4 FIRMWARE dirty, bit 5 GATEWARE dirty, bit 6 resets held = update_active), open u8
 *                   (region or 0xFF), chunk u16 (UPD_CHUNK_MAX), jedec u32, flash size u32, regions u8 (3), offset u32
 *                   + size u32 per region, boot_len u32 + boot_crc u32 (the slot's header when this firmware started:
 *                   the image the BIOS booted; boot_len 0xFFFFFFFF if the header was not a valid one)
 *   0x01 OPEN    region u8, key u32 (refused while a copy runs)
 *   0x02 CLOSE   -> dirty u8 (bits as INFO's 4..5 >> 4), slot u8 (0 invalid, 1 valid, 0xFF never checked); BUSY while
 *                   the flash is busy or a copy runs.  Checks the FIRMWARE slot when it is dirty (~1 us a byte)
 *   0x03 ERASE   addr u32: the 64 KiB block at addr (aligned, inside the open region); returns once started; STATUS
 *                says when the flash is ready again and its result ('last', 'last_seq' = this request's seq)
 *   0x04 WRITE   addr u32, 1..UPD_CHUNK_MAX bytes (inside the open region, erased first by the host): programmed page
 *                by page and read back; UPD_VERIFY if what was read differs
 *   0x05 CRC     addr u32, len u32 (1..UPD_CRC_MAX), init u32 -> crc u32: zlib.crc32(flash[addr:addr+len], init)
 *   0x06 READ    addr u32, len u8 (1..UPD_READ_MAX) -> the bytes
 *   0x07 STATUS  -> busy u8, sr1 u8, last u8 (the result of the last ERASE / COPY), copy u8 (0 idle, 1 erasing, 2
 *                   programming, 3 verifying), copy_done u32, copy_len u32, writes u32 (pages programmed since boot),
 *                   erases u32 (blocks erased since boot), last_seq u16 (the seq of the ERASE / COPY 'last' belongs
 *                   to), dirty u8, slot u8 (as CLOSE's)
 *   0x08 COPY    src u32, dst u32, len u32: src inside STAGING, dst a 64 KiB boundary inside the open region (not
 *                STAGING); erases the blocks under [dst, dst + len), programs them from src (pages that are all 0xFF
 *                stay erased) and compares the two CRCs, all in the background (update_poll); STATUS shows the
 *                progress, its 'last' the result (UPD_OK / UPD_VERIFY / UPD_TIMEOUT / UPD_WEL).  The host's link may
 *                drop meanwhile: the copy does not need it.
 * Builds without the master (every XIP SoC, harness builds, an SDRAM SoC built --no-flash-master) answer every op
 * with UPD_NO_FLASH and no data, INFO included; firmware older than this service ignores PT_UPDATE. */
#ifndef GNSS_UPDATE_H
#define GNSS_UPDATE_H

#include <stdint.h>

#define UPD_SVC_VERSION 1u
#define UPD_CHUNK_MAX 256u   /* WRITE payload */
#define UPD_READ_MAX 56u     /* READ reply data (the reply frame <= PROTO_MAX_PAYLOAD 64) */
#define UPD_CRC_MAX 0x4000u  /* CRC bytes per request: ~20 ms of master reads (~1 us a byte) in one main-loop pass */
#define UPD_BLOCK 0x10000u   /* the 64 KiB erase block */
#define UPD_PAGE 256u
#define UPD_IDLE_CLOSE_MS 120000u

enum { UR_FIRMWARE = 0, UR_STAGING = 1, UR_GATEWARE = 2, UR_N = 3, UR_NONE = 0xFF };

#define UK_FIRMWARE 0x46575550u /* 'FWUP' */
#define UK_STAGING 0x53544147u  /* 'STAG' */
#define UK_GATEWARE 0x47415445u /* 'GATE' */

/* INFO flags */
#define UF_MASTER 0x01u
#define UF_BUSY 0x02u
#define UF_OPEN 0x04u
#define UF_COPY 0x08u
#define UF_DIRTY_FW 0x10u
#define UF_DIRTY_GW 0x20u
#define UF_HELD 0x40u

/* dirty bits (STATUS, CLOSE) */
#define UD_FIRMWARE 0x01u
#define UD_GATEWARE 0x02u

enum {
	UOP_INFO = 0x00,
	UOP_OPEN = 0x01,
	UOP_CLOSE = 0x02,
	UOP_ERASE = 0x03,
	UOP_WRITE = 0x04,
	UOP_CRC = 0x05,
	UOP_READ = 0x06,
	UOP_STATUS = 0x07,
	UOP_COPY = 0x08,
};

enum {
	UPD_OK = 0,
	UPD_BUSY = 1,     /* the flash is erasing / a copy runs: ask again */
	UPD_BAD_OP = 2,
	UPD_BAD_ARG = 3,  /* a length or an alignment */
	UPD_RANGE = 4,    /* outside the open region (erase / write / copy destination), staging (copy source), the flash */
	UPD_NOT_OPEN = 5, /* erase / write / copy with no region open */
	UPD_KEY = 6,      /* OPEN: unknown region or wrong key */
	UPD_VERIFY = 7,   /* what was read back differs */
	UPD_NO_FLASH = 8, /* no flash master in this SoC, or the flash did not answer as the board's part */
	UPD_TIMEOUT = 9,  /* the flash stayed busy past its data-sheet maximum */
	UPD_WEL = 10,     /* the flash did not set its write-enable latch: nothing was erased or programmed */
};

enum { UC_IDLE = 0, UC_ERASE = 1, UC_PROG = 2, UC_VERIFY = 3 };

void update_init(void);
/* one request (PT_UPDATE payload p[0..n)); the reply goes out through proto_send */
void update_frame(const uint8_t *p, uint32_t n, uint32_t now_ms);
/* main loop: an erase's end, a background COPY's next step, the idle close */
int update_poll(uint32_t now_ms);
/* the reset interlock (above): no CHIPEN cycle, no REBOOT while true */
int update_active(void);

#endif
