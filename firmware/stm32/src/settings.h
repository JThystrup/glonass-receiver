/* settings.h -- the engine's settings kept in the STM32's flash, so they outlive a power cycle.
 *
 * Without this every setting would live in RAM on both sides: a power cycle of the board (the host's USB port reset, a
 * reboot of the Raspberry Pi it hangs off) would leave the receiver with no held height, no held position, and the
 * default NAV_MODEL / NMEA_CFG / TIME_SRC_CFG.  On a limited sky a fix needs the held height: the first board once
 * went 9 days without a fix until the host wrote ALT_HOLD_CM again.
 *
 * What is kept: NMEA_CFG 0x45, ALT_HOLD_CM 0x59, TIME_SRC_CFG 0x69, NAV_MODEL 0x75, and a held position written over
 * the registers (POS_LAT_E7 / POS_LON_E7 / POS_HGT_CM / POS_SIGMA_CM 0x64-0x67) while the receiver has not refused it.
 * A position learned by the survey is not kept: the receiver may have moved, and the survey learns it again.
 *
 * engine_port.c saves the settings once they have stood unchanged for ENGINE_SETTINGS_SETTLE_MS, and puts the kept
 * ones into the engine at its start; the engine then answers a starting receiver with them (engine_msg.h, version 2),
 * so the receiver's registers read them too.  A register written since the receiver started still wins.
 *
 * The flash: the last two 2 KB pages of bank 2 (0x0807F000, 0x0807F800; the linker script keeps the program out of
 * them).  Records of 48 bytes are appended to one page; when it is full the other is erased and takes the next.  The
 * newest record (the highest sequence number, with a good CRC) is the one in force, so a power cut while a record or an
 * erase is being written leaves the previous record.  The page erase runs in the background (settings_poll); the
 * program runs from bank 1 meanwhile (dual-bank mode, read-while-write).  A double word whose programming was cut off
 * can fail the flash's ECC on reading: the read is caught (src/settings_flash.c, the NMI) and the record skipped.
 * A part in single-bank mode (option bit DBANK 0) keeps nothing (sf_usable). */
#ifndef STM32_SETTINGS_H
#define STM32_SETTINGS_H

#include <stdint.h>

typedef struct {
	uint32_t nmea_cfg;     /* NMEA_CFG */
	int32_t alt_hold;      /* ALT_HOLD_CM (ENGINE_ALT_HOLD_NONE: none) */
	uint32_t hold_cfg;     /* TIME_SRC_CFG */
	uint32_t nav_model;    /* NAV_MODEL */
	int32_t pos[3];        /* a written held position: lat 1e-7 deg, lon 1e-7 deg, height cm (when pos_sigma is set) */
	uint32_t pos_sigma;    /* its 1-sigma, cm (HOLD_SIGMA_NONE: no position kept) */
} settings_t;

#define SETTINGS_PAGE 2048u  /* bytes; two pages */
#define SETTINGS_RECORD 48u  /* bytes: magic, sequence, settings_t (8 words), a spare word, CRC-32 */
#define SETTINGS_SLOTS (SETTINGS_PAGE / SETTINGS_RECORD)

/* At the start: the newest kept settings into *s.  0: none kept (an empty or unusable area). */
int settings_load(settings_t *s);
/* Keep *s (nothing to do when the newest record holds it already).  Returns at once: the record goes out in
 * settings_poll, after a page erase when the page is full.  A newer call before then replaces it. */
void settings_save(const settings_t *s);
void settings_poll(void);   /* the main loop: the erase in flight, then the waiting record */
int settings_pending(void); /* a record waits to be written */

/* counters (the status block): records written, failed writes, ECC errors met while reading, erases */
enum { SET_WRITES = 0, SET_ERRORS, SET_ECC, SET_ERASES, SET_NCOUNTERS };
uint32_t settings_counter(int which);

/* ---- the flash under it: src/settings_flash.c on the STM32, host/engine_dll.c on the host ----------------- */
int sf_usable(void);                           /* 0: no area (single-bank flash); 1: settings_load reads it now */
void sf_scan_done(void);                       /* settings_load has read it (src/settings_flash.c: a reset in between
                                                  erases the area at the next start) */
int sf_read(uint32_t off, uint32_t *w);        /* the word at byte offset off of the area; -1: an ECC error */
void sf_erase_start(uint32_t page);            /* page 0 or 1, in the background */
int sf_busy(void);                             /* an erase in flight */
int sf_program(uint32_t off, const uint32_t w[2]); /* one double word (off 8-aligned, erased before); -1: failed */

#endif
