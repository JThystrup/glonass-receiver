/* engine_port.h -- the position engine on the STM32 (firmware/lib/engine).
 *
 * The receiver firmware on the FPGA forms the measurements and runs the clock filter; this side keeps the engine's
 * state, solves, and writes the position sentences (docs/MCU_LINK.md "Two channels", engine_msg.h).  No hardware
 * access: bytes from the link's engine channel go in through engine_port_feed, the engine's messages wait for the
 * link in a queue (engine_port_take), its sentences for the USB port in another (engine_port_nmea_read).  The same
 * source is compiled for the STM32 (src/main.c) and for the host (firmware/stm32/host: the co-simulation with the
 * receiver firmware's host build).
 *
 * The engine's platform hooks come from the receiver's messages: the uptime and the tracked-channel view from the
 * epoch's EPOCH, NMEA_CFG and the engine's registers from CFG, the ZDA rule's answer from VERDICT, each channel's
 * ephemeris from EPH (its propagator restarts with every EPH, as the receiver's does).  CFG 0x01 (MODE) is the
 * receiver's GNSS_ENGINE: 1 = the sentences go to the USB port, 2 (shadow) = the receiver writes its own, these are
 * counted and dropped. */
#ifndef STM32_ENGINE_PORT_H
#define STM32_ENGINE_PORT_H

#include <stdint.h>

#define ENGINE_PORT_CHANNELS 16u  /* receiver channels the ephemeris store keeps (GNSS_MAX_CH = 10) */

void engine_port_init(void);
void engine_port_feed(const uint8_t *p, uint32_t n);   /* bytes from the engine channel */
uint32_t engine_port_take(uint8_t *out, uint32_t cap); /* engine -> receiver bytes, at most cap */
uint32_t engine_port_take_used(void);
uint32_t engine_port_nmea_used(void);                  /* whole sentences only */
uint32_t engine_port_nmea_read(uint8_t *out, uint32_t cap);
void engine_port_nmea_drop(void);                      /* no host on the USB port: forget them */
/* The main loop: the settings the engine holds (NMEA_CFG, ALT_HOLD_CM, TIME_SRC_CFG, NAV_MODEL, a written held
 * position) go to the flash once they have stood unchanged ENGINE_SETTINGS_SETTLE_MS; engine_port_init puts the kept
 * ones back (src/settings.h). */
void engine_port_poll(uint32_t now_ms);

/* The last finished epoch, for the e-ink status display (src/display.c); refreshed by each VERDICT. */
typedef struct {
	uint32_t seq;              /* epochs finished (0: none yet) */
	uint32_t rx_ms;            /* the receiver's uptime at the epoch */
	int32_t lat_e7, lon_e7, alt_msl_cm; /* the epoch's NMEA record: a fix, the filter coasting or the held position */
	uint32_t fixes;
	uint32_t kf_status;        /* engine_kf_status(): sigma_h dm | restarts << 16 | quality << 24 | model << 28 */
	uint32_t utc_cs;           /* has_utc: UTC, centiseconds of day */
	uint16_t pdop_x100, year;
	uint8_t valid, fix_type;   /* engine_out_t: a position fix (not coasting, not time-only); GSA 1 / 2 / 3 */
	uint8_t n_used, ts, ts_n;  /* the satellites of the epoch's fix (the filter's when the record is its own, else the
	                              snapshot solver's last solve); TS_* and the time-only solution's satellites */
	uint8_t n_view, n_tracked, cn0_max; /* channels with a slot, those tracked, the best C/N0 (dB-Hz) */
	uint8_t has_utc, has_date, month, day;
} engine_port_view_t;
const engine_port_view_t *engine_port_view(void);

enum { EP_EPOCHS = 0, EP_MSGS_IN, EP_BAD_CRC, EP_BAD_MSG, EP_NMEA_DROPPED, EP_TX_DROPPED, EP_SOLVE_CYC_MAX, EP_MODE,
       EP_NCOUNTERS };
uint32_t engine_port_counter(int which);
/* the free-running cycle counter the solve time is measured with (src/clock.c clock_cycles; on the host none, or a
 * test's: host/engine_dll.c), and its rate in cycles a second: the times in OUT go out in microseconds */
uint32_t engine_port_cycles(void);
uint32_t engine_port_cycle_hz(void);

#endif
