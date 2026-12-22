/* engine_msg.h -- the position engine's messages on the link's engine channel (docs/MCU_LINK.md "Two channels"):
 * the receiver firmware (the FPGA) and the engine (the STM32) exchange one epoch as engine.h's three calls.
 *
 * Framing, as the binary host protocol's (firmware/gnss/proto.h), with longer payloads:
 *     A5 5A | type u8 | length u16 LE | payload | CRC-16/CCITT-FALSE u16 LE over type + length + payload
 * Payloads are little-endian, packed field by field (no struct images), doubles as their IEEE-754 bits: the engine
 * gets exactly the numbers the receiver formed, so its results equal a local engine's bit for bit.
 *
 * receiver -> engine                                   engine -> receiver
 *   HELLO    version, role                               HELLO   version, role
 *   RESET    a new stream (engine_reset)                 REQ     the clock filter's measurement (engine_req_t)
 *   CFG      a register write the engine owns (id, value)  OUT    the epoch's summary, the receiver clock and the
 *   EPH      a channel's ephemeris (or "none"; its propagator          engine's registers (em_out_t)
 *            restarts with every EPH); never dropped: it waits   CFG   a setting the engine holds (below)
 *            for room and goes before the next EPOCH
 *   EPOCH    the epoch: sample, uptime, observations and their channels, the tracked-channel view
 *   VERDICT  the clock filter's verdict and UTC label (engine_verdict_t), and the ZDA rule's answer
 * An epoch: EPOCH -> REQ -> VERDICT -> OUT, then the engine writes the position sentences.
 *
 * Who restarted (the two sides restart apart: the FPGA's CPU with register REBOOT, SW1 or a CHIPEN cycle, the STM32
 * with its own reset):
 *   - the engine: it says HELLO, and the receiver sends everything the engine keeps again -- RESET, the settings as
 *     CFG, every channel's EPH (fix.c eng_sync).  The receiver's registers are the truth.
 *   - the receiver: it says HELLO with role EM_ROLE_RECEIVER_BOOT.  An engine that has had the receiver's settings
 *     before answers with those it holds, as engine -> receiver CFG messages (EM_E_CFG: NMEA_CFG, ALT_HOLD,
 *     TIME_SRC_CFG, NAV_MODEL), and then with its HELLO.  The receiver takes them for its registers -- except one
 *     that was written since it started -- and its eng_sync after the HELLO sends them back with the rest.  So what
 *     was written to the engine outlives a restart of the FPGA's CPU alone; the held position stays in the engine
 *     untouched and is read from its OUT.  An engine that has had no settings yet (both just started) answers with
 *     its HELLO alone and gets the receiver's.
 *   - a receiver that does not take the engine's settings (GNSS_ENGINE 2, shadow: its own engine is the reference)
 *     says HELLO with EM_ROLE_RECEIVER, and gets the engine's HELLO alone.
 * Version 2: EM_ROLE_RECEIVER_BOOT and EM_E_CFG, and OUT's t_pvt / t_report in microseconds (version 1:
 * the engine's own tick counts).  Either side skips what it does not know, and neither checks the version. */
#ifndef GLONASS_ENGINE_MSG_H
#define GLONASS_ENGINE_MSG_H

#include <stdint.h>

#include "engine.h"

#define EM_VERSION 2u
#define EM_MAX_PAYLOAD 512u
#define EM_OVERHEAD 7u     /* A5 5A, type, length, CRC */
#ifndef ENGINE_MAX_OBS
#define ENGINE_MAX_OBS 10  /* = GNSS_MAX_CH (firmware/gnss/fix.c checks) */
#endif
/* payload sizes of the receiver's messages (its send queue keeps room for them; the selftest checks) */
#define EM_EPH_LEN 153u                                  /* one channel's ephemeris */
#define EM_EPOCH_MAX (18u + 46u * ENGINE_MAX_OBS)         /* 36 B per measurement, 10 per satellite in view */
#define EM_VERDICT_LEN 12u

enum {
	EM_HELLO = 0x01, EM_RESET = 0x02, EM_CFG = 0x03, EM_EPH = 0x04, EM_EPOCH = 0x05, EM_VERDICT = 0x06,
	EM_E_HELLO = 0x81, EM_REQ = 0x82, EM_OUT = 0x83,
	EM_E_KF = 0x84, /* the navigation filter's status after each OUT (a receiver that does not know it skips it) */
	EM_E_CFG = 0x85, /* a setting the engine holds (id and value as CFG), before the HELLO that answers a receiver
	                    that has just started (a receiver that does not know it skips it) */
};
/* HELLO's role.  EM_ROLE_RECEIVER_BOOT: a receiver that has just started and takes the engine's settings (an engine
 * that does not know the role answers it as EM_ROLE_RECEIVER: with its HELLO alone) */
enum { EM_ROLE_RECEIVER = 0, EM_ROLE_ENGINE = 1, EM_ROLE_RECEIVER_BOOT = 2 };

/* CFG ids: MODE (the receiver's GNSS_ENGINE: 1 the engine writes the position sentences, 2 shadow: it only
 * answers), then the register numbers (firmware/gnss/proto.h PR_*) the engine owns */
enum {
	EM_CFG_MODE = 0x01,
	EM_CFG_NMEA = 0x45, EM_CFG_ALT_HOLD = 0x59, EM_CFG_POS_LAT = 0x64, EM_CFG_POS_LON = 0x65, EM_CFG_POS_HGT = 0x66,
	EM_CFG_POS_SIGMA = 0x67, EM_CFG_POS_STATE = 0x68, EM_CFG_TIME_SRC_CFG = 0x69,
	EM_CFG_NAV_MODEL = 0x75, /* (an engine that does not know it counts a bad message and goes on) */
};

typedef struct {
	uint64_t n64;
	uint32_t ms;               /* the receiver's uptime at the epoch (the engine's engine_hook_ms) */
	uint32_t dbg_reserve;      /* the receiver's epoch-output bound (engine_hook_dbg_reserve) */
	uint8_t n_obs, n_view;
	uint8_t obs_ch[ENGINE_MAX_OBS];
	pvt_obs_t obs[ENGINE_MAX_OBS];
	nav_report_sat_t view[ENGINE_MAX_OBS];
} em_epoch_t;

typedef struct {
	engine_verdict_t v;
	uint8_t zda_ok;
} em_verdict_t;

/* what the receiver mirrors of the engine (its registers between epochs, fix_coarse_rx_time).  out.t_pvt and
 * out.t_report travel in microseconds: the engine measures them with its own clock, which is not the receiver's. */
typedef struct {
	engine_out_t out;
	pvt_rx_clock_t clk;
	int32_t alt_hold;
	int32_t hold_reg[3];       /* engine_hold_reg 0..2 */
	uint32_t hold_sigma, hold_state, hold_cfg, time_only_count;
	uint32_t xcheck_s;         /* the time source register's cross-check second (valid with have_xcheck) */
	uint32_t dbg_skipped;
	uint8_t have_xcheck;
} em_out_t;

/* framing: the frame of one message into out (EM_OVERHEAD + n bytes), returns its length (0: n too long) */
uint32_t em_frame(uint8_t type, const uint8_t *payload, uint32_t n, uint8_t *out);
uint16_t em_crc16(const uint8_t *p, uint32_t n, uint16_t crc);

/* a streaming parser: em_feed returns 1 when a whole, CRC-checked message is in (type, len, buf) */
typedef struct {
	uint8_t st, type;
	uint16_t len, got;
	uint8_t buf[EM_MAX_PAYLOAD + 2];
	uint32_t bad_crc, too_long;
} em_parser_t;
void em_parser_init(em_parser_t *p);
int em_feed(em_parser_t *p, uint8_t b);

/* payloads: em_put_* return the length written (<= EM_MAX_PAYLOAD), em_get_* 0 or -1 (wrong length / bad field) */
uint32_t em_put_hello(uint8_t *p, uint8_t role);
int em_get_hello(const uint8_t *p, uint32_t n, uint8_t *version, uint8_t *role);
uint32_t em_put_cfg(uint8_t *p, uint8_t id, uint32_t value);
int em_get_cfg(const uint8_t *p, uint32_t n, uint8_t *id, uint32_t *value);
uint32_t em_put_eph(uint8_t *p, uint8_t ch, const glo_eph_t *e); /* e NULL: the channel has none */
int em_get_eph(const uint8_t *p, uint32_t n, uint8_t *ch, uint8_t *valid, glo_eph_t *e);
uint32_t em_put_epoch(uint8_t *p, const em_epoch_t *e);
int em_get_epoch(const uint8_t *p, uint32_t n, em_epoch_t *e);
uint32_t em_put_req(uint8_t *p, const engine_req_t *r);
int em_get_req(const uint8_t *p, uint32_t n, engine_req_t *r);
uint32_t em_put_verdict(uint8_t *p, const em_verdict_t *v);
int em_get_verdict(const uint8_t *p, uint32_t n, em_verdict_t *v);
uint32_t em_put_out(uint8_t *p, const em_out_t *o);
int em_get_out(const uint8_t *p, uint32_t n, em_out_t *o);
#define EM_KF_LEN 8u
uint32_t em_put_kf(uint8_t *p, uint32_t nav_model, uint32_t kf_status); /* engine.h engine_nav_model / _kf_status */
int em_get_kf(const uint8_t *p, uint32_t n, uint32_t *nav_model, uint32_t *kf_status);

#endif
