/* proto.h -- binary host protocol of the receiver firmware (same UART as the NMEA output).
 *
 * Frames (glonass/host_proto.py is the reference codec; docs/firmware/registers.md the same map for people):
 *     A5 5A | type u8 | length u16 LE | payload | CRC-16/CCITT-FALSE u16 LE over type+length+payload
 * A host that sends nothing only sees NMEA text; replies are queued as whole frames between NMEA
 * sentences.  Bytes outside a frame are ignored; a frame stalls out after 10 ms between bytes (a byte
 * takes 87 us at 115200).  The UART runs at GNSS_UART_BAUD (gnss_cfg.h, 115200) from boot on, the BIOS
 * before it at the SoC's reset baud (GLONASS_UART_BAUD: 115200 too on the carrier).
 *
 *   0x01 ID request            -> 0x81 "GLONASS-L1 carrier fw v3.0 GNSS" (+ " harness" / " live"); the board
 *                              name is the SoC's (soc.h GLONASS_BOARD_ID_TAG, below)
 *   0x02 register write        (addr u8, value u32 LE), no reply
 *   0x03 register read         (addr u8) -> 0x83 (addr u8, value u32 LE)
 *   0x20 scenario control      (op u8: 0 status, 1 start = restart playback + cold start, 2 stop)
 *                              -> 0xA0 scenario status (layout below)
 *   0x21 receiver status       -> 0xA1 receiver status (layout below)
 *   0x30 flash update          -> 0xB0 (update.h: the SDRAM builds, GNSS_FLASH_UPDATE; others ignore it)
 *
 * 0xA0 payload (40 bytes, LE): op u8, player state u8 (player.h PL_*), player error i8, n_ch u8,
 *   sample u32 (low 32 bits of the stream position), n_samples u32, next_record u32, n_records u32,
 *   min_lead i32 (samples), max_gap u32 (samples between two refills), late_pushes u32,
 *   vfe_sticky u32 (VFE STATUS bits 3..7 seen), underflow u32 (per-channel SYM_UFL seen).
 * 0xA1 payload (32 bytes, LE): mode u8, tracked u8, used u8, valid u8, fixes u32, lat_e7 i32,
 *   lon_e7 i32, alt_msl_cm i32, health u32, cpu_permille u32, uptime_s u32.
 *
 * Registers (u8 address, u32):
 *   0x00 ID (0x474C0300)   0x07 UPTIME_S   0x08..0x0C MAX2769B CONF1..FDIV (as programmed)
 *   0x1B UART_BAUD (r: the live baud, 115200; writes ignored)   0x1C BUILD_ID   0x1D BUILD_FLAGS
 *   0x1E PARK (w PARK_MAGIC)
 *   0x1F REBOOT (w REBOOT_MAGIC; refused while the flash update service holds resets, update.h "reset interlock")
 *   0x40 MODE (GM_*)  0x41 TRACKED  0x42 FIXES  0x43 CPU_PERMILLE  0x44 HEALTH (w: clear bits)
 *   0x45 NMEA_CFG (rw, nmea_out.h)  0x46 SAMPLE_LO  0x47 SAMPLE_HI  0x48 SCN_STATE (w: SCN_* op)
 *   0x49 SCN_NEXT_RECORD  0x4A ISR_MAX_US (w: reset)  0x4B TTFF_MS (first fix sample - stream
 *   start, ms; 0 = none)  0x4C LAT_E7  0x4D LON_E7  0x4E ALT_MSL_CM  0x4F BOOT_FLAGS  0x50 ACQ_CAND
 *   (bits k+7 of the detected channels)  0x51 SAMPLE_RATE_HZ (measured)
 *   0x52 STACK_PEAK (deepest stack use since boot, bytes: the painted stack scanned on request)
 *   0x53 STACK_SIZE (bytes from the end of .bss to the top of sram)
 *   0x54 LED  r: bits 0..3 = ledctl_control read back from the SoC (bit 0 override: the firmware drives the
 *             LED; bit 1 the LED, set = lit), bit 8 a led-test hold is pending (the boot lamp test and the
 *             main-loop watchdog cover it; bits 0..3 are what is shown), bits 9 and 11 always 1
 *             (led_status.h LED_REG_*).  w: led-test hold, LED_HOLD_MAGIC 0x4C54 << 16 | op << 8 | value
 *             (led_status.h); any other value is ignored.
 *   0x55 STREAM_TIMEOUTS  0x56 STREAM_CDC_DROPS  0x57 STREAM_LIVE_DROPS (r, hardware counters since FPGA
 *   configuration: correlator-bridge timeouts, clk96 CDC drops, live-ADC drops in the sample hub)
 *   0x58 STREAM_FAULTS_BASE (r, their sum when the stream last started; health GH_SOC_STREAM = sum != base)
 *   0x59 ALT_HOLD_CM (rw, i32: the held ellipsoidal height in cm for a height-aided "2D" fix before any
 *   3D fix gave one, fix.h; 0x80000000 = none, the boot value; kept across stream restarts)
 *   0x5A FIXES_2D (r: how many of FIXES were height-aided)
 *   0x5B CODE_LOSSES (r: channels the tracker's code-lock test gave up since boot, TRK_LOST_CODE)
 *   Time and PPS (timing.h; the PPS core: hal.h, interface v1.1):
 *   0x5C PPS_CFG (rw: bit0 ENABLE -- drive the pin while the time is good, bit1 INVERT, bit2 ALIGN -- fix
 *        instants at the UTC second + 1 ms while the PPS runs; boot value 0x5)
 *   0x5D PPS_OFFSET_NS (rw, i32: added to every edge, positive = later -- cable / front-end delay; clamped
 *        to +-500000; boot value 0)
 *   0x5E PPS_LIMIT_NS (rw: the pin is driven only while the predicted 1-sigma time error at the edge is
 *        at or below this; boot value 10000)
 *   0x5F PPS_STATE (r: bits 0..2 time 0 none / 1 initialising / 2 valid / 3 holdover / 4 stream fault /
 *        5 expired; bit4 PPS core present, bit5 output on, bit6 armed, bit7 core running; bits 8..31 seconds
 *        since the last accepted solution, saturating)
 *   0x60 PPS_EDGES (r: edges produced with the output on, since boot)
 *   0x61 PPS_LATES (r: arms the core refused as LATE, since boot)
 *   0x62 TIME_UNC_NS (r: predicted 1-sigma time error at the next edge -- no core: at the last epoch --,
 *        ns; 0xFFFFFFFF = no valid time)
 *   0x63 TIME_REJECTS (r: solutions the clock filter's gate refused, since boot)
 *   Held position and time-only solutions (fix.h "held position" / "time-only epochs"):
 *   0x64 POS_LAT_E7 (rw, i32: w stages the latitude of a position to hold, 1e-7 deg WGS-84; r the held position's,
 *        0x80000000 = none)
 *   0x65 POS_LON_E7 (rw, i32: the same for the longitude)
 *   0x66 POS_HGT_CM (rw, i32: the same for the ellipsoidal height, cm)
 *   0x67 POS_SIGMA_CM (rw: w 1..0xFFFFFFFE commits the staged position with this 1-sigma (cm, along any line) as
 *        the held position -- it replaces a survey-in; 0 is ignored; r the held position's 1-sigma, 0xFFFFFFFF =
 *        none)
 *   0x68 POS_STATE (r: bits 0..1 source 0 none / 1 survey-in / 2 register, bit2 used for timing, bit3 refused
 *        (GNSS_HOLD_BAD_FIXES fixes disagreed with a register position), bit4 survey without a window yet, bit5
 *        survey enabled, bits 8..15 survey windows merged, bits 16..31 fixes in the open window;
 *        w 0: forget the held position (a survey starts again with the next fix), other values ignored)
 *   0x69 TIME_SRC_CFG (rw: bit0 TIME_ONLY -- time from a usable held position, bit1 SURVEY -- survey-in while no
 *        register position is set, bit2 PREFER -- also when the PVT fix is weak (height-aided / < 5 satellites);
 *        boot value 0x7)
 *   0x6A TIME_SRC (r: bits 0..2 the last epoch's time source 0 none / 1 3D fix / 2 height-aided fix / 3 held
 *        position, >= 2 satellites / 4 held position, one satellite; bits 4..7 satellites of the last time-only
 *        solution; bits 8..31 seconds since the last cross-check (0xFFFFFF: none yet))
 *   0x6B TIME_ONLY_COUNT (r: bits 0..15 time-only solutions given to the clock filter, bits 16..31 refused by the
 *        time-only rules (solver test, elevation, single-satellite cap, bias), both since boot, saturating)
 *   Satellite search (gnss.h / rx.h / acqmgr.h search statistics), all r, since boot,
 *   0 where the build has no such search (BG_SEARCH: 0xFF in bits 0..7, the rest 0); harness builds keep no
 *   search statistics and read 0 everywhere:
 *   0x6C CH_DROPS (TRACKING channels stopped for a search: re-search rules, all-lost restart)
 *   0x6D RESEARCHES (bits 0..15 searches started by the no-fix / 2D re-search rules, saturating; bits 16..31
 *        the 2D rule's interval now, minutes -- GNSS_REHANDOFF doubles it after a fruitless 2D search)
 *   0x6E HANDBACKS (bits 0..15 satellites handed back from their saved state after a re-search, GNSS_REHANDOFF;
 *        bits 16..31 channels started with a cached ephemeris, GNSS_NAV_CACHE; both saturating)
 *   0x6F BG_CPU_PERMILLE (the background search's CPU over the last second; NOT in CPU_PERMILLE)
 *   0x70 BG_SEARCH (bits 0..7 the k being searched + 7, 0xFF resting or no background search; bits 8..15
 *        detections handed to the channel manager, saturating; bits 16..31 k searches finished, saturating)
 *   0x71 BG_LATE (background steps that ended after the fix epoch they had to end before; should stay 0)
 *   0x72 FE_WRITES (r: MAX2769B configuration frames sent since FPGA configuration, 8 per sequence: 8 = only the
 *        FPGA's own at start-up; w FE_RESEND_MAGIC: send the configuration again, other values ignored; live
 *        builds, harness builds read 0; gnss_cfg.h GNSS_FE_RESEND_NOSIG_MS)
 *   0x73 ENGINE (the position engine on the STM32, gnss_cfg.h GNSS_ENGINE 1 / 2: bit 0 its HELLO seen, bits 1..2
 *        the epoch in flight (0 none, 1 waiting for its measurement, 2 for its summary), bits 8..15 epochs it did
 *        not answer (saturating), bits 16..31 messages received; 0 with the engine here)
 *   0x74 ENGINE_SHADOW (GNSS_ENGINE 2: bits 0..15 epochs compared, bits 16..23 those whose clock-filter measurement
 *        differed, bits 24..31 those whose summary differed; saturating at 255)
 *   0x75 NAV_MODEL (rw: the STM32 engine's navigation filter, engine.h: 0 the snapshot solver only, 1 static (the
 *        default), 2 walking, 3 vehicle; other values ignored; a change restarts the filter.  Reads 0 with the
 *        engine here (no filter); GNSS_ENGINE 2 sends it but the STM32 runs the snapshot path only)
 *   0x76 KF_STATUS (r: engine.h engine_kf_status, from the STM32's last epoch: bits 0..15 the filter's horizontal
 *        1-sigma in dm (0xFFFF none), bits 16..23 restarts (saturating), bits 24..27 its quality (0 none, 1 fix,
 *        6 coasting), bits 28..31 NAV_MODEL; 0 with the engine here)
 *   0x77 FE_CYCLES (rw, live builds: bits 0..15 MAX2769B CHIPEN cycles started at the firmware's request since FPGA
 *        configuration -- the gateware's count, so the CPU reset the cycle causes on the carrier does not clear it;
 *        0 where the SoC has no CLKOUT watchdog; bits 16..31 firings of the no-signal rule since boot (gnss_cfg.h
 *        GNSS_FE_RESEND_NOSIG_MS / GNSS_FE_CHIPEN_EVERY), saturating.  w FE_CYCLE_MAGIC: cycle CHIPEN now -- on the
 *        carrier CLKOUT stops for ~14 ms and the receiver CPU boots again; without the watchdog the configuration
 *        is sent instead; other values ignored.  Harness builds read 0)
 *   0x78 FE_WDOG (r, live builds: the carrier's CLKOUT watchdog since FPGA configuration: bits 0..15 attempts made
 *        because CLKOUT was absent, bits 16..23 recoveries (saturating at 255), bits 24..31 attempts the last
 *        recovery needed (odd: re-writing the registers was enough, even: it took a CHIPEN cycle); 0 without it)
 *   0x79..0x7F free.
 */
#ifndef GNSS_PROTO_H
#define GNSS_PROTO_H

#include <stdint.h>

#include "gnss_cfg.h"

/* The board's name in the ID reply: glonass/boards.py id_tag, which soc.py writes into the SoC's soc.h.  The
 * host build has no soc.h and gives the carrier's name. */
#if defined(GNSS_HAL_LITEX_INLINE)
#include <generated/soc.h>
#endif
#ifndef GLONASS_BOARD_ID_TAG
#define GLONASS_BOARD_ID_TAG "carrier"
#endif
#define GNSS_ID_STRING "GLONASS-L1 " GLONASS_BOARD_ID_TAG " fw v3.0 GNSS"
#define GNSS_ID_VALUE 0x474C0300u /* 'GL' v3.0 */

#define PT_ID_REQ 0x01
#define PT_REG_WR 0x02
#define PT_REG_RD 0x03
#define PT_SCN_CTRL 0x20
#define PT_RX_STATUS 0x21
#define PT_UPDATE 0x30     /* flash update service (update.h; GNSS_FLASH_UPDATE builds) */
#define PT_ID_REP 0x81
#define PT_REG_RD_REP 0x83
#define PT_SCN_REP 0xA0
#define PT_RX_STATUS_REP 0xA1
#define PT_UPDATE_REP 0xB0

#define PR_ID 0x00
#define PR_UPTIME_S 0x07
#define PR_MAX2769B_CONF1 0x08
#define PR_UART_BAUD 0x1B
#define PR_BUILD_ID 0x1C
#define PR_BUILD_FLAGS 0x1D
#define PR_PARK 0x1E
#define PR_REBOOT 0x1F
#define PR_MODE 0x40
#define PR_TRACKED 0x41
#define PR_FIXES 0x42
#define PR_CPU_PERMILLE 0x43
#define PR_HEALTH 0x44
#define PR_NMEA_CFG 0x45
#define PR_SAMPLE_LO 0x46
#define PR_SAMPLE_HI 0x47
#define PR_SCN_STATE 0x48
#define PR_SCN_NEXT_RECORD 0x49
#define PR_ISR_MAX_US 0x4A
#define PR_TTFF_MS 0x4B
#define PR_LAT_E7 0x4C
#define PR_LON_E7 0x4D
#define PR_ALT_MSL_CM 0x4E
#define PR_BOOT_FLAGS 0x4F
#define PR_ACQ_CAND 0x50
#define PR_SAMPLE_RATE_HZ 0x51
#define PR_STACK_PEAK 0x52
#define PR_STACK_SIZE 0x53
#define PR_LED 0x54
#define PR_STREAM_TIMEOUTS 0x55  /* r: correlator-bridge timeouts since configuration */
#define PR_STREAM_CDC_DROPS 0x56 /* r: clk96 CDC drops since configuration */
#define PR_STREAM_LIVE_DROPS 0x57 /* r: live-ADC drops (sample hub) since configuration */
#define PR_STREAM_FAULTS_BASE 0x58 /* r: their sum when the stream last started (GH_SOC_STREAM = sum != base) */
#define PR_ALT_HOLD_CM 0x59 /* rw: height aiding before a 3D fix (fix.h): ellipsoidal height, cm, i32; 0x80000000 = none */
#define PR_FIXES_2D 0x5A    /* r: fixes that were height-aided */
#define PR_CODE_LOSSES 0x5B /* r: channels given up by the code-lock test (rx.code_losses) */
#define PR_PPS_CFG 0x5C       /* rw: TM_CFG_* (timing.h) */
#define PR_PPS_OFFSET_NS 0x5D /* rw: i32, added to every PPS edge (positive = later), +-500000 */
#define PR_PPS_LIMIT_NS 0x5E  /* rw: PPS output only while the predicted 1-sigma error <= this */
#define PR_PPS_STATE 0x5F     /* r: time state, core flags, holdover seconds (timing_state_reg) */
#define PR_PPS_EDGES 0x60     /* r: edges produced with the output on */
#define PR_PPS_LATES 0x61     /* r: arms refused as LATE */
#define PR_TIME_UNC_NS 0x62   /* r: predicted 1-sigma time error, ns (0xFFFFFFFF: none) */
#define PR_TIME_REJECTS 0x63  /* r: solutions the clock filter's gate refused */
#define PR_POS_LAT_E7 0x64    /* rw: held position latitude, 1e-7 deg (w: stage) */
#define PR_POS_LON_E7 0x65    /* rw: held position longitude, 1e-7 deg (w: stage) */
#define PR_POS_HGT_CM 0x66    /* rw: held position ellipsoidal height, cm (w: stage) */
#define PR_POS_SIGMA_CM 0x67  /* rw: held position 1-sigma, cm (w: commit the staged position) */
#define PR_POS_STATE 0x68     /* r: held position source / flags / survey windows; w 0: forget it */
#define PR_TIME_SRC_CFG 0x69  /* rw: TS_CFG_* (fix.h) */
#define PR_TIME_SRC 0x6A      /* r: the last epoch's time source, satellites, seconds since the last cross-check */
#define PR_TIME_ONLY_COUNT 0x6B /* r: time-only solutions fed (lo 16) / refused (hi 16) */
#define PR_CH_DROPS 0x6C       /* r: TRACKING channels stopped for a search */
#define PR_RESEARCHES 0x6D     /* r: re-searches (lo 16) | the 2D rule's interval, min (hi 16) */
#define PR_HANDBACKS 0x6E      /* r: re-hand-offs (lo 16) | cached-ephemeris starts (hi 16) */
#define PR_BG_CPU_PERMILLE 0x6F /* r: background-search CPU over the last second */
#define PR_BG_SEARCH 0x70      /* r: k + 7 being searched (0xFF none) | found << 8 | k searches << 16 */
#define PR_BG_LATE 0x71        /* r: background steps that overran their fix epoch */
#define PR_FE_WRITES 0x72      /* r: MAX2769B frames sent since configuration; w FE_RESEND_MAGIC: send again */
#define PR_ENGINE 0x73         /* r: the STM32's engine: alive | state << 1 | lost epochs << 8 | messages << 16 */
#define PR_ENGINE_SHADOW 0x74  /* r: shadow epochs compared (lo 16) | REQ mismatches << 16 | OUT mismatches << 24 */
#define PR_NAV_MODEL 0x75      /* rw: the navigation filter's motion model (0 none, 1 static, 2 walking, 3 vehicle) */
#define PR_KF_STATUS 0x76      /* r: sigma_h dm | restarts << 16 | quality << 24 | model << 28 */
#define PR_FE_CYCLES 0x77      /* r: CHIPEN cycles (lo 16) | no-signal firings since boot (hi 16); w FE_CYCLE_MAGIC */
#define PR_FE_WDOG 0x78        /* r: CLKOUT watchdog attempts (lo 16) | recoveries << 16 | last attempts << 24 */
/* 0x79..0x7F free */

#define PARK_MAGIC 0x5041524Bu   /* 'PARK' */
#define REBOOT_MAGIC 0x5245424Fu /* 'REBO' */
#define FE_RESEND_MAGIC 0x46455253u /* 'FERS' */
#define FE_CYCLE_MAGIC 0x43484950u  /* 'CHIP' */

/* BUILD_FLAGS */
#define BF_XIP (1u << 0)
#define BF_PARK (1u << 1)
#define BF_GNSS (1u << 3)     /* this is the receiver application (NMEA output) */
#define BF_HARNESS (1u << 4)  /* harness build (virtual front end + scenario player) */

#define PROTO_MAX_PAYLOAD 64    /* longest payload sent (replies) */
/* Longest payload received: every request but the update service's carries <= 5 bytes (register write), so a
 * frame whose length field says more is dropped at the length field; 16 keeps room for a request or two more, and
 * 48 B of block RAM less than a 64-byte buffer.
 * The carrier's SDRAM builds take the update service's WRITE (263 bytes, update.h) into an SDRAM buffer. */
#if GNSS_FLASH_UPDATE
/* update.h WRITE: op, seq, address and UPD_CHUNK_MAX bytes (the buffer is in the SDRAM: proto.c) */
#define PROTO_RX_MAX_PAYLOAD (3 + 4 + 256)
#else
#define PROTO_RX_MAX_PAYLOAD 16
#endif
#define PROTO_TIMEOUT_TICKS (HAL_TICK_HZ / 100u) /* 10 ms between bytes inside a frame */

void proto_init(void);
int proto_poll(void);   /* parse received bytes, execute complete frames; returns frames handled */
uint16_t proto_crc16(const uint8_t *p, uint32_t n, uint16_t crc);
void proto_send(uint8_t type, const uint8_t *payload, uint16_t len); /* one reply frame, len <= PROTO_MAX_PAYLOAD */
extern uint32_t proto_frames, proto_bad_crc;

#endif
