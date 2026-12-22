/* nmea_out.h -- NMEA 0183 epoch output on the UART (1 Hz).
 *
 * Sentences per epoch, in this order (formatting: firmware/lib/nav/nmea.c):
 *   $GNZDA  UTC time and date                      (when the time is known: the clock filter's while it is
 *                                                   valid, holdover epochs included -- timing.h -- and not
 *                                                   when the last PPS edge marked another second)
 *   $GNGGA  position, quality, satellites used, HDOP, MSL altitude, geoid separation (a time-only epoch at the
 *           held position: quality 7 "manual input" and the GSA / RMC / VTG conventions of nmea.h)
 *   $GNRMC  position, status A/V, speed, course, date
 *   $GNGSA  fix type, used satellite IDs (65..96 = GLONASS slot + 64), PDOP/HDOP/VDOP
 *   $GLGSV  satellites in view: ID, elevation, azimuth, C/N0 (1..4 sentences)
 *   $GNVTG  course and speed
 *   $PGLNS  proprietary: time / PPS (T), receiver status (S), channels (C) (below)
 * Talkers: GN for the fix sentences and GL for GSV by default (GNSS_NMEA_GN_TALKER); the NMEA_CFG
 * register (proto.h PR_NMEA_CFG) switches each group and enables/disables each sentence.
 *
 * $PGLNS,T,<time>,<unc ns>,<bias ns>,<drift ppt>,<holdover s>,<pps>,<edges>,<lates>,<offset ns>,<rejects>,<src>*CS
 *     time  N none / I initialising / V valid (measured this epoch) / H holdover (valid, no accepted
 *           solution since <holdover s>) / E expired (1-sigma over 100 us) / F stream fault since the
 *           stream started (g behind the hub count: no time until a restart)
 *     unc   predicted 1-sigma error of the time at the next PPS edge (no PPS core: at the epoch), ns,
 *           when V / H / E
 *     bias  where the UTC second falls in the sample counter's nominal second (n = k x 19.2e6): the
 *           sample clock's bias against UTC(SU) modulo 1 s, ns, (-5e8, 5e8]; drift its rate, 1e-12 s/s
 *           (+420000 = +0.42 ppm)
 *     pps   - no PPS core / O output on / A the time is valid or in holdover but the output is off (for example
 *           the uncertainty is over PPS_LIMIT_NS) /
 *           D disabled (PPS_CFG) / X off (no valid time, stream fault, core not running)
 *     edges edges produced with the output on (mod 10^6), lates arms the core found LATE, offset
 *           PPS_OFFSET_NS, rejects solutions the clock filter's gate refused (capped at 9999)
 *     src   the epoch's time measurement (fix.h TS_*): F a 3D PVT fix, A a height-aided PVT fix, P<n> a time-only
 *           solution from n satellites at the held position, - none; given to the clock filter -- the time letter
 *           says whether it took it (V) or refused it (H: refusals count as holdover seconds)
 *     INVERT remark: the core holds the pin low while OUTPUT_EN is 0 -- with INVERT that is the asserted
 *     level, so an inverted PPS shows a long pulse whenever the output is off.
 * $PGLNS,S,<uptime s>,<mode>,<cpu %>,<isr max us>,<tracked>,<used>,<health hex>,<scenario>*CS
 *     mode  B boot / A acquiring (k being searched follows: A-7..A+6) / T tracking, no fix / F fix /
 *           X stream stopped / E fault
 *     health  bit0 DUMP_OVERRUN  bit1 SAMPLE_DROP  bit2 seq gap  bit3 VFE LATE  bit4 VFE SYM_OVF
 *             bit5 VFE UNDERFLOW  bit6 string queue drop  bit7 UART TX drop  bit8 commit skipped
 *             bit9 record FIFO lead below 80 samples at a push  bit10 SoC stream fault  bit11 late channel LOAD
 *             (sticky since boot)
 *     scenario  harness: <player state letter N/R/P/G/D/S><seconds played>, live build: '-'
 * $PGLNS,C,<first channel>,<ch>,<ch>,<ch>,<ch>,<ch>*CS      5 correlator channels per sentence
 *     ch = <k><state><C/N0 dB-Hz><flags>, e.g. "+3T44EA": k = +3, state I idle / H hand-off /
 *     P pull-in / X false-lock probe / T tracking / L lost, flags E ephemeris, A anchored,
 *     S slot known; "-" for an unused channel.
 * Debug sentences (NMEA_CFG_DEBUG; on by default in every build, GNSS_DEBUG_NMEA; printed from
 * the main loop only, and only while the TX ring keeps GNSS_DBG_TX_RESERVE bytes free -- a debug line
 * is skipped, never a fix sentence or a protocol reply; scripts/handoff_truth.py grades them):
 * $PGLNS,A,<ms>,<k>,<det>,<doppler_fine_hz>,<code_phase_q16 hex>,<ref_sample lo hex>,<ptm_q8>,<cn0 x10>
 *     one per searched channel k at the end of its search, and one per hand-off verification;
 *     det = 1 detected (CFAR peak-to-mean) | 2 detected (peak / second) | 4 verification (acqmgr.h)
 *     | 8 verification failed, the sweep result is kept; the code phase (chips * 2^16) is the
 *     received phase at ref_sample (acq.h absolute-grid convention).
 * $PGLNS,H,<ms>,<ch>,<k>,<start_sample hex>,<now hex>,<code_chip>,<code_frac hex>,<carr_fcw hex>,<ref hex>
 *     one per channel (re)start: the LOAD words, the sample counter read right after the LOAD strobe
 *     (now > start_sample: the channel started late with phases meant for start_sample) and the
 *     sample the phase was propagated from (acquisition ref_sample, or the last record's epoch).
 * $PGLNS,D,<ch>,<seq>,<epoch_sample hex>,<code_frac hex>,<pi>,<pq>,<|E|>,<|L|>,<carr_fcw hex>,<state>
 *     sampled correlator records of a channel during its first seconds (main loop reads the mailbox).
 * Every sentence is <= 82 characters and carries the standard XOR checksum.
 */
#ifndef GNSS_NMEA_OUT_H
#define GNSS_NMEA_OUT_H

#include <stdint.h>

#include "acq.h"
#include "nmea.h"
#include "nmea_text.h"
#include "track.h"

/* NMEA_CFG_* (register NMEA_CFG): nmea_text.h */
extern uint32_t nmea_cfg;

void nmea_out_init(void);
/* Queue one epoch: the engine's position sentences (engine.h engine_emit_epoch) and the $PGLNS lines. */
void nmea_out_epoch(void);
void nmea_out_time(void);
void nmea_out_status(void);
/* debug sentences (NMEA_CFG_DEBUG): see above */
void nmea_out_dbg_acq(const acq_result_t *r, unsigned flags);
/* $PGLNS,P,<ms>,<meas us>,<pvt us>,<report us>,<nmea us>,<epoch us>,<epoch isr us>,<iterations>,<n_obs>:
 * wall time of the parts of the last fix epoch (interrupts included; <epoch isr us> is the interrupt
 * share of <epoch us> = fix_step + nmea_out_epoch) */
void nmea_out_dbg_prof(uint32_t nmea_ticks, uint32_t epoch_ticks, uint32_t epoch_isr_ticks);
/* Debug lines of every PVT attempt.  $PGLNS,Q,<ms>,<status>,<iter>,<n_used>,<n_obs>,
 * <error_slot>,<error_value x1000>,<t_rx s>,<t_rx ns>,<pdop x10>,<height aided 0/1>; $PGLNS,R,<ms>,<x>,<y>,<z m>,<lat e7>,<lon e7>,
 * <h m>,<clock bias us> when the solver filled a position; one $PGLNS,O,<ms>,<slot>,<k>,<tx s>,<tx ns>,
 * <C/N0 x10>,<Doppler x10> per observation (transmit time = satellite clock, GLONASS s of day).
 * Only the Q line for an earlier attempt of the same epoch.  Every time-only attempt (engine.h TIME-ONLY EPOCHS):
 * $PGLNS,U,<ms>,<status>,<rules ok 0/1>,<n_used>,<n_obs>,<excluded slot / RESIDUALS error slot>,<clock bias ns>,
 * <sigma ns>,<t_rx s>,<t_rx ns>, then the O lines if the PVT did not run and log them.  The position engine writes
 * these (firmware/lib/engine/engine.c); they come just before the epoch output and yield to it
 * (nmea_out_epoch_tx_bound): with many satellites at 115200 baud the last O lines are skipped
 * (engine_dbg_skipped), never a fix sentence.  The STM32 engine's navigation filter (gnss_cfg.h GNSS_KF) adds
 * one line per epoch after them: $PGLNS,K,<ms>,<NAV_MODEL>,<quality 0/1/6>,<pseudoranges taken>,<range rates
 * taken>,<refused>,<sigma_h dm>,<sigma_v dm>,<bias states>,<restarts>,<why it stopped this epoch: 0 no, 1 clock,
 * 2 refusals, 3 a disagreeing snapshot fix>,<held height taken 0/1> (sigma 65535: none). */
/* Upper bound of the epoch output nmea_out_epoch queues next (nmea_out.c). */
uint32_t nmea_out_epoch_tx_bound(void);
void nmea_out_dbg_handoff(uint8_t c, int k, const trk_load_t *ld, uint32_t now_after, uint32_t ref_sample);
void nmea_out_dbg_rec(uint8_t c, const volatile uint32_t *mb, char state);

#endif
