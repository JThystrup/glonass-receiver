/* rv_bench.c -- bare-metal RISC-V harness for firmware/lib/track, run by rv32sim.py.
 *
 * No start-up code, no libc: the simulator loads the ELF, points sp at the top of RAM, writes a
 * record into `bench_rec`, and calls bench_step() / bench_service(); it counts the instructions
 * and models the cycles (with the SoC's 4 KiB direct-mapped I- and D-caches). bench_cmd
 * receives channel 0's NCO words, so the run can be checked bit for bit against the host DLL on
 * the same records.
 *
 * bench_init(..., n_ch) starts n_ch channels from the same hand-off; bench_service() then hands
 * the same record to every channel (as trk_manager_service will do each millisecond on the
 * target, with 14 different trk_channel_t in the D-cache), so cycles per millisecond for the
 * whole channel set are measured directly, not extrapolated.
 *
 * The HAL stand-ins are TRK_HOT like the SoC's CSR HAL must be: they are part of the epoch path.
 */
#include <stdint.h>

#include "../lib/track/track.h"

trk_manager_t bench_mgr;
uint32_t bench_rec[TRK_RECORD_WORDS];                    /* channel 0 / bench_step */
uint32_t bench_recs[TRK_MAX_CHANNELS][TRK_RECORD_WORDS]; /* one mailbox per channel (bench_service) */
uint32_t bench_cmd[2];
volatile uint32_t bench_pending; /* bit c: channel c has an unread record in bench_recs[c] */
uint32_t bench_state[4];         /* state, locked, doppler_fcw, pld */
uint32_t bench_n_ch;

/* gcc may emit these for struct copies / zeroing even with -ffreestanding */
void *memcpy(void *d, const void *s, unsigned n)
{
	unsigned char *dd = (unsigned char *)d;
	const unsigned char *ss = (const unsigned char *)s;
	while (n--)
		*dd++ = *ss++;
	return d;
}

void *memset(void *d, int c, unsigned n)
{
	unsigned char *dd = (unsigned char *)d;
	while (n--)
		*dd++ = (unsigned char)c;
	return d;
}

static TRK_HOT int hal_read_record(void *ctx, uint8_t ch, trk_record_t *rec)
{
	(void)ctx;
	if (!(bench_pending & (UINT32_C(1) << ch)))
		return 0;
	bench_pending &= ~(UINT32_C(1) << ch);
	return trk_record_from_words(bench_recs[ch], rec);
}
static void hal_load(void *ctx, uint8_t ch, const trk_load_t *ld)
{
	(void)ctx;
	(void)ch;
	(void)ld;
}
static TRK_HOT void hal_commit(void *ctx, uint8_t ch, uint32_t carr, uint32_t code)
{
	(void)ctx;
	if (ch == 0) {
		bench_cmd[0] = carr;
		bench_cmd[1] = code;
	}
}
static void hal_disable(void *ctx, uint8_t ch)
{
	(void)ctx;
	(void)ch;
}

static const trk_hal_t bench_hal = {
    .ctx = 0, .read_record = hal_read_record, .load = hal_load, .commit = hal_commit,
    .disable = hal_disable, .on_symbol = 0, .on_mark = 0, .on_string = 0, .on_state = 0};

void bench_init(int32_t k, int32_t doppler_mhz, uint32_t phase_lo, uint32_t phase_hi,
                uint32_t start_sample, uint32_t n_ch)
{
	trk_config_t cfg;
	trk_init_t init;
	uint32_t c;
	trk_config_default(&cfg);
	trk_manager_init(&bench_mgr, &cfg, 19200000u, 1602000000u, &bench_hal);
	init.k = (int8_t)k;
	init.doppler_mhz = doppler_mhz;
	init.code_phase_q32 = ((uint64_t)phase_hi << 32) | phase_lo;
	init.ref_sample = 0;
	init.start_sample = start_sample;
	init.carr_phase = 0;
	if (n_ch == 0)
		n_ch = 1;
	if (n_ch > TRK_MAX_CHANNELS)
		n_ch = TRK_MAX_CHANNELS;
	bench_n_ch = n_ch;
	for (c = 0; c < n_ch; c++)
		trk_channel_start(&bench_mgr, (uint8_t)c, &init);
}

/* Direct path: the per-epoch work of channel 0 only (harness only: not part of the hot set). */
void bench_step(void)
{
	trk_record_t rec;
	trk_record_from_words(bench_rec, &rec);
	trk_channel_process(&bench_mgr, 0, &rec);
	bench_cmd[0] = bench_mgr.ch[0].carr_fcw_cmd;
	bench_cmd[1] = bench_mgr.ch[0].code_fcw_cmd;
	bench_state[0] = bench_mgr.ch[0].state;
	bench_state[1] = bench_mgr.ch[0].locked;
	bench_state[2] = (uint32_t)bench_mgr.ch[0].doppler_fcw;
	bench_state[3] = (uint32_t)bench_mgr.ch[0].pld_q15;
}

/* HAL path: what the firmware main loop calls each millisecond (poll all channels, process,
 * commit).  `pending` says which channels have a record in bench_recs[]; the simulator staggers
 * the channels by one record each so that their 100 ms / 200 ms / symbol events do not all fall
 * into the same millisecond, as they would not on the target either.  TRK_HOT because this is
 * the SoC's per-millisecond service glue. */
TRK_HOT void bench_service(uint32_t pending)
{
	bench_pending = pending;
	trk_manager_service(&bench_mgr);
}
