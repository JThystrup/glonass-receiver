/* hal.h -- the only interface between the receiver application (firmware/gnss) and the machine.
 *
 * Two implementations:
 *   hal_litex.c       the GLONASS LiteX SoC (VexRiscv, generated/csr.h + mem.h); correlator and
 *                     virtual front end are Wishbone slaves addressed by WORD (corr_top.v map v2,
 *                     sim_frontend.v map), everything else CSRs.
 *   host/hal_host.c   the PC: a register-level emulation of the same peripherals whose sample engine
 *                     (correlator = glonass/correlator_model.py, VFE = glonass/frontend_fast.py) runs
 *                     in Python and is driven through host/gnss_host.py (ctypes).
 * The drivers above this line (corr.c, vfe.c, player.c, acqmgr.c, ...) are the same code in both.
 *
 * Interrupts: the application exports three entry points (gnss.h) that the platform calls:
 *   gnss_isr_corr()  correlator IRQ (level: DUMP_PENDING & IRQ_MASK != 0), highest priority;
 *   gnss_isr_tick()  1 kHz timer: scenario player refill, UART TX drain, housekeeping;
 *   gnss_isr_uart()  UART RX not empty: move bytes into the RX ring.
 * On the SoC one trap handler (main_litex.c isr()) calls them in that order; nothing nests.
 */
#ifndef GNSS_HAL_H
#define GNSS_HAL_H

#include <stdint.h>

#define HAL_TICK_HZ 48000000u /* hal_ticks() rate: the SoC's sys clock */

/* ---- system -------------------------------------------------------------------------------------- */
void hal_init(void);
uint32_t hal_build_id(void);     /* CRC-32 of the SoC CONFIG_IDENTIFIER compiled in (0 = none) */
uint32_t hal_build_flags(void);  /* platform BF_* bits (proto.h) */
uint32_t hal_ticks(void);        /* free-running HAL_TICK_HZ counter (wraps) */
void hal_reboot(void);           /* reset the SoC (BIOS starts again) */
void hal_park(void);             /* acks HAL_PARK_ACK on the UART, then never returns: IRQs off, spin in
                                  * block RAM, no flash access (called from the UART RX interrupt too) */
#define HAL_PARK_ACK "\r\nPARKED\r\n"
void hal_leds(uint32_t v);       /* status LED: the ledctl_control value (led_status.h); block RAM, called from the
                                  * tick; 0 hands the LED back to the gateware (hal_park and hal_reboot do that) */
uint32_t hal_leds_read(void);    /* the LED register read back from the SoC (host: the last value written) */
uint32_t hal_stack_peak(void);   /* deepest stack use since boot, bytes (crt0.S paints the stack; 0 on the host) */
uint32_t hal_stack_size(void);   /* bytes between the end of .bss and the top of sram (0 on the host) */

/* Interrupt sources and the global enable.  hal_irq_save() masks everything and returns the old
 * state for hal_irq_restore(): used around the few ISR <-> main-loop hand-offs. */
#define HAL_IRQ_CORR (1u << 0)
#define HAL_IRQ_TICK (1u << 1)
#define HAL_IRQ_UART (1u << 2)
void hal_irq_enable(uint32_t sources); /* sources that may interrupt (others masked); global enable */
uint32_t hal_irq_save(void);
void hal_irq_restore(uint32_t state);

/* Target CPU time the main loop just spent on a slow step (acquisition bin, decimation, fix).  A no-op
 * on the SoC; the host time model may advance the sample stream by it (host/gnss_host.py). */
void hal_cost_hint(uint32_t us);

/* ---- UART (shared by NMEA output and the binary host protocol): GNSS_UART_BAUD (gnss_cfg.h, 115200) from
 * hal_init() on; the BIOS before it talks at the SoC's reset baud (soc.h GLONASS_UART_BAUD) ------------ */
int hal_uart_getc(void);      /* next received byte or -1 (never blocks) */
int hal_uart_tx_ready(void);  /* hal_uart_putc will not block */
void hal_uart_putc(uint8_t c);
uint32_t hal_uart_baud(void); /* the live baud (register UART_BAUD 0x1B) */

/* ---- the link's engine channel (carrier SoCs with --host-link mcu_spi, docs/MCU_LINK.md "Two channels"): the
 * position engine's messages to and from the STM32 (firmware/lib/engine/engine_msg.h).  Main loop only. ---- */
int hal_eng_present(void);    /* the SoC has the channel (else the functions below do nothing) */
int hal_eng_putc(uint8_t c);  /* 1: queued, 0: the TX FIFO is full */
int hal_eng_getc(void);       /* next received byte or -1 */

/* ---- the one sample counter: correlator g = VFE sample index = capture start sample.
 * hal_sample_now() = SAMPLE_LO/HI of the correlator (index of the next sample it accepts), 48 bits.
 * Implemented in corr.c on top of hal_corr_rd. */

/* ---- correlator core (corr_top.v, word addresses 0x000..0x3FF) and virtual front end (sim_frontend.v,
 * word addresses 0x00..0xFF, harness build only).  On the SoC these are single volatile loads/stores,
 * inlined (hal_litex_regs.h, -DGNSS_HAL_LITEX_INLINE): the correlator is read ~20 times per record.
 * hal_cycles(): a HAL_TICK_HZ counter for durations shorter than HAL_CYCLES_PERIOD ticks (the 1 kHz
 * timer's phase on the SoC; 0 on the host), cheap enough for the per-interrupt CPU accounting. */
/* hal_corr_mbox(c, b): the 16 mailbox words of channel c, bank b (read through the pointer). */
#if defined(GNSS_HAL_LITEX_INLINE)
#include "hal_litex_regs.h"
#elif defined(GNSS_HAL_BENCH_INLINE)
#include "host/gnss_bench_regs.h"
#define GNSS_HAL_VFE_EXTERN 1
#else
uint32_t hal_corr_rd(uint32_t word_addr);
void hal_corr_wr(uint32_t word_addr, uint32_t value);
const volatile uint32_t *hal_corr_mbox(uint32_t c, uint32_t bank);
uint32_t hal_cycles(void);
#define HAL_CYCLES_PERIOD 1u
#define GNSS_HAL_VFE_EXTERN 1
#endif
#ifdef GNSS_HAL_VFE_EXTERN
uint32_t hal_vfe_rd(uint32_t word_addr);
void hal_vfe_wr(uint32_t word_addr, uint32_t value);
#endif
int hal_vfe_present(void);   /* 1 when the SoC has the virtual front end */

/* ---- the sample hub (gateware/rtl/sample_hub.v, glonass_map.md 7): the ONE stream that feeds the
 * correlator and the capture engine, and the ONE 48-bit sample counter.  The build's source is fixed
 * (harness: the virtual front end, live: the ADC).  Start-up order (glonass_map.md 7):
 *   hal_stream(STOP); prime the VFE (SOFT_RESET, records); hal_stream(CLEAR) (hub count = 0 +
 *   correlator reset + FIFO flush, returns after >= 2 us so the reset has crossed into clk96);
 *   correlator SOFT_RESET + EN; hal_stream(RUN); VFE RUN.  With source VFE the hub emits exactly
 *   the samples the VFE generates, so VFE SAMPLE_CNT = hub count = correlator g.
 * The host / bench HALs have no hub (their VFE model drives the correlator directly): no-ops. */
#define HAL_STREAM_STOP 0u
#define HAL_STREAM_CLEAR 1u
#define HAL_STREAM_RUN 2u
void hal_stream(uint32_t op);
/* SoC-side stream faults since reset (all must stay 0): correlator bridge timeouts + clk96 CDC drops +
 * live-ADC FIFO drops (corr_timeouts, corr_cdc_drops, samplehub_live_drops); 0 on the host. */
uint32_t hal_stream_faults(void);
/* one of the three counters hal_stream_faults() sums: 0 = correlator-bridge timeouts, 1 = clk96 CDC
 * drops, 2 = live-ADC drops (sample hub); 0 on SoCs / hosts without them */
uint32_t hal_stream_fault_counter(int which);

/* ---- PPS output (gateware PPSGen, CSR bank "pps"; shared interface v1.1) -------------------------
 * Time base: a 48-bit count of the samples the sample hub writes into its FIFO, cleared and started with
 * the hub; it equals the correlator's g (EPOCH_SAMPLE, gnss_sample_now) sample for sample as long as no
 * stream fault happened (a clk96 CDC / sample drop puts g behind it for good, until the next stream
 * restart).  The rising edge comes a fixed delay after the CLKOUT edge of sample `target` (harness SoCs:
 * compared in sys).  Targets are taken modulo 2^48; a target is in the future iff (target - count) mod
 * 2^48 is in [1, 2^47), else the arm is LATE: no pulse, ARMED clears, LATE stays set until the next arm.
 * period 0 = one-shot; otherwise after each edge the core re-arms itself at last + period (a safety net
 * for a late main loop).  Re-arming before the edge replaces the target.  ctrl: OUTPUT_EN (0 holds the
 * pin low), INVERT.  Reset: output off, not armed.  SoCs without the core: present = 0, the rest no-ops
 * (status 0). */
#define HAL_PPS_ARMED (1u << 0)
#define HAL_PPS_LATE (1u << 1)    /* sticky until the next arm */
#define HAL_PPS_RUNNING (1u << 2) /* the CLKOUT domain runs (the count advances) */
#define HAL_PPS_FIRED_SHIFT 8     /* status bits 8..31: edges produced, wrapping */
#define HAL_PPS_OUTPUT_EN (1u << 0)
#define HAL_PPS_INVERT (1u << 1)
int hal_pps_present(void);
/* target / width / period latched and armed by one call (the arm write comes last) */
void hal_pps_arm(uint64_t target, uint32_t width, uint32_t period);
void hal_pps_ctrl(uint32_t ctrl); /* HAL_PPS_OUTPUT_EN | HAL_PPS_INVERT */
/* status and the 48-bit sample index of the last edge produced, read consistently (the caller extends
 * it to 64 bits near the current count) */
void hal_pps_status(uint32_t *status, uint64_t *last48);

/* ---- capture engine (block-RAM snapshot of the stream that feeds the correlator) ----------------- */
#define HAL_CAP_BUSY (1u << 0)
#define HAL_CAP_DONE (1u << 1)
#define HAL_CAP_ERROR (1u << 2)
void hal_capture_start(uint32_t n_samples);   /* source = the correlator's sample mux */
uint32_t hal_capture_status(void);
uint64_t hal_capture_start_sample(void);      /* g of the first stored sample (capture_start_sample) */
uint32_t hal_capture_buf_samples(void);       /* samples one snapshot holds (2 per byte) */
const uint8_t *hal_capture_buf(void);         /* packed FW-7 nibbles, sample 2i in bits [3:0] */
void hal_capture_buf_sync(void);              /* make DMA-written data visible (D-cache) */

/* ---- flash scenario region (memory-mapped, read-only) -------------------------------------------- */
const uint8_t *hal_scenario_base(void);
uint32_t hal_scenario_max(void);

/* ---- the SPI configuration flash through the SoC's LiteSPI master (update.h) ----------------------
 * hal_flash_present(): 1 when the SoC has the master (soc.h GLONASS_FLASH_MASTER: the carrier's SDRAM SoC, which
 * never executes from the flash).  hal_flash_cmd(): chip select low, the n_out bytes of out, then n_in bytes into
 * in (MOSI low meanwhile), chip select high; at the PHY's clock (the boot reads' 24 MHz, FW-9).  Without the
 * master it does nothing and in reads 0xFF. */
int hal_flash_present(void);
void hal_flash_cmd(const uint8_t *out, uint32_t n_out, uint8_t *in, uint32_t n_in);

/* ---- RF front end and clocks (live build; the harness reports what it finds) --------------------- */
#define HAL_CLK_CLKOUT_PRESENT (1u << 0)
#define HAL_CLK_PLL96_LOCKED (1u << 1)
#define HAL_CLK_CLK96_PRESENT (1u << 2)
#define HAL_CLK_PLL_LD (1u << 3)
#define HAL_SPI_BUSY (1u << 0)
#define HAL_SPI_DONE (1u << 1)
uint32_t hal_clk_status(void);
uint32_t hal_clkout_freq(void);
uint32_t hal_spi_status(void);
uint32_t hal_spi_word(int i); /* 0 CONF1, 1 CONF2, 2 PLLCONF, 3 DIV, 4 FDIV, 28-bit data as programmed */
void hal_spi_resend(void);    /* send the MAX2769B configuration again; returns when it has gone (~300 us) */
uint32_t hal_spi_writes(void); /* frames sent since FPGA configuration: 8 per sequence, the first at start-up */
/* The carrier's CLKOUT watchdog (gateware/rtl/max2769b_wdog.v, soc.h GLONASS_MAX2769B_WDOG).  hal_spi_cycle: CHIPEN
 * 1 -> 0 -> 1, the configuration, and the configuration again once CLKOUT is back; 0 when requested, -1 where the
 * SoC has no watchdog (nothing happened).  CHIPEN = 0 stops CLKOUT: on the carrier the CPU is reset and boots again,
 * so there it does not return.  hal_spi_cycles: cycles started that way since FPGA configuration (the reset does not
 * clear it); hal_spi_wdog: max2769b_wdog_events (bits 0..15 attempts, 16..31 recoveries) and hal_spi_wdog_last: the
 * attempts the last recovery needed; all 0 without the watchdog. */
int hal_spi_cycle(void);
uint32_t hal_spi_cycles(void);
uint32_t hal_spi_wdog(void);
uint32_t hal_spi_wdog_last(void);

#endif
