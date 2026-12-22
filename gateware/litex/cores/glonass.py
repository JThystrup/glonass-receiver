"""GLONASS peripherals for the LiteX SoC: Migen/LiteX wrappers around the verified Verilog.

Every piece of RF-facing logic is the plain-Verilog RTL from gateware/rtl, instantiated as-is:

    Max2769bConfig  max2769b_spi.v (+ max2769b_regs.vh, GENERATED from glonass/max2769b.py) inside
                    max2769b_wdog.v (on the gated OSCG, with the CLKOUT watchdog; soc.py
                    --no-clkout-wdog: max2769b_spi.v alone, on sys)
    ClockMonitor    clk_counter.v x2 (CLKOUT_19M2, clk96), PLL lock, PLL_LD / ANTFLAG inputs
    SampleCapture   capture_stream.v (adc_capture.v's front end: falling-edge sampling, FW-7
                    nibble packing, async_fifo.v, test_pattern.v) -> stream FIFO -> LiteDRAM DMA

CSR summary (names as they appear in csr.csv / generated/csr.h; all 32-bit):

  max2769b_control      w  bit0 start (pulse: re-send the 8 words; they are also sent once after FPGA
                           configuration).  A soft reset (REBOOT, BIOS 'reboot', SW1) neither cuts a
                           frame short nor re-sends the configuration.
  max2769b_status       r  bit0 busy, bit1 done (sticky until the next sequence)
  max2769b_writes_done  r  completed 32-bit frames since configuration (8 per sequence)
  max2769b_conf1 .. max2769b_fdiv  r  the first five 28-bit words as programmed (ROM constants)
  (the CLKOUT watchdog, gateware/rtl/max2769b_wdog.v: the master runs on the ECP5's OSCG through a DCCA
   clock gate, so it works with CLKOUT dead.  The power-up sequence runs once CLKOUT has been present for
   ~13.5 ms; a bit takes 1.65 us.  With --no-clkout-wdog the registers below do not exist and the master
   runs on sys: 10 ms after the PLL's first lock, 1.0 us a bit)
  max2769b_wdog_events  r  bits[15:0] restarts: attempts made because CLKOUT was absent for ~0.43 s;
                           bits[31:16] recoveries: times CLKOUT came back after an attempt.  Both since
                           configuration (no soft reset clears them).
  max2769b_wdog_status  r  bits[7:0] last_attempts: attempts the last recovery needed (0 none yet; odd:
                           the plain eight frames brought CLKOUT back, even: the CHIPEN cycle did);
                           bits[15:8] attempt: the current outage's attempt (0 none); bit16 cfg_done (the
                           configuration has been written since FPGA configuration); bit17 clkout_ok (the
                           watchdog's last view: it is frozen while its clock is gated off)
  max2769b_control      w  bit1 cycle (pulse: CHIPEN 1 -> 0 -> 1, the eight frames, and the
                           eight frames again once CLKOUT is back.  CLKOUT stops for ~14 ms, so the CPU is
                           reset and boots again; busy covers the cycle; the firmware's no-signal rule,
                           firmware/gnss/gnss_cfg.h GNSS_FE_CHIPEN_EVERY)
  max2769b_wdog_cycles  r  bits[15:0] fw_cycles: CHIPEN cycles started by control.cycle since configuration
                           (survives the reset the cycle causes)
  (during an outage the watchdog also takes the LED: one ~60 ms flash per attempt, irregular and slowing
   down; the CSRs above are cleared by the next FPGA configuration, the flashes are visible without them)

  clkmon_status         r  bit0 clkout_present, bit1 pll96_locked, bit2 clk96_present,
                           bit3 pll_ld, bit4 antflag
  clkmon_clkout_freq    r  CLKOUT_19M2 edges per 1 s gate (0 when absent)
  clkmon_clk96_freq     r  clk96 edges per 1 s gate (both counts are taken against sys, which is made
                           from CLKOUT too: self-referenced)
  clkmon_uptime         r  seconds since reset

  capture_control       w  bit0 start (pulse), bit1 stop (pulse), bits[3:2] source
                           (0 ADC, 1 test pattern, 2 zero)
  capture_base          rw SDRAM byte address of the buffer (reset GLONASS_CAPTURE_BASE);
                           must be >= GLONASS_CAPTURE_BASE, < end of SDRAM, even
  capture_length        rw samples (reset 19200 = 1 ms); rounded UP to a multiple of 4
                           (one 16-bit word) and clamped to the end of SDRAM
  capture_status        r  bit0 busy, bit1 done, bit2 error (bad base: nothing started, a
                           running capture is left untouched), bit3 overflow (sticky: drops != 0),
                           bit4 internal source in use (pattern/zero without CLKOUT), bit5
                           clkout_present at start, bit6 lossy (the current / last capture lost
                           words at the DMA FIFO or bytes at the clk_adc->sys FIFO)
  capture_words         r  16-bit words the DMA will write for the current / last capture
  capture_bytes_written r  bytes written to SDRAM by the current / last capture; a capture that
                           lost words at the DMA FIFO still finishes (done) with this < 2 x words
  capture_drops         r  cumulative since reset: bytes lost at the clk_adc->sys FIFO +
                           words the DMA FIFO could not accept (x2 bytes).  0 = lossless.
  capture_first         r  first two 16-bit words written = the first little-endian 32-bit word
                           of the buffer (pattern source: 0x76543210)
  capture_checksum      r  sum mod 2^32 of every 16-bit word written (verifies a capture
                           on-board without reading SDRAM; pattern: memmap.pattern_checksum(words))
  capture_stream_errors r  counter discontinuities in the word stream of the current / last
                           capture, checked in hardware on every word leaving the DMA FIFO
                           (nibble k+1 != nibble k + 1 mod 16; the host's verify-pattern rule).
                           Meaningful for the pattern source; sees every word of the capture
                           even when only part of it is retained (BRAM buffer).  NOT a loss
                           detector on its own: test_pattern.v repeats every 16 samples = 4 words,
                           so losing a multiple of 4 words (or of 8 bytes at the clk_adc FIFO)
                           leaves it, the checksum and `first` unchanged.  Loss is detected by the
                           counters: capture_drops / status.lossy (every lost byte or word is
                           counted where it is lost) and bytes_written < 2 x words (DMA FIFO).
  capture_stored_bytes  r  bytes of the current / last capture retained in readable memory
                           (SDRAM: = bytes_written; BRAM buffer: min(bytes_written, buffer size))

  ledctl_control        rw bit0 override: the firmware drives the LED (bit1, 1 = lit) instead of the
                           heartbeat

Receiver builds (soc.py --target harness | live; register maps for firmware in
gateware/litex/glonass_map.md):

    SampleHub        sample_hub.v: THE sample stream {live ADC, virtual front end, test pattern,
                     zero} and THE 48-bit sample counter; feeds the correlator bank and capture
                     source 3 (capture_start_sample latches the hub index of byte 0's sample)
    CorrelatorBank   corr_wb.v around corr_top.v (N_ENG x 5 channels) on clk96: Wishbone slave at
                     memmap.CORR_BASE (toggle bridge sys <-> clk96), level IRQ memmap.CORR_IRQ
    VirtualFrontEnd  vfe_wb.v around sim_frontend.v (N_CH channels, M = 2) on sys: Wishbone slave
                     at memmap.VFE_BASE, sample_en from the hub (harness builds only)

  samplehub_control     rw bit0 run, bits[2:1] source (0 live ADC, 1 VFE, 2 pattern, 3 zero),
                           bit3 clear (pulse: count <- 0, correlator reset + sample FIFO flushed),
                           bit4 snapshot (pulse: count -> count_lo / count_hi)
  samplehub_status      r  bit0 vfe_irq (VFE sticky error flags), bit1 corr_irq, bit2 corr_dead,
                           bit3 corr_clk_ok (PLL locked), bit4 clkout_present
  samplehub_count_lo/hi r  the 48-bit sample counter as of the last snapshot (hi = bits 47:32)
  samplehub_live_drops  r  live ADC samples lost at the clk_adc -> sys FIFO (must stay 0)
  corr_status           r  bit0 dead (an abandoned access is still outstanding: clk96 missing),
                           bit1 irq, bit2 clk_ok
  corr_timeouts         r  bridge accesses abandoned (answered 0xDEADC10C)
  corr_cdc_drops        r  samples lost at the sys -> clk96 FIFO (must stay 0)
  capture_start_sample_lo/hi  r  (hub builds) hub index of the first sample stored by the last
                           source-3 capture (hi: bits[15:0] = index[47:32], bit31 = valid)

Capture sinks: LiteDRAM DMA (SDRAM main RAM), a BRAM buffer read by the CPU at
GLONASS_CAPTURE_BASE (--capture-ram bram: first memmap.CAPTURE_BRAM_SIZE bytes of each capture
retained, the rest streamed through the checkers and discarded), or a null sink.

Software must flush the CPU caches before reading the buffer (BIOS: flush_l2_cache,
flush_cpu_dcache; C: flush_l2_cache(); flush_cpu_dcache();) -- the DMA writes SDRAM behind the
L2 cache.
"""

from __future__ import annotations

import shutil
from pathlib import Path

from migen import Cat, ClockSignal, Constant, If, Instance, Mux, ResetInserter, ResetSignal, Signal
from migen.genlib.cdc import MultiReg

from litex.gen import LiteXModule
from litex.soc.interconnect import stream
from litex.soc.interconnect.csr import CSRField, CSRStatus, CSRStorage

import memmap

# RTL files read (plus the generated include).  Copied into the build tree because LiteX's yosys
# script cannot read paths containing spaces.  pll_96.v is not instantiated (the CRG's PLL runs its
# divider plan); yosys drops it.
RTL_FILES = ("max2769b_spi.v", "clk_counter.v", "pll_96.v", "test_pattern.v", "async_fifo.v",
             "adc_capture.v", "capture_stream.v")
RTL_INCLUDES = ("max2769b_regs.vh",)
# receiver builds only
RTL_FILES_HUB = ("sample_hub.v",)
RTL_FILES_CORR = ("corr_wb.v", "corr_top.v", "corr_engine.v")
RTL_INCLUDES_CORR = ("corr_params.vh", "corr_code_rom.vh")
RTL_FILES_VFE = ("vfe_wb.v", "sim_frontend.v", "sf_lane.v", "sf_noise.v", "sf_trig_rom.v")
RTL_INCLUDES_VFE = ("sim_frontend_tables.vh", "sim_frontend_trig.vh")
# the MAX2769B master with the CLKOUT watchdog (around max2769b_spi.v)
RTL_FILES_WDOG = ("max2769b_wdog.v",)

SYS_HZ = memmap.SYS_CLK_HZ


def _p32(v: int) -> Constant:
    """An Instance parameter as a 32-bit constant.  Migen writes a plain int as the narrowest
    sized literal (2 -> 2'd2), and a Verilog parameter without a range takes that width: an
    expression such as corr_top's N_ENG * N_SLOT is then evaluated at 3 bits (2 x 5 -> 2), and a
    part-select beyond the width is x -- yosys folds such logic away silently (an early harness
    build lost the whole virtual front end that way).  The wrappers also copy their parameters into
    integer localparams; this is the second guard."""
    return Constant(v, 32)


def add_rtl_sources(platform, rtl_dir: Path, copy_dir: Path, extra: tuple = ()) -> list[Path]:
    copy_dir.mkdir(parents=True, exist_ok=True)
    out = []
    for name in RTL_FILES + RTL_INCLUDES + tuple(extra):
        src, dst = rtl_dir / name, copy_dir / name
        shutil.copyfile(src, dst)
        assert dst.read_bytes() == src.read_bytes()
        out.append(dst)
        if name.endswith(".v"):
            platform.add_source(str(dst).replace("\\", "/"))
    platform.add_verilog_include_path(str(copy_dir).replace("\\", "/"))
    return out


# ------------------------------------------------------------------------------------ MAX2769B
OSCG_DIV = 128  # ECP5 OSCG = 310 MHz / DIV: 2.42 MHz nominal, +-15 % (the slowest it can run)
OSCG_MHZ = 310 / OSCG_DIV


class Max2769bConfig(LiteXModule):
    def __init__(self, pads, rst_n=None, platform=None, pll_lock=None):
        """rst_n: the master's active-low reset; default the sys reset.  The SoC passes the CRG's
        power-on-only por_done (see cores/crg.py).

        pll_lock (with platform): the CLKOUT watchdog (gateware/rtl/max2769b_wdog.v).  The
        master then runs on the ECP5's OSCG through a DCCA clock gate whose CE the block drives (open while
        pll_lock -- the sys PLL's raw LOCK -- is low or the block has work), so a power-up that leaves
        CLKOUT dead is written again until CLKOUT returns; rst_n is not used (the block has no reset)."""
        fields = [
            CSRField("start", size=1, pulse=True, description="Re-send CONF1, CONF2, PLLCONF, DIV, FDIV, CONF3, STRM, CLK."),
        ]
        if pll_lock is not None:
            fields.append(CSRField("cycle", size=1, pulse=True, description=(
                "CHIPEN 1 -> 0 -> 1, then the eight frames, again once CLKOUT is back (stops CLKOUT ~14 ms: "
                "the CPU is reset and boots again).")))
        self._control = CSRStorage(fields=fields)
        self._status = CSRStatus(fields=[
            CSRField("busy", size=1), CSRField("done", size=1),
        ])
        self._writes_done = CSRStatus(32, description="Completed 32-bit frames since reset.")
        self._conf1 = CSRStatus(32)
        self._conf2 = CSRStatus(32)
        self._pllconf = CSRStatus(32)
        self._div = CSRStatus(32)
        self._fdiv = CSRStatus(32)
        self.busy = Signal()
        self.led_active = None  # the watchdog: (led_active, led) for the LED pad during an outage

        words = [Signal(28) for _ in range(5)]
        done = Signal()
        if pll_lock is not None:
            self._wdog(pads, platform, pll_lock, words, done)
            return
        self.specials += Instance(
            "max2769b_spi",
            p_CLK_HZ=SYS_HZ, p_SCLK_HZ=1_000_000, p_AUTOSTART_MS=10, p_GAP_US=2,
            i_clk25=ClockSignal("sys"),  # the port's name is historical: it is the 48 MHz sys clock
            i_rst_n=(~ResetSignal("sys")) if rst_n is None else rst_n,
            i_start=self._control.fields.start,
            o_busy=self.busy,
            o_done=done,
            o_spi_cs_n=pads.spi_cs_n,
            o_spi_sclk=pads.spi_sclk,
            o_spi_sdata=pads.spi_sdata,
            o_word_conf1=words[0], o_word_conf2=words[1], o_word_pllconf=words[2],
            o_word_div=words[3], o_word_fdiv=words[4],
            o_writes_done=self._writes_done.status,
        )
        self.comb += [
            self._status.fields.busy.eq(self.busy),
            self._status.fields.done.eq(done),
            self._conf1.status.eq(words[0]),
            self._conf2.status.eq(words[1]),
            self._pllconf.status.eq(words[2]),
            self._div.status.eq(words[3]),
            self._fdiv.status.eq(words[4]),
        ]

    def _wdog(self, pads, platform, pll_lock, words, done):
        # appended after the five word CSRs, so every earlier offset of the bank stays where it was
        self._wdog_events = CSRStatus(fields=[
            CSRField("restarts", size=16, description="Attempts made because CLKOUT was absent."),
            CSRField("recoveries", size=16, description="Times CLKOUT came back after an attempt."),
        ])
        self._wdog_status = CSRStatus(fields=[
            CSRField("last_attempts", size=8, description="Attempts the last recovery needed (odd plain, even CHIPEN cycle)."),
            CSRField("attempt", size=8, description="The current outage's attempt number (0: none)."),
            CSRField("cfg_done", size=1, description="The configuration has been written since FPGA configuration."),
            CSRField("clkout_ok", size=1, description="The watchdog's last view of CLKOUT (frozen while gated)."),
        ])
        self._wdog_cycles = CSRStatus(fields=[
            CSRField("fw_cycles", size=16, description="CHIPEN cycles started at the firmware's request (control.cycle)."),
        ])
        # Exact names: gateware/build.py's FW-9 gate accepts the OSCG's 2.42 MHz on these two nets only.
        osc = Signal(name_override="max2769b_wdog_osc")
        gclk = Signal(name_override="max2769b_wdog_clk")
        ce = Signal()
        self.specials += Instance("OSCG", p_DIV=OSCG_DIV, o_OSC=osc)
        self.specials += Instance("DCCA", i_CLKI=osc, i_CE=ce, o_CLKO=gclk)
        platform.add_platform_command(f'FREQUENCY NET "{{clk}}" {OSCG_MHZ:g} MHz;', clk=osc)
        st, ev = self._wdog_status.fields, self._wdog_events.fields
        self.led_active, self.led = Signal(), Signal()
        self.specials += Instance(
            "max2769b_wdog",
            i_clk_osc=gclk, o_osc_ce=ce, i_pll_lock=pll_lock, i_clkout=pads.clkout_19m2,
            o_spi_cs_n=pads.spi_cs_n, o_spi_sclk=pads.spi_sclk, o_spi_sdata=pads.spi_sdata,
            o_led_active=self.led_active, o_led=self.led,
            i_clk_sys=ClockSignal("sys"),
            i_start=self._control.fields.start, i_cycle=self._control.fields.cycle,
            o_busy=self.busy, o_done=done,
            o_writes_done=self._writes_done.status,
            o_restarts=ev.restarts, o_recoveries=ev.recoveries,
            o_last_attempts=st.last_attempts, o_attempt=st.attempt, o_cfg_done=st.cfg_done,
            o_clkout_ok=st.clkout_ok, o_fw_cycles=self._wdog_cycles.fields.fw_cycles,
            o_word_conf1=words[0], o_word_conf2=words[1], o_word_pllconf=words[2],
            o_word_div=words[3], o_word_fdiv=words[4],
        )
        self.comb += [
            self._status.fields.busy.eq(self.busy),
            self._status.fields.done.eq(done),
            self._conf1.status.eq(words[0]),
            self._conf2.status.eq(words[1]),
            self._pllconf.status.eq(words[2]),
            self._div.status.eq(words[3]),
            self._fdiv.status.eq(words[4]),
        ]


# ------------------------------------------------------------------------------ clock monitor
class ClockMonitor(LiteXModule):
    def __init__(self, pads, clk_adc, clk96, clk96_locked):
        """clk96 / clk96_locked: the correlator clock and the lock of the PLL that makes it (cores/crg.py
        CarrierCRG).  The counters are self-referenced: sys is made from CLKOUT too."""
        self._status = CSRStatus(fields=[
            CSRField("clkout_present", size=1), CSRField("pll96_locked", size=1),
            CSRField("clk96_present", size=1), CSRField("pll_ld", size=1), CSRField("antflag", size=1),
        ])
        self._clkout_freq = CSRStatus(32, description="CLKOUT_19M2 Hz (1 s gate), 0 when absent.")
        self._clk96_freq = CSRStatus(32, description="clk96 Hz (1 s gate).")
        self._uptime = CSRStatus(32, description="Seconds since reset.")

        self.clkout_present = Signal()
        self.tick_1s = Signal()
        rst_n = ~ResetSignal("sys")
        freq = Signal(32)
        self.specials += Instance(
            "clk_counter", p_GATE_CYCLES=SYS_HZ, p_PRESENT_MIN=1_000_000,
            i_clk25=ClockSignal("sys"), i_rst_n=rst_n, i_clk_adc=clk_adc,
            o_freq_hz=freq, o_present=self.clkout_present, o_tick_1s=self.tick_1s,
        )
        locked = clk96_locked  # asynchronous
        locked_s = Signal()
        self.specials += MultiReg(locked, locked_s)
        f96, p96, t96 = Signal(32), Signal(), Signal()
        self.specials += Instance(
            "clk_counter", p_GATE_CYCLES=SYS_HZ, p_PRESENT_MIN=1_000_000,
            i_clk25=ClockSignal("sys"), i_rst_n=rst_n, i_clk_adc=clk96,
            o_freq_hz=f96, o_present=p96, o_tick_1s=t96,
        )
        pll_ld_s, antflag_s = Signal(), Signal()
        self.specials += [MultiReg(pads.pll_ld, pll_ld_s), MultiReg(pads.antflag, antflag_s)]
        uptime = Signal(32)
        self.sync += If(self.tick_1s, uptime.eq(uptime + 1))
        self.comb += [
            self._status.fields.clkout_present.eq(self.clkout_present),
            self._status.fields.pll96_locked.eq(locked_s),
            self._status.fields.clk96_present.eq(p96),
            self._status.fields.pll_ld.eq(pll_ld_s),
            self._status.fields.antflag.eq(antflag_s),
            self._clkout_freq.status.eq(freq),
            self._clk96_freq.status.eq(f96),
            self._uptime.status.eq(uptime),
        ]


# --------------------------------------------------------------------- stream pattern checker
class StreamPatternChecker(LiteXModule):
    """The host's verify-pattern rule (glonass.capture_format.pattern_discontinuities: sample k+1
    must be sample k + 1 mod 16) on a stream of 16-bit words of 4 FW-7 nibbles (bits[3:0] first).
    count = breaks since the last clear; the first nibble after `first` is not compared.
    Pure Migen (no Instance), so gateware/litex/sim_stream_checker.py simulates it."""

    def __init__(self):
        self.clear = Signal()
        self.valid = Signal()
        self.first = Signal()  # this word is the first of the capture
        self.data = Signal(16)
        self.count = Signal(32)

        nib = [self.data[4 * i:4 * i + 4] for i in range(4)]
        last_nib = Signal(4)
        succ = [Signal(4) for _ in range(4)]  # expected value of nibble i (mod 16)
        breaks = [Signal() for _ in range(4)]
        self.comb += [
            succ[0].eq(last_nib + 1), succ[1].eq(nib[0] + 1), succ[2].eq(nib[1] + 1), succ[3].eq(nib[2] + 1),
            breaks[0].eq(~self.first & (nib[0] != succ[0])),
            breaks[1].eq(nib[1] != succ[1]),
            breaks[2].eq(nib[2] != succ[2]),
            breaks[3].eq(nib[3] != succ[3]),
        ]
        self.sync += [
            If(self.clear, self.count.eq(0)).Elif(self.valid,
                self.count.eq(self.count + breaks[0] + breaks[1] + breaks[2] + breaks[3]),
                last_nib.eq(nib[3]),
            ),
        ]


# ---------------------------------------------------------------------------- sample capture
class SampleCapture(LiteXModule):
    """capture_stream.v -> SyncFIFO -> LiteDRAMDMAWriter on a native 16-bit write port.

    Bandwidth: 19.2 MSPS x 4 bit = 9.6 MB/s = 4.8 M words/s of 16 bits.  The native port moves
    one 16-bit word per sys cycle when its row is open (48 M words/s peak at 48 MHz), so the
    capture needs ~10 % of the SDRAM's raw bandwidth.  A Wishbone DMA would go through the
    L2 cache / main bus, 32-bit, contending with the CPU on every access; the native port has
    its own crossbar slot and is arbitrated at the controller.  The FIFO (default 512 words =
    107 us of samples, one DP16KD) absorbs refresh and CPU bursts.
    """

    autocsr_exclude = {"mem"}  # the BRAM buffer is on the Wishbone bus, not a CSR memory

    def __init__(self, pads, clk_adc, port, clkout_present, fifo_depth=512, bram_bytes=0, hub=None):
        """hub: a SampleHub -- source 3 then captures the hub's stream (the correlator's samples)
        and latches the hub index of the first stored sample (capture_start_sample_lo/hi)."""
        assert port is None or port.data_width == 16, port.data_width
        assert port is None or not bram_bytes
        self._control = CSRStorage(fields=[
            CSRField("start", size=1, pulse=True),
            CSRField("stop", size=1, pulse=True),
            CSRField("source", size=2, description="0 ADC, 1 test pattern, 2 zero."),
        ])
        self._base = CSRStorage(32, reset=memmap.CAPTURE_BASE, description="Buffer byte address.")
        self._length = CSRStorage(32, reset=19200, description="Samples to capture.")
        self._status = CSRStatus(fields=[
            CSRField("busy", size=1), CSRField("done", size=1), CSRField("error", size=1),
            CSRField("overflow", size=1), CSRField("internal", size=1), CSRField("clkout_present", size=1),
            CSRField("lossy", size=1),
        ])
        self._words = CSRStatus(32)
        self._bytes_written = CSRStatus(32)
        self._drops = CSRStatus(32)
        self._first = CSRStatus(32, description="First two words written (first LE 32-bit word).")
        self._checksum = CSRStatus(32, description="Sum mod 2^32 of all 16-bit words written.")
        self._stream_errors = CSRStatus(32, description="Pattern discontinuities in the word stream.")
        self._stored_bytes = CSRStatus(32, description="Bytes retained in readable memory.")
        self.busy = Signal()

        # ---- start: validate base, compute word count (all 33-bit to avoid wrap) ------------
        base = self._base.storage
        length = self._length.storage
        start = self._control.fields.start
        stop = self._control.fields.stop
        base_ok = Signal()
        self.comb += base_ok.eq((base >= memmap.CAPTURE_BASE) & (base < memmap.MAIN_RAM_END) & (base[0] == 0))
        words_req = Signal(33)
        words_max = Signal(33)
        self.comb += [
            words_req.eq((Cat(length, Constant(0, 1)) + 3) >> 2),
            words_max.eq((Constant(memmap.MAIN_RAM_END, 33) - Cat(base, Constant(0, 1))) >> 1),
        ]
        n_words = Signal(32)
        addr0 = Signal(port.address_width if port is not None else 24)
        # A start with a bad base only sets `error`: it must not disturb a capture that is running,
        # so everything below keys off `go_start` / `go`, never the raw `start`.
        go_start = Signal()  # an accepted start (base_ok) this cycle
        go = Signal()  # start pulse to the Verilog, one cycle after n_words is latched
        running = Signal()
        error = Signal()
        clk_at_start = Signal()
        self.comb += go_start.eq(start & base_ok)
        self.sync += [
            go.eq(0),
            If(start,
                If(base_ok,
                    n_words.eq(Mux(words_req > words_max, words_max, Mux(words_req == 0, 1, words_req))),
                    addr0.eq((base - memmap.MAIN_RAM_BASE) >> 1),
                    go.eq(1), running.eq(1), error.eq(0), clk_at_start.eq(clkout_present),
                ).Else(error.eq(1))
            ).Elif(stop, running.eq(0)),
        ]

        # ---- Verilog front end ------------------------------------------------------------
        word_data, word_valid = Signal(16), Signal()
        cs_busy, cs_done, cs_internal = Signal(), Signal(), Signal()
        words_out, fifo_drops = Signal(32), Signal(32)
        start_index, start_index_valid = Signal(48), Signal()
        if hub is not None:
            ext = dict(p_EXT_SRC=_p32(1), i_ext_valid=hub.valid, i_ext_sample=hub.sample, i_ext_index=hub.index)
        else:
            ext = dict(p_EXT_SRC=_p32(0), i_ext_valid=0, i_ext_sample=0, i_ext_index=0)
        self.specials += Instance(
            "capture_stream",
            **ext,
            o_start_index=start_index, o_start_index_valid=start_index_valid,
            p_SAMPLE_ON_FALLING=1, p_FIFO_ADDR_BITS=4, p_INT_ACC_INC=2, p_INT_ACC_MOD=5,
            i_clk=ClockSignal("sys"), i_rst_n=~ResetSignal("sys"),
            i_clk_adc=clk_adc,
            i_adc_i1=pads.adc_i1, i_adc_i0=pads.adc_i0, i_adc_q1=pads.adc_q1, i_adc_q0=pads.adc_q0,
            i_start=go, i_stop=stop, i_source_sel=self._control.fields.source,
            i_clkout_present=clkout_present, i_n_words=n_words,
            o_word_data=word_data, o_word_valid=word_valid,
            o_busy=cs_busy, o_done=cs_done, o_words_out=words_out, o_fifo_drops=fifo_drops,
            o_use_internal=cs_internal,
        )
        assert 48e6 * 2 / 5 == memmap.SAMPLE_RATE_HZ

        # ---- FIFO ---------------------------------------------------------------------------
        # Flushed in the accepted-start cycle AND in the go cycle: capture_stream only sees the
        # restart in the go cycle, and its registered word_valid in that cycle can still carry a
        # word of the OLD capture, which must not become word 0 of the new one.
        # The go-cycle word is also masked at the FIFO input.
        fifo = ResetInserter()(stream.SyncFIFO([("data", 16)], fifo_depth, buffered=True))
        self.fifo = fifo
        flush = Signal()
        word_drops = Signal(32)  # cumulative: words the FIFO could not accept (x2 bytes in drops)
        cap_word_drops = Signal(32)  # the same, current / last capture only (cleared on go)
        overrun = Signal()
        self.comb += [
            flush.eq(go_start | go | stop),
            fifo.reset.eq(flush),
            fifo.sink.valid.eq(word_valid & ~go),
            fifo.sink.data.eq(word_data),
            overrun.eq(fifo.sink.valid & ~fifo.sink.ready & ~flush),
        ]
        self.sync += [
            If(overrun, word_drops.eq(word_drops + 1)),
            If(go, cap_word_drops.eq(0)).Elif(overrun, cap_word_drops.eq(cap_word_drops + 1)),
        ]

        # ---- DMA writer (or, with port=None, a null sink for SDRAM-less builds) -------------
        # sink_stall: simulation hook only (gateware/litex/sim_capture_rtl.py holds the null
        # sink's ready low to model a DMA / SDRAM stall); constant 0 in the SoC.
        self.sink_stall = Signal()
        offset = Signal(32)  # words accepted from the FIFO for the current capture
        written = Signal(32)  # words handed to memory for the current capture
        accept = Signal()  # a word leaves the FIFO towards memory this cycle
        if port is not None:
            from litedram.frontend.dma import LiteDRAMDMAWriter

            self.writer = writer = LiteDRAMDMAWriter(port, fifo_depth=16)
            self.comb += [
                writer.sink.valid.eq(fifo.source.valid & running & ~self.sink_stall),
                writer.sink.address.eq(addr0 + offset),
                writer.sink.data.eq(fifo.source.data),
                fifo.source.ready.eq(writer.sink.ready & running & ~self.sink_stall),
                accept.eq(writer.sink.valid & writer.sink.ready),
            ]
            wdone = Signal()
            self.comb += wdone.eq(port.wdata.valid & port.wdata.ready)  # data handed to the controller
            # Words of the PREVIOUS capture still inside the DMA writer at a restart are written
            # (to their old addresses) after go; they must not count towards the new capture.
            inflight = Signal(8)  # accepted by the writer, not yet handed to the controller
            stale = Signal(8)
            self.sync += [
                inflight.eq(inflight + accept - wdone),
                If(go, written.eq(0), stale.eq(inflight - wdone)).Elif(wdone,
                    If(stale != 0, stale.eq(stale - 1)).Else(written.eq(written + 1))),
            ]
        else:
            self.comb += [
                fifo.source.ready.eq(running & ~self.sink_stall),
                accept.eq(fifo.source.valid & fifo.source.ready),
                written.eq(offset),
            ]
        buf_words = bram_bytes // 2  # 16-bit words retained (0: none, or SDRAM = all)
        if bram_bytes:
            # BRAM buffer: 32-bit wide (CPU side is a read-only Wishbone SRAM, see
            # add_glonass_peripherals), written 16 bits at a time; word k -> byte address 2k.
            from migen import Memory

            assert bram_bytes & (bram_bytes - 1) == 0, "BRAM capture buffer must be a power of two"
            self.mem = Memory(32, bram_bytes // 4, name="capture_buf")
            wport = self.mem.get_port(write_capable=True, we_granularity=16)
            self.specials += wport
            in_buf = Signal()
            self.comb += [
                in_buf.eq(offset < buf_words),
                wport.adr.eq(offset[1:]),
                wport.dat_w.eq(Cat(fifo.source.data, fifo.source.data)),
                wport.we.eq(Mux(accept & in_buf, Mux(offset[0], 0b10, 0b01), 0)),
            ]
        # Stream pattern checker (StreamPatternChecker, above) on every word leaving the FIFO.
        self.checker = checker = StreamPatternChecker()
        self.comb += [
            checker.clear.eq(go),
            checker.valid.eq(accept),
            checker.first.eq(offset == 0),
            checker.data.eq(fifo.source.data),
        ]
        stream_errors = checker.count
        self.comb += self._stream_errors.status.eq(stream_errors)
        # On-board verification without reading SDRAM back: first two words (as the first
        # little-endian 32-bit word in memory) and the mod-2^32 sum of every 16-bit word written.
        first = Signal(32)
        checksum = Signal(32)
        self.sync += [
            If(go, offset.eq(0)).Elif(accept, offset.eq(offset + 1)),
            If(go, checksum.eq(0), first.eq(0)).Elif(accept,
                checksum.eq(checksum + fifo.source.data),
                If(offset == 0, first[0:16].eq(fifo.source.data)),
                If(offset == 1, first[16:32].eq(fifo.source.data)),
            ),
        ]
        # Finish when capture_stream has stopped emitting and every word it emitted has been
        # accepted (or counted as dropped) and handed to memory -- not "written == n_words", which
        # one dropped word would make unreachable (busy forever).  done = capture_stream
        # emitted all n_words; a lossy capture still finishes, with bytes_written short and
        # status.lossy set, so firmware and host report the loss instead of timing out.
        finish = Signal()
        self.comb += finish.eq(running & ~go & ~cs_busy & (offset + cap_word_drops == words_out) &
                               (written == offset))
        self.sync += If(finish, running.eq(0))
        self.comb += [self._first.status.eq(first), self._checksum.status.eq(checksum)]
        done = Signal()
        self.sync += If(go_start | stop, done.eq(0)).Elif(finish, done.eq(cs_done))
        fifo_drops_go = Signal(32)  # capture_stream's cumulative byte-drop counter at go
        self.sync += If(go, fifo_drops_go.eq(fifo_drops))
        lossy = Signal()
        self.comb += lossy.eq((cap_word_drops != 0) | (fifo_drops != fifo_drops_go))
        drops = Signal(32)
        self.comb += [
            drops.eq(fifo_drops + (word_drops << 1)),
            self.busy.eq(running),
            self._status.fields.busy.eq(running),
            self._status.fields.done.eq(done),
            self._status.fields.error.eq(error),
            self._status.fields.overflow.eq(drops != 0),
            self._status.fields.internal.eq(cs_internal),
            self._status.fields.clkout_present.eq(clk_at_start),
            self._status.fields.lossy.eq(lossy),
            self._words.status.eq(n_words),
            self._bytes_written.status.eq(written << 1),
            self._stored_bytes.status.eq(
                (Mux(written > buf_words, buf_words, written) << 1) if bram_bytes else
                ((written << 1) if port is not None else 0)),
            self._drops.status.eq(drops),
        ]
        if hub is not None:
            # created last: the CSRs above keep their addresses in every build
            self._start_sample_lo = CSRStatus(32, description="Hub index of the first stored sample [31:0] (source 3).")
            self._start_sample_hi = CSRStatus(32, description="[15:0] index[47:32], [31] valid (taken for the current / last capture).")
            self.comb += [
                self._start_sample_lo.status.eq(start_index[0:32]),
                self._start_sample_hi.status.eq(Cat(start_index[32:48], Constant(0, 15), start_index_valid)),
            ]


# ------------------------------------------------------------------------------- sample hub
class SampleHub(LiteXModule):
    """sample_hub.v: the one sample stream + the one 48-bit sample counter (see its header)."""

    def __init__(self, pads, clk_adc):
        self._control = CSRStorage(fields=[
            CSRField("run", size=1, description="Samples flow while 1."),
            CSRField("source", size=2, description="0 live ADC, 1 virtual front end, 2 test pattern, 3 zero."),
            CSRField("clear", size=1, pulse=True, description="count <- 0, pattern <- 0, correlator reset (give it with run = 0)."),
            CSRField("snapshot", size=1, pulse=True, description="Latch count into count_lo / count_hi."),
        ])
        self._status = CSRStatus(fields=[
            CSRField("vfe_irq", size=1), CSRField("corr_irq", size=1), CSRField("corr_dead", size=1),
            CSRField("corr_clk_ok", size=1), CSRField("clkout_present", size=1),
        ])
        self._count_lo = CSRStatus(32, description="Sample counter [31:0] at the last snapshot.")
        self._count_hi = CSRStatus(16, description="Sample counter [47:32] at the last snapshot.")
        self._live_drops = CSRStatus(32, description="Live ADC samples lost at the clk_adc -> sys FIFO.")

        self.valid = Signal()
        self.sample = Signal(4)
        self.index = Signal(48)
        self.count = Signal(48)
        self.clear = self._control.fields.clear
        self.vfe_sample_en = Signal()
        self.vfe_valid = Signal()
        self.vfe_sample = Signal(4)
        # the live FIFO's write side, CLKOUT domain: a sample written on this rising edge, its index (= its
        # count / corr_top g); the PPS core's sample index on live SoCs (cores/pps.py)
        self.wr_valid = Signal()
        self.wr_index = Signal(48)
        live_drops = Signal(32)
        self.specials += Instance(
            "sample_hub", p_SAMPLE_ON_FALLING=_p32(1), p_PACE_INC=_p32(2), p_PACE_MOD=_p32(5),
            p_LIVE_Q_INVERT=_p32(memmap.LIVE_Q_INVERT),  # live source = conj(ADC): the RF stream is mirrored
            i_clk=ClockSignal("sys"), i_rst=ResetSignal("sys"),
            i_clk_adc=clk_adc, i_adc_pins=Cat(pads.adc_q0, pads.adc_q1, pads.adc_i0, pads.adc_i1),
            i_src=self._control.fields.source, i_run=self._control.fields.run, i_clear=self.clear,
            o_vfe_sample_en=self.vfe_sample_en, i_vfe_valid=self.vfe_valid, i_vfe_sample=self.vfe_sample,
            o_out_valid=self.valid, o_out_sample=self.sample, o_out_index=self.index, o_count=self.count,
            o_live_drops=live_drops, o_wr_valid=self.wr_valid, o_wr_index=self.wr_index,
        )
        snap = Signal(48)
        self.sync += If(self._control.fields.snapshot, snap.eq(self.count))
        self.comb += [
            self._count_lo.status.eq(snap[0:32]),
            self._count_hi.status.eq(snap[32:48]),
            self._live_drops.status.eq(live_drops),
        ]


# -------------------------------------------------------------------------- correlator bank
class CorrelatorBank(LiteXModule):
    """corr_wb.v (Wishbone slave on sys, toggle bridge, sample FIFO + pacer, irq sync) around
    corr_top.v on the clk96 clock domain (which the SoC must provide)."""

    def __init__(self, hub, n_eng: int, clk_ok):
        from litex.soc.interconnect import wishbone

        assert 1 <= n_eng <= 3, n_eng
        self.bus = wishbone.Interface(data_width=32, adr_width=30)
        self.irq = Signal()
        self.dead = Signal()
        self._status = CSRStatus(fields=[CSRField("dead", size=1), CSRField("irq", size=1), CSRField("clk_ok", size=1)])
        self._timeouts = CSRStatus(32, description="Bridge accesses abandoned (answered 0xDEADC10C).")
        self._cdc_drops = CSRStatus(32, description="Samples lost at the sys -> clk96 FIFO (must stay 0).")
        clk_ok_s = Signal()
        self.specials += MultiReg(clk_ok, clk_ok_s)
        self.clk_ok = clk_ok_s
        timeouts, cdc_drops = Signal(32), Signal(32)
        self.specials += Instance(
            "corr_wb", p_N_ENG=_p32(n_eng), p_N_SLOT=_p32(5), p_TIMEOUT=_p32(memmap.CORR_BRIDGE_TIMEOUT_CYCLES),
            i_sys_clk=ClockSignal("sys"), i_sys_rst=ResetSignal("sys"),
            i_clk96=ClockSignal("clk96"), i_clk96_rst=ResetSignal("clk96"),
            i_wb_cyc=self.bus.cyc, i_wb_stb=self.bus.stb, i_wb_we=self.bus.we,
            i_wb_adr=self.bus.adr[0:10], i_wb_dat_w=self.bus.dat_w,
            o_wb_dat_r=self.bus.dat_r, o_wb_ack=self.bus.ack,
            i_s_valid=hub.valid, i_s_sample=hub.sample, i_corr_reset=hub.clear,
            o_irq=self.irq, o_cdc_drops=cdc_drops, o_timeouts=timeouts, o_dead=self.dead,
        )
        self.comb += [
            self.bus.err.eq(0),
            self._status.fields.dead.eq(self.dead),
            self._status.fields.irq.eq(self.irq),
            self._status.fields.clk_ok.eq(clk_ok_s),
            self._timeouts.status.eq(timeouts),
            self._cdc_drops.status.eq(cdc_drops),
        ]


# ----------------------------------------------------------------------- virtual front end
class VirtualFrontEnd(LiteXModule):
    """vfe_wb.v around sim_frontend.v (M = 2) on sys; sample_en from the hub, samples to it."""

    def __init__(self, hub, n_ch: int):
        from litex.soc.interconnect import wishbone

        assert n_ch % 2 == 0 and 2 <= n_ch <= 16, n_ch
        self.bus = wishbone.Interface(data_width=32, adr_width=30)
        self.irq = Signal()
        self.specials += Instance(
            "vfe_wb", p_N_CH=_p32(n_ch), p_M=_p32(2),
            i_clk=ClockSignal("sys"), i_rst=ResetSignal("sys"),
            i_wb_cyc=self.bus.cyc, i_wb_stb=self.bus.stb, i_wb_we=self.bus.we,
            i_wb_adr=self.bus.adr[0:8], i_wb_dat_w=self.bus.dat_w,
            o_wb_dat_r=self.bus.dat_r, o_wb_ack=self.bus.ack,
            i_sample_en=hub.vfe_sample_en, o_sample_valid=hub.vfe_valid, o_sample=hub.vfe_sample,
            o_irq=self.irq,
        )
        self.comb += self.bus.err.eq(0)


# -------------------------------------------------------------------------------- assembly
def add_glonass_peripherals(soc, platform, led, rtl_dir: Path, copy_dir: Path, capture_fifo_depth=512,
                            capture_bram_bytes=0, corr_engines: int = 0, vfe_channels: int = 0, pads=None,
                            led_active_high: bool = True, pps_pad=None, pps_ball: str | None = None):
    """corr_engines > 0 adds the sample hub + correlator bank (on crg.cd_clk96); vfe_channels > 0 adds the
    virtual front end (needs the hub, i.e. corr_engines > 0).  pads: the J1 resource, which the SoC has
    requested already (its CRG runs from clkout_19m2).  led: the LED's pad, driven with the board's polarity
    (glonass/boards.py).  pps_pad (receiver SoCs): the PPS output pad, ball pps_ball (cores/pps.py): on
    CLKOUT from the hub's write index without the virtual front end, on sys from the hub's output with it."""
    from cores.pps import RTL_FILES_PPS

    receiver = corr_engines > 0
    if vfe_channels and not receiver:
        raise ValueError("the virtual front end feeds the correlator: it needs corr_engines > 0")
    if pps_pad is not None and not receiver:
        raise ValueError("the PPS output counts the sample hub's samples: it needs corr_engines > 0")
    extra = ()
    if receiver:
        extra += RTL_FILES_HUB + RTL_FILES_CORR + RTL_INCLUDES_CORR
    if pps_pad is not None:
        extra += RTL_FILES_PPS
    if vfe_channels:
        extra += RTL_FILES_VFE + RTL_INCLUDES_VFE
    wdog = soc.crg.clkout_wdog  # the MAX2769B master on the gated OSCG
    if wdog:
        extra += RTL_FILES_WDOG
    add_rtl_sources(platform, rtl_dir, copy_dir, extra)
    clk_adc = pads.clkout_19m2  # its period constraint: cores/crg.py

    if wdog:
        soc.max2769b = Max2769bConfig(pads, platform=platform, pll_lock=soc.crg.pll_lock)
        soc.add_constant("GLONASS_MAX2769B_WDOG", 1)  # max2769b_wdog_events / _status exist
    else:
        soc.max2769b = Max2769bConfig(pads, rst_n=soc.crg.por_done)
    soc.clkmon = ClockMonitor(pads, clk_adc, clk96=ClockSignal("clk96"), clk96_locked=soc.crg.locked)
    hub = None
    if receiver:
        from litex.soc.integration.soc import SoCRegion

        soc.samplehub = hub = SampleHub(pads, clk_adc)
        soc.corr = CorrelatorBank(hub, corr_engines, soc.crg.locked)
        soc.bus.add_slave("corr", soc.corr.bus, SoCRegion(origin=memmap.CORR_BASE, size=memmap.CORR_SIZE,
                                                          cached=False))
        soc.irq.add("corr", n=memmap.CORR_IRQ)
        vfe_irq = Constant(0, 1)
        if vfe_channels:
            soc.vfe = VirtualFrontEnd(hub, vfe_channels)
            soc.bus.add_slave("vfe", soc.vfe.bus, SoCRegion(origin=memmap.VFE_BASE, size=memmap.VFE_SIZE,
                                                            cached=False))
            vfe_irq = soc.vfe.irq
        soc.comb += [
            hub._status.fields.vfe_irq.eq(vfe_irq),
            hub._status.fields.corr_irq.eq(soc.corr.irq),
            hub._status.fields.corr_dead.eq(soc.corr.dead),
            hub._status.fields.corr_clk_ok.eq(soc.corr.clk_ok),
            hub._status.fields.clkout_present.eq(soc.clkmon.clkout_present),
        ]
        soc.add_constant("GLONASS_CORR_BASE", memmap.CORR_BASE)
        soc.add_constant("GLONASS_CORR_ENGINES", corr_engines)
        soc.add_constant("GLONASS_CORR_CHANNELS", corr_engines * 5)
        soc.add_constant("GLONASS_CORR_IRQ", memmap.CORR_IRQ)
        soc.add_constant("GLONASS_CORR_CLK_HZ", memmap.CORR_CLK_HZ)
        soc.add_constant("GLONASS_CORR_CLK_SYS_PLL", 1)
        soc.add_constant("GLONASS_VFE_CHANNELS", vfe_channels)
        # the hub's live source (samplehub source 0, capture source 3 of it) is the conjugate of the ADC
        soc.add_constant("GLONASS_LIVE_Q_INVERT", memmap.LIVE_Q_INVERT)
        if vfe_channels:
            soc.add_constant("GLONASS_VFE_BASE", memmap.VFE_BASE)
        if pps_pad is not None:
            from cores.pps import PPSGen

            if vfe_channels:
                # harness: the virtual front end's samples exist only in sys -- compare on the hub's output there
                soc.pps = PPSGen(pps_pad, ClockSignal("sys"), hub.valid, hub.index, hub.valid, memmap.SYS_CLK_HZ)
            else:
                # live: the hub's CLKOUT-domain write index; comparison and IO register on CLKOUT (interface v1.1)
                soc.pps = PPSGen(pps_pad, clk_adc, hub.wr_valid, hub.wr_index, Constant(1, 1), memmap.SYS_CLK_HZ)
            soc.add_constant("GLONASS_PPS_BALL", pps_ball or "?")
            soc.add_constant("GLONASS_PPS_ON_CLKOUT", int(not vfe_channels))  # 0: harness, edges on sys
    port = soc.sdram.crossbar.get_port(mode="write", data_width=16) if hasattr(soc, "sdram") else None
    soc.capture = SampleCapture(pads, clk_adc, port, soc.clkmon.clkout_present, capture_fifo_depth,
                                bram_bytes=0 if port is not None else capture_bram_bytes, hub=hub)
    if port is None and capture_bram_bytes:
        # CPU read side of the BRAM capture buffer, at the SDRAM buffer's address (cached like
        # main RAM: firmware flushes the D-cache before reading a new capture).
        from litex.soc.integration.soc import SoCRegion
        from litex.soc.interconnect import wishbone

        soc.capture_buf = wishbone.SRAM(soc.capture.mem, read_only=True)
        soc.bus.add_slave("capture_buf", soc.capture_buf.bus,
                          SoCRegion(origin=memmap.CAPTURE_BASE, size=capture_bram_bytes, mode="r", cached=True))

    # The LED (the green DS1, ball B5): CSR bit0 override, bit1 = the LED (firmware/gnss/led_status.h).  The
    # pad is driven with the board's polarity, so a set bit always lights it (soc.h
    # GLONASS_LED_ACTIVE_HIGH_FIXED).  Gateware default: the heartbeat -- clkout_present is no news on a
    # board whose every clock is CLKOUT.
    hb = Signal(25)
    soc.sync += hb.eq(hb + 1)  # 48e6 / 2^25 = 1.43 Hz
    soc.ledctl = LedOverride()  # not "leds": the BIOS then expects a LedChaser-style leds_out CSR
    on = Mux(soc.ledctl.override, soc.ledctl.lit[0], hb[24])
    if soc.max2769b.led_active is not None:
        # the CLKOUT watchdog takes the LED while it handles an outage (sys has no clock then): one ~60 ms
        # flash per attempt (gateware/rtl/max2769b_wdog.v)
        on = Mux(soc.max2769b.led_active, soc.max2769b.led, on)
    soc.comb += led.eq(on if led_active_high else ~on)
    soc.add_constant("GLONASS_LED_ACTIVE_HIGH_FIXED", 1)


class LedOverride(LiteXModule):
    """bit0 override, bit1 = the LED."""

    def __init__(self):
        self._control = CSRStorage(fields=[CSRField("override", size=1), CSRField("led", size=1)])
        self.override = self._control.fields.override
        self.lit = Cat(self._control.fields.led)
