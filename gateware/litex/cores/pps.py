"""The PPS output: a pulse whose edge falls on a chosen sample index (interface v1.1, docs/guides/pps-timing.md).

gateware/rtl/pps_gen.v does the work; PPSGen is its LiteX wrapper with the CSR bank "pps" (firmware:
``#ifdef CSR_PPS_BASE``; pinned at CSR location 12, memmap.CSR_PINNED_GLONASS).  soc.py adds it to the receiver
SoCs with --host-link mcu_spi (TP6 = FPGA_TP1, ball D5; TP6 is the bring-up UART's TX otherwise).  Ball and pad
settings: glonass/boards.py Board.pps.

CSRs (32-bit, in this order):
    target_lo  rw  sample index of the next rising edge of the (non-inverted) pulse, bits 31..0
    target_hi  rw  bits 47..32 in [15:0]; [31:16] are ignored
    width      rw  pulse width in samples (reset 1,920,000 = 100 ms at 19.2 MSPS); 0 = no pulse (the edge is
                   still counted in FIRED / last)
    period     rw  0 = one-shot; else after each edge the target moves on by `period` samples, still armed
    ctrl       rw  bit0 OUTPUT_EN (0 holds the pin low), bit1 INVERT
    arm        w   any write: latches target / width / period and arms; an arm before the edge replaces the
                   pending target
    status     r   bit0 ARMED, bit1 LATE (sticky until the next arm: the target was not in the future when the
                   arm arrived -- no pulse, ARMED clears), bit2 RUNNING (the CLKOUT-domain heartbeat reached sys
                   within the last ~1 us), bits 8..31 FIRED (edges produced, wrapping)
    last_lo    r   index of the last edge actually produced, bits 31..0
    last_hi    r   bits 47..32 in [15:0], [31:16] read 0
Reset: OUTPUT_EN 0, not armed, pin low.

Interface v1.1, the five points:

1. Width.  Only target mod 2^48 is used: target_hi[31:16] are ignored, last_hi returns bits 47..32 (its upper
   bits read 0).

2. Future test.  The target is in the future iff (target - count) mod 2^48 lies in [1, 2^47), count being the
   index of the sample that arrives on the CLKOUT edge where the arm lands (or of the next one if none arrives
   on it); otherwise LATE.  Modular, so it survives the 2^48-sample wrap (~170 days at 19.2 MSPS) without a
   64-bit counter: one 48-bit subtraction where the arm lands, and per sample only the 48-bit equality.

3. Domain.  sample_hub.v keeps a 48-bit count of the samples written into its live FIFO, in the CLKOUT domain
   (wr_index: loaded from the hub count each time the live stream is armed, +1 per write), equal to the hub
   count -- and so to corr_top's g -- sample for sample; gateware/sim/tb_pps_chain.v checks that for every
   sample.  Live SoCs compare that index on CLKOUT and drive the pin from an IO register (OFS1P3DX in the pad)
   clocked by CLKOUT.  The edge: the RISING edge of CLKOUT at which sample `target` is written into the FIFO,
   i.e. half a CLKOUT period (26.04 ns) after the FALLING edge that sampled it from the J1 pins.  The delay from
   that CLKOUT edge at the FPGA ball to the PPS edge at the PPS ball is fixed for a bitstream and runs through
   dedicated silicon only: CLKOUT input buffer (a PCLK pad) + primary clock network + the pad register's
   clock-to-out + output buffer.  nextpnr does not model it (zero-delay clock tree, no arc for the IOLOGIC
   register); the datasheet bound is tCO <= 6.8 ns (-6, primary clock input without PLL, PIO output register,
   FPGA-DS-02012 Table 3.22) plus the LVCMOS33 8 mA slow-slew adjustment.  It is not yet measured: compare CLKOUT
   and the PPS ball on an oscilloscope.  Harness SoCs (virtual front end) compare in sys on the hub's out_valid /
   out_index, and the IO register runs on sys: the edge follows the sys edge after the hub presents sample
   `target`.

4. CLKOUT stops.  The sample side does not advance: no edge, no count; the pin keeps its level (OUTPUT_EN = 0
   still forces it low: the IO register's asynchronous clear); an arm waits (ARMED 1, LATE 0) until CLKOUT
   returns.  status.RUNNING = 0 once no heartbeat has reached sys for ~1 us.

5. Drops.  What breaks count == g: corr_wb's cdc_drops (a sample lost at the sys -> clk96 FIFO: g falls behind),
   corr_top STATUS.SAMPLE_DROP (two samples in one revolution: g behind), corr_top CTRL.EN = 0 while samples
   flow (not taken: g behind), CTRL.SOFT_RESET (g restarts alone).  samplehub live_drops (a write lost at the
   hub FIFO) keeps count == g -- the lost sample is not counted on either side -- but every later sample is one
   CLKOUT period late against its index, so the index -> time mapping breaks just the same.  A clear or a stream
   stop / restart restarts the mapping by design.  After any of these the PPS is invalid until the firmware has
   re-derived the mapping: firmware/gnss/timing.c stops the PPS at every stream fault.

The CDC: target / width / period are latched in sys at the arm strobe and handed over by a toggle handshake
(a second arm while one is in flight waits for it, so no toggle is ever lost); ARMED / LATE / FIRED / last
come back as ONE snapshot (consistent with each other: a reader that sees the same FIRED before and after
reading last_lo / last_hi has a matching pair), at most ~0.5 us old.  From an arm until a snapshot reflects it,
ARMED reads 1 and LATE 0.
"""

from __future__ import annotations

from math import ceil

from migen import Cat, ClockSignal, Constant, Instance, ResetSignal, Signal

from litex.gen import LiteXModule
from litex.soc.interconnect.csr import CSRField, CSRStatus, CSRStorage

WIDTH_RESET = 1_920_000  # samples: 100 ms at 19.2 MSPS
RTL_FILES_PPS = ("pps_gen.v",)


class PPSGen(LiteXModule):
    """pps_gen.v with the CSR bank above.

    pad       the PPS output pad (one bit)
    sclk      the sample clock: CLKOUT_19M2 (live) or ClockSignal("sys") (harness)
    s_valid / s_index / s_tick
              live: sample_hub wr_valid / wr_index / 1; harness: the hub's out_valid / out_index / out_valid
    sys_clk_freq  for the RUNNING timeout (~1 us of sys cycles)
    """

    def __init__(self, pad, sclk, s_valid, s_index, s_tick, sys_clk_freq: int):
        self._target_lo = CSRStorage(32, description="Sample index of the next rising edge, bits 31..0.")
        self._target_hi = CSRStorage(32, description="[15:0] index bits 47..32; [31:16] ignored (target mod 2^48).")
        self._width = CSRStorage(32, reset=WIDTH_RESET,
                                 description="Pulse width in samples (reset 100 ms at 19.2 MSPS); 0 = no pulse.")
        self._period = CSRStorage(32, description="0 = one-shot; else re-arm at last edge + period samples.")
        self._ctrl = CSRStorage(fields=[
            CSRField("output_en", size=1, description="1: drive the pulse; 0: hold the pin low (reset)."),
            CSRField("invert", size=1, description="1: idle high, the pulse low."),
        ])
        self._arm = CSRStorage(1, description="Any write: latch target / width / period and arm "
                                              "(replaces a pending target).")
        self._status = CSRStatus(fields=[
            CSRField("armed", size=1, offset=0, description="An edge is pending (also while an arm is in flight)."),
            CSRField("late", size=1, offset=1, description="The armed target was not in the future (sticky until "
                                                           "the next arm); nothing fires."),
            CSRField("running", size=1, offset=2, description="The sample clock's heartbeat reached sys within ~1 us."),
            CSRField("fired", size=24, offset=8, description="Edges produced (wrapping)."),
        ])
        self._last_lo = CSRStatus(32, description="Index of the last edge produced, bits 31..0.")
        self._last_hi = CSRStatus(32, description="[15:0] index bits 47..32 of the last edge; [31:16] = 0.")

        hb = ceil(sys_clk_freq / 1_000_000)  # ~1 us of sys cycles
        assert 8 <= hb < 256, hb
        self.hb_timeout = hb
        armed, late, running = Signal(), Signal(), Signal()
        fired, last = Signal(24), Signal(48)
        self.pad = pad
        self.specials += Instance(
            "pps_gen", p_HB_TIMEOUT=Constant(hb, 32),
            i_clk=ClockSignal("sys"), i_rst=ResetSignal("sys"),
            i_target=Cat(self._target_lo.storage, self._target_hi.storage[0:16]),
            i_width=self._width.storage, i_period=self._period.storage,
            i_out_en=self._ctrl.fields.output_en, i_invert=self._ctrl.fields.invert,
            i_arm=self._arm.re,
            o_st_armed=armed, o_st_late=late, o_st_running=running, o_st_fired=fired, o_st_last=last,
            i_sclk=sclk, i_s_valid=s_valid, i_s_index=s_index, i_s_tick=s_tick,
            o_pin=pad,
        )
        self.comb += [
            self._status.fields.armed.eq(armed),
            self._status.fields.late.eq(late),
            self._status.fields.running.eq(running),
            self._status.fields.fired.eq(fired),
            self._last_lo.status.eq(last[0:32]),
            self._last_hi.status.eq(last[32:48]),
        ]
