"""SDRAM of the GLONASS carrier: Winbond W9825G6KB-6 (U10, 32 MiB x16) on LiteDRAM, per
hardware/FIRMWARE_REQUIRED.md FW-12.

soc.py --main-ram sdram builds LiteDRAM's generic SDR PHY at sys (48 MHz, 1:1), CAS latency 2,
an 8 KiB L2 cache and main RAM at 0x40000000 (memmap.MAIN_RAM_BASE); the SDRAM clock is sys_ps (the sys PLL's
CLKOS2 at --sdram-phase, default 90 degrees) through an output DDR register on R5 (cores/crg.py CarrierCRG).
Four things differ from what LiteDRAM builds from its stock parts:

  W9825G6KB       the module class: the -6 grade's figures, tWR / tRRD as 2 clocks at any frequency (Winbond
                  states them in tCK; the stock W9825G6KH6 class gives tWR 1 clock at 66 MHz and below and
                  tRRD 1 clock at 96 MHz)
  init_sequence   FW-12's start-up instead of LiteDRAM's generic SDR one (two AUTO REFRESH and a first mode-
                  register write with A8 set): CKE high and >= 200 us of NOP, PRECHARGE ALL, 8 x AUTO REFRESH,
                  MODE REGISTER SET 0x020 (CL 2, burst length 1, sequential, A12 - A7 = 0).  The BIOS runs it
                  (sdram_init), then memtests 2 MiB and measures the speed, before it boots anything
  CarrierSDRPHY   GENSDRPHY with DQML / DQMH held HIGH while the controller is under software control, i.e.
                  from configuration until the start-up is done (FW-12 step 1); otherwise GENSDRPHY's own DQM
                  (low, high only for the masked bytes of a write)
  start_in_software_control
                  LiteDRAM's DFI injector starts in HARDWARE control, so its refresher would send PRECHARGE ALL
                  + AUTO REFRESH from configuration on, long before the BIOS's start-up; started in software
                  control instead, the SDRAM sees CKE low, DESELECT and DQM high until sdram_init() raises CKE

Controller constants at 48 MHz (tCK 20.833 ns).  FW-12 gives them in clocks at 96 MHz; the nanosecond figures
are the W9825G6KB data sheet's (Rev. A02, -6 grade): tRCD 15 ns -> 1 clock, tRP 15 ns -> 1, tRFC = tRC 60 ns -> 3,
tRAS 42 ns -> 3 (a row stays open at most 100 us: the controller precharges every bank for each refresh, every
7.8 us), tWR 2, tRRD 2, tCCD 1, tWTR 2 (no SDR requirement: LiteDRAM's value for SDR parts, conservative), one
AUTO REFRESH every 375 clocks = 7.8125 us (8192 per 64 ms).  Mode-register cycle tRSC 2 clocks and the start-up
waits are the BIOS's (init_sequence).

SDRAM clock phase.  GENSDRPHY launches a command from its output register at a sys edge X and its input register
captures the read data at X + CL x tCK (LiteDRAM's crossbar takes the data read_latency + 1 = CL + 2 cycles after
it accepted the command; the steerer and the output register account for two of them).  With the SDRAM clock d ns
after sys, leaving the FPGA through the same kind of IO register as the commands (so their clock-to-pad cancels)
plus ~0.4 ns of flight through R49 and 25 mm:
  command / write set-up   d >= tIS 1.5 ns + 0.5 ns (slow clock edge, Winbond note 8) + skew       -> d >= ~2.5 ns
  command / write hold     tCK - d - 0.34 >= tIH 0.8 ns + 0.5 ns                                   -> d <= ~19 ns
  read data set-up         valid at the FPGA ball from SDRAM edge + tCK + tAC 6.0 (+0.5) + 0.4 ns flight, which
                           must come t_su before X + 2 tCK: d <= 13.6 ns - t_co - t_su             -> d <= ~7..10 ns
                           (t_co = the ECP5's output-register clock-to-pad, t_su = input set-up from the pad:
                           ~3-5 ns and ~0.5-1.5 ns assumed, not taken from the data sheet)
  read data hold           tOH 3.0 ns after the next SDRAM edge: met by > 5 ns for any d >= 0
  read -> write turnaround the SDRAM releases DQ by SDRAM edge + 2 tCK + tHZ 6 ns; the next write is driven no
                           earlier than X + 3 tCK + t_co (LiteDRAM's read-to-write wait): ~9 ns gap at 90 degrees
So 90 degrees (5.2 ns) sits in the middle of ~2.5 .. 7-10 ns.  180 degrees would suit a 96 MHz controller that
captures one clock later (CL + 1); with GENSDRPHY at 48 MHz it would sample before the data are valid.  The
bring-up procedure sweeps 45 / 90 / 135 degrees (docs/CARRIER_BRINGUP.md).

96 MHz (FW-12's clock) is a documented option, not built: LiteDRAM's HalfRateGENSDRPHY on the CRG's clk96 as
sys2x (phase-locked to sys), the SDRAM clock from CLKOS2 at divider 6, FW-12's constants as written, and a PHY
that captures read data ONE clock later than GENSDRPHY (read_latency + 1, i.e. CL + 1): at 96 MHz the
read window opens 6.0 ns + t_co + flight after the SDRAM edge, i.e. after the second clk96 edge for every phase
that still meets the command set-up, so it needs that PHY change and not only a clock (docs/CARRIER_BRINGUP.md
'SDRAM at 96 MHz').
"""

from __future__ import annotations

from migen import Constant, Signal

from litex.build.io import SDROutput
from litedram.modules import SDRModule, _SpeedgradeTimings, _TechnologyTimings
from litedram.phy import GENSDRPHY

CL = 2  # CAS latency: tCK(CL2) >= 7.5 ns, 20.8 ns at 48 MHz (10.4 ns at 96 MHz: 39 % margin, FW-12)
MODE_REGISTER = CL << 4  # 0x020: A6..A4 = CL, A3 = 0 sequential, A2..A0 = 000 burst length 1, A12..A7 = 0
STARTUP_NOP_LOOPS = 20000  # >= 19,200 = 200 us at 96 MHz even at one CPU clock per cdelay() loop


class W9825G6KB(SDRModule):
    """Winbond W9825G6KB-6: 4 banks x 8192 rows x 512 columns x 16 bit = 32 MiB."""

    # geometry
    nbanks = 4
    nrows = 8192
    ncols = 512
    # timings: (clocks, ns) pairs take the larger.  tREFI 7.8 us: 64 ms / 8192 is 7812.5 ns, which LiteDRAM's
    # ceil() turns into 376 clocks at 48 MHz (one floating-point ulp over 375) -- 64.2 ms per 8192 refreshes
    technology_timings = _TechnologyTimings(tREFI=7800, tWTR=(2, None), tCCD=(1, None), tRRD=(2, None))
    speedgrade_timings = {"default": _SpeedgradeTimings(tRP=15, tRCD=15, tWR=(2, None), tRFC=(None, 60),
                                                        tFAW=None, tRAS=42)}


def init_sequence(phy_settings, timing_settings):
    """FW-12's start-up as LiteDRAM init-sequence entries (comment, A, BA, command, cdelay loops).  The BIOS's
    sdram_init() issues them through the DFII CSRs in software control; cdelay(n) spins n CPU loops (>= n
    clocks), and the CSR writes between two commands alone take more clocks than any of the waits below."""
    from litedram.init import cmds

    assert phy_settings.nphases == 1 and phy_settings.cl == CL, "FW-12: CAS latency 2, full rate"
    return [
        ("Bring CKE high: NOP / DESELECT >= 200 us, DQM high (FW-12 step 1)",
         0x0000, 0, cmds["CKE"], STARTUP_NOP_LOOPS),
        ("Precharge All, then tRP (step 2)", 0x0400, 0, cmds["PRECHARGE_ALL"], 2),
        *[(f"Auto Refresh {n}/8, then tRC (step 3)", 0x0000, 0, cmds["AUTO_REFRESH"], 6) for n in range(1, 9)],
        (f"Load Mode Register 0x{MODE_REGISTER:03X}: CL={CL}, BL=1, sequential, A8 = 0 (step 4)",
         MODE_REGISTER, 0, cmds["MODE_REGISTER"], 200),
    ]


def _install_init_hook() -> None:
    """Make LiteDRAM's header generator (litedram.init, used by the LiteX Builder for sdram_phy.h) take the
    init sequence a PHY carries in its settings (``glonass_init_sequence``); any other PHY keeps LiteDRAM's
    stock sequence."""
    import litedram.init as init

    if getattr(init.get_sdr_phy_init_sequence, "glonass_hook", False):
        return
    stock = init.get_sdr_phy_init_sequence

    def get_sdr_phy_init_sequence(phy_settings, timing_settings):
        own = getattr(phy_settings, "glonass_init_sequence", None)
        if own is None:
            return stock(phy_settings, timing_settings)
        return own(phy_settings, timing_settings), None

    get_sdr_phy_init_sequence.glonass_hook = True
    init.get_sdr_phy_init_sequence = get_sdr_phy_init_sequence


class _PadsWithoutDM:
    """The SDRAM pads minus dm: GENSDRPHY then builds no DQM outputs, CarrierSDRPHY adds its own."""

    def __init__(self, pads):
        self._pads = pads

    def __getattr__(self, name):
        if name == "dm":
            raise AttributeError(name)
        return getattr(self._pads, name)


class CarrierSDRPHY(GENSDRPHY):
    """LiteDRAM's GENSDRPHY (1:1, CAS latency 2) with DQML / DQMH forced high while ``dqm_hold`` is 1 (soc.py
    ties it to the DFII's software-control state: the FW-12 start-up), and FW-12's init sequence."""

    def __init__(self, pads, sys_clk_freq):
        self.dqm_hold = Signal(reset=1)
        GENSDRPHY.__init__(self, _PadsWithoutDM(pads), sys_clk_freq, cl=CL)
        p0 = self.dfi.p0
        for i in range(len(pads.dm)):
            # GENSDRPHY's own DQM path (masked bytes of a write) plus the hold, in the same IO register
            self.specials += SDROutput(i=(p0.wrdata_en & p0.wrdata_mask[i]) | self.dqm_hold, o=pads.dm[i])
        self.settings.with_dm = True
        self.settings.glonass_init_sequence = init_sequence
        _install_init_hook()


def start_in_software_control(dfii) -> None:
    """FW-12 step 1 from configuration on: the DFII control register resets to software control with CKE
    low (sel = 0, cke = 0) instead of LiteDRAM's hardware control, so nothing but DESELECT reaches the SDRAM
    until the BIOS's sdram_init() switches to software control with CKE high and runs init_sequence.  The BIOS
    prints the same lines either way ('Switching SDRAM to software control.' / '... hardware control.')."""
    storage = dfii._control.storage
    storage.reset = Constant(0, len(storage))
