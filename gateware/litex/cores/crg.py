"""Clock/reset generator of the GLONASS SoC: one ECP5 PLL with every divider written out (FW-9).

CarrierCRG makes sys (48 MHz) and clk96 (96 MHz) from the RF module's CLKOUT_19M2: the board has no
oscillator (the class has the plan).  Why not LiteX's own ECP5PLL: it searches the VCO itself, so the
VCO and the internal feedback output would be whatever the search lands on (it can land on 160 MHz:
x10 = 1600.0 MHz, inside the band the receiver listens to).

Resets: `rst` (LiteX soc_rst: firmware REBOOT, BIOS 'reboot') and the reset button SW1 hold the sys
domain in reset through `locked`.  Only SW1 also resets the PLL (PLLRST_ENA ENABLED).  `rst` must never
reach the PLL's RST: it is a register in the sys domain, clocked by that PLL, so the clock would stop
with the pulse still high and the SoC would never restart (seen on the first carrier).
`por_done` is a power-on-only flag (reset-less domain, set once after the first PLL lock, cleared only
by FPGA configuration): without the CLKOUT watchdog (soc.py --no-clkout-wdog) the MAX2769B configuration
master uses it instead of the sys reset, so a soft reset never cuts a 3-wire frame short (the MAX2769B
latches whatever it holds on CS_N rising) and never re-sends the configuration.  When the sys clock stops
(SW1, or a lost CLKOUT) and restarts, that master resumes its frame where it paused, with CS_N held low
meanwhile.

The FREQUENCY_PIN_* attributes state the ACHIEVED frequencies (gateware/build.py fw9_check
recomputes them from the dividers and fails on any mismatch).

Phase encoding (same formula LiteX's ECP5PLL uses): phase in 1/8-VCO-cycle steps
p8 = round(deg * div / 45); FPHASE = p8 & 7; CPHASE = (p8 >> 3) + (div - 1).
"""

from migen import ClockDomain, ClockSignal, If, Instance, Signal
from migen.genlib.cdc import MultiReg
from migen.genlib.resetsync import AsyncResetSynchronizer

from litex.build.io import DDROutput
from litex.gen import LiteXModule

import memmap


def _phase(deg: float, div: int) -> tuple[int, int]:
    p8 = round(deg * div / 45)
    return (p8 >> 3) + (div - 1), p8 & 7


def _mhz(x: float) -> str:
    return f"{x:g}"


class CarrierCRG(LiteXModule):
    """The carrier: sys (48 MHz) and clk96 (96 MHz) from CLKOUT_19M2 through ONE EHXPLLL, and the STM32's
    19.2 MHz HSE (FW-8) as a copy of CLKOUT on ball A3.

    The carrier has no oscillator: CLKOUT_19M2 (ball A7, PCLKT0_0) is the FPGA's only clock.  The RF module
    drives it from its power-up (MAX2769B PLLCONF REFOUTEN = 1 by default, no SPI write needed).  The
    dividers are glonass/boards.py's carrier profile:

        CLKI 19.2 MHz / CLKI_DIV 1                   = 19.2 MHz PFD
        feedback: FEEDBK_PATH INT_OS3, CLKOS3_DIV 6  -> 96 MHz, CLKFB_DIV 5 -> 19.2 MHz
        VCO = 19.2 * 5 * 6                           = 576 MHz   as gateware/rtl/pll_96.v: x2 = 1152, x3 = 1728
        CLKOP  = 576 / 12 = 48 MHz -> sys            x33 = 1584, x34 = 1632: clear
        CLKOS  = 576 / 6  = 96 MHz -> clk96          x16 = 1536, x17 = 1632: clear; the correlator clock,
                                                     phase-related to sys
        CLKOS3 = 96 MHz, internal feedback only
        CLKOS2 = 576 / 8  = 72 MHz -> spiflash       x22 = 1584, x23 = 1656: clear; only with_flash_clock
                                                     (soc.py --xip-flash-36mhz: the XIP flash PHY, SCK 36 MHz)
           or  576 / 12 = 48 MHz -> sys_ps       at sdram_phase degrees, only with_sdram_clock (soc.py
                                                     --main-ram sdram): the SDRAM clock through an output DDR
                                                     register on R5; never both

    The second EHXPLLL stays free (an FT_CLK60 fallback).  Loop filter: ecppll's values for this PFD / VCO,
    as in pll_96.v (this loop ran in receiver builds on an earlier development board).

    One clock source has consequences:
      * no RF module, no clock: the configured FPGA does nothing, not even the LED heartbeat;
      * LOCK is not sticky (INT_LOCK_STICKY DISABLED): a lost CLKOUT holds the sys domain in reset instead
        of running it on a dying clock, and the CPU boots again (BIOS, firmware) once the PLL has
        relocked.  SW1 (btn_n) resets the PLL (PLLRST_ENA ENABLED) and so re-arms lock acquisition; the
        firmware's REBOOT and the BIOS 'reboot' (`rst`) reset only the sys domain, through `locked`, with
        the PLL still running (a PLL reset from `rst` would stop the clock that ends the pulse);
      * the clock monitor counts CLKOUT and clk96 against sys, which is made from CLKOUT: it reads exactly
        19.2 / 96 MHz once locked (self-referenced; soc.h GLONASS_CLKMON_SELF_REFERENCED).  The CPU's own
        UART timing (115200 within a few %) is the coarse independent check; FT_CLK60 the only precise one.
    The CLKOUT period constraint is set here (exactly 19.2 MHz: add_period_constraint would round the period
    to 1 ps).

    with_clkout_wdog (default): the MAX2769B configuration master does not run on sys here, because a
    power-up that leaves CLKOUT dead would stop it together with everything else (the first board:
    ~1 power-up in 3 after a back-fed +3V3_DIG).  cores/glonass.py Max2769bConfig then runs
    it on the ECP5's OSCG through a DCCA clock gate (gateware/rtl/max2769b_wdog.v), with a CLKOUT
    watchdog that writes the configuration again until CLKOUT returns; the gate opens on `pll_lock`
    low (the raw LOCK, exported for it) and stays shut while the receiver runs (FW-9).
    """

    def __init__(self, platform, board, clkout, with_reset_pin: bool = True, with_mcu_clock: bool = True,
                 with_flash_clock: bool = False, with_sdram_clock: bool = False, sdram_phase: float | None = None,
                 with_clkout_wdog: bool = True):
        pll = board.sys_pll
        if (pll.ref, pll.feedback) != ("clkout_19m2", "INT_OS3"):
            raise ValueError(f"CarrierCRG: expects the sys PLL fed by clkout_19m2 with INT_OS3 feedback, not {pll}")
        if with_flash_clock and with_sdram_clock:
            raise ValueError("CarrierCRG: CLKOS2 is the XIP flash clock OR the SDRAM clock, not both")
        self.rst = Signal()
        self.cd_sys = ClockDomain()
        self.cd_por = ClockDomain(reset_less=True)
        self.cd_clk96 = ClockDomain()
        if with_flash_clock:
            self.cd_spiflash = ClockDomain()
        if with_sdram_clock:
            self.cd_sys_ps = ClockDomain()
        self.clkout_wdog = with_clkout_wdog  # cores/glonass.py Max2769bConfig: master on the gated OSCG
        self.with_sdram_clock = with_sdram_clock
        self.sdram_phase = (board.sdram.phase_deg if sdram_phase is None else sdram_phase) if with_sdram_clock else None
        self.locked = Signal()
        self.por_done = Signal()  # power-on only: 0 until the first PLL lock after configuration

        ref_mhz = pll.ref_hz / 1e6
        platform.add_platform_command(f'FREQUENCY PORT "{{clk}}" {_mhz(ref_mhz)} MHz;', clk=clkout)
        # SW1 resets the PLL; `rst` only the sys domain (through `locked`): it is clocked by this PLL
        pll_reset, reset = Signal(), Signal()
        if with_reset_pin:
            btn_n = platform.request(board.reset.port)  # SW1, external pull-up
            self.comb += pll_reset.eq(~btn_n)
        self.comb += reset.eq(pll_reset | self.rst)

        div = {o.pin: o.div for o in pll.outputs if o.pin != "CLKOS2"}  # CLKOS2: two roles, below
        mhz = {pin: float(pll.vco_hz / d) / 1e6 for pin, d in div.items()}
        assert (mhz["CLKOP"], mhz["CLKOS"]) == (memmap.SYS_CLK_HZ / 1e6, memmap.CORR_CLK_HZ / 1e6), mhz
        op_c, op_f = _phase(0, div["CLKOP"])
        os_c, os_f = _phase(0, div["CLKOS"])
        fb_c, fb_f = _phase(0, div["CLKOS3"])
        clkop, clkos, clkos3, lock = Signal(), Signal(), Signal(), Signal()
        attrs = [("FREQUENCY_PIN_CLKI", _mhz(ref_mhz)), ("FREQUENCY_PIN_CLKOP", _mhz(mhz["CLKOP"])),
                 ("FREQUENCY_PIN_CLKOS", _mhz(mhz["CLKOS"]))]
        clkos2 = Signal()
        if with_flash_clock or with_sdram_clock:
            # the profile lists CLKOS2 twice: role flash (72 MHz) and role sys_ps (48 MHz, the SDRAM clock)
            os2 = pll.out("CLKOS2", "flash" if with_flash_clock else "sys_ps")
            os2_c, os2_f = _phase(self.sdram_phase or 0, os2.div)
            attrs.append(("FREQUENCY_PIN_CLKOS2", _mhz(float(pll.vco_hz / os2.div) / 1e6)))
            clkos2_params = dict(p_CLKOS2_ENABLE="ENABLED", p_CLKOS2_DIV=os2.div, p_CLKOS2_CPHASE=os2_c,
                                 p_CLKOS2_FPHASE=os2_f, o_CLKOS2=clkos2)
        else:
            clkos2_params = dict(p_CLKOS2_ENABLE="DISABLED")
        self.specials += Instance(
            "EHXPLLL",
            attr=attrs + [
                ("FREQUENCY_PIN_CLKOS3", _mhz(mhz["CLKOS3"])),
                ("ICP_CURRENT", "12"),
                ("LPF_RESISTOR", "8"),
                ("MFG_ENABLE_FILTEROPAMP", "1"),
                ("MFG_GMCREF_SEL", "2"),
            ],
            name=pll.name,
            p_PLLRST_ENA="ENABLED",
            p_INT_LOCK_STICKY="DISABLED",
            p_FEEDBK_PATH=pll.feedback,
            p_CLKI_DIV=pll.clki_div,
            p_CLKFB_DIV=pll.clkfb_div,
            p_CLKOP_ENABLE="ENABLED", p_CLKOP_DIV=div["CLKOP"], p_CLKOP_CPHASE=op_c, p_CLKOP_FPHASE=op_f,
            p_CLKOS_ENABLE="ENABLED", p_CLKOS_DIV=div["CLKOS"], p_CLKOS_CPHASE=os_c, p_CLKOS_FPHASE=os_f,
            p_CLKOS3_ENABLE="ENABLED", p_CLKOS3_DIV=div["CLKOS3"], p_CLKOS3_CPHASE=fb_c, p_CLKOS3_FPHASE=fb_f,
            i_CLKI=clkout,
            i_RST=pll_reset,
            i_STDBY=0,
            o_CLKOP=clkop,
            o_CLKOS=clkos,
            o_CLKOS3=clkos3,
            o_LOCK=lock,
            **clkos2_params,
        )
        self.pll_lock = lock  # raw LOCK (asynchronous): the CLKOUT watchdog's clock gate opens on it
        self.comb += [
            self.locked.eq(lock & ~reset),
            self.cd_sys.clk.eq(clkop),
            self.cd_por.clk.eq(clkop),
            self.cd_clk96.clk.eq(clkos),
        ]
        self.specials += [
            AsyncResetSynchronizer(self.cd_sys, ~self.locked),
            AsyncResetSynchronizer(self.cd_clk96, ~self.locked),
        ]
        if with_flash_clock:
            self.comb += self.cd_spiflash.clk.eq(clkos2)
            self.specials += AsyncResetSynchronizer(self.cd_spiflash, ~self.locked)
        if with_sdram_clock:
            assert float(pll.vco_hz / pll.out("CLKOS2", "sys_ps").div) == memmap.SYS_CLK_HZ
            self.comb += self.cd_sys_ps.clk.eq(clkos2)
            self.specials += AsyncResetSynchronizer(self.cd_sys_ps, ~self.locked)
            # sys_ps through an output DDR register (D0 = 1, D1 = 0): a copy of sys_ps at R5, leaving the FPGA
            # through the same kind of IO register as the SDRAM commands (cores/sdram.py: the phase budget)
            self.specials += DDROutput(1, 0, platform.request("sdram_clock"), ClockSignal("sys_ps"))
        lock_por = Signal()
        self.specials += MultiReg(lock, lock_por, "por")
        self.sync.por += If(lock_por, self.por_done.eq(1))
        if with_mcu_clock:
            # FW-8: the STM32 runs on HSI16 (x100 = 1600.000 MHz, inside k = -4 / -3) until it sees its HSE.
            # A copy of CLKOUT through an output DDR register (no PLL in the path); the .lpf gives the pad
            # DRIVE=4 SLEWRATE=SLOW.  19.2 MHz is the reference itself (FW-9 allowlist, x83 = 1593.6 MHz).
            self.specials += DDROutput(1, 0, platform.request("mcu_clk_19m2"), clkout)
