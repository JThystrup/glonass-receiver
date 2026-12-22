"""Board profiles: what the gateware, the firmware build and the host tools must know about a board.

One record per board, and the one place these facts live.  Stdlib only (dataclasses, fractions): the
repo venv imports it as ``glonass.boards``, the LiteX venv loads it by path (gateware/litex/memmap.py
``board()``), so it must not import numpy or the rest of glonass.

    carrier       the GLONASS carrier, Rev D (hardware/carrier, hardware/FIRMWARE_REQUIRED.md): NO
                  oscillator -- the FPGA's only clock is the RF module's CLKOUT_19M2 on ball A7 (the
                  MAX2769B drives it from power-up: PLLCONF REFOUTEN = 1 by default) and, only while
                  the FT2232H is in 245 synchronous FIFO mode, FT_CLK60 on K16.  W25Q16RV (2 MiB, x1 /
                  x2 only: FW-14), W9825G6KB SDRAM (32 MiB, FW-12), one green LED, the bring-up UART on
                  test points TP6 / TP7 (default) or the STM32 SPI link (docs/MCU_LINK.md, soc.py --host-link
                  mcu_spi), JTAG header J2 for a SEGGER J-Link (openFPGALoader).

The records are the place to start for another board with the same FPGA (LFE5U-25F-6BG256C, caBGA256): the RTL,
the CSR map and the firmware stay the same, and only what is listed here differs.  The PPS output of the receiver
SoCs (gateware/litex/cores/pps.py, soc.py --pps-pin) goes to ``Board.pps``: TP6 (D5), in the --host-link mcu_spi
builds only (TP6 is the bring-up UART's TX otherwise).  gateware/litex/memmap.py's module constants repeat the
default board's numbers, and memmap asserts at import that the two agree.  Checked by tests/test_boards.py: flash
regions inside the part and disjoint, built images inside their regions, FW-9 for every clock, every ball against
the board's .lpf.
"""

from __future__ import annotations

from dataclasses import dataclass
from fractions import Fraction
from pathlib import Path

SYS_HZ = 48_000_000  # the firmware's 48 MHz constants (hal.h HAL_TICK_HZ, UART tuning words)
CLK96_HZ = 96_000_000  # correlator clock, 19.2 MHz x 5 (FW-9: never 100 MHz)
LFE5U_25F_IDCODE = 0x41111043  # JTAG IDCODE of the LFE5U-25F (openFPGALoader --detect)


@dataclass(frozen=True)
class Pin:
    """One named ball.  ``port`` is the board .lpf's port name (``lpf=False``: not in the .lpf, from
    the LiteX platform or the configuration pins)."""

    port: str
    ball: str
    note: str = ""
    lpf: bool = True


@dataclass(frozen=True)
class RefClock:
    """A clock that enters the FPGA from the board."""

    port: str
    ball: str
    hz: int
    source: str
    always: bool  # True: runs whenever the board is powered; False: needs the RF module / a host mode
    note: str = ""


@dataclass(frozen=True)
class PllOut:
    """One EHXPLLL output.  A pin may be listed twice with two roles when two builds use it for two
    different clocks (CLKOS2: the 72 MHz flash PHY clock of one XIP option, the SDRAM clock of the SDRAM
    SoC); no build uses both, and both are FW-9-checked."""

    pin: str  # EHXPLLL output: CLKOP, CLKOS, CLKOS2, CLKOS3
    div: int
    role: str  # sys, sys_ps, clk96, flash, feedback
    note: str = ""


_FEEDBACK_PIN = {"CLKOP": "CLKOP", "CLKOS": "CLKOS", "CLKOS2": "CLKOS2", "CLKOS3": "CLKOS3",
                 "INT_OP": "CLKOP", "INT_OS": "CLKOS", "INT_OS2": "CLKOS2", "INT_OS3": "CLKOS3"}


@dataclass(frozen=True)
class Pll:
    """An EHXPLLL with every divider written out (FW-9: the tools never choose a VCO)."""

    name: str  # instance name in the netlist (the FW-9 gate prints it)
    where: str  # what instantiates it
    ref: str  # RefClock.port
    ref_hz: int
    clki_div: int
    clkfb_div: int
    feedback: str  # FEEDBK_PATH
    outputs: tuple[PllOut, ...]
    note: str = ""

    def out(self, pin: str, role: str | None = None) -> PllOut:
        """The output on ``pin`` (``role`` picks one of a pin listed with two roles)."""
        got = [o for o in self.outputs if o.pin == pin and role in (None, o.role)]
        if len(got) != 1:
            raise KeyError(f"PLL {self.name}: {len(got)} outputs on {pin}" + (f" with role {role}" if role else "")
                           + " (a pin with two roles needs the role)")
        return got[0]

    def role_out(self, role: str) -> PllOut:
        """The one output with this role."""
        got = [o for o in self.outputs if o.role == role]
        if len(got) != 1:
            raise KeyError(f"PLL {self.name}: {len(got)} outputs with role {role}")
        return got[0]

    @property
    def vco_hz(self) -> Fraction:
        """ref / CLKI_DIV x CLKFB_DIV x <divider of the output that closes the loop>."""
        return Fraction(self.ref_hz, self.clki_div) * self.clkfb_div * self.out(_FEEDBACK_PIN[self.feedback]).div

    @property
    def pfd_hz(self) -> Fraction:
        return Fraction(self.ref_hz, self.clki_div)

    def hz(self, pin: str, role: str | None = None) -> Fraction:
        return self.vco_hz / self.out(pin, role).div

    def role_hz(self, role: str) -> list[Fraction]:
        return [self.vco_hz / o.div for o in self.outputs if o.role == role]


@dataclass(frozen=True)
class Led:
    colour: str
    port: str  # .lpf port
    ball: str
    csr_bit: int  # ledctl_control bit that drives it (bit 0 is the firmware override)
    active_high: bool | None  # None = unknown
    measured: bool  # polarity seen on the bench (False: from the schematic / netlist only)
    note: str = ""


@dataclass(frozen=True)
class FlashRegion:
    name: str  # bitstream, bios, firmware, scenario
    offset: int
    size: int
    note: str = ""

    @property
    def end(self) -> int:  # exclusive
        return self.offset + self.size


@dataclass(frozen=True)
class Flash:
    """The SPI configuration flash.  The memory-mapped window of the LiteX SoC is the first ``size``
    bytes at memmap.SPIFLASH_BASE; ``regions`` is the board's layout of it."""

    part: str
    jedec_id: int  # manufacturer << 16 | device ID (9Fh)
    size: int
    erase_block: int  # the 64 KiB sector every region is aligned to
    cs_n: str
    dq: tuple[str, ...]  # IO0 (MOSI), IO1 (MISO), [IO2, IO3] as wired to the FPGA
    read_modes: tuple[str, ...]  # what the wiring allows: 1x, 2x (1-1-2), 4x (1-1-4)
    xip_mode: str  # the XIP SoC's read mode
    xip_clk_hz: int  # the XIP SoC's flash clock: bursts on every cache refill, also during RF sampling
    loader_clk_hz: int  # ROM-BIOS (bram) builds: boot-time reads and flash writes only
    addr_limit: int  # 3-byte-address opcodes reach this far
    regions: tuple[FlashRegion, ...]

    def region(self, name: str) -> FlashRegion:
        for r in self.regions:
            if r.name == name:
                return r
        raise KeyError(f"flash region {name!r} not on this board ({', '.join(r.name for r in self.regions)})")

    def has(self, name: str) -> bool:
        return any(r.name == name for r in self.regions)

    @property
    def bus_width(self) -> int:
        return {"1x": 1, "2x": 2, "4x": 4}[self.xip_mode]


@dataclass(frozen=True)
class Sdram:
    part: str
    size: int
    width: int
    status: str
    # soc.py --sdram-phase default: the SDRAM clock (sys_ps through an output DDR register) against sys, in
    # degrees.  The controller runs at sys (48 MHz, 1:1), CAS latency 2.
    phase_deg: float = 180.0


@dataclass(frozen=True)
class HostLink:
    """How the PC reaches the SoC's "uart" (the BIOS console and the receiver's byte stream).  kind uart: a
    UART on two balls; kind mcu_spi: the FPGA <-> STM32 SPI link (docs/MCU_LINK.md), the STM32 forwarding the
    stream to its USB CDC port -- the same CSRs for the CPU either way (gateware/litex/cores/mculink.py)."""

    kind: str  # soc.py --host-link: uart | mcu_spi
    tx: Pin  # towards the PC: UART TX, or MOSI
    rx: Pin  # from the PC: UART RX, or MISO
    baud: int  # the SoC's reset baud (LiteX BIOS); the receiver firmware may move it (gnss_cfg.h); mcu_spi: nominal
    usb: tuple[int, int] | None  # VID:PID the PC sees for this port (None: any USB-UART dongle, give --port)
    note: str = ""
    extra: tuple[Pin, ...] = ()  # mcu_spi: NSS, SCK


@dataclass(frozen=True)
class PpsPin:
    """A ball the PPS output can drive (gateware/litex/cores/pps.py, soc.py --pps-pin <ball>); a board's first
    PpsPin is its default.  LVCMOS33 at drive_ma / slew, no pull.  host_link: the ball is free only in builds
    with that soc.py --host-link (it is otherwise the link's)."""

    pin: Pin
    gnd: str  # where the probe / the Raspberry Pi's ground goes
    host_link: str | None = None
    drive_ma: int = 8
    slew: str = "SLOW"
    note: str = ""


@dataclass(frozen=True)
class Programmer:
    kind: str  # openfpgaloader:jlink
    tool: str  # the repository script that does it
    cables: tuple[tuple[str, int, int], ...] = ()  # openFPGALoader cable name, USB VID, PID
    note: str = ""


@dataclass(frozen=True)
class Board:
    name: str
    title: str
    lpf: str  # repo-relative constraint file (gateware/litex/platforms/ reads its pins from it)
    ref_clocks: tuple[RefClock, ...]
    plls: tuple[Pll, ...]
    reset: Pin  # active-low reset input of the SoC (resets the PLL and the sys domain)
    leds: tuple[Led, ...]
    flash: Flash
    main_ram: tuple[str, ...]  # soc.py --main-ram values the board supports
    sdram: Sdram | None
    host_link: HostLink  # the default (soc.py --host-link default)
    programmer: Programmer
    id_tag: str  # CONFIG_IDENTIFIER "GLONASS-L1 LiteX SoC on <id_tag>", firmware ID "GLONASS-L1 <id_tag> fw v3.0"
    device: str = "LFE5U-25F-6BG256C"
    idcode: int = LFE5U_25F_IDCODE
    sysconfig: str | None = None  # LPF SYSCONFIG preferences (None: the tool defaults, MCCLK 2.4 MHz)
    mcclk_hz: int = 2_400_000  # configuration clock while the FPGA loads from the flash
    extra_clocks: tuple[tuple[str, int], ...] = ()  # other clocks the gateware drives out (where, Hz)
    test_points: tuple[Pin, ...] = ()
    notes: tuple[str, ...] = ()
    alt_host_links: tuple[HostLink, ...] = ()  # the other soc.py --host-link choices
    pps: tuple[PpsPin, ...] = ()  # PPS output balls, the default first (soc.py --pps-pin)

    @property
    def host_links(self) -> tuple[HostLink, ...]:
        return (self.host_link, *self.alt_host_links)

    def pps_pin(self, ball: str | None, host_link: str | None = None) -> PpsPin | None:
        """The PPS ball of a receiver build: ``ball`` (None: the board's default -- the first PpsPin usable with
        ``host_link`` -- or None when there is none; "none": no PPS).  KeyError: not a PPS ball of this board;
        ValueError: the ball is taken by that host link."""
        kind = self.host_link_of(host_link).kind
        if ball is None:
            return next((p for p in self.pps if p.host_link in (None, kind)), None)
        if ball.lower() == "none":
            return None
        got = [p for p in self.pps if p.pin.ball.upper() == ball.upper()]
        if not got:
            raise KeyError(f"{self.name}: no PPS ball {ball!r} (this board: {', '.join(p.pin.ball for p in self.pps) or 'none'})")
        if got[0].host_link not in (None, kind):
            raise ValueError(f"{self.name}: the PPS ball {got[0].pin.ball} is the {kind} host link's; it is free only "
                             f"with --host-link {got[0].host_link}")
        return got[0]

    def host_link_of(self, kind: str | None) -> HostLink:
        """The host link of ``kind`` (None: the default)."""
        for h in self.host_links:
            if kind in (None, h.kind):
                return h
        raise KeyError(f"{self.name}: no host link {kind!r} (this board: {', '.join(h.kind for h in self.host_links)})")

    def clock(self, port: str) -> RefClock:
        return next(c for c in self.ref_clocks if c.port == port)

    def pll(self, name: str) -> Pll:
        return next(p for p in self.plls if p.name == name)

    @property
    def sys_pll(self) -> Pll:
        """The PLL that makes the sys clock."""
        return next(p for p in self.plls if any(o.role == "sys" for o in p.outputs))

    @property
    def single_led(self) -> bool:
        return len(self.leds) == 1

    def clocks(self) -> list[tuple[str, Fraction, str]]:
        """Every frequency on the board as (where, MHz, kind).  kind: 'run' = runs while the receiver
        runs (FW-9 clock rule), 'flash' = a SPI flash clock (FW-9 flash rule: allowlisted and clear of
        the occupied channels), 'config' = only while the FPGA configures itself (before anything else
        runs; listed, not gated)."""
        mhz = lambda hz: Fraction(hz) / 1_000_000  # noqa: E731
        out = [(f"{c.port} ({c.source})", mhz(c.hz), "run") for c in self.ref_clocks]
        for p in self.plls:
            out.append((f"EHXPLLL {p.name} VCO", mhz(p.vco_hz), "run"))
            out.extend((f"EHXPLLL {p.name} {o.pin} ({o.role})", mhz(p.vco_hz / o.div), "run") for o in p.outputs)
        out.extend((where, mhz(hz), "run") for where, hz in self.extra_clocks)
        out.append((f"SPI flash, XIP {self.flash.xip_mode}", mhz(self.flash.xip_clk_hz), "flash"))
        out.append(("SPI flash, ROM-BIOS builds", mhz(self.flash.loader_clk_hz), "flash"))
        out.append(("MCCLK (configuration from the flash)", mhz(self.mcclk_hz), "config"))
        return out


# ------------------------------------------------------------------------------------ carrier
# Facts from the Rev D design: hardware/lib/carrier_pin_allocation.json -> gateware/boards/carrier.lpf
# (balls), hardware/carrier/glonass_carrier.kicad_pcb (LED / button / test-point parts), FIRMWARE_REQUIRED
# FW-8 (MCU clock), FW-9 (the clock plan: docs/fpga/clocks.md), FW-14 (flash x1/x2).
CARRIER = Board(
    name="carrier",
    title="GLONASS carrier, Rev D",
    lpf="gateware/boards/carrier.lpf",
    ref_clocks=(
        RefClock("clkout_19m2", "A7", 19_200_000, "MAX2769B CLKOUT via J3", False,
                 "PT29A / PCLKT0_0.  The ONLY clock with the bring-up host link: every SoC clock comes from it, so "
                 "without the RF module the configured FPGA does nothing (cores/crg.py CarrierCRG)"),
        RefClock("ft_clk60", "K16", 60_000_000, "FT2232H channel A CLKOUT", False,
                 "PCLKT2_0; only while the host keeps the FT2232H in 245 synchronous FIFO mode (FW-11); "
                 "unused by the bring-up SoC"),
    ),
    plls=(
        Pll("glonass_sys_pll", "gateware/litex/cores/crg.py CarrierCRG", "clkout_19m2", 19_200_000,
            clki_div=1, clkfb_div=5, feedback="INT_OS3",
            outputs=(PllOut("CLKOP", 12, "sys"),
                     PllOut("CLKOS", 6, "clk96", "correlator clock, phase-related to sys"),
                     PllOut("CLKOS2", 8, "flash", "72 MHz: the flash PHY of soc.py --xip-flash-36mhz only (XIP)"),
                     PllOut("CLKOS2", 12, "sys_ps", "48 MHz at --sdram-phase: the SDRAM clock of --main-ram sdram only"),
                     PllOut("CLKOS3", 6, "feedback", "internal feedback only")),
            note="VCO 576 = 19.2 x 30; the FPGA's second EHXPLLL stays free (for an FT_CLK60 fallback)"),
    ),
    reset=Pin("btn_n", "C5", "SW1 to GND, R31 10 k pull-up to +3V3_DIG (Rev D netlist)"),
    leds=(
        Led("green", "led", "B5", 1, True, True,
            "Rev D netlist: B5 -> R30 330 R -> DS1 (green 0603) anode, cathode GND = active-high; seen on the "
            "first board (the self-test's flash, docs/CARRIER_BRINGUP.md step 4)"),
    ),
    flash=Flash(
        part="W25Q16RV", jedec_id=0xEF4015, size=2 << 20, erase_block=0x10000,
        cs_n="N8", dq=("T8", "T7"), read_modes=("1x", "2x"),
        xip_mode="2x", xip_clk_hz=24_000_000, loader_clk_hz=12_000_000, addr_limit=16 << 20,
        regions=(
            FlashRegion("bitstream", 0x000000, 0x0C0000, "768 KiB: an uncompressed LFE5U-25 bitstream with every "
                        "EBR initialised is < 720 KB (the receiver SoCs: ~700 KB)"),
            FlashRegion("bios", 0x0C0000, 0x010000, "XIP BIOS (~24 KB)"),
            FlashRegion("firmware", 0x0D0000, 0x040000, "XIP firmware slot (gnss.bin ~116 KiB)"),
            FlashRegion("scenario", 0x110000, 0x0F0000, "GLSC scenario of a harness build (960 KiB: those of "
                        "scripts/make_scenarios.py are 0.57 - 0.86 MB)"),
        )),
    main_ram=("xip", "bram", "sdram"),
    sdram=Sdram("W9825G6KB-6", 32 << 20, 16,
                "LiteDRAM at sys = 48 MHz, CAS latency 2, FW-12 start-up (gateware/litex/cores/sdram.py); on the "
                "first board the boot memtest passes at this phase (docs/CARRIER_BRINGUP.md step 8)",
                # 90 degrees = 5.2 ns: centres the command set-up and the read capture of LiteDRAM's GENSDRPHY at
                # 48 MHz (derivation in cores/sdram.py); 180 degrees would capture at the start of the read window
                phase_deg=90.0),
    # Default: the test-point UART -- it needs no STM32 firmware, and it is the console that debugs the MCU link
    # itself.  The primary image, and the first board, use mcu_spi, the STM32's USB (soc.py --host-link mcu_spi).
    host_link=HostLink("uart", Pin("fpga_tp1", "D5", "TP6, top side, 1.5 mm pad"),
                       Pin("fpga_tp2", "E5", "TP7, top side, 1.5 mm pad; PULLMODE=UP in the SoC"),
                       115_200, None,
                       "bring-up link: a 3.3 V USB-UART dongle on TP6 / TP7 + GND (give --port)"),
    alt_host_links=(
        HostLink("mcu_spi", Pin("mcu_spi_mosi", "B3", "MOSI (series R on the board)"),
                 Pin("mcu_spi_miso", "A4", "MISO; PULLMODE=UP in the SoC, so a missing MCU reads 0xFF (bad magic)"),
                 115_200, (0x1209, 0x0001),
                 "the FPGA <-> STM32G474 SPI link (docs/MCU_LINK.md, gateware/litex/cores/mculink.py): FPGA master, "
                 "SCK 12 MHz, 64-byte frames; the STM32 forwards the stream to its USB CDC port on J4 (VID:PID "
                 "1209:0001, the pid.codes test PID firmware/stm32 enumerates as by default -- development only; "
                 "make USB_VID= USB_PID= overrides it).  The board still needs J1 enumerated (or R8 shorted) for "
                 "its power: HW-5",
                 extra=(Pin("mcu_spi_nss", "D4", "NSS (R50 2.2 k pull-up)"), Pin("mcu_spi_sck", "E4", "SCK"))),
    ),
    programmer=Programmer("openfpgaloader:jlink", "scripts/carrier_load.py",
                          cables=(("jlink", 0x1366, 0x0105), ("jlink_base", 0x1366, 0x0101)),
                          note="JTAG header J2 (1 +3V3_DIG, 2 TDO, 3 TDI, 4 TMS, 5 TCK, 6 GND); SRAM loads and "
                               "flash writes at the map offsets"),
    id_tag="carrier",
    sysconfig="CONFIG_IOVOLTAGE=3.3 MCCLK_FREQ=38.8",
    mcclk_hz=38_800_000,
    extra_clocks=(("mcu_clk_19m2 (A3, the STM32's HSE, FW-8: a copy of CLKOUT)", 19_200_000),),
    test_points=(Pin("fpga_tp1", "D5", "TP6"), Pin("fpga_tp2", "E5", "TP7")),
    # PPS on TP6 -- the bring-up UART's TX otherwise, so only in the STM32-link builds
    pps=(
        PpsPin(Pin("fpga_tp1", "D5", "TP6, top side, 1.5 mm pad (row TP2 +3V3_DIG / TP4 +1V1_CORE / TP6 / TP7 at 4 mm: "
                   "keep clips off TP2 and TP4)"),
               gnd="J2 pin 6 (JTAG header) or a GND pin of J6", host_link="mcu_spi"),
    ),
    notes=(
        "no oscillator: without the RF module the configured FPGA has no clock (no LED, no UART)",
        "the clock monitor counts CLKOUT against sys, which is made from CLKOUT: its frequency readings "
        "are self-referenced (always 19.2 / 96 MHz once locked); FT_CLK60 is the only independent reference",
        "XIP reads are 1-1-2 at 24 MHz (IO2 / IO3 of the flash are not wired); the SDRAM SoC (--main-ram sdram) "
        "executes the firmware from the SDRAM and reads the flash only at boot",
    ),
)

BOARDS = {b.name: b for b in (CARRIER,)}
DEFAULT = "carrier"


def get(name: str | None = None) -> Board:
    """The profile of board ``name`` (default: the carrier)."""
    name = name or DEFAULT
    if name not in BOARDS:
        raise KeyError(f"unknown board {name!r} (known: {', '.join(sorted(BOARDS))})")
    return BOARDS[name]


def check(b: Board) -> list[str]:
    """Problems with a profile (empty = consistent): the PLL plan gives sys 48 MHz and clk96 96 MHz,
    every VCO is in the EHXPLLL range, every flash region lies inside the part and on erase blocks,
    no two regions overlap.  Run on every profile at import."""
    probs = []
    sys_hz = [f for p in b.plls for f in p.role_hz("sys")]
    clk96 = [f for p in b.plls for f in p.role_hz("clk96")]
    if not sys_hz or any(f != SYS_HZ for f in sys_hz):
        probs.append(f"{b.name}: sys clock(s) {[float(f) for f in sys_hz]} Hz, must be {SYS_HZ}")
    if not clk96 or any(f != CLK96_HZ for f in clk96):
        probs.append(f"{b.name}: clk96 clock(s) {[float(f) for f in clk96]} Hz, must be {CLK96_HZ}")
    for p in b.plls:
        seen: dict[str, list[str]] = {}
        for o in p.outputs:
            seen.setdefault(o.pin, []).append(o.role)
        for pin, roles in seen.items():
            # a pin may carry two build-time alternatives, never one of the clocks every build has
            if len(roles) != len(set(roles)) or (len(roles) > 1 and set(roles) & {"sys", "clk96", "feedback"}):
                probs.append(f"{b.name}: PLL {p.name} {pin} listed with roles {roles}")
        if p.ref not in {c.port for c in b.ref_clocks}:
            probs.append(f"{b.name}: PLL {p.name} references the unknown clock {p.ref}")
        elif b.clock(p.ref).hz != p.ref_hz:
            probs.append(f"{b.name}: PLL {p.name} assumes {p.ref_hz} Hz on {p.ref}")
        if not 400e6 <= p.vco_hz <= 800e6 or p.vco_hz == 800e6:
            probs.append(f"{b.name}: PLL {p.name} VCO {float(p.vco_hz) / 1e6:g} MHz (400..800, never 800)")
        if p.pfd_hz < Fraction(3_125_000):
            probs.append(f"{b.name}: PLL {p.name} PFD {float(p.pfd_hz) / 1e6:g} MHz < 3.125 MHz")
    f = b.flash
    if f.xip_mode not in f.read_modes or len(f.dq) < f.bus_width:
        probs.append(f"{b.name}: XIP mode {f.xip_mode} needs {f.bus_width} data lines, the board wires {len(f.dq)}")
    regs = sorted(f.regions, key=lambda r: r.offset)
    for r in regs:
        if r.offset % f.erase_block or r.size % f.erase_block or r.size <= 0:
            probs.append(f"{b.name}: flash region {r.name} 0x{r.offset:06X}+0x{r.size:X} is not on {f.erase_block} B blocks")
        if r.end > min(f.size, f.addr_limit):
            probs.append(f"{b.name}: flash region {r.name} ends at 0x{r.end:X}, beyond the {f.part} "
                         f"(0x{min(f.size, f.addr_limit):X})")
    for a, c in zip(regs, regs[1:]):
        if a.end > c.offset:
            probs.append(f"{b.name}: flash regions {a.name} and {c.name} overlap")
    if not regs or regs[0].name != "bitstream" or regs[0].offset != 0:
        probs.append(f"{b.name}: the bitstream must be the first region, at flash offset 0 (the ECP5 boots from it)")
    for name in ("bitstream", "bios", "firmware"):
        if not f.has(name):
            probs.append(f"{b.name}: no flash region {name!r}")
    if ("sdram" in b.main_ram) != (b.sdram is not None):
        probs.append(f"{b.name}: --main-ram sdram needs an SDRAM entry and the other way round")
    elif b.sdram is not None and not 0 <= b.sdram.phase_deg < 360:
        probs.append(f"{b.name}: SDRAM clock phase {b.sdram.phase_deg} degrees (0 .. 360)")
    if "sdram" in b.main_ram and len(b.sys_pll.role_hz("sys_ps")) != 1:
        probs.append(f"{b.name}: --main-ram sdram needs one sys_ps output (the SDRAM clock) on the sys PLL")
    kinds = [h.kind for h in b.host_links]
    if len(kinds) != len(set(kinds)) or not set(kinds) <= {"uart", "mcu_spi"}:
        probs.append(f"{b.name}: host links {kinds} (each of uart / mcu_spi at most once)")
    balls = [p.pin.ball for p in b.pps]
    if len(balls) != len(set(balls)):
        probs.append(f"{b.name}: PPS balls {balls} listed twice")
    for p in b.pps:
        if p.host_link is not None and p.host_link not in kinds:
            probs.append(f"{b.name}: PPS ball {p.pin.ball} needs the host link {p.host_link!r}, which the board lacks")
        if p.drive_ma not in (4, 8, 12, 16) or p.slew not in ("SLOW", "FAST"):
            probs.append(f"{b.name}: PPS ball {p.pin.ball}: LVCMOS33 DRIVE {p.drive_ma} / SLEWRATE {p.slew}")
        # a ball shared with a host link is usable only with ANOTHER link (host_link names it)
        taken = [h.kind for h in b.host_links if p.pin.ball in (h.tx.ball, h.rx.ball, *(e.ball for e in h.extra))]
        if (p.host_link is None and taken) or p.host_link in taken:
            probs.append(f"{b.name}: PPS ball {p.pin.ball} is also a ball of the host link(s) {taken}")
    return probs


def build_board(build_dir) -> str | None:
    """The board a build directory is for: its csr.csv constant glonass_board (gateware/litex/soc.py writes
    it), else a board.txt (builds without a CSR map: gateware/litex/carrier_selftest.py).  None: neither."""
    d = Path(build_dir)
    csv = d / "csr.csv"
    if csv.is_file():
        for line in csv.read_text(encoding="utf-8", errors="replace").splitlines():
            f = line.split(",")
            if len(f) >= 3 and f[0] == "constant" and f[1] == "glonass_board":
                return f[2]
        return None
    txt = d / "board.txt"
    if txt.is_file():
        return txt.read_text(encoding="utf-8").strip() or None
    return None


def bitstream_board(bit) -> str | None:
    """The board a .bit was built for, from its LiteX build directory (<build>/gateware/<name>.bit, build_board);
    None: unknown.  scripts/carrier_load.py refuses anything that is not the carrier's: a bitstream for another
    board drives balls that are inputs or the SDRAM's data lines here."""
    return build_board(Path(bit).resolve().parent.parent)


for _b in BOARDS.values():
    _p = check(_b)
    if _p:
        raise ValueError("glonass/boards.py: " + "; ".join(_p))
del _b, _p
