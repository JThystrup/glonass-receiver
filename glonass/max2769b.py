"""MAX2769B configuration register construction.

Three of this project's dead-board failures are *register defaults*, not wiring errors: the
part powers up, draws correct current, asserts its lock detect, and receives nothing -- or,
worse, receives half of the signal. No amount of correct copper prevents any of them, and no
schematic review catches them. So the required values live here as executable constants with
tests, and ``hardware/FIRMWARE_REQUIRED.md`` mirrors this module rather than the other way
round.

Authority
---------
Every bit position, encoding and power-on default below is taken from the **MAX2769B**
datasheet, Maxim/Analog Devices document **19-5875 Rev 2** (28 pages). Page and table
references in the comments are to that document:

* Table 5  (p.18)     register addresses, ``A3:A0``
* Table 6  (p.19)     power-on-reset words, ``PGM = 0``
* Table 7  (p.19)     Configuration 1, address ``0000``
* Table 8  (p.20)     Configuration 2, address ``0001``
* Table 9  (p.20-21)  Configuration 3, address ``0010``
* Table 10 (p.21-22)  PLL Configuration, address ``0011``
* Table 11/12 (p.22)  ``DIV`` / ``FDIV``
* Table 13 (p.22)     ``STRM``, address ``0110`` (all 28 bits reserved)
* Table 14 (p.23)     ``CLK``, address ``0111`` (fractional clock divider)
* Table 4 + Figure 5 (p.18), "Serial Interface, Address, and Bit Assignments" (p.17), and
  the ``SCLK``/``CS`` pin descriptions (p.11-12): the 3-wire protocol
* p.15, "ADC": output bit order -- MSB (sign) on ``I1``/``Q1``, LSB (magnitude) on ``I0``/``Q0``

The older, non-B MAX2769 (document 19-0791) is a different part, and a register set written for
it is wrong here. Three fields need care:

* ``FBW`` -- the B's register table (Table 7, p.19) marks code ``11`` *Reserved* and makes
  ``01`` the 9.66 MHz setting (the non-B part's ``01`` was 8 MHz and ``11`` was 18 MHz). The
  same document's AC table (p.3, FILTER RESPONSE) still characterises code ``11`` as
  "Lowpass 3dB Bandwidth, FBW = 11: 9 MHz" (a 9 MHz single-sided = 18 MHz two-sided lowpass
  corner, lowpass mode only), and the p.13 prose lists "2.5MHz, 4.2MHz, 9.66MHz, or ..."
  with a dangling fourth option -- so ``11`` is *undocumented in the register table*, not
  proven absent. This module defaults to ``01`` and refuses ``11`` unless explicitly opted
  in (``config1(..., allow_reserved_fbw=True)``), so the one datasheet-characterised
  wider fallback stays reachable if the k = -7 band edge (about -4.45 MHz at zero-IF vs the
  9.66 MHz filter's +/-4.83 MHz corner) proves attenuated on the bench.
* ``PLLCONF`` D18:D14 -- ``XTALCAP`` on the MAX2769, *Reserved* (POR ``10000``) on the B, where it
  must keep that value.
* ``CONF2`` D27 ``IQEN`` -- POR is 0 (I channel only), so CONF2 has to be written.

Each is called out inline where the value is built.

3-wire serial protocol (what the RTL must shift out)
----------------------------------------------------
* One frame is 32 bits: 28 data bits followed by 4 address bits. p.17: *"A 32-bit word, with
  the MSB (D27) being sent first, is clocked into a serial shift register when the chip-select
  signal is asserted low."* Figure 5 (p.18) labels the ``SDATA`` sequence
  ``DATA MSB ... DATA LSB, ADDR MSB ... ADDR LSB`` -- i.e. ``D27..D0`` then ``A3..A0``.
  See :func:`serial_frame` and :func:`frame_bits`.
* ``SDATA`` is sampled on the **rising** edge of ``SCLK`` (pin 9 description, p.11: *"Data is
  clocked in on the rising edge of the SCLK"*).
* ``CS`` is active-low and frames the word (pin 10, p.12: *"Set CS low to allow serial data to
  shift in. Set CS high when the loading action is completed"*). It must return high between
  frames for at least one clock (``tCSW``, Table 4).
* Timing, Table 4 (p.18), typical: ``tCSS`` 10 ns, ``tDS`` 10 ns, ``tDH`` 10 ns, ``tCH`` 25 ns,
  ``tCL`` 25 ns, ``tCSH`` 10 ns, ``tCSW`` 1 clock. That bounds ``SCLK`` at 20 MHz; the design
  runs it at 1 MHz or below.
"""

from __future__ import annotations

from dataclasses import dataclass

# --------------------------------------------------------------------------
# Register addresses -- Table 5, p.18, "ADDRESS (A3:A0)"
# --------------------------------------------------------------------------
ADDR_CONF1 = 0b0000
ADDR_CONF2 = 0b0001
ADDR_CONF3 = 0b0010
ADDR_PLLCONF = 0b0011
ADDR_DIV = 0b0100
ADDR_FDIV = 0b0101
ADDR_STRM = 0b0110
ADDR_CLK = 0b0111
ADDR_TEST1 = 0b1000
ADDR_TEST2 = 0b1001

# --------------------------------------------------------------------------
# Power-on-reset words, verbatim -- Table 6, p.19, column "POWER-ON RESET, PGM = 0 (hex)"
# --------------------------------------------------------------------------
DEFAULT_CONF1 = 0xA2919A3
DEFAULT_CONF2 = 0x055028C
DEFAULT_CONF3 = 0xEAFE1DC
DEFAULT_PLLCONF = 0x9EC0008
DEFAULT_DIV = 0x0C00080
DEFAULT_FDIV = 0x8000070
DEFAULT_STRM = 0x8000000
DEFAULT_CLK = 0x10061B2
# CONF3 D13 / D12 -- PGAIEN / PGAQEN.  Table 9 (p.20-21) marks both "reserved" (POR 1 / 0), but
# Analog Devices' MAX2769B application material states: "In the MAX2769B Configuration 3 register,
# bits 13 and 12 enable the I and Q Programmable Gain Amplifiers (PGA), respectively.  These bits are
# marked 'reserved' in Table 9 of the datasheet."  The EV-kit default is PGAIEN = 1, PGAQEN = 0, so
# with IQEN = 1 but PGAQEN left at its power-on 0 the Q outputs stay static.  Measured on hardware with
# CONF3 = 0xEAFE1DC: I0/I1 toggled normally (magnitude density 0.30), Q1 stuck high and Q0 stuck low at
# the MAX2769B pins themselves.  See conf3().
CONF3_PGAIEN = 13
CONF3_PGAQEN = 12
# TEST1 / TEST2 -- Table 5, p.18: "Reserved for test mode."  Kept for reference; never written (FW-10).
DEFAULT_TEST1 = 0x1E0F401
DEFAULT_TEST2 = 0x28C0402

# --------------------------------------------------------------------------
# Field positions
# --------------------------------------------------------------------------
# Configuration 1 (address 0000) -- Table 7, p.19.
# Bits 25:16 are four RESERVED fields on the B (they were the LNA/LO/mixer bias currents on
# the non-B part). They are written at their POR values, never changed.
CONF1_CHIPEN = 27
CONF1_IDLE = 26
CONF1_RESERVED_25_22 = 22  # [25:22], POR 1000
CONF1_RESERVED_21_20 = 20  # [21:20], POR 10
CONF1_RESERVED_19_18 = 18  # [19:18], POR 10
CONF1_RESERVED_17_16 = 16  # [17:16], POR 01
CONF1_MIXPOLE = 15
CONF1_LNAMODE = 13  # [14:13]
CONF1_MIXEN = 12
CONF1_ANTEN = 11
CONF1_FCEN = 5  # [10:5]
CONF1_FBW = 3  # [4:3]
CONF1_F3OR5 = 2
CONF1_FCENX = 1
CONF1_FGAIN = 0

CONF1_RESERVED_25_22_POR = 0b1000
CONF1_RESERVED_21_20_POR = 0b10
CONF1_RESERVED_19_18_POR = 0b10
CONF1_RESERVED_17_16_POR = 0b01

# Configuration 2 (address 0001) -- Table 8, p.20.
CONF2_IQEN = 27
CONF2_GAINREF = 15  # [26:15], 12 bits, POR 170d
CONF2_RESERVED_14_13 = 13  # [14:13], POR 00
CONF2_AGCMODE = 11  # [12:11]
CONF2_FORMAT = 9  # [10:9]
CONF2_BITS = 6  # [8:6]
CONF2_DRVCFG = 4  # [5:4]
CONF2_RESERVED_3 = 3  # POR 1
CONF2_RESERVED_2 = 2  # Table 8 row says POR 0; Table 6 word 0x055028C has it set -- see conf2()
CONF2_DIEID = 0  # [1:0]

# PLL Configuration (address 0011) -- Table 10, p.21 (D27:D10) and p.22 (D9:D0).
PLLCONF_RESERVED_27 = 27  # POR 1
PLLCONF_RESERVED_26_25 = 25  # [26:25], POR 00
PLLCONF_REFOUTEN = 24  # "Clock buffer enable", POR 1 -- this is what drives CLKOUT
PLLCONF_RESERVED_23 = 23  # POR 1
PLLCONF_REFDIV = 21  # [22:21], POR 11 = CLKOUT at the XTAL frequency
PLLCONF_IXTAL = 19  # [20:19], POR 01 = buffer normal current
# D18:D14 -- Table 10, p.21, verbatim row: "RESERVED 18:14 10000 --".  This field was XTALCAP on
# the non-B MAX2769. On the B it is RESERVED and must be left at its POR value.
PLLCONF_RESERVED_18_14 = 14  # [18:14]
PLLCONF_RESERVED_18_14_POR = 0b10000
PLLCONF_LDMUX = 10  # [13:10], POR 0000
PLLCONF_ICP = 9
PLLCONF_PFDEN = 8
PLLCONF_RESERVED_7 = 7  # POR 0
PLLCONF_RESERVED_6_4 = 4  # [6:4], POR 000 (CPTEST on the non-B part)
PLLCONF_INT_PLL = 3
PLLCONF_PWRSAV = 2
PLLCONF_RESERVED_1_0 = 0  # [1:0], POR 00

# PLL divider registers -- Tables 11 and 12, p.22
DIV_NDIV = 13  # [27:13], POR 1536d
DIV_RDIV = 3  # [12:3], POR 16d
DIV_RESERVED_2_0 = 0  # [2:0], POR 000
FDIV_FDIV = 8  # [27:8], POR 80000h
FDIV_RESERVED = 0x70  # [7:0], POR 01110000 -- written back unchanged

FRAC_BITS = 20

# --------------------------------------------------------------------------
# Field value encodings
# --------------------------------------------------------------------------
# Table 7, p.19: "LNAMODE 14:13 00 LNA mode selection, D14:D13 = 00: LNA selection gated by the
# antenna bias circuit, 01: LNA2 is active; 10: LNA1 is active; 11: both LNA1 and LNA2 are off."
LNAMODE_GATED_BY_ANTFLAG = 0b00  # power-up default -- see LNAMODE trap (FW-2)
LNAMODE_LNA2_ACTIVE = 0b01
LNAMODE_LNA1_ACTIVE = 0b10
LNAMODE_BOTH_OFF = 0b11

# Table 7, p.19, verbatim: "FBW 4:3 00 IF filter center bandwidth selection.
# D4:D3 = 00: 2.5MHz; 10: 4.2MHz; 01: 9.66MHz; 11: Reserved."
# Note the encoding is NOT monotonic: 01 is the widest documented setting, 10 is the middle one.
# Code 11 is Reserved in Table 7, yet the AC table (p.3, FILTER RESPONSE) characterises it:
# "Lowpass 3dB Bandwidth  FBW = 11  9 MHz" (single-sided; lowpass mode only) -- the non-B
# part's 18 MHz two-sided option, undocumented in the B register table rather than removed.
# config1() refuses it unless allow_reserved_fbw=True.
FBW_2M5 = 0b00
FBW_9M66 = 0b01
FBW_4M2 = 0b10
FBW_RESERVED_11 = 0b11  # Table 7 "Reserved"; AC table: 9 MHz lowpass corner. Opt-in only.

# Table 7, p.19: "F3OR5 2 0 Filter order selection. Set 0 to select the 5th-order Butterworth
# filter. Set 1 to select the 3rd-order Butterworth filter."
F3OR5_5TH_ORDER = 0  # steeper out-of-band rejection
F3OR5_3RD_ORDER = 1  # reduced group delay

# Table 7, p.19: "MIXPOLE 15 0 ... Set 1 to program the passive filter pole at mixer output at
# 36MHz, or set 0 to program the pole at 13MHz."
MIXPOLE_13MHZ = 0
MIXPOLE_36MHZ = 1

# Table 7, p.19: "FCENX 1 1 Polyphase filter selection. Set 1 to select complex bandpass filter
# mode. Set 0 to select lowpass filter mode."
FCENX_LOWPASS = 0
FCENX_COMPLEX_BANDPASS = 1  # power-up default

# Table 7, p.19: FCEN POR 001101 = 3.092 MHz centre. Only meaningful in complex-bandpass mode.
FCEN_POR = 0b001101

# Table 8, p.20.
AGCMODE_INDEPENDENT_IQ = 0b00  # POR
AGCMODE_GAININ = 0b10  # "gain is set directly from the serial interface by GAININ"
FORMAT_UNSIGNED_BINARY = 0b00
FORMAT_SIGN_MAGNITUDE = 0b01  # POR -- what the FW-7 decode on the host assumes
FORMAT_TWOS_COMPLEMENT = 0b10  # "1X"
BITS_1 = 0b000
BITS_2 = 0b010  # POR
BITS_3 = 0b100
DRVCFG_CMOS = 0b00  # POR -- J1 carries CMOS logic levels
DRVCFG_ANALOG = 0b10  # "1X"

# Table 10, p.21: "REFDIV 22:21 11 Clock output divider ratio. Set D22:D21 = 00: clock frequency =
# XTAL frequency x 2; 01: clock frequency = XTAL frequency/4; 10: clock frequency = XTAL
# frequency/2; 11: clock frequency = XTAL."
REFDIV_XTAL_X2 = 0b00
REFDIV_XTAL_DIV4 = 0b01
REFDIV_XTAL_DIV2 = 0b10
REFDIV_XTAL = 0b11  # POR -- CLKOUT_19M2 = the 19.2 MHz reference, unchanged

# Table 10, p.21: "IXTAL 20:19 01 Current programming for XTAL oscillator/buffer. Set D20:D19 =
# 00: reserved; 01: buffer normal current; 10: reserved; 11: oscillator high current."
IXTAL_BUFFER_NORMAL = 0b01  # correct for an external TCXO; also the POR value
IXTAL_OSCILLATOR_HIGH = 0b11

# --------------------------------------------------------------------------
# 3-wire serial interface -- p.17 prose, Figure 5 and Table 4 (p.18), pins 9/10 (p.11-12)
# --------------------------------------------------------------------------
SERIAL_DATA_BITS = 28
SERIAL_ADDR_BITS = 4
SERIAL_FRAME_BITS = SERIAL_DATA_BITS + SERIAL_ADDR_BITS  # 32
SERIAL_LATCH_EDGE = "rising"  # pin 9, p.11: "Data is clocked in on the rising edge of the SCLK."
SERIAL_CS_ACTIVE_LOW = True  # pin 10, p.12: "Set CS low to allow serial data to shift in."
# Table 4, p.18, "Serial-Interface Timing Requirements" (typ values)
SERIAL_T_CSS_NS = 10.0  # falling edge of CS to rising edge of the first SCLK
SERIAL_T_DS_NS = 10.0  # data to serial-clock setup
SERIAL_T_DH_NS = 10.0  # data to clock hold
SERIAL_T_CH_NS = 25.0  # serial clock pulse-width high
SERIAL_T_CL_NS = 25.0  # clock pulse-width low
SERIAL_T_CSH_NS = 10.0  # last SCLK rising edge to rising edge of CS
SERIAL_T_CSW_CLOCKS = 1  # CS high pulse width between frames
SERIAL_SCLK_MAX_HZ = 1e9 / (SERIAL_T_CH_NS + SERIAL_T_CL_NS)  # 20 MHz

# --------------------------------------------------------------------------
# This design's operating point
# --------------------------------------------------------------------------
F_REF_HZ = 19.2e6
F_LO_HZ = 1602.0e6
RDIV = 1

# AGC reference: 170 magnitude-bit counts per 512, i.e. 33 % magnitude bit density, the
# optimum for a 2-bit sign/magnitude converter. This is also the chip's POR value
# (Table 8, p.20: "GAINREF 26:15 170d").
GAINREF = 170


def _field(value: int, shift: int, width: int) -> int:
    if not 0 <= value < (1 << width):
        raise ValueError(f"value {value} does not fit in {width} bits")
    return value << shift


def _set_field(word: int, shift: int, width: int, value: int) -> int:
    """Return ``word`` with the ``width``-bit field at ``shift`` replaced by ``value``."""
    mask = ((1 << width) - 1) << shift
    return (word & ~mask) | _field(value, shift, width)


def divider_words(
    f_lo_hz: float = F_LO_HZ, f_ref_hz: float = F_REF_HZ, rdiv: int = RDIV
) -> tuple[int, int]:
    """Build the ``DIV`` and ``FDIV`` register words for a target LO frequency.

    Returns ``(div, fdiv)``. The comparison frequency is ``f_ref_hz / rdiv``; the datasheet
    requires it to fall between 0.05 and 32 MHz, and requires the integer division ratio to
    stay at or below 251 in fractional mode.
    """
    f_comp = f_ref_hz / rdiv
    if not 0.05e6 <= f_comp <= 32e6:
        raise ValueError(f"comparison frequency {f_comp / 1e6:g} MHz outside 0.05-32 MHz")

    ratio = f_lo_hz / f_comp
    n_int = int(ratio)
    if not 36 <= n_int <= 251:
        raise ValueError(
            f"integer divider {n_int} outside 36..251 (fractional mode ceiling is 251)"
        )

    frac = round((ratio - n_int) * (1 << FRAC_BITS))

    div = _field(n_int, DIV_NDIV, 15) | _field(rdiv, DIV_RDIV, 10)
    fdiv = _field(frac, FDIV_FDIV, 20) | FDIV_RESERVED
    return div, fdiv


def config1(
    *,
    lnamode: int = LNAMODE_LNA2_ACTIVE,
    fbw: int = FBW_9M66,
    f3or5: int = F3OR5_3RD_ORDER,
    mixpole: int = MIXPOLE_36MHZ,
    fcenx: int = FCENX_LOWPASS,
    anten: int = 1,
    fcen: int = 0,
    allow_reserved_fbw: bool = False,
) -> int:
    """Build the Configuration 1 word for this design (Table 7, p.19).

    The defaults of this function are the design's intended values, which differ from the
    *chip's* power-up defaults in five fields. Three of those differences are the
    inter-frequency-bias levers (``f3or5``, ``mixpole``, ``fbw``); one is required for
    zero-IF (``fcenx``); and one is the LNAMODE trap (``lnamode``). ``fcen`` is ignored by the
    chip in lowpass mode and is written as 0. The four RESERVED fields in D25:D16 are written
    at their POR values.

    ``fbw = FBW_RESERVED_11`` is refused unless ``allow_reserved_fbw=True``: Table 7 lists
    ``11`` as *Reserved* on the B, but the AC table (p.3) characterises it as a 9 MHz
    (single-sided) lowpass corner, so it is kept reachable as a documented, deliberate
    bench fallback rather than declared non-existent.
    """
    if fbw == FBW_RESERVED_11 and not allow_reserved_fbw:
        raise ValueError(
            "FBW = 0b11 is Reserved in the MAX2769B register table (19-5875 Table 7, p.19); "
            "the widest documented filter is FBW_9M66 = 0b01. The AC table (p.3) does "
            "characterise 11 as 'Lowpass 3dB Bandwidth 9 MHz' (lowpass mode only) -- pass "
            "allow_reserved_fbw=True to emit it deliberately."
        )
    return (
        _field(1, CONF1_CHIPEN, 1)
        | _field(0, CONF1_IDLE, 1)
        | _field(CONF1_RESERVED_25_22_POR, CONF1_RESERVED_25_22, 4)
        | _field(CONF1_RESERVED_21_20_POR, CONF1_RESERVED_21_20, 2)
        | _field(CONF1_RESERVED_19_18_POR, CONF1_RESERVED_19_18, 2)
        | _field(CONF1_RESERVED_17_16_POR, CONF1_RESERVED_17_16, 2)
        | _field(mixpole, CONF1_MIXPOLE, 1)
        | _field(lnamode, CONF1_LNAMODE, 2)
        | _field(1, CONF1_MIXEN, 1)
        | _field(anten, CONF1_ANTEN, 1)
        | _field(fcen, CONF1_FCEN, 6)  # irrelevant in lowpass mode
        | _field(fbw, CONF1_FBW, 2)
        | _field(f3or5, CONF1_F3OR5, 1)
        | _field(fcenx, CONF1_FCENX, 1)
        | _field(1, CONF1_FGAIN, 1)
    )


def conf2(
    *,
    iqen: bool = True,
    gainref: int = GAINREF,
    agcmode: int = AGCMODE_INDEPENDENT_IQ,
    fmt: int = FORMAT_SIGN_MAGNITUDE,
    bits: int = BITS_2,
    drvcfg: int = DRVCFG_CMOS,
) -> int:
    """Build the Configuration 2 word (Table 8, p.20), starting from the POR word.

    The one field this design must change is ``IQEN`` (D27). Table 8, verbatim: *"IQEN 27 0
    I and Q channels enable. Set 1 to enable both I and Q channels and 0 to enable I channel
    only."* This receiver is zero-IF and complex; at the POR value the Q outputs are dead while
    everything else -- supply current, ``LD``, the I outputs -- looks healthy (FW-6).

    Every other documented field defaults to its POR value, so with default arguments the
    result is ``0x055028C | (1 << 27) == 0x855028C``.

    The RESERVED bits are carried over from the Table 6 word rather than rebuilt from the Table 8
    rows, because the two disagree on D2: the Table 8 row reads ``RESERVED 2 0`` while the Table 6
    POR word ``0x055028C`` (and every preconfigured-state CONF2 word in Table 6) has D2 set. The
    hex words are the values the silicon actually holds, so they win.
    """
    word = DEFAULT_CONF2
    word = _set_field(word, CONF2_IQEN, 1, int(iqen))
    word = _set_field(word, CONF2_GAINREF, 12, gainref)
    word = _set_field(word, CONF2_AGCMODE, 2, agcmode)
    word = _set_field(word, CONF2_FORMAT, 2, fmt)
    word = _set_field(word, CONF2_BITS, 3, bits)
    word = _set_field(word, CONF2_DRVCFG, 2, drvcfg)
    return word


def pllconf(*, fractional: bool = True, icp_1ma: bool = False) -> int:
    """Build the PLL Configuration word (Table 10, pp.21-22), starting from the POR word.

    ``fractional=True`` clears ``INT_PLL`` (D3). Table 10, p.22: *"INT_PLL 3 1 PLL mode
    control. Set 1 to enable the integer-N PLL or 0 to enable the fractional-N PLL."* Leaving
    it set -- which is what the chip does on power-up -- makes the part ignore ``FDIV``
    entirely (FW-1).

    ``IXTAL`` is written explicitly as ``01`` (buffer normal current, the right choice for an
    external TCXO). That is also the POR value, so the write is documentary.

    D18:D14 are **not touched**. On the B they are RESERVED with POR ``10000`` (Table 10, p.21);
    the ``XTALCAP`` field exists only on the non-B part.
    """
    word = DEFAULT_PLLCONF
    word = _set_field(word, PLLCONF_INT_PLL, 1, 0 if fractional else 1)
    word = _set_field(word, PLLCONF_ICP, 1, 1 if icp_1ma else 0)
    word = _set_field(word, PLLCONF_IXTAL, 2, IXTAL_BUFFER_NORMAL)
    return word


# --------------------------------------------------------------------------
# Serial frames
# --------------------------------------------------------------------------
def serial_frame(addr: int, word: int) -> int:
    """The 32-bit frame for one register write, as an integer whose bit 31 is sent first.

    Layout per p.17 and Figure 5 (p.18): ``D27..D0`` then ``A3..A0`` --
    ``frame = (word << 4) | addr``. Shift it out MSB-first (bit 31 first), one bit per
    rising edge of ``SCLK``, with ``CS`` low for the whole frame.
    """
    if not 0 <= addr < (1 << SERIAL_ADDR_BITS):
        raise ValueError(f"address {addr} does not fit in {SERIAL_ADDR_BITS} bits")
    if not 0 <= word < (1 << SERIAL_DATA_BITS):
        raise ValueError(f"word {word:#x} does not fit in {SERIAL_DATA_BITS} bits")
    return (word << SERIAL_ADDR_BITS) | addr


def frame_bits(addr: int, word: int) -> list[int]:
    """The 32 wire bits of :func:`serial_frame`, in the order they appear on ``SDATA``.

    ``frame_bits(a, w)[0]`` is ``D27`` (sent first), ``[27]`` is ``D0``, ``[28]`` is ``A3``
    and ``[31]`` is ``A0`` (sent last). This is the list a ROM generator should emit for the
    RTL to shift out without further reordering.
    """
    frame = serial_frame(addr, word)
    return [(frame >> (SERIAL_FRAME_BITS - 1 - i)) & 1 for i in range(SERIAL_FRAME_BITS)]


# --------------------------------------------------------------------------
# The full bring-up configuration
# --------------------------------------------------------------------------
@dataclass(frozen=True)
class Configuration:
    """The full set of words to write at bring-up, in write order.

    ``conf1`` .. ``fdiv`` carry this design's values.  CONF3, STRM and CLK are rewritten at their
    power-on values (FW-10): at power-up the part sees one uncontrolled ``CS`` edge (HW-8) and the
    3-wire interface is write-only, so every functional register is written.  TEST1 / TEST2
    (Table 5, p.18: "Reserved for test mode") are never written.
    """

    conf1: int
    conf2: int
    pllconf: int
    div: int
    fdiv: int
    conf3: int = DEFAULT_CONF3
    strm: int = DEFAULT_STRM
    clk: int = DEFAULT_CLK

    def as_writes(self) -> list[tuple[int, int]]:
        """``(address, 28-bit word)`` pairs, in the order they must be written.

        ``PLLCONF`` precedes ``DIV``/``FDIV`` so ``INT_PLL`` is already clear when the
        fractional word lands.  The first five keep their positions (the register map reads them
        back at 0x08..0x0C); CONF3, STRM and CLK are appended.
        """
        return [
            (ADDR_CONF1, self.conf1),
            (ADDR_CONF2, self.conf2),
            (ADDR_PLLCONF, self.pllconf),
            (ADDR_DIV, self.div),
            (ADDR_FDIV, self.fdiv),
            (ADDR_CONF3, self.conf3),
            (ADDR_STRM, self.strm),
            (ADDR_CLK, self.clk),
        ]

    def as_frames(self) -> list[int]:
        """The 32-bit serial frames of :meth:`as_writes`, in write order."""
        return [serial_frame(addr, word) for addr, word in self.as_writes()]


def conf3(q_channel: bool = True) -> int:
    """CONF3: the power-on word with the Q-channel PGA enabled (D12 PGAQEN = 1) when the Q channel
    is used.  Everything else stays at its power-on value (FW-10), including STRMEN = 0.  PGAIEN
    (D13) is already 1 at power-on.  See the CONF3_PGAQEN note above for the source."""
    word = DEFAULT_CONF3 | (1 << CONF3_PGAIEN)
    if q_channel:
        word |= 1 << CONF3_PGAQEN
    return word


def design_configuration() -> Configuration:
    """The configuration this receiver requires. See hardware/FIRMWARE_REQUIRED.md."""
    div, fdiv = divider_words()
    c2 = conf2()
    return Configuration(
        conf1=config1(), conf2=c2, pllconf=pllconf(), div=div, fdiv=fdiv,
        conf3=conf3(q_channel=bool((c2 >> CONF2_IQEN) & 1)),
    )


def lo_frequency_if_int_pll_left_set(
    f_ref_hz: float = F_REF_HZ, rdiv: int = RDIV
) -> float:
    """The LO frequency you actually get when ``INT_PLL`` is left at its default.

    Exists so the failure is a number in a test rather than a warning in a document.
    """
    div, _ = divider_words(f_ref_hz=f_ref_hz, rdiv=rdiv)
    n_int = (div >> DIV_NDIV) & 0x7FFF
    return n_int * (f_ref_hz / rdiv)


# --------------------------------------------------------------------------
# Names from the non-B datasheet that must not be used on the B
# --------------------------------------------------------------------------
_REMOVED_NON_B_NAMES = {
    "FBW_18M": "0b11 is Reserved in the MAX2769B register table (19-5875 Table 7, p.19) and "
    "must not be the default; the AC table (p.3) characterises it only as a 9 MHz lowpass "
    "corner. Use FBW_9M66 = 0b01, or FBW_RESERVED_11 with config1(allow_reserved_fbw=True) "
    "as a deliberate bench fallback.",
    "FBW_8M": "code 0b01 is 9.66 MHz on the MAX2769B, not 8 MHz (19-5875 Table 7, p.19). "
    "Use FBW_9M66.",
    "PLLCONF_XTALCAP": "D18:D14 are RESERVED (POR 10000) on the MAX2769B (19-5875 Table 10, "
    "p.21). Use PLLCONF_RESERVED_18_14 and leave the field alone.",
    "PLLCONF_CPTEST": "D6:D4 are RESERVED on the MAX2769B (19-5875 Table 10, p.22). "
    "Use PLLCONF_RESERVED_6_4.",
    "CONF1_ILNA1": "D25:D22 are RESERVED on the MAX2769B (19-5875 Table 7, p.19). "
    "Use CONF1_RESERVED_25_22.",
    "CONF1_ILNA2": "D21:D20 are RESERVED on the MAX2769B (19-5875 Table 7, p.19). "
    "Use CONF1_RESERVED_21_20.",
    "CONF1_ILO": "D19:D18 are RESERVED on the MAX2769B (19-5875 Table 7, p.19). "
    "Use CONF1_RESERVED_19_18.",
    "CONF1_IMIX": "D17:D16 are RESERVED on the MAX2769B (19-5875 Table 7, p.19). "
    "Use CONF1_RESERVED_17_16.",
}


def __getattr__(name: str):  # PEP 562 -- the non-B part's field names fail loudly, with the reason
    if name in _REMOVED_NON_B_NAMES:
        raise AttributeError(
            f"max2769b.{name} is a field of the non-B MAX2769, not of this part. "
            + _REMOVED_NON_B_NAMES[name]
        )
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
