# Firmware-required settings and hardware hazards

Settings and board details that give a receiver which powers up, draws the right current and doesn't work.

No electrical rule check, design rule check or schematic review finds them. The numbers (FW-1, HW-1 ...) are the ones the
notes on the schematic sheets use.

If you use this project's gateware and firmware, everything here is done for you. Read this page if you write your own, or if
you change the boards:

| No. | Subject | Where this project does it |
|---|---|---|
| FW-1 to FW-4, FW-6, FW-10 | the MAX2769B's registers | [glonass/max2769b.py](../glonass/max2769b.py), written by the FPGA from `gateware/rtl/max2769b_regs.vh` |
| FW-7 | the order of the ADC bits | `glonass/capture_format.py` and the gateware's correlators |
| FW-8, FW-13 | the STM32's clock and pins | `firmware/stm32/src/clock_plan.h`, `clock.c`, `startup.c` |
| FW-9 | the FPGA's clock frequencies | `gateware/build.py` checks every build |
| FW-12 | the SDRAM controller | `gateware/litex/cores/sdram.py` |
| FW-14 | the configuration flash | the `sysconfig` line in `glonass/boards.py` |
| FW-5, FW-11 | the FT2232H as a FIFO | nowhere: the receiver doesn't use the FIFO |
| HW-1 to HW-3, HW-5 to HW-8 | the carrier | on the board, as built |
| HW-4 | the RF module's SMA pad | **not done on the built board** |

For the register words, `glonass/max2769b.py` is the authority. It has tests. If this page or a note on a sheet disagrees
with it, the module is right.

---

## FW-1: clear `INT_PLL`

**`PLLCONF` (address `0011`), bit D3.** The power-up word `0x9EC0008` has it **set**.

Set means integer-N: the chip ignores `FDIV`, and the local oscillator comes up at 19.2 x 83 = **1593.6 MHz**, 8.4 MHz low.
The 14 channels then lie at +4.46 to +11.78 MHz instead of -3.94 to +3.38 MHz. Most of them are beyond the low-pass filter's
corner at 4.83 MHz, and k = +3 to +6 fold back to -9.11 to -7.43 MHz. Not one is where the receiver searches, so it finds no
satellite.

Nothing else shows it. The current is right, the data lines toggle, and **the lock flag LD goes high in integer-N mode too**.
A lock is no proof that the fractional word was taken.

Write `PLLCONF` before `DIV` and `FDIV`.

## FW-2: force `LNAMODE` to LNA2

**`CONF1` (address `0000`), bits D14:D13 = `01`.** At power-up they are `00`: the chip chooses the amplifier by the antenna's
current.

With `00` the chip listens to **LNA1** until ANTFLAG goes high, and that takes more than **1.1 mA** of antenna current. On
this board the antenna is on LNA2, and LNA1 (pin 27) leads only to C104, which isn't fitted. So with no antenna, or with one
that draws less than 1.1 mA, the receiver listens to an open pin.

## FW-3: the reference input is a buffer, not a crystal oscillator

**`PLLCONF` bits D20:D19 (`IXTAL`) = `01`**, the buffer at normal current. A TCXO drives XTAL through a DC block. `01` is
also the power-up value.

> **Warning:** Leave bits D18:D14 at `10000`. On the older MAX2769 they are a crystal load capacitance (`XTALCAP`). On the
> MAX2769B they are reserved.

## FW-4: filter, mixer and antenna supply

**`CONF1`:**

| Field | Bits | Value | Meaning |
|---|---|---|---|
| `MIXPOLE` | D15 | `1` | mixer output pole at 36 MHz |
| `ANTEN` | D11 | `1` | antenna supply on |
| `FBW` | D4:D3 | `01` | 9.66 MHz filter bandwidth. `11` is reserved on the MAX2769B |
| `F3OR5` | D2 | `1` | 3rd-order filter |
| `FCENX` | D1 | `0` | low-pass, for zero intermediate frequency |

`GAINREF` in `CONF2` stays at 170. The reasons are in [INTERFACE.md](INTERFACE.md#configuration-1).

`F3OR5` is a trade that isn't settled. The 3rd order has the flatter group delay. The 5th order rejects 18 dB more of
Iridium, which folds onto the GLONASS band: [DESIGN.md](DESIGN.md#iridium).

## FW-5: program the FT2232H's EEPROM before you use the FIFO

Only for a design that uses the FT2232H as a FIFO. The receiver doesn't. Without a programmed EEPROM the chip still
enumerates, as two serial ports, and switches the board on.

Channel A runs as a 245 synchronous FIFO only if the EEPROM (U6) has set both channels to the 245 FIFO mode first (FTDI data
sheet, section 4.13). The host then switches channel A over with `FT_SetBitMode(0x40)`. Without that the FIFO never runs,
which looks like a fault in the FPGA.

| EEPROM field | Value | Why |
|---|---|---|
| Hardware, channel A and channel B | 245 FIFO | needed before the synchronous mode can be selected |
| Pull down I/O pins in USB suspend | **enabled** | The FIFO lines end in bank 2 of the FPGA, which has no supply while `PWREN#` is high |
| Remote wake-up | disabled | Nothing on the carrier wakes the host |
| Maximum bus power | 500 mA, bus-powered | The board's worst case is 451 mA: [DESIGN.md](DESIGN.md#carrier-power-tree-and-vbus-budget) |

**Not yet tested:** what the pull-down option does to `RXF#` and `TXE#`, and whether it acts before a host has configured the
chip. The FTDI data sheet describes it for suspend only. What the unpowered rail and the suspend current look like is checks
1 and 5 of [FIRST_ARTICLE.md](carrier/FIRST_ARTICLE.md).

## FW-6: set `IQEN` and `PGAQEN`, or the Q channel is dead

* **`CONF2` (address `0001`), bit D27 (`IQEN`) = `1`.** At power-up it is 0, and the chip sends I only.
* **`CONF3` (address `0010`), bit D12 (`PGAQEN`) = `1`.** At power-up it is 0, and the Q channel's amplifier is off. The data
  sheet's table 9 marks the bit as reserved. Analog Devices' application material for the MAX2769B names it.

This receiver has a zero intermediate frequency and needs I and Q. With either bit clear, everything else looks healthy: the
current is right, LD goes high, and I1 and I0 carry plausible data. With only `PGAQEN` missing, an earlier development board
had Q1 stuck high and Q0 stuck low at the chip's pins. The fault looks like one in the correlator.

## FW-7: the sign is on I1 and Q1

Not a register, but a decoding rule. In sign and magnitude format the most significant bit is the sign, and the MAX2769B puts
the most significant bit on I1 and Q1 (data sheet, p. 15):

| Pin | Bit | Meaning | Bit in the 4-bit sample |
|---|---|---|---|
| `ADC_I1` | MSB | I sign | 3 |
| `ADC_I0` | LSB | I magnitude | 2 |
| `ADC_Q1` | MSB | Q sign | 1 |
| `ADC_Q0` | LSB | Q magnitude | 0 |

With the two swapped, every sample is wrong and nothing reports an error.

## FW-8: the STM32 leaves its internal oscillator, and switches it off

The STM32G4 starts on HSI16, its internal 16 MHz oscillator. **16 MHz x 100 = 1600.0 MHz**, the worst frequency on the board:
it is 250 kHz from channel k = -4 (1599.750 MHz) and 313 kHz from k = -3 (1600.3125 MHz), inside the +/-511 kHz main lobe of
both.

1. Start on HSI16. That can't be avoided.
2. Set the flash wait states for the new frequency: 4 for 144 MHz in range 1.
3. Turn on HSE in **bypass** mode. The FPGA drives 19.2 MHz into PF0 (pin 5, `MCU_CLK_19M2`).
4. PLL: M = 2, N = 30, R = 2, Q = 6. That gives a VCO of 288 MHz, a system clock of **144 MHz**, and 48 MHz for USB.
5. Switch to the PLL, and wait until the switch is reported complete.
6. **Clear `RCC_CR.HSION`.** This is the step that counts, and the easy one to forget, because the chip works without it.

**There is no HSE until the FPGA is configured and the RF module runs.** Wait for it on HSI16. A missing HSE isn't a fault,
and it is no reason to stay on HSI16 for good. The clock can also disappear later, when the FPGA loads a new image.

**Why 144 MHz.** 168 MHz is within the chip's range, but the divider for USB offers only 2, 4, 6 and 8, and 336 / 48 is 7.
The firmware has a second plan, `CLOCK_PLAN=168`: N = 35, the voltage range's boost mode (`PWR_CR5.R1MODE` = 0, set before
the clock goes above 150 MHz, or the chip hard-faults at the switch), 8 wait states (table 9 of RM0440 asks for 4, and more
is only slower), and USB from the 48 MHz oscillator, trimmed by the host.

**The PLL's input leaves a line in the band.** 9.6 MHz x 167 = 1603.2 MHz, 75 kHz from channel k = +2. Every legal value of M
leaves at least one, and M = 2 is the best. What it costs in reception is **Not yet tested**.

**Stay in voltage range 1.** Its HSE input needs 7 ns high and 7 ns low. In range 2 it needs 18 ns (DS12288, table 39), and
half a period at 19.2 MHz is 26 ns. (Look the range 2 figure up before you rely on it.) The FPGA drives the line slowly on
purpose (4 mA, slow slew rate, 33 ohm R51), with an estimated edge of 2.6 to 5.1 ns.

## FW-9: the FPGA's clock frequencies

Three choices are made in the gateware, where no schematic can check them. The window to avoid is 1592.4 to 1611.6 MHz:
[DESIGN.md](DESIGN.md#clocking).

| Choice | This design | Never | Why |
|---|---|---|---|
| Correlator, system and SDRAM clocks | 96, 48 and 48 MHz | **100 MHz** | 100 x 16 = 1600.0 MHz. 96 x 17 = 1632 is clear |
| PLL VCO | 576 MHz | **800 MHz** | 800 x 2 = 1600.0 MHz. A VCO radiates although it never leaves the chip. Set it yourself; don't let the tools choose |
| Clock for the FT2232H (ball `G16`) | none, the pin is static | 12 MHz while Y1 is fitted | Y1 and the FPGA would drive the same pin. To use it, fit R19, remove Y1, C20 and C21, and make exactly 12.000 MHz |

**The exception: the CLKOUT watchdog.** The block that writes the MAX2769B's registers has to run when CLKOUT, and with it
every other clock, is dead. On the carrier it uses the FPGA's own oscillator, 2.42 MHz, which has harmonics all through the
window. The clock passes through a gate that is open only while CLKOUT is missing or registers are being written. The build
accepts that oscillator only behind such a gate.

[FW9_CLOCK_RULE.md](../docs/FW9_CLOCK_RULE.md) is the complete rule, with the list of accepted lines.

## FW-10: write all eight functional registers, never the two test registers

At every power-up the MAX2769B sees one rising edge on CS that nobody controls. `SPI_CS_N` is low until +2V5_IO7 is up, and
it shares a pad pair of the FPGA with `SPI_SCLK`. The data sheet doesn't say what such an edge loads after fewer than 32
clocks, and nothing can be read back. So the start-up sequence writes every register, not only the six that this design
changes:

| Order | Register | Address | Word | |
|---|---|---|---|---|
| 1 | `CONF1` | `0000` | `0xA29B80D` | FW-2, FW-4 |
| 2 | `CONF2` | `0001` | `0x855028C` | FW-6 |
| 3 | `PLLCONF` | `0011` | `0x9EC0000` | FW-1, FW-3 |
| 4 | `DIV` | `0100` | `0x00A6008` | integer 83, reference divider 1 |
| 5 | `FDIV` | `0101` | `0x7000070` | fraction 7/16 |
| 6 | `CONF3` | `0010` | `0xEAFF1DC` | the power-up word `0xEAFE1DC` with `PGAQEN` set: FW-6 |
| 7 | `STRM` | `0110` | `0x8000000` | the power-up word |
| 8 | `CLK` | `0111` | `0x10061B2` | the power-up word |

* **The frame:** CS low, 28 data bits, then 4 address bits, each most significant bit first, taken on the rising edge of
  SCLK. SCLK can be up to 20 MHz. The gateware stays below 1 MHz.
* `TEST1` (`1000`) and `TEST2` (`1001`) are for the maker's tests. Don't write them.
* The sequence runs after every configuration of the FPGA, and on request. The register `max2769b_writes_done` counts 8 per
  sequence. **Verified on hardware** on the first board: it read 8 after the start and 16 after the sequence had been sent
  again.

## FW-11: select the synchronous FIFO only after the FPGA is configured

Only for a design that uses the FIFO, like FW-5.

After power-up +3V3_DIG is there 120 to 350 ms before the FPGA's core. In that time the ECP5 connects the two pins of each
pad pair on its left and right side with each other (FPGA-DS-02012, section 3.6 and table 3.5, note 5). `FT_CLK60` (ball
`K16`) and `FT_RXF_N` (ball `K15`) are such a pair, and in the synchronous FIFO mode the FT2232H drives both.

* **Select the mode late.** The host can't see DONE, so it has to wait a fixed time after it has configured the FT2232H, and
  after every resume: 350 ms for the supervisor, plus the time the FPGA needs to load. That is about 0.15 s with a 38.8 MHz
  configuration clock (calculated).
* **Set channel A back to the reset bit mode** when the application closes. Assume that the FT2232H keeps its mode across a
  suspend: its data sheet doesn't say.
* **The same happens on J6.** For about 0.2 s after power-up these pairs are connected: L1 and L2, M1 and M2, K4 and K5, L4
  and L5, L3 and M3, R2 and T2, P4 and R3, N16 and P15, R15 and T15. Don't let an add-on board drive the two pins of a pair
  against each other.

## FW-12: the SDRAM's start-up and timing

U10 is a Winbond W9825G6KB-6, 32 MiB, 16 bits wide (data sheet revision A02). The gateware runs it with LiteDRAM at **48
MHz**, CAS latency 2, with the SDRAM clock 90 degrees behind the system clock. **Verified on hardware** on the first board:
the memory test at boot passes, and the firmware runs from it. The figures below are for 96 MHz, the fastest clock that suits
this design. No 96 MHz controller has been built.

**Start-up**, after the FPGA is configured and the clock runs:

1. CKE, DQML and DQMH high, no command, for at least 200 us (19,200 clocks at 96 MHz). The FPGA keeps the data pins off the
   bus until step 4 is done.
2. PRECHARGE ALL (A10 = 1), then wait tRP.
3. **Eight** AUTO REFRESH commands, each followed by tRC (60 ns).
4. MODE REGISTER SET with A[12:0] = `0x020`: CAS latency 2, burst length 1, sequential. BA1 = BA0 = 0. Then wait 2 clocks.
   CAS latency 3 is `0x030`. There is no CAS latency 1 on this part, and A12 to A7 have to be 0.

Constants in clocks at 96 MHz: CAS latency 2; tRCD 2; tRP 2; tRC = tRFC 6; tRAS 5 minimum, and a row open for at most 100 us (9,600 clocks); tWR 2, tRRD 2, tRSC (mode-register cycle) 2 - Winbond states these three as 2 tCK, so they stay 2 clocks at any clock frequency; tDAL 4 (write with auto precharge = tWR + tRP); tCCD 1; exit from self refresh 7; one AUTO REFRESH every 750 clocks at most (8192 per 64 ms).

The controller at 48 MHz uses tRCD 1, tRP 1, tRC = tRFC 3, tRAS 3, tWR 2, tRRD 2, tCCD 1, and one refresh every 375 clocks.

**At the balls:**

* Read data, CAS latency 2: valid from 6.0 ns after a clock edge until 3.0 ns after the next one.
* Inputs: 1.5 ns set-up and 0.8 ns hold, to the rising clock edge at ball F2.
* Leave one idle clock between read data and a write. The part lets go of the bus up to 6 ns late.

**This part's restrictions:** BURST STOP is legal only in full-page bursts. No READ, WRITE or PRECHARGE during a burst with
auto precharge. The clock must not go below 1 MHz while the part is in use.

**Other parts that fit.** ISSI IS42S16160J-7BLI and -6BLI and Alliance AS4C16M16SA-6BIN take the same sequence and the same
clocks. The Alliance part also needs CKE low, with the clock running, for 200 us before step 1. Their read data is valid
until 2.5 ns after the next edge instead of 3.0 ns, starting at 5.4 ns (ISSI) or 6.0 ns (Alliance). To suit all of them,
capture between 6.0 ns after an edge and 2.5 ns after the next.

> **Warning:** LiteDRAM's stock parts and start-up don't fit as they are. Its `W9825G6KH6` class gives tRRD 1 clock at 96
> MHz, and tWR 1 clock at 66 MHz and below. Its start-up for this type of memory has two refreshes instead of eight, and a
> mode-register write with A8 set. `gateware/litex/cores/sdram.py` replaces both.

The part is specified for 0 to 70 °C at the top of its package.

## FW-13: the STM32's pins and its bootloader

U11 is an STM32G474CEU6 in the schematic. The **STM32G473CEU6** has the same package, pins, core and memory, and no HRTIM
timer. The first board has the G473, and `make -C firmware/stm32 MCU=G473` builds for it. So don't use the HRTIM, and name
the right part in your debugger.

* **First action after reset:** set `PWR_CR3.UCPD1_DBDIS` (`PWR_CR3_UCPD_DBDIS` in ST's header file). Until then the USB
  Type-C block's 5.1 kohm pull-downs can act on PB4 and PB6, which are `EXP_PB4` and `EXP_PB6` on J6.
* **PA9** is held low by R61 (100 kohm). Leave it in its reset state, or drive it low. **PA10** is tied to ground: never make
  it an output.
* **The ROM bootloader** starts if BOOT0 (TP11) is high through a reset, and comes up as a USB DFU device on J4. While it
  runs, PA9 is high, and `EXP_PB6` (J6 pin 35) has the 5.1 kohm pull-down. TP11 is under the RF module: put the strap in
  before you fit the module.

## FW-14: the configuration flash is read with one or two data lines, and `DONE_EX` stays off

* **Never use quad reads.** U9 is a W25Q16RV**CSJQ**. The Q at the end means that quad mode is enabled at the factory, so
  pins 3 and 7 are data lines, not write protect and hold. On this board they go only to pull-ups (R41, R42), not to the
  FPGA. Generate the bitstream for single or dual reads.
* **Leave `DONE_EX` off**, which is the default. R35 (1 kohm) pulls DONE up, and the LED DS2 with R46 (100 ohm) loads it, so
  a released DONE settles at about 2 V. With `DONE_EX` on, the FPGA waits for the level on that pin.

---

## HW-1: FT2232H `TEST` (pin 13) goes to ground

It is a test pin of the maker. Left open, the chip behaves erratically or not at all. As built: tied to ground.

## HW-2: FT2232H `PWRSAV#` (pin 59) must not float

It is an input in every mode, the FIFO included, and no internal pull-up is documented. Low puts the chip into suspend. As
built: R28, 10 kohm to +3V3_FT.

## HW-3: the ECP5's power sequence

The I/O supplies come up before or together with the core (VCC) and VCCAUX. Every supply rises steadily, at **0.01 to 10
V/ms**. That limit has two sides: a 600 mA regulator without a soft start charges 10 uF to 3.3 V at 60 V/ms.

For loading from the SPI flash, VCCIO8 also has to be above the flash's logic-high level before the core or VCCAUX reaches
its power-on-reset threshold.

As built: VCCIO8 is on +3V3_DIG, and the supervisor U1 starts the core and VCCAUX 120 to 350 ms after it.

## HW-4: no copper under the SMA connector's pad

On L2 and L3 of the RF module, the area under the SMA's centre pad should be empty. **The built board doesn't have this.**
What it costs, and what to do in a new revision: [DESIGN.md](DESIGN.md#known-weakness-the-sma-connectors-pad).

## HW-5: the FT2232H's `PWREN#` switches the rails

* **+3V3_FT** (U5) is on whenever VBUS is there. It supplies the FT2232H and its EEPROM.
* **`FT_PWREN_N`** (U7 pin 60, pulled up by R29) drives Q2 through R6. Q2 and Q3 switch the load switch Q1. So +5V_SW exists
  only while a host has configured the FT2232H and the bus isn't suspended.
* **+5V_SW** feeds U3 (+3V3_DIG) and U4 (+1V1_CORE). U1 releases PG_3V3 120, 200 or 350 ms (minimum, typical, maximum) after
  +3V3_DIG is good, and PG_3V3 enables U4 and U2 (+2V5_AUX).

Every rail except +3V3_FT is therefore off before enumeration and in every USB suspend. Nothing on those rails can be needed
for enumeration, and the FT2232H's outputs shouldn't feed them (FW-5, FW-11).

To run the board without enumeration, short R8: it forces +5V_SW on. R6 (1 kohm) then limits the current from the FT2232H's
output. Probe at TP13 (+3V3_FT) and TP14 (`FT_PWREN_N`).

> **Warning:** Don't switch the receiver off through the host. With the FT2232H suspended or unconfigured and 5 V still on
> the cable, current through its pins keeps +3V3_DIG partly up, and the RF module's clock often doesn't start again: the
> first board came back only about one time in three. Unplug J1 for a few seconds instead ([known
> issues](../docs/hardware/carrier.md#known-issues)).

## HW-6: the configuration straps need less than 500 ohm

`CFGMDN[2:0]` have internal pull-ups and are read when INITN rises. For a 0, Lattice asks for a pull-down of **less than 500
ohm** (FPGA-TN-02039, section 4.6.1). A usual 10 kohm loses against the internal pull-up, the pin reads 1, and the FPGA
starts in the wrong mode.

As built, for mode `010` (SPI master): CFG_2 (`R10`) R43 100 ohm to ground, CFG_1 (`P10`) R44 4.7 kohm to +3V3_DIG, CFG_0
(`N10`) R45 100 ohm to ground.

## HW-7: MCLK has a 1 kohm pull-up, TCK a pull-down

MCLK takes **1 kohm** to VCCIO8, not the usual 4.7 to 10 kohm. As built: R40.

TDI, TDO and TMS have internal pull-ups. **TCK has none.** It needs a resistor, and that one goes to ground. As built: R32,
4.7 kohm.

## HW-8: every FPGA pin idles low before configuration

Until its bitstream is loaded, the ECP5's I/O pins are inputs with a weak pull-**down**, up to 150 uA. A line that has to
stay high meanwhile needs a pull-up strong enough for that current. Chosen by habit, it isn't.

On this board that is `SPI_CS_N`: R48 is 2.2 kohm to +2V5_IO7 and holds it at about 2.2 V. SHDN and IDLE of the MAX2769B
don't reach the FPGA: the RF module pulls them high itself.

## See also

* [INTERFACE.md](INTERFACE.md): the header, the levels and the register fields
* [DESIGN.md](DESIGN.md): the reasons and the arithmetic
* [carrier/FIRST_ARTICLE.md](carrier/FIRST_ARTICLE.md): what to measure on a new carrier
* [FW9_CLOCK_RULE.md](../docs/FW9_CLOCK_RULE.md), [STM32 link](../docs/MCU_LINK.md), [bring-up](../docs/CARRIER_BRINGUP.md)
