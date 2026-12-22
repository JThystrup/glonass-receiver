# Hardware interface contract

What the RF module and the board under it have agreed on: one 20-pin header, its levels, the clock and the register settings.

Everything here is as built, and the two boards work together (**Verified on hardware** on the first carrier with the first
RF module). Why the values are what they are is in [DESIGN.md](DESIGN.md).

```
                     RF MODULE                               HOST (the carrier)

 SMA --+-- DC block -- LNA2 +-----------+ CLKOUT I1 I0 Q1 Q0 --> |
       |                    | MAX2769B  | PLL_LD ANTFLAG ------> |  J401 plugs into J3  -->  FPGA
       +-- choke -- ANTBIAS |           | CS SCLK SDATA <------- |
                            +-----------+
                              |       |
                            LNAOUT  MIXIN
                              +- SAW -+

 3.3 V from the header -- U401 -- 3.0 V -- filter -- MAX2769B and TCXO
```

The host doesn't have to be the carrier. The module makes its own 3.0 V, so it plugs into any FPGA board that offers 3.3 V,
ground and ten I/O pins with the right [levels](#levels-on-the-carrier).

## The header 'J1'

The nets call this header J1, as in `+3V3_J1`. Its reference is **J401 on the RF module and J3 on the carrier**. The part
marked J1 on the carrier is something else, its USB connector.

| Board | Ref | Part | Type | KiCad footprint |
|---|---|---|---|---|
| RF module | J401 | Samtec FTSH-110-02-L-DV | header, SMD | `Connector_PinHeader_1.27mm:PinHeader_2x10_P1.27mm_Vertical_SMD` |
| Carrier | J3 | Samtec FLE-110-01-G-DV | socket, SMD | `Connector_PinSocket_1.27mm:PinSocket_2x10_P1.27mm_Vertical_SMD` |

They are a mating pair. Order them as one.

> **Warning:** Don't replace the header by an FTSH with the `-01` lead style or a `-K` shroud. Samtec makes those for its
> ribbon cables, not for a socket on another board.

**The mated pair stands 7.47 mm high** (Samtec's table of mated sets). Use M2 nylon standoffs of 7 mm with a 0.5 mm washer. A
longer standoff, 8 mm for example, pulls the connector apart.

| Pin | Signal | Direction (RF module) | Pin | Signal | Direction (RF module) |
|---:|---|---|---:|---|---|
| 1 | +3V3_J1 | in | 2 | GND | |
| 3 | +3V3_J1 | in | 4 | CLKOUT_19M2 | out |
| 5 | GND | | 6 | ADC_I1 | out |
| 7 | GND | | 8 | ADC_I0 | out |
| 9 | GND | | 10 | ADC_Q1 | out |
| 11 | GND | | 12 | ADC_Q0 | out |
| 13 | GND | | 14 | SPI_CS_N | in |
| 15 | GND | | 16 | SPI_SCLK | in |
| 17 | GND | | 18 | SPI_SDATA | in |
| 19 | PLL_LD | out | 20 | ANTFLAG | out |

* The odd row is almost all ground, so every fast line in the even row has a return right beside it. CLKOUT and the four data
  lines switch within centimetres of an amplifier that listens for -130 dBm.
* The net names are the same, letter for letter, in both KiCad projects. Keep it so: comparing the two netlists is the check
  that the boards fit together.
* `SHDN` and `IDLE` of the MAX2769B aren't on the header. The module pulls both high (R401, R402).

### Supply

Pins 1 and 3 take **3.3 V**. The module's regulator U401 makes the 3.0 V for the MAX2769B and the TCXO. The chip's supply
range ends at 3.3 V, so it can't run from the 3.3 V rail itself: [DESIGN.md](DESIGN.md#the-30-v-supply). The carrier allows
the module 100 mA.

### The serial interface is write-only

Nothing the host writes to the MAX2769B can be read back. Keep a copy in the host. The only answer the chip gives is PLL_LD,
and that goes high with the wrong local oscillator as well: [FW-1](FIRMWARE_REQUIRED.md).

### Series resistors

All eight fast lines have 33 ohm on the module.

| Parts | Lines | Purpose |
|---|---|---|
| R405 to R409 | CLKOUT, I1, I0, Q1, Q0 | They slow the edges that would radiate back into the amplifier. If the edges are too slow, change all five to 0 ohm together |
| R410 to R412 | SPI_SDATA, SPI_SCLK, SPI_CS_N | They protect the chip's inputs. **Never fit 0 ohm here** |

The absolute maximum on every digital pin of the MAX2769B is its supply plus 0.3 V, which is 3.3 V. The three serial lines
are the only ones the host drives into the chip. The resistors damp the overshoot and limit the current into the input's
clamp. They can't correct a level that is too high to begin with, which is the subject of the next section.

### Levels on the carrier

A 3.3 V output at +5 % is 3.465 V, 165 mV above what the MAX2769B tolerates, and it stays there: a series resistor doesn't
help against DC. So the carrier splits the header by direction:

| Direction | Signals | Balls | Bank and supply | I/O type |
|---|---|---|---|---|
| FPGA to module | SPI_CS_N, SPI_SCLK, SPI_SDATA | `F1`, `G2`, `H3` | bank 7, +2V5_IO7 | LVCMOS25 |
| module to FPGA | ADC_I1, ADC_I0, ADC_Q1, ADC_Q0, PLL_LD, ANTFLAG | `A5`, `A6`, `E6`, `D6`, `C6`, `B6` | bank 0, +3V3_DIG | LVCMOS33 |
| module to FPGA | CLKOUT_19M2 | `A7`, a true clock input (PCLKT0_0) | bank 0, +3V3_DIG | LVCMOS33 |

**Out of the FPGA, 2.5 V works both ways:**

| Check | FPGA | MAX2769B | Margin |
|---|---|---|---|
| Logic high | at least 2.10 V (VCCIO - 0.4 V) | needs 1.50 V | 0.60 V |
| Overvoltage | at most 2.625 V | tolerates 3.30 V | 0.675 V |

**Into the FPGA, 2.5 V would not work.** The banks on the left and right of an ECP5 always clamp their inputs to their own
supply, and Lattice doesn't support a 3.3 V class input on such a bank at 2.5 V (FPGA-TN-02032, section 4.8 and table 4.2;
FPGA-DS-02012, section 3.6). Bank 7 is one of them. The banks at the top, such as bank 0, don't have that limit. So the
module's 3.0 V outputs go to bank 0.

* **3.0 V as an I/O supply isn't possible.** LVCMOS25 is defined for 2.375 to 2.625 V and LVCMOS33 for 3.135 to 3.465 V.
  There is no standard to declare for a voltage in between.
* **The pull-up on SPI_CS_N is R48, 2.2 kohm to +2V5_IO7.** Until the FPGA is configured, the pin has a pull-down of up to
  150 uA. Against a 10 kohm pull-up it would win, and leave the line at about 1.0 V, below the chip's 1.5 V.
* **Constraint-file requirement: bank 7 must be declared LVCMOS25**, and the seven inputs in bank 0 LVCMOS33.
  `gateware/tools/gen_carrier_lpf.py` writes both into [carrier.lpf](../gateware/boards/carrier.lpf) from
  [lib/carrier_pin_allocation.json](lib/carrier_pin_allocation.json), and `tests/test_carrier_lpf.py` checks them.

> **Note:** On another FPGA board, drive the three serial lines from a 2.5 V bank if there is one: the chip takes anything
> above 1.5 V as high. A 3.3 V output sits at the chip's limit even at its nominal value.

### Antenna supply

The module feeds the antenna through its SMA: about 2.8 V at 20 mA, limited to 57 mA in a short circuit. ANTFLAG goes high
when the antenna draws more than 1.1 mA. Many active antennas start at 2.7 V and are fine. One that needs 3 V or 5 V, or more
than 20 mA, needs an external bias tee.

## Clock plan

**The reference is a 19.2 MHz TCXO, not the usual 16.368 MHz.** 16.368 MHz is the standard for GPS because its harmonics miss
the GPS signal. They don't miss GLONASS:

| Reference | Nearest harmonics | In the GLONASS band, 1597.55 to 1605.89 MHz? | In the digitised window, 1592.4 to 1611.6 MHz? |
|---|---|---|---|
| 16.368 MHz | **1604.064 MHz** (x 98), between k = +3 and k = +4 | **yes** | yes |
| 16, 20 or 40 MHz | **1600.0 MHz** | **yes** | yes |
| 24 MHz | 1608.0 MHz (x 67) | no | yes |
| **19.2 MHz** | 1593.6 MHz (x 83) and 1612.8 MHz (x 84) | no | the first one, 4 MHz below the band |

19.2 MHz also gives an exact PLL ratio, and mobile phones use it, so accurate parts are cheap. The rule for every other clock
on the two boards is in [DESIGN.md](DESIGN.md#clocking).

CLKOUT and the ADC run at the TCXO's frequency. That is the power-on setting of both dividers. The host latches I and Q on
CLKOUT itself: 19.2 MSPS complex, 19.2 MHz of bandwidth for the 8.3 MHz that the 14 channels occupy.

> **Warning:** Don't decimate the stream by 8 to 2.4 MSPS before you separate the channels. GLONASS L1OF gives every
> satellite its own frequency, so a 2.4 MHz band keeps about 3 of the 14 channels and drops the others without a sign.
> `glonass.acquire.choose_decimation(19.2e6)` returns 8, which is right for a search in *one* channel. For all of them the
> limit is 2, to 9.6 MSPS.

## MAX2769B configuration

The register words are in [glonass/max2769b.py](../glonass/max2769b.py), which is the authority and has tests. The numbers
below are from the MAX2769B data sheet, 19-5875 Rev 2. The settings that fail silently are explained in
[FIRMWARE_REQUIRED.md](FIRMWARE_REQUIRED.md).

> **Warning:** Use the data sheet of the MAX2769**B**. The older MAX2769 has other meanings for some of the same bits: its 18
> MHz filter setting is a reserved code on the B, and its crystal-capacitor field doesn't exist.

### PLL

The local oscillator is at 1602 MHz, the centre of the band (zero intermediate frequency). The reference divider is 1:

```
1602 / 19.2 = 83.4375   ->   integer 83, fraction 7/16 = 458752 / 2^20
```

The loop filter goes with this ratio, not with the data sheet's: [DESIGN.md](DESIGN.md#pll-loop-filter).

### Configuration 1

| Field | At power-up | Set to | Why |
|---|---|---|---|
| `F3OR5` | 0, 5th order | **1, 3rd order** | Flatter group delay, so smaller range errors between the channels. The price is less rejection of Iridium: [DESIGN.md](DESIGN.md#iridium) |
| `MIXPOLE` | 0, 13 MHz | **1, 36 MHz** | Moves the pole at the mixer's output away from the band edge, where it would add delay slope |
| `FBW` | 00, 2.5 MHz | **01, 9.66 MHz** | The channels need 8.3 MHz. The codes aren't in order: 10 is 4.2 MHz, 11 is reserved |
| `FCENX` | 1, complex band-pass | **0, low-pass** | Zero intermediate frequency needs the low-pass |
| `LNAMODE` | 00, follows the antenna's current | **01, LNA2** | The antenna is on LNA2: FW-2 |
| `ANTEN` | 1 | 1 | Antenna supply on |
| `MIXEN` | 1 | 1 | Mixer on |

A GPS receiver would choose the first three differently. Here each satellite has its own frequency, so a delay that changes
across the band is an error in the position.

### Configuration 2 and 3

| Field | At power-up | Set to | Why |
|---|---|---|---|
| `IQEN` (CONF2) | 0, I only | **1** | Without it Q1 and Q0 are silent: FW-6 |
| `PGAQEN` (CONF3, bit 12) | 0 | **1** | Without it Q1 and Q0 are stuck: FW-6 |
| `GAINREF` (CONF2) | 170 | 170 | The gain control then sets the magnitude bit for 170 / 512 = 33 % of the samples, the best value for a 2-bit converter |

### Output format

Two bits each for I and Q, sign and magnitude. **The sign is on I1 and Q1, not on I0 and Q0**: the data sheet puts the most
significant bit on those pins (p. 15).

| Pin | Bit | Meaning |
|---|---|---|
| `ADC_I1` | MSB | I sign |
| `ADC_I0` | LSB | I magnitude |
| `ADC_Q1` | MSB | Q sign |
| `ADC_Q0` | LSB | Q magnitude |

### Which way the frequency axis runs

On an earlier development board the MAX2769B's stream came out mirrored against the software's convention: channel k appeared
at -k. The gateware therefore inverts the sign of Q in the live stream (`LIVE_Q_INVERT = 1`, [sample
hub](../docs/fpga/blocks.md)), and the first carrier tracks satellites that way. If you write your own receiver, check this
first: with the axis the wrong way round, only channel k = 0 is where you look for it.

## Open checks

* **The antenna supply into a real antenna.** The first board powers an active antenna, and ANTFLAG reads high. The voltage
  at the SMA under load hasn't been measured. Expect about 2.8 V.
* **The SAW filter's group delay** from 1595 to 1610 MHz, on a network analyser.
* **`F3OR5`**, and **the SMA pad**: [DESIGN.md](DESIGN.md#open-questions).

## See also

* [DESIGN.md](DESIGN.md): the reasons and the arithmetic
* [FIRMWARE_REQUIRED.md](FIRMWARE_REQUIRED.md): what firmware has to set
* [RF module](../docs/hardware/rf-module.md): the product page, with the header drawn
* [carrier/LAYOUT_PARAMS.md](carrier/LAYOUT_PARAMS.md): the carrier's routing of these lines
