# gateware/litex/cores

The Python (Migen and LiteX) modules that turn the Verilog of `gateware/rtl/` into peripherals of the SoC: they add the CSR registers, the
bus connections and the clocks.

They are used by [soc.py](../soc.py). What each peripheral does is described on the [FPGA block pages](../../../docs/fpga/blocks.md); the registers
they create are in the [memory map](../../../docs/fpga/memory-map.md).

| File | What it makes |
|---|---|
| `crg.py` | the clock and reset generator. `CarrierCRG` makes `sys`, `clk96`, the SDRAM clock and the STM32's clock from CLKOUT through one PLL, and every PLL divider is written out. SW1 resets the PLL; a soft reset resets the logic only, because its pulse is clocked by that PLL. |
| `glonass.py` | the receiver peripherals: `Max2769bConfig` (on the carrier around `max2769b_wdog.v`: the master on the gated on-chip oscillator, with the CLKOUT watchdog), `ClockMonitor`, `SampleCapture` (with `StreamPatternChecker`), `SampleHub`, `CorrelatorBank`, `VirtualFrontEnd`, `LedOverride`, and `add_glonass_peripherals()`, which wires them into a SoC |
| `pps.py` | `PPSGen`: the PPS output's CSR page around `gateware/rtl/pps_gen.v` |
| `mculink.py` | `MCULink`: the carrier's FPGA-to-STM32 SPI link (`--host-link mcu_spi`): a console channel with the LiteX UART's registers, and an engine channel for the position engine on the STM32 |
| `sdram.py` | the carrier's SDRAM: the W9825G6KB module class, the start-up sequence, a PHY that holds the data masks high during it |
| `__init__.py` | marks the directory as a package |

## Rules these files follow

* **Wrap, don't rewrite.** The logic is the plain Verilog; the Python adds registers and wires. The RTL stays simulatable and reusable without LiteX.
* **Every register is created in a fixed order**, and every CSR page has a pinned location (`memmap.CSR_PINNED_GLONASS`), so a register's address
  does not change when a core is added or removed.
* **Parameters passed to Verilog are 32-bit constants** (`_p32`). Migen would otherwise pass the narrowest literal, and Verilog expressions such as
  `N_ENG * N_SLOT` would be evaluated at that width, and Yosys then removes the logic without a warning.
* **Every PLL divider is pinned**, and the clock plan comes from the carrier's profile in [glonass/boards.py](../../../glonass/boards.py), so the FW-9 harmonic rule can be checked
  ([clocks](../../../docs/fpga/clocks.md)).
* **Status:** the first carrier board runs the receiver on these modules (**Verified on hardware**): the clocks, the MAX2769B configuration
  on `sys`, the SDRAM, both channels of the STM32 link and the correlator. The CLKOUT watchdog, the virtual front end and the PPS pin are
  **Not yet tested** on a board. Block by block: [FPGA blocks](../../../docs/fpga/blocks.md).

## Tests

`tests/test_litex_soc.py`, `test_litex_cores.py`, `test_pps_gateware.py`, `test_mculink_gateware.py`, `test_carrier_soc.py` and the Migen
simulations `sim_*.py` in the parent directory ([simulate](../../../docs/fpga/simulation.md)).

## See also

* [gateware/litex/README.md](../README.md): the SoC, its builds and its toolchain
* [gateware/rtl/README.md](../../rtl/README.md): the Verilog these wrap
