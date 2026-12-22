# glonass: the Python reference receiver

A complete GLONASS L1OF receiver written for clarity: signal generator, acquisition, tracking, navigation
message, ephemeris and position solver. It defines what every other part of the project must do. The RTL and
the C firmware are tested against these modules, bit for bit where the arithmetic allows, and the host tools
in [scripts/](../scripts/README.md) import them.

This page lists every module by file name. For what the package is for, how to install it and a worked
example, read [the package guide](../docs/software/python-package.md).

## Modules

Most modules use numpy. `acquire`, `acquire_coherent`, `frontend_sim`, `scenario` and
`sim_capture` also import scipy, and so do the modules that import those. Modules marked "stdlib" import nothing
outside the standard library, so a tool can load them by path from an interpreter without numpy, such as the
LiteX venv. Importing one as `glonass.<name>` still runs the package's `__init__.py`, which needs numpy.

### Signal and message

| File | What it does | Reference for |
|---|---|---|
| [constants.py](constants.py) | Signal, constellation and datum constants: frequency plan `f_k = 1602 MHz + k x 0.5625 MHz` for `k = -7..+6`, the 511-chip code at 511 kcps, 10 ms symbols, the 2 s string | everything |
| [code.py](code.py) | The 511-chip ranging code (one m-sequence, shared by all satellites) and its sampling | `gateware/rtl/glonass_code.v` |
| [navmsg.py](navmsg.py) | The navigation message: strings, Hamming code, relative code, meander, fields, frames, and a decoder | `firmware/lib/nav/navmsg.c` |
| [ephemeris.py](ephemeris.py) | A broadcast ephemeris to a satellite position, velocity and clock at any time (ICD Appendix A.3.1.2, Runge-Kutta) | `firmware/lib/nav/ephemeris.c` |
| [almanac.py](almanac.py) | Satellite position from the almanac (ICD A.3.2); about 1 km after a day, enough for visibility and Doppler planning | none (host only) |
| [rinex_nav.py](rinex_nav.py) | A small reader for GLONASS records in RINEX 3 and 2.1 navigation files | none (host only) |

### Generating signals

| File | What it does | Reference for |
|---|---|---|
| [simulate.py](simulate.py) | Synthetic L1OF signal at complex baseband: satellites with a chosen C/N0, Doppler and code phase, plus noise | acquisition and tracking tests |
| [sim_capture.py](sim_capture.py) | Seconds-long 2-bit captures built from `simulate`, one satellite at a time, quantised like the MAX2769B | tracking tests, `scripts/acq_sensitivity.py` |
| [capture_format.py](capture_format.py) | The on-disk and on-wire 2-bit sign/magnitude I/Q format (one 4-bit nibble per sample), its `.json` sidecar, the quantiser and the test pattern | `gateware/rtl/adc_capture.v`, the capture tools in `scripts/` |
| [frontend_sim.py](frontend_sim.py) | The virtual front end: an integer, bit-exact model of the FPGA generator that replaces the RF module in test builds | `gateware/rtl/sim_frontend.v` |
| [frontend_fast.py](frontend_fast.py) | The same generator about 8 times faster, with identical output | the host firmware harness, `scenario.py` |
| [scenario.py](scenario.py) | Real ephemeris, a position and a time in; a register schedule for the virtual front end, the truth, and the binary `GLSC` scenario file the firmware replays from flash out | `scripts/make_scenarios.py`, the replay build |

### The receiver chain

| File | What it does | Reference for |
|---|---|---|
| [acquire.py](acquire.py) | Acquisition by FFT circular correlation: 14 channels x Doppler bins x 511 code phases, 1 ms dwells summed in power | the detection decisions of `acquire_fw_model.py` |
| [acquire_coherent.py](acquire_coherent.py) | Coherent acquisition of captures up to 10 ms with one symbol flip searched, CW tones removed and a threshold set for a stated false-alarm probability | bench-capture tools |
| [acquire_fw_model.py](acquire_fw_model.py) | Integer model of the firmware acquisition on a 1 to 3 ms snapshot | `firmware/lib/acq` |
| [correlator_model.py](correlator_model.py) | Integer, sample-exact model of the correlator engine: carrier mixer, early/prompt/late sums, epoch records | `gateware/rtl/corr_top.v`, `corr_engine.v` |
| [track.py](track.py) | Carrier and code tracking loops, lock detection, symbol and time-mark recovery, driven through the correlator's register interface | `firmware/lib/track` |
| [observables.py](observables.py) | Satellite time recovery and pseudorange formation from tracking results | `firmware/lib/meas` |
| [pvt.py](pvt.py) | Position, velocity and time by weighted least squares, with DOPs, residuals, fault exclusion, the held-position time-only solution and a synthesiser of exact observations | `firmware/lib/nav/pvt.c` |
| [nav_kf.py](nav_kf.py) | The navigation Kalman filter: position, velocity and clock carried from epoch to epoch, each satellite's pseudorange and Doppler taken one at a time on `pvt.py`'s satellite model, per-satellite bias states, static / walking / vehicle models | `firmware/lib/nav/nav_kf.c` |

### Boards and links

| File | What it does | Reference for |
|---|---|---|
| [boards.py](boards.py) | The carrier's board profile, in one place: clocks, flash map, pins, host link, PPS pin, programmer. stdlib | the SoC generator, `scripts/carrier_load.py`, the tests |
| [max2769b.py](max2769b.py) | Builds the MAX2769B configuration words; the design configuration the firmware must write. stdlib | `gateware/rtl/max2769b_regs.vh` |
| [host_proto.py](host_proto.py) | The receiver's binary protocol as the PC and the Pi see it: the frame codec, the register addresses and names. stdlib | the PC side of `firmware/gnss/proto.h` |
| [soc_build.py](soc_build.py) | What a SoC build directory says about itself (its flash map, constants, identifier), and the checks before anything is programmed: the bitstream passed the clock rule and timing, the firmware belongs to that SoC. stdlib | `scripts/carrier_load.py` |
| [flash_update.py](flash_update.py) | The host side of the receiver's flash update service (frame `0x30`) and of the BIOS's serial boot, over any byte transport. stdlib, pyserial for the port | `firmware/gnss/update.h`, `scripts/carrier_update.py` |
| [mcu_link.py](mcu_link.py) | The carrier's FPGA to STM32 SPI frame format, CRC-8 and flow control. stdlib | `gateware/litex/cores/mculink.py`, `firmware/stm32` |
| [status_led.py](status_led.py) | Decodes the status LED from register `0x54` (the carrier has one green LED) and holds the logic of an LED check. stdlib | `firmware/gnss/led_status.c` |
| [devpaths.py](devpaths.py) | The build root and the toolchain locations, from environment variables. stdlib | every build script |
| [jtag.py](jtag.py) | Bit-level JTAG: the TAP state machine, and a SEGGER J-Link driven through SEGGER's own J-Link library (for J-Links openFPGALoader cannot open). stdlib | `scripts/carrier_load.py --backend segger` |
| [ecp5_jtag.py](ecp5_jtag.py) | The ECP5's SRAM load, its JTAG-to-SPI bridge to the configuration flash, and Winbond flash erase, program and read-back, on top of `jtag.py`. stdlib | `scripts/carrier_load.py --backend segger` |

`__init__.py` re-exports the constants, the channel list and the code generator.

Everything in the package runs on a PC with no board, with one exception: `jtag.py` talks to a J-Link probe, and
`ecp5_jtag.py` to the FPGA through it. That path is **Verified on hardware**: `scripts/carrier_load.py --backend segger`
programmed the first carrier board with it ([bring-up record](../docs/CARRIER_BRINGUP.md), steps 3 to 5).

## How the modules depend on each other

What each module imports from this package, taken from its import statements. The modules not listed
(`constants`, `capture_format`, `boards`, `devpaths`, `host_proto`, `max2769b`, `mcu_link`, `soc_build`, `status_led`,
`jtag`, `ecp5_jtag`) import nothing from it.

```
code              constants
almanac           constants
ephemeris         constants
simulate          code, constants
frontend_sim      capture_format, code, constants
frontend_fast     frontend_sim
correlator_model  capture_format, code, constants
acquire           code, constants
acquire_coherent  acquire, capture_format, code, constants
acquire_fw_model  acquire, capture_format, code, constants, correlator_model
track             constants, correlator_model
navmsg            constants, ephemeris, simulate
pvt               constants, ephemeris
nav_kf            constants, pvt
rinex_nav         ephemeris
sim_capture       capture_format, constants, simulate
observables       constants, ephemeris, navmsg, pvt, track
flash_update      host_proto
scenario          capture_format, constants, ephemeris, frontend_fast, frontend_sim, navmsg, pvt, rinex_nav
```

## Tests

Each module has a test file in [tests/](../tests/README.md): `tests/test_<module>.py` for most of them, and
`tests/test_fw_*.py` for the C ports that are compared against them.

## See also

* [The Python package](../docs/software/python-package.md): purpose, install, a worked example
* [Host tools](../docs/software/tools.md)
* [How the project is tested](../docs/testing/README.md)

Source of truth: the module docstrings and imports in this directory, checked against `tests/` for the
"Reference for" column.
