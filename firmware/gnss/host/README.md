# The host model of the receiver firmware

The receiver firmware, compiled unchanged for a PC and wrapped in models of the FPGA around it, so you can run the whole receiver (search, tracking, fixes, NMEA, the binary protocol) with no hardware. The same firmware runs on the first carrier board ([docs/STATUS.md](../../../docs/STATUS.md)); the host model is where it meets a known sky, and faults the board can't be asked to produce.

Everything above the hardware interface `hal.h` is the same C that runs on the carrier: [firmware/gnss](../README.md) and [firmware/lib](../../lib/README.md). Only the machine below it is replaced. The tests, the fault injection and the CPU benches all use it. Example output in the documentation ([NMEA](../../../docs/firmware/nmea.md), [receiver flow](../../../docs/firmware/receiver-flow.md)) comes from it and is **Simulation only**.

## What is real and what is modelled

| Part | In the host model |
|---|---|
| main loop, interrupt handlers, channel manager, tracking, navigation decoding, PVT, clock filter, NMEA, binary protocol | **the firmware's own C**, compiled with mingw-w64 into a DLL |
| register-level peripherals: correlator, capture engine, UART, 1 kHz timer, PPS core (and the virtual front end of the harness build) | `hal_host.c`, which makes the firmware's own drivers run unchanged |
| the sample stream | `glonass/frontend_fast.py`, bit-exact with the virtual front end's Verilog; in the live build it plays the scenario as the RF module's ADC stream |
| the correlator | `glonass/correlator_model.py`, bit-exact with `corr_top.v`, one record at a time, with the firmware's commit, load and disable strobes applied before the next sample |
| time | one main-loop pass costs 1 ms of stream time ("fast CPU"); with `realistic_time=True` it costs the CPU time the firmware declares for the step (an acquisition bin about 20 ms per block, a cold fix 0.9 s, a warm fix 0.29 s) |

The model does **not** run the SoC, the real CPU speed or the real interrupt timing. For those use `gnss_soc_sim.py` and `gnss_cycles.py` below. A run is slow: about 6 to 8 s of wall time per second of stream.

## Which build it runs

`HostHarness(glsc, live=True, defines={"GNSS_CODE_IN_SDRAM": 1})` is the carrier's SDRAM image as far as the firmware's options go: the live build, the background search, the nav cache, no re-search rules, a channel limit of 8 ([configuration](../../../docs/firmware/configuration.md)). Without `defines` the live build has the XIP fallback's options instead: the re-search rules with re-hand-off, a channel limit of 7, no background search. `live=False` (the default) is the harness build, where a scenario player and a virtual front end do what the RF module does.

In all of these the position engine runs inside the receiver firmware (`ENGINE=local`), as on the carrier's fallback images: the snapshot solver, no navigation filter. The carrier's primary image solves on the STM32 instead. To run that split on the PC, `cosim` in [engine_host.py](../../stm32/host/engine_host.py) builds the STM32's engine for the host, with its navigation filter, and moves the bytes of the link's engine channel between the two every millisecond: `fpga_lines, engine_lines, h, eng = engine_host.cosim(glsc, 16.0, defines={"GNSS_CODE_IN_SDRAM": 1}, live=True)` gives the receiver firmware's lines and the engine's sentences separately.

## You'll need

* the repository's Python environment (`.venv/Scripts/python`);
* the mingw-w64 `gcc` (`MINGW_GCC_DIR`, default from `glonass/devpaths.py`); the DLL build is written for Windows. The DLL is built on first use into `<build-root>/gnss/host/`. Set `GLONASS_GNSS_BUILD` to put it somewhere else.

## Run it

Save this as a file and run it from the repository root: `.venv/Scripts/python demo.py`.

```python
import sys
sys.path[:0] = [".", "firmware/gnss/host"]
import fault_catalogue as FC
import gnss_host as G
from glonass import scenario as sc

scn = FC.build_scenario("wtzr6", 14)              # Wettzell, 6 satellites, 14 s
# the carrier's SDRAM image: the live build with the code in SDRAM (background search on)
h = G.HostHarness(sc.scenario_to_bytes(scn), live=True, defines={"GNSS_CODE_IN_SDRAM": 1})
h.run_until(12)                                   # 12 s of stream time
lines, frames = G.split_uart(bytes(h.tx))
print("\n".join(l for l in lines if l.startswith(("$GNGGA", "$PGLNS,S"))))
```

You should see a no-fix epoch every second until the first fix at about 10 s, then a fix every second (real output, the middle lines left out):

```
$GNGGA,,,,,,0,00,,,M,,M,,*78
$PGLNS,S,1,T,0,0,6,0,0,-*47
$GNGGA,,,,,,0,00,,,M,,M,,*78
$PGLNS,S,2,T,0,0,6,0,0,-*44
...
$GNGGA,,,,,,0,00,,,M,,M,,*78
$PGLNS,S,9,T,0,0,6,0,0,-*4F
$GNGGA,181008.20,4908.652540,N,01252.732326,E,1,06,1.3,628.3,M,45.4,M,,*7E
$PGLNS,S,10,F,0,0,6,6,0,-*63
$GNGGA,181009.20,4908.652252,N,01252.730286,E,1,06,1.3,626.9,M,45.4,M,,*76
$PGLNS,S,11,F,0,0,6,6,0,-*62
```

All six satellites are tracked from the first second, because in the fast-CPU model the search takes under a second of stream time. `cpu` and `isr` in `$PGLNS,S` are 0: the host has no CPU timing.

`h.tx` holds every byte the firmware sent; `G.split_uart` separates NMEA lines from binary frames; `h.send(G.frame(0x03, bytes([0x42])))` sends a register read ([registers](../../../docs/firmware/registers.md)). Useful `HostHarness` options: `live=True` (the live build: no scenario player, clock wait, MAX2769B check; the scenario plays as the ADC stream), `pps=True` (the PPS core model), `rf_clock=False` (start with no RF clock), `realistic_time=True`, `faults=` (a fault plan), `defines={...}` (options of `gnss_cfg.h`). The module docstring of [gnss_host.py](gnss_host.py) lists the rest.

The scenarios are the Wettzell scenario of the fault catalogue, from real IGS broadcast ephemerides: `wtzr6`, `wtzr5`, `wtzr3` (6, 5 or 3 satellites) and two that cross GLONASS midnight and the UTC day boundary. The test position is Wettzell, Germany.

## Boot the real image in a model of the SoC

`gnss_soc_sim.py carrier` runs the firmware image that `carrier_load.py` would write, as the carrier's BIOS hands over to it, on an RV32IM model of the SoC with its caches, the SDRAM and its L2, the RF module's clock, the MAX2769B and the STM32 link, until the first NMEA epoch:

```bash
.venv/Scripts/python firmware/gnss/host/gnss_soc_sim.py carrier --build <build-root>/carrier_live48_sdram_mcu --fw <build-root>/carrier_gnss_live48_sdram_mcu/gnss.bin --seconds 3
```

The primary image's firmware is built `ENGINE=mcu` (its `gnss.bin.soc` says `engine=mcu`): the model then puts the
STM32's position engine on the link's engine channel -- its host build (`firmware/stm32/host/engine_host.py`),
answering at once -- and the engine's GGA / RMC / GSA / GSV / VTG / ZDA join the UART text between whole lines, as
the STM32's merge does. The report's `engine` entry counts the bytes each way.

It takes about half a minute and prints a long JSON report: the handoff (image length, copy to SDRAM), the CPU accounting, the cache and L2 statistics and the UART text. The first position sentence comes 1.3 s after the CPU starts (64.1 million cycles at 48 MHz) and the receiver firmware's own first status line at 1.4 s (69.6 million), and the run ends with:

```
gnss_soc_sim carrier: PASS - wanted output seen
```

With `--scenario <file.glsc>` the scenario is played as the live ADC stream and `--fixes <n>` waits for that many fixes; such a run takes tens of minutes.

## The files

| File | What it is |
|---|---|
| [gnss_host.py](gnss_host.py) | `HostHarness`: builds the DLL, runs the stream, the correlator model and the tick, collects the UART bytes |
| [hal_host.c](hal_host.c) | `hal.h` on the PC: the registers of the correlator, front end, capture engine, UART, timer and PPS core |
| [faults.py](faults.py) | fault injection: lost or torn records, lost strobes, dropped samples, noise and tones, missed ticks, a stalled main loop, absent RF clocks, scenario faults (dropouts, bad ephemerides, a pseudorange bias) |
| [fault_catalogue.py](fault_catalogue.py) | named cases (`rec_loss`, `fe_lost_clock_glitch`, `bg_rise`, `time_hold_*`...), each with its expectations; the Wettzell scenarios |
| [invariants.py](invariants.py) | the grading of every fault run: integrity (fix and UTC against the truth), recovery, liveness, health bits, PPS |
| [search_scenarios.py](search_scenarios.py) | live-sky search scenarios: a satellite rising or setting while others are tracked |
| [gnss_soc_sim.py](gnss_soc_sim.py) | boots a built firmware image (`gnss.bin`) on an RV32IM model of the carrier's SoC until the first NMEA epoch |
| [gnss_cycles.py](gnss_cycles.py) | CPU load of the interrupt paths on the target, measured in an RV32 simulator with cache models; also the channel-count budget |
| [gnss_map.py](gnss_map.py) | memory map and static worst-case stack of a built `gnss.elf` |
| [gnss_bench.c](gnss_bench.c), [gnss_bench.ld](gnss_bench.ld), [gnss_bench_regs.h](gnss_bench_regs.h) | the bare-metal RV32 build that `gnss_cycles.py` runs: a RAM-backed register file instead of the SoC |
| [mock_csr/](mock_csr/pps_mock.c) | `hal_litex_pps.h` compiled against a mock `csr.h`, so the real PPS driver is tested register by register |

## Commands

```bash
.venv/Scripts/python -m pytest tests/test_fw_gnss_host.py -s                    # the end-to-end run (about 2 min)
.venv/Scripts/python scripts/fault_matrix.py --list                             # the fault catalogue
.venv/Scripts/python scripts/fault_matrix.py --only rec_loss --jobs 2           # one case
.venv/Scripts/python firmware/gnss/host/gnss_map.py <build-root>/carrier_gnss_live48_sdram_mcu/gnss.elf
.venv/Scripts/python firmware/gnss/host/gnss_cycles.py                          # CPU load; needs the RISC-V toolchain
```

Fault injection and the matrix are described in [testing](../../../docs/testing/fault-injection.md). Run the slow tier of the host tests with `-m slow`.

## Next

* [Firmware overview](../../../docs/firmware/README.md) and [receiver flow](../../../docs/firmware/receiver-flow.md)
* [Testing](../../../docs/testing/README.md)
* [firmware/gnss](../README.md)
