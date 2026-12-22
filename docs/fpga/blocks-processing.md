# FPGA blocks: processing

The blocks that work on the sample stream: the correlator bank, the virtual front end that generates a known signal, and
the PPS generator. For each: what it does, why, its interface and its status.

> **Note:** On the first carrier board the correlator tracks real satellites (**Verified on hardware**). The virtual front end has not
> run on a board, and the PPS pin has never been measured (**Not yet tested**). Each block's status is at the end of its section;
> [Status](../STATUS.md) has the overview.

The front-end blocks are on [blocks](blocks.md), the CPU side on [host and memory](blocks-host-memory.md). Registers with
addresses are in the [memory map](memory-map.md).

## Correlator bank

**What.** Ten tracking channels. For each satellite it keeps a local copy of the satellite's signal (a carrier at the expected
frequency and the 511-chip ranging code at the expected delay), multiplies the incoming samples by it, and adds the products up
for one or more milliseconds. When the local copy lines up with the real signal, the sums are large. Every dump period the hardware
writes a 16-word *record* with six sums (early, prompt and late, each as I and Q) plus the exact position of the local copy.

**Why.** At 19.2 million samples per second a 48 MHz CPU cannot multiply every sample by ten replicas. The hardware does that;
the firmware reads one record per channel per millisecond instead and closes the tracking loops in software, which is easy
to change.

**How.** `corr_top.v` holds two `corr_engine.v` rings of five channel slots each (`corr_wb.v` is the SoC wrapper). Each ring is a
"barrel": the state of the five channels moves through five pipeline stages, one stage per clock, so a single set of arithmetic
serves five channels. One revolution is 5 clocks of the 96 MHz `clk96`, which equals one 19.2 MHz sample: every channel meets
every sample exactly once.

| | |
|---|---|
| Channels | 10 (`N_ENG` 2 x `N_SLOT` 5); the module supports up to 3 engines, the SoC builds 2 |
| Clock | `clk96`; the CPU side is `sys` and crosses through `corr_wb.v` ([clocks](clocks.md)) |
| Per channel | carrier NCO and code NCO (32-bit fractions), chip counter 0 to 510, six 24-bit sums |
| Dump period | 1 to 10 epochs of 1 ms (`LD_DUMP_EPOCHS`); one record at the end of each |
| Record | 16 words in a two-bank mailbox (bank = `seq & 1`). Accept it if word 0 shifted right by 16 equals word 15 |
| Interrupt | CPU line 2, a level: `DUMP_PENDING & IRQ_MASK` |
| Register window | `0x8200_0000`, 4 KiB, 32-bit accesses only |

**What the firmware does with it**, in order: `LOAD` a channel (carrier and code phase and rate, E-L spacing, dump period, and the
*start sample*: the channel begins at exactly that sample index); wait for the interrupt; read record n; compute new rate
words; write them with `COMMIT_REQ` during period n+1; they take effect for period n+2 ([how it works](../how-it-works.md)
explains the loops). `DISABLE` stops a channel. `SNAP` asks every channel to report where its local copy stands at one
sample index, which is how pseudoranges are formed.

**Cost of the bus.** Every register access crosses into `clk96` and back: about 8 `sys` cycles (170 ns), measured in
`tb_corr_wb`. Servicing one record takes about 21 accesses, 3.6 microseconds; ten channels at one record per millisecond is
about 3.6 percent of the CPU. How many of the ten channels the CPU can actually service, with the arithmetic of tracking on top, is a
firmware budget: by default the firmware tracks 8 at once with the primary image and 6 with the others, and never more than 8
(`GNSS_TRACK_MAX`, [configuration](../firmware/configuration.md)). See "CPU budget" in [CARRIER_BRINGUP.md](../CARRIER_BRINGUP.md); its figures
are **Simulation only**.

**Without `clk96`:** the bridge abandons an access after 1,023 `sys` cycles and answers `0xDEADC10C`; see [clocks](clocks.md).

**Status.** **Verified on hardware**: on the first board it tracks real satellites. It held k = +3 at 40 to 43 dB-Hz about 8 s after start, then
k = +2, -2 and +3 with their ephemerides decoded ([step 8](../CARRIER_BRINGUP.md#8-the-receiver-the-sdram-image-first)). The antenna sat indoors by a
window, which showed at most four satellites at a time ([Status](../STATUS.md)), so more than four channels at once is **Not yet tested** on the board.

Bit-exactness: **Simulation only**, against the Python model `glonass/correlator_model.py`. The full-length run (`bash gateware/sim/corr/run_corr.sh`)
compares 12,667 records over 2.0 s of samples, for the correlator on its own and behind `corr_wb.v`, with two sample timings each; its output is on
[simulation](simulation.md). Real output of the short regression that `run_all.sh` ends with:

```text
  PASS  corr_bitexact  (97 s, verilator, 0.05 s): corr_top.v and corr_wb.v == correlator_model.py (4 variants)
```

The full specification is in [CORRELATOR_SPEC.md](../reference/CORRELATOR_SPEC.md) and the RTL report in [CORR_RTL.md](../reference/CORR_RTL.md).

## Virtual front end

**What.** `sim_frontend.v` is a signal generator that behaves like the MAX2769B: it produces 19.2 million 2-bit I/Q samples per
second containing simulated GLONASS satellites plus noise. The SoC builds it with 10 channels
(`vfe_wb.v` is the wrapper). It exists only in `--target harness` images.

**Why.** It lets the whole receiver run, and be graded against a known truth, with no antenna. A scenario says where the
satellites are; the receiver's fix can be compared with the scenario's true position ([SCENARIO_E2E.md](../reference/SCENARIO_E2E.md)).
The generator is bit-exact with the Python model `glonass/frontend_sim.py`, so the same scenario run in software gives the same samples.
On the carrier the RF module must still be fitted, because its CLKOUT is the board's only clock.

**How.** The CPU pushes *records* (new phase, code, frequency, rate or amplitude for a channel, applied at a given sample
index) and navigation-data symbols into queues. The firmware's scenario player reads them from a scenario file in the flash (the carrier's scenario
region is 960 KiB). The generator sums the channels, adds noise, and quantises to two bits. Sample timing comes from the sample hub's 2-of-5 pacer,
so the VFE produces exactly 19.2 MSPS from the 48 MHz clock.

| | |
|---|---|
| Channels | 10 (`N_CH`), two per lane (`M` = 2) |
| Register window | `0x8200_1000`, 1 KiB used of 4 KiB, 32-bit accesses only |
| ID | `0x53460A21` = "SF", 10 channels, `M` 2, version 1 |
| Errors | sticky flags `LATE`, `REC_OVF`, `SYM_OVF`, `UNDERFLOW`, `EN_ERR`; their OR is `samplehub_status.vfe_irq` |

**Status.** **Simulation only**: bit-exact in simulation (`vfe_bitexact` in `run_all.sh`), and the firmware of a carrier `--target harness` SoC starts its scenario in the model of the
SoC. There is no bitstream of that image. With the firmware in SDRAM it fills 94 % of the FPGA's logic, and the placer then estimates 85 MHz for the 96 MHz clock and 43 MHz for the
48 MHz one, so it needs to get smaller before it can go on a board (**Not yet tested**).

## PPS generator

**What.** One output pin that produces a pulse whose rising edge starts on a chosen sample. If the firmware knows which sample
index falls on a whole second, the pulse is a pulse-per-second signal derived from the receiver's own time solution.

**Why.** A PPS signal lets another computer (a Raspberry Pi, for example) discipline its clock to the receiver. See the
[PPS timing guide](../guides/pps-timing.md).

**How.** Write `pps_target_lo` and `pps_target_hi` (a 48-bit sample index), `pps_width` (samples; the reset value 1,920,000 is
100 ms) and `pps_period` (0 = one pulse, else re-arm after each edge), then write anything to `pps_arm`. `pps_status` shows
`armed`, `late` (the target was already in the past: nothing fires), `running` and a count of edges produced; `pps_last_lo` and `_hi`
give the index of the last edge. `pps_ctrl` bit 0 enables the pin (it is held low until then), bit 1 inverts it.

* **Live images:** the comparison and the pin's output register run on CLKOUT. The edge is the CLKOUT rising edge at which the sample
  `target` is written into the hub's FIFO: 26 ns after the falling edge that sampled it. After that comes a fixed delay from the CLKOUT
  ball to the PPS ball. The delay is dedicated silicon; the datasheet bounds it at 6.8 ns, plus a slew adjustment. nextpnr cannot
  model it, so it has to be measured against CLKOUT on the board.
* **Harness images:** compared on `sys`, on the virtual front end's samples.
* **Pin:** the carrier's TP6 (ball D5), 3.3 V logic, and only in `--host-link mcu_spi` images: TP6 is the test-point UART's transmit line otherwise.

> **Warning:** The PPS is invalid after anything that breaks the match between the hub's count and the correlator's `g`: dropped
> samples, a `clear`, or a stream stop and restart. The firmware must derive the sample-to-time mapping again.

**Status.** **Simulation only** (`tb_pps_gen`, `tb_pps_chain`: the write index equals the correlator's `g` sample for sample, and the edge lands on the
right CLKOUT edge). The block is in the primary image that runs on the first board, but its output has never been wired up or measured: the pulse,
the edge-to-pin delay and the PPS accuracy are **Not yet tested**.

## Source of truth

`gateware/rtl/{corr_top,corr_engine,corr_wb,sim_frontend,vfe_wb,pps_gen}.v`, `gateware/litex/cores/{glonass,pps}.py`,
`gateware/litex/glonass_map.md` sections 5, 6 and 8, `firmware/gnss/timing.c`, `firmware/gnss/Makefile` (`TRACK_MAX`), `docs/CARRIER_BRINGUP.md`,
and the simulation output shown.

## Next

* [Host and memory](blocks-host-memory.md).
* [Memory map](memory-map.md): the register windows and CSR pages.
* [Simulation](simulation.md): run the bit-exact regressions yourself.
