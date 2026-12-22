# Correlator engine RTL: status, verification, resources

The Verilog of the correlator engine: its files, how it is verified against the Python model, and what it costs in the
FPGA. The specification it implements is [CORRELATOR_SPEC.md](CORRELATOR_SPEC.md).

Status: **RTL bit-exact with `glonass/correlator_model.py`** (2 s of 2-bit samples, 9 channels
over all three engines, both sample timings, 12 667 records + 18 snapshot lines) **and timing
closed at the FW-9 correlator clock of 96 MHz** in standalone synthesis (nextpnr 108.0 /
101.9 / 105.1 MHz for seeds 1 / 2 / 3, all PASS). It is integrated into the LiteX SoC through the
Wishbone wrapper `gateware/rtl/corr_wb.v` (2 engines = 10 channels); in the carrier's primary image
the whole SoC closes with `clk96` at 102.34 MHz, see "Fit" below. Those figures are **Simulation
only** (simulation and synthesis). **Verified on hardware:** on the first carrier board the receiver
tracks real satellites and decodes their data with this engine ([Status](../STATUS.md)).

Files (all plain Verilog-2005):

| File | What |
|---|---|
| `gateware/rtl/corr_engine.v` | one 5-slot barrel-ring engine (mixer, code ROM, NCOs, 6 accumulators, dump/commit, record FIFO) |
| `gateware/rtl/corr_top.v` | 3 engines = 15 channels, sample sequencer, CSR bus, LOAD/COMMIT loader, record drain, mailbox + config BRAM, snapshot. **The register map is in this file's header.** |
| `gateware/rtl/corr_params.vh` | field layouts, constants (mirror of the model) |
| `gateware/rtl/corr_code_rom.vh` | generated 511 x 3 code ROM `{c[n+1], c[n], c[n-1]}` (`gen_corr_code_rom.py`) |
| `gateware/sim/corr/top_corr_synth.v` | synthesis/timing wrapper (serial bus, 1-of-5 sample_valid) |
| `gateware/sim/corr/gen_corr_vectors.py` | drives the golden model: samples / script / expected records / expected snapshots |
| `gateware/sim/corr/tb_corr.v` | firmware-style testbench: everything through the bus |
| `gateware/sim/corr/run_corr.sh` | the regression (Verilator or Icarus); locks its vectors directory |
| `gateware/sim/corr/synth_corr.sh` | yosys + nextpnr run; records the exact nextpnr command line and a one-line summary |
| `tests/test_corr_rtl.py` | pytest wrapper (fast subset by default, 2 s run with `GLONASS_SLOW=1` or `-m slow`) |

## Architecture in one paragraph

`CORRELATOR_SPEC.md` section 5 as written: 3 engines x 5 slots at 96 MHz (`clk96` from
the carrier's PLL: 19.2 MHz x 30 = 576 MHz VCO, / 6, FW-9 clear), one sample per 5-clock ring revolution. Each engine
is a barrel pipeline: the 246-bit fast state of its 5 channels circulates through 5
register stages, hop E reads the slot's slow config (LUTRAM), hop A does the mixer / E-L
selects / code ROM, hop B the NCO advance, hop C the six accumulates and the decision
whether the loader's pending update is for this slot, hop D the dump, commit,
LOAD/DISABLE and the FIFO push. Per-slot slow state (FCW words, half spacing,
dump_epochs, start_sample, armed shadow, seq) sits in LUTRAM rather than in the ring or
in block RAM: a DP16KD is 36 bits wide at most, so the 246-bit ring state would have
cost 11 DP16KD per engine; the two DP16KD the block does use are the config staging
BRAM (bus write / loader read) and the 512 x 32 record mailbox (drain write / bus read).
The ring free-runs; a revolution without a sample is a null revolution, which bounds the
LOAD/COMMIT latency (<= ~20 clocks) without samples and makes the engine timing
independent (replay from a stored capture at any rate gives identical records).

Deviations from the spec text (the model is the authority, and the spec says so):

* Register map is `corr_top.v`'s (ID `0x434F5202`, "map v2"): word addresses, 2-cycle
  read latency, `DUMP_BANK` instead of per-channel `LAST_SEQ` (the seq is word 0/15 of
  the record), `LD_*`/`SH_*` words are write-only BRAM, plus the measurement snapshot.
* Start compare is `g - start_sample` sign (wrap-safe "g >= start", model semantics),
  not equality.
* One FIFO per engine (16 deep, LUTRAM) with a shared drain; the snapshot rides the same
  path and is merged into a record when both happen in the same hop.
* The model's clamps (`code_fcw >= CODE_FCW_MIN`, `dump_epochs` in 1..10) are applied by
  the loader while it fetches the LD/SH words, not inside the engine (same result, keeps
  the hop-D LUTRAM write data a plain register).

## Measurement snapshot (pseudorange formation)

Write `SNAP`; at the start of the next sample revolution (sample G) every channel's NCO
state *as it stands at the start of sample G+1* (prompt chip, code fraction, carrier
phase, epochs completed in the current dump period, seq of the record that period will
produce) is captured within one revolution and written to `0x040 + 4c`; `SNAP_SAMPLE`
= G+1. Same convention as a record's `CODE_FRAC`/`CARR_PHASE` (state at
`EPOCH_SAMPLE`), so a snapshot of channel c is consistent with its records:
`code phase(G+1) = record.code_phase(EPOCH_SAMPLE) + (G+1 - EPOCH_SAMPLE) * code_fcw`
holds exactly in the NCO integer domain. Verified against the model at two sample
indices in the regression (`snap_expected.txt`), and the testbench asserts
`SNAP_LO/HI == G + 1` after every snapshot.

Firmware notes: `SNAP.busy` is set by the request and cleared when the last channel's
words are written, but the request is only taken up by the next *accepted* sample --
with the stream stopped (`CTRL.EN = 0` or no `sample_valid`) busy stays set forever, so
do not poll it then (SOFT_RESET clears it). Firmware should read `SNAP_LO/HI` rather
than assume which sample the snapshot describes: the request lands on whatever sample
is accepted next.

## Verification

`bash gateware/sim/corr/run_corr.sh` (defaults: 2.0 s, 38 400 000 samples, 9 channels
on channels 0-6, 10, 14 = all three engines including slots 0 and 4 of engine 2):

* Scenario (gen_corr_vectors.py, seed 1): band edges and a negative carrier FCW, all 16
  LUT bins, E/L across the 510 -> 0 wrap, d = 0.1 / 0.5 / 0.9 / 1.5 chip (`half_spacing`
  up to `0xFFFFFFFF`), 1 / 2 / 3 / 4 / 10-epoch dumps, code-FCW clamp at LOAD and at
  commit, dump_epochs clamp (0 -> 1, 99 -> 10), the fastest legal code (`code_fcw =
  0xFFFFFFFF`, epoch = 512 samples: one record every 2560 clocks on that channel),
  late `start_sample`, ~1000 mid-run frequency-word commits (CARR_FCW / CODE_FCW /
  DUMP_EPOCHS / HALF_SPACING, single and combined), a mid-run RELOAD, a DISABLE, two
  measurement snapshots.
* Check: every mailbox record (16 words, read over the bus with the seq-marker protocol)
  is text-diffed against `records_to_text()`; every snapshot word against the model
  state. Both GAP_MODE 0 (1 sample per 5 clocks) and GAP_MODE 1 (random 5..8 clock
  spacing) must match. Bus-level checks in `tb_corr.v`: ID and CAPS (N_CH 15, N_ENG 3,
  N_SLOT 5, 24 accumulator bits, 4 LUT phase bits); a LOAD/DISABLE/COMMIT strobe to the
  non-existent channel 15 is ignored (no `LD_PENDING`, loader not busy, `SH_MASK` = 0);
  `irq = |(DUMP_PENDING & IRQ_MASK)` is high whenever a pending bit is read and low at
  the end; `SNAP_LO/HI == G + 1`; `SAMPLE_LO/HI == samples fed`; `DUMP_OVERRUN == 0`;
  no sticky STATUS flags; no pending strobes. Before writing SNAP the testbench waits for
  `SAMPLE_LO == G`: the stream has paused after feeding sample G-1, but that sample can
  still be buffered inside the block, and a request written before its revolution starts
  attaches to it (SNAP_LO then reads G).
  Firmware does the same, or simply reads SNAP_LO/HI.
* Result, in `<build-root>/host_tests/corr/`:
  **12 667 records and 18 snapshot lines bit-exact in both modes** -- `run_corr.sh`
  prints `==> GAP_MODE=0 PASS (12667 records, 18 snapshot lines bit-exact)`, the same for
  GAP_MODE=1, and `run_corr.sh: ALL PASS` (logs `sim/run_g0.log`, `sim/run_g1.log`; got /
  expected files under `vectors/`). Per channel: 00 2000, 01 1998, 02 1996, 03 1936,
  04 999, 05 201, 06 41, 10 2000, 14 1496 records.
* Simulators: Verilator 5.051 (OSS CAD Suite) built with the xpack mingw g++ runs the
  testbench at ~2 M clocks/s (2 s of samples in ~2.5 min per mode); Icarus at ~15 k
  clocks/s is kept for short runs (`SIM=iverilog SECONDS_SIM=0.004`). The OSS CAD Suite
  must precede the mingw bin directory in PATH (its `vvp` otherwise loads mingw's
  `libstdc++-6.dll` and segfaults on start); `run_corr.sh` and the pytest set PATH that way.
* pytest: `.venv/Scripts/python -m pytest -q -o addopts="" tests/test_corr_rtl.py`
  -- ROM include freshness, params vs model, scenario corner coverage, a short RTL run
  (Verilator binary if built from exactly the current sources -- `obj_g*/sources.md5`, a
  content hash, not mtimes -- else Icarus over the first 25 000 samples), replay-timing
  independence (Verilator); 5 passed + 1 skipped in ~6 s. The 2 s regression is
  `@pytest.mark.slow` and skips unless `GLONASS_SLOW=1` or `-m slow`; with
  `GLONASS_SLOW=1` all 6 pass in ~5.5 min.
* `run_corr.sh` takes `mkdir $OUT/vectors.lock` for the whole run and exits 2 if the
  lock exists, so a second invocation cannot rewrite `samples.hex` under a running
  simulation. Use `CORR_OUT=<dir>` to run two regressions side by side.

## Resources and timing

`bash gateware/sim/corr/synth_corr.sh` -> yosys `synth_ecp5` + nextpnr-ecp5, exact
command line kept in `synth/nextpnr_cmd.txt`:

```
nextpnr-ecp5 --25k --package CABGA256 --speed 6 --json corr.json --freq 96 --seed 1 --router router1 --textcfg corr.config --log nextpnr.log
```

`top_corr_synth` (3 engines, 15 channels, N_SLOT = 5), build dir
`<build-root>/host_tests/corr/synth/` (`synth/summary.txt`):

| Resource | Used | Note |
|---|---|---|
| LUT4 (yosys) | 5 337 | + 927 CCU2C carry cells, PFUMX / L6MUX21 slice muxes |
| TRELLIS_COMB (nextpnr) | 10 565 / 24 288 (43 %) | logic 5 337 + carry 1 854 + RAM 1 976 + RAMW 988 LUT4s before packing |
| RAM-capable LUTs | 1 976 / 3 036 (65 %) | the LUTRAM (FIFOs + slow config) can only go in RAM-capable slices: this, not LUT count, is what constrains placement |
| TRELLIS_DPR16X4 (LUTRAM) | 494 (RAMW 494 / 3 036) | 3 x (91 FIFO + 63 config/shadow) + 16 snapshot + misc |
| TRELLIS_FF | 6 977 / 24 288 (29 %) | 3 x (5 x 246 ring + ~530 pipeline) + drain/loader/bus |
| DP16KD | 2 / 56 | config staging BRAM, record mailbox |
| MULT18X18D | 0 / 28 | the mixer is shift-add, so yosys has no multiplier to infer |
| **Fmax** | **107.99 MHz, PASS at 96.00 MHz** (seed 1, router1, no `--timing-allow-fail`, `corr.config` written, nextpnr exit 0) | the other seeds: below |

Seed sweep (the same command with `--seed 2` and `--seed 3`):

| seed | Fmax (post-route) | critical path |
|---|---|---|
| 1 | 107.99 MHz PASS | `srst` -> engine 0 `cfg_fcw_c` LUTRAM write data (1.5 ns logic, 7.8 ns routing) |
| 2 | 101.86 MHz PASS | engine 2 FIFO `wp` -> FIFO LUTRAM write (2.1 / 7.7 ns) |
| 3 | 105.13 MHz PASS | engine 2 FIFO `wp` -> FIFO LUTRAM write (2.1 / 7.4 ns) |

Every seed has >= 0.6 ns of margin; the remaining paths are one flop -> one or two LUTs ->
LUTRAM, i.e. pure routing distance, which is what a fuller SoC placement will change. `--router
router2` is not usable with this OSS CAD Suite build (nextpnr aborts with `std::out_of_range`
while setting up routing resources), so the SoC build should sweep `--seed` with router1.

### What the timing rests on

The slow path in a design like this is the loader's answer to one slot: from the ring's slot number out to `corr_top` (which
engine, which channel is pending), back into the engine and into its LUTRAM write data. That is only 2.4 ns of logic, but
10 ns of routing across the die. These choices keep it short, and none of them is visible in the records:

* `corr_top` registers the loader's "update valid" flag once per engine (`upd_valid_e`).
* The engine decides at hop C whether the update is for the slot in hand (`t3_ld`, `t3_cm`, `t3_ds`, `t3_mask`), so in hop D
  every multiplexer and LUTRAM write enable is driven from a flip-flop.
* The model's clamps sit in the loader (`clamp_word`) and not in hop D. They work on a registered BRAM word, because the
  block RAM's output alone takes 5.6 ns.
* The drain latches the engine's number one clock before it latches that engine's FIFO head, and the record-word
  multiplexer to the mailbox has two registered stages (4 x 4:1, then 4:1) instead of one 16:1 over the 364-bit record.
* The loader keeps a one-hot copy of the channel it serves (`lch_oh`), picks the lowest pending channel with a carry chain
  (`any_pend & ~(any_pend - 1)`) and decodes the bus channel with `1 << cfg_ch`, so every pending-bit and `SH_MASK` update
  is plain AND/OR logic.

The price is latency: a LOAD is applied within about 20 clocks of its strobe without samples, and the drain takes two
clocks more per record.

## Fit with the SoC

One metric (nextpnr `TRELLIS_COMB` / `TRELLIS_FF` after packing). The carrier's primary image (the SoC with the 2-engine correlator, the SDRAM controller, the STM32
link and the PPS output; no virtual front end), from the build log of `carrier_live48_sdram_mcu`, nextpnr 0.11.1, seed 1:

| Resource | Used | Of |
|---|---|---|
| `TRELLIS_COMB` | 19 967 | 24 288 (82 %) |
| `TRELLIS_FF` | 11 119 | 24 288 (45 %) |
| `DP16KD` | 52 | 56 (92 %) |
| `MULT18X18D` | 4 | 28 (14 %) |
| `TRELLIS_RAMW` (LUTRAM) | 600 | 3 036 (19 %) |
| Fmax `clk96` | 102.34 MHz, PASS at 96.01 | |
| Fmax `sys` | 57.56 MHz, PASS at 48.00 | |

So the correlator fits with the rest of the SoC, with two caveats: (1) block RAM is the tight resource (52 of 56; the correlator itself needs 2: the config staging
and the record mailbox), so a larger `sram` or capture buffer in block RAM does not fit; (2) the 96 MHz clock closes with a few MHz to spare, and the margin moves
with the seed and with small RTL changes: sweep `--seed` (router1; `router2` is not usable with this OSS CAD Suite build). A `--target harness` image adds the virtual
front end, which has not been built for the carrier, so its area is not stated here. A 4 x 4-slot variant at 76.8 MHz is not needed now that 96 MHz closes; it would need a
new PLL output and a fresh FW-9 check (76.8 x 21 = 1612.8 MHz is only 1.2 MHz above the 1592.4..1611.6 MHz window).

## Integration notes for the LiteX wrapper (implemented in `corr_wb.v`)

* Clock: the block runs in one domain. Live: `clk96` from the carrier's PLL. The sample path from a
  19.2 MSPS source in `sys` (virtual front end at 48 MHz) needs a 2-flop `sample_valid`
  toggle/pulse synchroniser + a registered nibble (48 -> 96 MHz, both derived from the
  same PLL family), or a small async FIFO; the block accepts any spacing >= 5 clocks.
* Bus: 10-bit word address, write on `bus_we`, `bus_rdata` valid 2 cycles after the
  address. A Wishbone slave in `clk96` with a LiteX `WishboneAsyncBridge` (or running the
  whole block in `sys` for replay at <= 9.6 MSPS) is enough; no other CDC because all
  state and the mailbox live inside the block.
* IRQ: level, `|(DUMP_PENDING & IRQ_MASK)`; synchronise into `sys`.
* Firmware per record: `DUMP_PENDING` -> `DUMP_BANK[c]` -> 16 mailbox words -> check
  `w0 >> 16 == w15` -> RW1C -> SH words + COMMIT_REQ. Do not touch a channel's SH words
  while its `CM_PENDING` bit is set. LOAD: 8 LD words + strobe; `LD_PENDING` clears when
  applied (<= ~20 clocks without samples).
* Sticky flags: `STATUS.SAMPLE_DROP` clears on any STATUS write; `STATUS.FIFO_OVF` only
  on rst / SOFT_RESET (it must never set). `DUMP_PENDING` / `DUMP_OVERRUN` are RW1C and a
  clear in the same clock as a new record keeps the new bit.
* Channels `c >= N_CH` (15 with 3 x 5) exist in the address map only: writes are
  ignored, reads return 0.

## Known limits / open items

* 15 channels are 3 engines x 5 slots; `N_SLOT` must equal the clocks per sample (5 at
  96 MHz / 19.2 MSPS). Running the engine in the 48 MHz `sys` domain live is not
  possible (2.5 clocks per sample); replay from a stored capture at <= 9.6 MSPS is.
* `LD_*` / `SH_*` words are not readable back (the BRAM read port belongs to the
  loader); `SH_MASK` and the pending bitmasks are.
* No per-channel `LAST_SEQ` register; word 0 of the mailbox record carries the seq.
* Timing is closed standalone with >= 0.6 ns margin over three seeds, and in the carrier's primary image (102.34 MHz for
  `clk96`); a rebuild may still need a `--seed` sweep (router2 crashes in this nextpnr).
