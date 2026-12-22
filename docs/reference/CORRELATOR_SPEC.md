# GLONASS L1OF correlator engine: RTL specification

What the correlator engine in the FPGA must do, register by register and sample by sample: the contract between the
Verilog, the Python model and the firmware.

Status: **spec v1.** The RTL that implements it is described in [CORR_RTL.md](CORR_RTL.md). The normative reference is the Python golden
model `glonass/correlator_model.py`. Where this text and the model disagree, the
model wins and this file is the bug. Every number below is pinned by
`tests/test_correlator_model.py`, and the tracking loops that drive the engine are
defined by `glonass/track.py` and `tests/test_track.py`.

Target: ECP5 LFE5U-25F-6BG256C on the carrier board. The engine sits next to the
existing capture path (`adc_capture.v`) and is read by the VexRiscv soft CPU (LiteX).
It replaces the correlators the STM32 would have hosted on the carrier board.

---

## 1. What the engine does

There are 15 independent channels; 14 are needed (one per FDMA channel `k = -7..+6`,
or one per visible satellite) and one is spare. Each channel wipes its own carrier
off the shared 19.2 MSPS 2-bit complex sample stream. It then correlates with
Early/Prompt/Late copies of the single shared 511-chip code, integrates over one
code period (1 ms) or up to ten, and hands the soft CPU an **epoch record** at each
dump. The CPU closes the loops. It writes NCO frequency words, which take effect at
a dump boundary. The FPGA never makes a tracking decision.

## 2. Number formats and widths

| Quantity | Width / format | Why |
|---|---|---|
| Input sample | FW-7 nibble `{I1,I0,Q1,Q0}`, I1 = bit 3; levels `(-1 if sign) * (3 if mag else 1)` | `glonass/capture_format.py`, same as `adc_capture.v` |
| Sample rate | 19.2 MSPS (CLKOUT_19M2) | MAX2769B config `glonass/max2769b.py` |
| Carrier NCO | 32-bit phase accumulator `carr_phase`, 32-bit FCW `carr_fcw` (two's complement, a negative FCW is a negative frequency), advanced once per sample | 4.47 mHz resolution. The band plan needs -3.94..+3.38 MHz ±5 kHz, well inside ±fs/2. One CSR word, one RV32 register |
| Carrier LUT | 16 phases (`carr_phase[31:28]`), entries at bin centres `(i+0.5)·22.5°`, `round(5·cos)`, `round(5·sin)` | See 2.1 |
| Code NCO | 9-bit chip counter `code_chip` 0..510, 32-bit fraction `code_frac`, 32-bit FCW `code_fcw` = chips/sample · 2^32 | Nominal FCW `0x06D0369D` (114 308 765) = 510 999.99994 chip/s. Resolution 4.47 mHz, 8.7e-9 relative, 2.6 m/s of range rate |
| FCW clamp | `code_fcw` clamped to `[CODE_FCW_MIN, 0xFFFFFFFF]` **at commit**, `CODE_FCW_MIN = 511·2^17 = 0x03FE0000` (299.4 kchip/s) | Makes one epoch ≤ 32 768 samples. The accumulator proof depends on it. The upper limit (< 1 chip/sample) keeps E/L within chips n±1 |
| E/L offset | `half_spacing` u32 in 2^-32 chip; E tap = chip at `phase + hs`, L tap = chip at `phase − hs`; default `0x40000000` (d = 0.5 chip) | Exact spacing in the code-phase domain, independent of fs. Any d < 2 chips needs only chips n−1, n, n+1 |
| Accumulators | 6 × signed 24-bit (EI, EQ, PI, PQ, LI, LQ) | See 2.2 |
| Dump length | `dump_epochs` 1..10 code periods (4-bit field, clamped at commit) | The 10 ms meander symbol caps coherent integration |
| Samples per dump | 19-bit counter (≤ 327 680) | Reported in the record |

### 2.1 Carrier LUT choice (numbers from `correlator_model.lut_analysis`)

| Phases × amplitude | Correlation loss | Worst replica harmonic | max(\|c\|+\|s\|) |
|---|---|---|---|
| 8 × {1,2} (the classic GP2021-style table) | 0.246 dB | −7th at −16.9 dB | 3 |
| 16 × {1,2,3} | 0.185 dB | +5th at −17.5 dB | 4 |
| 16 × {1,2,3,4} | 0.081 dB | −15th at −23.5 dB | 5 |
| **16 × {1,3,4,5} (chosen)** | **0.063 dB** | **−15th at −23.5 dB** | **7** |
| 32 × up to 10 | 0.018 dB | −31st at −29.8 dB | 14 |

The loss is `−10·log10(|E[r·e^−jθ]|² / E[|r|²])` for a noise-limited input: replica power
that does not correlate with the carrier correlates only with noise. The chosen table
costs 0.063 dB on top of the 2-bit ADC's roughly 0.55 dB. Each of its output bits is a
function of four phase bits, so each bit is exactly one ECP5 LUT4.

For an FDMA receiver the harmonic matters more than the loss. With 8 phases the −7th
replica harmonic of channel k = +1 lands exactly on channel −7 (−7 × 562.5 kHz), at
−17 dB, and every satellite carries the same code. With 16 phases the first image is
the −15th at −23.5 dB. For the band plan it falls off the channel grid (19.2 MHz is
not a multiple of 562.5 kHz) and needs a code-phase coincidence to matter at all.

Tables (index 0..15, pinned by `TestCarrierLut::test_table_contents_pinned`):

```
COS = [ 5, 4, 3, 1, -1, -3, -4, -5, -5, -4, -3, -1,  1,  3,  4,  5]
SIN = [ 1, 3, 4, 5,  5,  4,  3,  1, -1, -3, -4, -5, -5, -4, -3, -1]
```

The integer-to-ideal correlation gain is `LUT_GAIN = 5.0134`.

Mixer: `mi = I·c + Q·s` (= Re{x·e^−jθ}) and `mq = Q·c − I·s` (= Im{x·e^−jθ}). As a
256-entry ROM this is address `{idx[3:0], nibble[3:0]}` → `(mi, mq)`, each a signed
6-bit value in ±21. `correlator_model.mixer_rom()` emits it. The RTL can use the ROM
(about 12 × 16 LUT4) or shift-and-add logic; either must match the ROM.

### 2.2 Accumulator no-overflow proof

1. Per sample, `|mi|, |mq| ≤ 21`. This is exhaustive over the 16 × 16 (phase, nibble)
   combinations (`max_mix_magnitude()`), reached where `(|c|,|s|) = (4,3)` or `(3,4)`
   with `|I| = |Q| = 3`.
2. The clamp gives `code_fcw ≥ 511·2^17`, so one code epoch (511·2^32 NCO units) takes
   at most `ceil(511·2^32 / 511·2^17) = 32 768` samples whatever the starting fraction.
   A LOAD starts a partial, shorter epoch.
3. A dump holds at most 10 epochs.
4. So `|acc| ≤ 21 · 32 768 · 10 = 6 881 280 < 2^23 − 1 = 8 388 607`, which fits signed 24 bits.
   A 1 ms dump alone needs only 21 bits.

`TestNoOverflowProof::test_adversarial_input_reaches_bound_without_overflow` builds the
worst-case input: slowest legal code, carrier frozen in the (4,3) bin, and every sample
chosen to add +21. It checks `PI == 6 881 280` exactly and that the record words round-trip.
The model also asserts the range at every dump.

## 3. Per-sample datapath (normative)

For each sample `(I, Q)` with global index `g`, and each enabled channel with
`g ≥ start_sample`:

```
idx    = carr_phase[31:28]
c, s   = COS[idx], SIN[idx]
mi     = I*c + Q*s
mq     = Q*c - I*s
e_chip = (code_frac + hs >= 2^32) ? (code_chip == 510 ? 0   : code_chip + 1) : code_chip
l_chip = (code_frac <  hs)        ? (code_chip == 0   ? 510 : code_chip - 1) : code_chip
cE, cP, cL = CODE[e_chip], CODE[code_chip], CODE[l_chip]    // bit 0 -> +1, bit 1 -> -1
acc_EI += cE*mi ; acc_EQ += cE*mq
acc_PI += cP*mi ; acc_PQ += cP*mq
acc_LI += cL*mi ; acc_LQ += cL*mq
n_samples += 1
-- advance (uses the words in effect for this period) --
carr_phase = carr_phase + carr_fcw                   (mod 2^32)
{carry, code_frac} = code_frac + code_fcw            (33-bit add)
if carry: code_chip = code_chip + 1
          if code_chip == 511: code_chip = 0; epoch_cnt += 1
          if epoch_cnt == dump_epochs: DUMP (section 4)
```

`CODE[]` is the 511-bit ROM `glonass.code.CODE_BITS`, the same sequence as
`gateware/rtl/glonass_code.v` and `gateware/sim/glonass_code_vector.hex`. There are
three read ports: replicate the ROM, or use one ROM plus a per-channel 3-bit window.
Only `c[n−1..n+1]` is ever needed.

## 4. Dump, epoch and register semantics

* **DUMP** happens in the advance that wraps the prompt chip from 510 to 0 for the
  `dump_epochs`-th time. The dumped period contains exactly the samples accumulated
  since the previous dump. At the dump the engine:
  1. latches the record (section 6). `EPOCH_SAMPLE = g + 1` is the index of the first
     sample of the *next* period. `CODE_FRAC` and `CARR_PHASE` are the post-advance
     values, i.e. the NCO state at sample `g + 1`, whose prompt chip is 0. `CARR_FCW`,
     `CODE_FCW` and `N_EPOCHS` are the words that were **in effect** for the dumped
     period.
  2. clears the six accumulators and `n_samples`, and sets `epoch_cnt = 0`.
  3. **commits** the armed shadow words, if any: `carr_fcw`, `code_fcw` (clamped),
     `dump_epochs` (clamped to 1..10), `half_spacing` (≤ 0xFFFFFFFF). They are used
     from the advance *after* sample `g + 1` onward. Sample `g + 1`'s phases were
     produced by the old words. The record's `FLAG_COMMIT` says a commit happened.
* **Latency.** Firmware reads record `n` just after dump `n` and writes and arms new
  words during period `n + 1`. They commit at dump `n + 1` and are in effect for period
  `n + 2`. `glonass/track.py` runs its loops with exactly this latency
  (`TestBitExact::test_shadow_write_latency`).
* **LOAD** writes all of `carr_phase, carr_fcw, code_chip, code_frac, code_fcw,
  half_spacing, dump_epochs, start_sample`. It clears the accumulators, `epoch_cnt` and
  any armed shadow, and sets `seq = 0`. The channel *arms*. At the first sample with
  `g[31:0] == start_sample` it starts integrating, with the loaded phases applying to
  that sample. The first record carries `FLAG_FIRST` (partial period).
  `code_fcw` and `dump_epochs` are clamped at LOAD too.
* **DISABLE** stops the channel immediately. No record is produced.

## 5. Architecture: time multiplexing

**3 engines × 5 slots at 96 MHz = 15 channels.** `clk96` comes from the existing
`pll_96.v` (19.2 → 96 MHz, VCO 576 MHz, already FW-9 allowlisted), which is locked to
CLKOUT_19M2. That gives **exactly 5 clock cycles per sample**. Each engine is a *barrel*
(C-slow) pipeline: the state of its 5 channels circulates through a ring of 5 register
stages, one hop per clock. A channel's state is back where it started 5 cycles later,
by which time the next sample is in the sample register. The ring hops give pipelining
for free:

| Ring hop | Work for the channel in that position |
|---|---|
| 0 | `idx` → mixer ROM; code ROM ×3 (E/L selects from `code_frac` ± `hs` compares); start-sample compare |
| 1 | `carr_phase += carr_fcw`; `{carry, code_frac} += code_fcw`; chip/epoch increment |
| 2 | 6 × 24-bit accumulate (`±mi`, `±mq`); `n_samples++` |
| 3 | dump detect → push record into the engine's staging FIFO; clear; commit shadow |
| 4 | (idle / timing slack) |

All three engines see the same sample register, which is loaded once per revolution.
The critical paths are a 33-bit and a 24-bit carry chain (CCU2C), comfortable at
96 MHz on a −6 part.

Alternatives considered:
* 14 parallel engines. Wastes roughly 12 k LUTs.
* 2 × 7 at 134.4 MHz. Needs a new PLL, and the 134.4 × 12 = 1612.8 MHz harmonic
  clears the window by only 1.2 MHz; −6 timing is tight.
* 4 × 4 at 76.8 MHz. Needs a new PLL. No benefit over reusing `pll_96`.

**Replay / no-RF mode.** Without the RF board `pll_96` cannot lock. The engine has a
sample-valid input: a ring revolution only starts when a sample is available, and
otherwise the ring holds. The same RTL then runs in the LiteX `sys` domain (48 MHz,
FW-9 clear) at ≤ 9.6 MSPS, fed from SDRAM (a DMA reader streaming a stored FW-7
capture). The results are bit-identical to live operation, just slower than real time.
This is the on-board bit-exact test (section 9).

Resource estimate (per engine): ring state 5 × 392 FF ≈ 2 k FF; mixer ROM, code ROM,
adders and compares ≈ 0.8–1 k LUT4. Three engines come to about 3 k LUT and 6 k FF of
the 24 k available, alongside VexRiscv (about 2 k LUT) and LiteDRAM (about 3–4 k LUT).

## 6. Per-channel state memory

Engine domain, circulating in the ring (392 bits per channel):

| Field | Bits |
|---|---|
| `enabled`, `armed`, `first`, `committed` | 4 |
| `start_sample` | 32 |
| `carr_phase`, `carr_fcw` | 64 |
| `code_frac`, `code_chip`, `code_fcw` | 73 |
| `half_spacing` | 32 |
| `dump_epochs`, `epoch_cnt` | 8 |
| `n_samples` | 19 |
| `acc` × 6 | 144 |
| `seq` | 16 |

The armed shadow per channel (`carr_fcw`, `code_fcw`, `dump_epochs`, `half_spacing`,
mask; about 105 bits) lives in a small register file indexed by slot at hop 3. A LUTRAM
or BRAM read-modify-write implementation of the ring is equally acceptable, provided
the behaviour is bit-identical.

## 7. CSR / readout interface (soft CPU view)

This is a Wishbone slave region (32-bit words, byte offsets). The base is assigned by
`gateware/litex/soc.py`. Control registers live in `sys`. Records reach `sys` through
a true dual-port DP16KD per engine: port A is the engine clock and port B is `sys`,
so the clock-domain crossing needs no extra logic. Single-bit events cross by toggle
synchronisers.

### 7.1 Global

| Offset | Name | Access | Meaning |
|---|---|---|---|
| 0x000 | `CORR_ID` | RO | `0x434F5201` ("COR", v1) |
| 0x004 | `CORR_CAPS` | RO | `[7:0]` channels = 15, `[11:8]` engines = 3, `[15:12]` slots = 5, `[23:16]` acc bits = 24, `[27:24]` LUT phase bits = 4 |
| 0x008 | `CORR_CTRL` | RW | b0 enable, b1 source (0 = live ADC/clk96, 1 = replay stream), b2 reset (all channels disabled, sample counter cleared) |
| 0x00C | `SAMPLE_COUNT_LO` | RO | global sample index `g[31:0]` (reading latches HI) |
| 0x010 | `SAMPLE_COUNT_HI` | RO | `g[63:32]` latched |
| 0x014 | `DUMP_PENDING` | RW1C | bit c set when channel c's newest record is complete in the mailbox |
| 0x018 | `DUMP_OVERRUN` | RW1C | bit c set if a record completed while bit c of `DUMP_PENDING` was still set |
| 0x01C | `IRQ_MASK` | RW | IRQ = OR(`DUMP_PENDING` & `IRQ_MASK`), a level interrupt (LiteX EventSourceLevel) |

### 7.2 Per channel `c` at 0x400 + 0x40·c

| Offset | Name | Access | Meaning |
|---|---|---|---|
| +0x00 | `CH_CTRL` | W: b0 LOAD, b1 DISABLE, b2 COMMIT_REQ; R: b8 enabled, b9 armed, b10 commit armed | strobes |
| +0x04..+0x20 | `LD_CARR_PHASE`, `LD_CARR_FCW`, `LD_CODE_CHIP`, `LD_CODE_FRAC`, `LD_CODE_FCW`, `LD_HALF_SPACING`, `LD_DUMP_EPOCHS`, `LD_START_SAMPLE` | RW | staged for LOAD |
| +0x24..+0x30 | `SH_CARR_FCW`, `SH_CODE_FCW`, `SH_DUMP_EPOCHS`, `SH_HALF_SPACING` | RW | writing one sets its bit in `SH_MASK` |
| +0x34 | `SH_MASK` | RO | which shadow words COMMIT_REQ will arm |
| +0x38 | `LAST_SEQ` | RO | seq of the newest complete record |

COMMIT_REQ snapshots the (SH word, mask) pairs into the armed shadow and clears
`SH_MASK`. The engine commits them at the next dump. The model's `Channel.write_*()`
equals an SH write followed by COMMIT_REQ. The model accepts no partial commits.

### 7.3 Record mailbox at 0x1000 + (2·c + bank)·0x40, bank = seq & 1

Sixteen words, as produced by `EpochRecord.to_words()`:

| Word | Content |
|---|---|
| 0 | `seq[15:0] << 16 \| n_epochs[3:0] << 8 \| flags` (b0 FIRST, b1 COMMIT) |
| 1–6 | EI, EQ, PI, PQ, LI, LQ, sign-extended from 24 bits |
| 7 | `EPOCH_SAMPLE` (g + 1, low 32 bits) |
| 8 | `CODE_FRAC` at EPOCH_SAMPLE (prompt chip is 0) |
| 9 | `CARR_PHASE` at EPOCH_SAMPLE |
| 10 | `N_SAMPLES` |
| 11 | `CARR_FCW` in effect for this period |
| 12 | `CODE_FCW` in effect for this period |
| 13–14 | reserved, 0 |
| 15 | `seq[15:0]`, the commit marker, written last |

Copy: a dump pushes the record into the engine's 8-deep staging FIFO (LUTRAM; worst
case is all 5 slots dumping in one revolution). A drain state machine writes it to
the mailbox BRAM one word per engine clock, word 15 last. It then toggles the
channel's completion event, which sets `LAST_SEQ` and `DUMP_PENDING[c]` in `sys`
within about 1 µs of the dump.

Firmware read protocol (seqlock): `s = LAST_SEQ`; read bank `s & 1` words 0..15;
accept if `w[0] >> 16 == s` and `w[15] == s`, otherwise retry. The ping-pong bank
means a record stays intact for a full period after the next one lands.

## 8. Firmware tracking loop (mirror of `glonass/track.py`)

* After acquisition: LOAD with `carr_fcw = carrier_fcw(f_k − 1602 MHz + f_D)`,
  `code_fcw = code_fcw(511 kHz·(1 + f_D/f_k))`, and the code phase advanced to
  `start_sample` (`ChannelInit.from_acquisition`).
* Per record (1 ms):
  * Costas `atan(Q/I)` and two-quadrant FLL `atan(cross/dot)/T` feed a 2nd-order PLL
    with 1st-order FLL assist (Kaplan & Hegarty 2nd ed. Fig. 5.20a, Table 5.6),
    25 Hz / 10 Hz in pull-in and 15 Hz PLL-only in track.
  * Normalised E−L envelope DLL, 5 Hz → 1 Hz, carrier-aided.
  * M2M4 C/N0 (Pauluzzi & Beaulieu 2000).
  * Phase-lock detector `Σ(I²−Q²)/Σ(I²+Q²)`.
  * **False-lock check**: `Σ|P_k − P_k+1|² > Σ|P_k + P_k+1|²` means the loop sits at
    ±500 Hz. Probe `f ± 500 Hz` for 20 ms each and keep the stronger. The acquisition
    grid is 500 Hz, so a satellite midway between bins hits this.
* Write `SH_CARR_FCW`, `SH_CODE_FCW` and COMMIT_REQ. They are in effect two periods later.
* Symbols: symbol sync by a histogram of prompt sign changes by dump index mod 10, then
  10-dump coherent sums. The 30-symbol time mark is found by correlation, which also
  resolves the Costas polarity and marks the string boundary at `EPOCH_SAMPLE` of the
  mark's last dump. Manchester pairs give the 85 bits per string.
* Measured on 2-bit quantised simulator captures at 45 dB-Hz (fast and slow tests):
  code error ≈ 0.003 chip RMS, Doppler bias < 0.05 Hz with ≈ 0.9 Hz per-dump jitter,
  C/N0 within 0.6 dB of truth, all bits correct, time marks within 1 sample.

## 9. Bit-exact test plan (model vs RTL on the same sample file)

1. **Unit ROMs.** The mixer ROM equals `correlator_model.mixer_rom()`, the code ROM
   equals `glonass_code_vector.hex`, and the COS/SIN tables equal section 2.1. These
   are checked by a small iverilog testbench that dumps its ROMs.
2. **Engine vectors.** `python gateware/tools/gen_correlator_vectors.py [--out DIR]`
   writes `samples.hex` (one FW-7 nibble per line), `script.txt` (LOAD lines and
   WRITE-after-record-n lines) and `expected.txt` (`records_to_text`: one line per
   record, `ch w0..w15` in hex). The default 30 ms scenario covers both band edges, all
   16 LUT bins, E/L across the 510→0 wrap, d = 0.1/0.5/1.5 chip, 1/2/3/10-epoch dumps,
   the code-FCW and dump-epoch clamps, a late `start_sample` and mid-run commits. The
   testbench (`gateware/sim/corr/tb_corr.v`, run by `gateware/sim/corr/run_corr.sh` [written
   since; it passes bit-exact]) streams the samples with
   5 clocks per sample, applies the script, writes every mailbox record in the same
   format, and passes iff `diff expected.txt got.txt` is empty. Add it to
   `gateware/sim/run_all.sh`.
3. **Stress vectors.** The adversarial maximum-accumulation input from
   `test_adversarial_input_reaches_bound_without_overflow`, random nibbles with
   random FCWs, and a replay-mode run with random sample-valid gaps (bit-identical
   output required).
4. **On board, replay.** Load a stored capture into SDRAM, run the engine in replay
   mode from `sys`, and have the firmware print records over the UART. The host
   compares them with `correlator_model.run_channels` on the same file.
5. **On board, live.** With the RF board, the firmware tracks. The host logs records
   and replays the simultaneously captured samples through the model for the same
   channel configuration; the records must match word for word.

## 10. FW-9 clocking

The correlator clock is `clk96` from `pll_96` (96 × 16 = 1536, × 17 = 1632; VCO 576
clear), or `sys` = 48 MHz in replay (× 33 = 1584, × 34 = 1632). The engine creates no
new clock. Its NCOs are arithmetic, not clocks.

## 11. Known limits / open items

* With 1 ms dumps the phase-lock detector cannot declare lock below about 33 dB-Hz
  (at 32 dB-Hz it failed in simulation). Weak-signal tracking needs symbol-synchronous
  10 ms coherent sums in firmware, or `dump_epochs = 10` aligned to the symbol edges
  after sync. The engine already supports both.
* Code aiding uses the carrier NCO frequency, which includes the TCXO offset. At
  ±2 ppm that is about 1 chip/s of aiding error, and the DLL absorbs it.
* The 2-bit ADC plus the LUT cost about 0.6 dB, which the C/N0 estimates show.
