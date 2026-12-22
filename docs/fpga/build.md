# Build an FPGA image

Install the toolchain, build the carrier's primary image, read the timing and resource report, and hand the
bitstream to the programming tools.

You need an image only if you change the gateware or want a build that is not already in your build
directory. The firmware is built separately ([firmware build](../firmware/build.md)). The images and their order are on
the [FPGA page](README.md).

> **Note:** Builds made this way run on the first carrier board (**Verified on hardware**, [carrier bring-up](../CARRIER_BRINGUP.md) steps
> 4 to 10): the primary image `carrier_live48_sdram_mcu` from the flash, and `carrier_selftest` and `carrier_bram` loaded over JTAG. The
> builds that ran there have no CLKOUT watchdog; the command below builds the primary image with it, and that is **Not yet tested** on
> the board. Also **Not yet tested** there: the console image `carrier_live48_sdram`, the XIP fallback `carrier_live48`, the SDRAM
> phase-sweep images and a `--xip-flash-36mhz` image. They are timing-checked, and the two receiver images boot in a simulation model of the SoC.

## You'll need

| Tool | Used for | Tested version | Where the scripts look (override with) |
|---|---|---|---|
| OSS CAD Suite | Yosys, nextpnr-ecp5, ecppack, Icarus Verilog, Verilator, openFPGALoader | Yosys 0.68, nextpnr-ecp5 0.11.1, ecppack 1.4, Icarus 14.0, Verilator 5.051 | `~/oss-cad-suite/oss-cad-suite` (`OSS_CAD_SUITE`) |
| LiteX environment | a Python 3.13 venv with LiteX 2026.08 | frozen commits in `litex_repos_frozen.py` | `~/litex-env` (`LITEX_ENV`), sources `~/litex` (`LITEX_SRC_ROOT`) |
| RISC-V GCC | compiles the BIOS | riscv-none-elf-gcc 15.2.0 (xPack) | `RISCV_GCC_DIR` |
| GNU make and busybox | LiteX's software build | make 4.4.1 (xPack build tools) | `XPACK_BUILD_TOOLS_DIR` |

`.venv/Scripts/python -m glonass.devpaths` prints every location and whether it exists. All builds write to the
*build root*, `<build-root>` below: `~/glonass-build` unless `GLONASS_BUILD_ROOT` says otherwise.

> **Warning:** The build root must not contain a space. LiteX cannot build there, and `soc.py` refuses an
> `--output-dir` with one. The repository path may contain spaces, which is why nothing is built inside it.

The build has been run on Windows 11 with Git Bash and PowerShell. The scripts are POSIX shell and Python, and
should work on Linux, but that is **Not yet tested**.

**Install.** Put the OSS CAD Suite where the table says (it is a prebuilt download). For the LiteX side install
Python 3.13 and run `bash gateware/litex/setup_toolchain.sh` (set `PY_BASE` if your Python is not
`/c/Python313/python.exe`). It downloads the xPack compiler and make, creates the venv, clones LiteX at tag 2026.08 and
applies `patches/litex-2026.08-windows.patch`. It needs network access, and the tests only syntax-check it. For the exact
commits of the tested install, copy `litex_repos_frozen.py` over LiteX's `litex_repos.py` first (the script's comments say how).

## Build the primary image

1. Put the tools on `PATH` (Git Bash; PowerShell: `. .\gateware\litex\env.ps1`):

   ```bash
   . gateware/litex/env.sh
   ```

   The order matters: the LiteX venv first, then the OSS CAD Suite (`bin` and `lib`), then GCC and make. With GCC
   first, Yosys fails to start and LiteX's own script still exits 0. After this, `python` is the LiteX venv's.
   Elsewhere on this page `.venv/Scripts/python` is the repository venv (`.venv/bin/python` on Linux).

2. Build `carrier_live48_sdram_mcu`: the live receiver, firmware in SDRAM, PC link through the STM32:

   ```bash
   python gateware/litex/soc.py --board carrier --target live --main-ram sdram --host-link mcu_spi --xip-sram-size 0xC000 --seed 1 --build --output-dir <build-root>/carrier_live48_sdram_mcu
   ```

   Replace `<build-root>` with your build root, for example `$HOME/glonass-build`.
   The build includes the CLKOUT watchdog and the flash master for updates over USB, which the first board has not run yet;
   add `--no-clkout-wdog --no-flash-master` for the arrangement it has run.

You should see this at the end (about 6 minutes on the machine used for this page; the `| Info:` lines are nextpnr's own and are
trimmed here, and the output directory is written as `<build-root>\carrier_live48_sdram_mcu`):

```text
soc.py: BIOS <build-root>\carrier_live48_sdram_mcu\software\bios\bios.bin (35748 B)
  | Info: Max frequency for clock                  '$glbnet$carriercrg3': 86.53 MHz (FAIL at 96.01 MHz)
  | Info: Max frequency for clock                  '$glbnet$carriercrg3': 109.49 MHz (PASS at 96.01 MHz)
soc.py: bitstream <build-root>\carrier_live48_sdram_mcu\gateware\glonass_soc.bit (702905 B, md5 87dc8ea25c6f75481791d9fff60d5fe6)
  TRELLIS_IO         60/197    30%
  DP16KD             52/56     92%
  MULT18X18D          4/28     14%
  EHXPLLL             1/2      50%
  TRELLIS_FF      11905/24288  49%
  TRELLIS_COMB    21247/24288  87%
  TRELLIS_RAMW      648/3036   21%
  Fmax max2769b_wdog_clk: 98.94 MHz (PASS at 2.42)
  Fmax $glbnet$j1_clkout_19m2$TRELLIS_IO_IN: 88.39 MHz (PASS at 19.20)
  Fmax $glbnet$carriercrg3: 109.49 MHz (PASS at 96.01)
  Fmax $glbnet$carriercrg2: 72.71 MHz (PASS at 48.00)
  FW-9: EHXPLLL glonass_sys_pll: CLKI 19.2 MHz (nextpnr), VCO 576.0 MHz, CLKOP 48.0 MHz
  FW-9: derived constraint: net carriercrg2 = 48 MHz
  FW-9: derived constraint: net carriercrg3 = 96 MHz
  FW-9: derived constraint: net carriercrg_clkos2 = 48 MHz
  FW-9: derived constraint: net carriercrg4 = 96 MHz
  FW-9: derived constraint: net max2769b_wdog_clk = 2.4 MHz
  FW-9: SPI flash clock 24 MHz (boot, and while the firmware's update service writes it (flash master), also during RF sampling: the BIOS executes from the flash and copies the firmware into the SDRAM); in-window harmonics x67 = 1608.000 MHz (+2.114 MHz clear of the channels)
  FW-9: MCU link SCK 12 MHz (64-byte frames, at least every 1 ms, also during RF sampling); in-window harmonics x133 = 1596.000 MHz (+1.552 MHz clear of the channels), x134 = 1608.000 MHz (+2.114 MHz clear of the channels)
soc.py: FW-9 PASS
```

**What's happening.** `soc.py` writes the LiteX project, compiles the BIOS, runs Yosys, nextpnr and ecppack itself,
and keeps the log in `gateware/build.log`. Before `ecppack` it checks the clock rule ([clocks](clocks.md)) and the
timing; if either fails it writes **no bitstream** and deletes any older one in that directory. It then runs `ecppack`;
if that crashes (a known Windows problem) it runs it again and accepts the bitstream only if both runs give the same bytes. Last it prints the summary.

## Options

| Option | Default | Meaning |
|---|---|---|
| `--board` | `carrier` | the board profile. The carrier is the only one |
| `--target {harness,live}` | none | receiver build. `live`: the RF module's samples. `harness`: the virtual front end. None: no correlator |
| `--main-ram {xip,sdram,bram}` | `xip` | `sdram`: the BIOS copies the firmware into the SDRAM (primary). `xip`: code runs from the SPI flash. `bram`: a ROM-BIOS self-test SoC |
| `--host-link {uart,mcu_spi}` | `uart` | `mcu_spi`: the STM32 SPI link and PPS on TP6. `uart`: the test-point UART |
| `--xip-sram-size` | 44 KiB | block RAM for data and stack. `0xC000` (48 KiB) lets the firmware search with two snapshots |
| `--seed` | 1 | nextpnr placement seed. Different seeds close timing differently |
| `--output-dir` | `<build-root>/carrier_<name>` | no spaces |
| `--sdram-phase` | 90 | SDRAM clock phase in degrees. 90 passed the memory test on the first board; 45 and 135 are the sweep images for a board that fails it |
| `--xip-flash-36mhz` | off | XIP images: read the flash at 36 MHz. Opt-in, and it needs `--seed 3`: seeds 1 and 2 miss the 96 MHz clock. **Not yet tested** on a board |
| `--no-clkout-wdog` | off | leave out the CLKOUT watchdog: the MAX2769B configuration then runs on `sys`, as in the builds the first board has run ([blocks](blocks.md)). The SoC generates with it; no bitstream has been built with it for this page |
| `--no-flash-master` | off | `--main-ram sdram` only: leave out the flash master the firmware's update service writes the flash with ([Update the receiver over USB](../guides/updating-the-receiver.md)). The builds the first board has run have none |
| `--pps-pin none` | TP6 in `mcu_spi` builds | leave the PPS output out |
| `--no-compile-gateware` | off | generate the headers and the BIOS only (well under a minute) |
| `--timing-allow-fail` | off | write the bitstream even if timing fails. Do not load such an image |

`python gateware/litex/soc.py --help` lists the rest. The no-CPU self-test image is built by its own script
(`python gateware/litex/carrier_selftest.py --build`); the images and their commands are on the [FPGA page](README.md).

## What you get

Everything is in `<output-dir>`:

| File | What |
|---|---|
| `gateware/glonass_soc.bit` | the bitstream |
| `gateware/glonass_soc.svf` | the same bitstream as an SVF file, for a JTAG tool that loads the FPGA's SRAM by playing SVF |
| `gateware/build.log` | the Yosys, nextpnr and ecppack log |
| `software/bios/bios.bin` | the BIOS, written to the flash at its own offset |
| `software/include/generated/` | `csr.h`, `soc.h`, `mem.h`, `glonass_memmap.h`, `glonass_regs.h`, and the linker fragment `glonass_sdram.ld` (`glonass_xip.ld` in XIP images): what the firmware compiles against |
| `csr.csv`, `csr.json` | every register and memory region, with addresses ([memory map](memory-map.md)) |

> **Warning:** `gateware/build_glonass_soc.bat` is replaced after the build by a script that refuses to run. LiteX's
> own script would rebuild with another seed and no timing check. Rebuild with `soc.py`.

**Rebuild the firmware after every SoC rebuild.** The SoC's identifier string is compiled into the firmware, and
`scripts/carrier_load.py` checks that the two match ([firmware build](../firmware/build.md)).

## Read the timing and resource report

```bash
python gateware/litex/build_report.py --md <build-root>/carrier_live48_sdram_mcu
```

```text
| build | seed | TRELLIS_COMB | TRELLIS_FF | TRELLIS_RAMW | DP16KD | MULT18X18D | EHXPLLL | Fmax clk_adc | Fmax max2769b_wdog_clk | Fmax $glbnet$carriercrg3 | Fmax $glbnet$carriercrg2 | FW-9 | .bit |
| carrier_live48_sdram_mcu | 1 | 21247/24288 (87%) | 11905/24288 (49%) | 648/3036 (21%) | 52/56 (92%) | 4/28 (14%) | 1/2 (50%) | 88.39 PASS @19.20 | 98.94 PASS @2.42 | 109.49 PASS @96.01 | 72.71 PASS @48.00 | PASS | yes |
```

(The separator row is left out; the build is the one above.) How to read it:

* **Fmax, `PASS @48.00`.** The number is the speed nextpnr says the slowest path allows. The `@` number is the clock
  the design needs. It must be at least that. Tell the clocks apart by the `@` number, because the net names depend on the build:
  `@48.00` is `sys` (`carriercrg2` here), `@96.01` the correlator's `clk96` (`carriercrg3`), `@19.20` CLKOUT (`clk_adc`) and `@2.42` the
  gated on-chip oscillator of the CLKOUT watchdog.
* **The last report counts.** nextpnr prints a quick estimate after placement and the real figure after routing. In
  this build the placement estimate said `FAIL` for the 96 MHz clock (86.53 MHz, shown above) and the routed result passed.
  `soc.py` judges only the last one.
* **A thin pass is still a pass, but it is fragile.** A few MHz of margin on the 96 MHz clock can disappear with a
  small RTL change, and not every seed closes. `carrier_live48_sdram` with seed 2 reaches only 92.5 MHz, so `soc.py` writes no
  bitstream for it. Try other seeds: the sweep script builds them in parallel into `<build-root>/sweep/` and prints one table.

  ```bash
  SOC_EXTRA="--board carrier --main-ram sdram --host-link mcu_spi --xip-sram-size 0xC000" bash gateware/litex/seed_sweep.sh live "1 2 3"
  ```

* **Resources.** `TRELLIS_COMB` and `TRELLIS_FF` are logic and flip-flops (logic is 87 % full); `DP16KD` are the 56 block RAMs
  (the tightest resource: 48 KiB of sram takes 24 of the 52 used, at 2 KiB each);
  `MULT18X18D` are multipliers; `EHXPLLL` are PLLs (the carrier's one PLL; the second is unused).
* Place-and-route results vary: two builds of one configuration, even with the same seed, can differ in Fmax. Do not expect a rebuild to be
  bit-identical. Load the bitstream you tested.

## Get the image onto the board

This page stops at the `.bit` file. Programming is on the [carrier page](../hardware/carrier.md): a SEGGER J-Link on J2 and
`scripts/carrier_load.py` (`detect`, `sram`, `flash`; `--help` shows the options). The firmware that goes with the image is in
[firmware build](../firmware/build.md). The script refuses a bitstream that is not a carrier build, a layout that does not fit the
carrier's 2 MiB flash, and a firmware built against another SoC build.

**Verified on hardware** on the first board, with `--backend segger`: an SRAM load of the self-test took 2.9 s, and writing and
verifying the primary image's bitstream, BIOS and firmware took 21 s ([carrier bring-up](../CARRIER_BRINGUP.md) steps 4 and 9).

## If it doesn't work

| Symptom | Cause | Fix |
|---|---|---|
| `soc.py: timing FAILED ... no bitstream produced` | a clock misses its target after routing | try another `--seed`, or shorten the path that failed |
| `soc.py: FW-9 clock rule violated` | a clock or PLL has a harmonic inside the receiver's band | [clocks](clocks.md); revert the clock change |
| Yosys exits silently, no `.bit` | GCC's `libstdc++` found before the OSS CAD Suite's | source `gateware/litex/env.sh`, which sets the order |
| `LiteX cannot build under a path with spaces` | the output directory has a space | use a path such as `~/glonass-build/...` |
| `carrier_load.py` refuses the image | firmware built against another SoC build | rebuild the firmware against this build directory |

## Source of truth

`gateware/litex/soc.py` (options, gates, printed summary), `gateware/litex/build_report.py`,
`gateware/litex/env.sh`, `glonass/devpaths.py`, and the build run for this page.

## Next

* [clocks](clocks.md): what the FW-9 lines mean.
* [memory map](memory-map.md): the registers in `csr.csv`.
* [simulation](simulation.md): test a change before you spend 6 minutes on a build.
