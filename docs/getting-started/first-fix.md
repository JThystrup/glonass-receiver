# Your first fix

Take a carrier board, an RF module and an antenna from a box of parts to a position on a map.

**Status: Verified on hardware** on the first board, except where a line says *Expect* or **Not yet tested**. Each
*You should see* is what that board showed. Its antenna sat indoors by a window, with none to four satellites in view
at a time, and every fix it got there needed a held height (step 10). A fix under an open sky is **Not yet tested**.
This page is the short path: the [bring-up record](../CARRIER_BRINGUP.md) has every check and a failure table.

## You'll need

* The [parts](what-you-need.md): carrier Rev D, RF module, an active antenna, two USB-C cables
* A SEGGER J-Link with SEGGER's J-Link software installed, a multimeter and a USB power meter
* A PC that stays plugged into J1: the board switches on only once a host has enumerated its FT2232H, and it
  switches off when the host suspends that USB port, so turn off USB selective suspend for it
* The [software](what-you-need.md#software), and the repository set up as in
  [Try it without hardware](without-hardware.md)

In the commands, replace `<build-root>` with your build directory (`~/glonass-build` unless you set
`GLONASS_BUILD_ROOT`) and `COMx` with your serial port. On Linux use `.venv/bin/python`.

## 1. Build the images

Set up the shell, then build two images for the FPGA and the receiver's firmware. The self-test image has no CPU,
needs no RF module, and blinks the LED from the FPGA's internal oscillator. The receiver's FPGA design and the
firmware built against it are what these docs call the primary image:

```bash
. gateware/litex/env.sh
python gateware/litex/carrier_selftest.py --build
python gateware/litex/soc.py --board carrier --target live --main-ram sdram --host-link mcu_spi --xip-sram-size 0xC000 --seed 1 --build --output-dir <build-root>/carrier_live48_sdram_mcu
make -C firmware/gnss HARNESS=0 ENGINE=mcu BUILD_DIR=<build-root>/carrier_live48_sdram_mcu OUT=<build-root>/carrier_gnss_live48_sdram_mcu
```

Then build the STM32's firmware. The first command checks for its compiler and libraries:

```bash
.venv/Scripts/python scripts/fetch_stm32_deps.py
make -C firmware/stm32 MCU=G473
```

`MCU=G473` is for the STM32G473, the part the manufacturing BOM orders and the one on the first board. If your U11 is
an STM32G474, leave it off, here and in step 6. After `env.sh`, plain `python` is the LiteX environment, which has no
numpy: that's why the project's own tools are run with `.venv/Scripts/python`.

*You should see* `soc.py: FW-9 PASS` at the end of the receiver's FPGA build ([the whole report](../fpga/build.md)).
`soc.py` writes no bitstream when a build fails timing or the [clock rule](../fpga/clocks.md): if it misses timing, try
another `--seed`. The loader refuses a firmware that wasn't built against that exact FPGA build.

> **Note:** A build from this tree is newer than the image the first board runs. Its FPGA design has a watchdog that
> writes the radio chip's registers again when the chip's clock is missing, and its firmware restarts the radio chip,
> and the receiver with it, after 10 minutes without satellite data. Both are **Simulation only**
> ([front-end blocks](../fpga/blocks.md)). Adding `--no-clkout-wdog` to the `soc.py` line builds without them.

## 2. Power the bare board

Leave **the RF module off** until step 5. With the board unpowered, measure TP1, TP2, TP3 and TP4 to ground
([where they are](../hardware/carrier.md#connectors-and-test-points)). *Expect* no short: tens of ohms or more.

Then plug **J1** into the PC through the USB power meter. J1 is the power input, and nothing switches on until the PC
has enumerated the FT2232H behind it.

> **Warning:** Watch the current. *Expect* roughly 0.15 to 0.25 A at 5 V: an estimate, because the first board's
> current wasn't recorded. Unplug above about 0.35 A: nothing on the board limits at 500 mA.

*Expect* 3.3 V on TP2, then 2.5 V on TP3 and 1.1 V on TP4 a moment later. DS2 stays dark, because the flash is empty.

## 3. Connect the J-Link

Wire the J-Link to header **J2** with six wires: the pinout is on the
[carrier page](../hardware/carrier.md#connectors-and-test-points). The J-Link only senses the board's 3.3 V, so J1
stays plugged in. Then look for the FPGA and its flash:

```bash
.venv/Scripts/python scripts/carrier_load.py --backend segger detect --flash
```

*You should see* the FPGA's IDCODE `0x41111043`, a target voltage near 3.3 V (3.34 V on the first board) and the
flash's JEDEC ID `EF 40 15`.

> **Note:** `--backend segger` drives the J-Link through SEGGER's own software: the path that has programmed a board.
> Without it `carrier_load.py` uses openFPGALoader, which is **Not yet tested**: [Programming](../hardware/carrier.md#programming).

## 4. Run the self-test

```bash
.venv/Scripts/python scripts/carrier_load.py --backend segger sram --bit <build-root>/carrier_selftest/gateware/carrier_selftest.bit
```

*You should see* the load finish in about 3 s, DS2 (DONE) come on, and DS1 give one short flash about every 1.7 s.
Hold SW1 and DS1 blinks fast. Now write the same image to the flash, and answer `y` when it asks:

```bash
.venv/Scripts/python scripts/carrier_load.py --backend segger flash --bit <build-root>/carrier_selftest/gateware/carrier_selftest.bit
```

*You should see* it write and verify the image (8.0 s and 2.6 s on the first board) and the FPGA start again from the
flash. Unplug J1 and plug it back in: the FPGA loads by itself, with DS2 on and DS1 flashing. SW2 reloads it too.

## 5. Fit the RF module

Unplug J1. Fit the module into socket J3 on its four M2 standoffs: only one way round lines its four holes up with
them. Test points TP11 and TP12 end up underneath it.

> **Warning:** Press the module fully home and screw it down. Its pins stick out only 1.9 mm, so a module that sits
> high or tilts loses every contact at once. On the first board the first fittings gave no clock, until the module was
> re-seated and screwed down. More on the [RF module](../hardware/rf-module.md) page.

Plug J1 in again. *You should see* DS1 give a **double** flash each period: the module's 19.2 MHz clock has reached
the FPGA. On the first board TP7 read 18.74 kHz, which is that clock divided by 1,024, and the double flash came back
after each of three power cycles. This clock is the only one on the board: without it no receiver image runs.

## 6. Flash the STM32

Move the J-Link to **J5**, the 10-pin 1.27 mm header, which takes the J-Link's Cortex-M adapter. Leave J1 plugged in:

```bash
make -C firmware/stm32 MCU=G473 flash
```

If J-Link Commander isn't where the Makefile looks for it, version V986a under `C:/Program Files/SEGGER`, add
`JLINK=<path to JLink.exe>`. *You should see* it program and verify the STM32 (0.5 s on the first board). Now plug in
**J4**. *You should see* a new serial port on the PC, with USB ID `1209:0001`. It says nothing until the receiver is
installed.

> **Warning:** Always plug J1 before J4. With J4 plugged first, the first board came up with DS2 lit, DS1 dark and no
> USB port. If that happens, unplug both and start again with J1.

## 7. Install the receiver

Move the J-Link back to **J2** and write the primary image: the bitstream, the boot program and the firmware. Answer
`y` again:

```bash
.venv/Scripts/python scripts/carrier_load.py --backend segger flash --soc <build-root>/carrier_live48_sdram_mcu --fw <build-root>/carrier_gnss_live48_sdram_mcu/gnss.bin
```

*You should see* three regions written and verified, 21 s in all on the first board, and the FPGA start from the
flash. *Expect* the USB serial port to go away while the FPGA reloads, and to come back.

## 8. Read the receiver

Find the port's name, then open it in a terminal at 115,200 baud. pyserial brings both tools, and Ctrl-] leaves the
terminal:

```bash
.venv/Scripts/python -m serial.tools.list_ports -v 1209:0001
.venv/Scripts/python -m serial.tools.miniterm COMx 115200
```

*You should see* NMEA sentences once a second: `$GNGGA`, `$GNRMC`, `$GNGSA`, `$GLGSV` and `$GNVTG` from the STM32,
with the FPGA's own `$PGLNS` lines between them ([NMEA output](../firmware/nmea.md)). On the first board they started
within seconds of the install.

The STM32 passes nothing on until a program has opened the port, so the boot messages have gone by. To see them, keep
the terminal open and press SW1. *You should see* `SDRAM: 32.0MiB 16-bit @ 48MT/s (CL-2 CWL-2)`, `Memtest OK` and
`Liftoff!`, then the NMEA again.

## 9. Watch it on a map

Connect the antenna to the module's SMA connector, and give it as much sky as you can. Close the terminal, because only
one program can hold the port, and start the viewer:

```bash
.venv/Scripts/python scripts/nmea_map.py --port COMx --open --no-log
```

The page opens at `http://127.0.0.1:8765`, with a bar for each satellite's signal strength. The viewer reading the
carrier's port directly is **Not yet tested**: on the first board it showed the same stream relayed by a
[Raspberry Pi](../guides/raspberry-pi-logger.md). Now wait, and watch DS1
([all its codes](../hardware/carrier.md#status-led)):

| DS1 | What it means | On the first board, by a window |
|---|---|---|
| Even 1 Hz blink | Searching | The first satellite was tracked about 8 s after start, at 40 to 43 dB-Hz |
| 100 ms flash once a second | Tracking at least one satellite, no position yet | Three satellites and their orbit data within half an hour, never more than three at once, so no fix |
| On, with a short dark blink for each fix | A position fix | Only with the height held: step 10 |

## 10. Set the height

A first fix needs four satellites at once with their orbit data, or three if the receiver knows its height. Write your
height above the WGS-84 ellipsoid, in centimetres, to register `0x59 ALT_HOLD_CM`. This example sets 620 m. Close the
viewer first:

```bash
.venv/Scripts/python -c "import serial; from glonass import host_proto as HP; s = serial.Serial('COMx', 115200, timeout=0.05); s.write(HP.encode_reg_write(0x59, 62000)); s.close()"
```

With the height held, three satellites are enough for the first fix. After that the navigation filter keeps the
position going with two, or even one, as long as the antenna stays where it is. On the first board, a 64-hour run by
the window had a fix in 86 % of its seconds, a median 18 m from the antenna's reference position:
[Status](../STATUS.md) has the figures. The receiver reports weak fixes too, so look at the HDOP in each GGA sentence.

A map or a phone usually gives height above sea level. The ellipsoidal height differs from it by the *geoid
separation*, which GGA reports: about +45 m in Wettzell, for example. A few metres wrong doesn't matter much, but tens
of metres will pull the position. The STM32 keeps the height in its flash, so it outlives a power cycle once it has stood for 30 s
(**Simulation only**: the first board has stored it, and hasn't been power-cycled since). A Raspberry Pi running the logger
[writes it back for you](../guides/raspberry-pi-logger.md) either way.

## What's happening

The receiver searches all 14 GLONASS frequencies, then gives each satellite it finds to one of 8 tracking channels.
Each satellite's orbit data takes tens of seconds to arrive at 50 bit/s. The FPGA's CPU tracks and measures the
satellites, and the STM32 solves for position and time once a second and writes the position sentences. Meanwhile the
receiver keeps searching in the background for new satellites: [the life of a fix](../firmware/receiver-flow.md).

## A console on the test points (optional)

**Not yet tested.** The console image, `carrier_live48_sdram`, puts the receiver's serial port on test points TP6 and
TP7 for a 3.3 V USB-serial adapter, with no STM32 in the path. No adapter has been connected to a board yet. The
wiring, build and checks are [bring-up steps 7 and 8](../CARRIER_BRINGUP.md#7-the-rom-bios-self-test-soc-uart-max2769b-configuration).

## If it doesn't work

| Symptom | What to do |
|---|---|
| DS2 lit, no USB serial port, and DS1 dark or giving short irregular flashes | The board came up without its clock. The flashes are the CLKOUT watchdog of step 1's note trying to restart it: give it 10 s. Then unplug J1 and J4 for a few seconds, and plug J1, then J4. Repeat if the port doesn't appear, and check that the RF module is fully home. |
| `carrier_load.py` finds the J-Link, then says "can't find compatible device" | Add `--backend segger`, before the command word |
| The serial port is there but silent | Step 7 isn't done, or the program didn't raise DTR when it opened the port |

More in [Troubleshooting](../troubleshooting.md) and the [bring-up failure table](../CARRIER_BRINGUP.md#failure-table).

## Next

* [See the receiver on a map](../guides/map-viewer.md)
* [Log it from a Raspberry Pi](../guides/raspberry-pi-logger.md)
* [Add an e-ink status display](../guides/status-display.md)
* [Keep accurate time with a held position](../guides/held-position.md)
