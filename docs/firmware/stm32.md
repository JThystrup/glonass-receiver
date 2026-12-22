# STM32 firmware: the position engine and the link to the PC

The carrier board's STM32 does three jobs in the primary image: it solves the position from the measurements the FPGA sends, it gives the PC one USB serial port for everything the receiver says, and it can drive an e-ink status display.

> **Note:** **Verified on hardware** on the first board: flashing over SWD, the USB serial port, the link to the FPGA (no CRC errors, no gaps), the position engine, the solver bench and the e-ink display all run there ([carrier bring-up](../CARRIER_BRINGUP.md#9-the-stm32-link-image-the-end-state), steps 9 and 10). The first board carries an STM32G473, so the commands on this page build for it with `MCU=G473`. **Not yet tested**: the ROM bootloader on J4, the 168 MHz clock plan, and what the STM32's clocks cost in reception. [Bring-up checks](#bring-up-checks-in-order) says which check showed what.

> **Note:** Plug **J1 and J4**, J1 first. Every rail but `+3V3_FT` exists only while the FT2232H on J1 is enumerated by a host (or with R8 shorted), and that includes the STM32. J4 carries the data; its VBUS only feeds a sense divider. A host that suspends J1's port switches the receiver off: disable USB selective suspend for it.

## What it does

```
PC  <--USB serial port (J4)-->  STM32  <--SPI1 slave, 12 MHz, 64-byte frames-->  FPGA (the SoC's "uart")  <-->  receiver firmware
                                  |
                                  +-- position engine: measurements in, position sentences out
                                  +-- e-ink status display on J6 (optional)
```

**The serial port.** The FPGA is the SPI master and sees the link as the SoC's UART, with the same registers and interrupt as the LiteX UART, so the BIOS console and [firmware/gnss](../../firmware/gnss/README.md) use it unchanged. Everything the SoC sends on its UART (the BIOS banner, the `$PGLNS` lines, binary replies) goes to the USB port, and the binary register protocol ([registers](registers.md)) comes back the other way. Only the primary image (`carrier_live48_sdram_mcu`) uses this link; the two fallback images use a UART on test points TP6 and TP7 and need no STM32 firmware ([build](build.md)).

**The position engine** ([firmware/lib/engine](../../firmware/lib/engine/engine.h), `src/engine_port.c`). The primary image's receiver firmware is built `ENGINE=mcu`: it forms the measurements and runs the clock filter, and the STM32 solves and writes the position sentences. The two exchange one epoch as four messages on the link's *engine channel*, which is separate from the console stream and keeps running while no program has the USB port open ([MCU_LINK.md](../MCU_LINK.md) "Two channels"; [receiver flow](receiver-flow.md), steps 7 to 10). `src/merge.c` puts the sentences on the USB port between whole units of the console stream: a text line, a binary frame, or a prompt after 50 ms of quiet. A receiver built `ENGINE=shadow` keeps its own engine and uses the STM32's as a check (registers `0x73` / `0x74`).

After the snapshot solver the engine runs a **navigation Kalman filter** ([nav_kf.h](../../firmware/lib/nav/nav_kf.h), `GNSS_KF`): it carries the position and clock from epoch to epoch, keeps a fix with only one or two satellites, and its position is the one reported (registers `0x75` NAV_MODEL and `0x76` KF_STATUS). **Verified on hardware**: in a 64-hour run on the first board, three fixes in four came from one or two satellites. How much it gains over the snapshot solver is known only from a replay of logged measurements, which is **Simulation only**: [Status](../STATUS.md).

On the first board's STM32, at 144 MHz, the bench runs the solver and the filter bit-identical to the host build: a cold fix in 49 ms, the 1 Hz fix in 18 ms, and the filter's 1 Hz epoch with 8 satellites in 28 ms more ([firmware/stm32/README.md](../../firmware/stm32/README.md), "The position-solver bench").

**The status display** (optional). An Adafruit eInk Breakout Friend with a 2.9" 296 x 128 panel on J6 shows the position and the receiver's state, drawn from the engine's last epoch. The picture is sent when its state line has changed and held for 5 s, and otherwise once a minute; every update is a full refresh that flashes for 2 to 3 s. Build with `EPD=0` to leave J6's pins alone. Wiring, and what the screen shows: [status display](../guides/status-display.md).

## The link

One transaction is one 64-byte frame, SPI mode 0, MSB first, NSS low throughout, at least 20 us of NSS high between frames. The FPGA runs a frame whenever it has bytes, and otherwise every 1 ms to collect the STM32's bytes.

| Byte | Content |
|---|---|
| 0 | magic: `0xA5` FPGA to MCU, `0x5A` MCU to FPGA |
| 1 | payload length N, 0 to 59 |
| 2 | sequence number, +1 per frame |
| 3 | flags: bit 0 RXRDY, bit 2 ENGINE (this frame's payload belongs to the engine channel), bit 3 ERXRDY; from the MCU also bit 1 USB_UP (a host has the port open) |
| 4 to 62 | payload |
| 63 | CRC-8 (polynomial `0x07`) over bytes 0 to 62 |

* **Two channels.** A frame carries either console bytes or engine messages, and the two alternate when both wait. Each has its own flow control (RXRDY, ERXRDY) and its own queues on the STM32: 4 KiB each way for the console, 1 KiB each way for the engine.
* **Flow control.** A side sends payload only while the other side's last good frame said RXRDY = 1. RXRDY = 1 promises room for 118 bytes (two frames), because both sides prepare their next frame before the exchange.
* **Bad frames** (magic, CRC, N over 59) are dropped whole and counted. There is no retransmission: NMEA tolerates a lost line, and the binary protocol has its own CRC-16 and the host retries.
* **No MCU.** After 16 frames in a row without a good one the FPGA sends without waiting for RXRDY, as a UART would, so the BIOS and the receiver never stall on a missing STM32.
* **Port closed.** USB_UP is 1 only when the port is configured, not suspended and DTR is set (a terminal or pyserial opening the port sets it). While it is 0 the STM32 keeps RXRDY at 1 and drops the FPGA's bytes, so a closed port stalls nothing; closing the port flushes the queue so a new host never gets old bytes. The engine's sentences are dropped too while the port is closed, but its messages with the receiver go on. Bytes from the host are forwarded with or without DTR.
* **USB identity.** One CDC ACM port (no driver needed on Windows 10 or Linux), vendor and product ID `1209:0001` (a development test ID, not for distribution), product `GLONASS L1 receiver`, serial number = the chip's 96-bit UID. Change it with `make USB_VID=... USB_PID=...`.

Full detail: [MCU_LINK.md](../MCU_LINK.md) and the reference model [glonass/mcu_link.py](../../glonass/mcu_link.py).

## Build

You'll need the pinned toolchain and libraries: xPack `arm-none-eabi-gcc` 15.2.1, TinyUSB 0.21.0, CMSIS device G4 1.2.6 and CMSIS 6.4.0 (register-level C, no vendor HAL, no RTOS). `fetch_stm32_deps.py` checks them without changing anything (`--download` fetches what is missing, `--deep` hashes the toolchain tree).

```bash
.venv/Scripts/python scripts/fetch_stm32_deps.py
. gateware/litex/env.sh
make -C firmware/stm32 MCU=G473
```

The check ends with `fetch_stm32_deps: all pinned dependencies verified`. The build writes `stm32_bridge.elf`, `.bin`, `.hex`, `.map` and `.sizes.txt` to `<build-root>/stm32/fw_G473/` and ends with a memory summary (real output):

```
           FLASH:      112632 B       512 KB     21.48%
             RAM:       42500 B        96 KB     43.23%
             CCM:        3228 B        32 KB      9.85%
```

The image is called `stm32_bridge`, and it holds the position engine and the display driver as well as the USB bridge.

| Option | Meaning |
|---|---|
| `MCU=G473` | the STM32G473 on the first board, the pin-compatible part the manufacturing BOM orders (no high-resolution timer). Without it the build is for the schematic's STM32G474 and goes to `<build-root>/stm32/fw/`. Give the same `MCU` to `flash` and `status` |
| `CLOCK_PLAN=168` | 168 MHz with USB from the internal 48 MHz oscillator (below); the default is 144 |
| `EPD=0` | no e-ink display: J6's STM32 pins stay in their reset state |
| `OUT=<dir>`, `V=1` | output directory; show the compiler command lines |
| `ARM_GCC_DIR`, `STM32_DEPS_DIR` | where the toolchain and libraries are |

Run `make` with `-C` and no spaces in `OUT`: the repository path has a space.

## Flash it

**Over SWD on J5 with the SEGGER J-Link.** J5 is a 10-pin 1.27 mm Cortex-M connector (the J-Link needs its Cortex-M adapter): pin 1 VTref = `+3V3_DIG`, 2 SWDIO, 4 SWCLK, 6 SWO, 10 NRST, 3, 5 and 9 GND. The same probe serves J2 (the FPGA's JTAG): move the cable.

```bash
make -C firmware/stm32 MCU=G473 flash
make -C firmware/stm32 MCU=G473 status
```

`flash` runs J-Link Commander: connect, reset, load the `.hex`, verify the `.bin`, run. `status` reads the status block (below) over SWD without halting the core. `JLINK=<path to JLink.exe>` if it isn't the Makefile's default, version V986a under `C:/Program Files/SEGGER`; the device name follows `MCU`. **Verified on hardware**: the first board's blank STM32G473 was programmed and verified in 0.5 s, and `status` reads the block while the firmware keeps running.

**Over USB DFU** (the ROM bootloader, no probe): BOOT0 is held low by R57. Strap test point TP11 to `+3V3` through a reset, with J1 and J4 plugged. The ROM bootloader enumerates on J4 as `0483:DF11` "STM32 BOOTLOADER" and runs from its own oscillator, so it works without the FPGA. Then STM32CubeProgrammer, or `dfu-util -a 0 -s 0x08000000:leave -D stm32_bridge.bin`. TP11 lies under the RF module: strap it before the module is fitted. A blank part with BOOT0 low starts the ROM loader by itself. **Not yet tested.**

## Clocks and start-up

The STM32 has no crystal. It starts on its 16 MHz internal oscillator, waits for `MCU_CLK_19M2` on PF0 (the FPGA drives it once it is configured and the RF module's clock runs, so there is **no USB port before the RF module is fitted**), and switches to that clock through the PLL. The internal oscillator is then turned off, so it does not radiate into the GLONASS band. The clock security system catches a lost clock (the FPGA being reprogrammed): the hardware falls back to the internal oscillator, the link stops, the USB port disappears, and the sequence starts again. The port returns after the FPGA is reconfigured.

The STM32 itself is not reset by any of this. A restart of the FPGA's CPU or a reload of the FPGA leaves the STM32's program running, and with it the settings the position engine holds: the height written to register `0x59`, the held position or its survey, and the motion model. The restarted receiver firmware asks for those settings, and its registers read them again. The navigation filter starts again with every new sample stream. A flash over SWD, the watchdog or a fault restarts the STM32 alone: the receiver firmware then sends it the settings again, and a position the engine had surveyed is surveyed anew. A power cycle restarts both. The settings outlive it in the STM32's flash: the engine writes `0x45`, `0x59`, `0x69`, `0x75` and a position you wrote to the last 4 KB of the flash once they have stood unchanged for 30 s, and starts with them ([registers](registers.md#position-engine-on-the-stm32)). A surveyed position isn't kept: the survey learns it again. The first board's STM32 has stored them. Restoring them after a power cycle is **Simulation only** (`tests/test_stm32_settings.py`, `tests/test_engine_cosim.py`).

The kept settings are records in the last two flash pages (bank 2, `0x0807F000` and `0x0807F800`): each change is added to one page, and when it is full the other page is erased and takes the next. The newest record with a good checksum is the one in force, so losing power while a record or an erase is being written leaves the one before. A flash over SWD (`make flash`) erases only the pages the program needs, so the settings survive a firmware update; a full chip erase clears them. The firmware keeps nothing on a part set to single-bank mode (option bit `DBANK` 0); the parts come in dual-bank mode.

> **Warning:** No USB serial port after a power-up, with DS2 lit and DS1 dark, means the FPGA has no clock from the RF module, so the STM32 has none either. Unplug J1 for a few seconds and plug it in again ([troubleshooting](../troubleshooting.md)).

The default plan is 144 MHz with USB 48 MHz from the PLL (`CLOCK_PLAN=144`). The two requirements "168 MHz" and "48 MHz USB from the PLL" cannot both hold on the STM32G4, because the PLL's Q divider divides by 2, 4, 6 or 8 only; the 168 MHz plan takes USB from the internal 48 MHz oscillator, trimmed to the host, and the choice between them is still open. A watchdog (233 ms) restarts a hung core. The MCU has no LED.

One risk is known from the clock plan alone and needs a bench measurement: the PLL's 9.6 MHz internal reference has a harmonic at 1603.2 MHz, 75 kHz from GLONASS channel k = +2 ([carrier](../hardware/carrier.md)). The first board has tracked k = +2 at 38 to 49 dB-Hz with the STM32 running, but the comparison with the STM32 held in reset is **Not yet tested**.

## The status block

At `0x20000000`, 31 words, read by `make status`. The ones to look at first:

| Field | Meaning |
|---|---|
| magic | `0x314D4C47`, `GLM1` |
| `clock_state` | 1 waiting for the FPGA clock, 2 settling, 3 PLL locked, 4 running |
| `usb_state` | 0 off, 1 no VBUS, 2 attached, 3 mounted, 4 open (DTR), 5 suspended |
| `css_events` | the FPGA's clock was lost this many times |
| `link_running`, `link_up` | the link is clocking; a good frame arrived in the last 16 |
| `frames_rx`, `bad_magic`, `bad_crc`, `short_frames` | good frames and the three kinds of bad one |
| `isr_max_cyc` | the worst NSS interrupt, cycles: it must stay under 2,880 (20 us at 144 MHz). The first board read 1,256 with the port closed and 1,463 with it open |
| `rx_dropped_closed` | FPGA bytes dropped because no host had the port open |

## Bring-up checks, in order

Each check, and what the first board showed ([carrier bring-up](../CARRIER_BRINGUP.md#9-the-stm32-link-image-the-end-state), step 9). The first two need no FPGA image.

1. Before the RF module is fitted, J1 and J4 plugged and TP11 strapped: the PC shows `0483:DF11`. This proves the MCU, its supply, J4 and the USB lines. Remove the strap. **Not yet tested.**
2. SWD: `make flash`, then `make status`: magic right, `clock_state` 1 (no FPGA clock yet), 16 MHz, `usb_state` 0. **Verified on hardware** for the two commands. The state without an FPGA clock was not recorded: the board already had an image that drives the clock.
3. With the RF module and an FPGA image: 19.2 MHz on PF0; `clock_state` 4, 144 MHz, `css_events` 0. **Verified on hardware**: all three values read so. The pin itself was not probed.
4. J4: the CDC port appears as `1209:0001`, serial = the UID. **Verified on hardware.**
5. With the primary image: `link_running` 1, `frames_rx` counting about 1000 a second when idle, no `bad_magic`, `bad_crc` or `short_frames`, `isr_max_cyc` under 1,440 (10 us). A terminal on the port shows NMEA; press SW1 with it open to see the BIOS banner too, because the stream is dropped while the port is closed. **Verified on hardware**, with one figure outside: about 1,020 frames a second each way and no bad frame, but `isr_max_cyc` read 1,463 with the port open (1,256 with it closed). That is inside the 2,880 the link needs and just over the margin this check asks for.
6. Close the port: `rx_dropped_closed` grows and nothing stalls. Reprogram the FPGA: `css_events` +1, the port goes and returns. With the port closed the link kept running on the first board (`usb_state` 3, `link_up` 1); the two counters were not recorded: **Not yet tested**.
7. Measure the receiver's C/N0 per channel with the STM32 running and held in reset, especially k = +2 and k = -4 / -3. **Not yet tested.**
8. Use it: register reads and writes from a PC, and a long run. **Verified on hardware**: reads and writes through [host_proto.py](../../glonass/host_proto.py) work over the port, and in a 16-hour run the port was opened once and never dropped ([Status](../STATUS.md)).

The full list with the expected values: [firmware/stm32/README.md](../../firmware/stm32/README.md).

## What is tested

| Checked | How |
|---|---|
| link logic, byte for byte, under random traffic and corruption | `tests/test_stm32_link.py`: the C module in lock step with `glonass/mcu_link.py` |
| the real FPGA design against the real STM32 code | `tests/test_stm32_cosim.py` |
| clock plan against the RF rule | `tests/test_stm32_clock.py` |
| the cross-build, sizes, the order of the start-up code | `tests/test_stm32_build.py` |
| the engine on the STM32 against the engine in the receiver, sentence for sentence | `tests/test_engine_cosim.py`, `tests/test_engine_msg.py` |
| the merge of the two streams; the display's pictures | `tests/test_stm32_merge.py`, `tests/test_stm32_display.py` |
| the solver and the filter on the real MCU, bit for bit against the host build | `make bench` on the first board: **Verified on hardware** |
| USB enumeration, the NSS interrupt time, the DMA request numbers, SPI timing at 12 MHz | **Verified on hardware** on the first board: checks 4 and 5 above |

## Files

| File | What |
|---|---|
| [src/link.c](../../firmware/stm32/src/link.c) | the link logic, no hardware access; also compiled on the PC for the tests |
| [src/spi_link.c](../../firmware/stm32/src/spi_link.c) | SPI1 slave, DMA and the NSS interrupt |
| [src/clock.c](../../firmware/stm32/src/clock.c), [src/clock_plan.h](../../firmware/stm32/src/clock_plan.h) | the clock state machine and plans |
| [src/main.c](../../firmware/stm32/src/main.c), [src/usb_descriptors.c](../../firmware/stm32/src/usb_descriptors.c) | main loop, USB CDC bridge, watchdog; descriptors |
| [src/engine_port.c](../../firmware/stm32/src/engine_port.c), [src/merge.c](../../firmware/stm32/src/merge.c) | the position engine behind the engine channel; the merge of its sentences into the USB stream |
| [src/display.c](../../firmware/stm32/src/display.c), [src/epd.c](../../firmware/stm32/src/epd.c) | the status screen and when to redraw it; the e-ink panel's driver |
| [src/status.h](../../firmware/stm32/src/status.h) | the status block |
| [bench/nav_bench.c](../../firmware/stm32/bench/nav_bench.c) | the solver and filter bench (`make bench`) |
| [host/](../../firmware/stm32/host/stm32_host.py) | host DLLs and co-simulations: the link, the engine ([engine_host.py](../../firmware/stm32/host/engine_host.py)), the display preview |

## Next

* [Carrier board](../hardware/carrier.md) and the first-power procedure in [CARRIER_BRINGUP.md](../CARRIER_BRINGUP.md)
* [First fix](../getting-started/first-fix.md) and the [status display](../guides/status-display.md)
* [Registers](registers.md): the protocol that crosses this bridge
* [Receiver flow](receiver-flow.md): where the engine sits in an epoch
* [Firmware overview](README.md)

Source of truth: [firmware/stm32/README.md](../../firmware/stm32/README.md), [MCU_LINK.md](../MCU_LINK.md), `firmware/stm32/src/`, `firmware/stm32/Makefile`, `scripts/fetch_stm32_deps.py --help`, a build of the firmware, and steps 9 and 10 of [CARRIER_BRINGUP.md](../CARRIER_BRINGUP.md) for what the first board showed.
