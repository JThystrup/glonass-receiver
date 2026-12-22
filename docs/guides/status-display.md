# Add an e-ink status display

Wire a small e-paper panel to the carrier's J6 header, and read the receiver's position and state without a PC.

**Status: Verified on hardware.** On the first board the panel refreshes and shows the receiver's state. One
precaution comes from that board: the display stays unpowered until the carrier's clock runs. With the display
powered from the start, 4 of 6 power-ups came up without the clock
([the record](../../firmware/stm32/README.md#e-ink-status-display-j6)). The carrier has had such dark starts without
a display too ([Known issues](../hardware/carrier.md#known-issues)), so the display may not be the whole cause, but in
this guide the STM32 switches it on late all the same. ([Status](../STATUS.md))

![Status screen: 3D FIX, latitude and longitude in large digits, satellites, PDOP, altitude, time](../img/status-display-fix3d.png)

*The screen during a 3D fix. Not a photograph: drawn on a PC by the firmware's own screen code, with sample values
([You should see](#you-should-see)).*

E-paper, also called e-ink, keeps its picture without power, like the page of an e-reader. Other terms:
[glossary](../glossary.md).

## You'll need

* A carrier that runs the primary image, `carrier_live48_sdram_mcu`: [Your first fix](../getting-started/first-fix.md).
  The screen is drawn from the position engine, the code that solves the position. Only that image runs it on the STM32.
* An Adafruit eInk Breakout Friend with the flexible 2.9" monochrome panel, 296 x 128 pixels (UC8151D controller)
* A 10 kohm resistor, and nine jumper wires for 2.54 mm header pins
* A SEGGER J-Link with its 10-pin Cortex-M adapter, and the STM32 toolchain: [STM32 firmware](../firmware/stm32.md)

## 1. Wire it

Unplug J1 and J4 first: J6 must not be wired while the carrier has power.

| Breakout pin | J6 pin | STM32 pin | What it does |
|---|---:|---|---|
| VIN | 27 | | 3.3 V supply |
| GND | 28 | | Ground |
| ENA | 32 | PA3 | Switches the breakout's regulator on. Also fit the 10 kohm resistor from ENA to GND. |
| SCK | 34 | PB5 | Serial clock |
| MOSI | 31 | PA2 | Serial data to the panel |
| ECS | 29 | PA0 | Panel chip select, active low |
| D/C | 30 | PA1 | Low for a command, high for data |
| RST | 36 | PB7 | Panel reset, active low |
| BUSY | 38 | PB10 | Low while the panel is working |
| MISO, SRCS | not connected | | SRCS has the breakout's own pull-up |

![J6 expansion header](../img/carrier-j6.svg)

> **Warning:** Take the breakout's supply from pin 27 (3.3 V), never from pin 2 (5 V), and don't leave the 10 kohm
> resistor out. Fed from 5 V, the breakout pushes current back into the carrier's 3.3 V rail through the STM32's pins.
> The resistor holds the breakout off while the carrier starts.

## 2. Build and flash the STM32 firmware

The display is part of the firmware's default build. Plug in J1, and connect the J-Link to J5, the 10-pin 1.27 mm
header:

```bash
.venv/Scripts/python scripts/fetch_stm32_deps.py
. gateware/litex/env.sh
make -C firmware/stm32 MCU=G473
make -C firmware/stm32 MCU=G473 flash
```

`MCU=G473` is for the STM32G473, the part the manufacturing BOM orders. If your U11 is an STM32G474, leave it out of
both commands. On Linux use `.venv/bin/python`.

*You should see* the first command end with `fetch_stm32_deps: all pinned dependencies verified`, and the build end
with its memory summary:

```text
Memory region         Used Size  Region Size  %age Used
           FLASH:      112632 B       512 KB     21.48%
             RAM:       42500 B        96 KB     43.23%
             CCM:        3228 B        32 KB      9.85%
```

`flash` then loads the firmware with J-Link Commander, verifies it and starts it.

## 3. Power up

Unplug J1, then plug in J1 and after it J4. The panel does nothing at first: the STM32 powers the breakout only when
the FPGA's clock has run for 2 s, and sends the first picture 4 s after its reset at the earliest. Then the panel
flashes black and white for 2 to 4 s and shows the status screen.

## You should see

The header's right-hand word is the receiver's state. With a fix, the screen shows the position, as in the picture
at the top of this page. When the fix is lost, the last position stays, marked `LAST FIX` with its time:

![Status screen: TRACKING, the last position, LAST FIX 18:03Z](../img/status-display-tracking.png)

If the carrier came up without its clock, the screen says so after about 30 s:

![Status screen: NO FPGA CLOCK, NO FIX, the FPGA drives no MCU clock](../img/status-display-no-clock.png)

These pictures are not photographs. They are drawn by the firmware's own screen code,
[display.c](../../firmware/stm32/src/display.c), compiled for a PC, from sample values at the test scenario's
position (Wettzell, Germany). [display_png.py](../../firmware/stm32/tools/display_png.py) makes them, at twice the
panel's size in pixels.

| On the screen | Meaning |
|---|---|
| `SAT 6/9` | Satellites used in the position, and satellites tracked |
| `PDOP 2.3` | How much the satellites' geometry weakens the position: lower is better |
| `±17 m` | The navigation filter's own estimate of its horizontal error (1 sigma) |
| `CN0 44` | The strongest tracked signal, in dB-Hz |
| `ALT` | Height above mean sea level |
| `FIXES` | Seconds with a position fix since the receiver's sample stream last started |
| `UTC`, `UP` | The time and date the picture was drawn, and how long the STM32 has been running |
| Bottom line | Whether the receiver's time is valid, and where it comes from: a fix, or a held position |

| Header | Meaning |
|---|---|
| `NO FPGA CLOCK` | The STM32 gets no clock from the FPGA: the carrier has not started |
| `NO FPGA LINK` | The clock runs, but no good frames arrive from the FPGA |
| `NO EPOCHS` | The link runs, but the position engine has had no epoch, the receiver's once-a-second result, for 5 s |
| `SEARCHING` | The receiver runs and tracks no satellite yet |
| `TRACKING` | Satellites are tracked, with no position and no time solution yet |
| `TIME ONLY` | Time from a [held position](held-position.md), shown as `HELD POSITION` |
| `COASTING` | The navigation filter carries the position on without a fix: shown as `ESTIMATE` |
| `2D FIX` | A position that uses a held height, or fewer than four satellites |
| `3D FIX` | A full position |

In the first five states the screen says `NO FIX` and why, unless it has a last fix to show.

## What's happening

No SPI clock pin of the STM32 reaches J6, so the firmware runs a serial port (USART2) in synchronous mode as the SPI
master, at 4 MHz. It draws the screen in memory once a second and updates the panel only when the picture has changed
and one of these holds:

* the state in the header changed and has held for 5 s, with at least 10 s since the last update;
* a minute has passed since the last update.

Every update is a full refresh. The driver resets the panel, sends the old and the new picture (4,736 bytes each), and
lets the panel run its own refresh, which is the flashing. Then it switches the panel's power stage off and puts the
panel into deep sleep until the next update. A failed update is tried again after 10 s.

> **Note:** The panel keeps its last picture when the power goes. Check `UTC` and `UP` to tell a live screen from a
> frozen one.

## Settings

| Setting | Where | Default | Effect |
|---|---|---|---|
| `EPD` | `make` option | 1 | `EPD=0` builds without the display and leaves J6's STM32 pins in their reset state |
| `EPD_BITBANG` | `make` option | off | `EPD_BITBANG=1` sends the bytes by toggling the pins instead of through USART2: slower, to rule the USART out |
| `DISPLAY_ROTATE` | [display.h](../../firmware/stm32/src/display.h) | 0 | 1 turns the picture by 180 degrees |
| `DISPLAY_PERIOD_MS` | `display.h` | 60000 | The time between routine updates, in ms |

## If it doesn't work

| Symptom | Likely cause | What to do |
|---|---|---|
| The panel never flashes | The breakout has no power, or the panel doesn't answer | Check VIN on pin 27, GND on pin 28 and ENA on pin 32, then RST, BUSY and the panel's cable in the breakout. Check that the firmware wasn't built with `EPD=0`. |
| The panel still never flashes, and RST and BUSY are right | The panel ignores the bytes | Check SCK, MOSI, ECS and D/C |
| `NO FPGA CLOCK` on the screen, no USB serial port, DS1 dark (or flashing irregularly, in an image with the CLKOUT watchdog) | The carrier came up without the RF module's clock | Unplug J1 and plug it in again, J1 before J4: [Troubleshooting](../troubleshooting.md) |
| The carrier fails to start more often with the display fitted | The breakout has power while the carrier starts | VIN must be on pin 27, not pin 2, with the 10 kohm from ENA to GND |
| `NO FPGA LINK` or `NO EPOCHS` | The FPGA doesn't hold the primary image, or its firmware isn't the `ENGINE=mcu` build | Install `carrier_live48_sdram_mcu` with its firmware: [Your first fix](../getting-started/first-fix.md) |
| The picture is upside down | The panel is mounted the other way round | Set `DISPLAY_ROTATE` to 1 and rebuild |
| The time on the screen is old | The screen is frozen: nothing updates it | Check that the carrier still has power and runs |

The driver records which step of an update timed out, as `last_fault` in [epd.h](../../firmware/stm32/src/epd.h):

| `last_fault` | The step that failed |
|---|---|
| 1 | No panel: BUSY did not go high within 0.5 s of the reset |
| 2, 3, 4 | The panel's power-on took over 1 s, its refresh over 15 s, or its power-off over 1 s |
| 5 | The STM32's USART2 did not send a byte |
| 6 | The panel ignored the bytes: BUSY did not go low within 0.1 s of the refresh command |

Nothing prints the code. Reading it takes the J-Link:
[README](../../firmware/stm32/README.md#e-ink-status-display-j6).

## Next

* [Battery and display board](../hardware/top-board.md): the built-in alternative, a board with a battery and a
  different, 2.7" panel (**Not yet tested**)
* [STM32 firmware](../firmware/stm32.md)
* [NMEA output](../firmware/nmea.md): the same values as text

Source of truth: [display.c](../../firmware/stm32/src/display.c), [display.h](../../firmware/stm32/src/display.h),
[epd.c](../../firmware/stm32/src/epd.c), [epd.h](../../firmware/stm32/src/epd.h), the
[Makefile](../../firmware/stm32/Makefile), the carrier's PCB netlist for the J6 pins, and a build of the firmware.
