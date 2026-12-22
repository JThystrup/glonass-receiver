# Troubleshooting

Symptoms, what they usually mean, and what to do.

**Status:** the first table below is what the first board has shown. The other rows come from the design, from
simulation, or from running the same firmware on an earlier development board, and most haven't been needed on the
carrier. The [bring-up failure table](CARRIER_BRINGUP.md#failure-table) goes into more detail on the board itself.

If the receiver answers at all, start with the self-test. It only reads, and it names the block at fault. It is
**Not yet tested** on the carrier's port: it has run against the same firmware on an earlier development board.

```bash
.venv/Scripts/python scripts/board_selftest.py --port COMx --board carrier
```

## Seen on the first board

| Symptom | Likely cause | What to do |
|---|---|---|
| After a power-up: DS2 lit, DS1 dark, no USB serial port | The RF module's clock didn't start, and every clock on the board is made from it. After a host-side power-off that leaves 5 V on the cable (USB suspend, a host reboot), only 8 of 22 power-ups came back. It has also happened with a breakout board on J6. | Unplug J1 for a few seconds and plug it in again. Repeat if DS1 stays dark: a plain replug has nearly always worked. [Failure table](CARRIER_BRINGUP.md#failure-table). |
| The same, when J4 was plugged before J1 | The plug order. The cause isn't confirmed. | Unplug both. Plug J1 first, then J4. |
| A newly fitted RF module gives no clock, or a clock that stops: the self-test shows a single flash | The module isn't fully home. Its pins stick out only 1.9 mm, so one that sits high or tilts loses every contact. | Press it fully home and screw it down on all four standoffs. [Bring-up step 6](CARRIER_BRINGUP.md#6-rf-module-and-clkout-on-a7). |
| Channels "track" at 50 to 100 dB-Hz, but no orbit data arrives and there is no fix, for hours | The radio came up putting out tones. Seen once, for 18 hours. Sending its registers again didn't clear it. | Power cycle. [Failure table](CARRIER_BRINGUP.md#failure-table). |
| `carrier_load.py` finds the J-Link, then says "can't find compatible device" | openFPGALoader doesn't open newer J-Links, such as one with USB ID 1366:1020 | Add `--backend segger` before the command word. [Bring-up step 2](CARRIER_BRINGUP.md#2-j-link-on-j2). |

This tree's gateware and firmware have recovery rules for the clock and tone rows: a CLKOUT watchdog and a CHIPEN
cycle ([front-end blocks](fpga/blocks.md)). Both are **Simulation only**: neither has been installed on a board.

## Power

| Symptom | Likely cause | What to do |
|---|---|---|
| No enumeration on J1, almost no current | USB-C connector, fuse F1, or the protection parts around it | Check VBUS at TP1 |
| The PC sees the FT2232H, but TP2 stays off | The FT2232H's power-enable isn't asserting | Check FT_PWREN_N at TP14. Shorting R8 forces the power on. |
| TP2 is fine, but 2.5 V and 1.1 V never come up | The supervisor or the regulators | Check PG_3V3 at TP5 |
| The receiver powers down at random | The host suspended J1's USB port | Turn off USB selective suspend for that port, or short R8 |

## Programming

| Symptom | Likely cause | What to do |
|---|---|---|
| `carrier_load.py detect` finds no probe (without `--backend segger`) | For openFPGALoader the J-Link is on SEGGER's driver, or the cable name is wrong | Add `--backend segger`. Or, on Windows, put the J-Link on the WinUSB driver and try `carrier_load.py --cable jlink_base detect`. The options go before the command. |
| With `--backend segger`: "VTref ... +3V3_DIG is not up" | The board isn't powered, or J2 pin 1 isn't on the J-Link's VTref | Plug in J1 and wait for the PC to enumerate it. Check the wiring. |
| SEGGER's own tools time out talking to the J-Link | The probe or its USB port | Re-plug it into another USB port |
| Probe found, but IDCODE `0x00000000` or `0xFFFFFFFF` | No target voltage, TDI and TDO swapped, or a missing ground | Check J2's wiring. Try `carrier_load.py --freq 500000 detect`. |
| `carrier_load.py flash` ends with "nothing written" | It asked before writing, and the answer wasn't `y` | Answer `y`, or add `--yes` before the command word |
| Loading to SRAM works, but it won't boot from flash | Configuration straps, or the flash speed | [Bring-up failure table](CARRIER_BRINGUP.md#failure-table) |
| `carrier_load.py` refuses the firmware | It was built for a different FPGA build | Rebuild the firmware against that build. [Building the firmware](firmware/build.md). |
| `soc.py` refuses to write a bitstream | It failed timing or the [clock rule](fpga/clocks.md) | Try another `--seed` |
| LiteX fails on a path | The build directory has a space in it | Set `GLONASS_BUILD_ROOT` to a path without spaces |
| A tool fails with `No module named 'numpy'` | Plain `python` after `env.sh` is the LiteX environment | Use `.venv/Scripts/python` for the project's tools |

## The RF module and the clock

The module's 19.2 MHz CLKOUT is the FPGA's only clock. With no clock, no receiver image runs: no CPU and no USB port.

| Symptom | Likely cause | What to do |
|---|---|---|
| DONE (DS2) is on, DS1 is dark | No clock from the module ([Seen on the first board](#seen-on-the-first-board)), or an LED fault | Replug J1. If that doesn't help, load the self-test image: it runs without the module, and its double flash shows that the clock has arrived. |
| DS1 gives short flashes, 0.1 s apart at first, then one every 3.5 s | No clock, in an image with the CLKOUT watchdog: one flash each time it writes the radio's registers again. **Simulation only.** | Wait 10 s. If the clock doesn't come back, replug J1. |
| Self-test image: a single flash, not a double | CLKOUT isn't reaching ball `A7` | Check the module's seating. With the module off, check its 3.3 V supply at J3 pins 1 and 3. |
| Garbled console text (console image) | The adapter's baud rate or level, or the clock isn't 19.2 MHz | 115,200 baud, 3.3 V. With the self-test image, TP7 should read 18.750 kHz: the first board read 18.74 kHz. |

## SDRAM and booting

| Symptom | Likely cause | What to do |
|---|---|---|
| `Memtest KO`, and the boot stops at the prompt | SDRAM clock phase, solder joints or wiring | Try the phase sweep: [step 8b](CARRIER_BRINGUP.md#8-the-receiver-the-sdram-image-first). Bus errors at every phase point to the wiring. The first board passed at the default phase, so the sweep is **Not yet tested**. |
| `Invalid image length` or a CRC error | The firmware region is empty or from another build | Install the firmware again with `carrier_load.py flash --soc ... --fw ...` |
| The firmware returns to the boot prompt right after `Liftoff!` | It was built against another FPGA build | Rebuild the firmware against the one you flashed |
| Fixes come slower than one a second while satellites are tracked, CPU near 100 % | You're running the image that executes from the flash, without the SDRAM | Use the primary image. In the model, the flash image manages about one fix every 1.2 s at 5 channels (**Simulation only**). |

## USB and viewers

| Symptom | Likely cause | What to do |
|---|---|---|
| No serial port from J4 | The STM32 isn't programmed, or J1 isn't plugged in. The STM32 also needs the FPGA's clock, so the RF module must be fitted and an image loaded. | [STM32 firmware](firmware/stm32.md). Plug in J1, then J4. If DS1 is dark too, see [Seen on the first board](#seen-on-the-first-board). |
| The port vanishes when you program the FPGA | Expected: the STM32 takes its USB clock from the FPGA | It comes back afterwards |
| The port opens, but it's silent | The FPGA has the console image, which talks on TP6 and TP7. Or the program opened the port without raising DTR: the STM32 passes the stream on only while DTR is set. | Install the primary image. Use a program that sets DTR, as pyserial does. |
| A tool can't find the port by itself | It looks for the STM32's USB ID, `1209:0001`. J4 isn't plugged in, or the receiver talks on the test points | Plug in J4, or pass `--port COMx`. The message lists the ports there are. |
| "could not open port", "access denied" | Another program has it | Close it. On a Pi: [pause the logger](guides/raspberry-pi-logger.md). |
| The map area is blank, but the panels work | No internet, so no map tiles | Normal offline |
| Register reads get no reply, but NMEA flows | The port is shared | One program at a time. Set the baud and timeout once, at open: changing them later has dropped bytes on another USB bridge. |

## The LED

| DS1 | Meaning | What to do |
|---|---|---|
| Blinking at 1.43 Hz | The firmware isn't driving the LED: the boot program, or a parked CPU | Check the console for where the boot stopped |
| Fast 4 Hz blink | Fault: the correlator probe failed | Check the build's timing, and `clkmon_status` from the console |
| Dark | No clock, or the firmware's main loop has hung | See the clock table above. If it was running, power cycle and keep the log. |
| Inverted for 100 ms every 4 s, over any code | A health warning is latched. The receiver is still running. | Read `0x44 HEALTH`: [Registers](firmware/registers.md) |

All the codes: [Carrier board](hardware/carrier.md).

## Finding satellites

| Symptom | Likely cause | What to do |
|---|---|---|
| Searching forever, and nothing found | Antenna, its power, or no sky | Give the antenna more sky. Check that it covers 1598-1606 MHz and works at 2.8 V. |
| CPU near 100 % with nothing tracked | Normal: the search takes whatever CPU is left. In its 16-hour run the first board read near 98 % while it searched with nothing tracked, and 18 % as the median. | Nothing |
| Brief tracks that keep getting lost, all around k = -1, 0, +1, and code-lock losses climbing | Most likely the MAX2769B has lost its configuration. The receiver looks healthy, but it's tracking noise. | The firmware resends it within 5 minutes. If that doesn't clear it, power cycle, and check the module's power. |
| No satellites for up to an hour, at about the same time each day | A gap in the satellites your antenna can see. A limited view of the sky has these: by a window, the first board had nothing in view for nearly half of a 16-hour run. | Normal. The firmware keeps looking, and sends the MAX2769B's configuration again every 5 minutes, which does no harm. |
| The receiver restarts every 10 minutes while no satellite is in view | The firmware's CHIPEN cycle, in an image with the CLKOUT watchdog: after 10 minutes without satellite data it switches the radio off and on, which stops the board's clock. **Simulation only.** | Expected in such an image. Only the FPGA's CPU restarts: the position engine on the STM32 keeps the held height and position, and the registers read them again ([Registers](firmware/registers.md#position-engine-on-the-stm32)). A power cycle keeps them too: the STM32 has them in its flash (**Simulation only**; older STM32 firmware forgets them, and then the [Raspberry Pi logger](guides/raspberry-pi-logger.md) writes the height back). |

## Getting a fix

| Symptom | Likely cause | What to do |
|---|---|---|
| 2 or 3 satellites, no fix | A first fix needs 4, or 3 plus a height | [Set the height](getting-started/first-fix.md#10-set-the-height) |
| 4 satellites, still no fix | They're bunched together, so the geometry is too poor to solve (PDOP above 50) | Set the height, or give the antenna more sky |
| Satellites tracked, but no `E` flag in `$PGLNS,C` | Orbit data hasn't arrived yet, or the signal is too weak to decode | Wait about 40 s. Below about 30 dB-Hz it may not decode at all. |
| Fixes tens or hundreds of metres off | Poor geometry on a limited sky. Check HDOP. By a window, the first board's fixes from three satellites and a held height were a median 51 m off, and one in twenty was beyond 372 m. | Expected with an HDOP of 10 or more. Give it more sky. |
| Fixes kilometres off | Very poor geometry, or a wrong held height. The worst fix of the first board's 16-hour run was 2.4 km off, from three satellites. | Check the height register, and the HDOP |
| Fix count resets to 0 | The stream restarted after a fault, or a reboot | Read `0x44 HEALTH`, and the `SOC_STREAM` bit |

## Time and PPS

The PPS pin is **Not yet tested**: nobody has measured the pulse. The PPS rows come from the design and simulation.

| Symptom | Likely cause | What to do |
|---|---|---|
| `$PGLNS,T` state stays `N` | No satellites with orbit data yet | Wait for the first solution |
| State `H`, uncertainty growing | Holdover: no satellites at the moment | Normal in a sky gap |
| PPS output off | The predicted error has gone above 10 us | Normal after about 15 minutes with no satellites. It comes back with the first solution. |
| No pulse at all on TP6 | You're running the console image, where TP6 is the serial port | Install the primary image |
| `$PGLNS,T` state `F`, or a self-test WARN on `time / PPS` | A stream fault: the time can't be trusted until the stream restarts, and a live stream only restarts by itself after a clock loss | Reboot with `0x1F REBOOT`, or power cycle. [Time and PPS](firmware/timing.md). |
| Held position `REFUSED` | Your fixes disagree with the position you wrote | Check the position, including the height type. [Guide](guides/held-position.md). |
| No held position after a restart | A surveyed position isn't kept, and on images without the STM32's engine nothing is | It learns again, or you write it again. A written one is kept in the STM32's flash once it has stood for 30 s. |

## Self-test failures

| Block | What a failure means |
|---|---|
| `host link / CPU` | Nothing answered: port, baud or no firmware |
| `MAX2769B config` | The SPI master isn't done, or the words don't match the design. This can't tell you what the chip itself holds: the SPI link is write-only. |
| `CLKOUT input` | The clock is absent. On this board it can't tell you the frequency is right, because the FPGA's clock is made from CLKOUT. Measure it on TP7 with the self-test image. |
| `sample clock check` | The sample counter isn't running at the right rate |
| `clk96 / correlator` | The correlator isn't answering, or samples have been lost since the stream started. One count can be a real glitch: note the time. |
| `firmware margins` | The stack or the interrupt time is too close to its limit |

## Tests and builds

| Symptom | Likely cause | What to do |
|---|---|---|
| Whole groups of tests skip | A toolchain isn't installed | `.venv/Scripts/python -m glonass.devpaths`, and [Testing](testing/README.md) |
| `tests/test_docs.py` fails | A new register, sentence, option, script or RTL file isn't documented, or a link broke | The message names the page to update. [Style guide](STYLE.md). |

## See also

* [Status](STATUS.md)
* [Bring-up procedure](CARRIER_BRINGUP.md)
* [Glossary](glossary.md)
