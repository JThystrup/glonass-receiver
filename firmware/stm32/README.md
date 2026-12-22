# firmware/stm32: USB bridge, position engine and status display

Carrier Rev D, U11 (STM32G474CEU6 in the schematic; the first board carries the pin-compatible STM32G473CEU6 that
the manufacturing BOM orders, which builds with `MCU=G473`, FW-13). Console bytes pass **unchanged** between the USB
CDC serial port on **J4** and the SPI link to the ECP5 (`docs/MCU_LINK.md`; the FPGA side is
`gateware/litex/cores/mculink.py`, built by `soc.py --host-link mcu_spi`). The FPGA is the SPI
master, SPI1 the slave. On the link's second channel the firmware runs the receiver's position engine, and it
drives an e-ink status display on J6 (both below).

Status: **Verified on hardware** on the first carrier board (`docs/CARRIER_BRINGUP.md` steps 9 and 10): flashing
over SWD, the USB serial port, the link with no CRC errors or gaps, the position engine, the solver bench and the
e-ink display; with `BMS=1`, the top board's panel updates ([below](#battery--e-paper-top-board-bms1)). **Not yet
tested** there: the ROM bootloader on J4 (check 1), the FW-9 comparison (check 8), the counters of checks 6 and 7,
`CLOCK_PLAN=168` and the top board's fuel gauge. On the host it is tested against `glonass/mcu_link.py`,
co-simulated with the real gateware and with the receiver firmware, its clock plan checked against FW-9, and
cross-built.

**Power: plug J1 AND J4, J1 first.** Every rail but `+3V3_FT` exists only while the FT2232H on J1 is enumerated by a
host (or with R8 shorted), HW-5 -- the STM32 included. J4 carries the data; its VBUS only feeds the sense divider.

## Build

```
.venv/Scripts/python scripts/fetch_stm32_deps.py          # check the pinned toolchain / libraries (--download fetches them)
make -C firmware/stm32                      # with the xPack build tools' make + busybox sh first on PATH
```

Outputs in `<build-root>/stm32/fw/` (`fw_G473/` with `MCU=G473`, `fw_bms/` with `BMS=1`, `fw_G473_bms/` with both;
`GLONASS_BUILD_ROOT`, default `~/glonass-build`): `stm32_bridge.elf / .bin / .hex / .map / .sizes.txt`. Options:
`MCU=G473` (the first board's part), `CLOCK_PLAN=168` (below), `EPD=0` (no e-ink display), `BMS=1` (the battery +
e-paper top board instead of the e-ink breakout, [below](#battery--e-paper-top-board-bms1)), `OUT=<dir>`, `V=1`,
`ARM_GCC_DIR` / `STM32_DEPS_DIR` (defaults in `glonass/devpaths.py`). Size (G474 and G473 alike, plan 144): **flash
112,632 B** of 512 KiB, **RAM 42,500 B** of 96 KiB (the stack has the rest, at least 4 KiB), **CCM 3,228 B** of 32 KiB.

Dependencies (all pinned, `scripts/fetch_stm32_deps.py`): xPack arm-none-eabi-gcc 15.2.1-1.1; TinyUSB 0.21.0
(MIT; `src/portable/st/stm32_fsdev`, `OPT_MCU_STM32G4`); STM32 cmsis-device-g4 1.2.6 and ARM CMSIS_6 6.4.0
(Apache-2.0). Register-level C on CMSIS; no ST HAL / LL, no RTOS.

## Flash

**SWD on J5 with the SEGGER J-Link** (10-pin 1.27 mm Cortex-M connector: the J-Link needs its Cortex-M adapter;
J5: 1 VTref = +3V3_DIG, 2 SWDIO, 4 SWCLK, 6 SWO, 10 NRST, 3 / 5 / 9 GND). The same probe serves J2 (FPGA JTAG,
`scripts/carrier_load.py`, WinUSB driver -- J-Link Commander works with that driver too); move the cable.

```
make -C firmware/stm32 flash        # J-Link Commander: connect, reset, load .hex, verify .bin, run
make -C firmware/stm32 status       # read the status block (below) without halting the core
```

`JLINK=<path to JLink.exe>` if it is not `C:/Program Files/SEGGER/JLink_V986a/JLink.exe`; the device name
follows `MCU` (`STM32G474CE` / `STM32G473CE`). By hand: `JLink.exe -device STM32G474CE -if SWD -speed 4000
-autoconnect 1`, then `loadfile <build-root>/stm32/fw/stm32_bridge.hex`, `r`, `g`, `q`.

**USB DFU (ROM bootloader)**: BOOT0 (PB8) is held low by R57; strap **TP11** to +3V3 through reset (FW-13: TP11
lies under the RF module -- strap it before the module is fitted), with J1 and J4 plugged. The ROM bootloader
enumerates on J4 as `0483:DF11` "STM32 BOOTLOADER" (it runs on HSI48, so this works without the FPGA): then
STM32CubeProgrammer or `dfu-util -a 0 -s 0x08000000:leave -D stm32_bridge.bin`. The bootloader drives PA9 high
(33 uA into R61) and EXP_PB6 carries the 5.1k dead-battery pull-down while it runs (FW-13). Without the strap the
part boots from flash (a blank part with BOOT0 low starts the ROM loader by itself).

## What it does

```
boot (HSI16)  FW-13: PWR_CR3.UCPD_DBDIS first in Reset_Handler (before the C runtime)
              FW-8:  HSE bypass on, wait for MCU_CLK_19M2 (the FPGA drives it once configured AND CLKOUT runs,
                     i.e. with the RF module fitted) -> 2 ms -> PLL -> switch -> HSI16 OFF; CSS armed
clock RUN     SPI1 slave armed (DMA, NSS interrupt); USB device started when J4 has VBUS (PA8)
CSS event     the FPGA stopped its clock (reconfiguration): the hardware falls back to HSI16; the link stops,
              the USB disconnects (plan 144: its 48 MHz came from the PLL), and the sequence starts again --
              the CDC port disappears while the FPGA is reprogrammed and comes back after
```

* **Link** (`src/spi_link.c`, `src/link.c`): one 64-byte frame per NSS-low period. The NSS rising edge (PA4 is
  the hardware NSS and EXTI4 at once; priority 0; code and CRC tables in CCM SRAM) takes the received frame,
  then builds the next MISO frame -- after taking the FPGA's, so its payload obeys the RXRDY just received,
  as the 118-byte rule assumes -- and re-arms SPI1 (RCC reset, so a short frame can never leave a stale byte) and
  both DMA channels. Budget: the 20 us NSS gap; estimated ~1,200 cycles (~8 us at 144 MHz) for full payloads
  both ways; the status block records the worst case (`isr_max_cyc`) and frames that started before the re-arm
  finished (`late_rearm`).
* **Flow control**: RXRDY = 1 while 118 bytes are free in the 4 KiB FPGA -> USB queue; payload towards the FPGA
  only while the FPGA's last good RXRDY was 1 (a bad frame clears it). USB -> FPGA bytes wait in TinyUSB's FIFO
  while the 4 KiB link queue is full (the OUT endpoint NAKs: no loss).
* **Engine channel** (link v2, docs/MCU_LINK.md "Two channels"): the position engine's messages on 1 KiB queues of
  their own (`link_eng_tx_write` / `link_eng_rx_read`), ERXRDY = 1 while 118 bytes are free in the engine queue,
  never dropped for USB; a frame carries one channel's payload, and the channels alternate when both wait. An FPGA
  without the channel never sends to it.
* **Position engine** (`src/engine_port.c`, firmware/lib/engine + the solver of firmware/lib/nav): the receiver's
  messages in (EPOCH, VERDICT, EPH, CFG, RESET, HELLO: firmware/lib/engine/engine_msg.h), its own out (REQ, OUT,
  KF, HELLO, and the settings it holds as CFG for a receiver that restarted alone); it keeps every channel's
  ephemeris and propagator, solves (<= 50 ms, in the main loop) and writes the
  position sentences into a 2 KiB queue. After the snapshot solver it runs the navigation Kalman filter
  (`firmware/lib/nav/nav_kf.c`; this Makefile sets `GNSS_KF=1`; register NAV_MODEL 0x75), whose position is the one
  reported; after each epoch it sends the filter's status too (KF). CFG MODE 2 (the receiver built `ENGINE=shadow`) keeps them: the receiver
  writes its own and only compares. `src/merge.c` puts them on the USB port between whole console units -- a text
  line, a binary frame, or a prompt after 50 ms of quiet -- so neither stream is ever split.
* **USB_UP** = mounted, not suspended and **DTR set** (a terminal / pyserial opening the port sets it). While it
  is 0, RXRDY stays 1 and the FPGA's payload is dropped (counted `rx_dropped_closed`); when the port closes the
  queue is flushed, so a new host never gets old bytes. Bytes from the host are forwarded with or without DTR.
* **Watchdog**: WWDG from PCLK1 (233 ms at 144 MHz; frozen while a debugger halts the core). No IWDG: its LSI
  would be one more oscillator against FW-9.
* **LED**: the MCU has none (no LED net on U11). Use the status block, the FPGA's link counters
  (`uart_frames_rx` ... `uart_status` in the build's csr.csv) and the PC side.

## Pins (from the carrier netlist: `kicad-cli sch export netlist` of `hardware/carrier/glonass_carrier.kicad_sch`)

| Pin | Port | Net | Use |
|---|---|---|---|
| 5 | PF0 | MCU_HSE (R51 33R <- ECP5 A3 MCU_CLK_19M2) | HSE bypass input, FW-8 |
| 12 / 13 / 14 / 15 | PA4 / PA5 / PA6 / PA7 | MCU_NSS / SCK / MISO / MOSI (R52-R55 33R to ECP5 D4 / E4 / A4 / B3) | SPI1 AF5; NSS has R50 2.2k to +3V3_DIG |
| 30 | PA8 | MCU_VBUS_SENSE (R59 / R60 100k / 100k from J4 VBUS) | GPIO input: D+ pull-up only with VBUS |
| 33 / 34 | PA11 / PA12 | USB_DM / USB_DP (via D3 ESD array to J4) | USB FS, internal D+ pull-up |
| 31 | PA9 | MCU_PA9, R61 100k to GND | UCPD1_DBCC1: left analog (FW-13) |
| 32 | PA10 | GND | UCPD1_DBCC2: never an output (FW-13) |
| 42 / 44 | PB4 / PB6 | EXP_PB4 / EXP_PB6 (J6 33 / 35) | UCPD1_CC2 / CC1: dead-battery pull-downs off at reset (FW-13) |
| 36 / 37 / 41 / 7 | PA13 / PA14 / PB3 / PG10 | SWDIO / SWCLK / SWO / NRST (J5 2 / 4 / 6 / 10) | SWD |
| 46 | PB8 | MCU_BOOT0 (R57 10k to GND, TP11) | BOOT0 strap |
| 8 / 9 / 10 / 43 / 45 / 22 | PA0 / PA1 / PA2 / PB5 / PB7 / PB10 | EXP_* on J6 (29 / 30 / 31 / 34 / 36 / 38) | the e-ink status display (below): ECS, D/C, MOSI (USART2_TX AF7), SCK (USART2_CK AF7), RST, BUSY (pull-down); `EPD=0` leaves them in their reset state |
| 11 | PA3 | EXP_PA3 on J6 32 | the e-ink breakout's ENA (its regulator): output, low until the FPGA's clock has run 2 s. `BMS=1`: the fuel gauge's ALRT#, an input only |
| 42, 44, 24 | PB4, PB6, PB11 | EXP_* on J6 (33, 35, 40) | spare, left in their reset state. `BMS=1`: PGOOD# (input), the gauge's SCL and SDA (open drain) |

With `BMS=1` BUSY (PB10) has a pull-up instead of the pull-down: the SSD1680's BUSY is active high.

## E-ink status display (J6)

An Adafruit eInk Breakout Friend with the flexible 2.9" 296 x 128 monochrome panel (UC8151D) shows the position and
the receiver's state: `src/epd.c` (the panel), `src/display.c` (the screen and when to redraw it), `src/epd_font.c`
(generated by `tools/gen_epd_font.py` from DejaVu Sans Mono). Wiring, breakout pin -> J6 pin: VIN -> 27
(+3V3_DIG), GND -> 28, ENA -> 32 **plus 10 k from ENA to GND**, SCK -> 34, MOSI -> 31, ECS -> 29, D/C -> 30,
RST -> 36, BUSY -> 38; MISO and SRCS open (SRCS has the breakout's own pull-up). J6 is not hot-pluggable: wire it with
J1 unplugged.

Why VIN on 3.3 V and ENA switched (seen on the first board): with the breakout powered from the start, only 2 of 6
cold J1 power-ups got the FPGA clock (the MAX2769B's CLKOUT never started); with it unpowered, they did. The breakout
(Adafruit's schematic: AP2112K-3.3, 10 uF in, ~21 uF out, 100 k pull-ups from ENA / ECS / SRCS / RST to VIN) adds
capacitance to the rail it hangs on, and from +5V_SW its pull-ups and BUSY back-feed +3V3_DIG through the STM32 pins.
Now the 10 k holds ENA at 0.3 V through the power-up and the STM32 drives it high 2 s after the clock arrives (30 s
without it); only the regulator's 10 uF input capacitor sits on +3V3_DIG at power-up. Without the 10 k, `startup.c`
drives ENA low in the reset handler's first instructions: the MCU leaves reset at ~1.7 V on the rising rail and the
AP2112K needs ~2.5 V, so the MCU should win; the resistor makes it certain.

No SPI clock reaches J6, so USART2 in synchronous master mode (SPI mode 0, MSB first, 4 MHz) is the SPI master.
An update is a state machine in the main loop: reset, init, the old and the new frame in 512-byte steps, the panel's
own full-refresh waveform (2-3 s, it flashes; BUSY is polled, never waited on: the WWDG allows 233 ms), power off,
deep sleep. The screen is drawn once a second and sent when it changed: at once (after 5 s) when the header's state
changes, otherwise once a minute (`DISPLAY_PERIOD_MS`). The first update waits until the FPGA's clock runs (4 s
after reset at the earliest), or 30 s without it (it then shows NO FPGA CLOCK), so the panel's booster never loads the
rails while the board starts; `display.c`'s `d.clk_ms` keeps the STM32 uptime at which the clock arrived. A failed
update is retried after 10 s. `DISPLAY_ROTATE` 1 (a define in `src/display.h`)
turns the picture by 180 degrees. `host/display_preview.c` draws sample screens on the PC
(`tests/test_stm32_display.py`), and `tools/display_png.py` turns them into the pictures of
[the status display guide](../../docs/guides/status-display.md).

Debug over SWD without halting (`swd_status` style reads; addresses from the map file): `epd.c`'s `e.st` holds
`refreshes`, `faults`, `last_fault` (`EPD_F_*`: 1 no panel = BUSY never high after reset, 6 the panel ignored the
bytes = BUSY never low after the refresh command while reset and BUSY work, i.e. check SCK / MOSI / ECS / D/C) and
the last refresh time.

J4 is a USB-C receptacle wired as a sink (R56 / R58 5.1k Rd); the UCPD peripheral is not used. Unconnected: PC13-15,
PF1, PC4, PB0-2, PB9, PB12-15, PC6, PC10-11, PA15. No LED, no crystal.

## Battery + e-paper top board (BMS=1)

Status: **Verified on hardware** on the first board (the top board on the first carrier, no cell fitted): the panel's
updates and its picture. The STM32 updated it with the FPGA's clock (USART2 at 4 MHz) and without it (HSI16, 1 MHz);
every update ran to the end without a fault, a full update keeps BUSY high for 1,446 - 1,449 ms, and BUSY follows RES#
within 30 us. Checked by eye, the picture reads the right way up with the default `DISPLAY_ROTATE` 0, and nothing is
cut off. **Not yet tested** there: the fuel gauge (without a cell it does not answer, and the screen shows
NO GAUGE), PGOOD#, BATTERY LOW, and the rest of the list at the end of this section. The board:
[hardware/bms_display](../../hardware/bms_display/SPEC.md), rev A.

`make -C firmware/stm32 BMS=1` builds the firmware for the top board that stacks on J6 in place of the e-ink breakout
(SPEC sections 4 and 7). It has a 1-cell LiPo with a BQ24074 charger, a 5 V boost into J6 pin 2, a MAX17048 fuel
gauge and a 2.7" Good Display GDEY027T91 panel. **Never run the breakout build with this board fitted:** the breakout
build drives PA3 as ENA, against the gauge's open-drain ALRT# (R28 1k limits that to 3 mA). The option changes
nothing in the breakout build.

What the build changes:
- **No ENA.** The panel and its booster run from +3V3_DIG, so they power up with the carrier. `startup.c` leaves PA3
  alone and `epd_power()` does not exist. The UCPD dead-battery disable is still the first instruction (PB4 / PB6
  are PGOOD# and the gauge's SCL). The first refresh waits for the FPGA's clock here too (the booster's load
  stays off the rails while the board starts).
- **Panel: SSD1680, 264 x 176** (`src/epd.c`, the `BMS_BOARD` half). It uses the same six J6 lines and the same
  USART2 transport (SPI mode 0, MSB first, 4 MHz). BS1 is tied low on the board, which selects 4-wire SPI. BUSY is
  active high, with a pull-up, so a missing panel reads busy and times out. The sequence and every register value come
  from Good Display's GDEY027T91 data sheet (section 14, "Typical Operating Sequence", and the command table in
  section 7) and Solomon Systech's SSD1680 data sheet (Rev 0.14, section 9.1 and Table 6-5):

  | Step | Command | Value |
  |---|---|---|
  | Reset | RES# low, then high | 10 ms each way |
  | Wait | BUSY low | |
  | SW reset | `0x12` | wait 10 ms and for BUSY low |
  | Gate lines | `0x01` | 264 gate lines |
  | Data entry | `0x11` | `03`: X and Y increment |
  | RAM window | `0x44` / `0x45` | 0..21 bytes x 0..263 lines |
  | Border | `0x3C` | `05`: follows LUT1 = white |
  | Temperature sensor | `0x18` | `80`: internal (TSCL / TSDA are open on the board) |
  | Load temperature and OTP waveform | `0x22` + `0x20` | `B1` |
  | Frame | `0x4E` / `0x4F`, then `0x24` | 5808 bytes in 512-byte steps |
  | Full update | `0x22` + `0x20` | `C7`; it flashes for about 1.5 s (1,446 ms on the first board) |
  | Deep sleep | `0x10` | `01`; the next update wakes it with a reset |

  A black / white SSD1680 ignores the red RAM (LUT2 = LUT0, LUT3 = LUT1), so the old frame is not sent.
  - Faults in `e.st.last_fault`: 1 = no panel (BUSY never low after the reset), 7 = BUSY stuck after the SW reset,
    8 = BUSY stuck after the waveform load, 6 = BUSY never high after the update command (the panel did not take the
    bytes), 3 = the update took over 15 s.
- **Fuel gauge** (`src/battery.c`). I2C at 0x36, bit-banged at about 100 kHz on PB6 (SCL) and PB11 (SDA), open drain,
  with the board's 4.7k pull-ups (no hardware I2C pair reaches the free J6 pins). Once a second it reads VCELL, SOC,
  CRATE and STATUS, one register per main-loop pass (at most about 1 ms on the bus).
  - It clears STATUS.RI (the gauge powered up) and any alert, which releases ALRT#. Nothing else is written: the ROM
    model, RCOMP and the 4 % empty alert stay at their power-up values.
  - A bus held low (the STM32 reset in the middle of a read) is freed with nine clocks and a STOP, at start-up and after
    any failed transfer.
  - PB4 PGOOD# (USB power on the top board) is polled; EXTI line 4 is PA4's.
- **Screen** (`src/display.c`, the `BMS_BOARD` layout). The same figures as the breakout's screen, in a taller layout:
  - the header carries a battery icon and the charge in %;
  - the bottom line has the cell voltage, the gauge's rate in %/h, and CHARGING / DISCHARGING / USB POWER / IDLE /
    NO GAUGE.
  - A change of USB power or of BATTERY LOW redraws like a change of the header's state word.
- **BATTERY LOW.** The board's comparator cuts the boost at VSYS 3.17 V, which is about VCELL 3.20 V on battery. The
  warning comes at VCELL below 3.45 V for 3 readings in a row and clears at 3.60 V, or as soon as USB power is present.
  The screen then shows the position, the time it was drawn and a black BATTERY LOW band. The e-paper keeps that
  picture after the power is gone. The thresholds are in `src/battery.h` (`BAT_LOW_MV`, `BAT_CLEAR_MV`).

Size (G474 and G473 alike, `BMS=1`, plan 144): **flash 115,880 B**, **RAM 44,700 B**, CCM as above: 3,248 B more
flash than the breakout build (the SSD1680 driver, the gauge, the layout) and 2,200 B more RAM (the larger frame
buffers).

Tests on the PC:
- `tests/test_stm32_display.py` renders the 264 x 176 screens, including both BATTERY LOW screens.
- `tests/test_stm32_battery.py` runs `src/battery.c` against a bus-level MAX17048 model (`host/battery_sim.c`): values,
  alert clearing, the warning's hysteresis, a missing gauge, bus recovery and bus time.
- `tests/test_stm32_build.py` cross-builds `BMS=1` and checks that its reset handler never touches GPIOA.

Debug over SWD: `e.st` as above, and `battery.c`'s `b.st`: reads, errors, recoveries, gauge resets, alerts, the last
STATUS, and VERSION (0 if the gauge did not answer at start-up). `b.v` holds what the screen shows.

Still to check on the first board:
- that the gauge answers (`b.st.version` not 0) and VCELL matches a meter on the cell (it reads 30-50 mV low under
  load).
- PGOOD# with USB plugged in and out.
- BATTERY LOW: the warning, and the picture the panel keeps after the cut-off.
- C/N0 with a refresh running (SPEC section 6).

## Clock plan (FW-8, FW-9)

The board runs at **144 MHz**. FW-8 in [hardware/FIRMWARE_REQUIRED.md](../../hardware/FIRMWARE_REQUIRED.md) gives the
steps from HSI16 to that clock; `src/clock_plan.h` holds two plans:

* **`CLOCK_PLAN=144` (default)**: M 2, **N 30**, R 2, **Q 6**: PFD 9.6, VCO 288, **SYSCLK = HCLK = PCLK1 = PCLK2
  144 MHz**, **USB 48 MHz from PLLQ**. It is the fastest SYSCLK whose VCO also has a 48 MHz Q with this HSE. Range 1
  normal (<= 150 MHz, no boost mode needed), 4 flash wait states (RM0440 Table 9).
* **`CLOCK_PLAN=168`**: M 2, N 35, R 2, 168 MHz in boost mode, with 8 wait states (RM0440 Table 9 needs 4; 8 is safe,
  only slower), and **USB from HSI48 trimmed by the CRS to the host's SOF** (HSI48 only while J4 has VBUS). Side
  effect: the CDC port enumerates before the FPGA clock exists and survives FPGA reconfiguration. Cost: FW-9 then
  depends on the CRS lock -- HSI48's x33 reaches the window at +0.53 %, x34 at -1.25 %, and there is no SOF before the
  host resets the port or while it is suspended (the free-running HSI48 tolerance in DS12288 was not checked). Its
  1 us switch transient (HCLK 84 MHz) has x19 = 1596.0 MHz. **Not yet tested** on the board.

Why not 168 MHz with the USB clock from the PLL: the STM32G4's PLLQ (and PLLR) divide by **2, 4, 6 or 8 only** (RM0440
RCC_PLLCFGR, PLLQ[1:0]), and 336 / 48 = 7. No VCO gives 168 MHz on R and 48 MHz on Q (168 / 48 = 3.5 = Q / R).

FW-9 (`gateware/build.py` `fw9_verdict`, carrier), every clock either plan runs, `tests/test_stm32_clock.py`:

| Clock | Plan 144 | Harmonics in 1592.4-1611.6 MHz |
|---|---|---|
| HSE (MCU_CLK_19M2) | 19.2 MHz | x83 = 1593.6 -- allowlisted (the MAX2769B reference itself) |
| PLL input (PFD) | 9.6 MHz | **x166 = 1593.6, x167 = 1603.2 -- NOT clean** (see below) |
| VCO | 288 MHz | none (x5 = 1440, x6 = 1728) |
| SYSCLK / HCLK / PCLK1 / PCLK2 | 144 MHz | none (x11 = 1584, x12 = 1728); APB prescalers /1 |
| PLLQ -> USB | 48 MHz | none (x33 = 1584, x34 = 1632) |
| switch transient (~2 us) | HCLK 72 MHz | none (x22 = 1584, x23 = 1656) |
| HSI16 | until the switch; after a CSS fall-back | x100 = 1600.000 -- only while the FPGA drives no clock |
| LSI, LSE, HSI48, PLLP, MCO, SysTick | off | -- |

**The 9.6 MHz PFD** (an internal node of the PLL) has an in-window line at **1603.2 MHz, 75 kHz from channel
k = +2** (1603.125 MHz). It cannot be avoided: the PLL input must be 2.66-16 MHz, so with a 19.2 MHz HSE every
legal M gives a PFD below 19.2 MHz, and every such frequency has a harmonic in the 19.2 MHz-wide window. M = 2
and M = 3 each put one line in the occupied span (1603.2 MHz / 1600.0 MHz, the latter inside k = -4 and k = -3);
M >= 4 put two or more. So M is 2; what the line costs in reception is **Not yet tested** (bring-up check 8).

Also: USB full speed and the SPI data lines are 12 Mb/s NRZ streams (the J4 cable radiates), broadband like the
XIP flash data lines -- the same RF gate applies. The 1 kHz FPGA poll makes the NSS interrupt periodic; the WWDG
counts PCLK1 / 4096 / 128.

## USB identity

`1209:0001`, the pid.codes **test** ID: for development only, never for a board you give away or sell. bcdDevice 0x0100,
manufacturer "GLONASS L1 receiver project", product **"GLONASS L1 receiver"**, serial number = the 96-bit UID
as 24 hex digits, self-powered, one CDC ACM port (IAD; Windows 10+ binds usbser.sys, Linux cdc_acm, no driver).
For anything else, take a PID of your own: pid.codes gives them free to open hardware; ST's `0483:5740` needs ST's
permission for a product. Set it with `make USB_VID=0x.... USB_PID=0x....` (or the defaults in `src/board.h`), and change it
in `glonass/boards.py`, `glonass/flash_update.py` and `scripts/nmea_map.py` too: the PC tools find the board by it.

## Status block (`src/status.h`)

Read it with `make status`, or in J-Link Commander with `mem32 0x20000000 1F` (the count is hex: 31 words).

| Offset | Word | Offset | Word |
|---|---|---|---|
| 0x00 | magic 0x314D4C47 "GLM1" | 0x40 | fault_pc (PC of the last HardFault / unexpected IRQ, reset after it) |
| 0x04 | version 0x00010000 | 0x44 | uptime_ms |
| 0x08 | clock_plan 144 / 168 | 0x48 | frames_tx |
| 0x0C | clock_state 1 wait HSE, 2 settle, 3 PLL lock, 4 RUN | 0x4C | frames_rx (good) |
| 0x10 | sysclk_hz | 0x50 | bad_magic |
| 0x14 | css_events (FPGA clock lost) | 0x54 | bad_crc (CRC or N > 59) |
| 0x18 | pll_timeouts | 0x58 | seq_gaps |
| 0x1C | usb_state 0 off, 1 no VBUS, 2 attached, 3 mounted, 4 open (DTR), 5 suspended | 0x5C | tx_nolink (0 on this side) |
| 0x20 | vbus | 0x60 | rx_overrun (FPGA broke flow control) |
| 0x24 | link_running | 0x64 | short_frames (NSS rose before 64 bytes) |
| 0x28 | link_up (good frame in the last 16) | 0x68 | rx_dropped_closed (port not open) |
| 0x2C | peer_rxrdy | 0x6C | tx_payload (bytes PC -> FPGA) |
| 0x30 | isr_last_cyc | 0x70 | rx_payload (bytes FPGA -> PC) |
| 0x34 | isr_max_cyc (must stay below 20 us: 2,880 at 144 MHz) | 0x74 | rx_queued |
| 0x38 | late_rearm | 0x78 | tx_queued |
| 0x3C | reset flags (RCC_CSR bits 31-25) | | |

`host/swd_dap.py` reads the block (or any memory) over SWD without J-Link's `connect`: no reset, no halt, no
DEMCR write -- the way to look at a running bridge.

## The position-solver bench (`make bench`)

`bench/nav_bench.c` is a separate image: the receiver's position solver (`firmware/lib/nav` `pvt.c` / `ephemeris.c`,
the code the position engine runs) with newlib's libm, linked with this firmware's start-up and clock code.  It runs
a test epoch (8 satellites, real broadcast ephemerides, written by `host/nav_bench.py --write-epoch`) three ways -- a cold `pvt_solve`, a warm one,
the 1 Hz steady state `pvt_solve_prop` -- and through the navigation filter (`nav_kf.c`: its start from the cold fix,
then a 1 Hz epoch as the engine runs it, on the propagators the steady solve moved on), timed with TIM2 at HCLK, and
leaves the results at 0x20000000; `host/nav_bench.py` reads them over SWD and checks every double against the host
build of the same code (for the filter: position, clock and the position covariance's trace).

```bash
.venv/Scripts/python firmware/stm32/host/nav_bench.py --write-epoch
make -C firmware/stm32 MCU=G473 bench bench-flash      # replaces the bridge
.venv/Scripts/python firmware/stm32/host/nav_bench.py
make -C firmware/stm32 MCU=G473 flash                  # the bridge back
```

With the J-Link on another host (a Raspberry Pi, say), flash `nav_bench.hex` there with JLinkExe, dump the 320-byte result block
(`savebin`, or a raw SWD read that does not halt) and compare it here with `nav_bench.py --from-bin <dump>`.

**Verified on hardware** on the first carrier board (144 MHz from the FPGA's clock): all three solutions bit-identical to
the host's; cold fix 49.3 ms, warm start 33.6 ms, 1 Hz steady state 17.9 ms; stack peak 5,380 B; 36 KB of flash.
The filter, on the same board: bit-identical; start 0.6 ms, 1 Hz epoch 28.3 ms with 8 satellites (16 scalar
updates on 8 + 10 states), on top of the 17.7 ms steady solve; stack peak 7,488 B; 47 KB of flash.  Its reported
horizontal sigma is the covariance rotated to east / north with sin / cos, which newlib and the host's CRT can round
an ulp apart, so the bench compares the trace instead.
The M4F's FPU is single precision, so the solver's doubles run in libgcc's software routines: the speed is the clock's
and the core's.  The FPGA's VexRiscv needs about 900 ms (cold) and 290 ms (warm) for the same work from the flash
(`firmware/gnss` cost model).  A cold fix stays far inside the bridge's 233 ms watchdog window.

## Bring-up checks (in order)

What the first carrier board showed is in brackets after each check (`docs/CARRIER_BRINGUP.md`, steps 9 and 10).

1. **Before the RF module** (TP11 accessible): J1 + J4 plugged, TP11 strapped high, power: the PC shows
   `0483:DF11` "STM32 BOOTLOADER" -- MCU, its supply, J4 and the USB lines work. Remove the strap.
   [**Not yet tested.**]
2. **SWD**: J-Link on J5, `make flash`; `make status`: magic, clock_state 1 (waiting for the HSE -- the FPGA has
   no CLKOUT without the RF module), sysclk 16 MHz, usb_state 0 (plan 144: no USB without the PLL).
   FW-13: EXP_PB6 / EXP_PB4 show no 5.1k to GND.
   [**Verified on hardware**: `make MCU=G473 flash` programmed and verified the blank part in 0.5 s, and `make status`
   reads while the core keeps running. The state without the FPGA's clock and the FW-13 measurement were not recorded.]
3. **RF module + an FPGA image** (self-test or receiver; both drive MCU_CLK_19M2 from CLKOUT): scope PF0 / R51 19.2
   MHz; `make status`: clock_state 4, sysclk 144000000, css_events 0; `mem32 0x40021000 1` (RCC_CR): bit 8 HSION
   and bit 10 HSIRDY **clear** (FW-8 step 5), bit 17 HSERDY / 25 PLLRDY set.
   [**Verified on hardware**: clock_state 4, sysclk 144000000, css_events 0. PF0 was not scoped and RCC_CR not read.]
4. **J4**: vbus 1, the CDC port appears as `1209:0001` "GLONASS L1 receiver", serial = UID.
   [**Verified on hardware.**]
5. **`carrier_live48_sdram_mcu`** (docs/CARRIER_BRINGUP.md step 9): link_running 1, frames_rx counting ~1000/s idle,
   bad_magic / bad_crc / short_frames 0, **isr_max_cyc < 1,440 (10 us)**, late_rearm 0. A terminal on the port:
   usb_state 4, the FPGA's `uart_status` peer_usb_up 1, NMEA on screen (the BIOS banner too if the port was open before SW1). DMAMUX request IDs 10 /
   11 (SPI1 RX / TX, RM0440 Table 91) and the SPI1 slave timing at 12 MHz are confirmed by this step.
   [**Verified on hardware**: about 1,020 frames a second each way, every error counter 0, NMEA and the BIOS banner on a
   terminal. **isr_max_cyc read 1,256 with the port closed and 1,463 (10.2 us) with it open**: inside the 20 us gap,
   just over the 1,440 this check asks for.]
6. **Port closed**: rx_dropped_closed grows, the FPGA's tx_nolink stays 0 and nothing stalls.
   [With the port closed the link kept running: usb_state 3, link_running / link_up 1. The two counters were not
   recorded: **Not yet tested**.]
7. **FPGA reprogrammed** (`scripts/carrier_load.py sram ...`): css_events + 1; the port disappears and returns.
   [The port came back after the FPGA was reloaded; css_events was not recorded: **Not yet tested**.]
8. **FW-9 on the bench**: per-channel C/N0 with the STM32 running vs held in reset (NRST low / J-Link halt in
   reset), in particular **k = +2** (the 1603.2 MHz PFD line) and k = -4 / -3 (HSI16 must be off).
   [**Not yet tested.** k = +2 has been tracked at 38 - 49 dB-Hz with the STM32 running; the comparison has not been made.]
9. Throughput: protocol commands PC -> receiver, NMEA / BIOS bursts receiver -> PC (a tool that speaks the
   binary protocol, `glonass/host_proto.py`, on the CDC port).
   [**Verified on hardware**: register reads and writes with `glonass/host_proto.py` over the port, and a 16-hour run
   in which the port was opened once and never dropped (`docs/STATUS.md`).]

## Files

| File | What |
|---|---|
| `Makefile`, `stm32g474ce.ld` | build (G474 / G473, plan 144 / 168), flash / status over SWD; memory map, `.status` first in SRAM1, `.ramfunc` in CCM |
| `src/startup.c` | vector table, Reset_Handler (FW-13 first), fault record + reset |
| `src/clock_plan.h`, `src/clock.c` | FW-8 / FW-9 plan and register words (shared with the host tests), the clock state machine, CSS |
| `src/link.c`, `src/link.h`, `src/crc8_tables.h` | the portable link logic (no hardware access; host-compiled for the tests) |
| `src/spi_link.c` | SPI1 slave + DMA + NSS interrupt |
| `src/main.c`, `src/usb_descriptors.c`, `src/tusb_config.h` | main loop, USB CDC bridge, VBUS, watchdog, status; descriptors; TinyUSB config |
| `src/board.h`, `src/status.h` | pins (from the netlist), USB identity; the status block |
| `host/stm32_host.py`, `host/link_dll.c` | host DLL (mingw) + ctypes wrapper with the model's Endpoint interface |
| `host/cosim_mculink.py` | `gateware/litex/sim_mculink.py` with its STM32 model replaced by the C module |
| `host/swd_dap.py` | memory reads over SWD without stopping the core (J-Link library, raw DP / AP) |
| `bench/nav_bench.c`, `host/nav_bench.py` | the position-solver bench and its reader / host comparison |
| `src/engine_port.c`, `src/merge.c` | the position engine on the engine channel; the USB merge of its sentences |
| `host/engine_host.py`, `host/engine_dll.c` | the engine built for the host and its co-simulation with the receiver firmware |
| `src/epd.c`, `src/display.c`, `src/epd_font.c` | the status display: the panel driver (the breakout's UC8151D, or the top board's SSD1680 with `BMS=1`), the screen, the font (generated by `tools/gen_epd_font.py`) |
| `src/battery.c` | the top board's fuel gauge and PGOOD# (`BMS=1`) |
| `host/display_preview.c`, `host/battery_sim.c`, `tools/display_png.py` | the screens drawn on the PC; `src/battery.c` against a model of the gauge; the status display guide's pictures |

Tests: `tests/test_stm32_link.py` (C vs model, lock-step), `tests/test_stm32_clock.py` (plan, FW-8, FW-9),
`tests/test_stm32_build.py` (cross-build, sizes, FW-13 order, CCM-only NSS path), `tests/test_stm32_cosim.py`
(gateware vs C; full set in the slow tier), `tests/test_fetch_stm32_deps.py`, `tests/test_engine_cosim.py` (the engine
here against the engine in the receiver firmware), `tests/test_stm32_merge.py`, `tests/test_stm32_display.py`,
`tests/test_stm32_battery.py`.

## Open risks

* The PLL input's line at 1603.2 MHz (above): not measured.
* NSS-interrupt time: `isr_max_cyc` read 1,256 cycles with the port closed and 1,463 with it open on the first board,
  against the 2,880 of the NSS gap -- over the 1,440 margin of check 5 by a little. If it gets tighter, the G4's CRC
  unit (polynomial 0x07, 8-bit) can take both CRCs (~80 cycles each instead of ~340).
* DMAMUX request IDs (10 / 11) and the RM0440 / DS12288 numbers used (PLL limits, wait states, CSS behaviour) were not
  checked against the documents a second time; checks 3 and 5 passed on the first board, which confirms the ones the
  running firmware depends on.
* No USB without MCU_CLK_19M2 in plan 144: no CDC port before the RF module is fitted and the FPGA configured, and
  none after a power-up that leaves the board without CLKOUT (seen on the first board: replug J1).
* USB_UP follows DTR: a host program that opens the port without DTR receives nothing (its bytes still go out).
