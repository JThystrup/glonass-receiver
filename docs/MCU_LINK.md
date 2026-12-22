# FPGA <-> STM32 link (carrier Rev D)

On the carrier the PC talks to the receiver through the STM32's USB (J4, a USB CDC serial port), not the
FT2232H FIFO, and the STM32 runs the receiver's position engine: this document is the contract between the
two sides of the SPI link that carries both.

Status: **Verified on hardware** on the first board. Both sides run there (`gateware/litex/cores/mculink.py` in
the SoC that `soc.py --board carrier --host-link mcu_spi` builds, and `firmware/stm32/`): 1,000 to 1,200 frames a
second each way when idle, no CRC errors and no sequence gaps, the console channel and the engine channel both in
use ([CARRIER_BRINGUP.md](CARRIER_BRINGUP.md), steps 7, 9 and 10). The throughput figures below are computed, not
measured, and the handling of bad frames is **Simulation only** (the testbench and tests named under "FPGA side"
and "STM32 side").

## Wiring (hardware/carrier sheet MCU, gateware/boards/carrier.lpf)

| Net | ECP5 ball | STM32 pin | Direction |
|---|---|---|---|
| MCU_SPI_NSS | D4 | PA4 (SPI1_NSS) | FPGA -> MCU |
| MCU_SPI_SCK | E4 | PA5 (SPI1_SCK) | FPGA -> MCU |
| MCU_SPI_MOSI | B3 | PA7 (SPI1_MOSI) | FPGA -> MCU |
| MCU_SPI_MISO | A4 | PA6 (SPI1_MISO) | MCU -> FPGA |
| MCU_CLK_19M2 | A3 | PF0 (RCC_OSC_IN, HSE bypass) | FPGA -> MCU |

Series resistors R51 (clock) and R52-R55 (SPI) sit on the board. The FPGA is the SPI **master**, the STM32's
SPI1 the **slave** (hardware NSS). The STM32 has no clock until the FPGA is configured (FW-8): it starts on
HSI16, switches to the HSE bypass + PLL once MCU_CLK_19M2 runs, then turns HSI16 off. The FPGA pulls MISO up,
so with no MCU (or an MCU not driving it) every byte reads 0xFF: a bad magic.

Power: every rail but `+3V3_FT` exists only while the FT2232H on **J1** is enumerated and configured by a
host, or with R8 shorted (hardware/FIRMWARE_REQUIRED.md HW-5) -- also when J4 carries all the data. A host
that suspends J1's port switches the receiver off.

## Physical layer

* SPI mode 0 (CPOL 0, CPHA 0), MSB first, 8-bit words, SCK 12 MHz (48 MHz sys / 4).
* One transaction = one **64-byte frame** with NSS low throughout; NSS high for at least 20 us between
  frames (the STM32 re-arms its DMA on the NSS rising edge).
* The FPGA runs a frame whenever it may send bytes, and otherwise every 1 ms (to collect the STM32's
  bytes): up to 59 payload bytes per direction per frame, ~59 kB/s towards the FPGA at the 1 ms poll and
  ~940 kB/s towards the MCU with frames back to back (42.7 us of clocking + 20 us gap).
* Why 12 MHz: SCK runs in a burst for every frame, also while
  the receiver samples RF, exactly like the XIP flash clock, so FW-9's flash-clock rule applies. 4 MHz puts
  its x400 / x401 harmonics on 1600.0 / 1604.0 MHz, inside the occupied GLONASS channels (1597.55 - 1605.89
  MHz), as does every SCK below about 8 MHz; 12 MHz has x133 = 1596.0 and x134 = 1608.0 MHz, 1.55 / 2.11 MHz
  clear (the same lines as the 12 MHz flash clock, `gateware/build.py` FW9_FLASH_CLOCKS). The build hands the
  SCK to the FW-9 gate (`GLONASS_MCU_SPI_SCK_HZ`), which refuses any other value. STM32G4 SPI slave: 12 MHz is
  well inside its full-duplex range; the STM32 firmware must keep MISO valid half a period after each falling
  edge (DMA from a prepared 64-byte buffer does).

## Frame (both directions, the same layout)

| Byte | MOSI (FPGA -> MCU) | MISO (MCU -> FPGA) |
|---|---|---|
| 0 | magic 0xA5 | magic 0x5A (anything else: no MCU or a misaligned frame; ignore the frame) |
| 1 | payload length N, 0..59 | payload length N, 0..59 |
| 2 | sequence number (+1 per frame sent, wraps) | sequence number (+1 per frame sent, wraps) |
| 3 | flags: bit 0 RXRDY, bit 2 ENGINE, bit 3 ERXRDY | flags: bit 0 RXRDY, bit 1 USB_UP (a host has the CDC port open), bit 2 ENGINE, bit 3 ERXRDY |
| 4..62 | payload (N bytes valid, the rest 0) | payload (N bytes valid, the rest 0) |
| 63 | CRC-8 (polynomial 0x07, init 0x00) over bytes 0..62 | CRC-8 over bytes 0..62 |

CRC-8 here is the plain MSB-first CRC with no reflection and no final XOR ("CRC-8/SMBUS": the check value of
"123456789" is 0xF4; a frame's CRC over all 64 bytes is 0).

Rules:
* A side sends payload only while the other side's last RXRDY was 1 (flow control); otherwise N = 0.
  "Last" means the last **good** frame's: after a dropped frame the receiver treats the peer's RXRDY as 0 until
  the next good frame.
* **RXRDY = 1 promises room for two frames' payload, 2 x 59 = 118 bytes**, and not only for one. Both
  sides prepare their frame before the exchange, so the payload the peer sends in this very exchange
  was decided on the RXRDY of the previous one, and the next exchange may bring 59 more. The FPGA computes it
  from its 128-byte receive FIFO at the frame start; the STM32 must do the same with its own buffer.
* A frame whose magic or CRC is wrong, or whose N is above 59, is dropped whole and counted (no
  retransmission: NMEA tolerates a lost line, the binary host protocol has its own CRC-16 and the host retries).
* A gap in the received sequence numbers is counted (lost frames).
* **Link down**: after 16 frames in a row without a good frame (no MCU, MCU firmware not
  running, a broken wire), the FPGA sends its payload without waiting for RXRDY -- as a UART does with nothing
  on the line -- so the CPU (the BIOS console, the receiver's output) never stalls on a missing MCU; the bytes are
  counted (`tx_nolink`). The first good frame restores flow control. At 1 ms polls a missing MCU is noticed
  after 16 ms.
* **The STM32 keeps RXRDY = 1 while no host has the CDC port open** and drops what it cannot
  forward, so a closed port does not stall the FPGA either; it reports the port state in USB_UP.
* The payload is the same byte stream the test-point UART carries: NMEA sentences and binary protocol
  frames (`firmware/gnss/proto.h`) towards the PC, binary protocol frames from the PC -- and, since the link is
  the SoC's "uart", the LiteX BIOS console too (boot banner, memtest). The STM32 forwards it unchanged between
  the SPI link and the USB CDC port.

## Two channels

The position engine runs on the STM32: the FPGA keeps tracking, the strings and the measurements, and the STM32
solves and writes the position sentences. Its messages need a way of their own: the
console stream is the BIOS's and the PC's, and its closed-port rule drops bytes. So the frames carry two channels:

* **CONSOLE**: the byte stream above, unchanged (rules, USB-closed rule, link-down rule).
* **ENGINE**: messages between the receiver firmware and the STM32's position engine (their format:
  `firmware/lib/engine/engine_msg.h`; an epoch is EPOCH -> REQ -> VERDICT -> OUT). After each OUT the engine
  sends KF (`EM_E_KF`, 0x84: NAV_MODEL and KF_STATUS of its navigation filter), and the receiver forwards register
  NAV_MODEL as CFG id 0x75. Either side skips a message or CFG id it does not know (an older FPGA firmware
  ignores KF; an older STM32 counts the CFG as a bad message and goes on), so the two can be updated one at a
  time.
* **Restarts.** The two sides restart apart, and each says HELLO when it starts. After the engine's HELLO the
  receiver sends everything the engine keeps again: RESET, the settings as CFG, every channel's ephemeris. A
  receiver that has just started says HELLO with role 2: an engine that ran on answers with the settings it
  holds (`EM_E_CFG`, 0x85: NMEA_CFG, ALT_HOLD, TIME_SRC_CFG, NAV_MODEL), then with its own HELLO, and the
  receiver's registers take those values, except one written since its start. So a setting outlives a restart
  of either side alone. An engine that has had no settings yet answers with its HELLO alone. Protocol version 2;
  a version 1 engine answers role 2 with its HELLO alone and gets the receiver's boot values.

Rules:
* A frame carries one channel's payload; flag bit 2 **ENGINE** says which (0 console, 1 engine).
* Bit 3 **ERXRDY** is the engine channel's RXRDY, with the same rule: room for 118 bytes, the last good frame's
  value counts, and a dropped frame clears it until the next good one.
* The link-down rule applies to both channels.
* The engine channel runs whether or not a PC has the port open: the STM32 never drops it for USB.
* With both channels waiting and allowed, the frames alternate between them, so neither starves.
* The receiver keeps its engine messages in a 2 KiB queue until the link takes them, and never drops an ephemeris:
  a channel's EPH goes as soon as the queue has room and always before the next EPOCH (they come in bursts -- every
  channel decodes its frame at the same GLONASS string boundary, 160 bytes each). An EPOCH waits for room, at most
  1.5 s; then the epoch ends without a fix, as when the engine does not answer. `firmware/gnss/fix.c`
  `eng_eph_flush`; tests/test_engine_cosim.py runs it behind a link eight times slower than the real one with a
  512-byte queue.
* A v1 side never sets bits 2-3: its peer sees ERXRDY 0 and never sends it engine payload, and the console works as
  before. A v2 side therefore talks to a v1 side exactly as v1 did.

## Reset request

The STM32 can reset the FPGA's SoC, so the host can always get back to the BIOS whatever the receiver firmware is doing
(a firmware that hangs, or one that does not start: `scripts/carrier_update.py recover`).

* The **reset frame** is an MCU -> FPGA frame with flag bit 4 **RESET** (0x10), no payload (N = 0) and the bytes
  `"BOOT"` (42 4F 4F 54) at offsets 4..7. The rest is as any frame: magic, sequence number, the other flags, zeros,
  the CRC.
* The FPGA acts only on a **good** frame with all three: the flag, N = 0 and the word. The flag with payload, the flag
  with another word, or a bad CRC resets nothing. It then pulses `reset_req` for one clock: the same SoC reset as
  register `0x1F REBOOT` and the BIOS's `reboot` (the PLL keeps running, so the STM32's HSE does too). The BIOS
  starts again, with its serial-boot window.
* The STM32 sends one reset frame when its USB host sends a **break** (CDC `SEND_BREAK`, pyserial `send_break()`).
  The console bytes waiting to go out wait for the next frame. A break that arrives while the link is stopped (no FPGA
  clock) is dropped when the link starts again, not sent late: the host sends another.
* A side that predates it never sets the flag, and an FPGA that predates it ignores the flag (a frame without payload
  changes nothing else), so either side can be updated first.

Checked by `gateware/litex/sim_mculink.py` scenario `reset_request` (one pulse from the real frame, none from three
near misses), `tests/test_stm32_link.py` (the C frame byte-identical to the model's) and `glonass/mcu_link.py`
(`Endpoint.request_fpga_reset`, `resets_seen`). **Simulation only.**

## FPGA side

`gateware/litex/cores/mculink.py` `MCULink`, built by `soc.py --board carrier --host-link mcu_spi` as the
SoC's `uart`: the same CSR location and interrupt (0) as the LiteX UART and its register set and semantics
(rxtx, txfull, rxempty, ev_status / ev_pending / ev_enable with level events tx = TX FIFO not full and rx = RX
FIFO not empty, the RX byte popped by writing ev_pending bit 1, txempty, rxfull), so the LiteX BIOS and
`firmware/gnss/hal_litex.c` use it unchanged. `txempty` is 1 only when every byte has left the FPGA (TX FIFO empty
and no payload in the frame on the wire), so the firmware's drain-before-reboot logic stays right. Then, in the
same CSR bank: `frames_tx`, `frames_rx` (good), `bad_magic`, `bad_crc` (a wrong CRC or N above 59), `seq_gaps`,
`tx_nolink`, `rx_overrun` (bytes dropped because the MCU broke flow control) -- 32-bit, wrapping -- and `status`
(link_up, peer_rxrdy, peer_usb_up, rxrdy). Buffers: TX FIFO 64 bytes (--uart-fifo-depth), RX FIFO 128 bytes; a
received frame reaches the RX FIFO only after its CRC check. MISO passes a 2-FF synchronizer and is sampled at
the end of the SCK high phase (half a period after the MCU set it). The engine channel has FIFOs and registers of
its own behind those: `eng_rxtx` (write a byte to send, read the oldest byte received), `eng_rxpop` (drop that byte)
and `eng_status` (txfull, rxempty, peer_erxrdy, erxrdy), with a 128-byte TX and a 256-byte RX FIFO. The primary image
(`carrier_live48_sdram_mcu`) uses this link; `--host-link mcu_spi` builds end in `_mcu`. The images without it keep the
test-point UART, a console that needs no STM32 firmware.

Checked by `gateware/litex/sim_mculink.py` (an STM32 slave model on `glonass/mcu_link.py`; both directions,
flow control both ways, a bad CRC, a missing MCU, the real 12 MHz timing; the gateware's counters and every
frame decision compared with the model) and `tests/test_mculink_gateware.py`, `tests/test_mcu_link.py`.

## STM32 side

`firmware/stm32/` (README there: build, flash, bring-up checks, status block). Main loop without an RTOS or a
periodic tick; register-level C on CMSIS, TinyUSB 0.21.0 for the CDC port.

* **Reset**: FW-13 first in `Reset_Handler` (PWR_CR3.UCPD_DBDIS, before the C runtime), then FW-8: HSI16, HSE
  bypass on PF0, wait for MCU_CLK_19M2 (an absent HSE is not a fault), PLL, switch, **HSI16 off**; the clock
  security system then catches a lost HSE (FPGA reconfiguration): back to HSI16, link and USB stopped, the
  sequence repeated. **Clock plan** (`firmware/stm32/README.md`, "Clock plan"): the default, `CLOCK_PLAN=144`, is
  M 2 / N 30 / R 2 / Q 6 = SYSCLK 144 MHz, with USB's 48 MHz from PLLQ, in range 1 normal mode. 168 MHz and 48 MHz from
  PLLQ can't both hold on the STM32G4 (PLLQ divides by 2, 4, 6 or 8 only, and 336 / 48 = 7), so `CLOCK_PLAN=168` takes USB
  from HSI48 with the CRS. FW-9: every clock is clean except the PLL's 9.6 MHz PFD (x167 = 1603.2 MHz), which no M avoids.
  Its effect is still to be measured.
* **Link**: SPI1 slave (hardware NSS on PA4, AF5), DMA1 channels 1 / 2 (DMAMUX SPI1_RX / SPI1_TX) on 64-byte
  buffers. The **NSS rising edge** (EXTI4, the highest priority, code and CRC tables in CCM SRAM) takes the frame
  just received, **then** builds the next MISO frame (so its payload obeys the RXRDY the FPGA has just sent) and
  re-arms SPI1 through an RCC reset (empty FIFOs: a short frame never shifts the next one) -- all within the 20 us
  NSS gap (estimated ~8 us for full payloads both ways at 144 MHz; the status block records the worst case, which
  on the first board read 1,256 cycles = 8.7 us with the USB port closed and 1,463 cycles = 10.2 us with it open). A
  frame cut short by NSS is dropped and counted (`short_frames`) and clears the peer's RXRDY like a bad frame.
* **Flow control and queues**: 4 KiB each way; RXRDY = 1 while 118 bytes are free in the FPGA -> USB queue. USB ->
  FPGA bytes stay in TinyUSB's FIFO while the link queue is full (the OUT endpoint NAKs the host: no loss).
* **USB_UP** = configured, not suspended and DTR set (the port is open). While it is 0, RXRDY stays 1 and the
  FPGA's payload is dropped (`rx_dropped_closed`); closing the port flushes the queue. Host -> FPGA bytes are
  forwarded with or without DTR. The D+ pull-up is on only while J4 has VBUS (PA8, R59 / R60).
* **Logic** in `src/link.c` (no hardware access; the C form of `Endpoint(fpga=False)` plus the USB-closed rule),
  host-compiled by the tests: `tests/test_stm32_link.py` (lock-step with the model: every MISO frame
  byte-identical, every counter equal, under random traffic, corruption and readers), `tests/test_stm32_cosim.py`
  (`gateware/litex/sim_mculink.py` with its STM32 model replaced by the C module: the real gateware against the real
  MCU code), `tests/test_stm32_clock.py`, `tests/test_stm32_build.py`.
* **USB identity -- project decision**: `1209:0001` (pid.codes test PID) until the project has a PID of its own;
  product "GLONASS L1 receiver", serial number = the device UID.
* Flashed over SWD (J5) with the J-Link (`make -C firmware/stm32 flash`), or USB DFU via the ROM bootloader (BOOT0
  strap TP11, before the RF module is fitted).

## Reference model

`glonass/mcu_link.py` (frame encode / decode, CRC-8, flow control, the link-down rule) is the executable form
of this document; the gateware testbench and the STM32 firmware's host-compiled tests check against it.
