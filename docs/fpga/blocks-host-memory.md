# FPGA blocks: CPU, memory and host link

How the SoC runs its code and keeps its data, and how it talks to a PC: the CPU and the SPI flash it boots from, the SDRAM it runs
from, the STM32 link, and the test-point UART. For each: what it does, why, its interface and its status.

> **Note:** On the first carrier board the CPU boots from the flash, the SDRAM passes its memory test and the STM32 link runs without
> errors (**Verified on hardware**). The test-point UART and the XIP image have not run on a board (**Not yet tested**). Each block's
> status is at the end of its section; [Status](../STATUS.md) has the overview.

The sample path is on [blocks](blocks.md) and [processing blocks](blocks-processing.md). Addresses are in the
[memory map](memory-map.md).

## CPU and SPI flash

**What.** A VexRiscv soft CPU (RISC-V RV32IM, the LiteX `standard` variant, 4 KiB instruction cache and 4 KiB data cache with
32-byte lines) at 48 MHz. The LiteX BIOS lives in the SPI flash and runs from it. In the primary image the BIOS then copies the firmware into the
SDRAM; in the XIP fallback image the firmware also *executes in place* from the flash, reading instructions straight out of the flash chip through a
memory-mapped controller.

**How.** Power-on of the primary (SDRAM) image goes like this:

1. The ECP5 loads its bitstream from flash offset 0, with a 38.8 MHz configuration clock.
2. The CPU resets into the BIOS at `0x020C_0000`, inside the flash window.
3. The BIOS runs the SDRAM start-up and tests the first 2 MiB of the SDRAM ([SDRAM](#sdram)).
4. The BIOS checks the firmware image at `0x020D_0000` (a header of length and CRC-32, then the image), copies it to `0x4000_0000` and jumps there.
5. The firmware runs from SDRAM through an 8 KiB L2 cache. Its data, stack and the time-critical code (the interrupt path of the 1 kHz tracking,
   linked into `.ramtext`) are in the block RAM `sram`, 48 KiB.

The XIP image skips the SDRAM: step 4 is a jump to `0x020D_0008`, and the firmware's code stays in the flash.

| | |
|---|---|
| Flash chip | W25Q16RV, 2 MiB, on the FPGA's configuration pins |
| Read mode | dual: command `0x3B`, 8 dummy clocks, data on IO0 and IO1 (IO2 and IO3 are not wired) |
| Clock | 24 MHz (`sys / 2`) in bursts; the ROM-BIOS image `carrier_bram` uses 12 MHz |
| Writes | over JTAG with `scripts/carrier_load.py`, which writes the four regions of the layout in the [memory map](memory-map.md) |
| Cost of an instruction-cache miss | SDRAM image: 16 to 53 `sys` cycles in the L2 simulation below. XIP image: about 377, from 168 flash clocks per 32-byte refill (a calculation, in [CARRIER_BRINGUP.md](../CARRIER_BRINGUP.md) "CPU budget") |

> **Warning:** An execute-in-place SoC has no flash *master*, the register path that sends erase and program commands: the CPU
> is fetching from the flash all the time, and a command would collide with the fetches. Never write the flash from a running
> XIP image. Write it over JTAG, as the programming tool does.

**Status.** **Verified on hardware** on the first board: the FPGA loads its bitstream from the flash after a power cycle
([step 5](../CARRIER_BRINGUP.md#5-the-flash-path)), and the primary image boots as listed above: the BIOS from the flash, the memory test, the
firmware copied into the SDRAM, `Liftoff!`, then NMEA once a second ([step 8](../CARRIER_BRINGUP.md#8-the-receiver-the-sdram-image-first)).
The flash chip answers with the JEDEC ID `EF 40 15`. After the firmware's `REBOOT` the receiver is back at NMEA within 12 s
([step 7](../CARRIER_BRINGUP.md#7-the-rom-bios-self-test-soc-uart-max2769b-configuration)).

The XIP image, whose firmware executes from the flash, is **Simulation only**: it boots and runs in a model of the SoC
(`firmware/gnss/host/gnss_soc_sim.py carrier`) and is **Not yet tested** on the board. The cache-miss costs in the table are simulation and
calculation, not measurements.

## SDRAM

**What.** A 32 MiB external memory on the CPU bus: a Winbond W9825G6KB-6 on LiteDRAM at 48 MHz, CAS latency 2, with an 8 KiB L2 cache. Main RAM is at
`0x4000_0000`. The capture buffer is the 28 MiB from `0x4040_0000`, written by a DMA on LiteDRAM's native port.

**Why.** Running from the dual-read flash costs too much CPU time: in the model of the SoC the XIP image does not keep up with a fix every second, and the SDRAM image does
with 6 to 8 channels ([CARRIER_BRINGUP.md](../CARRIER_BRINGUP.md) "CPU budget"). So the SDRAM image keeps its code in SDRAM: a cache refill costs a fraction of
the flash's, and the flash is read only at boot.

**How.** The controller starts under software control with the data masks (`DQM`) held high, so nothing reaches the chip until the BIOS has run the start-up
(FW-12: CKE high and at least 200 microseconds of NOP, PRECHARGE ALL, 8 AUTO REFRESH, MODE REGISTER SET). The SDRAM clock is the PLL's `CLKOS2` at 90 degrees, a
phase chosen from the datasheet timing. The memory test passes at it on the first board, so the sweep images for 45 and 135 degrees have not been
needed ([CARRIER_BRINGUP.md](../CARRIER_BRINGUP.md), step 8b). Build option: `--sdram-phase`.

Real output of the simulation of the SDRAM path (`gateware/litex/sim_sdram.py`, run with the LiteX venv: controller timings, refresh, and the
cost of one cache-line refill from the CPU's side):

```text
sim_sdram: controller timings (clocks): tRP 1, tRCD 1, tWR 2, tWTR 2, tREFI 375, tRFC 3, tCCD 1, tRRD 2, tRC 3, tRAS 3
sim_sdram: 5 AUTO REFRESH, last intervals [375, 375, 375] clocks
sim_sdram: 32-byte line refill, l2_miss_row_open: 50 sys cycles
sim_sdram: 32-byte line refill, l2_hit: 16 sys cycles
sim_sdram: 32-byte line refill, l2_miss_row_change: 53 sys cycles
sim_sdram: PASS
```

**Status.** **Verified on hardware** on the first board ([step 8](../CARRIER_BRINGUP.md#8-the-receiver-the-sdram-image-first)): the BIOS
reported `SDRAM: 32.0MiB 16-bit @ 48MT/s (CL-2 CWL-2)` and `Memtest OK` at the default 90-degree phase, with 14.6 MiB/s writing and 21.3 MiB/s
reading, and the firmware runs from the SDRAM. The BIOS tests the first 2 MiB at every boot; a test of all 32 MiB is not recorded, and the 45 and
135 degree images are **Not yet tested**. The controller timings and refill costs above are **Simulation only**.

## STM32 link

**What.** The PC does not talk to the FPGA directly: the FPGA talks to the board's STM32 over SPI. The link carries two channels. The *console*
channel is the byte stream the PC sees: the STM32 forwards it unchanged to and from its USB port. The *engine* channel carries the messages
between the receiver firmware and the position engine, which runs on the STM32. In `--host-link mcu_spi` builds `cores/mculink.py` is the SoC's
`uart`, at the same CSR address and interrupt as the LiteX UART, so the BIOS and the firmware use the console channel unchanged. The contract
between the two sides is [MCU_LINK.md](../MCU_LINK.md); the STM32 side is on [STM32 firmware](../firmware/stm32.md). The design's part is an
STM32G474; the first board carries the pin-compatible STM32G473.

**How.** The FPGA is the SPI master, mode 0, at 12 MHz (`sys / 4`), and every exchange is one 64-byte frame:

| Byte | Content |
|---|---|
| 0 | magic: `0xA5` towards the STM32, `0x5A` back |
| 1 | payload length, 0 to 59 |
| 2 | sequence number |
| 3 | flags: bit 0 RXRDY (console flow control), bit 1 USB_UP (from the STM32: the host has the port open), bit 2 ENGINE (the payload is the engine channel's), bit 3 ERXRDY (engine flow control) |
| 4 to 62 | payload, of one channel |
| 63 | CRC-8 (polynomial 0x07) over bytes 0 to 62 |

A side sends console payload only while the other side's last good frame said RXRDY. RXRDY promises room for two frames (118 bytes). The
engine channel has its own FIFOs and its own flow control, ERXRDY, with the same rule; when both channels have bytes to send, the frames
alternate between them. A frame with a bad magic, CRC or length is dropped whole and counted. After 16 frames in a row without a good one, the
link counts as down and the FPGA sends without flow control, so the CPU never stalls on a missing STM32. Frames run at least every 1 ms.

The registers after the UART's own: the 32-bit wrapping counters `frames_tx`, `frames_rx`, `bad_magic`, `bad_crc`, `seq_gaps`, `tx_nolink` and
`rx_overrun`; `status` (`link_up`, `peer_rxrdy`, `peer_usb_up`, `rxrdy`); and for the engine channel `eng_rxtx` (write a byte to send, read the
oldest byte received), `eng_rxpop` (a write drops that byte) and `eng_status` (`txfull`, `rxempty`, `peer_erxrdy`, `erxrdy`). The pins: ball D4
NSS, E4 SCK, B3 MOSI, A4 MISO, and A3 for the STM32's clock input.

Real output of the gateware testbench against the reference model (`gateware/litex/sim_mculink.py`, LiteX venv, 9 minutes in the run shown;
three of its eight scenarios are shown, the others pass the same way):

```text
sim_mculink: bad_crc: 8 frames, 21332 clocks, 43 s; frames_tx 8, frames_rx 7, bad_magic 0, bad_crc 1, seq_gaps 1, tx_nolink 0, rx_overrun 0, link_up 1, peer_rxrdy 1, peer_usb_up 1, peer_erxrdy 1
sim_mculink: no_mcu: 10 frames, 24867 clocks, 51 s; frames_tx 10, frames_rx 0, bad_magic 10, bad_crc 0, seq_gaps 0, tx_nolink 252, rx_overrun 0, link_up 0, peer_rxrdy 0, peer_usb_up 0, peer_erxrdy 0
sim_mculink: engine_both_ways: 15 frames, 34843 clocks, 80 s; frames_tx 15, frames_rx 15, bad_magic 0, bad_crc 0, seq_gaps 0, tx_nolink 0, rx_overrun 0, link_up 1, peer_rxrdy 1, peer_usb_up 1, peer_erxrdy 1
sim_mculink: PASS
```

**Status.** **Verified on hardware** on the first board. With the ROM-BIOS image the link ran about 1,200 frames a second each way with no CRC
error and no sequence gap; it counts 2 bad-magic frames at every start, then none
([step 7](../CARRIER_BRINGUP.md#7-the-rom-bios-self-test-soc-uart-max2769b-configuration)). With the primary image it ran about 1,020 frames a
second each way with no bad magic, bad CRC or sequence gap, with the PC's port open or closed
([step 9](../CARRIER_BRINGUP.md#9-the-stm32-link-image-the-end-state)). The engine channel carried every epoch's messages to the position engine
and back ([step 10](../CARRIER_BRINGUP.md#10-the-position-engine-on-the-stm32)). The agreement of both sides with the reference model is
**Simulation only**.

## UART

**What.** A serial console on test points: the BIOS console and, in the images without the STM32 link, the receiver's NMEA text and binary register protocol
([firmware registers](../firmware/registers.md)).

**How.** The LiteX UART, interrupt line 0, transmit on TP6 (ball D5) and receive on TP7 (ball E5, with a pull-up in the SoC so an unconnected line idles high). It
runs at 115,200 baud for the BIOS and the firmware alike. Its baud rate is a run-time register (`uart_phy_tuning_word`). Connect a 3.3 V USB-serial adapter to TP6, TP7 and a
ground ([carrier](../hardware/carrier.md)). `carrier_live48_sdram_mcu` has no UART: its `uart` page is the STM32 link.

**Status.** **Not yet tested** on a board: no USB-serial adapter has been connected to TP6 and TP7, and the first board's console has always been
the STM32's USB port. In the model of the SoC the image with this UART boots and prints its NMEA through it (**Simulation only**). The two test
points themselves are **Verified on hardware** as outputs: the self-test image's square waves were measured on them
([steps 4](../CARRIER_BRINGUP.md#4-sram-load-of-the-self-test-no-rf-module) and [6](../CARRIER_BRINGUP.md#6-rf-module-and-clkout-on-a7)).

## Source of truth

`gateware/litex/soc.py`, `gateware/litex/memmap.py`, `gateware/litex/cores/{mculink,sdram,crg}.py`, `glonass/boards.py`,
`firmware/gnss/linker_sdram.ld`, [MCU_LINK.md](../MCU_LINK.md), `docs/CARRIER_BRINGUP.md` (what the first board showed), and the
simulation output shown.

## Next

* [Memory map](memory-map.md): regions, CSR pages and the flash layout.
* [Simulation](simulation.md): run these simulations yourself.
* [Hardware: carrier](../hardware/carrier.md).
