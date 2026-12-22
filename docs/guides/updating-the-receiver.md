# Update the receiver over USB

Install a new receiver firmware on the carrier from the computer its USB port is plugged into, with no probe on the
JTAG header, and get back to a working firmware if the new one does not start.

**Status:** **Simulation only.** The update service, the tool and the reset request have run against the firmware's
host model, the RISC-V image on the SoC model and the gateware simulation, not on a board yet. The first board's STM32
has its part of it. Its FPGA runs a SoC without the flash master, and needs one install over J2 first (below). See
[Status](../STATUS.md).

## You'll need

* The carrier on USB (J4) of a Linux or Windows computer with this repository and `pyserial` (on Debian:
  `python3-serial`). On a Raspberry Pi the port is usually `/dev/ttyACM0`.
* A `gnss.bin` built against the SoC the board runs, with the `gnss.bin.soc` file the build writes next to it.
* Nothing else holding the port. Stop the logger or the map viewer first: on Linux the tool refuses a port another
  program has open.

## Before the first update: the install over J2

The update path needs three things on the board, and the first two come in one image written over JTAG:

| What | Built by | Where it lives |
|---|---|---|
| A flash master beside the SoC's memory-mapped flash | `gateware/litex/soc.py --board carrier --main-ram sdram` (on by default; `--no-flash-master` leaves it out) | bitstream |
| The update service, frame `0x30` ([update.h](../../firmware/gnss/update.h)) | `make -C firmware/gnss HARNESS=0 ENGINE=mcu` against that SoC | firmware slot |
| The reset request: a USB break resets the FPGA's CPU ([MCU_LINK.md](../MCU_LINK.md#reset-request)) | the same SoC build, and the STM32 firmware from `firmware/stm32` | bitstream, STM32 flash |

Build and write them as in [CARRIER_BRINGUP.md](../CARRIER_BRINGUP.md) step 8, with the J-Link on J2:

```bash
.venv/Scripts/python gateware/litex/soc.py --board carrier --target live --main-ram sdram --host-link mcu_spi --build --xip-sram-size 0xC000 --output-dir <build-root>/carrier_live48_sdram_mcu_ota
make -C firmware/gnss BUILD_DIR=<build-root>/carrier_live48_sdram_mcu_ota HARNESS=0 ENGINE=mcu OUT=<build-root>/carrier_gnss_live48_sdram_mcu_ota
.venv/Scripts/python scripts/carrier_load.py --backend segger flash --soc <build-root>/carrier_live48_sdram_mcu_ota --fw <build-root>/carrier_gnss_live48_sdram_mcu_ota/gnss.bin
```

After that, every firmware built against the same SoC can go in over USB.

## 1. Check that the board offers the service

```bash
python3 scripts/carrier_update.py --port /dev/ttyACM0 info
```

You should see the firmware's ID, its BUILD_ID (which SoC it was built for), the update service's flash map and the
image the BIOS booted. This is the tool's output against the firmware's host model:

```
ID        GLONASS-L1 carrier fw v3.0 GNSS live
BUILD_ID  0x484F5354
uptime    0 s
service   v1, JEDEC EF4015, flash 2048 KiB, chunk 256 B, open -, idle
  firmware  0x0D0000 + 0x040000
  staging   0x110000 + 0x0F0000
  gateware  0x000000 + 0x0D0000
booted    88000 B, CRC 0x5CFBB26E
status    last OK, pages written 0, blocks erased 0
```

A firmware older than the service does not answer it: `info` then says the board needs the install over J2.

## 2. Try it without writing

```bash
python3 scripts/carrier_update.py --port /dev/ttyACM0 --dry-run firmware gnss.bin
```

The tool checks that `gnss.bin.soc` names the SoC the board runs, reads the slot's current image back (checked against
its own CRC) and keeps it in `ota_backups/` with a `.json` naming the board's BUILD_ID, then stops:

```
board: 'GLONASS-L1 carrier fw v3.0 GNSS live', BUILD_ID 0x484F5354, uptime 0 s
reading the slot back ...
  backup read: 88000/88000 (100 %)
backup of the current slot: ota_backups/fw_slot_<time>_484f5354_5cfbb26e.img (88008 B, CRC 0x5CFBB26E, BUILD_ID 0x484F5354)
dry run: would stage 92888 B (CRC 0x45B51619) at 0x110000, have the receiver copy it into the slot at 0x0D0000 and reboot
```

## 3. Install it

```bash
python3 scripts/carrier_update.py --port /dev/ttyACM0 firmware gnss.bin
```

1. The tool keeps the backup and writes the new image into the staging area. It asks the receiver for the CRC of what
   it wrote there.
2. The receiver copies staging into the slot by itself and compares the two. The slot is invalid only during that
   copy, about a second, whatever the USB link does meanwhile.
3. The tool closes the slot. The receiver checks it the way the BIOS will.
4. The tool reboots. The new firmware must answer with the same BUILD_ID and a fresh uptime, and must report the new
   image as the one the BIOS booted. The tool then watches it run and send NMEA for 20 s.

The receiver keeps tracking the whole time: the running firmware lives in the SDRAM, and the slot is read only when the
BIOS starts. If the copy fails, it is retried, and then the backup goes back the same way.

> **Warning:** if neither works, the tool prints `Do NOT power-cycle` with the next commands. The receiver keeps
> running, and it refuses register `0x1F` REBOOT and its own CHIPEN cycle until the slot is valid again, so nothing it
> controls boots the broken slot. A power cut would.

## 4. If the new firmware does not start

```bash
python3 scripts/carrier_update.py --port /dev/ttyACM0 recover ota_backups/fw_slot_<time>_484f5354_5cfbb26e.img
```

`recover` sends a USB break, and the STM32 turns it into the link's reset frame, so the FPGA's CPU restarts.

1. The tool stops the BIOS at its console.
2. It loads the image into the SDRAM with the console's `serialboot`.
3. The BIOS's own `crc` command must match the image's CRC before the tool types `boot`.
4. Once the image answers, the tool writes it into the slot as in step 3.

On a board without the reset request, use `--trigger none` and power-cycle the board within `--wait` seconds.

## What's happening

* The flash holds the bitstream, the BIOS, the firmware slot and a staging area. The service erases and programs only
  inside the region that is open, and only after the host sent that region's key. It reads anywhere. It talks only to
  the board's own part (a Winbond of the board's capacity), and checks every write-enable.
* Every write is read back. A whole image is proved with a CRC-32 the receiver computes over the flash.
* Requests go one at a time, matched to their replies, and each one is safe to send again after a lost reply. BIOS
  text in the replies means the CPU restarted. The tool then stops sending, because a `Q` or an ESC in its frames would
  cancel the BIOS's boot.
* Closing the slot pauses the receiver's main loop for about 0.1 s while it checks the whole image.
* `gateware` replaces the bitstream and the BIOS, after `carrier_load.py`'s own checks of the build. It stages them with
  the firmware, proves them, and then the receiver copies them over by itself. The board runs them from its next
  power-up, and until then refuses every reset it controls.

> **Warning:** a power cut during that copy, or a bitstream that does not work, leaves a board that only J2 brings
> back. The tool refuses unless you add `--i-can-reach-j2`.

> **Note:** with the flash master in the SoC, the BIOS console also offers its own flash commands
> (`flash_erase_range`, `flash_write`), including over the STM32's port. `recover` uses only `serialboot`, `crc` and
> `boot`.

## If it doesn't work

| Symptom | Cause | Fix |
|---|---|---|
| `is open in another process` | the logger or the monitor has the port | stop it, update, start it again |
| `does not answer the update service` | firmware older than the service | the install over J2 |
| `has no flash master` | a SoC built `--no-flash-master`, a harness build, or a flash that does not answer as the board's part | the install over J2 |
| `would not start on this SoC` | `gnss.bin` was built against another SoC build | build it against the SoC the board runs |
| `holds resets ... not rebooting` | a slot left invalid or open by an earlier session | `restore` a backup, or `firmware` again |
| `no BIOS console` after `recover` | the board's gateware has no reset request | `--trigger none` and a power cycle |

## Next

* [Every tool](../software/tools.md)
* [Log and monitor it from a Raspberry Pi](raspberry-pi-logger.md)
* [The FPGA-STM32 link](../MCU_LINK.md)

Source of truth: [update.h](../../firmware/gnss/update.h), [carrier_update.py](../../scripts/carrier_update.py),
[flash_update.py](../../glonass/flash_update.py), [mculink.py](../../gateware/litex/cores/mculink.py).
