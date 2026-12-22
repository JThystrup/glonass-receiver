# Read and write registers

Ask the receiver about its state, and change its settings, over the same serial port as the NMEA.

**Status: Verified on hardware** for the protocol. On the first board, registers have been read and written over the
STM32's USB port with `glonass/host_proto.py`: `0x4F BOOT_FLAGS`, `0x43 CPU_PERMILLE`, `0x73 ENGINE` and
`0x74 ENGINE_SHADOW` read, `0x59 ALT_HOLD_CM` and `0x1F REBOOT` written (steps 7, 8 and 10 of the
[bring-up record](../CARRIER_BRINGUP.md)). The two tools on this page, `read_registers.py` and `regread.py`, are
**Not yet tested** there: nothing records a run of them. They have run against the same firmware on an earlier
development board, and the output below comes from there.

The receiver answers a small binary protocol on the serial port, mixed in with the NMEA text. It only acts on frames
that start with `A5 5A` and pass a checksum, so it can't mistake NMEA or stray bytes for a command. Reading a register
never changes anything.

## You'll need

* A running receiver, with J1 and J4 plugged in (J1 first). Its serial port is the STM32's USB port on J4: `COMx` on
  Windows, usually `/dev/ttyACM0` on Linux
* The port free: close any viewer first, because only one program can hold it
* `pyserial`, which comes with `pip install -e ".[dev]"`

## 1. Get a summary

```bash
.venv/Scripts/python examples/read_registers.py --port COMx
```

You should see something like this, from a receiver in a gap with no satellites:

```text
up 35594 s, searching, 0 satellites tracked, 2206 fixes, CPU 92.4 %
time holdover, last solution 914 s ago, uncertainty 10154 ns, PPS output off
health 0x0 (clean), MAX2769B configuration sent 23 time(s)
```

For a verdict on each hardware block, use the self-test, `scripts/board_selftest.py --port COMx --board carrier`
([host tools](../software/tools.md)).

## 2. Read a particular register

`regread.py` takes a port and any register addresses. Run it from the repository root (on a Raspberry Pi, from
`~/glonassl1`):

```bash
.venv/Scripts/python scripts/regread.py COMx 0x07 0x40 0x41 0x42 0x62
```

You should see one line per register, with the value in hexadecimal and in decimal:

```text
0x07 UPTIME_S        0x00008B0B  35595
0x40 MODE            0x00000001  1
0x41 TRACKED         0x00000000  0
0x42 FIXES           0x0000089E  2206
0x62 ?               0x000027CB  10187
```

The `?` only means `regread.py` has no name for that one. Look it up in [the register table](../firmware/registers.md):
`0x62` is `TIME_UNC_NS`, the predicted time error.

## 3. Read one from your own program

The frame format is handled by `glonass/host_proto.py`:

```python
import serial
from glonass import host_proto as HP

decoder = HP.FrameDecoder()
with serial.Serial("COMx", 115200, timeout=0.05) as port:
    port.write(HP.encode_reg_read(0x42))        # FIXES
    while True:
        for frame in decoder.feed(port.read(256)):
            if frame.type == HP.TYPE_REG_READ_REPLY:
                address, value = HP.parse_reg_read_reply(frame.payload)
                print(hex(address), value)
                raise SystemExit
```

> **Warning:** Set the baud rate and timeout once, when you open the port. Changing `port.timeout` on an open port made
> the USB serial bridge on an earlier development board drop bytes. Whether the STM32's port minds hasn't been tried, so
> keep the habit.

A complete version with a timeout: [read_registers.py](../../examples/read_registers.py).

## 4. Write one

Writes get no reply, so read the register back to check it. This sets the held height to 620 m, in centimetres above
the WGS-84 ellipsoid:

```python
import serial
from glonass import host_proto as HP

with serial.Serial("COMx", 115200, timeout=0.05) as port:
    port.write(HP.encode_reg_write(0x59, 62000))   # ALT_HOLD_CM
```

Then read `0x59` back with `regread.py`: it should show 62000. This write is **Verified on hardware**: with the
antenna by a window, the first board got its position fixes with the height set this way.

On the primary image the STM32 keeps this height, `NMEA_CFG`, `TIME_SRC_CFG`, `NAV_MODEL` and a held position you wrote. It
stores them in its flash once they have stood unchanged for 30 s. Restoring them after a power cycle is **Simulation only** so
far. Every other setting returns to its default when the firmware restarts.

## What's happening

A frame is the two bytes `A5 5A`, a type, a length, the payload and a CRC-16. On the primary image your bytes go over
USB to the STM32, which passes them unchanged to the receiver firmware in the FPGA. The firmware's main loop answers,
and it queues the reply as a whole frame between two NMEA sentences, so a viewer never sees a sentence cut in two. A
reply can wait for the firmware to finish what it is doing: the tools here wait 1.5 s, and `regread.py` asks up to
three times. The frame format, byte by byte: [Registers and binary protocol](../firmware/registers.md).

## Useful registers

| Register | Read it to... |
|---|---|
| `0x07 UPTIME_S` | see that the firmware is alive |
| `0x40 MODE`, `0x41 TRACKED`, `0x42 FIXES` | see what the receiver is doing |
| `0x43 CPU_PERMILLE` | check the CPU load. It sits near 100 % during a search, which is normal. |
| `0x44 HEALTH` | see faults latched since boot. 0 is clean. |
| `0x5F PPS_STATE`, `0x62 TIME_UNC_NS` | check the time and PPS state |
| `0x68 POS_STATE` | check the held position |
| `0x6C CH_DROPS` to `0x71 BG_LATE` | see how the satellite search is going |
| `0x72 FE_WRITES` | see how many MAX2769B configuration frames have gone out: 8 per sequence, so 8 means only the one at start-up |
| `0x73 ENGINE` | check the position engine on the STM32: bit 0 means it answers, bits 8 to 15 count the epochs it missed |
| `0x75 NAV_MODEL`, `0x76 KF_STATUS` | see the navigation filter's model and state. They need a receiver firmware that has them. The first board's is older, so they are **Not yet tested** there |
| `0x77 FE_CYCLES`, `0x78 FE_WDOG` | see how many CHIPEN cycles the no-signal rule asked for, and what the CLKOUT watchdog has done. They need the image with the watchdog, which is **Not yet tested** on hardware; without it both read 0 |

## Registers that do something

| Register | Writing it... | Careful? |
|---|---|---|
| `0x59 ALT_HOLD_CM` | sets the held height | No |
| `0x64`-`0x68 POS_*` | sets the held position. [Guide](held-position.md). | No |
| `0x5C`-`0x5E PPS_*` | changes the PPS settings. [Guide](pps-timing.md). | No |
| `0x72 FE_WRITES` | with the magic value `0x46455253`, sends the MAX2769B configuration again | No: it is harmless to a chip that kept its settings |
| `0x75 NAV_MODEL` | picks the navigation filter's model: 0 none (the snapshot solver's fixes only), 1 static (the default: the antenna doesn't move), 2 walking, 3 vehicle | A change restarts the filter |
| `0x77 FE_CYCLES` | with the magic value `0x43484950`, cycles the MAX2769B's CHIPEN. With the CLKOUT watchdog in the image, CLKOUT stops for about 14 ms, so the receiver CPU restarts and the write gets no reply. Without it, the configuration is sent again instead. **Not yet tested** on hardware | Loses satellites; the STM32 runs on its own oscillator for about 15 ms, and its USB port, clocked from the FPGA's clock, may drop for a moment |
| `0x1F REBOOT` | with the magic value `0x5245424F`, restarts the firmware. **Verified on hardware**: NMEA was back 12 s later | Loses the satellites. The settings the STM32 keeps stay, the others return to their defaults |
| `0x1E PARK` | with the magic value `0x5041524B`, stops the firmware | You shouldn't need it: the J-Link programs this board whatever the firmware is doing |

Every register: [Registers and binary protocol](../firmware/registers.md).

## If it doesn't work

| Symptom | Likely cause |
|---|---|
| `no reply`, from every register | Another program holds the port (a viewer, or the logger on a Raspberry Pi), or it is the wrong port: the FT2232H on J1 can show up as serial ports too, and the receiver isn't on those |
| The port can't be opened | Another program holds it. Close it, or [pause the logger](raspberry-pi-logger.md) |
| No serial port for the STM32 at all, DS1 dark | The board came up without its clock. Unplug J1 for a few seconds, then plug J1 and J4 in again, J1 first: [Troubleshooting](../troubleshooting.md) |
| A register reads 0 when it shouldn't | The firmware is older than the register: unknown addresses read 0 |

## Next

* [Keep accurate time with a held position](held-position.md)
* [Example scripts](../../examples/README.md)
