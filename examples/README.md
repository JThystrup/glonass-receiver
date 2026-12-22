# Examples

Short, self-contained Python scripts that talk to the receiver. Read them, copy them, change them. They need `pyserial` and `numpy`,
which `pip install -e ".[dev]"` installs. `read_nmea.py --file` needs nothing at all.

| Example | What it shows | Hardware? |
|---|---|---|
| [read_nmea.py](read_nmea.py) | Parse the NMEA stream: position, fix quality, satellites and their signal strength | Optional: [sample.nmea](sample.nmea) is a simulated stream in a file |
| [read_registers.py](read_registers.py) | Use the binary protocol to ask the receiver how it's doing | Receiver |
| [set_held_position.py](set_held_position.py) | Write registers: tell the receiver where its antenna is | Receiver |
| [run_firmware_on_pc.py](run_firmware_on_pc.py) | Run the real firmware against a simulated sky, and grade its fixes | None. Needs the mingw-w64 compiler. |

## Try one now

```bash
.venv/Scripts/python examples/read_nmea.py --file examples/sample.nmea
```

You should see output like this (the first lines, then the first fix). The stream is simulated, placed in Wettzell,
Germany:

```text
12:00:00  no fix
  slot 1: 20 dB-Hz, slot 4: 20 dB-Hz, slot 7: 20 dB-Hz, slot 13: 20 dB-Hz
  slot 14: 20 dB-Hz, slot 16: 20 dB-Hz, slot 21: 20 dB-Hz, slot 22: 20 dB-Hz
  slot 24: 20 dB-Hz
...
12:00:05  49.14425, 12.87891  height 615.6 m  9 satellites  HDOP 0.9
  slot 1: 42 dB-Hz, slot 4: 39 dB-Hz, slot 7: 38 dB-Hz, slot 13: 44 dB-Hz
  slot 14: 41 dB-Hz, slot 16: 41 dB-Hz, slot 21: 41 dB-Hz, slot 22: 46 dB-Hz
  slot 24: 42 dB-Hz
```

`tests/test_examples.py` runs the first three against a fake receiver, so they keep working as the code changes, and
the fourth in its slow tier. The first three have also run against a real receiver on an earlier development board.
On the first carrier board the protocol they speak is **Verified on hardware** (registers read and written over the
STM32's USB port), but nothing records a run of these scripts themselves there: **Not yet tested**.

The receiver's serial port is the STM32's USB port on the carrier's J4: `COMx` on Windows, usually `/dev/ttyACM0`
on Linux. Plug in J1 as well, and first: it powers the board.

> **Note:** Only one program can open the serial port at a time. Close any viewer first. If a Raspberry Pi runs
> `scripts/pi_monitor.py`, create the file `~/glonassl1/PAUSE` so that it lets go of the port, and remove the file
> afterwards.

## Next

* [Read and write registers](../docs/guides/read-registers.md)
* [Keep accurate time with a held position](../docs/guides/held-position.md)
* [NMEA output reference](../docs/firmware/nmea.md)
