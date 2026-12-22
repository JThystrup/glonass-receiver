# Guides

Step-by-step tasks, each with one goal. They assume a running receiver unless they say otherwise. If you don't have one
yet, start with [Getting started](../getting-started/README.md).

| Guide | What you'll do | Status on the first board |
|---|---|---|
| [See the receiver on a map](map-viewer.md) | Show position, signal bars and a sky plot in your browser. The demo needs no hardware. | **Verified on hardware** over a network feed. Reading the board's own port is **Not yet tested**. |
| [Log and monitor it from a Raspberry Pi](raspberry-pi-logger.md) | Run it unattended, keep logs, watch it from another computer | A Pi has read the board for 16 hours without a dropout. The logger script itself is **Not yet tested** there. |
| [Add an e-ink status display](status-display.md) | Wire a small e-paper panel to the carrier and read position and state without a PC | **Verified on hardware** |
| [Keep accurate time with a held position](held-position.md) | Let the receiver keep time from a single satellite | **Verified on hardware** for the solution. How good the time is: **Not yet tested**. |
| [Check the PPS output](pps-timing.md) | Wire the pulse to a Pi and check every edge | **Not yet tested**: the pulse has never been measured |
| [Update the receiver over USB](updating-the-receiver.md) | Install a new firmware from the computer on its USB port, and get back if it does not start | **Simulation only**: the first board needs one install over J2 first |
| [Read and write registers](read-registers.md) | Ask the receiver about its state, and change its settings | **Verified on hardware** for the protocol. The two tools are **Not yet tested** there. |

Each guide's own status line says exactly what was seen. Most of the tools have also run against the same firmware on
an earlier development board, apart from the PPS check.

Short programs you can copy: [Example scripts](../../examples/README.md).

## Next

* [Troubleshooting](../troubleshooting.md)
* [Every tool](../software/tools.md)
