# Glossary

The terms and abbreviations used in this documentation.

## Satellite navigation

| Term | Meaning |
|---|---|
| **Acquisition** | Finding a satellite: searching for its frequency, Doppler shift and code position. The firmware's *search*. |
| **Almanac** | Rough orbits of all satellites, sent slowly by each one. This firmware only uses it to learn which frequency each slot uses. |
| **Background search** | Looking for new satellites in small steps while the others stay tracked. The primary image searches this way instead of pausing to sweep. |
| **C/N0** | Signal strength relative to the noise, in dB-Hz. About 40-50 is a good signal; below about 30 is hard to track. |
| **Chip** | One bit of the ranging code. The GLONASS code has 511 chips and repeats every millisecond. |
| **Clock filter** | The firmware's running estimate of where the UTC second falls in its count of samples, and of how fast its oscillator drifts. It puts the time on the output and schedules the PPS. See [Time and PPS](firmware/timing.md). |
| **Cold start** | Starting with no knowledge of time or satellites. |
| **Doppler** | The frequency shift from a satellite's motion, up to a few kHz. |
| **Elevation mask** | The lowest angle above the horizon at which a satellite is used: 10 degrees here. Signals from lower down pass through more air and reflect more. |
| **Ellipsoidal height** | Height above the WGS-84 ellipsoid, the smooth model of the Earth that satellite navigation computes in. It differs from height above sea level by the *geoid separation* (about +45 m in Wettzell, for example), which the GGA sentence reports. The held height and the held position take this height. |
| **Ephemeris** | A satellite's precise orbit and clock data, from its own message. Needed for that satellite to count in a position. Plural: ephemerides. |
| **Epoch** | One of the receiver's measurement instants, once a second. Every tracked satellite is measured at the same sample, and one solution and one set of NMEA sentences come out. |
| **FDMA** | Frequency-division multiple access: telling satellites apart by frequency. How GLONASS L1OF works. |
| **Fix** | A solved position. A *3D fix* uses 4 or more satellites. A *height-aided* or *2D fix* adds a known height, so that 3 satellites are enough, or 4 that sit badly in the sky. |
| **Fix quality** | The digit in the GGA sentence that says what a second's solution is: 0 none, 1 a position fix, 6 estimated (the Kalman filter coasting without satellites), 7 time only. |
| **G1** | Another name for the GLONASS L1 band. See *L1OF*. |
| **GDOP, HDOP, PDOP, VDOP** | Dilution of precision: how much the satellites' geometry multiplies measurement errors (overall, horizontal, position, vertical). Lower is better; above about 6 is weak. |
| **GLONASS** | The Russian satellite navigation system. |
| **GNSS** | Global navigation satellite system: the family name for GPS, GLONASS, Galileo and BeiDou. |
| **Hand-off** | Passing a satellite from the search to a tracking channel. |
| **Height aiding** | Using a known height in place of a fourth satellite. The height is the one of the last good 3D fix or, before there is one, the *held height* you wrote. |
| **Held height** | The height you tell the receiver for height aiding: register `0x59 ALT_HOLD_CM`, in centimetres above the ellipsoid. |
| **Held position** | An antenna position the receiver takes as known, so that it can solve for time alone. It learns it by survey-in, or you write it. [Guide](guides/held-position.md). |
| **Holdover** | Keeping time on the local clock between measurements, while the estimated error grows. |
| **Inter-frequency bias** | The small extra delay that differs for each frequency channel. |
| **k** | The GLONASS frequency channel number, -7 to +6. A satellite on channel k transmits at 1602 MHz + k x 0.5625 MHz. |
| **Kalman filter** | A way to keep a running estimate: predict where things will be at the next measurement, then correct the prediction by as much as the measurement can be trusted. The *navigation filter* on the STM32 is one: it carries position and clock from second to second, and keeps a position going on one or two satellites. The clock filter is a small one too. |
| **L1OF** | The open GLONASS signal in the L1 band, around 1602 MHz: the one this receiver uses. *L1* is the system's own name for the band. RINEX files and many antenna and receiver makers call the same band *G1*. |
| **NMEA 0183** | The plain-text sentence format GPS devices use. See [NMEA output](firmware/nmea.md). |
| **Position engine** | The part of the firmware that turns each second's measurements into a position, a time and the NMEA position sentences: the snapshot solver, then the Kalman filter. In the primary image it runs on the STM32. |
| **ppm** | Parts per million. An oscillator that is 1 ppm fast gains 1 microsecond every second; 1 ppm of 19.2 MHz is 19.2 Hz. |
| **PPS** | Pulse per second: an electrical edge on a precise time boundary. |
| **Pseudorange** | The distance to a satellite worked out from the signal's travel time, with the receiver's own clock error still in it. Every satellite's pseudorange is off by that same amount, which is why the solve needs one satellite more than it has coordinates. |
| **PVT** | Position, velocity, time: the once-a-second solution. |
| **Re-search** | A new sweep for satellites that pauses the tracked ones. Only the image that runs from flash does it; the primary image uses the background search. |
| **RINEX** | A standard text format for navigation data. The tools read satellite orbits from RINEX navigation files, which public archives publish daily. |
| **Sigma (1-sigma)** | The size of a typical error: about two errors in three are smaller than one sigma. |
| **Slot** | A GLONASS satellite's orbital position number, 1-24. `$GLGSV` reports it as slot + 64. |
| **Snapshot** | A short stretch of raw samples, 3.41 ms long, that the search works on. |
| **Snapshot solver** | The solver that works out position and time from one second's measurements alone, with no memory of the second before. The Kalman filter runs after it. |
| **String** | One 2-second unit of the GLONASS navigation message. A *frame* of 15 strings takes 30 s. |
| **Survey-in** | Averaging the receiver's own fixes over time to learn where the antenna is. |
| **Time-only solution** | Solving for time alone at a held position. It works with one satellite. A second that has the time but no position shows as fix quality 7. |
| **Tracking** | Keeping lock on a satellite's code and on its carrier wave, the radio frequency itself. |
| **TTFF** | Time to first fix. |
| **UTC(SU)** | Coordinated Universal Time as kept by Russia, which GLONASS time follows. |
| **WGS-84** | The model of the Earth that the positions are given in: latitude, longitude and height above its ellipsoid. |

## Hardware

| Term | Meaning |
|---|---|
| **1S** | One lithium cell, about 3.0 to 4.2 V. The battery and display board takes a 1S LiPo pack only. |
| **Active antenna** | An antenna with a built-in amplifier, powered through its cable. |
| **Antenna bias** | The DC voltage that powers an active antenna through its coax cable. The RF module supplies about 2.8 V. A *bias tee* is the part that puts DC onto a cable, or takes it off. |
| **ANTFLAG** | An output of the MAX2769B that goes high when the antenna draws more than 1.1 mA from the antenna bias: the sign that an active antenna is connected. |
| **Axial ratio** | How close an antenna's polarisation is to a perfect circle, in dB: 0 dB is a perfect circle. Lower is better. |
| **Ball** | A solder ball on the FPGA's underside, named like `A7`. The FPGA's equivalent of a pin number. |
| **Boost converter** | A switching regulator that raises a voltage. The battery and display board uses one to make 4.85 V for the carrier from a LiPo cell. |
| **Carrier** | The project's FPGA board (Rev D): an ECP5 FPGA, an STM32, SDRAM and USB. The RF module plugs into it. (A signal's *carrier wave* is something else: the radio frequency itself.) [Product page](hardware/carrier.md). |
| **CHIPEN** | The enable bit of the MAX2769B. Switching it off and on again is the nearest thing the chip has to a reset. It stops CLKOUT for a moment. |
| **CLKOUT** | The 19.2 MHz clock output of the MAX2769B. On the carrier, it's the FPGA's only clock. |
| **dBic** | Antenna gain compared with an ideal antenna that radiates equally in all directions, measured in circular polarisation. |
| **DS1, DS2** | The carrier's LEDs: DS1 shows status as blink codes, DS2 means the FPGA is configured. |
| **E-paper (e-ink)** | A display that keeps its picture without power and takes a few seconds to redraw. The receiver's [status display](guides/status-display.md) is one. |
| **Enumerate** | What a USB host does when it recognises a device that was plugged in. The carrier switches its power on only once a host has enumerated the chip on J1. |
| **ESD** | Electrostatic discharge: the spark from a charged hand or cable. Small protection diodes at the connectors take it. |
| **First board** | The one carrier board that has been powered and tested so far. Every **Verified on hardware** in this documentation was seen on it. |
| **Flash** | The carrier's 2 MiB memory chip. It keeps the FPGA's bitstream, the BIOS and the firmware while the power is off. |
| **FPC** | Flexible printed circuit: the flat, flexible cable of an e-paper panel. |
| **FPGA** | Field-programmable gate array: a chip whose logic circuits are loaded from a file, the bitstream. The receiver's fast signal processing and its soft CPU are built in one. |
| **FT2232H** | The USB chip on the carrier's J1. A host enumerating it switches the board's power on. |
| **Fuel gauge** | A chip that estimates how full a battery is. The [battery and display board](hardware/top-board.md) has one. |
| **Hybrid coupler** | A part that splits a signal into two halves a quarter of a cycle (90 degrees) apart, or joins two such halves. The antenna uses one to turn its two feeds into circular polarisation. |
| **Ideal diode** | A switch that lets current flow one way only, with far less loss than a real diode. |
| **J-Link** | SEGGER's debug probe. It programs the carrier's FPGA over JTAG and its STM32 over SWD. |
| **JTAG** | The FPGA's programming and test port, on header J2. |
| **LiPo** | A rechargeable lithium-polymer cell. The battery and display board is designed to run the receiver from one. |
| **LNA** | Low-noise amplifier, the first amplifier in a radio. |
| **MAX2769B** | The GNSS radio chip on the RF module. |
| **Noise figure** | How much noise an amplifier adds, in dB. Lower is better: the antenna's amplifier board is designed for about 1 dB. |
| **Patch antenna** | A flat antenna: a square of copper over a ground plane, sized to the frequency. The project's [antenna](hardware/antenna.md) is one, about 48 mm square on an 80 mm board. |
| **PLL** | Phase-locked loop: a circuit that makes one frequency from another. The FPGA makes its 48 and 96 MHz from the 19.2 MHz clock with one, and the radio tunes with another. |
| **PLL_LD** | The MAX2769B's lock-detect output: high when its frequency synthesiser has locked. |
| **Power path** | A battery charger that feeds the load first and gives the cell what is left, so a device runs while it charges. |
| **Protected pack** | A LiPo cell with its own small circuit against over-charge, over-discharge and short circuit. |
| **Radome** | The cover over an antenna. It shifts the antenna's tuning a little, so the final tuning is done with it fitted. |
| **Realised gain** | Antenna gain with the losses in its feed and its matching taken off: what reaches the connector. |
| **RF module** | The project's small board with the MAX2769B. [Product page](hardware/rf-module.md). |
| **RHCP** | Right-hand circular polarisation: how navigation satellites transmit. A reflection arrives turned the other way, so an antenna built for RHCP also rejects reflections. |
| **SAW filter** | Surface-acoustic-wave filter: a small part that passes one band of frequencies and blocks the rest. The antenna has one between its two amplifiers, against strong signals outside the band such as mobile phones. |
| **SMA** | The small screw-on coax connector on the RF module and on the antenna. |
| **STM32** | The microcontroller on the carrier: an STM32G474 by design, and the pin-compatible STM32G473 on the first board. It runs the position engine and is the USB serial port to the PC. |
| **SW1, SW2** | The carrier's buttons. SW1 resets the FPGA's clock generator and its CPU. SW2 reloads the FPGA from the flash. |
| **SWD** | The STM32's programming and debug port, on header J5. |
| **TCXO** | Temperature-compensated crystal oscillator: the module's 19.2 MHz reference. |
| **Test point (TP)** | A bare pad on the board for a probe or a wire, such as `TP6`. |
| **UART** | A plain serial port: one wire each way and an agreed baud rate. The console image has one on two test points. |
| **USB selective suspend** | A host's habit of switching off an idle USB port to save power. On J1 that switches the receiver off, so turn it off for that port. |
| **VNA** | Vector network analyser: the instrument that shows which frequency an antenna is tuned to. |
| **Zero IF** | The radio shifts the band down to around 0 Hz (*baseband*), which is why it needs both I and Q. |

## FPGA and firmware

| Term | Meaning |
|---|---|
| **BIOS** | LiteX's small boot program, which runs before the firmware and loads it. |
| **Bit-exact** | Giving the same numbers, bit for bit. The Verilog blocks are tested bit-exact against their Python models. |
| **Bitstream** | The file that configures the FPGA (`.bit`). |
| **Block RAM** | Fast memory inside the FPGA. This design's stack, data and 1 kHz code live there. |
| **Build root** | The directory, outside the repository, where the tools put what they build: `~/glonass-build` unless `GLONASS_BUILD_ROOT` names another. Written `<build-root>`. |
| **CDC (clock-domain crossing)** | Passing data between circuits on different clocks. A *CDC drop* is a sample lost there. |
| **CDC port (USB)** | A USB serial port of the standard kind, which needs no driver. The STM32's port on J4 is one. Nothing to do with the CDC above. |
| **CLKOUT watchdog** | FPGA logic that notices when the radio's clock is missing and sends the radio its configuration again. **Simulation only**: it is not yet installed on the first board. |
| **Console image** | A receiver image whose serial port is a UART on test points TP6 and TP7, not the STM32's USB port. A fallback, **Not yet tested** on a board. |
| **Correlator** | Hardware that multiplies the samples by a local copy of the code and adds up the result. A strong sum means they line up. |
| **CSR** | Control and status register: how firmware talks to the FPGA's blocks. |
| **ECP5** | The Lattice FPGA family used here (LFE5U-25F). |
| **Engine channel** | The second channel of the FPGA to STM32 link, beside the console: it carries the measurements to the position engine on the STM32, and its answers back. [MCU_LINK.md](MCU_LINK.md). |
| **Firmware** | The programs that run on the receiver's own processors: the receiver firmware on the soft CPU in the FPGA, and the STM32's. |
| **FW-9** | The project's clock rule: no FPGA clock may have a harmonic inside the GLONASS band. See [Clocks](fpga/clocks.md). |
| **Gateware** | The FPGA's design, as opposed to the firmware that runs on its CPU. |
| **Harness build** | A build that replaces the radio with a virtual front end playing a scenario from flash. |
| **Host model** | The receiver firmware compiled for a PC, with the FPGA's side imitated in Python. The tests and the fault injection run on it. |
| **I and Q** | The two parts of a baseband signal, 90 degrees apart. Together they carry both amplitude and phase. |
| **IDCODE** | The number a chip reports over JTAG to say what it is: `0x41111043` for the carrier's FPGA. |
| **Image** | One installable build of the receiver: an FPGA bitstream, its BIOS and the firmware made for it. The three go into the flash together. |
| **LiteX** | The Python framework that builds the system on a chip here. |
| **Live build** | A build that takes samples from the real RF module. |
| **Magic value** | A fixed number that a write to a risky register must carry before the receiver acts on it, so that a stray write can't reboot it. |
| **Primary image** | The receiver image the first board runs, `carrier_live48_sdram_mcu`: code in SDRAM, 8 channels, the position engine on the STM32, the PC link on the STM32's USB port and the PPS output on TP6. |
| **Register (in this project)** | A numbered value you can read or write over the serial port. See [Registers](firmware/registers.md). Different from a CSR. |
| **RTL** | Register-transfer level: Verilog source for hardware. |
| **Sample hub** | The FPGA block that takes the samples from the radio and counts them. Every other block gets its samples, and its sense of time, from that one count. |
| **Scenario (GLSC)** | A simulated sky stored as a file, built from real satellite orbits. |
| **SDRAM** | The carrier's 32 MiB memory. The firmware's code is copied there at boot and runs from it. |
| **Seed** | A number that changes how the build tool arranges a design in the FPGA. When a build just misses timing, another seed often meets it. |
| **Self-test image** | A small FPGA image with no CPU, which blinks the LED from the FPGA's internal oscillator: the first thing loaded into a new board. |
| **SoC** | System on a chip: here, the CPU, memory and peripherals built inside the FPGA. |
| **Soft CPU** | A processor built out of the FPGA's own logic. Here a VexRiscv running at 48 MHz. |
| **Stream fault** | A lost sample, or a counter saying one may have been lost. The count of samples can then no longer serve as a clock, so the time and the PPS stop until the stream restarts. |
| **Test tier** | How the tests are split: the *default tier* takes about an hour, the *slow tier* several. See [Testing](testing/README.md). |
| **Testbench** | Verilog that drives a block in simulation and checks what comes out. |
| **Tick** | The firmware's 1 kHz interrupt. Once a millisecond it services every tracked satellite, which is what limits the number of channels. |
| **venv** | A Python virtual environment: the project's own set of Python packages, in the folder `.venv`. The commands here call its interpreter, `.venv/Scripts/python`. |
| **VexRiscv** | The RISC-V soft CPU used in the FPGA. |
| **Virtual front end (VFE)** | FPGA logic that generates samples from a scenario, for testing without a radio. |
| **XIP** | Execute in place: the CPU runs code directly from SPI flash. The carrier's fallback when SDRAM isn't available. |

## Status words

| Term | Meaning |
|---|---|
| **Verified on hardware** | Seen working on the first board. |
| **Simulation only** | It works in simulation or on a model, and has not run on a board. |
| **Not yet tested** | Designed, perhaps built, but not powered, measured or tried. |

[Status](STATUS.md) lists what falls under each.

## See also

* [How it works](how-it-works.md)
* [Questions and answers](faq.md)
* [Documentation home](README.md)
