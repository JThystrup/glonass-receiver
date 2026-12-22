# How it works

The idea behind a GLONASS receiver, and the path a signal takes through this one from the antenna to a position.
No background in satellite navigation needed.

## The idea in one minute

Every navigation satellite does two things all the time: it transmits a signal timed by an atomic clock, and it
describes where it is. A receiver measures how long each signal took to arrive. Radio travels at the speed of
light, so a delay is a distance. With the distances to several satellites whose positions you know, you can work
out where you are.

There are four unknowns: your three coordinates, and the error of your own cheap clock. That is why a position
normally takes **four satellites**, and why the same calculation gives you very accurate **time** as a by-product.

## What makes GLONASS different

GPS gives each satellite its own code on one shared frequency. GLONASS L1OF does the opposite: every satellite
sends the *same* code, each on its own frequency.

| | GLONASS L1OF | GPS L1 C/A |
|---|---|---|
| How satellites are told apart | frequency (FDMA) | code (CDMA) |
| Frequency | 1602 MHz + k x 0.5625 MHz, k = -7 to +6 | 1575.42 MHz |
| Ranging code | one 511-chip code, repeating every 1 ms | 1023-chip code per satellite, 1 ms |
| Data rate | 50 bit/s | 50 bit/s |

L1OF is the open signal in GLONASS's L1 band, which is also called G1.

So instead of asking "which code is this?", the receiver asks "which of the 14 frequencies has a signal, and where
in the 1 ms code is it?". Each channel number k is shared by two satellites on opposite sides of the Earth, which
are never visible from the same place.

The catch is **inter-frequency bias**. Each frequency passes through the analog parts slightly differently, so each
channel gets its own small delay. On GPS that delay would be common to all satellites and vanish into the clock
error. Here it doesn't, and it is one reason GLONASS-only receivers are rare.

## The path through this receiver

![Signal chain: antenna, RF module, FPGA with sample hub, capture buffer, correlators and PPS generator; firmware on a soft CPU in the FPGA searches, tracks and reads; the STM32 solves and tells a PC or Raspberry Pi over USB](img/signal-chain.svg)

**The antenna** ([product page](hardware/antenna.md)) picks the signals up. They are far weaker than the noise around
them, so it is an *active* antenna: it amplifies them before they go down the cable.

**The RF module** ([product page](hardware/rf-module.md)) amplifies the signal again, shifts it down to baseband
and turns it into numbers: 2 bits each of I and Q, 19.2 million times a second. It also supplies the 19.2 MHz clock
that the carrier's FPGA and its microcontroller both run from.

**The FPGA** ([overview](fpga/README.md)) handles what a small CPU couldn't keep up with. Its correlators compare the
incoming samples with a local copy of the code, 10 channels at once, and hand the CPU one small record per channel
every millisecond.

**The firmware** does five jobs, on two processors. The first three run on a soft CPU built inside the same FPGA
([overview](firmware/README.md)). The last two run on the carrier's STM32 microcontroller
([STM32 firmware](firmware/stm32.md)), which gets one measurement per satellite from the FPGA every second.

1. **Search.** Take snapshots of the samples, 3.41 ms each, and test every channel k, Doppler shift and code position
   with an FFT. A sweep of all 14 channels took about a minute on an earlier development board. While it tracks, the
   receiver keeps searching in small steps for satellites that have risen.
2. **Track.** Give each satellite found to a correlator channel. A loop running 1000 times a second keeps the local
   copy lined up with the signal as the satellite moves. The CPU follows up to 8 satellites at a time.
3. **Read.** Decode the 50 bit/s message. It comes in 2-second strings, and a frame of them repeats every 30 s, so
   it takes tens of seconds to collect a satellite's orbit and clock data (its *ephemeris*).
4. **Solve.** Once a second, turn the measured delays and the ephemerides into position and time.
5. **Tell.** Send the result as NMEA text over USB serial, which any GPS viewer can read.

One job stays with the FPGA whatever the STM32 does: keeping the time. A filter there ties the count of samples to
UTC, and a pulse generator puts out one pulse per second from it.

## Three things this receiver does beyond the basics

**Fix with fewer satellites.** An antenna with a limited view of the sky rarely has four usable satellites at once. If
you tell the receiver its height, three satellites are enough for a position: the height stands in for the fourth. This
is called *height aiding*.

**Keep time with fewer still.** Once it has learned where the antenna is, the position is no longer an unknown, and
one satellite is enough to solve for time. The firmware filters those measurements, and between them it coasts on
its own clock and keeps track of how far it may have drifted. That estimate decides whether the
[PPS output](guides/pps-timing.md) stays on. Details: [Time and PPS](firmware/timing.md).

**Carry the position from second to second.** A plain solve starts from nothing every second. After it, a
*Kalman filter* on the STM32 carries position and clock forward, weighs each new measurement against what it already
knows, and so keeps a position going through seconds with only one or two satellites.

## How well does it work?

All of the hardware results come from one board, the first [carrier](hardware/carrier.md), with its antenna indoors by
a window. [Status](STATUS.md) has the full figures.

**Verified on hardware:** the first board tracks real satellites at 38 to 49 dB-Hz and decodes their data. On one
start it was tracking its first satellite after about 8 seconds. In a 64-hour run it gave a position in 86 % of the
seconds (the run's log is not in the repository). The window showed four satellites at most and often only one or two,
so the receiver had been told its height, and the Kalman filter carried the position from second to second. Half of the
fixes were within 18 m of the antenna's reference position, and 95 % within 41 m. The worst was 1.2 km out: the
receiver reports weak fixes too, and leaves the judging to you.

**Simulation only:** accuracy with an open sky. A simulated sky built from real orbits gives about 3 m horizontally
and 6 m vertically, against a target of 5 to 10 m. What the Kalman filter gains has also only been measured by
replaying recorded data.

**Not yet tested:** a fix under an open sky, a fix without the height, the time to a first fix, and the PPS
output against a reference clock. Every number the receiver reports about its time error is its own prediction for
now.

## Next

* [Try it without hardware](getting-started/without-hardware.md)
* [Status](STATUS.md): what is verified, what is simulated, what is open
* [Glossary](glossary.md)
* [Reference: the signal constants](../glonass/constants.py)
