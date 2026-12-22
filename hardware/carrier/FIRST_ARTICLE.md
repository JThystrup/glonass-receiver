# First-article checks for the carrier

What to look at and measure on a freshly assembled Rev D carrier, beyond "does it start". The numbers are the ones the
[bring-up procedure](../../docs/CARRIER_BRINGUP.md) cites as "first-article check N". That procedure gives the order to
do them in, and says what the first board showed.

1. **5 V applied, no host.** The FT2232H isn't configured yet. `+3V3_FT` at TP13 is 3.3 V, `+1V8_FT` at TP17 is 1.8 V,
   `FT_PWREN_N` at TP14 is high, and RESET# (R14 pad 2) sits at the `+3V3_FT` level. Record the level of `+3V3_DIG` at
   TP2: R22 to R25 feed up to 4 x 0.70 mA into the unpowered rail.
2. **Enumeration.** `FT_PWREN_N` falls, and then these are present: `+5V_SW`, `+3V3_DIG`, `PG_3V3` (TP5), `+2V5_AUX`
   (TP3), `+1V1_CORE` (TP4), and on the bottom side `+2V5_FLT` (TP15) and `+2V5_IO7` (TP16). The time from `+3V3_DIG` to
   `PG_3V3` is 120, 200 or 350 ms (minimum, typical, maximum).
3. **Inrush when Q1 turns on.** Scope `SW_GATE` and `+5V_SW` at plug-in, and again with a slow ramp from a bench supply.
   Record the pulse, and the dip on `+5V_VBUS_F` (TP1) and `+3V3_FT` (TP13). The estimate is about 2 A for 0.1 ms.
4. **Load step on `+3V3_DIG`.** There are about 52 uF of ceramic capacitors at the buck's output, and TI's stated range
   is 10 to 47 uF.
5. **USB suspend current.** It reads above the 500 uA that FTDI quotes and can exceed 2.5 mA, because of what R22 to R25
   feed into the dead rail. This is a known deviation of the board. Record the current, and the level of `+3V3_DIG` in
   suspend.
6. **Ripple on VCCAUX**, at TP15 (`+2V5_FLT`, bottom side).
7. **The bucks U3 and U4** are TLV62569PDRLR, marked 19E: 3.3 V, 1.1 V and 2.5 V are present. If 1.1 V and 2.5 V are
   both missing and TP5 is low, look for a solder bridge between pins 5 and 6 of U4. Inspect the same two pins of U3: its
   power-good output shorted to `+5V_SW` exceeds the 1 mA it may sink.
8. **Placement**, in the assembly house's preview before the order is confirmed, and by eye on the board
   ([ORDER_JLCPCB.md](fab_revD/ORDER_JLCPCB.md)). Pin 1 of U3 and U4 first: they are on the bottom side, where the
   rotation convention isn't documented. Then ball A1 of U8 and U10, pin 1 of U7, U9 and U11, the parts whose pads also
   fit turned by 180 degrees (U2, U5, U6, D1, D2, D3, DS1, DS2, Q1 to Q3), and J3 centred on its pads. J1, J2, J4 and J6
   may look shifted in the preview: the placement file gives the centre of their pads, not the footprint's origin.
9. **DONE (TP8) after `+3V3_DIG`.** Its rise time sets how long a host has to wait before it talks to the FPGA. Probe
   INITN at TP12 before the RF module is fitted: the pad lies under it. One press of SW2 gives one reconfiguration.
10. **The MAX2769B's start-up.** The register that counts configuration writes reads 8 after the start, and 16 after the
    configuration has been sent once more (step 6 of the procedure).
11. **SDRAM U10.** The memory test passes at the default clock phase, and again with the phase moved to either side.
    Byte-mask test: a write with DQML low and DQMH high changes only the low byte. Record the `+3V3_DIG` current in a
    continuous burst (the part's maximum is 80 mA), and look at the edges and the overshoot of the clock at U10 ball F2.
12. **STM32 U11.** With TP11 held at `+3V3_DIG` through a reset, J4 shows the ROM bootloader. The PA9 net is then near
    VDD. In the application PA9 stays below 0.45 V.
13. **Fitting the RF module.** Mate J3 and J401, measure the gap at the four holes, and shim the standoffs to it (nominally
    a 7 mm standoff and a 0.5 mm washer, for a 7.47 mm gap). Never exceed the gap: the pins are short, and a module that
    is pulled away from the socket loses contact. Trial-mate before you tighten. At HM2, turn a flat of the hexagon
    towards C28 and R14.
14. **D2 and D3, only if you fit them by hand.** Orient them by the pin-1 dot, not by the letter F. A part turned by
    180 degrees puts a forward diode across VBUS. Before power, measure well under 1 ohm from J1 A6 to U7 pin 8, J1 A7 to
    U7 pin 7, J4 A6 to U11 pin 34, and J4 A7 to U11 pin 33.
