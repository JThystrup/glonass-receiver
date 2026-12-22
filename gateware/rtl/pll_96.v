`timescale 1ns / 1ps
// =============================================================================
// pll_96.v -- ECP5 EHXPLLL: 19.2 MHz (MAX2769B CLKOUT_19M2) -> 96 MHz
// -----------------------------------------------------------------------------
// FW-9 (hardware/FIRMWARE_REQUIRED.md): gateware clock frequencies are bounded
// by the harmonic window. The exclusion window is the MAX2769B ADC's complex
// Nyquist zone, 1602 +/- 9.6 MHz = 1592.4 .. 1611.6 MHz (hardware/DESIGN.md,
// "Clocking"). A clock at f MHz is a jammer aimed at the digitised band
// if some integer n puts n*f inside that window -- and the PLL VCO counts even
// though it never leaves the die.
//
//   Correlator / SDRAM clock : 96 MHz = 19.2 x 5.
//                              NOT 100 MHz: 100 x 16 = 1600.0 MHz, dead centre.
//                              96 x 16 = 1536, 96 x 17 = 1632 -> clear.
//
//   PLL VCO                  : 576 MHz = 19.2 MHz / CLKI_DIV(1) x CLKFB_DIV(5)
//                                        x CLKOP_DIV(6)   (FEEDBK_PATH=CLKOP)
//                              NOT 800 MHz: 800 x 2 = 1600.0 MHz.
//                              576 x 2 = 1152, 576 x 3 = 1728 -> there is no n
//                              with n*576 in 1592.4 .. 1611.6. 576 is inside
//                              the ECP5 EHXPLLL legal VCO range of 400..800.
//
// The three dividers are pinned explicitly so the tools cannot pick a
// different VCO. tests/test_fw9_clocks.py parses this file (no toolchain
// needed), recomputes VCO = FREQUENCY_PIN_CLKI / CLKI_DIV * CLKFB_DIV *
// CLKOP_DIV and CLKOP = VCO / CLKOP_DIV, and fails the suite if the VCO is
// 800 MHz, if any output is 100 MHz, or if any of these frequencies has a
// harmonic inside the window. Do not edit the divider values without
// re-running that test.
//
// Template: `ecppll -i 19.2 -o 96 -n pll_96` (prjtrellis, OSS CAD Suite
// 2026-09-04) -> "Refclk divisor 1, Feedback divisor 5, clkout0 divisor 6,
// VCO frequency 576". Adapted: port names
// (clk_adc in, clk96 out, locked), this header, `default_nettype guards. The
// EHXPLLL parameters, the FREQUENCY_PIN attributes (read by nextpnr-ecp5 for
// timing) and the loop-filter attributes are exactly as ecppll emitted them.
//
// Behaviour with no RF module fitted: CLKOUT_19M2 is absent, the PLL never
// locks, `locked` stays low and clk96 is not usable. The carrier images make
// their clocks in gateware/litex/cores/crg.py and do not instantiate this module.
//
// Reset: the reference is a clock that is ABSENT at configuration and appears
// (or drops out and returns) seconds later, so the PLL must be resettable
// after the reference becomes stable (Lattice ECP5 sysCLOCK guidance).
// PLLRST_ENA is ENABLED and `rst` is driven by the top from
// a clock that always runs: held high while !rst_n or while clk_counter reports
// clkout_present = 0 (>= 1 s of a stable > 1 MHz reference before release),
// so every CLKOUT (re)appearance re-arms lock acquisition. INT_LOCK_STICKY is
// DISABLED so LOCK follows the loop state instead of latching the first lock
// until reset (exact sticky semantics:
// FPGA-TN-02200). ecppll emits PLLRST_ENA DISABLED /
// RST tied low and leaves INT_LOCK_STICKY at its default; these two
// parameters are the only departure from its template.
//
// Plain Verilog-2005 (yosys synth_ecp5 default flow).
// =============================================================================
`default_nettype none

module pll_96 (
    input  wire clk_adc,   // 19.2 MHz CLKOUT_19M2 (J1 pin 4; carrier ball A7, PCLKT0_0)
    input  wire rst,       // active-high PLL reset (top: !rst_n | !clkout_present)
    output wire clk96,     // 96 MHz correlator / SDRAM clock (19.2 x 5), 0 deg
    output wire locked     // EHXPLLL LOCK, high once the loop is locked
);

    // VCO = 19.2 / 1 * 5 * 6 = 576 MHz ; CLKOP = 576 / 6 = 96 MHz
    (* FREQUENCY_PIN_CLKI="19.2" *)
    (* FREQUENCY_PIN_CLKOP="96" *)
    (* ICP_CURRENT="12" *) (* LPF_RESISTOR="8" *) (* MFG_ENABLE_FILTEROPAMP="1" *) (* MFG_GMCREF_SEL="2" *)
    EHXPLLL #(
        .PLLRST_ENA("ENABLED"),         // RST port active (see header)
        .INT_LOCK_STICKY("DISABLED"),   // LOCK tracks the loop, not first-lock-until-reset
        .INTFB_WAKE("DISABLED"),
        .STDBY_ENABLE("DISABLED"),
        .DPHASE_SOURCE("DISABLED"),
        .OUTDIVIDER_MUXA("DIVA"),
        .OUTDIVIDER_MUXB("DIVB"),
        .OUTDIVIDER_MUXC("DIVC"),
        .OUTDIVIDER_MUXD("DIVD"),
        .CLKI_DIV(1),              // 19.2 MHz reference into the PFD
        .CLKOP_ENABLE("ENABLED"),
        .CLKOP_DIV(6),             // VCO 576 / 6 = 96 MHz
        .CLKOP_CPHASE(2),
        .CLKOP_FPHASE(0),
        .FEEDBK_PATH("CLKOP"),     // VCO = CLKI / CLKI_DIV * CLKFB_DIV * CLKOP_DIV
        .CLKFB_DIV(5)              // 19.2 x 5 = 96 MHz at the feedback divider
    ) pll_i (
        .RST(rst),
        .STDBY(1'b0),
        .CLKI(clk_adc),
        .CLKOP(clk96),
        .CLKFB(clk96),
        .CLKINTFB(),
        .PHASESEL0(1'b0),
        .PHASESEL1(1'b0),
        .PHASEDIR(1'b1),
        .PHASESTEP(1'b1),
        .PHASELOADREG(1'b1),
        .PLLWAKESYNC(1'b0),
        .ENCLKOP(1'b0),
        .ENCLKOS(1'b0),
        .ENCLKOS2(1'b0),
        .ENCLKOS3(1'b0),
        .LOCK(locked)
    );

endmodule

`default_nettype wire
