// EHXPLLL.v -- behavioural SIMULATION stub of the Lattice ECP5 sysCLOCK PLL.
//
// SIMULATION ONLY (gateware/sim/models is added to the iverilog -y search
// path by build.py --sim and gateware/sim/run_all.sh; it is never given to
// yosys).  The OSS CAD Suite ships no simulation model of EHXPLLL, and the
// Lattice one is not redistributable, so this stub implements just enough:
//
//   * measures the CLKI period at run time,
//   * VCO = CLKI / CLKI_DIV * CLKFB_DIV * <divider of the FEEDBK_PATH clock>,
//   * CLKOP/CLKOS/CLKOS2/CLKOS3 = VCO / CLKOx_DIV (phase parameters ignored),
//   * LOCK rises after LOCK_EDGES stable CLKI edges and drops (outputs stop)
//     when CLKI stops for more than 8 periods, so a design that loses its
//     reference sees the PLL unlock, as on silicon.
//   * RST high (any PLLRST_ENA -- the stub does not model the disable) clears
//     LOCK immediately, stops the outputs and restarts acquisition from the
//     first CLKI edge after release.  INT_LOCK_STICKY is not modelled: LOCK
//     always tracks the loop here.
//
// Parameter list mirrors the Lattice primitive so any instantiation with
// named parameter overrides elaborates.  Plain Verilog-2005.

`timescale 1ns / 1ps

module EHXPLLL #(
    parameter CLKI_DIV            = 1,
    parameter CLKFB_DIV           = 1,
    parameter CLKOP_DIV           = 8,
    parameter CLKOS_DIV           = 8,
    parameter CLKOS2_DIV          = 8,
    parameter CLKOS3_DIV          = 8,
    parameter CLKOP_ENABLE        = "ENABLED",
    parameter CLKOS_ENABLE        = "DISABLED",
    parameter CLKOS2_ENABLE       = "DISABLED",
    parameter CLKOS3_ENABLE       = "DISABLED",
    parameter CLKOP_CPHASE        = 0,
    parameter CLKOS_CPHASE        = 0,
    parameter CLKOS2_CPHASE       = 0,
    parameter CLKOS3_CPHASE       = 0,
    parameter CLKOP_FPHASE        = 0,
    parameter CLKOS_FPHASE        = 0,
    parameter CLKOS2_FPHASE       = 0,
    parameter CLKOS3_FPHASE       = 0,
    parameter FEEDBK_PATH         = "CLKOP",
    parameter CLKOP_TRIM_POL      = "RISING",
    parameter CLKOP_TRIM_DELAY    = 0,
    parameter CLKOS_TRIM_POL      = "RISING",
    parameter CLKOS_TRIM_DELAY    = 0,
    parameter OUTDIVIDER_MUXA     = "DIVA",
    parameter OUTDIVIDER_MUXB     = "DIVB",
    parameter OUTDIVIDER_MUXC     = "DIVC",
    parameter OUTDIVIDER_MUXD     = "DIVD",
    parameter PLL_LOCK_MODE       = 0,
    parameter PLL_LOCK_DELAY      = 200,
    parameter STDBY_ENABLE        = "DISABLED",
    parameter REFIN_RESET         = "DISABLED",
    parameter SYNC_ENABLE         = "DISABLED",
    parameter INT_LOCK_STICKY     = "ENABLED",
    parameter DPHASE_SOURCE       = "DISABLED",
    parameter PLLRST_ENA          = "DISABLED",
    parameter INTFB_WAKE          = "DISABLED",
    parameter LOCK_EDGES          = 16          // stub-only: CLKI edges before LOCK
) (
    input  wire CLKI,
    input  wire CLKFB,
    input  wire PHASESEL0,
    input  wire PHASESEL1,
    input  wire PHASEDIR,
    input  wire PHASESTEP,
    input  wire PHASELOADREG,
    input  wire STDBY,
    input  wire PLLWAKESYNC,
    input  wire RST,
    input  wire ENCLKOP,
    input  wire ENCLKOS,
    input  wire ENCLKOS2,
    input  wire ENCLKOS3,
    output reg  CLKOP,
    output reg  CLKOS,
    output reg  CLKOS2,
    output reg  CLKOS3,
    output reg  LOCK,
    output wire INTLOCK,
    output wire REFCLK,
    output wire CLKINTFB
);

    // divider of whichever output closes the loop
    localparam integer FB_OUT_DIV =
        (FEEDBK_PATH == "CLKOS")  ? CLKOS_DIV  :
        (FEEDBK_PATH == "CLKOS2") ? CLKOS2_DIV :
        (FEEDBK_PATH == "CLKOS3") ? CLKOS3_DIV :
        (FEEDBK_PATH == "INT_OS") ? CLKOS_DIV  :
        (FEEDBK_PATH == "INT_OS2")? CLKOS2_DIV :
        (FEEDBK_PATH == "INT_OS3")? CLKOS3_DIV :
                                    CLKOP_DIV;   // "CLKOP", "INT_OP", "USERCLOCK"

    real    t_last   = 0.0;
    real    t_period = 0.0;    // measured CLKI period (ns)
    integer edges    = 0;
    reg     running  = 1'b0;

    initial begin
        CLKOP  = 1'b0;
        CLKOS  = 1'b0;
        CLKOS2 = 1'b0;
        CLKOS3 = 1'b0;
        LOCK   = 1'b0;
    end

    assign INTLOCK  = LOCK;
    assign REFCLK   = CLKI;
    assign CLKINTFB = CLKOP;

    always @(posedge CLKI) begin
        if (RST === 1'b1) begin
            edges = 0;
        end else begin
            if (edges > 0)
                t_period = $realtime - t_last;
            edges = edges + 1;
        end
        t_last = $realtime;
    end

    // reset: asynchronous, clears lock and stops the outputs at once
    always @(posedge RST) begin
        edges   = 0;
        running = 1'b0;
        LOCK    = 1'b0;
        CLKOP   = 1'b0; CLKOS = 1'b0; CLKOS2 = 1'b0; CLKOS3 = 1'b0;
    end

    // reference-loss watchdog
    always begin
        #100.0;
        if (edges > 0 && t_period > 0.0 && ($realtime - t_last) > 8.0 * t_period) begin
            edges   = 0;
            running = 1'b0;
            LOCK    = 1'b0;
        end
    end

    // VCO half period in ns
    real vco_half;
    always @* vco_half = (t_period * CLKI_DIV) / (2.0 * CLKFB_DIV * FB_OUT_DIV);

    // one free-running VCO phase accumulator drives all four outputs
    integer vco_tick = 0;
    always begin
        wait (edges >= 2 && t_period > 0.0 && RST !== 1'b1);
        running = 1'b1;
        LOCK    = (edges >= LOCK_EDGES);
        #(vco_half);
        vco_tick = vco_tick + 1;
        if (CLKOP_ENABLE  == "ENABLED") CLKOP  = ((vco_tick % (2 * CLKOP_DIV))  < CLKOP_DIV);
        if (CLKOS_ENABLE  == "ENABLED") CLKOS  = ((vco_tick % (2 * CLKOS_DIV))  < CLKOS_DIV);
        if (CLKOS2_ENABLE == "ENABLED") CLKOS2 = ((vco_tick % (2 * CLKOS2_DIV)) < CLKOS2_DIV);
        if (CLKOS3_ENABLE == "ENABLED") CLKOS3 = ((vco_tick % (2 * CLKOS3_DIV)) < CLKOS3_DIV);
        if (!running) begin
            CLKOP = 1'b0; CLKOS = 1'b0; CLKOS2 = 1'b0; CLKOS3 = 1'b0;
        end
    end

endmodule
