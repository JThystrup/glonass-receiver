// OFS1P3DX.v -- behavioural SIMULATION stub of the Lattice ECP5 output IO register with
// asynchronous clear (gateware/rtl/pps_gen.v's pad register).
//
// SIMULATION ONLY (gateware/sim/models is on the iverilog -y search path of build.py --sim and
// gateware/sim/run_all.sh; yosys never reads it -- it maps OFS1P3DX through its own
// lattice/cells_ff.vh to a TRELLIS_FF with syn_useioff, which nextpnr packs into the pad's IOLOGIC).
// Same function as that mapping: Q <= D on the rising SCLK edge while SP = 1, CD = 1 clears Q at
// once and holds it (SRMODE ASYNC, REGSET RESET), Q = 0 after configuration (GSR).
`timescale 1ns/1ps
`default_nettype none

module OFS1P3DX #(
    parameter GSR = "ENABLED"
) (
    input  wire D,
    input  wire SP,
    input  wire SCLK,
    input  wire CD,
    output reg  Q
);
    initial Q = 1'b0;
    always @(posedge SCLK or posedge CD) begin
        if (CD)      Q <= 1'b0;
        else if (SP) Q <= D;
    end
endmodule

`default_nettype wire
