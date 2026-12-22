// sf_trig_rom.v -- dual-read-port 1024 x 18 carrier ROM for the virtual front end.
//
// Plain Verilog-2005.  rom[a] = {cos[8:0], sin[8:0]} with
// cos = round(255*cos(2*pi*(a+0.5)/1024)), sin likewise (9-bit two's complement);
// contents generated from glonass/frontend_sim.py (sim_frontend_trig.vh).  Both
// ports are synchronous (1-cycle latency) so yosys maps the ROM onto one DP16KD
// (1024 x 18, both ports read).  Deliberately independent of any receiver NCO LUT.
`timescale 1ns/1ps
`default_nettype none

module sf_trig_rom (
    input  wire        clk,
    input  wire [9:0]  addr_a,
    input  wire [9:0]  addr_b,
    output reg  [17:0] q_a,
    output reg  [17:0] q_b
);
    reg [17:0] rom [0:1023];
`include "sim_frontend_trig.vh"
    always @(posedge clk) begin
        q_a <= rom[addr_a];
        q_b <= rom[addr_b];
    end
endmodule

`default_nettype wire
