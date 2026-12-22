// top_corr_synth.v -- standalone synthesis/timing wrapper for corr_top (the correlator block).
//
// Plain Verilog-2005. NOT a board top: it exists so yosys/nextpnr can report the block's
// real area and Fmax at the 96 MHz correlator clock in isolation. The register bus is
// driven from a 44-bit serial shift register (2 pins: {we, re, addr[9:0], data[31:0]}) so
// every register stays reachable and nothing is optimised away; bus_rdata is shifted out
// on one pin. Samples come from 4 input pins with a 1-of-5 sample_valid, the pattern the
// live 96 MHz / 19.2 MSPS integration uses.
`timescale 1ns/1ps
`default_nettype none

module top_corr_synth #(
    parameter N_ENG  = 3,
    parameter N_SLOT = 5
) (
    input  wire       clk,        // 96 MHz
    input  wire       rst_in,
    input  wire       ser_d,      // bus command shift-in
    input  wire       ser_go,     // pulse: issue the shifted-in command
    output wire       ser_q,      // bus_rdata shift-out
    input  wire [3:0] adc,        // {I1, I0, Q1, Q0}
    output wire       irq
);
    reg [43:0] cmd = 44'd0;
    reg [31:0] rd_sh = 32'd0;
    reg        go_d = 1'b0, go_d2 = 1'b0, go_d3 = 1'b0;
    reg [2:0]  ph = 3'd0;
    reg [1:0]  rst_s = 2'b11;
    reg [3:0]  adc_r = 4'd0;
    wire [31:0] rdata;

    always @(posedge clk) begin
        rst_s <= {rst_s[0], rst_in};
        cmd   <= {cmd[42:0], ser_d};
        go_d  <= ser_go; go_d2 <= go_d; go_d3 <= go_d2;
        ph    <= (ph == 3'd4) ? 3'd0 : ph + 3'd1;
        adc_r <= adc;
        rd_sh <= go_d3 ? rdata : {rd_sh[30:0], 1'b0};   // rdata valid 2 cycles after the strobe
    end
    assign ser_q = rd_sh[31];

    corr_top #(.N_ENG(N_ENG), .N_SLOT(N_SLOT)) u_corr (
        .clk(clk), .rst(rst_s[1]),
        .sample_valid(ph == 3'd0), .sample(adc_r),
        .bus_addr(cmd[41:32]), .bus_wdata(cmd[31:0]), .bus_we(go_d & cmd[43]), .bus_re(go_d & cmd[42]),
        .bus_rdata(rdata), .irq(irq));
endmodule

`default_nettype wire
