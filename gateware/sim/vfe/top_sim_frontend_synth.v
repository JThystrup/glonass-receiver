// top_sim_frontend_synth.v -- standalone synthesis/timing wrapper for sim_frontend.
//
// Plain Verilog-2005.  NOT a board top: it exists so yosys/nextpnr can report the
// generator's real area and Fmax in isolation.  The register bus is driven from a
// 42-bit serial shift register (2 pins) so every register value stays reachable and
// nothing is optimised away; bus_rdata is shifted out on one pin.  sample_en is the
// exact 48 MHz pattern the LiteX integration will use (2 of every 5 sys cycles).
`timescale 1ns/1ps
`default_nettype none

module top_sim_frontend_synth #(
    parameter M = 2
) (
    input  wire       clk,        // 48 MHz (M = 2) or 19.2 MHz (M = 1)
    input  wire       rst_in,
    input  wire       ser_d,      // bus command shift-in: {we, re, addr[7:0], data[31:0]}
    input  wire       ser_go,     // pulse: issue the shifted-in command
    output wire       ser_q,      // bus_rdata shift-out
    output wire       sample_valid,
    output wire [3:0] sample,
    output wire       pin_clk,
    output wire [3:0] pin_data,
    output wire       irq
);
    reg [41:0] cmd = 42'd0;
    reg [31:0] rd_sh = 32'd0;
    reg        go_d = 1'b0;
    reg [2:0]  ph = 3'd0;
    reg [1:0]  rst_s = 2'b11;
    wire [31:0] rdata;

    always @(posedge clk) begin
        rst_s <= {rst_s[0], rst_in};
        cmd   <= {cmd[40:0], ser_d};
        go_d  <= ser_go;
        ph    <= (ph == 3'd4) ? 3'd0 : ph + 3'd1;
        rd_sh <= go_d ? rdata : {rd_sh[30:0], 1'b0};
    end
    assign ser_q = rd_sh[31];

    wire sample_en = (M == 1) ? 1'b1 : (ph == 3'd0 || ph == 3'd2);

    sim_frontend #(.N_CH(12), .M(M), .PIN_CLK_FWD(0)) u_fe (
        .clk(clk), .rst(rst_s[1]), .sample_en(sample_en),
        .bus_addr(cmd[39:32]), .bus_wdata(cmd[31:0]), .bus_we(ser_go & cmd[41]), .bus_re(ser_go & cmd[40]),
        .bus_rdata(rdata),
        .sample_valid(sample_valid), .sample(sample),
        .pin_clk(pin_clk), .pin_data(pin_data), .irq(irq));
endmodule

`default_nettype wire
