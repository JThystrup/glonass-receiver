// vfe_wb.v -- LiteX-facing wrapper of the virtual front end (sim_frontend.v, unchanged).
//
// Plain Verilog-2005, one clock (sys, 48 MHz).  A Wishbone classic slave (32-bit, word address
// = the sim_frontend word address, 8 bits = a 1 KiB window; byte selects ignored -- use 32-bit
// accesses) in front of sim_frontend's register bus:
//   cycle 0  strobe seen: {adr, dat, we} registered, one bus_we or bus_re pulse
//   cycle 1  sim_frontend registers bus_rdata
//   cycle 2  wb_ack with that data
// Every Wishbone write is exactly one bus_we pulse (REC_PUSH = 11 consecutive writes, SYM_PUSH
// one write per 16-symbol word); every read is one bus_re pulse (SAMPLE_CNT_LO latches HI).
// sample_en comes from sample_hub.v (the 2-of-5 pacer); the generated samples go back to it.
`timescale 1ns/1ps
`default_nettype none

module vfe_wb #(
    parameter N_CH = 10,
    parameter M    = 2
) (
    input  wire        clk,
    input  wire        rst,             // synchronous active high (also resets THRESH / SEEDs)
    input  wire        wb_cyc,
    input  wire        wb_stb,
    input  wire        wb_we,
    input  wire [7:0]  wb_adr,
    input  wire [31:0] wb_dat_w,
    output reg  [31:0] wb_dat_r,
    output reg         wb_ack,
    input  wire        sample_en,
    output wire        sample_valid,
    output wire [3:0]  sample,
    output wire        irq              // OR of the VFE's sticky error flags (level)
);
    // integer copies (an instantiation may pass narrow sized constants, e.g. Migen's 4'd10)
    localparam integer NCH = N_CH;
    localparam integer MM  = M;
    reg  [7:0]  bus_addr = 8'd0;
    reg  [31:0] bus_wdata = 32'd0;
    reg         bus_we = 1'b0, bus_re = 1'b0;
    reg         p0 = 1'b0, p1 = 1'b0;
    wire [31:0] bus_rdata;
    wire        go = wb_cyc & wb_stb & ~wb_ack & ~p0 & ~p1;

    always @(posedge clk) begin
        bus_we <= 1'b0; bus_re <= 1'b0; wb_ack <= 1'b0;
        if (rst) begin
            p0 <= 1'b0; p1 <= 1'b0;
        end else begin
            p0 <= go; p1 <= p0;
            if (go) begin
                bus_addr <= wb_adr; bus_wdata <= wb_dat_w;
                bus_we <= wb_we; bus_re <= ~wb_we;
            end
            if (p1) begin wb_ack <= 1'b1; wb_dat_r <= bus_rdata; end
        end
    end

    wire       pin_clk_unused;
    wire [3:0] pin_data_unused;
    sim_frontend #(.N_CH(NCH), .M(MM), .PIN_CLK_FWD(0)) u_vfe (
        .clk(clk), .rst(rst), .sample_en(sample_en),
        .bus_addr(bus_addr), .bus_wdata(bus_wdata), .bus_we(bus_we), .bus_re(bus_re),
        .bus_rdata(bus_rdata),
        .sample_valid(sample_valid), .sample(sample),
        .pin_clk(pin_clk_unused), .pin_data(pin_data_unused), .irq(irq));
endmodule

`default_nettype wire
