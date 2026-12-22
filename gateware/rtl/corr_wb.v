// corr_wb.v -- LiteX-facing wrapper of the correlator bank (corr_top.v, unchanged).
//
// Plain Verilog-2005.  Three clock-domain crossings around corr_top, which runs entirely on
// clk96 (96 MHz; on the carrier from the same PLL as the system clock, litex/cores/crg.py, which
// the crossings do not rely on):
//
// 1. Register bus: a Wishbone classic slave in the SYSTEM domain (32-bit, word address = the
//    corr_top word address, so a 4 KiB region; byte selects are ignored -- use 32-bit accesses
//    only) bridged by a toggle handshake: the sys side latches {we, adr, dat} and flips req_t;
//    clk96 sees the flip through 3 flops, presents one bus_we / bus_re cycle to corr_top, takes
//    bus_rdata two cycles later (corr_top's documented read latency), holds it and flips ack_t;
//    the sys side sees ack_t through 2 flops and acks the Wishbone cycle with the held data.
//    About 8 sys cycles per access (~170 ns).  If clk96 is not running (live build without
//    CLKOUT) an access is abandoned after TIMEOUT sys cycles: it acks with 0xDEADC10C, counts
//    in `timeouts`, and while that access is still outstanding (`dead` = 1) every further access
//    acks at once with 0xDEADC10C (writes dropped) -- the CPU never hangs on the bus.  When the
//    clock comes back the outstanding access completes and the bridge is live again.
// 2. Samples: (s_valid, s_sample) from sample_hub.v (sys) -> 16 x 4 async FIFO -> a clk96 pacer
//    that pops at most one sample every 5 clk96 cycles (corr_top accepts any spacing >= N_SLOT
//    = 5 and gives identical records; the average rate is exactly 19.2 MSPS = 96 MHz / 5 in
//    both builds, so the FIFO occupancy stays bounded).  A sample that finds the FIFO full is
//    lost and counted in `cdc_drops` (must stay 0).
// 3. irq: corr_top's level interrupt |(DUMP_PENDING & IRQ_MASK), registered once in clk96, then
//    through 2 sys flops.  It follows
//    a DUMP_PENDING RW1C write a few cycles after the write's ack: an ISR that returns right
//    after clearing may be re-entered once and then reads DUMP_PENDING = 0 (harmless).
//
// corr_reset (sys pulse, from the sample hub's clear): resets corr_top (same effect as its
// CTRL.SOFT_RESET: channels disabled, g = 0, IRQ_MASK = 0, CTRL.EN = 0) and flushes the sample
// FIFO, so the correlator's sample counter g restarts together with the hub's.  The bridge
// itself is never reset (its toggles have only configuration-time initial values): a reset
// in the middle of an access therefore cannot fabricate a bus cycle on the clk96 side.
`timescale 1ns/1ps
`default_nettype none

module corr_wb #(
    parameter N_ENG   = 2,
    parameter N_SLOT  = 5,
    parameter TIMEOUT = 1023            // sys cycles before a bridge access is abandoned
) (
    input  wire        sys_clk,
    input  wire        sys_rst,         // synchronous active high
    input  wire        clk96,
    input  wire        clk96_rst,       // synchronous to clk96, active high (clock not locked)
    // Wishbone classic slave (sys domain)
    input  wire        wb_cyc,
    input  wire        wb_stb,
    input  wire        wb_we,
    input  wire [9:0]  wb_adr,          // word address
    input  wire [31:0] wb_dat_w,
    output reg  [31:0] wb_dat_r,
    output reg         wb_ack,
    // sample stream (sys domain)
    input  wire        s_valid,
    input  wire [3:0]  s_sample,
    input  wire        corr_reset,      // 1-cycle pulse
    // status (sys domain)
    output wire        irq,
    output reg  [31:0] cdc_drops,
    output reg  [31:0] timeouts,
    output wire        dead
);
    localparam [31:0] DEAD_WORD = 32'hDEADC10C;
    // integer copies: an instantiation may pass narrow sized constants (Migen: 2'd2, 3'd5), and
    // corr_top's N_CH = N_ENG * N_SLOT would then be evaluated at that narrow width
    localparam integer NE = N_ENG;
    localparam integer NS = N_SLOT;
    localparam [10:0]  TMO = TIMEOUT;

    // ================================================================== reset of the clk96 block
    reg [3:0] rst_hold = 4'd0;           // stretch corr_reset to 8+ sys cycles
    reg       rst_req  = 1'b0;
    always @(posedge sys_clk) begin
        if (sys_rst | corr_reset) begin rst_hold <= 4'd15; rst_req <= 1'b1; end
        else if (rst_hold != 4'd0) rst_hold <= rst_hold - 4'd1;
        else rst_req <= 1'b0;
    end
    reg [2:0] rst96_sync = 3'b111;
    always @(posedge clk96) rst96_sync <= {rst96_sync[1:0], rst_req};
    // registered: it resets corr_top, the FIFO read side and the pacer (a LUT here was the start
    // of the clk96 critical path in the first integrated P&R)
    reg rst96 = 1'b1;
    always @(posedge clk96) rst96 <= clk96_rst | rst96_sync[2];

    // ================================================================== samples sys -> clk96
    wire       sf_full, sf_ovf, sf_empty;
    wire [3:0] sf_data;
    wire       sf_pop;
    async_fifo #(.WIDTH(4), .ADDR_BITS(4)) u_sfifo (
        .wr_clk(sys_clk), .wr_rst_n(~rst_req),
        .wr_en(s_valid & ~rst_req), .wr_data(s_sample),
        .wr_full(sf_full), .wr_overflow(sf_ovf),
        .rd_clk(clk96), .rd_rst_n(~rst96),
        .rd_en(sf_pop), .rd_data(sf_data), .rd_empty(sf_empty));

    always @(posedge sys_clk) begin
        if (sys_rst) cdc_drops <= 32'd0;
        else if (sf_ovf) cdc_drops <= cdc_drops + 32'd1;
    end

    // pacer: one sample per >= 5 clk96 cycles.  slot_ok is a register (gap has reached 4), so the
    // FIFO read enable is one LUT of two flops: rd_en -> pointer increment -> gray -> empty compare
    // is the only logic in the 96 MHz read path
    reg [2:0] gap = 3'd4;
    reg       slot_ok = 1'b1;
    reg       c_valid = 1'b0;
    reg [3:0] c_sample = 4'd0;
    assign sf_pop = ~sf_empty & slot_ok;
    always @(posedge clk96) begin
        if (rst96) begin
            gap <= 3'd4; slot_ok <= 1'b1; c_valid <= 1'b0;
        end else begin
            c_valid <= sf_pop;
            if (sf_pop) begin
                c_sample <= sf_data; gap <= 3'd0; slot_ok <= 1'b0;
            end else begin
                if (gap != 3'd4) gap <= gap + 3'd1;
                if (gap == 3'd3) slot_ok <= 1'b1;
            end
        end
    end

    // ================================================================== register bus bridge
    // sys side
    reg         req_t = 1'b0;
    reg  [9:0]  cmd_adr = 10'd0;
    reg  [31:0] cmd_dat = 32'd0;
    reg         cmd_we = 1'b0;
    reg         busy = 1'b0;
    reg  [10:0] tmo = 11'd0;
    reg         ack_t = 1'b0;           // clk96
    reg  [31:0] rdata96 = 32'd0;        // clk96, held from the ack_t flip to the next access
    reg  [1:0]  ack_sync = 2'b00;
    always @(posedge sys_clk) ack_sync <= {ack_sync[0], ack_t};
    wire ack_s = ack_sync[1];
    wire idle  = (ack_s == req_t);
    wire wb_go = wb_cyc & wb_stb & ~wb_ack & ~busy;
    assign dead = ~idle & ~busy;

    always @(posedge sys_clk) begin
        wb_ack <= 1'b0;
        if (sys_rst) begin
            busy <= 1'b0; tmo <= 11'd0; timeouts <= 32'd0;
        end else if (wb_go) begin
            if (!idle) begin
                wb_ack <= 1'b1; wb_dat_r <= DEAD_WORD;     // clock still missing
            end else begin
                cmd_adr <= wb_adr; cmd_dat <= wb_dat_w; cmd_we <= wb_we;
                req_t <= ~req_t; busy <= 1'b1; tmo <= 11'd0;
            end
        end else if (busy) begin
            if (idle) begin
                busy <= 1'b0; wb_ack <= 1'b1; wb_dat_r <= rdata96;
            end else if (tmo == TMO) begin
                busy <= 1'b0; wb_ack <= 1'b1; wb_dat_r <= DEAD_WORD; timeouts <= timeouts + 32'd1;
            end else tmo <= tmo + 11'd1;
        end
    end

    // clk96 side
    reg  [2:0]  req_sync = 3'b000;
    reg  [9:0]  bus_addr = 10'd0;
    reg  [31:0] bus_wdata = 32'd0;
    reg         bus_we = 1'b0, bus_re = 1'b0;
    reg         p0 = 1'b0, p1 = 1'b0, p2 = 1'b0;
    wire [31:0] bus_rdata;
    wire        go96 = req_sync[2] ^ req_sync[1];
    always @(posedge clk96) begin
        req_sync <= {req_sync[1:0], req_t};
        bus_we <= 1'b0; bus_re <= 1'b0;
        p0 <= go96; p1 <= p0; p2 <= p1;
        if (go96) begin
            bus_addr <= cmd_adr; bus_wdata <= cmd_dat;
            bus_we <= cmd_we; bus_re <= ~cmd_we;
        end
        if (p2) begin rdata96 <= bus_rdata; ack_t <= ~ack_t; end
    end

    // ================================================================== the correlator
    wire irq96;
    corr_top #(.N_ENG(NE), .N_SLOT(NS)) u_corr (
        .clk(clk96), .rst(rst96),
        .sample_valid(c_valid), .sample(c_sample),
        .bus_addr(bus_addr), .bus_wdata(bus_wdata), .bus_we(bus_we), .bus_re(bus_re),
        .bus_rdata(bus_rdata), .irq(irq96));

    // CDC rule: register the level in its source domain before the synchroniser -- irq96 is
    // combinational (|(pending & irq_mask)) and may glitch when a record completes on the same
    // clk96 edge as an IRQ_MASK / RW1C write lands; +1 clk96 cycle (~10 ns) of latency
    reg irq96_q = 1'b0;
    always @(posedge clk96) irq96_q <= rst96 ? 1'b0 : irq96;
    reg [1:0] irq_sync = 2'b00;
    always @(posedge sys_clk) irq_sync <= {irq_sync[0], irq96_q};
    assign irq = irq_sync[1];
endmodule

`default_nettype wire
