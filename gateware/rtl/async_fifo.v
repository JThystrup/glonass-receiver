// async_fifo.v -- dual-clock FIFO with gray-code pointers (Cummings style).
//
// Plain Verilog-2005.
//
// * Depth is 2**ADDR_BITS words (ADDR_BITS >= 2).
// * Write side: wr_en while !wr_full stores wr_data.  wr_en while wr_full is a
//   DROP: the word is discarded, nothing is corrupted, and wr_overflow is high
//   for that cycle (combinational: wr_en & wr_full) so the caller can count it.
// * Read side: rd_data is the head word and is valid whenever !rd_empty
//   (first-word-fall-through); rd_en pops it.  rd_en while rd_empty is ignored.
// * Pointers are ADDR_BITS+1 bits wide; the extra bit separates full from
//   empty.  Only the gray-coded pointers cross domains, each through a 2-FF
//   synchroniser, so at most one bit changes per crossing.
// * Both resets are asynchronous-assert (the reset flops use "or negedge
//   *_rst_n") so a domain whose clock is absent still resets.  Release each
//   reset synchronously in its own domain (see adc_capture.v for the pattern).
// * The storage is read asynchronously (rd_data = mem[rd_addr]); for the
//   default 16 x 8 this maps to ECP5 distributed RAM (TRELLIS_DPR16X4).
//
// Flags are pessimistic in the usual way: wr_full may stay set for a couple of
// wr_clk cycles after a pop, rd_empty may stay set for a couple of rd_clk
// cycles after a push.  Neither can ever be optimistically wrong.

`timescale 1ns/1ps
`default_nettype none

module async_fifo #(
    parameter WIDTH     = 8,
    parameter ADDR_BITS = 4
) (
    // write side
    input  wire             wr_clk,
    input  wire             wr_rst_n,
    input  wire             wr_en,
    input  wire [WIDTH-1:0] wr_data,
    output reg              wr_full,
    output wire             wr_overflow,
    // read side
    input  wire             rd_clk,
    input  wire             rd_rst_n,
    input  wire             rd_en,
    output wire [WIDTH-1:0] rd_data,
    output reg              rd_empty
);
    localparam DEPTH = 1 << ADDR_BITS;
    localparam PW    = ADDR_BITS + 1;          // pointer width

    reg [WIDTH-1:0] mem [0:DEPTH-1];

    // pointers (binary for addressing, gray for crossing) and synchronisers
    reg  [PW-1:0] wr_bin, wr_gray;
    reg  [PW-1:0] rd_bin, rd_gray;
    reg  [PW-1:0] wq1_rd_gray, wq2_rd_gray;   // rd_gray synchronised into wr_clk
    reg  [PW-1:0] rq1_wr_gray, rq2_wr_gray;   // wr_gray synchronised into rd_clk

    // ---------------------------------------------------------------- write
    wire          wr_accept    = wr_en & ~wr_full;
    wire [PW-1:0] wr_bin_next  = wr_bin + {{(PW-1){1'b0}}, wr_accept};
    wire [PW-1:0] wr_gray_next = (wr_bin_next >> 1) ^ wr_bin_next;
    wire [PW-1:0] wr_full_ref  = {~wq2_rd_gray[PW-1:PW-2], wq2_rd_gray[PW-3:0]};

    assign wr_overflow = wr_en & wr_full;

    always @(posedge wr_clk or negedge wr_rst_n) begin
        if (!wr_rst_n) begin
            wr_bin      <= {PW{1'b0}};
            wr_gray     <= {PW{1'b0}};
            wr_full     <= 1'b0;
            wq1_rd_gray <= {PW{1'b0}};
            wq2_rd_gray <= {PW{1'b0}};
        end else begin
            wr_bin      <= wr_bin_next;
            wr_gray     <= wr_gray_next;
            wr_full     <= (wr_gray_next == wr_full_ref);
            wq1_rd_gray <= rd_gray;
            wq2_rd_gray <= wq1_rd_gray;
        end
    end

    always @(posedge wr_clk) begin
        if (wr_accept)
            mem[wr_bin[ADDR_BITS-1:0]] <= wr_data;
    end

    // ----------------------------------------------------------------- read
    wire          rd_accept    = rd_en & ~rd_empty;
    wire [PW-1:0] rd_bin_next  = rd_bin + {{(PW-1){1'b0}}, rd_accept};
    wire [PW-1:0] rd_gray_next = (rd_bin_next >> 1) ^ rd_bin_next;

    assign rd_data = mem[rd_bin[ADDR_BITS-1:0]];

    always @(posedge rd_clk or negedge rd_rst_n) begin
        if (!rd_rst_n) begin
            rd_bin      <= {PW{1'b0}};
            rd_gray     <= {PW{1'b0}};
            rd_empty    <= 1'b1;
            rq1_wr_gray <= {PW{1'b0}};
            rq2_wr_gray <= {PW{1'b0}};
        end else begin
            rd_bin      <= rd_bin_next;
            rd_gray     <= rd_gray_next;
            rd_empty    <= (rd_gray_next == rq2_wr_gray);
            rq1_wr_gray <= wr_gray;
            rq2_wr_gray <= rq1_wr_gray;
        end
    end

endmodule

`default_nettype wire
