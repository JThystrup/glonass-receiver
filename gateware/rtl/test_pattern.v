// test_pattern.v -- 4-bit incrementing sample source for link/capture tests.
//
// Plain Verilog-2005.
//
// Produces the sample stream 0,1,2,...,15,0,... on `sample`, one sample per
// `sample_valid` pulse, starting from 0 after `clear` is released.  The 4 bits
// stand in for {I1,I0,Q1,Q0} (sample[3] -> I1) so a captured pattern byte k
// must read {(2k+1) mod 16, (2k) mod 16}, i.e. 0x10 0x32 0x54 0x76 0x98 0xBA
// 0xDC 0xFE 0x10 ...
//
// Two variants, selected by parameter:
//
//   FRAC_ENABLE = 0  -- one sample every clk cycle.  Instantiate on clk_adc
//                       (the CLKOUT_19M2 domain) when the RF module is present:
//                       exercises the real sampling clock path.
//
//   FRAC_ENABLE = 1  -- one sample every ACC_MOD/ACC_INC clk cycles on
//                       average, via a fractional (phase) accumulator.  With
//                       the defaults on the 25 MHz system clock:
//                         25 MHz * 96/125 = 19.200000 MHz EXACTLY on average
//                       (25e6 and 19.2e6 have gcd 200e3, so 19.2/25 = 96/125).
//                       Because 96/125 > 1/2 the spacing between samples is
//                       either 1 or 2 clk25 cycles (40 ns or 80 ns): 67 single
//                       and 29 double gaps per 125-cycle frame (67 + 58 = 125),
//                       so the instantaneous period jitters by 40 ns p-p about
//                       the 52.08 ns nominal.  Exactly 96 samples per 125
//                       cycles, 19,200 per millisecond -- deterministic, so the
//                       host can check the capture length bit-exactly.  This
//                       variant lets the whole capture -> BRAM -> UART path be
//                       tested with NO RF module fitted.
//
// Ports
//   clk          : clock of the domain the pattern lives in
//   clear        : synchronous; while 1 the counter, accumulator and outputs
//                  are held at 0.  Release it to start at sample 0.
//   sample       : 4-bit sample value, valid on sample_valid
//   sample_valid : 1-cycle strobe per sample

`timescale 1ns/1ps
`default_nettype none

module test_pattern #(
    parameter FRAC_ENABLE = 0,
    parameter ACC_INC     = 96,
    parameter ACC_MOD     = 125
) (
    input  wire       clk,
    input  wire       clear,
    output reg  [3:0] sample,
    output reg        sample_valid
);
    // accumulator wide enough for ACC_MOD + ACC_INC
    localparam AW = $clog2(ACC_MOD + ACC_INC) + 1;
    localparam [AW-1:0] INC_W = ACC_INC;
    localparam [AW-1:0] MOD_W = ACC_MOD;

    reg  [3:0]    cnt = 4'd0;
    reg  [AW-1:0] acc = {AW{1'b0}};
    wire [AW-1:0] acc_sum = acc + INC_W;
    wire          wrap    = (acc_sum >= MOD_W);
    wire          fire    = (FRAC_ENABLE != 0) ? wrap : 1'b1;

    initial begin
        sample       = 4'd0;
        sample_valid = 1'b0;
    end

    always @(posedge clk) begin
        if (clear) begin
            cnt          <= 4'd0;
            acc          <= {AW{1'b0}};
            sample       <= 4'd0;
            sample_valid <= 1'b0;
        end else begin
            if (FRAC_ENABLE != 0)
                acc <= wrap ? (acc_sum - MOD_W) : acc_sum;
            if (fire) begin
                sample       <= cnt;
                cnt          <= cnt + 4'd1;
                sample_valid <= 1'b1;
            end else begin
                sample_valid <= 1'b0;
            end
        end
    end

endmodule

`default_nettype wire
