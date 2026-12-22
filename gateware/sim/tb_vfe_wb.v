// tb_vfe_wb.v -- self-checking testbench for vfe_wb.v (Wishbone wrapper of sim_frontend.v) driven
// by sample_hub.v, as in the harness SoC (N_CH = 10, M = 2, 48 MHz).
//
//   * ID over Wishbone = {0x5346, N_CH 10, M 2, version 1}; CTRL read-back
//   * the hub's 2-of-5 sample_en: after a run + stop, the VFE's SAMPLE_CNT (LO read latches HI)
//     equals the hub's count exactly, STATUS.EN_ERR = 0
//   * 11 back-to-back REC_PUSH writes (one bus_we each) queue exactly one record
//   * every access acks exactly once, 3 cycles after the strobe
`timescale 1ns/1ps
`default_nettype none

module tb_vfe_wb;
    localparam real TSYS = 20.8333;
    reg clk = 1'b0;
    always #(TSYS/2.0) clk = ~clk;
    reg rst = 1'b1;

    reg         cyc = 1'b0, stb = 1'b0, we = 1'b0;
    reg  [7:0]  adr = 8'd0;
    reg  [31:0] dw = 32'd0;
    wire [31:0] dr;
    wire        ack;
    wire        en, sv, virq;
    wire [3:0]  smp;
    reg  [1:0]  src = 2'd1;
    reg         run = 1'b0, clear = 1'b0;
    wire        h_valid;
    wire [3:0]  h_sample;
    wire [47:0] h_index, h_count;
    wire [31:0] live_drops;

    // parameters sized exactly as Migen writes them (the narrowest literal)
    vfe_wb #(.N_CH(4'd10), .M(2'd2)) dut (
        .clk(clk), .rst(rst), .wb_cyc(cyc), .wb_stb(stb), .wb_we(we), .wb_adr(adr),
        .wb_dat_w(dw), .wb_dat_r(dr), .wb_ack(ack),
        .sample_en(en), .sample_valid(sv), .sample(smp), .irq(virq));
    sample_hub #(.SAMPLE_ON_FALLING(1'd1), .PACE_INC(2'd2), .PACE_MOD(3'd5)) hub (   // sized as Migen writes them
        .clk(clk), .rst(rst), .clk_adc(1'b0), .adc_pins(4'd0), .src(src), .run(run), .clear(clear),
        .vfe_sample_en(en), .vfe_valid(sv), .vfe_sample(smp),
        .out_valid(h_valid), .out_sample(h_sample), .out_index(h_index), .count(h_count),
        .live_drops(live_drops));

    integer errors = 0, lat, nacks = 0;
    always @(posedge clk) if (ack) nacks = nacks + 1;
    task wb(input w, input [7:0] a, input [31:0] d, output [31:0] q);
        begin
            @(negedge clk); cyc = 1'b1; stb = 1'b1; we = w; adr = a; dw = d; lat = 0;
            @(posedge clk); #1;
            while (!ack) begin @(posedge clk); #1; lat = lat + 1; if (lat > 50) begin $display("FAIL: no ack"); errors = errors + 1; disable wb; end end
            // a Wishbone master samples ack at the NEXT edge and ends the cycle there
            q = dr; @(posedge clk); #1; cyc = 1'b0; stb = 1'b0; we = 1'b0;
            if (lat != 2) begin $display("FAIL: ack latency %0d cycles after the first edge (want 2)", lat); errors = errors + 1; end
        end
    endtask
    reg [31:0] v;
    integer k, n0;
    initial begin
        repeat (5) @(negedge clk); rst = 1'b0; repeat (3) @(negedge clk);
        wb(0, 8'h0D, 0, v);
        if (v != 32'h53460A21) begin $display("FAIL: ID %08x (want 53460A21)", v); errors = errors + 1; end
        wb(1, 8'h00, 32'h8000_0002, v);             // SOFT_RESET, noise on
        @(negedge clk) clear = 1'b1; @(negedge clk) clear = 1'b0;
        wb(1, 8'h00, 32'h0000_0003, v);             // RUN, noise on
        wb(0, 8'h00, 0, v);
        if (v[1:0] != 2'b11) begin $display("FAIL: CTRL read-back %08x", v); errors = errors + 1; end
        run = 1'b1;
        repeat (2503) @(negedge clk);
        run = 1'b0;
        repeat (20) @(negedge clk);
        wb(0, 8'h06, 0, v);
        if (v != h_count[31:0] || h_count == 0) begin $display("FAIL: VFE SAMPLE_CNT_LO %0d, hub count %0d", v, h_count); errors = errors + 1; end
        wb(0, 8'h07, 0, v);
        if (v != 0) begin $display("FAIL: SAMPLE_CNT_HI %08x", v); errors = errors + 1; end
        wb(0, 8'h01, 0, v);
        if (v[7]) begin $display("FAIL: STATUS.EN_ERR set (%08x)", v); errors = errors + 1; end
        // one record: 11 back-to-back REC_PUSH writes (apply_at far ahead, channel 0, mask AMP: it stays pending with the stream stopped)
        n0 = nacks;
        wb(1, 8'h08, 32'h0100_0000, v);
        wb(1, 8'h08, 32'h0000_0100, v);             // w1: mask AMP (bit 8), channel 0: stays pending
        for (k = 2; k < 11; k = k + 1) wb(1, 8'h08, 32'd0, v);
        repeat (40) @(negedge clk);
        wb(0, 8'h01, 0, v);
        if (v[12:8] + v[2] != 1) begin $display("FAIL: STATUS %08x: queued %0d + pending %0d != 1 record", v, v[12:8], v[2]); errors = errors + 1; end
        if (v[4]) begin $display("FAIL: REC_OVF"); errors = errors + 1; end
        if (nacks - n0 != 12) begin $display("FAIL: %0d acks for 12 accesses", nacks - n0); errors = errors + 1; end
        if (errors == 0) $display("PASS: tb_vfe_wb (ID, CTRL, SAMPLE_CNT == hub count %0d, REC_PUSH, 3-cycle acks)", h_count);
        else $display("FAIL: tb_vfe_wb %0d errors", errors);
        $finish;
    end
    initial begin #2_000_000; $display("FAIL: tb_vfe_wb timeout"); $finish; end
endmodule

`default_nettype wire
