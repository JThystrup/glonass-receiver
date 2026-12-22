// tb_sample_hub.v -- self-checking testbench for sample_hub.v + capture_stream.v source 3 (EXT).
//
// System clock 48 MHz, CLKOUT 19.2 MHz (switchable).  The capture engine takes the hub's stream
// (EXT_SRC = 1, source 3) and latches the hub index of its first stored sample; every test
// checks that the captured nibbles ARE the hub samples start_index, start_index + 1, ...
//
//   T1 pattern source   : 2-of-5 pacing = exactly 400 samples per 1000 sys cycles; captured
//                         nibble k == (start_index + k) mod 16 (pattern value = hub index mod 16
//                         after clear); count frozen after run = 0
//   T2 VFE source       : a VFE stand-in (sample k = k mod 16, output 6 cycles after sample_en);
//                         sample_en pulses >= 2 cycles apart; after stop VFE count == hub count;
//                         captured nibble k == (start_index + k) mod 16
//   T3 live ADC source  : pins = edge counter mod 16 changing 4 ns after CLKOUT rising (the
//                         MAX2769B launch), sampled on the falling edge; captured nibbles with the
//                         Q sign bit flipped back (LIVE_Q_INVERT = 1: the hub emits conj(sample),
//                         nibble ^ 4'b0010) strictly consecutive (no loss, no duplicate, and only
//                         bit 1 changed: a missing or wrong inversion breaks the sequence),
//                         live_drops = 0, rate 19.2 MSPS.  T1 / T2 check the pattern and VFE
//                         sources are NOT inverted.
//   T4 clear            : count -> 0 with run = 0
//   T5 live, no CLKOUT  : count does not move
`timescale 1ns/1ps
// adc_nibble_packer (used by capture_stream.v) lives in adc_capture.v: pull it in explicitly
`include "adc_capture.v"
`default_nettype none

module tb_sample_hub;
    localparam real TSYS = 20.8333;
    localparam real TADC = 52.0833;

    reg clk = 1'b0;
    always #(TSYS/2.0) clk = ~clk;
    reg adc_run = 1'b0;
    reg clk_adc = 1'b0;
    always begin
        #(TADC/2.0);
        if (adc_run) clk_adc = ~clk_adc; else clk_adc = 1'b0;
    end
    reg [3:0] pins = 4'd0;
    reg [3:0] edge_cnt = 4'd0;
    always @(posedge clk_adc) begin edge_cnt <= edge_cnt + 4'd1; pins <= #4 edge_cnt + 4'd1; end

    reg        rst = 1'b1;
    reg  [1:0] src = 2'd2;
    reg        run = 1'b0, clear = 1'b0;
    wire       vfe_en;
    reg        vfe_valid = 1'b0;
    reg  [3:0] vfe_sample = 4'd0;
    wire       h_valid;
    wire [3:0] h_sample;
    wire [47:0] h_index, h_count;
    wire [31:0] live_drops;

    sample_hub #(.SAMPLE_ON_FALLING(1'd1), .PACE_INC(2'd2), .PACE_MOD(3'd5), .LIVE_Q_INVERT(1'd1)) dut (   // sized as Migen writes them
        .clk(clk), .rst(rst), .clk_adc(clk_adc), .adc_pins(pins),
        .src(src), .run(run), .clear(clear),
        .vfe_sample_en(vfe_en), .vfe_valid(vfe_valid), .vfe_sample(vfe_sample),
        .out_valid(h_valid), .out_sample(h_sample), .out_index(h_index), .count(h_count),
        .live_drops(live_drops));

    // VFE stand-in: sample k = k mod 16, 6 cycles of latency, counts accepted pulses
    reg [5:0] vpipe = 6'd0;
    reg [3:0] vval [0:5];
    reg [47:0] vfe_cnt = 48'd0;
    reg        vfe_clr = 1'b0;
    integer vi, last_en;
    initial last_en = -10;
    integer cyc = 0;
    always @(posedge clk) begin
        cyc <= cyc + 1;
        vpipe <= {vpipe[4:0], vfe_en};
        for (vi = 5; vi > 0; vi = vi - 1) vval[vi] <= vval[vi-1];
        vval[0] <= vfe_cnt[3:0];
        if (vfe_clr) vfe_cnt <= 48'd0;
        else if (vfe_en) vfe_cnt <= vfe_cnt + 48'd1;
        vfe_valid <= vpipe[5];
        vfe_sample <= vval[5];
    end
    integer en_err = 0;
    always @(posedge clk) if (vfe_en) begin
        if (cyc - last_en < 2) en_err = en_err + 1;
        last_en = cyc;
    end

    // capture engine on the hub stream
    reg        c_start = 1'b0, c_stop = 1'b0;
    reg [31:0] n_words = 32'd0;
    wire [15:0] word_data;
    wire        word_valid, c_busy, c_done, c_int;
    wire [31:0] words_out, fifo_drops;
    wire [47:0] start_index;
    wire        start_index_valid;
    capture_stream #(.EXT_SRC(1)) cap (
        .clk(clk), .rst_n(~rst), .clk_adc(clk_adc),
        .adc_i1(pins[3]), .adc_i0(pins[2]), .adc_q1(pins[1]), .adc_q0(pins[0]),
        .start(c_start), .stop(c_stop), .source_sel(2'd3), .clkout_present(adc_run),
        .n_words(n_words), .word_data(word_data), .word_valid(word_valid),
        .busy(c_busy), .done(c_done), .words_out(words_out), .fifo_drops(fifo_drops),
        .use_internal(c_int),
        .ext_valid(h_valid), .ext_sample(h_sample), .ext_index(h_index),
        .start_index(start_index), .start_index_valid(start_index_valid));

    reg [15:0] got [0:1023];
    integer ngot = 0;
    always @(posedge clk) if (word_valid) begin got[ngot] = word_data; ngot = ngot + 1; end

    integer errors = 0;
    integer k, j;
    reg [47:0] c0, c1;
    reg [3:0] nib, prev;

    task capture(input integer words);
        begin
            ngot = 0; n_words = words;
            @(negedge clk) c_start = 1'b1; @(negedge clk) c_start = 1'b0;
            k = 0;
            while (c_busy || k < 3) begin @(negedge clk); k = k + 1; if (k > 200000) begin $display("FAIL: capture timeout"); errors = errors + 1; disable capture; end end
            repeat (2) @(negedge clk);            // the last word_valid coincides with busy falling
            if (!c_done || ngot != words) begin $display("FAIL: capture done=%0d words=%0d want %0d", c_done, ngot, words); errors = errors + 1; end
            if (!start_index_valid) begin $display("FAIL: start_index not latched"); errors = errors + 1; end
        end
    endtask
    task check_index_mod16(input [79:0] tag);
        begin
            for (k = 0; k < ngot * 4; k = k + 1) begin
                nib = got[k / 4] >> (4 * (k % 4));
                if (nib != ((start_index + k) & 48'hF)) begin
                    if (errors < 10) $display("FAIL: %0s nibble %0d = %0d, want (start %0d + k) mod 16 = %0d", tag, k, nib, start_index, (start_index + k) & 15);
                    errors = errors + 1;
                end
            end
        end
    endtask
    task pulse_clear;
        begin @(negedge clk) begin clear = 1'b1; vfe_clr = 1'b1; end @(negedge clk) begin clear = 1'b0; vfe_clr = 1'b0; end end
    endtask

    initial begin
        repeat (5) @(negedge clk);
        rst = 1'b0;
        repeat (5) @(negedge clk);

        // ---- T1 pattern
        src = 2'd2; pulse_clear;
        run = 1'b1;
        repeat (37) @(negedge clk);
        c0 = h_count;
        repeat (1000) @(negedge clk);
        c1 = h_count;
        if (c1 - c0 != 400) begin $display("FAIL: T1 %0d samples in 1000 sys cycles, want 400", c1 - c0); errors = errors + 1; end
        capture(100);
        check_index_mod16("T1");
        run = 1'b0;
        repeat (4) @(negedge clk); c0 = h_count;
        repeat (100) @(negedge clk);
        if (h_count != c0) begin $display("FAIL: T1 count moves with run = 0"); errors = errors + 1; end
        $display("tb: T1 pattern ok (start_index %0d, count %0d)", start_index, h_count);

        // ---- T2 VFE
        src = 2'd1; pulse_clear;
        run = 1'b1;
        repeat (523) @(negedge clk);
        capture(120);
        check_index_mod16("T2");
        run = 1'b0;
        repeat (20) @(negedge clk);
        if (vfe_cnt != h_count) begin $display("FAIL: T2 VFE count %0d != hub count %0d", vfe_cnt, h_count); errors = errors + 1; end
        if (en_err) begin $display("FAIL: T2 sample_en pulses closer than 2 cycles (%0d)", en_err); errors = errors + 1; end
        $display("tb: T2 VFE ok (VFE count = hub count = %0d)", h_count);

        // ---- T3 live ADC
        adc_run = 1'b1;
        src = 2'd0; pulse_clear;
        repeat (50) @(negedge clk);
        run = 1'b1;
        repeat (300) @(negedge clk);
        c0 = h_count;
        repeat (4800) @(negedge clk);               // 100 us
        c1 = h_count;
        if (c1 - c0 < 1915 || c1 - c0 > 1925) begin $display("FAIL: T3 %0d live samples in 100 us, want ~1920", c1 - c0); errors = errors + 1; end
        capture(200);
        for (k = 0; k < ngot * 4; k = k + 1) begin
            nib = (got[k / 4] >> (4 * (k % 4))) ^ 4'b0010;   // undo LIVE_Q_INVERT: back to the raw pins
            if (k > 0 && nib != prev + 4'd1) begin
                if (errors < 10) $display("FAIL: T3 nibble %0d = %0d after %0d (loss/duplicate or Q sign not inverted)", k, nib, prev);
                errors = errors + 1;
            end
            prev = nib;
        end
        if (live_drops != 0) begin $display("FAIL: T3 live_drops %0d", live_drops); errors = errors + 1; end
        run = 1'b0;
        repeat (20) @(negedge clk);
        c0 = h_count;
        repeat (200) @(negedge clk);
        if (h_count != c0) begin $display("FAIL: T3 count moves after stop"); errors = errors + 1; end
        $display("tb: T3 live ok (start_index %0d, count %0d)", start_index, h_count);

        // ---- T4 clear
        pulse_clear;
        repeat (3) @(negedge clk);
        if (h_count != 0) begin $display("FAIL: T4 count %0d after clear", h_count); errors = errors + 1; end

        // ---- T5 live without CLKOUT
        adc_run = 1'b0;
        repeat (20) @(negedge clk);
        run = 1'b1;
        repeat (500) @(negedge clk);
        if (h_count != 0) begin $display("FAIL: T5 count %0d without CLKOUT", h_count); errors = errors + 1; end
        run = 1'b0;

        if (errors == 0) $display("PASS: tb_sample_hub (pattern / VFE / live conj / clear / no-CLKOUT; capture start_index exact)");
        else $display("FAIL: tb_sample_hub %0d errors", errors);
        $finish;
    end
    initial begin #5_000_000; $display("FAIL: tb_sample_hub global timeout"); $finish; end
endmodule

`default_nettype wire
