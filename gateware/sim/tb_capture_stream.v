// tb_capture_stream.v -- self-checking testbench for capture_stream.v (LiteX SoC capture front end).
//
// System clock 48 MHz, CLKOUT 19.2 MHz.  The MAX2769B model changes I1/I0/Q1/Q0 4 ns after each
// CLKOUT RISING edge (datasheet 19-5875 p.9 toc23, as tb_adc_capture.v); the data is a 15-bit
// LFSR nibble sequence indexed by the CLKOUT edge count, so the checker can locate the first
// captured sample and verify every later one.
//
// Tests (deterministic; PASS/FAIL at the end):
//   T1 pattern, no CLKOUT : internal 48 MHz * 2/5 path, 200 words = 0x3210 0x7654 0xBA98 0xFEDC ...,
//                           exact word count, 10 sys cycles per word on average (19.2 MSPS)
//   T2 ADC capture        : 300 words; word = {s(4k+3), s(4k+2), s(4k+1), s(4k)} with s = I1 I0 Q1 Q0
//                           (FW-7: byte = {s(n+1), s(n)}, word = {byte 2k+1, byte 2k}), contiguous
//   T3 pattern @ clk_adc  : CLKOUT present, source 1 -> the same pattern words
//   T4 zero source        : all words 0x0000, exact count
//   T5 stop + restart     : stop mid-capture, restart pattern -> clean pattern from word 0
//   T6 no drops           : fifo_drops == 0 throughout; busy/done semantics

`timescale 1ns/1ps

// adc_nibble_packer lives in adc_capture.v, which the -y library search cannot find by module
// name; pull the file in explicitly (-I gateware/rtl is on the include path).
`include "adc_capture.v"

module tb_capture_stream;
    localparam real TSYS = 20.8333;
    localparam real TADC = 52.0833;

    reg clk = 1'b0;
    always #(TSYS/2.0) clk = ~clk;

    reg adc_run = 1'b0;
    reg clk_adc = 1'b0;
    always begin
        #(TADC/2.0);
        if (adc_run) clk_adc = ~clk_adc;
        else         clk_adc = 1'b0;
    end

    // ADC model: pins change 4 ns after each rising edge; sample index = edge count
    reg  [14:0] lfsr = 15'h1ACE;
    reg  [3:0]  pins = 4'd0;
    integer     edge_n = 0;
    reg  [3:0]  model [0:65535];
    always @(posedge clk_adc) begin
        #4.0;
        lfsr = {lfsr[13:0], lfsr[14] ^ lfsr[13]};
        pins = lfsr[3:0];
        model[edge_n & 16'hFFFF] = lfsr[3:0];
        edge_n = edge_n + 1;
    end

    reg        rst_n = 1'b0;
    reg        start = 1'b0, stop = 1'b0;
    reg [1:0]  source_sel = 2'd0;
    reg        clkout_present = 1'b0;
    reg [31:0] n_words = 32'd0;
    wire [15:0] word_data;
    wire        word_valid, busy, done, use_internal;
    wire [31:0] words_out, fifo_drops;

    capture_stream dut (
        .clk(clk), .rst_n(rst_n), .clk_adc(clk_adc),
        .adc_i1(pins[3]), .adc_i0(pins[2]), .adc_q1(pins[1]), .adc_q0(pins[0]),
        .start(start), .stop(stop), .source_sel(source_sel), .clkout_present(clkout_present),
        .n_words(n_words), .word_data(word_data), .word_valid(word_valid),
        .busy(busy), .done(done), .words_out(words_out), .fifo_drops(fifo_drops),
        .use_internal(use_internal),
        .ext_valid(1'b0), .ext_sample(4'd0), .ext_index(48'd0),   // EXT_SRC = 0: source 3 = zero
        .start_index(), .start_index_valid());

    // collector
    reg [15:0] got [0:4095];
    integer    ngot = 0;
    integer    cyc = 0, first_cyc = 0, last_cyc = 0;
    always @(posedge clk) begin
        cyc <= cyc + 1;
        if (word_valid) begin
            if (ngot == 0) first_cyc = cyc;
            last_cyc = cyc;
            if (ngot < 4096) got[ngot] = word_data;
            ngot = ngot + 1;
        end
    end

    integer errors = 0;
    task fail(input [8*64-1:0] msg);
        begin
            $display("FAIL: %0s", msg);
            errors = errors + 1;
        end
    endtask

    task pulse_start;
        begin
            @(negedge clk); start = 1'b1; @(negedge clk); start = 1'b0;
        end
    endtask

    task wait_done(input integer max_cycles);
        integer k;
        begin
            k = 0;
            while (busy !== 1'b0 || k < 3) begin
                @(posedge clk); k = k + 1;
                if (k > max_cycles) begin
                    fail("timeout waiting for capture");
                    k = 0; disable wait_done;
                end
            end
        end
    endtask

    function [15:0] pat_word(input integer k);
        reg [3:0] n0;
        begin
            n0 = (4 * k) % 16;   // pattern sample index 4k mod 16 (0, 4, 8, 12)
            pat_word = {n0 + 4'd3, n0 + 4'd2, n0 + 4'd1, n0};
        end
    endfunction

    task check_pattern(input integer n, input [8*16-1:0] tag);
        integer k;
        begin
            if (ngot != n) begin
                $display("  %0s: got %0d words, want %0d", tag, ngot, n);
                fail("pattern word count");
            end
            for (k = 0; k < n && k < 4096; k = k + 1)
                if (got[k] !== pat_word(k)) begin
                    $display("  %0s: word %0d = %h want %h", tag, k, got[k], pat_word(k));
                    fail("pattern word value");
                    k = n;
                end
        end
    endtask

    integer k, off, found, j;
    initial begin
        repeat (10) @(posedge clk);
        rst_n = 1'b1;
        repeat (10) @(posedge clk);

        // ---------------------------------------------------------------- T1
        ngot = 0; source_sel = 2'd1; clkout_present = 1'b0; n_words = 200;
        pulse_start;
        wait_done(20000);
        check_pattern(200, "T1");
        if (!done) fail("T1 done not set");
        if (!use_internal) fail("T1 internal path not used");
        if (words_out != 200) fail("T1 words_out");
        // 200 words x 4 samples at 2/5 per cycle -> 10 cycles/word; first..last spans 199 words
        if ((last_cyc - first_cyc) < 1990 - 3 || (last_cyc - first_cyc) > 1990 + 3) begin
            $display("  T1: %0d cycles for 199 word intervals (want 1990)", last_cyc - first_cyc);
            fail("T1 rate is not 19.2 MSPS");
        end
        $display("T1 pattern/no CLKOUT: %0d words, %0d cycles per 199 words", ngot, last_cyc - first_cyc);

        // ---------------------------------------------------------------- T2
        adc_run = 1'b1;
        repeat (200) @(posedge clk);
        clkout_present = 1'b1;
        ngot = 0; source_sel = 2'd0; n_words = 300;
        pulse_start;
        wait_done(40000);
        if (ngot != 300) fail("T2 word count");
        if (use_internal) fail("T2 used the internal path");
        // locate the first captured sample in the model sequence
        found = -1;
        for (off = 0; off < edge_n && found < 0; off = off + 1)
            if (got[0] == {model[off+3], model[off+2], model[off+1], model[off]} &&
                got[1] == {model[off+7], model[off+6], model[off+5], model[off+4]} &&
                got[2] == {model[off+11], model[off+10], model[off+9], model[off+8]})
                found = off;
        if (found < 0) fail("T2 first word not found in the ADC sequence");
        else begin
            for (k = 0; k < 300; k = k + 1) begin
                j = found + 4 * k;
                if (got[k] !== {model[j+3], model[j+2], model[j+1], model[j]}) begin
                    $display("  T2: word %0d = %h want %h", k, got[k], {model[j+3], model[j+2], model[j+1], model[j]});
                    fail("T2 ADC word mismatch");
                    k = 300;
                end
            end
        end
        $display("T2 ADC: %0d words contiguous from model sample %0d", ngot, found);

        // ---------------------------------------------------------------- T3
        ngot = 0; source_sel = 2'd1; n_words = 64;
        pulse_start;
        wait_done(40000);
        check_pattern(64, "T3");
        if (use_internal) fail("T3 should use the clk_adc pattern");
        $display("T3 pattern@clk_adc: %0d words", ngot);

        // ---------------------------------------------------------------- T4
        ngot = 0; source_sel = 2'd2; n_words = 50;
        pulse_start;
        wait_done(40000);
        if (ngot != 50) fail("T4 word count");
        for (k = 0; k < 50; k = k + 1) if (got[k] !== 16'h0000) begin fail("T4 non-zero word"); k = 50; end
        $display("T4 zero: %0d words", ngot);

        // ---------------------------------------------------------------- T5
        ngot = 0; source_sel = 2'd1; n_words = 1000;
        pulse_start;
        repeat (300) @(posedge clk);
        @(negedge clk); stop = 1'b1; @(negedge clk); stop = 1'b0;
        repeat (5) @(posedge clk);
        if (busy) fail("T5 busy after stop");
        if (done) fail("T5 done after stop");
        repeat (50) @(posedge clk);
        ngot = 0; n_words = 40;
        pulse_start;
        wait_done(40000);
        check_pattern(40, "T5");
        $display("T5 stop/restart: %0d clean words", ngot);

        // ---------------------------------------------------------------- T6
        if (fifo_drops != 0) begin
            $display("  fifo_drops = %0d", fifo_drops);
            fail("T6 drops");
        end

        if (errors == 0) $display("PASS: tb_capture_stream (T1..T6)");
        else             $display("FAIL: tb_capture_stream, %0d error(s)", errors);
        $finish;
    end

    initial begin
        #5_000_000;
        $display("FAIL: global timeout");
        $finish;
    end
endmodule
