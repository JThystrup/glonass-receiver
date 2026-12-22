// tb_corr_wb.v -- self-checking testbench for corr_wb.v (Wishbone + clock-domain wrapper of
// corr_top.v, N_ENG = 2 -> 10 channels) fed by sample_hub.v, as in the harness SoC:
// sys 48 MHz, clk96 = exactly 2 x sys (the sys PLL's CLKOS2), samples = the hub's pattern source.
//
//   T1 ID / CAPS (N_CH 10, N_ENG 2, N_SLOT 5) and IRQ_MASK read-back through the bridge
//   T2 samples: every hub sample reaches corr_top in order, with >= 5 clk96 cycles between
//      sample_valid pulses; after stop, SAMPLE_LO == hub count, STATUS.SAMPLE_DROP = 0,
//      cdc_drops = 0
//   T3 a LOAD (start sample 100, 1-epoch dumps) produces a record: irq (synchronised) rises,
//      DUMP_PENDING bit 0, mailbox seq marker w0>>16 == w15, EPOCH_SAMPLE ~ 100 + 19200;
//      RW1C clear -> irq falls
//   T4 corr_reset (the hub's clear) -> SAMPLE_LO = 0, IRQ_MASK = 0, CH_ENABLED = 0
//   T5 clk96 stopped: an access times out with 0xDEADC10C (timeouts = 1, dead = 1), the next
//      one fails fast; clk96 back -> the outstanding access completes, reads work again
`timescale 1ns/1ps
`default_nettype none

module tb_corr_wb;
    localparam real TSYS = 20.8333;
    reg clk = 1'b0;
    reg clk96 = 1'b0;
    reg run96 = 1'b1;
    // clk96 edges aligned to sys (same PLL): two clk96 periods per sys period
    always begin
        #(TSYS/4.0); if (run96) clk96 = ~clk96;
        #(TSYS/4.0); if (run96) clk96 = ~clk96; clk = ~clk;
    end
    reg rst = 1'b1;

    reg         cyc = 1'b0, stb = 1'b0, we = 1'b0;
    reg  [9:0]  adr = 10'd0;
    reg  [31:0] dw = 32'd0;
    wire [31:0] dr;
    wire        ack, irq, dead;
    wire [31:0] cdc_drops, timeouts;
    reg  [1:0]  src = 2'd2;
    reg         run = 1'b0, clear = 1'b0;
    wire        h_valid;
    wire [3:0]  h_sample;
    wire [47:0] h_index, h_count;
    wire [31:0] live_drops;
    wire        en_unused;

    sample_hub #(.SAMPLE_ON_FALLING(1'd1), .PACE_INC(2'd2), .PACE_MOD(3'd5)) hub (   // sized as Migen writes them
        .clk(clk), .rst(rst), .clk_adc(1'b0), .adc_pins(4'd0), .src(src), .run(run), .clear(clear),
        .vfe_sample_en(en_unused), .vfe_valid(1'b0), .vfe_sample(4'd0),
        .out_valid(h_valid), .out_sample(h_sample), .out_index(h_index), .count(h_count),
        .live_drops(live_drops));
    // parameters sized exactly as Migen writes them (the narrowest literal): the wrapper must cope
    corr_wb #(.N_ENG(2'd2), .N_SLOT(3'd5), .TIMEOUT(10'd1023)) dut (
        .sys_clk(clk), .sys_rst(rst), .clk96(clk96), .clk96_rst(rst),
        .wb_cyc(cyc), .wb_stb(stb), .wb_we(we), .wb_adr(adr), .wb_dat_w(dw), .wb_dat_r(dr), .wb_ack(ack),
        .s_valid(h_valid), .s_sample(h_sample), .corr_reset(clear),
        .irq(irq), .cdc_drops(cdc_drops), .timeouts(timeouts), .dead(dead));

    integer errors = 0, lat;
    task wb(input w, input [9:0] a, input [31:0] d, output [31:0] q);
        begin
            @(negedge clk); cyc = 1'b1; stb = 1'b1; we = w; adr = a; dw = d; lat = 0;
            @(posedge clk); #1;
            while (!ack) begin @(posedge clk); #1; lat = lat + 1; if (lat > 3000) begin $display("FAIL: no ack"); errors = errors + 1; disable wb; end end
            q = dr; @(posedge clk); #1; cyc = 1'b0; stb = 1'b0; we = 1'b0;
        end
    endtask

    // ---- sample integrity monitor: hub output order == corr_top input order, spacing >= 5
    reg [3:0] q_s [0:1023];
    integer q_w = 0, q_r = 0, n_in = 0, since = 100, space_err = 0, order_err = 0;
    always @(posedge clk) if (h_valid) begin q_s[q_w % 1024] = h_sample; q_w = q_w + 1; end
    always @(posedge clk96) begin
        since = since + 1;
        if (dut.c_valid) begin
            if (since < 5) space_err = space_err + 1;
            since = 0;
            if (q_r >= q_w || q_s[q_r % 1024] != dut.c_sample) order_err = order_err + 1;
            q_r = q_r + 1; n_in = n_in + 1;
        end
    end

    reg [31:0] v, w0, w7, w10, w15, bank;
    integer k, t0;
    initial begin
        repeat (6) @(negedge clk); rst = 1'b0; repeat (10) @(negedge clk);
        // T1
        wb(0, 10'h000, 0, v); if (v != 32'h434F5202) begin $display("FAIL: T1 ID %08x", v); errors = errors + 1; end
        wb(0, 10'h001, 0, v);
        if (v[7:0] != 8'd10 || v[11:8] != 4'd2 || v[15:12] != 4'd5) begin $display("FAIL: T1 CAPS %08x", v); errors = errors + 1; end
        wb(1, 10'h008, 32'h0000_03FF, v); wb(0, 10'h008, 0, v);
        if (v != 32'h3FF) begin $display("FAIL: T1 IRQ_MASK %08x", v); errors = errors + 1; end
        // T3 setup: LOAD channel 0 (carrier 0, nominal code rate, d = 0.5 chip, 1-epoch dumps, start 100)
        wb(1, 10'h100, 32'h0, v); wb(1, 10'h101, 32'h0, v); wb(1, 10'h102, 32'h0, v); wb(1, 10'h103, 32'h0, v);
        wb(1, 10'h104, 32'h06D0369D, v); wb(1, 10'h105, 32'h40000000, v); wb(1, 10'h106, 32'd1, v);
        wb(1, 10'h107, 32'd100, v);
        wb(1, 10'h10C, 32'd1, v);                      // CH_CTRL: LOAD
        v = 1; while (v != 0) wb(0, 10'h00E, 0, v);    // LD_PENDING
        wb(1, 10'h002, 32'd1, v);                      // CTRL.EN
        // T2 + T3: run the pattern stream for ~1.1 ms
        @(negedge clk) run = 1'b1;
        t0 = $time;
        while (!irq && ($time - t0) < 1_300_000) @(negedge clk);
        if (!irq) begin $display("FAIL: T3 no irq after 1.3 ms of samples"); errors = errors + 1; end
        wb(0, 10'h006, 0, v);
        if (v != 1) begin $display("FAIL: T3 DUMP_PENDING %08x", v); errors = errors + 1; end
        wb(0, 10'h009, 0, bank);
        wb(0, 10'h200 + {4'd0, bank[0], 4'd0}, 0, w0);
        wb(0, 10'h200 + {4'd0, bank[0], 4'd7}, 0, w7);
        wb(0, 10'h200 + {4'd0, bank[0], 4'd10}, 0, w10);
        wb(0, 10'h200 + {4'd0, bank[0], 4'd15}, 0, w15);
        if (w0[31:16] != w15[15:0] || w0[0] != 1'b1) begin $display("FAIL: T3 record w0 %08x w15 %08x", w0, w15); errors = errors + 1; end
        if (w7 < 19298 || w7 > 19302 || w10 < 19198 || w10 > 19202) begin $display("FAIL: T3 EPOCH_SAMPLE %0d N_SAMPLES %0d", w7, w10); errors = errors + 1; end
        wb(1, 10'h006, 32'h1, v);                      // RW1C
        repeat (4) @(negedge clk);
        if (irq) begin $display("FAIL: T3 irq still high after the RW1C clear"); errors = errors + 1; end
        wb(1, 10'h00C, 32'd2, v);                      // DISABLE ch 0 (no more records)
        @(negedge clk) run = 1'b0;
        repeat (40) @(negedge clk);
        wb(0, 10'h004, 0, v);
        if (v != h_count[31:0]) begin $display("FAIL: T2 SAMPLE_LO %0d != hub count %0d", v, h_count); errors = errors + 1; end
        wb(0, 10'h005, 0, v);
        if (v != 0) begin $display("FAIL: T2 SAMPLE_HI %08x", v); errors = errors + 1; end
        wb(0, 10'h003, 0, v);
        if (v[2:1] != 0) begin $display("FAIL: T2 STATUS sticky %08x", v); errors = errors + 1; end
        if (cdc_drops != 0 || space_err != 0 || order_err != 0 || n_in != q_w) begin
            $display("FAIL: T2 cdc_drops %0d spacing errors %0d order errors %0d, in %0d of %0d", cdc_drops, space_err, order_err, n_in, q_w);
            errors = errors + 1;
        end
        $display("tb: T1-T3 ok: %0d samples, record EPOCH_SAMPLE %0d", h_count, w7);
        // T4
        @(negedge clk) clear = 1'b1; @(negedge clk) clear = 1'b0;
        repeat (30) @(negedge clk);
        wb(0, 10'h004, 0, v); if (v != 0) begin $display("FAIL: T4 SAMPLE_LO %0d after reset", v); errors = errors + 1; end
        wb(0, 10'h008, 0, v); if (v != 0) begin $display("FAIL: T4 IRQ_MASK %08x after reset", v); errors = errors + 1; end
        wb(0, 10'h00D, 0, v); if (v != 0) begin $display("FAIL: T4 CH_ENABLED %08x after reset", v); errors = errors + 1; end
        // T5
        run96 = 1'b0;
        repeat (5) @(negedge clk);
        wb(0, 10'h000, 0, v);
        if (v != 32'hDEADC10C || timeouts != 1 || !dead) begin $display("FAIL: T5 timeout read %08x timeouts %0d dead %0d", v, timeouts, dead); errors = errors + 1; end
        wb(1, 10'h008, 32'h1, v);
        if (v != 32'hDEADC10C || lat > 3) begin $display("FAIL: T5 dead access %08x after %0d cycles (want fast DEAD)", v, lat); errors = errors + 1; end
        run96 = 1'b1;
        repeat (20) @(negedge clk);
        if (dead) begin $display("FAIL: T5 still dead with clk96 back"); errors = errors + 1; end
        wb(0, 10'h000, 0, v); if (v != 32'h434F5202) begin $display("FAIL: T5 ID after recovery %08x", v); errors = errors + 1; end
        wb(0, 10'h008, 0, v); if (v != 0) begin $display("FAIL: T5 dropped write reached the core (IRQ_MASK %08x)", v); errors = errors + 1; end

        if (errors == 0) $display("PASS: tb_corr_wb (bridge, CDC order/spacing, record + irq, reset, clk96-loss timeout)");
        else $display("FAIL: tb_corr_wb %0d errors", errors);
        $finish;
    end
    initial begin #4_000_000; $display("FAIL: tb_corr_wb timeout"); $finish; end
endmodule

`default_nettype wire
