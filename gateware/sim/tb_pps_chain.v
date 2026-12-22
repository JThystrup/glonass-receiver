// tb_pps_chain.v -- the PPS output on the live sample path: sample_hub.v (live source) + corr_wb.v /
// corr_top.v + pps_gen.v, with unrelated system and sample clocks (interface v1.1).
//
// Clocks as tb_corr_wb_async.v: clk96 with jitter, clk_adc = clk96 / 5 exactly (the PLL's lock),
// sys 48 MHz with an irrational phase, +37 ppm and a +/-300 ppm triangular drift.  The J1 pins carry
// a 16-bit LFSR's low nibble (not periodic in 16 samples, so an index slip by any amount shows).
//
// The claim under test: the hub's CLKOUT-domain write index equals corr_top's g sample for sample,
// and the PPS edge lands on the CLKOUT rising edge that writes the sample with index target.
//   * every sample corr_top takes (u_corr.take) has g == the wr_index it was written into the hub's
//     FIFO with, and the same value (the hub's live conjugation undone), g counting 0, 1, 2 ... from
//     the clear -- across a stop / restart without clear (wr_index reloaded from the hub count, the
//     samples written after the stop discarded) and a 3-cycle run glitch (the arm hold)
//   * after the stream stops: SAMPLE_LO == hub count, cdc_drops == live_drops == 0, no SAMPLE_DROP
//   * PPS: one-shot at wr_index + 300 (width 10) and a period train (period 200, width 5) after the
//     restart: the pin rises at the clk_adc edge with wr_valid and wr_index == target, falls width
//     edges later; FIRED / last agree
`timescale 1ns/1ps
`default_nettype none

module tb_pps_chain;
    // ---------------------------------------------------------------- clocks
    localparam real T96_HALF = 5.2083333;
    localparam real TSYS_HALF = 10.4166667;
    reg clk96 = 1'b0, clk_adc = 1'b0, clk = 1'b0;
    integer seed96 = 5, seedsys = 17;
    integer e96 = 0;
    real j;
    always begin
        j = ($random(seed96) % 21) * 0.001;
        #(T96_HALF + j);
        clk96 = ~clk96;
        e96 = e96 + 1;
        if (e96 == 5) begin e96 = 0; clk_adc = ~clk_adc; end
    end
    real drift = 0.0, ddir = 1.0, js;
    initial begin
        #3.14159265;
        forever begin
            js = ($random(seedsys) % 16) * 0.001;
            #(TSYS_HALF * (1.0 + 37.0e-6 + drift) + js);
            clk = ~clk;
            drift = drift + ddir * 2.0e-8;
            if (drift > 300.0e-6) ddir = -1.0;
            if (drift < -300.0e-6) ddir = 1.0;
        end
    end

    // ---------------------------------------------------------------- J1: LFSR nibbles
    reg [15:0] lfsr = 16'hACE1;
    reg [3:0]  pins = 4'd0;
    always @(posedge clk_adc) begin
        lfsr <= {lfsr[14:0], lfsr[15] ^ lfsr[13] ^ lfsr[12] ^ lfsr[10]};
        pins <= lfsr[3:0];                              // stable at the hub's falling-edge sample
    end

    // ---------------------------------------------------------------- DUT chain
    reg         rst = 1'b1;
    reg         cyc = 1'b0, stb = 1'b0, we = 1'b0;
    reg  [9:0]  adr = 10'd0;
    reg  [31:0] dw = 32'd0;
    wire [31:0] dr;
    wire        ack, irq, dead;
    wire [31:0] cdc_drops, timeouts, live_drops;
    reg         run = 1'b0, clear = 1'b0;
    wire        h_valid, wr_valid, en_unused;
    wire [3:0]  h_sample;
    wire [47:0] h_index, h_count, wr_index;
    sample_hub #(.SAMPLE_ON_FALLING(1'd1), .PACE_INC(2'd2), .PACE_MOD(3'd5)) hub (
        .clk(clk), .rst(rst), .clk_adc(clk_adc), .adc_pins(pins), .src(2'd0), .run(run), .clear(clear),
        .vfe_sample_en(en_unused), .vfe_valid(1'b0), .vfe_sample(4'd0),
        .out_valid(h_valid), .out_sample(h_sample), .out_index(h_index), .count(h_count),
        .live_drops(live_drops), .wr_valid(wr_valid), .wr_index(wr_index));
    corr_wb #(.N_ENG(2'd1), .N_SLOT(3'd5), .TIMEOUT(10'd1023)) dut (
        .sys_clk(clk), .sys_rst(rst), .clk96(clk96), .clk96_rst(rst),
        .wb_cyc(cyc), .wb_stb(stb), .wb_we(we), .wb_adr(adr), .wb_dat_w(dw), .wb_dat_r(dr), .wb_ack(ack),
        .s_valid(h_valid), .s_sample(h_sample), .corr_reset(clear),
        .irq(irq), .cdc_drops(cdc_drops), .timeouts(timeouts), .dead(dead));
    reg  [47:0] p_target = 48'd0;
    reg  [31:0] p_width = 32'd10, p_period = 32'd0;
    reg         p_arm = 1'b0;
    wire        p_armed, p_late, p_running, pps;
    wire [23:0] p_fired;
    wire [47:0] p_last;
    pps_gen #(.HB_TIMEOUT(32'd48)) ppsg (
        .clk(clk), .rst(rst), .target(p_target), .width(p_width), .period(p_period), .out_en(1'b1), .invert(1'b0),
        .arm(p_arm), .st_armed(p_armed), .st_late(p_late), .st_running(p_running), .st_fired(p_fired), .st_last(p_last),
        .sclk(clk_adc), .s_valid(wr_valid), .s_index(wr_index), .s_tick(1'b1), .pin(pps));

    integer errors = 0, lat;
    task wb(input w, input [9:0] a, input [31:0] d, output [31:0] q);
        begin
            @(negedge clk); cyc = 1'b1; stb = 1'b1; we = w; adr = a; dw = d; lat = 0;
            @(posedge clk); #1;
            while (!ack) begin @(posedge clk); #1; lat = lat + 1; if (lat > 3000) begin $display("FAIL: no ack"); errors = errors + 1; disable wb; end end
            q = dr; @(posedge clk); #1; cyc = 1'b0; stb = 1'b0; we = 1'b0;
        end
    endtask

    // ---------------------------------------------------------------- write index vs g
    reg [3:0]  wv [0:4095];                             // value written with index i (slot i mod 4096)
    reg [47:0] wi [0:4095];                             // the index itself (stale-slot guard)
    integer    n_wr = 0;
    always @(posedge clk_adc) if (wr_valid) begin
        wv[wr_index % 4096] = hub.adc_s; wi[wr_index % 4096] = wr_index; n_wr = n_wr + 1;
    end
    localparam [3:0] XOR = 4'b0010;                    // sample_hub LIVE_Q_INVERT (the live source = conj)
    reg [47:0] exp_g = 48'd0, g_now;
    reg [3:0]  v_now;
    integer    n_take = 0, g_err = 0;
    always @(posedge clk96) if (dut.u_corr.take) begin
        g_now = dut.u_corr.g_next;
        v_now = dut.u_corr.spend ? dut.u_corr.sbuf : dut.u_corr.sample;
        if (g_now !== exp_g || wi[g_now % 4096] !== g_now || (wv[g_now % 4096] ^ XOR) !== v_now) begin
            if (g_err < 8) $display("FAIL: corr_top took g %0d (want %0d) value %h; hub wrote index %0d value %h there",
                                    g_now, exp_g, v_now, wi[g_now % 4096], wv[g_now % 4096] ^ XOR);
            g_err = g_err + 1;
        end
        exp_g = g_now + 48'd1; n_take = n_take + 1;
    end

    // ---------------------------------------------------------------- PPS edges on the write side
    integer    ntr = 0;
    reg [47:0] tr_idx [0:63];
    reg        tr_lvl [0:63];
    reg        tr_vld [0:63];
    reg        pprev = 1'b0, pv;
    reg [47:0] pi;
    always @(posedge clk_adc) begin
        pv = wr_valid; pi = wr_index;
        #1;
        if (pps !== pprev) begin
            tr_idx[ntr % 64] = pi; tr_vld[ntr % 64] = pv; tr_lvl[ntr % 64] = pps; ntr = ntr + 1; pprev = pps;
        end
    end
    task expect_tr(input integer i, input [47:0] idx, input lvl);
        begin
            if (i >= ntr) begin $display("FAIL: PPS transition %0d missing (%0d logged)", i, ntr); errors = errors + 1; end
            else if (tr_idx[i] !== idx || tr_lvl[i] !== lvl || tr_vld[i] !== 1'b1) begin
                $display("FAIL: PPS transition %0d: pin %0d on write index %0d (wr_valid %0d), want pin %0d on %0d",
                         i, tr_lvl[i], tr_idx[i], tr_vld[i], lvl, idx);
                errors = errors + 1;
            end
        end
    endtask
    task arm(input [47:0] t, input [31:0] w, input [31:0] p);
        begin
            @(negedge clk) begin p_target = t; p_width = w; p_period = p; p_arm = 1'b1; end
            @(negedge clk) p_arm = 1'b0;
        end
    endtask
    task wait_wr(input [47:0] idx);                     // until the sample with index idx is written
        integer guard;
        begin
            guard = 0;
            while (!(wr_valid && wr_index == idx)) begin
                @(posedge clk_adc); #2; guard = guard + 1;
                if (guard > 200000) begin $display("FAIL: write index %0d never reached (at %0d)", idx, wr_index); errors = errors + 1; disable wait_wr; end
            end
            repeat (2) @(posedge clk_adc); #2;
        end
    endtask

    reg [31:0] v;
    reg [47:0] t;
    integer k;
    initial begin
        repeat (6) @(negedge clk); rst = 1'b0; repeat (20) @(negedge clk);
        // the firmware's order: clear (stream stopped), correlator EN, run
        @(negedge clk) clear = 1'b1; @(negedge clk) clear = 1'b0;
        repeat (40) @(negedge clk);
        wb(1, 10'h002, 32'd1, v);
        @(negedge clk) run = 1'b1;
        repeat (400) @(negedge clk);

        // ---- one-shot PPS on the running stream
        t = wr_index + 48'd300;
        arm(t, 32'd10, 32'd0);
        wait_wr(t + 48'd12);
        if (ntr != 2) begin $display("FAIL: %0d PPS transitions for the one-shot, want 2", ntr); errors = errors + 1; end
        expect_tr(0, t, 1'b1); expect_tr(1, t + 48'd10, 1'b0);
        repeat (200) @(negedge clk);
        if (p_fired !== 24'd1 || p_last !== t || p_armed !== 1'b0 || p_late !== 1'b0 || p_running !== 1'b1) begin
            $display("FAIL: one-shot status fired %0d last %0d armed %0d late %0d running %0d", p_fired, p_last, p_armed, p_late, p_running);
            errors = errors + 1;
        end
        $display("tb: one-shot PPS on write index %0d (g of that sample checked in the take monitor)", t);

        // ---- stop / restart without clear: wr_index reloads from the hub count
        @(negedge clk) run = 1'b0;
        repeat (300) @(negedge clk);
        if (wr_index == h_count) $display("tb: note: no sample discarded at the stop");
        @(negedge clk) run = 1'b1;
        repeat (200) @(negedge clk);
        // a period train after the restart
        ntr = 0; pprev = pps;
        t = wr_index + 48'd300;
        arm(t, 32'd5, 32'd200);
        wait_wr(t + 48'd410);
        arm(wr_index + 48'd100000, 32'd5, 32'd0);      // stop the train
        if (ntr < 6) begin $display("FAIL: %0d PPS transitions for the train, want >= 6", ntr); errors = errors + 1; end
        for (k = 0; k < 3; k = k + 1) begin expect_tr(2 * k, t + 200 * k, 1'b1); expect_tr(2 * k + 1, t + 200 * k + 5, 1'b0); end
        $display("tb: stop / restart without clear, period train on write indices %0d + 200 k", t);

        // ---- a 3-cycle run glitch (the arm hold re-arms on an empty FIFO)
        repeat (100) @(negedge clk);
        @(negedge clk) run = 1'b0;
        repeat (3) @(negedge clk);
        @(negedge clk) run = 1'b1;
        repeat (2500) @(negedge clk);

        // ---- stop, drain, compare the counters
        @(negedge clk) run = 1'b0;
        repeat (200) @(negedge clk);
        wb(0, 10'h004, 0, v);
        if (v !== h_count[31:0] || dut.u_corr.g_next !== h_count) begin
            $display("FAIL: SAMPLE_LO %0d / g %0d != hub count %0d", v, dut.u_corr.g_next, h_count); errors = errors + 1;
        end
        wb(0, 10'h003, 0, v);
        if (v[2:1] != 0) begin $display("FAIL: corr_top STATUS sticky %08x", v); errors = errors + 1; end
        if (cdc_drops != 0 || live_drops != 0 || timeouts != 0) begin
            $display("FAIL: cdc_drops %0d live_drops %0d timeouts %0d", cdc_drops, live_drops, timeouts); errors = errors + 1;
        end
        if (g_err != 0 || n_take != h_count || n_take < 2000 || n_wr == n_take) begin
            $display("FAIL: %0d g mismatches, %0d samples taken, hub count %0d", g_err, n_take, h_count); errors = errors + 1;
        end
        $display("tb: %0d samples written, %0d taken by corr_top with g == write index, hub count %0d", n_wr, n_take, h_count);
        if (errors == 0) $display("PASS: tb_pps_chain (write index == g sample for sample incl. stop / restart and a run glitch; PPS edge on the write of sample target)");
        else $display("FAIL: tb_pps_chain %0d errors", errors);
        $finish;
    end
    initial begin #3_000_000; $display("FAIL: tb_pps_chain global timeout"); $finish; end
endmodule

`default_nettype wire
