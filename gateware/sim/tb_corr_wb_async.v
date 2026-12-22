// tb_corr_wb_async.v -- corr_wb.v + sample_hub.v with unrelated system and sample clocks.
//
// tb_corr_wb.v runs clk96 = exactly 2 x sys, phase aligned.  This test takes the general case: clk_adc =
// CLKOUT_19M2 from the RF module, clk96 locked to it (exactly 5 x clk_adc), and sys = 48 MHz from an
// oscillator of its own -- no phase relation at all between {clk_adc, clk96} and sys.  On the carrier all
// three come from CLKOUT, but the crossings do not rely on it, and nextpnr does not time them, so this
// simulation is the check:
//
//   * clk96 half period 5.208333 ns with a small random jitter; clk_adc toggles every 5 clk96
//     edges, so clk_adc = clk96 / 5 EXACTLY (the PLL lock) whatever the jitter;
//   * sys: 48 MHz with an irrational start phase (pi ns), a static offset of +37 ppm and a slow
//     triangular drift of +/-300 ppm, plus a small random jitter: every sys/clk96 phase occurs;
//   * samples: the hub's LIVE source (src = 0): J1 pins = a clk_adc counter, registered on the
//     falling clk_adc edge by the hub, through its async FIFO (bursty output), into corr_wb's
//     FIFO and pacer (<= one pop per 5 clk96 = exactly the arrival rate);
//   * register bus: >= 100,000 bridge accesses (random IRQ_MASK write + read-back pairs, plus a
//     SAMPLE_LO read every 64 accesses that must be monotonic) while the stream runs.
//
// Checks: hub output contiguous (k, k+1, ... mod 16: no live-FIFO loss), hub order == corr_top
// input order with >= 5 clk96 between sample_valid pulses, live_drops = 0, cdc_drops = 0,
// STATUS.SAMPLE_DROP / sticky bits = 0, SAMPLE_LO == hub count after stop, every read-back equal,
// and it reports the peak occupancy of corr_wb's sample FIFO (it must stay well below 16).
//
// Parameters (iverilog -P): N_ACCESS (default 100000); ADC_FAST_PPM (default 0): when non-zero,
// clk_adc is NOT derived from clk96 but free-running that many ppm faster than clk96 / 5 -- the
// PLL lock is what bounds the FIFO, so run_all.sh runs this as a NEGATIVE check that must FAIL
// (ADC_FAST_PPM = 5000 with a short N_ACCESS: the surplus samples overflow the 16-deep FIFO).
`timescale 1ns/1ps
`default_nettype none

module tb_corr_wb_async;
    parameter integer N_ACCESS = 100000;
    parameter integer ADC_FAST_PPM = 0;

    // ---------------------------------------------------------------- clocks
    localparam real T96_HALF = 5.2083333;     // 96 MHz
    localparam real TSYS_HALF = 10.4166667;   // 48 MHz
    reg clk96 = 1'b0, clk_adc = 1'b0, clk = 1'b0;
    integer seed96 = 11, seedsys = 29;
    integer e96 = 0;
    real j;
    always begin
        j = ($random(seed96) % 21) * 0.001;   // +/- 20 ps
        #(T96_HALF + j);
        clk96 = ~clk96;
        e96 = e96 + 1;
        if (e96 == 5) begin e96 = 0; if (ADC_FAST_PPM == 0) clk_adc = ~clk_adc; end   // clk96 / 5, locked
    end
    initial if (ADC_FAST_PPM != 0) begin
        #1.2345;
        forever #(5.0 * T96_HALF / (1.0 + ADC_FAST_PPM * 1.0e-6)) clk_adc = ~clk_adc;
    end
    real drift = 0.0, ddir = 1.0, js;
    initial begin
        #3.14159265;                          // irrational start phase vs clk96
        forever begin
            js = ($random(seedsys) % 16) * 0.001;   // +/- 15 ps
            #(TSYS_HALF * (1.0 + 37.0e-6 + drift) + js);
            clk = ~clk;
            drift = drift + ddir * 2.0e-9;    // triangle: +/-300 ppm, ~1.6 ms per ramp
            if (drift > 300.0e-6) ddir = -1.0;
            if (drift < -300.0e-6) ddir = 1.0;
        end
    end

    // ---------------------------------------------------------------- RF board: J1 = counter
    reg [3:0] pins = 4'd0;
    always @(posedge clk_adc) pins <= pins + 4'd1;   // stable at the hub's falling-edge sample

    reg rst = 1'b1;
    reg         cyc = 1'b0, stb = 1'b0, we = 1'b0;
    reg  [9:0]  adr = 10'd0;
    reg  [31:0] dw = 32'd0;
    wire [31:0] dr;
    wire        ack, irq, dead;
    wire [31:0] cdc_drops, timeouts;
    reg  [1:0]  src = 2'd0;                   // S_LIVE
    reg         run = 1'b0, clear = 1'b0;
    wire        h_valid;
    wire [3:0]  h_sample;
    wire [47:0] h_index, h_count;
    wire [31:0] live_drops;
    wire        en_unused;

    sample_hub #(.SAMPLE_ON_FALLING(1'd1), .PACE_INC(2'd2), .PACE_MOD(3'd5)) hub (
        .clk(clk), .rst(rst), .clk_adc(clk_adc), .adc_pins(pins), .src(src), .run(run), .clear(clear),
        .vfe_sample_en(en_unused), .vfe_valid(1'b0), .vfe_sample(4'd0),
        .out_valid(h_valid), .out_sample(h_sample), .out_index(h_index), .count(h_count),
        .live_drops(live_drops));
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

    // ---------------------------------------------------------------- stream monitors
    reg [3:0] q_s [0:1023];
    integer q_w = 0, q_r = 0, n_in = 0, since = 100, space_err = 0, order_err = 0, contig_err = 0;
    reg [3:0] last_h = 4'd0;
    reg       have_h = 1'b0;
    integer   occ, occ_max = 0;
    // the hub conjugates the live stream (sample_hub.v LIVE_Q_INVERT: Q sign = bit 1 flipped):
    // undo it before checking that the J1 counter arrives contiguous
    wire [3:0] h_raw = h_sample ^ (hub.LIVE_Q_INVERT ? 4'b0010 : 4'b0000);
    always @(posedge clk) if (h_valid) begin
        if (have_h && h_raw != last_h + 4'd1) contig_err = contig_err + 1;
        last_h = h_raw; have_h = 1'b1;
        q_s[q_w % 1024] = h_sample; q_w = q_w + 1;
    end
    always @(posedge clk96) begin
        since = since + 1;
        if (dut.c_valid) begin
            if (since < 5) space_err = space_err + 1;
            since = 0;
            if (q_r >= q_w || q_s[q_r % 1024] != dut.c_sample) order_err = order_err + 1;
            q_r = q_r + 1; n_in = n_in + 1;
        end
        occ = q_w - q_r;                      // samples written by the hub, not yet in corr_top
        if (occ > occ_max) occ_max = occ;
    end

    reg [31:0] v, m, lo, lo_prev;
    integer k, n_acc = 0, rb_err = 0, mono_err = 0;
    initial begin
        repeat (6) @(negedge clk); rst = 1'b0; repeat (20) @(negedge clk);
        wb(0, 10'h000, 0, v); n_acc = n_acc + 1;
        if (v != 32'h434F5202) begin $display("FAIL: ID %08x", v); errors = errors + 1; end
        // the firmware's order: hub clear (resets the correlator + FIFO), correlator EN, hub run
        @(negedge clk) clear = 1'b1; @(negedge clk) clear = 1'b0;
        repeat (40) @(negedge clk);
        wb(1, 10'h002, 32'd1, v); n_acc = n_acc + 1;     // CTRL.EN
        @(negedge clk) run = 1'b1;
        lo_prev = 0;
        k = 0;
        while (n_acc < N_ACCESS) begin
            m = $random(seedsys) & 32'h3FF;
            wb(1, 10'h008, m, v);
            wb(0, 10'h008, 0, v);
            n_acc = n_acc + 2;
            if (v != m) begin
                rb_err = rb_err + 1;
                if (rb_err < 5) $display("FAIL: read-back IRQ_MASK %08x != %08x at access %0d", v, m, n_acc);
            end
            k = k + 1;
            if (k % 32 == 0) begin
                wb(0, 10'h004, 0, lo); n_acc = n_acc + 1;
                if (lo < lo_prev) begin
                    mono_err = mono_err + 1;
                    if (mono_err < 5) $display("FAIL: SAMPLE_LO went backwards %0d -> %0d", lo_prev, lo);
                end
                lo_prev = lo;
            end
        end
        @(negedge clk) run = 1'b0;
        repeat (200) @(negedge clk);          // hub FIFO drained + corr_wb FIFO drained
        wb(0, 10'h004, 0, v);
        if (v != h_count[31:0]) begin $display("FAIL: SAMPLE_LO %0d != hub count %0d", v, h_count); errors = errors + 1; end
        wb(0, 10'h003, 0, v);
        if (v[2:1] != 0) begin $display("FAIL: STATUS sticky (SAMPLE_DROP) %08x", v); errors = errors + 1; end
        if (cdc_drops != 0 || live_drops != 0 || timeouts != 0) begin
            $display("FAIL: cdc_drops %0d live_drops %0d bridge timeouts %0d", cdc_drops, live_drops, timeouts); errors = errors + 1;
        end
        if (space_err != 0 || order_err != 0 || contig_err != 0 || n_in != q_w) begin
            $display("FAIL: spacing errors %0d order errors %0d hub contiguity errors %0d, in %0d of %0d",
                     space_err, order_err, contig_err, n_in, q_w);
            errors = errors + 1;
        end
        if (occ_max > 8) begin $display("FAIL: corr_wb sample FIFO peak occupancy %0d (of 16)", occ_max); errors = errors + 1; end
        if (rb_err != 0 || mono_err != 0) errors = errors + 1;
        if (h_count < 100000) begin $display("FAIL: only %0d samples streamed", h_count); errors = errors + 1; end
        $display("tb: %0d bridge accesses (%0d read-back errors), %0d live samples, peak FIFO occupancy %0d, final sys drift %0.1f ppm",
                 n_acc, rb_err, h_count, occ_max, (37.0e-6 + drift) * 1.0e6);
        if (errors == 0) $display("PASS: tb_corr_wb_async (live clocking: clk96 = 5 x clk_adc async to sys; %0d accesses, %0d samples, 0 drops)", n_acc, h_count);
        else $display("FAIL: tb_corr_wb_async %0d errors", errors);
        $finish;
    end
endmodule

`default_nettype wire
