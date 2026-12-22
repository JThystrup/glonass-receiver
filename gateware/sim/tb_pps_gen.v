// tb_pps_gen.v -- self-checking testbench of pps_gen.v (the PPS output, interface v1.1).
//
// Two DUTs:
//   L  the live configuration: sclk = a 19.2 MHz "CLKOUT" (+123 ppm, irrational start phase, can be
//      stopped) asynchronous to sys (48 MHz with jitter); s_valid = 1 on every sclk edge while the
//      index source runs, s_tick = 1; the index source can be preset to any 48-bit value.
//      HB_TIMEOUT is passed as a narrow literal (6'd48), as Migen would without _p32.
//   H  the harness configuration: sclk = sys; s_valid / s_index behave like the hub's out_valid /
//      out_index on a 2-of-5 pacer, s_tick = s_valid.
// The pin is logged at every sclk edge with the index of the sample that arrived on that edge, so
// every check reads "rises on index T, falls on index T + W".
//
//   T0  reset: pin low, nothing armed, RUNNING once sclk runs
//   T1  edge exactly on the target, width W sample periods (W = 7, 1, 2); FIRED, last, ARMED clears
//   T2  LATE: target == count, target in the past (sticky, ARMED clears, no pulse); the next arm
//       clears it; target = count + 1 fires on the next sample; the index sitting on the target
//       without a sample arriving (s_valid 0) is not the edge
//   T3  half range: target - count = 2^47 -> LATE, 2^47 - 1 -> armed (then replaced)
//   T4  a re-arm before the edge replaces the target (earlier and later ones); in flight: ARMED 1 LATE 0
//   T5  period: a rise every P samples, ARMED stays 1, FIRED / last follow (last = the edge produced,
//       not the next target); period < width: pin stays high until a re-arm stops the train, then
//       falls W after the last edge; a full 32-bit period (index jumped ahead between the edges)
//   T6  OUTPUT_EN 0: events counted, pin low; INVERT: low pulse; the asynchronous clear with sclk
//       stopped; the pin holds its level without sclk
//   T7  CSR crossing: two arms 2 sys cycles apart, 16 times at random phases (the second always
//       wins: it waits until the first is taken), the target rewritten right after the strobe (the
//       strobe's value is used), 40 random arms at random phases (edge and width exact)
//   T8  carry across the 32-bit halves (index 2^32 - 50 -> target 2^32 + 20; last_lo / last_hi)
//   T9  modular wrap: index 2^48 - 40, target 25 fires after the wrap; 2^48 - 60 is LATE; a period
//       train across the wrap
//   T10 RUNNING: sclk stopped -> 0 within 1.5 us, nothing fires, an arm waits (ARMED 1 LATE 0);
//       sclk back -> RUNNING 1 and the arm lands
//   T11 width 0: no pulse, the event still counts
//   T12 harness DUT: edge on the target, width in valid samples, LATE at d = 0, d = 1 fires next;
//       an arm landing on the very edge of the pending target (checked: hit and the command on one
//       edge) lets that edge happen, then the new target fires
// Mutation-checked: each of these RTL breakages fails the bench -- future test accepting
// d = 0 or d = 2^47, width off by one, hit without s_valid, no in-flight ARMED, no asynchronous clear,
// a second arm not waiting for the first, a 16-bit period, last taken from the next target, either
// priority of a coinciding arm / edge.
`timescale 1ns/1ps
`default_nettype none

module tb_pps_gen;
    localparam [47:0] HALF = 48'h8000_0000_0000;   // 2^47
    localparam [47:0] B32  = 48'h0001_0000_0000;   // 2^32

    // ---------------------------------------------------------------- clocks
    reg clk = 1'b0;
    integer seed = 7;
    real js;
    always begin
        js = ($random(seed) % 11) * 0.001;          // +/- 10 ps
        #(10.4166667 + js);
        clk = ~clk;
    end
    reg sclk_on = 1'b1;
    reg sclk = 1'b0;
    initial begin
        #3.3333333;                                 // irrational start phase
        forever begin
            #(26.0416667 * (1.0 + 123.0e-6));
            if (sclk_on) sclk = ~sclk; else sclk = 1'b0;
        end
    end

    reg rst = 1'b1;

    // ---------------------------------------------------------------- L: index source on sclk
    reg        l_run = 1'b0, l_set = 1'b0;
    reg [47:0] l_set_val = 48'd0;
    reg [47:0] l_index = 48'd0;
    wire       l_valid = l_run;
    always @(posedge sclk) begin
        if (l_set)        l_index <= l_set_val;
        else if (l_valid) l_index <= l_index + 48'd1;
    end

    // ---------------------------------------------------------------- H: hub-like source on sys
    reg        h_run = 1'b0;
    reg [2:0]  h_acc = 3'd0;
    reg        h_valid = 1'b0;
    reg [47:0] h_index = 48'd0, h_next = 48'd0;
    wire [3:0] h_sum = h_acc + 3'd2;
    always @(posedge clk) begin
        h_valid <= 1'b0;
        if (h_run) begin
            h_acc <= (h_sum >= 4'd5) ? h_sum - 4'd5 : h_sum;
            if (h_sum >= 4'd5) begin h_valid <= 1'b1; h_index <= h_next; h_next <= h_next + 48'd1; end
        end
    end

    // manual override of the H source (T12: an arm landing on the very edge of the pending target)
    reg        h_man = 1'b0, h_mv = 1'b0;
    reg [47:0] h_mi = 48'd0;
    wire       hv  = h_man ? h_mv : h_valid;
    wire [47:0] hix = h_man ? h_mi : h_index;

    // ---------------------------------------------------------------- DUTs
    reg  [47:0] target = 48'd0;
    reg  [31:0] width = 32'd1920000, period = 32'd0;
    reg         out_en = 1'b0, invert = 1'b0, arm_l = 1'b0, arm_h = 1'b0;
    wire        l_armed, l_late, l_running, l_pin, h_armed, h_late, h_running, h_pin;
    wire [23:0] l_fired, h_fired;
    wire [47:0] l_last, h_last;
    pps_gen #(.HB_TIMEOUT(6'd48)) L (
        .clk(clk), .rst(rst), .target(target), .width(width), .period(period), .out_en(out_en), .invert(invert),
        .arm(arm_l), .st_armed(l_armed), .st_late(l_late), .st_running(l_running), .st_fired(l_fired), .st_last(l_last),
        .sclk(sclk), .s_valid(l_valid), .s_index(l_index), .s_tick(1'b1), .pin(l_pin));
    pps_gen #(.HB_TIMEOUT(32'd48)) H (
        .clk(clk), .rst(rst), .target(target), .width(width), .period(period), .out_en(out_en), .invert(invert),
        .arm(arm_h), .st_armed(h_armed), .st_late(h_late), .st_running(h_running), .st_fired(h_fired), .st_last(h_last),
        .sclk(clk), .s_valid(hv), .s_index(hix), .s_tick(hv), .pin(h_pin));

    // ---------------------------------------------------------------- pin logs
    integer    l_ntr = 0, h_ntr = 0;
    reg [47:0] l_tr_idx [0:1023];
    reg        l_tr_lvl [0:1023];
    reg        l_tr_vld [0:1023];
    reg [47:0] h_tr_idx [0:1023];
    reg        h_tr_lvl [0:1023];
    reg        h_tr_vld [0:1023];
    reg        l_prev = 1'b0, h_prev = 1'b0, l_pv, h_pv;
    reg [47:0] l_pi, h_pi;
    always @(posedge sclk) begin
        l_pv = l_valid; l_pi = l_index;             // what arrives on this edge (before the NBA updates)
        #1;
        if (l_pin !== l_prev) begin
            l_tr_idx[l_ntr % 1024] = l_pi; l_tr_vld[l_ntr % 1024] = l_pv; l_tr_lvl[l_ntr % 1024] = l_pin;
            l_ntr = l_ntr + 1; l_prev = l_pin;
        end
    end
    always @(posedge clk) begin
        h_pv = hv; h_pi = hix;
        #1;
        if (h_pin !== h_prev) begin
            h_tr_idx[h_ntr % 1024] = h_pi; h_tr_vld[h_ntr % 1024] = h_pv; h_tr_lvl[h_ntr % 1024] = h_pin;
            h_ntr = h_ntr + 1; h_prev = h_pin;
        end
    end

    // ---------------------------------------------------------------- helpers
    integer errors = 0;
    integer k, n, w, guard, f0, t_us;
    reg [47:0] x, t, t2, f;
    reg [31:0] rnd;
    reg        co_hit, co_cmd;

    task settle;                                    // > one snapshot round trip + the arm handshake
        repeat (150) @(posedge clk);
    endtask
    task arm_L(input [47:0] tg, input [31:0] wd, input [31:0] pd);
        begin
            @(negedge clk) begin target = tg; width = wd; period = pd; arm_l = 1'b1; end
            @(negedge clk) arm_l = 1'b0;
        end
    endtask
    task arm_H(input [47:0] tg, input [31:0] wd, input [31:0] pd);
        begin
            @(negedge clk) begin target = tg; width = wd; period = pd; arm_h = 1'b1; end
            @(negedge clk) arm_h = 1'b0;
        end
    endtask
    task l_preset(input [47:0] v);                  // stops the source and loads v
        begin
            @(negedge sclk) begin l_run = 1'b0; l_set = 1'b1; l_set_val = v; end
            @(negedge sclk) l_set = 1'b0;
        end
    endtask
    task l_go;   begin @(negedge sclk) l_run = 1'b1; end endtask
    task l_stop; begin @(negedge sclk) l_run = 1'b0; end endtask
    task l_log_reset; begin l_ntr = 0; l_prev = l_pin; end endtask
    task h_log_reset; begin h_ntr = 0; h_prev = h_pin; end endtask
    task l_wait_to(input [47:0] idx);               // until sample idx has arrived (and been logged)
        begin
            guard = 0;
            while (l_index != idx) begin
                @(posedge sclk); guard = guard + 1;
                if (guard > 400000) begin
                    $display("FAIL: wait for index %0d timed out at %0d", idx, l_index); errors = errors + 1;
                    disable l_wait_to;
                end
            end
            @(posedge sclk); #2;
        end
    endtask
    task h_wait_to(input [47:0] idx);
        begin
            guard = 0;
            while (!(hv && hix == idx)) begin
                @(posedge clk); #0.1; guard = guard + 1;
                if (guard > 400000) begin
                    $display("FAIL: H wait for index %0d timed out at %0d", idx, h_index); errors = errors + 1;
                    disable h_wait_to;
                end
            end
            @(posedge clk); #2;
        end
    endtask
    task l_expect(input integer i, input [47:0] idx, input lvl, input integer tag);
        begin
            if (i >= l_ntr) begin
                $display("FAIL: T%0d transition %0d missing (%0d logged)", tag, i, l_ntr); errors = errors + 1;
            end else if (l_tr_idx[i] !== idx || l_tr_lvl[i] !== lvl || l_tr_vld[i] !== 1'b1) begin
                $display("FAIL: T%0d transition %0d: pin %0d on index %0d (valid %0d), want pin %0d on index %0d",
                         tag, i, l_tr_lvl[i], l_tr_idx[i], l_tr_vld[i], lvl, idx);
                errors = errors + 1;
            end
        end
    endtask
    task h_expect(input integer i, input [47:0] idx, input lvl, input integer tag);
        begin
            if (i >= h_ntr) begin
                $display("FAIL: T%0d H transition %0d missing (%0d logged)", tag, i, h_ntr); errors = errors + 1;
            end else if (h_tr_idx[i] !== idx || h_tr_lvl[i] !== lvl || h_tr_vld[i] !== 1'b1) begin
                $display("FAIL: T%0d H transition %0d: pin %0d on index %0d (valid %0d), want pin %0d on index %0d",
                         tag, i, h_tr_lvl[i], h_tr_idx[i], h_tr_vld[i], lvl, idx);
                errors = errors + 1;
            end
        end
    endtask
    task l_expect_n(input integer want, input integer tag);
        if (l_ntr != want) begin
            $display("FAIL: T%0d %0d pin transitions, want %0d", tag, l_ntr, want); errors = errors + 1;
        end
    endtask
    task l_expect_st(input armed_w, input late_w, input integer tag);
        if (l_armed !== armed_w || l_late !== late_w) begin
            $display("FAIL: T%0d status ARMED %0d LATE %0d, want %0d %0d", tag, l_armed, l_late, armed_w, late_w);
            errors = errors + 1;
        end
    endtask
    task l_pulse(input [47:0] tg, input [31:0] wd, input integer tag);   // arm, wait, check one pulse
        begin
            l_log_reset;
            arm_L(tg, wd, 32'd0);
            l_wait_to(tg + wd + 48'd3);
            l_expect_n(2, tag);
            l_expect(0, tg, 1'b1, tag);
            l_expect(1, tg + wd, 1'b0, tag);
        end
    endtask

    // ---------------------------------------------------------------- the tests
    initial begin
        repeat (8) @(negedge clk);
        if (l_pin !== 1'b0 || h_pin !== 1'b0) begin $display("FAIL: T0 pin not low in reset"); errors = errors + 1; end
        rst = 1'b0;
        settle;
        // ---- T0
        if (l_pin !== 1'b0 || l_armed !== 1'b0 || l_late !== 1'b0 || l_fired !== 0 || l_last !== 0 || l_running !== 1'b1
            || h_running !== 1'b1 || h_armed !== 1'b0) begin
            $display("FAIL: T0 after reset pin %0d armed %0d late %0d fired %0d last %0d running %0d/%0d",
                     l_pin, l_armed, l_late, l_fired, l_last, l_running, h_running);
            errors = errors + 1;
        end
        $display("tb: T0 reset ok");

        // ---- T1 edge on the target, widths 7 / 1 / 2
        out_en = 1'b1;
        l_preset(48'd1000);
        l_go;
        repeat (20) @(posedge sclk);
        t = l_index + 48'd300; l_pulse(t, 32'd7, 1);
        settle;
        if (l_fired !== 24'd1 || l_last !== t) begin
            $display("FAIL: T1 FIRED %0d last %0d, want 1 / %0d", l_fired, l_last, t); errors = errors + 1;
        end
        l_expect_st(1'b0, 1'b0, 1);
        t = l_index + 48'd200; l_pulse(t, 32'd1, 1);
        t = l_index + 48'd200; l_pulse(t, 32'd2, 1);
        settle;
        if (l_fired !== 24'd3 || l_last !== t) begin
            $display("FAIL: T1 FIRED %0d last %0d, want 3 / %0d", l_fired, l_last, t); errors = errors + 1;
        end
        $display("tb: T1 edge on target, width 7 / 1 / 2 ok (last %0d)", l_last);

        // ---- T2 LATE
        l_stop;
        @(posedge sclk); #1;
        x = l_index;                                // frozen: no sample arrives
        arm_L(x, 32'd5, 32'd0); settle; l_expect_st(1'b0, 1'b1, 2);
        arm_L(x - 48'd5, 32'd5, 32'd0); settle; l_expect_st(1'b0, 1'b1, 2);
        f0 = l_fired;
        arm_L(x + 48'd1, 32'd3, 32'd0); settle; l_expect_st(1'b1, 1'b0, 2);
        l_log_reset;
        l_go;
        l_wait_to(x + 48'd6);
        l_expect_n(2, 2); l_expect(0, x + 48'd1, 1'b1, 2); l_expect(1, x + 48'd4, 1'b0, 2);
        settle;
        if (l_fired !== f0 + 1) begin $display("FAIL: T2 LATE arms counted as edges"); errors = errors + 1; end
        l_expect_st(1'b0, 1'b0, 2);
        // the index sitting on the target without a sample arriving (s_valid 0) is not the edge
        l_stop;
        @(posedge sclk); #1;
        x = l_index;
        arm_L(x + 48'd5, 32'd3, 32'd0); settle; l_expect_st(1'b1, 1'b0, 2);
        l_log_reset;
        l_preset(x + 48'd5);
        repeat (50) @(posedge sclk); #2;
        l_expect_n(0, 2);
        l_go;
        l_wait_to(x + 48'd10);
        l_expect_n(2, 2); l_expect(0, x + 48'd5, 1'b1, 2); l_expect(1, x + 48'd8, 1'b0, 2);
        $display("tb: T2 LATE (d = 0, d < 0), cleared by the next arm, d = 1 fires next, no edge without s_valid ok");

        // ---- T3 half range
        l_stop;
        @(posedge sclk); #1;
        x = l_index;
        arm_L(x + HALF, 32'd5, 32'd0); settle; l_expect_st(1'b0, 1'b1, 3);
        arm_L(x + HALF - 48'd1, 32'd5, 32'd0); settle; l_expect_st(1'b1, 1'b0, 3);
        l_log_reset;
        arm_L(x + 48'd30, 32'd4, 32'd0); settle;
        l_go;
        l_wait_to(x + 48'd40);
        l_expect_n(2, 3); l_expect(0, x + 48'd30, 1'b1, 3); l_expect(1, x + 48'd34, 1'b0, 3);
        $display("tb: T3 half range: 2^47 LATE, 2^47 - 1 armed ok");

        // ---- T4 re-arm replaces
        x = l_index;
        l_log_reset;
        arm_L(x + 48'd2000, 32'd5, 32'd0);
        repeat (100) @(posedge sclk);
        arm_L(x + 48'd400, 32'd5, 32'd0);           // earlier
        l_wait_to(x + 48'd2100);
        l_expect_n(2, 4); l_expect(0, x + 48'd400, 1'b1, 4); l_expect(1, x + 48'd405, 1'b0, 4);
        x = l_index;
        l_log_reset;
        arm_L(x + 48'd300, 32'd5, 32'd0);
        repeat (50) @(posedge sclk);
        arm_L(x + 48'd900, 32'd5, 32'd0);           // later
        l_wait_to(x + 48'd920);
        l_expect_n(2, 4); l_expect(0, x + 48'd900, 1'b1, 4); l_expect(1, x + 48'd905, 1'b0, 4);
        // in flight: ARMED 1, LATE 0 at once, even right after a LATE
        arm_L(l_index - 48'd10, 32'd5, 32'd0); settle; l_expect_st(1'b0, 1'b1, 4);
        arm_L(l_index + 48'd5000, 32'd5, 32'd0);
        l_expect_st(1'b1, 1'b0, 4);
        settle; l_expect_st(1'b1, 1'b0, 4);
        $display("tb: T4 re-arm replaces (earlier / later), in-flight status ok");

        // ---- T5 period
        t = l_index + 48'd200;
        f0 = l_fired;
        l_log_reset;
        arm_L(t, 32'd5, 32'd37);
        l_wait_to(t + 48'd195);
        l_expect_n(12, 5);
        for (k = 0; k < 6; k = k + 1) begin
            l_expect(2 * k, t + 37 * k, 1'b1, 5);
            l_expect(2 * k + 1, t + 37 * k + 5, 1'b0, 5);
        end
        settle;
        if (l_fired - f0 < 6 || l_armed !== 1'b1) begin
            $display("FAIL: T5 FIRED +%0d ARMED %0d during a period train", l_fired - f0, l_armed); errors = errors + 1;
        end
        if ((l_last - t) % 37 != 0 || l_last < t + 48'd185 || l_last > l_index) begin
            $display("FAIL: T5 last %0d during the train (t %0d, index %0d): not the last edge produced", l_last, t, l_index);
            errors = errors + 1;
        end
        arm_L(l_index + 48'd100000, 32'd5, 32'd0);   // stop the 37-train (replaced by a far target)
        repeat (60) @(posedge sclk); #2;
        // period 3 < width 5: high from the first edge until the train is stopped
        t2 = l_index + 48'd100;
        l_log_reset;
        arm_L(t2, 32'd5, 32'd3);
        l_wait_to(t2 + 48'd60);
        l_expect_n(1, 5); l_expect(0, t2, 1'b1, 5);
        arm_L(l_index + 48'd100000, 32'd5, 32'd0);   // stop the train
        repeat (60) @(posedge sclk); #2;
        l_expect_n(2, 5);
        f = l_tr_idx[1];
        if (l_tr_lvl[1] !== 1'b0 || ((f - 48'd5 - t2) % 3) != 0 || f < t2 + 48'd60) begin
            $display("FAIL: T5 train stop: pin %0d on index %0d, want a fall 5 after an edge t2 + 3k (t2 %0d)",
                     l_tr_lvl[1], f, t2);
            errors = errors + 1;
        end
        // a full-width period (the index jumped ahead between the edges): T + P, T + 2P (carry past bit 32)
        t = l_index + 48'd100;
        l_log_reset;
        arm_L(t, 32'd3, 32'hF0F0_1234);
        for (k = 0; k < 3; k = k + 1) begin
            t2 = t + 48'hF0F0_1234 * k;
            if (k > 0) begin l_preset(t2 - 48'd30); l_go; end
            l_wait_to(t2 + 48'd5);
            l_expect(2 * k, t2, 1'b1, 5); l_expect(2 * k + 1, t2 + 48'd3, 1'b0, 5);
        end
        l_expect_n(6, 5);
        arm_L(l_index + 48'd100000, 32'd5, 32'd0);   // stop the train
        $display("tb: T5 period 37 (6 edges), period < width held high, stopped by a re-arm, 32-bit period ok");

        // ---- T6 OUTPUT_EN, INVERT, asynchronous clear
        out_en = 1'b0;
        settle;
        f0 = l_fired;
        l_log_reset;
        t = l_index + 48'd200;
        arm_L(t, 32'd5, 32'd0);
        l_wait_to(t + 48'd10);
        settle;
        l_expect_n(0, 6);
        if (l_pin !== 1'b0 || l_fired !== f0 + 1 || l_last !== t) begin
            $display("FAIL: T6 OUTPUT_EN 0: pin %0d FIRED +%0d last %0d (want 0, +1, %0d)", l_pin, l_fired - f0, l_last, t);
            errors = errors + 1;
        end
        invert = 1'b1;
        settle;
        if (l_pin !== 1'b0) begin $display("FAIL: T6 OUTPUT_EN 0 with INVERT: pin %0d", l_pin); errors = errors + 1; end
        out_en = 1'b1;
        settle;
        if (l_pin !== 1'b1) begin $display("FAIL: T6 INVERT idle level %0d, want 1", l_pin); errors = errors + 1; end
        l_log_reset;
        t = l_index + 48'd200;
        arm_L(t, 32'd6, 32'd0);
        l_wait_to(t + 48'd10);
        l_expect_n(2, 6); l_expect(0, t, 1'b0, 6); l_expect(1, t + 48'd6, 1'b1, 6);
        sclk_on = 1'b0;                              // the pin keeps its level without sclk ...
        settle;
        if (l_pin !== 1'b1) begin $display("FAIL: T6 pin %0d after sclk stopped, want 1 (held)", l_pin); errors = errors + 1; end
        @(negedge clk) out_en = 1'b0;               // ... and OUTPUT_EN 0 clears it at once
        repeat (2) @(posedge clk); #1;
        if (l_pin !== 1'b0) begin $display("FAIL: T6 OUTPUT_EN 0 with sclk stopped: pin %0d", l_pin); errors = errors + 1; end
        out_en = 1'b1;
        settle;
        if (l_pin !== 1'b0) begin $display("FAIL: T6 OUTPUT_EN 1 without sclk: pin %0d, want 0 (nothing loads it)", l_pin); errors = errors + 1; end
        sclk_on = 1'b1;
        settle;
        if (l_pin !== 1'b1) begin $display("FAIL: T6 sclk back, INVERT: pin %0d, want 1", l_pin); errors = errors + 1; end
        invert = 1'b0;
        settle;
        if (l_pin !== 1'b0) begin $display("FAIL: T6 INVERT 0: pin %0d", l_pin); errors = errors + 1; end
        $display("tb: T6 OUTPUT_EN 0 counts / pin low, INVERT low pulse, asynchronous clear without sclk ok");

        // ---- T7 CSR crossing
        // two arms 2 sys cycles apart (the second waits for the first to be taken: a second toggle inside
        // one sclk period would otherwise be lost), 16 times at random phases
        for (k = 0; k < 16; k = k + 1) begin
            rnd = $random(seed);
            #(rnd[5:0] * 0.81);
            x = l_index;
            l_log_reset;
            @(negedge clk) begin target = x + 48'd3000 + rnd[15:8]; width = 32'd5; period = 32'd0; arm_l = 1'b1; end
            @(negedge clk) arm_l = 1'b0;
            @(negedge clk) begin target = x + 48'd100; arm_l = 1'b1; end
            @(negedge clk) arm_l = 1'b0;
            l_wait_to(x + 48'd110);
            l_expect_n(2, 7); l_expect(0, x + 48'd100, 1'b1, 7); l_expect(1, x + 48'd105, 1'b0, 7);
        end
        settle;
        l_expect_st(1'b0, 1'b0, 7);
        x = l_index;
        l_log_reset;
        @(negedge clk) begin target = x + 48'd300; width = 32'd4; arm_l = 1'b1; end
        @(negedge clk) begin arm_l = 1'b0; target = x + 48'd5000; width = 32'd9; end   // not armed
        l_wait_to(x + 48'd320);
        l_expect_n(2, 7); l_expect(0, x + 48'd300, 1'b1, 7); l_expect(1, x + 48'd304, 1'b0, 7);
        for (k = 0; k < 40; k = k + 1) begin
            rnd = $random(seed);
            #(rnd[5:0] * 0.77);                      // a random phase against both clocks
            t = l_index + 48'd60 + rnd[13:6];
            w = 1 + rnd[17:14];
            l_pulse(t, w, 7);
        end
        $display("tb: T7 CSR crossing: back-to-back arms, strobe value latched, 40 random arms ok");

        // ---- T8 carry across the 32-bit halves
        l_preset(B32 - 48'd50);
        l_go;
        l_pulse(B32 + 48'd20, 32'd3, 8);
        settle;
        if (l_last !== B32 + 48'd20 || l_last[31:0] !== 32'd20 || l_last[47:32] !== 16'd1) begin
            $display("FAIL: T8 last %0h", l_last); errors = errors + 1;
        end
        $display("tb: T8 carry across bit 32 ok");

        // ---- T9 modular wrap
        l_preset(48'hFFFF_FFFF_FFFF - 48'd39);       // 2^48 - 40
        l_go;
        l_pulse(48'd25, 32'd4, 9);
        settle;
        if (l_last !== 48'd25 || l_late !== 1'b0) begin $display("FAIL: T9 last %0d late %0d", l_last, l_late); errors = errors + 1; end
        l_preset(48'hFFFF_FFFF_FFFF - 48'd39);
        arm_L(48'hFFFF_FFFF_FFFF - 48'd59, 32'd4, 32'd0); settle; l_expect_st(1'b0, 1'b1, 9);   // d = -20
        arm_L(48'd10, 32'd4, 32'd0); settle; l_expect_st(1'b1, 1'b0, 9);                        // d = 50
        l_preset(48'hFFFF_FFFF_FFFF - 48'd99);       // 2^48 - 100
        l_log_reset;
        arm_L(48'hFFFF_FFFF_FFFF - 48'd29, 32'd2, 32'd25);   // 2^48 - 30, then -5, 20, 45
        settle;
        l_go;
        l_wait_to(48'd50);
        l_expect_n(8, 9);
        for (k = 0; k < 4; k = k + 1) begin
            l_expect(2 * k, 48'hFFFF_FFFF_FFFF - 48'd29 + 25 * k, 1'b1, 9);
            l_expect(2 * k + 1, 48'hFFFF_FFFF_FFFF - 48'd27 + 25 * k, 1'b0, 9);
        end
        arm_L(l_index + 48'd100000, 32'd2, 32'd0);  // stop the train
        $display("tb: T9 wrap: fires after the wrap, LATE across it, period train across it ok");

        // ---- T10 RUNNING
        f0 = l_fired;
        @(negedge sclk) sclk_on = 1'b0;
        t_us = 0;
        while (l_running === 1'b1 && t_us < 100) begin #100; t_us = t_us + 1; end
        if (l_running !== 1'b0 || t_us > 15) begin
            $display("FAIL: T10 RUNNING %0d %0d00 ns after sclk stopped", l_running, t_us); errors = errors + 1;
        end
        x = l_index;
        arm_L(x + 48'd50, 32'd3, 32'd0);
        settle;
        l_expect_st(1'b1, 1'b0, 10);
        if (l_fired !== f0 || l_index !== x) begin $display("FAIL: T10 the sample side moved without sclk"); errors = errors + 1; end
        l_log_reset;
        sclk_on = 1'b1;
        settle;
        if (l_running !== 1'b1) begin $display("FAIL: T10 RUNNING %0d after sclk restarted", l_running); errors = errors + 1; end
        l_wait_to(x + 48'd60);
        l_expect_n(2, 10); l_expect(0, x + 48'd50, 1'b1, 10); l_expect(1, x + 48'd53, 1'b0, 10);
        $display("tb: T10 RUNNING drops %0d00 ns after sclk stops, the waiting arm lands on restart ok", t_us);

        // ---- T11 width 0
        f0 = l_fired;
        l_log_reset;
        t = l_index + 48'd200;
        arm_L(t, 32'd0, 32'd0);
        l_wait_to(t + 48'd10);
        settle;
        l_expect_n(0, 11);
        if (l_fired !== f0 + 1 || l_last !== t) begin $display("FAIL: T11 width 0: FIRED +%0d last %0d", l_fired - f0, l_last); errors = errors + 1; end
        $display("tb: T11 width 0 ok");

        // ---- T12 harness DUT (sclk = sys, 2-of-5 valid)
        h_run = 1'b1;
        repeat (100) @(posedge clk);
        h_log_reset;
        t = h_next + 48'd100;
        arm_H(t, 32'd4, 32'd0);
        h_wait_to(t + 48'd8);
        if (h_ntr != 2) begin $display("FAIL: T12 %0d H transitions, want 2", h_ntr); errors = errors + 1; end
        h_expect(0, t, 1'b1, 12); h_expect(1, t + 48'd4, 1'b0, 12);
        @(negedge clk) h_run = 1'b0;
        repeat (4) @(posedge clk);
        x = h_index;                                 // the last sample presented (as the hub's out_index)
        arm_H(x, 32'd4, 32'd0); settle;
        if (h_late !== 1'b1 || h_armed !== 1'b0) begin $display("FAIL: T12 d = 0 not LATE"); errors = errors + 1; end
        arm_H(x + 48'd1, 32'd2, 32'd0); settle;
        if (h_late !== 1'b0 || h_armed !== 1'b1) begin $display("FAIL: T12 d = 1 not armed"); errors = errors + 1; end
        h_log_reset;
        @(negedge clk) h_run = 1'b1;
        h_wait_to(x + 48'd5);
        if (h_ntr != 2) begin $display("FAIL: T12 %0d H transitions after d = 1, want 2", h_ntr); errors = errors + 1; end
        h_expect(0, x + 48'd1, 1'b1, 12); h_expect(1, x + 48'd3, 1'b0, 12);
        settle;
        if (h_running !== 1'b1 || h_fired !== 24'd2) begin $display("FAIL: T12 H running %0d fired %0d", h_running, h_fired); errors = errors + 1; end
        // an arm landing on the very edge of the pending target: that edge happens, then the new command
        // takes over (sclk = sys: the arm lands on the 4th sys edge after its strobe)
        @(negedge clk) begin h_run = 1'b0; h_man = 1'b1; h_mv = 1'b0; h_mi = 48'd5000; end
        arm_H(48'd5003, 32'd2, 32'd0); settle;
        h_log_reset;
        @(negedge clk) begin target = 48'd5100; width = 32'd2; period = 32'd0; arm_h = 1'b1; end
        @(negedge clk) arm_h = 1'b0;
        repeat (2) @(negedge clk);
        @(negedge clk) begin h_mv = 1'b1; h_mi = 48'd5003; end
        @(posedge clk) begin co_hit = H.hit; co_cmd = H.cmd_new; end
        @(negedge clk) begin h_mv = 1'b0; h_mi = 48'd5003; h_index = 48'd5003; h_next = 48'd5004; h_man = 1'b0; end
        if (!(co_hit && co_cmd)) begin $display("FAIL: T12 the arm did not land on the edge (hit %0d cmd %0d)", co_hit, co_cmd); errors = errors + 1; end
        @(negedge clk) h_run = 1'b1;
        h_wait_to(48'd5105);
        if (h_ntr != 4) begin $display("FAIL: T12 %0d H transitions around the coinciding arm, want 4", h_ntr); errors = errors + 1; end
        h_expect(0, 48'd5003, 1'b1, 12); h_expect(1, 48'd5005, 1'b0, 12);
        h_expect(2, 48'd5100, 1'b1, 12); h_expect(3, 48'd5102, 1'b0, 12);
        $display("tb: T12 harness configuration (incl. an arm landing on the pending edge) ok");

        if (errors == 0) $display("PASS: tb_pps_gen (edge on target + width, LATE incl. 2^47 boundary, re-arm, period, OUTPUT_EN / INVERT / async clear, CSR crossing, 32-bit carry, 2^48 wrap, RUNNING, harness)");
        else $display("FAIL: tb_pps_gen %0d errors", errors);
        $finish;
    end
    initial begin #20_000_000; $display("FAIL: tb_pps_gen global timeout"); $finish; end
endmodule

`default_nettype wire
