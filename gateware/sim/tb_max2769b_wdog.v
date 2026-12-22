// tb_max2769b_wdog.v -- self-checking testbench for max2769b_wdog (the carrier's MAX2769B master on
// the gated OSCG with the CLKOUT watchdog).
//
// Seven independent rigs run side by side, each a DUT with its own clocks and models:
//   * an OSCG at a chosen rate and a DCCA model (a clock gate with its enable latched while the clock
//     is low: no runt pulses);
//   * a behavioural MAX2769B: the 3-wire slave of tb_max2769b_spi (frames latched on SCLK rising
//     edges while CS_N is low, applied on CS_N rising), a register file for CONF1 / PLLCONF from the
//     power-on words of Table 6, and CLKOUT (19.2 MHz) driven only while CHIPEN = 1, IDLE = 0 and
//     REFOUTEN = 1 (19-5875 Rev 2 Tables 7 and 10) -- plus the fault the scenario injects;
//   * the sys PLL: LOCK after 20 us of continuous CLKOUT, lost 0.4 us after the last edge; sys
//     (48 MHz) runs only while LOCK is high, as on the carrier.
//
// Scenarios (rig, OSCG):
//   r0 healthy   2.80 MHz  CLKOUT from 50 us: one power-up sequence 2^FIRST_OK osc cycles later,
//                          nothing else; the gate closes (no clk_osc edge afterwards: FW-9)
//   r1 lostregs  2.42 MHz  CONF1 CHIPEN = 0 at power-up: attempt 1 (plain) after 2^DEAD, recovered
//   r2 stuck     2.00 MHz  CLKOUT dead until a CHIPEN 1 -> 0 -> 1 cycle with >= 100 us off: attempt 1
//                          (plain) fails, attempt 2 (CHIPEN frame, pause, eight frames) recovers
//   r3 dead      2.42 MHz  the TCXO never runs: attempts forever, alternating plain / CHIPEN cycle,
//                          windows 2^(WAIT + min(n-1, MAXSH)) checked to the cycle, the gate stays open
//   r4 runtime   2.42 MHz  healthy, then REFOUTEN is lost at 2 ms (gate closed at that time): LOCK
//                          falls, the gate opens, attempt 1 recovers, sys reads the counters
//   r5 firmware  2.42 MHz  healthy; starts from sys while the gate is closed: one start = one
//                          sequence, busy from the start to its end; a start during a requested
//                          sequence = one more; three back-to-back starts = two sequences
//   r6 fwcycle   2.42 MHz  healthy, then the front end "outputs tones" (model flag) that only a
//                          CHIPEN 1 -> 0 -> 1 with >= 100 us off clears: a plain start leaves it; a
//                          firmware cycle request (twice on consecutive sys cycles: one cycle) sends the
//                          CHIPEN frame, the pause, the eight frames, and once CLKOUT is back the eight
//                          frames again; LOCK falls meanwhile (sys stops), busy covers it, fw_cycles = 1,
//                          no restart counted, the gate closes afterwards
// Every frame is checked against the ROM sequence (or the CHIPEN = 0 frame, only directly before a
// sequence), SCLK <= 1 MHz, CS_N high >= 2 us between frames, 32 SCLK edges per frame, SCLK low
// whenever CS_N is high.  Time constants are scaled down (parameters below); the bench prints one
// final PASS or FAIL line.

`timescale 1ns / 1ps
`default_nettype none

module tb_max2769b_wdog;
    // OSCG half periods: 2.80 / 2.42 / 2.00 MHz
    localparam real H_FAST = 178.571;
    localparam real H_NOM  = 206.452;
    localparam real H_SLOW = 250.000;

    tb_wdog_rig #(.SCEN(0), .OSC_HALF(H_FAST)) r0 ();
    tb_wdog_rig #(.SCEN(1), .OSC_HALF(H_NOM))  r1 ();
    tb_wdog_rig #(.SCEN(2), .OSC_HALF(H_SLOW)) r2 ();
    tb_wdog_rig #(.SCEN(3), .OSC_HALF(H_NOM))  r3 ();
    tb_wdog_rig #(.SCEN(4), .OSC_HALF(H_NOM))  r4 ();
    tb_wdog_rig #(.SCEN(5), .OSC_HALF(H_NOM))  r5 ();
    tb_wdog_rig #(.SCEN(6), .OSC_HALF(H_NOM))  r6 ();

    localparam real T_END = 14_000_000.0;   // 14 ms

    integer total;
    initial begin
        #(T_END);
        r0.final_checks; r1.final_checks; r2.final_checks; r3.final_checks; r4.final_checks; r5.final_checks;
        r6.final_checks;
        total = r0.errors + r1.errors + r2.errors + r3.errors + r4.errors + r5.errors + r6.errors;
        if (total == 0)
            $display("PASS tb_max2769b_wdog: 7 scenarios (healthy, lost registers, stuck until CHIPEN cycle, dead TCXO, runtime loss, firmware starts, firmware CHIPEN cycle)");
        else
            $display("FAIL tb_max2769b_wdog: %0d error(s)", total);
        $finish;
    end
endmodule


module tb_wdog_rig #(
    parameter integer SCEN     = 0,
    parameter real    OSC_HALF = 206.452
);
    `include "max2769b_regs.vh"

    localparam [31:0] OFF_FRAME = MAX2769B_FRAME_0 & 32'h7FFF_FFFF;
    // DUT time constants, scaled (osc cycles = 2^x)
    localparam integer OKL = 7, FIRSTL = 11, STABL = 9, DEADL = 11, OFFL = 9, WAITL = 9, WMS = 2;
    localparam real    T_POWER   = 50_000.0;     // CLKOUT may start 50 us after configuration
    localparam real    T_OFF_MIN = 100_000.0;    // r2: CHIPEN must stay 0 this long to unstick
    localparam real    CLK_HALF  = 26.0417;      // 19.2 MHz
    localparam real    SYS_HALF  = 10.4167;      // 48 MHz

    integer errors = 0;
    task err; input [8*120-1:0] msg; begin
        $display("FAIL r%0d @%0t ns: %0s", SCEN, $time, msg);
        errors = errors + 1;
    end endtask

    // ------------------------------------------------------------------ clocks and the gate
    reg osc = 1'b0;
    always #(OSC_HALF) osc = ~osc;
    wire ce;
    reg  ce_l = 1'b1;
    always @(*) if (!osc) ce_l = ce;          // DCCA model: enable latched while the clock is low
    wire gclk = osc & ce_l;

    // ------------------------------------------------------------------ MAX2769B model
    reg        powered = 1'b0;
    reg        tcxo_dead = 1'b0;
    reg        stuck = 1'b0;
    reg        tones = 1'b0;                  // r6: the front end outputs garbage; CLKOUT unaffected
    reg [27:0] conf1 = 28'hA2919A3;           // Table 6 power-on words
    reg [27:0] pllconf = 28'h9EC0008;
    real       t_chipen_off = -1.0;
    wire clk_on = powered && !tcxo_dead && !stuck && conf1[27] && !conf1[26] && pllconf[24];
    reg clkout = 1'b0;
    always begin
        #(CLK_HALF);
        if (clk_on) clkout = ~clkout; else clkout = 1'b0;
    end

    // ------------------------------------------------------------------ sys PLL and sys clock
    reg     lock = 1'b0;
    integer lock_cnt = 0;
    real    t_edge = -1.0e9;
    always @(posedge clkout) begin
        t_edge = $realtime;
        if (lock_cnt < 384) lock_cnt = lock_cnt + 1;   // 20 us
        else lock = 1'b1;
    end
    always begin
        #200;
        if ($realtime - t_edge > 400.0) begin lock = 1'b0; lock_cnt = 0; end
    end
    reg sysraw = 1'b0;
    always #(SYS_HALF) sysraw = ~sysraw;
    reg sl = 1'b0;
    always @(*) if (!sysraw) sl = lock;
    wire clk_sys = sysraw & sl;

    // ------------------------------------------------------------------ DUT
    reg         start = 1'b0, cycle = 1'b0;
    wire        busy, done, cs_n, sclk, sdata, cfg_done, clkout_ok, led_active, led;
    wire [31:0] writes_done;
    wire [15:0] restarts, recoveries, fw_cycles;
    wire [7:0]  last_attempts, attempt;
    wire [27:0] w1, w2, w3, w4, w5;
    max2769b_wdog #(
        .OK_LOG2(OKL), .FIRST_OK_LOG2(FIRSTL), .STABLE_LOG2(STABL), .DEAD_LOG2(DEADL),
        .OFF_LOG2(OFFL), .WAIT_LOG2(WAITL), .WAIT_MAXSH(WMS)
    ) dut (
        .clk_osc(gclk), .osc_ce(ce), .pll_lock(lock), .clkout(clkout),
        .spi_cs_n(cs_n), .spi_sclk(sclk), .spi_sdata(sdata), .led_active(led_active), .led(led),
        .clk_sys(clk_sys), .start(start), .cycle(cycle), .busy(busy), .done(done),
        .writes_done(writes_done), .restarts(restarts), .recoveries(recoveries),
        .last_attempts(last_attempts), .attempt(attempt), .fw_cycles(fw_cycles), .cfg_done(cfg_done),
        .clkout_ok(clkout_ok),
        .word_conf1(w1), .word_conf2(w2), .word_pllconf(w3), .word_div(w4), .word_fdiv(w5)
    );

    // ------------------------------------------------------------------ 3-wire slave + checks
    reg  [31:0] sh = 32'd0;
    integer     nbits = 0;
    real        t_cs_fall = -1.0, t_cs_rise = -1.0e9, t_sclk_rise = -1.0e9;
    reg         seen_frame = 1'b0;
    // sequence tracking
    integer idx = 0, nseq = 0, noff = 0, nframes = 0;
    reg     pend_off = 1'b0;
    real    t_off_fall = 0.0, t_off_rise = 0.0;
    real    seq_start [0:63];
    real    seq_end   [0:63];
    reg     seq_off   [0:63];

    function [31:0] exp_frame; input integer k; begin
        exp_frame = MAX2769B_FRAMES[(MAX2769B_NUM_WRITES - 1 - k) * 32 +: 32];
    end endfunction

    always @(negedge cs_n) begin
        if (sclk !== 1'b0) err("SCLK not low when CS_N falls");
        if (seen_frame && ($realtime - t_cs_rise) < 2000.0) err("CS_N high < 2 us between frames");
        nbits = 0; sh = 32'd0; t_cs_fall = $realtime;
    end
    always @(posedge sclk) begin
        if (cs_n !== 1'b0) err("SCLK rising edge while CS_N is high");
        else begin
            if (nbits > 0 && ($realtime - t_sclk_rise) < 1000.0) err("SCLK period < 1 us");
            sh = {sh[30:0], sdata};
            nbits = nbits + 1;
        end
        t_sclk_rise = $realtime;
    end
    always @(posedge cs_n) begin
        if ($time > 0) begin
            seen_frame = 1'b1;
            if (nbits != 32) err("frame without exactly 32 SCLK edges");
            else apply_frame(sh);
        end
        t_cs_rise = $realtime;
    end
    always @(posedge osc) if (cs_n === 1'b1 && sclk !== 1'b0) err("SCLK high while CS_N high");
    initial begin #1; if (cs_n !== 1'b1 || sclk !== 1'b0 || sdata !== 1'b0) err("pads not idle (1/0/0) after configuration"); end

    task apply_frame; input [31:0] f; begin
        nframes = nframes + 1;
        // the register file
        if (f[3:0] == 4'b0000) begin
            if (conf1[27] && !f[31]) t_chipen_off = $realtime;
            if (stuck && !conf1[27] && f[31] && t_chipen_off >= 0.0 && ($realtime - t_chipen_off) >= T_OFF_MIN)
                stuck = 1'b0;
            if (tones && !conf1[27] && f[31] && t_chipen_off >= 0.0 && ($realtime - t_chipen_off) >= T_OFF_MIN)
                tones = 1'b0;
            conf1 = f[31:4];
        end else if (f[3:0] == 4'b0011)
            pllconf = f[31:4];
        // the sequence
        if (idx == 0 && f == OFF_FRAME) begin
            if (pend_off) err("two CHIPEN = 0 frames in a row");
            pend_off = 1'b1; t_off_fall = t_cs_fall; t_off_rise = $realtime; noff = noff + 1;
        end else begin
            if (f !== exp_frame(idx)) begin
                $display("FAIL r%0d: frame %0d of a sequence = 0x%08h, expected 0x%08h", SCEN, idx, f, exp_frame(idx));
                errors = errors + 1;
            end
            if (idx == 0) begin
                seq_off[nseq] = pend_off;
                seq_start[nseq] = pend_off ? t_off_fall : t_cs_fall;
                if (pend_off && (t_cs_fall - t_off_rise) < (2.0 ** OFFL) * 2.0 * OSC_HALF - 1000.0)
                    err("CHIPEN = 0 held shorter than 2^OFF_LOG2 osc cycles");
                pend_off = 1'b0;
            end
            idx = idx + 1;
            if (idx == MAX2769B_NUM_WRITES) begin
                seq_end[nseq] = $realtime;
                idx = 0;
                if (nseq < 63) nseq = nseq + 1;
            end
        end
    end endtask

    // ------------------------------------------------------------------ LED observation
    integer led_flashes = 0, led_active_rises = 0;
    always @(posedge led) led_flashes = led_flashes + 1;
    always @(posedge led_active) led_active_rises = led_active_rises + 1;
    always @(posedge osc) if (led && !led_active) err("LED flash without led_active");

    // ------------------------------------------------------------------ gate observation
    integer gclk_edges = 0;
    always @(posedge gclk) gclk_edges = gclk_edges + 1;
    integer g_mark = 0;

    // sys-side observation for r5
    reg     watch_busy = 1'b0;
    integer busy_drops = 0;
    always @(posedge clk_sys) if (watch_busy && !busy) busy_drops = busy_drops + 1;

    task sys_start; begin
        @(posedge clk_sys); #1 start = 1'b1;
        @(posedge clk_sys); #1 start = 1'b0;
    end endtask

    // ------------------------------------------------------------------ scenario drivers
    integer wd0;
    initial begin
        case (SCEN)
            1: conf1[27] = 1'b0;
            2: stuck = 1'b1;
            3: tcxo_dead = 1'b1;
            6: tones = 1'b1;
            default: ;
        endcase
        #(T_POWER) powered = 1'b1;

        if (SCEN == 0 || SCEN == 4 || SCEN == 5 || SCEN == 6) begin
            #1_450_000;                                  // t = 1.5 ms: settled, gate must be closed
            if (ce !== 1'b0) err("gate (osc_ce) still open 1.5 ms after a healthy power-up");
            g_mark = gclk_edges;
        end

        if (SCEN == 4) begin
            #500_000;                                    // t = 2.0 ms
            if (gclk_edges != g_mark) err("clk_osc toggled while the receiver ran (gate closed)");
            pllconf[24] = 1'b0;                          // the chip loses REFOUTEN: CLKOUT stops
        end

        if (SCEN == 5) begin
            #100_000;                                    // t = 1.6 ms
            if (gclk_edges != g_mark) err("clk_osc toggled while the receiver ran (gate closed)");
            wd0 = writes_done;
            sys_start;
            @(posedge clk_sys); @(posedge clk_sys);
            if (!busy) err("busy not set right after a start");
            if (done) err("done still set right after a start");
            watch_busy = 1'b1;
            wait (writes_done == wd0 + 8);               // its eight frames are on the bus
            watch_busy = 1'b0;
            if (busy_drops != 0) err("busy dropped before the requested sequence finished");
            #10_000;                                     // the master's last gap + the acknowledge
            if (busy || !done) err("after one start: busy still set or done clear");
            if (writes_done != wd0 + 8) err("one start did not give exactly 8 frames");
            #300_000;                                    // t ~ 1.9+ ms: the gate closes again
            if (ce !== 1'b0) err("gate still open after a firmware sequence");

            // a start, then another while the first is running: two sequences, busy throughout
            wd0 = writes_done;
            busy_drops = 0;
            sys_start;
            @(posedge clk_sys); @(posedge clk_sys);
            watch_busy = 1'b1;
            #20_000;
            if (!busy) err("busy clear 20 us into a requested sequence");
            sys_start;
            wait (writes_done == wd0 + 16);
            watch_busy = 1'b0;
            if (busy_drops != 0) err("busy dropped between two requested sequences");
            #10_000;
            if (busy || !done) err("after two starts: busy still set or done clear");
            #300_000;
            if (writes_done != wd0 + 16) err("start + start-while-busy did not give exactly 16 frames");

            // three starts on consecutive sys cycles: two sequences (as max2769b_spi's own queue)
            wd0 = writes_done;
            @(posedge clk_sys); #1 start = 1'b1;
            @(posedge clk_sys); #1 start = 1'b0;
            @(posedge clk_sys); #1 start = 1'b1;
            @(posedge clk_sys); #1 start = 1'b0;
            @(posedge clk_sys); #1 start = 1'b1;
            @(posedge clk_sys); #1 start = 1'b0;
            #1_500_000;
            if (writes_done != wd0 + 16) err("three back-to-back starts did not give exactly 16 frames");
            if (ce !== 1'b0) err("gate still open after the firmware tests");
            g_mark = gclk_edges;
        end

        if (SCEN == 6) begin
            #100_000;                                    // t = 1.6 ms
            if (gclk_edges != g_mark) err("clk_osc toggled while the receiver ran (gate closed)");
            // a plain sequence does not clear the tones
            wd0 = writes_done;
            sys_start;
            wait (writes_done == wd0 + 8);
            #300_000;
            if (!tones) err("fwcycle: the model's tones cleared by a plain sequence");
            if (ce !== 1'b0) err("fwcycle: gate open after the plain sequence");
            // the CHIPEN cycle, requested on two consecutive sys cycles: the second is ignored
            wd0 = writes_done;
            busy_drops = 0;
            @(posedge clk_sys); #1 cycle = 1'b1;
            @(posedge clk_sys); #1 cycle = 1'b0;
            @(posedge clk_sys); #1 cycle = 1'b1;
            @(posedge clk_sys); #1 cycle = 1'b0;
            @(posedge clk_sys); @(posedge clk_sys);
            if (!busy) err("fwcycle: busy not set right after the request");
            if (done) err("fwcycle: done still set right after the request");
            watch_busy = 1'b1;
            wait (lock === 1'b0);                        // CHIPEN = 0: CLKOUT stops, the sys PLL loses lock
            wait (lock === 1'b1);                        // CHIPEN = 1 again
            wait (writes_done == wd0 + 16);              // the cycle's eight frames + the confirming eight
            watch_busy = 1'b0;
            #10_000;                                     // the master's last gap + the acknowledge
            if (busy_drops != 0) err("fwcycle: busy dropped before the cycle had finished");
            if (busy || !done) err("fwcycle: busy still set or done clear after the cycle");
            if (fw_cycles != 1) err("fwcycle: fw_cycles != 1");
            if (tones) err("fwcycle: the CHIPEN cycle did not clear the model's tones");
            #300_000;
            if (ce !== 1'b0) err("fwcycle: gate still open after the cycle");
            g_mark = gclk_edges;
        end
    end

    // ------------------------------------------------------------------ final checks
    integer k;
    real    gap, want, tcyc;
    task final_checks; begin
        tcyc = 2.0 * OSC_HALF;
        if (SCEN != 3 && (idx != 0 || pend_off)) err("simulation ended inside a sequence");
        // the LED is the block's only during an outage: one flash per attempt, released on recovery
        if ((SCEN == 0 || SCEN == 5 || SCEN == 6) && led_active_rises != 0) err("LED taken without an outage");
        if (SCEN != 6 && fw_cycles != 0) err("fw_cycles moved without a request");
        if ((SCEN == 1 || SCEN == 2 || SCEN == 4) && (led_active_rises != 1 || led_active || led_flashes != restarts))
            err("LED: not one flash per attempt, or not released after the recovery");
        if (SCEN == 3 && (!led_active || led_flashes < nseq)) err("LED: dead TCXO without a flash per attempt");
        case (SCEN)
            0: begin
                if (nseq != 1 || noff != 0) err("healthy: expected exactly one sequence and no CHIPEN frame");
                // the power-up sequence 2^FIRST_OK cycles after CLKOUT appears (+ detection, < 64 cycles)
                want = T_POWER + (2.0 ** FIRSTL) * tcyc;
                if (nseq > 0 && (seq_start[0] < want || seq_start[0] > want + 64.0 * tcyc))
                    err("healthy: power-up sequence not 2^FIRST_OK osc cycles after CLKOUT started");
                if (writes_done != 8 || restarts != 0 || recoveries != 0 || last_attempts != 0 || !cfg_done)
                    err("healthy: sys readback (writes 8, restarts 0, recoveries 0, last 0, cfg_done 1) wrong");
                if (busy || !done) err("healthy: busy set or done clear");
                if (gclk_edges != g_mark) err("healthy: clk_osc toggled after the gate closed (FW-9)");
            end
            1: begin
                if (nseq != 2 || noff != 0) err("lostregs: expected attempt 1 (plain) + the confirming sequence");
                want = (2.0 ** DEADL) * tcyc;
                if (nseq > 0 && (seq_start[0] < want || seq_start[0] > want + 32.0 * tcyc))
                    err("lostregs: attempt 1 not 2^DEAD osc cycles after configuration");
                if (writes_done != 16 || restarts != 1 || recoveries != 1 || last_attempts != 1 || attempt != 0 || !cfg_done)
                    err("lostregs: sys readback (16, 1, 1, last 1, attempt 0, cfg_done) wrong");
                if (ce !== 1'b0) err("lostregs: gate open at the end");
            end
            2: begin
                if (nseq != 3 || noff != 1 || seq_off[0] || !seq_off[1] || seq_off[2])
                    err("stuck: expected plain attempt, CHIPEN-cycle attempt, confirming sequence");
                // writes_done counts the eight-frame sequences only (8 each); the CHIPEN frame is not one
                if (writes_done != 24 || restarts != 2 || recoveries != 1 || last_attempts != 2)
                    err("stuck: sys readback (24, 2, 1, last 2) wrong");
                if (stuck) err("stuck: the model was never unstuck");
                if (ce !== 1'b0) err("stuck: gate open at the end");
            end
            3: begin
                if (nseq < 6) err("dead: fewer than six attempts in 14 ms");
                // the counter steps when an attempt is decided, the bus shows it ~0.5 ms later
                if (dut.n_restarts != nseq && dut.n_restarts != nseq + 1) err("dead: osc restart counter != attempts seen on the bus");
                if (dut.n_recoveries != 0) err("dead: a recovery was counted");
                if (lock) err("dead: PLL locked?");
                if (ce !== 1'b1) err("dead: gate closed without lock");
                for (k = 0; k < nseq; k = k + 1) begin
                    if (seq_off[k] != (k % 2)) begin
                        $display("FAIL r3: attempt %0d kind %0d, expected %0d (odd attempts plain)", k + 1, seq_off[k], k % 2);
                        errors = errors + 1;
                    end
                    if (k + 1 < nseq) begin
                        // end of attempt k+1's eight frames -> start of attempt k+2: its window + S_DRAIN
                        gap  = (seq_start[k + 1] - seq_end[k]) / tcyc;
                        want = 2.0 ** (WAITL + ((k > WMS) ? WMS : k));
                        if (gap < want || gap > want + 24.0) begin
                            $display("FAIL r3: window after attempt %0d = %0.1f osc cycles, expected %0.0f (+24)", k + 1, gap, want);
                            errors = errors + 1;
                        end
                    end
                end
                $display("  r3 dead: %0d attempts in 14 ms, last window %0.0f osc cycles", nseq, (nseq > 1) ? (seq_start[nseq-1] - seq_end[nseq-2]) / tcyc : 0.0);
            end
            4: begin
                if (nseq != 3 || noff != 0) err("runtime: expected power-up, attempt 1, confirming sequence");
                if (nseq > 1 && seq_start[1] < 2_000_000.0 + (2.0 ** DEADL) * tcyc)
                    err("runtime: attempt before 2^DEAD of absent CLKOUT");
                if (writes_done != 24 || restarts != 1 || recoveries != 1 || last_attempts != 1)
                    err("runtime: sys readback (24, 1, 1, last 1) wrong");
                if (!pllconf[24]) err("runtime: REFOUTEN not restored");
                if (ce !== 1'b0) err("runtime: gate open at the end");
            end
            5: begin
                if (nseq != 1 + 1 + 2 + 2 || noff != 0) err("firmware: expected 6 sequences (power-up + 1 + 2 + 2)");
                if (restarts != 0 || recoveries != 0) err("firmware: a restart was counted");
                if (gclk_edges != g_mark) err("firmware: clk_osc toggled after the last test");
            end
            6: begin
                // power-up, the plain start, the cycle (CHIPEN frame first), the confirming sequence
                if (nseq != 4 || noff != 1 || seq_off[0] || seq_off[1] || !seq_off[2] || seq_off[3])
                    err("fwcycle: expected power-up, plain, CHIPEN-cycle, confirming sequences");
                if (writes_done != 32 || restarts != 0 || recoveries != 0 || last_attempts != 0 || fw_cycles != 1)
                    err("fwcycle: sys readback (writes 32, restarts 0, recoveries 0, last 0, fw_cycles 1) wrong");
                if (gclk_edges != g_mark) err("fwcycle: clk_osc toggled after the cycle");
            end
            default: ;
        endcase
        $display("  r%0d: %0d sequences (%0d CHIPEN frames), sys: writes %0d restarts %0d recoveries %0d last %0d fw_cycles %0d, %0d errors",
                 SCEN, nseq, noff, writes_done, restarts, recoveries, last_attempts, fw_cycles, errors);
    end endtask
endmodule

`default_nettype wire
