// tb_max2769b_spi.v -- self-checking testbench for max2769b_spi.
//
// Contains a behavioural MAX2769B 3-wire slave built from the datasheet (19-5875 Rev 2):
//   * latches SDATA on every SCLK rising edge while CS is low        (pin 9, p.11)
//   * a frame is the 32 bits between CS falling and CS rising        (pin 10, p.12; p.17)
//   * frame = D27..D0 then A3..A0, MSB first                         (p.17, Figure 5 p.18)
//   * checks tCSS, tDS, tDH, tCH, tCL, tCSH, tCSW against Table 4 (p.18) typical values
// and compares every reassembled (address, data) pair against max2769b_regs.vh.
//
// Also checks: CS_N high at t=0 and while idle, SCLK idles low, SCLK <= 1 MHz, inter-frame
// gap >= 2 us, auto-start timing, start rising-edge behaviour (held level = one run), a start
// during a run is remembered, busy/done/writes_done bookkeeping, and the word_* readbacks.
//
// Build/run (from the repo root, tools on PATH):
//   iverilog -g2005 -o build/tb_max2769b_spi.vvp -I gateware/rtl \
//       gateware/rtl/max2769b_spi.v gateware/sim/tb_max2769b_spi.v
//   vvp -n build/tb_max2769b_spi.vvp
// Prints exactly one final line starting with PASS or FAIL.

`timescale 1ns / 1ps
`default_nettype none

`define ERR(msg) begin $display("FAIL @%0t ns: %s", $time, msg); errors = errors + 1; end

module tb_max2769b_spi;

    `include "max2769b_regs.vh"

    // Table 4 (p.18) typical requirements, ns
    localparam real T_CSS = 10.0;
    localparam real T_DS  = 10.0;
    localparam real T_DH  = 10.0;
    localparam real T_CH  = 25.0;
    localparam real T_CL  = 25.0;
    localparam real T_CSH = 10.0;
    // Design requirements
    localparam real SCLK_MIN_PERIOD_NS = 1000.0;   // SCLK <= 1 MHz
    localparam real GAP_MIN_NS         = 2000.0;   // CS_N high >= 2 us between frames

    localparam integer CLK_HZ           = 25_000_000;
    localparam real    CLK_PERIOD_NS    = 40.0;
    localparam integer AUTOSTART_CYCLES = 600;     // sim stand-in for the 10 ms (250,000 cycle) default
    localparam integer NUM              = MAX2769B_NUM_WRITES;

    reg clk25 = 1'b0;
    reg rst_n = 1'b0;
    reg start = 1'b0;

    wire        busy, done, spi_cs_n, spi_sclk, spi_sdata;
    wire [27:0] word_conf1, word_conf2, word_pllconf, word_div, word_fdiv;
    wire [31:0] writes_done;

    max2769b_spi #(
        .CLK_HZ          (CLK_HZ),
        .SCLK_HZ         (1_000_000),
        .GAP_US          (2),
        .AUTOSTART_CYCLES(AUTOSTART_CYCLES)
    ) dut (
        .clk25       (clk25),
        .rst_n       (rst_n),
        .start       (start),
        .busy        (busy),
        .done        (done),
        .spi_cs_n    (spi_cs_n),
        .spi_sclk    (spi_sclk),
        .spi_sdata   (spi_sdata),
        .word_conf1  (word_conf1),
        .word_conf2  (word_conf2),
        .word_pllconf(word_pllconf),
        .word_div    (word_div),
        .word_fdiv   (word_fdiv),
        .writes_done (writes_done)
    );

    always #(CLK_PERIOD_NS / 2.0) clk25 = ~clk25;

    integer errors = 0;

    // ------------------------------------------------------------------
    // Expected values, straight from the generated ROM
    // ------------------------------------------------------------------
    function [31:0] exp_frame;
        input integer k;                                  // k-th frame ever received
        begin
            exp_frame = MAX2769B_FRAMES[(NUM - 1 - (k % NUM)) * 32 +: 32];
        end
    endfunction

    function [27:0] exp_word;
        input integer k;
        begin
            exp_word = MAX2769B_WORDS[(NUM - 1 - (k % NUM)) * 28 +: 28];
        end
    endfunction

    function [3:0] exp_addr;
        input integer k;
        begin
            exp_addr = MAX2769B_ADDRS[(NUM - 1 - (k % NUM)) * 4 +: 4];
        end
    endfunction

    // ------------------------------------------------------------------
    // Behavioural MAX2769B slave + timing monitor
    // ------------------------------------------------------------------
    reg  [31:0] sh          = 32'd0;
    integer     nbits       = 0;
    integer     frames_rx   = 0;
    integer     frames_bad  = 0;
    reg         cs_seen_low = 1'b0;

    real t_cs_fall          = -1.0e9;
    real t_cs_rise          = -1.0e9;
    real t_sclk_rise        = -1.0e9;
    real t_sclk_rise_prev   = -1.0e9;
    real t_sclk_fall        = -1.0e9;
    real t_sdata_change     = -1.0e9;
    real min_sclk_period    =  1.0e9;
    real max_sclk_period    =  0.0;
    real min_gap            =  1.0e9;

    // frame start
    always @(negedge spi_cs_n) begin
        if (rst_n) begin
            if (spi_sclk !== 1'b0) `ERR("SCLK not low when CS_N falls (Figure 5 shows SCLK low at tCSS)")
            if (cs_seen_low) begin
                // tCSW: CS high pulse width >= 1 clock (Table 4); design wants >= 2 us
                if ($realtime - t_cs_rise < GAP_MIN_NS) `ERR("inter-frame CS_N-high gap shorter than 2 us")
                if ($realtime - t_cs_rise < min_gap) min_gap = $realtime - t_cs_rise;
            end
            cs_seen_low      = 1'b1;
            nbits            = 0;
            sh               = 32'd0;
            t_cs_fall        = $realtime;
            t_sclk_rise_prev = -1.0e9;
        end
    end

    // latch on the rising edge (pin 9, p.11)
    always @(posedge spi_sclk) begin
        if (spi_cs_n !== 1'b0) begin
            `ERR("SCLK rising edge while CS_N is high")
        end else begin
            sh    = {sh[30:0], spi_sdata};
            nbits = nbits + 1;
            if (nbits == 1 && ($realtime - t_cs_fall) < T_CSS)   `ERR("tCSS violated: CS_N fall -> first SCLK rise < 10 ns")
            if (($realtime - t_sdata_change) < T_DS)            `ERR("tDS violated: SDATA changed < 10 ns before SCLK rise")
            if (($realtime - t_sclk_fall) < T_CL && nbits > 1)   `ERR("tCL violated: SCLK low < 25 ns")
            if (t_sclk_rise_prev > 0.0) begin
                if (($realtime - t_sclk_rise_prev) < SCLK_MIN_PERIOD_NS) `ERR("SCLK period < 1 us (SCLK above 1 MHz)")
                if (($realtime - t_sclk_rise_prev) < min_sclk_period) min_sclk_period = $realtime - t_sclk_rise_prev;
                if (($realtime - t_sclk_rise_prev) > max_sclk_period) max_sclk_period = $realtime - t_sclk_rise_prev;
            end
            t_sclk_rise_prev = $realtime;
        end
        t_sclk_rise = $realtime;
    end

    always @(negedge spi_sclk) begin
        if (rst_n && ($realtime - t_sclk_rise) < T_CH) `ERR("tCH violated: SCLK high < 25 ns")
        t_sclk_fall = $realtime;
    end

    always @(spi_sdata) begin
        // tDH: SDATA must be held >= 10 ns after the latching edge
        if (spi_cs_n === 1'b0 && ($realtime - t_sclk_rise) < T_DH) `ERR("tDH violated: SDATA changed < 10 ns after SCLK rise")
        t_sdata_change = $realtime;
    end

    // frame end: "Set CS high when the loading action is completed" (pin 10, p.12)
    always @(posedge spi_cs_n) begin
        if (rst_n && cs_seen_low) begin
            if (($realtime - t_sclk_rise) < T_CSH) `ERR("tCSH violated: last SCLK rise -> CS_N rise < 10 ns")
            if (nbits != 32) begin
                $display("FAIL frame %0d: %0d SCLK edges inside CS_N low, expected 32", frames_rx, nbits);
                errors = errors + 1;
                frames_bad = frames_bad + 1;
            end else begin
                if (sh[31:4] !== exp_word(frames_rx) || sh[3:0] !== exp_addr(frames_rx) || sh !== exp_frame(frames_rx)) begin
                    $display("FAIL frame %0d: got addr=%b data=0x%07h (frame 0x%08h), expected addr=%b data=0x%07h (frame 0x%08h)",
                             frames_rx, sh[3:0], sh[31:4], sh, exp_addr(frames_rx), exp_word(frames_rx), exp_frame(frames_rx));
                    errors = errors + 1;
                    frames_bad = frames_bad + 1;
                end else begin
                    $display("  frame %0d: addr=%b data=0x%07h  (wire 0x%08h) OK", frames_rx, sh[3:0], sh[31:4], sh);
                end
            end
            frames_rx = frames_rx + 1;
        end
        t_cs_rise = $realtime;
    end

    // SCLK must idle low whenever CS_N is high
    always @(posedge clk25) begin
        if (rst_n && spi_cs_n === 1'b1 && spi_sclk !== 1'b0) `ERR("SCLK high while CS_N high (SCLK must idle low)")
    end

    // ------------------------------------------------------------------
    // Helpers
    // ------------------------------------------------------------------
    integer cycles;

    task wait_busy_high;
        input integer max_cycles;
        output integer waited;
        begin
            waited = 0;
            while (busy !== 1'b1 && waited < max_cycles) begin
                @(posedge clk25);
                waited = waited + 1;
            end
            if (busy !== 1'b1) `ERR("timeout waiting for busy to rise")
        end
    endtask

    task wait_busy_low;
        input integer max_cycles;
        begin
            cycles = 0;
            while (busy !== 1'b0 && cycles < max_cycles) begin
                @(posedge clk25);
                cycles = cycles + 1;
            end
            if (busy !== 1'b0) `ERR("timeout waiting for busy to fall")
        end
    endtask

    task expect_counts;
        input integer exp_frames;
        input [255:0] what;
        begin
            if (frames_rx != exp_frames) begin
                $display("FAIL %0s: slave received %0d frames, expected %0d", what, frames_rx, exp_frames);
                errors = errors + 1;
            end
            if (writes_done !== exp_frames) begin
                $display("FAIL %0s: writes_done = %0d, expected %0d", what, writes_done, exp_frames);
                errors = errors + 1;
            end
            if (done !== 1'b1) begin
                $display("FAIL %0s: done not set after the sequence", what);
                errors = errors + 1;
            end
        end
    endtask

    // Sequence cost: 8 frames x (32 x 1.04 us + 1.04 us + 2 us) ~ 290 us = 7300 cycles. Be generous.
    localparam integer SEQ_TIMEOUT_CYCLES = 20000;

    integer waited;
    integer i;

    // ------------------------------------------------------------------
    // Stimulus
    // ------------------------------------------------------------------
    initial begin
        $display("tb_max2769b_spi: %0d frames per sequence, ROM frames:", NUM);
        for (i = 0; i < NUM; i = i + 1)
            $display("  ROM[%0d] addr=%b word=0x%07h frame=0x%08h", i, exp_addr(i), exp_word(i), exp_frame(i));

        // --- power-up values, before any clock ---
        #1;
        if (spi_cs_n !== 1'b1) `ERR("CS_N not high at t=0 (initial value)")
        if (spi_sclk !== 1'b0) `ERR("SCLK not low at t=0 (initial value)")
        if (busy !== 1'b0)     `ERR("busy not low at t=0")

        // --- hold reset for a few cycles, check outputs during reset ---
        repeat (5) @(posedge clk25);
        #1;
        if (spi_cs_n !== 1'b1) `ERR("CS_N not high during reset")
        if (spi_sclk !== 1'b0) `ERR("SCLK not low during reset")
        @(negedge clk25) rst_n = 1'b1;

        // --- idle before auto-start: nothing must move ---
        for (i = 0; i < AUTOSTART_CYCLES - 10; i = i + 1) begin
            @(posedge clk25); #1;
            if (spi_cs_n !== 1'b1 || busy !== 1'b0) begin
                `ERR("activity before the auto-start delay elapsed")
                i = AUTOSTART_CYCLES;
            end
        end

        // --- 1. auto-start ---
        wait_busy_high(100, waited);
        // busy rises AUTOSTART_CYCLES + 2 clocks after reset release (counter reaches N, then the FSM
        // accepts it); allow a little slack but insist it is close.
        if (waited > 20) `ERR("auto-start later than expected")
        $display("  auto-start: busy rose %0d cycles after the pre-check window (expected ~10-12)", waited);
        wait_busy_low(SEQ_TIMEOUT_CYCLES);
        expect_counts(NUM, "after auto-start");
        if (spi_cs_n !== 1'b1) `ERR("CS_N not high after the sequence")

        // --- 2. manual start pulse ---
        repeat (50) @(posedge clk25);
        @(negedge clk25) start = 1'b1;
        @(negedge clk25) start = 1'b0;
        wait_busy_high(20, waited);
        if (done !== 1'b0) `ERR("done not cleared when a new sequence started")
        wait_busy_low(SEQ_TIMEOUT_CYCLES);
        expect_counts(2 * NUM, "after manual start");

        // --- 3. start held high: exactly one sequence ---
        repeat (50) @(posedge clk25);
        @(negedge clk25) start = 1'b1;
        wait_busy_high(20, waited);
        wait_busy_low(SEQ_TIMEOUT_CYCLES);
        expect_counts(3 * NUM, "after held start");
        // still held: must NOT restart
        repeat (20000) @(posedge clk25);          // ~800 us, more than two full sequences
        if (busy !== 1'b0 || frames_rx != 3 * NUM) `ERR("a held-high start re-triggered the sequence")
        @(negedge clk25) start = 1'b0;

        // --- 4. start during a run is remembered and runs once afterwards ---
        repeat (50) @(posedge clk25);
        @(negedge clk25) start = 1'b1;
        @(negedge clk25) start = 1'b0;
        wait_busy_high(20, waited);
        repeat (1000) @(posedge clk25);           // ~40 us into the sequence (frame 1 or 2)
        @(negedge clk25) start = 1'b1;
        @(negedge clk25) start = 1'b0;
        wait_busy_low(SEQ_TIMEOUT_CYCLES);
        // must go busy again on its own for the pending request
        wait_busy_high(20, waited);
        wait_busy_low(SEQ_TIMEOUT_CYCLES);
        expect_counts(5 * NUM, "after pending start");
        repeat (5000) @(posedge clk25);
        if (frames_rx != 5 * NUM) `ERR("extra sequence ran after the pending request was served")

        // --- 5. readback words ---
        if (word_conf1   !== MAX2769B_CONF1)   `ERR("word_conf1 readback != ROM")
        if (word_conf2   !== MAX2769B_CONF2)   `ERR("word_conf2 readback != ROM")
        if (word_pllconf !== MAX2769B_PLLCONF) `ERR("word_pllconf readback != ROM")
        if (word_div     !== MAX2769B_DIV)     `ERR("word_div readback != ROM")
        if (word_fdiv    !== MAX2769B_FDIV)    `ERR("word_fdiv readback != ROM")
        if (word_conf1   !== MAX2769B_WORD_0)  `ERR("CONF1 alias is not write 0")
        if (word_fdiv    !== MAX2769B_WORD_4)  `ERR("FDIV alias is not write 4")

        // --- 6. the register-content traps, checked on the wire (belt and braces) ---
        // (Verilog-2005 cannot bit-select a function result, so use the sized ROM localparams.)
        // CONF1 FBW D4:D3 must not be the Reserved code 11 (Table 7, p.19)
        if (MAX2769B_CONF1[4:3] == 2'b11) `ERR("CONF1 FBW = 11 (Reserved on the B)")
        // CONF2 D27 IQEN must be 1 (Table 8, p.20)
        if (MAX2769B_CONF2[27] !== 1'b1) `ERR("CONF2 IQEN not set: Q channel would be dead")
        // PLLCONF D3 INT_PLL must be 0 (Table 10, p.22); D18:D14 must be POR 10000 (Table 10, p.21)
        if (MAX2769B_PLLCONF[3] !== 1'b0) `ERR("PLLCONF INT_PLL still set: FDIV would be ignored")
        if (MAX2769B_PLLCONF[18:14] !== 5'b10000) `ERR("PLLCONF D18:D14 not at POR 10000")
        // addresses in write order: CONF1 0000, CONF2 0001, PLLCONF 0011, DIV 0100, FDIV 0101 (Table 5, p.18)
        if (MAX2769B_ADDR_0 !== 4'b0000 || MAX2769B_ADDR_1 !== 4'b0001 || MAX2769B_ADDR_2 !== 4'b0011 ||
            MAX2769B_ADDR_3 !== 4'b0100 || MAX2769B_ADDR_4 !== 4'b0101) `ERR("write order / addresses wrong")
        // FW-10: CONF3 0010 (power-on word + PGAQEN), STRM 0110, CLK 0111 (power-on words) follow (Table 5
        // p.18, Table 6 p.19); the test registers TEST1 1000 / TEST2 1001 are never written
        if (NUM != 8) `ERR("not eight writes per sequence")
        if (MAX2769B_ADDR_5 !== 4'b0010 || MAX2769B_ADDR_6 !== 4'b0110 || MAX2769B_ADDR_7 !== 4'b0111)
            `ERR("CONF3 / STRM / CLK addresses or order wrong")
        if (MAX2769B_CONF3 !== 28'hEAFF1DC || MAX2769B_STRM !== 28'h8000000 || MAX2769B_CLK !== 28'h10061B2)
            `ERR("CONF3 (power-on + PGAQEN) / STRM / CLK not at their expected words")
        if (MAX2769B_CONF3[11] !== 1'b0) `ERR("CONF3 STRMEN set (Table 9): serial streaming enabled")
        for (i = 0; i < NUM; i = i + 1)
            if (exp_addr(i) === 4'b1000 || exp_addr(i) === 4'b1001) `ERR("a TEST register is in the ROM")

        // --- summary ---
        $display("  SCLK period: min %0.1f ns, max %0.1f ns (limit >= %0.1f ns); min CS_N gap %0.1f ns (limit >= %0.1f ns)",
                 min_sclk_period, max_sclk_period, SCLK_MIN_PERIOD_NS, min_gap, GAP_MIN_NS);
        $display("  frames received %0d, bad %0d, writes_done %0d", frames_rx, frames_bad, writes_done);
        if (errors == 0)
            $display("PASS tb_max2769b_spi: %0d frames matched max2769b_regs.vh, all Table 4 timings met", frames_rx);
        else
            $display("FAIL tb_max2769b_spi: %0d error(s)", errors);
        $finish;
    end

    // watchdog
    initial begin
        #20_000_000;   // 20 ms of simulated time
        $display("FAIL tb_max2769b_spi: watchdog timeout");
        $finish;
    end

endmodule

`default_nettype wire
