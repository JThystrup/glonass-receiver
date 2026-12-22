// tb_adc_capture.v -- self-checking testbench for the ADC capture path:
// adc_capture.v (+ adc_nibble_packer), async_fifo.v, clk_counter.v,
// test_pattern.v.
//
//   iverilog -g2005 -Wall -o build/tb_adc_capture.vvp \
//       rtl/async_fifo.v rtl/clk_counter.v rtl/test_pattern.v rtl/adc_capture.v \
//       sim/tb_adc_capture.v
//   vvp build/tb_adc_capture.vvp
//
// The MAX2769B model here follows datasheet 19-5875 Rev 2 p.9 toc23 "DIGITAL
// OUTPUT CMOS LOGIC": I1/I0/Q1/Q0 change T_LAUNCH = 4 ns after each CLKOUT
// RISING edge.  The DUT must therefore sample on the FALLING edge; the
// testbench checks this directly by requiring >= 20 ns between every pin
// change and the DUT's input-register update in both directions (setup and
// hold margin).  With SAMPLE_ON_FALLING = 0 that check fails (4 ns hold).
//
// Tests (all deterministic; PASS/FAIL printed at the end):
//   T1 clk_counter   : 19.2 MHz measured as 19200 +/- 1 per 1 ms gate, present=1
//   T2 ADC capture   : 1000 samples of a fixed LFSR nibble sequence, dumped
//                      through a back-pressured sink, checked bit-exactly with
//                      sample n in bits[3:0] (I1 = bit3) and n+1 in bits[7:4]
//   T3 bit placement : pins held at I1 / I0 / Q1 / Q0 only -> 0x88 0x44 0x22 0x11
//   T4 pattern @clk_adc : source_sel=1 with CLKOUT present -> 0x10 0x32 0x54 ...
//   T5 fractional rate  : the 96/125 enable gives exactly 960 samples in 1250
//                      clk25 cycles (19.2 MHz average)
//   T6 pattern, no CLKOUT : clk_adc stopped, present drops, source_sel=1 ->
//                      19200 samples in the clk25 domain, correct bytes, and
//                      the capture takes 1.000 ms
//   T7 recovery      : ADC capture with no CLKOUT stays busy; a restart with the
//                      pattern source completes cleanly with no stale bytes
//   T8 clamps        : capture_len=0 -> 1 byte; odd length rounds up
//   T9 stopped-clock recovery : CLKOUT stops MID-capture (packer holding an odd
//                      nibble, arm_s stuck high), host restarts a pattern
//                      capture while clkout_present is still 1, CLKOUT returns
//                      -> exactly 32 clean bytes (re-arming the stale domain
//                      would give a short, nibble-shifted capture).
//                      T9b: same stop, present drops, pattern restart must
//                      complete on the internal path (a frozen clk_adc domain
//                      must not block the path without the RF module).
//   drop_count must be 0 throughout (the 25 MHz side drains 2.6x faster than
//   bytes can arrive).

`timescale 1ns/1ps

module tb_adc_capture;
    // Negative check of the edge test:
    //   iverilog -g2005 -P tb_adc_capture.DUT_SAMPLE_ON_FALLING=0 ...
    // must FAIL with "hold margin" messages (data launched 4 ns after the
    // rising edge would be sampled on that same edge).
    parameter DUT_SAMPLE_ON_FALLING = 1;

    // ------------------------------------------------------------- clocks
    localparam real T25    = 40.0;          // 25 MHz
    localparam real T_ADC  = 52.083;        // 19.2 MHz (52.0833.. ns)
    localparam real T_LAUNCH = 4.0;         // data changes 4 ns after CLKOUT rising edge
    localparam real MARGIN_NS = 20.0;       // required setup / hold margin at the DUT

    reg clk25 = 1'b0;
    always #(T25/2.0) clk25 = ~clk25;

    reg clk_adc     = 1'b0;
    reg clk_adc_run = 1'b0;
    always begin
        #(T_ADC/2.0);
        if (clk_adc_run) clk_adc = ~clk_adc; else clk_adc = 1'b0;
    end

    // ---------------------------------------------------------------- DUT
    reg         rst_n = 1'b0;
    reg         adc_i1 = 1'b0, adc_i0 = 1'b0, adc_q1 = 1'b0, adc_q0 = 1'b0;
    reg         start = 1'b0;
    reg         source_sel = 1'b0;
    wire        clkout_present;
    reg  [31:0] capture_len = 32'd19200;
    reg         dump_start = 1'b0;
    wire        busy, done, dump_busy;
    wire [31:0] drop_count, bytes_captured;
    wire [7:0]  dump_data;
    wire        dump_valid;
    reg         dump_ready = 1'b0;

    wire [31:0] freq_hz;
    wire        tick_1s;

    // 1 ms gate so the sim stays short; present threshold scaled the same way
    clk_counter #(.GATE_CYCLES(25000), .PRESENT_MIN(1000)) u_cc (
        .clk25(clk25), .rst_n(rst_n), .clk_adc(clk_adc),
        .freq_hz(freq_hz), .present(clkout_present), .tick_1s(tick_1s));

    adc_capture #(.SAMPLE_ON_FALLING(DUT_SAMPLE_ON_FALLING), .MAX_SAMPLES(153600), .FIFO_ADDR_BITS(4)) dut (
        .clk25(clk25), .rst_n(rst_n),
        .clk_adc(clk_adc), .adc_i1(adc_i1), .adc_i0(adc_i0), .adc_q1(adc_q1), .adc_q0(adc_q0),
        .start(start), .source_sel(source_sel), .clkout_present(clkout_present),
        .capture_len(capture_len), .dump_start(dump_start),
        .busy(busy), .done(done), .dump_busy(dump_busy),
        .drop_count(drop_count), .bytes_captured(bytes_captured),
        .dump_data(dump_data), .dump_valid(dump_valid), .dump_ready(dump_ready));

    // stand-alone fractional pattern for T5
    reg        pat_clear = 1'b1;
    wire [3:0] pat_s;
    wire       pat_v;
    test_pattern #(.FRAC_ENABLE(1)) u_pat (.clk(clk25), .clear(pat_clear), .sample(pat_s), .sample_valid(pat_v));

    integer errors = 0;

    // ----------------------------------------------- MAX2769B output model
    // A 4-bit sequence from a 16-bit LFSR (deterministic), applied T_LAUNCH
    // after each rising edge of clk_adc.  seq[] records what was driven at
    // each sample index so the capture can be located and checked exactly.
    reg  [15:0] lfsr = 16'hACE1;
    reg  [3:0]  seq [0:65535];
    integer     seq_idx = 0;
    reg         model_lfsr_mode = 1'b1;    // 0 = hold pins at fixed value
    reg  [3:0]  fixed_val = 4'd0;
    real        t_last_pin_change = -1000.0;
    real        t_last_sample     = -1000.0;
    integer     margin_checks     = 0;

    always @(posedge clk_adc) begin
        #(T_LAUNCH);
        if (model_lfsr_mode) begin
            {adc_i1, adc_i0, adc_q1, adc_q0} = lfsr[3:0];
            seq[seq_idx & 16'hFFFF] = lfsr[3:0];
            seq_idx = seq_idx + 1;
            // x^16 + x^14 + x^13 + x^11 + 1
            lfsr = {lfsr[14:0], lfsr[15] ^ lfsr[13] ^ lfsr[12] ^ lfsr[10]};
        end else begin
            {adc_i1, adc_i0, adc_q1, adc_q0} = fixed_val;
        end
        // hold check: the DUT must not have sampled within MARGIN of this change
        if (rst_n && ($realtime - t_last_sample) < MARGIN_NS) begin
            errors = errors + 1;
            if (errors < 10)
                $display("FAIL t=%0t: pins changed only %0.2f ns after the DUT sampled (hold margin)",
                         $time, $realtime - t_last_sample);
        end
        t_last_pin_change = $realtime;
    end

    // the DUT's input register: every update must be >= MARGIN after the last pin change
    always @(dut.adc_s) begin
        if (rst_n && clk_adc_run) begin
            margin_checks = margin_checks + 1;
            if (($realtime - t_last_pin_change) < MARGIN_NS) begin
                errors = errors + 1;
                if (errors < 10)
                    $display("FAIL t=%0t: DUT sampled only %0.2f ns after a pin change (setup margin)",
                             $time, $realtime - t_last_pin_change);
            end
            t_last_sample = $realtime;
        end
    end

    // ----------------------------------------------------------- dump sink
    reg  [7:0] cap [0:131071];
    integer    cap_n = 0;
    integer    rseed = 32'h0000_BEEF;

    always @(posedge clk25) begin
        // deterministic back-pressure: ready ~60 % of cycles
        dump_ready <= (($random(rseed) & 32'h7) < 5) ? 1'b1 : 1'b0;
    end
    always @(negedge clk25) begin
        if (dump_valid && dump_ready) begin
            cap[cap_n] = dump_data;
            cap_n = cap_n + 1;
        end
    end

    // -------------------------------------------------------------- helpers
    task pulse_start;
        begin
            @(posedge clk25); start <= 1'b1;
            @(posedge clk25); start <= 1'b0;     // DUT samples start=1 at this edge
            @(negedge clk25);                    // ... and its NBAs (busy=1, done=0) are now visible
        end
    endtask

    task wait_done;
        input integer max_cycles;
        output integer ok;
        integer n;
        begin
            n = 0;
            while (!done && n < max_cycles) begin
                @(posedge clk25);
                n = n + 1;
            end
            ok = done ? 1 : 0;
        end
    endtask

    task do_dump;
        integer n;
        begin
            cap_n = 0;
            @(posedge clk25); dump_start <= 1'b1;
            @(posedge clk25); dump_start <= 1'b0;
            @(posedge clk25);
            n = 0;
            while (dump_busy && n < 2000000) begin
                @(posedge clk25);
                n = n + 1;
            end
            repeat (4) @(posedge clk25);
        end
    endtask

    task check_pattern_bytes;   // cap[] must be the 0x10 0x32 ... pattern
        input integer nbytes;
        integer k;
        reg [7:0] exp;
        begin
            if (cap_n != nbytes) begin
                errors = errors + 1;
                $display("FAIL: dumped %0d bytes, expected %0d", cap_n, nbytes);
            end
            for (k = 0; k < nbytes && k < cap_n; k = k + 1) begin
                exp[3:0] = 2*k;          // sample 2k   -> low nibble (truncated to 4 bits)
                exp[7:4] = 2*k + 1;      // sample 2k+1 -> high nibble
                if (cap[k] !== exp) begin
                    errors = errors + 1;
                    if (errors < 10)
                        $display("FAIL: pattern byte %0d = %02x expected %02x", k, cap[k], exp);
                end
            end
        end
    endtask

    integer ok, k, off, best_off, n_match, mism, i;
    integer t_start_ms, t_done_ms;
    integer settle_rst_seen = 0;
    always @(posedge dut.settle_rst) settle_rst_seen = settle_rst_seen + 1;
    integer ticks, pat_count;
    real    t0, t1;

    initial begin
        $display("tb_adc_capture: MAX2769B model launches data %0.1f ns after CLKOUT rising edge; DUT SAMPLE_ON_FALLING=%0d",
                 T_LAUNCH, dut.SAMPLE_ON_FALLING);

        // ---------------------------------------------------------- reset
        clk_adc_run = 1'b1;
        repeat (20) @(posedge clk25);
        rst_n = 1'b1;
        repeat (10) @(posedge clk25);
        if (busy || done) begin errors = errors + 1; $display("FAIL: busy/done after reset"); end

        // ------------------------------------------------ T1: clk_counter
        ticks = 0;
        while (ticks < 4) begin
            @(posedge clk25);
            if (tick_1s) ticks = ticks + 1;
        end
        @(posedge clk25);
        $display("T1 clk_counter: freq per 1 ms gate = %0d, present = %0d", freq_hz, clkout_present);
        if (freq_hz < 19199 || freq_hz > 19201) begin
            errors = errors + 1; $display("FAIL T1: expected 19200 +/- 1");
        end
        if (!clkout_present) begin errors = errors + 1; $display("FAIL T1: present=0"); end

        // ---------------------------------------- T2: ADC capture 1000 samples
        source_sel  = 1'b0;
        capture_len = 32'd1000;
        off = seq_idx;                 // sequence index around the time of start
        pulse_start;
        if (!busy) begin errors = errors + 1; $display("FAIL T2: busy not set after start"); end
        wait_done(200000, ok);
        if (!ok) begin errors = errors + 1; $display("FAIL T2: capture did not finish"); end
        if (busy) begin errors = errors + 1; $display("FAIL T2: busy still set after done"); end
        if (bytes_captured !== 32'd500) begin
            errors = errors + 1; $display("FAIL T2: bytes_captured=%0d expected 500", bytes_captured);
        end
        if (drop_count !== 32'd0) begin errors = errors + 1; $display("FAIL T2: drop_count=%0d", drop_count); end
        do_dump;
        if (cap_n != 500) begin errors = errors + 1; $display("FAIL T2: dumped %0d bytes expected 500", cap_n); end
        // locate the capture in the driven sequence: try offsets in a window
        // after the start (the settle wait + synchronisers take a few samples)
        best_off = -1; n_match = 0;
        for (k = off; k < off + 400; k = k + 1) begin
            mism = 0;
            for (i = 0; i < 500 && mism == 0; i = i + 1) begin
                if (cap[i] !== {seq[(k + 2*i + 1) & 16'hFFFF], seq[(k + 2*i) & 16'hFFFF]})
                    mism = 1;
            end
            if (mism == 0) begin n_match = n_match + 1; if (best_off < 0) best_off = k; end
        end
        if (n_match != 1) begin
            errors = errors + 1;
            $display("FAIL T2: capture matches the driven sequence at %0d offsets (expected exactly 1)", n_match);
            $display("   first bytes: %02x %02x %02x %02x ; seq at start: %h %h %h %h %h %h %h %h",
                     cap[0], cap[1], cap[2], cap[3], seq[off], seq[off+1], seq[off+2], seq[off+3],
                     seq[off+4], seq[off+5], seq[off+6], seq[off+7]);
        end else begin
            $display("T2 ADC capture: 500 bytes bit-exact, first sample = driven sample %0d (start issued at %0d)",
                     best_off, off);
        end
        if (margin_checks < 1000) begin
            errors = errors + 1; $display("FAIL T2: only %0d edge-margin checks ran", margin_checks);
        end

        // ---------------------------------------- T3: bit placement per FW-7
        model_lfsr_mode = 1'b0;
        capture_len = 32'd4;
        for (k = 0; k < 4; k = k + 1) begin
            fixed_val = 4'd1 << (3 - k);            // I1, I0, Q1, Q0
            repeat (200) @(posedge clk25);          // let the pins settle at the new value
            pulse_start;
            wait_done(20000, ok);
            if (!ok) begin errors = errors + 1; $display("FAIL T3: capture %0d did not finish", k); end
            do_dump;
            if (cap_n != 2 || cap[0] !== {fixed_val, fixed_val} || cap[1] !== {fixed_val, fixed_val}) begin
                errors = errors + 1;
                $display("FAIL T3: pins=%b -> bytes %02x %02x (n=%0d), expected %02x", fixed_val, cap[0], cap[1], cap_n, {fixed_val, fixed_val});
            end else begin
                $display("T3 bit placement: pins {I1,I0,Q1,Q0}=%b -> byte %02x", fixed_val, cap[0]);
            end
        end
        model_lfsr_mode = 1'b1;

        // ---------------------------------- T4: test pattern on clk_adc
        source_sel  = 1'b1;
        capture_len = 32'd64;
        pulse_start;
        wait_done(20000, ok);
        if (!ok) begin errors = errors + 1; $display("FAIL T4: capture did not finish"); end
        do_dump;
        check_pattern_bytes(32);
        $display("T4 pattern@clk_adc: %0d bytes, first %02x %02x %02x %02x", cap_n, cap[0], cap[1], cap[2], cap[3]);
        if (drop_count !== 32'd0) begin errors = errors + 1; $display("FAIL T4: drop_count=%0d", drop_count); end

        // ---------------------------------- T5: fractional enable rate
        @(posedge clk25); pat_clear <= 1'b0;
        pat_count = 0;
        @(posedge clk25);   // first sample_valid appears after this edge
        for (k = 0; k < 1250; k = k + 1) begin
            @(negedge clk25);
            if (pat_v) pat_count = pat_count + 1;
        end
        @(posedge clk25); pat_clear <= 1'b1;
        $display("T5 fractional enable: %0d samples in 1250 clk25 cycles (expected 960 = 19.2 MHz)", pat_count);
        if (pat_count != 960) begin errors = errors + 1; $display("FAIL T5"); end

        // ---------------------------------- T6: pattern with CLKOUT absent
        clk_adc_run = 1'b0;
        ticks = 0;
        while (ticks < 3) begin            // present must drop within 2 gates
            @(posedge clk25);
            if (tick_1s) ticks = ticks + 1;
        end
        @(posedge clk25);
        if (clkout_present || freq_hz != 0) begin
            errors = errors + 1; $display("FAIL T6: present=%0d freq=%0d with clk_adc stopped", clkout_present, freq_hz);
        end
        source_sel  = 1'b1;
        capture_len = 32'd19200;
        pulse_start;
        // measure from when the internal packer starts running to done
        while (!dut.pat_int_run) @(posedge clk25);
        t0 = $realtime;
        wait_done(200000, ok);
        t1 = $realtime;
        if (!ok) begin errors = errors + 1; $display("FAIL T6: capture did not finish"); end
        $display("T6 pattern, no CLKOUT: 19200 samples took %0.3f us (expect 1000.0 +/- 0.2)", (t1 - t0) / 1000.0);
        if ((t1 - t0) < 999800.0 || (t1 - t0) > 1000200.0) begin errors = errors + 1; $display("FAIL T6: rate"); end
        do_dump;
        check_pattern_bytes(9600);
        $display("T6: %0d bytes dumped, bytes_captured=%0d", cap_n, bytes_captured);

        // ---------------------------------- T7: ADC source with no CLKOUT, then recover
        source_sel  = 1'b0;
        capture_len = 32'd1000;
        pulse_start;
        repeat (2500) @(posedge clk25);    // 100 us
        if (!busy || done) begin
            errors = errors + 1; $display("FAIL T7: expected busy && !done with CLKOUT absent (busy=%0d done=%0d)", busy, done);
        end else $display("T7: ADC capture correctly stuck busy without CLKOUT");
        source_sel  = 1'b1;
        capture_len = 32'd32;
        pulse_start;
        wait_done(20000, ok);
        if (!ok) begin errors = errors + 1; $display("FAIL T7: recovery capture did not finish"); end
        do_dump;
        check_pattern_bytes(16);
        $display("T7 recovery: %0d clean pattern bytes", cap_n);

        // now bring the clock back mid-way and do one more real capture
        clk_adc_run = 1'b1;
        ticks = 0;
        while (ticks < 3) begin @(posedge clk25); if (tick_1s) ticks = ticks + 1; end
        @(posedge clk25);
        if (!clkout_present) begin errors = errors + 1; $display("FAIL T7: present did not return"); end
        source_sel  = 1'b1;
        capture_len = 32'd64;
        pulse_start;
        wait_done(20000, ok);
        if (!ok) begin errors = errors + 1; $display("FAIL T7b: capture did not finish"); end
        do_dump;
        check_pattern_bytes(32);
        if (!dut.sel_pat_l || dut.use_int_l) begin
            errors = errors + 1; $display("FAIL T7b: expected clk_adc-domain pattern path");
        end else $display("T7b: pattern via clk_adc again after CLKOUT returned, %0d bytes OK", cap_n);

        // ---------------------------------- T9: CLKOUT stops mid-capture, arm_s stuck high
        source_sel  = 1'b1;
        capture_len = 32'd64;
        pulse_start;
        while (dut.wr_count < 10) @(posedge clk25);
        // stop the clock right after an edge on which the packer took an EVEN
        // sample (phase=1: it is holding a stale low nibble)
        @(posedge clk_adc); #1;
        if (!dut.u_pack_adc.phase) begin @(posedge clk_adc); #1; end
        clk_adc_run = 1'b0;
        if (!dut.u_pack_adc.phase || !dut.arm_s) begin
            errors = errors + 1; $display("FAIL T9: setup -- expected packer.phase=1 and arm_s=1 after stopping CLKOUT");
        end
        repeat (2500) @(posedge clk25);    // 100 us: host sees busy stuck
        if (!busy || done) begin errors = errors + 1; $display("FAIL T9: expected busy && !done with CLKOUT stopped"); end
        settle_rst_seen = 0;
        pulse_start;                        // clkout_present still 1 -> external path again
        repeat (500) @(posedge clk25);      // 20 us > SETTLE_TIMEOUT + reset pulse
        if (settle_rst_seen != 1) begin
            errors = errors + 1; $display("FAIL T9: settle_rst pulsed %0d times (expected 1)", settle_rst_seen);
        end
        if (dut.arm_s !== 1'b0 || dut.u_fifo.wr_bin !== 0 || dut.u_fifo.rd_bin !== 0) begin
            errors = errors + 1;
            $display("FAIL T9: clk_adc domain not reset (arm_s=%0d wr_bin=%0d rd_bin=%0d)", dut.arm_s, dut.u_fifo.wr_bin, dut.u_fifo.rd_bin);
        end
        if (dut.state !== 3'd2 || !dut.arm) begin
            errors = errors + 1; $display("FAIL T9: expected S_RUN_EXT with arm=1 waiting for CLKOUT (state=%0d arm=%0d)", dut.state, dut.arm);
        end
        if (done) begin errors = errors + 1; $display("FAIL T9: done set while CLKOUT still stopped"); end
        clk_adc_run = 1'b1;                 // CLKOUT returns
        wait_done(20000, ok);
        if (!ok) begin errors = errors + 1; $display("FAIL T9: capture did not finish after CLKOUT returned"); end
        if (bytes_captured !== 32'd32) begin
            errors = errors + 1; $display("FAIL T9: bytes_captured=%0d expected 32 (stale packer state re-used)", bytes_captured);
        end
        do_dump;
        check_pattern_bytes(32);
        if (drop_count !== 32'd0) begin errors = errors + 1; $display("FAIL T9: drop_count=%0d", drop_count); end
        $display("T9 stopped-clock recovery: settle_rst x%0d, %0d clean pattern bytes after CLKOUT returned", settle_rst_seen, cap_n);

        // T9b: stop again mid-capture (ADC source), let present drop, then the
        // internal pattern path must still work (must not wait on a frozen domain)
        source_sel  = 1'b0;
        capture_len = 32'd1000;
        pulse_start;
        while (dut.wr_count < 10) @(posedge clk25);
        @(posedge clk_adc); #1;
        clk_adc_run = 1'b0;
        ticks = 0;
        while (ticks < 3) begin @(posedge clk25); if (tick_1s) ticks = ticks + 1; end
        @(posedge clk25);
        if (clkout_present) begin errors = errors + 1; $display("FAIL T9b: present did not drop"); end
        if (!busy || done) begin errors = errors + 1; $display("FAIL T9b: expected busy stuck"); end
        source_sel  = 1'b1;
        capture_len = 32'd64;
        pulse_start;
        wait_done(20000, ok);
        if (!ok) begin errors = errors + 1; $display("FAIL T9b: internal pattern capture blocked by the frozen clk_adc domain"); end
        if (!dut.use_int_l) begin errors = errors + 1; $display("FAIL T9b: expected internal path"); end
        do_dump;
        check_pattern_bytes(32);
        $display("T9b: internal pattern after a mid-capture CLKOUT loss, %0d bytes OK", cap_n);
        // bring the clock back for T8
        clk_adc_run = 1'b1;
        ticks = 0;
        while (ticks < 3) begin @(posedge clk25); if (tick_1s) ticks = ticks + 1; end
        @(posedge clk25);
        if (!clkout_present) begin errors = errors + 1; $display("FAIL T9b: present did not return"); end

        // ---------------------------------- T8: clamps
        source_sel  = 1'b1;
        capture_len = 32'd0;
        pulse_start;
        wait_done(20000, ok);
        if (!ok || bytes_captured !== 32'd1) begin
            errors = errors + 1; $display("FAIL T8: len=0 -> bytes_captured=%0d (expected 1)", bytes_captured);
        end
        capture_len = 32'd7;
        pulse_start;
        wait_done(20000, ok);
        if (!ok || bytes_captured !== 32'd4) begin
            errors = errors + 1; $display("FAIL T8: len=7 -> bytes_captured=%0d (expected 4)", bytes_captured);
        end else $display("T8 clamps: len=0 -> 1 byte, len=7 -> 4 bytes");
        if (drop_count !== 32'd0) begin errors = errors + 1; $display("FAIL: drop_count=%0d at end", drop_count); end

        $display("edge-margin checks performed: %0d (all >= %0.0f ns setup and hold)", margin_checks, MARGIN_NS);
        if (errors == 0) $display("PASS tb_adc_capture");
        else             $display("FAIL tb_adc_capture: %0d errors", errors);
        $finish;
    end

    initial begin
        #60_000_000;   // 60 ms
        $display("FAIL tb_adc_capture: watchdog timeout");
        $finish;
    end

endmodule
