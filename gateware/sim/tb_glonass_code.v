`timescale 1ns / 1ps
// =============================================================================
// tb_glonass_code.v -- self-checking testbench for gateware/rtl/glonass_code.v
// -----------------------------------------------------------------------------
// Reference vector: gateware/sim/glonass_code_vector.hex, generated from the
// software authority glonass.code.CODE_BITS by gateware/tools/gen_code_vector.py
// (one chip per line, chip 0 first). tests/test_glonass_code_vector.py keeps
// that file in step with the Python, so a PASS here means the RTL is bit-exact
// against glonass/code.py.
//
// Run from the repo root:
//   iverilog -g2005 -Wall -o <build-root>/gateware/sim/tb_glonass_code.vvp \
//       gateware/rtl/glonass_code.v gateware/sim/tb_glonass_code.v
//   vvp -n <build-root>/gateware/sim/tb_glonass_code.vvp                    (auto-locates the vector)
//   vvp -n <build-root>/gateware/sim/tb_glonass_code.vvp +vector=<path.hex> (explicit override)
// Vector lookup order: +vector=, then gateware/sim/glonass_code_vector.hex
// (cwd = repo root), then the same file relative to cwd = gateware/sim,
// gateware, gateware/build|rtl, <build-root>/gateware/sim. -DVECTOR_FILE=... changes
// the first default.
// Prints exactly one line starting with PASS or FAIL; on FAIL the run ends
// with $fatal so vvp exits non-zero (iverilog accepts $fatal under -g2005).
//
// Checks
//   1. reset state: chip_idx 0, code == chip 0, LFSR all ones, epoch low
//   2. 1022 chips with chip_en held high: code == vector[idx], idx counts
//      0..510 twice, epoch is a single-cycle pulse exactly when idx wraps to 0
//      (twice: chips 511 and 1022), LFSR is all ones at every epoch and never
//      all ones anywhere else in the period
//   3. chip_en low: code/idx hold, epoch stays low
//   4. 1022 more chips with chip_en one cycle in three: same properties, and
//      epoch never lasts longer than one clk
//   5. synchronous reset mid-sequence returns to chip 0 / all ones, no epoch
//   6. total epoch count over the run == 4
// =============================================================================
module tb_glonass_code;

    localparam integer CHIPS       = 511;
    localparam integer TWO_PERIODS = 2 * CHIPS;   // 1022
    localparam integer MAX_PRINT   = 10;          // stop spamming after this many failures

`ifndef VECTOR_FILE
`define VECTOR_FILE "gateware/sim/glonass_code_vector.hex"
`endif

    reg clk     = 1'b0;
    reg rst_n   = 1'b0;
    reg chip_en = 1'b0;

    wire       code;
    wire       epoch;
    wire [8:0] chip_idx;
    wire [8:0] lfsr_state;

    glonass_code dut (
        .clk        (clk),
        .rst_n      (rst_n),
        .chip_en    (chip_en),
        .code       (code),
        .chip_idx   (chip_idx),
        .epoch      (epoch),
        .lfsr_state (lfsr_state)
    );

    always #5 clk = ~clk;   // 100 MHz nominal; the period is arbitrary here

    reg              vec [0:CHIPS-1];   // reference chips, chip 0 first
    reg [8*256-1:0]  vector_path;
    integer errors = 0;
    integer checks = 0;
    integer epochs = 0;
    integer k, j;

    // Count epoch pulses cycle by cycle (sampled away from the driving edge).
    always @(negedge clk) if (epoch === 1'b1) epochs = epochs + 1;

    task fail(input [8*40-1:0] what, input integer chip, input integer got, input integer exp);
        begin
            errors = errors + 1;
            if (errors <= MAX_PRINT)
                $display("FAIL t=%0t chip %0d: %0s got %0d expected %0d", $time, chip, what, got, exp);
            if (errors == MAX_PRINT)
                $display("     (further failures not printed)");
        end
    endtask

    // Outputs are sampled at negedge: they describe absolute chip number n.
    task check_chip(input integer n, input expect_epoch);
        integer idx;
        begin
            idx    = n % CHIPS;
            checks = checks + 1;
            if (code !== vec[idx])                       fail("code",            n, code,       vec[idx]);
            if (chip_idx !== idx[8:0])                   fail("chip_idx",        n, chip_idx,   idx);
            if (epoch !== expect_epoch)                  fail("epoch",           n, epoch,      expect_epoch);
            if (idx == 0 && lfsr_state !== 9'h1FF)       fail("lfsr@chip0",      n, lfsr_state, 9'h1FF);
            if (idx != 0 && lfsr_state === 9'h1FF)       fail("lfsr all-ones off-epoch", n, lfsr_state, 0);
        end
    endtask

    // True if `path` can be opened for reading (no message on failure).
    function file_exists(input [8*256-1:0] path);
        integer fd;
        begin
            fd = $fopen(path, "r");
            if (fd != 0) $fclose(fd);
            file_exists = (fd != 0);
        end
    endfunction

    // +vector= wins; otherwise probe the repo-root path and the usual other
    // working directories so build.py / run_all.sh can call this from anywhere.
    task locate_vector;
        begin
            if ($value$plusargs("vector=%s", vector_path))                   ;
            else if (file_exists(`VECTOR_FILE))                             vector_path = `VECTOR_FILE;                          // cwd = repo root
            else if (file_exists("glonass_code_vector.hex"))                vector_path = "glonass_code_vector.hex";             // cwd = gateware/sim
            else if (file_exists("sim/glonass_code_vector.hex"))            vector_path = "sim/glonass_code_vector.hex";         // cwd = gateware
            else if (file_exists("../sim/glonass_code_vector.hex"))         vector_path = "../sim/glonass_code_vector.hex";      // cwd = gateware/build or gateware/rtl
            else if (file_exists("../../sim/glonass_code_vector.hex"))      vector_path = "../../sim/glonass_code_vector.hex";   // cwd = <build-root>/gateware/sim
            else                                                            vector_path = `VECTOR_FILE;                          // let $readmemh report it
        end
    endtask

    initial begin
        // ---- load the reference vector -------------------------------------
        locate_vector;
        for (j = 0; j < CHIPS; j = j + 1) vec[j] = 1'bx;
        $readmemh(vector_path, vec);
        if (vec[0] === 1'bx || vec[CHIPS-1] === 1'bx) begin
            $display("FAIL tb_glonass_code: could not read vector file %0s (run from the repo root or pass +vector=<path>)",
                     vector_path);
            $fatal(1);
        end
        // Anchor the tap/init convention (tests/test_code.py::test_icd_initial_condition).
        if (!(vec[0] && vec[1] && vec[2] && vec[3] && vec[4] && vec[5] && vec[6] && !vec[7])) begin
            $display("FAIL tb_glonass_code: vector does not open with 11111110 -- wrong file?");
            $fatal(1);
        end

        // ---- 1. reset ------------------------------------------------------
        rst_n   = 1'b0;
        chip_en = 1'b0;
        repeat (3) @(posedge clk);
        @(negedge clk);
        check_chip(0, 1'b0);         // held in reset: chip 0, all ones, no epoch
        rst_n = 1'b1;
        @(negedge clk);
        check_chip(0, 1'b0);         // out of reset, chip_en low: unchanged

        // ---- 2. two full periods, chip_en held high -------------------------
        for (k = 0; k < TWO_PERIODS; k = k + 1) begin
            check_chip(k, (k != 0) && ((k % CHIPS) == 0));
            chip_en = 1'b1;
            @(negedge clk);          // the posedge in between advances to chip k+1
        end
        chip_en = 1'b0;
        check_chip(TWO_PERIODS, 1'b1);   // chip 1022 = idx 0 of period 3, second epoch pulse
        if (epochs != 2) fail("epoch count after 2 periods", TWO_PERIODS, epochs, 2);

        // ---- 3. hold with chip_en low --------------------------------------
        for (j = 0; j < 5; j = j + 1) begin
            @(negedge clk);
            check_chip(TWO_PERIODS, 1'b0);   // idx/code hold, epoch was one clk only
        end

        // ---- 4. two more periods, chip_en one cycle in three -----------------
        for (k = TWO_PERIODS; k < 2 * TWO_PERIODS; k = k + 1) begin
            @(negedge clk); check_chip(k, 1'b0);
            @(negedge clk); check_chip(k, 1'b0);
            chip_en = 1'b1;
            @(negedge clk);
            chip_en = 1'b0;
            check_chip(k + 1, ((k + 1) % CHIPS) == 0);
        end
        if (epochs != 4) fail("epoch count after 4 periods", 2 * TWO_PERIODS, epochs, 4);

        // ---- 5. synchronous reset mid-sequence -----------------------------
        for (j = 0; j < 37; j = j + 1) begin
            chip_en = 1'b1;
            @(negedge clk);
        end
        chip_en = 1'b0;
        check_chip(2 * TWO_PERIODS + 37, 1'b0);
        rst_n = 1'b0;
        @(negedge clk);
        rst_n = 1'b1;
        check_chip(0, 1'b0);
        @(negedge clk);
        check_chip(0, 1'b0);

        // ---- 6. totals -----------------------------------------------------
        if (epochs != 4) fail("total epoch count", 0, epochs, 4);

        if (errors == 0) begin
            $display("PASS tb_glonass_code: %0d checks, %0d chips bit-exact vs %0s, %0d epochs",
                     checks, 2 * TWO_PERIODS + 37, vector_path, epochs);
            $finish;
        end else begin
            $display("FAIL tb_glonass_code: %0d of %0d checks failed", errors, checks);
            $fatal(1);
        end
    end

    // Watchdog: the whole run is well under 20k cycles.
    initial begin
        #(10 * 40000);
        $display("FAIL tb_glonass_code: watchdog timeout");
        $fatal(1);
    end

endmodule
