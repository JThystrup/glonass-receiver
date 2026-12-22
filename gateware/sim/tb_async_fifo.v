// tb_async_fifo.v -- self-checking testbench for gateware/rtl/async_fifo.v
//
//   iverilog -g2005 -Wall -o build/tb_async_fifo.vvp rtl/async_fifo.v sim/tb_async_fifo.v
//   vvp build/tb_async_fifo.vvp
//
// Write clock 19.2 MHz (the CLKOUT_19M2 rate), read clock 25 MHz, unrelated
// phases.  Three phases of 20,000 write ATTEMPTS each with different
// producer/consumer duty:
//   phase 0: producer 90 %, consumer 25 %  -> FIFO fills, overflows must occur
//   phase 1: producer 30 %, consumer 90 %  -> never full, no overflow allowed
//   phase 2: producer 100 %, consumer 100 % -> 19.2 M words/s in, 25 M/s out,
//            no overflow allowed
// A scoreboard records every ACCEPTED word (wr_en && !wr_full, sampled just
// before the write edge) and every DROPPED attempt (wr_en && wr_full), checks
// that wr_overflow is high exactly on dropped attempts, and that the read side
// delivers exactly the accepted words, in order, with nothing lost or invented.
// All randomness comes from $random with a fixed seed: fully deterministic.

`timescale 1ns/1ps

module tb_async_fifo;
    localparam WIDTH     = 16;
    localparam ADDR_BITS = 4;
    localparam DEPTH     = 1 << ADDR_BITS;
    localparam ATTEMPTS  = 20000;              // per phase
    localparam NPHASES   = 3;
    localparam MODEL_SZ  = ATTEMPTS * NPHASES;

    reg wr_clk = 1'b0;
    reg rd_clk = 1'b0;
    always #26.0415 wr_clk = ~wr_clk;          // 19.2 MHz
    always #20.0    rd_clk = ~rd_clk;          // 25 MHz

    reg              rst_n = 1'b0;
    reg              wr_en = 1'b0;
    reg  [WIDTH-1:0] wr_data = {WIDTH{1'b0}};
    wire             wr_full, wr_overflow;
    reg              rd_en = 1'b0;
    wire [WIDTH-1:0] rd_data;
    wire             rd_empty;

    async_fifo #(.WIDTH(WIDTH), .ADDR_BITS(ADDR_BITS)) dut (
        .wr_clk(wr_clk), .wr_rst_n(rst_n), .wr_en(wr_en), .wr_data(wr_data),
        .wr_full(wr_full), .wr_overflow(wr_overflow),
        .rd_clk(rd_clk), .rd_rst_n(rst_n), .rd_en(rd_en), .rd_data(rd_data),
        .rd_empty(rd_empty));

    // scoreboard
    reg  [WIDTH-1:0] model [0:MODEL_SZ-1];
    integer model_wr = 0;
    integer model_rd = 0;
    integer errors   = 0;
    integer seed     = 32'h5EED_0001;

    integer phase          = 0;
    integer attempts_done  = 0;   // attempts in the current phase
    integer prod_pct       = 0;   // producer duty in percent
    integer cons_pct       = 0;
    integer n_dropped      = 0;   // per phase
    integer n_accepted     = 0;   // per phase
    integer total_dropped  = 0;
    integer total_accepted = 0;
    integer total_read     = 0;
    integer full_seen      = 0;
    reg     producer_on    = 1'b0;
    reg [WIDTH-1:0] next_word = 16'h0001;

    function integer pct_hit;      // 1 with probability pct %
        input integer pct;
        integer r;
        begin
            r = $random(seed);
            if (r < 0) r = -r;
            pct_hit = ((r % 100) < pct) ? 1 : 0;
        end
    endfunction

    // -------------------------------------------------------------- producer
    // Decide the next request right after the write edge (NBA, so the DUT has
    // already sampled the current one); check the outcome of the current
    // request on the falling edge, when every signal it depends on is stable.
    always @(negedge wr_clk) begin
        if (rst_n && producer_on) begin
            if (wr_en) begin
                if (wr_full) begin
                    n_dropped = n_dropped + 1;
                    full_seen = full_seen + 1;
                    if (!wr_overflow) begin
                        errors = errors + 1;
                        $display("FAIL t=%0t: wr_en while full but wr_overflow=0", $time);
                    end
                end else begin
                    model[model_wr] = wr_data;
                    model_wr = model_wr + 1;
                    n_accepted = n_accepted + 1;
                    if (wr_overflow) begin
                        errors = errors + 1;
                        $display("FAIL t=%0t: wr_overflow=1 on an accepted write", $time);
                    end
                end
                attempts_done = attempts_done + 1;
            end else if (wr_overflow) begin
                errors = errors + 1;
                $display("FAIL t=%0t: wr_overflow=1 without wr_en", $time);
            end
        end
    end

    always @(posedge wr_clk) begin
        if (rst_n && producer_on && attempts_done < ATTEMPTS && pct_hit(prod_pct)) begin
            wr_en   <= 1'b1;
            wr_data <= next_word;
            next_word <= next_word + 16'd1;     // wraps at 65536; order check still exact
        end else begin
            wr_en <= 1'b0;
        end
    end

    // -------------------------------------------------------------- consumer
    always @(negedge rd_clk) begin
        if (rst_n && rd_en && !rd_empty) begin
            if (model_rd >= model_wr) begin
                errors = errors + 1;
                $display("FAIL t=%0t: read %h but scoreboard has nothing pending", $time, rd_data);
            end else begin
                if (rd_data !== model[model_rd]) begin
                    errors = errors + 1;
                    if (errors < 20)
                        $display("FAIL t=%0t: read %h expected %h (idx %0d)",
                                 $time, rd_data, model[model_rd], model_rd);
                end
                model_rd = model_rd + 1;
            end
            total_read = total_read + 1;
        end
    end

    always @(posedge rd_clk) begin
        rd_en <= (rst_n && pct_hit(cons_pct)) ? 1'b1 : 1'b0;
    end

    // -------------------------------------------------------------- sequence
    task run_phase;
        input integer p_pct;
        input integer c_pct;
        input integer expect_drops;   // 1 = drops required, 0 = drops forbidden
        integer guard;
        begin
            prod_pct      = p_pct;
            cons_pct      = c_pct;
            attempts_done = 0;
            n_dropped     = 0;
            n_accepted    = 0;
            @(posedge wr_clk);
            producer_on = 1'b1;
            guard = 0;
            while (attempts_done < ATTEMPTS && guard < 10000000) begin
                @(posedge wr_clk);
                guard = guard + 1;
            end
            // let the last request be evaluated, then stop the producer
            @(negedge wr_clk);
            @(posedge wr_clk);
            producer_on = 1'b0;
            // drain: consumer keeps running; wait until the scoreboard catches up
            guard = 0;
            while (model_rd < model_wr && guard < 100000) begin
                @(posedge rd_clk);
                guard = guard + 1;
            end
            repeat (50) @(posedge rd_clk);
            if (!rd_empty) begin
                errors = errors + 1;
                $display("FAIL phase %0d: FIFO not empty after drain", phase);
            end
            if (model_rd != model_wr) begin
                errors = errors + 1;
                $display("FAIL phase %0d: read %0d words, accepted %0d", phase, model_rd, model_wr);
            end
            if (expect_drops && n_dropped == 0) begin
                errors = errors + 1;
                $display("FAIL phase %0d: expected overflows but saw none", phase);
            end
            if (!expect_drops && n_dropped != 0) begin
                errors = errors + 1;
                $display("FAIL phase %0d: %0d unexpected overflows", phase, n_dropped);
            end
            if (n_accepted + n_dropped != ATTEMPTS) begin
                errors = errors + 1;
                $display("FAIL phase %0d: accepted %0d + dropped %0d != %0d",
                         phase, n_accepted, n_dropped, ATTEMPTS);
            end
            $display("phase %0d: producer %0d%% consumer %0d%% : accepted %0d dropped %0d read-so-far %0d",
                     phase, p_pct, c_pct, n_accepted, n_dropped, model_rd);
            total_dropped  = total_dropped + n_dropped;
            total_accepted = total_accepted + n_accepted;
            phase = phase + 1;
        end
    endtask

    initial begin
        // reset
        repeat (5) @(posedge rd_clk);
        rst_n = 1'b1;
        repeat (5) @(posedge rd_clk);
        if (!rd_empty) begin errors = errors + 1; $display("FAIL: not empty after reset"); end
        if (wr_full)   begin errors = errors + 1; $display("FAIL: full after reset"); end

        run_phase(90, 25, 1);
        run_phase(30, 90, 0);
        run_phase(100, 100, 0);

        $display("total: accepted %0d dropped %0d read %0d (depth %0d)",
                 total_accepted, total_dropped, total_read, DEPTH);
        if (total_read != total_accepted) begin
            errors = errors + 1;
            $display("FAIL: total read %0d != total accepted %0d", total_read, total_accepted);
        end
        if (errors == 0) $display("PASS tb_async_fifo");
        else             $display("FAIL tb_async_fifo: %0d errors", errors);
        $finish;
    end

    // watchdog
    initial begin
        #50_000_000;   // 50 ms
        $display("FAIL tb_async_fifo: watchdog timeout");
        $finish;
    end

endmodule
