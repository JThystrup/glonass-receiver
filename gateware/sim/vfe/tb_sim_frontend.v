// tb_sim_frontend.v -- bit-exact check of sim_frontend.v against glonass/frontend_sim.py.
//
// Plain Verilog-2005 (iverilog -g2005).  Vectors come from gen_vectors.py:
//   +stim=<file>  96-bit lines {when[31:0], addr[31:0], data[31:0]}: bus write
//                 performed as soon as dut.n_cur >= when (one write per cycle, in
//                 file order; the when = 0 block ends with CTRL.RUN)
//   +exp=<file>   expected nibbles, one per line
//   +nstim=N +nsamp=N +ufl=<hex expected per-channel underflow mask>
// Parameters: M (1 or 2) and EN_MODE: 0 = 48 MHz-style 2-of-5 sample_en,
// 1 = sample_en tied high (dedicated 19.2 MHz clock, PIN_CLK_FWD = 1),
// 2 = random sample_en spacing >= M cycles (proves output is timing-independent).
// Checks every sample_valid nibble, the loopback pins (pin_data sampled on the
// FALLING edge of pin_clk, as adc_capture.v does), and the sticky flags at the end.
// Prints PASS or FAIL.
`timescale 1ns/1ps
`default_nettype none

module tb_sim_frontend;
    parameter M       = 2;
    parameter EN_MODE = 0;
    parameter MAXSTIM = 8192;
    parameter MAXSAMP = 1048576;

    reg clk = 1'b0;
    always #10 clk = ~clk;

    reg         rst = 1'b1;
    reg         sample_en = 1'b0;
    reg  [7:0]  addr = 8'd0;
    reg  [31:0] wdata = 32'd0;
    reg         we = 1'b0;
    wire [31:0] rdata;
    wire        sv;
    wire [3:0]  smp;
    wire        pclk;
    wire [3:0]  pdata;
    wire        irq;

    sim_frontend #(.N_CH(12), .M(M), .PIN_CLK_FWD(EN_MODE == 1 ? 1 : 0)) dut (
        .clk(clk), .rst(rst), .sample_en(sample_en),
        .bus_addr(addr), .bus_wdata(wdata), .bus_we(we), .bus_re(1'b0), .bus_rdata(rdata),
        .sample_valid(sv), .sample(smp), .pin_clk(pclk), .pin_data(pdata), .irq(irq));

    reg [95:0] stim [0:MAXSTIM-1];
    reg [3:0]  expv [0:MAXSAMP-1];
    reg [2047:0] stimf, expf;
    integer nstim, nsamp, si, k, kp, errors, perr, cyc;
    reg [31:0] ufl_exp;
    integer gap;
    reg [2:0] ph;
    reg [31:0] lfsr = 32'h1;

    initial begin
        if (!$value$plusargs("stim=%s", stimf) || !$value$plusargs("exp=%s", expf) ||
            !$value$plusargs("nstim=%d", nstim) || !$value$plusargs("nsamp=%d", nsamp) ||
            !$value$plusargs("ufl=%h", ufl_exp)) begin
            $display("FAIL: missing plusargs");
            $finish;
        end
        $readmemh(stimf, stim, 0, nstim - 1);
        $readmemh(expf, expv, 0, nsamp - 1);
        si = 0; k = 0; kp = 0; errors = 0; perr = 0; cyc = 0; gap = 0; ph = 3'd0;
        repeat (5) @(posedge clk);
        @(negedge clk) rst = 1'b0;
    end

    // drive on the falling edge, DUT samples on the rising edge
    always @(negedge clk) if (!rst) begin
        cyc = cyc + 1;
        // sample_en
        case (EN_MODE)
            0: begin
                   sample_en = (ph == 3'd0) || (ph == 3'd2);
                   ph = (ph == 3'd4) ? 3'd0 : ph + 3'd1;
               end
            1: sample_en = 1'b1;
            default: begin
                   lfsr = {lfsr[30:0], lfsr[31] ^ lfsr[21] ^ lfsr[1] ^ lfsr[0]};
                   if (gap == 0) begin
                       sample_en = 1'b1;
                       gap = (M - 1) + lfsr[1:0];
                   end else begin
                       sample_en = 1'b0;
                       gap = gap - 1;
                   end
               end
        endcase
        // bus writes
        we = 1'b0;
        if (si < nstim && stim[si][95:64] <= dut.n_cur[31:0]) begin
            we    = 1'b1;
            addr  = stim[si][39:32];
            wdata = stim[si][31:0];
            si    = si + 1;
        end
        if (cyc > 8 * nsamp + 200000) begin
            $display("FAIL: timeout (%0d samples seen, %0d writes done)", k, si);
            $finish;
        end
    end

    // sample stream check
    always @(posedge clk) if (!rst && sv) begin
        if (k < nsamp) begin
            if (smp !== expv[k]) begin
                errors = errors + 1;
                if (errors <= 10)
                    $display("mismatch sample %0d: rtl %h exp %h", k, smp, expv[k]);
            end
        end
        k = k + 1;
        if (k == nsamp) finish_check;
    end

    // loopback pins: the receiver samples pin_data on the pin_clk FALLING edge
    always @(negedge pclk) if (!rst && (EN_MODE != 1 || sv)) begin
        if (kp < nsamp && pdata !== expv[kp]) begin
            perr = perr + 1;
            if (perr <= 5) $display("pin mismatch sample %0d: pins %h exp %h", kp, pdata, expv[kp]);
        end
        kp = kp + 1;
    end

    task finish_check;
        begin
            repeat (4) @(posedge clk);
            $display("tb_sim_frontend M=%0d EN_MODE=%0d: %0d samples, %0d mismatches, %0d pin mismatches, %0d writes",
                     M, EN_MODE, k, errors, perr, si);
            $display("flags: late=%0d rec_ovf=%0d sym_ovf=%0d en_err=%0d ufl=%03h (exp %03h)",
                     dut.st_late, dut.st_rec_ovf, dut.st_sym_ovf, dut.st_en_err, dut.ufl, ufl_exp[11:0]);
            if (errors == 0 && perr == 0 && kp >= nsamp - 2 && si == nstim && !dut.st_late && !dut.st_rec_ovf &&
                !dut.st_sym_ovf && !dut.st_en_err && dut.ufl == ufl_exp[11:0])
                $display("PASS");
            else
                $display("FAIL");
            $finish;
        end
    endtask
endmodule

`default_nettype wire
