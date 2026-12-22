// tb_corr.v -- bit-exact check of corr_top.v (+ corr_engine.v) against glonass/correlator_model.py.
//
// Plain Verilog-2005 (iverilog -g2005). Vectors from gen_corr_vectors.py:
//   +samples=<file>  one FW-7 nibble per line, streamed with $fscanf (global index = line)
//   +script=<file>   LOAD / WRITE / RELOAD / DISABLE / SNAP lines (see the generator)
//   +nsamp=<N>       samples to feed
//   +got=<file>      every mailbox record read over the bus, "ch w0..w15" (unsorted)
//   +snapgot=<file>  snapshot words, "G ch j0 j1 j2 j3" (valid = 0 -> dashes)
// Parameter GAP_MODE: 0 = one sample every 5 clocks (live 96 MHz / 19.2 MSPS), 1 = random
// spacing 5..8 clocks (replay; proves the output is timing-independent).
// Parameter USE_WB = 1: the DUT is the LiteX wrapper corr_wb.v (Wishbone slave on a 48 MHz sys
// clock, toggle bridge to clk96 = 2 x sys, sample FIFO + >= 5-clock pacer, irq synchroniser)
// with N_ENG engines: samples enter on the sys side (GAP_MODE 0: 2 of every 5 sys cycles =
// 19.2 MSPS, as sample_hub.v paces them; GAP_MODE 1: random 3..4 sys cycles), every register
// access is a Wishbone cycle.  Same vectors, same expected records: the wrapper must not change
// a single bit (run with gen_corr_vectors.py --max-ch 10 for N_ENG = 2).
//
// Everything goes through the register bus exactly as firmware would: LOAD words + strobe,
// DUMP_PENDING polling, DUMP_BANK, 16-word mailbox read with the seq check, RW1C clear,
// SH word + COMMIT_REQ as the reaction to a record, SNAP request + busy poll + readout.
// The sample stream pauses while a SNAP request is being written and the bus process waits
// for SAMPLE_LO == G before writing SNAP (a fed sample can still be buffered inside the
// DUT), so the snapshot lands on exactly the scripted sample index G; SNAP_LO/HI must then
// read G + 1. Also checked over
// the bus: ID / CAPS, a LOAD strobe to the non-existent channel 15 is ignored (no loader
// stall), irq = |(DUMP_PENDING & IRQ_MASK) whenever a pending bit is seen and 0 at the end,
// SAMPLE_LO/HI = samples fed, DUMP_OVERRUN = 0, no sticky STATUS flags, no pending strobes.
// Prints PASS or FAIL for the bus-level checks; the record/snapshot comparison is the text
// diff done by run_corr.sh.
`timescale 1ns/1ps
`default_nettype none

module tb_corr;
    parameter GAP_MODE = 0;
    parameter USE_WB = 0;
    parameter N_ENG = 3;
    localparam N_CH = N_ENG * 5;
    parameter MAXEV = 8192;
    parameter MAXSNAP = 16;
    parameter N_LOADCH = 16;

    reg clk = 1'b0;
    reg sysclk = 1'b0;             // USE_WB: 48 MHz, edges aligned with clk (one PLL)
    generate if (USE_WB) begin : g_clk_wb
        always begin #5.2 clk = ~clk; #5.2 clk = ~clk; sysclk = ~sysclk; end
    end else begin : g_clk
        always #5.2 clk = ~clk;    // ~96 MHz
    end endgenerate
    wire sclk = USE_WB ? sysclk : clk;   // clock of the bus and of the sample stream

    reg         rst = 1'b1;
    reg         sample_valid = 1'b0;
    reg  [3:0]  sample = 4'd0;
    reg  [9:0]  bus_addr = 10'd0;
    reg  [31:0] bus_wdata = 32'd0;
    reg         bus_we = 1'b0, bus_re = 1'b0;
    wire [31:0] bus_rdata;
    wire        irq;

    reg         wb_cyc = 1'b0, wb_stb = 1'b0, wb_we = 1'b0;
    wire        wb_ack;
    wire [31:0] wb_dat_r;
    generate if (USE_WB) begin : g_wb
        wire [31:0] cdc_drops, timeouts;
        wire        dead;
        corr_wb #(.N_ENG(N_ENG), .N_SLOT(5)) dut (
            .sys_clk(sysclk), .sys_rst(rst), .clk96(clk), .clk96_rst(rst),
            .wb_cyc(wb_cyc), .wb_stb(wb_stb), .wb_we(wb_we), .wb_adr(bus_addr), .wb_dat_w(bus_wdata),
            .wb_dat_r(wb_dat_r), .wb_ack(wb_ack),
            .s_valid(sample_valid), .s_sample(sample), .corr_reset(1'b0),
            .irq(irq), .cdc_drops(cdc_drops), .timeouts(timeouts), .dead(dead));
        assign bus_rdata = wb_dat_r;
    end else begin : g_direct
        corr_top #(.N_ENG(N_ENG), .N_SLOT(5)) dut (
            .clk(clk), .rst(rst), .sample_valid(sample_valid), .sample(sample),
            .bus_addr(bus_addr), .bus_wdata(bus_wdata), .bus_we(bus_we), .bus_re(bus_re),
            .bus_rdata(bus_rdata), .irq(irq));
        assign wb_ack = 1'b0; assign wb_dat_r = 32'd0;
    end endgenerate

    // register map (word addresses)
    localparam [9:0] A_ID = 10'h000, A_CAPS = 10'h001, A_CTRL = 10'h002, A_STATUS = 10'h003,
                     A_SCNT_LO = 10'h004, A_SCNT_HI = 10'h005, A_PENDING = 10'h006, A_OVERRUN = 10'h007,
                     A_IRQ_MASK = 10'h008, A_BANK = 10'h009, A_SNAP = 10'h00A, A_SNAP_LO = 10'h00B,
                     A_SNAP_HI = 10'h00C, A_CH_EN = 10'h00D, A_LD_PEND = 10'h00E, A_CM_PEND = 10'h00F,
                     A_DIS_PEND = 10'h010;

    // ---------------------------------------------------------------- script storage
    reg [2047:0] f_samples, f_script, f_got, f_snapgot;
    integer nsamp;
    reg [31:0]  ld_w [0:N_LOADCH-1][0:7];
    reg         ld_used [0:N_LOADCH-1];
    integer     nev;
    reg [3:0]   ev_ch   [0:MAXEV-1];
    reg [15:0]  ev_after[0:MAXEV-1];
    reg [1:0]   ev_kind [0:MAXEV-1];      // 0 WRITE 1 RELOAD 2 DISABLE
    reg         ev_done [0:MAXEV-1];      // each scripted reaction fires once
    reg [1:0]   ev_reg  [0:MAXEV-1];      // WRITE: 0 CARR_FCW 1 CODE_FCW 2 DUMP_EPOCHS 3 HALF_SPACING
    reg [31:0]  ev_val  [0:MAXEV-1];
    reg [255:0] ev_load [0:MAXEV-1];
    integer     nsnaps;
    reg [31:0]  snap_g [0:MAXSNAP-1];

    // ---------------------------------------------------------------- shared state
    integer  n_fed = 0;
    reg      stream_done = 1'b0;
    reg      stream_go = 1'b0;          // set after CTRL.EN: the DUT accepts samples from here
    reg      snap_now = 1'b0;           // stream asks the bus process to write SNAP
    integer  errors = 0;
    integer  fgot, fsnap;

    // ---------------------------------------------------------------- bus tasks
    integer wb_lat;
    task wb_cycle(input t_we, input [9:0] t_a, input [31:0] t_d, output [31:0] t_q);
        begin
            @(negedge sysclk); wb_cyc = 1'b1; wb_stb = 1'b1; wb_we = t_we; bus_addr = t_a; bus_wdata = t_d; wb_lat = 0;
            @(posedge sysclk); #1;
            while (!wb_ack && wb_lat <= 2000) begin      // (no `disable`: Verilator mis-parses it in a task)
                @(posedge sysclk); #1; wb_lat = wb_lat + 1;
            end
            if (!wb_ack) begin $display("FAIL: Wishbone timeout at %0t", $time); errors = errors + 1; end
            t_q = bus_rdata;
            if (t_q == 32'hDEADC10C) begin $display("FAIL: bridge returned DEADC10C"); errors = errors + 1; end
            @(posedge sysclk); #1; wb_cyc = 1'b0; wb_stb = 1'b0; wb_we = 1'b0;
        end
    endtask
    reg [31:0] wb_dummy;
    task bus_write(input [9:0] a, input [31:0] d);
        begin
            if (USE_WB) wb_cycle(1'b1, a, d, wb_dummy);
            else begin
                @(negedge clk); bus_addr = a; bus_wdata = d; bus_we = 1'b1;
                @(negedge clk); bus_we = 1'b0;
            end
        end
    endtask
    task bus_read(input [9:0] a, output [31:0] d);
        begin
            if (USE_WB) wb_cycle(1'b0, a, 32'd0, d);
            else begin
                @(negedge clk); bus_addr = a; bus_re = 1'b1;
                @(negedge clk); bus_re = 1'b0;
                @(negedge clk); d = bus_rdata;
            end
        end
    endtask

    // ---------------------------------------------------------------- script parsing
    reg [63:0]  cmd;
    reg [95:0]  regname;
    reg [31:0]  a0, a1, a2, a3, a4, a5, a6, a7, ch, after;
    integer fscr, rc, i, j;
    task parse_script;
        begin
            nev = 0; nsnaps = 0;
            for (i = 0; i < N_LOADCH; i = i + 1) ld_used[i] = 1'b0;
            for (i = 0; i < MAXEV; i = i + 1) ev_done[i] = 1'b0;
            fscr = $fopen(f_script, "r");
            if (fscr == 0) begin $display("FAIL: cannot open script"); $finish; end
            while (!$feof(fscr)) begin
                rc = $fscanf(fscr, "%s", cmd);
                if (rc == 1) begin
                    if (cmd == "LOAD") begin
                        rc = $fscanf(fscr, "%h %h %h %h %h %h %h %h %h", ch, a0, a1, a2, a3, a4, a5, a6, a7);
                        ld_w[ch][0] = a0; ld_w[ch][1] = a1; ld_w[ch][2] = a2; ld_w[ch][3] = a3;
                        ld_w[ch][4] = a4; ld_w[ch][5] = a5; ld_w[ch][6] = a6; ld_w[ch][7] = a7;
                        ld_used[ch] = 1'b1;
                    end else if (cmd == "WRITE") begin
                        rc = $fscanf(fscr, "%h %h %s %h", ch, after, regname, a0);
                        ev_ch[nev] = ch[3:0]; ev_after[nev] = after[15:0]; ev_kind[nev] = 2'd0; ev_val[nev] = a0;
                        ev_reg[nev] = (regname == "CARR_FCW") ? 2'd0 : (regname == "CODE_FCW") ? 2'd1 :
                                      (regname == "DUMP_EPOCHS") ? 2'd2 : 2'd3;
                        nev = nev + 1;
                    end else if (cmd == "RELOAD") begin
                        rc = $fscanf(fscr, "%h %h %h %h %h %h %h %h %h %h", ch, after, a0, a1, a2, a3, a4, a5, a6, a7);
                        ev_ch[nev] = ch[3:0]; ev_after[nev] = after[15:0]; ev_kind[nev] = 2'd1;
                        ev_load[nev] = {a7, a6, a5, a4, a3, a2, a1, a0};
                        nev = nev + 1;
                    end else if (cmd == "DISABLE") begin
                        rc = $fscanf(fscr, "%h %h", ch, after);
                        ev_ch[nev] = ch[3:0]; ev_after[nev] = after[15:0]; ev_kind[nev] = 2'd2;
                        nev = nev + 1;
                    end else if (cmd == "SNAP") begin
                        rc = $fscanf(fscr, "%h", a0);
                        snap_g[nsnaps] = a0; nsnaps = nsnaps + 1;
                    end else begin
                        $display("FAIL: unknown script command %0s", cmd); $finish;
                    end
                end
            end
            $fclose(fscr);
        end
    endtask

    // ---------------------------------------------------------------- sample stream
    integer fsmp, gap, si, nib_rc;
    reg [3:0] nib;
    reg snap_issued = 1'b0;
    reg [15:0] lfsr = 16'hACE1;
    initial begin gap = 0; si = 0; end
    reg wb_ph = 1'b0;                      // USE_WB GAP_MODE 0: gaps alternate 1, 2 (2 of 5 cycles)
    always @(negedge sclk) if (!rst) begin
        sample_valid = 1'b0;
        if (stream_go && !stream_done) begin
            if (snap_issued) begin
                if (!snap_now) begin snap_issued = 1'b0; si = si + 1; end
            end else if (si < nsnaps && n_fed == snap_g[si]) begin
                snap_now = 1'b1; snap_issued = 1'b1;
            end else if (gap > 0) begin
                gap = gap - 1;
            end else begin
                nib_rc = $fscanf(fsmp, "%h", nib);
                if (nib_rc != 1) begin
                    $display("FAIL: sample file ended at %0d", n_fed); errors = errors + 1; stream_done = 1'b1;
                end else begin
                    sample = nib; sample_valid = 1'b1; n_fed = n_fed + 1;
                    lfsr = {lfsr[14:0], lfsr[15] ^ lfsr[13] ^ lfsr[12] ^ lfsr[10]};
                    if (USE_WB) begin
                        wb_ph = ~wb_ph;
                        gap = (GAP_MODE == 0) ? (wb_ph ? 1 : 2) : 2 + lfsr[0];
                    end else
                        gap = (GAP_MODE == 0) ? 4 : 4 + lfsr[1:0];
                    if (n_fed == nsamp) stream_done = 1'b1;
                end
            end
        end
    end

    // ---------------------------------------------------------------- record service
    reg [31:0] pend, bankr, w [0:15], v, st;
    reg [31:0] seq;
    integer c, k, e, ncommit, nrec, snaps_read, pass_idle, nld, nsnap_exp, wd_fed, wd_rec, irq_seen;
    task write_ch(input [3:0] chn, input [3:0] wd, input [31:0] d);
        bus_write(10'h100 + {chn, wd}, d);
    endtask
    task service_channel(input [3:0] chn);
        begin
            bus_read(A_BANK, bankr);
            for (k = 0; k < 16; k = k + 1)
                bus_read(10'h200 + {chn, bankr[chn], k[3:0]}, w[k]);
            if (w[0][31:16] != w[15][15:0]) begin
                $display("FAIL: ch %0d seq marker mismatch w0=%08x w15=%08x", chn, w[0], w[15]);
                errors = errors + 1;
            end
            seq = w[0][31:16];
            if (chn < 10) $fwrite(fgot, "0%0d", chn); else $fwrite(fgot, "%0d", chn);
            for (k = 0; k < 16; k = k + 1) $fwrite(fgot, " %08x", w[k]);
            $fwrite(fgot, "\n");
            nrec = nrec + 1;
            if (nrec % 1000 == 0) $display("tb: %0d records, %0d samples fed, %0t", nrec, n_fed, $time);
            bus_write(A_PENDING, 32'd1 << chn);
            // firmware reaction to this record
            ncommit = 0;
            for (e = 0; e < nev; e = e + 1) begin
                if (ev_ch[e] == chn && ev_after[e] == seq[15:0] && !ev_done[e]) begin
                    ev_done[e] = 1'b1;
                    case (ev_kind[e])
                        2'd0: begin write_ch(chn, 4'd8 + ev_reg[e], ev_val[e]); ncommit = ncommit + 1; end
                        2'd1: begin
                            for (k = 0; k < 8; k = k + 1) write_ch(chn, k[3:0], ev_load[e][k*32 +: 32]);
                            write_ch(chn, 4'd12, 32'd1);
                        end
                        default: write_ch(chn, 4'd12, 32'd2);
                    endcase
                end
            end
            if (ncommit > 0) write_ch(chn, 4'd12, 32'd4);
        end
    endtask
    task read_snapshot(input [31:0] g);
        begin
            v = 32'd1;
            while (v[0]) bus_read(A_SNAP, v);
            bus_read(A_SNAP_LO, v);
            if (v != g + 32'd1) begin
                $display("FAIL: SNAP_LO %08x, expected G+1 = %08x", v, g + 32'd1); errors = errors + 1;
            end
            bus_read(A_SNAP_HI, v);
            if (v != 32'd0) begin $display("FAIL: SNAP_HI %08x", v); errors = errors + 1; end
            for (c = 0; c < N_LOADCH; c = c + 1) if (ld_used[c]) begin
                bus_read(10'h040 + c[3:0] * 4, w[0]);
                bus_read(10'h040 + c[3:0] * 4 + 1, w[1]);
                bus_read(10'h040 + c[3:0] * 4 + 2, w[2]);
                bus_read(10'h040 + c[3:0] * 4 + 3, w[3]);
                if (w[0][31])
                    $fwrite(fsnap, "%08x %s%0d %08x %08x %08x %08x\n", g, (c < 10) ? "0" : "", c, w[0], w[1], w[2], w[3]);
                else
                    $fwrite(fsnap, "%08x %s%0d 00000000 -------- -------- --------\n", g, (c < 10) ? "0" : "", c);
            end
            snaps_read = snaps_read + 1;
        end
    endtask

    initial begin
        if (!$value$plusargs("samples=%s", f_samples) || !$value$plusargs("script=%s", f_script) ||
            !$value$plusargs("nsamp=%d", nsamp) || !$value$plusargs("got=%s", f_got) ||
            !$value$plusargs("snapgot=%s", f_snapgot)) begin
            $display("FAIL: missing plusargs"); $finish;
        end
        parse_script;
        fsmp = $fopen(f_samples, "r");
        fgot = $fopen(f_got, "w");
        fsnap = $fopen(f_snapgot, "w");
        if (fsmp == 0 || fgot == 0 || fsnap == 0) begin $display("FAIL: cannot open files"); $finish; end
        nrec = 0; snaps_read = 0; pass_idle = 0; irq_seen = 0;
        repeat (8) @(negedge clk);
        rst = 1'b0;
        repeat (8) @(negedge clk);
        bus_read(A_ID, v);
        if (v != 32'h434F5202) begin $display("FAIL: ID %08x", v); errors = errors + 1; end
        bus_read(A_CAPS, v);
        if (v[7:0] != N_CH || v[11:8] != N_ENG || v[15:12] != 4'd5 || v[23:16] != 8'd24 || v[27:24] != 4'd4) begin
            $display("FAIL: CAPS %08x (want N_CH %0d, N_ENG %0d, N_SLOT 5, 24 acc bits, 4 LUT bits)", v, N_CH, N_ENG); errors = errors + 1;
        end
        // a LOAD strobe to channel 15 (no engine behind it) must be ignored, not stall the loader
        for (k = 0; k < 8; k = k + 1) write_ch(4'd15, k[3:0], 32'h10000000);
        write_ch(4'd15, 4'd8, 32'h10000000);
        write_ch(4'd15, 4'd12, 32'd7);
        repeat (40) @(negedge clk);
        bus_read(A_LD_PEND, v);  if (v != 0) begin $display("FAIL: ch15 LOAD left LD_PENDING %04x", v); errors = errors + 1; end
        bus_read(A_CM_PEND, v);  if (v != 0) begin $display("FAIL: ch15 COMMIT left CM_PENDING %04x", v); errors = errors + 1; end
        bus_read(A_DIS_PEND, v); if (v != 0) begin $display("FAIL: ch15 DISABLE left DIS_PENDING %04x", v); errors = errors + 1; end
        bus_read(A_STATUS, v);   if (v[4]) begin $display("FAIL: loader busy after ch15 strobe"); errors = errors + 1; end
        bus_read(10'h100 + {4'd15, 4'd13}, v);
        if (v != 0) begin $display("FAIL: ch15 SH_MASK %08x", v); errors = errors + 1; end
        bus_write(A_IRQ_MASK, 32'hFFFF);
        // LOAD every scripted channel, then wait for the loader
        nld = 0;
        for (c = 0; c < N_LOADCH; c = c + 1) if (ld_used[c]) begin
            for (k = 0; k < 8; k = k + 1) write_ch(c[3:0], k[3:0], ld_w[c][k]);
            write_ch(c[3:0], 4'd12, 32'd1);
            nld = nld + 1;
        end
        nsnap_exp = 0;
        for (k = 0; k < nsnaps; k = k + 1) if (snap_g[k] < nsamp) nsnap_exp = nsnap_exp + 1;
        $display("tb: %0d loads issued, %0d events, %0d snapshots (%0d inside the run)", nld, nev, nsnaps, nsnap_exp);
        v = 32'd1;
        while (v != 0) bus_read(A_LD_PEND, v);
        $display("tb: loads applied at %0t", $time);
        bus_write(A_CTRL, 32'd1);                 // enable: the stream starts
        @(negedge sclk); stream_go = 1'b1;
        // service loop
        while (!(stream_done && pass_idle >= 3 && snaps_read == nsnap_exp)) begin
            if (snap_now) begin
                // the stream has stopped after feeding sample G-1, but that sample may still
                // be buffered (accepted, revolution not started): wait until SAMPLE_LO == G,
                // i.e. G is the next sample to be taken, or the snapshot lands on G-1
                v = 32'd0;
                while (v != snap_g[si]) bus_read(A_SCNT_LO, v);
                bus_write(A_SNAP, 32'd1);
                snap_now = 1'b0;
                read_snapshot(snap_g[si]);
            end
            bus_read(A_PENDING, pend);
            if (pend == 0) begin
                if (stream_done) pass_idle = pass_idle + 1;
                repeat (20) @(negedge clk);
            end else begin
                if (USE_WB) repeat (3) @(negedge sysclk);   // irq crosses 2 sys flops
                // pending bits only grow until we clear them, so irq (level) must be 1 now
                if (!irq) begin
                    if (errors < 5) $display("FAIL: irq low with DUMP_PENDING %04x and IRQ_MASK FFFF", pend);
                    errors = errors + 1;
                end
                irq_seen = irq_seen + 1;
                pass_idle = 0;
                for (c = 0; c < 16; c = c + 1) if (pend[c]) service_channel(c[3:0]);
            end
        end
        if (irq_seen == 0) begin $display("FAIL: irq never observed"); errors = errors + 1; end
        repeat (4) @(negedge sclk);
        if (irq) begin $display("FAIL: irq still high with DUMP_PENDING clear"); errors = errors + 1; end
        bus_read(A_OVERRUN, v); if (v != 0) begin $display("FAIL: DUMP_OVERRUN %04x", v); errors = errors + 1; end
        bus_read(A_CH_EN, v);
        $display("tb: CH_ENABLED at end = %04x", v[15:0]);
        bus_read(A_SCNT_LO, v);
        if (v != n_fed) begin $display("FAIL: SAMPLE_LO %0d, fed %0d", v, n_fed); errors = errors + 1; end
        bus_read(A_SCNT_HI, v);
        if (v != 0) begin $display("FAIL: SAMPLE_HI %08x", v); errors = errors + 1; end
        bus_read(A_STATUS, st);
        if (st[2:1] != 2'b00) begin
            $display("FAIL: STATUS sticky flags %08x (drop=%0d fifo_ovf=%0d)", st, st[1], st[2]);
            errors = errors + 1;
        end
        bus_read(A_LD_PEND, v);  if (v != 0) begin $display("FAIL: LD_PENDING %04x", v); errors = errors + 1; end
        bus_read(A_CM_PEND, v);  if (v != 0) begin $display("FAIL: CM_PENDING %04x", v); errors = errors + 1; end
        bus_read(A_DIS_PEND, v); if (v != 0) begin $display("FAIL: DIS_PENDING %04x", v); errors = errors + 1; end
        $fclose(fgot); $fclose(fsnap); $fclose(fsmp);
        $display("records=%0d snapshots=%0d samples=%0d", nrec, snaps_read, n_fed);
        if (errors == 0) $display("PASS (bus-level checks); compare got vs expected");
        else $display("FAIL: %0d errors", errors);
        $finish;
    end

    // watchdog: no progress (samples fed, records read) for 5 ms of sim time (~480k clocks)
    initial begin
        wd_fed = -1; wd_rec = -1;
        while (1) begin
            #5_000_000;
            if (n_fed == wd_fed && nrec == wd_rec) begin $display("FAIL: watchdog (no progress)"); $finish; end
            wd_fed = n_fed; wd_rec = nrec;
        end
    end
endmodule

`default_nettype wire
