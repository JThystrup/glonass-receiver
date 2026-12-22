// corr_top.v -- GLONASS L1OF correlator block: N_ENG x N_SLOT channels, one clock, CSR bus.
//
// Plain Verilog-2005. Wraps N_ENG corr_engine barrel rings (default 3 x 5 = 15 channels)
// around a shared sample sequencer, a LOAD/COMMIT loader, the record drain, the record
// mailbox BRAM and the config staging BRAM. Bit-exact with glonass/correlator_model.py:
// gateware/sim/corr/tb_corr.v diffs every mailbox record against records_to_text().
//
// Clocking / sample interface
//   One clock `clk`. Intended: clk96 (19.2 MHz x 5, FW-9 clear; litex/cores/crg.py) with
//   sample_valid one clock per 19.2 MSPS sample (1 of 5). Any spacing >= N_SLOT clocks is
//   accepted and gives identical results (replay from a stored capture at any rate); a
//   second sample_valid inside one N_SLOT-clock ring revolution is DROPPED and sets
//   STATUS.SAMPLE_DROP (sticky). Samples are buffered for one revolution, so the latency
//   from sample_valid to the start of its revolution is 1..N_SLOT clocks. `sample` = FW-7 nibble {I1, I0, Q1, Q0}, same as the
//   adc_capture.v / sim_frontend.v stream. sample_valid is ignored while CTRL.EN = 0.
//   Global sample index g counts accepted samples (48 bits).
//
// Register bus (clk domain, word addresses, 10 bits = 4 KiB): a write happens on the
// rising edge where bus_we = 1. Reads are pipelined: bus_rdata is valid TWO cycles after
// bus_addr is presented (the mailbox is a synchronous BRAM). bus_re only matters for the
// SAMPLE_COUNT_HI / SNAP_SAMPLE_HI snapshots. A LiteX/Wishbone wrapper maps this 1:1
// (ack two cycles after the strobe) and, if the block runs on clk96 while the CPU is on
// sys, puts a Wishbone clock-domain bridge in front of it.
//
//   0x000 ID           R  0x434F5202 ("COR", map v2)
//   0x001 CAPS         R  [7:0] N_CH  [11:8] N_ENG  [15:12] N_SLOT  [23:16] 24 (acc bits)
//                         [27:24] 4 (LUT phase bits)
//   0x002 CTRL         RW [0] EN (sample_valid honoured)  W [31] SOFT_RESET (everything:
//                         channels disabled, g = 0, FIFOs/pending/loader/drain cleared;
//                         takes effect one clock after the write, like `rst`)
//   0x003 STATUS       R  [0] current ring revolution carries a sample [1] SAMPLE_DROP (sticky)
//                         [2] FIFO_OVF (sticky, any engine) [3] SNAP busy [4] loader busy
//                         [5] drain busy;  W: any value clears bit 1 only. FIFO_OVF is
//                         cleared only by rst / SOFT_RESET (it must never set: <= N_SLOT
//                         records + N_SLOT snapshots per revolution fit the 16-deep FIFO).
//   0x004 SAMPLE_LO    R  g[31:0] of the NEXT sample to be accepted (reading latches HI)
//   0x005 SAMPLE_HI    R  g[47:32] latched by the LO read
//   0x006 DUMP_PENDING RW1C bit c: a complete record for channel c is in the mailbox
//   0x007 DUMP_OVERRUN RW1C bit c: a record completed while DUMP_PENDING[c] was still set
//   0x008 IRQ_MASK     RW irq = |(DUMP_PENDING & IRQ_MASK), level
//   0x009 DUMP_BANK    R  bit c: mailbox bank (= seq[0]) of channel c's newest record
//   0x00A SNAP         W  any value: request a measurement snapshot (ignored while busy)
//                      R  [0] busy (request accepted, snapshot words not all written yet).
//                         The request is taken up by the NEXT accepted sample, so busy
//                         stays set until samples flow (CTRL.EN = 1 and sample_valid
//                         present): do not poll it with the stream stopped; SOFT_RESET
//                         clears it.
//   0x00B SNAP_LO      R  SNAP_SAMPLE[31:0]: the sample index the snapshot describes
//   0x00C SNAP_HI      R  SNAP_SAMPLE[47:32] latched by the LO read
//   0x00D CH_ENABLED   R  bit c: channel enabled
//   0x00E LD_PENDING   R  bit c: LOAD strobe not yet applied
//   0x00F CM_PENDING   R  bit c: COMMIT_REQ strobe not yet applied
//   0x010 DIS_PENDING  R  bit c: DISABLE strobe not yet applied
//   0x040 + 4c + j     R  snapshot of channel c (see below)
//   0x100 + 16c + w    per-channel staging, c = 0..N_CH-1 (writes with c >= N_CH are
//                      ignored; reads of them return 0):
//         w0 LD_CARR_PHASE  w1 LD_CARR_FCW  w2 LD_CODE_CHIP (0..510)  w3 LD_CODE_FRAC
//         w4 LD_CODE_FCW  w5 LD_HALF_SPACING  w6 LD_DUMP_EPOCHS  w7 LD_START_SAMPLE
//         w8 SH_CARR_FCW  w9 SH_CODE_FCW  w10 SH_DUMP_EPOCHS  w11 SH_HALF_SPACING
//         (w0..w11 are write-only BRAM; writing an SH word sets its bit in SH_MASK)
//         w12 CH_CTRL  W  [0] LOAD  [1] DISABLE  [2] COMMIT_REQ  (strobes)
//         w13 SH_MASK  R  [3:0] = {half_spacing, dump_epochs, code_fcw, carr_fcw} written
//                         since the last COMMIT_REQ
//   0x200 + 32c + 16b + w  R  mailbox: record of channel c, bank b, word w (below)
//
// Strobe semantics (model: Channel.load / disable / write_* + commit):
//   LOAD        the loader fetches w0..w7 (clamping w4 / w6) and applies them at the
//               channel's next hop D (<= ~20 clocks later): the channel arms and integrates from the first
//               sample with g >= LD_START_SAMPLE (32-bit wrap-safe compare), the loaded
//               phases applying to that sample. Clears the armed shadow, seq = 0, the
//               first record carries FLAG_FIRST. code_fcw / dump_epochs are clamped.
//   COMMIT_REQ  the loader fetches the SH words whose SH_MASK bit is set and arms them
//               (clamped); they commit at the channel's next dump and are in effect from
//               the advance after EPOCH_SAMPLE of that record. Firmware reads record n,
//               writes SH words + COMMIT_REQ during period n+1, commit at dump n+1, in
//               effect for period n+2 -- exactly glonass/track.py's latency. Do not write
//               SH words of a channel while its CM_PENDING bit is set.
//   DISABLE     stops the channel at its next hop D; no record for the partial period;
//               pending LOAD / COMMIT_REQ / SH_MASK of that channel are dropped.
//   Strobes are serviced one at a time in channel order; the last strobe written for a
//   channel wins (LOAD cancels DISABLE and vice versa).
//   Timing (for 96 MHz inside the SoC): a CH_CTRL / SH-word write reaches the
//   pending bits and SH_MASK one clock after the bus write; the loader's "still pending" check
//   is a register; the engines' ack is registered (pending cleared one clock after the apply).
//   None of this is visible at record level (gateware/sim/corr/run_corr.sh, all variants).
//
// Mailbox record (16 words, EpochRecord.to_words()), bank = seq & 1, word 15 written last:
//   0  seq[15:0] << 16 | n_epochs[3:0] << 8 | flags (b0 FIRST, b1 COMMIT)
//   1-6 EI EQ PI PQ LI LQ (signed 24 bit, sign-extended)   7 EPOCH_SAMPLE (= g + 1)
//   8 CODE_FRAC at EPOCH_SAMPLE  9 CARR_PHASE at EPOCH_SAMPLE  10 N_SAMPLES
//   11 CARR_FCW in effect  12 CODE_FCW in effect  13-14 0  15 seq[15:0]
//   Firmware: b = DUMP_BANK[c]; read words 0..15; accept if w0 >> 16 == w15; then
//   clear DUMP_PENDING[c]. A bank is rewritten only two records later.
//
// Measurement snapshot (pseudorange formation): a SNAP write is taken up at the start of
// the next sample revolution (sample G; note a sample already accepted and buffered for
// its revolution counts as "next", so with a paused stream read SAMPLE_LO first, and in
// general read SNAP_LO/HI rather than assume G) and every channel pushes its NCO state as it
// stands at the START of sample G + 1 -- code chip + fraction, carrier phase, epochs
// completed in the current dump period -- i.e. the state produced by sample G's advance,
// the same convention as a record's CODE_FRAC / CARR_PHASE. SNAP_SAMPLE = G + 1. Words at
// 0x040 + 4c: j0 {valid[31], 0, epoch_cnt[15:12], 0, chip[8:0]}, j1 code_frac,
// j2 carr_phase, j3 seq of the record whose period contains sample G + 1. valid = channel
// enabled and started. SNAP.busy falls when the last channel's words are written
// (< 200 clocks). If channel c dumps at sample G its snapshot equals the record's fields
// (chip 0, epoch_cnt 0, seq + 1). Model equivalent: after Channel.process() of samples
// 0..G, read code_chip / code_frac / carr_phase and U // CODE_PERIOD_UNITS.
//
// Resources: see docs/reference/CORR_RTL.md (yosys/nextpnr numbers).
`timescale 1ns/1ps
`default_nettype none
`include "corr_params.vh"

module corr_top #(
    parameter N_ENG  = 3,
    parameter N_SLOT = 5
) (
    input  wire        clk,
    input  wire        rst,            // synchronous, active high
    input  wire        sample_valid,
    input  wire [3:0]  sample,         // {I1, I0, Q1, Q0}
    input  wire [9:0]  bus_addr,       // word address
    input  wire [31:0] bus_wdata,
    input  wire        bus_we,
    input  wire        bus_re,
    output reg  [31:0] bus_rdata,      // valid 2 cycles after bus_addr
    output wire        irq
);
    localparam N_CH = N_ENG * N_SLOT;        // <= 16
    localparam FW   = `CORR_FW;
    localparam [7:0]  N_CH8 = N_CH;
    localparam [3:0]  N_ENG4 = N_ENG, N_SLOT4 = N_SLOT;
    localparam [4:0]  N_CH5 = N_CH;
    localparam [2:0]  LAST_K = N_SLOT - 1;
    localparam [1:0]  OP_LOAD = 2'd1, OP_COMMIT = 2'd2, OP_DISABLE = 2'd3;

    // register addresses
    localparam [4:0] A_ID = 5'h00, A_CAPS = 5'h01, A_CTRL = 5'h02, A_STATUS = 5'h03,
                     A_SCNT_LO = 5'h04, A_SCNT_HI = 5'h05, A_PENDING = 5'h06, A_OVERRUN = 5'h07,
                     A_IRQ_MASK = 5'h08, A_BANK = 5'h09, A_SNAP = 5'h0A, A_SNAP_LO = 5'h0B,
                     A_SNAP_HI = 5'h0C, A_CH_EN = 5'h0D, A_LD_PEND = 5'h0E, A_CM_PEND = 5'h0F,
                     A_DIS_PEND = 5'h10;

    wire is_global = (bus_addr[9:5] == 5'd0);
    wire is_snap   = (bus_addr[9:6] == 4'b0001);
    wire is_cfg    = (bus_addr[9:8] == 2'b01);
    wire is_mbox   = bus_addr[9];
    wire [3:0] cfg_ch = bus_addr[7:4];
    wire [3:0] cfg_w  = bus_addr[3:0];
    // the register space allows 16 channels; a strobe to a channel without an engine
    // would otherwise wait forever for an ack and stall the loader for every channel
    wire       cfg_ch_ok = ({1'b0, cfg_ch} < N_CH5);

    // ------------------------------------------------------------------ control regs
    reg        ctrl_en;
    reg [15:0] irq_mask, pending, overrun, bank;
    reg        st_drop;
    wire wr_global = bus_we & is_global;
    // soft reset is registered: the bus decode would otherwise fan out combinationally to
    // every register and LUTRAM write enable in the block (the 96 MHz critical path)
    reg  srst;
    always @(posedge clk) srst <= rst | (wr_global & (bus_addr[4:0] == A_CTRL) & bus_wdata[31]);

    // ------------------------------------------------------------------ sequencer
    // The engines' rings free-run: k counts the N_SLOT hops of a revolution forever. A
    // sample accepted during a revolution is buffered and becomes the next revolution's
    // sample (rev_valid = 1); a revolution without a sample is a null revolution.
    reg [2:0]  k;
    reg        rev_valid;
    reg [3:0]  smp, sbuf;
    reg        spend;                         // a sample is buffered for the next revolution
    reg [47:0] g_next;
    reg [31:0] g_cur;
    reg [15:0] g_hi_l, snap_hi_l;
    reg [31:0] gq1, gq2, gq3;                 // g + 1 pipeline to hop D
    reg        snap_req, snap_a_r, snap_busy;
    reg [47:0] snap_sample;
    reg [4:0]  snap_left;
    wire accept = sample_valid & ctrl_en;
    wire last   = (k == LAST_K);
    wire take   = last & (spend | accept);    // the next revolution carries a sample
    wire snap_wr = wr_global & (bus_addr[4:0] == A_SNAP);
    wire snap_done;                            // drain wrote the last snapshot word

    always @(posedge clk) begin
        if (srst) begin
            k <= 3'd0; rev_valid <= 1'b0; smp <= 4'd0; sbuf <= 4'd0; spend <= 1'b0;
            g_next <= 48'd0; g_cur <= 32'd0;
            gq1 <= 32'd0; gq2 <= 32'd0; gq3 <= 32'd0;
            snap_req <= 1'b0; snap_a_r <= 1'b0; snap_busy <= 1'b0; snap_sample <= 48'd0; snap_left <= 5'd0;
            st_drop <= 1'b0;
        end else begin
            k <= last ? 3'd0 : k + 3'd1;
            if (last) begin
                rev_valid <= spend | accept;
                snap_a_r  <= take & snap_req;
                if (take) begin
                    smp    <= spend ? sbuf : sample;
                    g_cur  <= g_next[31:0];
                    g_next <= g_next + 48'd1;
                    snap_req <= 1'b0;
                    if (snap_req) begin
                        snap_sample <= g_next + 48'd1;
                        snap_left   <= N_CH5;
                    end
                end
                if (spend & accept) sbuf <= sample;     // the buffered one goes, the new one waits
                else spend <= 1'b0;
            end else if (accept) begin
                if (spend) st_drop <= 1'b1;             // two samples inside one revolution
                else begin sbuf <= sample; spend <= 1'b1; end
            end
            if (wr_global && bus_addr[4:0] == A_STATUS) st_drop <= 1'b0;
            gq1 <= g_cur + 32'd1;
            gq2 <= gq1;
            gq3 <= gq2;
            if (snap_wr & ~snap_busy) begin snap_req <= 1'b1; snap_busy <= 1'b1; end
            if (snap_done) begin
                snap_left <= snap_left - 5'd1;
                if (snap_left == 5'd1) snap_busy <= 1'b0;
            end
        end
    end

    // ------------------------------------------------------------------ config staging BRAM
    // 256 x 32 (one DP16KD): bus writes {ch, w} for w = 0..11; the loader reads.
    reg  [31:0] cfgm [0:255];
    reg  [31:0] cfgm_q;
    reg  [7:0]  cfgm_raddr;
    integer mi;
    initial for (mi = 0; mi < 256; mi = mi + 1) cfgm[mi] = 32'd0;
    wire        cfgm_we = bus_we & is_cfg & cfg_ch_ok & (cfg_w < 4'd12);
    always @(posedge clk) begin
        if (cfgm_we) cfgm[{cfg_ch, cfg_w}] <= bus_wdata;
        cfgm_q <= cfgm[cfgm_raddr];
    end

    // ------------------------------------------------------------------ strobes + loader
    reg [15:0] ld_pend, dis_pend, cm_pend;
    reg [63:0] shm;                                    // SH_MASK, 4 bits per channel
    reg [1:0]  lst;                                    // 0 idle, 1 fetch, 2 apply, 3 settle (DISABLE)
    reg [3:0]  lch, fk, rd_pos_d, rd_pos_d2;
    reg [15:0] lch_oh;                                 // one-hot of lch: every per-channel
                                                       // mask below is AND/OR, no indexed selects
    reg [1:0]  lop;
    reg [3:0]  lmask;
    reg        rd_v_d, rd_v_d2, rd_v_d3, rd_v_d4;   // BRAM read: address, sync read, re-register, clamp = 4 cycles
    reg [3:0]  rd_pos_d3, rd_pos_d4;
    reg [31:0] cq1, cq2;                      // BRAM word re-registered (DP16KD outputs are slow), then clamped
    reg [255:0] hold;
    wire       ch_ctrl_wr = bus_we & is_cfg & cfg_ch_ok & (cfg_w == 4'd12);
    wire       sh_wr      = bus_we & is_cfg & cfg_ch_ok & (cfg_w[3:2] == 2'b10);   // w8..w11
    // model clamps, applied once here so the engines' hop-D write data is a plain register
    function [31:0] clamp_word;
        input [3:0]  pos;                                // hold word position
        input [31:0] v;
        begin
            case (pos)
                4'd4:    clamp_word = (v < `CORR_CODE_FCW_MIN) ? `CORR_CODE_FCW_MIN : v;
                4'd6:    clamp_word = (v == 32'd0) ? 32'd1 : (v > 32'd10) ? {28'd0, `CORR_MAX_DUMP_EPOCHS} : {28'd0, v[3:0]};
                default: clamp_word = v;
            endcase
        end
    endfunction
    // channel -> engine, slot without divider/multiplier (N_CH <= 16, N_ENG <= 4)
    wire [3:0] leng  = (lch >= 3 * N_SLOT4) ? 4'd3 : (lch >= 2 * N_SLOT4) ? 4'd2 : (lch >= N_SLOT4) ? 4'd1 : 4'd0;
    wire [3:0] lsl4  = lch - ((leng == 4'd3) ? 3 * N_SLOT4 : (leng == 4'd2) ? 2 * N_SLOT4 : (leng == 4'd1) ? N_SLOT4 : 4'd0);
    wire [2:0] lslot = lsl4[2:0];
    wire [N_ENG-1:0] ack_v;
    wire       lack = |ack_v;
    // the engines' ack, registered: the loader clears the pending bit / SH_MASK and leaves state 2
    // one clock after the ack (upd_go is held off by both lack and lack_r, so no request is
    // re-issued meanwhile); the engine-ack -> pending/SH_MASK cone was a 96 MHz critical path
    reg        lack_r;
    // l_pend_ok = |(pending bits of op lop & lch_oh): the op being applied is still pending (not
    // cancelled by a later strobe).  Only state 2 (apply) uses it, and there lop / lch_oh are
    // constant (set by the pick in state 0), so it is kept as a REGISTER computed from the
    // next-state pending bits and the current lop / lch_oh: exact in every state-2 cycle, because
    // state 2 is always entered from state 1 or 3 (a DISABLE picked in state 0 passes through the
    // one-cycle state 3).  The combinational form fed the loader's pending / SH_MASK updates and
    // upd_go and was the 96 MHz critical path of the integrated SoC.
    reg        l_pend_ok;
    wire [3:0] nfetch = (lop == OP_LOAD) ? 4'd8 : 4'd4;
    // COMMIT words land in the LOAD word positions the engine expects
    function [3:0] cm_pos;
        input [3:0] i;
        case (i) 4'd0: cm_pos = 4'd1; 4'd1: cm_pos = 4'd4; 4'd2: cm_pos = 4'd6; default: cm_pos = 4'd5; endcase
    endfunction
    function [3:0] enc16;                           // one-hot -> index
        input [15:0] oh;
        integer j;
        begin
            enc16 = 4'd0;
            for (j = 0; j < 16; j = j + 1) if (oh[j]) enc16 = enc16 | j[3:0];
        end
    endfunction
    function [3:0] shm_sel;                         // SH_MASK nibble of the one-hot channel
        input [63:0] s;
        input [15:0] oh;
        integer j;
        begin
            shm_sel = 4'd0;
            for (j = 0; j < 16; j = j + 1) if (oh[j]) shm_sel = shm_sel | s[j*4 +: 4];
        end
    endfunction
    function [63:0] shm_exp;                        // nibble m at every one-hot channel position
        input [3:0]  m;
        input [15:0] oh;
        integer j;
        begin
            for (j = 0; j < 16; j = j + 1) shm_exp[j*4 +: 4] = oh[j] ? m : 4'd0;
        end
    endfunction
    wire [15:0] any_pend = ld_pend | dis_pend | cm_pend;
    wire [15:0] pick_oh  = any_pend & ~(any_pend - 16'd1);   // lowest set bit (carry chain)
    wire [15:0] ch_oh    = 16'd1 << cfg_ch;                  // bus channel decode, one LUT level
    // The CH_CTRL / SH-word strobes reach the pending bits and SH_MASK ONE CLOCK after the bus
    // write (registered decode): the same as a bus write arriving a clock later, which the
    // strobe semantics allow at any time; their order with respect to each other and to the
    // staging-BRAM writes (done at the write clock, i.e. earlier) is kept.  The combinational
    // decode -> pending -> l_pend_ok cone was the 96 MHz critical path in the integrated SoC.
    reg        s_ctrl_wr, s_sh_wr;
    reg [15:0] s_oh;
    reg [2:0]  s_wd;
    reg [3:0]  s_shbit;
    // pending bits after this clock's (registered) bus strobes, WITHOUT the loader's own clear:
    // the clear fires only on an ack in state 2, which leaves state 2, and l_pend_ok is only read
    // in state 2 (entered from state 1 or 3), so the value it would have after a clear is never
    // used -- dropping the engine-ack term from its cone keeps l_pend_ok exact where it is read
    wire [15:0] ld_b  = s_ctrl_wr ? (s_wd[1] ? (ld_pend & ~s_oh) : s_wd[0] ? (ld_pend | s_oh) : ld_pend) : ld_pend;
    wire [15:0] dis_b = s_ctrl_wr ? (s_wd[1] ? (dis_pend | s_oh) : s_wd[0] ? (dis_pend & ~s_oh) : dis_pend) : dis_pend;
    wire [15:0] cm_b  = s_ctrl_wr ? (s_wd[2] ? (cm_pend | s_oh) : s_wd[1] ? (cm_pend & ~s_oh) : cm_pend) : cm_pend;

    reg [15:0] ld_n, dis_n, cm_n;
    reg [63:0] shm_n;
    reg [1:0]  lop_n;
    reg [15:0] lch_oh_n;
    always @(posedge clk) begin
        if (srst) begin
            ld_pend <= 16'd0; dis_pend <= 16'd0; cm_pend <= 16'd0; shm <= 64'd0;
            lst <= 2'd0; lch <= 4'd0; lch_oh <= 16'd0; fk <= 4'd0; lop <= 2'd0; lmask <= 4'd0; rd_v_d <= 1'b0; rd_pos_d <= 4'd0;
            rd_v_d2 <= 1'b0; rd_pos_d2 <= 4'd0; rd_v_d3 <= 1'b0; rd_pos_d3 <= 4'd0; cq1 <= 32'd0;
            rd_v_d4 <= 1'b0; rd_pos_d4 <= 4'd0; cq2 <= 32'd0;
            cfgm_raddr <= 8'd0; hold <= 256'd0; l_pend_ok <= 1'b0;
            s_ctrl_wr <= 1'b0; s_sh_wr <= 1'b0; s_oh <= 16'd0; s_wd <= 3'd0; s_shbit <= 4'd0; lack_r <= 1'b0;
        end else begin
            s_ctrl_wr <= ch_ctrl_wr; s_sh_wr <= sh_wr; s_oh <= ch_oh; s_wd <= bus_wdata[2:0];
            s_shbit <= 4'd1 << cfg_w[1:0];
            lack_r <= lack & (lst == 2'd2);
            ld_n = ld_pend; dis_n = dis_pend; cm_n = cm_pend; shm_n = shm;
            lop_n = lop; lch_oh_n = lch_oh;
            // loader state machine
            rd_v_d <= 1'b0;
            rd_v_d2 <= rd_v_d; rd_pos_d2 <= rd_pos_d;
            rd_v_d3 <= rd_v_d2; rd_pos_d3 <= rd_pos_d2; cq1 <= cfgm_q;
            rd_v_d4 <= rd_v_d3; rd_pos_d4 <= rd_pos_d3; cq2 <= clamp_word(rd_pos_d3, cq1);
            case (lst)
                2'd0: if (|any_pend) begin
                    lch    <= enc16(pick_oh);
                    lch_oh_n = pick_oh;
                    if (|(ld_pend & pick_oh)) begin lop_n = OP_LOAD; lst <= 2'd1; end
                    else if (|(dis_pend & pick_oh)) begin lop_n = OP_DISABLE; lst <= 2'd3; end
                    else begin lop_n = OP_COMMIT; lst <= 2'd1; end
                    fk <= 4'd0;
                end
                2'd1: begin
                    if (fk == 4'd0) lmask <= shm_sel(shm, lch_oh);   // SH_MASK as of the pick (+1 clock)
                    if (fk < nfetch) begin
                        cfgm_raddr <= {lch, (lop == OP_LOAD) ? fk : (4'd8 + fk)};
                        rd_v_d   <= 1'b1;
                        rd_pos_d <= (lop == OP_LOAD) ? fk : cm_pos(fk);
                    end
                    fk <= fk + 4'd1;
                    if (fk == nfetch + 4'd3) lst <= 2'd2;   // last word lands in hold this cycle
                end
                2'd3: lst <= 2'd2;                            // DISABLE: lop / lch_oh settle (see l_pend_ok)
                default: begin
                    if (!l_pend_ok) lst <= 2'd0;              // cancelled by a later strobe
                    else if (lack_r) begin
                        lst <= 2'd0;
                        case (lop)
                            OP_LOAD:    ld_n = ld_n & ~lch_oh;
                            OP_DISABLE: dis_n = dis_n & ~lch_oh;
                            default: begin cm_n = cm_n & ~lch_oh; shm_n = shm_n & ~shm_exp(lmask, lch_oh); end
                        endcase
                    end
                end
            endcase
            if (rd_v_d4) hold[rd_pos_d4*32 +: 32] <= cq2;
            // bus strobes (after the loader so a new strobe wins)
            if (s_ctrl_wr) begin
                if (s_wd[0]) begin ld_n = ld_n | s_oh; dis_n = dis_n & ~s_oh; end
                if (s_wd[1]) begin dis_n = dis_n | s_oh; ld_n = ld_n & ~s_oh; cm_n = cm_n & ~s_oh; shm_n = shm_n & ~shm_exp(4'hF, s_oh); end
                if (s_wd[2]) cm_n = cm_n | s_oh;
            end
            if (s_sh_wr) shm_n = shm_n | shm_exp(s_shbit, s_oh);
            ld_pend <= ld_n; dis_pend <= dis_n; cm_pend <= cm_n; shm <= shm_n;
            lop <= lop_n; lch_oh <= lch_oh_n;
            l_pend_ok <= |(((lop == OP_LOAD) ? ld_b : (lop == OP_COMMIT) ? cm_b : dis_b) & lch_oh);
        end
    end
    // update port to the engines, registered per engine: the pending-bit mux, engine and
    // slot compares and LUTRAM write enables would otherwise form one long combinational
    // path across the die (the engine decides the slot match at hop C, see corr_engine.v)
    reg [N_ENG-1:0] upd_valid_e;
    reg [3:0]  upd_mask_r;
    reg [2:0]  upd_slot_r;
    reg [1:0]  upd_op_r;
    wire       upd_go = (lst == 2'd2) & l_pend_ok & ~lack & ~lack_r;
    integer ue;
    always @(posedge clk) begin
        if (srst) begin
            upd_valid_e <= {N_ENG{1'b0}}; upd_mask_r <= 4'd0; upd_slot_r <= 3'd0; upd_op_r <= 2'd0;
        end else begin
            for (ue = 0; ue < N_ENG; ue = ue + 1) upd_valid_e[ue] <= upd_go & (leng == ue);
            upd_slot_r <= lslot;
            upd_op_r   <= lop;
            upd_mask_r <= lmask;
        end
    end

    // ------------------------------------------------------------------ engines
    wire [N_ENG-1:0]    fe_v, fpop_v, fovf_v, dval_v, den_v;
    wire [3*N_ENG-1:0]  dslot_v;
    wire [FW*N_ENG-1:0] fdout_v;
    genvar e;
    generate
        for (e = 0; e < N_ENG; e = e + 1) begin : g_eng
            corr_engine #(.N_SLOT(N_SLOT)) u_eng (
                .clk(clk), .rst(srst), .step(1'b1), .sample_ok(rev_valid), .sample(smp), .g_a(g_cur), .g_d1(gq3),
                .snap_a(snap_a_r),
                .upd_valid(upd_valid_e[e]), .upd_slot(upd_slot_r), .upd_op(upd_op_r),
                .upd_mask(upd_mask_r), .upd_data(hold), .upd_ack(ack_v[e]),
                .fifo_empty(fe_v[e]), .fifo_pop(fpop_v[e]), .fifo_dout(fdout_v[FW*e +: FW]),
                .fifo_ovf(fovf_v[e]),
                .d_valid(dval_v[e]), .d_slot(dslot_v[3*e +: 3]), .d_en(den_v[e]));
        end
    endgenerate

    // enabled-channel bitmask
    reg [15:0] ch_en;
    integer ei;
    always @(posedge clk) begin
        if (srst) ch_en <= 16'd0;
        else for (ei = 0; ei < N_ENG; ei = ei + 1)
            if (dval_v[ei]) ch_en[ei * N_SLOT + dslot_v[3*ei +: 3]] <= den_v[ei];
    end

    // ------------------------------------------------------------------ drain
    reg  [1:0]    dst;                                  // 0 idle, 3 fetch, 1 record words, 2 snapshot words
    reg  [1:0]    deng;
    reg  [4:0]    dw;
    reg  [FW-1:0] cur;
    reg  [31:0]   mbox [0:511];
    reg  [31:0]   mbox_q;
    reg  [31:0]   snapm [0:63];
    initial begin
        for (mi = 0; mi < 512; mi = mi + 1) mbox[mi] = 32'd0;
        for (mi = 0; mi < 64; mi = mi + 1) snapm[mi] = 32'd0;
    end
    reg  [15:0]   pending_set;
    reg           pset_bank;                              // seq[0] of the record behind pending_set
    reg           mbox_we, snap_we;
    reg  [8:0]    mbox_wa;
    reg  [5:0]    snap_wa;
    reg  [31:0]   mbox_wd, snap_wd;
    reg           snap_done_r;
    // record words reach the mailbox through a two-stage mux (4 x 4:1 registered, then
    // 4:1): a flat 16:1 select over the 364-bit `cur` was the 96 MHz critical path
    reg           m1_we, m1_last, m1_bank;
    reg  [8:0]    m1_wa;
    reg  [1:0]    m1_sel;
    reg  [3:0]    m1_ch;
    reg  [31:0]   m1_g0, m1_g1, m1_g2, m1_g3;
    function [3:0] ch_of;                          // engine, slot -> channel (no multiplier)
        input [1:0] en;
        input [2:0] sl;
        begin
            case (en)
                2'd0: ch_of = {1'b0, sl};
                2'd1: ch_of = {1'b0, sl} + N_SLOT4;
                2'd2: ch_of = {1'b0, sl} + N_SLOT4 + N_SLOT4;
                default: ch_of = {1'b0, sl} + N_SLOT4 + N_SLOT4 + N_SLOT4;
            endcase
        end
    endfunction
    wire [3:0]    cur_ch = ch_of(deng, cur[`FE_SLOT]);
    wire [15:0]   cur_seq = cur[`FE_SEQ];
    wire [143:0]  cur_acc = cur[`FE_ACC];
    function [1:0] pick_eng;
        input [N_ENG-1:0] ne;                          // non-empty mask
        integer j;
        begin
            pick_eng = 2'd0;
            for (j = N_ENG - 1; j >= 0; j = j - 1) if (ne[j]) pick_eng = j[1:0];
        end
    endfunction
    wire [N_ENG-1:0] fne = ~fe_v;
    wire [1:0]  pe = pick_eng(fne);
    // the engine is chosen (deng) one clock before its FIFO head is latched, so the
    // LUTRAM read -> N_ENG:1 mux -> cur path has a registered select
    reg  [FW-1:0] fsel;
    integer fi;
    always @(*) begin
        fsel = fdout_v[FW-1:0];
        for (fi = 1; fi < N_ENG; fi = fi + 1) if (deng == fi) fsel = fdout_v[fi*FW +: FW];
    end
    assign snap_done = snap_done_r;
    generate
        for (e = 0; e < N_ENG; e = e + 1) begin : g_pop
            assign fpop_v[e] = (dst == 2'd3) & (deng == e);
        end
    endgenerate

    function [31:0] rec_word;
        input [FW-1:0] r;
        input [4:0]    w;
        reg [23:0] a;
        begin
            a = 24'd0;
            case (w)
                5'd0:  rec_word = {r[`FE_SEQ], 4'd0, r[`FE_NEP], 6'd0, r[`FE_FLAGS]};
                5'd1, 5'd2, 5'd3, 5'd4, 5'd5, 5'd6: begin
                    case (w)
                        5'd1: a = r[`FE_ACC] >> 0;
                        5'd2: a = r[`FE_ACC] >> 24;
                        5'd3: a = r[`FE_ACC] >> 48;
                        5'd4: a = r[`FE_ACC] >> 72;
                        5'd5: a = r[`FE_ACC] >> 96;
                        default: a = r[`FE_ACC] >> 120;
                    endcase
                    rec_word = {{8{a[23]}}, a};
                end
                5'd7:  rec_word = r[`FE_ESAMP];
                5'd8:  rec_word = r[`FE_FRAC];
                5'd9:  rec_word = r[`FE_PH];
                5'd10: rec_word = {13'd0, r[`FE_NS]};
                5'd11: rec_word = r[`FE_FCWC];
                5'd12: rec_word = r[`FE_FCWK];
                5'd15: rec_word = {16'd0, r[`FE_SEQ]};
                default: rec_word = 32'd0;
            endcase
        end
    endfunction
    function [31:0] snap_word;
        input [FW-1:0] r;
        input [1:0]    j;
        begin
            case (j)
                2'd0: snap_word = {r[`FE_VALID], 15'd0, r[`FE_ISREC] ? 4'd0 : r[`FE_EPC], 3'd0,
                                   r[`FE_ISREC] ? 9'd0 : r[`FE_CHIP]};
                2'd1: snap_word = r[`FE_FRAC];
                2'd2: snap_word = r[`FE_PH];
                default: snap_word = {16'd0, r[`FE_ISREC] ? r[`FE_SEQ] + 16'd1 : r[`FE_SEQ]};
            endcase
        end
    endfunction

    always @(posedge clk) begin
        snap_we <= 1'b0; snap_done_r <= 1'b0;
        m1_we <= 1'b0; m1_last <= 1'b0;
        // stage 2 of the record path
        mbox_we <= m1_we & ~srst;
        mbox_wa <= m1_wa;
        mbox_wd <= (m1_sel == 2'd0) ? m1_g0 : (m1_sel == 2'd1) ? m1_g1 : (m1_sel == 2'd2) ? m1_g2 : m1_g3;
        pending_set <= 16'd0;
        if (m1_last & ~srst) pending_set[m1_ch] <= 1'b1;
        pset_bank <= m1_bank;
        if (srst) begin
            dst <= 2'd0; deng <= 2'd0; dw <= 5'd0; cur <= {FW{1'b0}};
        end else begin
            case (dst)
                2'd0: if (|fne) begin
                    deng <= pe;
                    dw   <= 5'd0;
                    dst  <= 2'd3;
                end
                2'd3: begin                                  // FIFO head of engine deng (non-empty: only grows)
                    cur  <= fsel;
                    dst  <= fsel[`FE_ISREC] ? 2'd1 : 2'd2;
                end
                2'd1: begin                                  // stage 1: word dw of the record
                    m1_we   <= 1'b1;
                    m1_wa   <= {cur_ch, cur_seq[0], dw[3:0]};
                    m1_sel  <= dw[3:2];
                    m1_ch   <= cur_ch;
                    m1_bank <= cur_seq[0];
                    m1_g0   <= rec_word(cur, {3'b000, dw[1:0]});
                    m1_g1   <= rec_word(cur, {3'b001, dw[1:0]});
                    m1_g2   <= rec_word(cur, {3'b010, dw[1:0]});
                    m1_g3   <= rec_word(cur, {3'b011, dw[1:0]});
                    dw <= dw + 5'd1;
                    if (dw == 5'd15) begin
                        m1_last <= 1'b1;
                        dst <= cur[`FE_SNAP] ? 2'd2 : 2'd0;
                        dw  <= 5'd0;
                    end
                end
                default: begin
                    snap_we <= 1'b1;
                    snap_wa <= {cur_ch, dw[1:0]};
                    snap_wd <= snap_word(cur, dw[1:0]);
                    dw <= dw + 5'd1;
                    if (dw[1:0] == 2'd3) begin
                        snap_done_r <= 1'b1;
                        dst <= 2'd0;
                    end
                end
            endcase
        end
    end
    always @(posedge clk) begin
        if (mbox_we) mbox[mbox_wa] <= mbox_wd;
        mbox_q <= mbox[bus_addr[8:0]];
        if (snap_we) snapm[snap_wa] <= snap_wd;
    end

    // ------------------------------------------------------------------ pending / irq
    always @(posedge clk) begin
        if (srst) begin
            pending <= 16'd0; overrun <= 16'd0; bank <= 16'd0; irq_mask <= 16'd0; ctrl_en <= 1'b0;
        end else begin
            if (wr_global) case (bus_addr[4:0])
                A_CTRL:     ctrl_en  <= bus_wdata[0];
                A_IRQ_MASK: irq_mask <= bus_wdata[15:0];
                default: ;
            endcase
            // RW1C clears and same-cycle record completions are merged, so neither is lost
            pending <= ((wr_global && bus_addr[4:0] == A_PENDING) ? (pending & ~bus_wdata[15:0]) : pending) | pending_set;
            overrun <= ((wr_global && bus_addr[4:0] == A_OVERRUN) ? (overrun & ~bus_wdata[15:0]) : overrun) | (pending_set & pending);
            if (|pending_set)
                bank    <= (bank & ~pending_set) | (pending_set & {16{pset_bank}});
        end
    end
    assign irq = |(pending & irq_mask);

    // ------------------------------------------------------------------ bus read (2-cycle)
    reg [31:0] rd1;
    reg        sel_m;
    always @(posedge clk) begin
        sel_m <= is_mbox;
        rd1 <= 32'd0;
        if (is_global) begin
            case (bus_addr[4:0])
                A_ID:       rd1 <= `CORR_ID;
                A_CAPS:     rd1 <= {4'd0, 4'd4, 8'd24, N_SLOT4, N_ENG4, N_CH8};
                A_CTRL:     rd1 <= {31'd0, ctrl_en};
                A_STATUS:   rd1 <= {26'd0, dst != 2'd0, lst != 2'd0, snap_busy, |fovf_v, st_drop, rev_valid};
                A_SCNT_LO:  rd1 <= g_next[31:0];
                A_SCNT_HI:  rd1 <= {16'd0, g_hi_l};
                A_PENDING:  rd1 <= {16'd0, pending};
                A_OVERRUN:  rd1 <= {16'd0, overrun};
                A_IRQ_MASK: rd1 <= {16'd0, irq_mask};
                A_BANK:     rd1 <= {16'd0, bank};
                A_SNAP:     rd1 <= {31'd0, snap_busy};
                A_SNAP_LO:  rd1 <= snap_sample[31:0];
                A_SNAP_HI:  rd1 <= {16'd0, snap_hi_l};
                A_CH_EN:    rd1 <= {16'd0, ch_en};
                A_LD_PEND:  rd1 <= {16'd0, ld_pend};
                A_CM_PEND:  rd1 <= {16'd0, cm_pend};
                A_DIS_PEND: rd1 <= {16'd0, dis_pend};
                default:    rd1 <= 32'd0;
            endcase
        end else if (is_snap) begin
            rd1 <= snapm[bus_addr[5:0]];
        end else if (is_cfg) begin
            if (cfg_w == 4'd13 && cfg_ch_ok) rd1 <= {28'd0, shm[cfg_ch*4 +: 4]};
        end
        bus_rdata <= sel_m ? mbox_q : rd1;
        if (srst) begin g_hi_l <= 16'd0; snap_hi_l <= 16'd0; end
        else if (bus_re & is_global) begin
            if (bus_addr[4:0] == A_SCNT_LO) g_hi_l <= g_next[47:32];
            if (bus_addr[4:0] == A_SNAP_LO) snap_hi_l <= snap_sample[47:32];
        end
    end

endmodule

`default_nettype wire
