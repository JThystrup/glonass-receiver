// corr_engine.v -- one time-multiplexed GLONASS L1OF correlator engine (N_SLOT channels).
//
// Plain Verilog-2005. Bit-exact with glonass/correlator_model.py (Channel.process_reference
// is the normative per-sample datapath; docs/reference/CORRELATOR_SPEC.md sections 2-4 explain
// the widths). Instantiated N_ENG times by corr_top.v, which owns the sample sequencer,
// the register bus, the LOAD/COMMIT loader and the record drain.
//
// Barrel ("C-slow") ring: the fast state of the N_SLOT channels (`CORR_SW = 246 bits each:
// carrier phase, code fraction/chip, epoch count, sample count, six 24-bit accumulators,
// enable/started/first flags) circulates through five register stages r0..r4, one hop per
// `step`. One ring revolution = N_SLOT steps. The ring free-runs: corr_top ties `step` high
// and marks each revolution with `sample_ok` (a real sample is in `sample`) or not (a null
// revolution: no channel integrates or advances, but LOAD/COMMIT/DISABLE updates and
// record drains still happen, so the loader latency is bounded without samples). Every
// channel meets every sample exactly once. Hop work (the stage a channel is *leaving*):
//
//   E  r4->r0  read this slot's slow config from LUTRAM (fcw words, half spacing,
//              dump_epochs, start_sample) into t0_* -- ready for hop A
//   A  r0->r1  start compare (g - start_sample, 32-bit wrap-safe), carrier LUT index,
//              mixer mi/mq, E/L tap selects (frac + hs carry, frac < hs), code ROM
//              {c[n+1], c[n], c[n-1]}; snapshot tag
//   B  r1->r2  carrier phase += carr_fcw; {carry, frac} += code_fcw; chip/epoch increment
//   C  r2->r3  six accumulates, n_samples++, dump detect (wrap && epoch_cnt == dump_epochs);
//              read this slot's armed shadow + seq from LUTRAM into t3_*; decide whether
//              the loader's pending update (upd_*) is for this slot (t3_ld / t3_cm / t3_ds)
//   D  r3->r4  dump: push the epoch record into the FIFO, clear accumulators, commit the
//              armed shadow, seq++; apply the LOAD / COMMIT_REQ / DISABLE update decided at
//              hop C; snapshot push (merged into the record when both happen in the same
//              hop, so one FIFO push per clock)
//
// Slow state lives in per-slot LUTRAM (8 entries, N_SLOT used), not in the ring: config
// (cfg_*, read at hop E, written at hop D) and the armed shadow words + mask + seq (sh_*,
// cfg_seq, read at hop C, written at hop D). Null revolutions make the engine
// timing-independent: any sample_valid spacing >= N_SLOT clocks gives identical results
// (replay mode from a stored capture at any rate).
//
// Update port: corr_top asserts upd_valid with upd_slot/upd_op/upd_mask/upd_data and holds
// them until upd_ack. The slot match is decided at hop C (registered into t3_ld/cm/ds) and
// applied at hop D one clock later; upd_ack is that hop-D clock. A request that appears
// while its slot is already past hop C waits one revolution (N_SLOT clocks).
//   upd_op 1 LOAD    upd_data = {start_sample, dump_epochs, half_spacing, code_fcw,
//                                code_frac, code_chip, carr_fcw, carr_phase} (w7..w0)
//   upd_op 2 COMMIT  arms upd_data words w1 (carr_fcw), w4 (code_fcw), w6 (dump_epochs),
//                    w5 (half_spacing) selected by upd_mask {hs, de, code_fcw, carr_fcw};
//                    the mask ORs into an already armed set, words are replaced
//   upd_op 3 DISABLE channel off at once, armed shadow dropped, no record
// Clamps (model): code_fcw >= CORR_CODE_FCW_MIN, dump_epochs in 1..10, applied at LOAD and
// when a word is armed. corr_top's loader applies them while fetching the words into
// upd_data (w4 and w6 arrive clamped, w6 as {28'd0, de}), so the hop-D write data is a
// plain register-to-LUTRAM path; the engine itself does no compare.
//
// FIFO: 16-deep LUTRAM of `CORR_FW-bit entries (record or snapshot, layout in
// corr_params.vh). fifo_dout is the head (asynchronous read); fifo_pop advances it.
// fifo_ovf is sticky (cleared by rst) and should never set: <= N_SLOT records + N_SLOT
// snapshots per revolution, and records on one channel are >= 511 samples apart.
`timescale 1ns/1ps
`default_nettype none
`include "corr_params.vh"

module corr_engine #(
    parameter N_SLOT = 5
) (
    input  wire                 clk,
    input  wire                 rst,        // synchronous, active high
    input  wire                 step,       // ring advances one hop (corr_top ties it high)
    input  wire                 sample_ok,  // 1: the revolution at hop A carries a real sample
    input  wire [3:0]           sample,     // {I1, I0, Q1, Q0} of the sample at hop A
    input  wire [31:0]          g_a,        // global index of the sample at hop A
    input  wire [31:0]          g_d1,       // (index of the sample at hop D) + 1
    input  wire                 snap_a,     // snapshot tag for the sample at hop A
    // loader update port
    input  wire                 upd_valid,
    input  wire [2:0]           upd_slot,
    input  wire [1:0]           upd_op,
    input  wire [3:0]           upd_mask,
    input  wire [255:0]         upd_data,
    output wire                 upd_ack,
    // record / snapshot FIFO
    output wire                 fifo_empty,
    input  wire                 fifo_pop,
    output wire [`CORR_FW-1:0]  fifo_dout,
    output reg                  fifo_ovf,
    // hop-D status (for the enabled-channel bitmask)
    output wire                 d_valid,
    output wire [2:0]           d_slot,
    output wire                 d_en
);
`include "corr_code_rom.vh"

    localparam SW = `CORR_SW;
    localparam FW = `CORR_FW;
    localparam [1:0] OP_LOAD = 2'd1, OP_COMMIT = 2'd2, OP_DISABLE = 2'd3;
    localparam [8:0] LAST_CHIP = 9'd510;

    // ---------------------------------------------------------------- tables
    // 16-phase carrier LUT at bin centres (i + 0.5) * 22.5 deg, amplitude 5 (model COS_LUT/SIN_LUT)
    function signed [3:0] corr_cos;
        input [3:0] i;
        case (i)
            4'd0: corr_cos = 5;  4'd1: corr_cos = 4;  4'd2: corr_cos = 3;  4'd3: corr_cos = 1;
            4'd4: corr_cos = -1; 4'd5: corr_cos = -3; 4'd6: corr_cos = -4; 4'd7: corr_cos = -5;
            4'd8: corr_cos = -5; 4'd9: corr_cos = -4; 4'd10: corr_cos = -3; 4'd11: corr_cos = -1;
            4'd12: corr_cos = 1; 4'd13: corr_cos = 3; 4'd14: corr_cos = 4; default: corr_cos = 5;
        endcase
    endfunction
    function signed [3:0] corr_sin;
        input [3:0] i;
        case (i)
            4'd0: corr_sin = 1;  4'd1: corr_sin = 3;  4'd2: corr_sin = 4;  4'd3: corr_sin = 5;
            4'd4: corr_sin = 5;  4'd5: corr_sin = 4;  4'd6: corr_sin = 3;  4'd7: corr_sin = 1;
            4'd8: corr_sin = -1; 4'd9: corr_sin = -3; 4'd10: corr_sin = -4; 4'd11: corr_sin = -5;
            4'd12: corr_sin = -5; 4'd13: corr_sin = -4; 4'd14: corr_sin = -3; default: corr_sin = -1;
        endcase
    endfunction
    // level * LUT entry without a multiplier: level = (-1 if sign) * (3 if mag else 1),
    // so the product is +-c or +-(c + 2c); |result| <= 15 fits 6 bits signed
    function signed [5:0] corr_mulc;
        input sign, mag;
        input signed [3:0] c;
        reg signed [5:0] m;
        begin
            m = mag ? ({{2{c[3]}}, c} + {c[3], c, 1'b0}) : {{2{c[3]}}, c};
            corr_mulc = sign ? -m : m;
        end
    endfunction
    // ---------------------------------------------------------------- ring
    reg [SW-1:0] r0, r1, r2, r3, r4;

    // per-slot slow state (LUTRAM; 8 entries, N_SLOT used)
    reg [31:0] cfg_fcw_c [0:7];
    reg [31:0] cfg_fcw_k [0:7];
    reg [31:0] cfg_hs    [0:7];
    reg [3:0]  cfg_de    [0:7];
    reg [31:0] cfg_start [0:7];
    reg [15:0] cfg_seq   [0:7];
    reg [31:0] sh_fcw_c  [0:7];
    reg [31:0] sh_fcw_k  [0:7];
    reg [31:0] sh_hs     [0:7];
    reg [3:0]  sh_de     [0:7];
    reg [3:0]  sh_mask   [0:7];
    integer ii;
    initial begin
        for (ii = 0; ii < 8; ii = ii + 1) begin
            cfg_fcw_c[ii] = 32'd0; cfg_fcw_k[ii] = 32'd0; cfg_hs[ii] = 32'd0; cfg_de[ii] = 4'd0;
            cfg_start[ii] = 32'd0; cfg_seq[ii] = 16'd0; sh_fcw_c[ii] = 32'd0; sh_fcw_k[ii] = 32'd0;
            sh_hs[ii] = 32'd0; sh_de[ii] = 4'd0; sh_mask[ii] = 4'd0;
        end
    end

    // ---------------------------------------------------------------- hop E: r4 -> r0
    wire [2:0]  e_slot = r4[`ST_SLOT];
    reg  [31:0] t0_fcw_c, t0_fcw_k, t0_hs, t0_start;
    reg  [3:0]  t0_de;

    // ---------------------------------------------------------------- hop A: r0 -> r1
    wire        a_en      = r0[`ST_EN];
    wire        a_started = r0[`ST_STARTED];
    wire [31:0] a_ph      = r0[`ST_PH];
    wire [31:0] a_frac    = r0[`ST_FRAC];
    wire [8:0]  a_chip    = r0[`ST_CHIP];
    wire [31:0] a_diff    = g_a - t0_start;                     // wrap-safe "g >= start"
    wire        a_start_now = sample_ok & a_en & ~a_started & ~a_diff[31];
    wire        a_active  = sample_ok & a_en & (a_started | a_start_now);
    wire [3:0]  a_idx     = a_ph[31:28];
    wire signed [3:0] a_c = corr_cos(a_idx);
    wire signed [3:0] a_s = corr_sin(a_idx);
    wire signed [5:0] a_ic = corr_mulc(sample[3], sample[2], a_c);   // I*c
    wire signed [5:0] a_qs = corr_mulc(sample[1], sample[0], a_s);   // Q*s
    wire signed [5:0] a_qc = corr_mulc(sample[1], sample[0], a_c);   // Q*c
    wire signed [5:0] a_is = corr_mulc(sample[3], sample[2], a_s);   // I*s
    wire signed [7:0] a_mi = a_ic + a_qs;                       // Re{x e^-j th}, |.| <= 21
    wire signed [7:0] a_mq = a_qc - a_is;                       // Im{x e^-j th}
    wire [32:0] a_sum     = {1'b0, a_frac} + {1'b0, t0_hs};
    wire        a_esel    = a_sum[32];                          // frac + hs >= 2^32 -> chip n+1
    wire        a_lsel    = a_frac < t0_hs;                     // frac <  hs      -> chip n-1
    wire [2:0]  a_code3   = corr_code3(a_chip);                 // {c[n+1], c[n], c[n-1]}

    reg         t1_active, t1_esel, t1_lsel, t1_snap;
    reg  [5:0]  t1_mi, t1_mq;
    reg  [2:0]  t1_code3;
    reg  [31:0] t1_fcw_c, t1_fcw_k;
    reg  [3:0]  t1_de;

    // ---------------------------------------------------------------- hop B: r1 -> r2
    wire [31:0] b_ph    = r1[`ST_PH];
    wire [31:0] b_frac  = r1[`ST_FRAC];
    wire [8:0]  b_chip  = r1[`ST_CHIP];
    wire [3:0]  b_epc   = r1[`ST_EPC];
    wire [32:0] b_fsum  = {1'b0, b_frac} + {1'b0, t1_fcw_k};
    wire        b_carry = b_fsum[32];
    wire        b_wrap  = b_carry & (b_chip == LAST_CHIP);
    wire [8:0]  b_chip_n = b_wrap ? 9'd0 : (b_carry ? b_chip + 9'd1 : b_chip);
    wire [3:0]  b_epc_n  = b_wrap ? b_epc + 4'd1 : b_epc;

    reg         t2_active, t2_wrap, t2_ce, t2_cp, t2_cl, t2_snap;
    reg  [5:0]  t2_mi, t2_mq;
    reg  [31:0] t2_fcw_c, t2_fcw_k;
    reg  [3:0]  t2_de;

    // ---------------------------------------------------------------- hop C: r2 -> r3
    wire [2:0]  c_slot = r2[`ST_SLOT];
    wire [23:0] c_mi = {{18{t2_mi[5]}}, t2_mi};
    wire [23:0] c_mq = {{18{t2_mq[5]}}, t2_mq};
    wire [23:0] c_ei = r2[`ST_EI], c_eq = r2[`ST_EQ], c_pi = r2[`ST_PI];
    wire [23:0] c_pq = r2[`ST_PQ], c_li = r2[`ST_LI], c_lq = r2[`ST_LQ];
    wire [18:0] c_ns = r2[`ST_NS];

    // loader hit for the slot that is at hop D next clock (decided here so hop D's
    // ld / cm / ds and the LUTRAM write enables are flop outputs, not a cross-die compare)
    wire        c_hit = upd_valid & (upd_slot == c_slot);

    reg         t3_dump, t3_snap;
    reg         t3_ld, t3_cm, t3_ds;
    reg  [3:0]  t3_mask;
    reg  [31:0] t3_fcw_c, t3_fcw_k;
    reg  [3:0]  t3_de;
    reg  [15:0] t3_seq;
    reg  [3:0]  t3_shm, t3_sh_de;
    reg  [31:0] t3_sh_fcw_c, t3_sh_fcw_k, t3_sh_hs;

    // ---------------------------------------------------------------- hop D: r3 -> r4
    wire [2:0]  d_slot_w = r3[`ST_SLOT];
    wire        ld  = t3_ld & step;
    wire        cm  = t3_cm & step;
    wire        ds  = t3_ds & step;
    wire        dmp = t3_dump;
    wire        commit_now = dmp & (|t3_shm);
    wire [31:0] w0 = upd_data[31:0],    w1 = upd_data[63:32],   w2 = upd_data[95:64],   w3 = upd_data[127:96];
    wire [31:0] w4 = upd_data[159:128], w5 = upd_data[191:160], w6 = upd_data[223:192], w7 = upd_data[255:224];
    wire        d_en_next = ld ? 1'b1 : (ds ? 1'b0 : r3[`ST_EN]);
    wire        d_valid_snap = r3[`ST_EN] & r3[`ST_STARTED];

    assign upd_ack = ld | cm | ds;
    assign d_valid = step;
    assign d_slot  = d_slot_w;
    assign d_en    = d_en_next;

    // FIFO
    reg  [FW-1:0] fifo [0:15];
    reg  [4:0]    wp, rp;
    wire          fifo_full = (wp[4] != rp[4]) && (wp[3:0] == rp[3:0]);
    wire          push = step & (dmp | t3_snap);
    wire [FW-1:0] entry;
    assign entry[`FE_SLOT]  = d_slot_w;
    assign entry[`FE_ISREC] = dmp;
    assign entry[`FE_SNAP]  = t3_snap;
    assign entry[`FE_VALID] = d_valid_snap;
    assign entry[`FE_SEQ]   = t3_seq;
    assign entry[`FE_NEP]   = t3_de;
    assign entry[`FE_FLAGS] = {commit_now, r3[`ST_FIRST]};
    assign entry[`FE_ACC]   = {r3[`ST_LQ], r3[`ST_LI], r3[`ST_PQ], r3[`ST_PI], r3[`ST_EQ], r3[`ST_EI]};
    assign entry[`FE_ESAMP] = g_d1;
    assign entry[`FE_FRAC]  = r3[`ST_FRAC];
    assign entry[`FE_PH]    = r3[`ST_PH];
    assign entry[`FE_NS]    = r3[`ST_NS];
    assign entry[`FE_FCWC]  = t3_fcw_c;
    assign entry[`FE_FCWK]  = t3_fcw_k;
    assign entry[`FE_CHIP]  = r3[`ST_CHIP];
    assign entry[`FE_EPC]   = r3[`ST_EPC];
    assign fifo_empty = (wp == rp);
    assign fifo_dout  = fifo[rp[3:0]];

    integer k;
    always @(posedge clk) begin
        if (rst) begin
            r0 <= {SW{1'b0}}; r0[`ST_SLOT] <= 3'd0;
            r1 <= {SW{1'b0}}; r1[`ST_SLOT] <= 3'd1;
            r2 <= {SW{1'b0}}; r2[`ST_SLOT] <= 3'd2;
            r3 <= {SW{1'b0}}; r3[`ST_SLOT] <= 3'd3;
            r4 <= {SW{1'b0}}; r4[`ST_SLOT] <= 3'd4;
            wp <= 5'd0; rp <= 5'd0; fifo_ovf <= 1'b0;
            t1_active <= 1'b0; t2_active <= 1'b0; t3_dump <= 1'b0;
            t1_snap <= 1'b0; t2_snap <= 1'b0; t3_snap <= 1'b0;
            t3_ld <= 1'b0; t3_cm <= 1'b0; t3_ds <= 1'b0; t3_mask <= 4'd0;
        end else begin
            if (step) begin
                // ---- hop E: config read for the slot entering hop A
                t0_fcw_c <= cfg_fcw_c[e_slot];
                t0_fcw_k <= cfg_fcw_k[e_slot];
                t0_hs    <= cfg_hs[e_slot];
                t0_de    <= cfg_de[e_slot];
                t0_start <= cfg_start[e_slot];
                r0 <= r4;

                // ---- hop A
                r1 <= r0;
                r1[`ST_STARTED] <= a_started | a_start_now;
                t1_active <= a_active;
                t1_mi     <= a_mi[5:0];
                t1_mq     <= a_mq[5:0];
                t1_code3  <= a_code3;
                t1_esel   <= a_esel;
                t1_lsel   <= a_lsel;
                t1_fcw_c  <= t0_fcw_c;
                t1_fcw_k  <= t0_fcw_k;
                t1_de     <= t0_de;
                t1_snap   <= snap_a & sample_ok;

                // ---- hop B
                r2 <= r1;
                if (t1_active) begin
                    r2[`ST_PH]   <= b_ph + t1_fcw_c;
                    r2[`ST_FRAC] <= b_fsum[31:0];
                    r2[`ST_CHIP] <= b_chip_n;
                    r2[`ST_EPC]  <= b_epc_n;
                end
                t2_active <= t1_active;
                t2_wrap   <= t1_active & b_wrap;
                t2_ce     <= t1_esel ? t1_code3[2] : t1_code3[1];
                t2_cp     <= t1_code3[1];
                t2_cl     <= t1_lsel ? t1_code3[0] : t1_code3[1];
                t2_mi     <= t1_mi;
                t2_mq     <= t1_mq;
                t2_fcw_c  <= t1_fcw_c;
                t2_fcw_k  <= t1_fcw_k;
                t2_de     <= t1_de;
                t2_snap   <= t1_snap;

                // ---- hop C
                r3 <= r2;
                if (t2_active) begin
                    r3[`ST_EI] <= t2_ce ? c_ei - c_mi : c_ei + c_mi;
                    r3[`ST_EQ] <= t2_ce ? c_eq - c_mq : c_eq + c_mq;
                    r3[`ST_PI] <= t2_cp ? c_pi - c_mi : c_pi + c_mi;
                    r3[`ST_PQ] <= t2_cp ? c_pq - c_mq : c_pq + c_mq;
                    r3[`ST_LI] <= t2_cl ? c_li - c_mi : c_li + c_mi;
                    r3[`ST_LQ] <= t2_cl ? c_lq - c_mq : c_lq + c_mq;
                    r3[`ST_NS] <= c_ns + 19'd1;
                end
                t3_dump     <= t2_active & t2_wrap & (r2[`ST_EPC] == t2_de);
`ifdef CORR_DEBUG
                if (t2_active && c_slot == 3'd0 && r2[`ST_NS] < 12)
                    $display("DBG g=%0d smp=%h mi=%0d mq=%0d ce=%b cp=%b cl=%b ph=%08x chip=%0d frac=%08x",
                             g_d1 - 1, sample, $signed(t2_mi), $signed(t2_mq), t2_ce, t2_cp, t2_cl,
                             r2[`ST_PH], r2[`ST_CHIP], r2[`ST_FRAC]);
`endif
                t3_fcw_c    <= t2_fcw_c;
                t3_fcw_k    <= t2_fcw_k;
                t3_de       <= t2_de;
                t3_snap     <= t2_snap;
                t3_ld       <= c_hit & (upd_op == OP_LOAD);
                t3_cm       <= c_hit & (upd_op == OP_COMMIT);
                t3_ds       <= c_hit & (upd_op == OP_DISABLE);
                t3_mask     <= upd_mask;
                t3_seq      <= cfg_seq[c_slot];
                t3_shm      <= sh_mask[c_slot];
                t3_sh_fcw_c <= sh_fcw_c[c_slot];
                t3_sh_fcw_k <= sh_fcw_k[c_slot];
                t3_sh_hs    <= sh_hs[c_slot];
                t3_sh_de    <= sh_de[c_slot];

                // ---- hop D
                r4 <= r3;
                if (dmp) begin
                    r4[`ST_EI] <= 24'd0; r4[`ST_EQ] <= 24'd0; r4[`ST_PI] <= 24'd0;
                    r4[`ST_PQ] <= 24'd0; r4[`ST_LI] <= 24'd0; r4[`ST_LQ] <= 24'd0;
                    r4[`ST_NS]  <= 19'd0;
                    r4[`ST_EPC] <= 4'd0;
                    r4[`ST_FIRST] <= 1'b0;
                end
                if (ld) begin
                    r4[`ST_EN] <= 1'b1;
                    r4[`ST_STARTED] <= 1'b0;
                    r4[`ST_FIRST] <= 1'b1;
                    r4[`ST_PH]   <= w0;
                    r4[`ST_CHIP] <= w2[8:0];
                    r4[`ST_FRAC] <= w3;
                    r4[`ST_EPC]  <= 4'd0;
                    r4[`ST_NS]   <= 19'd0;
                    r4[`ST_EI] <= 24'd0; r4[`ST_EQ] <= 24'd0; r4[`ST_PI] <= 24'd0;
                    r4[`ST_PQ] <= 24'd0; r4[`ST_LI] <= 24'd0; r4[`ST_LQ] <= 24'd0;
                end
                if (ds) r4[`ST_EN] <= 1'b0;

                // slow config
                if (ld) begin
                    cfg_fcw_c[d_slot_w] <= w1;
                    cfg_fcw_k[d_slot_w] <= w4;                          // clamped by the loader
                    cfg_hs[d_slot_w]    <= w5;
                    cfg_de[d_slot_w]    <= w6[3:0];                     // clamped by the loader
                    cfg_start[d_slot_w] <= w7;
                end else if (commit_now) begin
                    if (t3_shm[0]) cfg_fcw_c[d_slot_w] <= t3_sh_fcw_c;
                    if (t3_shm[1]) cfg_fcw_k[d_slot_w] <= t3_sh_fcw_k;   // clamped when armed
                    if (t3_shm[2]) cfg_de[d_slot_w]    <= t3_sh_de;      // clamped when armed
                    if (t3_shm[3]) cfg_hs[d_slot_w]    <= t3_sh_hs;
                end
                // armed shadow
                if (cm) begin
                    if (t3_mask[0]) sh_fcw_c[d_slot_w] <= w1;
                    if (t3_mask[1]) sh_fcw_k[d_slot_w] <= w4;
                    if (t3_mask[2]) sh_de[d_slot_w]    <= w6[3:0];
                    if (t3_mask[3]) sh_hs[d_slot_w]    <= w5;
                end
                if (ld | ds)   sh_mask[d_slot_w] <= 4'd0;
                else if (cm)   sh_mask[d_slot_w] <= (dmp ? 4'd0 : t3_shm) | t3_mask;
                else if (dmp)  sh_mask[d_slot_w] <= 4'd0;
                if (ld)        cfg_seq[d_slot_w] <= 16'd0;
                else if (dmp)  cfg_seq[d_slot_w] <= t3_seq + 16'd1;
            end
            // FIFO
            if (push) begin
                if (fifo_full) fifo_ovf <= 1'b1;
                else begin
                    fifo[wp[3:0]] <= entry;
                    wp <= wp + 5'd1;
                end
            end
            if (fifo_pop && !fifo_empty) rp <= rp + 5'd1;
        end
    end

endmodule

`default_nettype wire
