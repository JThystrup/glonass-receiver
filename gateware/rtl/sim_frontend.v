// sim_frontend.v -- virtual MAX2769B: 12-channel GLONASS L1OF signal generator.
//
// Plain Verilog-2005.  Bit-exact with glonass/frontend_sim.py (FrontendSim); that
// module's docstring is the normative per-sample contract.  Emits what the
// MAX2769B emits: fs = 19.2 MSPS zero-IF complex baseband, 2-bit sign/magnitude
// per axis, nibble {I1, I0, Q1, Q0} (I1 = I sign, I0 = I magnitude, FW-7).
//
// Clocking
//   One clock `clk`.  One sample is produced per `sample_en` pulse.
//   M = 2 (default): clk = 48 MHz sys, sample_en = 2 of every 5 cycles (any
//         pattern whose pulses are >= 2 cycles apart); 6 lanes x 2 channels.
//   M = 1: sample_en may be high every cycle (e.g. tied high on a dedicated
//         19.2 MHz clock); 12 lanes x 1 channel.
//   `sample_en` is ignored while CTRL.RUN = 0.  Pulses closer than M cycles set
//   STATUS.EN_ERR and the offending pulse is dropped.
//   sample_valid is high 4 + M cycles after the sample_en that started a sample,
//   in order; `sample` holds until the next one.
//
// Per-sample pipeline (cycle s = a lane step; M steps per sample: s = en, en+1)
//   s   : channel state X (ring slot, or pending record merged in) -> table
//         address, BPSK by code chip ^ symbol as a half-cycle address rotation;
//         NCO advance written back into the ring
//   s+1 : trig ROM out (registered in the DP16KD); A * cos, A * sin (MULT18)
//   s+2 : pairwise lane sums
//   s+3 : all-lane sum
//   s+4 : (M=2: step-0 sum held) last step: + noise << 6 -> 2-bit quantiser
//   s+5 : sample / sample_valid / pin_data
//
// Slow state (F, RF, CR, CRR) lives in a 12-deep rotating register ring with a
// single shared 52/64-bit adder: at the last step of sample n it updates channel
// (n+1) mod 16 (the model's "tick at sample n+1") and writes Fi = F >> 20 and
// CRi = CR >> 28 into that channel's per-channel registers.
//
// Register bus (clk domain): a write happens on the rising edge where bus_we = 1;
// bus_rdata is registered (valid the cycle after bus_addr is presented); bus_re only
// matters for 0x06 (snapshots SAMPLE_CNT[47:32] for 0x07).  Word addresses:
//   0x00 CTRL        RW  [0] RUN (sample_en honoured)  [1] NOISE_EN (reset 1)
//                         [31] W: SOFT_RESET (all generator state, FIFOs, counters,
//                         flags; LFSRs reload from SEED_I/Q; RUN <- 0; NOISE_EN <- [1])
//   0x01 STATUS      R   [0] rec FIFO empty [1] rec FIFO full [2] record pending
//                         [3] LATE [4] REC_OVF [5] SYM_OVF [6] any UNDERFLOW
//                         [7] EN_ERR (sticky 3..7)  [12:8] records queued (0..16)
//   0x02 STATUS_CLR  W   write 1 to clear sticky bits 3,4,5,7
//   0x03 THRESH      W   [28:0] quantiser magnitude threshold (reset 2 415 200)
//   0x04 SEED_I      W   noise LFSR seeds, applied at the next SOFT_RESET
//   0x05 SEED_Q      W
//   0x06 SAMPLE_CNT_LO R [31:0] index of the sample being generated next
//   0x07 SAMPLE_CNT_HI R [15:0] bits 47:32, snapshot taken when 0x06 was read
//   0x08 REC_PUSH    W   11 consecutive writes = one record (word 10 commits it)
//   0x09 REC_ABORT   W   discard a partially written record
//   0x0A SYM_PUSH    W   {ch[27:24], count-1[19:16], symbols[15:0] bit 0 first}
//   0x0B SYM_FLUSH   W   [N_CH-1:0] channel mask: empty those symbol FIFOs
//   0x0C SYM_UFL     RW  [N_CH-1:0] per-channel UNDERFLOW (sticky); write 1s to clear
//   0x0D ID          R   {16'h5346, N_CH[7:0], M[3:0], version[3:0] = 1}
//   0x10 SYM_STATUS  R   2 bits per channel: symbol words queued (0..2)
// Record words (see glonass/frontend_sim.py Record.to_words):
//   w0 apply_at[31:0]  w1 {Ci[23:15], E[14:11], sym[10], en[9], mask[8:4], ch[3:0]}
//   w2 P  w3 Cf[31:0]  w4 {A[31:16], Cf[35:32] at [3:0]}  w5 F[31:0]  w6 F[51:32]
//   w7 RF[23:0]  w8 CR[31:0]  w9 CR[63:32]  w10 CRR[23:0]
//   mask: [0] PHASE (P)  [1] CODE (Ci, Cf, E, sym)  [2] FREQ (F, RF)
//         [3] CRATE (CR, CRR)  [4] AMP (A, en)
// Loopback pins: with PIN_CLK_FWD = 0 pin_clk is high for the one clk cycle in which
// pin_data changes, so data launches on the pin_clk RISING edge and is stable for
// >= 1 clk cycle either side of the FALLING edge, which is where adc_capture.v
// (SAMPLE_ON_FALLING = 1) samples -- the MAX2769B launch/sample relationship.  At
// 48 MHz the pin clock period alternates 41.7 / 62.5 ns (mean 19.2 MHz): fine for
// the direct capture path, NOT a clean reference for a PLL (use M = 1 on a real
// 19.2 MHz clock with PIN_CLK_FWD = 1 and an ODDRX1F for that).
`timescale 1ns/1ps
`default_nettype none

module sim_frontend #(
    parameter N_CH        = 12,  // channels (N_CH/M lanes; N_CH <= 16, N_CH % M == 0)
    parameter M           = 2,   // channels time-multiplexed per lane: 1 or 2
    parameter PIN_CLK_FWD = 0    // 1: pin_clk = clk (use with M = 1 / 19.2 MHz clock)
) (
    input  wire        clk,
    input  wire        rst,          // synchronous, active high (same effect as CTRL.SOFT_RESET + register defaults)
    input  wire        sample_en,
    // register bus
    input  wire [7:0]  bus_addr,
    input  wire [31:0] bus_wdata,
    input  wire        bus_we,
    input  wire        bus_re,       // read strobe (only needed for the SAMPLE_CNT_HI snapshot)
    output reg  [31:0] bus_rdata,
    // sample stream
    output reg         sample_valid,
    output reg  [3:0]  sample,       // {I1, I0, Q1, Q0}
    // physical loopback pins (data changes on pin_clk RISING edge; receiver samples FALLING)
    output wire        pin_clk,
    output reg  [3:0]  pin_data,     // {I1, I0, Q1, Q0}
    output wire        irq           // OR of the sticky error flags
);
`include "sim_frontend_tables.vh"

    localparam L       = N_CH / M;           // lanes
    localparam NP      = (L + 1) / 2;        // lane pairs (ROMs, tree stage A)
    localparam SW      = 30;                 // signed sum width
    localparam [4:0] NCH5 = N_CH;
    localparam [7:0] NCH8 = N_CH;
    localparam [3:0] M4   = M;

    // register addresses (word addresses)
    localparam A_CTRL       = 8'h00;
    localparam A_STATUS     = 8'h01;
    localparam A_STATUS_CLR = 8'h02;
    localparam A_THRESH     = 8'h03;
    localparam A_SEED_I     = 8'h04;
    localparam A_SEED_Q     = 8'h05;
    localparam A_SCNT_LO    = 8'h06;
    localparam A_SCNT_HI    = 8'h07;
    localparam A_REC_PUSH   = 8'h08;
    localparam A_REC_ABORT  = 8'h09;
    localparam A_SYM_PUSH   = 8'h0A;
    localparam A_SYM_FLUSH  = 8'h0B;
    localparam A_SYM_UFL    = 8'h0C;
    localparam A_ID         = 8'h0D;
    localparam A_SYM_STATUS = 8'h10;   // 2 bits per channel: symbol words queued

    // ------------------------------------------------------------------
    // Control registers
    // ------------------------------------------------------------------
    reg         run;
    reg         noise_en;
    reg  [28:0] thresh;
    reg  [31:0] seed_i, seed_q;
    reg         st_late, st_rec_ovf, st_sym_ovf, st_en_err;
    reg  [N_CH-1:0] ufl;                  // per-channel symbol underflow (sticky)

    wire wr_ctrl = bus_we && bus_addr == A_CTRL;
    wire srst    = rst || (wr_ctrl && bus_wdata[31]);   // soft reset: all state, not the config regs

    always @(posedge clk) begin
        if (rst) begin
            run      <= 1'b0;
            noise_en <= 1'b1;
            thresh   <= SF_DEFAULT_THRESH;
            seed_i   <= SF_DEFAULT_SEED_I;
            seed_q   <= SF_DEFAULT_SEED_Q;
        end else if (bus_we) begin
            case (bus_addr)
                A_CTRL:   begin run <= bus_wdata[0] & ~bus_wdata[31]; noise_en <= bus_wdata[1]; end
                A_THRESH: thresh <= bus_wdata[28:0];
                A_SEED_I: seed_i <= bus_wdata;
                A_SEED_Q: seed_q <= bus_wdata;
                default: ;
            endcase
        end
    end

    // ------------------------------------------------------------------
    // Step sequencing
    // ------------------------------------------------------------------
    reg         en_d;                       // M = 2: step 1 follows the accepted pulse
    wire        en_raw  = sample_en & run;
    wire        en_bad  = (M == 2) ? (en_raw & en_d) : 1'b0;
    wire        en_acc  = en_raw & ~en_bad;
    wire        st_act  = (M == 2) ? (en_acc | en_d) : en_acc;
    wire        st_j    = (M == 2) ? en_d : 1'b0;         // current step index
    wire        st_last = (M == 2) ? en_d : en_acc;       // last step of the sample
    reg  [47:0] n_cur;                                     // index of the sample being stepped

    always @(posedge clk) begin
        if (srst) begin
            en_d  <= 1'b0;
            n_cur <= 48'd0;
        end else begin
            en_d <= (M == 2) ? en_acc : 1'b0;
            if (st_last) n_cur <= n_cur + 48'd1;
        end
    end

    // ------------------------------------------------------------------
    // Record memory: 256 x 32 (one DP16KD), bus write port, fetch read port.
    //   address {slot[3:0], word[3:0]}: 16 record slots, 11 words used per slot
    // ------------------------------------------------------------------
    reg  [31:0] mem [0:255];
    wire        mem_we;
    wire [7:0]  mem_waddr;
    wire [7:0]  mem_raddr;
    reg  [31:0] mem_q;
    always @(posedge clk) begin
        if (mem_we) mem[mem_waddr] <= bus_wdata;
        mem_q <= mem[mem_raddr];
    end

    reg  [3:0]  rq_wslot, rq_wword, rq_rslot;
    reg  [4:0]  rq_count;
    reg         rq_drop;
    // pending record
    reg  [31:0] r_apply;
    reg  [3:0]  r_ch;
    reg  [4:0]  r_mask;
    reg         r_en, r_sym;
    reg  [3:0]  r_E;
    reg  [8:0]  r_Ci;
    reg  [31:0] r_P;
    reg  [35:0] r_Cf;
    reg  [15:0] r_A;
    reg  [51:0] r_F;
    reg  [23:0] r_RF;
    reg  [63:0] r_CR;
    reg  [23:0] r_CRR;
    reg         r_valid, r_fdone, r_sdone;

    wire        wr_rec   = bus_we && bus_addr == A_REC_PUSH;
    wire        wr_sym   = bus_we && bus_addr == A_SYM_PUSH;
    wire        wr_flush = bus_we && bus_addr == A_SYM_FLUSH;
    wire [N_CH-1:0] flush_mask = wr_flush ? bus_wdata[N_CH-1:0] : {N_CH{1'b0}};
    wire        rec_drop_now = (rq_wword == 4'd0) ? (rq_count == 5'd16) : rq_drop;
    wire        rec_commit   = wr_rec && rq_wword == 4'd10 && !rec_drop_now;
    assign mem_we    = wr_rec && !rec_drop_now;
    assign mem_waddr = {rq_wslot, rq_wword};

    // record fetch engine: 11 reads into the pending-record registers
    reg         f_busy;
    reg  [3:0]  f_word;             // next record word to issue
    reg         ret_rec;            // a read issued last cycle returns now
    reg  [3:0]  ret_word;
    wire        fetch_start = !r_valid && !f_busy && rq_count != 5'd0;
    wire        issue_rec   = fetch_start || (f_busy && f_word <= 4'd10);
    wire        rec_pop     = ret_rec && ret_word == 4'd10;
    assign mem_raddr = {rq_rslot, fetch_start ? 4'd0 : f_word};

    // ------------------------------------------------------------------
    // Pending-record apply conditions
    // ------------------------------------------------------------------
    wire [31:0] d_slow  = n_cur[31:0] + 32'd1 - r_apply;     // >= 0: due for sample n+1 (fast write-back / tick)
    wire        fast_ok = r_valid && !r_fdone && !d_slow[31];   // loads in the write-back of sample apply_at-1
    wire [3:0]  c_e     = n_cur[3:0] + 4'd1;                 // channel ticked at the end of sample n
    wire        slow_fire = st_last && {1'b0, c_e} < NCH5;
    wire        slow_ld   = slow_fire && r_valid && !r_sdone && r_ch == c_e && !d_slow[31];
    wire        ldF       = slow_ld && r_mask[2];
    wire        ldC       = slow_ld && r_mask[3];

    // ------------------------------------------------------------------
    // Slow ring: {F 52, RF 24, CR 64, CRR 24} per channel, head = ring[0]
    // ------------------------------------------------------------------
    localparam RW = 52 + 24 + 64 + 24;
    reg  [RW*N_CH-1:0] ring;
    wire [51:0] h_F   = ring[51:0];
    wire [23:0] h_RF  = ring[75:52];
    wire [63:0] h_CR  = ring[139:76];
    wire [23:0] h_CRR = ring[163:140];
    wire [51:0] n_F   = ldF ? r_F   : h_F  + {{28{h_RF[23]}},  h_RF};
    wire [23:0] n_RF  = ldF ? r_RF  : h_RF;
    wire [63:0] n_CR  = ldC ? r_CR  : h_CR + {{40{h_CRR[23]}}, h_CRR};
    wire [23:0] n_CRR = ldC ? r_CRR : h_CRR;

    always @(posedge clk) begin
        if (srst) ring <= {RW*N_CH{1'b0}};
        else if (slow_fire) ring <= {n_CRR, n_CR, n_RF, n_F, ring[RW*N_CH-1:RW]};
    end

    // per-channel fast-rate registers written by the slow unit
    reg  [N_CH*32-1:0] fi_f;
    reg  [N_CH*36-1:0] cri_f;
    wire [N_CH-1:0]    nv, ns;       // head symbol valid / value per channel (symbol FIFOs below)

    // ------------------------------------------------------------------
    // Lanes
    // ------------------------------------------------------------------
    wire [N_CH-1:0] consume_v;      // lane popped channel c's next symbol
    wire [N_CH-1:0] ufl_set_v;      // lane hit a boundary with no next symbol
    wire [L-1:0]    lane_hit;
    wire [10*L-1:0] lane_addr;
    wire [16*L-1:0] lane_amp;

    genvar l, p;
    generate
        for (l = 0; l < L; l = l + 1) begin : g_lane
            sf_lane #(.M(M), .BASE(l * M)) u_lane (
                .clk(clk), .srst(srst), .st_act(st_act), .st_j(st_j),
                .fast_ok(fast_ok), .r_ch(r_ch), .r_mask(r_mask), .r_P(r_P), .r_Cf(r_Cf),
                .r_Ci(r_Ci), .r_E(r_E), .r_sym(r_sym), .r_A(r_A), .r_en(r_en),
                .fi(fi_f[l*M*32 +: M*32]), .cri(cri_f[l*M*36 +: M*36]),
                .nv(nv[l*M +: M]), .ns(ns[l*M +: M]),
                .addr(lane_addr[l*10 +: 10]), .amp(lane_amp[l*16 +: 16]), .hit(lane_hit[l]),
                .consume(consume_v[l*M +: M]), .ufl_set(ufl_set_v[l*M +: M]));
        end
    endgenerate

    wire any_hit = |lane_hit;

    // ------------------------------------------------------------------
    // Per-channel fast-rate registers (written by the slow unit)
    // ------------------------------------------------------------------
    integer c;
    always @(posedge clk) begin
        if (srst) begin
            fi_f  <= {N_CH*32{1'b0}};
            cri_f <= {N_CH*36{1'b0}};
        end else begin
            for (c = 0; c < N_CH; c = c + 1) begin
                if (slow_fire && c_e == c) begin
                    fi_f[c*32 +: 32]  <= n_F[51:20];
                    cri_f[c*36 +: 36] <= n_CR[63:28];
                end
            end
        end
    end

    // ------------------------------------------------------------------
    // Symbol FIFOs: per channel two words of 1..16 symbols (head, tail).
    // SYM_PUSH {ch[27:24], count-1[19:16], symbols[15:0] (bit 0 first)} fills the
    // free word; a lane symbol boundary pops bit `ix` of the head word.
    // ------------------------------------------------------------------
    wire [3:0]  sym_ch  = bus_wdata[27:24];
    wire [3:0]  sym_len = bus_wdata[19:16];
    wire [N_CH-1:0]   sym_ovf_v;
    wire [2*N_CH-1:0] sym_q;           // words queued per channel (0..2)
    genvar cg;
    generate
        for (cg = 0; cg < N_CH; cg = cg + 1) begin : g_sym
            // head word shifts out LSB-first (ns = H[0]); pushes land in the tail word,
            // which moves to the head when the head is empty or just exhausted
            reg [15:0] H, T;
            reg [3:0]  HL, TL;               // symbols left - 1
            reg        HV, TV;
            assign nv[cg] = HV;
            assign ns[cg] = H[0];
            assign sym_q[2*cg +: 2] = {1'b0, HV} + {1'b0, TV};
            wire push    = wr_sym && sym_ch == cg;
            wire cons    = consume_v[cg];            // implies HV
            wire last    = cons && HL == 4'd0;       // head exhausted by this pop
            wire mv      = TV && (!HV || last);      // tail -> head (pushes always land in the tail)
            wire p_tail  = push && (!TV || mv);
            assign sym_ovf_v[cg] = push && !p_tail;
            always @(posedge clk) begin
                if (srst || flush_mask[cg]) begin
                    HV <= 1'b0; TV <= 1'b0;
                end else begin
                    if (mv) begin
                        H <= T; HL <= TL; HV <= 1'b1;
                    end else if (cons) begin
                        H <= {1'b0, H[15:1]}; HL <= HL - 4'd1;
                        if (last) HV <= 1'b0;
                    end
                    if (p_tail) begin
                        T <= bus_wdata[15:0]; TL <= sym_len; TV <= 1'b1;
                    end else if (mv) begin
                        TV <= 1'b0;
                    end
                end
            end
        end
    endgenerate

    // ------------------------------------------------------------------
    // Record FIFO / fetch / retire
    // ------------------------------------------------------------------
    always @(posedge clk) begin
        if (srst) begin
            rq_wslot <= 4'd0; rq_wword <= 4'd0; rq_rslot <= 4'd0; rq_count <= 5'd0; rq_drop <= 1'b0;
            f_busy <= 1'b0; f_word <= 4'd0; ret_rec <= 1'b0; ret_word <= 4'd0;
            r_valid <= 1'b0; r_fdone <= 1'b0; r_sdone <= 1'b0;
        end else begin
            // bus side
            if (bus_we && bus_addr == A_REC_ABORT) begin
                rq_wword <= 4'd0;
                rq_drop  <= 1'b0;
            end else if (wr_rec) begin
                rq_drop <= rec_drop_now;
                if (rq_wword == 4'd10) begin
                    rq_wword <= 4'd0;
                    if (!rec_drop_now) rq_wslot <= rq_wslot + 4'd1;
                end else begin
                    rq_wword <= rq_wword + 4'd1;
                end
            end
            rq_count <= rq_count + (rec_commit ? 5'd1 : 5'd0) - (rec_pop ? 5'd1 : 5'd0);

            // read engine
            ret_rec  <= issue_rec;
            ret_word <= fetch_start ? 4'd0 : f_word;
            if (fetch_start) begin
                f_busy <= 1'b1;
                f_word <= 4'd1;
            end else if (f_busy && f_word <= 4'd10) begin
                f_word <= f_word + 4'd1;
            end

            if (ret_rec) begin
                case (ret_word)
                    4'd0:  r_apply <= mem_q;
                    4'd1:  begin
                               r_ch <= mem_q[3:0]; r_mask <= mem_q[8:4]; r_en <= mem_q[9];
                               r_sym <= mem_q[10]; r_E <= mem_q[14:11]; r_Ci <= mem_q[23:15];
                           end
                    4'd2:  r_P <= mem_q;
                    4'd3:  r_Cf[31:0] <= mem_q;
                    4'd4:  begin r_Cf[35:32] <= mem_q[3:0]; r_A <= mem_q[31:16]; end
                    4'd5:  r_F[31:0] <= mem_q;
                    4'd6:  r_F[51:32] <= mem_q[19:0];
                    4'd7:  r_RF <= mem_q[23:0];
                    4'd8:  r_CR[31:0] <= mem_q;
                    4'd9:  r_CR[63:32] <= mem_q;
                    default: r_CRR <= mem_q[23:0];
                endcase
            end
            if (rec_pop) begin
                f_busy   <= 1'b0;
                rq_rslot <= rq_rslot + 4'd1;
                r_valid  <= 1'b1;
                r_fdone  <= (r_mask & 5'b10011) == 5'd0;   // no PHASE/CODE/AMP
                r_sdone  <= (r_mask & 5'b01100) == 5'd0;   // no FREQ/CRATE
            end else if (r_valid) begin
                if (any_hit)  r_fdone <= 1'b1;
                if (slow_ld)  r_sdone <= 1'b1;
                if (r_fdone && r_sdone) r_valid <= 1'b0;
            end
        end
    end

    // ------------------------------------------------------------------
    // Carrier ROMs, multipliers, adder tree
    // ------------------------------------------------------------------
    reg  [15:0] a1   [0:L-1];
    wire [17:0] trig [0:L-1];
    reg  signed [24:0] pI [0:L-1];
    reg  signed [24:0] pQ [0:L-1];
    reg  signed [SW-1:0] sI [0:NP-1];
    reg  signed [SW-1:0] sQ [0:NP-1];
    reg  signed [SW-1:0] tI, tQ, accI, accQ;
    reg  v1, v2, v3, v4, j1, j2, j3, j4;

    generate
        for (p = 0; p < NP; p = p + 1) begin : g_rom
            if (2*p + 1 < L) begin : g_two
                sf_trig_rom u_rom (.clk(clk),
                    .addr_a(lane_addr[(2*p)*10 +: 10]), .addr_b(lane_addr[(2*p+1)*10 +: 10]),
                    .q_a(trig[2*p]), .q_b(trig[2*p+1]));
            end else begin : g_one
                wire [17:0] unused_q;
                sf_trig_rom u_rom (.clk(clk),
                    .addr_a(lane_addr[(2*p)*10 +: 10]), .addr_b(10'd0),
                    .q_a(trig[2*p]), .q_b(unused_q));
            end
        end
        for (l = 0; l < L; l = l + 1) begin : g_mul
            always @(posedge clk) begin
                a1[l] <= lane_amp[l*16 +: 16];
                pI[l] <= $signed({1'b0, a1[l]}) * $signed(trig[l][17:9]);
                pQ[l] <= $signed({1'b0, a1[l]}) * $signed(trig[l][8:0]);
            end
        end
        for (p = 0; p < NP; p = p + 1) begin : g_tree
            always @(posedge clk) begin
                if (2*p + 1 < L) begin
                    sI[p] <= pI[2*p] + pI[2*p+1];
                    sQ[p] <= pQ[2*p] + pQ[2*p+1];
                end else begin
                    sI[p] <= pI[2*p];
                    sQ[p] <= pQ[2*p];
                end
            end
        end
    endgenerate

    integer q;
    reg signed [SW-1:0] sumI, sumQ;
    always @(*) begin
        sumI = {SW{1'b0}};
        sumQ = {SW{1'b0}};
        for (q = 0; q < NP; q = q + 1) begin
            sumI = sumI + sI[q];
            sumQ = sumQ + sQ[q];
        end
    end

    // noise
    wire signed [18:0] nzI, nzQ;
    wire               fire = v4 && (j4 == (M - 1));
    sf_noise #(.L(521), .K(168)) u_nI (.clk(clk), .load(srst), .seed(rst ? SF_DEFAULT_SEED_I : seed_i), .step(fire), .noise(nzI));
    sf_noise #(.L(607), .K(273)) u_nQ (.clk(clk), .load(srst), .seed(rst ? SF_DEFAULT_SEED_Q : seed_q), .step(fire), .noise(nzQ));

    wire signed [SW-1:0] nI = noise_en ? ({{(SW-25){nzI[18]}}, nzI, 6'd0}) : {SW{1'b0}};
    wire signed [SW-1:0] nQ = noise_en ? ({{(SW-25){nzQ[18]}}, nzQ, 6'd0}) : {SW{1'b0}};
    wire signed [SW-1:0] xI = ((M == 2) ? accI : {SW{1'b0}}) + tI + nI;
    wire signed [SW-1:0] xQ = ((M == 2) ? accQ : {SW{1'b0}}) + tQ + nQ;
    wire signed [SW-1:0] thr_p = {{(SW-29){1'b0}}, thresh};
    wire signed [SW-1:0] thr_n = -thr_p;
    wire [3:0] qnib = {xI[SW-1], (xI > thr_p) || (xI < thr_n), xQ[SW-1], (xQ > thr_p) || (xQ < thr_n)};

    reg pin_clk_r;
    always @(posedge clk) begin
        if (srst) begin
            v1 <= 1'b0; v2 <= 1'b0; v3 <= 1'b0; v4 <= 1'b0;
            sample_valid <= 1'b0;
            sample <= 4'd0;
            pin_data <= 4'd0;
            pin_clk_r <= 1'b0;
        end else begin
            v1 <= st_act; j1 <= st_j;
            v2 <= v1;     j2 <= j1;
            v3 <= v2;     j3 <= j2;
            v4 <= v3;     j4 <= j3;
            tI <= sumI;   tQ <= sumQ;
            if (v4 && !j4) begin accI <= tI; accQ <= tQ; end
            sample_valid <= fire;
            pin_clk_r    <= fire;
            if (fire) begin
                sample   <= qnib;
                pin_data <= qnib;
            end
        end
    end
    assign pin_clk = (PIN_CLK_FWD != 0) ? clk : pin_clk_r;

    // ------------------------------------------------------------------
    // Sticky flags
    // ------------------------------------------------------------------
    wire late_fast = any_hit && d_slow != 32'd0;
    wire late_slow = slow_ld && d_slow >= 32'd16;
    wire clr = bus_we && bus_addr == A_STATUS_CLR;
    always @(posedge clk) begin
        if (srst) begin
            st_late <= 1'b0; st_rec_ovf <= 1'b0; st_sym_ovf <= 1'b0; st_en_err <= 1'b0;
            ufl <= {N_CH{1'b0}};
        end else begin
            st_late    <= (st_late    & ~(clr & bus_wdata[3])) | late_fast | late_slow;
            st_rec_ovf <= (st_rec_ovf & ~(clr & bus_wdata[4])) | (wr_rec && rq_wword == 4'd10 && rec_drop_now);
            st_sym_ovf <= (st_sym_ovf & ~(clr & bus_wdata[5])) | (|sym_ovf_v) | (wr_sym && {1'b0, sym_ch} >= NCH5);
            st_en_err  <= (st_en_err  & ~(clr & bus_wdata[7])) | en_bad;
            ufl        <= (ufl & ~((bus_we && bus_addr == A_SYM_UFL) ? bus_wdata[N_CH-1:0] : {N_CH{1'b0}})) | ufl_set_v;
        end
    end
    assign irq = st_late | st_rec_ovf | st_sym_ovf | st_en_err | (|ufl);

    // ------------------------------------------------------------------
    // Read-back (registered)
    // ------------------------------------------------------------------
    reg [15:0] scnt_hi;
    always @(posedge clk) begin
        if (bus_re && bus_addr == A_SCNT_LO) scnt_hi <= n_cur[47:32];
        case (bus_addr)
            A_CTRL:    bus_rdata <= {30'd0, noise_en, run};
            A_STATUS:  bus_rdata <= {19'd0, rq_count, st_en_err, |ufl, st_sym_ovf, st_rec_ovf, st_late,
                                     r_valid, rq_count == 5'd16, rq_count == 5'd0};
            A_SCNT_LO: bus_rdata <= n_cur[31:0];
            A_SCNT_HI: bus_rdata <= {16'd0, scnt_hi};
            A_SYM_UFL: bus_rdata <= {{(32-N_CH){1'b0}}, ufl};
            A_ID:      bus_rdata <= {16'h5346, NCH8, M4, 4'd1};
            A_SYM_STATUS: bus_rdata <= sym_q;          // zero-extended
            default:   bus_rdata <= 32'd0;
        endcase
    end
endmodule

`default_nettype wire
