// sample_hub.v -- the receiver's ONE sample stream and ONE 48-bit sample counter.
//
// Plain Verilog-2005.  Everything that consumes 19.2 MSPS samples in the LiteX SoC (the
// correlator bank through corr_wb.v, the capture engine through capture_stream.v source 3)
// takes them from this block, and every consumer's notion of "sample n" is this block's
// counter:
//
//   count      index of the NEXT sample to be emitted (48 bits, cleared by `clear`)
//   out_index  index of the sample on out_sample while out_valid is high (= count before
//              the increment); capture_stream latches it at the first stored sample
//              (capture_start_sample), the correlator's own g counts the same events
//
// Sources (src, sampled every cycle -- change it only while run = 0):
//   0  live ADC: the J1 pins registered on the FALLING edge of clk_adc (CLKOUT_19M2) exactly as
//      adc_capture.v / capture_stream.v do (FW-7 nibble {I1, I0, Q1, Q0}), written into a
//      16 x 4 async FIFO every clk_adc cycle while armed, drained by the system clock (48 MHz
//      >= 2.5 x 19.2 MHz: it never fills; an overflow would be counted in live_drops).
//      LIVE_Q_INVERT = 1 (default): the hub emits the CONJUGATE of the live samples, Q negated by
//      flipping the Q sign bit Q1 (bit 1; sign/magnitude, glonass/capture_format.py BIT_Q1 /
//      BIT_Q0), I and |Q| untouched.  The real MAX2769B stream is spectrally MIRRORED versus the
//      software convention (channel k at -k, Doppler f at -f): measured in three ways on an earlier
//      development board (the 64th harmonic of its 25 MHz oscillator
//      within 21 Hz of its predicted +2.0 MHz, two satellites agreeing on one LO offset only under
//      the mirror reading, and slot 23's Doppler rate).  Only this source is inverted: the virtual
//      front end, the test pattern and zero pass unchanged (the harness stays bit-exact), and the
//      RAW pins (capture source 0 in capture_stream.v) are not touched --
//      captures taken there stay mirrored; captures of the hub stream (capture source 3, the
//      receiver's acquisition snapshot) are conjugated, i.e. in the software convention.
//   1  virtual front end (sim_frontend.v): vfe_sample_en is the 2-of-5 pacer (pulses >= 2 sys
//      cycles apart, exactly 48 MHz x 2/5 = 19.2 MSPS) while run = 1; every vfe_valid is
//      emitted, also the <= 2 samples still in the VFE pipeline after run falls, so the VFE's
//      SAMPLE_CNT and `count` agree once the stream has stopped.
//   2  test pattern: sample k = k mod 16 (restarts at 0 on `clear`), paced 2 of 5.
//   3  zero samples, paced 2 of 5.
//   Without CLKOUT the live source simply produces nothing (count does not advance).
//
// run = 0 stops the paced sources and disarms the ADC FIFO (it is drained and discarded while
// the live source is not selected or not running, so no stale sample survives a restart).
// clear (1-cycle pulse, give it with run = 0): count <- 0, pattern <- 0, pacer phase <- 0.
// The pacer accumulator advances only while run = 1 and src != 0 (it holds otherwise): no
// periodic 48/5 MHz switching exists in the live build (FW-9, see gateware/build.py).
//
// Outputs are registered.  out_valid pulses are >= 2 cycles apart for the paced sources and
// the VFE; the live source can emit on consecutive cycles after a clk_adc burst of the FIFO's
// pointer synchroniser (average 19.2 MSPS).  corr_wb.v re-paces to >= 5 clk96 cycles.
//
// Live arming.  The live FIFO is written while `arm` is high (synchronised into clk_adc: two
// stages, then one more stage as the write enable).  The live source EMITS only while arm is high
// too, so samples written before a disarm (run falling, clear) are drained and discarded, never
// counted.  arm rises again only after it has been low for ARM_HOLD sys cycles AND the FIFO is
// empty (the last write lands <= ~160 ns after arm falls and is drained ~100 ns later; ARM_HOLD =
// 31 cycles = 646 ns), so every arming starts on an empty FIFO.  clear disarms (and re-arms after
// the hold while run = 1); with run = 0, as the firmware gives it, that changes nothing.
//
// Write index (the PPS output, interface v1.1 option B: gateware/rtl/pps_gen.v,
// gateware/litex/cores/pps.py).  wr_valid / wr_index are clk_adc-domain signals: wr_valid is high
// in the clk_adc cycle whose RISING edge writes a live sample into the FIFO (= async_fifo's
// wr_accept), wr_index is the index of that sample -- the out_index it is emitted with, hence the
// corr_top g it is taken with (corr_wb.v passes every sample, in order).  wr_index is loaded from
// `count` on the clk_adc edge before the first write of an arming and counts the samples written
// after it.  `count` is static across that edge: nothing is emitted while arm is low, the FIFO is
// empty when arm rises, the load comes >= 2 clk_adc periods after arm rose, and the first sample
// written after it reaches the sys side >= 2 sys cycles later still.  A write lost to a full FIFO
// (live_drops) is not counted either: wr_index stays equal to the hub index, but every later
// sample is then one CLKOUT period late against its index.
`timescale 1ns/1ps
`default_nettype none

module sample_hub #(
    parameter SAMPLE_ON_FALLING = 1,
    parameter PACE_INC = 2,          // paced sources: clk x PACE_INC / PACE_MOD
    parameter PACE_MOD = 5,
    parameter LIVE_Q_INVERT = 1      // live source only: emit conj(sample) = Q sign bit flipped (header)
) (
    input  wire        clk,          // system clock (48 MHz)
    input  wire        rst,          // synchronous active high (also async-resets the ADC side)
    // live ADC (clk_adc = CLKOUT_19M2, may be absent)
    input  wire        clk_adc,
    input  wire [3:0]  adc_pins,     // {I1, I0, Q1, Q0}
    // control (system domain)
    input  wire [1:0]  src,
    input  wire        run,
    input  wire        clear,
    // virtual front end
    output wire        vfe_sample_en,
    input  wire        vfe_valid,
    input  wire [3:0]  vfe_sample,
    // the stream
    output reg         out_valid,
    output reg  [3:0]  out_sample,
    output reg  [47:0] out_index,
    output reg  [47:0] count,
    output reg  [31:0] live_drops,
    // live FIFO write side (clk_adc domain, header: "Write index")
    output wire        wr_valid,
    output reg  [47:0] wr_index
);
    localparam [1:0] S_LIVE = 2'd0, S_VFE = 2'd1, S_PAT = 2'd2, S_ZERO = 2'd3;
    localparam [4:0] ARM_HOLD = 5'd31;   // sys cycles arm stays low between two armings (header)
    // XOR mask applied to live samples only: bit 1 = Q1 = the Q sign (negates Q exactly in sign/magnitude)
    localparam [3:0] LIVE_XOR = (LIVE_Q_INVERT != 0) ? 4'b0010 : 4'b0000;

    // ------------------------------------------------------------------ clk_adc domain
    wire rst_n = ~rst;
    reg [1:0] adc_rst_sync = 2'b00;
    always @(posedge clk_adc or negedge rst_n) begin
        if (!rst_n) adc_rst_sync <= 2'b00;
        else        adc_rst_sync <= {adc_rst_sync[0], 1'b1};
    end
    wire rst_adc_n = adc_rst_sync[1];

    reg [3:0] adc_s = 4'd0;
    generate
        if (SAMPLE_ON_FALLING != 0) begin : g_neg
            always @(negedge clk_adc) adc_s <= adc_pins;
        end else begin : g_pos
            always @(posedge clk_adc) adc_s <= adc_pins;
        end
    endgenerate

    reg       arm = 1'b0;                      // system: live source armed
    reg [2:0] arm_sync = 3'b000;               // [1] synchronised; [2] = the FIFO write enable
    always @(posedge clk_adc or negedge rst_adc_n) begin
        if (!rst_adc_n) arm_sync <= 3'b000;
        else            arm_sync <= {arm_sync[1:0], arm};
    end

    wire       lf_full, lf_ovf, lf_empty;
    wire [3:0] lf_data;
    wire       lf_rd;
    async_fifo #(.WIDTH(4), .ADDR_BITS(4)) u_live_fifo (
        .wr_clk(clk_adc), .wr_rst_n(rst_adc_n),
        .wr_en(arm_sync[2]), .wr_data(adc_s),
        .wr_full(lf_full), .wr_overflow(lf_ovf),
        .rd_clk(clk), .rd_rst_n(rst_n),
        .rd_en(lf_rd), .rd_data(lf_data), .rd_empty(lf_empty));

    // write index: loaded from the (static, see the header) sys-domain count on the edge before
    // the first write of an arming, +1 per sample written
    assign wr_valid = arm_sync[2] & ~lf_full;  // = async_fifo's wr_accept
    always @(posedge clk_adc or negedge rst_adc_n) begin
        if (!rst_adc_n)                      wr_index <= 48'd0;
        else if (arm_sync[1] & ~arm_sync[2]) wr_index <= count;
        else if (wr_valid)                   wr_index <= wr_index + 48'd1;
    end

    reg ovf_tog = 1'b0;
    always @(posedge clk_adc or negedge rst_adc_n) begin
        if (!rst_adc_n)  ovf_tog <= 1'b0;
        else if (lf_ovf) ovf_tog <= ~ovf_tog;
    end

    // ------------------------------------------------------------------ system domain
    reg [2:0] ovf_sync = 3'b000;
    always @(posedge clk) ovf_sync <= {ovf_sync[1:0], ovf_tog};

    // pacer: fires PACE_INC times every PACE_MOD cycles, never on consecutive cycles for 2/5
    // (assigned, not part-selected: an instantiation may pass the parameters as narrow sized
    // constants -- Migen writes 2'd2 / 3'd5 -- and a part-select beyond their width is x)
    localparam AW = 4;
    localparam [AW-1:0] INC_W = PACE_INC;
    localparam [AW-1:0] MOD_W = PACE_MOD;
    reg  [AW-1:0] acc = {AW{1'b0}};
    wire [AW-1:0] acc_sum = acc + INC_W;
    wire          pace = (acc_sum >= MOD_W);

    wire live_on = run & (src == S_LIVE);
    assign lf_rd = ~lf_empty;                  // always drained; emitted only while live_on and armed
    assign vfe_sample_en = run & (src == S_VFE) & pace & ~clear;

    // arm hold: sys cycles since arm fell, saturating at ARM_HOLD (reset value: saturated)
    reg  [4:0] off_cnt = ARM_HOLD;
    wire       hold_ok = (off_cnt == ARM_HOLD);

    reg  [3:0] pat = 4'd0;
    reg        nv;
    reg  [3:0] ns;
    always @(*) begin
        nv = 1'b0; ns = 4'd0;
        case (src)
            S_LIVE: begin nv = live_on & arm & ~lf_empty; ns = lf_data ^ LIVE_XOR; end
            S_VFE:  begin nv = vfe_valid;           ns = vfe_sample; end
            S_PAT:  begin nv = run & pace;          ns = pat; end
            default: begin nv = run & pace;         ns = 4'd0; end
        endcase
        if (clear) nv = 1'b0;
    end

    always @(posedge clk) begin
        if (rst) begin
            arm <= 1'b0; off_cnt <= ARM_HOLD; acc <= {AW{1'b0}}; pat <= 4'd0;
            out_valid <= 1'b0; out_sample <= 4'd0; out_index <= 48'd0; count <= 48'd0;
            live_drops <= 32'd0;
        end else begin
            // armed while the live source runs; re-armed only after the hold, on an empty FIFO
            arm <= live_on & ~clear & (arm | (hold_ok & lf_empty));
            if (arm)           off_cnt <= 5'd0;
            else if (!hold_ok) off_cnt <= off_cnt + 5'd1;
            // the pacer runs only while a paced source is running: in the live build (src = 0)
            // a free-running period-5 pattern at 48 MHz would be a clean 9.6 MHz fabric tone
            // whose 166th/167th harmonics (1593.6 / 1603.2 MHz) fall in the GLONASS L1 band
            // (FW-9: periodic sys-domain logic at 48/N MHz is treated like a clock)
            if (run && (src != S_LIVE)) acc <= pace ? (acc_sum - MOD_W) : acc_sum;
            out_valid <= nv;
            if (nv) begin
                out_sample <= ns;
                out_index  <= count;
                count      <= count + 48'd1;
                if (src == S_PAT) pat <= pat + 4'd1;
            end
            if (clear) begin
                acc <= {AW{1'b0}}; pat <= 4'd0; count <= 48'd0;
            end
            if (ovf_sync[2] ^ ovf_sync[1]) live_drops <= live_drops + 32'd1;
        end
    end
endmodule

`default_nettype wire
