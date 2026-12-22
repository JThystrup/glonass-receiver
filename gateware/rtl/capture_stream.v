// capture_stream.v -- MAX2769B 2-bit I/Q samples -> FW-7 bytes -> 16-bit word stream (for DMA).
//
// Plain Verilog-2005.  The streaming sibling of adc_capture.v for the LiteX SoC: instead of a
// BRAM buffer + UART dump, it emits a stream of 16-bit words that the SoC's DMA writes into
// SDRAM (gateware/litex/cores/glonass.py).  The ADC front end is adc_capture.v's, unchanged in
// every detail that was verified there:
//   * input register on the FALLING edge of CLKOUT (SAMPLE_ON_FALLING = 1; see adc_capture.v
//     header for the datasheet derivation), the same {I1,I0,Q1,Q0} nibble order,
//   * adc_nibble_packer (defined in adc_capture.v) pairs samples into bytes: bits[3:0] =
//     sample n, bits[7:4] = sample n+1 (FW-7),
//   * async_fifo.v into the system clock domain, resets async-assert / sync-release, the same
//     S_SETTLE handshake and the settle_rst recovery for a CLKOUT that stops mid-capture.
// Word packing: word[7:0] = byte 2k, word[15:8] = byte 2k+1, so a little-endian SDRAM word at
// byte address A holds byte 2k at A and byte 2k+1 at A+1 -- the byte stream lands in memory in
// order.  One word = 4 samples; a capture is n_words words.
//
// Sources (source_sel, latched at start):
//   0 = ADC pins            (needs CLKOUT; clk_adc domain)
//   1 = test pattern        clk_adc domain if clkout_present, else the system clock domain at
//                           the exact fractional rate INT_ACC_INC/INT_ACC_MOD (48 MHz * 2/5 =
//                           19.2 MHz), so it runs with no RF board attached
//   2,3 = zero samples      same clock selection as the pattern (bandwidth / DMA test)
//   3   = EXTERNAL stream   only with EXT_SRC = 1 (the LiteX builds with the sample hub): the
//                           system-domain stream (ext_valid, ext_sample) from sample_hub.v --
//                           the very samples the correlator sees -- instead of zeros.  The hub
//                           index of the first stored sample is latched in start_index
//                           (start_index_valid = 1 once it has been taken), so the firmware
//                           knows which absolute sample buffer byte 0 holds (capture_start_sample).
//   The pattern is test_pattern.v: sample k = k mod 16, so byte k = {(2k+1)%16, (2k)%16} =
//   0x10 0x32 0x54 0x76 0x98 0xBA 0xDC 0xFE ..., word k = 0x3210, 0x7654, 0xBA98, 0xFEDC, ...
//
// Unlike adc_capture, the clk_adc packer is NOT told the length: it packs while `arm` is high and
// the system side counts words and drops `arm` when it has n_words.  The few bytes packed after
// that stay in the FIFO and are flushed by the next capture's S_SETTLE.
//
// Output: word_valid is a 1-cycle strobe with word_data; there is no backpressure (the source is
// real time).  The SoC puts a FIFO in front of its DMA and counts words it could not accept.
// fifo_drops counts bytes lost at the async FIFO (clk_adc side, crossed with a toggle); it is
// cumulative from reset (sticky), never cleared by start.
//
// start (1-cycle pulse) latches source_sel / clkout_present / n_words and (re)starts, aborting
// anything running.  stop (pulse) aborts.  busy = running; done = sticky "last capture emitted
// all n_words words", cleared by the next start or stop.

`timescale 1ns/1ps
`default_nettype none

module capture_stream #(
    parameter SAMPLE_ON_FALLING = 1,
    parameter FIFO_ADDR_BITS    = 4,
    parameter INT_ACC_INC       = 2,    // system-clock pattern rate = clk * INC / MOD
    parameter INT_ACC_MOD       = 5,    // 48 MHz * 2/5 = 19.200 MHz exactly
    parameter EXT_SRC           = 0     // 1: source 3 = the external system-domain stream
) (
    input  wire        clk,            // system clock
    input  wire        rst_n,          // synchronous active-low (system domain)
    // ADC interface (J1), clk_adc may be absent
    input  wire        clk_adc,
    input  wire        adc_i1,         // I SIGN (MSB)
    input  wire        adc_i0,         // I MAG  (LSB)
    input  wire        adc_q1,         // Q SIGN (MSB)
    input  wire        adc_q0,         // Q MAG  (LSB)
    // control (system domain)
    input  wire        start,
    input  wire        stop,
    input  wire [1:0]  source_sel,
    input  wire        clkout_present,
    input  wire [31:0] n_words,        // 16-bit words to emit (0 is treated as 1)
    // output stream
    output reg  [15:0] word_data,
    output reg         word_valid,
    // status
    output reg         busy,
    output reg         done,
    output reg  [31:0] words_out,      // words emitted by the current / last capture
    output reg  [31:0] fifo_drops,     // bytes lost at the clk_adc -> clk FIFO, since reset
    output reg         use_internal,   // current / last capture uses the system-clock source
    // external system-domain stream (source 3 with EXT_SRC = 1; tie to 0 otherwise)
    input  wire        ext_valid,
    input  wire [3:0]  ext_sample,
    input  wire [47:0] ext_index,      // hub index of the sample on ext_sample
    output reg  [47:0] start_index,    // ext_index of the first stored sample of the capture
    output reg         start_index_valid
);
    // ======================================================================
    // clk_adc domain (as adc_capture.v)
    // ======================================================================
    reg       settle_rst;                        // system domain, see S_SETTLE
    wire      arm_rst_in_n = rst_n & ~settle_rst;
    reg [1:0] adc_rst_sync;
    reg [1:0] arm_rst_sync;
    always @(posedge clk_adc or negedge rst_n) begin
        if (!rst_n) adc_rst_sync <= 2'b00;
        else        adc_rst_sync <= {adc_rst_sync[0], 1'b1};
    end
    always @(posedge clk_adc or negedge arm_rst_in_n) begin
        if (!arm_rst_in_n) arm_rst_sync <= 2'b00;
        else               arm_rst_sync <= {arm_rst_sync[0], 1'b1};
    end
    wire rst_adc_n = adc_rst_sync[1];
    wire rst_arm_n = arm_rst_sync[1];

    wire [3:0] adc_pins = {adc_i1, adc_i0, adc_q1, adc_q0};
    reg  [3:0] adc_s = 4'd0;
    generate
        if (SAMPLE_ON_FALLING != 0) begin : g_neg
            always @(negedge clk_adc) adc_s <= adc_pins;
        end else begin : g_pos
            always @(posedge clk_adc) adc_s <= adc_pins;
        end
    endgenerate

    reg        arm;                  // system: capture enable (clk_adc path)
    reg  [1:0] src_l;                // system: latched source, stable while arm
    reg  [1:0] arm_sync;
    wire       arm_s = arm_sync[1];
    always @(posedge clk_adc or negedge rst_arm_n) begin
        if (!rst_arm_n) arm_sync <= 2'b00;
        else            arm_sync <= {arm_sync[0], arm};
    end

    wire [3:0] pat_adc;
    wire       pat_adc_valid;
    test_pattern #(.FRAC_ENABLE(0)) u_pat_adc (
        .clk(clk_adc), .clear(~arm_s), .sample(pat_adc), .sample_valid(pat_adc_valid));

    wire [3:0] samp_adc   = (src_l == 2'd0) ? adc_s : (src_l == 2'd1) ? pat_adc : 4'd0;
    wire       strobe_adc = (src_l == 2'd1) ? pat_adc_valid : 1'b1;

    wire [7:0] adc_byte;
    wire       adc_byte_valid;
    wire       adc_pack_done_unused;
    adc_nibble_packer #(.CNT_BITS(32)) u_pack_adc (
        .clk(clk_adc), .run(arm_s), .n_bytes(32'hFFFF_FFFF),
        .samp(samp_adc), .strobe(strobe_adc),
        .byte_valid(adc_byte_valid), .byte_out(adc_byte), .done(adc_pack_done_unused));

    wire       fifo_full, fifo_overflow, fifo_empty;
    wire [7:0] fifo_rdata;
    wire       fifo_rd_en;
    async_fifo #(.WIDTH(8), .ADDR_BITS(FIFO_ADDR_BITS)) u_fifo (
        .wr_clk(clk_adc), .wr_rst_n(rst_arm_n),
        .wr_en(adc_byte_valid), .wr_data(adc_byte),
        .wr_full(fifo_full), .wr_overflow(fifo_overflow),
        .rd_clk(clk), .rd_rst_n(arm_rst_in_n),
        .rd_en(fifo_rd_en), .rd_data(fifo_rdata), .rd_empty(fifo_empty));

    // overflow events -> toggle (at most one change per clk_adc cycle, >= 2 system cycles apart
    // for clk >= 2.5 x clk_adc, so the system side sees every change)
    reg ovf_tog;
    always @(posedge clk_adc or negedge rst_adc_n) begin
        if (!rst_adc_n)         ovf_tog <= 1'b0;
        else if (fifo_overflow) ovf_tog <= ~ovf_tog;
    end

    // ======================================================================
    // system domain
    // ======================================================================
    reg [2:0] ovf_sync;
    reg [1:0] ack_sync;
    always @(posedge clk) begin
        if (!rst_n) begin
            ovf_sync <= 3'b000;
            ack_sync <= 2'b00;
        end else begin
            ovf_sync <= {ovf_sync[1:0], ovf_tog};
            ack_sync <= {ack_sync[0], arm_s};
        end
    end
    wire arm_ack_s = ack_sync[1];
    wire ovf_evt   = ovf_sync[2] ^ ovf_sync[1];

    // internal (system clock) source
    reg        int_run;
    wire [3:0] pat_int;
    wire       pat_int_valid;
    test_pattern #(.FRAC_ENABLE(1), .ACC_INC(INT_ACC_INC), .ACC_MOD(INT_ACC_MOD)) u_pat_int (
        .clk(clk), .clear(~int_run), .sample(pat_int), .sample_valid(pat_int_valid));
    wire       use_ext  = (EXT_SRC != 0) && (src_l == 2'd3);
    wire [3:0] int_samp = use_ext ? ext_sample : (src_l == 2'd1) ? pat_int : 4'd0;
    wire       int_strobe = use_ext ? ext_valid : pat_int_valid;

    wire [7:0] int_byte;
    wire       int_byte_valid;
    wire       int_pack_done_unused;
    adc_nibble_packer #(.CNT_BITS(32)) u_pack_int (
        .clk(clk), .run(int_run), .n_bytes(32'hFFFF_FFFF),
        .samp(int_samp), .strobe(int_strobe),
        .byte_valid(int_byte_valid), .byte_out(int_byte), .done(int_pack_done_unused));

    localparam [1:0] S_IDLE    = 2'd0,
                     S_SETTLE  = 2'd1,
                     S_RUN_EXT = 2'd2,
                     S_RUN_INT = 2'd3;
    reg [1:0]  state;
    reg [7:0]  settle_cnt;
    reg [3:0]  rst_cnt;
    reg [3:0]  ok_cnt;
    reg [31:0] n_words_l;
    reg [7:0]  lo_byte;
    reg        have_lo;

    localparam [7:0] SETTLE_TIMEOUT = 8'd255;   // stuck arm_ack -> settle_rst (as adc_capture)
    localparam [3:0] SETTLE_RST_LEN = 4'd7;

    wire       ext_byte_now = (state == S_RUN_EXT) & ~fifo_empty;
    wire       int_byte_now = (state == S_RUN_INT) & int_byte_valid;
    wire       byte_now     = ext_byte_now | int_byte_now;
    wire [7:0] byte_in      = ext_byte_now ? fifo_rdata : int_byte;
    assign fifo_rd_en = ext_byte_now | ((state == S_SETTLE) & ~settle_rst & ~fifo_empty);

    always @(posedge clk) begin
        if (!rst_n) begin
            state        <= S_IDLE;
            arm          <= 1'b0;
            int_run      <= 1'b0;
            src_l        <= 2'd0;
            use_internal <= 1'b0;
            start_index  <= 48'd0;
            start_index_valid <= 1'b0;
            settle_cnt   <= 8'd0;
            settle_rst   <= 1'b0;
            rst_cnt      <= 4'd0;
            ok_cnt       <= 4'd0;
            n_words_l    <= 32'd1;
            lo_byte      <= 8'd0;
            have_lo      <= 1'b0;
            word_data    <= 16'd0;
            word_valid   <= 1'b0;
            busy         <= 1'b0;
            done         <= 1'b0;
            words_out    <= 32'd0;
            fifo_drops   <= 32'd0;
        end else begin
            word_valid <= 1'b0;
            // the packer takes its first sample on the first strobe with run (int_run) high
            if (use_ext && int_run && ext_valid && !start_index_valid && !start && !stop) begin
                start_index       <= ext_index;
                start_index_valid <= 1'b1;
            end
            if (ovf_evt)
                fifo_drops <= fifo_drops + 32'd1;

            if (start) begin
                state        <= S_SETTLE;
                arm          <= 1'b0;
                int_run      <= 1'b0;
                src_l        <= source_sel;
                use_internal <= ((source_sel != 2'd0) & ~clkout_present) |
                                ((EXT_SRC != 0) && (source_sel == 2'd3));
                start_index_valid <= 1'b0;
                n_words_l    <= (n_words == 32'd0) ? 32'd1 : n_words;
                settle_cnt   <= 8'd0;
                ok_cnt       <= 4'd0;
                have_lo      <= 1'b0;
                words_out    <= 32'd0;
                busy         <= 1'b1;
                done         <= 1'b0;
            end else if (stop) begin
                state   <= S_IDLE;
                arm     <= 1'b0;
                int_run <= 1'b0;
                busy    <= 1'b0;
                done    <= 1'b0;
            end else begin
                case (state)
                S_IDLE: ;

                S_SETTLE: begin
                    // identical to adc_capture.v S_SETTLE
                    if (settle_rst) begin
                        ok_cnt     <= 4'd0;
                        settle_cnt <= 8'd0;
                        if (rst_cnt != 4'd0) rst_cnt    <= rst_cnt - 4'd1;
                        else                 settle_rst <= 1'b0;
                    end else begin
                        if (!arm_ack_s) begin
                            settle_cnt <= 8'd0;
                            if (ok_cnt != 4'd15) ok_cnt <= ok_cnt + 4'd1;
                        end else begin
                            ok_cnt <= 4'd0;
                            if (settle_cnt == SETTLE_TIMEOUT) begin
                                settle_rst <= 1'b1;
                                rst_cnt    <= SETTLE_RST_LEN;
                            end else
                                settle_cnt <= settle_cnt + 8'd1;
                        end
                        if (fifo_empty && ok_cnt >= 4'd8) begin
                            if (use_internal) begin
                                int_run <= 1'b1;
                                state   <= S_RUN_INT;
                            end else begin
                                arm   <= 1'b1;
                                state <= S_RUN_EXT;
                            end
                        end
                    end
                end

                default: begin   // S_RUN_EXT / S_RUN_INT: pair bytes into words
                    if (byte_now) begin
                        if (!have_lo) begin
                            lo_byte <= byte_in;
                            have_lo <= 1'b1;
                        end else begin
                            have_lo    <= 1'b0;
                            word_data  <= {byte_in, lo_byte};
                            word_valid <= 1'b1;
                            words_out  <= words_out + 32'd1;
                            if (words_out + 32'd1 == n_words_l) begin
                                arm     <= 1'b0;
                                int_run <= 1'b0;
                                busy    <= 1'b0;
                                done    <= 1'b1;
                                state   <= S_IDLE;
                            end
                        end
                    end
                    // S_RUN_EXT with no clk_adc: waits here until start (re-settles) or stop
                end
                endcase
            end
        end
    end

endmodule

`default_nettype wire
