// adc_capture.v -- MAX2769B 2-bit I/Q sample capture into BRAM, with a byte-stream dump.
//
// Plain Verilog-2005.  The SoC takes adc_nibble_packer from this file (capture_stream.v).
// Live samples are 19.2 MSPS x 4 bit = 76.8 Mbit/s, far beyond the UART, so
// this block captures a burst into on-chip BRAM and dumps it afterwards.
//
// ---------------------------------------------------------------------------
// MAX2769B output timing (datasheet 19-5875 Rev 2, read locally)
// ---------------------------------------------------------------------------
// The datasheet has NO tSU/tH table for the ADC data pins vs CLKOUT (the only
// setup/hold table, Table 4 p.18, is for the 3-wire serial interface; the AC
// table p.4 gives only the clock buffer's frequency range 8..32 MHz, VOH >= 2 V,
// VOL <= 0.8 V into 10k||40pF).  The edge relationship comes from the scope
// plot on p.9, Typical Operating Characteristics, "DIGITAL OUTPUT CMOS LOGIC"
// (MAX2769B toc23, 20 ns/div, traces CLK / SIGN DATA / MAGNITUDE DATA): all
// four data transitions in the plot occur 3..7 ns AFTER a CLK RISING edge and
// none is near a falling edge, i.e. the ADC launches I1/I0/Q1/Q0 on the
// CLKOUT rising edge.  (Measured on the embedded image: CLK rising edges at
// x = 16.5 / 97.2 / 177.0 / 257.2 px, falling at 55.3 / 136.0 / 216.4 px; SIGN
// changes at 23.9 and 181.9 px, MAGNITUDE at 101.2 and 186.0 px; 80 px per
// period = 61 ns = the EV kit's 16.368 MHz.)  The FPGA therefore samples on
// the FALLING edge of CLKOUT, half a period (26 ns at 19.2 MHz) after the
// launch edge, leaving ~19 ns setup and ~26 ns hold margin before the next
// launch.  SAMPLE_ON_FALLING = 1 is the default; set 0 to sample on the rising
// edge if a real board proves otherwise (the launch edge is only shown in a
// typical-characteristics plot, not guaranteed by a spec line).
//
// Bit meaning (FW-7): p.15 "MSB bits are output at I1 or Q1 pins and LSB bits
// are output at I0 or Q0 pins"; p.16 "bit0 = I SIGN, bit1 = I MAG, bit2 =
// Q SIGN, bit3 = Q MAG" with Figure 3 mapping bit0 -> pin 21 (I1), bit1 ->
// pin 20 (I0), bit2 -> pin 17 (Q1), bit3 -> pin 18 (Q0).  Table 2 p.14
// (sign/magnitude, 2b column): +1,+3 -> 00; +5,+7 -> 01; -1,-3 -> 10;
// -5,-7 -> 11, so sign bit 1 = negative and magnitude bit 1 = large.  Host
// decode: I = (I1 ? -1 : +1) * (I0 ? 3 : 1), same for Q.
//
// ---------------------------------------------------------------------------
// Sample packing (contract)
// ---------------------------------------------------------------------------
// One byte per two samples: bits[3:0] = sample n = {I1,I0,Q1,Q0} (I1 = bit3,
// Q0 = bit0), bits[7:4] = sample n+1.  Bytes are stored and dumped in order.
// capture_len is rounded UP to an even number of samples (whole bytes).
//
// ---------------------------------------------------------------------------
// Operation
// ---------------------------------------------------------------------------
// start (1-cycle pulse, clk25) latches capture_len / source_sel / clkout_present
// and (re)starts a capture; a start while busy ABORTS the running capture (or
// dump) and begins a new one -- this is how the host recovers from a capture
// that is waiting on an absent CLKOUT.  Sources:
//   source_sel = 0                     : ADC pins, sampled in the clk_adc domain
//   source_sel = 1, clkout_present = 1 : test_pattern clocked by clk_adc
//   source_sel = 1, clkout_present = 0 : test_pattern in the clk25 domain at
//                                        the 96/125 fractional rate (no RF
//                                        board needed; nothing crosses domains)
// The clk_adc-domain packer emits exactly n_bytes bytes into async_fifo; the
// clk25 side drains the FIFO into the BRAM buffer (one byte per clk25 cycle,
// 2.6x faster than they can arrive, so the FIFO never fills in normal
// operation -- drop_count staying 0 is part of the link test).  When the
// capture is complete `done` is set and `busy` cleared.
//
// dump_start (1-cycle pulse, accepted only when idle) streams the captured
// bytes to a byte sink (a UART, say) over dump_data / dump_valid / dump_ready
// (standard valid/ready: data and valid hold until ready).  Two clk25 cycles
// per byte -- far faster than any UART.
//
// Clock-domain crossings (all level-based, no pulses):
//   arm            clk25 -> clk_adc  2-FF, level; n_bytes_l / sel_pat_l are
//                                    stable >= 8 clk25 cycles before arm rises
//                                    and for the whole capture (data-before-flag)
//   arm_ack, wr_done, drop counter  clk_adc -> clk25  2-FF on the flag; the
//                                    32-bit drop counter is read only after
//                                    wr_done (it is frozen once done)
//   FIFO pointers  gray code, inside async_fifo
// clk_adc-domain flops are reset by an async-assert / sync-release copy of
// rst_n, so a clk_adc that is absent from power-up holds that domain in reset.
// A clk_adc that STOPS while a capture is armed is different: arm_sync, the
// packer, the pattern counter and the FIFO write pointer freeze with live
// state and cannot see arm fall.  S_SETTLE therefore watches arm_ack_s; if it
// has not fallen within SETTLE_TIMEOUT clk25 cycles (10.2 us -- a running
// clk_adc >= 1 MHz clears it in < 4 us) the clk25 side pulses `settle_rst`,
// an asynchronous reset into the clk_adc domain (arm_sync, FIFO write side
// and, via rd_rst_n, the FIFO read side so both pointer sets restart
// together), released >= 8 clk25 cycles before arm rises again.  When the
// clock returns, arm_sync comes out of reset low, so the packer / pattern
// counter see run = 0 / clear = 1 for >= 2 clk_adc edges (they self-clear)
// before arm_s can rise.  The drop counter is on the power-on reset only, so
// DROP_COUNT stays cumulative across such a recovery.  (A timeout that only
// re-armed the stale domain would leave the next capture
// short and shifted by one nibble; tb_adc_capture T9 covers it.)
//
// ---------------------------------------------------------------------------
// BRAM budget
// ---------------------------------------------------------------------------
// MAX_SAMPLES = 153,600 (8 ms at 19.2 MSPS) -> 76,800 bytes = 614.4 kbit ->
// 38 of the LFE5U-25F's 56 EBR blocks (18 kbit each, used as 2048 x 9).  That
// leaves 18 EBRs for everything else in the top.  If a later top
// needs the EBR back, MAX_SAMPLES = 131,072 (6.83 ms) is exactly 32 blocks and
// MAX_SAMPLES = 19,200 (1 ms) is 5 blocks.
//
// How a top's register map can use it:
//   CONTROL bit0 -> start (pulse on write with bit set), bit1 -> source_sel,
//   bit3 -> dump_start (pulse); CAPTURE_LEN_SAMPLES -> capture_len;
//   STATUS bit3 <- busy, bit4 <- done; DROP_COUNT <- drop_count;
//   clkout_present <- clk_counter.present.  bytes_captured is extra
//   (samples captured = 2 * bytes_captured) for an optional register.

`timescale 1ns/1ps
`default_nettype none

module adc_capture #(
    parameter SAMPLE_ON_FALLING = 1,
    parameter MAX_SAMPLES       = 153600,   // 8 ms at 19.2 MSPS
    parameter FIFO_ADDR_BITS    = 4
) (
    input  wire        clk25,
    input  wire        rst_n,
    // ADC interface (J1), clk_adc may be absent
    input  wire        clk_adc,
    input  wire        adc_i1,       // I SIGN  (MSB)
    input  wire        adc_i0,       // I MAG   (LSB)
    input  wire        adc_q1,       // Q SIGN  (MSB)
    input  wire        adc_q0,       // Q MAG   (LSB)
    // control, clk25 domain
    input  wire        start,
    input  wire        source_sel,   // 0 = ADC, 1 = test pattern
    input  wire        clkout_present,
    input  wire [31:0] capture_len,  // samples
    input  wire        dump_start,
    output reg         busy,
    output reg         done,
    output wire        dump_busy,
    output reg  [31:0] drop_count,
    output reg  [31:0] bytes_captured,
    // dump sink
    output wire [7:0]  dump_data,
    output wire        dump_valid,
    input  wire        dump_ready
);
    localparam MAX_BYTES = (MAX_SAMPLES + 1) / 2;
    localparam AW        = $clog2(MAX_BYTES + 1);   // byte counter / address width

    // ======================================================================
    // clk_adc domain
    // ======================================================================

    // resets: async assert, sync release on clk_adc.
    //   rst_adc_n : power-on only (drop counter -- must stay cumulative)
    //   rst_arm_n : power-on OR the S_SETTLE recovery pulse `settle_rst`
    //               (arm synchroniser, FIFO write side)
    reg       settle_rst;                       // clk25 domain, see S_SETTLE
    wire      arm_rst_in_n = rst_n & ~settle_rst;   // both operands are clk25 flops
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

    // input register on the chosen CLKOUT edge (see header)
    wire [3:0] adc_pins = {adc_i1, adc_i0, adc_q1, adc_q0};
    reg  [3:0] adc_s = 4'd0;
    generate
        if (SAMPLE_ON_FALLING != 0) begin : g_neg
            always @(negedge clk_adc) adc_s <= adc_pins;
        end else begin : g_pos
            always @(posedge clk_adc) adc_s <= adc_pins;
        end
    endgenerate

    // control levels from clk25
    reg              arm;            // clk25: capture enable
    reg  [AW-1:0]    n_bytes_l;      // clk25: latched byte count (stable while arm)
    reg              sel_pat_l;      // clk25: latched "pattern instead of ADC"
    reg  [1:0]       arm_sync;
    wire             arm_s = arm_sync[1];
    always @(posedge clk_adc or negedge rst_arm_n) begin
        if (!rst_arm_n) arm_sync <= 2'b00;
        else            arm_sync <= {arm_sync[0], arm};
    end

    // pattern source in the clk_adc domain
    wire [3:0] pat_adc;
    wire       pat_adc_valid;
    test_pattern #(.FRAC_ENABLE(0)) u_pat_adc (
        .clk(clk_adc), .clear(~arm_s), .sample(pat_adc), .sample_valid(pat_adc_valid));

    wire [3:0] samp_adc   = sel_pat_l ? pat_adc       : adc_s;
    wire       strobe_adc = sel_pat_l ? pat_adc_valid : 1'b1;

    wire [7:0] adc_byte;
    wire       adc_byte_valid;
    wire       adc_wr_done;
    adc_nibble_packer #(.CNT_BITS(AW)) u_pack_adc (
        .clk(clk_adc), .run(arm_s), .n_bytes(n_bytes_l),
        .samp(samp_adc), .strobe(strobe_adc),
        .byte_valid(adc_byte_valid), .byte_out(adc_byte), .done(adc_wr_done));

    // FIFO into clk25
    wire       fifo_full, fifo_overflow, fifo_empty;
    wire [7:0] fifo_rdata;
    wire       fifo_rd_en;      // combinational: pop in the same cycle the word is consumed
    async_fifo #(.WIDTH(8), .ADDR_BITS(FIFO_ADDR_BITS)) u_fifo (
        .wr_clk(clk_adc), .wr_rst_n(rst_arm_n),
        .wr_en(adc_byte_valid), .wr_data(adc_byte),
        .wr_full(fifo_full), .wr_overflow(fifo_overflow),
        .rd_clk(clk25), .rd_rst_n(arm_rst_in_n),
        .rd_en(fifo_rd_en), .rd_data(fifo_rdata), .rd_empty(fifo_empty));

    // drop counter (clk_adc domain, frozen whenever no capture is running)
    reg [31:0] adc_drops;
    always @(posedge clk_adc or negedge rst_adc_n) begin
        if (!rst_adc_n)          adc_drops <= 32'd0;
        else if (fifo_overflow)  adc_drops <= adc_drops + 32'd1;
    end

    // ======================================================================
    // clk25 domain
    // ======================================================================

    // flags back from clk_adc
    reg [1:0] ack_sync, wdone_sync;
    always @(posedge clk25) begin
        if (!rst_n) begin
            ack_sync   <= 2'b00;
            wdone_sync <= 2'b00;
        end else begin
            ack_sync   <= {ack_sync[0],   arm_s};
            wdone_sync <= {wdone_sync[0], adc_wr_done};
        end
    end
    wire arm_ack_s = ack_sync[1];
    wire wr_done_s = wdone_sync[1];

    // internal (clk25) pattern path, used when CLKOUT is absent
    reg        pat_int_run;
    wire [3:0] pat_int;
    wire       pat_int_valid;
    test_pattern #(.FRAC_ENABLE(1), .ACC_INC(96), .ACC_MOD(125)) u_pat_int (
        .clk(clk25), .clear(~pat_int_run), .sample(pat_int), .sample_valid(pat_int_valid));

    wire [7:0] int_byte;
    wire       int_byte_valid;
    wire       int_wr_done;
    adc_nibble_packer #(.CNT_BITS(AW)) u_pack_int (
        .clk(clk25), .run(pat_int_run), .n_bytes(n_bytes_l),
        .samp(pat_int), .strobe(pat_int_valid),
        .byte_valid(int_byte_valid), .byte_out(int_byte), .done(int_wr_done));

    // capture buffer (BRAM): 1 write port (capture), 1 sync read port (dump)
    reg [7:0]    buf_mem [0:MAX_BYTES-1];
    reg          buf_we;
    reg [AW-1:0] buf_waddr;
    reg [7:0]    buf_wdata;
    reg [AW-1:0] dump_idx;
    reg [7:0]    buf_rdata;
    always @(posedge clk25) begin
        if (buf_we)
            buf_mem[buf_waddr] <= buf_wdata;
        buf_rdata <= buf_mem[dump_idx];
    end

    // capture_len -> byte count, clamped to [1, MAX_BYTES]
    localparam [AW-1:0] MAX_BYTES_W = MAX_BYTES;
    wire [31:0] len_bytes_full = (capture_len + 32'd1) >> 1;
    wire [AW-1:0] len_bytes =
        (len_bytes_full == 32'd0)         ? {{(AW-1){1'b0}}, 1'b1} :
        (len_bytes_full > MAX_BYTES)      ? MAX_BYTES_W            :
                                            len_bytes_full[AW-1:0];

    // FSM
    localparam [2:0] S_IDLE      = 3'd0,
                     S_SETTLE    = 3'd1,   // arm low, drain FIFO, wait for clk_adc side to be idle
                     S_RUN_EXT   = 3'd2,   // capture via clk_adc + FIFO
                     S_RUN_INT   = 3'd3,   // capture from the clk25 pattern
                     S_DUMP_WAIT = 3'd4,   // BRAM read latency
                     S_DUMP_OUT  = 3'd5;   // present byte to the sink
    reg [2:0]    state;
    reg          use_int_l;               // latched: internal pattern path
    reg [7:0]    settle_cnt;              // consecutive S_SETTLE cycles with arm_ack_s HIGH
    reg [3:0]    rst_cnt;                 // remaining settle_rst pulse cycles
    reg [3:0]    ok_cnt;                  // consecutive cycles with arm_ack_s low
    reg [3:0]    tail_cnt;                // consecutive cycles wr_done_s && fifo_empty
    reg [AW-1:0] wr_count;                // bytes written into BRAM this capture
    reg [AW-1:0] dump_len;                // bytes to dump (= bytes_captured)

    localparam [7:0] SETTLE_TIMEOUT = 8'd255;   // 10.2 us of arm_ack_s stuck high -> settle_rst
    localparam [3:0] SETTLE_RST_LEN = 4'd7;     // settle_rst held 8 clk25 cycles (320 ns)

    assign dump_busy  = (state == S_DUMP_WAIT) || (state == S_DUMP_OUT);
    assign dump_valid = (state == S_DUMP_OUT);
    assign dump_data  = buf_rdata;

    // capture data path mux: FIFO pop or internal packer byte
    wire         ext_byte_now = (state == S_RUN_EXT) & ~fifo_empty;
    wire         int_byte_now = (state == S_RUN_INT) & int_byte_valid;
    // pop when a word is consumed into BRAM, or when draining in S_SETTLE
    assign fifo_rd_en = ext_byte_now | ((state == S_SETTLE) & ~settle_rst & ~fifo_empty);

    always @(posedge clk25) begin
        if (!rst_n) begin
            state          <= S_IDLE;
            arm            <= 1'b0;
            pat_int_run    <= 1'b0;
            n_bytes_l      <= {AW{1'b0}};
            sel_pat_l      <= 1'b0;
            use_int_l      <= 1'b0;
            settle_cnt     <= 8'd0;
            settle_rst     <= 1'b0;
            rst_cnt        <= 4'd0;
            ok_cnt         <= 4'd0;
            tail_cnt       <= 4'd0;
            wr_count       <= {AW{1'b0}};
            dump_len       <= {AW{1'b0}};
            dump_idx       <= {AW{1'b0}};
            busy           <= 1'b0;
            done           <= 1'b0;
            drop_count     <= 32'd0;
            bytes_captured <= 32'd0;
            buf_we         <= 1'b0;
            buf_waddr      <= {AW{1'b0}};
            buf_wdata      <= 8'd0;
        end else begin
            buf_we     <= 1'b0;

            if (start) begin
                // (re)start: abort anything in progress
                state       <= S_SETTLE;
                arm         <= 1'b0;
                pat_int_run <= 1'b0;
                n_bytes_l   <= len_bytes;
                sel_pat_l   <= source_sel;
                use_int_l   <= source_sel & ~clkout_present;
                settle_cnt  <= 8'd0;
                ok_cnt      <= 4'd0;
                tail_cnt    <= 4'd0;
                wr_count    <= {AW{1'b0}};
                busy        <= 1'b1;
                done        <= 1'b0;
            end else begin
                case (state)
                S_IDLE: begin
                    if (dump_start && dump_len != {AW{1'b0}}) begin
                        dump_idx <= {AW{1'b0}};
                        state    <= S_DUMP_WAIT;
                    end
                end

                S_SETTLE: begin
                    // Make sure the clk_adc side has seen arm=0 (its packer is
                    // stopped) and flush any leftovers before re-arming.  If
                    // arm_ack_s stays high for SETTLE_TIMEOUT cycles the
                    // clk_adc domain is frozen with arm_s = 1 (CLKOUT stopped
                    // mid-capture): pulse settle_rst into it (see header).
                    // Never proceed on a timeout alone -- only once the
                    // clk_adc side provably shows arm_s = 0 (ok_cnt >= 8).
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
                        // (fifo_rd_en drains the FIFO combinationally while here)
                        if (fifo_empty && ok_cnt >= 4'd8) begin
                            if (use_int_l) begin
                                pat_int_run <= 1'b1;
                                state       <= S_RUN_INT;
                            end else begin
                                arm   <= 1'b1;
                                state <= S_RUN_EXT;
                            end
                        end
                    end
                end

                S_RUN_EXT: begin
                    if (ext_byte_now) begin          // fifo_rd_en pops this word now
                        buf_we     <= 1'b1;
                        buf_waddr  <= wr_count;
                        buf_wdata  <= fifo_rdata;
                        wr_count   <= wr_count + 1'b1;
                        tail_cnt   <= 4'd0;
                        if (wr_count + 1'b1 == n_bytes_l) begin
                            arm            <= 1'b0;
                            bytes_captured <= wr_count + 1'b1;
                            dump_len       <= wr_count + 1'b1;
                            busy           <= 1'b0;
                            done           <= 1'b1;
                            state          <= S_IDLE;
                        end
                    end else if (wr_done_s) begin
                        // Writer finished but we have fewer bytes than
                        // expected: words were dropped on FIFO overflow.
                        // Wait long enough for a last write's pointer to
                        // cross, then finish short.
                        if (tail_cnt != 4'd15)
                            tail_cnt <= tail_cnt + 4'd1;
                        if (tail_cnt >= 4'd8) begin
                            arm            <= 1'b0;
                            bytes_captured <= wr_count;
                            dump_len       <= wr_count;
                            busy           <= 1'b0;
                            done           <= 1'b1;
                            state          <= S_IDLE;
                        end
                    end
                    // no clk_adc: stays here until the host restarts
                end

                S_RUN_INT: begin
                    if (int_byte_now) begin
                        buf_we    <= 1'b1;
                        buf_waddr <= wr_count;
                        buf_wdata <= int_byte;
                        wr_count  <= wr_count + 1'b1;
                        if (wr_count + 1'b1 == n_bytes_l) begin
                            pat_int_run    <= 1'b0;
                            bytes_captured <= wr_count + 1'b1;
                            dump_len       <= wr_count + 1'b1;
                            busy           <= 1'b0;
                            done           <= 1'b1;
                            state          <= S_IDLE;
                        end
                    end
                end

                S_DUMP_WAIT: begin
                    state <= S_DUMP_OUT;       // buf_rdata valid next cycle
                end

                S_DUMP_OUT: begin
                    if (dump_ready) begin
                        if (dump_idx + 1'b1 == dump_len) begin
                            state <= S_IDLE;
                        end else begin
                            dump_idx <= dump_idx + 1'b1;
                            state    <= S_DUMP_WAIT;
                        end
                    end
                end

                default: state <= S_IDLE;
                endcase
            end

            // drop counter: safe to read once the clk_adc packer reports done
            // (it is frozen then); also fold in after any completed capture.
            if (wr_done_s)
                drop_count <= adc_drops;
        end
    end

endmodule


// ---------------------------------------------------------------------------
// adc_nibble_packer -- pairs 4-bit samples into bytes and counts them.
//   run=0   : held idle, counters cleared, done cleared
//   run=1   : on each strobe take a sample; even samples go to bits[3:0],
//             odd samples to bits[7:4]; emit byte_valid for one cycle per
//             pair; after n_bytes bytes set done and stop.
//   n_bytes must be stable while run=1 (it is latched by the parent before
//   run rises).
// ---------------------------------------------------------------------------
module adc_nibble_packer #(
    parameter CNT_BITS = 17
) (
    input  wire                clk,
    input  wire                run,
    input  wire [CNT_BITS-1:0] n_bytes,
    input  wire [3:0]          samp,
    input  wire                strobe,
    output reg                 byte_valid,
    output reg  [7:0]          byte_out,
    output reg                 done
);
    reg                phase = 1'b0;   // 0 = waiting for the even sample
    reg [3:0]          lo    = 4'd0;
    reg [CNT_BITS-1:0] cnt   = {CNT_BITS{1'b0}};

    initial begin
        byte_valid = 1'b0;
        byte_out   = 8'd0;
        done       = 1'b0;
    end

    always @(posedge clk) begin
        byte_valid <= 1'b0;
        if (!run) begin
            phase <= 1'b0;
            cnt   <= {CNT_BITS{1'b0}};
            done  <= 1'b0;
        end else if (!done && strobe) begin
            if (!phase) begin
                lo    <= samp;
                phase <= 1'b1;
            end else begin
                byte_out   <= {samp, lo};
                byte_valid <= 1'b1;
                phase      <= 1'b0;
                cnt        <= cnt + 1'b1;
                if (cnt + 1'b1 == n_bytes)
                    done <= 1'b1;
            end
        end
    end

endmodule

`default_nettype wire
