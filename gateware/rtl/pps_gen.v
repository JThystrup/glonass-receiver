// pps_gen.v -- the PPS output: a pulse whose edge falls on a chosen sample index (interface v1.1).
//
// Plain Verilog-2005.  The LiteX wrapper (the CSRs) and the firmware-facing description are
// gateware/litex/cores/pps.py; this file is the logic.  Two clock domains:
//
//   clk    system clock, the CSR side.  target / width / period are latched at the arm strobe and
//          handed to the sample side through a toggle handshake; ARMED / LATE / FIRED / last come
//          back as ONE snapshot through a second handshake that runs all the time (it is also the
//          RUNNING heartbeat).
//   sclk   the sample clock.  Live SoCs: CLKOUT_19M2 itself, with s_valid / s_index = sample_hub.v
//          wr_valid / wr_index (a sample is written into the hub's live FIFO on this rising edge,
//          and its index = the hub count = corr_top's g of that sample) and s_tick = 1 (one sample
//          per CLKOUT period).  Harness SoCs: the system clock, with s_valid / s_index = the hub's
//          out_valid / out_index and s_tick = out_valid.
//
// The edge.  On the sclk RISING edge at which the sample with index target (mod 2^48) arrives
// (s_valid with s_index == target) the pin's IO register (OFS1P3DX, in the pad) loads the pulse:
// the pin goes high (low with INVERT) one IO-register clock-to-out after that edge and stays there
// for `width` sample periods (s_ticks), i.e. it returns on the edge of sample target + width (live:
// width CLKOUT periods later).  width = 0: no pulse (the event still counts).  An edge during a
// pulse restarts the width.  OUTPUT_EN = 0 holds the pin low: the IO register's asynchronous clear,
// so also with sclk stopped; the events still happen.
//
// arm.  Latches target / width / period (the values at the strobe) and arms.  Where the arm lands
// on the sample side, the target is in the future iff (target - s_index) mod 2^48 lies in
// [1, 2^47) -- s_index there is the index of the sample arriving on that edge (if s_valid) or of
// the next one -- else LATE is set (sticky until the next arm), ARMED clears and nothing fires.
// Only target mod 2^48 matters.  An arm before the edge replaces the pending target; an arm that
// lands on the very edge of the pending target lets that edge happen and then takes over.
// period != 0: after each edge the target moves on by period samples (mod 2^48), still armed.
//
// Status (sys).  ARMED, LATE, FIRED (edges produced, 24 bits, wrapping) and last (index of the last
// edge produced) are one snapshot of the sample side, consistent with each other and at most
// ~0.5 us old.  From an arm strobe until a snapshot reflects it, ARMED reads 1 and LATE 0.
// RUNNING: a snapshot arrived within the last HB_TIMEOUT sys cycles (~1 us), i.e. sclk runs.
// Without sclk the sample side stands still: no edge, no count, the pin keeps its level (low with
// OUTPUT_EN = 0), and an arm waits (ARMED 1) until sclk returns.
`timescale 1ns/1ps
`default_nettype none

module pps_gen #(
    parameter HB_TIMEOUT = 48        // sys cycles without a snapshot -> RUNNING = 0 (48 = 1 us at 48 MHz), < 256
) (
    input  wire        clk,          // system clock
    input  wire        rst,          // synchronous active high (also asynchronously resets the sample side)
    // CSR side (clk)
    input  wire [47:0] target,
    input  wire [31:0] width,
    input  wire [31:0] period,
    input  wire        out_en,
    input  wire        invert,
    input  wire        arm,          // one-cycle strobe
    output wire        st_armed,
    output wire        st_late,
    output wire        st_running,
    output wire [23:0] st_fired,
    output wire [47:0] st_last,
    // sample side (sclk)
    input  wire        sclk,
    input  wire        s_valid,
    input  wire [47:0] s_index,
    input  wire        s_tick,
    // the pad
    output wire        pin
);
    localparam [7:0] HB_MAX = HB_TIMEOUT;     // integer copy (an instance may pass a narrow literal)

    // ---------------------------------------------------------------- system side
    reg [47:0] p_target = 48'd0;              // latched at the arm strobe
    reg [31:0] p_width = 32'd0, p_period = 32'd0;
    reg        p_pend = 1'b0;                 // latched, not handed over yet
    reg [47:0] h_target = 48'd0;              // handed over: stable until the sample side took it
    reg [31:0] h_width = 32'd0, h_period = 32'd0;
    reg        cmd_tog = 1'b0;                // toggles when h_* hold a new command
    reg        req_tog = 1'b1;                // snapshot request (toggle)
    reg [1:0]  ack_sy = 2'b00;                // the sample side's answer, synchronised
    reg [7:0]  hb = HB_MAX;               // sys cycles since the last snapshot (saturating)
    reg        r_armed = 1'b0, r_late = 1'b0, r_cmd = 1'b0;
    reg [23:0] r_fired = 24'd0;
    reg [47:0] r_last = 48'd0;
    reg        en_q = 1'b0;                   // OUTPUT_EN, registered: also the pad's asynchronous clear

    // sample-side registers the system side reads (declared here for the snapshot)
    reg        ack_tog = 1'b0;
    reg        sn_armed = 1'b0, sn_late = 1'b0, sn_cmd = 1'b0;
    reg [23:0] sn_fired = 24'd0;
    reg [47:0] sn_last = 48'd0;

    wire busy = (r_cmd != cmd_tog);           // the last snapshot does not show h_* taken yet
    wire xfer = p_pend & ~busy & ~arm;        // hand the latched command over
    wire inflight = p_pend | busy;

    always @(posedge clk) begin
        if (rst) begin
            p_pend <= 1'b0; cmd_tog <= 1'b0; req_tog <= 1'b1; ack_sy <= 2'b00; hb <= HB_MAX;
            r_armed <= 1'b0; r_late <= 1'b0; r_cmd <= 1'b0; r_fired <= 24'd0; r_last <= 48'd0; en_q <= 1'b0;
        end else begin
            en_q <= out_en;
            if (arm)       p_pend <= 1'b1;
            else if (xfer) begin p_pend <= 1'b0; cmd_tog <= ~cmd_tog; end
            ack_sy <= {ack_sy[0], ack_tog};
            if (ack_sy[1] == req_tog) begin
                // the current request is answered: the snapshot is stable, take it and ask again
                r_armed <= sn_armed; r_late <= sn_late; r_cmd <= sn_cmd; r_fired <= sn_fired; r_last <= sn_last;
                req_tog <= ~req_tog; hb <= 8'd0;
            end else if (hb != HB_MAX) begin
                hb <= hb + 8'd1;
            end
        end
    end
    always @(posedge clk) begin               // data: load enables only
        if (arm) begin p_target <= target; p_width <= width; p_period <= period; end
        if (xfer) begin h_target <= p_target; h_width <= p_width; h_period <= p_period; end
    end

    assign st_armed   = r_armed | inflight;
    assign st_late    = r_late & ~inflight;
    assign st_running = (hb != HB_MAX);
    assign st_fired   = r_fired;
    assign st_last    = r_last;

    // ---------------------------------------------------------------- sample side
    reg [1:0] srst_q = 2'b00;                 // reset: asserted with rst, released on sclk
    always @(posedge sclk or posedge rst) begin
        if (rst) srst_q <= 2'b00;
        else     srst_q <= {srst_q[0], 1'b1};
    end
    wire srst_n = srst_q[1];

    reg [1:0]  cmd_s = 2'b00, req_s = 2'b00, en_s = 2'b00, inv_s = 2'b00;   // synchronisers
    reg        cmd_seen = 1'b0;
    reg        armed = 1'b0, late = 1'b0, hi = 1'b0;
    reg [23:0] fired = 24'd0;
    reg [47:0] t_target = 48'd0;              // the armed command
    reg [31:0] t_width = 32'd0, t_period = 32'd0;
    reg [31:0] w_cur = 32'd0, wcnt = 32'd0;   // width of the running pulse, sample periods so far
    reg [47:0] last_r = 48'd0;

    wire        cmd_new = cmd_s[1] ^ cmd_seen;
    wire [47:0] d       = h_target - s_index;          // the future test, modulo 2^48
    wire        future  = (d != 48'd0) & ~d[47];        // (target - count) mod 2^48 in [1, 2^47)
    wire        hit     = armed & s_valid & (s_index == t_target);
    wire        w_done  = hi & s_tick & (wcnt == w_cur);
    wire        hi_nx   = hit ? (t_width != 32'd0) : (hi & ~w_done);
    wire        snap    = req_s[1] ^ ack_tog;

    always @(posedge sclk or negedge srst_n) begin
        if (!srst_n) begin
            cmd_s <= 2'b00; req_s <= 2'b00; en_s <= 2'b00; inv_s <= 2'b00;
            cmd_seen <= 1'b0; ack_tog <= 1'b0; armed <= 1'b0; late <= 1'b0; hi <= 1'b0; fired <= 24'd0;
        end else begin
            cmd_s <= {cmd_s[0], cmd_tog};
            req_s <= {req_s[0], req_tog};
            en_s  <= {en_s[0], en_q};
            inv_s <= {inv_s[0], invert};
            hi <= hi_nx;
            if (hit) begin
                fired <= fired + 24'd1;
                if (t_period == 32'd0) armed <= 1'b0;
            end
            if (cmd_new) begin                // after the hit: a new command takes over
                cmd_seen <= cmd_s[1];
                armed <= future;
                late  <= ~future;
            end
            if (snap) ack_tog <= req_s[1];
        end
    end
    always @(posedge sclk) begin              // data: load enables only
        if (hit) begin
            last_r <= t_target;
            w_cur <= t_width;
            t_target <= t_target + {16'd0, t_period};
        end
        if (cmd_new) begin t_target <= h_target; t_width <= h_width; t_period <= h_period; end
        if (hit)              wcnt <= 32'd1;
        else if (hi & s_tick) wcnt <= wcnt + 32'd1;
        if (snap) begin
            sn_armed <= armed; sn_late <= late; sn_cmd <= cmd_seen; sn_fired <= fired; sn_last <= last_r;
        end
    end

    // the pad: IO register on sclk; OUTPUT_EN = 0 clears it asynchronously (en_s lags en_q, so the
    // clear is released while D is still 0: no transition on the releasing edge)
    wire pin_d = en_s[1] & (hi_nx ^ inv_s[1]);
    OFS1P3DX #(.GSR("ENABLED")) u_pin (.SCLK(sclk), .SP(1'b1), .CD(~en_q), .D(pin_d), .Q(pin));
endmodule

`default_nettype wire
