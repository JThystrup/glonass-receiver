// clk_counter.v -- measures the frequency of clk_adc (the MAX2769B CLKOUT_19M2
// input on J1 pin 4) against the system clock (port clk25; 48 MHz in the SoC).
//
// Plain Verilog-2005.  It answers "does the RF module's clock run, and at 19.2 MHz?"
// without a scope: the firmware reads the result (the clkmon registers of the
// SoC, gateware/litex/cores/glonass.py).
//
// Method
//   * A free-running 32-bit counter increments on every clk_adc rising edge
//     (clk_adc domain, no reset needed -- it is only ever used differentially).
//   * Every GATE_CYCLES clk25 cycles (25,000,000 = 1.000 s) the clk25 side
//     toggles `req`.  The clk_adc side, seeing the synchronised toggle, latches
//     the counter into `adc_snap` and one clk_adc cycle LATER toggles `adc_ack`
//     (data-stable-before-flag; the 2-FF ack synchroniser adds >= 2 clk25
//     cycles more margin before the value is read).
//   * At the next gate tick the clk25 side reads adc_snap and outputs
//     freq_hz = adc_snap - previous adc_snap.  With the default gate that is
//     the frequency in Hz.  The snapshot instant jitters by < 1 clk_adc period
//     between gates, so the count error is <= +/-1 count on top of the 25 MHz
//     oscillator's own tolerance (+/-50 ppm -> +/-960 Hz at 19.2 MHz, dominant).
//   * present = (measurement valid) && (freq > PRESENT_MIN).  If clk_adc is
//     absent the ack never comes back, the measurement is flagged invalid and
//     freq_hz reads 0 / present 0.  After the clock (re)appears, present takes
//     2..3 gates to assert (one to get an ack, one to have a previous snapshot).
//   * Nothing here hangs without clk_adc: all clk25-side state advances on the
//     gate counter alone.
//
// Ports
//   clk25, rst_n : system clock and synchronous active-low reset (top's rule)
//   clk_adc      : the clock being measured (may be absent / stopped)
//   freq_hz      : counts per gate (= Hz for GATE_CYCLES = 25e6), 0 if invalid
//   present      : freq_hz valid and > PRESENT_MIN  (STATUS bit0 clkout_present)
//   tick_1s      : one-cycle pulse per gate (handy for the UPTIME_S register)
//
// Datasheet: MAX2769B 19-5875 Rev 2, p.4 "TCXO INPUT BUFFER/OUTPUT CLOCK
// BUFFER": output clock frequency range 8..32 MHz, so anything a healthy
// module can produce is well above PRESENT_MIN = 1 MHz.  p.14 "Crystal
// Oscillator": REFDIV picks CLKOUT = fXTAL, /2, /4 or x2 -- our PLLCONF keeps
// the POR value 11 = fXTAL, i.e. 19.2 MHz (glonass/max2769b.py REFDIV_XTAL).

`timescale 1ns/1ps
`default_nettype none

module clk_counter #(
    parameter GATE_CYCLES = 25000000,   // clk25 cycles per gate; 1 s at 25 MHz
    parameter PRESENT_MIN = 1000000     // counts per gate above which present=1
) (
    input  wire        clk25,
    input  wire        rst_n,
    input  wire        clk_adc,
    output reg  [31:0] freq_hz,
    output reg         present,
    output reg         tick_1s
);
    // ------------------------------------------------------------ clk_adc side
    reg [31:0] adc_count  = 32'd0;
    reg [31:0] adc_snap   = 32'd0;
    reg        adc_ack    = 1'b0;
    reg        snap_armed = 1'b0;
    reg [1:0]  req_sync   = 2'b00;
    reg        req        = 1'b0;      // clk25 domain, declared here for the sync

    always @(posedge clk_adc) begin
        adc_count <= adc_count + 32'd1;
        req_sync  <= {req_sync[0], req};
        if (req_sync[1] != adc_ack) begin
            if (!snap_armed) begin
                adc_snap   <= adc_count;   // cycle 1: take the snapshot
                snap_armed <= 1'b1;
            end else begin
                adc_ack    <= req_sync[1]; // cycle 2: flag it (data already stable)
                snap_armed <= 1'b0;
            end
        end
    end

    // -------------------------------------------------------------- clk25 side
    reg [1:0]  ack_sync;
    reg        ack_d;
    reg        got_ack;                  // an ack toggle arrived since the last req
    reg        have_prev;                // previous gate produced a valid snapshot
    reg [31:0] prev_snap;
    reg [31:0] gate_cnt;

    wire        gate_end = (gate_cnt == GATE_CYCLES - 1);
    wire [31:0] delta    = adc_snap - prev_snap;
    wire        meas_ok  = got_ack & have_prev;

    always @(posedge clk25) begin
        if (!rst_n) begin
            req       <= 1'b0;
            ack_sync  <= 2'b00;
            ack_d     <= 1'b0;
            got_ack   <= 1'b0;
            have_prev <= 1'b0;
            prev_snap <= 32'd0;
            gate_cnt  <= 32'd0;
            freq_hz   <= 32'd0;
            present   <= 1'b0;
            tick_1s   <= 1'b0;
        end else begin
            ack_sync <= {ack_sync[0], adc_ack};
            ack_d    <= ack_sync[1];
            tick_1s  <= 1'b0;

            if (gate_end) begin
                gate_cnt  <= 32'd0;
                tick_1s   <= 1'b1;
                req       <= ~req;                 // ask for the next snapshot
                freq_hz   <= meas_ok ? delta : 32'd0;
                present   <= meas_ok & (delta > PRESENT_MIN);
                prev_snap <= adc_snap;
                have_prev <= got_ack;
                got_ack   <= 1'b0;
            end else begin
                gate_cnt <= gate_cnt + 32'd1;
                if (ack_sync[1] != ack_d)
                    got_ack <= 1'b1;
            end
        end
    end

endmodule

`default_nettype wire
