// max2769b_spi.v -- MAX2769B 3-wire configuration master (write-only).
//
// Shifts the eight register frames from max2769b_regs.vh (GENERATED from glonass/max2769b.py,
// never hand-edited) into the MAX2769B, in write order CONF1, CONF2, PLLCONF, DIV, FDIV, CONF3,
// STRM, CLK: every functional register; TEST1 / TEST2 are never written (FIRMWARE_REQUIRED FW-10).
//
// Protocol, all from the MAX2769B datasheet, 19-5875 Rev 2:
//   * p.17 "Serial Interface, Address, and Bit Assignments": "A 32-bit word, with the MSB
//     (D27) being sent first, is clocked into a serial shift register when the chip-select
//     signal is asserted low."  Figure 5 (p.18): SDATA order DATA MSB..LSB then ADDR MSB..LSB,
//     i.e. frame[31:0] = {D27..D0, A3..A0}, bit 31 first.
//   * Pin 9 SCLK (p.11): "Active when CS is low. Data is clocked in on the rising edge of the
//     SCLK."  -> SDATA is set while SCLK is low and held through the rising edge.
//   * Pin 10 CS (p.12): "Set CS low to allow serial data to shift in. Set CS high when the
//     loading action is completed."  -> CS_N low for exactly 32 SCLK rising edges per frame.
//   * Table 4 (p.18) typical timing: tCSS 10 ns (CS fall -> first SCLK rise), tDS 10 ns,
//     tDH 10 ns, tCH 25 ns, tCL 25 ns, tCSH 10 ns (last SCLK rise -> CS rise), tCSW 1 clock
//     (CS high between frames).  Figure 5 draws SCLK low when CS falls (tCSS is measured to the
//     FIRST RISING edge), so SCLK idles low here.  The datasheet does not state a maximum
//     inter-frame gap or a minimum SCLK frequency, so a long gap is safe.
//
// What this module does with those numbers (CLK_HZ = 25 MHz, SCLK_HZ = 1 MHz):
//   HALF_CYCLES = ceil(25e6 / 2e6) = 13 clk25 cycles = 520 ns per SCLK half period, so SCLK
//   runs at 25e6/26 = 961.5 kHz (never ABOVE SCLK_HZ).  SDATA changes at the SCLK falling
//   edge, giving tDS = tDH = 520 ns.  CS_N falls 520 ns before the first rising edge (tCSS) and
//   rises 1040 ns after the last rising edge (tCSH).  CS_N stays high >= GAP_US (2 us, i.e.
//   about two SCLK periods) between frames (tCSW).  Every margin is > 20x the Table 4 value.
//
// Control:
//   start        rising-edge sensitive.  A rising edge while idle starts the 8-frame sequence;
//                a rising edge while busy is remembered and runs one more sequence afterwards.
//                A level held high produces exactly one sequence.
//   auto-start   AUTOSTART_CYCLES after rst_n is released (default AUTOSTART_MS = 10 ms) one
//                sequence runs on its own, so the RF module is configured on power-up with no
//                host attached.  Set AUTOSTART_CYCLES = 0 to disable.  Simulations override
//                AUTOSTART_CYCLES to something small.
//   busy         high from the accepted start until CS_N has been high for the final gap.
//   done         sticky: set when a sequence completes, cleared when the next one starts.
//   writes_done  number of completed 32-bit frames since reset (8 per sequence).  Register
//                map 0x0D SPI_WRITES_DONE.
//   word_*       the first five 28-bit words (CONF1 .. FDIV) as programmed (constants from the ROM)
//                for register map 0x08..0x0C readback; CONF3, STRM and CLK are written, not read back.
//
// Reset / power-up: spi_cs_n is initialised to 1 and driven to 1 by the synchronous reset, so
// it is high from the first clock after configuration.  (Before configuration the ECP5 pin is
// a weak pull-down -- HW-8; nothing gateware can do about that.)  SCLK and SDATA idle low.
//
// Plain Verilog-2005.  `include needs the directory of max2769b_regs.vh on the include path
// (e.g. iverilog/yosys -I gateware/rtl).

`timescale 1ns / 1ps
`default_nettype none

module max2769b_spi #(
    parameter integer CLK_HZ           = 25_000_000,  // clk25 frequency
    parameter integer SCLK_HZ          = 1_000_000,   // SCLK upper bound; actual = CLK_HZ/(2*HALF_CYCLES)
    parameter integer AUTOSTART_MS     = 10,          // delay from reset release to the automatic sequence
    parameter integer GAP_US           = 2,           // minimum CS_N-high time between frames
    parameter integer AUTOSTART_CYCLES = AUTOSTART_MS * (CLK_HZ / 1000)  // 0 disables auto-start
) (
    input  wire        clk25,
    input  wire        rst_n,        // synchronous, active-low
    input  wire        start,        // rising-edge sensitive
    output reg         busy,
    output reg         done,
    output reg         spi_cs_n,     // idles HIGH
    output reg         spi_sclk,     // idles LOW; slave latches SDATA on the rising edge
    output reg         spi_sdata,
    output wire [27:0] word_conf1,   // register map 0x08
    output wire [27:0] word_conf2,   // 0x09
    output wire [27:0] word_pllconf, // 0x0A
    output wire [27:0] word_div,     // 0x0B
    output wire [27:0] word_fdiv,    // 0x0C
    output reg  [31:0] writes_done   // 0x0D: completed frames since reset
);

    `include "max2769b_regs.vh"

    // ------------------------------------------------------------------
    // Timing constants (rounded UP so no requirement is ever undershot)
    // ------------------------------------------------------------------
    localparam integer HALF_CYCLES = (CLK_HZ + 2 * SCLK_HZ - 1) / (2 * SCLK_HZ);   // 13 @ 25 MHz / 1 MHz
    localparam integer GAP_CYCLES  = (GAP_US * CLK_HZ + 999_999) / 1_000_000;     // 50 @ 2 us
    localparam integer TIMER_MAX   = (HALF_CYCLES > GAP_CYCLES) ? HALF_CYCLES : GAP_CYCLES;
    localparam integer TIMER_W     = $clog2(TIMER_MAX + 1);
    localparam integer IDX_W       = $clog2(MAX2769B_NUM_WRITES + 1);
    localparam integer AUTO_W      = (AUTOSTART_CYCLES > 0) ? $clog2(AUTOSTART_CYCLES + 1) : 1;

    // ------------------------------------------------------------------
    // Readback of the programmed words (constants from the generated ROM)
    // ------------------------------------------------------------------
    assign word_conf1   = MAX2769B_CONF1;
    assign word_conf2   = MAX2769B_CONF2;
    assign word_pllconf = MAX2769B_PLLCONF;
    assign word_div     = MAX2769B_DIV;
    assign word_fdiv    = MAX2769B_FDIV;

    // ------------------------------------------------------------------
    // State
    // ------------------------------------------------------------------
    localparam [2:0] S_IDLE = 3'd0,  // CS_N high, SCLK low, waiting for a request
                     S_LOAD = 3'd1,  // load the frame, drop CS_N, present bit 31
                     S_LOW  = 3'd2,  // SCLK low half: SDATA valid, then raise SCLK (slave latches)
                     S_HIGH = 3'd3,  // SCLK high half: then lower SCLK and advance SDATA
                     S_CSH  = 3'd4,  // tCSH hold after the last rising edge, then raise CS_N
                     S_GAP  = 3'd5;  // CS_N high for GAP_CYCLES, then next frame or idle

    reg [2:0]         state;
    reg [TIMER_W-1:0] timer;
    reg [4:0]         bit_cnt;       // bits remaining after the current one (31 .. 0)
    reg [31:0]        shreg;         // bit 31 is on the wire
    reg [IDX_W-1:0]   idx;           // frame index, 0 .. MAX2769B_NUM_WRITES-1
    reg               start_d;       // previous start, for rising-edge detection
    reg               start_pending; // a start arrived while busy
    reg [AUTO_W-1:0]  auto_cnt;
    reg               auto_fired;

    wire start_edge = start & ~start_d;
    wire auto_fire  = (AUTOSTART_CYCLES != 0) && !auto_fired && (auto_cnt == AUTOSTART_CYCLES);

    // Frame idx, taken from the concatenated ROM (write 0 in the most significant 32 bits).
    wire [31:0] cur_frame = MAX2769B_FRAMES[(MAX2769B_NUM_WRITES - 1 - idx) * 32 +: 32];

    // Power-up values (yosys maps these to FF init attributes; they match the reset values).
    initial begin
        state         = S_IDLE;
        spi_cs_n      = 1'b1;
        spi_sclk      = 1'b0;
        spi_sdata     = 1'b0;
        busy          = 1'b0;
        done          = 1'b0;
        timer         = {TIMER_W{1'b0}};
        bit_cnt       = 5'd0;
        shreg         = 32'd0;
        idx           = {IDX_W{1'b0}};
        start_d       = 1'b0;
        start_pending = 1'b0;
        auto_cnt      = {AUTO_W{1'b0}};
        auto_fired    = 1'b0;
        writes_done   = 32'd0;
    end

    always @(posedge clk25) begin
        if (!rst_n) begin
            state         <= S_IDLE;
            spi_cs_n      <= 1'b1;
            spi_sclk      <= 1'b0;
            spi_sdata     <= 1'b0;
            busy          <= 1'b0;
            done          <= 1'b0;
            timer         <= {TIMER_W{1'b0}};
            bit_cnt       <= 5'd0;
            shreg         <= 32'd0;
            idx           <= {IDX_W{1'b0}};
            start_d       <= 1'b0;
            start_pending <= 1'b0;
            auto_cnt      <= {AUTO_W{1'b0}};
            auto_fired    <= 1'b0;
            writes_done   <= 32'd0;
        end else begin
            start_d <= start;

            // One-shot auto-start timer.
            if (!auto_fired) begin
                if (auto_cnt == AUTOSTART_CYCLES)
                    auto_fired <= 1'b1;
                else
                    auto_cnt <= auto_cnt + 1'b1;
            end

            // A request that arrives mid-sequence is not lost.
            if (start_edge && state != S_IDLE)
                start_pending <= 1'b1;

            case (state)
                S_IDLE: begin
                    spi_cs_n  <= 1'b1;
                    spi_sclk  <= 1'b0;
                    spi_sdata <= 1'b0;
                    if (start_edge || start_pending || auto_fire) begin
                        start_pending <= 1'b0;
                        busy          <= 1'b1;
                        done          <= 1'b0;
                        idx           <= {IDX_W{1'b0}};
                        state         <= S_LOAD;
                    end
                end

                S_LOAD: begin
                    // CS_N falls and D27 appears together; the S_LOW wait gives tCSS and tDS.
                    shreg     <= cur_frame;
                    bit_cnt   <= 5'd31;
                    spi_cs_n  <= 1'b0;
                    spi_sclk  <= 1'b0;
                    spi_sdata <= cur_frame[31];
                    timer     <= HALF_CYCLES - 1;
                    state     <= S_LOW;
                end

                S_LOW: begin
                    if (timer == 0) begin
                        spi_sclk <= 1'b1;               // slave latches SDATA here
                        timer    <= HALF_CYCLES - 1;
                        state    <= S_HIGH;
                    end else begin
                        timer <= timer - 1'b1;
                    end
                end

                S_HIGH: begin
                    if (timer == 0) begin
                        spi_sclk <= 1'b0;
                        timer    <= HALF_CYCLES - 1;
                        if (bit_cnt == 0) begin
                            state <= S_CSH;             // A0 has been latched; hold before CS_N rises
                        end else begin
                            shreg     <= {shreg[30:0], 1'b0};
                            spi_sdata <= shreg[30];     // next bit, changed at the falling edge (tDH)
                            bit_cnt   <= bit_cnt - 1'b1;
                            state     <= S_LOW;
                        end
                    end else begin
                        timer <= timer - 1'b1;
                    end
                end

                S_CSH: begin
                    if (timer == 0) begin
                        spi_cs_n    <= 1'b1;            // "Set CS high when the loading action is completed"
                        spi_sdata   <= 1'b0;
                        writes_done <= writes_done + 32'd1;
                        timer       <= GAP_CYCLES - 1;
                        state       <= S_GAP;
                    end else begin
                        timer <= timer - 1'b1;
                    end
                end

                S_GAP: begin
                    if (timer == 0) begin
                        if (idx == MAX2769B_NUM_WRITES - 1) begin
                            busy  <= 1'b0;
                            done  <= 1'b1;
                            state <= S_IDLE;
                        end else begin
                            idx   <= idx + 1'b1;
                            state <= S_LOAD;
                        end
                    end else begin
                        timer <= timer - 1'b1;
                    end
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule

`default_nettype wire
