// max2769b_wdog.v -- the carrier's MAX2769B configuration master with a CLKOUT watchdog, clocked by
// the FPGA's own oscillator.
//
// Why: the carrier has no oscillator.  Its sys PLL, the CPU and the STM32's HSE all run from the
// RF module's CLKOUT_19M2.  A power-up that leaves the MAX2769B without CLKOUT (seen on the first
// carrier after a host-side power-off that back-feeds +3V3_DIG to 1.3 - 2.4 V: DONE on, DS1 dark,
// STM32 on HSI16, only ~1 power-up in 3 comes back) therefore stops a configuration master on the
// sys clock (max2769b_spi.v alone) together with everything else that could repair it.  This
// block runs on a gated copy of the ECP5's OSCG instead (clk_osc, ~2.42 MHz, +-15 %), watches
// CLKOUT and, when CLKOUT has been missing for DEAD (~0.43 s), writes the chip's configuration
// again, with a back-off between attempts, until CLKOUT returns.
//
// What can restart CLKOUT, from the MAX2769B datasheet, 19-5875 Rev 2:
//   * CLKOUT is the reference "clock buffer" output, PLLCONF D24 REFOUTEN "Clock buffer enable",
//     POR 1 (Table 10, p.21), at the XTAL frequency (REFDIV D22:D21 = 11).
//   * CONF1 D27 CHIPEN "Set 1 to enable the device and 0 to disable the entire device except the
//     serial bus"; CONF1 D26 IDLE "Set 1 to put the chip in the idle mode" (Table 7, p.19).
//   * The serial bus keeps working with CHIPEN = 0 and is clocked by SCLK / CS alone (pins 9, 10;
//     p.17), so it can be written while CLKOUT is dead.
//   * There is no software reset: "power-on reset circuitry ... ensure[s] that register settings
//     are loaded upon power-up" (p.17) -- from VCC only; SHDN (pin 7) and IDLE (pin 24) are tied
//     high on the RF module, not wired to the FPGA.
// So a corrupted CONF1 (CHIPEN = 0, IDLE = 1) or PLLCONF (REFOUTEN = 0, REFDIV) is fixed by the
// plain eight-frame sequence, and the closest thing to a restart the datasheet offers is a CHIPEN
// cycle: CONF1 with CHIPEN = 0, a pause, then the eight frames (CONF1 first, CHIPEN = 1).  Attempts
// alternate: odd attempts (1, 3, ...) send the plain sequence, even attempts (2, 4, ...) the CHIPEN
// cycle, and `last_attempts` records which one brought CLKOUT back (odd: the registers were lost;
// even: the chip needed the off/on).  TEST1 / TEST2 are never written (FIRMWARE_REQUIRED.md FW-10).
// Nothing here helps if the RF module's TCXO or LDO is the part that did not start.
//
// Sequencer (osc domain), time constants in osc cycles at 2.42 MHz nominal:
//   after configuration  CLKOUT present for 2^FIRST_OK_LOG2 (13.5 ms) -> the power-up sequence (the
//                        plain eight frames: what the sys-domain master's AUTOSTART did 10 ms after
//                        the PLL's first lock) -> monitor;
//                        CLKOUT absent for 2^DEAD_LOG2 (0.43 s) -> attempt 1
//   monitor              CLKOUT absent for 2^DEAD_LOG2 -> attempt 1
//   attempt n            restarts += 1; (n even: CHIPEN = 0 frame, hold 2^OFF_LOG2 = 13.5 ms); the
//                        eight frames; then wait up to 2^(WAIT_LOG2 + min(n-1, WAIT_MAXSH)) for CLKOUT
//                        (0.11, 0.22, 0.43, 0.87, 1.7, 3.5, 3.5 ... s): present for 2^STABLE_LOG2
//                        (6.8 ms) -> recovered (recoveries += 1, last_attempts = n), one more plain
//                        sequence now that the reference runs, monitor; else attempt n + 1.  It never
//                        gives up (with no RF module fitted it writes to nobody every 3.5 s).
//   CLKOUT "present"     an edge of CLKOUT / 256 within the last 2^OK_LOG2 osc cycles (0.1 ms; the
//                        edges come every 6.7 us); CLKOUT "absent": no edge for 2^DEAD_LOG2.
//
// Firmware requests (max2769b_control.start) mean what they mean without the watchdog: a start runs
// the eight frames once; a start while a requested sequence is outstanding runs one more afterwards;
// busy from the write until that sequence has finished, done sticky until the next.  They
// reach the osc domain through a toggle handshake; the sequencer forwards them except while its own
// CHIPEN frame and pause own the bus.
//
// Firmware CHIPEN cycles (max2769b_control.cycle): for a front end that keeps CLKOUT
// but outputs garbage (seen on the first board: CW tones for 18 h, 41 plain re-sends did not clear
// it, a power cycle did), the firmware's no-signal rule can ask for the off/on this block already
// uses: the CHIPEN = 0 frame, the 2^OFF_LOG2 pause, the eight frames, then -- once CLKOUT has been
// present for 2^STABLE_LOG2 again -- the eight frames once more (as after a recovery).  The request
// is taken only in monitor (an outage being handled comes first); one arriving while a cycle is
// outstanding is ignored.  busy covers it from the write until the confirming sequence has finished;
// fw_cycles counts the cycles started.  If CLKOUT stays away for 2^DEAD_LOG2 the watchdog takes
// over (attempt 1 at once).  CHIPEN = 0 stops CLKOUT, so on the carrier the sys PLL loses lock: the
// CPU is held in reset and boots again (cores/crg.py), and the STM32's HSE stops for ~15 ms (its CSS
// falls back to HSI16 and waits for the HSE).  The request toggle and fw_cycles live on the
// reset-less side and in the osc domain, so the reset neither loses the request nor clears the count.
//
// There is no soft reset in this block: the sys-domain side is
// reset-less and the osc domain has no reset at all (FPGA configuration only), so REBOOT / BIOS
// 'reboot' / SW1 neither re-send the configuration nor cut a frame short.  A frame never pauses: its
// clock is not CLKOUT.
//
// FW-9 (gateware/build.py): the OSCG's 2.42 MHz puts lines all over the digitised window.  The
// clock is therefore GATED by a DCCA (outside this module, CE = osc_ce): osc_ce = !pll_lock | the
// sequencer is busy | a firmware request is outstanding.  While the receiver runs (sys PLL locked,
// CLKOUT present, nothing to send) the gated global clock does not toggle and every register here
// holds still; the CLKOUT / 256 divider stops too (clkout_div_en).  The gate opens when the PLL
// loses lock -- the power-up case (never locked) always, a later loss of CLKOUT if LOCK falls with
// it (the CRG's reset scheme assumes it does: INT_LOCK_STICKY DISABLED) -- and on a firmware start.
// osc_ce is an OR of flip-flop outputs and LOCK, so it can stretch but never pulse spuriously; the
// ECP5 DCC disables without glitches (prjtrellis "global routing": "glitch free clock disable").
//
// LED (the carrier's only one, DS1): while an outage is being handled (attempt != 0) the block asks
// for the LED (led_active) and flashes it once per attempt (led: lit from the attempt's decision until
// 2^(WAIT_LOG2-1) cycles into its wait, ~60 ms; then dark until the next attempt), so a board that came
// up without CLKOUT shows irregular, slowing flashes instead of a dark DS1 -- the only sign there is,
// because the counters below are cleared by the next FPGA configuration (a J1 replug).  Both outputs
// are osc-domain registers; the SoC muxes them onto the pad (no sys clock exists then).
//
// Clock-domain crossings: firmware start and cycle: toggle sys -> osc, acknowledge osc -> sys (2-FF
// each); busy / done: 2-FF; writes_done, restarts, recoveries, fw_cycles: Gray-coded in osc (+1 per
// change), 2-FF per
// bit, decoded in sys; last_attempts / attempt / flags: 2-FF, quasi-static (they change only during
// an outage, when sys has no clock).
//
// Timing of the 3-wire frames: max2769b_spi.v (instantiated as-is) with CLK_HZ = OSC_HZ_MAX so that
// no requirement is undershot at the fastest OSCG: HALF_CYCLES 2 -> SCLK <= 700 kHz (605 kHz at
// 2.42 MHz, 500 kHz at 2.0 MHz); GAP_CYCLES 6 -> CS_N high >= 2.14 us.  The CHIPEN = 0 frame uses the
// same half period and CS set-up / hold.  Pads: a registered 2:1 mux (the CHIPEN frame or the
// master), switched only while both drive the idle levels CS_N = 1, SCLK = 0, SDATA = 0.
//
// Plain Verilog-2005.  `include needs gateware/rtl on the include path.

`timescale 1ns / 1ps
`default_nettype none

module max2769b_wdog #(
    parameter integer OSC_HZ_MAX    = 2_800_000,  // fastest OSCG (310 MHz / 128 = 2.42 MHz + 15 %)
    parameter integer SCLK_HZ       = 1_000_000,  // 3-wire SCLK upper bound
    parameter integer GAP_US        = 2,          // CS_N high between frames
    parameter integer OK_LOG2       = 8,          // no CLKOUT/256 edge for 2^8 osc cycles (0.1 ms) = not present
    parameter integer FIRST_OK_LOG2 = 15,         // present 2^15 (13.5 ms) after configuration -> power-up sequence
    parameter integer STABLE_LOG2   = 14,         // present 2^14 (6.8 ms) after an attempt -> recovered
    parameter integer DEAD_LOG2     = 20,         // absent 2^20 (0.43 s) -> lost
    parameter integer OFF_LOG2      = 15,         // CHIPEN = 0 held 2^15 (13.5 ms)
    parameter integer WAIT_LOG2     = 18,         // attempt 1 waits 2^18 (0.11 s) for CLKOUT ...
    parameter integer WAIT_MAXSH    = 5           // ... doubling up to 2^(18+5) (3.5 s)
) (
    // ---- osc domain (the DCCA-gated OSCG) and the gate
    input  wire        clk_osc,
    output wire        osc_ce,          // the DCCA's CE
    input  wire        pll_lock,        // the sys PLL's LOCK, raw (asynchronous)
    input  wire        clkout,          // CLKOUT_19M2 (the CLKOUT / 256 divider runs on it)
    output wire        spi_cs_n,        // idles HIGH
    output wire        spi_sclk,        // idles LOW
    output wire        spi_sdata,
    output reg         led_active,      // an outage is being handled: the LED is the block's
    output reg         led,             // one flash per attempt
    // ---- sys domain (CSRs)
    input  wire        clk_sys,
    input  wire        start,           // pulse: run the eight frames once
    input  wire        cycle,           // pulse: CHIPEN 1 -> 0 -> 1, the eight frames, again once CLKOUT is back
    output wire        busy,
    output wire        done,
    output reg  [31:0] writes_done,     // frames of the eight-frame sequences since configuration (8 per sequence;
                                        // the CHIPEN = 0 frame of an attempt is not counted)
    output reg  [15:0] restarts,        // attempts made because CLKOUT was absent
    output reg  [15:0] recoveries,      // times CLKOUT came back after an attempt
    output reg  [7:0]  last_attempts,   // attempts the last recovery needed (0: none yet; odd plain, even CHIPEN cycle)
    output reg  [7:0]  attempt,         // the current outage's attempt number (0: none)
    output reg  [15:0] fw_cycles,       // CHIPEN cycles started at the firmware's request
    output reg         cfg_done,        // the configuration has been written since configuration of the FPGA
    output reg         clkout_ok,       // the osc domain's view of CLKOUT (frozen while the gate is closed)
    // ---- constants (readback, as max2769b_spi)
    output wire [27:0] word_conf1,
    output wire [27:0] word_conf2,
    output wire [27:0] word_pllconf,
    output wire [27:0] word_div,
    output wire [27:0] word_fdiv
);

    `include "max2769b_regs.vh"

    localparam integer HALF_CYCLES = (OSC_HZ_MAX + 2 * SCLK_HZ - 1) / (2 * SCLK_HZ);  // as max2769b_spi
    localparam integer HALF_W      = $clog2(HALF_CYCLES + 1);
    // CONF1 with CHIPEN (D27 = wire bit 31) cleared; frame 0 of the ROM is CONF1 at address 0000
    localparam [31:0]  OFF_FRAME   = MAX2769B_FRAME_0 & 32'h7FFF_FFFF;
    localparam integer TMR_W       = ((WAIT_LOG2 + WAIT_MAXSH) > OFF_LOG2 ? (WAIT_LOG2 + WAIT_MAXSH) : OFF_LOG2) + 1;

    // =====================================================================================
    // CLKOUT / 256, in the CLKOUT domain, counting only while the osc gate is open
    // =====================================================================================
    reg [7:0] cdiv = 8'd0;
    reg       cen1 = 1'b1, cen2 = 1'b1;
    always @(posedge clkout) begin
        cen1 <= osc_ce;
        cen2 <= cen1;
        if (cen2)
            cdiv <= cdiv + 8'd1;
    end

    // =====================================================================================
    // osc domain
    // =====================================================================================
    // CLKOUT presence
    reg                 d1 = 1'b0, d2 = 1'b0, d3 = 1'b0;
    reg [DEAD_LOG2:0]   gap = {(DEAD_LOG2 + 1){1'b0}};      // osc cycles since the last CLKOUT/256 edge (saturating)
    reg [FIRST_OK_LOG2:0] okc = {(FIRST_OK_LOG2 + 1){1'b0}}; // consecutive osc cycles with CLKOUT present (saturating)
    wire ok   = (gap >> OK_LOG2) == 0;
    wire dead = gap[DEAD_LOG2];

    // the configuration master (eight frames), as verified, auto-start off: the sequencer starts it
    reg         m_start = 1'b0;
    wire        m_busy, m_done, m_cs_n, m_sclk, m_sdata;
    wire [31:0] m_writes;
    max2769b_spi #(
        .CLK_HZ          (OSC_HZ_MAX),
        .SCLK_HZ         (SCLK_HZ),
        .GAP_US          (GAP_US),
        .AUTOSTART_CYCLES(0)
    ) u_spi (
        .clk25       (clk_osc),
        .rst_n       (1'b1),
        .start       (m_start),
        .busy        (m_busy),
        .done        (m_done),
        .spi_cs_n    (m_cs_n),
        .spi_sclk    (m_sclk),
        .spi_sdata   (m_sdata),
        .word_conf1  (word_conf1),
        .word_conf2  (word_conf2),
        .word_pllconf(word_pllconf),
        .word_div    (word_div),
        .word_fdiv   (word_fdiv),
        .writes_done (m_writes)
    );

    // firmware requests: toggle from sys, acknowledged when the sequence that served it has finished
    reg  req_tog = 1'b0;                 // sys domain (below)
    reg  r1 = 1'b0, r2 = 1'b0;           // req_tog in osc
    reg  req_taken = 1'b0;               // the req_tog value last forwarded
    reg  fw_inflight = 1'b0;             // forwarded, its sequence not finished
    reg  fw_running = 1'b0;              // ... and that sequence has started
    reg  ack_tog = 1'b0;                 // -> sys
    reg  m_busy_d = 1'b0;
    wire fw_new = (r2 != req_taken);

    // firmware CHIPEN cycles: toggle from sys, acknowledged when the cycle has finished
    reg  cyc_tog = 1'b0;                 // sys domain (below)
    reg  c1 = 1'b0, c2 = 1'b0;           // cyc_tog in osc
    reg  cyc_taken = 1'b0;               // the cyc_tog value last taken
    reg  cyc_ack = 1'b0;                 // -> sys
    reg  cyc_fin = 1'b0;                 // the cycle's confirming sequence is the one running
    reg  [15:0] n_fwcyc = 16'd0;
    wire cyc_new = (c2 != cyc_taken);

    // sequencer
    localparam [3:0] S_FIRST = 4'd0,   // after configuration: wait for CLKOUT (or give up on it)
                     S_MON   = 4'd1,   // monitoring
                     S_DRAIN = 4'd2,   // wait until the master is idle with nothing queued
                     S_OFF0  = 4'd3,   // CHIPEN = 0 frame: CS_N low, bit 31 on SDATA
                     S_OFFL  = 4'd4,   //   SCLK low half
                     S_OFFH  = 4'd5,   //   SCLK high half
                     S_OFFC  = 4'd6,   //   tCSH, then CS_N high
                     S_OFFW  = 4'd7,   // CHIPEN = 0 held
                     S_SEQ0  = 4'd8,   // start the eight frames
                     S_SEQ1  = 4'd9,   //   wait for busy
                     S_SEQ2  = 4'd10,  //   wait for the end
                     S_WAIT  = 4'd11,  // after an attempt: wait for CLKOUT
                     S_CYCW  = 4'd12;  // after a firmware cycle's eight frames: wait for CLKOUT
    reg [3:0]        st = S_FIRST;
    reg [3:0]        nxt = S_MON;          // where S_SEQ2 goes
    reg              want_off = 1'b0;      // S_DRAIN -> CHIPEN frame first
    reg              cur_off = 1'b0;       // the current attempt is a CHIPEN cycle (attempts alternate)
    reg              drain1 = 1'b0;        // the master was idle last cycle too
    reg [TMR_W-1:0]  tmr = {TMR_W{1'b0}};
    reg [HALF_W-1:0] ht = {HALF_W{1'b0}};
    reg [4:0]        bitn = 5'd0;          // bits of the CHIPEN frame left after the current one
    reg              sel_off = 1'b0;       // pads from the CHIPEN-frame sender
    reg              o_cs_n = 1'b1, o_sclk = 1'b0, o_sdata = 1'b0;
    reg              p_cs_n = 1'b1, p_sclk = 1'b0, p_sdata = 1'b0;   // registered pad mux
    reg [7:0]        att = 8'd0;
    reg [15:0]       n_restarts = 16'd0, n_recoveries = 16'd0;
    reg [7:0]        n_last = 8'd0;
    reg              n_cfg = 1'b0;
    reg              run_q = 1'b1;         // keep the gate open (registered: osc_ce never sees a decode glitch)

    // the attempt window: 2^(WAIT_LOG2 + min(att - 1, WAIT_MAXSH))
    wire [7:0] wsh = (att > WAIT_MAXSH) ? WAIT_MAXSH : (att - 8'd1);
    wire       win_end = tmr[WAIT_LOG2 + wsh];
    // firmware requests are forwarded except while the CHIPEN frame / pause own the bus and while
    // S_DRAIN establishes an idle master for the sequencer's own sequence
    wire fw_ok   = !(st == S_DRAIN || st == S_OFF0 || st == S_OFFL || st == S_OFFH || st == S_OFFC ||
                     st == S_OFFW || st == S_SEQ0);
    wire fw_fwd  = fw_new && fw_ok;

    // Gray copies for the sys domain (each changes by one bit per update)
    reg [31:0] g_writes = 32'd0;
    reg [15:0] g_restarts = 16'd0, g_recoveries = 16'd0, g_fwcyc = 16'd0;

    always @(posedge clk_osc) begin
        // --- CLKOUT presence
        d1 <= cdiv[7]; d2 <= d1; d3 <= d2;
        if (d2 ^ d3)
            gap <= {(DEAD_LOG2 + 1){1'b0}};
        else if (!gap[DEAD_LOG2])
            gap <= gap + 1'b1;
        if (!ok)
            okc <= {(FIRST_OK_LOG2 + 1){1'b0}};
        else if (!okc[FIRST_OK_LOG2])
            okc <= okc + 1'b1;

        // --- firmware request bookkeeping
        r1 <= req_tog; r2 <= r1;
        c1 <= cyc_tog; c2 <= c1;
        m_busy_d <= m_busy;
        m_start  <= 1'b0;
        if (fw_fwd) begin
            req_taken   <= r2;
            fw_inflight <= 1'b1;
            m_start     <= 1'b1;
        end
        if (fw_inflight && !fw_running && m_busy && !m_busy_d)
            fw_running <= 1'b1;
        if (fw_running && !m_busy && m_busy_d) begin
            fw_running  <= 1'b0;
            fw_inflight <= fw_fwd;        // a request forwarded in this very cycle is the next one
            ack_tog     <= req_taken;
        end

        // --- sequencer
        drain1 <= !m_busy;
        case (st)
            S_FIRST: begin
                if (okc[FIRST_OK_LOG2]) begin
                    nxt      <= S_MON;
                    want_off <= 1'b0;
                    st       <= S_DRAIN;
                end else if (dead) begin
                    att        <= 8'd1;
                    n_restarts <= n_restarts + 16'd1;
                    nxt        <= S_WAIT;
                    want_off   <= 1'b0;              // attempt 1: plain
                    cur_off    <= 1'b0;
                    st         <= S_DRAIN;
                end
            end

            S_MON: begin
                if (dead) begin
                    att        <= 8'd1;
                    n_restarts <= n_restarts + 16'd1;
                    nxt        <= S_WAIT;
                    want_off   <= 1'b0;              // attempt 1: plain
                    cur_off    <= 1'b0;
                    st         <= S_DRAIN;
                end else if (cyc_new) begin
                    cyc_taken  <= c2;                // the firmware's CHIPEN cycle
                    n_fwcyc    <= n_fwcyc + 16'd1;
                    nxt        <= S_CYCW;
                    want_off   <= 1'b1;
                    st         <= S_DRAIN;
                end
            end

            S_DRAIN: begin
                // idle now and last cycle, and nothing forwarded meanwhile: no start can be queued
                if (!m_busy && drain1 && !m_start) begin
                    if (want_off) begin
                        sel_off <= 1'b1;             // both sources idle at 1/0/0: switch is invisible
                        st      <= S_OFF0;
                    end else begin
                        st      <= S_SEQ0;
                    end
                end
            end

            S_OFF0: begin
                o_cs_n  <= 1'b0;
                o_sclk  <= 1'b0;
                o_sdata <= OFF_FRAME[31];
                bitn    <= 5'd31;
                ht      <= HALF_CYCLES - 1;
                st      <= S_OFFL;
            end

            S_OFFL: begin
                if (ht == 0) begin
                    o_sclk <= 1'b1;                  // the slave latches SDATA here
                    ht     <= HALF_CYCLES - 1;
                    st     <= S_OFFH;
                end else
                    ht <= ht - 1'b1;
            end

            S_OFFH: begin
                if (ht == 0) begin
                    o_sclk <= 1'b0;
                    ht     <= HALF_CYCLES - 1;
                    if (bitn == 0)
                        st <= S_OFFC;
                    else begin
                        bitn    <= bitn - 1'b1;
                        o_sdata <= OFF_FRAME[bitn - 1'b1];   // next bit at the falling edge
                        st      <= S_OFFL;
                    end
                end else
                    ht <= ht - 1'b1;
            end

            S_OFFC: begin
                if (ht == 0) begin
                    o_cs_n  <= 1'b1;
                    o_sdata <= 1'b0;
                    tmr     <= {TMR_W{1'b0}};
                    st      <= S_OFFW;
                end else
                    ht <= ht - 1'b1;
            end

            S_OFFW: begin
                sel_off <= 1'b0;                     // the sender is idle again (1/0/0)
                tmr     <= tmr + 1'b1;
                if (tmr[OFF_LOG2])
                    st <= S_SEQ0;
            end

            S_SEQ0: begin
                m_start <= 1'b1;                     // the master is idle: it starts next cycle
                st      <= S_SEQ1;
            end

            S_SEQ1: if (m_busy) st <= S_SEQ2;

            S_SEQ2: begin
                if (!m_busy) begin
                    n_cfg <= 1'b1;
                    tmr   <= {TMR_W{1'b0}};
                    st    <= nxt;
                    if (cyc_fin) begin               // a firmware cycle's confirming sequence: it is done
                        cyc_fin <= 1'b0;
                        cyc_ack <= cyc_taken;
                    end
                end
            end

            S_CYCW: begin
                if (okc[STABLE_LOG2]) begin          // CLKOUT is back: the eight frames once more
                    cyc_fin  <= 1'b1;
                    nxt      <= S_MON;
                    want_off <= 1'b0;
                    st       <= S_DRAIN;
                end else if (dead) begin             // it is not: the watchdog's attempts take over
                    cyc_ack  <= cyc_taken;
                    st       <= S_MON;
                end
            end

            S_WAIT: begin
                tmr <= tmr + 1'b1;
                if (okc[STABLE_LOG2]) begin
                    n_recoveries <= n_recoveries + 16'd1;
                    n_last       <= att;
                    att          <= 8'd0;
                    nxt          <= S_MON;           // one more plain sequence, with the reference running
                    want_off     <= 1'b0;
                    st           <= S_DRAIN;
                end else if (win_end) begin
                    att        <= (att == 8'hFF) ? att : att + 8'd1;
                    n_restarts <= n_restarts + 16'd1;
                    nxt        <= S_WAIT;
                    want_off   <= ~cur_off;          // attempts alternate: plain, CHIPEN cycle, plain, ...
                    cur_off    <= ~cur_off;
                    st         <= S_DRAIN;
                end
            end

            default: st <= S_MON;
        endcase

        // --- pads: registered mux
        p_cs_n  <= sel_off ? o_cs_n  : m_cs_n;
        p_sclk  <= sel_off ? o_sclk  : m_sclk;
        p_sdata <= sel_off ? o_sdata : m_sdata;

        // --- the LED during an outage
        led_active <= (att != 8'd0);
        led        <= (att != 8'd0) && !(st == S_WAIT && |(tmr >> (WAIT_LOG2 - 1)));

        // --- keep the gate open while anything is (or may soon be) going on
        run_q <= (st != S_MON) || m_busy || m_start || fw_inflight || fw_new || cyc_new || !ok;

        // --- Gray copies
        g_writes     <= m_writes ^ (m_writes >> 1);
        g_restarts   <= n_restarts ^ (n_restarts >> 1);
        g_recoveries <= n_recoveries ^ (n_recoveries >> 1);
        g_fwcyc      <= n_fwcyc ^ (n_fwcyc >> 1);
    end

    assign spi_cs_n  = p_cs_n;
    assign spi_sclk  = p_sclk;
    assign spi_sdata = p_sdata;

    // =====================================================================================
    // sys domain: reset-less (initial values only), so a soft reset changes nothing here
    // =====================================================================================
    reg        a1 = 1'b0, a2 = 1'b0;     // ack_tog in sys
    reg        ca1 = 1'b0, ca2 = 1'b0;   // cyc_ack in sys
    reg [15:0] sf1 = 16'd0, sf2 = 16'd0;
    reg        again = 1'b0;             // a start arrived while one was outstanding
    reg        pend_q = 1'b0;            // a requested sequence is outstanding (registered: osc_ce input)
    reg        b1 = 1'b0, b2 = 1'b0, n1 = 1'b0, n2 = 1'b0;
    reg [31:0] sw1 = 32'd0, sw2 = 32'd0;
    reg [15:0] sr1 = 16'd0, sr2 = 16'd0, sv1 = 16'd0, sv2 = 16'd0;
    reg [7:0]  sl1 = 8'd0, sl2 = 8'd0, sa1 = 8'd0, sa2 = 8'd0;
    reg        sc1 = 1'b0, sc2 = 1'b0, so1 = 1'b0, so2 = 1'b0;

    function [31:0] gray2bin32;
        input [31:0] g;
        reg   [31:0] b;
        begin
            b = g;
            b = b ^ (b >> 1);
            b = b ^ (b >> 2);
            b = b ^ (b >> 4);
            b = b ^ (b >> 8);
            b = b ^ (b >> 16);
            gray2bin32 = b;
        end
    endfunction

    wire [31:0] bin_restarts   = gray2bin32({16'd0, sr2});
    wire [31:0] bin_recoveries = gray2bin32({16'd0, sv2});
    wire [31:0] bin_fwcyc      = gray2bin32({16'd0, sf2});

    initial begin
        led_active = 1'b0; led = 1'b0;
        writes_done = 32'd0; restarts = 16'd0; recoveries = 16'd0;
        last_attempts = 8'd0; attempt = 8'd0; fw_cycles = 16'd0; cfg_done = 1'b0; clkout_ok = 1'b0;
    end

    always @(posedge clk_sys) begin
        a1 <= ack_tog; a2 <= a1;
        if (req_tog == a2) begin
            if (start || again) begin
                req_tog <= ~req_tog;
                again   <= 1'b0;
            end
        end else if (start)
            again <= 1'b1;
        ca1 <= cyc_ack; ca2 <= ca1;
        if (cycle && cyc_tog == ca2)         // a cycle while one is outstanding is ignored
            cyc_tog <= ~cyc_tog;
        pend_q <= (req_tog != a2) || again || start || (cyc_tog != ca2) || cycle;
        sf1 <= g_fwcyc; sf2 <= sf1;
        fw_cycles <= bin_fwcyc[15:0];

        b1 <= m_busy; b2 <= b1;
        n1 <= m_done; n2 <= n1;
        sw1 <= g_writes;     sw2 <= sw1;
        sr1 <= g_restarts;   sr2 <= sr1;
        sv1 <= g_recoveries; sv2 <= sv1;
        sl1 <= n_last;       sl2 <= sl1;
        sa1 <= att;          sa2 <= sa1;
        sc1 <= n_cfg;        sc2 <= sc1;
        so1 <= ok;           so2 <= so1;
        writes_done   <= gray2bin32(sw2);
        restarts      <= bin_restarts[15:0];
        recoveries    <= bin_recoveries[15:0];
        last_attempts <= sl2;
        attempt       <= sa2;
        cfg_done      <= sc2;
        clkout_ok     <= so2;
    end

    assign busy = pend_q || b2;
    assign done = n2 && !pend_q;

    // the gate: open without PLL lock, while the osc side has work, while a firmware request waits
    assign osc_ce = !pll_lock || run_q || pend_q;

endmodule

`default_nettype wire
