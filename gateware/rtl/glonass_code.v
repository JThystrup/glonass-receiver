`timescale 1ns / 1ps
// =============================================================================
// glonass_code.v -- GLONASS L1OF 511-chip ranging code (m-sequence) generator
// -----------------------------------------------------------------------------
// Bit-exact mirror of the software authority glonass/code.py::generate_code_bits
// (GLONASS ICD 5.1). Every GLONASS satellite transmits this same code; the
// constellation is separated by carrier frequency, so this is the only replica
// the receiver ever needs.
//
//   * 9-stage shift register, generating polynomial 1 + x^5 + x^9
//   * feedback = stage 5 XOR stage 9, entering stage 1
//   * shift toward higher stage numbers (stage i -> stage i+1)
//   * output = stage 7
//   * initial state all ones
//   * period 2^9 - 1 = 511 chips = exactly 1 ms at 511 kchip/s
//
// Stage numbering: lfsr[i] holds ICD stage i+1 (lfsr[0] = stage 1), exactly as
// code.py's reg[] list. Hence feedback = lfsr[4] ^ lfsr[8], output = lfsr[6],
// and the shift is lfsr <= {lfsr[7:0], feedback}. The first chips out are
// 1111111 0 (seven ones, then the first feedback zero reaching stage 7).
//
// Timing
//   * `code` is the chip currently presented. It advances on the clk edge
//     after each cycle with `chip_en` high and holds while `chip_en` is low.
//     Drive chip_en from the 511 kHz code NCO overflow (one pulse per chip);
//     with chip_en tied 1 the module emits one chip per clk.
//   * `chip_idx` is the 0..510 index of the chip on `code`.
//   * `epoch` is a single-clk pulse asserted in the same cycle chip_idx first
//     shows 0 after a wrap, i.e. the cycle after the chip_en that advanced
//     from chip 510. It does not fire for the chip 0 presented after reset --
//     no wrap has happened yet. Use it as the 1 ms integrate-and-dump strobe.
//   * At every epoch the LFSR is back at all ones (period is exactly 511, and
//     chip_idx and the LFSR reset and advance together, so they cannot drift).
//   * `lfsr_state` exposes the register for verification; not needed in use.
//
// Reset: rst_n is synchronous, active-low.
// Verified by gateware/sim/tb_glonass_code.v against
// gateware/sim/glonass_code_vector.hex (generated from glonass.code.CODE_BITS).
//
// Plain Verilog-2005 (yosys synth_ecp5 default flow). ~18 FFs + a few LUTs.
// =============================================================================
`default_nettype none

module glonass_code (
    input  wire       clk,
    input  wire       rst_n,       // synchronous, active-low
    input  wire       chip_en,     // advance one chip
    output wire       code,        // current chip, 0/1 (LFSR stage 7)
    output reg  [8:0] chip_idx,    // 0..510, index of the chip on `code`
    output reg        epoch,       // 1-clk pulse: chip_idx has wrapped to 0
    output wire [8:0] lfsr_state   // lfsr_state[0] = ICD stage 1 ... [8] = stage 9
);

    localparam [8:0] LFSR_INIT = 9'b1_1111_1111;  // all ones (ICD 5.1) -- do not change
    localparam [8:0] LAST_CHIP = 9'd510;          // 511 chips per period

    reg  [8:0] lfsr;
    wire       feedback = lfsr[4] ^ lfsr[8];      // stage 5 XOR stage 9

    assign code       = lfsr[6];                  // stage 7
    assign lfsr_state = lfsr;

    always @(posedge clk) begin
        if (!rst_n) begin
            lfsr     <= LFSR_INIT;
            chip_idx <= 9'd0;
            epoch    <= 1'b0;
        end else begin
            epoch <= 1'b0;
            if (chip_en) begin
                lfsr <= {lfsr[7:0], feedback};    // shift toward higher stages, feedback into stage 1
                if (chip_idx == LAST_CHIP) begin
                    chip_idx <= 9'd0;
                    epoch    <= 1'b1;
                end else begin
                    chip_idx <= chip_idx + 9'd1;
                end
            end
        end
    end

endmodule

`default_nettype wire
