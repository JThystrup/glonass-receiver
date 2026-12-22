// sf_noise.v -- Irwin-Hall(4) integer noise from a 64-bit-leaped trinomial LFSR.
//
// Plain Verilog-2005.  Part of the virtual MAX2769B front end (sim_frontend.v);
// bit-exact with glonass/frontend_sim.py NoiseGen.
//
// Bit sequence s[t+L] = s[t+K] ^ s[t] (x^L + x^K + 1, primitive).  The register
// r holds s[64n .. 64n+L+63] for output sample n; the 64 bits r[L +: 64] are four
// 16-bit uniforms u0..u3 (u_i = r[L+16i +: 16]) and
//     noise = u0 + u1 + u2 + u3 - 131070           (19-bit signed, |noise| <= 131070)
// (combinational from r).  `step` advances to the next sample:
//     r'[i]     = r[i+64]                 i < L
//     r'[L+j]   = r[64+K+j] ^ r[64+j]     j < 64        (needs L-K >= 128)
// `load` (soft reset) sets s[0..L-1]: 32-bit word 0 = seed ^ 32'h9E3779B9, word
// w >= 1 = (w+1) * 32'h9E3779B9 (constant, so those flops reload through their
// free synchronous set/reset); bit b of word w -> s[32w+b].  The 64 look-ahead bits
// follow from the recurrence.
`timescale 1ns/1ps
`default_nettype none

module sf_noise #(
    parameter L = 521,
    parameter K = 168
) (
    input  wire               clk,
    input  wire               load,
    input  wire [31:0]        seed,
    input  wire               step,
    output wire signed [18:0] noise
);
    localparam W = L + 64;

    function [31:0] golden;
        input integer w;
        begin
            golden = (w + 1) * 32'h9E3779B9;
        end
    endfunction

    reg  [W-1:0] r;
    wire [W-1:0] r_init;
    wire [W-1:0] r_next;

    genvar i;
    generate
        for (i = 0; i < L; i = i + 1) begin : g_seed
            localparam [31:0] G = golden(i / 32);
            if (i < 32) begin : g_s
                assign r_init[i] = seed[i] ^ G[i];
            end else begin : g_c
                assign r_init[i] = G[i % 32];
            end
            assign r_next[i] = r[i + 64];
        end
        for (i = 0; i < 64; i = i + 1) begin : g_ext
            assign r_init[L + i] = r_init[K + i] ^ r_init[i];
            assign r_next[L + i] = r[64 + K + i] ^ r[64 + i];
        end
    endgenerate

    always @(posedge clk) begin
        if (load)      r <= r_init;
        else if (step) r <= r_next;
    end

    wire [17:0] s = {2'b00, r[L +: 16]} + {2'b00, r[L+16 +: 16]} + {2'b00, r[L+32 +: 16]} + {2'b00, r[L+48 +: 16]};
    assign noise = $signed({1'b0, s}) - 19'sd131070;
endmodule

`default_nettype wire
