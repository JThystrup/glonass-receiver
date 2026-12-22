// sf_lane.v -- one NCO lane of the virtual front end: M channels time-multiplexed.
//
// Plain Verilog-2005.  Holds the fast state of channels BASE .. BASE+M-1 in an M-deep
// rotating ring (slot0 is always the channel being stepped, so no read mux), loads
// the pending record's PHASE / CODE / AMP groups in the write-back of the sample
// before apply_at, produces the
// carrier-table address (BPSK = half-cycle rotation) and amplitude for this step, and
// writes the advanced state back (see glonass/frontend_sim.py for the contract).
// slot layout: P[31:0] Cf[67:32] Ci[76:68] E[80:77] sym[81] A[97:82] en[98]
`timescale 1ns/1ps
`default_nettype none

module sf_lane #(
    parameter M    = 2,
    parameter BASE = 0
) (
    input  wire          clk,
    input  wire          srst,
    input  wire          st_act,
    input  wire          st_j,
    // pending record
    input  wire          fast_ok,
    input  wire [3:0]    r_ch,
    input  wire [4:0]    r_mask,
    input  wire [31:0]   r_P,
    input  wire [35:0]   r_Cf,
    input  wire [8:0]    r_Ci,
    input  wire [3:0]    r_E,
    input  wire          r_sym,
    input  wire [15:0]   r_A,
    input  wire          r_en,
    // per-channel rates / next symbol of channels BASE..BASE+M-1
    input  wire [M*32-1:0] fi,
    input  wire [M*36-1:0] cri,
    input  wire [M-1:0]    nv,
    input  wire [M-1:0]    ns,
    // step outputs
    output wire [9:0]    addr,
    output wire [15:0]   amp,
    output wire          hit,
    output wire [M-1:0]  consume,
    output wire [M-1:0]  ufl_set
);
`include "sim_frontend_tables.vh"

    reg  [98:0] slot0;
    wire [3:0]  c_cur = BASE + st_j;
    assign hit = st_act && fast_ok && r_ch == c_cur;
    wire        hP   = hit && r_mask[0];
    wire        hC   = hit && r_mask[1];
    wire        hA   = hit && r_mask[4];
    wire [31:0] xP   = slot0[31:0];
    wire [35:0] xCf  = slot0[67:32];
    wire [8:0]  xCi  = slot0[76:68];
    wire [3:0]  xE   = slot0[80:77];
    wire        xsym = slot0[81];
    wire [15:0] xA   = slot0[97:82];
    wire        xen  = slot0[98];

    wire [31:0] fi_s;
    wire [35:0] cri_s;
    wire        nv_s, ns_s;
    generate
        if (M == 1) begin : g_sel1
            assign fi_s = fi; assign cri_s = cri; assign nv_s = nv; assign ns_s = ns;
        end else begin : g_sel2
            assign fi_s  = st_j ? fi[63:32]  : fi[31:0];
            assign cri_s = st_j ? cri[71:36] : cri[35:0];
            assign nv_s  = st_j ? nv[1] : nv[0];
            assign ns_s  = st_j ? ns[1] : ns[0];
        end
    endgenerate

    // code ROM as 32 16-entry LUTs + a 32:1 mux (maps to ~32 LUT4 + PFUMX/L6MUX)
    wire [31:0] crow;
    genvar g;
    generate
        for (g = 0; g < 32; g = g + 1) begin : g_crom
            localparam [15:0] ROW = SF_CODE_ROM[16*g +: 16];
            assign crow[g] = ROW[xCi[3:0]];
        end
    endgenerate
    wire bpsk = crow[xCi[8:4]] ^ xsym;
    assign addr = xP[31:22] ^ {bpsk, 9'd0};
    assign amp  = xen ? xA : 16'd0;

    wire [31:0] nP    = xP + fi_s;
    wire [36:0] cfs   = {1'b0, xCf} + {1'b0, cri_s};
    wire        cy    = cfs[36];
    wire        wrapc = xCi == 9'd510;
    wire [8:0]  nCi   = cy ? (wrapc ? 9'd0 : xCi + 9'd1) : xCi;
    wire        epoch = cy && wrapc;
    wire        wrapE = xE == 4'd9;
    wire [3:0]  nE    = epoch ? (wrapE ? 4'd0 : xE + 4'd1) : xE;
    wire        symb  = epoch && wrapE;
    wire        nsym  = (symb && nv_s) ? ns_s : xsym;
    // The pending record's PHASE / CODE / AMP groups replace the advanced state in the
    // write-back of sample apply_at - 1 (hit uses n + 1 >= apply_at), so sample apply_at
    // is generated from the record values with no mux in the address / adder path.
    wire [98:0] xnext = {hA ? r_en : xen, hA ? r_A : xA, hC ? r_sym : nsym, hC ? r_E : nE,
                         hC ? r_Ci : nCi, hC ? r_Cf : cfs[35:0], hP ? r_P : nP};

    genvar jj;
    generate
        for (jj = 0; jj < M; jj = jj + 1) begin : g_cv
            assign consume[jj] = st_act && st_j == jj && symb &&  nv_s;
            assign ufl_set[jj] = st_act && st_j == jj && symb && !nv_s;
        end
        if (M == 1) begin : g_ring1
            always @(posedge clk) begin
                if (srst) slot0 <= 99'd0;
                else if (st_act) slot0 <= xnext;
            end
        end else begin : g_ring2
            reg [98:0] slot1;
            always @(posedge clk) begin
                if (srst) begin
                    slot0 <= 99'd0;
                    slot1 <= 99'd0;
                end else if (st_act) begin
                    slot1 <= xnext;
                    slot0 <= slot1;
                end
            end
        end
    endgenerate
endmodule

`default_nettype wire
