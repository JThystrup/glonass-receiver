// corr_params.vh -- shared constants, field layouts and tables of the correlator engine.
//
// Everything here mirrors glonass/correlator_model.py (the golden model); the numbers
// are pinned by tests/test_correlator_model.py and docs/reference/CORRELATOR_SPEC.md section 2.
// Plain Verilog-2005: `define for widths used in port declarations, functions for tables.
`ifndef CORR_PARAMS_VH
`define CORR_PARAMS_VH

// ---------------------------------------------------------------------------------
// Fast per-channel state circulating in the ring (one flat vector per ring stage)
// ---------------------------------------------------------------------------------
`define ST_SLOT    2:0      // slot id 0..N_SLOT-1
`define ST_EN      3        // channel enabled (LOAD sets, DISABLE clears)
`define ST_STARTED 4        // g >= start_sample has been seen
`define ST_FIRST   5        // next record carries FLAG_FIRST
`define ST_PH      37:6     // carrier NCO phase (32)
`define ST_FRAC    69:38    // code NCO fraction (32)
`define ST_CHIP    78:70    // prompt chip 0..510 (9)
`define ST_EPC     82:79    // epochs completed in this dump period (4)
`define ST_NS      101:83   // samples accumulated in this period (19)
`define ST_EI      125:102  // accumulators, signed 24 bit
`define ST_EQ      149:126
`define ST_PI      173:150
`define ST_PQ      197:174
`define ST_LI      221:198
`define ST_LQ      245:222
`define CORR_SW    246

// ---------------------------------------------------------------------------------
// Record / snapshot FIFO entry (one push per engine per clock at most)
// ---------------------------------------------------------------------------------
`define FE_SLOT    2:0
`define FE_ISREC   3        // 1: epoch record (dump); 0: pure snapshot entry
`define FE_SNAP    4        // 1: also write the snapshot words for this channel
`define FE_VALID   5        // snapshot: channel enabled and started
`define FE_SEQ     21:6     // record seq (for a pure snapshot: seq of the next record)
`define FE_NEP     25:22    // dump_epochs in effect
`define FE_FLAGS   27:26    // {COMMIT, FIRST}
`define FE_ACC     171:28   // EI EQ PI PQ LI LQ, 24 bits each, EI lowest
`define FE_ESAMP   203:172  // EPOCH_SAMPLE = g + 1
`define FE_FRAC    235:204  // code_frac at g + 1
`define FE_PH      267:236  // carr_phase at g + 1
`define FE_NS      286:268  // n_samples
`define FE_FCWC    318:287  // carr_fcw in effect
`define FE_FCWK    350:319  // code_fcw in effect
`define FE_CHIP    359:351  // snapshot: prompt chip at g + 1 (record: 0 by definition)
`define FE_EPC     363:360  // snapshot: epochs completed at g + 1 (record: 0)
`define CORR_FW    364

// ---------------------------------------------------------------------------------
// Constants (correlator_model.py)
// ---------------------------------------------------------------------------------
`define CORR_CODE_FCW_MIN 32'h03FE0000   // 511 * 2^17: one epoch <= 32768 samples
`define CORR_MAX_DUMP_EPOCHS 4'd10
`define CORR_ID 32'h434F5202             // "COR" v2 (this register map)

`endif
