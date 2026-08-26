// =============================================================================
// parallel_combiner.v  -  Four-component parallel SC-List combiner
//
// Implements the ParallelSCLDecoder4.decode() loop from the Python,
// specifically the per-step k combinatorial enumeration of valid (v0,v1,v2,v3)
// tuples and metric summation described in paper Section II.F / Eq.(11,12).
//
// Combination equations (k = phi, 0-based):
//   a_k = v_k  ⊕ v_{k+N/4} ⊕ v_{k+N/2} ⊕ v_{k+3N/4}
//   b_k = v_{k+N/4}         ⊕ v_{k+3N/4}
//   c_k = v_{k+N/2}         ⊕ v_{k+3N/4}
//   d_k = v_{k+3N/4}
//
// Each sub-decoder A/B/C/D provides L leaf-LLRs and L path-metrics after
// its step_done pulse.  The combiner then:
//   1. For each of the L current combined paths, enumerate valid (v0,v1,v2,v3)
//      combos (up to 2^w combos where w = number of info bits in the quad).
//   2. For each combo compute a,b,c,d and look up the new path indices in
//      sub-decoders A,B,C,D.
//   3. Accumulate combined metric = met_A[a_path] + met_B[b_path] + ...
//   4. Select the L best combined paths.
//   5. Notify each sub-decoder of the surviving path mapping.
//
// The frozen-bit quad for position k is supplied by the top-level via
// frozen_quad[3:0] = {frz_3N4, frz_2N4, frz_N4, frz_0}.
//
// Parameters match the top-level: L=8, N_SUB=256.
// =============================================================================
`include "polar_params.vh"

(* use_dsp = "yes" *)
module parallel_combiner #(
    parameter L      = `LIST_SIZE,
    parameter LOG2_L = `LOG2_LIST,
    parameter LOG2_L2= `LOG2_LIST2,   // log2(2*L)
    parameter N_SUB  = `N_SUB,
    parameter LSUB   = `LOG2_NSUB,
    parameter PMW    = `PM_WIDTH,
    parameter W      = `LLR_WIDTH,
    // Tao-style optimization: skip feasible-path enumeration when all four
    // bits in the current split-tree level are frozen.
    parameter ENABLE_FROZEN_QUAD_BYPASS = 1
)(
    input  wire              clk,
    input  wire              rst_n,

    input  wire              step_start,
    input  wire [LSUB-1:0]   phi,
    input  wire [3:0]        frozen_quad,
    output reg               combine_done,
    output reg               decode_done,

    // Sub-decoder A outputs (2*L wide)
    input  wire [W*(2*L)-1:0]   llr_A_flat,
    input  wire [PMW*(2*L)-1:0] met_A_flat,
    input  wire [(2*L)-1:0]     act_A,

    input  wire [W*(2*L)-1:0]   llr_B_flat,
    input  wire [PMW*(2*L)-1:0] met_B_flat,
    input  wire [(2*L)-1:0]     act_B,

    input  wire [W*(2*L)-1:0]   llr_C_flat,
    input  wire [PMW*(2*L)-1:0] met_C_flat,
    input  wire [(2*L)-1:0]     act_C,

    input  wire [W*(2*L)-1:0]   llr_D_flat,
    input  wire [PMW*(2*L)-1:0] met_D_flat,
    input  wire [(2*L)-1:0]     act_D,

    // Surviving path maps (L entries, each LOG2_L2 bits wide)
    output reg               set_surviving,
    output reg [L*LOG2_L2-1:0] surv_A,
    output reg [L*LOG2_L2-1:0] surv_B,
    output reg [L*LOG2_L2-1:0] surv_C,
    output reg [L*LOG2_L2-1:0] surv_D,

    output reg [LOG2_L2-1:0] best_A_idx,
    output reg [LOG2_L2-1:0] best_B_idx,
    output reg [LOG2_L2-1:0] best_C_idx,
    output reg [LOG2_L2-1:0] best_D_idx
);

    // ── Combined path table ───────────────────────────────────────────────
    // Each entry stores (idx_A, idx_B, idx_C, idx_D) into the 2*L sub-decoder slots
    reg [LOG2_L2-1:0]  cp_A [0:L-1];
    reg [LOG2_L2-1:0]  cp_B [0:L-1];
    reg [LOG2_L2-1:0]  cp_C [0:L-1];
    reg [LOG2_L2-1:0]  cp_D [0:L-1];
    reg signed [PMW-1:0] cp_met [0:L-1];
    reg [L-1:0] cp_valid;

    // Maximum extensions: L * 2^w, w ≤ 4 → L*16
    localparam MAX_EXT = L * 16;
    localparam EXT_W   = $clog2(MAX_EXT);

    reg [LOG2_L2-1:0]  ext_A   [0:MAX_EXT-1];
    reg [LOG2_L2-1:0]  ext_B   [0:MAX_EXT-1];
    reg [LOG2_L2-1:0]  ext_C   [0:MAX_EXT-1];
    reg [LOG2_L2-1:0]  ext_D   [0:MAX_EXT-1];
    reg signed [PMW-1:0] ext_met [0:MAX_EXT-1];
    reg [MAX_EXT-1:0] ext_valid;
    reg [EXT_W:0]     num_ext;

    // ── Tao-style reconciliation FSM ─────────────────────────────────────
    // PMC_PREP : register active-path masks for candidate generation.
    // PMC      : local/global path-metric candidate generation.
    // GS0 : first registered top-2 reduction, one quarter of candidates per lane.
    // GS1 : second registered top-2 reduction, merges the partial winners.
    // DSU_PACK : register survivor maps.
    // DSU_SEND : notify sub-decoders after maps are stable.
    localparam S_IDLE       = 4'd0;
    localparam S_PMC_PREP   = 4'd1;
    localparam S_PMC        = 4'd2;
    localparam S_GS0        = 4'd3;
    localparam S_GS1        = 4'd4;
    localparam S_DSU_PACK   = 4'd5;
    localparam S_DSU_SEND   = 4'd6;
    localparam S_FINAL_PACK = 4'd7;
    localparam S_FINAL_SEND = 4'd8;
    localparam S_DONE       = 4'd9;
    localparam S_DIRECT_PACK= 4'd10;
    localparam S_PMC_GEN    = 4'd11;

    reg [3:0]  state;
    integer p, v0, v1, v2, v3;
    integer a_idx, b_idx, c_idx, d_idx;
    integer ext_cnt;
    integer valid_count;
    reg a_bit, b_bit, c_bit, d_bit;
    reg [2*L-1:0] active_A_r, active_B_r, active_C_r, active_D_r;
    reg [LOG2_L:0] p_idx;
    reg [3:0] combo_idx;
    reg [EXT_W:0] ext_cnt_r;
    reg candidate_valid;
    reg last_combo;

    // Input snapshot: register the sub-decoder boundary before PMC.
    reg [LSUB-1:0] phi_r;
    reg [3:0]      frozen_quad_r;
    reg [PMW*(2*L)-1:0] met_A_r, met_B_r, met_C_r, met_D_r;
    reg [(2*L)-1:0]     act_A_r, act_B_r, act_C_r, act_D_r;

    // GS pipeline: four independent top-2 reductions over the candidate table,
    // followed by a registered merge of the eight partial winners.
    localparam GS_LANES = 4;
    localparam GS_PARTIAL = 2 * GS_LANES;
    localparam GS_HALF_EXT = MAX_EXT / GS_LANES;

    reg [LOG2_L2-1:0]  gs_A     [0:GS_PARTIAL-1];
    reg [LOG2_L2-1:0]  gs_B     [0:GS_PARTIAL-1];
    reg [LOG2_L2-1:0]  gs_C     [0:GS_PARTIAL-1];
    reg [LOG2_L2-1:0]  gs_D     [0:GS_PARTIAL-1];
    reg signed [PMW-1:0] gs_met [0:GS_PARTIAL-1];
    reg [GS_PARTIAL-1:0] gs_valid;

    function automatic [LOG2_L2-1:0] nth_free_slot;
        input [2*L-1:0] active;
        input integer nth;
        integer fi;
        integer seen;
        reg found;
        begin
            nth_free_slot = {LOG2_L2{1'b0}};
            seen = 0;
            found = 1'b0;
            for (fi = 0; fi < 2*L; fi = fi + 1) begin
                if (!active[fi] && !found) begin
                    if (seen == nth) begin
                        nth_free_slot = fi[LOG2_L2-1:0];
                        found = 1'b1;
                    end
                    seen = seen + 1;
                end
            end
        end
    endfunction

    // ── Bug A Fix: track the fork offset (= number of surviving paths) ────
    // The sub-decoder forks bit=0 to slot `cur_path` and bit=1 to
    // `cur_path + fork_offset` where fork_offset = num_active at step start.
    // After set_surviving, num_active is reset to L and cp_*[p] = p.
    // So for subsequent steps the new slot indices are:
    //   bit=0 -> cp_X[p]      (unchanged)
    //   bit=1 -> cp_X[p] + L  (not cp_X[p]*2 + 1!)
    // Before the first set_surviving only path 0 is active (num_surv=1):
    //   bit=0 -> 0, bit=1 -> 1  (same with either formula, but track it cleanly)
    reg [LOG2_L2:0] num_surv;   // number of currently surviving paths (1 initially, then L)

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state         <= S_IDLE;
            combine_done  <= 0;
            decode_done   <= 0;
            set_surviving <= 0;
            cp_valid      <= {{(L-1){1'b0}}, 1'b1};  // only path 0 active
            num_surv      <= 1;
            phi_r         <= 0;
            frozen_quad_r <= 0;
            met_A_r       <= 0;
            met_B_r       <= 0;
            met_C_r       <= 0;
            met_D_r       <= 0;
            act_A_r       <= 0;
            act_B_r       <= 0;
            act_C_r       <= 0;
            act_D_r       <= 0;
            gs_valid      <= 0;
            p_idx         <= 0;
            combo_idx     <= 0;
            ext_cnt_r     <= 0;
            candidate_valid <= 0;
            last_combo    <= 0;
            for (p = 0; p < L; p = p + 1) begin
                cp_A[p]   <= 0;
                cp_B[p]   <= 0;
                cp_C[p]   <= 0;
                cp_D[p]   <= 0;
                cp_met[p] <= 0;
            end
            for (p = 0; p < GS_PARTIAL; p = p + 1) begin
                gs_A[p]   <= 0;
                gs_B[p]   <= 0;
                gs_C[p]   <= 0;
                gs_D[p]   <= 0;
                gs_met[p] <= 0;
            end
        end else begin
            combine_done  <= 0;
            set_surviving <= 0;
            decode_done   <= 0;

            case (state)
                // ── IDLE: wait for sub-decoders ────────────────────────────
                S_IDLE: begin
                    if (step_start) begin
                        phi_r         <= phi;
                        frozen_quad_r <= frozen_quad;
                        met_A_r       <= met_A_flat;
                        met_B_r       <= met_B_flat;
                        met_C_r       <= met_C_flat;
                        met_D_r       <= met_D_flat;
                        act_A_r       <= act_A;
                        act_B_r       <= act_B;
                        act_C_r       <= act_C;
                        act_D_r       <= act_D;
                        state <= S_PMC_PREP;
                    end
                end

                // ── PMC_PREP: register active masks before enumeration ─────
                S_PMC_PREP: begin
                    active_A_r = 0;
                    active_B_r = 0;
                    active_C_r = 0;
                    active_D_r = 0;
                    for (p = 0; p < L; p = p + 1) begin
                        if (cp_valid[p]) begin
                            active_A_r[cp_A[p]] = 1'b1;
                            active_B_r[cp_B[p]] = 1'b1;
                            active_C_r[cp_C[p]] = 1'b1;
                            active_D_r[cp_D[p]] = 1'b1;
                        end
                    end
                    state <= S_PMC;
                end

                // ── PMC: initialize sequential candidate generation ────────
                S_PMC: begin
                    ext_cnt = 0;
                    p_idx     <= 0;
                    combo_idx <= 0;
                    ext_cnt_r <= 0;
                    num_ext   <= 0;
                    for (p = 0; p < MAX_EXT; p = p + 1) begin
                        ext_valid[p] <= 1'b0;
                    end
                    state <= S_PMC_GEN;
                end

                // ── PMC_GEN: build one valid global candidate per clock ────
                S_PMC_GEN: begin
                    ext_cnt = ext_cnt_r;
                    last_combo = ENABLE_FROZEN_QUAD_BYPASS && frozen_quad_r == 4'b1111
                               ? (combo_idx == 4'd0)
                               : (combo_idx == 4'd15);

                    v0 = combo_idx[0];
                    v1 = combo_idx[1];
                    v2 = combo_idx[2];
                    v3 = combo_idx[3];

                    candidate_valid = 1'b0;
                    a_idx = 0;
                    b_idx = 0;
                    c_idx = 0;
                    d_idx = 0;

                    if (p_idx < L && cp_valid[p_idx]) begin
                        if ((ENABLE_FROZEN_QUAD_BYPASS && frozen_quad_r == 4'b1111) ||
                            ((!frozen_quad_r[0] || v0 == 0) &&
                             (!frozen_quad_r[1] || v1 == 0) &&
                             (!frozen_quad_r[2] || v2 == 0) &&
                             (!frozen_quad_r[3] || v3 == 0))) begin
                            a_bit = v0 ^ v1 ^ v2 ^ v3;
                            b_bit = v1 ^ v3;
                            c_bit = v2 ^ v3;
                            d_bit = v3;

                            a_idx = a_bit ? nth_free_slot(active_A_r, p_idx) : cp_A[p_idx];
                            b_idx = b_bit ? nth_free_slot(active_B_r, p_idx) : cp_B[p_idx];
                            c_idx = c_bit ? nth_free_slot(active_C_r, p_idx) : cp_C[p_idx];
                            d_idx = d_bit ? nth_free_slot(active_D_r, p_idx) : cp_D[p_idx];

                            candidate_valid = (a_idx < 2*L && b_idx < 2*L &&
                                               c_idx < 2*L && d_idx < 2*L &&
                                               act_A_r[a_idx] && act_B_r[b_idx] &&
                                               act_C_r[c_idx] && act_D_r[d_idx] &&
                                               ext_cnt < MAX_EXT);
                        end
                    end

                    if (candidate_valid) begin
                        ext_A  [ext_cnt] <= a_idx[LOG2_L2-1:0];
                        ext_B  [ext_cnt] <= b_idx[LOG2_L2-1:0];
                        ext_C  [ext_cnt] <= c_idx[LOG2_L2-1:0];
                        ext_D  [ext_cnt] <= d_idx[LOG2_L2-1:0];
                        ext_met[ext_cnt] <= met_A_r[a_idx*PMW +: PMW] + met_B_r[b_idx*PMW +: PMW]
                                          + met_C_r[c_idx*PMW +: PMW] + met_D_r[d_idx*PMW +: PMW];
                        ext_valid[ext_cnt] <= 1'b1;
                        ext_cnt = ext_cnt + 1;
                    end

                    ext_cnt_r <= ext_cnt[EXT_W:0];
                    num_ext   <= ext_cnt[EXT_W:0];

                    if (p_idx == L - 1 && last_combo) begin
                        if (ext_cnt <= L)
                            state <= S_DIRECT_PACK;
                        else
                            state <= S_GS0;
                    end else if (last_combo) begin
                        p_idx     <= p_idx + 1'b1;
                        combo_idx <= 0;
                    end else begin
                        combo_idx <= combo_idx + 1'b1;
                    end
                end

                // ── DIRECT_PACK: <=L feasible candidates need no sorter ───
                S_DIRECT_PACK: begin
                    begin : blk_direct_pack
                        integer ii;
                        reg [LOG2_L2-1:0]  best0_a, best0_b, best0_c, best0_d;
                        reg [LOG2_L2-1:0]  best1_a, best1_b, best1_c, best1_d;
                        reg signed [PMW-1:0] best0_m, best1_m;
                        reg best0_v, best1_v;

                        best0_a = 0; best0_b = 0; best0_c = 0; best0_d = 0;
                        best1_a = 0; best1_b = 0; best1_c = 0; best1_d = 0;
                        best0_m = 0; best1_m = 0;
                        best0_v = 1'b0; best1_v = 1'b0;

                        for (ii = 0; ii < L; ii = ii + 1) begin
                            if (ext_valid[ii]) begin
                                if (!best0_v || ext_met[ii] < best0_m) begin
                                    best1_a = best0_a; best1_b = best0_b;
                                    best1_c = best0_c; best1_d = best0_d;
                                    best1_m = best0_m; best1_v = best0_v;

                                    best0_a = ext_A[ii]; best0_b = ext_B[ii];
                                    best0_c = ext_C[ii]; best0_d = ext_D[ii];
                                    best0_m = ext_met[ii]; best0_v = 1'b1;
                                end else if (!best1_v || ext_met[ii] < best1_m) begin
                                    best1_a = ext_A[ii]; best1_b = ext_B[ii];
                                    best1_c = ext_C[ii]; best1_d = ext_D[ii];
                                    best1_m = ext_met[ii]; best1_v = 1'b1;
                                end
                            end
                        end

                        cp_A[0]     <= best0_a;
                        cp_B[0]     <= best0_b;
                        cp_C[0]     <= best0_c;
                        cp_D[0]     <= best0_d;
                        cp_met[0]   <= best0_m;
                        cp_valid[0] <= best0_v;

                        cp_A[1]     <= best1_a;
                        cp_B[1]     <= best1_b;
                        cp_C[1]     <= best1_c;
                        cp_D[1]     <= best1_d;
                        cp_met[1]   <= best1_m;
                        cp_valid[1] <= best1_v;
                    end

                    if (phi_r == N_SUB - 1)
                        state <= S_FINAL_PACK;
                    else
                        state <= S_DSU_PACK;
                end

                // ── GS0: registered partial top-2 selection ───────────────
                S_GS0: begin
                    begin : blk_gs0
                        integer lane, ii, idx;
                        reg [LOG2_L2-1:0]  best0_a, best0_b, best0_c, best0_d;
                        reg [LOG2_L2-1:0]  best1_a, best1_b, best1_c, best1_d;
                        reg signed [PMW-1:0] best0_m, best1_m;
                        reg best0_v, best1_v;

                        for (lane = 0; lane < GS_LANES; lane = lane + 1) begin
                            best0_a = 0; best0_b = 0; best0_c = 0; best0_d = 0;
                            best1_a = 0; best1_b = 0; best1_c = 0; best1_d = 0;
                            best0_m = 0; best1_m = 0;
                            best0_v = 1'b0; best1_v = 1'b0;

                            for (ii = 0; ii < GS_HALF_EXT; ii = ii + 1) begin
                                idx = lane * GS_HALF_EXT + ii;
                                if (ext_valid[idx]) begin
                                    if (!best0_v || ext_met[idx] < best0_m) begin
                                        best1_a = best0_a; best1_b = best0_b;
                                        best1_c = best0_c; best1_d = best0_d;
                                        best1_m = best0_m; best1_v = best0_v;

                                        best0_a = ext_A[idx]; best0_b = ext_B[idx];
                                        best0_c = ext_C[idx]; best0_d = ext_D[idx];
                                        best0_m = ext_met[idx]; best0_v = 1'b1;
                                    end else if (!best1_v || ext_met[idx] < best1_m) begin
                                        best1_a = ext_A[idx]; best1_b = ext_B[idx];
                                        best1_c = ext_C[idx]; best1_d = ext_D[idx];
                                        best1_m = ext_met[idx]; best1_v = 1'b1;
                                    end
                                end
                            end

                            gs_A[lane*2]     <= best0_a;
                            gs_B[lane*2]     <= best0_b;
                            gs_C[lane*2]     <= best0_c;
                            gs_D[lane*2]     <= best0_d;
                            gs_met[lane*2]   <= best0_m;
                            gs_valid[lane*2] <= best0_v;

                            gs_A[lane*2+1]     <= best1_a;
                            gs_B[lane*2+1]     <= best1_b;
                            gs_C[lane*2+1]     <= best1_c;
                            gs_D[lane*2+1]     <= best1_d;
                            gs_met[lane*2+1]   <= best1_m;
                            gs_valid[lane*2+1] <= best1_v;
                        end
                    end
                    state <= S_GS1;
                end

                // ── GS1: merge partial winners and register survivors ─────
                S_GS1: begin
                    begin : blk_gs1
                        integer ii;
                        reg [LOG2_L2-1:0]  best0_a, best0_b, best0_c, best0_d;
                        reg [LOG2_L2-1:0]  best1_a, best1_b, best1_c, best1_d;
                        reg signed [PMW-1:0] best0_m, best1_m;
                        reg best0_v, best1_v;

                        best0_a = 0; best0_b = 0; best0_c = 0; best0_d = 0;
                        best1_a = 0; best1_b = 0; best1_c = 0; best1_d = 0;
                        best0_m = 0; best1_m = 0;
                        best0_v = 1'b0; best1_v = 1'b0;

                        for (ii = 0; ii < GS_PARTIAL; ii = ii + 1) begin
                            if (gs_valid[ii]) begin
                                if (!best0_v || gs_met[ii] < best0_m) begin
                                    best1_a = best0_a; best1_b = best0_b;
                                    best1_c = best0_c; best1_d = best0_d;
                                    best1_m = best0_m; best1_v = best0_v;

                                    best0_a = gs_A[ii]; best0_b = gs_B[ii];
                                    best0_c = gs_C[ii]; best0_d = gs_D[ii];
                                    best0_m = gs_met[ii]; best0_v = 1'b1;
                                end else if (!best1_v || gs_met[ii] < best1_m) begin
                                    best1_a = gs_A[ii]; best1_b = gs_B[ii];
                                    best1_c = gs_C[ii]; best1_d = gs_D[ii];
                                    best1_m = gs_met[ii]; best1_v = 1'b1;
                                end
                            end
                        end

                        cp_A[0]     <= best0_a;
                        cp_B[0]     <= best0_b;
                        cp_C[0]     <= best0_c;
                        cp_D[0]     <= best0_d;
                        cp_met[0]   <= best0_m;
                        cp_valid[0] <= best0_v;

                        cp_A[1]     <= best1_a;
                        cp_B[1]     <= best1_b;
                        cp_C[1]     <= best1_c;
                        cp_D[1]     <= best1_d;
                        cp_met[1]   <= best1_m;
                        cp_valid[1] <= best1_v;
                    end

                    if (phi_r == N_SUB - 1)
                        state <= S_FINAL_PACK;
                    else
                        state <= S_DSU_PACK;
                end

                // ── DSU_PACK: register survivor maps for sub-decoders ──────
                S_DSU_PACK: begin
                    valid_count = 0;
                    for (p = 0; p < L; p = p + 1) begin
                        surv_A[p*LOG2_L2 +: LOG2_L2] <= cp_A[p];
                        surv_B[p*LOG2_L2 +: LOG2_L2] <= cp_B[p];
                        surv_C[p*LOG2_L2 +: LOG2_L2] <= cp_C[p];
                        surv_D[p*LOG2_L2 +: LOG2_L2] <= cp_D[p];
                        if (cp_valid[p])
                            valid_count = valid_count + 1;
                    end
                    num_surv      <= valid_count[LOG2_L2:0];
                    state <= S_DSU_SEND;
                end

                // ── DSU_SEND: pulse feedback after survivor maps are stable ─
                S_DSU_SEND: begin
                    set_surviving <= 1;
                    combine_done  <= 1;
                    state <= S_DONE;
                end

                // ── FINAL_PACK: record best path and stable survivor maps ───
                // BUG 3 FIX: also write surv_* and pulse set_surviving so that
                // sub-decoders waiting in S_SURVIVE are released.
                S_FINAL_PACK: begin
                    best_A_idx <= cp_A[0];
                    best_B_idx <= cp_B[0];
                    best_C_idx <= cp_C[0];
                    best_D_idx <= cp_D[0];
                    // Pack surviving indices for each sub-decoder
                    for (p = 0; p < L; p = p + 1) begin
                        surv_A[p*LOG2_L2 +: LOG2_L2] <= cp_A[p];
                        surv_B[p*LOG2_L2 +: LOG2_L2] <= cp_B[p];
                        surv_C[p*LOG2_L2 +: LOG2_L2] <= cp_C[p];
                        surv_D[p*LOG2_L2 +: LOG2_L2] <= cp_D[p];
                    end
                    state <= S_FINAL_SEND;
                end

                // ── FINAL_SEND: release sub-decoders and pulse decode_done ──
                S_FINAL_SEND: begin
                    set_surviving <= 1;   // release sub-decoders from S_SURVIVE
                    decode_done   <= 1;
                    state         <= S_DONE;
                end

                S_DONE: begin
                    state <= S_IDLE;
                end

                default: state <= S_IDLE;
            endcase
        end
    end
endmodule
