// =============================================================================
// parallel_scl_decoder_top.v  -  Top-level Parallel SC-List Decoder
//
// Paper: "Parallel Decoders of Polar Codes" - Li, Shen, Tse
// Section II.F: Four-component Parallel SC-List Decoder
//
// Configuration (N, K, N_SUB, L, frozen mask): polar_params.vh
//
// ── Interface ──────────────────────────────────────────────────────────────
//   llr_valid/llr_addr/llr_in : load the N channel LLRs, one per clock (Q5.10,
//                               positive = bit 0). x = u * B_N * F^(kron n).
//   decode_start              : pulse once all N LLRs are loaded
//   decode_done               : one-cycle pulse, info_bits valid
//   info_bits[j]              : j-th non-frozen bit of u, lowest index first
//
// ── Architecture ───────────────────────────────────────────────────────────
//   1. The LLR block is split into four windows of N/4, one per component
//      decoder A/B/C/D.
//   2. At each step every scl_sub_decoder extends its paths by one bit.
//   3. parallel_combiner enumerates the allowed (v_k, v_k+N/4, v_k+N/2,
//      v_k+3N/4), adds the four path metrics and keeps the best L combinations.
//   4. After the last step the best path is converted to information bits.
// =============================================================================
`include "polar_params.vh"

module parallel_scl_decoder_top #(
    // bit [i] = 1 -> u[i] is frozen
    parameter [`N-1:0] FROZEN_U = `FROZEN_U
)(
    input  wire                       clk,
    input  wire                       rst_n,

    // Serial LLR input interface
    input  wire                       llr_valid,      // high while streaming LLRs
    input  wire signed [`LLR_WIDTH-1:0] llr_in,       // one LLR per clock
    input  wire [`LOG2_N-1:0]          llr_addr,      // which of the N positions

    // Decode trigger / result
    input  wire                       decode_start,
    output reg                        decode_done,
    output reg [`K-1:0]               info_bits
);

    // ── Frozen mask in the paper's v order ────────────────────────────────
    // u*B_N = [v1*B_{N/4}, ..., v4*B_{N/4}], which works out to
    //   v[k] = u[4k], v[k+N/4] = u[4k+2], v[k+N/2] = u[4k+1], v[k+3N/4] = u[4k+3]
    // so each combiner step decides four consecutive u bits.
    function [`N-1:0] u_to_v;
        input [`N-1:0] u;
        integer k;
        for (k = 0; k < `N_SUB; k = k + 1) begin
            u_to_v[k]            = u[4*k];
            u_to_v[k +   `N_SUB] = u[4*k + 2];
            u_to_v[k + 2*`N_SUB] = u[4*k + 1];
            u_to_v[k + 3*`N_SUB] = u[4*k + 3];
        end
    endfunction
    localparam [`N-1:0] FROZEN_V = u_to_v(FROZEN_U);

    // ── Component frozen masks, from Eq. (11) ─────────────────────────────
    // A component bit is known to be 0 only if every v bit in it is frozen.
    localparam [`N_SUB-1:0] FZ0 = FROZEN_V[0*`N_SUB +: `N_SUB];
    localparam [`N_SUB-1:0] FZ1 = FROZEN_V[1*`N_SUB +: `N_SUB];
    localparam [`N_SUB-1:0] FZ2 = FROZEN_V[2*`N_SUB +: `N_SUB];
    localparam [`N_SUB-1:0] FZ3 = FROZEN_V[3*`N_SUB +: `N_SUB];
    localparam [`N_SUB-1:0] FROZEN_MASK_A = FZ0 & FZ1 & FZ2 & FZ3;
    localparam [`N_SUB-1:0] FROZEN_MASK_B = FZ1 & FZ3;
    localparam [`N_SUB-1:0] FROZEN_MASK_C = FZ2 & FZ3;
    localparam [`N_SUB-1:0] FROZEN_MASK_D = FZ3;

    // ── LLR load path: symmetric saturation, so -LLR never overflows ──────
    wire [1:0] load_blk = llr_addr[`LOG2_N-1 -: 2];
    wire signed [`LLR_WIDTH-1:0] llr_in_sat = (llr_in < `LLR_MIN) ? `LLR_MIN : llr_in;

    // ── Step counter ──────────────────────────────────────────────────────
    reg [`LOG2_NSUB-1:0] phi;          // 0..N_SUB-1

    // ── Sub-decoder control ───────────────────────────────────────────────
    reg  step_start_r;
    wire step_done_A, step_done_B, step_done_C, step_done_D;

    // Combinatorial: all step_done signals must arrive before combine
    wire all_step_done = step_done_A & step_done_B & step_done_C & step_done_D;

    // ── Leaf LLR and metric buses (sub-decoder → combiner) ────────────────
    wire [`LLR_WIDTH*(2*`LIST_SIZE)-1:0] llr_A;
    wire [`LLR_WIDTH*(2*`LIST_SIZE)-1:0] llr_B;
    wire [`LLR_WIDTH*(2*`LIST_SIZE)-1:0] llr_C;
    wire [`LLR_WIDTH*(2*`LIST_SIZE)-1:0] llr_D;

    wire [`PM_WIDTH*(2*`LIST_SIZE)-1:0]  met_A;
    wire [`PM_WIDTH*(2*`LIST_SIZE)-1:0]  met_B;
    wire [`PM_WIDTH*(2*`LIST_SIZE)-1:0]  met_C;
    wire [`PM_WIDTH*(2*`LIST_SIZE)-1:0]  met_D;

    wire [(2*`LIST_SIZE)-1:0] act_A, act_B, act_C, act_D;
    wire [(2*`LIST_SIZE)-1:0] fork_vld_A, fork_vld_B, fork_vld_C, fork_vld_D;
    wire [(2*`LIST_SIZE)*`LOG2_LIST2-1:0] fork_A, fork_B, fork_C, fork_D;

    // ── Surviving path buses (combiner → sub-decoders) ────────────────────
    wire set_surviving_w;
    wire [`LIST_SIZE*`LOG2_LIST2-1:0] surv_A_w, surv_B_w, surv_C_w, surv_D_w;

    // ── Best path indices for final readout ───────────────────────────────
    wire [`LOG2_LIST2-1:0] best_A, best_B, best_C, best_D;

    // ── Decoded bit arrays (flattened: path l -> [l*N_SUB +: N_SUB]) ─────────
    wire [`N_SUB*(2*`LIST_SIZE)-1:0] dbits_A;
    wire [`N_SUB*(2*`LIST_SIZE)-1:0] dbits_B;
    wire [`N_SUB*(2*`LIST_SIZE)-1:0] dbits_C;
    wire [`N_SUB*(2*`LIST_SIZE)-1:0] dbits_D;

    // ── Frozen quad ROM ────────────────────────────────────────────────────
    wire [3:0] frozen_quad;
    frozen_quad_rom #(
        .N        (`N),
        .N_SUB    (`N_SUB),
        .LSUB     (`LOG2_NSUB),
        .FROZEN_V (FROZEN_V)
    ) u_fq_rom (
        .clk         (clk),
        .k          (phi),
        .frozen_quad(frozen_quad)
    );

    // ── Sub-decoder A ──────────────────────────────────────────────────────
    scl_sub_decoder #(
        .N_SUB      (`N_SUB),
        .LSUB       (`LOG2_NSUB),
        .L          (`LIST_SIZE),
        .LOG2_L     (`LOG2_LIST),
        .LOG2_L2    (`LOG2_LIST2),
        .W          (`LLR_WIDTH),
        .PMW        (`PM_WIDTH),
        .FROZEN_MASK(FROZEN_MASK_A)
    ) u_dec_A (
        .clk           (clk),
        .rst_n         (rst_n),
        .load_llr      (llr_valid & (load_blk == 2'd0)),
        .llr_load_addr (llr_addr[`LOG2_NSUB-1:0]),
        .llr_in        (llr_in_sat),
        .step_start    (step_start_r),
        .phi           (phi),
        .step_done     (step_done_A),
        .leaf_llr_flat      (llr_A),
        .path_metric_flat   (met_A),
        .path_active   (act_A),
        .fork_slot_flat(fork_A),
        .fork_valid    (fork_vld_A),
        .set_surviving (set_surviving_w),
        .surviving     (surv_A_w),
        .decoded_bits  (dbits_A)
    );

    // ── Sub-decoder B ──────────────────────────────────────────────────────
    scl_sub_decoder #(
        .N_SUB      (`N_SUB),
        .LSUB       (`LOG2_NSUB),
        .L          (`LIST_SIZE),
        .LOG2_L     (`LOG2_LIST),
        .LOG2_L2    (`LOG2_LIST2),
        .W          (`LLR_WIDTH),
        .PMW        (`PM_WIDTH),
        .FROZEN_MASK(FROZEN_MASK_B)
    ) u_dec_B (
        .clk           (clk),
        .rst_n         (rst_n),
        .load_llr      (llr_valid & (load_blk == 2'd1)),
        .llr_load_addr (llr_addr[`LOG2_NSUB-1:0]),
        .llr_in        (llr_in_sat),
        .step_start    (step_start_r),
        .phi           (phi),
        .step_done     (step_done_B),
        .leaf_llr_flat      (llr_B),
        .path_metric_flat   (met_B),
        .path_active   (act_B),
        .fork_slot_flat(fork_B),
        .fork_valid    (fork_vld_B),
        .set_surviving (set_surviving_w),
        .surviving     (surv_B_w),
        .decoded_bits  (dbits_B)
    );

    // ── Sub-decoder C ──────────────────────────────────────────────────────
    scl_sub_decoder #(
        .N_SUB      (`N_SUB),
        .LSUB       (`LOG2_NSUB),
        .L          (`LIST_SIZE),
        .LOG2_L     (`LOG2_LIST),
        .LOG2_L2    (`LOG2_LIST2),
        .W          (`LLR_WIDTH),
        .PMW        (`PM_WIDTH),
        .FROZEN_MASK(FROZEN_MASK_C)
    ) u_dec_C (
        .clk           (clk),
        .rst_n         (rst_n),
        .load_llr      (llr_valid & (load_blk == 2'd2)),
        .llr_load_addr (llr_addr[`LOG2_NSUB-1:0]),
        .llr_in        (llr_in_sat),
        .step_start    (step_start_r),
        .phi           (phi),
        .step_done     (step_done_C),
        .leaf_llr_flat      (llr_C),
        .path_metric_flat   (met_C),
        .path_active   (act_C),
        .fork_slot_flat(fork_C),
        .fork_valid    (fork_vld_C),
        .set_surviving (set_surviving_w),
        .surviving     (surv_C_w),
        .decoded_bits  (dbits_C)
    );

    // ── Sub-decoder D ──────────────────────────────────────────────────────
    scl_sub_decoder #(
        .N_SUB      (`N_SUB),
        .LSUB       (`LOG2_NSUB),
        .L          (`LIST_SIZE),
        .LOG2_L     (`LOG2_LIST),
        .LOG2_L2    (`LOG2_LIST2),
        .W          (`LLR_WIDTH),
        .PMW        (`PM_WIDTH),
        .FROZEN_MASK(FROZEN_MASK_D)
    ) u_dec_D (
        .clk           (clk),
        .rst_n         (rst_n),
        .load_llr      (llr_valid & (load_blk == 2'd3)),
        .llr_load_addr (llr_addr[`LOG2_NSUB-1:0]),
        .llr_in        (llr_in_sat),
        .step_start    (step_start_r),
        .phi           (phi),
        .step_done     (step_done_D),
        .leaf_llr_flat      (llr_D),
        .path_metric_flat   (met_D),
        .path_active   (act_D),
        .fork_slot_flat(fork_D),
        .fork_valid    (fork_vld_D),
        .set_surviving (set_surviving_w),
        .surviving     (surv_D_w),
        .decoded_bits  (dbits_D)
    );

    // ── Combiner ──────────────────────────────────────────────────────────
    wire combine_done_w, decode_done_w;

    parallel_combiner #(
        .L      (`LIST_SIZE),
        .LOG2_L (`LOG2_LIST),
        .LOG2_L2(`LOG2_LIST2),
        .N_SUB  (`N_SUB),
        .LSUB   (`LOG2_NSUB),
        .PMW    (`PM_WIDTH),
        .W      (`LLR_WIDTH),
        .ENABLE_FROZEN_QUAD_BYPASS(1)
    ) u_combiner (
        .clk           (clk),
        .rst_n         (rst_n),
        .step_start    (all_step_done),
        .phi           (phi),
        .frozen_quad   (frozen_quad),
        .combine_done  (combine_done_w),
        .decode_done   (decode_done_w),
        .llr_A_flat         (llr_A),
        .met_A_flat         (met_A),
        .act_A         (act_A),
        .fork_A        (fork_A),
        .fork_vld_A    (fork_vld_A),
        .llr_B_flat         (llr_B),
        .met_B_flat         (met_B),
        .act_B         (act_B),
        .fork_B        (fork_B),
        .fork_vld_B    (fork_vld_B),
        .llr_C_flat         (llr_C),
        .met_C_flat         (met_C),
        .act_C         (act_C),
        .fork_C        (fork_C),
        .fork_vld_C    (fork_vld_C),
        .llr_D_flat         (llr_D),
        .met_D_flat         (met_D),
        .act_D         (act_D),
        .fork_D        (fork_D),
        .fork_vld_D    (fork_vld_D),
        .set_surviving (set_surviving_w),
        .surv_A        (surv_A_w),
        .surv_B        (surv_B_w),
        .surv_C        (surv_C_w),
        .surv_D        (surv_D_w),
        .best_A_idx    (best_A),
        .best_B_idx    (best_B),
        .best_C_idx    (best_C),
        .best_D_idx    (best_D)
    );

    // ── Output reconstruction ─────────────────────────────────────────────
    wire [`K-1:0] reorder_info_bits;

    bit_rev_reorder #(
        .N    (`N),
        .N_SUB(`N_SUB),
        .K    (`K),
        .FROZEN_U(FROZEN_U)
    ) u_reorder (
        .bits_A    (dbits_A[best_A*`N_SUB +: `N_SUB]),
        .bits_B    (dbits_B[best_B*`N_SUB +: `N_SUB]),
        .bits_C    (dbits_C[best_C*`N_SUB +: `N_SUB]),
        .bits_D    (dbits_D[best_D*`N_SUB +: `N_SUB]),
        .info_bits (reorder_info_bits)
    );

    // ── Top-level FSM: load → decode loop ─────────────────────────────────
    localparam [2:0]
        TS_IDLE      = 3'd0,
        TS_LOAD      = 3'd1,
        TS_STEP      = 3'd2,
        TS_WAIT_STEP = 3'd3,
        TS_COMBINE   = 3'd4,
        TS_ADVANCE   = 3'd5,
        TS_DONE      = 3'd6;

    reg [2:0] top_state;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            top_state   <= TS_IDLE;
            phi         <= 0;
            decode_done <= 0;
            step_start_r<= 0;
        end else begin
            step_start_r <= 0;
            decode_done  <= 0;

            case (top_state)
                TS_IDLE: begin
                    if (decode_start) begin
                        phi       <= 0;
                        top_state <= TS_STEP;
                    end
                end

                // ── Trigger sub-decoders for step phi ─────────────────────
                TS_STEP: begin
                    step_start_r <= 1;
                    top_state    <= TS_WAIT_STEP;
                end

                // ── Wait for all sub-decoders to finish step ───────────────
                TS_WAIT_STEP: begin
                    if (all_step_done)
                        top_state <= TS_COMBINE;
                end

                // ── Wait for combiner to finish ────────────────────────────
                TS_COMBINE: begin
                    if (decode_done_w) begin
                        top_state <= TS_DONE;
                    end else if (combine_done_w) begin
                        top_state <= TS_ADVANCE;
                    end
                end

                // ── Advance to next step ───────────────────────────────────
                TS_ADVANCE: begin
                    if (phi < `N_SUB - 1) begin
                        phi       <= phi + 1;
                        top_state <= TS_STEP;
                    end else begin
                        top_state <= TS_DONE;
                    end
                end

                TS_DONE: begin
                    info_bits   <= reorder_info_bits;
                    decode_done <= 1;
                    top_state   <= TS_IDLE;
                end

                default: top_state <= TS_IDLE;
            endcase
        end
    end

endmodule
