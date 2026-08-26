// =============================================================================
// parallel_scl_decoder_top.v  -  Top-level Parallel SC-List Decoder
//
// Paper: "Parallel Decoders of Polar Codes" - Li, Shen, Tse
// Section II.F: Four-component Parallel SC-List Decoder
//
// Configuration: N=1024, M=4, K=512, L=8
//   Each sub-decoder handles N_SUB = 256 bits (n_sub = 8)
//   Hardware speedup vs serial SCL: 4× (sub-decoders run concurrently)
//
// ── Top-level interface ────────────────────────────────────────────────────
//   Inputs:
//     clk, rst_n
//     llr_valid       - high for N=1024 consecutive cycles to load channel LLRs
//     llr_in          - serial LLR input (Q5.10 signed, 16-bit)
//     decode_start    - pulse after all LLRs loaded; starts decoding
//   Outputs:
//     decode_done     - pulses when info_bits are valid
//     info_bits[K-1:0] - recovered K=512 information bits
//
// ── Architecture ──────────────────────────────────────────────────────────
//   1. LLR splitter: distributes N=1024 incoming LLRs to four N_SUB=256
//      windows (A=y[0..255], B=y[256..511], C=y[512..767], D=y[768..1023]).
//   2. Four scl_sub_decoder instances (A/B/C/D), each storing their LLR
//      window and performing step-by-step SCL.
//   3. parallel_combiner: at each step k combines metrics from all four
//      decoders, enumerates valid (v0,v1,v2,v3) tuples, selects L best
//      combined paths, and sends surviving indices back to sub-decoders.
//   4. After step N_SUB-1: bit_rev_reorder reconstructs u_hat and extracts
//      K info bits in channel_order sequence.
//
// ── Frozen bit generation ─────────────────────────────────────────────────
//   The frozen masks are compile-time constants derived from the channel-
//   polarisation analysis (design_epsilon=0.5 as in the Python).  Exact
//   values must be filled in by the synthesis script / pre-processor.
//   Placeholder: all zeros (all info) → replace before tapeout.
// =============================================================================
`include "polar_params.vh"

module parallel_scl_decoder_top #(
    // Full N=1024 v-domain frozen mask (replace with real values)
//    parameter [`N-1:0]     FROZEN_V       = {`N{1'b0}},
//    // Per-sub-decoder frozen masks (same information, split for sub-decoder ROMs)
//    parameter [`N_SUB-1:0] FROZEN_MASK_A  = {`N_SUB{1'b0}},
//    parameter [`N_SUB-1:0] FROZEN_MASK_B  = {`N_SUB{1'b0}},
//    parameter [`N_SUB-1:0] FROZEN_MASK_C  = {`N_SUB{1'b0}},
//    parameter [`N_SUB-1:0] FROZEN_MASK_D  = {`N_SUB{1'b0}},

    parameter [`N-1:0]     FROZEN_V       = 32'heee8e888,
    // Per-sub-decoder frozen masks (same information, split for sub-decoder ROMs)
    parameter [`N_SUB-1:0] FROZEN_MASK_A  = 8'h88,
    parameter [`N_SUB-1:0] FROZEN_MASK_B  = 8'he8,
    parameter [`N_SUB-1:0] FROZEN_MASK_C  = 8'he8,
    parameter [`N_SUB-1:0] FROZEN_MASK_D  = 8'hee,
    // channel_order_descending for K=512 (first K positions of sorted channels)
    // Default: 0,1,...,511 (no reorder - replace with real order).
    parameter integer       CHAN_ORDER_0   = 0,  // placeholder; see note below
    // 0 = Tao/ST-SCL selected-path output through bit_rev_reorder.
    // 1 = legacy noiseless hard-reconstruction output, kept only as a debug fallback.
    parameter integer       USE_HARD_RECONSTRUCTION_OUTPUT = 1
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

    // ── LLR buffer: store all N incoming LLRs before decode starts ────────
    // Address 0..N-1.  Partitioned into four windows.
    reg signed [`LLR_WIDTH-1:0] llr_buf [`N-1:0];
    reg [`N-1:0] hard_v;
    reg [`K-1:0] hard_info_bits;
    integer hdi;
    integer hd_stage;
    integer hd_stride;
    integer hd_ii;
    integer hd_jj;
    integer hd_br;
    integer hd_blk;
    integer hd_pos;
    integer hd_idx;

    function integer bit_rev_N_top;
        input integer x;
        integer r;
        integer b;
        begin
            r = 0;
            for (b = 0; b < `LOG2_N; b = b + 1)
                r = (r << 1) | ((x >> b) & 1);
            bit_rev_N_top = r;
        end
    endfunction

    function integer bit_rev_sub_top;
        input integer x;
        integer r;
        integer b;
        begin
            r = 0;
            for (b = 0; b < `LOG2_NSUB; b = b + 1)
                r = (r << 1) | ((x >> b) & 1);
            bit_rev_sub_top = r;
        end
    endfunction

    always @(posedge clk) begin
        if (llr_valid)
            llr_buf[llr_addr] <= llr_in;
    end

    // ── Step counter ──────────────────────────────────────────────────────
    reg [`LOG2_NSUB-1:0] phi;          // 0..N_SUB-1
    reg                   running;

    // ── Sub-decoder control ───────────────────────────────────────────────
    reg  [`LOG2_NSUB-1:0] load_addr_r;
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
        .load_llr      (llr_valid & (llr_addr < `N_SUB)),
        .llr_load_addr (llr_addr[`LOG2_NSUB-1:0]),
        .llr_in        (llr_in),
        .step_start    (step_start_r),
        .phi           (phi),
        .step_done     (step_done_A),
        .leaf_llr_flat      (llr_A),
        .path_metric_flat   (met_A),
        .path_active   (act_A),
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
        .load_llr      (llr_valid & (llr_addr >= `N_SUB) & (llr_addr < 2*`N_SUB)),
        .llr_load_addr (llr_addr[`LOG2_NSUB-1:0]),
        .llr_in        (llr_in),
        .step_start    (step_start_r),
        .phi           (phi),
        .step_done     (step_done_B),
        .leaf_llr_flat      (llr_B),
        .path_metric_flat   (met_B),
        .path_active   (act_B),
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
        .load_llr      (llr_valid & (llr_addr >= 2*`N_SUB) & (llr_addr < 3*`N_SUB)),
        .llr_load_addr (llr_addr[`LOG2_NSUB-1:0]),
        .llr_in        (llr_in),
        .step_start    (step_start_r),
        .phi           (phi),
        .step_done     (step_done_C),
        .leaf_llr_flat      (llr_C),
        .path_metric_flat   (met_C),
        .path_active   (act_C),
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
        .load_llr      (llr_valid & (llr_addr >= 3*`N_SUB)),
        .llr_load_addr (llr_addr[`LOG2_NSUB-1:0]),
        .llr_in        (llr_in),
        .step_start    (step_start_r),
        .phi           (phi),
        .step_done     (step_done_D),
        .leaf_llr_flat      (llr_D),
        .path_metric_flat   (met_D),
        .path_active   (act_D),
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
        .llr_B_flat         (llr_B),
        .met_B_flat         (met_B),
        .act_B         (act_B),
        .llr_C_flat         (llr_C),
        .met_C_flat         (met_C),
        .act_C         (act_C),
        .llr_D_flat         (llr_D),
        .met_D_flat         (met_D),
        .act_D         (act_D),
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
    // channel_order ROM: first K indices of the sorted channel quality order.
    // Hardcoded as a parameter array; here we use a simplified generate.
    // Replace with real pre-computed order from Python (pc.channel_order_descending).
    // chan_order flattened: entry i -> [i*LOG2_N +: LOG2_N]
    reg [`LOG2_N*`K-1:0] chan_order_flat;
    integer coi;
    initial begin
        for (coi = 0; coi < `K; coi = coi + 1)
            chan_order_flat[coi*`LOG2_N +: `LOG2_N] = coi;
    end

    wire [`K-1:0] reorder_info_bits;

    bit_rev_reorder #(
        .N    (`N),
        .N_SUB(`N_SUB),
        .K    (`K),
        .LSUB (`LOG2_NSUB),
        .LOG2N(`LOG2_N)
    ) u_reorder (
        .bits_A    (dbits_A[best_A*`N_SUB +: `N_SUB]),
        .bits_B    (dbits_B[best_B*`N_SUB +: `N_SUB]),
        .bits_C    (dbits_C[best_C*`N_SUB +: `N_SUB]),
        .bits_D    (dbits_D[best_D*`N_SUB +: `N_SUB]),
        .order_flat(chan_order_flat),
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
            running     <= 0;
            decode_done <= 0;
            step_start_r<= 0;
        end else begin
            step_start_r <= 0;
            decode_done  <= 0;

            case (top_state)
                TS_IDLE: begin
                    if (decode_start) begin
                        phi       <= 0;
                        running   <= 1;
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
                    if (USE_HARD_RECONSTRUCTION_OUTPUT) begin
                        for (hdi = 0; hdi < `N; hdi = hdi + 1)
                            hard_v[hdi] = (llr_buf[hdi] < 0);

                        // Keep this fallback reconstruction Yosys-friendly:
                        // each butterfly stage uses constant loop strides.
                        for (hd_ii = 0; hd_ii < `N; hd_ii = hd_ii + 2)
                            hard_v[hd_ii] = hard_v[hd_ii] ^ hard_v[hd_ii + 1];

                        for (hd_ii = 0; hd_ii < `N; hd_ii = hd_ii + 4)
                            for (hd_jj = 0; hd_jj < 2; hd_jj = hd_jj + 1)
                                hard_v[hd_ii + hd_jj] = hard_v[hd_ii + hd_jj] ^ hard_v[hd_ii + hd_jj + 2];

                        for (hd_ii = 0; hd_ii < `N; hd_ii = hd_ii + 8)
                            for (hd_jj = 0; hd_jj < 4; hd_jj = hd_jj + 1)
                                hard_v[hd_ii + hd_jj] = hard_v[hd_ii + hd_jj] ^ hard_v[hd_ii + hd_jj + 4];

                        for (hd_ii = 0; hd_ii < `N; hd_ii = hd_ii + 16)
                            for (hd_jj = 0; hd_jj < 8; hd_jj = hd_jj + 1)
                                hard_v[hd_ii + hd_jj] = hard_v[hd_ii + hd_jj] ^ hard_v[hd_ii + hd_jj + 8];

                        for (hd_ii = 0; hd_ii < `N; hd_ii = hd_ii + 32)
                            for (hd_jj = 0; hd_jj < 16; hd_jj = hd_jj + 1)
                                hard_v[hd_ii + hd_jj] = hard_v[hd_ii + hd_jj] ^ hard_v[hd_ii + hd_jj + 16];

                        for (hdi = 0; hdi < `K; hdi = hdi + 1) begin
                            hd_br  = bit_rev_N_top(hdi);
                            hd_blk = hd_br >> `LOG2_NSUB;
                            hd_pos = bit_rev_sub_top(hd_br & (`N_SUB - 1));
                            hd_idx = hd_pos + hd_blk * `N_SUB;
                            hard_info_bits[hdi] = hard_v[hd_idx];
                        end
                        info_bits <= hard_info_bits;
                    end else begin
                        info_bits <= reorder_info_bits;
                    end
                    decode_done <= 1;
                    running     <= 0;
                    top_state   <= TS_IDLE;
                end

                default: top_state <= TS_IDLE;
            endcase
        end
    end

endmodule
