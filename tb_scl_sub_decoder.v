// =============================================================================
// tb_scl_sub_decoder.v  -  Isolated unit testbench for scl_sub_decoder
//
// Configuration mirrors one component of the full parallel decoder:
//   N_SUB = 8, L = 2, LLR_WIDTH = 16 (Q5.10)
//
// ── Patches vs original TB ────────────────────────────────────────────────
//
//   PATCH 1 - FROZEN_MASK corrected to 8'h03.
//     Original used 8'h88 (bits 3,7 frozen) which does not match the
//     Python _initialize_frozen_bits() output for N_SUB=8, K_SUB=6,
//     design_epsilon=0.5, seed=42.
//     Python channel_order_descending = [7,6,5,3,4,2,1,0] → the two
//     *worst* channels are indices 1 and 0, so FROZEN_MASK = 8'b00000011
//     = 8'h03.
//
//   PATCH 2 - FREE_POS now follows channel_order_descending.
//     Python places info[i] at padded[order[i]], so:
//       info[0] → position 7  (best channel)
//       info[1] → position 6
//       info[2] → position 5
//       info[3] → position 3
//       info[4] → position 4
//       info[5] → position 2
//     Original TB used natural-order free positions {0,1,2,4,5,6} which
//     does not match.
//
//   PATCH 3 - bit_rev_order permutation applied after the butterfly.
//     Python ends encode() with:
//       coded = [padded[bit_rev_order[i]] for i in range(N)]
//     For N_SUB=8: bit_rev_order = [0,4,2,6,1,5,3,7].
//     Original TB omitted this permutation entirely.
//
// ── Derived constants (Python, n=3, epsilon=0.5, seed=42) ─────────────────
//   channel_order_descending : [7, 6, 5, 3, 4, 2, 1, 0]
//   bit_rev_order            : [0, 4, 2, 6, 1, 5, 3, 7]
//   FROZEN_MASK              : 8'h03  (positions 0 and 1 frozen)
//   K_SUB                   : 6
//
// ── Test suite ────────────────────────────────────────────────────────────
//   TC01  : info_sub = 6'b000000  (all-zero)
//   TC02  : info_sub = 6'b111111  (all-one)
//   TC03  : info_sub = 6'b101010  (alternating)
//   TC04  : info_sub = 6'b010101  (alternating complement)
//   TC05  : info_sub = 6'b000001  (single LSB set)
//   TC06  : info_sub = 6'b100000  (single MSB set)
//   TC07  : info_sub = 6'b001100  (middle bits)
//   TC08  : info_sub = 6'b110011  (outer bits)
//   TC09  : info_sub = 6'b011010  (arbitrary 1)
//   TC10  : info_sub = 6'b101101  (arbitrary 2)
//   TC11  : info_sub = 6'b110110  (arbitrary 3)
//   TC12  : info_sub = 6'b001011  (arbitrary 4)
//   TC13  : info_sub = 6'b111000  (upper half ones)
//   TC14  : info_sub = 6'b000111  (lower half ones)
//   TC15  : info_sub = 6'b100101  (walk pattern)
//   TC16  : info_sub = 6'b011110  (walk pattern complement)
// =============================================================================

`timescale 1ns/1ps
`include "polar_params.vh"

module tb_scl_sub_decoder;

    // =========================================================================
    // Parameters matching one scl_sub_decoder instance
    // =========================================================================
    localparam N_SUB     = `N_SUB;       // 8
    localparam LSUB      = `LOG2_NSUB;   // 3
    localparam L         = `LIST_SIZE;   // 2
    localparam LOG2_L    = `LOG2_LIST;   // 1
    localparam LOG2_L2   = `LOG2_LIST2;  // 2  (bits to index 2*L slots)
    localparam W         = `LLR_WIDTH;   // 16
    localparam PMW       = `PM_WIDTH;    // 32

    // PATCH 1: corrected frozen mask.
    // Python _initialize_frozen_bits(): N=8, K_SUB=6, epsilon=0.5, seed=42
    //   channel_order_descending = [7,6,5,3,4,2,1,0]
    //   worst 2 channels → positions 1 and 0 are frozen
    //   FROZEN_MASK = 8'b00000011 = 8'h03
    localparam [N_SUB-1:0] FROZEN_MASK = 8'h03;

    // Noiseless LLR magnitude: 4.0 in Q5.10 = 4096
    localparam signed [W-1:0] LLR_POS =  16'sh1000;
    localparam signed [W-1:0] LLR_NEG = -16'sh1000;

    localparam CLK_HALF = 5;  // 10 ns period

    // PATCH 2: FREE_POS follows channel_order_descending, not natural order.
    // channel_order_descending[:6] = [7, 6, 5, 3, 4, 2]
    // info[j] is placed at padded[FREE_POS[j]] before the polar transform.
    localparam K_SUB = 6;
    integer FREE_POS [0:K_SUB-1];
    initial begin
        FREE_POS[0] = 7;   // best channel  (order[0])
        FREE_POS[1] = 6;   //               (order[1])
        FREE_POS[2] = 5;   //               (order[2])
        FREE_POS[3] = 3;   //               (order[3])
        FREE_POS[4] = 4;   //               (order[4])
        FREE_POS[5] = 2;   // 6th best      (order[5])
    end

    // PATCH 3: bit_rev_order for N_SUB=8 (n=3).
    // bit_rev_order[i] = bit-reverse of i in 3 bits.
    //   [0,4,2,6,1,5,3,7]
    integer BIT_REV [0:N_SUB-1];
    initial begin
        BIT_REV[0] = 0;
        BIT_REV[1] = 4;
        BIT_REV[2] = 2;
        BIT_REV[3] = 6;
        BIT_REV[4] = 1;
        BIT_REV[5] = 5;
        BIT_REV[6] = 3;
        BIT_REV[7] = 7;
    end

    // =========================================================================
    // DUT interface
    // =========================================================================
    reg                            clk;
    reg                            rst_n;

    reg                            load_llr;
    reg  [LSUB-1:0]                llr_load_addr;
    reg  signed [W-1:0]            llr_in;

    reg                            step_start;
    reg  [LSUB-1:0]                phi;
    wire                           step_done;

    wire [W*(2*L)-1:0]             leaf_llr_flat;
    wire [PMW*(2*L)-1:0]           path_metric_flat;
    wire [(2*L)-1:0]               path_active;

    reg                            set_surviving;
    reg  [L*LOG2_L2-1:0]           surviving;

    wire [N_SUB*(2*L)-1:0]         decoded_bits;

    // =========================================================================
    // DUT instantiation
    // =========================================================================
    scl_sub_decoder #(
        .N_SUB      (N_SUB),
        .LSUB       (LSUB),
        .L          (L),
        .LOG2_L     (LOG2_L),
        .LOG2_L2    (LOG2_L2),
        .W          (W),
        .PMW        (PMW),
        .FROZEN_MASK(FROZEN_MASK)
    ) dut (
        .clk             (clk),
        .rst_n           (rst_n),
        .load_llr        (load_llr),
        .llr_load_addr   (llr_load_addr),
        .llr_in          (llr_in),
        .step_start      (step_start),
        .phi             (phi),
        .step_done       (step_done),
        .leaf_llr_flat   (leaf_llr_flat),
        .path_metric_flat(path_metric_flat),
        .path_active     (path_active),
        .fork_slot_flat  (),
        .fork_valid      (),
        .set_surviving   (set_surviving),
        .surviving       (surviving),
        .decoded_bits    (decoded_bits)
    );

    // =========================================================================
    // Clock
    // =========================================================================
    initial clk = 1'b0;
    always #CLK_HALF clk = ~clk;

    // =========================================================================
    // encode_sub
    //   Matches Python PolarCode.encode() exactly for the sub-block case
    //   (no CRC, info_length=K_SUB=6, n=3, N=8).
    //
    //   Step 1: scatter info bits using channel_order_descending ordering.
    //             padded[FREE_POS[j]] = info[j]   (FREE_POS = order[:K_SUB])
    //             frozen positions (FREE_POS not in set) stay 0.
    //   Step 2: apply polar transform in-place (small-to-large stride,
    //             matching Python's iteration order).
    //   Step 3: PATCH 3 - apply bit_rev_order permutation to get coded[].
    //             coded[i] = padded[BIT_REV[i]]
    //
    //   v_out : the pre-transform word (what the decoder should recover)
    //   x_out : the transmitted codeword (used to build noiseless LLRs)
    // =========================================================================
    task encode_sub;
        input  [K_SUB-1:0] info;
        output [N_SUB-1:0] v_out;
        output [N_SUB-1:0] x_out;
        integer j, stage, stride, ii, jj;
        reg [N_SUB-1:0] padded;
        reg [N_SUB-1:0] coded;
        begin
            // Step 1: scatter into reliability-ordered free positions
            padded = {N_SUB{1'b0}};
            for (j = 0; j < K_SUB; j = j + 1)
                padded[FREE_POS[j]] = info[j];

            v_out = padded;   // save pre-transform word for comparison

            // Step 2: polar transform (F^⊗3, small stride first)
            stage = 0;
            while ((1 << stage) < N_SUB) begin
                stride = 1 << stage;
                for (ii = 0; ii < N_SUB; ii = ii + (2*stride))
                    for (jj = 0; jj < stride; jj = jj + 1)
                        padded[ii+jj] = padded[ii+jj] ^ padded[ii+jj+stride];
                stage = stage + 1;
            end

            // Step 3: bit-reversal permutation (PATCH 3)
            for (j = 0; j < N_SUB; j = j + 1)
                coded[j] = padded[BIT_REV[j]];

            x_out = coded;
        end
    endtask

    // =========================================================================
    // apply_reset
    // =========================================================================
    task apply_reset;
        begin
            rst_n         <= 1'b0;
            load_llr      <= 1'b0;
            llr_load_addr <= {LSUB{1'b0}};
            llr_in        <= 16'sd0;
            step_start    <= 1'b0;
            phi           <= {LSUB{1'b0}};
            set_surviving <= 1'b0;
            surviving     <= {L*LOG2_L2{1'b0}};
            repeat (4) @(posedge clk);
            @(negedge clk);
            rst_n <= 1'b1;
            @(posedge clk);
        end
    endtask

    // =========================================================================
    // load_llrs_task
    //   Streams N_SUB LLRs into the DUT via the load_llr interface.
    //   llr_buf must be populated before calling.
    // =========================================================================
    reg signed [W-1:0] llr_buf [0:N_SUB-1];

    // =========================================================================
    // Bookkeeping
    // =========================================================================
    integer pass_count;
    integer fail_count;

    task load_llrs_task;
        integer ii;
        begin
            for (ii = 0; ii < N_SUB; ii = ii + 1) begin
                @(negedge clk);
                load_llr      <= 1'b1;
                llr_load_addr <= ii[LSUB-1:0];
                llr_in        <= llr_buf[ii];
            end
            @(negedge clk);
            load_llr      <= 1'b0;
            llr_in        <= 16'sd0;
            llr_load_addr <= {LSUB{1'b0}};
            @(posedge clk);
        end
    endtask

    // =========================================================================
    // select_surviving_paths
    //   After each step_done, pick the L best physical slots from
    //   path_active / path_metric_flat and build the surviving[] vector.
    //   Simple selection sort over the 2*L physical slots.
    //
    //   surviving[l*LOG2_L2 +: LOG2_L2] = physical slot for logical path l
    //   (best / lowest metric first).
    // =========================================================================
    task select_surviving_paths;
        output [L*LOG2_L2-1:0] surv_out;
        integer sl, best_idx, cand;
        reg signed [PMW-1:0] best_met, cand_met;
        reg [(2*L)-1:0] used;
        reg [LOG2_L2-1:0] chosen [0:L-1];
        begin
            used = {(2*L){1'b0}};
            for (sl = 0; sl < L; sl = sl + 1) begin
                best_idx = -1;
                best_met = {1'b0, {(PMW-1){1'b1}}};  // max positive = worst metric
                for (cand = 0; cand < 2*L; cand = cand + 1) begin
                    if (path_active[cand] && !used[cand]) begin
                        cand_met = $signed(path_metric_flat[cand*PMW +: PMW]);
                        if (best_idx < 0 || cand_met < best_met) begin
                            best_met = cand_met;
                            best_idx = cand;
                        end
                    end
                end
                if (best_idx < 0)
                    chosen[sl] = chosen[sl > 0 ? sl-1 : 0];
                else begin
                    chosen[sl] = best_idx[LOG2_L2-1:0];
                    used[best_idx] = 1'b1;
                end
            end
            // Pack: logical path 0 in LSBs, logical path 1 next
            surv_out = {chosen[1], chosen[0]};
        end
    endtask

    // =========================================================================
    // run_one_step
    //   Pulses step_start for the given phi, waits for step_done,
    //   then (while still in S_SURVIVE) drives set_surviving for one cycle.
    // =========================================================================
    task run_one_step;
        input [LSUB-1:0]    phi_in;
        input                is_last;
        output               timed_out;
        integer cnt;
        reg [L*LOG2_L2-1:0] surv_vec;
        begin
            @(negedge clk);
            phi        <= phi_in;
            step_start <= 1'b1;
            @(negedge clk);
            step_start <= 1'b0;

            timed_out = 1'b0;
            cnt = 0;
            while (!step_done && cnt < 2000) begin
                @(posedge clk);
                cnt = cnt + 1;
            end
            if (!step_done) begin
                $display("    [TIMEOUT] step_done never fired for phi=%0d", phi_in);
                timed_out = 1'b1;
            end

            if (!timed_out) begin
                select_surviving_paths(surv_vec);
                @(negedge clk);
                set_surviving <= 1'b1;
                surviving     <= surv_vec;
                @(negedge clk);
                set_surviving <= 1'b0;
                cnt = 0;
                while (step_done && cnt < 100) begin
                    @(posedge clk);
                    cnt = cnt + 1;
                end
            end
        end
    endtask

    // =========================================================================
    // run_test
    //   Full encode → load → step-by-step decode → check flow.
    //   Compares decoded v_sub (pre-transform word) against original.
    // =========================================================================
    task run_test;
        input [K_SUB-1:0] info;
        input [127:0]     tc_name;
        integer p, best_slot_idx;
        reg [N_SUB-1:0]  v_word, x_word;
        reg signed [PMW-1:0] best_met, cand_met;
        reg [N_SUB-1:0]  got_bits;
        reg              timed_out_any;
        reg              step_to;
        begin
            apply_reset;

            encode_sub(info, v_word, x_word);

            // Build noiseless LLRs from transmitted codeword x_word.
            // LLR convention: positive → bit 0, negative → bit 1.
            for (p = 0; p < N_SUB; p = p + 1)
                llr_buf[p] = (x_word[p] == 1'b0) ? LLR_POS : LLR_NEG;

            load_llrs_task;

            timed_out_any = 1'b0;
            for (p = 0; p < N_SUB; p = p + 1) begin
                if (!timed_out_any) begin
                    run_one_step(p[LSUB-1:0], (p == N_SUB-1), step_to);
                    if (step_to) timed_out_any = 1'b1;
                end
            end

            // Pick the best surviving physical slot (lowest metric)
            best_slot_idx = surviving[0 +: LOG2_L2];
            best_met      = $signed(path_metric_flat[surviving[0 +: LOG2_L2]*PMW +: PMW]);
            for (p = 1; p < 2*L; p = p + 1) begin
                if (path_active[p]) begin
                    cand_met = $signed(path_metric_flat[p*PMW +: PMW]);
                    if (cand_met < best_met) begin
                        best_met      = cand_met;
                        best_slot_idx = p;
                    end
                end
            end

            got_bits = decoded_bits[best_slot_idx*N_SUB +: N_SUB];

            if (!timed_out_any && (got_bits === v_word)) begin
                $display("  PASS  %-22s  info=6'b%06b  v=%08b  got=%08b",
                         tc_name, info, v_word, got_bits);
                pass_count = pass_count + 1;
            end else if (timed_out_any) begin
                $display("  FAIL  %-22s  info=6'b%06b  TIMEOUT",
                         tc_name, info);
                fail_count = fail_count + 1;
            end else begin
                $display("  FAIL  %-22s  info=6'b%06b  v=%08b  got=%08b  MISMATCH",
                         tc_name, info, v_word, got_bits);
                fail_count = fail_count + 1;
            end
        end
    endtask

    // =========================================================================
    // Test execution
    // =========================================================================
    initial begin
        if ($test$plusargs("vcd")) $dumpfile("tb_scl_sub_decoder.vcd");
        if ($test$plusargs("vcd")) $dumpvars(0, tb_scl_sub_decoder);

        pass_count = 0;
        fail_count = 0;

        $display("\n======== SCL Sub-Decoder Unit Testbench (N_SUB=8, K_SUB=6, L=2) ========");
        $display("  FROZEN_MASK = 8'h03  (bits 0,1 frozen; free order = {7,6,5,3,4,2})");
        $display("  Format: PASS/FAIL  <test>  info=<6-bit>  v=<8-bit v_sub>  got=<decoded>");
        $display("=========================================================================\n");

        run_test(6'b000000, "TC01_all_zeros");
        run_test(6'b111111, "TC02_all_ones");
        run_test(6'b101010, "TC03_alt_101010");
        run_test(6'b010101, "TC04_alt_010101");
        run_test(6'b000001, "TC05_single_lsb");
        run_test(6'b100000, "TC06_single_msb");
        run_test(6'b001100, "TC07_middle_bits");
        run_test(6'b110011, "TC08_outer_bits");
        run_test(6'b011010, "TC09_arb_011010");
        run_test(6'b101101, "TC10_arb_101101");
        run_test(6'b110110, "TC11_arb_110110");
        run_test(6'b001011, "TC12_arb_001011");
        run_test(6'b111000, "TC13_upper_half");
        run_test(6'b000111, "TC14_lower_half");
        run_test(6'b100101, "TC15_walk_100101");
        run_test(6'b011110, "TC16_walk_011110");

        $display("\n=========================================================================");
        $display("  RESULTS: %0d / %0d tests passed", pass_count, pass_count + fail_count);
        $display("=========================================================================\n");
        if (fail_count == 0)
            $display("  ALL TESTS PASSED\n");
        else
            $display("  %0d TEST(S) FAILED\n", fail_count);

        $finish;
    end

    // =========================================================================
    // Watchdog
    // =========================================================================
    initial begin
        #((2*CLK_HALF) * 500_000);
        $display("[WATCHDOG] Cycle limit exceeded - aborting simulation.");
        $finish;
    end

endmodule
