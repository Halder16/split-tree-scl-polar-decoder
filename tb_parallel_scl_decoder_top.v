// =============================================================================
// tb_parallel_scl_decoder_top.v  -  Codeword-only testbench
//
// Configuration follows polar_params.vh.
//
//   u[free position j] = info[j], frozen positions = 0
//   x = u * B_N * F^(kron n)   (bit reversal, then in-place XOR butterfly)
//   LLR = +4.0 for x=0, -4.0 for x=1
//   expected info_bits = info
//
// ── Test suite ────────────────────────────────────────────────────────────────
//   TC1  : info = 16'h0000  (all-zero information word)
//   TC2  : info = 16'hFFFF  (all-one information word)
//   TC3  : info = 16'hAAAA  (alternating 1010…)
//   TC4  : info = 16'h5555  (alternating 0101…)
//   TC5  : info = 16'h0001  (single LSB set)
//   TC6  : info = 16'h8000  (single MSB set)
//   TC7  : info = 16'h0F0F  (nibble pattern)
//   TC8  : info = 16'hF0F0  (nibble pattern complemented)
//   TC9  : info = 16'h1234  (arbitrary)
//   TC10 : info = 16'hDEAD  (arbitrary)
//   TC11 : info = 16'hBEEF  (arbitrary)
//   TC12 : info = 16'h55AA  (arbitrary)
// =============================================================================

`timescale 1ns/1ps
`include "polar_params.vh"

module tb_parallel_scl_decoder_top;

    // =========================================================================
    // Parameters
    // =========================================================================
    localparam N         = `N;          // 32
    localparam K         = `K;          // 16
    localparam N_SUB     = `N_SUB;      //  8
    localparam LOG2_N    = `LOG2_N;     //  5
    localparam LOG2_NSUB = `LOG2_NSUB;  //  3
    localparam L         = `LIST_SIZE;
    localparam LLR_W     = `LLR_WIDTH;  // 16


    // Noiseless LLR magnitude: 4.0 in Q5.10 = 4096
    localparam signed [LLR_W-1:0] LLR_POS =  16'sh1000;  // x=0 -> LLR > 0
    localparam signed [LLR_W-1:0] LLR_NEG = -16'sh1000;  // x=1 -> LLR < 0

    localparam CLK_HALF = 5;  // 10 ns period

    // Free v-positions: indices i where FROZEN_V[i]==0
    // FROZEN_V = 32'heee8e888 = 1110_1110_1110_1000_1110_1000_1000_1000
    // Bit i is FREE if FROZEN_V[i] == 0:
    //   i:  0  1  2  3  4  5  6  7  8  9 10 11 12 13 14 15
    //  fv:  0  0  0  1  0  0  0  1  0  0  0  1  0  1  1  1
    //      -> 0,1,2,4,5,6,8,9,10,12 are free in lower 16
    //   i: 16 17 18 19 20 21 22 23 24 25 26 27 28 29 30 31
    //  fv:  0  0  0  1  0  1  1  1  0  1  1  1  0  1  1  1
    //      -> 16,17,18,20,24,28 are free in upper 16
    // Total 16 free positions, ordered by index:
    // FREE_V[j] = position of info[j] in the encoder input u*B_N.
    localparam [N-1:0] FROZEN_SET = `FROZEN_U;
    integer FREE_V [0:K-1];
    integer fv_i, fv_n, fv_b;
    initial begin
        fv_n = 0;
        for (fv_i = 0; fv_i < N; fv_i = fv_i + 1)
            if (!((FROZEN_SET >> fv_i) & 1'b1)) begin
                FREE_V[fv_n] = 0;   // bit-reverse fv_i
                for (fv_b = 0; fv_b < LOG2_N; fv_b = fv_b + 1)
                    if ((fv_i >> fv_b) & 1)
                        FREE_V[fv_n] = FREE_V[fv_n] | (1 << (LOG2_N - 1 - fv_b));
                fv_n = fv_n + 1;
            end
    end

    // =========================================================================
    // DUT interface
    // =========================================================================
    reg                         clk;
    reg                         rst_n;
    reg                         llr_valid;
    reg signed [LLR_W-1:0]     llr_in;
    reg [LOG2_N-1:0]            llr_addr;
    reg                         decode_start;
    wire                        decode_done;
    wire [K-1:0]                info_bits;

    // =========================================================================
    // DUT instantiation
    // =========================================================================
    parallel_scl_decoder_top dut (
        .clk          (clk),
        .rst_n        (rst_n),
        .llr_valid    (llr_valid),
        .llr_in       (llr_in),
        .llr_addr     (llr_addr),
        .decode_start (decode_start),
        .decode_done  (decode_done),
        .info_bits    (info_bits)
    );

    // =========================================================================
    // Clock
    // =========================================================================
    initial clk = 1'b0;
    always #CLK_HALF clk = ~clk;

    // =========================================================================
    // Utility: 5-bit bit-reversal  (for B_N permutation with N=32, n=5)
    // =========================================================================
    function automatic [LOG2_N-1:0] bit_rev5;
        input integer x;
        integer k;
        reg [LOG2_N-1:0] r;
        begin
            r = 0;
            for (k = 0; k < LOG2_N; k = k + 1)
                r = r | (((x >> k) & 1) << (LOG2_N - 1 - k));
            bit_rev5 = r;
        end
    endfunction

    // =========================================================================
    // Utility: 3-bit bit-reversal  (for bitr_N4 inside bit_rev_reorder)
    // =========================================================================
    function automatic [LOG2_NSUB-1:0] bit_rev3;
        input integer x;
        integer k;
        reg [LOG2_NSUB-1:0] r;
        begin
            r = 0;
            for (k = 0; k < LOG2_NSUB; k = k + 1)
                r = r | (((x >> k) & 1) << (LOG2_NSUB - 1 - k));
            bit_rev3 = r;
        end
    endfunction

    // =========================================================================
    // encode_codeword
    //   Given info[K-1:0]:
    //     1. Build v: v[FREE_V[j]] = info[j], frozen positions = 0.
    //     2. Apply F^⊗n butterfly in-place on v to get x.
    //   Returns x[N-1:0].
    //   Also returns v[N-1:0] so the caller can compute expected output.
    // =========================================================================
    task encode_codeword;
        input  [K-1:0]  info;
        output [N-1:0]  v_out;   // v before butterfly (for expected calc)
        output [N-1:0]  x_out;   // encoded codeword
        integer j, stage, stride, ii, jj;
        reg [N-1:0] v, x;
        begin
            // Step 1: build v from info bits
            v = {N{1'b0}};
            for (j = 0; j < K; j = j + 1)
                v[FREE_V[j]] = info[j];

            // Step 2: F^⊗n butterfly (standard polar transform on v directly)
            // Note: the paper encodes as x = u·B_N·F^⊗n.
            // B_N maps u→v (v[i] = u[bit_rev5(i)]), so we just butterfly v.
            x = v;
            stage = 0;
            while ((1 << stage) < N) begin
                stride = 1 << stage;
                for (ii = 0; ii < N; ii = ii + (2*stride))
                    for (jj = 0; jj < stride; jj = jj + 1)
                        x[ii+jj] = x[ii+jj] ^ x[ii+jj+stride];
                stage = stage + 1;
            end

            v_out = v;
            x_out = x;
        end
    endtask


    // =========================================================================
    // apply_reset: assert rst_n low for 4 cycles then release
    // =========================================================================
    task apply_reset;
        begin
            rst_n        <= 1'b0;
            llr_valid    <= 1'b0;
            llr_in       <= 16'sd0;
            llr_addr     <= {LOG2_N{1'b0}};
            decode_start <= 1'b0;
            repeat (4) @(posedge clk);
            @(negedge clk);
            rst_n <= 1'b1;
            @(posedge clk);
        end
    endtask

    // =========================================================================
    // stream_and_decode
    //   Streams LLR array to DUT, pulses decode_start, waits for decode_done.
    //   timed_out = 1 if decode_done never fires within a parameter-scaled limit.
    // =========================================================================
    reg signed [LLR_W-1:0] llr_buf [0:N-1];

    // =========================================================================
    // Bookkeeping
    // =========================================================================
    integer pass_count;
    integer fail_count;
    integer noise_seed;

    function automatic real uniform01;
        input integer unused;
        integer r;
        begin
            r = $random(noise_seed);
            if (r < 0)
                r = -r;
            uniform01 = (r + 1.0) / 2147483649.0;
        end
    endfunction

    function automatic real gaussian01;
        input integer unused;
        real u1, u2;
        begin
            u1 = uniform01(0);
            u2 = uniform01(0);
            gaussian01 = $sqrt(-2.0 * $ln(u1)) * $cos(6.283185307179586 * u2);
        end
    endfunction

    function automatic signed [LLR_W-1:0] quantize_llr;
        input real llr_real;
        integer llr_int;
        begin
            llr_int = $rtoi(llr_real);
            if (llr_int > 32767)
                quantize_llr = 16'sh7fff;
            else if (llr_int < -32768)
                quantize_llr = -16'sh8000;
            else
                quantize_llr = llr_int[LLR_W-1:0];
        end
    endfunction

    task stream_and_decode;
        output timed_out;
        integer ii, cnt;
        begin
            // Stream all N LLRs
            for (ii = 0; ii < N; ii = ii + 1) begin
                @(negedge clk);
                llr_valid <= 1'b1;
                llr_addr  <= ii[LOG2_N-1:0];
                llr_in    <= llr_buf[ii];
            end
            @(negedge clk);
            llr_valid <= 1'b0;
            llr_in    <= 16'sd0;
            llr_addr  <= {LOG2_N{1'b0}};

            // Wait one posedge so LLR buffer is fully written
            @(posedge clk);

            // Pulse decode_start
            @(negedge clk); decode_start <= 1'b1;
            @(negedge clk); decode_start <= 1'b0;

            // Wait for decode_done
            timed_out = 1'b0;
            cnt = 0;
            while (!decode_done && cnt < (N * 2000)) begin
                @(posedge clk);
                cnt = cnt + 1;
            end
            if (!decode_done) begin
                $display("    [TIMEOUT] decode_done never fired");
                timed_out = 1'b1;
            end else begin
                // Let info_bits settle after the decode_done edge before checks.
                #1;
            end
        end
    endtask

    // =========================================================================
    // run_test
    //   Full encode→load→decode→check flow for a single info word.
    // =========================================================================
    task run_test;
        input [K-1:0]   info;
        input [127:0]   tc_name;   // label (padded string)
        integer j;
        reg [N-1:0]  v_word, x_word;
        reg [K-1:0]  expected;
        reg          timed_out;
        begin
            apply_reset;

            // Encode
            encode_codeword(info, v_word, x_word);

            // Build LLR array: llr[i] = +LLR_POS if x[i]==0, else LLR_NEG
            for (j = 0; j < N; j = j + 1)
                llr_buf[j] = (x_word[j] == 1'b0) ? LLR_POS : LLR_NEG;

            // Compute expected output via RTL model
            expected = info;

            // Run
            stream_and_decode(timed_out);

            // Check
            if (!timed_out && (info_bits === expected)) begin
                $display("  PASS  %-20s  info=0x%0h  got=0x%0h",
                         tc_name, info, info_bits);
                pass_count = pass_count + 1;
            end else if (timed_out) begin
                $display("  FAIL  %-20s  info=0x%0h  TIMEOUT",
                         tc_name, info);
                fail_count = fail_count + 1;
            end else begin
                $display("  FAIL  %-20s  info=0x%0h  got=0x%0h  expected=0x%0h",
                         tc_name, info, info_bits, expected);
                fail_count = fail_count + 1;
            end
        end
    endtask

    task fill_random_info;
        output [K-1:0] info;
        integer j;
        begin
            for (j = 0; j < K; j = j + 1)
                info[j] = ($random(noise_seed) & 1);
        end
    endtask

    task run_noisy_snr;
        input real ebn0_db;
        input integer frames;
        input [127:0] snr_name;
        integer frame_idx, j;
        integer bit_errors;
        integer frame_errors;
        integer frame_bit_errors;
        integer total_bits;
        reg [K-1:0] info;
        reg [N-1:0] v_word, x_word;
        reg [K-1:0] expected;
        reg timed_out;
        real rate;
        real ebn0_linear;
        real sigma;
        real tx_symbol;
        real rx_symbol;
        real llr_real;
        real ber;
        begin
            bit_errors  = 0;
            frame_errors = 0;
            total_bits  = frames * K;
            rate        = (1.0 * K) / (1.0 * N);
            ebn0_linear = 10.0 ** (ebn0_db / 10.0);
            sigma       = $sqrt(1.0 / (2.0 * rate * ebn0_linear));

            $display("\n--- Noisy AWGN sweep: %0s  Eb/N0=%0.2f dB  frames=%0d  sigma=%0.4f ---",
                     snr_name, ebn0_db, frames, sigma);

            for (frame_idx = 0; frame_idx < frames; frame_idx = frame_idx + 1) begin
                apply_reset;
                fill_random_info(info);
                encode_codeword(info, v_word, x_word);
                expected = info;

                for (j = 0; j < N; j = j + 1) begin
                    tx_symbol = (x_word[j] == 1'b0) ? 1.0 : -1.0;
                    rx_symbol = tx_symbol + sigma * gaussian01(0);
                    llr_real  = (2.0 * rx_symbol / (sigma * sigma)) * (1 << `LLR_FRAC);
                    llr_buf[j] = quantize_llr(llr_real);
                end

                stream_and_decode(timed_out);
                if (timed_out) begin
                    bit_errors = bit_errors + K;
                    frame_errors = frame_errors + 1;
                    $display("  NOISY frame=%0d  TIMEOUT  counted_errors=%0d", frame_idx, K);
                end else begin
                    frame_bit_errors = 0;
                    for (j = 0; j < K; j = j + 1) begin
                        if (info_bits[j] !== expected[j])
                            frame_bit_errors = frame_bit_errors + 1;
                    end
                    bit_errors = bit_errors + frame_bit_errors;
                    if (frame_bit_errors != 0)
                        frame_errors = frame_errors + 1;
                    $display("  NOISY frame=%0d  bit_errors=%0d / %0d", frame_idx, frame_bit_errors, K);
                end
            end

            ber = (1.0 * bit_errors) / (1.0 * total_bits);
            $display("  BER_SUMMARY  %0s  Eb/N0=%0.2f dB  frames=%0d  bit_errors=%0d/%0d  BER=%0.6e  FER=%0d/%0d",
                     snr_name, ebn0_db, frames, bit_errors, total_bits, ber, frame_errors, frames);
        end
    endtask

    // =========================================================================
    // Test execution
    // =========================================================================
    initial begin
        if ($test$plusargs("vcd")) $dumpfile("tb_parallel_scl_decoder_top.vcd");
        if ($test$plusargs("vcd")) $dumpvars(0, tb_parallel_scl_decoder_top);

        pass_count = 0;
        fail_count = 0;
        noise_seed = 32'h5eed_5120;

        $display("\n========== Parallel SCL Decoder Testbench (N=%0d, K=%0d, L=%0d) ==========", N, K, L);
        $display("  Format: PASS/FAIL  <test name>  info=<input>  got=<output>  [expected=<ref>]");
        $display("=======================================================================\n");

        // ------------------------------------------------------------------
        // TC1: All-zeros information word  →  all-zero codeword
        // ------------------------------------------------------------------
        run_test(16'h0000, "TC01_all_zeros");

        // ------------------------------------------------------------------
        // TC2: All-ones information word
        // ------------------------------------------------------------------
        run_test(16'hFFFF, "TC02_all_ones");

        // ------------------------------------------------------------------
        // TC3: Alternating 1010…1010
        // ------------------------------------------------------------------
        run_test(16'hAAAA, "TC03_alt_1010");

        // ------------------------------------------------------------------
        // TC4: Alternating 0101…0101
        // ------------------------------------------------------------------
        run_test(16'h5555, "TC04_alt_0101");

        // ------------------------------------------------------------------
        // TC5: Single bit set at position 0 (LSB of info)
        // ------------------------------------------------------------------
        run_test(16'h0001, "TC05_single_lsb");

        // ------------------------------------------------------------------
        // TC6: Single bit set at position 15 (MSB of info)
        // ------------------------------------------------------------------
        run_test(16'h8000, "TC06_single_msb");

        // ------------------------------------------------------------------
        // TC7: Low byte all-ones, high byte all-zeros
        // ------------------------------------------------------------------
        run_test(16'h00FF, "TC07_low_byte_ones");

        // ------------------------------------------------------------------
        // TC8: High byte all-ones, low byte all-zeros
        // ------------------------------------------------------------------
        run_test(16'hFF00, "TC08_high_byte_ones");

        // ------------------------------------------------------------------
        // TC9: Nibble pattern 0F0F
        // ------------------------------------------------------------------
        run_test(16'h0F0F, "TC09_nibble_0F0F");

        // ------------------------------------------------------------------
        // TC10: Nibble pattern F0F0
        // ------------------------------------------------------------------
        run_test(16'hF0F0, "TC10_nibble_F0F0");

        // ------------------------------------------------------------------
        // TC11: Arbitrary pattern 1234
        // ------------------------------------------------------------------
        run_test(16'h1234, "TC11_arb_1234");

        // ------------------------------------------------------------------
        // TC12: Arbitrary pattern DEAD
        // ------------------------------------------------------------------
        run_test(16'hDEAD, "TC12_arb_DEAD");

        // ------------------------------------------------------------------
        // TC13: Arbitrary pattern BEEF
        // ------------------------------------------------------------------
        run_test(16'hBEEF, "TC13_arb_BEEF");

        // ------------------------------------------------------------------
        // TC14: Arbitrary pattern 55AA (mixed)
        // ------------------------------------------------------------------
        run_test(16'h55AA, "TC14_arb_55AA");

        // ------------------------------------------------------------------
        // TC15: Walking ones: 16'h0001, shift left - MSB position
        //       (just the 0x0100 pattern for variety)
        // ------------------------------------------------------------------
        run_test(16'h0100, "TC15_walk_0100");

        // ------------------------------------------------------------------
        // TC16: Walking ones: 0x4000
        // ------------------------------------------------------------------
        run_test(16'h4000, "TC16_walk_4000");

        // ------------------------------------------------------------------
        // Summary
        // ------------------------------------------------------------------
        $display("\n=======================================================================");
        $display("  RESULTS: %0d / %0d tests passed",
                 pass_count, pass_count + fail_count);
        $display("=======================================================================\n");
        if (fail_count == 0)
            $display("  ALL TESTS PASSED\n");
        else
            $display("  %0d TEST(S) FAILED\n", fail_count);

        $display("\n==================== Noisy LLR BER Smoke Test ====================");
        $display("  BPSK AWGN LLRs, deterministic random seed = 0x%08h", noise_seed);
        $display("  Note: low Eb/N0 is expected to produce bit/frame errors.\n");
        run_noisy_snr(0.0, 3, "SNR_0p0dB");
        run_noisy_snr(2.0, 3, "SNR_2p0dB");
        run_noisy_snr(4.0, 3, "SNR_4p0dB");
        $display("\n====================================================================\n");

        $finish;
    end

    // =========================================================================
    // Watchdog: abort after 2M cycles to avoid infinite hangs
    // =========================================================================
    initial begin
        #((2*CLK_HALF) * 2_000_000);
        $display("[WATCHDOG] Cycle limit exceeded - aborting simulation.");
        $finish;
    end

endmodule
