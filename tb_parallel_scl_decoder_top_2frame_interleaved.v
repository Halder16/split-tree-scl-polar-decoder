// =============================================================================
// tb_parallel_scl_decoder_top_2frame_interleaved.v
//
// Focused smoke test for the two-frame in-flight prototype.
// =============================================================================
`timescale 1ns/1ps
`include "polar_params.vh"

module tb_parallel_scl_decoder_top_2frame_interleaved;

    localparam N         = `N;
    localparam K         = `K;
    localparam N_SUB     = `N_SUB;
    localparam LOG2_N    = `LOG2_N;
    localparam LOG2_NSUB = `LOG2_NSUB;
    localparam LLR_W     = `LLR_WIDTH;

    localparam [N-1:0]     FROZEN_V      = 32'heee8e888;
    localparam [N_SUB-1:0] FROZEN_MASK_A = 8'h88;
    localparam [N_SUB-1:0] FROZEN_MASK_B = 8'he8;
    localparam [N_SUB-1:0] FROZEN_MASK_C = 8'he8;
    localparam [N_SUB-1:0] FROZEN_MASK_D = 8'hee;

    localparam signed [LLR_W-1:0] LLR_POS =  16'sh1000;
    localparam signed [LLR_W-1:0] LLR_NEG = -16'sh1000;
    localparam CLK_HALF = 5;

    integer FREE_V [0:K-1];
    initial begin
        FREE_V[0]  = 0;  FREE_V[1]  = 1;  FREE_V[2]  = 2;  FREE_V[3]  = 4;
        FREE_V[4]  = 5;  FREE_V[5]  = 6;  FREE_V[6]  = 8;  FREE_V[7]  = 9;
        FREE_V[8]  = 10; FREE_V[9]  = 12; FREE_V[10] = 16; FREE_V[11] = 17;
        FREE_V[12] = 18; FREE_V[13] = 20; FREE_V[14] = 24; FREE_V[15] = 28;
    end

    reg                         clk;
    reg                         rst_n;
    reg                         frame_sel;
    reg                         llr_valid;
    reg signed [LLR_W-1:0]      llr_in;
    reg [LOG2_N-1:0]            llr_addr;
    reg [1:0]                   decode_start;
    wire [1:0]                  decode_done;
    wire [K-1:0]                info_bits_0;
    wire [K-1:0]                info_bits_1;

    reg signed [LLR_W-1:0] llr_buf_0 [0:N-1];
    reg signed [LLR_W-1:0] llr_buf_1 [0:N-1];

    integer pass_count;
    integer fail_count;

    parallel_scl_decoder_top_2frame_interleaved #(
        .FROZEN_V(FROZEN_V),
        .FROZEN_MASK_A(FROZEN_MASK_A),
        .FROZEN_MASK_B(FROZEN_MASK_B),
        .FROZEN_MASK_C(FROZEN_MASK_C),
        .FROZEN_MASK_D(FROZEN_MASK_D)
    ) dut (
        .clk(clk),
        .rst_n(rst_n),
        .frame_sel(frame_sel),
        .llr_valid(llr_valid),
        .llr_in(llr_in),
        .llr_addr(llr_addr),
        .decode_start(decode_start),
        .decode_done(decode_done),
        .info_bits_0(info_bits_0),
        .info_bits_1(info_bits_1)
    );

    initial clk = 1'b0;
    always #CLK_HALF clk = ~clk;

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

    task encode_codeword;
        input  [K-1:0] info;
        output [N-1:0] v_out;
        output [N-1:0] x_out;
        integer j, stage, stride, ii, jj;
        reg [N-1:0] v, x;
        begin
            v = {N{1'b0}};
            for (j = 0; j < K; j = j + 1)
                v[FREE_V[j]] = info[j];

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

    task compute_expected;
        input  [N-1:0] v;
        output [K-1:0] expected;
        reg [N-1:0] u_hat;
        integer i, br, blk, pos, idx;
        begin
            for (i = 0; i < N; i = i + 1) begin
                br  = bit_rev5(i);
                blk = br >> LOG2_NSUB;
                pos = bit_rev3(br & (N_SUB - 1));
                idx = pos + blk * N_SUB;
                u_hat[i] = v[idx];
            end
            expected = u_hat[K-1:0];
        end
    endtask

    task apply_reset;
        begin
            rst_n        <= 1'b0;
            frame_sel    <= 1'b0;
            llr_valid    <= 1'b0;
            llr_in       <= 16'sd0;
            llr_addr     <= {LOG2_N{1'b0}};
            decode_start <= 2'b00;
            repeat (4) @(posedge clk);
            @(negedge clk);
            rst_n <= 1'b1;
            @(posedge clk);
        end
    endtask

    task load_frame;
        input integer frame;
        integer ii;
        begin
            for (ii = 0; ii < N; ii = ii + 1) begin
                @(negedge clk);
                frame_sel <= frame[0];
                llr_valid <= 1'b1;
                llr_addr  <= ii[LOG2_N-1:0];
                llr_in    <= (frame == 0) ? llr_buf_0[ii] : llr_buf_1[ii];
            end
            @(negedge clk);
            llr_valid <= 1'b0;
            llr_in    <= 16'sd0;
            llr_addr  <= {LOG2_N{1'b0}};
        end
    endtask

    task run_pair;
        input [K-1:0] info0;
        input [K-1:0] info1;
        input [127:0] tc_name;
        integer j;
        integer cnt;
        reg [N-1:0] v0, v1, x0, x1;
        reg [K-1:0] expected0, expected1;
        reg timeout;
        reg [1:0] done_seen;
        begin
            apply_reset;

            encode_codeword(info0, v0, x0);
            encode_codeword(info1, v1, x1);
            compute_expected(v0, expected0);
            compute_expected(v1, expected1);

            for (j = 0; j < N; j = j + 1) begin
                llr_buf_0[j] = (x0[j] == 1'b0) ? LLR_POS : LLR_NEG;
                llr_buf_1[j] = (x1[j] == 1'b0) ? LLR_POS : LLR_NEG;
            end

            load_frame(0);
            load_frame(1);

            @(posedge clk);
            @(negedge clk); decode_start <= 2'b01;
            @(negedge clk); decode_start <= 2'b10;
            @(negedge clk); decode_start <= 2'b00;

            timeout = 1'b0;
            done_seen = 2'b00;
            cnt = 0;
            while ((done_seen != 2'b11) && cnt < (N * 4000)) begin
                @(posedge clk);
                done_seen = done_seen | decode_done;
                cnt = cnt + 1;
            end
            if (done_seen != 2'b11)
                timeout = 1'b1;

            if (!timeout && info_bits_0 === expected0 && info_bits_1 === expected1) begin
                $display("  PASS  %-20s  f0=0x%0h got0=0x%0h  f1=0x%0h got1=0x%0h",
                         tc_name, info0, info_bits_0, info1, info_bits_1);
                pass_count = pass_count + 1;
            end else begin
                $display("  FAIL  %-20s  timeout=%0d", tc_name, timeout);
                $display("        f0 info=0x%0h got=0x%0h expected=0x%0h",
                         info0, info_bits_0, expected0);
                $display("        f1 info=0x%0h got=0x%0h expected=0x%0h",
                         info1, info_bits_1, expected1);
                fail_count = fail_count + 1;
            end
        end
    endtask

    initial begin
        $dumpfile("tb_parallel_scl_decoder_top_2frame_interleaved.vcd");
        $dumpvars(0, tb_parallel_scl_decoder_top_2frame_interleaved);

        pass_count = 0;
        fail_count = 0;

        $display("\n========== Two-Frame In-Flight Decoder Prototype ==========");
        run_pair(16'h0000, 16'hffff, "PAIR_zero_ones");
        run_pair(16'haaaa, 16'h5555, "PAIR_alternating");
        run_pair(16'h1234, 16'hdead, "PAIR_arbitrary0");
        run_pair(16'hbeef, 16'h55aa, "PAIR_arbitrary1");

        $display("\n===========================================================");
        $display("  RESULTS: %0d / %0d pair tests passed", pass_count, pass_count + fail_count);
        $display("===========================================================\n");
        if (fail_count == 0)
            $display("  ALL TWO-FRAME TESTS PASSED\n");
        else
            $display("  %0d TWO-FRAME TEST(S) FAILED\n", fail_count);

        $finish;
    end

    initial begin
        #((2*CLK_HALF) * 2_000_000);
        $display("[WATCHDOG] Cycle limit exceeded - aborting simulation.");
        $finish;
    end

endmodule
