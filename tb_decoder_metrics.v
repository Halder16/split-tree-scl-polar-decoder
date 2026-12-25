// =============================================================================
// tb_decoder_metrics.v
//
// Simulation-only metric collector for the current N=32/K=16/L=2 RTL.
// Reports decode latency cycles for:
//   1. single-frame decoder
//   2. two-frame in-flight prototype with one-cycle launch gap
//   3. four-frame in-flight prototype with one-cycle launch gap
//   4. eight-frame in-flight prototype with one-cycle launch gap
//
// Use synthesis timing for real Fmax. Throughput can then be computed as:
//   single_frame_throughput = K * Fmax / latency_cycles
//   two_frame_throughput    = 2*K * Fmax / batch_cycles
//   four_frame_throughput   = 4*K * Fmax / batch_cycles
//   eight_frame_throughput  = 8*K * Fmax / batch_cycles
// =============================================================================
`timescale 1ns/1ps
`include "polar_params.vh"

module tb_decoder_metrics;
    localparam N      = `N;
    localparam K      = `K;
    localparam LOG2_N = `LOG2_N;
    localparam LLR_W  = `LLR_WIDTH;
    localparam CLK_HALF = 5;

    reg clk;
    reg rst_n;

    reg                         llr_valid_single;
    reg signed [LLR_W-1:0]      llr_in_single;
    reg [LOG2_N-1:0]            llr_addr_single;
    reg                         decode_start_single;
    wire                        decode_done_single;
    wire [K-1:0]                info_bits_single;

    reg                         frame_sel_2f;
    reg                         llr_valid_2f;
    reg signed [LLR_W-1:0]      llr_in_2f;
    reg [LOG2_N-1:0]            llr_addr_2f;
    reg [1:0]                   decode_start_2f;
    wire [1:0]                  decode_done_2f;
    wire [K-1:0]                info_bits_0_2f;
    wire [K-1:0]                info_bits_1_2f;

    reg [1:0]                   frame_sel_4f;
    reg                         llr_valid_4f;
    reg signed [LLR_W-1:0]      llr_in_4f;
    reg [LOG2_N-1:0]            llr_addr_4f;
    reg [3:0]                   decode_start_4f;
    wire [3:0]                  decode_done_4f;
    wire [K-1:0]                info_bits_0_4f;
    wire [K-1:0]                info_bits_1_4f;
    wire [K-1:0]                info_bits_2_4f;
    wire [K-1:0]                info_bits_3_4f;

    reg [2:0]                   frame_sel_8f;
    reg                         llr_valid_8f;
    reg signed [LLR_W-1:0]      llr_in_8f;
    reg [LOG2_N-1:0]            llr_addr_8f;
    reg [7:0]                   decode_start_8f;
    wire [7:0]                  decode_done_8f;
    wire [K-1:0]                info_bits_0_8f;
    wire [K-1:0]                info_bits_1_8f;
    wire [K-1:0]                info_bits_2_8f;
    wire [K-1:0]                info_bits_3_8f;
    wire [K-1:0]                info_bits_4_8f;
    wire [K-1:0]                info_bits_5_8f;
    wire [K-1:0]                info_bits_6_8f;
    wire [K-1:0]                info_bits_7_8f;

    integer single_latency_cycles;
    integer twoframe_first_done_cycles;
    integer twoframe_second_done_cycles;
    integer twoframe_batch_cycles;
    integer fourframe_done_cycles [0:3];
    integer fourframe_batch_cycles;
    integer eightframe_done_cycles [0:7];
    integer eightframe_batch_cycles;
    integer single_direct_pack_count;
    integer single_gs_count;
    integer single_frozen_class_count [0:4];
    integer single_num_ext_hist [0:32];
    integer twoframe_direct_pack_count;
    integer twoframe_gs_count;
    integer twoframe_frozen_class_count [0:4];
    integer twoframe_num_ext_hist [0:32];
    integer fourframe_direct_pack_count;
    integer fourframe_gs_count;
    integer fourframe_frozen_class_count [0:4];
    integer fourframe_num_ext_hist [0:32];
    integer eightframe_direct_pack_count;
    integer eightframe_gs_count;
    integer eightframe_frozen_class_count [0:4];
    integer eightframe_num_ext_hist [0:32];

    initial clk = 1'b0;
    always #CLK_HALF clk = ~clk;

    function integer frozen_count4;
        input [3:0] bits;
        begin
            frozen_count4 = bits[0] + bits[1] + bits[2] + bits[3];
        end
    endfunction

    task clear_metric_counters;
        integer i;
        begin
            single_direct_pack_count = 0;
            single_gs_count = 0;
            twoframe_direct_pack_count = 0;
            twoframe_gs_count = 0;
            fourframe_direct_pack_count = 0;
            fourframe_gs_count = 0;
            eightframe_direct_pack_count = 0;
            eightframe_gs_count = 0;
            for (i = 0; i <= 4; i = i + 1) begin
                single_frozen_class_count[i] = 0;
                twoframe_frozen_class_count[i] = 0;
                fourframe_frozen_class_count[i] = 0;
                eightframe_frozen_class_count[i] = 0;
            end
            for (i = 0; i <= 32; i = i + 1) begin
                single_num_ext_hist[i] = 0;
                twoframe_num_ext_hist[i] = 0;
                fourframe_num_ext_hist[i] = 0;
                eightframe_num_ext_hist[i] = 0;
            end
        end
    endtask

    task count_fourframe_combiner;
        input integer frame_idx;
        input [3:0] state_i;
        input [3:0] frozen_quad_i;
        input integer num_ext_i;
        begin
            if (state_i == 4'd3 || state_i == 4'd10) begin
                if (state_i == 4'd10)
                    fourframe_direct_pack_count = fourframe_direct_pack_count + 1;
                else
                    fourframe_gs_count = fourframe_gs_count + 1;
                fourframe_frozen_class_count[frozen_count4(frozen_quad_i)] =
                    fourframe_frozen_class_count[frozen_count4(frozen_quad_i)] + 1;
                if (num_ext_i <= 32)
                    fourframe_num_ext_hist[num_ext_i] =
                        fourframe_num_ext_hist[num_ext_i] + 1;
            end
        end
    endtask

    task count_eightframe_combiner;
        input integer frame_idx;
        input [3:0] state_i;
        input [3:0] frozen_quad_i;
        input integer num_ext_i;
        begin
            if (state_i == 4'd3 || state_i == 4'd10) begin
                if (state_i == 4'd10)
                    eightframe_direct_pack_count = eightframe_direct_pack_count + 1;
                else
                    eightframe_gs_count = eightframe_gs_count + 1;
                eightframe_frozen_class_count[frozen_count4(frozen_quad_i)] =
                    eightframe_frozen_class_count[frozen_count4(frozen_quad_i)] + 1;
                if (num_ext_i <= 32)
                    eightframe_num_ext_hist[num_ext_i] =
                        eightframe_num_ext_hist[num_ext_i] + 1;
            end
        end
    endtask

    task print_metric_counters;
        integer i;
        begin
            $display("COMBINER_SINGLE direct_pack=%0d gs=%0d", single_direct_pack_count, single_gs_count);
            for (i = 0; i <= 4; i = i + 1)
                $display("COMBINER_SINGLE frozen_bits_%0d=%0d", i, single_frozen_class_count[i]);
            for (i = 0; i <= 32; i = i + 1)
                if (single_num_ext_hist[i] != 0)
                    $display("COMBINER_SINGLE num_ext_%0d=%0d", i, single_num_ext_hist[i]);

            $display("COMBINER_TWOFRAME direct_pack=%0d gs=%0d", twoframe_direct_pack_count, twoframe_gs_count);
            for (i = 0; i <= 4; i = i + 1)
                $display("COMBINER_TWOFRAME frozen_bits_%0d=%0d", i, twoframe_frozen_class_count[i]);
            for (i = 0; i <= 32; i = i + 1)
                if (twoframe_num_ext_hist[i] != 0)
                    $display("COMBINER_TWOFRAME num_ext_%0d=%0d", i, twoframe_num_ext_hist[i]);

            $display("COMBINER_FOURFRAME direct_pack=%0d gs=%0d", fourframe_direct_pack_count, fourframe_gs_count);
            for (i = 0; i <= 4; i = i + 1)
                $display("COMBINER_FOURFRAME frozen_bits_%0d=%0d", i, fourframe_frozen_class_count[i]);
            for (i = 0; i <= 32; i = i + 1)
                if (fourframe_num_ext_hist[i] != 0)
                    $display("COMBINER_FOURFRAME num_ext_%0d=%0d", i, fourframe_num_ext_hist[i]);

            $display("COMBINER_EIGHTFRAME direct_pack=%0d gs=%0d", eightframe_direct_pack_count, eightframe_gs_count);
            for (i = 0; i <= 4; i = i + 1)
                $display("COMBINER_EIGHTFRAME frozen_bits_%0d=%0d", i, eightframe_frozen_class_count[i]);
            for (i = 0; i <= 32; i = i + 1)
                if (eightframe_num_ext_hist[i] != 0)
                    $display("COMBINER_EIGHTFRAME num_ext_%0d=%0d", i, eightframe_num_ext_hist[i]);
        end
    endtask

    task print_throughput;
        input [8*24-1:0] label;
        input integer bits;
        input integer cycles;
        real bits_per_cycle;
        real clock_mhz;
        real throughput_mbps;
        begin
            bits_per_cycle = bits * 1.0 / cycles;
            clock_mhz = 1000.0 / (2.0 * CLK_HALF);
            throughput_mbps = bits_per_cycle * clock_mhz;
            $display("THROUGHPUT %-24s bits=%0d cycles=%0d bits_per_cycle=%.6f nominal_clock_mhz=%.3f throughput_mbps=%.6f",
                     label, bits, cycles, bits_per_cycle, clock_mhz, throughput_mbps);
        end
    endtask

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            // Counters are cleared explicitly by the measurement task.
        end else begin
            // Combiner state values from parallel_combiner.v:
            // S_GS0=3 means the full GS path is used; S_DIRECT_PACK=10 means
            // the candidate set already fits in the survivor list.
            if (u_single.u_combiner.state == 4'd3 ||
                u_single.u_combiner.state == 4'd10) begin
                if (u_single.u_combiner.state == 4'd10)
                    single_direct_pack_count = single_direct_pack_count + 1;
                else
                    single_gs_count = single_gs_count + 1;
                single_frozen_class_count[frozen_count4(u_single.u_combiner.frozen_quad_r)] =
                    single_frozen_class_count[frozen_count4(u_single.u_combiner.frozen_quad_r)] + 1;
                if (u_single.u_combiner.num_ext <= 32)
                    single_num_ext_hist[u_single.u_combiner.num_ext] =
                        single_num_ext_hist[u_single.u_combiner.num_ext] + 1;
            end

            if (u_twoframe.u_frame0.u_combiner.state == 4'd3 ||
                u_twoframe.u_frame0.u_combiner.state == 4'd10) begin
                if (u_twoframe.u_frame0.u_combiner.state == 4'd10)
                    twoframe_direct_pack_count = twoframe_direct_pack_count + 1;
                else
                    twoframe_gs_count = twoframe_gs_count + 1;
                twoframe_frozen_class_count[frozen_count4(u_twoframe.u_frame0.u_combiner.frozen_quad_r)] =
                    twoframe_frozen_class_count[frozen_count4(u_twoframe.u_frame0.u_combiner.frozen_quad_r)] + 1;
                if (u_twoframe.u_frame0.u_combiner.num_ext <= 32)
                    twoframe_num_ext_hist[u_twoframe.u_frame0.u_combiner.num_ext] =
                        twoframe_num_ext_hist[u_twoframe.u_frame0.u_combiner.num_ext] + 1;
            end

            if (u_twoframe.u_frame1.u_combiner.state == 4'd3 ||
                u_twoframe.u_frame1.u_combiner.state == 4'd10) begin
                if (u_twoframe.u_frame1.u_combiner.state == 4'd10)
                    twoframe_direct_pack_count = twoframe_direct_pack_count + 1;
                else
                    twoframe_gs_count = twoframe_gs_count + 1;
                twoframe_frozen_class_count[frozen_count4(u_twoframe.u_frame1.u_combiner.frozen_quad_r)] =
                    twoframe_frozen_class_count[frozen_count4(u_twoframe.u_frame1.u_combiner.frozen_quad_r)] + 1;
                if (u_twoframe.u_frame1.u_combiner.num_ext <= 32)
                    twoframe_num_ext_hist[u_twoframe.u_frame1.u_combiner.num_ext] =
                        twoframe_num_ext_hist[u_twoframe.u_frame1.u_combiner.num_ext] + 1;
            end

            count_fourframe_combiner(0, u_fourframe.u_frame0.u_combiner.state,
                                     u_fourframe.u_frame0.u_combiner.frozen_quad_r,
                                     u_fourframe.u_frame0.u_combiner.num_ext);
            count_fourframe_combiner(1, u_fourframe.u_frame1.u_combiner.state,
                                     u_fourframe.u_frame1.u_combiner.frozen_quad_r,
                                     u_fourframe.u_frame1.u_combiner.num_ext);
            count_fourframe_combiner(2, u_fourframe.u_frame2.u_combiner.state,
                                     u_fourframe.u_frame2.u_combiner.frozen_quad_r,
                                     u_fourframe.u_frame2.u_combiner.num_ext);
            count_fourframe_combiner(3, u_fourframe.u_frame3.u_combiner.state,
                                     u_fourframe.u_frame3.u_combiner.frozen_quad_r,
                                     u_fourframe.u_frame3.u_combiner.num_ext);

            count_eightframe_combiner(0, u_eightframe.u_frame0.u_combiner.state,
                                      u_eightframe.u_frame0.u_combiner.frozen_quad_r,
                                      u_eightframe.u_frame0.u_combiner.num_ext);
            count_eightframe_combiner(1, u_eightframe.u_frame1.u_combiner.state,
                                      u_eightframe.u_frame1.u_combiner.frozen_quad_r,
                                      u_eightframe.u_frame1.u_combiner.num_ext);
            count_eightframe_combiner(2, u_eightframe.u_frame2.u_combiner.state,
                                      u_eightframe.u_frame2.u_combiner.frozen_quad_r,
                                      u_eightframe.u_frame2.u_combiner.num_ext);
            count_eightframe_combiner(3, u_eightframe.u_frame3.u_combiner.state,
                                      u_eightframe.u_frame3.u_combiner.frozen_quad_r,
                                      u_eightframe.u_frame3.u_combiner.num_ext);
            count_eightframe_combiner(4, u_eightframe.u_frame4.u_combiner.state,
                                      u_eightframe.u_frame4.u_combiner.frozen_quad_r,
                                      u_eightframe.u_frame4.u_combiner.num_ext);
            count_eightframe_combiner(5, u_eightframe.u_frame5.u_combiner.state,
                                      u_eightframe.u_frame5.u_combiner.frozen_quad_r,
                                      u_eightframe.u_frame5.u_combiner.num_ext);
            count_eightframe_combiner(6, u_eightframe.u_frame6.u_combiner.state,
                                      u_eightframe.u_frame6.u_combiner.frozen_quad_r,
                                      u_eightframe.u_frame6.u_combiner.num_ext);
            count_eightframe_combiner(7, u_eightframe.u_frame7.u_combiner.state,
                                      u_eightframe.u_frame7.u_combiner.frozen_quad_r,
                                      u_eightframe.u_frame7.u_combiner.num_ext);
        end
    end

    parallel_scl_decoder_top u_single (
        .clk(clk),
        .rst_n(rst_n),
        .llr_valid(llr_valid_single),
        .llr_in(llr_in_single),
        .llr_addr(llr_addr_single),
        .decode_start(decode_start_single),
        .decode_done(decode_done_single),
        .info_bits(info_bits_single)
    );

    parallel_scl_decoder_top_2frame_interleaved u_twoframe (
        .clk(clk),
        .rst_n(rst_n),
        .frame_sel(frame_sel_2f),
        .llr_valid(llr_valid_2f),
        .llr_in(llr_in_2f),
        .llr_addr(llr_addr_2f),
        .decode_start(decode_start_2f),
        .decode_done(decode_done_2f),
        .info_bits_0(info_bits_0_2f),
        .info_bits_1(info_bits_1_2f)
    );

    parallel_scl_decoder_top_4frame_interleaved u_fourframe (
        .clk(clk),
        .rst_n(rst_n),
        .frame_sel(frame_sel_4f),
        .llr_valid(llr_valid_4f),
        .llr_in(llr_in_4f),
        .llr_addr(llr_addr_4f),
        .decode_start(decode_start_4f),
        .decode_done(decode_done_4f),
        .info_bits_0(info_bits_0_4f),
        .info_bits_1(info_bits_1_4f),
        .info_bits_2(info_bits_2_4f),
        .info_bits_3(info_bits_3_4f)
    );

    parallel_scl_decoder_top_8frame_interleaved u_eightframe (
        .clk(clk),
        .rst_n(rst_n),
        .frame_sel(frame_sel_8f),
        .llr_valid(llr_valid_8f),
        .llr_in(llr_in_8f),
        .llr_addr(llr_addr_8f),
        .decode_start(decode_start_8f),
        .decode_done(decode_done_8f),
        .info_bits_0(info_bits_0_8f),
        .info_bits_1(info_bits_1_8f),
        .info_bits_2(info_bits_2_8f),
        .info_bits_3(info_bits_3_8f),
        .info_bits_4(info_bits_4_8f),
        .info_bits_5(info_bits_5_8f),
        .info_bits_6(info_bits_6_8f),
        .info_bits_7(info_bits_7_8f)
    );

    task reset_all;
        begin
            rst_n <= 1'b0;
            llr_valid_single <= 1'b0;
            llr_in_single <= 16'sd0;
            llr_addr_single <= 0;
            decode_start_single <= 1'b0;
            frame_sel_2f <= 1'b0;
            llr_valid_2f <= 1'b0;
            llr_in_2f <= 16'sd0;
            llr_addr_2f <= 0;
            decode_start_2f <= 2'b00;
            frame_sel_4f <= 2'b00;
            llr_valid_4f <= 1'b0;
            llr_in_4f <= 16'sd0;
            llr_addr_4f <= 0;
            decode_start_4f <= 4'b0000;
            frame_sel_8f <= 3'b000;
            llr_valid_8f <= 1'b0;
            llr_in_8f <= 16'sd0;
            llr_addr_8f <= 0;
            decode_start_8f <= 8'b00000000;
            repeat (4) @(posedge clk);
            @(negedge clk);
            rst_n <= 1'b1;
            @(posedge clk);
        end
    endtask

    task load_single_frame;
        integer i;
        begin
            for (i = 0; i < N; i = i + 1) begin
                @(negedge clk);
                llr_valid_single <= 1'b1;
                llr_addr_single <= i[LOG2_N-1:0];
                llr_in_single <= 16'sh1000;
            end
            @(negedge clk);
            llr_valid_single <= 1'b0;
            llr_in_single <= 16'sd0;
            llr_addr_single <= 0;
        end
    endtask

    task load_twoframe_frame;
        input integer frame;
        integer i;
        begin
            for (i = 0; i < N; i = i + 1) begin
                @(negedge clk);
                frame_sel_2f <= frame[0];
                llr_valid_2f <= 1'b1;
                llr_addr_2f <= i[LOG2_N-1:0];
                llr_in_2f <= 16'sh1000;
            end
            @(negedge clk);
            llr_valid_2f <= 1'b0;
            llr_in_2f <= 16'sd0;
            llr_addr_2f <= 0;
        end
    endtask

    task load_fourframe_frame;
        input integer frame;
        integer i;
        begin
            for (i = 0; i < N; i = i + 1) begin
                @(negedge clk);
                frame_sel_4f <= frame[1:0];
                llr_valid_4f <= 1'b1;
                llr_addr_4f <= i[LOG2_N-1:0];
                llr_in_4f <= 16'sh1000;
            end
            @(negedge clk);
            llr_valid_4f <= 1'b0;
            llr_in_4f <= 16'sd0;
            llr_addr_4f <= 0;
        end
    endtask

    task load_eightframe_frame;
        input integer frame;
        integer i;
        begin
            for (i = 0; i < N; i = i + 1) begin
                @(negedge clk);
                frame_sel_8f <= frame[2:0];
                llr_valid_8f <= 1'b1;
                llr_addr_8f <= i[LOG2_N-1:0];
                llr_in_8f <= 16'sh1000;
            end
            @(negedge clk);
            llr_valid_8f <= 1'b0;
            llr_in_8f <= 16'sd0;
            llr_addr_8f <= 0;
        end
    endtask

    task measure_single;
        integer cycles;
        begin
            load_single_frame;
            @(posedge clk);
            @(negedge clk);
            decode_start_single <= 1'b1;
            @(posedge clk);
            cycles = 0;
            @(negedge clk);
            decode_start_single <= 1'b0;
            while (!decode_done_single && cycles < N * 4000) begin
                @(posedge clk);
                cycles = cycles + 1;
            end
            single_latency_cycles = cycles;
        end
    endtask

    task measure_twoframe;
        integer cycles;
        reg [1:0] done_seen;
        begin
            load_twoframe_frame(0);
            load_twoframe_frame(1);
            @(posedge clk);
            @(negedge clk);
            decode_start_2f <= 2'b01;
            @(posedge clk);
            cycles = 0;
            done_seen = 2'b00;
            twoframe_first_done_cycles = -1;
            twoframe_second_done_cycles = -1;
            @(negedge clk);
            decode_start_2f <= 2'b10;
            @(negedge clk);
            decode_start_2f <= 2'b00;
            while (done_seen != 2'b11 && cycles < N * 4000) begin
                @(posedge clk);
                cycles = cycles + 1;
                done_seen = done_seen | decode_done_2f;
                if (decode_done_2f[0] && twoframe_first_done_cycles < 0)
                    twoframe_first_done_cycles = cycles;
                if (decode_done_2f[1] && twoframe_second_done_cycles < 0)
                    twoframe_second_done_cycles = cycles;
            end
            twoframe_batch_cycles = cycles;
        end
    endtask

    task measure_fourframe;
        integer cycles;
        integer i;
        reg [3:0] done_seen;
        begin
            load_fourframe_frame(0);
            load_fourframe_frame(1);
            load_fourframe_frame(2);
            load_fourframe_frame(3);
            @(posedge clk);

            cycles = 0;
            done_seen = 4'b0000;
            for (i = 0; i < 4; i = i + 1)
                fourframe_done_cycles[i] = -1;

            @(negedge clk);
            decode_start_4f <= 4'b0001;
            @(negedge clk);
            decode_start_4f <= 4'b0010;
            @(negedge clk);
            decode_start_4f <= 4'b0100;
            @(negedge clk);
            decode_start_4f <= 4'b1000;
            @(negedge clk);
            decode_start_4f <= 4'b0000;

            while (done_seen != 4'b1111 && cycles < N * 4000) begin
                @(posedge clk);
                cycles = cycles + 1;
                done_seen = done_seen | decode_done_4f;
                for (i = 0; i < 4; i = i + 1) begin
                    if (decode_done_4f[i] && fourframe_done_cycles[i] < 0)
                        fourframe_done_cycles[i] = cycles;
                end
            end
            fourframe_batch_cycles = cycles;
        end
    endtask

    task measure_eightframe;
        integer cycles;
        integer i;
        reg [7:0] done_seen;
        begin
            for (i = 0; i < 8; i = i + 1)
                load_eightframe_frame(i);
            @(posedge clk);

            cycles = 0;
            done_seen = 8'b00000000;
            for (i = 0; i < 8; i = i + 1)
                eightframe_done_cycles[i] = -1;

            for (i = 0; i < 8; i = i + 1) begin
                @(negedge clk);
                decode_start_8f <= (8'b00000001 << i);
            end
            @(negedge clk);
            decode_start_8f <= 8'b00000000;

            while (done_seen != 8'hFF && cycles < N * 4000) begin
                @(posedge clk);
                cycles = cycles + 1;
                done_seen = done_seen | decode_done_8f;
                for (i = 0; i < 8; i = i + 1) begin
                    if (decode_done_8f[i] && eightframe_done_cycles[i] < 0)
                        eightframe_done_cycles[i] = cycles;
                end
            end
            eightframe_batch_cycles = cycles;
        end
    endtask

    initial begin
        if ($test$plusargs("vcd")) $dumpfile("tb_decoder_metrics.vcd");
        if ($test$plusargs("vcd")) $dumpvars(0, tb_decoder_metrics);

        reset_all;
        clear_metric_counters;
        measure_single;

        reset_all;
        measure_twoframe;

        reset_all;
        measure_fourframe;

        reset_all;
        measure_eightframe;

        $display("\n========== Decoder Simulation Metrics ==========");
        $display("CONFIG N=%0d K=%0d L=%0d N_SUB=%0d", `N, `K, `LIST_SIZE, `N_SUB);
        $display("SINGLE_FRAME latency_cycles=%0d frames=1 bits=%0d", single_latency_cycles, K);
        $display("TWO_FRAME launch_gap_cycles=1 frame0_done_cycles=%0d frame1_done_cycles=%0d batch_cycles=%0d frames=2 bits=%0d",
                 twoframe_first_done_cycles, twoframe_second_done_cycles, twoframe_batch_cycles, 2*K);
        $display("FOUR_FRAME launch_gap_cycles=1 frame0_done_cycles=%0d frame1_done_cycles=%0d frame2_done_cycles=%0d frame3_done_cycles=%0d batch_cycles=%0d frames=4 bits=%0d",
                 fourframe_done_cycles[0], fourframe_done_cycles[1], fourframe_done_cycles[2], fourframe_done_cycles[3],
                 fourframe_batch_cycles, 4*K);
        $display("EIGHT_FRAME launch_gap_cycles=1 frame0_done_cycles=%0d frame1_done_cycles=%0d frame2_done_cycles=%0d frame3_done_cycles=%0d frame4_done_cycles=%0d frame5_done_cycles=%0d frame6_done_cycles=%0d frame7_done_cycles=%0d batch_cycles=%0d frames=8 bits=%0d",
                 eightframe_done_cycles[0], eightframe_done_cycles[1], eightframe_done_cycles[2], eightframe_done_cycles[3],
                 eightframe_done_cycles[4], eightframe_done_cycles[5], eightframe_done_cycles[6], eightframe_done_cycles[7],
                 eightframe_batch_cycles, 8*K);
        $display("FORMULA single_throughput_bits_per_cycle=%0d/%0d", K, single_latency_cycles);
        $display("FORMULA twoframe_batch_throughput_bits_per_cycle=%0d/%0d", 2*K, twoframe_batch_cycles);
        $display("FORMULA fourframe_batch_throughput_bits_per_cycle=%0d/%0d", 4*K, fourframe_batch_cycles);
        $display("FORMULA eightframe_batch_throughput_bits_per_cycle=%0d/%0d", 8*K, eightframe_batch_cycles);
        print_throughput("single_frame", K, single_latency_cycles);
        print_throughput("two_frame_batch", 2*K, twoframe_batch_cycles);
        print_throughput("four_frame_batch", 4*K, fourframe_batch_cycles);
        print_throughput("eight_frame_batch", 8*K, eightframe_batch_cycles);
        print_metric_counters;
        $display("===============================================\n");
        $finish;
    end

    initial begin
        #((2*CLK_HALF) * 2_000_000);
        $display("[WATCHDOG] Cycle limit exceeded - aborting simulation.");
        $finish;
    end
endmodule
