// =============================================================================
// parallel_scl_decoder_top_8frame_interleaved.v
//
// Eight-frame in-flight prototype for the split-4 SCL decoder.
//
// This is a throughput-only replicated interleaving experiment: it instantiates
// eight independent decoder cores behind a shared external load port, with a
// 3-bit frame selector and independent start/done bits.
//
// It intentionally avoids the much larger Tao-style shared internal
// frame-interleaving problem. Area scales roughly with the frame count, but the
// batch throughput story is simple and deterministic.
// =============================================================================
`include "polar_params.vh"

module parallel_scl_decoder_top_8frame_interleaved #(
    parameter [`N-1:0]     FROZEN_V       = 32'heee8e888,
    parameter [`N_SUB-1:0] FROZEN_MASK_A  = 8'h88,
    parameter [`N_SUB-1:0] FROZEN_MASK_B  = 8'he8,
    parameter [`N_SUB-1:0] FROZEN_MASK_C  = 8'he8,
    parameter [`N_SUB-1:0] FROZEN_MASK_D  = 8'hee,
    parameter integer      USE_HARD_RECONSTRUCTION_OUTPUT = 1
)(
    input  wire                         clk,
    input  wire                         rst_n,

    input  wire [2:0]                   frame_sel,
    input  wire                         llr_valid,
    input  wire signed [`LLR_WIDTH-1:0] llr_in,
    input  wire [`LOG2_N-1:0]           llr_addr,

    input  wire [7:0]                   decode_start,

    output wire [7:0]                   decode_done,
    output wire [`K-1:0]                info_bits_0,
    output wire [`K-1:0]                info_bits_1,
    output wire [`K-1:0]                info_bits_2,
    output wire [`K-1:0]                info_bits_3,
    output wire [`K-1:0]                info_bits_4,
    output wire [`K-1:0]                info_bits_5,
    output wire [`K-1:0]                info_bits_6,
    output wire [`K-1:0]                info_bits_7
);

    wire llr_valid_0 = llr_valid && (frame_sel == 3'd0);
    wire llr_valid_1 = llr_valid && (frame_sel == 3'd1);
    wire llr_valid_2 = llr_valid && (frame_sel == 3'd2);
    wire llr_valid_3 = llr_valid && (frame_sel == 3'd3);
    wire llr_valid_4 = llr_valid && (frame_sel == 3'd4);
    wire llr_valid_5 = llr_valid && (frame_sel == 3'd5);
    wire llr_valid_6 = llr_valid && (frame_sel == 3'd6);
    wire llr_valid_7 = llr_valid && (frame_sel == 3'd7);

    parallel_scl_decoder_top #(
        .FROZEN_V(FROZEN_V), .FROZEN_MASK_A(FROZEN_MASK_A),
        .FROZEN_MASK_B(FROZEN_MASK_B), .FROZEN_MASK_C(FROZEN_MASK_C),
        .FROZEN_MASK_D(FROZEN_MASK_D),
        .USE_HARD_RECONSTRUCTION_OUTPUT(USE_HARD_RECONSTRUCTION_OUTPUT)
    ) u_frame0 (
        .clk(clk), .rst_n(rst_n), .llr_valid(llr_valid_0), .llr_in(llr_in),
        .llr_addr(llr_addr), .decode_start(decode_start[0]),
        .decode_done(decode_done[0]), .info_bits(info_bits_0)
    );

    parallel_scl_decoder_top #(
        .FROZEN_V(FROZEN_V), .FROZEN_MASK_A(FROZEN_MASK_A),
        .FROZEN_MASK_B(FROZEN_MASK_B), .FROZEN_MASK_C(FROZEN_MASK_C),
        .FROZEN_MASK_D(FROZEN_MASK_D),
        .USE_HARD_RECONSTRUCTION_OUTPUT(USE_HARD_RECONSTRUCTION_OUTPUT)
    ) u_frame1 (
        .clk(clk), .rst_n(rst_n), .llr_valid(llr_valid_1), .llr_in(llr_in),
        .llr_addr(llr_addr), .decode_start(decode_start[1]),
        .decode_done(decode_done[1]), .info_bits(info_bits_1)
    );

    parallel_scl_decoder_top #(
        .FROZEN_V(FROZEN_V), .FROZEN_MASK_A(FROZEN_MASK_A),
        .FROZEN_MASK_B(FROZEN_MASK_B), .FROZEN_MASK_C(FROZEN_MASK_C),
        .FROZEN_MASK_D(FROZEN_MASK_D),
        .USE_HARD_RECONSTRUCTION_OUTPUT(USE_HARD_RECONSTRUCTION_OUTPUT)
    ) u_frame2 (
        .clk(clk), .rst_n(rst_n), .llr_valid(llr_valid_2), .llr_in(llr_in),
        .llr_addr(llr_addr), .decode_start(decode_start[2]),
        .decode_done(decode_done[2]), .info_bits(info_bits_2)
    );

    parallel_scl_decoder_top #(
        .FROZEN_V(FROZEN_V), .FROZEN_MASK_A(FROZEN_MASK_A),
        .FROZEN_MASK_B(FROZEN_MASK_B), .FROZEN_MASK_C(FROZEN_MASK_C),
        .FROZEN_MASK_D(FROZEN_MASK_D),
        .USE_HARD_RECONSTRUCTION_OUTPUT(USE_HARD_RECONSTRUCTION_OUTPUT)
    ) u_frame3 (
        .clk(clk), .rst_n(rst_n), .llr_valid(llr_valid_3), .llr_in(llr_in),
        .llr_addr(llr_addr), .decode_start(decode_start[3]),
        .decode_done(decode_done[3]), .info_bits(info_bits_3)
    );

    parallel_scl_decoder_top #(
        .FROZEN_V(FROZEN_V), .FROZEN_MASK_A(FROZEN_MASK_A),
        .FROZEN_MASK_B(FROZEN_MASK_B), .FROZEN_MASK_C(FROZEN_MASK_C),
        .FROZEN_MASK_D(FROZEN_MASK_D),
        .USE_HARD_RECONSTRUCTION_OUTPUT(USE_HARD_RECONSTRUCTION_OUTPUT)
    ) u_frame4 (
        .clk(clk), .rst_n(rst_n), .llr_valid(llr_valid_4), .llr_in(llr_in),
        .llr_addr(llr_addr), .decode_start(decode_start[4]),
        .decode_done(decode_done[4]), .info_bits(info_bits_4)
    );

    parallel_scl_decoder_top #(
        .FROZEN_V(FROZEN_V), .FROZEN_MASK_A(FROZEN_MASK_A),
        .FROZEN_MASK_B(FROZEN_MASK_B), .FROZEN_MASK_C(FROZEN_MASK_C),
        .FROZEN_MASK_D(FROZEN_MASK_D),
        .USE_HARD_RECONSTRUCTION_OUTPUT(USE_HARD_RECONSTRUCTION_OUTPUT)
    ) u_frame5 (
        .clk(clk), .rst_n(rst_n), .llr_valid(llr_valid_5), .llr_in(llr_in),
        .llr_addr(llr_addr), .decode_start(decode_start[5]),
        .decode_done(decode_done[5]), .info_bits(info_bits_5)
    );

    parallel_scl_decoder_top #(
        .FROZEN_V(FROZEN_V), .FROZEN_MASK_A(FROZEN_MASK_A),
        .FROZEN_MASK_B(FROZEN_MASK_B), .FROZEN_MASK_C(FROZEN_MASK_C),
        .FROZEN_MASK_D(FROZEN_MASK_D),
        .USE_HARD_RECONSTRUCTION_OUTPUT(USE_HARD_RECONSTRUCTION_OUTPUT)
    ) u_frame6 (
        .clk(clk), .rst_n(rst_n), .llr_valid(llr_valid_6), .llr_in(llr_in),
        .llr_addr(llr_addr), .decode_start(decode_start[6]),
        .decode_done(decode_done[6]), .info_bits(info_bits_6)
    );

    parallel_scl_decoder_top #(
        .FROZEN_V(FROZEN_V), .FROZEN_MASK_A(FROZEN_MASK_A),
        .FROZEN_MASK_B(FROZEN_MASK_B), .FROZEN_MASK_C(FROZEN_MASK_C),
        .FROZEN_MASK_D(FROZEN_MASK_D),
        .USE_HARD_RECONSTRUCTION_OUTPUT(USE_HARD_RECONSTRUCTION_OUTPUT)
    ) u_frame7 (
        .clk(clk), .rst_n(rst_n), .llr_valid(llr_valid_7), .llr_in(llr_in),
        .llr_addr(llr_addr), .decode_start(decode_start[7]),
        .decode_done(decode_done[7]), .info_bits(info_bits_7)
    );

endmodule
