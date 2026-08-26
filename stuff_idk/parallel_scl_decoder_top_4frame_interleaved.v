// =============================================================================
// parallel_scl_decoder_top_4frame_interleaved.v
//
// Four-frame in-flight prototype for the split-4 SCL decoder.
//
// This extends the existing conservative two-frame prototype: it keeps four
// independent decoder cores and adds a 2-bit frame-selecting load interface plus
// independent start/done bits. It demonstrates higher frame-level interleaving
// without banking/sharing internal D/PMC/GS/DSU pipeline state.
//
// This is not Tao-style shared eight-frame interleaving. It is a low-risk
// throughput prototype that trades area for batch throughput.
// =============================================================================
`include "polar_params.vh"

module parallel_scl_decoder_top_4frame_interleaved #(
    parameter [`N-1:0]     FROZEN_V       = 32'heee8e888,
    parameter [`N_SUB-1:0] FROZEN_MASK_A  = 8'h88,
    parameter [`N_SUB-1:0] FROZEN_MASK_B  = 8'he8,
    parameter [`N_SUB-1:0] FROZEN_MASK_C  = 8'he8,
    parameter [`N_SUB-1:0] FROZEN_MASK_D  = 8'hee,
    parameter integer      USE_HARD_RECONSTRUCTION_OUTPUT = 1
)(
    input  wire                         clk,
    input  wire                         rst_n,

    // Shared external load port. frame_sel chooses which frame buffer receives
    // the current LLR sample.
    input  wire [1:0]                   frame_sel,
    input  wire                         llr_valid,
    input  wire signed [`LLR_WIDTH-1:0] llr_in,
    input  wire [`LOG2_N-1:0]           llr_addr,

    // Independent start pulses, typically launched one cycle apart.
    input  wire [3:0]                   decode_start,

    output wire [3:0]                   decode_done,
    output wire [`K-1:0]                info_bits_0,
    output wire [`K-1:0]                info_bits_1,
    output wire [`K-1:0]                info_bits_2,
    output wire [`K-1:0]                info_bits_3
);

    wire llr_valid_0 = llr_valid && (frame_sel == 2'd0);
    wire llr_valid_1 = llr_valid && (frame_sel == 2'd1);
    wire llr_valid_2 = llr_valid && (frame_sel == 2'd2);
    wire llr_valid_3 = llr_valid && (frame_sel == 2'd3);

    parallel_scl_decoder_top #(
        .FROZEN_V(FROZEN_V),
        .FROZEN_MASK_A(FROZEN_MASK_A),
        .FROZEN_MASK_B(FROZEN_MASK_B),
        .FROZEN_MASK_C(FROZEN_MASK_C),
        .FROZEN_MASK_D(FROZEN_MASK_D),
        .USE_HARD_RECONSTRUCTION_OUTPUT(USE_HARD_RECONSTRUCTION_OUTPUT)
    ) u_frame0 (
        .clk(clk),
        .rst_n(rst_n),
        .llr_valid(llr_valid_0),
        .llr_in(llr_in),
        .llr_addr(llr_addr),
        .decode_start(decode_start[0]),
        .decode_done(decode_done[0]),
        .info_bits(info_bits_0)
    );

    parallel_scl_decoder_top #(
        .FROZEN_V(FROZEN_V),
        .FROZEN_MASK_A(FROZEN_MASK_A),
        .FROZEN_MASK_B(FROZEN_MASK_B),
        .FROZEN_MASK_C(FROZEN_MASK_C),
        .FROZEN_MASK_D(FROZEN_MASK_D),
        .USE_HARD_RECONSTRUCTION_OUTPUT(USE_HARD_RECONSTRUCTION_OUTPUT)
    ) u_frame1 (
        .clk(clk),
        .rst_n(rst_n),
        .llr_valid(llr_valid_1),
        .llr_in(llr_in),
        .llr_addr(llr_addr),
        .decode_start(decode_start[1]),
        .decode_done(decode_done[1]),
        .info_bits(info_bits_1)
    );

    parallel_scl_decoder_top #(
        .FROZEN_V(FROZEN_V),
        .FROZEN_MASK_A(FROZEN_MASK_A),
        .FROZEN_MASK_B(FROZEN_MASK_B),
        .FROZEN_MASK_C(FROZEN_MASK_C),
        .FROZEN_MASK_D(FROZEN_MASK_D),
        .USE_HARD_RECONSTRUCTION_OUTPUT(USE_HARD_RECONSTRUCTION_OUTPUT)
    ) u_frame2 (
        .clk(clk),
        .rst_n(rst_n),
        .llr_valid(llr_valid_2),
        .llr_in(llr_in),
        .llr_addr(llr_addr),
        .decode_start(decode_start[2]),
        .decode_done(decode_done[2]),
        .info_bits(info_bits_2)
    );

    parallel_scl_decoder_top #(
        .FROZEN_V(FROZEN_V),
        .FROZEN_MASK_A(FROZEN_MASK_A),
        .FROZEN_MASK_B(FROZEN_MASK_B),
        .FROZEN_MASK_C(FROZEN_MASK_C),
        .FROZEN_MASK_D(FROZEN_MASK_D),
        .USE_HARD_RECONSTRUCTION_OUTPUT(USE_HARD_RECONSTRUCTION_OUTPUT)
    ) u_frame3 (
        .clk(clk),
        .rst_n(rst_n),
        .llr_valid(llr_valid_3),
        .llr_in(llr_in),
        .llr_addr(llr_addr),
        .decode_start(decode_start[3]),
        .decode_done(decode_done[3]),
        .info_bits(info_bits_3)
    );

endmodule
