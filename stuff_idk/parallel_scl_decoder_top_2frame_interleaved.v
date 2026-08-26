// =============================================================================
// parallel_scl_decoder_top_2frame_interleaved.v
//
// Two-frame in-flight prototype for the split-4 SCL decoder.
//
// This is intentionally conservative: it keeps two independent decoder cores
// and adds a frame-selecting load/start interface. It demonstrates the external
// frame-interleaving protocol and allows two frames to overlap in time without
// disturbing the known-good single-frame core.
//
// It is not the full Tao eight-frame shared-pipeline implementation. A full
// design would bank internal state per frame and share/replicate selected D,
// PMC, GS, and DSU pipeline resources with frame tags.
// =============================================================================
`include "polar_params.vh"

module parallel_scl_decoder_top_2frame_interleaved #(
    parameter [`N-1:0]     FROZEN_V       = 32'heee8e888,
    parameter [`N_SUB-1:0] FROZEN_MASK_A  = 8'h88,
    parameter [`N_SUB-1:0] FROZEN_MASK_B  = 8'he8,
    parameter [`N_SUB-1:0] FROZEN_MASK_C  = 8'he8,
    parameter [`N_SUB-1:0] FROZEN_MASK_D  = 8'hee,
    parameter integer      USE_HARD_RECONSTRUCTION_OUTPUT = 1
)(
    input  wire                        clk,
    input  wire                        rst_n,

    // Shared external load port. frame_sel chooses which frame buffer receives
    // the current LLR sample.
    input  wire                        frame_sel,
    input  wire                        llr_valid,
    input  wire signed [`LLR_WIDTH-1:0] llr_in,
    input  wire [`LOG2_N-1:0]          llr_addr,

    // Start pulses are independent so two frames can be launched with a chosen
    // interleave gap, typically one cycle for this prototype.
    input  wire [1:0]                  decode_start,

    output wire [1:0]                  decode_done,
    output wire [`K-1:0]               info_bits_0,
    output wire [`K-1:0]               info_bits_1
);

    wire llr_valid_0 = llr_valid && (frame_sel == 1'b0);
    wire llr_valid_1 = llr_valid && (frame_sel == 1'b1);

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

endmodule
