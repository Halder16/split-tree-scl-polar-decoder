// =============================================================================
// frozen_quad_rom.v  -  Per-step frozen-bit quad for the combiner
//
// For step k (0..N_SUB-1) the four relevant frozen-bit positions in the
// full N-bit v-domain are:
//   k, k+N/4, k+N/2, k+3N/4
//
// The frozen mask for the full N-bit v-domain is an N-bit constant
// (FROZEN_V) pre-computed from the channel polarisation analysis.
//
// This ROM simply slices FROZEN_V at the four relevant positions for each k.
//
// Default: all information (frozen=0).  Replace FROZEN_V with the real mask.
// =============================================================================
`include "polar_params.vh"

module frozen_quad_rom #(
    parameter N     = `N,
    parameter N_SUB = `N_SUB,
    parameter LSUB  = `LOG2_NSUB,
    // Full N-bit frozen mask in v-domain, bit [i] = 1 → frozen
    parameter [N-1:0] FROZEN_V = {N{1'b0}}
)(
    input  wire            clk,
    input  wire [LSUB-1:0] k,               // step index 0..N_SUB-1
    output reg  [3:0]       frozen_quad     // {frz_3N4, frz_C, frz_B, frz_A}
                                            // = {fv[k+3*N/4], fv[k+2*N/4],
                                            //    fv[k+N/4],   fv[k]}
);
    (* rom_style = "block", ram_style = "block" *)
    reg [3:0] rom [0:N_SUB-1];

    integer i;
    initial begin
        for (i = 0; i < N_SUB; i = i + 1)
            rom[i] = {
                FROZEN_V[i + 3*N_SUB],
                FROZEN_V[i + 2*N_SUB],
                FROZEN_V[i + N_SUB],
                FROZEN_V[i]
            };
    end

    always @(posedge clk) begin
        frozen_quad <= rom[k];
    end
endmodule
