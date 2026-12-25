// =============================================================================
// frozen_bit_rom.v  -  Frozen-bit lookup for one sub-decoder
//
// The frozen mask for the full N=1024 code is computed offline and split
// into four equal segments (A/B/C/D), each covering N/4=256 positions in
// the re-ordered (v-domain) index space.
//
// In hardware the mask is a 256-bit constant ROM addressed by the step
// counter phi (0..255).  The actual frozen pattern depends on the design
// SNR (here ε=0.5 as in the Python) and is pre-computed as part of the
// synthesis flow.  We provide the ROM as a parameter so it can be
// overridden at instantiation time.
//
// Default value: all information bits (frozen=0 everywhere) - replace
// with the real channel-polarization-derived mask at synthesis.
//
// Port: frozen[phi] = 1 → position phi is frozen (must decode as 0)
// =============================================================================
`include "polar_params.vh"

module frozen_bit_rom #(
    parameter N_SUB = `N_SUB,
    parameter LSUB  = `LOG2_NSUB,
    // N_SUB-bit vector; bit [i] corresponds to sub-block position i.
    // Replace with computed mask from channel polarization analysis.
    parameter [N_SUB-1:0] FROZEN_MASK = {N_SUB{1'b0}}   // placeholder: all info
)(
    input  wire                 clk,
    input  wire [LSUB-1:0] phi,    // 0..N_SUB-1
    output reg                  frozen  // 1 = frozen
);
    (* rom_style = "block", ram_style = "block" *)
    reg rom [0:N_SUB-1];

    integer i;
    initial begin
        for (i = 0; i < N_SUB; i = i + 1)
            rom[i] = FROZEN_MASK[i];
    end

    always @(posedge clk) begin
        frozen <= rom[phi];
    end
endmodule
