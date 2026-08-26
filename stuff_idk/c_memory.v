// =============================================================================
// c_memory.v  -  Partial-sum (c-array) storage for one list path
//
// Mirrors Python c_arrays[lam][l]:  2*(N_SUB >> (n-lam)) words per layer,
// indexed as c[2*beta + (psi%2)] in the Python.
//
// Flat layout:
//   Layer lam=LSUB  (leaf)   : 2 entries   (c[0], c[1])
//   Layer lam=LSUB-1          : 4 entries
//   ...
//   Layer lam=0    (root)    : 2*N_SUB entries
//
// Total = 2*(1 + 2 + 4 + ... + N_SUB) = 2*(2*N_SUB - 1) = 4*N_SUB - 2 = 1022 bits
// Each entry is 1 bit wide.
//
// Base address for layer lam:
//   The layer lam=LSUB has size 2, placed at base 0.
//   lam=LSUB-1 at base 2, lam=LSUB-2 at base 6, ...
//   base(lam) = 2*(2^(LSUB-lam) - 1)   for lam=LSUB..0
// =============================================================================
`include "polar_params.vh"

module c_memory #(
    parameter N_SUB = `N_SUB,
    parameter LSUB  = `LOG2_NSUB
)(
    input  wire            clk,
    // Write port
    input  wire            wr_en,
    input  wire [LSUB:0]   wr_lam,
    input  wire [LSUB:0]   wr_idx,    // full index within layer (0..2*size-1)
    input  wire            wr_data,
    // Read port
    input  wire [LSUB:0]   rd_lam,
    input  wire [LSUB:0]   rd_idx,
    output reg             rd_data
);
    localparam DEPTH = 4 * N_SUB - 2;   // 1022 for N_SUB=256
    localparam AW    = $clog2(DEPTH);

    (* ram_style = "block" *)
    reg mem [0:DEPTH-1];

    // base(lam) = 2*( (1 << (LSUB - lam)) - 1 )
    //           = 2*N_SUB >> lam  - 2    for the LSUB..0 ordering
    // We store layer lam=LSUB at index 0, lam=LSUB-1 at 2, etc.
    function automatic [AW-1:0] base_addr;
        input integer lam;
        integer depth_below;
        begin
            // size of this layer = 2 << (LSUB - lam)
            // layers above (closer to leaf) occupy 2*(2^0+2^1+...+2^(LSUB-lam-1))
            //   = 2*(2^(LSUB-lam)-1)   entries before this layer
            depth_below = 2 * ((1 << (LSUB - lam)) - 1);
            base_addr   = DEPTH - depth_below - (2 << (LSUB - lam));
            // Simpler: offset from 0 ordered leaf→root
            // Actually store root at bottom for easier addressing:
            // base(lam) = (N_SUB - (N_SUB >> lam)) * 2
            base_addr = (N_SUB - (N_SUB >> lam)) << 1;
        end
    endfunction

    wire [AW-1:0] wr_addr = base_addr(wr_lam) + wr_idx;
    wire [AW-1:0] rd_addr = base_addr(rd_lam) + rd_idx;

    always @(posedge clk) begin
        if (wr_en)
            mem[wr_addr] <= wr_data;
        rd_data <= mem[rd_addr];
    end

    integer i;
    initial begin
        for (i = 0; i < DEPTH; i = i + 1)
            mem[i] = 1'b0;
    end
endmodule
