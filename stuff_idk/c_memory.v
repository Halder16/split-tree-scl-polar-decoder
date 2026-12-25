// =============================================================================
// c_memory.v  -  Partial-sum (c-array) storage for one list path
//
// Layer lam holds 2 * (N_SUB >> lam) bits, indexed 2*beta + (psi % 2).
// Layers are packed back to back, root (lam=0) first:
//   base(lam) = 4*N_SUB - (4*N_SUB >> lam)     -> 0, 2N, 3N, ...
//   total     = 4*N_SUB - 2 bits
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
    localparam DEPTH = 4 * N_SUB - 2;
    localparam AW    = $clog2(DEPTH);

    (* ram_style = "block" *)
    reg mem [0:DEPTH-1];

    function automatic [AW-1:0] base_addr;
        input integer lam;
        base_addr = 4*N_SUB - ((4*N_SUB) >> lam);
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
