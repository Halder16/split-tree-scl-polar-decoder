// =============================================================================
// llr_memory.v  -  Per-path LLR storage for one component SC-List decoder
//
// Layer lam holds N_SUB >> lam entries: lam=0 is the channel LLRs (kept for the
// whole frame), lam=LSUB is the single leaf LLR. Layers are packed back to back:
//   base(lam) = 2*N_SUB - (2*N_SUB >> lam)     -> 0, N, N + N/2, ...
//   total     = 2*N_SUB - 1 entries
//
// Separate read and write ports (simple-dual-port BRAM inferred).
// Read data is registered; consumers must issue the read address one cycle
// before capturing rd_data.
//
// Parameters
//   N_SUB   - sub-block length 
//   LSUB    - log2(N_SUB)      
//   L       - list size        
//   W       - LLR width        
// =============================================================================
`include "polar_params.vh"

module llr_memory #(
    parameter N_SUB = `N_SUB,
    parameter LSUB  = `LOG2_NSUB,
    parameter W     = `LLR_WIDTH
)(
    input  wire              clk,
    // Write port
    input  wire              wr_en,
    input  wire [LSUB:0]     wr_lam,      // layer  0..LSUB
    input  wire [LSUB-1:0]   wr_beta,     // index within layer
    input  wire signed [W-1:0] wr_data,
    // Read port
    input  wire [LSUB:0]     rd_lam,
    input  wire [LSUB-1:0]   rd_beta,
    output reg  signed [W-1:0] rd_data
);
    localparam DEPTH = 2 * N_SUB - 1;
    localparam AW    = $clog2(DEPTH);

    (* ram_style = "block" *)
    reg signed [W-1:0] mem [0:DEPTH-1];

    function automatic [AW-1:0] base_addr;
        input integer lam;
        base_addr = 2*N_SUB - ((2*N_SUB) >> lam);
    endfunction

    wire [AW-1:0] wr_addr = base_addr(wr_lam) + wr_beta;
    wire [AW-1:0] rd_addr = base_addr(rd_lam) + rd_beta;

    always @(posedge clk) begin
        if (wr_en)
            mem[wr_addr] <= wr_data;
        rd_data <= mem[rd_addr];
    end

    // Initialise channel layer (lam=0) to zero; overwritten by loader.
    integer i;
    initial begin
        for (i = 0; i < DEPTH; i = i + 1)
            mem[i] = 0;
    end
endmodule
