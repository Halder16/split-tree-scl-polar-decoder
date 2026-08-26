// =============================================================================
// llr_memory.v  -  Per-path LLR storage for one component SC-List decoder
//
// Architecture mirrors the Python IterativeSCLDecoder llr_arrays[][]:
//   Layer lam = 0  :  N_SUB     = 256 entries  (channel LLRs, read-only after load)
//   Layer lam = 1  :  N_SUB/2   = 128 entries
//   Layer lam = 2  :  N_SUB/4   =  64 entries
//   ...
//   Layer lam = n  :  1         entry          (leaf LLR)
//
// Total entries per path = N_SUB * 2 - 1  = 511  (geometric sum)
// We pack all layers into a single flat SRAM using a base-address table:
//   base[lam] = N_SUB - (N_SUB >> lam)  = N_SUB*(1 - 2^-lam)
//   size[lam] = N_SUB >> lam
//
// Separate read and write ports (simple-dual-port BRAM inferred).
// Read data is registered; consumers must issue the read address one cycle
// before capturing rd_data.
//
// Parameters
//   N_SUB   - sub-block length (256)
//   LSUB    - log2(N_SUB)      (8)
//   L       - list size        (8)
//   W       - LLR width        (16)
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
    // Flat memory: 2*N_SUB - 1 = 511 words
    localparam DEPTH = 2 * N_SUB - 1;
    localparam AW    = $clog2(DEPTH);

    (* ram_style = "block" *)
    reg signed [W-1:0] mem [0:DEPTH-1];

    // Base address for each layer:  base(lam) = N_SUB - (N_SUB >> lam)
    // i.e.  lam=0 → 0, lam=1 → 128, lam=2 → 192, ... lam=LSUB → 255
    function automatic [AW-1:0] base_addr;
        input integer lam;
        integer shift;
        begin
            shift = N_SUB >> lam;
            base_addr = N_SUB - shift;
        end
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
