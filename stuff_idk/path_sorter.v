// =============================================================================
// path_sorter.v  -  Select L best paths from up to 2*L candidates
//
// For each bit position phi the combiner presents up to 2*L candidate
// (path_index, metric) pairs and this unit selects the L smallest metrics.
//
// Implementation: Bitonic/insertion sort for small L (L=8 → 16 candidates).
// Fully combinational; output is registered.
//
// Interface
//   in_valid[i]    - candidate i is valid
//   in_metric[i]   - PM_WIDTH-bit signed metric for candidate i
//   in_idx[i]      - original candidate index (log2(2*L) bits)
//   out_idx[j]     - selected surviving indices, j=0..L-1
//   out_valid[j]   - 1 when out_idx[j] is meaningful
// =============================================================================
`include "polar_params.vh"

module path_sorter #(
    parameter L   = `LIST_SIZE,       // 8
    parameter PMW = `PM_WIDTH,        // 32
    parameter IDX_W = `LOG2_LIST + 1  // 4 bits for 0..2*L-1 = 0..15
)(
    input  wire              clk,
    input  wire              rst_n,
    input  wire              start,

    input  wire [2*L-1:0]            in_valid,
    input  wire [2*L*PMW-1:0]        in_metrics,   // packed: [i*PMW +: PMW]
    input  wire [2*L*IDX_W-1:0]      in_indices,   // packed original indices

    output reg  [L*IDX_W-1:0]        out_indices,  // L surviving original indices
    output reg  [L-1:0]              out_valid,
    output reg                       done
);
    localparam CANDS = 2 * L;   // 16

    // Unpack inputs into arrays for sort
    wire signed [PMW-1:0] m [0:CANDS-1];
    wire        [IDX_W-1:0] idx_in [0:CANDS-1];
    genvar gi;
    generate
        for (gi = 0; gi < CANDS; gi = gi + 1) begin : unpack
            assign m[gi]      = in_metrics [gi*PMW  +: PMW];
            assign idx_in[gi] = in_indices [gi*IDX_W +: IDX_W];
        end
    endgenerate

    // ── Insertion sort (combinational, L=8, CANDS=16) ──────────────────────
    // We sort only valid entries; invalids are pushed to the back.
    // Sort result arrays
    reg signed [PMW-1:0]  sorted_m   [0:CANDS-1];
    reg        [IDX_W-1:0] sorted_idx [0:CANDS-1];
    reg        [CANDS-1:0] sorted_valid;

    integer i, j;
    reg signed [PMW-1:0]  tmp_m;
    reg        [IDX_W-1:0] tmp_idx;
    reg                    tmp_v;

    // Combinational sort
    always @(*) begin
        // Initialise
        for (i = 0; i < CANDS; i = i + 1) begin
            sorted_m[i]    = m[i];
            sorted_idx[i]  = idx_in[i];
            sorted_valid[i]= in_valid[i];
        end
        // Bubble sort (small size, synthesis-friendly for L=8)
        for (i = 0; i < CANDS - 1; i = i + 1) begin
            for (j = 0; j < CANDS - 1 - i; j = j + 1) begin
                // Invalids sink to back; among valids sort ascending
                if ((!sorted_valid[j] && sorted_valid[j+1]) ||
                    (sorted_valid[j] && sorted_valid[j+1] &&
                     sorted_m[j] > sorted_m[j+1])) begin
                    tmp_m          = sorted_m[j];
                    tmp_idx        = sorted_idx[j];
                    tmp_v          = sorted_valid[j];
                    sorted_m[j]    = sorted_m[j+1];
                    sorted_idx[j]  = sorted_idx[j+1];
                    sorted_valid[j]= sorted_valid[j+1];
                    sorted_m[j+1]    = tmp_m;
                    sorted_idx[j+1]  = tmp_idx;
                    sorted_valid[j+1]= tmp_v;
                end
            end
        end
    end

    // Register output
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            out_valid   <= 0;
            done        <= 0;
        end else begin
            done <= 0;
            if (start) begin
                for (i = 0; i < L; i = i + 1) begin
                    out_indices[i*IDX_W +: IDX_W] <= sorted_idx[i];
                    out_valid[i]                  <= sorted_valid[i];
                end
                done <= 1;
            end
        end
    end
endmodule