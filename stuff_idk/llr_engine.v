// =============================================================================
// llr_engine.v  -  Recursive LLR computation for one sub-decoder path
//
// Implements _recursively_calc_llr() from the Python, pipelined as a
// walk down the polar-code factor graph from layer (LSUB-1) to layer LSUB.
//
// For a given step phi (0..N_SUB-1) the sequence of layers to visit is
// determined by the number of trailing zeros in phi (for even phi we walk
// all the way down; for odd phi we only compute the g-node at the current
// layer).
//
// Operation (one phi per invocation, multi-cycle):
//   State machine:
//     IDLE   → wait for start pulse
//     CALC   → walk layers top→down, reading LLRs, computing f/g, writing
//     DONE   → assert done for one cycle
//
// The engine reads from and writes to per-path llr_memory and c_memory
// instances (external SRAM interface).  The caller must route the correct
// path's memories.
// =============================================================================
`include "polar_params.vh"

module llr_engine #(
    parameter LSUB = `LOG2_NSUB,
    parameter W    = `LLR_WIDTH
)(
    input  wire              clk,
    input  wire              rst_n,
    // Control
    input  wire              start,          // pulse to begin computation
    input  wire [LSUB-1:0]   phi,            // current bit index 0..N_SUB-1
    output reg               done,           // one-cycle pulse when finished

    // LLR memory interface (per-path, external)
    output reg               llr_wr_en,
    output reg  [LSUB:0]     llr_wr_lam,
    output reg  [LSUB-1:0]   llr_wr_beta,
    output reg  signed [W-1:0] llr_wr_data,

    output reg  [LSUB:0]     llr_rd_lam,
    output reg  [LSUB-1:0]   llr_rd_beta,
    input  wire signed [W-1:0] llr_rd_data,  // 1-cycle latency

    // c memory interface (per-path, external)
    output reg  [LSUB:0]     c_rd_lam,
    output reg  [LSUB:0]     c_rd_idx,
    input  wire              c_rd_data       // 1-cycle latency
);

    // ── State encoding ────────────────────────────────────────────────────────
    localparam S_IDLE    = 3'd0;
    localparam S_RECURSE = 3'd1;  // descend: compute f/g nodes layer by layer
    localparam S_WAIT_A  = 3'd2;  // wait for SRAM read of llr_lam-1
    localparam S_WAIT_B  = 3'd3;  // wait for SRAM read of llr_lam-1 second word
    localparam S_WRITE   = 3'd4;  // write result to llr_lam
    localparam S_DONE    = 3'd5;

    reg [2:0]  state;
    reg [LSUB:0] lam;             // current layer (descends from LSUB-1 to LSUB)
    reg [LSUB-1:0] phi_r;         // registered phi
    reg [LSUB-1:0] beta;          // current beta counter
    reg [LSUB-1:0] size;          // entries in current layer = N_SUB >> lam
    reg            node_type;     // 0=f-node(even), 1=g-node(odd)

    // Saved read values
    reg signed [W-1:0] llr_a, llr_b;
    reg                u_prev;

    // Instantiate compute units
    wire signed [W-1:0] f_out, g_out;
    f_node #(.W(W)) u_f (.llr_a(llr_a), .llr_b(llr_b), .llr_out(f_out));
    g_node #(.W(W)) u_g (.llr_a(llr_a), .llr_b(llr_b), .u_prev(u_prev), .llr_out(g_out));

    wire signed [W-1:0] node_result = node_type ? g_out : f_out;

    // ── Helper: number of layers to compute for phi ───────────────────────────
    // For even phi: descend from lam=(LSUB-1) all the way to lam=LSUB
    // For odd  phi: only lam=LSUB
    // We iterate lam from (LSUB - 1) down toward LSUB for each level.
    // Since the Python recurses from lam=n down to 0, but we only need to
    // compute new entries: for even phi trigger the recursion from LSUB-1.
    // We encode the starting layer as the depth of the trailing-zero count + 1.

    // Trailing zeros of phi
    function automatic [LSUB-1:0] trail_zeros;
        input [LSUB-1:0] p;
        integer k;
        begin
            trail_zeros = 0;
            for (k = 0; k < LSUB; k = k + 1)
                if (p[k] == 1'b0 && trail_zeros == k)
                    trail_zeros = k + 1;
        end
    endfunction

    reg [LSUB-1:0] start_lam;    // layer to begin descent

    // Sub-state for reading pairs from layer lam-1
    localparam SUB_RD_A     = 3'd0;
    localparam SUB_WAIT_A   = 3'd1;
    localparam SUB_CAPTURE_A= 3'd2;
    localparam SUB_RD_B     = 3'd3;
    localparam SUB_WAIT_B   = 3'd4;
    localparam SUB_CAPTURE_B= 3'd5;
    reg [2:0] sub_state;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state      <= S_IDLE;
            done       <= 0;
            llr_wr_en  <= 0;
        end else begin
            llr_wr_en <= 0;
            done      <= 0;

            case (state)
                // ── IDLE ──────────────────────────────────────────────────────
                S_IDLE: begin
                    if (start) begin
                        phi_r     <= phi;
                        // BUG 4 FIX (a): start_lam = max(1, LSUB - trail_zeros(phi)) for even phi.
                        // The old code gave start_lam=0 for phi=0 (tz=LSUB=3), causing reads from
                        // lam=-1 (garbage) and corrupting the channel LLRs at lam=0.
                        // For odd phi we only need the g-node at the leaf lam=LSUB.
                        begin : calc_lam
                            reg [LSUB-1:0] tz;
                            reg [LSUB:0]   sl;
                            tz = trail_zeros(phi);
                            if (phi[0] == 1'b0) begin
                                sl = (tz >= LSUB) ? {{LSUB{1'b0}}, 1'b1}   // clamp to 1
                                                  : LSUB - tz;
                                lam       <= sl;
                                size      <= (1 << (LSUB - sl[LSUB-1:0]));  // N_SUB >> sl
                                node_type <= phi[LSUB - sl]; // local phase bit for this layer
                            end else begin
                                // Odd phi: only g-node at the leaf
                                lam       <= LSUB;
                                size      <= 1;
                                node_type <= 1'b1;
                            end
                            start_lam <= (phi[0] == 1'b0)
                                         ? ((tz >= LSUB) ? {{LSUB{1'b0}}, 1'b1} : LSUB - tz)
                                         : LSUB;
                        end
                        beta      <= 0;
                        state     <= S_RECURSE;
                        sub_state <= SUB_RD_A;
                    end
                end

                // ── RECURSE: issue reads for this beta, layer lam-1 ───────────
                S_RECURSE: begin
                    case (sub_state)
                        SUB_RD_A: begin
                            // Issue read for llr[lam-1][2*beta]
                            llr_rd_lam  <= lam - 1;
                            llr_rd_beta <= 2 * beta;
                            if (node_type) begin
                                // Also need c[lam][2*beta] for g-node
                                c_rd_lam <= lam;
                                c_rd_idx <= 2 * beta;
                            end
                            sub_state <= SUB_WAIT_A;
                        end

                        SUB_WAIT_A: begin
                            sub_state <= SUB_CAPTURE_A;
                        end

                        SUB_CAPTURE_A: begin
                            // Latch llr_a and c result after synchronous SRAM latency.
                            llr_a     <= llr_rd_data;
                            u_prev    <= c_rd_data;
                            sub_state <= SUB_RD_B;
                        end

                        SUB_RD_B: begin
                            // Issue read for llr[lam-1][2*beta+1]
                            llr_rd_lam  <= lam - 1;
                            llr_rd_beta <= 2 * beta + 1;
                            sub_state   <= SUB_WAIT_B;
                        end

                        SUB_WAIT_B: begin
                            sub_state <= SUB_CAPTURE_B;
                        end

                        SUB_CAPTURE_B: begin
                            llr_b     <= llr_rd_data;
                            sub_state <= SUB_RD_A;  // default, override below
                            state     <= S_WRITE;
                        end

                        default: sub_state <= SUB_RD_A;
                    endcase
                end

                // ── WRITE: store computed LLR ─────────────────────────────────
                S_WRITE: begin
                    llr_wr_en   <= 1;
                    llr_wr_lam  <= lam;
                    llr_wr_beta <= beta;
                    llr_wr_data <= node_result;

                    if (beta < size - 1) begin
                        // More betas in this layer
                        beta      <= beta + 1;
                        sub_state <= SUB_RD_A;
                        state     <= S_RECURSE;
                    end else begin
                        // Move to next layer (descend deeper)
                        beta      <= 0;
                        if (lam < LSUB) begin
                            lam       <= lam + 1;
                            size      <= 1 << (LSUB - lam - 1); // next layer size
                            // Each layer's f/g choice comes from that layer's
                            // local phase, i.e. bit (LSUB-lam) of the global phi.
                            node_type <= phi_r[LSUB - (lam + 1)];
                            sub_state <= SUB_RD_A;
                            state     <= S_RECURSE;
                        end else begin
                            // Reached leaf layer
                            state <= S_DONE;
                        end
                    end
                end

                // ── DONE ──────────────────────────────────────────────────────
                S_DONE: begin
                    done  <= 1;
                    state <= S_IDLE;
                end

                default: state <= S_IDLE;
            endcase
        end
    end
endmodule
