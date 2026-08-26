// =============================================================================
// c_update_engine.v  -  Recursive partial-sum (c-array) update
//
// Implements _recursively_update_c() from the Python.
// Called only when (phi % 2) == 1, after the bit decision is stored
// in c[LSUB][phi%2].
//
// For each layer lam from LSUB down to 1 (stopping when psi is even):
//   psi = phi >> 1
//   size = N_SUB >> lam
//   for beta in 0..size-1:
//     c[lam-1][ 2*(2*beta)   + (psi%2) ] = (c[lam][2*beta] + c[lam][2*beta+1]) % 2
//     c[lam-1][ 2*(2*beta+1) + (psi%2) ] =  c[lam][2*beta+1]
//   if (psi % 2) == 1: continue to lam-1, psi = psi >> 1
//   else: stop
//
// Memory interface: read c[lam][...] and write c[lam-1][...]
// =============================================================================
`include "polar_params.vh"

module c_update_engine #(
    parameter LSUB = `LOG2_NSUB
)(
    input  wire            clk,
    input  wire            rst_n,
    input  wire            start,
    input  wire [LSUB-1:0] phi,       // current bit index (must be odd)
    output reg             done,

    // c-memory read port
    output reg  [LSUB:0]   c_rd_lam,
    output reg  [LSUB:0]   c_rd_idx,
    input  wire            c_rd_data,

    // c-memory write port
    output reg             c_wr_en,
    output reg  [LSUB:0]   c_wr_lam,
    output reg  [LSUB:0]   c_wr_idx,
    output reg             c_wr_data
);

    localparam S_IDLE    = 4'd0;
    localparam S_RD_B0   = 4'd1;   // read c[lam][2*beta]
    localparam S_WAIT_B0 = 4'd2;   // wait for synchronous read
    localparam S_RD_B1   = 4'd3;   // capture B0, read c[lam][2*beta+1]
    localparam S_WAIT_B1 = 4'd4;   // wait for synchronous read
    localparam S_WRITE0  = 4'd5;   // write first result
    localparam S_WRITE1  = 4'd6;   // write second result
    localparam S_NEXT    = 4'd7;   // advance beta / lam
    localparam S_DONE    = 4'd8;

    reg [3:0]    state;
    reg [LSUB:0] lam;
    reg [LSUB-1:0] phi_r;
    reg [LSUB-1:0] psi;
    reg [LSUB-1:0] beta;
    reg [LSUB-1:0] size;

    reg c_b0, c_b1;   // latched partial sums

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state    <= S_IDLE;
            done     <= 0;
            c_wr_en  <= 0;
        end else begin
            c_wr_en <= 0;
            done    <= 0;

            case (state)
                S_IDLE: begin
                    if (start && phi[0]) begin   // only called for odd phi
                        phi_r <= phi;
                        psi   <= phi >> 1;
                        lam   <= LSUB;
                        beta  <= 0;
                        size  <= 1;   // N_SUB >> LSUB = 1
                        state <= S_RD_B0;
                    end
                end

                // Issue read for c[lam][2*beta]
                S_RD_B0: begin
                    c_rd_lam <= lam;
                    c_rd_idx <= 2 * beta;
                    state    <= S_WAIT_B0;
                end

                S_WAIT_B0: begin
                    state <= S_RD_B1;
                end

                // Capture B0, then issue read for c[lam][2*beta+1].
                S_RD_B1: begin
                    c_b0     <= c_rd_data;
                    c_rd_lam <= lam;
                    c_rd_idx <= 2 * beta + 1;
                    state    <= S_WAIT_B1;
                end

                S_WAIT_B1: begin
                    state <= S_WRITE0;
                end

                // Write c[lam-1][ 2*(2*beta) + (psi%2) ] = (c_b0 ^ c_b1) via XOR
                // (since bits are 0/1, addition mod 2 = XOR)
                S_WRITE0: begin
                    c_b1     <= c_rd_data;           // B1 arrives
                    c_wr_en  <= 1;
                    c_wr_lam <= lam - 1;
                    c_wr_idx <= (4 * beta) + psi[0]; // 2*(2*beta) + (psi%2)
                    c_wr_data<= c_b0 ^ c_rd_data;    // (c_b0 + c_b1) % 2
                    state    <= S_WRITE1;
                end

                S_WRITE1: begin
                    c_wr_en  <= 1;
                    c_wr_lam <= lam - 1;
                    c_wr_idx <= (4 * beta + 2) + psi[0]; // 2*(2*beta+1) + (psi%2)
                    c_wr_data<= c_b1;
                    state    <= S_NEXT;
                end

                S_NEXT: begin
                    if (beta < size - 1) begin
                        beta  <= beta + 1;
                        state <= S_RD_B0;
                    end else begin
                        // Finished this layer; recurse if psi is odd
                        if (psi[0] == 1'b1 && lam > 1) begin
                            lam   <= lam - 1;
                            psi   <= psi >> 1;
                            beta  <= 0;
                            size  <= size << 1;   // double size each layer up
                            state <= S_RD_B0;
                        end else begin
                            state <= S_DONE;
                        end
                    end
                end

                S_DONE: begin
                    done  <= 1;
                    state <= S_IDLE;
                end

                default: state <= S_IDLE;
            endcase
        end
    end
endmodule
