// =============================================================================
// bit_rev_reorder.v  -  Output stage: component bits -> information bits
//
// The component decoders return a, b, c, d. Paper Eq. (11) is inverted to get
// the v word back:
//   v[k+3N/4] = d
//   v[k+N/2]  = c ^ d
//   v[k+N/4]  = b ^ d
//   v[k]      = a ^ b ^ c ^ d
// The bit-reversal B_N is then undone:
//   u[4k] = v[k], u[4k+1] = v[k+N/2], u[4k+2] = v[k+N/4], u[4k+3] = v[k+3N/4]
// info_bits[j] is the j-th non-frozen u bit, lowest index first.
// =============================================================================
`include "polar_params.vh"

module bit_rev_reorder #(
    parameter N     = `N,
    parameter N_SUB = `N_SUB,
    parameter K     = `K,
    parameter [N-1:0] FROZEN_U = `FROZEN_U
)(
    input  wire [N_SUB-1:0] bits_A,
    input  wire [N_SUB-1:0] bits_B,
    input  wire [N_SUB-1:0] bits_C,
    input  wire [N_SUB-1:0] bits_D,
    output wire [K-1:0]     info_bits
);
    wire [N_SUB-1:0] v0 = bits_A ^ bits_B ^ bits_C ^ bits_D;
    wire [N_SUB-1:0] v1 = bits_B ^ bits_D;
    wire [N_SUB-1:0] v2 = bits_C ^ bits_D;
    wire [N_SUB-1:0] v3 = bits_D;

    wire [N-1:0] u;
    genvar k;
    generate
        for (k = 0; k < N_SUB; k = k + 1) begin : unreverse
            assign u[4*k +: 4] = {v3[k], v1[k], v2[k], v0[k]};
        end
    endgenerate

    // Index of the j-th zero in FROZEN_U (constant, evaluated at elaboration).
    function integer free_pos;
        input integer j;
        integer i, seen;
        begin
            free_pos = 0;
            seen = 0;
            for (i = 0; i < N; i = i + 1)
                if (!FROZEN_U[i]) begin
                    if (seen == j)
                        free_pos = i;
                    seen = seen + 1;
                end
        end
    endfunction

    genvar j;
    generate
        for (j = 0; j < K; j = j + 1) begin : extract
            localparam integer POS = free_pos(j);
            assign info_bits[j] = u[POS];
        end
    endgenerate
endmodule
