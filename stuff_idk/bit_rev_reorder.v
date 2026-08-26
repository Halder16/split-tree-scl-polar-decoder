// =============================================================================
// bit_rev_reorder.v  -  Bit-reversal permutation for output reconstruction
//
// Implements decode_with_parallel() reordering for N=32, M=4, N_SUB=8:
//   For each i in 0..N-1:
//     br   = bit_rev_N [i]          (bit-reversal of i in LOG2N=5 bits)
//     blk  = br / N_SUB             (which sub-decoder: top 2 bits of br)
//     pos  = bit_rev_N_SUB[br % N_SUB] (index within sub-decoder: bit-rev of lower 3 bits)
//     u_hat[i] = v_flat[pos + blk*N_SUB]
//   decoded = [u_hat[order[i]] for i in range(K)]
//
// This module takes the 4*N_SUB decoded bit vectors (one per sub-decoder,
// each N_SUB bits) plus the channel_order_descending table (K entries)
// and produces the K information bits.
//
// The bit-reversal tables are computed as parameters (constants).
// =============================================================================
`include "polar_params.vh"

module bit_rev_reorder #(
    parameter N     = `N,
    parameter N_SUB = `N_SUB,
    parameter K     = `K,
    parameter LSUB  = `LOG2_NSUB,
    parameter LOG2N = `LOG2_N
)(
    input  wire [N_SUB-1:0]      bits_A,    // decoded bits from sub-decoder A
    input  wire [N_SUB-1:0]      bits_B,
    input  wire [N_SUB-1:0]      bits_C,
    input  wire [N_SUB-1:0]      bits_D,
    // channel_order_descending flattened: order[i] = order_flat[i*LOG2N +: LOG2N]
    input  wire [LOG2N*K-1:0]    order_flat, // channel_order_descending[0..K-1]
    output wire [K-1:0]          info_bits   // recovered K information bits
);
    // ── Build bit-reversal table for N (n = LOG2N bits) ───────────────────
    // bit_rev_N[i] = bit-reversal of i in LOG2N bits
    // For the current config: LOG2N=5, so this is a 5-bit reversal.
    function automatic [LOG2N-1:0] bit_rev_N_fn;
        input integer x;
        integer k, result;
        begin
            result = 0;
            for (k = 0; k < LOG2N; k = k + 1)
                result = result | (((x >> k) & 1) << (LOG2N - 1 - k));
            bit_rev_N_fn = result[LOG2N-1:0];
        end
    endfunction

    // bit_rev_N_SUB[i] = bit-reversal of i in LSUB bits
    // For the current config: LSUB=3, so this is a 3-bit reversal.
    function automatic [LSUB-1:0] bit_rev_N_SUB_fn;
        input integer x;
        integer k, result;
        begin
            result = 0;
            for (k = 0; k < LSUB; k = k + 1)
                result = result | (((x >> k) & 1) << (LSUB - 1 - k));
            bit_rev_N_SUB_fn = result[LSUB-1:0];
        end
    endfunction

    // ── channel_order_descending: now passed as packed port order_flat
    // order_flat[i*LOG2N +: LOG2N] = channel_order_descending[i]
    // (declared in the port list above)

    // ── v_flat: concatenate all four sub-decoder outputs ──────────────────
    // v_flat[k]         = bits_A[k]  (k=0..N_SUB-1)
    // v_flat[k+N_SUB]   = bits_B[k]
    // v_flat[k+2*N_SUB] = bits_C[k]
    // v_flat[k+3*N_SUB] = bits_D[k]
    wire [N-1:0] v_flat = {bits_D, bits_C, bits_B, bits_A};

    // ── Reorder: u_hat[i] = v_flat[pos + blk*N_SUB] ──────────────────────
    wire [N-1:0] u_hat;
    genvar gi;
    generate
        for (gi = 0; gi < N; gi = gi + 1) begin : reorder
            wire [LOG2N-1:0] br  = bit_rev_N_fn(gi);
            wire [1:0]       blk = br[LOG2N-1:LSUB];   // br / N_SUB (top 2 bits)
            wire [LSUB-1:0]  pos = bit_rev_N_SUB_fn(br[LSUB-1:0]);
            wire [LOG2N-1:0] idx = {blk, pos};          // pos + blk*N_SUB
            assign u_hat[gi] = v_flat[idx];
        end
    endgenerate

    // ── Extract K info bits using channel order ────────────────────────────
    genvar ki;
    generate
        for (ki = 0; ki < K; ki = ki + 1) begin : info_extract
            assign info_bits[ki] = u_hat[order_flat[ki*LOG2N +: LOG2N]];
        end
    endgenerate
endmodule
