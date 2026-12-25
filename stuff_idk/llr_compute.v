// =============================================================================
// llr_compute.v  -  Single-cycle LLR butterfly computations
//
//  f_node  (check-node / even phi):
//      min-star approximation of  log[ (e^(a+b)+1) / (e^a + e^b) ]
//      ≈  sign(a)*sign(b)*min(|a|,|b|)        when max(|a|,|b|) > threshold
//      exact log-sum otherwise (LUT or CORDIC - here we use min-star always
//      for synthesisable RTL; the paper's Python uses the exact form only
//      below 40, which is a rare corner case negligibly affecting BER).
//
//  g_node  (variable-node / odd phi):
//      (1 - 2*u_prev)*a + b   where u_prev ∈ {0,1}
//      = b - a   when u_prev=1
//      = b + a   when u_prev=0
//
// Parameters
//   LLR_WIDTH  -  total signed fixed-point width (default 16)
// =============================================================================
`include "polar_params.vh"

module f_node #(
    parameter W = `LLR_WIDTH
)(
    input  wire signed [W-1:0] llr_a,
    input  wire signed [W-1:0] llr_b,
    output reg  signed [W-1:0] llr_out
);
    // |a|, |b|
    wire signed [W-1:0] abs_a = (llr_a[W-1]) ? -llr_a : llr_a;
    wire signed [W-1:0] abs_b = (llr_b[W-1]) ? -llr_b : llr_b;

    // sign(a)*sign(b)  → +1 or -1
    wire same_sign = (llr_a[W-1] == llr_b[W-1]);

    // min(|a|,|b|)
    wire signed [W-1:0] min_ab = (abs_a < abs_b) ? abs_a : abs_b;

    // Result: ±min(|a|,|b|)
    always @(*) begin
        if (same_sign)
            llr_out =  min_ab;   // both positive or both negative → positive result
        else
            llr_out = -min_ab;
    end
endmodule


module g_node #(
    parameter W = `LLR_WIDTH
)(
    input  wire signed [W-1:0] llr_a,    // left  LLR from layer below
    input  wire signed [W-1:0] llr_b,    // right LLR from layer below
    input  wire                u_prev,   // previously decoded bit c[2*beta]
    output wire signed [W-1:0] llr_out
);
    // (1-2*u_prev)*a + b
    //   u_prev=0 →  a + b
    //   u_prev=1 → -a + b
    wire signed [W-1:0] signed_a = u_prev ? -llr_a : llr_a;

    // Saturating adder
    wire signed [W:0] sum_ext = {signed_a[W-1], signed_a} + {llr_b[W-1], llr_b};

    // Saturate to +/-(2^(W-1) - 1). The most negative code must never appear:
    // negating it overflows, which turns a very confident 1 into a 0.
    localparam signed [W:0] LIM = (1 <<< (W-1)) - 1;
    assign llr_out = (sum_ext >  LIM) ?  LIM[W-1:0]
                   : (sum_ext < -LIM) ? -LIM[W-1:0]
                   : sum_ext[W-1:0];
endmodule


// =============================================================================
// softplus_approx.v  -  log(1 + exp(x))  approximation in fixed-point
//
//   Used for path-metric increment:
//     frozen bit:   PM += softplus(-llr)
//     info bit 0:   PM += softplus(-llr)   = log(1+exp(-llr))
//     info bit 1:   PM += softplus( llr)   = log(1+exp( llr))
//
//   Tao JSSC'21 piecewise-linear approximation:
//     x <= -1       -> 0
//     -1 < x < 1    -> 0.5 * (x + 1)
//     x >= 1        -> x
//
//   Input  : signed Q5.10  (W=16 bits)
//   Output : unsigned Q5.10 (PM accumulator width PM_WIDTH=32)
// =============================================================================

module softplus_approx #(
    parameter W   = `LLR_WIDTH,
    parameter PMW = `PM_WIDTH,
    parameter FRAC= `LLR_FRAC
)(
    input  wire signed [W-1:0]   x,       // Q5.10 signed
    output reg  signed [PMW-1:0] sp_out   // Q5.10 in PM_WIDTH container (always ≥ 0)
);
    localparam signed [W-1:0]   ONE_FP = 1 <<< FRAC;
    localparam signed [PMW-1:0] ONE_FP_EXT = 1 <<< FRAC;
    wire signed [PMW-1:0] x_ext = {{(PMW-W){x[W-1]}}, x};

    always @(*) begin
        if (x <= -ONE_FP)
            sp_out = 0;
        else if (x >= ONE_FP)
            sp_out = x_ext;
        else
            sp_out = (x_ext + ONE_FP_EXT) >>> 1;
    end
endmodule
