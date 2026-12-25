// =============================================================================
// polar_params.vh  -  Global parameters for Parallel SC-List Polar Decoder
// Paper: "Parallel Decoders of Polar Codes", Li, Shen, Tse
// Configuration: N=32, M=4, K=16, L=2
// =============================================================================


`ifndef POLAR_PARAMS_VH
`define POLAR_PARAMS_VH

// ── Code dimensions ──────────────────────────────────────────────────────────
// Default is N=32. Compile with -DPOLAR_N128 for the N=128, K=64 build.
// FROZEN_U: bit [i] = 1 -> u[i] is frozen, i in the usual polar order (u[0] is
// the least reliable). BEC(0.5) construction; `python3 sim/model.py mask`.
`ifdef POLAR_N128
`define N          128
`define LOG2_N     7
`define K          64
`define N_SUB      32
`define LOG2_NSUB  5
`define FROZEN_U   128'h000000010007177f01171fff7fffffff
`else
`define N          32          // Total block length
`define LOG2_N     5           // log2(N)
`define K          16          // Information bits
`define N_SUB      8           // N/M  - sub-block length per decoder
`define LOG2_NSUB  3           // log2(N_SUB)
`define FROZEN_U   32'h001717ff
`endif
`define M          4           // Number of component decoders

// ── List decoder ─────────────────────────────────────────────────────────────
`define LIST_SIZE  2           // L  - SCL list size
`define LOG2_LIST  1           // log2(LIST_SIZE)
`define LOG2_LIST2 2           // log2(2*LIST_SIZE) - bits needed to index 2L slots

// ── Fixed-point LLR representation ───────────────────────────────────────────
// LLRs are represented as signed Q(LLR_INT).(LLR_FRAC) fixed-point values.
// Total width = LLR_INT + LLR_FRAC + 1 (sign bit implicit in signed).
`define LLR_INT    5           // integer bits (handles ±16 range comfortably)
`define LLR_FRAC   10          // fractional bits
`define LLR_WIDTH  16          // total = 1(sign)+5(int)+10(frac)

// Saturation / clamp limits in fixed-point
`define LLR_MAX    16'sh7FFF   // +32767
`define LLR_MIN    16'sh8001   // -32767 (symmetric, so -x never overflows)

// ── Path-metric representation ────────────────────────────────────────────────
// Metrics accumulate log-domain penalties  (softplus values).
// We use wider Q format for accumulation.
`define PM_WIDTH   32          // path-metric total bits (signed)
`define PM_FRAC    10          // fractional bits match LLR_FRAC

// ── Derived widths ────────────────────────────────────────────────────────────
`define PATH_IDX   3           // log2(LIST_SIZE)

// ── Min-star approximation threshold ─────────────────────────────────────────
// |a| or |b| > MINSTAR_THRESH  → use min(|a|,|b|)*sign(a*b)
// Below threshold             → use the log-sum-exp formula
// In Q5.10: 40.0 = 40 << 10 = 40960
`define MINSTAR_THRESH  17'd40960

// ── Convenience ───────────────────────────────────────────────────────────────
`define TRUE  1'b1
`define FALSE 1'b0

`endif // POLAR_PARAMS_VH
