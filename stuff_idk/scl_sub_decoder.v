// =============================================================================
// scl_sub_decoder.v  -  One component SC-List decoder (N_SUB=8, L=2)
//
// Fixes applied vs original:
//   Fix 1: S_NEXT_PATH loop bound: `cur_path < fork_offset - 1` →
//           `cur_path + 1 < fork_offset`  (was skipping last original path).
//   Fix 2: c[LSUB][phi%2] explicitly written for BOTH original (0) and
//           forked (1) slots in S_METRIC_UPD before cu_start fires.
//   Fix 3: S_COPY_C state added - after LLR copy, copy c_memory from
//           original slot to fork slot across all layers.
//   Fix 4: S_C_UPDATE runs c_update_engine twice when unfrozen - once for
//           original path, once for forked path - via c_update_did_fork flag.
// =============================================================================
`include "polar_params.vh"

module scl_sub_decoder #(
    parameter N_SUB  = `N_SUB,
    parameter LSUB   = `LOG2_NSUB,
    parameter L      = `LIST_SIZE,
    parameter LOG2_L = `LOG2_LIST,
    parameter LOG2_L2= `LOG2_LIST2,
    parameter W      = `LLR_WIDTH,
    parameter PMW    = `PM_WIDTH,
    parameter [N_SUB-1:0] FROZEN_MASK = {N_SUB{1'b0}},
    // 0 = area-oriented Tao softplus metric update.
    // 1 = legacy exact-prefix metric for tiny N_SUB debug runs; very LUT-heavy.
    parameter USE_EXACT_PREFIX_METRIC = 0
)(
    input  wire              clk,
    input  wire              rst_n,

    input  wire              load_llr,
    input  wire [LSUB-1:0]   llr_load_addr,
    input  wire signed [W-1:0] llr_in,

    input  wire              step_start,
    input  wire [LSUB-1:0]   phi,
    output reg               step_done,

    output reg  [W*(2*L)-1:0]   leaf_llr_flat,
    output reg  [PMW*(2*L)-1:0] path_metric_flat,
    output reg  [(2*L)-1:0]     path_active,

    input  wire                   set_surviving,
    input  wire [L*LOG2_L2-1:0]   surviving,

    output reg  [N_SUB*(2*L)-1:0] decoded_bits
);

    localparam L2 = 2*L;
    localparam PREFIX_ENUM_LIMIT = (1 << N_SUB);

    reg signed [W-1:0] channel_llr [0:N_SUB-1];

    function automatic [LOG2_L2-1:0] first_free_slot;
        input [(2*L)-1:0] active;
        integer fi;
        reg found;
        begin
            first_free_slot = {LOG2_L2{1'b0}};
            found = 1'b0;
            for (fi = 0; fi < 2*L; fi = fi + 1) begin
                if (!active[fi] && !found) begin
                    first_free_slot = fi[LOG2_L2-1:0];
                    found = 1'b1;
                end
            end
        end
    endfunction

    function automatic has_free_slot;
        input [(2*L)-1:0] active;
        integer fi;
        begin
            has_free_slot = 1'b0;
            for (fi = 0; fi < 2*L; fi = fi + 1)
                if (!active[fi])
                    has_free_slot = 1'b1;
        end
    endfunction

    function automatic [LSUB-1:0] bit_reverse;
        input [LSUB-1:0] x;
        integer bi;
        begin
            for (bi = 0; bi < LSUB; bi = bi + 1)
                bit_reverse[bi] = x[LSUB-1-bi];
        end
    endfunction

    function automatic signed [PMW-1:0] metric_softplus;
        input signed [W-1:0] x;
        reg signed [PMW-1:0] x_ext;
        reg signed [W-1:0] one_fp;
        begin
            one_fp = 1 <<< `LLR_FRAC;
            x_ext = {{(PMW-W){x[W-1]}}, x};
            if (x <= -one_fp)
                metric_softplus = 0;
            else if (x >= one_fp)
                metric_softplus = x_ext;
            else
                metric_softplus = (x_ext + (1 <<< `LLR_FRAC)) >>> 1;
        end
    endfunction

    function automatic signed [PMW-1:0] exact_prefix_metric;
        input [N_SUB-1:0] prefix_bits;
        input [LSUB-1:0] upto_phi;
        reg [N_SUB-1:0] vtmp;
        reg [N_SUB-1:0] xtmp;
        reg signed [PMW-1:0] best_metric;
        reg signed [PMW-1:0] cand_metric;
        integer mask;
        integer max_mask;
        integer i;
        integer stage;
        integer stride;
        integer ii;
        integer jj;
        begin
            best_metric = {1'b0, {(PMW-1){1'b1}}};
            max_mask = 1 << (N_SUB - upto_phi - 1);

            for (mask = 0; mask < PREFIX_ENUM_LIMIT; mask = mask + 1) begin
                if (mask < max_mask) begin
                for (i = 0; i < N_SUB; i = i + 1) begin
                    if (i <= upto_phi)
                        vtmp[i] = prefix_bits[i];
                    else if (FROZEN_MASK[i])
                        vtmp[i] = 1'b0;
                    else
                        vtmp[i] = mask[i - upto_phi - 1];
                end

                for (stage = 0; stage < LSUB; stage = stage + 1) begin
                    stride = 1 << stage;
                    for (ii = 0; ii < N_SUB; ii = ii + (2*stride))
                        for (jj = 0; jj < stride; jj = jj + 1)
                            vtmp[ii+jj] = vtmp[ii+jj] ^ vtmp[ii+jj+stride];
                end

                for (i = 0; i < N_SUB; i = i + 1)
                    xtmp[i] = vtmp[bit_reverse(i[LSUB-1:0])];

                cand_metric = 0;
                for (i = 0; i < N_SUB; i = i + 1) begin
                    if (xtmp[i])
                        cand_metric = cand_metric + metric_softplus(channel_llr[i]);
                    else
                        cand_metric = cand_metric + metric_softplus(-channel_llr[i]);
                end

                if (cand_metric < best_metric)
                    best_metric = cand_metric;
                end
            end

            exact_prefix_metric = best_metric;
        end
    endfunction

    function automatic signed [W-1:0] clamp_metric_diff;
        input signed [PMW-1:0] diff;
        begin
            if (diff > `LLR_MAX)
                clamp_metric_diff = `LLR_MAX;
            else if (diff < `LLR_MIN)
                clamp_metric_diff = `LLR_MIN;
            else
                clamp_metric_diff = diff[W-1:0];
        end
    endfunction

    // ── Per-path memories (2*L = 4 physical slots) ──────────────────────────
    wire              llr_wr_en   [0:L2-1];
    wire [LSUB:0]     llr_wr_lam  [0:L2-1];
    wire [LSUB-1:0]   llr_wr_beta [0:L2-1];
    wire signed [W-1:0] llr_wr_data[0:L2-1];
    wire [LSUB:0]     llr_rd_lam  [0:L2-1];
    wire [LSUB-1:0]   llr_rd_beta [0:L2-1];
    wire signed [W-1:0] llr_rd_data[0:L2-1];

    wire              c_wr_en   [0:L2-1];
    wire [LSUB:0]     c_wr_lam  [0:L2-1];
    wire [LSUB:0]     c_wr_idx  [0:L2-1];
    wire              c_wr_data [0:L2-1];
    wire [LSUB:0]     c_rd_lam  [0:L2-1];
    wire [LSUB:0]     c_rd_idx  [0:L2-1];
    wire              c_rd_data [0:L2-1];

    genvar gl;
    generate
        for (gl = 0; gl < L2; gl = gl + 1) begin : path_mem
            llr_memory #(.N_SUB(N_SUB), .LSUB(LSUB), .W(W)) u_llr (
                .clk(clk), .wr_en(llr_wr_en[gl]), .wr_lam(llr_wr_lam[gl]),
                .wr_beta(llr_wr_beta[gl]), .wr_data(llr_wr_data[gl]),
                .rd_lam(llr_rd_lam[gl]), .rd_beta(llr_rd_beta[gl]), .rd_data(llr_rd_data[gl])
            );
            c_memory #(.N_SUB(N_SUB), .LSUB(LSUB)) u_c (
                .clk(clk), .wr_en(c_wr_en[gl]), .wr_lam(c_wr_lam[gl]),
                .wr_idx(c_wr_idx[gl]), .wr_data(c_wr_data[gl]),
                .rd_lam(c_rd_lam[gl]), .rd_idx(c_rd_idx[gl]), .rd_data(c_rd_data[gl])
            );
        end
    endgenerate

    // ── FSM states ───────────────────────────────────────────────────────────
    localparam [3:0]
        S_IDLE       = 4'd0,
        S_LLR_CALC   = 4'd2,
        S_WAIT_LLR   = 4'd3,
        S_LEAF_WAIT  = 4'd5,
        S_METRIC_UPD = 4'd6,
        S_C_UPDATE   = 4'd7,
        S_NEXT_PATH  = 4'd9,
        S_DONE       = 4'd10,
        S_SURVIVE    = 4'd11,
        S_COPY_LLR   = 4'd12,
        S_COPY_C     = 4'd13,
        S_C_UPDATE_FORK_START = 4'd14;   // one-cycle delay after remapping fork slot

    reg [3:0]       state;
    reg [LSUB-1:0]  phi_r;
    reg [LOG2_L2:0] cur_path;   // logical path 0..num_active-1

    // slot_map: slot_map[logical] = physical slot
    reg [LOG2_L2-1:0] slot_map [0:L2-1];
    wire [LOG2_L2-1:0] phys_path = slot_map[cur_path[LOG2_L2-1:0]];

    wire frozen_now;
    frozen_bit_rom #(
        .N_SUB(N_SUB),
        .FROZEN_MASK(FROZEN_MASK)
    ) u_frozen_rom (
        .clk(clk),
        .phi(phi_r),
        .frozen(frozen_now)
    );

    // ── LLR leaf read mux (physical slot) ────────────────────────────────────
    reg signed [W-1:0] leaf_llr_cur_r;
    integer mux_i;
    always @(*) begin
        leaf_llr_cur_r = {W{1'b0}};
        for (mux_i = 0; mux_i < L2; mux_i = mux_i + 1)
            if (phys_path == mux_i[LOG2_L2-1:0])
                leaf_llr_cur_r = llr_rd_data[mux_i];
    end
    wire signed [W-1:0] leaf_llr_cur = leaf_llr_cur_r;

    // sp_neg/sp_pos must be driven from the LATCHED leaf LLR (stored in
    // leaf_llr_flat in S_LEAF_WAIT), not from the live memory read port.
    // The read port is stale by the time S_METRIC_UPD executes.
    wire signed [W-1:0] leaf_llr_latched;
    reg signed [W-1:0] leaf_llr_latched_r;
    always @(*) begin
        leaf_llr_latched_r = {W{1'b0}};
        for (mux_i = 0; mux_i < L2; mux_i = mux_i + 1)
            if (phys_path == mux_i[LOG2_L2-1:0])
                leaf_llr_latched_r = leaf_llr_flat[mux_i*W +: W];
    end
    assign leaf_llr_latched = leaf_llr_latched_r;

    wire signed [PMW-1:0] sp_neg, sp_pos;
    softplus_approx #(.W(W), .PMW(PMW), .FRAC(`LLR_FRAC)) sp_n (.x(-leaf_llr_latched), .sp_out(sp_neg));
    softplus_approx #(.W(W), .PMW(PMW), .FRAC(`LLR_FRAC)) sp_p (.x( leaf_llr_latched), .sp_out(sp_pos));

    // ── LLR engine ───────────────────────────────────────────────────────────
    reg  eng_start;
    wire eng_done;
    wire [LSUB:0]       eng_wr_lam;
    wire [LSUB-1:0]     eng_wr_beta;
    wire signed [W-1:0] eng_wr_data;
    wire                eng_wr_en;
    wire [LSUB:0]       eng_rd_lam;
    wire [LSUB-1:0]     eng_rd_beta;
    wire signed [W-1:0] eng_rd_data;
    wire [LSUB:0]       eng_c_rd_lam;
    wire [LSUB:0]       eng_c_rd_idx;
    wire                eng_c_rd_data;

    llr_engine #(.LSUB(LSUB), .W(W)) u_llr_eng (
        .clk(clk), .rst_n(rst_n), .start(eng_start), .phi(phi_r), .done(eng_done),
        .llr_wr_en(eng_wr_en), .llr_wr_lam(eng_wr_lam), .llr_wr_beta(eng_wr_beta), .llr_wr_data(eng_wr_data),
        .llr_rd_lam(eng_rd_lam), .llr_rd_beta(eng_rd_beta), .llr_rd_data(eng_rd_data),
        .c_rd_lam(eng_c_rd_lam), .c_rd_idx(eng_c_rd_idx), .c_rd_data(eng_c_rd_data)
    );

    // Bug 4 fix: eng_c_active selects which engine drives c_rd when both are idle
    // but may hold stale register values.  eng_c_rd_lam retains LSUB after a
    // g-node read; using | with cu_c_rd_lam then corrupts the address.
    wire eng_c_active = (state == S_WAIT_LLR);

    // ── C-update engine ───────────────────────────────────────────────────────
    reg  cu_start;
    wire cu_done;
    wire [LSUB:0] cu_c_rd_lam, cu_c_wr_lam, cu_c_rd_idx, cu_c_wr_idx;
    wire cu_c_rd_data, cu_c_wr_en, cu_c_wr_data;

    c_update_engine #(.LSUB(LSUB)) u_c_eng (
        .clk(clk), .rst_n(rst_n), .start(cu_start), .phi(phi_r), .done(cu_done),
        .c_rd_lam(cu_c_rd_lam), .c_rd_idx(cu_c_rd_idx), .c_rd_data(cu_c_rd_data),
        .c_wr_en(cu_c_wr_en), .c_wr_lam(cu_c_wr_lam), .c_wr_idx(cu_c_wr_idx), .c_wr_data(cu_c_wr_data)
    );

    // BUG4 FIX: save original physical slot before slot_map is overwritten for fork c-update
    reg [LOG2_L2-1:0] orig_phys;
    // FIX 4: track which pass of c_update we are on (0=original, 1=fork)
    reg c_update_did_fork;
    // Physical slot of the forked path, saved at fork time so S_C_UPDATE can
    // switch slot_map to point at it.
    reg [LOG2_L2-1:0] fork_phys;
    reg fork_created;

    // ── LLR copy registers (fork → copy_dst) ────────────────────────────────
    reg               copy_active;
    reg               copy_wr_en_r;
    reg [LSUB:0]      copy_wr_lam_r;
    reg [LSUB-1:0]    copy_wr_beta_r;
    reg signed [W-1:0] copy_wr_data_r;
    reg [LSUB:0]      copy_rd_lam_r;
    reg [LSUB-1:0]    copy_rd_beta_r;
    reg [LOG2_L2-1:0] copy_src;
    reg [LOG2_L2-1:0] copy_dst;

    reg signed [W-1:0] copy_rd_data_r;
    always @(*) begin
        copy_rd_data_r = {W{1'b0}};
        for (mux_i = 0; mux_i < L2; mux_i = mux_i + 1)
            if (copy_src == mux_i[LOG2_L2-1:0])
                copy_rd_data_r = llr_rd_data[mux_i];
    end

    // FIX 3: c_memory copy registers ─────────────────────────────────────────
    reg [1:0]      copy_c_rd_issued;
    reg [LSUB:0]   copy_c_lam;
    reg [LSUB:0]   copy_c_idx;
    reg [LSUB+1:0] copy_c_size;
    reg [LSUB:0]   copy_c_rd_lam_r;
    reg [LSUB:0]   copy_c_rd_idx_r;
    reg            copy_c_wr_en_r;
    reg [LSUB:0]   copy_c_wr_lam_r;
    reg [LSUB:0]   copy_c_wr_idx_r;
    reg            copy_c_wr_data_r;

    // Mux c_rd_data from copy_src physical slot (used during S_COPY_C)
    reg copy_c_rd_data_r;
    always @(*) begin
        copy_c_rd_data_r = 1'b0;
        for (mux_i = 0; mux_i < L2; mux_i = mux_i + 1)
            if (copy_src == mux_i[LOG2_L2-1:0])
                copy_c_rd_data_r = c_rd_data[mux_i];
    end

    // FIX 2: direct c-bit write for BOTH slots at S_METRIC_UPD
    // These signals are asserted for one cycle in S_METRIC_UPD.
    reg            cbit_wr_orig_en;
    reg            cbit_wr_fork_en;
    reg [LOG2_L2-1:0] cbit_wr_orig_slot;
    reg [LOG2_L2-1:0] cbit_wr_fork_slot;
    reg [LSUB:0]   cbit_wr_idx;   // = {zeros, phi_r[0]}

    // ── Memory mux ──────────────────────────────────────────────────────────
    generate
        for (gl = 0; gl < L2; gl = gl + 1) begin : mem_mux

            // ── LLR write ──────────────────────────────────────────────────
            assign llr_wr_en[gl] = load_llr
                       || (!copy_active && eng_wr_en  && (phys_path == gl[LOG2_L2-1:0]))
                       || ( copy_active && copy_wr_en_r && (copy_dst == gl[LOG2_L2-1:0]));

            assign llr_wr_lam [gl] = load_llr   ? {(LSUB+1){1'b0}} :
                                     copy_active ? copy_wr_lam_r    : eng_wr_lam;
            assign llr_wr_beta[gl] = load_llr   ? llr_load_addr     :
                                     copy_active ? copy_wr_beta_r   : eng_wr_beta;
            assign llr_wr_data[gl] = load_llr   ? llr_in            :
                                     copy_active ? copy_wr_data_r   : eng_wr_data;

            // ── LLR read ───────────────────────────────────────────────────
            assign llr_rd_lam [gl] = copy_active
                                     ? ((copy_src  == gl[LOG2_L2-1:0]) ? copy_rd_lam_r : {(LSUB+1){1'b0}})
                                     : ((phys_path == gl[LOG2_L2-1:0]) ? eng_rd_lam    : {(LSUB+1){1'b0}});
            assign llr_rd_beta[gl] = copy_active
                                     ? ((copy_src  == gl[LOG2_L2-1:0]) ? copy_rd_beta_r : {LSUB{1'b0}})
                                     : ((phys_path == gl[LOG2_L2-1:0]) ? eng_rd_beta    : {LSUB{1'b0}});

            // ── C write ─────────────────────────────────────────────────────
            // Priority: cbit direct write (S_METRIC_UPD) > c_copy (S_COPY_C)
            //           > cu engine (S_C_UPDATE)
            assign c_wr_en[gl]  =
                       (cbit_wr_orig_en && (cbit_wr_orig_slot == gl[LOG2_L2-1:0]))
                    || (cbit_wr_fork_en && (cbit_wr_fork_slot == gl[LOG2_L2-1:0]))
                    || (copy_c_wr_en_r  && (copy_dst          == gl[LOG2_L2-1:0]))
                    || (cu_c_wr_en      && !copy_c_wr_en_r
                                        && !cbit_wr_orig_en && !cbit_wr_fork_en
                                        && (phys_path        == gl[LOG2_L2-1:0]));

            assign c_wr_lam[gl] = (cbit_wr_orig_en || cbit_wr_fork_en)
                                  ? LSUB[LSUB:0]   // lam = LSUB (leaf layer), BUG2 FIX
                                  : copy_c_wr_en_r ? copy_c_wr_lam_r
                                                   : cu_c_wr_lam;
            assign c_wr_idx[gl] = (cbit_wr_orig_en || cbit_wr_fork_en)
                                  ? cbit_wr_idx
                                  : copy_c_wr_en_r ? copy_c_wr_idx_r
                                                   : cu_c_wr_idx;
            assign c_wr_data[gl]= (cbit_wr_orig_en && (cbit_wr_orig_slot == gl[LOG2_L2-1:0]))
                                  ? 1'b0                          // original path → bit 0
                                  : (cbit_wr_fork_en && (cbit_wr_fork_slot == gl[LOG2_L2-1:0]))
                                  ? 1'b1                          // fork path → bit 1
                                  : copy_c_wr_en_r ? copy_c_wr_data_r
                                                   : cu_c_wr_data;

            // ── C read ──────────────────────────────────────────────────────
            // During S_COPY_C, copy_src reads; otherwise phys_path for engines.
            assign c_rd_lam[gl] = (copy_c_rd_issued && (copy_src == gl[LOG2_L2-1:0]))
                                  ? copy_c_rd_lam_r
                                  : (phys_path == gl[LOG2_L2-1:0])
                                    ? (eng_c_active ? eng_c_rd_lam : cu_c_rd_lam)
                                    : {(LSUB+1){1'b0}};
            assign c_rd_idx[gl] = (copy_c_rd_issued && (copy_src == gl[LOG2_L2-1:0]))
                                  ? copy_c_rd_idx_r
                                  : (phys_path == gl[LOG2_L2-1:0])
                                    ? (eng_c_active ? eng_c_rd_idx : cu_c_rd_idx)
                                    : {(LSUB+1){1'b0}};
        end
    endgenerate

    // Engine data-in mux (physical phys_path)
    reg signed [W-1:0] eng_rd_data_r;
    reg                c_rd_data_cur;
    always @(*) begin
        eng_rd_data_r = {W{1'b0}};
        c_rd_data_cur = 1'b0;
        for (mux_i = 0; mux_i < L2; mux_i = mux_i + 1)
            if (phys_path == mux_i[LOG2_L2-1:0]) begin
                eng_rd_data_r = llr_rd_data[mux_i];
                c_rd_data_cur = c_rd_data[mux_i];
            end
    end
    assign eng_rd_data   = eng_rd_data_r;
    assign eng_c_rd_data = c_rd_data_cur;
    assign cu_c_rd_data  = c_rd_data_cur;

    // ── Main FSM ─────────────────────────────────────────────────────────────
    reg [LOG2_L2:0] num_active;
    reg [LOG2_L2:0] fork_offset;
    integer li;
    integer cnt_tmp;

    reg [LSUB:0]   copy_lam;
    reg [LSUB-1:0] copy_beta;
    reg [LSUB-1:0] copy_size;
    reg [1:0]      copy_rd_issued;
    reg signed [PMW-1:0] old_metric;
    reg signed [PMW-1:0] metric_bit0;
    reg signed [PMW-1:0] metric_bit1;
    reg [N_SUB-1:0]      prefix_bits_tmp;
    reg [LOG2_L2-1:0]    fork_slot_sel;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state             <= S_IDLE;
            step_done         <= 0;
            path_active       <= {{(2*L-1){1'b0}}, 1'b1};
            num_active        <= 1;
            fork_offset       <= 1;
            eng_start         <= 0;
            cu_start          <= 0;
            cur_path          <= 0;
            copy_active       <= 0;
            copy_wr_en_r      <= 0;
            copy_c_wr_en_r    <= 0;
            copy_c_rd_issued  <= 0;
            c_update_did_fork <= 0;
            fork_created      <= 0;
            cbit_wr_orig_en   <= 0;
            cbit_wr_fork_en   <= 0;
            orig_phys         <= 0;
            for (li = 0; li < 2*L; li = li + 1) begin
                slot_map[li]                    <= li[LOG2_L2-1:0];
                path_metric_flat[li*PMW +: PMW] <= 0;
                leaf_llr_flat[li*W +: W]        <= 0;
                decoded_bits[li*N_SUB +: N_SUB] <= 0;
            end
        end else begin
            if (load_llr)
                channel_llr[llr_load_addr] <= llr_in;

            step_done         <= 0;
            eng_start         <= 0;
            cu_start          <= 0;
            copy_wr_en_r      <= 0;
            copy_c_wr_en_r    <= 0;
            cbit_wr_orig_en   <= 0;
            cbit_wr_fork_en   <= 0;

            case (state)
                // ── IDLE ────────────────────────────────────────────────────
                S_IDLE: begin
                    if (step_start) begin
                        phi_r    <= phi;
                        cur_path <= 0;
                        if (phi == 0) begin
                            // BUG1 FIX: set fork_offset=1 explicitly here so it
                            // does not capture the stale num_active=L from the
                            // previous frame (NBA ordering would give fork_offset=L,
                            // causing the first fork to land at slot L instead of 1).
                            fork_offset <= 1;
                            num_active  <= 1;
                            path_active <= {{(2*L-1){1'b0}}, 1'b1};
                            for (li = 0; li < 2*L; li = li + 1) begin
                                slot_map[li]                    <= li[LOG2_L2-1:0];
                                path_metric_flat[li*PMW +: PMW] <= 0;
                            end
                        end else begin
                            fork_offset <= num_active;
                        end
                        state <= S_LLR_CALC;
                    end
                end

                // ── LLR_CALC: check physical slot active then fire engine ───
                S_LLR_CALC: begin
                    if (path_active[phys_path]) begin
                        eng_start <= 1;
                        state     <= S_WAIT_LLR;
                    end else begin
                        state <= S_NEXT_PATH;
                    end
                end

                S_WAIT_LLR: begin
                    // Capture the leaf LLR directly from the engine's write bus
                    // on the cycle it writes lam=LSUB (the final write before done).
                    // Reading back through the registered memory would require 2
                    // extra cycles and the read address is no longer driven correctly.
                    if (eng_wr_en && (eng_wr_lam == LSUB[LSUB:0]))
                        leaf_llr_flat[phys_path*W +: W] <= eng_wr_data;
                    if (eng_done)
                        state <= S_METRIC_UPD;
                end

                S_LEAF_WAIT: begin
                    // Kept as a no-op pass-through state for timing margin.
                    // leaf_llr_flat already updated in S_WAIT_LLR.
                    state <= S_METRIC_UPD;
                end

                // ── METRIC_UPD ───────────────────────────────────────────────
                S_METRIC_UPD: begin
                    old_metric = path_metric_flat[phys_path*PMW +: PMW];
                    if (USE_EXACT_PREFIX_METRIC && N_SUB <= 8) begin
                        prefix_bits_tmp = decoded_bits[phys_path*N_SUB +: N_SUB];
                        prefix_bits_tmp[phi_r] = 1'b0;
                        metric_bit0 = exact_prefix_metric(prefix_bits_tmp, phi_r);
                        prefix_bits_tmp[phi_r] = 1'b1;
                        metric_bit1 = exact_prefix_metric(prefix_bits_tmp, phi_r);
                        leaf_llr_flat[phys_path*W +: W] <= clamp_metric_diff(metric_bit1 - metric_bit0);
                    end else begin
                        metric_bit0 = old_metric + sp_neg;
                        metric_bit1 = old_metric + sp_pos;
                    end

                    if (frozen_now) begin
                        // Frozen bit → force 0, update metric
                        path_metric_flat[phys_path*PMW +: PMW] <= metric_bit0;
                        decoded_bits[phys_path*N_SUB + phi_r]  <= 1'b0;

                        // FIX 2: write c[LSUB][phi%2] = 0 for this slot
                        cbit_wr_orig_en   <= 1;
                        cbit_wr_orig_slot <= phys_path;
                        cbit_wr_idx       <= {{(LSUB){1'b0}}, phi_r[0]};
                        // (cbit_wr_data is always 0 for orig, see mux)

                        if (phi_r[0]) begin
                            cu_start <= 1;
                            orig_phys <= phys_path;   // BUG4 FIX
                            state    <= S_C_UPDATE;
                        end else begin
                            state <= S_NEXT_PATH;
                        end
                    end else begin
                        // Unfrozen bit → fork
                        // Original slot: bit = 0
                        path_metric_flat[phys_path*PMW +: PMW] <= metric_bit0;
                        decoded_bits[phys_path*N_SUB + phi_r]  <= 1'b0;

                        // FIX 2: write c[LSUB][phi%2] = 0 for original
                        cbit_wr_orig_en   <= 1;
                        cbit_wr_orig_slot <= phys_path;
                        cbit_wr_idx       <= {{(LSUB){1'b0}}, phi_r[0]};

                        fork_slot_sel = first_free_slot(path_active);
                        if (has_free_slot(path_active)) begin
                            // Fork slot: bit = 1
                            path_metric_flat[fork_slot_sel*PMW +: PMW] <= metric_bit1;
                            decoded_bits[fork_slot_sel*N_SUB +: N_SUB] <= decoded_bits[phys_path*N_SUB +: N_SUB];
                            decoded_bits[fork_slot_sel*N_SUB + phi_r] <= 1'b1;
                            leaf_llr_flat[fork_slot_sel*W +: W] <=
                                clamp_metric_diff(metric_bit1 - metric_bit0);
                            path_active[fork_slot_sel] <= 1'b1;
                            slot_map[cur_path[LOG2_L2-1:0] + fork_offset[LOG2_L2-1:0]] <=
                                fork_slot_sel;

                            // FIX 2: write c[LSUB][phi%2] = 1 for fork
                            cbit_wr_fork_en   <= 1;
                            cbit_wr_fork_slot <= fork_slot_sel;
                            // cbit_wr_idx already set above (same phi_r[0])

                            // Save fork physical slot for FIX 4
                            fork_phys <= fork_slot_sel;
                            fork_created <= 1;

                            // FIX 3: launch LLR copy then C copy, then C-update
                            if (LSUB > 1) begin
                                copy_src       <= phys_path;
                                copy_dst       <= fork_slot_sel;
                                copy_lam       <= 1;
                                copy_beta      <= 0;
                                copy_size      <= N_SUB >> 1;
                                copy_rd_issued <= 0;
                                copy_active    <= 1;
                                state          <= S_COPY_LLR;
                            end else begin
                                // LSUB==1: no intermediate LLR layers to copy;
                                // go straight to C copy
                                copy_src         <= phys_path;
                                copy_dst         <= fork_slot_sel;
                                copy_c_lam       <= 0;
                                copy_c_idx       <= 0;
                                copy_c_size      <= 2*N_SUB;   // lam=0: 2*N_SUB entries
                                copy_c_rd_issued <= 0;
                                state            <= S_COPY_C;
                            end
                        end else begin
                            // No room to fork (already at max paths)
                            fork_created <= 0;
                            if (phi_r[0]) begin
                                c_update_did_fork <= 0;
                                cu_start          <= 1;
                                orig_phys         <= phys_path;   // BUG4 FIX
                                state             <= S_C_UPDATE;
                            end else begin
                                state <= S_NEXT_PATH;
                            end
                        end
                    end
                end

                // ── COPY_LLR: copy LLR memory from orig to fork ──────────────
                S_COPY_LLR: begin
                    if (copy_rd_issued == 0) begin
                        copy_rd_lam_r  <= copy_lam;
                        copy_rd_beta_r <= copy_beta;
                        copy_rd_issued <= 1;
                    end else if (copy_rd_issued == 1) begin
                        copy_rd_issued <= 2;
                    end else begin
                        copy_wr_en_r   <= 1;
                        copy_wr_lam_r  <= copy_lam;
                        copy_wr_beta_r <= copy_beta;
                        copy_wr_data_r <= copy_rd_data_r;
                        copy_rd_issued <= 0;

                        if (copy_beta < copy_size - 1) begin
                            copy_beta <= copy_beta + 1;
                        end else if (copy_lam < LSUB - 1) begin
                            copy_beta <= 0;
                            copy_lam  <= copy_lam + 1;
                            copy_size <= N_SUB >> (copy_lam + 1);
                        end else begin
                            // LLR copy done → start C copy (FIX 3)
                            copy_active      <= 0;
                            copy_c_lam       <= 0;
                            copy_c_idx       <= 0;
                            copy_c_size      <= 2*N_SUB;   // lam=0: 2*N_SUB entries
                            copy_c_rd_issued <= 0;
                            state            <= S_COPY_C;
                        end
                    end
                end

                // ── COPY_C: copy c_memory from orig to fork (FIX 3) ──────────
                // Iterates all (lam, idx) pairs: lam=0..LSUB, idx=0..2*(N_SUB>>lam)-1
                S_COPY_C: begin
                    if (copy_c_rd_issued == 0) begin
                        copy_c_rd_lam_r  <= copy_c_lam;
                        copy_c_rd_idx_r  <= copy_c_idx;
                        copy_c_rd_issued <= 1;
                    end else if (copy_c_rd_issued == 1) begin
                        copy_c_rd_issued <= 2;
                    end else begin
                        copy_c_wr_en_r   <= 1;
                        copy_c_wr_lam_r  <= copy_c_lam;
                        copy_c_wr_idx_r  <= copy_c_idx;
                        copy_c_wr_data_r <= copy_c_rd_data_r;
                        copy_c_rd_issued <= 0;

                        if (copy_c_idx + 1 < copy_c_size) begin
                            copy_c_idx <= copy_c_idx + 1;
                        end else if (copy_c_lam < LSUB) begin
                            copy_c_lam  <= copy_c_lam + 1;
                            copy_c_idx  <= 0;
                            // next layer size = 2 * (N_SUB >> (copy_c_lam+1))
                            copy_c_size <= 2 * (N_SUB >> (copy_c_lam + 1));
                        end else begin
                            // C copy done → run C-update for BOTH paths (FIX 4)
                            if (phi_r[0]) begin
                                c_update_did_fork <= 0;
                                cu_start          <= 1;
                                orig_phys         <= phys_path;   // BUG4 FIX
                                state             <= S_C_UPDATE;
                            end else begin
                                state <= S_NEXT_PATH;
                            end
                        end
                    end
                end

                // ── C_UPDATE: run c_update_engine; repeat for fork (FIX 4) ───
                S_C_UPDATE: begin
                    if (cu_done) begin
                        if (!frozen_now && !c_update_did_fork && fork_created) begin
                            // First pass done (original path). Now run for fork.
                            // Temporarily remap cur_path's slot to fork_phys so
                            // phys_path resolves to the fork during the engine run.
                            slot_map[cur_path[LOG2_L2-1:0]] <= fork_phys;
                            c_update_did_fork <= 1;
                            state             <= S_C_UPDATE_FORK_START;
                        end else begin
                            // Both passes done (or frozen / no fork). Restore slot_map.
                            if (c_update_did_fork)
                                slot_map[cur_path[LOG2_L2-1:0]] <= orig_phys;  // BUG4 FIX
                            c_update_did_fork <= 0;
                            fork_created      <= 0;
                            state             <= S_NEXT_PATH;
                        end
                    end
                end

                // ── NEXT_PATH ─────────────────────────────────────────────────
                // FIX 1: was `cur_path < fork_offset - 1`, which skipped the last
                // original path. Corrected to `cur_path + 1 < fork_offset`.
                S_C_UPDATE_FORK_START: begin
                    cu_start <= 1;
                    state    <= S_C_UPDATE;
                end

                S_NEXT_PATH: begin
                    if (cur_path + 1 < fork_offset) begin
                        cur_path <= cur_path + 1;
                        state    <= S_LLR_CALC;
                    end else begin
                        cnt_tmp = 0;
                        for (li = 0; li < 2*L; li = li + 1)
                            if (path_active[li])
                                cnt_tmp = cnt_tmp + 1;
                        num_active <= cnt_tmp;
                        state <= S_DONE;
                    end
                end

                // ── DONE ──────────────────────────────────────────────────────
                S_DONE: begin
                    step_done <= 1;
                    state     <= S_SURVIVE;
                end

                // ── SURVIVE: wait for combiner to send surviving indices ───────
                S_SURVIVE: begin
                    step_done <= 1;
                    if (set_surviving) begin
                        begin : pa_reset
                            reg [(2*L)-1:0] new_active;
                            integer ai;
                            integer surv_cnt;
                            new_active = 0;
                            surv_cnt   = 0;
                            for (ai = 0; ai < L; ai = ai + 1) begin
                                if (path_active[surviving[ai*LOG2_L2 +: LOG2_L2]]) begin
                                    slot_map[ai] <= surviving[ai*LOG2_L2 +: LOG2_L2];
                                    new_active[surviving[ai*LOG2_L2 +: LOG2_L2]] = 1'b1;
                                    surv_cnt = surv_cnt + 1;
                                end
                            end
                            path_active <= new_active;
                            num_active <= surv_cnt;
                        end
                        state <= S_IDLE;
                    end else if (phi_r == N_SUB - 1) begin
                        state <= S_IDLE;
                    end
                end

                default: state <= S_IDLE;
            endcase
        end
    end
endmodule
