// =============================================================================
// tb_vectors.v  -  Compares the RTL with sim/model.py, bit for bit.
//
// Each line of +VEC=<file> is:  <sent info> <model output> <LLR 0> ... <LLR N-1>
// Reset is applied once only: frames run back to back, so state leaking from
// one frame into the next shows up as a mismatch.
// =============================================================================
`timescale 1ns/1ps
`include "polar_params.vh"

module tb_vectors;
    reg clk = 0, rst_n = 0, llr_valid = 0, start = 0;
    reg signed [`LLR_WIDTH-1:0] llr_in = 0;
    reg [`LOG2_N-1:0] llr_addr = 0;
    wire done;
    wire [`K-1:0] info_bits;

    parallel_scl_decoder_top dut (
        .clk(clk), .rst_n(rst_n), .llr_valid(llr_valid), .llr_in(llr_in),
        .llr_addr(llr_addr), .decode_start(start), .decode_done(done),
        .info_bits(info_bits)
    );
    always #5 clk = ~clk;

    reg [8*256-1:0] name;
    reg [`K-1:0] sent, model;
    reg [`LLR_WIDTH-1:0] w;
    integer fd, i, cyc, max_cyc, frames, mismatch, frame_err, timeouts;

    initial begin
        frames = 0; mismatch = 0; frame_err = 0; timeouts = 0; max_cyc = 0;
        if (!$value$plusargs("VEC=%s", name)) begin $display("need +VEC=file"); $finish; end
        fd = $fopen(name, "r");
        if (fd == 0) begin $display("RESULT FAIL cannot open vector file"); $finish; end
        repeat (4) @(negedge clk);
        rst_n = 1;
        while ($fscanf(fd, "%h %h", sent, model) == 2) begin
            for (i = 0; i < `N; i = i + 1) begin
                if ($fscanf(fd, "%h", w) != 1) $display("short vector line");
                @(negedge clk);
                llr_valid = 1; llr_addr = i; llr_in = w;
            end
            @(negedge clk) llr_valid = 0; start = 1;
            @(negedge clk) start = 0;
            cyc = 1;
            while (!done && cyc < 2000 * `N) begin @(negedge clk); cyc = cyc + 1; end
            if (!done) timeouts = timeouts + 1;
            if (cyc > max_cyc) max_cyc = cyc;
            frames = frames + 1;
            if (info_bits !== model) mismatch = mismatch + 1;
            if (info_bits !== sent)  frame_err = frame_err + 1;
        end
        $display("RESULT %0s frames=%0d rtl_vs_model_mismatch=%0d timeouts=%0d frame_errors=%0d max_cycles=%0d",
                 (frames > 0 && mismatch == 0 && timeouts == 0) ? "PASS" : "FAIL",
                 frames, mismatch, timeouts, frame_err, max_cyc);
        $finish;
    end
endmodule
