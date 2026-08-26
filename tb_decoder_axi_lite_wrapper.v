// =============================================================================
// tb_decoder_axi_lite_wrapper.v
//
// Wrapper-level smoke test for decoder_axi_lite_wrapper.
// Exercises the documented AXI-Lite register map:
//   - writes packed Q5.10 LLR registers
//   - writes CTRL.START
//   - observes STATUS.BUSY / STATUS.DONE
//   - reads DECODED and CYCLE_COUNT
// =============================================================================
`timescale 1ns/1ps
`include "polar_params.vh"

module tb_decoder_axi_lite_wrapper;

    localparam N         = `N;
    localparam K         = `K;
    localparam N_SUB     = `N_SUB;
    localparam LOG2_N    = `LOG2_N;
    localparam LOG2_NSUB = `LOG2_NSUB;
    localparam LLR_W     = `LLR_WIDTH;

    localparam signed [LLR_W-1:0] LLR_POS =  16'sh1000;
    localparam signed [LLR_W-1:0] LLR_NEG = -16'sh1000;

    localparam [7:0] ADDR_CTRL        = 8'h00;
    localparam [7:0] ADDR_STATUS      = 8'h04;
    localparam [7:0] ADDR_VERSION     = 8'h08;
    localparam [7:0] ADDR_LLR_BASE    = 8'h10;
    localparam [7:0] ADDR_DECODED     = 8'h50;
    localparam [7:0] ADDR_CYCLE_COUNT = 8'h54;

    reg clk;
    reg rst_n;

    reg  [7:0]  s_axi_awaddr;
    reg         s_axi_awvalid;
    wire        s_axi_awready;
    reg  [31:0] s_axi_wdata;
    reg  [3:0]  s_axi_wstrb;
    reg         s_axi_wvalid;
    wire        s_axi_wready;
    wire [1:0]  s_axi_bresp;
    wire        s_axi_bvalid;
    reg         s_axi_bready;
    reg  [7:0]  s_axi_araddr;
    reg         s_axi_arvalid;
    wire        s_axi_arready;
    wire [31:0] s_axi_rdata;
    wire [1:0]  s_axi_rresp;
    wire        s_axi_rvalid;
    reg         s_axi_rready;

    reg signed [LLR_W-1:0] llr_buf [0:N-1];
    integer FREE_V [0:K-1];
    integer pass_count;
    integer fail_count;

    decoder_axi_lite_wrapper dut (
        .s_axi_aclk   (clk),
        .s_axi_aresetn(rst_n),
        .s_axi_awaddr (s_axi_awaddr),
        .s_axi_awvalid(s_axi_awvalid),
        .s_axi_awready(s_axi_awready),
        .s_axi_wdata  (s_axi_wdata),
        .s_axi_wstrb  (s_axi_wstrb),
        .s_axi_wvalid (s_axi_wvalid),
        .s_axi_wready (s_axi_wready),
        .s_axi_bresp  (s_axi_bresp),
        .s_axi_bvalid (s_axi_bvalid),
        .s_axi_bready (s_axi_bready),
        .s_axi_araddr (s_axi_araddr),
        .s_axi_arvalid(s_axi_arvalid),
        .s_axi_arready(s_axi_arready),
        .s_axi_rdata  (s_axi_rdata),
        .s_axi_rresp  (s_axi_rresp),
        .s_axi_rvalid (s_axi_rvalid),
        .s_axi_rready (s_axi_rready)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    initial begin
        FREE_V[0]  = 0;  FREE_V[1]  = 1;  FREE_V[2]  = 2;  FREE_V[3]  = 4;
        FREE_V[4]  = 5;  FREE_V[5]  = 6;  FREE_V[6]  = 8;  FREE_V[7]  = 9;
        FREE_V[8]  = 10; FREE_V[9]  = 12; FREE_V[10] = 16; FREE_V[11] = 17;
        FREE_V[12] = 18; FREE_V[13] = 20; FREE_V[14] = 24; FREE_V[15] = 28;
    end

    function automatic [LOG2_N-1:0] bit_rev_n;
        input integer x;
        integer k;
        reg [LOG2_N-1:0] r;
        begin
            r = 0;
            for (k = 0; k < LOG2_N; k = k + 1)
                r = r | (((x >> k) & 1) << (LOG2_N - 1 - k));
            bit_rev_n = r;
        end
    endfunction

    function automatic [LOG2_NSUB-1:0] bit_rev_sub;
        input integer x;
        integer k;
        reg [LOG2_NSUB-1:0] r;
        begin
            r = 0;
            for (k = 0; k < LOG2_NSUB; k = k + 1)
                r = r | (((x >> k) & 1) << (LOG2_NSUB - 1 - k));
            bit_rev_sub = r;
        end
    endfunction

    task encode_codeword;
        input  [K-1:0] info;
        output [N-1:0] v_out;
        output [N-1:0] x_out;
        integer j, stage, stride, ii, jj;
        reg [N-1:0] v;
        reg [N-1:0] x;
        begin
            v = {N{1'b0}};
            for (j = 0; j < K; j = j + 1)
                v[FREE_V[j]] = info[j];

            x = v;
            for (stage = 0; stage < LOG2_N; stage = stage + 1) begin
                stride = 1 << stage;
                for (ii = 0; ii < N; ii = ii + (2 * stride))
                    for (jj = 0; jj < stride; jj = jj + 1)
                        x[ii + jj] = x[ii + jj] ^ x[ii + jj + stride];
            end

            v_out = v;
            x_out = x;
        end
    endtask

    task compute_expected;
        input  [N-1:0] v;
        output [K-1:0] expected;
        reg [N-1:0] u_hat;
        integer i, br, blk, pos, idx;
        begin
            for (i = 0; i < N; i = i + 1) begin
                br  = bit_rev_n(i);
                blk = br >> LOG2_NSUB;
                pos = bit_rev_sub(br & (N_SUB - 1));
                idx = pos + blk * N_SUB;
                u_hat[i] = v[idx];
            end
            expected = u_hat[K-1:0];
        end
    endtask

    task apply_reset;
        begin
            rst_n         <= 1'b0;
            s_axi_awaddr  <= 8'd0;
            s_axi_awvalid <= 1'b0;
            s_axi_wdata   <= 32'd0;
            s_axi_wstrb   <= 4'h0;
            s_axi_wvalid  <= 1'b0;
            s_axi_bready  <= 1'b0;
            s_axi_araddr  <= 8'd0;
            s_axi_arvalid <= 1'b0;
            s_axi_rready  <= 1'b0;
            repeat (8) @(posedge clk);
            @(negedge clk);
            rst_n <= 1'b1;
            repeat (2) @(posedge clk);
        end
    endtask

    task axi_write;
        input [7:0] addr;
        input [31:0] data;
        begin
            @(negedge clk);
            s_axi_awaddr  <= addr;
            s_axi_awvalid <= 1'b1;
            s_axi_wdata   <= data;
            s_axi_wstrb   <= 4'hF;
            s_axi_wvalid  <= 1'b1;
            s_axi_bready  <= 1'b1;

            @(posedge clk);
            @(negedge clk);
            s_axi_awvalid <= 1'b0;
            s_axi_wvalid  <= 1'b0;

            while (!s_axi_bvalid)
                @(posedge clk);

            if (s_axi_bresp !== 2'b00)
                $display("    [AXI WRITE ERROR] addr=0x%0h bresp=%0b", addr, s_axi_bresp);

            @(negedge clk);
            s_axi_bready <= 1'b0;
        end
    endtask

    task axi_read;
        input  [7:0] addr;
        output [31:0] data;
        begin
            @(negedge clk);
            s_axi_araddr  <= addr;
            s_axi_arvalid <= 1'b1;
            s_axi_rready  <= 1'b1;

            @(posedge clk);
            @(negedge clk);
            s_axi_arvalid <= 1'b0;

            while (!s_axi_rvalid)
                @(posedge clk);

            data = s_axi_rdata;
            if (s_axi_rresp !== 2'b00)
                $display("    [AXI READ ERROR] addr=0x%0h rresp=%0b", addr, s_axi_rresp);

            @(negedge clk);
            s_axi_rready <= 1'b0;
        end
    endtask

    task write_llrs;
        integer i;
        reg [31:0] packed_word;
        begin
            for (i = 0; i < 16; i = i + 1) begin
                packed_word = {llr_buf[2*i + 1], llr_buf[2*i]};
                axi_write(ADDR_LLR_BASE + (i << 2), packed_word);
            end
        end
    endtask

    task run_wrapper_test;
        input [K-1:0] info;
        input [127:0] tc_name;
        integer j;
        integer timeout;
        reg [N-1:0] v_word;
        reg [N-1:0] x_word;
        reg [K-1:0] expected;
        reg [31:0] status;
        reg [31:0] decoded;
        reg [31:0] cycles;
        reg [31:0] version;
        begin
            apply_reset;

            encode_codeword(info, v_word, x_word);
            compute_expected(v_word, expected);
            for (j = 0; j < N; j = j + 1)
                llr_buf[j] = (x_word[j] == 1'b0) ? LLR_POS : LLR_NEG;

            axi_read(ADDR_VERSION, version);
            write_llrs;
            axi_write(ADDR_CTRL, 32'h0000_0001);

            repeat (4) @(posedge clk);
            axi_read(ADDR_STATUS, status);
            if (status[1] !== 1'b1)
                $display("    [WARN] BUSY was not observed after START, status=0x%0h", status);

            timeout = 0;
            status = 32'd0;
            while (!status[0] && timeout < (N * 4000)) begin
                axi_read(ADDR_STATUS, status);
                timeout = timeout + 1;
            end

            axi_read(ADDR_DECODED, decoded);
            axi_read(ADDR_CYCLE_COUNT, cycles);

            if (!status[0]) begin
                $display("  FAIL  %-20s TIMEOUT waiting for DONE", tc_name);
                fail_count = fail_count + 1;
            end else if (status[1]) begin
                $display("  FAIL  %-20s DONE set but BUSY still high status=0x%0h", tc_name, status);
                fail_count = fail_count + 1;
            end else if (decoded[15:0] !== expected) begin
                $display("  FAIL  %-20s info=0x%0h got=0x%0h expected=0x%0h",
                         tc_name, info, decoded[15:0], expected);
                fail_count = fail_count + 1;
            end else if (cycles == 32'd0) begin
                $display("  FAIL  %-20s CYCLE_COUNT stayed zero", tc_name);
                fail_count = fail_count + 1;
            end else if (version !== 32'h3220_1002) begin
                $display("  FAIL  %-20s VERSION mismatch got=0x%0h", tc_name, version);
                fail_count = fail_count + 1;
            end else begin
                $display("  PASS  %-20s info=0x%0h decoded=0x%0h cycles=%0d",
                         tc_name, info, decoded[15:0], cycles);
                pass_count = pass_count + 1;
            end
        end
    endtask

    initial begin
        $dumpfile("tb_decoder_axi_lite_wrapper.vcd");
        $dumpvars(0, tb_decoder_axi_lite_wrapper);

        pass_count = 0;
        fail_count = 0;

        $display("\n========== Decoder AXI-Lite Wrapper Testbench ==========");
        run_wrapper_test(16'h0000, "WRAP_all_zeros");
        run_wrapper_test(16'hFFFF, "WRAP_all_ones");
        run_wrapper_test(16'h1234, "WRAP_1234");
        run_wrapper_test(16'h55AA, "WRAP_55AA");

        $display("\n========================================================");
        $display("  RESULTS: %0d / %0d tests passed", pass_count, pass_count + fail_count);
        $display("========================================================\n");

        if (fail_count == 0)
            $display("  ALL WRAPPER TESTS PASSED\n");
        else
            $display("  %0d WRAPPER TEST(S) FAILED\n", fail_count);

        $finish;
    end

endmodule
