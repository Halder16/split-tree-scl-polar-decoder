// =============================================================================
// tb_zybo_esp32_uart_decoder_top.v
//
// UART-level testbench for the real FPGA top.
//
// RTL smoke sim:
//   iverilog -g2005 -D__ICARUS__ -I stuff_idk -o /tmp/tb_zybo.vvp \
//       tb_zybo_esp32_uart_decoder_top.v stuff_idk/*.v
//   vvp /tmp/tb_zybo.vvp
//
// Vivado post-synthesis / post-implementation timing sim:
//   Add this file to Simulation Sources, set it as sim top, keep
//   zybo_esp32_uart_decoder_top as Design Sources top, then launch the
//   post-synthesis or post-implementation timing simulation.
//   Define POST_SYNTH_SIM for timing/netlist simulation so the testbench uses
//   the real 115200-baud bit period and does not override DUT parameters.
// =============================================================================

`timescale 1ns/1ps
`include "polar_params.vh"

module tb_zybo_esp32_uart_decoder_top;

    localparam N         = `N;
    localparam K         = `K;
    localparam LOG2_N    = `LOG2_N;
    localparam N_SUB     = `N_SUB;
    localparam LOG2_NSUB = `LOG2_NSUB;

`ifdef POST_SYNTH_SIM
    localparam real UART_BIT_NS = 8680.555556; // 1 / 115200
`else
`ifdef __ICARUS__
    localparam real UART_BIT_NS = 128.0;       // 16 clk125 cycles
`else
    localparam real UART_BIT_NS = 640.0;       // 16 clk25 cycles
`endif
`endif

    reg clk125;
    reg fpga_rx;
    wire fpga_tx;
    wire led_pass;
    wire led_fail;
    wire led_rx;
    wire led_tx;

    integer rx_timeout_bits;
    integer pass_count;
    integer fail_count;

    integer FREE_V [0:K-1];
    initial begin
        FREE_V[0]  = 0;  FREE_V[1]  = 1;  FREE_V[2]  = 2;  FREE_V[3]  = 4;
        FREE_V[4]  = 5;  FREE_V[5]  = 6;  FREE_V[6]  = 8;  FREE_V[7]  = 9;
        FREE_V[8]  = 10; FREE_V[9]  = 12; FREE_V[10] = 16; FREE_V[11] = 17;
        FREE_V[12] = 18; FREE_V[13] = 20; FREE_V[14] = 24; FREE_V[15] = 28;
    end

`ifdef POST_SYNTH_SIM
    zybo_esp32_uart_decoder_top dut (
        .clk125(clk125),
        .fpga_rx(fpga_rx),
        .fpga_tx(fpga_tx),
        .led_pass(led_pass),
        .led_fail(led_fail),
        .led_rx(led_rx),
        .led_tx(led_tx)
    );
`else
    zybo_esp32_uart_decoder_top #(
        .CLKS_PER_BIT(16),
        .LED_PULSE_CLKS(64),
        .PASS_BLINK_CLKS(256),
        .DECODE_TIMEOUT_CLKS(20000)
    ) dut (
        .clk125(clk125),
        .fpga_rx(fpga_rx),
        .fpga_tx(fpga_tx),
        .led_pass(led_pass),
        .led_fail(led_fail),
        .led_rx(led_rx),
        .led_tx(led_tx)
    );
`endif

    initial clk125 = 1'b0;
    always #4 clk125 = ~clk125; // 125 MHz

    function automatic [LOG2_N-1:0] bit_rev5;
        input integer x;
        integer k;
        reg [LOG2_N-1:0] r;
        begin
            r = 0;
            for (k = 0; k < LOG2_N; k = k + 1)
                r = r | (((x >> k) & 1) << (LOG2_N - 1 - k));
            bit_rev5 = r;
        end
    endfunction

    function automatic [LOG2_NSUB-1:0] bit_rev3;
        input integer x;
        integer k;
        reg [LOG2_NSUB-1:0] r;
        begin
            r = 0;
            for (k = 0; k < LOG2_NSUB; k = k + 1)
                r = r | (((x >> k) & 1) << (LOG2_NSUB - 1 - k));
            bit_rev3 = r;
        end
    endfunction

    task encode_codeword;
        input  [K-1:0] info;
        output [N-1:0] v_out;
        output [N-1:0] x_out;
        integer j, stage, stride, ii, jj;
        reg [N-1:0] v, x;
        begin
            v = {N{1'b0}};
            for (j = 0; j < K; j = j + 1)
                v[FREE_V[j]] = info[j];

            x = v;
            stage = 0;
            while ((1 << stage) < N) begin
                stride = 1 << stage;
                for (ii = 0; ii < N; ii = ii + (2*stride))
                    for (jj = 0; jj < stride; jj = jj + 1)
                        x[ii+jj] = x[ii+jj] ^ x[ii+jj+stride];
                stage = stage + 1;
            end

            v_out = v;
            x_out = x;
        end
    endtask

    task compute_expected;
        input  [N-1:0] v_word;
        output [K-1:0] expected;
        integer i, br, blk, pos, idx;
        reg [N-1:0] u_hat;
        begin
            u_hat = {N{1'b0}};
            for (i = 0; i < N; i = i + 1) begin
                br  = bit_rev5(i);
                blk = br >> LOG2_NSUB;
                pos = bit_rev3(br & (N_SUB - 1));
                idx = pos + blk*N_SUB;
                u_hat[i] = v_word[idx];
            end
            expected = u_hat[K-1:0];
        end
    endtask

    task uart_send_byte;
        input [7:0] data;
        integer b;
        begin
            fpga_rx = 1'b0;
            #(UART_BIT_NS);
            for (b = 0; b < 8; b = b + 1) begin
                fpga_rx = data[b];
                #(UART_BIT_NS);
            end
            fpga_rx = 1'b1;
            #(UART_BIT_NS);
        end
    endtask

    task uart_recv_byte;
        output [7:0] data;
        output timed_out;
        integer b;
        begin
            data = 8'd0;
            timed_out = 1'b0;
            rx_timeout_bits = 0;
            while (fpga_tx && rx_timeout_bits < 320000) begin
                #(UART_BIT_NS / 16.0);
                rx_timeout_bits = rx_timeout_bits + 1;
            end

            if (fpga_tx) begin
                timed_out = 1'b1;
            end else begin
                #(UART_BIT_NS * 1.5);
                for (b = 0; b < 8; b = b + 1) begin
                    data[b] = fpga_tx;
                    #(UART_BIT_NS);
                end
                #(UART_BIT_NS * 0.5);
            end
        end
    endtask

    task run_uart_test;
        input [K-1:0] info;
        input [127:0] name;
        integer i;
        reg [N-1:0] v_word;
        reg [N-1:0] x_word;
        reg [K-1:0] expected;
        reg [7:0] resp0, resp1, resp2, resp3;
        reg timed_out;
        reg [15:0] got;
        begin
            encode_codeword(info, v_word, x_word);
            compute_expected(v_word, expected);

            uart_send_byte(8'hAA);
            for (i = 0; i < N; i = i + 1)
                uart_send_byte(x_word[i] ? 8'he0 : 8'h20);
            uart_send_byte(8'h55);

            uart_recv_byte(resp0, timed_out);
            if (!timed_out) uart_recv_byte(resp1, timed_out);
            if (!timed_out) uart_recv_byte(resp2, timed_out);
            if (!timed_out) uart_recv_byte(resp3, timed_out);

            got = {resp2, resp1};
            if (!timed_out && resp0 == 8'hBB && resp3 == 8'h55 && got == expected) begin
                $display("  PASS  %-20s  info=0x%0h  got=0x%0h", name, info, got);
                pass_count = pass_count + 1;
            end else begin
                $display("  FAIL  %-20s  info=0x%0h  resp=%02h %02h %02h %02h got=0x%0h expected=0x%0h timeout=%0d",
                         name, info, resp0, resp1, resp2, resp3, got, expected, timed_out);
                fail_count = fail_count + 1;
            end
        end
    endtask

    initial begin
        $dumpfile("tb_zybo_esp32_uart_decoder_top.vcd");
        $dumpvars(0, tb_zybo_esp32_uart_decoder_top);

        pass_count = 0;
        fail_count = 0;
        fpga_rx = 1'b1;

        #(UART_BIT_NS * 100.0);
        #1;

        $display("\n========== Zybo UART Decoder Top Testbench ==========");
        run_uart_test(16'h0000, "TC01_all_zeros");
        run_uart_test(16'hFFFF, "TC02_all_ones");
        run_uart_test(16'hAAAA, "TC03_alt_1010");
        run_uart_test(16'h5555, "TC04_alt_0101");
        run_uart_test(16'h0001, "TC05_single_lsb");
        run_uart_test(16'h8000, "TC06_single_msb");
        run_uart_test(16'h00FF, "TC07_low_byte_ones");
        run_uart_test(16'hFF00, "TC08_high_byte_ones");
        run_uart_test(16'h0F0F, "TC09_nibble_0F0F");
        run_uart_test(16'hF0F0, "TC10_nibble_F0F0");
        run_uart_test(16'h1234, "TC11_arb_1234");
        run_uart_test(16'hDEAD, "TC12_arb_DEAD");
        run_uart_test(16'hBEEF, "TC13_arb_BEEF");
        run_uart_test(16'h55AA, "TC14_arb_55AA");
        run_uart_test(16'h0100, "TC15_walk_0100");
        run_uart_test(16'h4000, "TC16_walk_4000");

        $display("\n=====================================================");
        $display("  RESULTS: %0d / %0d tests passed", pass_count, pass_count + fail_count);
        $display("=====================================================\n");

        if (fail_count == 0)
            $display("  ALL UART TOP TESTS PASSED\n");
        else
            $display("  %0d UART TOP TEST(S) FAILED\n", fail_count);

        $finish;
    end

endmodule
