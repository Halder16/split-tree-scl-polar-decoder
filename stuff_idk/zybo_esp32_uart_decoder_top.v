// =============================================================================
// zybo_esp32_uart_decoder_top.v
//
// UART decoder top for the Zybo Z7 <-> external UART-device PMOD link.
// The FPGA waits for:
//   0xAA, 32 payload bytes, 0x55
// and replies:
//   0xBB, u_hat[7:0], u_hat[15:8], 0x55
//
// The payload bytes are signed int8 LLRs in order LLR[0]..LLR[31]. They are
// shifted into the existing decoder as signed 16-bit fixed-point values.
// =============================================================================

`include "polar_params.vh"

module zybo_esp32_uart_decoder_top #(
    // Internal clock is 25 MHz. 25 MHz / 115200 baud = 217.014.
    parameter integer CLKS_PER_BIT = 217,
    parameter integer LED_PULSE_CLKS = 2500000,
    parameter integer PASS_BLINK_CLKS = 12500000,
    // 25 MHz * 2 seconds. This is intentionally generous for board bring-up.
    parameter integer DECODE_TIMEOUT_CLKS = 50000000
) (
    input  wire clk125,
    input  wire fpga_rx,
    output wire fpga_tx,
    output reg  led_pass,
    output reg  led_fail,
    output reg  led_rx,
    output reg  led_tx
);

    wire [7:0] rx_data;
    wire       rx_valid;
    wire       tx_busy;
    wire [255:0] payload_bytes;
    wire       packet_valid;
    wire       frame_error;

    reg [7:0] tx_data;
    reg       tx_start;
    reg [31:0] tx_led_count;
    reg [31:0] rx_led_count;
    reg [31:0] pass_blink_count;
    reg [31:0] decode_timeout_count;
    reg        link_passed;
    reg [3:0] state;
    reg [1:0] resp_index;
    reg [4:0] load_index;
    reg [15:0] decoded_word;
    reg signed [`LLR_WIDTH-1:0] dec_llr_in;
    reg [`LOG2_N-1:0] dec_llr_addr;
    reg dec_llr_valid;
    reg dec_start;
    wire dec_done;
    wire [`K-1:0] dec_info_bits;
    wire clk;
    wire clk_locked;

    localparam [3:0]
        S_WAIT_PACKET  = 4'd0,
        S_LOAD         = 4'd1,
        S_START_DECODE = 4'd2,
        S_WAIT_DECODE  = 4'd3,
        S_CAPTURE      = 4'd4,
        S_RESPOND      = 4'd5,
        S_RESPOND_WAIT = 4'd6;

    clk125_to_25 u_clkgen (
        .clk125(clk125),
        .clk25(clk),
        .locked(clk_locked)
    );

    // No external reset is required for the demo. The small delay gives the
    // UART state machines and decoder a clean release after the MMCM locks.
    reg [7:0] reset_count = 8'd0;
    wire rst_n = clk_locked && (&reset_count);

    always @(posedge clk) begin
        if (!clk_locked)
            reset_count <= 8'd0;
        else if (!rst_n)
            reset_count <= reset_count + 8'd1;
    end

    uart_rx #(
        .CLKS_PER_BIT(CLKS_PER_BIT)
    ) u_uart_rx (
        .clk(clk),
        .rst_n(rst_n),
        .rx(fpga_rx),
        .rx_data(rx_data),
        .rx_valid(rx_valid)
    );

    uart_tx #(
        .CLKS_PER_BIT(CLKS_PER_BIT)
    ) u_uart_tx (
        .clk(clk),
        .rst_n(rst_n),
        .tx_data(tx_data),
        .tx_start(tx_start),
        .tx(fpga_tx),
        .tx_busy(tx_busy)
    );

    packet_framer #(
        .PAYLOAD_BYTES(32),
        .SOF(8'hAA),
        .EOF_BYTE(8'h55)
    ) u_packet_framer (
        .clk(clk),
        .rst_n(rst_n),
        .rx_data(rx_data),
        .rx_valid(rx_valid),
        .payload_bytes(payload_bytes),
        .packet_valid(packet_valid),
        .frame_error(frame_error)
    );

    parallel_scl_decoder_top #(
        .USE_HARD_RECONSTRUCTION_OUTPUT(1)
    ) u_decoder (
        .clk(clk),
        .rst_n(rst_n),
        .llr_valid(dec_llr_valid),
        .llr_in(dec_llr_in),
        .llr_addr(dec_llr_addr),
        .decode_start(dec_start),
        .decode_done(dec_done),
        .info_bits(dec_info_bits)
    );

    function signed [`LLR_WIDTH-1:0] payload_to_llr;
        input [7:0] b;
        reg signed [15:0] extended;
        begin
            extended = {{8{b[7]}}, b};
            payload_to_llr = extended <<< 7;
        end
    endfunction

    function [7:0] response_byte;
        input [1:0] index;
        begin
            case (index)
                2'd0: response_byte = 8'hBB;
                2'd1: response_byte = decoded_word[7:0];
                2'd2: response_byte = decoded_word[15:8];
                default: response_byte = 8'h55;
            endcase
        end
    endfunction

    always @(posedge clk) begin
        if (!rst_n) begin
            tx_data <= 8'd0;
            tx_start <= 1'b0;
            tx_led_count <= 32'd0;
            rx_led_count <= 32'd0;
            pass_blink_count <= 32'd0;
            decode_timeout_count <= 32'd0;
            link_passed <= 1'b0;
            state <= S_WAIT_PACKET;
            resp_index <= 2'd0;
            load_index <= 5'd0;
            decoded_word <= 16'd0;
            dec_llr_in <= {`LLR_WIDTH{1'b0}};
            dec_llr_addr <= {`LOG2_N{1'b0}};
            dec_llr_valid <= 1'b0;
            dec_start <= 1'b0;
            led_pass <= 1'b0;
            led_fail <= 1'b0;
            led_rx <= 1'b0;
            led_tx <= 1'b0;
        end else begin
            tx_start <= 1'b0;
            dec_llr_valid <= 1'b0;
            dec_start <= 1'b0;

            if (tx_led_count != 32'd0) begin
                tx_led_count <= tx_led_count - 32'd1;
                led_tx <= 1'b1;
            end else begin
                led_tx <= 1'b0;
            end

            if (rx_led_count != 32'd0) begin
                rx_led_count <= rx_led_count - 32'd1;
                led_rx <= 1'b1;
            end else begin
                led_rx <= 1'b0;
            end

            if (link_passed && !led_fail) begin
                if (pass_blink_count == (PASS_BLINK_CLKS - 1)) begin
                    pass_blink_count <= 32'd0;
                    led_pass <= ~led_pass;
                end else begin
                    pass_blink_count <= pass_blink_count + 32'd1;
                end
            end else begin
                pass_blink_count <= 32'd0;
                led_pass <= 1'b0;
            end

            if (rx_valid)
                rx_led_count <= LED_PULSE_CLKS[31:0];

            if (frame_error)
                led_fail <= 1'b1;

            case (state)
                S_WAIT_PACKET: begin
                    if (packet_valid) begin
                        load_index <= 5'd0;
                        decode_timeout_count <= 32'd0;
                        state <= S_LOAD;
                    end
                end

                S_LOAD: begin
                    dec_llr_valid <= 1'b1;
                    dec_llr_addr <= load_index;
                    dec_llr_in <= payload_to_llr(payload_bytes[load_index*8 +: 8]);

                    if (load_index == 5'd31) begin
                        load_index <= 5'd0;
                        state <= S_START_DECODE;
                    end else begin
                        load_index <= load_index + 5'd1;
                    end
                end

                S_START_DECODE: begin
                    dec_start <= 1'b1;
                    state <= S_WAIT_DECODE;
                end

                S_WAIT_DECODE: begin
                    if (dec_done) begin
                        state <= S_CAPTURE;
                    end else if (decode_timeout_count == (DECODE_TIMEOUT_CLKS - 1)) begin
                        decoded_word <= 16'hEEEE;
                        led_fail <= 1'b1;
                        resp_index <= 2'd0;
                        state <= S_RESPOND;
                    end else begin
                        decode_timeout_count <= decode_timeout_count + 32'd1;
                    end
                end

                S_CAPTURE: begin
                    decoded_word <= dec_info_bits[15:0];
                    link_passed <= 1'b1;
                    resp_index <= 2'd0;
                    state <= S_RESPOND;
                end

                S_RESPOND: begin
                    if (!tx_busy) begin
                        tx_data <= response_byte(resp_index);
                        tx_start <= 1'b1;
                        tx_led_count <= LED_PULSE_CLKS[31:0];
                        state <= S_RESPOND_WAIT;
                    end
                end

                S_RESPOND_WAIT: begin
                    if (!tx_busy && !tx_start) begin
                        if (resp_index == 2'd3) begin
                            resp_index <= 2'd0;
                            state <= S_WAIT_PACKET;
                        end else begin
                            resp_index <= resp_index + 2'd1;
                            state <= S_RESPOND;
                        end
                    end
                end

                default: state <= S_WAIT_PACKET;
            endcase
        end
    end

endmodule
