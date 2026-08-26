// =============================================================================
// packet_framer.v
//
// Receives one UART byte stream and recognizes:
//   0xAA, 32 payload bytes, 0x55
//
// On a valid frame, packet_valid pulses for one clk and payload_bytes contains
// the 32 payload bytes in receive order. Bad stop bytes reset the parser and
// pulse frame_error.
// =============================================================================

module packet_framer #(
    parameter integer PAYLOAD_BYTES = 32,
    parameter [7:0] SOF = 8'hAA,
    parameter [7:0] EOF_BYTE = 8'h55
) (
    input  wire                         clk,
    input  wire                         rst_n,
    input  wire [7:0]                   rx_data,
    input  wire                         rx_valid,
    output reg  [PAYLOAD_BYTES*8-1:0]   payload_bytes,
    output reg                          packet_valid,
    output reg                          frame_error
);

    localparam [1:0]
        S_WAIT_SOF = 2'd0,
        S_PAYLOAD  = 2'd1,
        S_WAIT_EOF = 2'd2;

    reg [1:0] state;
    reg [5:0] byte_count;
    integer i;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state <= S_WAIT_SOF;
            byte_count <= 6'd0;
            payload_bytes <= {PAYLOAD_BYTES*8{1'b0}};
            packet_valid <= 1'b0;
            frame_error <= 1'b0;
        end else begin
            packet_valid <= 1'b0;
            frame_error <= 1'b0;

            if (rx_valid) begin
                case (state)
                    S_WAIT_SOF: begin
                        byte_count <= 6'd0;
                        if (rx_data == SOF)
                            state <= S_PAYLOAD;
                    end

                    S_PAYLOAD: begin
                        payload_bytes[byte_count*8 +: 8] <= rx_data;

                        if (byte_count == (PAYLOAD_BYTES - 1)) begin
                            byte_count <= 6'd0;
                            state <= S_WAIT_EOF;
                        end else begin
                            byte_count <= byte_count + 6'd1;
                        end
                    end

                    S_WAIT_EOF: begin
                        if (rx_data == EOF_BYTE) begin
                            packet_valid <= 1'b1;
                        end else begin
                            frame_error <= 1'b1;
                        end

                        byte_count <= 6'd0;
                        state <= (rx_data == SOF) ? S_PAYLOAD : S_WAIT_SOF;

                        if (rx_data == SOF) begin
                            for (i = 0; i < PAYLOAD_BYTES; i = i + 1)
                                payload_bytes[i*8 +: 8] <= 8'd0;
                        end
                    end

                    default: begin
                        state <= S_WAIT_SOF;
                        byte_count <= 6'd0;
                    end
                endcase
            end
        end
    end

endmodule
