// =============================================================================
// decoder_axi_lite_wrapper.v
//
// AXI4-Lite register wrapper for the N=32 polar decoder demo.
//
// Register map:
//   0x00 CTRL        W: bit[0] START, bit[1] CLEAR_DONE
//   0x04 STATUS      R: bit[0] DONE, bit[1] BUSY
//   0x08 VERSION     R: fixed signature/config
//   0x0C RESERVED    R: zero
//   0x10-0x4C LLR    W/R: LLR_PACKED[0..15], {llr[2i+1], llr[2i]}
//   0x50 DECODED     R: decoded bits in [15:0]
//   0x54 CYCLE_COUNT R: cycles from decode_start until decode_done
// =============================================================================
`include "polar_params.vh"

module decoder_axi_lite_wrapper #(
    parameter integer C_S_AXI_ADDR_WIDTH = 8,
    parameter integer C_S_AXI_DATA_WIDTH = 32,
    parameter [31:0] VERSION_VALUE = 32'h3220_1002
)(
    input  wire                                  s_axi_aclk,
    input  wire                                  s_axi_aresetn,

    input  wire [C_S_AXI_ADDR_WIDTH-1:0]         s_axi_awaddr,
    input  wire                                  s_axi_awvalid,
    output reg                                   s_axi_awready,

    input  wire [C_S_AXI_DATA_WIDTH-1:0]         s_axi_wdata,
    input  wire [(C_S_AXI_DATA_WIDTH/8)-1:0]     s_axi_wstrb,
    input  wire                                  s_axi_wvalid,
    output reg                                   s_axi_wready,

    output reg  [1:0]                            s_axi_bresp,
    output reg                                   s_axi_bvalid,
    input  wire                                  s_axi_bready,

    input  wire [C_S_AXI_ADDR_WIDTH-1:0]         s_axi_araddr,
    input  wire                                  s_axi_arvalid,
    output reg                                   s_axi_arready,

    output reg  [C_S_AXI_DATA_WIDTH-1:0]         s_axi_rdata,
    output reg  [1:0]                            s_axi_rresp,
    output reg                                   s_axi_rvalid,
    input  wire                                  s_axi_rready
);

    localparam [7:0] ADDR_CTRL        = 8'h00;
    localparam [7:0] ADDR_STATUS      = 8'h04;
    localparam [7:0] ADDR_VERSION     = 8'h08;
    localparam [7:0] ADDR_LLR_BASE    = 8'h10;
    localparam [7:0] ADDR_LLR_LAST    = 8'h4C;
    localparam [7:0] ADDR_DECODED     = 8'h50;
    localparam [7:0] ADDR_CYCLE_COUNT = 8'h54;

    localparam [1:0]
        WS_IDLE  = 2'd0,
        WS_LOAD  = 2'd1,
        WS_START = 2'd2,
        WS_WAIT  = 2'd3;

    reg [31:0] llr_packed [0:15];
    reg [15:0] decoded_r;
    reg [31:0] cycle_count_r;
    reg done_r;
    reg busy_r;

    reg [1:0] wrapper_state;
    reg [`LOG2_N-1:0] load_idx;

    reg decoder_llr_valid;
    reg signed [`LLR_WIDTH-1:0] decoder_llr_in;
    reg [`LOG2_N-1:0] decoder_llr_addr;
    reg decoder_start;
    wire decoder_done;
    wire [`K-1:0] decoder_info_bits;

    reg aw_captured;
    reg w_captured;
    reg [C_S_AXI_ADDR_WIDTH-1:0] awaddr_r;
    reg [C_S_AXI_DATA_WIDTH-1:0] wdata_r;
    reg [(C_S_AXI_DATA_WIDTH/8)-1:0] wstrb_r;

    integer ri;

    function [31:0] apply_wstrb;
        input [31:0] old_word;
        input [31:0] new_word;
        input [3:0] strobe;
        begin
            apply_wstrb = old_word;
            if (strobe[0]) apply_wstrb[7:0]   = new_word[7:0];
            if (strobe[1]) apply_wstrb[15:8]  = new_word[15:8];
            if (strobe[2]) apply_wstrb[23:16] = new_word[23:16];
            if (strobe[3]) apply_wstrb[31:24] = new_word[31:24];
        end
    endfunction

    function [31:0] read_reg;
        input [7:0] addr;
        integer idx;
        begin
            if (addr == ADDR_STATUS) begin
                read_reg = {30'd0, busy_r, done_r};
            end else if (addr == ADDR_VERSION) begin
                read_reg = VERSION_VALUE;
            end else if (addr >= ADDR_LLR_BASE && addr <= ADDR_LLR_LAST) begin
                idx = (addr - ADDR_LLR_BASE) >> 2;
                read_reg = llr_packed[idx];
            end else if (addr == ADDR_DECODED) begin
                read_reg = {16'd0, decoded_r};
            end else if (addr == ADDR_CYCLE_COUNT) begin
                read_reg = cycle_count_r;
            end else begin
                read_reg = 32'd0;
            end
        end
    endfunction

    parallel_scl_decoder_top u_decoder (
        .clk          (s_axi_aclk),
        .rst_n        (s_axi_aresetn),
        .llr_valid    (decoder_llr_valid),
        .llr_in       (decoder_llr_in),
        .llr_addr     (decoder_llr_addr),
        .decode_start (decoder_start),
        .decode_done  (decoder_done),
        .info_bits    (decoder_info_bits)
    );

    always @(posedge s_axi_aclk) begin
        if (!s_axi_aresetn) begin
            s_axi_awready    <= 1'b0;
            s_axi_wready     <= 1'b0;
            s_axi_bresp      <= 2'b00;
            s_axi_bvalid     <= 1'b0;
            s_axi_arready    <= 1'b0;
            s_axi_rdata      <= 32'd0;
            s_axi_rresp      <= 2'b00;
            s_axi_rvalid     <= 1'b0;
            aw_captured      <= 1'b0;
            w_captured       <= 1'b0;
            awaddr_r         <= {C_S_AXI_ADDR_WIDTH{1'b0}};
            wdata_r          <= {C_S_AXI_DATA_WIDTH{1'b0}};
            wstrb_r          <= {(C_S_AXI_DATA_WIDTH/8){1'b0}};
            done_r           <= 1'b0;
            busy_r           <= 1'b0;
            decoded_r        <= 16'd0;
            cycle_count_r    <= 32'd0;
            wrapper_state    <= WS_IDLE;
            load_idx         <= {`LOG2_N{1'b0}};
            decoder_llr_valid<= 1'b0;
            decoder_llr_in   <= {`LLR_WIDTH{1'b0}};
            decoder_llr_addr <= {`LOG2_N{1'b0}};
            decoder_start    <= 1'b0;
            for (ri = 0; ri < 16; ri = ri + 1)
                llr_packed[ri] <= 32'd0;
        end else begin
            s_axi_awready     <= 1'b0;
            s_axi_wready      <= 1'b0;
            s_axi_arready     <= 1'b0;
            decoder_llr_valid <= 1'b0;
            decoder_start     <= 1'b0;

            if (s_axi_bvalid && s_axi_bready)
                s_axi_bvalid <= 1'b0;

            if (s_axi_rvalid && s_axi_rready)
                s_axi_rvalid <= 1'b0;

            if (!aw_captured && !s_axi_bvalid && s_axi_awvalid) begin
                s_axi_awready <= 1'b1;
                awaddr_r      <= s_axi_awaddr;
                aw_captured   <= 1'b1;
            end

            if (!w_captured && !s_axi_bvalid && s_axi_wvalid) begin
                s_axi_wready <= 1'b1;
                wdata_r      <= s_axi_wdata;
                wstrb_r      <= s_axi_wstrb;
                w_captured   <= 1'b1;
            end

            if (aw_captured && w_captured && !s_axi_bvalid) begin
                if (awaddr_r[7:0] == ADDR_CTRL) begin
                    if (wdata_r[1])
                        done_r <= 1'b0;
                    if (wdata_r[0] && !busy_r) begin
                        done_r        <= 1'b0;
                        busy_r        <= 1'b1;
                        cycle_count_r <= 32'd0;
                        load_idx      <= {`LOG2_N{1'b0}};
                        wrapper_state <= WS_LOAD;
                    end
                end else if (awaddr_r[7:0] >= ADDR_LLR_BASE && awaddr_r[7:0] <= ADDR_LLR_LAST) begin
                    llr_packed[(awaddr_r[7:0] - ADDR_LLR_BASE) >> 2]
                        <= apply_wstrb(
                            llr_packed[(awaddr_r[7:0] - ADDR_LLR_BASE) >> 2],
                            wdata_r,
                            wstrb_r
                        );
                end

                s_axi_bresp  <= 2'b00;
                s_axi_bvalid <= 1'b1;
                aw_captured  <= 1'b0;
                w_captured   <= 1'b0;
            end

            if (!s_axi_rvalid && s_axi_arvalid) begin
                s_axi_arready <= 1'b1;
                s_axi_rdata   <= read_reg(s_axi_araddr[7:0]);
                s_axi_rresp   <= 2'b00;
                s_axi_rvalid  <= 1'b1;
            end

            case (wrapper_state)
                WS_IDLE: begin
                    load_idx <= {`LOG2_N{1'b0}};
                end

                WS_LOAD: begin
                    decoder_llr_valid <= 1'b1;
                    decoder_llr_addr  <= load_idx;
                    decoder_llr_in    <= load_idx[0]
                        ? llr_packed[load_idx >> 1][31:16]
                        : llr_packed[load_idx >> 1][15:0];

                    if (load_idx == `N - 1) begin
                        wrapper_state <= WS_START;
                    end else begin
                        load_idx <= load_idx + 1'b1;
                    end
                end

                WS_START: begin
                    decoder_start  <= 1'b1;
                    wrapper_state  <= WS_WAIT;
                    cycle_count_r  <= 32'd0;
                end

                WS_WAIT: begin
                    cycle_count_r <= cycle_count_r + 1'b1;
                    if (decoder_done) begin
                        decoded_r     <= decoder_info_bits[15:0];
                        done_r        <= 1'b1;
                        busy_r        <= 1'b0;
                        wrapper_state <= WS_IDLE;
                    end
                end

                default: begin
                    wrapper_state <= WS_IDLE;
                end
            endcase
        end
    end

endmodule
