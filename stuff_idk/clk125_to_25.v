// =============================================================================
// clk125_to_25.v
//
// 7-series MMCM wrapper: 125 MHz input -> 25 MHz output.
// Used so the current decoder runs at the timing-clean board-demo frequency.
// =============================================================================

module clk125_to_25 (
    input  wire clk125,
    output wire clk25,
    output wire locked
);

`ifdef __ICARUS__
    // Simulation/compile fallback. Real hardware uses the MMCM below.
    assign clk25 = clk125;
    assign locked = 1'b1;
`else
    wire clkfb;
    wire clkfb_buf;
    wire clk25_unbuf;

    MMCME2_BASE #(
        .BANDWIDTH("OPTIMIZED"),
        .CLKFBOUT_MULT_F(8.000),
        .CLKFBOUT_PHASE(0.000),
        .CLKIN1_PERIOD(8.000),
        .CLKOUT0_DIVIDE_F(40.000),
        .CLKOUT0_DUTY_CYCLE(0.500),
        .CLKOUT0_PHASE(0.000),
        .DIVCLK_DIVIDE(1),
        .REF_JITTER1(0.010),
        .STARTUP_WAIT("FALSE")
    ) u_mmcm (
        .CLKIN1(clk125),
        .CLKFBIN(clkfb_buf),
        .CLKFBOUT(clkfb),
        .CLKFBOUTB(),
        .CLKOUT0(clk25_unbuf),
        .CLKOUT0B(),
        .CLKOUT1(),
        .CLKOUT1B(),
        .CLKOUT2(),
        .CLKOUT2B(),
        .CLKOUT3(),
        .CLKOUT3B(),
        .CLKOUT4(),
        .CLKOUT5(),
        .CLKOUT6(),
        .LOCKED(locked),
        .PWRDWN(1'b0),
        .RST(1'b0)
    );

    BUFG u_fb_bufg (
        .I(clkfb),
        .O(clkfb_buf)
    );

    BUFG u_clk25_bufg (
        .I(clk25_unbuf),
        .O(clk25)
    );
`endif

endmodule
