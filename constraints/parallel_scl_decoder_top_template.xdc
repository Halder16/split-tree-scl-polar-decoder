###############################################################################
# parallel_scl_decoder_top_template.xdc
#
# Target RTL top: parallel_scl_decoder_top
# Target part:    xc7z010clg400-1
#
# This file is intentionally split into:
#   1. Active timing constraints that are safe without knowing the board.
#   2. Commented pin placeholders that must be filled from the board master XDC
#      or schematic before bitstream generation/programming.
#
# Do not upload a bitstream with unconstrained top-level I/O pins.
###############################################################################

###############################################################################
# Clock
###############################################################################

# Update the period if your board clock is not 100 MHz.
# Common Zynq-7010 boards often expose a 100 MHz PL/system clock, but the exact
# port/package pin is board-specific.
create_clock -name clk -period 10.000 [get_ports clk]

###############################################################################
# Basic I/O Electrical Defaults
###############################################################################

# Uncomment only after confirming the connected bank voltage on your board.
# Many PMOD/switch/LED headers are LVCMOS33, but not every board/bank is 3.3 V.
#
# set_property IOSTANDARD LVCMOS33 [get_ports {clk rst_n llr_valid decode_start}]
# set_property IOSTANDARD LVCMOS33 [get_ports {llr_in[*] llr_addr[*]}]
# set_property IOSTANDARD LVCMOS33 [get_ports {decode_done info_bits[*]}]

###############################################################################
# Pin Assignments
###############################################################################

# Fill these PACKAGE_PIN values from your board's master XDC.
# The xc7z010clg400-1 datasheet gives package/device limits, not the mapping
# from board peripherals such as buttons, switches, LEDs, PMODs, or clocks to
# package pins.

# Clock and control
# set_property PACKAGE_PIN <BOARD_CLK_PIN> [get_ports clk]
# set_property PACKAGE_PIN <BOARD_RESET_PIN> [get_ports rst_n]
# set_property PACKAGE_PIN <BOARD_LLR_VALID_PIN> [get_ports llr_valid]
# set_property PACKAGE_PIN <BOARD_DECODE_START_PIN> [get_ports decode_start]
# set_property PACKAGE_PIN <BOARD_DECODE_DONE_PIN> [get_ports decode_done]

# Serial LLR input bus: signed 16-bit.
# set_property PACKAGE_PIN <BOARD_LLR_IN_0_PIN>  [get_ports {llr_in[0]}]
# set_property PACKAGE_PIN <BOARD_LLR_IN_1_PIN>  [get_ports {llr_in[1]}]
# set_property PACKAGE_PIN <BOARD_LLR_IN_2_PIN>  [get_ports {llr_in[2]}]
# set_property PACKAGE_PIN <BOARD_LLR_IN_3_PIN>  [get_ports {llr_in[3]}]
# set_property PACKAGE_PIN <BOARD_LLR_IN_4_PIN>  [get_ports {llr_in[4]}]
# set_property PACKAGE_PIN <BOARD_LLR_IN_5_PIN>  [get_ports {llr_in[5]}]
# set_property PACKAGE_PIN <BOARD_LLR_IN_6_PIN>  [get_ports {llr_in[6]}]
# set_property PACKAGE_PIN <BOARD_LLR_IN_7_PIN>  [get_ports {llr_in[7]}]
# set_property PACKAGE_PIN <BOARD_LLR_IN_8_PIN>  [get_ports {llr_in[8]}]
# set_property PACKAGE_PIN <BOARD_LLR_IN_9_PIN>  [get_ports {llr_in[9]}]
# set_property PACKAGE_PIN <BOARD_LLR_IN_10_PIN> [get_ports {llr_in[10]}]
# set_property PACKAGE_PIN <BOARD_LLR_IN_11_PIN> [get_ports {llr_in[11]}]
# set_property PACKAGE_PIN <BOARD_LLR_IN_12_PIN> [get_ports {llr_in[12]}]
# set_property PACKAGE_PIN <BOARD_LLR_IN_13_PIN> [get_ports {llr_in[13]}]
# set_property PACKAGE_PIN <BOARD_LLR_IN_14_PIN> [get_ports {llr_in[14]}]
# set_property PACKAGE_PIN <BOARD_LLR_IN_15_PIN> [get_ports {llr_in[15]}]

# LLR address bus: LOG2_N = 5 for current N=32 build.
# set_property PACKAGE_PIN <BOARD_LLR_ADDR_0_PIN> [get_ports {llr_addr[0]}]
# set_property PACKAGE_PIN <BOARD_LLR_ADDR_1_PIN> [get_ports {llr_addr[1]}]
# set_property PACKAGE_PIN <BOARD_LLR_ADDR_2_PIN> [get_ports {llr_addr[2]}]
# set_property PACKAGE_PIN <BOARD_LLR_ADDR_3_PIN> [get_ports {llr_addr[3]}]
# set_property PACKAGE_PIN <BOARD_LLR_ADDR_4_PIN> [get_ports {llr_addr[4]}]

# Decoded information bits: K = 16 for current build.
# set_property PACKAGE_PIN <BOARD_INFO_BITS_0_PIN>  [get_ports {info_bits[0]}]
# set_property PACKAGE_PIN <BOARD_INFO_BITS_1_PIN>  [get_ports {info_bits[1]}]
# set_property PACKAGE_PIN <BOARD_INFO_BITS_2_PIN>  [get_ports {info_bits[2]}]
# set_property PACKAGE_PIN <BOARD_INFO_BITS_3_PIN>  [get_ports {info_bits[3]}]
# set_property PACKAGE_PIN <BOARD_INFO_BITS_4_PIN>  [get_ports {info_bits[4]}]
# set_property PACKAGE_PIN <BOARD_INFO_BITS_5_PIN>  [get_ports {info_bits[5]}]
# set_property PACKAGE_PIN <BOARD_INFO_BITS_6_PIN>  [get_ports {info_bits[6]}]
# set_property PACKAGE_PIN <BOARD_INFO_BITS_7_PIN>  [get_ports {info_bits[7]}]
# set_property PACKAGE_PIN <BOARD_INFO_BITS_8_PIN>  [get_ports {info_bits[8]}]
# set_property PACKAGE_PIN <BOARD_INFO_BITS_9_PIN>  [get_ports {info_bits[9]}]
# set_property PACKAGE_PIN <BOARD_INFO_BITS_10_PIN> [get_ports {info_bits[10]}]
# set_property PACKAGE_PIN <BOARD_INFO_BITS_11_PIN> [get_ports {info_bits[11]}]
# set_property PACKAGE_PIN <BOARD_INFO_BITS_12_PIN> [get_ports {info_bits[12]}]
# set_property PACKAGE_PIN <BOARD_INFO_BITS_13_PIN> [get_ports {info_bits[13]}]
# set_property PACKAGE_PIN <BOARD_INFO_BITS_14_PIN> [get_ports {info_bits[14]}]
# set_property PACKAGE_PIN <BOARD_INFO_BITS_15_PIN> [get_ports {info_bits[15]}]

###############################################################################
# Timing Groups
###############################################################################

# The current top-level interface is synchronous to clk. If llr_valid,
# llr_in, llr_addr, decode_start, or rst_n are driven by external asynchronous
# sources such as switches/buttons, add synchronizers in RTL before relying on
# timing exceptions here.

# If rst_n is an asynchronous pushbutton/reset, synchronize it in RTL or
# constrain it explicitly after the board-level reset circuit is known.

###############################################################################
# Bitstream DRC Reminder
###############################################################################

# Do not use these DRC downgrades for hardware programming. They are sometimes
# used only to produce a throwaway netlist/bitstream during early pin planning.
#
# set_property SEVERITY {Warning} [get_drc_checks UCIO-1]
# set_property SEVERITY {Warning} [get_drc_checks NSTD-1]
