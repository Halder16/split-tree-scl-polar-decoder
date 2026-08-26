###############################################################################
# zybo_z7_parallel_scl_decoder_top.xdc
#
# Board: Zybo Z7 Rev. B, compatible with Zybo Z7-10 / Z7-20 master XDC.
# Top:   parallel_scl_decoder_top
#
# This maps the raw decoder pins directly to switches, buttons, LEDs, and PMODs.
# It is valid for implementation, but it is a low-level lab pinout, not a polished
# board user interface. For real demos, prefer a UART/AXI/VIO wrapper.
###############################################################################

###############################################################################
# Clock
###############################################################################

set_property -dict { PACKAGE_PIN K17 IOSTANDARD LVCMOS33 } [get_ports { clk }]
create_clock -add -name sys_clk_pin -period 8.00 -waveform {0 4} [get_ports { clk }]

###############################################################################
# Board Controls
###############################################################################

# rst_n is active-low. SW0=1 means run, SW0=0 means reset.
set_property -dict { PACKAGE_PIN G15 IOSTANDARD LVCMOS33 } [get_ports { rst_n }]

# SW1 gates/marks an incoming LLR word as valid.
set_property -dict { PACKAGE_PIN P15 IOSTANDARD LVCMOS33 } [get_ports { llr_valid }]

# BTN0 starts decode. Button inputs are asynchronous; synchronize/debounce in a
# wrapper before serious hardware use.
set_property -dict { PACKAGE_PIN K18 IOSTANDARD LVCMOS33 } [get_ports { decode_start }]

###############################################################################
# Status LEDs
###############################################################################

set_property -dict { PACKAGE_PIN M14 IOSTANDARD LVCMOS33 } [get_ports { decode_done }]
set_property -dict { PACKAGE_PIN M15 IOSTANDARD LVCMOS33 } [get_ports { info_bits[0] }]
set_property -dict { PACKAGE_PIN G14 IOSTANDARD LVCMOS33 } [get_ports { info_bits[1] }]
set_property -dict { PACKAGE_PIN D18 IOSTANDARD LVCMOS33 } [get_ports { info_bits[2] }]

###############################################################################
# Address / Extra Info Bits on Switches and Buttons
###############################################################################

set_property -dict { PACKAGE_PIN W13 IOSTANDARD LVCMOS33 } [get_ports { llr_addr[0] }]
set_property -dict { PACKAGE_PIN T16 IOSTANDARD LVCMOS33 } [get_ports { llr_addr[1] }]
set_property -dict { PACKAGE_PIN P16 IOSTANDARD LVCMOS33 } [get_ports { llr_addr[2] }]
set_property -dict { PACKAGE_PIN K19 IOSTANDARD LVCMOS33 } [get_ports { llr_addr[3] }]
set_property -dict { PACKAGE_PIN Y16 IOSTANDARD LVCMOS33 } [get_ports { llr_addr[4] }]

###############################################################################
# PMOD JA + JC: llr_in[15:0]
###############################################################################

# JA
set_property -dict { PACKAGE_PIN N15 IOSTANDARD LVCMOS33 } [get_ports { llr_in[0] }]
set_property -dict { PACKAGE_PIN L14 IOSTANDARD LVCMOS33 } [get_ports { llr_in[1] }]
set_property -dict { PACKAGE_PIN K16 IOSTANDARD LVCMOS33 } [get_ports { llr_in[2] }]
set_property -dict { PACKAGE_PIN K14 IOSTANDARD LVCMOS33 } [get_ports { llr_in[3] }]
set_property -dict { PACKAGE_PIN N16 IOSTANDARD LVCMOS33 } [get_ports { llr_in[4] }]
set_property -dict { PACKAGE_PIN L15 IOSTANDARD LVCMOS33 } [get_ports { llr_in[5] }]
set_property -dict { PACKAGE_PIN J16 IOSTANDARD LVCMOS33 } [get_ports { llr_in[6] }]
set_property -dict { PACKAGE_PIN J14 IOSTANDARD LVCMOS33 } [get_ports { llr_in[7] }]

# JC
set_property -dict { PACKAGE_PIN V15 IOSTANDARD LVCMOS33 } [get_ports { llr_in[8] }]
set_property -dict { PACKAGE_PIN W15 IOSTANDARD LVCMOS33 } [get_ports { llr_in[9] }]
set_property -dict { PACKAGE_PIN T11 IOSTANDARD LVCMOS33 } [get_ports { llr_in[10] }]
set_property -dict { PACKAGE_PIN T10 IOSTANDARD LVCMOS33 } [get_ports { llr_in[11] }]
set_property -dict { PACKAGE_PIN W14 IOSTANDARD LVCMOS33 } [get_ports { llr_in[12] }]
set_property -dict { PACKAGE_PIN Y14 IOSTANDARD LVCMOS33 } [get_ports { llr_in[13] }]
set_property -dict { PACKAGE_PIN T12 IOSTANDARD LVCMOS33 } [get_ports { llr_in[14] }]
set_property -dict { PACKAGE_PIN U12 IOSTANDARD LVCMOS33 } [get_ports { llr_in[15] }]

###############################################################################
# PMOD JD + JE: info_bits[3:15]
###############################################################################

# JD
set_property -dict { PACKAGE_PIN T14 IOSTANDARD LVCMOS33 } [get_ports { info_bits[3] }]
set_property -dict { PACKAGE_PIN T15 IOSTANDARD LVCMOS33 } [get_ports { info_bits[4] }]
set_property -dict { PACKAGE_PIN P14 IOSTANDARD LVCMOS33 } [get_ports { info_bits[5] }]
set_property -dict { PACKAGE_PIN R14 IOSTANDARD LVCMOS33 } [get_ports { info_bits[6] }]
set_property -dict { PACKAGE_PIN U14 IOSTANDARD LVCMOS33 } [get_ports { info_bits[7] }]
set_property -dict { PACKAGE_PIN U15 IOSTANDARD LVCMOS33 } [get_ports { info_bits[8] }]
set_property -dict { PACKAGE_PIN V17 IOSTANDARD LVCMOS33 } [get_ports { info_bits[9] }]
set_property -dict { PACKAGE_PIN V18 IOSTANDARD LVCMOS33 } [get_ports { info_bits[10] }]

# JE
set_property -dict { PACKAGE_PIN V12 IOSTANDARD LVCMOS33 } [get_ports { info_bits[11] }]
set_property -dict { PACKAGE_PIN W16 IOSTANDARD LVCMOS33 } [get_ports { info_bits[12] }]
set_property -dict { PACKAGE_PIN J15 IOSTANDARD LVCMOS33 } [get_ports { info_bits[13] }]
set_property -dict { PACKAGE_PIN H15 IOSTANDARD LVCMOS33 } [get_ports { info_bits[14] }]
set_property -dict { PACKAGE_PIN V13 IOSTANDARD LVCMOS33 } [get_ports { info_bits[15] }]

###############################################################################
# Notes
###############################################################################

# Raw buttons/switches are asynchronous to clk and are not debounced.
# This XDC lets Vivado place/route and generate a bitstream, but a wrapper with
# synchronization, debouncing, and a sane load protocol is strongly recommended.
