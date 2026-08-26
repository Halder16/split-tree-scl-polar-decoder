###############################################################################
# zybo_z7_esp32_uart_decoder_top.xdc
#
# Board: Zybo Z7-10 / Zybo Z7 Rev. B
# Top:   zybo_esp32_uart_decoder_top
#
# Purpose:
#   Pure-PL UART bridge between Zybo PL and an external ESP32 over Pmod JE.
#   This is the constraint file for the PMOD-UART decoder demo, not for the
#   raw parallel_scl_decoder_top pinout and not for the AXI-Lite wrapper.
###############################################################################

###############################################################################
# Input Clock
###############################################################################

# CLK125 from Ethernet PHY to PL. The RTL instantiates clk125_to_25.v, an MMCM
# wrapper that generates the internal 25 MHz clock for the UART shell and decoder.
set_property -dict { PACKAGE_PIN K17 IOSTANDARD LVCMOS33 } [get_ports { clk125 }]
create_clock -name clk125 -period 8.000 -waveform {0.000 4.000} [get_ports { clk125 }]

###############################################################################
# Pmod JE UART To ESP32
###############################################################################

# JE pin 1 -> ESP32 RX2, e.g. GPIO16.
set_property -dict { PACKAGE_PIN V12 IOSTANDARD LVCMOS33 } [get_ports { fpga_tx }]

# JE pin 2 <- ESP32 TX2, e.g. GPIO17.
set_property -dict { PACKAGE_PIN W16 IOSTANDARD LVCMOS33 } [get_ports { fpga_rx }]

###############################################################################
# Optional Board Debug I/O
###############################################################################

# LED0 toggles after each correct loopback byte.
set_property -dict { PACKAGE_PIN M14 IOSTANDARD LVCMOS33 } [get_ports { led_pass }]

# LED1 latches high on wrong byte or RX timeout.
set_property -dict { PACKAGE_PIN M15 IOSTANDARD LVCMOS33 } [get_ports { led_fail }]

# LED2 toggles whenever the FPGA receives any valid UART byte.
set_property -dict { PACKAGE_PIN G14 IOSTANDARD LVCMOS33 } [get_ports { led_rx }]

# LED3 toggles whenever the FPGA transmits a test byte.
set_property -dict { PACKAGE_PIN D18 IOSTANDARD LVCMOS33 } [get_ports { led_tx }]
#
# Active-low reset from SW0, if used by the top. Synchronize it in RTL.
# set_property -dict { PACKAGE_PIN G15 IOSTANDARD LVCMOS33 } [get_ports { rst_n }]

###############################################################################
# Notes
###############################################################################

# Do not include constraints/zybo_z7_parallel_scl_decoder_top.xdc with this top.
# That file maps raw decoder buses across many PMOD pins and will conflict with
# the two-wire ESP32 UART demo.
