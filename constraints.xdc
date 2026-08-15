# ============================================================
# FILE 8: constraints.xdc
# BOARD: Digilent Arty A7-35T (xc7a35tcsg324-1)
#
# Clock: 40 MHz (25 ns period)
# Note: CV32E40P needs 25 ns period on Artix-7
#       100 MHz causes timing violations (WNS = -4.845 ns)
#
# SPI pins: PMOD JA header
# ============================================================

# ── System Clock (100 MHz oscillator on Arty A7) ────────────
set_property PACKAGE_PIN E3       [get_ports clk_i]
set_property IOSTANDARD  LVCMOS33 [get_ports clk_i]
create_clock -period 25.000 -name sys_clk [get_ports clk_i]

# ── Reset Button (BTN0 on Arty A7, active LOW) ──────────────
set_property PACKAGE_PIN C2       [get_ports rst_ni]
set_property IOSTANDARD  LVCMOS33 [get_ports rst_ni]

# ── SPI Pins on PMOD JA header ──────────────────────────────
# JA pin 1 = spi_clk_o
set_property PACKAGE_PIN G13      [get_ports spi_clk_o]
set_property IOSTANDARD  LVCMOS33 [get_ports spi_clk_o]

# JA pin 2 = spi_csn_o (chip select, active LOW)
set_property PACKAGE_PIN B11      [get_ports spi_csn_o]
set_property IOSTANDARD  LVCMOS33 [get_ports spi_csn_o]

# JA pin 3 = spi_mosi_o (data out from FPGA)
set_property PACKAGE_PIN A11      [get_ports spi_mosi_o]
set_property IOSTANDARD  LVCMOS33 [get_ports spi_mosi_o]

# JA pin 4 = spi_miso_i (data in to FPGA)
set_property PACKAGE_PIN D12      [get_ports spi_miso_i]
set_property IOSTANDARD  LVCMOS33 [get_ports spi_miso_i]

# ── Required settings for Artix-7 ───────────────────────────
set_property CFGBVS        VCCO  [current_design]
set_property CONFIG_VOLTAGE 3.3  [current_design]

# ── False path on async reset ────────────────────────────────
set_false_path -from [get_ports rst_ni]
