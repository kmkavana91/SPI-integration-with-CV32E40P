## =============================================================================
## spi_dma_clock.xdc — minimum clock constraint for cv32e40p_spi_top
## =============================================================================
## Add this file to your project's Constraints set (constrs_1), then re-run
## Synthesis -> Implementation -> Report Timing.
##
## Port name: clk_i, NOT clk. cv32e40p_spi_top is the real synthesis top
## (confirmed in your own synthesis log: "Top: cv32e40p_spi_top"), and its
## clock input port is declared as clk_i -- the name "clk" only exists
## inside your testbench, which is never part of the synthesized design.
##
## Period below matches your testbench's own CLK_PERIOD (10ns = 100MHz),
## so your simulated timing and your constrained timing agree. Change both
## numbers together if you ever target a different frequency.
## =============================================================================

create_clock -period 10.000 -name clk_i [get_ports clk_i]
