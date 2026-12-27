`timescale 1ns/1ps
// =============================================================================
// tb_top.sv -- UVM top level
// -----------------------------------------------------------------------------
// Generates the clock, instantiates the real DUT (cv32e40p_spi_top, completely
// unmodified), instantiates the whitebox probe interface, wires every signal
// the interface needs with continuous assigns from the DUT's internal nets
// (the same hierarchical paths the original directed testbench used), then
// hands control to UVM via run_test().
// =============================================================================
import uvm_pkg::*;
`include "uvm_macros.svh"
import spi_dma_pkg::*;

module tb_top;

    localparam CLK_PERIOD = 10;

    logic clk;
    initial clk = 0;
    always #(CLK_PERIOD/2) clk = ~clk;

    spi_dma_if vif (.clk(clk));
// -----------------------------------------------------------------------------
// Assertion-Based Verification (ABV) instance
// Explicit instantiation is used instead of bind for Vivado/XSim compatibility
// -----------------------------------------------------------------------------
    spi_dma_assertions u_spi_dma_assertions (
    .clk       (vif.clk),
    .rst_n     (vif.rst_n),
    .spi_csn   (vif.spi_csn),
    .spi_clk   (vif.spi_clk),
    .spi_mosi  (vif.spi_mosi),
    .dma_busy  (vif.dma_busy),
    .dma_done  (vif.dma_done),
    .dma_irq   (vif.dma_irq),
    .data_req  (vif.data_req),
    .data_we   (vif.data_we),
    .data_addr (vif.data_addr),
    .data_wdata(vif.data_wdata)
);
    // ---- DUT: same module, same ports, only new part is TEST_MODE=1 --------
    // (byte-for-byte the same RTL otherwise -- see cv32e40p_spi_top.sv's own
    // change log for the 3-line mux addition this depends on)
    cv32e40p_spi_top #( .TEST_MODE(1'b1) ) u_dut (
        .clk_i      ( clk            ),
        .rst_ni     ( vif.rst_n      ),
        .spi_clk_o  ( vif.spi_clk    ),
        .spi_csn_o  ( vif.spi_csn    ),
        .spi_mosi_o ( vif.spi_mosi   ),
        .spi_miso_i ( vif.drv_miso   ),   // [CHANGED] was tied to 1'b0; now
                                           // driven live by spi_slave_driver
        .spi_miso_o ( vif.spi_miso   ),
        .spi_irq_o  ( vif.spi_irq    ),
        .irq_ack_o  ( vif.irq_ack    ),
        .irq_id_o   ( vif.irq_id     ),
        .dma_busy_o ( vif.dma_busy   ),
        .dma_done_o ( vif.dma_done   ),
        .dma_irq_o  ( vif.dma_irq    )
    );

    // ---- Whitebox probe wiring: internal DUT nets -> interface -------------
    // Same hierarchical paths the original directed testbench used directly.
    assign vif.instr_req          = u_dut.instr_req;
    assign vif.instr_gnt          = u_dut.instr_gnt;
    assign vif.instr_addr         = u_dut.instr_addr;
    assign vif.data_req           = u_dut.data_req;
    assign vif.data_we            = u_dut.data_we;
    assign vif.data_addr          = u_dut.data_addr;
    assign vif.data_wdata         = u_dut.data_wdata;

    assign vif.spi_slave_rx_valid = u_dut.u_spi_slave.rx_valid_o;
    assign vif.spi_slave_rx_w3    = u_dut.u_spi_slave.rx_data_w3_o;
    assign vif.spi_slave_rx_w2    = u_dut.u_spi_slave.rx_data_w2_o;
    assign vif.spi_slave_rx_w1    = u_dut.u_spi_slave.rx_data_w1_o;
    assign vif.spi_slave_rx_w0    = u_dut.u_spi_slave.rx_data_w0_o;

    assign vif.ram_counter_word   = u_dut.u_data_ram.mem[128];
    assign vif.ram_marker_word    = u_dut.u_data_ram.mem[129];
    generate
        for (genvar gi = 0; gi < 20; gi++) begin : g_ram_probe
            assign vif.ram_resp_word[gi] = u_dut.u_data_ram.mem[20 + gi];
        end
    endgenerate

    // ---- Hand off to UVM ----------------------------------------------------
    initial begin
        vif.test_mode = 1'b1;
        uvm_config_db#(virtual spi_dma_if)::set(null, "*", "vif", vif);
        run_test("spi_dma_test");
    end

    // ---- Waveform dump (optional, mirrors the original project's flow) -----
    initial begin
        $dumpfile("tb_top.vcd");
        $dumpvars(0, tb_top);
    end

endmodule : tb_top
