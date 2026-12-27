`timescale 1ns/1ps
// =============================================================================
// spi_dma_if.sv
// -----------------------------------------------------------------------------
// This DUT is a self-running CPU/DMA SoC: the only real "stimulus" is reset --
// everything else (register writes, SPI transfers, DMA rounds) is generated
// internally by the embedded CV32E40P running its own boot ROM program. There
// is nothing external to "drive" the way a classic bus-agent UVM env would.
// So this interface is a WHITEBOX PROBE bundle: top-level DUT pins plus a
// handful of internal signals (OBI bus, SPI slave receive path, and a few RAM
// words) that the original directed testbench also reached into via
// hierarchical reference. tb_top.sv binds every signal below to the real DUT
// net with a continuous assign; nothing here is driven by the interface
// itself except rst_n (the one genuine piece of stimulus in this whole
// design).
// =============================================================================

interface spi_dma_if (input logic clk);

    // ---- The one real stimulus signal ----------------------------------
    logic rst_n;

    // ---- Top-level DUT pins ---------------------------------------------
    logic spi_clk, spi_csn, spi_mosi, spi_miso;
    logic spi_irq, irq_ack;
    logic [4:0] irq_id;
    logic dma_busy, dma_done, dma_irq;

    // ---- [ADDED for UVM] driver-facing signals -----------------------------
    // test_mode: set once, at elaboration, by tb_top.sv (passed straight
    //   through to the DUT's TEST_MODE parameter). Not toggled at runtime.
    // drv_miso: actively DRIVEN by spi_slave_driver, not sampled -- this is
    //   the one genuine "stimulus" signal in this whole env besides rst_n.
    //   tb_top.sv wires this into the DUT's spi_miso_i pin. Note this is
    //   separate from `spi_miso` above, which stays as the passive probe of
    //   the DUT's spi_miso_o (the internal reference slave's own output,
    //   still worth watching regardless of TEST_MODE).
    bit  test_mode;
    logic drv_miso;

    // ---- Whitebox probes: CPU instruction fetch --------------------------
    logic        instr_req, instr_gnt;
    logic [31:0] instr_addr;

    // ---- Whitebox probes: CPU/DMA OBI data bus ---------------------------
    logic        data_req, data_we;
    logic [31:0] data_addr, data_wdata;

    // ---- Whitebox probes: SPI slave receive path --------------------------
    logic        spi_slave_rx_valid;
    logic [31:0] spi_slave_rx_w3, spi_slave_rx_w2, spi_slave_rx_w1, spi_slave_rx_w0;

    // ---- Whitebox probes: specific RAM words, for TC14/TC17/TC20 ----------
    // mem[128] = CPU's final counter value (0x00100200)
    // mem[129] = final completion marker byte (0x00100204)
    // mem[20..39] = the 5 real DMA results, 4 words each (0x00100050..009F)
    logic [31:0] ram_counter_word;
    logic [31:0] ram_marker_word;
    logic [31:0] ram_resp_word [0:19];

    // [MOVED] The SPI/DMA protocol assertions (A1, A2) that used to live
    // here now live in their own dedicated file, spi_dma_assertions.sv --
    // requested separately so assertion-based verification is visibly its
    // own piece, not folded into the interface. They're bound back into
    // this interface automatically (see the `bind` statement at the end
    // of that file) -- nothing else in this file, or in tb_top.sv, needs
    // to change.

endinterface : spi_dma_if

