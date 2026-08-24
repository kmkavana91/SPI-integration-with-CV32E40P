`timescale 1ns/1ps
// =============================================================================
// cv32e40p_spi_top.sv  — Method C: spi_dma's register interface wired through
// =============================================================================
// CHANGE LOG vs the confirmed-working trigger-only version (11/12 PASSED):
//   [REMOVED] the standalone `dma_start` pulse signal and its ad-hoc
//             assigns (`dma_start = sel_dma_ctrl && data_we`, etc.) --
//             spi_dma.sv now owns its own register decode internally,
//             the same way obi_to_spi_bridge.sv already owns its own
//             obi_gnt_o/obi_rvalid_o instead of the top file computing
//             them.
//   [CHANGED] u_spi_dma's ctrl_* port is now wired straight to
//             sel_dma_ctrl/data_addr/data_we/data_be/data_wdata (exactly
//             how sel_bridge already feeds u_bridge), and dma_ctrl_gnt /
//             dma_ctrl_rvalid / dma_ctrl_rdata are now driven BY u_spi_dma
//             itself instead of by assigns in this file.
//   [UNCHANGED] sel_dma_ctrl_d registered-select tracking stays exactly as
//             it was -- the top-level 3-way mux still needs to remember
//             which region was requested last cycle, regardless of where
//             each region's own gnt/rvalid logic lives.
//
// Everything else -- arbiter, CPU, RAM, bridge, spi_master, spi_slave,
// interrupt wiring -- is UNCHANGED from the file already confirmed at
// 11/12 PASSED.
// =============================================================================

module cv32e40p_spi_top (
    input  logic clk_i,
    input  logic rst_ni,

    output logic spi_clk_o,
    output logic spi_csn_o,
    output logic spi_mosi_o,
    input  logic spi_miso_i,
    output logic spi_miso_o,

    output logic spi_irq_o,
    output logic irq_ack_o,
    output logic [4:0] irq_id_o,

    output logic dma_busy_o,
    output logic dma_done_o
);

    // =========================================================================
    // CPU buses
    // =========================================================================
    logic        instr_req, instr_gnt, instr_rvalid;
    logic [31:0] instr_addr, instr_rdata;

    logic        cpu_data_req, cpu_data_gnt, cpu_data_rvalid;
    logic        cpu_data_we;
    logic [3:0]  cpu_data_be;
    logic [31:0] cpu_data_addr, cpu_data_wdata, cpu_data_rdata;

    logic        dma_data_req, dma_data_gnt, dma_data_rvalid;
    logic        dma_data_we;
    logic [3:0]  dma_data_be;
    logic [31:0] dma_data_addr, dma_data_wdata, dma_data_rdata;
    logic        dma_busy, dma_done;
    assign dma_busy_o = dma_busy;
    assign dma_done_o = dma_done;

    // [CHANGED] spi_dma now has a real register interface (SRC/DST/COUNT/
    // CTRL/STATUS) on ctrl_* -- fed directly from the shared bus, same
    // pattern as u_bridge below. No more separate dma_start signal.
    spi_dma u_spi_dma (
        .clk           ( clk_i           ),
        .rst_n         ( rst_ni          ),
        .ctrl_req_i    ( sel_dma_ctrl    ),
        .ctrl_addr_i   ( data_addr       ),
        .ctrl_we_i     ( data_we         ),
        .ctrl_be_i     ( data_be         ),
        .ctrl_wdata_i  ( data_wdata      ),
        .ctrl_gnt_o    ( dma_ctrl_gnt    ),
        .ctrl_rvalid_o ( dma_ctrl_rvalid ),
        .ctrl_rdata_o  ( dma_ctrl_rdata  ),
        .busy_o        ( dma_busy        ),
        .done_o        ( dma_done        ),
        .spi_irq_i     ( spi_irq         ),
        .dma_req_o     ( dma_data_req    ),
        .dma_addr_o    ( dma_data_addr   ),
        .dma_we_o      ( dma_data_we     ),
        .dma_be_o      ( dma_data_be     ),
        .dma_wdata_o   ( dma_data_wdata  ),
        .dma_gnt_i     ( dma_data_gnt    ),
        .dma_rvalid_i  ( dma_data_rvalid ),
        .dma_rdata_i   ( dma_data_rdata  )
    );

    logic        data_req, data_gnt, data_rvalid;
    logic        data_we;
    logic [3:0]  data_be;
    logic [31:0] data_addr, data_wdata, data_rdata;

    // =========================================================================
    // Bus arbiter (unchanged)
    // =========================================================================
    bus_arbiter u_arbiter (
        .clk            ( clk_i           ),
        .rst_n          ( rst_ni          ),
        .cpu_req_i      ( cpu_data_req    ),
        .cpu_addr_i     ( cpu_data_addr   ),
        .cpu_we_i       ( cpu_data_we     ),
        .cpu_be_i       ( cpu_data_be     ),
        .cpu_wdata_i    ( cpu_data_wdata  ),
        .cpu_gnt_o      ( cpu_data_gnt    ),
        .cpu_rvalid_o   ( cpu_data_rvalid ),
        .cpu_rdata_o    ( cpu_data_rdata  ),
        .dma_req_i      ( dma_data_req    ),
        .dma_addr_i     ( dma_data_addr   ),
        .dma_we_i       ( dma_data_we     ),
        .dma_be_i       ( dma_data_be     ),
        .dma_wdata_i    ( dma_data_wdata  ),
        .dma_gnt_o      ( dma_data_gnt    ),
        .dma_rvalid_o   ( dma_data_rvalid ),
        .dma_rdata_o    ( dma_data_rdata  ),
        .shared_req_o   ( data_req        ),
        .shared_addr_o  ( data_addr       ),
        .shared_we_o    ( data_we         ),
        .shared_be_o    ( data_be         ),
        .shared_wdata_o ( data_wdata      ),
        .shared_gnt_i   ( data_gnt        ),
        .shared_rvalid_i( data_rvalid     ),
        .shared_rdata_i ( data_rdata      )
    );

    // =========================================================================
    // Address decoder -- 3-way: bridge / dma_ctrl / ram
    // =========================================================================
    logic sel_bridge, sel_ram, sel_dma_ctrl;
    logic bridge_gnt, bridge_rvalid, ram_rvalid;
    logic [31:0] bridge_rdata, ram_rdata;
    logic dma_ctrl_gnt, dma_ctrl_rvalid;
    logic [31:0] dma_ctrl_rdata;

    assign sel_bridge   = data_req && (data_addr[31:16] == 16'h1A10);
    assign sel_dma_ctrl = data_req && (data_addr[31:16] == 16'h1A20);
    assign sel_ram      = data_req && !sel_bridge && !sel_dma_ctrl;
    // (dma_ctrl_gnt / dma_ctrl_rvalid / dma_ctrl_rdata are driven by
    //  u_spi_dma's own ctrl_gnt_o/ctrl_rvalid_o/ctrl_rdata_o above --
    //  no separate assigns needed here anymore.)

    logic sel_bridge_d, sel_dma_ctrl_d;
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni) begin
            sel_bridge_d   <= 1'b0;
            sel_dma_ctrl_d <= 1'b0;
        end else if (data_req) begin
            sel_bridge_d   <= sel_bridge;
            sel_dma_ctrl_d <= sel_dma_ctrl;
        end
    end

    assign data_gnt    = sel_bridge    ? bridge_gnt      :
                          sel_dma_ctrl ? dma_ctrl_gnt     :
                                         sel_ram;
    assign data_rvalid = sel_bridge_d    ? bridge_rvalid   :
                          sel_dma_ctrl_d ? dma_ctrl_rvalid :
                                           ram_rvalid;
    assign data_rdata  = sel_bridge_d    ? bridge_rdata    :
                          sel_dma_ctrl_d ? dma_ctrl_rdata  :
                                           ram_rdata;

    // =========================================================================
    // SPI register interface
    // =========================================================================
    logic [7:0]  spi_reg_addr;
    logic [31:0] spi_reg_wdata;
    logic        spi_reg_we, spi_reg_req, spi_reg_ack;
    logic [31:0] spi_reg_rdata;

    // =========================================================================
    // Internal SPI wires
    // =========================================================================
    logic spi_clk_int, spi_csn_int, spi_mosi_int, spi_miso_int;

    assign spi_clk_o  = spi_clk_int;
    assign spi_csn_o  = spi_csn_int;
    assign spi_mosi_o = spi_mosi_int;
    assign spi_miso_o = spi_miso_int;

    // =========================================================================
    // Interrupt wiring (unchanged)
    // =========================================================================
    logic        spi_irq;
    logic [31:0] irq_vector;

    assign spi_irq_o  = spi_irq;
    assign irq_vector = {15'b0, spi_irq, 16'b0};

    // =========================================================================
    // CPU Core (unchanged)
    // =========================================================================
    cv32e40p_top #(
        .COREV_PULP      (0),
        .COREV_CLUSTER   (0),
        .FPU             (0),
        .ZFINX           (0),
        .NUM_MHPMCOUNTERS(1)
    ) u_cpu (
        .clk_i              ( clk_i        ),
        .rst_ni             ( rst_ni       ),
        .pulp_clock_en_i    ( 1'b1         ),
        .scan_cg_en_i       ( 1'b0         ),
        .boot_addr_i        ( 32'h00000000 ),
        .mtvec_addr_i       ( 32'h00000100 ),
        .dm_halt_addr_i     ( 32'h00000000 ),
        .hart_id_i          ( 32'h00000000 ),
        .dm_exception_addr_i( 32'h00000000 ),
        .instr_req_o        ( instr_req    ),
        .instr_gnt_i        ( instr_gnt    ),
        .instr_rvalid_i     ( instr_rvalid ),
        .instr_addr_o       ( instr_addr   ),
        .instr_rdata_i      ( instr_rdata  ),
        .data_req_o         ( cpu_data_req     ),
        .data_gnt_i         ( cpu_data_gnt     ),
        .data_rvalid_i      ( cpu_data_rvalid  ),
        .data_we_o          ( cpu_data_we      ),
        .data_be_o          ( cpu_data_be      ),
        .data_addr_o        ( cpu_data_addr    ),
        .data_wdata_o       ( cpu_data_wdata   ),
        .data_rdata_i       ( cpu_data_rdata   ),
        .irq_i              ( irq_vector   ),
        .irq_ack_o          ( irq_ack_o    ),
        .irq_id_o           ( irq_id_o     ),
        .debug_req_i        ( 1'b0         ),
        .debug_havereset_o  (              ),
        .debug_running_o    (              ),
        .debug_halted_o     (              ),
        .fetch_enable_i     ( 1'b1         ),
        .core_sleep_o       (              )
    );

    // =========================================================================
    // Boot ROM -- [CHANGED] loads the Method C boot_rom.sv
    // =========================================================================
    boot_rom u_boot_rom (
        .clk            ( clk_i        ),
        .rst_n          ( rst_ni       ),
        .instr_req_i    ( instr_req    ),
        .instr_addr_i   ( instr_addr   ),
        .instr_gnt_o    ( instr_gnt    ),
        .instr_rvalid_o ( instr_rvalid ),
        .instr_rdata_o  ( instr_rdata  )
    );

    // =========================================================================
    // Data RAM (unchanged)
    // =========================================================================
    data_ram u_data_ram (
        .clk     ( clk_i       ),
        .rst_n   ( rst_ni      ),
        .req_i   ( sel_ram     ),
        .addr_i  ( data_addr   ),
        .we_i    ( data_we     ),
        .be_i    ( data_be     ),
        .wdata_i ( data_wdata  ),
        .rvalid_o( ram_rvalid  ),
        .rdata_o ( ram_rdata   )
    );

    // =========================================================================
    // OBI-to-SPI Bridge (unchanged)
    // =========================================================================
    obi_to_spi_bridge u_bridge (
        .clk            ( clk_i         ),
        .rst_n          ( rst_ni        ),
        .obi_req_i      ( sel_bridge    ),
        .obi_addr_i     ( data_addr     ),
        .obi_we_i       ( data_we       ),
        .obi_be_i       ( data_be       ),
        .obi_wdata_i    ( data_wdata    ),
        .obi_gnt_o      ( bridge_gnt    ),
        .obi_rvalid_o   ( bridge_rvalid ),
        .obi_rdata_o    ( bridge_rdata  ),
        .spi_reg_addr_o ( spi_reg_addr  ),
        .spi_reg_wdata_o( spi_reg_wdata ),
        .spi_reg_we_o   ( spi_reg_we    ),
        .spi_reg_req_o  ( spi_reg_req   ),
        .spi_reg_ack_i  ( spi_reg_ack   ),
        .spi_reg_rdata_i( spi_reg_rdata )
    );

    // =========================================================================
    // SPI Master (unchanged)
    // =========================================================================
    spi_master u_spi_master (
        .clk            ( clk_i         ),
        .rst_n          ( rst_ni        ),
        .spi_reg_addr_i ( spi_reg_addr  ),
        .spi_reg_wdata_i( spi_reg_wdata ),
        .spi_reg_we_i   ( spi_reg_we    ),
        .spi_reg_req_i  ( spi_reg_req   ),
        .spi_reg_ack_o  ( spi_reg_ack   ),
        .spi_reg_rdata_o( spi_reg_rdata ),
        .spi_clk_o      ( spi_clk_int   ),
        .spi_csn_o      ( spi_csn_int   ),
        .spi_mosi_o     ( spi_mosi_int  ),
        .spi_miso_i     ( spi_miso_int  ),
        .spi_irq_o      ( spi_irq       )
    );

    // =========================================================================
    // SPI Slave (unchanged)
    // =========================================================================
    spi_slave u_spi_slave (
        .clk            ( clk_i         ),
        .rst_n          ( rst_ni        ),
        .spi_clk_i      ( spi_clk_int   ),
        .spi_csn_i      ( spi_csn_int   ),
        .spi_mosi_i     ( spi_mosi_int  ),
        .spi_miso_o     ( spi_miso_int  ),
        .rx_data_w3_o   (               ),
        .rx_data_w2_o   (               ),
        .rx_data_w1_o   (               ),
        .rx_data_w0_o   (               ),
        .tx_resp_w3     (               ),
        .tx_resp_w2     (               ),
        .tx_resp_w1     (               ),
        .tx_resp_w0     (               ),
        .rx_valid_o     (               )
    );

endmodule
