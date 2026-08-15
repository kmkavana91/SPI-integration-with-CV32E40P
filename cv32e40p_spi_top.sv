`timescale 1ns/1ps
// =============================================================================
// cv32e40p_spi_top.sv  — FIXED MISO WIRE + 128-bit ready
// =============================================================================
// FIX for red spi_miso_wire in waveform:
//   The top-level now exposes an internal signal spi_miso_int as an output
//   so the testbench can observe real MISO data (not X).
//   spi_miso_o is the actual MISO signal from slave → master.
//   spi_miso_i is kept for real FPGA use (external chip MISO pin).
// =============================================================================

module cv32e40p_spi_top (
    input  logic clk_i,
    input  logic rst_ni,

    output logic spi_clk_o,
    output logic spi_csn_o,
    output logic spi_mosi_o,
    input  logic spi_miso_i,    // For real FPGA: connect to physical chip MISO pin
    output logic spi_miso_o     // NEW: internal MISO observable in testbench waveform
);

    // =========================================================================
    // CPU buses
    // =========================================================================
    logic        instr_req, instr_gnt, instr_rvalid;
    logic [31:0] instr_addr, instr_rdata;

    logic        data_req, data_gnt, data_rvalid;
    logic        data_we;
    logic [3:0]  data_be;
    logic [31:0] data_addr, data_wdata, data_rdata;

    // =========================================================================
    // Address decoder
    // =========================================================================
    logic sel_bridge, sel_ram;
    logic bridge_gnt, bridge_rvalid, ram_rvalid;
    logic [31:0] bridge_rdata, ram_rdata;

    assign sel_bridge = data_req && (data_addr[31:16] == 16'h1A10);
    assign sel_ram    = data_req && !sel_bridge;

    logic sel_bridge_d;
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni) sel_bridge_d <= 1'b0;
        else if (data_req) sel_bridge_d <= sel_bridge;
    end

    assign data_gnt    = sel_bridge ? bridge_gnt   : sel_ram;
    assign data_rvalid = sel_bridge_d ? bridge_rvalid : ram_rvalid;
    assign data_rdata  = sel_bridge_d ? bridge_rdata  : ram_rdata;

    // =========================================================================
    // SPI register interface
    // =========================================================================
    logic [7:0]  spi_reg_addr;
    logic [31:0] spi_reg_wdata;
    logic        spi_reg_we, spi_reg_req, spi_reg_ack;
    logic [31:0] spi_reg_rdata;

    // =========================================================================
    // Internal SPI wires
    // spi_miso_int: driven ONLY by u_spi_slave (single driver, no conflict)
    // =========================================================================
    logic spi_clk_int, spi_csn_int, spi_mosi_int, spi_miso_int;

    assign spi_clk_o  = spi_clk_int;
    assign spi_csn_o  = spi_csn_int;
    assign spi_mosi_o = spi_mosi_int;
    assign spi_miso_o = spi_miso_int;  // expose internal MISO for waveform observation

    // =========================================================================
    // CPU Core
    // =========================================================================
    cv32e40p_top #(
        .COREV_PULP      (0),
        .COREV_CLUSTER   (0),
        .FPU             (0),
        .COREV_ZFINX     (0),
        .NUM_MHPMCOUNTERS(1)
    ) u_cpu (
        .clk_i              ( clk_i        ),
        .rst_ni             ( rst_ni       ),
        .pulp_clock_en_i    ( 1'b1         ),
        .scan_cg_en_i       ( 1'b0         ),
        .boot_addr_i        ( 32'h00000000 ),
        .mtvec_addr_i       ( 32'h00000000 ),
        .dm_halt_addr_i     ( 32'h00000000 ),
        .hart_id_i          ( 32'h00000000 ),
        .dm_exception_addr_i( 32'h00000000 ),
        .instr_req_o        ( instr_req    ),
        .instr_gnt_i        ( instr_gnt    ),
        .instr_rvalid_i     ( instr_rvalid ),
        .instr_addr_o       ( instr_addr   ),
        .instr_rdata_i      ( instr_rdata  ),
        .data_req_o         ( data_req     ),
        .data_gnt_i         ( data_gnt     ),
        .data_rvalid_i      ( data_rvalid  ),
        .data_we_o          ( data_we      ),
        .data_be_o          ( data_be      ),
        .data_addr_o        ( data_addr    ),
        .data_wdata_o       ( data_wdata   ),
        .data_rdata_i       ( data_rdata   ),
        .irq_i              ( 32'h0        ),
        .irq_ack_o          (              ),
        .irq_id_o           (              ),
        .debug_req_i        ( 1'b0         ),
        .debug_havereset_o  (              ),
        .debug_running_o    (              ),
        .debug_halted_o     (              ),
        .fetch_enable_i     ( 1'b1         ),
        .core_sleep_o       (              )
    );

    // =========================================================================
    // Boot ROM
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
    // Data RAM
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
    // OBI-to-SPI Bridge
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
    // SPI Master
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
        .spi_miso_i     ( spi_miso_int  )   // reads from slave
    );

    // =========================================================================
    // SPI Slave — real RTL module inside DUT, single driver of spi_miso_int
    // =========================================================================
    spi_slave u_spi_slave (
        .clk            ( clk_i         ),
        .rst_n          ( rst_ni        ),
        .spi_clk_i      ( spi_clk_int   ),
        .spi_csn_i      ( spi_csn_int   ),
        .spi_mosi_i     ( spi_mosi_int  ),
        .spi_miso_o     ( spi_miso_int  ),   // ONLY driver of spi_miso_int
        .rx_data_w3_o   (               ),   // monitor via u_dut.u_spi_slave.*
        .rx_data_w2_o   (               ),
        .rx_data_w1_o   (               ),
        .rx_data_w0_o   (               ),
        .tx_resp_w3     (               ),   // shows computed response (received+1)
        .tx_resp_w2     (               ),
        .tx_resp_w1     (               ),
        .tx_resp_w0     (               ),
        .rx_valid_o     (               )
    );

endmodule
