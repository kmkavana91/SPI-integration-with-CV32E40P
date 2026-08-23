`timescale 1ns/1ps
// =============================================================================
// cv32e40p_spi_top.sv  — INTERRUPT-DRIVEN VERSION
// =============================================================================
// CHANGE LOG vs your original cv32e40p_spi_top.sv:
//   [ADDED] wire spi_irq  <- driven by u_spi_master.spi_irq_o
//   [CHANGED] irq_i to u_cpu: was hardwired 32'h0 -> now carries spi_irq on
//             bit 16 (CV32E40P fast/local interrupt line, works regardless
//             of COREV_PULP since fast IRQ lines 16-31 are always present).
//   [ADDED] irq_ack_o / irq_id_o brought out to top-level outputs so the
//           testbench/ABV can observe interrupt acceptance directly
//           (previously left unconnected).
//   [ADDED] spi_irq_o top-level output for waveform/assertion visibility.
//
// Everything else (address decode, RAM, bridge, slave instantiation) is
// UNCHANGED from your file.
// =============================================================================

module cv32e40p_spi_top (
    input  logic clk_i,
    input  logic rst_ni,

    output logic spi_clk_o,
    output logic spi_csn_o,
    output logic spi_mosi_o,
    input  logic spi_miso_i,
    output logic spi_miso_o,

    // [NEW] interrupt observability (optional to connect at instantiation site)
    output logic spi_irq_o,
    output logic irq_ack_o,
    output logic [4:0] irq_id_o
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
    // =========================================================================
    logic spi_clk_int, spi_csn_int, spi_mosi_int, spi_miso_int;

    assign spi_clk_o  = spi_clk_int;
    assign spi_csn_o  = spi_csn_int;
    assign spi_mosi_o = spi_mosi_int;
    assign spi_miso_o = spi_miso_int;

    // =========================================================================
    // [NEW] Interrupt wiring
    // =========================================================================
    logic        spi_irq;
    logic [31:0] irq_vector;

    assign spi_irq_o  = spi_irq;                    // observability
    assign irq_vector = {15'b0, spi_irq, 16'b0};     // bit 16 = fast local IRQ 0

    // =========================================================================
    // CPU Core
    // =========================================================================
    cv32e40p_top #(
        .COREV_PULP      (0),
        .COREV_CLUSTER   (0),
        .FPU             (0),
        .ZFINX           (0),   // [FIXED] this core's actual parameter name
                                  // is ZFINX, not COREV_ZFINX -- the mismatch
                                  // was silently ignored by simulation but
                                  // correctly rejected by synthesis
        .NUM_MHPMCOUNTERS(1)
    ) u_cpu (
        .clk_i              ( clk_i        ),
        .rst_ni             ( rst_ni       ),
        .pulp_clock_en_i    ( 1'b1         ),
        .scan_cg_en_i       ( 1'b0         ),
        .boot_addr_i        ( 32'h00000000 ),
        .mtvec_addr_i       ( 32'h00000100 ),   // [CHANGED] was 32'h000000A0 -- this
                                                  // core's cv32e40p_cs_registers.sv
                                                  // only keeps bits[31:8] of this value
                                                  // (mtvec_n = mtvec_addr_i[31:8] at
                                                  // init), i.e. mtvec is 256-byte
                                                  // aligned here, not 4-byte aligned.
                                                  // 0xA0 < 0x100 truncated to 0 --
                                                  // every interrupt was silently
                                                  // vectoring to address 0. ISR now
                                                  // lives at word 64 (64*4=0x100).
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
        .irq_i              ( irq_vector   ),   // [CHANGED] was 32'h0
        .irq_ack_o          ( irq_ack_o    ),   // [CHANGED] was unconnected
        .irq_id_o           ( irq_id_o     ),   // [CHANGED] was unconnected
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
    // OBI-to-SPI Bridge  (UNCHANGED — it's address-agnostic, no edits needed)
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
    // SPI Master  — [CHANGED] now drives spi_irq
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
        .spi_irq_o      ( spi_irq       )   // [NEW]
    );

    // =========================================================================
    // SPI Slave  (UNCHANGED)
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
