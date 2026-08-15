// =============================================================================
// obi_to_spi_bridge.sv  — FIXED: correct address field width
// =============================================================================
// BUG FIXED:
//   Old: spi_reg_addr_o = {4'h0, obi_addr_i[3:0]}
//        Address 0x1A100010 → bits[3:0]=0x0 → STATUS mapped to TX_LOW!
//        CPU poll loop read TX_LOW register instead of STATUS register.
//        Result: CPU saw garbage as "busy" flag → infinite poll OR instant exit.
//
//   New: spi_reg_addr_o = obi_addr_i[7:0]
//        Address 0x1A100010 → bits[7:0]=0x10 → correctly reaches STATUS register.
//
// REGISTER MAP (spi_master.sv register addresses):
//   CPU writes to 0x1A100000 → spi_reg_addr=0x00 → TX_LOW  (triggers SPI)
//   CPU writes to 0x1A100004 → spi_reg_addr=0x04 → TX_HIGH
//   CPU reads  from 0x1A100008 → spi_reg_addr=0x08 → RX_HIGH
//   CPU reads  from 0x1A10000C → spi_reg_addr=0x0C → RX_LOW
//   CPU reads  from 0x1A100010 → spi_reg_addr=0x10 → STATUS (bit0=busy)
// =============================================================================

module obi_to_spi_bridge (
    input  logic        clk,
    input  logic        rst_n,

    // OBI slave port
    input  logic        obi_req_i,
    input  logic [31:0] obi_addr_i,
    input  logic        obi_we_i,
    input  logic [3:0]  obi_be_i,
    input  logic [31:0] obi_wdata_i,
    output logic        obi_gnt_o,
    output logic        obi_rvalid_o,
    output logic [31:0] obi_rdata_o,

    // SPI master register interface
    output logic [7:0]  spi_reg_addr_o,
    output logic [31:0] spi_reg_wdata_o,
    output logic        spi_reg_we_o,
    output logic        spi_reg_req_o,
    input  logic        spi_reg_ack_i,
    input  logic [31:0] spi_reg_rdata_i
);

    assign obi_gnt_o = obi_req_i;

    logic        req_d;
    logic [31:0] rdata_d;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            obi_rvalid_o <= 1'b0;
            obi_rdata_o  <= 32'h0;
        end else begin
            obi_rvalid_o <= req_d;
            obi_rdata_o  <= rdata_d;
        end
    end

    always_comb begin
        spi_reg_addr_o  = 8'h00;
        spi_reg_wdata_o = 32'h0;
        spi_reg_we_o    = 1'b0;
        spi_reg_req_o   = 1'b0;
        req_d           = 1'b0;
        rdata_d         = spi_reg_rdata_i;

        if (obi_req_i) begin
            req_d          = 1'b1;
            spi_reg_req_o  = 1'b1;
            // *** FIX: use [7:0] not [3:0] so address 0x10 reaches STATUS reg ***
            spi_reg_addr_o = obi_addr_i[7:0];
            if (obi_we_i) begin
                spi_reg_we_o    = 1'b1;
                spi_reg_wdata_o = obi_wdata_i;
            end
        end
    end

endmodule
