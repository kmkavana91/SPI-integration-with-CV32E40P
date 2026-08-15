`timescale 1ns/1ps
// =============================================================================
// spi_slave.sv  — REALISTIC SLAVE: responds with received_word + 1
// =============================================================================
//
// WHY NO PREDEFINED TABLE:
//   A predefined table is a shortcut for simulation — every real SPI device
//   actually computes its response based on what it received.
//   This slave now responds: each received 32-bit word → send back that word + 1
//
// RESPONSE LOGIC (more realistic):
//   Transfer i sends {W3, W2, W1, W0}
//   Slave responds: {W3+1, W2+1, W1+1, W0+1}
//   Example:
//     Master sends:  W3=0xCAFEF00D  W0=0x11223344
//     Slave returns: W3=0xCAFEF00E  W0=0x11223345
//
// This proves the complete bidirectional SPI path works correctly:
//   - MOSI path:  CPU→Bridge→Master→Slave  (slave receives TX data)
//   - MISO path:  Slave→Master→Bridge→CPU  (CPU reads response = TX+1)
//
// HOW TX SHIFT REGISTER IS LOADED:
//   After each completed receive (rx_valid_o pulses), the slave computes
//   the next response: {received_W3+1, W2+1, W1+1, W0+1}
//   This is preloaded into tx_shift BEFORE the next CSN falls.
//   First transfer uses a preloaded default (all zeros + 1 = all ones? No,
//   preloaded as {0xDEAD0001, 0xBEEF0001, 0xAAAA0001, 0x11220001} as first guess).
//
// XSim compatibility: no indexed expressions on concatenations (rx_assembled wire)
// =============================================================================

module spi_slave (
    input  logic        clk,
    input  logic        rst_n,

    input  logic        spi_clk_i,
    input  logic        spi_csn_i,
    input  logic        spi_mosi_i,
    output logic        spi_miso_o,

    // Observable outputs — add these to waveform in Vivado:
    //   u_dut/u_spi_slave/rx_data_w3_o  ← what slave received (bits 127:96)
    //   u_dut/u_spi_slave/rx_data_w2_o  ← what slave received (bits 95:64)
    //   u_dut/u_spi_slave/rx_data_w1_o  ← what slave received (bits 63:32)
    //   u_dut/u_spi_slave/rx_data_w0_o  ← what slave received (bits 31:0)
    //   u_dut/u_spi_slave/tx_resp_w3    ← what slave sent back (W3+1)
    //   u_dut/u_spi_slave/tx_resp_w2    ← what slave sent back (W2+1)
    //   u_dut/u_spi_slave/tx_resp_w1    ← what slave sent back (W1+1)
    //   u_dut/u_spi_slave/tx_resp_w0    ← what slave sent back (W0+1)
    //   u_dut/u_spi_slave/rx_valid_o    ← 1-cycle pulse when all 128 bits received
    //   u_dut/u_spi_slave/spi_miso_o    ← actual MISO bit stream
    output logic [31:0] rx_data_w3_o,
    output logic [31:0] rx_data_w2_o,
    output logic [31:0] rx_data_w1_o,
    output logic [31:0] rx_data_w0_o,
    output logic [31:0] tx_resp_w3,    // NEW: shows response that was sent back
    output logic [31:0] tx_resp_w2,
    output logic [31:0] tx_resp_w1,
    output logic [31:0] tx_resp_w0,
    output logic        rx_valid_o
);

    // =========================================================================
    // 4-stage synchronizer — prevents metastability
    // =========================================================================
    logic [3:0] sck_p, csn_p, mosi_p;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sck_p  <= 4'b0000;
            csn_p  <= 4'b1111;
            mosi_p <= 4'b0000;
        end else begin
            sck_p  <= {sck_p[2:0],  spi_clk_i};
            csn_p  <= {csn_p[2:0],  spi_csn_i};
            mosi_p <= {mosi_p[2:0], spi_mosi_i};
        end
    end

    wire sck_rise  = ( sck_p[2] & ~sck_p[3]);
    wire csn_fall  = (~csn_p[2] &  csn_p[3]);
    wire cs_active = ~csn_p[2];
    wire mosi_s    = mosi_p[2];

    // =========================================================================
    // RX: shift in 128 bits on rising SCK (MSB first)
    // =========================================================================
    logic [127:0] rx_shift;
    logic [6:0]   rx_cnt;

    // Intermediate wire — avoids XSim "Indexed Expression" error
    logic [127:0] rx_assembled;
    assign rx_assembled = {rx_shift[126:0], mosi_s};

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_shift     <= 128'h0;
            rx_cnt       <= 7'd0;
            rx_data_w3_o <= 32'h0;
            rx_data_w2_o <= 32'h0;
            rx_data_w1_o <= 32'h0;
            rx_data_w0_o <= 32'h0;
            rx_valid_o   <= 1'b0;
        end else begin
            rx_valid_o <= 1'b0;   // default: cleared every cycle

            if (!cs_active) begin
                rx_cnt   <= 7'd0;
                rx_shift <= 128'h0;
            end else if (sck_rise) begin
                rx_shift <= rx_assembled;
                rx_cnt   <= rx_cnt + 1;

                if (rx_cnt == 7'd127) begin
                    // All 128 bits received — split into 4 words and signal done
                    rx_data_w3_o <= rx_assembled[127:96];   // bits 127:96 (received first)
                    rx_data_w2_o <= rx_assembled[95:64];
                    rx_data_w1_o <= rx_assembled[63:32];
                    rx_data_w0_o <= rx_assembled[31:0];     // bits 31:0  (received last)
                    rx_valid_o   <= 1'b1;
                end
            end
        end
    end

    // =========================================================================
    // TX: drive MISO with response = {received_W3+1, W2+1, W1+1, W0+1}
    //
    // Response registers (visible in waveform as tx_resp_wN):
    //   After each rx_valid pulse: update tx_shift with new response
    //   First transfer: preloaded response (0x00000001 for each word)
    //
    // Timing:
    //   CSN falls → drive tx_shift[127] on MISO immediately
    //   Each rising SCK → shift and pre-drive next bit
    //   Master samples MISO on falling SCK (matches spi_master.sv design)
    // =========================================================================
    logic [127:0] tx_shift;
    logic         tx_armed;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            // Preload: response = 0x00000001 for each word (default first response)
            tx_shift   <= {32'h00000001, 32'h00000001, 32'h00000001, 32'h00000001};
            tx_resp_w3 <= 32'h00000001;
            tx_resp_w2 <= 32'h00000001;
            tx_resp_w1 <= 32'h00000001;
            tx_resp_w0 <= 32'h00000001;
            spi_miso_o <= 1'b0;
            tx_armed   <= 1'b0;
        end else begin

            // When current transfer completes: compute and load next response
            // Response = each received word + 1
            if (rx_valid_o) begin
                tx_resp_w3 <= rx_data_w3_o + 32'h1;
                tx_resp_w2 <= rx_data_w2_o + 32'h1;
                tx_resp_w1 <= rx_data_w1_o + 32'h1;
                tx_resp_w0 <= rx_data_w0_o + 32'h1;
                tx_shift   <= {rx_data_w3_o + 32'h1,
                               rx_data_w2_o + 32'h1,
                               rx_data_w1_o + 32'h1,
                               rx_data_w0_o + 32'h1};
            end

            if (!cs_active) begin
                spi_miso_o <= 1'b0;
                tx_armed   <= 1'b0;

            end else if (!tx_armed) begin
                // CSN just went LOW: drive MSB immediately (bit 127)
                spi_miso_o <= tx_shift[127];
                tx_armed   <= 1'b1;

            end else if (sck_rise && cs_active && tx_armed) begin
                // Rising SCK: shift and pre-drive next bit
                tx_shift   <= {tx_shift[126:0], 1'b0};
                spi_miso_o <= tx_shift[126];
            end
        end
    end

endmodule
