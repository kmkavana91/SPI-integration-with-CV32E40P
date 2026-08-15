`timescale 1ns/1ps
// =============================================================================
// spi_master.sv  — UPGRADED: 128-BIT TRANSFERS
// =============================================================================
// REGISTER MAP (now 128-bit, 4 × 32-bit words):
//   0x1A100000 (+0x00) : TX_W0 — lowest  32 bits. Write LAST → triggers transfer
//   0x1A100004 (+0x04) : TX_W1
//   0x1A100008 (+0x08) : TX_W2
//   0x1A10000C (+0x0C) : TX_W3 — highest 32 bits. Write FIRST
//   0x1A100010 (+0x10) : RX_W0 — lowest  32 bits received
//   0x1A100014 (+0x14) : RX_W1
//   0x1A100018 (+0x18) : RX_W2
//   0x1A10001C (+0x1C) : RX_W3 — highest 32 bits received
//   0x1A100020 (+0x20) : STATUS — bit0=busy
//
// TRANSFER: 128 SCK pulses, W3[31]..W3[0], W2[31]..W2[0], W1[31]..W1[0], W0[31]..W0[0]
// Total SCK edges = 256 per transfer
// =============================================================================

module spi_master (
    input  logic        clk,
    input  logic        rst_n,

    input  logic [7:0]  spi_reg_addr_i,
    input  logic [31:0] spi_reg_wdata_i,
    input  logic        spi_reg_we_i,
    input  logic        spi_reg_req_i,
    output logic        spi_reg_ack_o,
    output logic [31:0] spi_reg_rdata_o,

    output logic        spi_clk_o,
    output logic        spi_csn_o,
    output logic        spi_mosi_o,
    input  logic        spi_miso_i
);

    // TX registers (written by CPU before transfer)
    logic [31:0] tx_w3, tx_w2, tx_w1;   // W0 latched at trigger time

    // RX registers (read by CPU after transfer)
    logic [31:0] rx_w3, rx_w2, rx_w1, rx_w0;

    logic [15:0] clkdiv_reg;
    logic        busy;

    // 128-bit shift registers
    logic [127:0] shift_tx;
    logic [127:0] shift_rx;
    logic [6:0]   bit_cnt;     // counts 127..0 (128 bits total)
    logic [15:0]  clk_cnt;
    logic         sck_tick;
    logic [31:0]  tx_w0_latch;

    // Writing TX_W0 triggers a 128-bit transfer
    wire tx_w0_write = spi_reg_req_i && spi_reg_we_i && (spi_reg_addr_i == 8'h00);

    // =========================================================================
    // Register writes
    // =========================================================================
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tx_w3         <= 32'h0;
            tx_w2         <= 32'h0;
            tx_w1         <= 32'h0;
            clkdiv_reg    <= 16'd4;
            spi_reg_ack_o <= 1'b0;
        end else begin
            spi_reg_ack_o <= 1'b0;
            if (spi_reg_req_i) begin
                spi_reg_ack_o <= 1'b1;
                if (spi_reg_we_i) begin
                    case (spi_reg_addr_i)
                        8'h04: tx_w1 <= spi_reg_wdata_i;
                        8'h08: tx_w2 <= spi_reg_wdata_i;
                        8'h0C: tx_w3 <= spi_reg_wdata_i;
                        default: ;
                    endcase
                end
            end
        end
    end

    // =========================================================================
    // Register reads
    // =========================================================================
    always_comb begin
        case (spi_reg_addr_i)
            8'h10:   spi_reg_rdata_o = rx_w0;
            8'h14:   spi_reg_rdata_o = rx_w1;
            8'h18:   spi_reg_rdata_o = rx_w2;
            8'h1C:   spi_reg_rdata_o = rx_w3;
            8'h20:   spi_reg_rdata_o = {31'h0, busy};
            default: spi_reg_rdata_o = 32'h0;
        endcase
    end

    // =========================================================================
    // SCK clock divider
    // =========================================================================
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            clk_cnt  <= 16'h0;
            sck_tick <= 1'b0;
        end else begin
            sck_tick <= 1'b0;
            if (busy) begin
                if (clk_cnt >= clkdiv_reg - 1) begin
                    clk_cnt  <= 16'h0;
                    sck_tick <= 1'b1;
                end else
                    clk_cnt <= clk_cnt + 1;
            end else
                clk_cnt <= 16'h0;
        end
    end

    // =========================================================================
    // SPI FSM
    // =========================================================================
    typedef enum logic [2:0] {
        IDLE     = 3'd0,
        LOAD     = 3'd1,
        CSN_LOW  = 3'd2,
        TRANSFER = 3'd3,
        CSN_HIGH = 3'd4
    } state_t;

    state_t state;
    logic   sck_phase;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state      <= IDLE;
            spi_clk_o  <= 1'b0;
            spi_csn_o  <= 1'b1;
            spi_mosi_o <= 1'b0;
            shift_tx   <= 128'h0;
            shift_rx   <= 128'h0;
            rx_w3      <= 32'h0;
            rx_w2      <= 32'h0;
            rx_w1      <= 32'h0;
            rx_w0      <= 32'h0;
            bit_cnt    <= 7'd127;
            sck_phase  <= 1'b0;
            busy       <= 1'b0;
            tx_w0_latch<= 32'h0;
        end else begin

            case (state)

                IDLE: begin
                    spi_clk_o  <= 1'b0;
                    spi_csn_o  <= 1'b1;
                    spi_mosi_o <= 1'b0;
                    busy       <= 1'b0;
                    if (tx_w0_write) begin
                        tx_w0_latch <= spi_reg_wdata_i;
                        busy        <= 1'b1;
                        state       <= LOAD;
                    end
                end

                LOAD: begin
                    // Assemble 128-bit shift register: W3=MSB (sent first), W0=LSB (sent last)
                    shift_tx  <= {tx_w3, tx_w2, tx_w1, tx_w0_latch};
                    shift_rx  <= 128'h0;
                    bit_cnt   <= 7'd127;
                    sck_phase <= 1'b0;
                    state     <= CSN_LOW;
                end

                CSN_LOW: begin
                    spi_csn_o  <= 1'b0;
                    spi_mosi_o <= shift_tx[127];   // MSB of W3 goes first
                    state      <= TRANSFER;
                end

                TRANSFER: begin
                    if (sck_tick) begin
                        if (!sck_phase) begin
                            spi_clk_o <= 1'b1;
                            sck_phase <= 1'b1;
                        end else begin
                            spi_clk_o <= 1'b0;
                            sck_phase <= 1'b0;
                            shift_rx  <= {shift_rx[126:0], spi_miso_i};

                            if (bit_cnt == 7'd0) begin
                                state <= CSN_HIGH;
                            end else begin
                                shift_tx   <= {shift_tx[126:0], 1'b0};
                                spi_mosi_o <= shift_tx[126];
                                bit_cnt    <= bit_cnt - 1;
                            end
                        end
                    end
                end

                CSN_HIGH: begin
                    spi_csn_o  <= 1'b1;
                    spi_mosi_o <= 1'b0;
                    spi_clk_o  <= 1'b0;
                    // Latch 128-bit received value into 4 × 32-bit RX registers
                    rx_w3      <= shift_rx[127:96];  // highest word (received first)
                    rx_w2      <= shift_rx[95:64];
                    rx_w1      <= shift_rx[63:32];
                    rx_w0      <= shift_rx[31:0];    // lowest word (received last)
                    busy       <= 1'b0;
                    state      <= IDLE;
                end

                default: state <= IDLE;
            endcase
        end
    end

endmodule
