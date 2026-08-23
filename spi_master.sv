`timescale 1ns/1ps
// =============================================================================
// spi_master.sv  — DOUBLE-BUFFERED (PING-PONG) VERSION
// =============================================================================
// Roadmap Stage 2, Step 1: hardware-only change. boot_rom.sv is NOT modified
// yet -- it still only knows about bank 0's addresses. Because active_buf
// only ever moves to whichever bank actually has a pending trigger (see the
// IDLE state below), this design is verified to fall back to EXACTLY the
// current single-buffer behavior when bank 1 is never triggered -- bank 0
// just keeps getting reused every loop iteration, same as today. This means
// you can re-run TC1-TC11 completely unchanged right now, before touching
// boot_rom.sv at all, as a real sanity check that nothing broke.
//
// CHANGE LOG vs the interrupt-driven spi_master.sv:
//   [CHANGED] tx_w0/w1/w2/w3 are now 2-entry arrays: tx_w*[0] (bank 0, same
//             addresses as before) and tx_w*[1] (bank 1, new addresses
//             0x40/0x44/0x48/0x4C)
//   [CHANGED] rx_w0/w1/w2/w3 are now 2-entry arrays the same way, at new
//             read addresses 0x50/0x54/0x58/0x5C for bank 1
//   [NEW]     pending[0], pending[1] -- set when that bank's TX_W0 is
//             written, cleared when the FSM starts shifting that bank
//   [NEW]     active_buf -- which bank the FSM is currently using. Changes
//             ONLY in the IDLE state, and only to whichever bank actually
//             has a pending trigger -- so it stays on bank 0 forever if
//             bank 1 is never used (exact backward-compatible behavior),
//             and gives zero-gap alternation once both banks are used.
//   [CHANGED] IDLE state now checks pending[active_buf] instead of a single
//             tx_w0_write pulse -- this is what allows automatic, zero-gap
//             back-to-back transfers once boot_rom.sv loads bank 1 while
//             bank 0 is still shifting
//   [CHANGED] STATUS (0x20) now reports {pending[1], pending[0], active_buf,
//             irq_pending, busy}
//
// REGISTER MAP:
//   0x00/0x04/0x08/0x0C : bank 0 TX_W0/W1/W2/W3 (W0 write = trigger)
//   0x40/0x44/0x48/0x4C : bank 1 TX_W0/W1/W2/W3 (W0 write = trigger)
//   0x10/0x14/0x18/0x1C : bank 0 RX_W0/W1/W2/W3
//   0x50/0x54/0x58/0x5C : bank 1 RX_W0/W1/W2/W3
//   0x20 STATUS : bit0=busy, bit1=irq_pending, bit2=active_buf,
//                 bit3=pending[0], bit4=pending[1]
//   0x24 IRQ_CLR : write any value -> clears irq_pending (unchanged)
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
    input  logic        spi_miso_i,

    output logic        spi_irq_o
);

    // [MOVED HERE] FSM state type, declared first since the pending[] logic
    // below references state/IDLE/CSN_HIGH -- synthesis is strict about
    // declaration order even though simulation tolerated the old ordering.
    typedef enum logic [2:0] {
        IDLE     = 3'd0,
        LOAD     = 3'd1,
        CSN_LOW  = 3'd2,
        TRANSFER = 3'd3,
        CSN_HIGH = 3'd4
    } state_t;

    state_t state;

    // Double-buffered TX/RX register banks: index 0 = bank A, index 1 = bank B
    logic [31:0] tx_w0[0:1], tx_w1[0:1], tx_w2[0:1], tx_w3[0:1];
    logic [31:0] rx_w0[0:1], rx_w1[0:1], rx_w2[0:1], rx_w3[0:1];

    logic [15:0] clkdiv_reg;
    logic        busy;

    // [NEW] Ping-pong control
    logic        pending [0:1];   // bank has a trigger waiting to be started
    logic        active_buf;      // which bank the FSM is on now / next

    logic [127:0] shift_tx;
    logic [127:0] shift_rx;
    logic [6:0]   bit_cnt;
    logic [15:0]  clk_cnt;
    logic         sck_tick;

    logic         irq_pending;
    wire          irq_clr_write = spi_reg_req_i && spi_reg_we_i && (spi_reg_addr_i == 8'h24);
    assign spi_irq_o = irq_pending;

    // Trigger writes for each bank
    wire tx_w0_write_b0 = spi_reg_req_i && spi_reg_we_i && (spi_reg_addr_i == 8'h00);
    wire tx_w0_write_b1 = spi_reg_req_i && spi_reg_we_i && (spi_reg_addr_i == 8'h40);

    // =========================================================================
    // Register writes -- both banks, plus the pending flags
    // =========================================================================
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tx_w0[0] <= 32'h0; tx_w1[0] <= 32'h0; tx_w2[0] <= 32'h0; tx_w3[0] <= 32'h0;
            tx_w0[1] <= 32'h0; tx_w1[1] <= 32'h0; tx_w2[1] <= 32'h0; tx_w3[1] <= 32'h0;
            clkdiv_reg    <= 16'd4;
            spi_reg_ack_o <= 1'b0;
        end else begin
            spi_reg_ack_o <= 1'b0;
            if (spi_reg_req_i) begin
                spi_reg_ack_o <= 1'b1;
                if (spi_reg_we_i) begin
                    case (spi_reg_addr_i)
                        8'h00: tx_w0[0] <= spi_reg_wdata_i;   // also sets pending[0] below
                        8'h04: tx_w1[0] <= spi_reg_wdata_i;
                        8'h08: tx_w2[0] <= spi_reg_wdata_i;
                        8'h0C: tx_w3[0] <= spi_reg_wdata_i;
                        8'h40: tx_w0[1] <= spi_reg_wdata_i;   // also sets pending[1] below
                        8'h44: tx_w1[1] <= spi_reg_wdata_i;
                        8'h48: tx_w2[1] <= spi_reg_wdata_i;
                        8'h4C: tx_w3[1] <= spi_reg_wdata_i;
                        default: ;
                    endcase
                end
            end
        end
    end

    // =========================================================================
    // [FIXED] pending[] flags -- set on trigger write, cleared when the FSM
    // begins shifting that bank.
    //
    // BUG THIS REPLACES: the old code always cleared pending[active_buf]
    // using active_buf's PRE-transition value. That's correct only for the
    // "stay on the same bank" case. When the FSM instead SWITCHES banks
    // (pending[~active_buf] branch in the FSM block below), it is
    // pending[~active_buf] that actually gets consumed and starts shifting
    // -- but the old code never cleared that flag, since active_buf itself
    // doesn't update until the *next* cycle. The result: the just-consumed
    // bank's pending flag stayed stuck at 1 forever, so the NEXT time that
    // bank went idle, the FSM immediately re-shifted its stale leftover
    // data again instead of waiting for fresh CPU data -- silently
    // duplicating one transfer and dropping a later one.
    //
    // FIX: mirror the FSM's own IDLE priority (prefer active_buf, else
    // ~active_buf) so this block clears exactly the bank the FSM block is
    // about to consume, using the same pre-edge values both blocks see.
    // =========================================================================
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pending[0] <= 1'b0;
            pending[1] <= 1'b0;
        end else begin
            if (tx_w0_write_b0) pending[0] <= 1'b1;
            if (tx_w0_write_b1) pending[1] <= 1'b1;
            if (state == IDLE) begin
                if (pending[active_buf])
                    pending[active_buf] <= 1'b0;
                else if (pending[~active_buf])
                    pending[~active_buf] <= 1'b0;
            end
        end
    end

    // =========================================================================
    // irq_pending -- unchanged logic, still set on CSN_HIGH entry
    // =========================================================================
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            irq_pending <= 1'b0;
        else begin
            if (irq_clr_write)
                irq_pending <= 1'b0;
            else if (state == CSN_HIGH)
                irq_pending <= 1'b1;
        end
    end

    // =========================================================================
    // Register reads
    // =========================================================================
    always_comb begin
        case (spi_reg_addr_i)
            8'h10:   spi_reg_rdata_o = rx_w0[0];
            8'h14:   spi_reg_rdata_o = rx_w1[0];
            8'h18:   spi_reg_rdata_o = rx_w2[0];
            8'h1C:   spi_reg_rdata_o = rx_w3[0];
            8'h50:   spi_reg_rdata_o = rx_w0[1];
            8'h54:   spi_reg_rdata_o = rx_w1[1];
            8'h58:   spi_reg_rdata_o = rx_w2[1];
            8'h5C:   spi_reg_rdata_o = rx_w3[1];
            8'h20:   spi_reg_rdata_o = {27'h0, pending[1], pending[0], active_buf, irq_pending, busy};
            default: spi_reg_rdata_o = 32'h0;
        endcase
    end

    // =========================================================================
    // SCK clock divider (unchanged)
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
    // SPI FSM -- same 5 states, IDLE and CSN_HIGH updated for ping-pong
    // (state_t / state declared near the top of the module now, since the
    // pending[] block above needs them -- see note there)
    // =========================================================================
    logic   sck_phase;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state      <= IDLE;
            spi_clk_o  <= 1'b0;
            spi_csn_o  <= 1'b1;
            spi_mosi_o <= 1'b0;
            shift_tx   <= 128'h0;
            shift_rx   <= 128'h0;
            rx_w0[0] <= 32'h0; rx_w1[0] <= 32'h0; rx_w2[0] <= 32'h0; rx_w3[0] <= 32'h0;
            rx_w0[1] <= 32'h0; rx_w1[1] <= 32'h0; rx_w2[1] <= 32'h0; rx_w3[1] <= 32'h0;
            bit_cnt    <= 7'd127;
            sck_phase  <= 1'b0;
            busy       <= 1'b0;
            active_buf <= 1'b0;
        end else begin

            case (state)

                IDLE: begin
                    spi_clk_o  <= 1'b0;
                    spi_csn_o  <= 1'b1;
                    spi_mosi_o <= 1'b0;
                    busy       <= 1'b0;
                    // [CHANGED] Prefer staying on the current active bank
                    // (this is what makes the design behave IDENTICALLY to
                    // the single-buffer version when boot_rom.sv only ever
                    // uses bank 0 -- active_buf simply never moves). Only
                    // switch to the other bank if THAT one is the one
                    // actually ready -- this is what gives the zero-gap
                    // ping-pong once boot_rom.sv uses both banks.
                    if (pending[active_buf]) begin
                        busy  <= 1'b1;
                        state <= LOAD;
                    end else if (pending[~active_buf]) begin
                        active_buf <= ~active_buf;
                        busy       <= 1'b1;
                        state      <= LOAD;
                    end
                end

                LOAD: begin
                    shift_tx  <= {tx_w3[active_buf], tx_w2[active_buf],
                                  tx_w1[active_buf], tx_w0[active_buf]};
                    shift_rx  <= 128'h0;
                    bit_cnt   <= 7'd127;
                    sck_phase <= 1'b0;
                    state     <= CSN_LOW;
                end

                CSN_LOW: begin
                    spi_csn_o  <= 1'b0;
                    spi_mosi_o <= shift_tx[127];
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
                    // [CHANGED] store into the bank that was just active
                    rx_w3[active_buf] <= shift_rx[127:96];
                    rx_w2[active_buf] <= shift_rx[95:64];
                    rx_w1[active_buf] <= shift_rx[63:32];
                    rx_w0[active_buf] <= shift_rx[31:0];
                    busy       <= 1'b0;
                    // NOTE: active_buf is NOT changed here anymore -- see
                    // IDLE, which decides based on which bank is pending.
                    state      <= IDLE;
                end

                default: state <= IDLE;
            endcase
        end
    end

endmodule
