`timescale 1ns/1ps
// =============================================================================
// spi_dma.sv  — Method C: configurable registers, still no CPU polling
// =============================================================================
// CHANGE LOG vs the confirmed-working autonomous version (11/12 PASSED):
//   [ADDED]   a real slave register interface (ctrl_*) so the CPU can
//             configure this engine instead of it having fixed addresses
//             baked into the RTL. Same request/grant/rvalid shape every
//             other peripheral in this project already uses (immediate
//             grant, rvalid one cycle later).
//   [CHANGED] SRC_BASE, DST_BASE, COUNT are no longer localparams -- they
//             are now registers (src_addr_q/dst_addr_q/count_q) loaded by
//             the CPU through the new register interface. Reset defaults
//             match the OLD fixed values, so if start_i is ever pulsed
//             without configuring first, behavior is still sane, not
//             garbage.
//   [REMOVED] the start_i port -- the CPU now writes a CTRL register
//             (bit0 = GO) through ctrl_* instead of a dedicated wire.
//   [UNCHANGED] everything about the FSM's actual sequencing, the bank
//             addressing (BANK_A_BASE/BANK_STRIDE/RX_OFFSET/IRQ_CLR_ADDR
//             stay fixed -- those describe the SPI bridge's own register
//             layout, not "the job", so they're not made configurable
//             here), and the bus-master timing against bus_arbiter.sv.
//             busy_o/done_o are untouched. spi_irq_i is still tapped
//             directly, not polled -- configuring registers and avoiding
//             polling are independent choices, not a package deal.
//
// REGISTER MAP (base 0x1A200000, word-addressed via ctrl_addr_i[4:2]):
//   0x00  DMA_SRC     W   source RAM address for this batch's first word
//   0x04  DMA_DST     W   destination RAM address for this batch's first word
//   0x08  DMA_COUNT   W   number of transfers to run (0-7, 3 bits)
//   0x0C  DMA_CTRL    W   bit0 = GO -- pulses the whole sequence, same
//                         semantics as the old start_i
//   0x10  DMA_STATUS  R   bit0 = busy_o, bit1 = done_o
//   SRC/DST/COUNT are also readable at their own offsets, for verifying a
//   write landed correctly -- free, since the registers already exist.
// =============================================================================

module spi_dma (
    input  logic        clk,
    input  logic        rst_n,

    // [NEW] slave register port -- CPU configures SRC/DST/COUNT, then GO
    input  logic        ctrl_req_i,
    input  logic [31:0] ctrl_addr_i,
    input  logic        ctrl_we_i,
    input  logic [3:0]  ctrl_be_i,
    input  logic [31:0] ctrl_wdata_i,
    output logic        ctrl_gnt_o,
    output logic        ctrl_rvalid_o,
    output logic [31:0] ctrl_rdata_o,

    output logic         busy_o,
    output logic         done_o,

    // Transfer-complete flag -- still a direct wire tap, never polled
    input  logic        spi_irq_i,

    // Bus-master port -- unchanged, still wired straight into bus_arbiter.sv
    output logic        dma_req_o,
    output logic [31:0] dma_addr_o,
    output logic        dma_we_o,
    output logic [3:0]  dma_be_o,
    output logic [31:0] dma_wdata_o,
    input  logic        dma_gnt_i,
    input  logic        dma_rvalid_i,
    input  logic [31:0] dma_rdata_i
);

    // ---------------------------------------------------------------------
    // Fixed addresses -- bank/bridge layout, not job parameters
    // ---------------------------------------------------------------------
    localparam logic [31:0] BANK_A_BASE  = 32'h1A10_0000;
    localparam logic [31:0] BANK_STRIDE  = 32'h0000_0040;
    localparam logic [31:0] RX_OFFSET    = 32'h0000_0010;
    localparam logic [31:0] IRQ_CLR_ADDR = 32'h1A10_0024;

    function automatic logic [31:0] bank_base(input logic sel);
        bank_base = BANK_A_BASE + (sel ? BANK_STRIDE : 32'h0);
    endfunction

    // ---------------------------------------------------------------------
    // [NEW] Configuration registers -- CPU-writable, defaults match the
    // OLD fixed values so an unconfigured GO still behaves sanely.
    // ---------------------------------------------------------------------
    logic [31:0] src_addr_q, dst_addr_q;
    logic [2:0]  count_q;

    assign ctrl_gnt_o = ctrl_req_i;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) ctrl_rvalid_o <= 1'b0;
        else        ctrl_rvalid_o <= ctrl_req_i;
    end

    always_comb begin
        unique case (ctrl_addr_i[4:2])
            3'b000:  ctrl_rdata_o = src_addr_q;
            3'b001:  ctrl_rdata_o = dst_addr_q;
            3'b010:  ctrl_rdata_o = {29'b0, count_q};
            3'b100:  ctrl_rdata_o = {30'b0, done_o, busy_o};
            default: ctrl_rdata_o = 32'h0;
        endcase
    end

    wire go_pulse = ctrl_req_i && ctrl_we_i && (ctrl_addr_i[4:2] == 3'b011) && ctrl_wdata_i[0];

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            src_addr_q <= 32'h0010_0000;  // matches the old fixed SRC_BASE
            dst_addr_q <= 32'h0010_0050;  // matches the old fixed DST_BASE
            count_q    <= 3'd5;           // matches the old fixed COUNT
        end else if (ctrl_req_i && ctrl_we_i) begin
            unique case (ctrl_addr_i[4:2])
                3'b000:  src_addr_q <= ctrl_wdata_i;
                3'b001:  dst_addr_q <= ctrl_wdata_i;
                3'b010:  count_q    <= ctrl_wdata_i[2:0];
                default: ; // CTRL (GO) isn't stored, STATUS is read-only
            endcase
        end
    end

    // ---------------------------------------------------------------------
    // State -- identical shape to the confirmed-working version
    // ---------------------------------------------------------------------
    typedef enum logic [3:0] {
        ST_IDLE,
        ST_FETCH_REQ,  ST_FETCH_WAIT,
        ST_WBANK_REQ,  ST_WBANK_WAIT,
        ST_WAIT_IRQ,
        ST_RBANK_REQ,  ST_RBANK_WAIT,
        ST_WDST_REQ,   ST_WDST_WAIT,
        ST_CLR_REQ,    ST_CLR_WAIT,
        ST_DONE
    } state_t;

    state_t      state;
    logic [1:0]  idx;
    logic [7:0]  src_off, dst_off;
    logic [2:0]  triggered_cnt, completed_cnt;
    logic        current_bank;
    logic        write_bank;
    logic [31:0] buf_tx [0:3];
    logic [31:0] buf_rx [0:3];
    logic        irq_prev;
    // [NEW] counts every readback round across ALL jobs, never reset when a
    // new job starts (unlike completed_cnt, which resets per job to decide
    // when THAT job's done_o should fire). This is what makes it possible
    // to correctly label every later round with its true transfer index,
    // including a later job's flush round that reveals an earlier job's
    // final transfer.
    logic [2:0]  global_round;

    assign busy_o = (state != ST_IDLE) && (state != ST_DONE);

    always_comb begin
        dma_req_o   = 1'b0;
        dma_addr_o  = 32'h0;
        dma_we_o    = 1'b0;
        dma_be_o    = 4'hF;
        dma_wdata_o = 32'h0;

        unique case (state)
            ST_FETCH_REQ: begin
                dma_req_o  = 1'b1;
                dma_addr_o = src_addr_q + {24'h0, src_off} + {28'h0, idx, 2'b00};
                dma_we_o   = 1'b0;
            end
            ST_WBANK_REQ: begin
                dma_req_o   = 1'b1;
                dma_addr_o  = bank_base(write_bank) + {28'h0, idx, 2'b00};
                dma_we_o    = 1'b1;
                dma_wdata_o = buf_tx[idx];
            end
            ST_RBANK_REQ: begin
                dma_req_o  = 1'b1;
                dma_addr_o = bank_base(current_bank) + RX_OFFSET + {28'h0, idx, 2'b00};
                dma_we_o   = 1'b0;
            end
            ST_WDST_REQ: begin
                dma_req_o   = 1'b1;
                dma_addr_o  = dst_addr_q + {24'h0, dst_off} + {28'h0, idx, 2'b00};
                dma_we_o    = 1'b1;
                dma_wdata_o = buf_rx[idx];
            end
            ST_CLR_REQ: begin
                dma_req_o   = 1'b1;
                dma_addr_o  = IRQ_CLR_ADDR;
                dma_we_o    = 1'b1;
                dma_wdata_o = 32'h0;
            end
            default: ;
        endcase
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state         <= ST_IDLE;
            idx           <= 2'd0;
            src_off       <= 8'd0;
            dst_off       <= 8'd0;
            triggered_cnt <= 3'd0;
            completed_cnt <= 3'd0;
            current_bank  <= 1'b0;
            write_bank    <= 1'b0;
            irq_prev      <= 1'b0;
            done_o        <= 1'b0;
            global_round  <= 3'd0;
            for (int i = 0; i < 4; i++) begin
                buf_tx[i] <= 32'h0;
                buf_rx[i] <= 32'h0;
            end
        end else begin
            irq_prev <= spi_irq_i;

            unique case (state)

            ST_IDLE: begin
                if (go_pulse) begin
                    idx           <= 2'd0;
                    src_off       <= 8'd0;
                    dst_off       <= 8'd0;
                    triggered_cnt <= 3'd0;
                    completed_cnt <= 3'd0;
                    current_bank  <= 1'b0;
                    write_bank    <= 1'b0;
                    done_o        <= 1'b0;
                    state         <= ST_FETCH_REQ;
                end
            end

            ST_FETCH_REQ: if (dma_gnt_i) state <= ST_FETCH_WAIT;
            ST_FETCH_WAIT: if (dma_rvalid_i) begin
                buf_tx[idx] <= dma_rdata_i;
                if (idx == 2'd3) begin
                    src_off <= src_off + 8'd16;
                    idx     <= 2'd3;
                    state   <= ST_WBANK_REQ;
                end else begin
                    idx   <= idx + 2'd1;
                    state <= ST_FETCH_REQ;
                end
            end

            ST_WBANK_REQ: if (dma_gnt_i) state <= ST_WBANK_WAIT;
            ST_WBANK_WAIT: if (dma_rvalid_i) begin
                if (idx == 2'd0) begin
                    if (triggered_cnt == 3'd0) begin
                        triggered_cnt <= 3'd1;
                        state         <= ST_WAIT_IRQ;
                    end else begin
                        triggered_cnt <= triggered_cnt + 3'd1;
                        idx           <= 2'd0;
                        state         <= ST_RBANK_REQ;
                    end
                end else begin
                    idx   <= idx - 2'd1;
                    state <= ST_WBANK_REQ;
                end
            end

            ST_WAIT_IRQ: if (spi_irq_i && !irq_prev) begin
                if (triggered_cnt < count_q) begin
                    write_bank <= ~current_bank;
                    idx        <= 2'd0;
                    state      <= ST_FETCH_REQ;
                end else begin
                    idx   <= 2'd0;
                    state <= ST_RBANK_REQ;
                end
            end

            ST_RBANK_REQ: if (dma_gnt_i) state <= ST_RBANK_WAIT;
            ST_RBANK_WAIT: if (dma_rvalid_i) begin
                // [NEW] per-word diagnostic -- TC13 confirmed the readback
                // shift is a real data bug, not just a console labeling
                // quirk, so this prints the exact address requested and
                // exact data returned for every individual word, letting
                // the next run show precisely whether the ADDRESS is wrong
                // or the DATA-at-that-address is wrong.
                $display("[SPI_DMA][RBANK] round=%0d idx=%0d bank=%s addr=%08h data=%08h  @t=%0t",
                          completed_cnt, idx, current_bank ? "B" : "A",
                          bank_base(current_bank) + RX_OFFSET + {28'h0, idx, 2'b00},
                          dma_rdata_i, $time);
                buf_rx[idx] <= dma_rdata_i;
                if (idx == 2'd3) begin
                    idx   <= 2'd0;
                    state <= ST_WDST_REQ;
                end else begin
                    idx   <= idx + 2'd1;
                    state <= ST_RBANK_REQ;
                end
            end

            ST_WDST_REQ: if (dma_gnt_i) state <= ST_WDST_WAIT;
            ST_WDST_WAIT: if (dma_rvalid_i) begin
                if (idx == 2'd3) begin
                    dst_off <= dst_off + 8'd16;
                    state   <= ST_CLR_REQ;
                end else begin
                    idx   <= idx + 2'd1;
                    state <= ST_WDST_REQ;
                end
            end

            ST_CLR_REQ: if (dma_gnt_i) state <= ST_CLR_WAIT;
            ST_CLR_WAIT: if (dma_rvalid_i) begin
                // [FIXED] global_round (not completed_cnt, which resets
                // per job) decides what to print. Only global_round==0 is
                // ever the slave's startup placeholder -- suppressed
                // entirely now, since it never carries real transfer data
                // and there is nothing meaningful to show. Every round
                // after that, in ANY job, is genuinely a real transfer's
                // response and gets labeled with its TRUE index -- this is
                // what correctly labels a later job's flush round (e.g.
                // job 2 revealing job 1's final transfer) instead of
                // mislabeling it as a fresh placeholder too.
                if (global_round != 3'd0)
                    $display("[SPI_DMA] transfer %0d real response: W3=%08h W2=%08h W1=%08h W0=%08h  (bank %s)  @ t=%0t",
                              global_round - 3'd1, buf_rx[3], buf_rx[2], buf_rx[1], buf_rx[0],
                              current_bank ? "B" : "A", $time);
                global_round  <= global_round + 3'd1;
                completed_cnt <= completed_cnt + 3'd1;
                current_bank  <= ~current_bank;
                if (completed_cnt + 3'd1 == count_q) begin
                    done_o <= 1'b1;
                    state  <= ST_DONE;
                end else begin
                    idx   <= 2'd0;
                    state <= ST_WAIT_IRQ;
                end
            end

            ST_DONE: ;

            default: state <= ST_IDLE;
            endcase

            if (state == ST_DONE && go_pulse) begin
                idx           <= 2'd0;
                src_off       <= 8'd0;
                dst_off       <= 8'd0;
                triggered_cnt <= 3'd0;
                completed_cnt <= 3'd0;
                current_bank  <= 1'b0;
                write_bank    <= 1'b0;
                done_o        <= 1'b0;
                state         <= ST_FETCH_REQ;
            end
        end
    end

endmodule
