`timescale 1ns/1ps
// =============================================================================
// spi_dma.sv  — response-latency-aware autonomous DMA (drain-step + IRQ)
// =============================================================================
// CHANGE LOG vs the prior "Method C" version (register-configurable, still
// relied on a second job to retrieve the last transfer's response):
//   [ADDED]   an internal drain round. spi_slave.sv only finishes computing
//             transfer i's response AFTER transfer i's own 128 bits are
//             fully received, and that response only goes out on transfer
//             i+1's MISO stream -- it is never retroactively re-sent during
//             transfer i itself (see spi_slave.sv's own header comment).
//             So for a job of count_q real transfers, this engine now runs
//             count_q+1 physical SPI transfers: the extra one carries
//             whatever was last fetched (its content is discarded by the
//             slave's own one-behind logic anyway -- only that a transfer
//             physically happens matters) purely to clock the final real
//             response out. Firmware sees a clean contract: ask for N
//             results, get N correct, contiguous results in RAM.
//   [ADDED]   busy_o guard on the CPU-configuration registers -- a write
//             arriving while busy_o is high is ignored, not applied.
//   [ADDED]   COUNT=0 is rejected outright (error_q set, no transfer runs)
//             instead of running one undefined round.
//   [ADDED]   dma_irq_o -- a latched, level-held, ONE-per-job interrupt
//             (not one per physical transfer). Set the same cycle the
//             job's real done_o fires; cleared only by an explicit CPU
//             write to the new DMA_IRQ_CLR register (offset 0x14). This
//             is fully optional to use -- polling DMA_STATUS bit0/bit1
//             still works exactly as before if you never touch this pin.
//   [REMOVED] global_round. It only ever existed to keep transfer labelling
//             correct across a second job; with the drain now internal to
//             a single job, completed_cnt already carries the same meaning.
//   [CHANGED] triggered_cnt/completed_cnt widened 3->4 bits, since a job
//             now needs count_q+1 rounds (up to 8 for the max count_q=7),
//             which would overflow a 3-bit counter.
//   [UNCHANGED] the register interface shape (ctrl_*), the bus-master
//             timing against bus_arbiter.sv, the bank addressing
//             (BANK_A_BASE/BANK_STRIDE/RX_OFFSET/IRQ_CLR_ADDR), and the
//             back-to-back bank-alternating pipelining that keeps the
//             inter-transfer gap small. current_bank is toggled
//             unconditionally at the end of EVERY round -- including the
//             discarded round 0 and the drain round -- specifically so
//             that alternation never desyncs partway through a job.
//
// COMPATIBILITY WITH A DIFFERENT TRANSFER COUNT: count_q is not hardcoded
// anywhere in this FSM -- every decision point (when to trigger the drain,
// when to skip a RAM write, when to fire done_o/dma_irq_o) is expressed in
// terms of count_q itself. Writing any value 1-7 to DMA_COUNT before GO
// runs that many real transfers (plus one internal drain) and produces
// that many contiguous results at DST, with no RTL change needed. count_q
// resets to 5 purely as a convenience default matching the original
// design's fixed job -- not a limit. COUNT=0 is the only rejected value.
//
// REGISTER MAP (base 0x1A200000, word-addressed via ctrl_addr_i[4:2]):
//   0x00  DMA_SRC      W   source RAM address for this batch's first word
//   0x04  DMA_DST      W   destination RAM address for this batch's first word
//   0x08  DMA_COUNT    W   number of REAL results wanted (1-7, 3 bits; 0 is
//                          rejected -- see error_q)
//   0x0C  DMA_CTRL     W   bit0 = GO -- pulses the whole sequence. Ignored
//                          (as with any other config write) while busy_o.
//   0x10  DMA_STATUS   R   bit0=busy_o, bit1=done_o, bit2=error_q,
//                          bit3=dma_irq_o (readable mirror of the pin, for
//                          polling-based confirmation even if you never
//                          wire the interrupt up)
//   0x14  DMA_IRQ_CLR  W   any write clears the dma_irq_o latch
//   SRC/DST/COUNT are also readable at their own offsets, for verifying a
//   write landed correctly -- free, since the registers already exist.
// =============================================================================

module spi_dma (
    input  logic        clk,
    input  logic        rst_n,

    // Slave register port -- CPU configures SRC/DST/COUNT, then GO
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
    output logic         dma_irq_o,    // [NEW] latched, level -- ONE per job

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
    // Configuration registers -- CPU-writable, ignored while busy_o
    // ---------------------------------------------------------------------
    logic [31:0] src_addr_q, dst_addr_q;
    logic [2:0]  count_q;
    logic        error_q;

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
            3'b100:  ctrl_rdata_o = {28'b0, dma_irq_o, error_q, done_o, busy_o};
            default: ctrl_rdata_o = 32'h0;
        endcase
    end

    wire go_pulse      = ctrl_req_i && ctrl_we_i && (ctrl_addr_i[4:2] == 3'b011) && ctrl_wdata_i[0];
    wire irq_clr_pulse = ctrl_req_i && ctrl_we_i && (ctrl_addr_i[4:2] == 3'b101); // [NEW] offset 0x14

    // [ADDED] busy_o guard: config writes arriving mid-job are ignored,
    // not applied. Prevents src_addr_q/dst_addr_q/count_q from changing
    // out from under an in-progress transfer.
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            src_addr_q <= 32'h0010_0000;  // matches the old fixed SRC_BASE
            dst_addr_q <= 32'h0010_0050;  // matches the old fixed DST_BASE
            count_q    <= 3'd5;           // convenience default, not a limit
        end else if (ctrl_req_i && ctrl_we_i && !busy_o) begin
            unique case (ctrl_addr_i[4:2])
                3'b000:  src_addr_q <= ctrl_wdata_i;
                3'b001:  dst_addr_q <= ctrl_wdata_i;
                3'b010:  count_q    <= ctrl_wdata_i[2:0];
                default: ; // CTRL/IRQ_CLR aren't stored, STATUS is read-only
            endcase
        end
    end

    // ---------------------------------------------------------------------
    // State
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
    // [CHANGED] widened 3->4 bits: a job now runs count_q+1 rounds, up to
    // 8 for the max count_q=7, which needs 4 bits.
    logic [3:0]  triggered_cnt, completed_cnt;
    logic        current_bank;
    logic        write_bank;
    logic [31:0] buf_tx [0:3];
    logic [31:0] buf_rx [0:3];
    logic        irq_prev;
    logic        job_done_pulse;  // [NEW] one-cycle pulse -> latches dma_irq_o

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

    // [NEW] Job-done interrupt latch -- ONE pending flag per job, not one
    // per transfer. Set for one cycle by job_done_pulse (asserted exactly
    // when the drain round's real response is captured and written);
    // cleared only when the CPU's ISR explicitly writes DMA_IRQ_CLR
    // (offset 0x14). Level-held on purpose, not a raw pulse, so the CPU
    // can never miss it regardless of exact core sampling timing.
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)                    dma_irq_o <= 1'b0;
        else if (job_done_pulse)       dma_irq_o <= 1'b1;
        else if (irq_clr_pulse)        dma_irq_o <= 1'b0;
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state          <= ST_IDLE;
            idx            <= 2'd0;
            src_off        <= 8'd0;
            dst_off        <= 8'd0;
            triggered_cnt  <= 4'd0;
            completed_cnt  <= 4'd0;
            current_bank   <= 1'b0;
            write_bank     <= 1'b0;
            irq_prev       <= 1'b0;
            done_o         <= 1'b0;
            error_q        <= 1'b0;
            job_done_pulse <= 1'b0;
            for (int i = 0; i < 4; i++) begin
                buf_tx[i] <= 32'h0;
                buf_rx[i] <= 32'h0;
            end
        end else begin
            irq_prev       <= spi_irq_i;
            job_done_pulse <= 1'b0; // default low every cycle; pulsed for exactly 1 cycle below

            unique case (state)

            ST_IDLE: begin
                if (go_pulse) begin
                    // [ADDED] COUNT=0 is rejected, not run.
                    if (count_q == 3'd0) begin
                        error_q <= 1'b1;
                    end else begin
                        error_q       <= 1'b0;
                        idx           <= 2'd0;
                        src_off       <= 8'd0;
                        dst_off       <= 8'd0;
                        triggered_cnt <= 4'd0;
                        completed_cnt <= 4'd0;
                        current_bank  <= 1'b0;
                        write_bank    <= 1'b0;
                        done_o        <= 1'b0;
                        state         <= ST_FETCH_REQ;
                    end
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
                    if (triggered_cnt == 4'd0) begin
                        triggered_cnt <= 4'd1;
                        state         <= ST_WAIT_IRQ;
                    end else begin
                        triggered_cnt <= triggered_cnt + 4'd1;
                        idx           <= 2'd0;
                        state         <= ST_RBANK_REQ;
                    end
                end else begin
                    idx   <= idx - 2'd1;
                    state <= ST_WBANK_REQ;
                end
            end

            // [CHANGED] triggers one extra ("drain") round beyond count_q.
            // When the round about to be triggered IS the drain round
            // (triggered_cnt == count_q), skip FETCH entirely and reuse
            // whatever is still in buf_tx from the last real fetch -- its
            // content is discarded by the slave's own one-behind logic,
            // only that a transfer physically happens matters.
            ST_WAIT_IRQ: if (spi_irq_i && !irq_prev) begin
                if (triggered_cnt <= {1'b0, count_q}) begin
                    write_bank <= ~current_bank;
                    idx        <= 2'd0;
                    state      <= (triggered_cnt == {1'b0, count_q}) ? ST_WBANK_REQ : ST_FETCH_REQ;
                end else begin
                    idx   <= 2'd0;
                    state <= ST_RBANK_REQ;
                end
            end

            ST_RBANK_REQ: if (dma_gnt_i) state <= ST_RBANK_WAIT;
            ST_RBANK_WAIT: if (dma_rvalid_i) begin
                $display("[SPI_DMA][RBANK] round=%0d idx=%0d bank=%s addr=%08h data=%08h  @t=%0t",
                          completed_cnt, idx, current_bank ? "B" : "A",
                          bank_base(current_bank) + RX_OFFSET + {28'h0, idx, 2'b00},
                          dma_rdata_i, $time);
                buf_rx[idx] <= dma_rdata_i;
                if (idx == 2'd3) begin
                    idx <= 2'd0;
                    // [CHANGED] round 0 is always the slave's boot-time
                    // default, never a real response -- skip the RAM
                    // write entirely instead of storing it. This also
                    // naturally keeps dst_off at 0 through round 0, so
                    // round 1 (the first real response) lands at
                    // dst_off=0 -- results end up contiguous with no
                    // gap and no manual index math needed.
                    state <= (completed_cnt == 4'd0) ? ST_CLR_REQ : ST_WDST_REQ;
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
                // [CHANGED] completed_cnt now does the labelling job
                // global_round used to do (round 0 = boot default,
                // never printed; round r>=1 = real response to
                // transfer r-1).
                if (completed_cnt != 4'd0)
                    $display("[SPI_DMA] transfer %0d real response: W3=%08h W2=%08h W1=%08h W0=%08h  (bank %s)  @ t=%0t",
                              completed_cnt - 4'd1, buf_rx[3], buf_rx[2], buf_rx[1], buf_rx[0],
                              current_bank ? "B" : "A", $time);
                // [UNCHANGED, and critical] current_bank toggles here
                // unconditionally -- every round, discarded round 0 and
                // the drain round included -- so the A/B alternation
                // that keeps the ~270ns pipelined gap never desyncs.
                current_bank  <= ~current_bank;
                // [CHANGED] done fires after count_q+1 total rounds
                // (0..count_q), i.e. when the round that just finished
                // (completed_cnt's pre-increment value) equals count_q.
                if (completed_cnt == {1'b0, count_q}) begin
                    done_o         <= 1'b1;
                    job_done_pulse <= 1'b1;   // [NEW] fires the ONE, per-job interrupt
                    completed_cnt  <= completed_cnt + 4'd1;
                    state          <= ST_DONE;
                end else begin
                    completed_cnt <= completed_cnt + 4'd1;
                    idx           <= 2'd0;
                    state         <= ST_WAIT_IRQ;
                end
            end

            ST_DONE: ;

            default: state <= ST_IDLE;
            endcase

            if (state == ST_DONE && go_pulse) begin
                if (count_q == 3'd0) begin
                    error_q <= 1'b1;
                end else begin
                    error_q       <= 1'b0;
                    idx           <= 2'd0;
                    src_off       <= 8'd0;
                    dst_off       <= 8'd0;
                    triggered_cnt <= 4'd0;
                    completed_cnt <= 4'd0;
                    current_bank  <= 1'b0;
                    write_bank    <= 1'b0;
                    done_o        <= 1'b0;
                    state         <= ST_FETCH_REQ;
                end
            end
        end
    end

endmodule
