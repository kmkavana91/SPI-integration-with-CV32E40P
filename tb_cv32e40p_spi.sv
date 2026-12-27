`timescale 1ns/1ps
// =============================================================================
// tb_cv32e40p_spi.sv  — full-coverage version: restores every original
// SPI-level check (TC1-12) alongside the DMA job-level checks (TC13-20),
// and gives EVERY single test case its own persistent tcN_done signal so
// all 20 show up directly in the waveform viewer, not just computed once
// at the very end.
// =============================================================================
// Design note on WHEN each tcN_done rises, since it matters for reading
// the waveform: checks with a natural single trigger point (a specific
// write happening, an edge count reaching its target) latch tcN_done the
// instant that becomes true -- you'll see those rise mid-simulation.
// Checks that are inherently "did everything, in total, come out right"
// (TC8's full 6-transfer TX/RX match, TC12's full gap timeline, TC14's
// RAM-content scan) can only be evaluated once all the data they depend
// on has arrived, so those latch in the final report block instead --
// you'll see those rise together, right at the very end. Both are
// legitimate; the difference is just what each check is actually testing.
// =============================================================================

module tb_cv32e40p_spi;

    localparam CLK_PERIOD  = 10;
    localparam SIM_TIMEOUT = 100_000_000;

    logic clk;
    logic rst_n;
    initial clk = 0;
    always #(CLK_PERIOD/2) clk = ~clk;
    initial begin
        rst_n = 1'b0;
        repeat (10) @(posedge clk);
        @(negedge clk);
        rst_n = 1'b1;
    end

    logic spi_clk_wire, spi_csn_wire, spi_mosi_wire, spi_miso_wire;
    logic spi_irq_wire, irq_ack_wire;
    logic [4:0] irq_id_wire;
    logic dma_busy_wire, dma_done_wire, dma_irq_wire;

    cv32e40p_spi_top u_dut (
        .clk_i     ( clk           ),
        .rst_ni    ( rst_n         ),
        .spi_clk_o ( spi_clk_wire  ),
        .spi_csn_o ( spi_csn_wire  ),
        .spi_mosi_o( spi_mosi_wire ),
        .spi_miso_i( 1'b0          ),
        .spi_miso_o( spi_miso_wire ),
        .spi_irq_o ( spi_irq_wire  ),
        .irq_ack_o ( irq_ack_wire  ),
        .irq_id_o  ( irq_id_wire   ),
        .dma_busy_o( dma_busy_wire ),
        .dma_done_o( dma_done_wire ),
        .dma_irq_o ( dma_irq_wire  )
    );

    // Expected slave MISO responses (received word + 1), same 5 vectors
    // used throughout this project.
    logic [31:0] exp_resp_w3[0:4], exp_resp_w2[0:4];
    logic [31:0] exp_resp_w1[0:4], exp_resp_w0[0:4];
    initial begin
        exp_resp_w3[0]=32'hCAFEF00E; exp_resp_w2[0]=32'hDEADBEF0;
        exp_resp_w1[0]=32'hAABBCCDE; exp_resp_w0[0]=32'h11223345;
        exp_resp_w3[1]=32'h12345679; exp_resp_w2[1]=32'h9ABCDEF1;
        exp_resp_w1[1]=32'hFEDCBA99; exp_resp_w0[1]=32'h01234568;
        exp_resp_w3[2]=32'hAAAAAAAB; exp_resp_w2[2]=32'h55555556;
        exp_resp_w1[2]=32'hAAAAAAAB; exp_resp_w0[2]=32'h55555556;
        exp_resp_w3[3]=32'hFF00FF01; exp_resp_w2[3]=32'h00FF0100;
        exp_resp_w1[3]=32'hFF00FF01; exp_resp_w0[3]=32'h00FF0100;
        exp_resp_w3[4]=32'h0F0F0F10; exp_resp_w2[4]=32'hF0F0F0F1;
        exp_resp_w1[4]=32'h0F0F0F10; exp_resp_w0[4]=32'hF0F0F0F1;
    end

    localparam logic [31:0] EXP_COUNTER = 32'd1000;

    // -------------------------------------------------------------------
    // Persistent, waveform-visible pass flags -- one per test case.
    // -------------------------------------------------------------------
    logic tc1_done, tc2_done, tc3_done, tc4_done, tc5_done;
    logic tc6_done, tc7_done, tc8_done, tc9_done, tc10_done;
    logic tc11_done, tc12_done, tc13_done, tc14_done, tc15_done;
    logic tc16_done, tc17_done, tc18_done, tc19_done, tc20_done;

    // TC2/TC3 -- first write to bank A's TX_W3 / TX_W0 (0x1A10000C / 0x1A100000)
    logic [31:0] tc2_w3, tc3_w0;

    // TC4 -- SCK toggle count across the first CSN-low window (expect 256)
    logic sck_prev, csn_prev, tc4_capturing;
    integer tc4_sck_count;

    // TC6 -- first read from a bank's RX offset (DMA's own RBANK read)
    // done once tc6_done latches; no extra state needed beyond the flag.

    // TX/RX capture for all 6 physical transfers -- feeds TC5/TC7/TC8
    logic [31:0] tx_w3_latch, tx_w2_latch, tx_w1_latch;
    logic [31:0] cap_tx_w3[0:5], cap_tx_w2[0:5], cap_tx_w1[0:5], cap_tx_w0[0:5];
    logic [31:0] cap_rx_w3[0:5], cap_rx_w2[0:5], cap_rx_w1[0:5], cap_rx_w0[0:5];
    integer tx_cap_idx, rx_cap_idx;

    // TC9/TC13 -- physical SPI IRQ edge count (must be 6, never 8)
    integer irq_fire_count;
    logic   irq_prev;

    // TC10 -- CPU-level interrupt acknowledgement (must stay 0, autonomous)
    integer irq_ack_count;
    logic   ack_prev;

    // TC11 -- DMA's own per-transfer IRQ_CLR write to spi_master (0x1A100024)
    integer spi_clr_count;

    // TC12 -- idle gap between consecutive SPI transfers (5 gaps for 6 transfers)
    integer gap_ns[0:4];
    integer gap_idx;
    time    last_csn_rise;
    logic   have_last_csn_rise;

    // TC15/TC16 -- DMA's own job-level interrupt (dma_irq_o)
    integer dma_irq_rises, dma_irq_falls;
    logic   dma_irq_prev;
    time    dma_irq_rise_time, dma_irq_ack_time;

    // TC17/TC18/TC19/TC20 -- CPU's own job + ordering + final marker
    time    counter_write_time, marker_write_time;
    logic   counter_seen, marker_seen, ack_seen;

    // Live counter progress (0x00100208) -- purely for the waveform, no
    // pass/fail tied to it; watch this signal directly to see the CPU
    // actually counting, cycle by cycle, instead of just the final value.
    logic [31:0] counter_live;

    initial begin
        {tc1_done,tc2_done,tc3_done,tc4_done,tc5_done} = '0;
        {tc6_done,tc7_done,tc8_done,tc9_done,tc10_done} = '0;
        {tc11_done,tc12_done,tc13_done,tc14_done,tc15_done} = '0;
        {tc16_done,tc17_done,tc18_done,tc19_done,tc20_done} = '0;
        tc2_w3 = 0; tc3_w0 = 0;
        sck_prev = 0; csn_prev = 1; tc4_capturing = 0; tc4_sck_count = 0;
        tx_w3_latch = 0; tx_w2_latch = 0; tx_w1_latch = 0;
        tx_cap_idx = 0; rx_cap_idx = 0;
        irq_fire_count = 0; irq_prev = 0;
        irq_ack_count = 0; ack_prev = 0;
        spi_clr_count = 0;
        gap_idx = 0; last_csn_rise = 0; have_last_csn_rise = 0;
        dma_irq_rises = 0; dma_irq_falls = 0; dma_irq_prev = 0;
        dma_irq_rise_time = 0; dma_irq_ack_time = 0;
        counter_write_time = 0; marker_write_time = 0;
        counter_seen = 0; marker_seen = 0; ack_seen = 0;
        counter_live = 0;
        for (int k = 0; k < 6; k++) begin
            cap_tx_w3[k] = 0; cap_tx_w2[k] = 0; cap_tx_w1[k] = 0; cap_tx_w0[k] = 0;
            cap_rx_w3[k] = 0; cap_rx_w2[k] = 0; cap_rx_w1[k] = 0; cap_rx_w0[k] = 0;
        end
        for (int k = 0; k < 5; k++) gap_ns[k] = 0;
    end

    // ---------------------------------------------------------------
    // TC1 -- boot ROM fetch happens
    // ---------------------------------------------------------------
    always @(posedge clk)
        if (rst_n && u_dut.instr_req && u_dut.instr_gnt &&
            u_dut.instr_addr == 32'h0 && !tc1_done)
            tc1_done <= 1;

    // ---------------------------------------------------------------
    // TC2/TC3 -- first writes to bank A's TX_W3 / TX_W0 (0x1A10xxxx range
    // only, so this can never false-match the DMA's own 0x1A20xxxx ctrl
    // writes, which share the same low-byte offsets)
    // ---------------------------------------------------------------
    always @(posedge clk) begin
        if (rst_n && u_dut.data_req && u_dut.data_we &&
            u_dut.data_addr[31:16] == 16'h1A10) begin
            if (u_dut.data_addr[7:0] == 8'h0C && !tc2_done) begin
                tc2_done <= 1; tc2_w3 <= u_dut.data_wdata;
            end
            if (u_dut.data_addr[7:0] == 8'h00 && !tc3_done) begin
                tc3_done <= 1; tc3_w0 <= u_dut.data_wdata;
            end
        end
        // TC6: DMA reads an RX bank back -- this is a READ (data_we low),
        // not a write, so it must NOT be gated by data_we like TC2/TC3
        // above. The original block checked this offset pair inside the
        // data_we-gated branch, so it could never actually fire.
        if (rst_n && u_dut.data_req && !u_dut.data_we &&
            u_dut.data_addr[31:16] == 16'h1A10 &&
            (u_dut.data_addr[7:0] == 8'h10 || u_dut.data_addr[7:0] == 8'h50) &&
            !tc6_done) begin
            tc6_done <= 1;
        end
    end

    // ---------------------------------------------------------------
    // TC4 -- SCK toggle count during the very first CSN-low window
    // ---------------------------------------------------------------
    always @(posedge clk) begin
        csn_prev <= spi_csn_wire;
        sck_prev <= spi_clk_wire;
        if (rst_n) begin
            if (csn_prev && !spi_csn_wire && !tc4_done && !tc4_capturing) begin
                tc4_capturing <= 1;
                tc4_sck_count <= 0;
            end
            if (tc4_capturing && (spi_clk_wire != sck_prev))
                tc4_sck_count <= tc4_sck_count + 1;
            if (tc4_capturing && !csn_prev && spi_csn_wire) begin
                tc4_capturing <= 0;
                if (tc4_sck_count == 256) tc4_done <= 1;
            end
        end
    end

    // ---------------------------------------------------------------
    // TX capture (what was actually sent) -- watches the 0x1A10xxxx
    // range only, snapshots a full 4-word set the instant W0 (the
    // trigger word) is written, for either bank.
    // ---------------------------------------------------------------
    always @(posedge clk) begin
        if (rst_n && u_dut.data_req && u_dut.data_we &&
            u_dut.data_addr[31:16] == 16'h1A10) begin
            if (u_dut.data_addr[7:0]==8'h0C || u_dut.data_addr[7:0]==8'h4C)
                tx_w3_latch <= u_dut.data_wdata;
            if (u_dut.data_addr[7:0]==8'h08 || u_dut.data_addr[7:0]==8'h48)
                tx_w2_latch <= u_dut.data_wdata;
            if (u_dut.data_addr[7:0]==8'h04 || u_dut.data_addr[7:0]==8'h44)
                tx_w1_latch <= u_dut.data_wdata;
            if ((u_dut.data_addr[7:0]==8'h00 || u_dut.data_addr[7:0]==8'h40) &&
                tx_cap_idx < 6) begin
                cap_tx_w3[tx_cap_idx] <= tx_w3_latch;
                cap_tx_w2[tx_cap_idx] <= tx_w2_latch;
                cap_tx_w1[tx_cap_idx] <= tx_w1_latch;
                cap_tx_w0[tx_cap_idx] <= u_dut.data_wdata;
                tx_cap_idx <= tx_cap_idx + 1;
            end
        end
    end

    // ---------------------------------------------------------------
    // RX capture (what the slave actually received) -- tapped directly
    // off the slave's own receive-valid pulse, independent of anything
    // the DMA does with that data afterward. Also drives TC5 (first
    // transfer) and TC7 (all 6) the instant each becomes knowable.
    // ---------------------------------------------------------------
    always @(posedge clk) begin
        if (rst_n && u_dut.u_spi_slave.rx_valid_o && rx_cap_idx < 6) begin
            cap_rx_w3[rx_cap_idx] <= u_dut.u_spi_slave.rx_data_w3_o;
            cap_rx_w2[rx_cap_idx] <= u_dut.u_spi_slave.rx_data_w2_o;
            cap_rx_w1[rx_cap_idx] <= u_dut.u_spi_slave.rx_data_w1_o;
            cap_rx_w0[rx_cap_idx] <= u_dut.u_spi_slave.rx_data_w0_o;
            rx_cap_idx <= rx_cap_idx + 1;
            if (rx_cap_idx == 5) tc7_done <= 1;  // all 6 (0..5) now captured
        end
    end

    // ---------------------------------------------------------------
    // TC9/TC13 -- physical SPI IRQ edge count
    // ---------------------------------------------------------------
    always @(posedge clk) begin
        irq_prev <= spi_irq_wire;
        if (rst_n && spi_irq_wire && !irq_prev) begin
            irq_fire_count <= irq_fire_count + 1;
            if (irq_fire_count + 1 == 6) begin tc9_done <= 1; tc13_done <= 1; end
        end
    end

    // TC10 -- CPU-level interrupt acknowledgement (must stay 0)
    always @(posedge clk) begin
        ack_prev <= irq_ack_wire;
        if (rst_n && irq_ack_wire && !ack_prev)
            irq_ack_count <= irq_ack_count + 1;
    end

    // TC11 -- DMA's own per-transfer IRQ_CLR write to spi_master
    always @(posedge clk)
        if (rst_n && u_dut.data_req && u_dut.data_we &&
            u_dut.data_addr == 32'h1A10_0024) begin
            spi_clr_count <= spi_clr_count + 1;
            if (spi_clr_count + 1 == 6) tc11_done <= 1;
        end

    // TC12 -- idle gap between consecutive SPI transfers
    always @(posedge clk) begin
        if (rst_n && csn_prev && !spi_csn_wire && have_last_csn_rise &&
            gap_idx < 5) begin
            gap_ns[gap_idx] <= $time - last_csn_rise;
            gap_idx <= gap_idx + 1;
        end
        if (rst_n && !csn_prev && spi_csn_wire) begin
            last_csn_rise      <= $time;
            have_last_csn_rise <= 1;
        end
    end

    // dma_irq_o edges (job-level) -- TC15/TC16
    always @(posedge clk) begin
        dma_irq_prev <= dma_irq_wire;
        if (rst_n && dma_irq_wire && !dma_irq_prev) begin
            dma_irq_rises     <= dma_irq_rises + 1;
            dma_irq_rise_time <= $time;
            if (dma_irq_rises == 0) tc15_done <= 1;
        end
        if (rst_n && !dma_irq_wire && dma_irq_prev) begin
            dma_irq_falls    <= dma_irq_falls + 1;
            dma_irq_ack_time <= $time;
        end
    end

    // CPU's own ack write -- DMA_IRQ_CLR at 0x1A200014
    always @(posedge clk)
        if (rst_n && u_dut.data_req && u_dut.data_we &&
            u_dut.data_addr == 32'h1A20_0014 && !ack_seen) begin
            ack_seen  <= 1;
        end

    // ---------------------------------------------------------------
    // [ADDED] Live versions of TC5/TC8/TC10/TC14/TC16 -- these used to
    // only be computed once, at the very end, inside the final report
    // block below (using blocking `=`, evaluated in the same procedural
    // step as $finish). That made them correct in the printed PASS/FAIL
    // log but invisible on the waveform -- there was never a real clock
    // edge where the signal itself became 1. These blocks mirror the
    // exact same pass conditions the report already uses, but latch
    // them live with `<=` the moment each becomes true, so they show up
    // as a real rising edge you can see and probe.
    // ---------------------------------------------------------------
    logic tc8_match_all5, tc14_match_all5;

    always_comb begin
        tc8_match_all5 = 1'b1;
        for (int k = 0; k < 5; k++)
            if (cap_rx_w3[k]!==cap_tx_w3[k] || cap_rx_w2[k]!==cap_tx_w2[k] ||
                cap_rx_w1[k]!==cap_tx_w1[k] || cap_rx_w0[k]!==cap_tx_w0[k])
                tc8_match_all5 = 1'b0;
    end

    always_comb begin
        tc14_match_all5 = 1'b1;
        for (int k = 0; k < 5; k++) begin
            if (u_dut.u_data_ram.mem[20+k*4+0] !== exp_resp_w0[k]) tc14_match_all5 = 1'b0;
            if (u_dut.u_data_ram.mem[20+k*4+1] !== exp_resp_w1[k]) tc14_match_all5 = 1'b0;
            if (u_dut.u_data_ram.mem[20+k*4+2] !== exp_resp_w2[k]) tc14_match_all5 = 1'b0;
            if (u_dut.u_data_ram.mem[20+k*4+3] !== exp_resp_w3[k]) tc14_match_all5 = 1'b0;
        end
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            tc5_done  <= 1'b0;
            tc8_done  <= 1'b0;
            tc10_done <= 1'b0;
            tc14_done <= 1'b0;
            tc16_done <= 1'b0;
        end else begin
            // TC5: first transfer's RX capture matches its TX capture
            if (!tc5_done && rx_cap_idx > 0 &&
                cap_rx_w3[0]===cap_tx_w3[0] && cap_rx_w2[0]===cap_tx_w2[0] &&
                cap_rx_w1[0]===cap_tx_w1[0] && cap_rx_w0[0]===cap_tx_w0[0])
                tc5_done <= 1'b1;

            // TC8: all 6 physical transfers happened, and all 5 real
            // transfers' RX matches TX (round 5 excluded from the content
            // check -- it's the DMA's documented drain round, see
            // spi_dma.sv's header comment)
            if (!tc8_done && rx_cap_idx == 6 && tc8_match_all5)
                tc8_done <= 1'b1;

            // TC10: whole job finished, and the CPU-level ack count is
            // still 0 -- confirms the CPU never took the SPI-level
            // interrupt, i.e. the DMA really did stay fully autonomous
            if (!tc10_done && dma_done_wire && irq_ack_count == 0)
                tc10_done <= 1'b1;

            // TC14: whole job finished, and all 5 real RAM results are
            // present, correct, and contiguous
            if (!tc14_done && dma_done_wire && tc14_match_all5)
                tc14_done <= 1'b1;

            // TC16: DMA interrupt fell exactly once, and the CPU's own
            // IRQ_CLR write is what caused it -- this is the SAME
            // condition the final report checks (dma_irq_falls==1 &&
            // ack_seen); previously this block used a narrower condition
            // that didn't match the report, which is a second reason it
            // could look like it "never" passed on the waveform.
            if (!tc16_done && dma_irq_falls == 1 && ack_seen)
                tc16_done <= 1'b1;

            // TC12: all 5 inter-transfer gaps captured -- this one was
            // still only computed in the final report block (missed when
            // TC5/8/10/14/16 were given live mirrors), which is exactly
            // why it never visibly rose on the waveform even though the
            // printed log already showed it passing.
            if (!tc12_done && gap_idx == 5)
                tc12_done <= 1'b1;
        end
    end

    // Live counter progress, plus the final counter write and marker write
    always @(posedge clk) begin
        if (rst_n && u_dut.data_req && u_dut.data_we &&
            u_dut.data_addr == 32'h0010_0208)
            counter_live <= u_dut.data_wdata;

        if (rst_n && u_dut.data_req && u_dut.data_we &&
            u_dut.data_addr == 32'h0010_0200 && !counter_seen) begin
            counter_seen       <= 1;
            counter_write_time <= $time;
            tc17_done          <= (u_dut.data_wdata == EXP_COUNTER);
        end
        if (rst_n && u_dut.data_req && u_dut.data_we &&
            u_dut.data_addr == 32'h0010_0204 && !marker_seen) begin
            marker_seen       <= 1;
            marker_write_time <= $time;
            tc20_done         <= (u_dut.data_wdata == 32'h000000FF);
        end
    end

    // TC18/TC19 -- ordering, latched the moment both timestamps exist
    always @(posedge clk) begin
        if (rst_n && counter_seen && dma_irq_rise_time > 0 &&
            counter_write_time < dma_irq_rise_time && !tc18_done)
            tc18_done <= 1;
        if (rst_n && counter_write_time > 0 && ack_seen &&
            counter_write_time < dma_irq_ack_time && !tc19_done)
            tc19_done <= 1;
    end

    initial begin
        $display("");
        $display("  ================================================");
        $display("  [SIM] CV32E40P + OBI + SPI + DMA -- full coverage");
        $display("  ================================================");

        fork
            begin: wait_done wait (marker_seen); end
            begin: wait_tout #SIM_TIMEOUT;        end
        join_any
        disable fork;

        repeat (200) @(posedge clk);

        begin
            integer pass_count, fail_count, i;
            pass_count = 0; fail_count = 0;

            $write("  TC1  Boot ROM fetch                              ");
            if (tc1_done) begin $display("[PASS]"); pass_count++; end
            else begin $display("[FAIL]"); fail_count++; end

            $write("  TC2  CPU/DMA writes TX_W3 to 0x1A10000C          ");
            if (tc2_done) begin $display("[PASS]  first W3=0x%08h", tc2_w3); pass_count++; end
            else begin $display("[FAIL]"); fail_count++; end

            $write("  TC3  CPU/DMA writes TX_W0 -> triggers SPI        ");
            if (tc3_done) begin $display("[PASS]  first W0=0x%08h", tc3_w0); pass_count++; end
            else begin $display("[FAIL]"); fail_count++; end

            $write("  TC4  SPI Master completes 128-bit transfer       ");
            if (tc4_done) begin $display("[PASS]  SCK/xfer=%0d", tc4_sck_count); pass_count++; end
            else begin $display("[FAIL]  SCK/xfer=%0d (expected 256)", tc4_sck_count); fail_count++; end

            $write("  TC5  Slave received correct 128-bit data         ");
            if (tc5_done) begin
                $display("[PASS]  W3=0x%08h W0=0x%08h", cap_rx_w3[0], cap_rx_w0[0]);
                pass_count++;
            end else begin $display("[FAIL]"); fail_count++; end

            $write("  TC6  DMA reads RX registers back                 ");
            if (tc6_done) begin $display("[PASS]"); pass_count++; end
            else begin $display("[FAIL]"); fail_count++; end

            $write("  TC7  All 6 physical transfers completed          ");
            if (tc7_done) begin $display("[PASS]  6/6"); pass_count++; end
            else begin $display("[FAIL]  %0d/6", rx_cap_idx); fail_count++; end

            $write("  TC8  All 5 real slave receives match TX data sent");
            if (tc8_done) begin $display("[PASS]  5/5 real match (round 5 is DMA's drain, not compared)"); pass_count++; end
            else begin $display("[FAIL]"); fail_count++; end

            $write("  TC9  SPI IRQ fired for each transfer             ");
            if (tc9_done) begin $display("[PASS]  6/6 IRQs"); pass_count++; end
            else begin $display("[FAIL]  %0d/6 IRQs", irq_fire_count); fail_count++; end

            $write("  TC10 CPU acknowledged interrupt (irq_ack_o)      ");
            if (tc10_done) begin
                $display("[PASS]  0/6 acks -- autonomous DMA, CPU never took the SPI-level interrupt");
                pass_count++;
            end else begin $display("[FAIL]  %0d/6 acks", irq_ack_count); fail_count++; end

            $write("  TC11 DMA wrote IRQ_CLR (0x1A100024) each round   ");
            if (tc11_done) begin $display("[PASS]  6/6 clears"); pass_count++; end
            else begin $display("[FAIL]  %0d/6 clears", spi_clr_count); fail_count++; end

            $write("  TC12 CPU idle gap between SPI transfers          ");
            begin
                integer gsum, gok;
                gsum = 0; gok = (gap_idx == 5);
                for (i = 0; i < 5; i++) gsum = gsum + gap_ns[i];
                tc12_done = gok;
                if (gok) begin
                    $display("[PASS]  avg=%0dns (gaps: %0d,%0d,%0d,%0d,%0d ns)",
                             gsum/5, gap_ns[0], gap_ns[1], gap_ns[2], gap_ns[3], gap_ns[4]);
                    pass_count++;
                end else begin $display("[FAIL]  only %0d/5 gaps captured", gap_idx); fail_count++; end
            end

            $write("  TC13 Exactly 6 physical transfers (no leftover job 2) ");
            if (irq_fire_count == 6) begin $display("[PASS]  6/6 -- single job only"); pass_count++; end
            else begin $display("[FAIL]  %0d physical transfers (8 means job 2 is still running)", irq_fire_count); fail_count++; end

            $write("  TC14 DMA-written RAM: 5 real, contiguous results ");
            if (tc14_done) begin $display("[PASS]  5/5 -- no placeholder, no missing slot"); pass_count++; end
            else begin $display("[FAIL]"); fail_count++; end

            $write("  TC15 DMA interrupt fires once per JOB             ");
            if (tc15_done && dma_irq_rises==1) begin $display("[PASS]  1 rise (6 physical transfers happened underneath it)"); pass_count++; end
            else begin $display("[FAIL]  %0d rises -- expected exactly 1", dma_irq_rises); fail_count++; end

            $write("  TC16 DMA interrupt held until acknowledged        ");
            if (tc16_done) begin
                $display("[PASS]  stayed high %0d ns, cleared only by the CPU's own write", dma_irq_ack_time - dma_irq_rise_time);
                pass_count++;
            end else begin $display("[FAIL]  falls=%0d ack_seen=%0d", dma_irq_falls, ack_seen); fail_count++; end

            $write("  TC17 CPU's own job: counted to 1000               ");
            if (tc17_done) begin $display("[PASS]  %0d", u_dut.u_data_ram.mem[128]); pass_count++; end
            else begin $display("[FAIL]  got %0d, expected %0d", u_dut.u_data_ram.mem[128], EXP_COUNTER); fail_count++; end

            $write("  TC18 CPU's job genuinely overlapped the DMA's job ");
            if (tc18_done) begin
                $display("[PASS]  CPU finished %0d ns before the DMA's job signalled done", dma_irq_rise_time - counter_write_time);
                pass_count++;
            end else begin $display("[FAIL]"); fail_count++; end

            $write("  TC19 CPU handled the interrupt only after its own job ");
            if (tc19_done) begin $display("[PASS]  own job finished first, interrupt handled after"); pass_count++; end
            else begin $display("[FAIL]"); fail_count++; end

            $write("  TC20 Final marker: whole sequence completed cleanly ");
            if (tc20_done) begin $display("[PASS]  RAM[0x00100204]=0xFF"); pass_count++; end
            else begin $display("[FAIL]  marker_seen=%0d mem[129]=0x%08h", marker_seen, u_dut.u_data_ram.mem[129]); fail_count++; end

            $display("");
            $display("  TX sent (MOSI) = Slave received:");
            $display("  [N]  TX_W3       TX_W2       TX_W1       TX_W0       OK?");
            for (i = 0; i < 6; i++)
                $display("  [%0d] 0x%08h  0x%08h  0x%08h  0x%08h  %s", i,
                          cap_tx_w3[i], cap_tx_w2[i], cap_tx_w1[i], cap_tx_w0[i],
                          (i == 5) ? "DRAIN (not checked)" :
                          ((cap_rx_w3[i]===cap_tx_w3[i] && cap_rx_w0[i]===cap_tx_w0[i]) ? "OK" : "MISMATCH"));

            $display("");
            $display("  ------------------------------------------------");
            if (pass_count == 20)
                $display("  RESULT : 20 / 20 PASSED -- ALL TESTS PASSED");
            else
                $display("  RESULT : %0d / 20 PASSED -- %0d FAILED", pass_count, fail_count);
            $display("  Sim time : %0t ns", $time);
            $display("  ================================================");
        end

        // Let every signal settle and actually appear in the waveform
        // dump before the simulator forcibly ends -- without this, a
        // signal that only becomes true in this same final block (like
        // tc12_done, right above) can complete correctly for the PASS/FAIL
        // log yet still be too close to $finish for some viewers to have
        // captured and rendered that last transition.
        repeat (50) @(posedge clk);

        $finish;
    end

endmodule
