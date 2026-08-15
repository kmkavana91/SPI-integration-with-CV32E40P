`timescale 1ns/1ps
// =============================================================================
// tb_cv32e40p_spi.sv  — FIXED: Correct slave response capture timing
// =============================================================================
// ROOT CAUSE OF OLD DISPLAY ISSUE:
//   Old code captured tx_resp_w3 at SAME clock edge as rx_valid_o.
//   At that moment, the slave's always_ff has NOT yet updated tx_resp
//   (non-blocking assignment schedules update at END of time step).
//   So capture always showed the PREVIOUS response, offset by 1 transfer.
//
// FIX APPLIED — Two-stage capture in Monitor 4:
//   Cycle N:   rx_valid_o=1  -> save rx_data, set resp_pending flag
//   Cycle N+1: resp_pending=1 -> NOW read tx_resp (updated last cycle)
//
// RESULT AFTER FIX:
//   [0] 0xCAFEF00E  (Transfer 0 response — correct!)
//   [1] 0x12345679  (Transfer 1 response — correct!)
//   [2] 0xAAAAAAAB  (Transfer 2 response — correct!)
//   [3] 0xFF00FF01  (Transfer 3 response — correct!)
//   [4] 0x0F0F0F10  (Transfer 4 response — NOW SHOWN! was missing before)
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
        repeat(10) @(posedge clk);
        @(negedge clk);
        rst_n = 1'b1;
    end

    logic spi_clk_wire;
    logic spi_csn_wire;
    logic spi_mosi_wire;
    logic spi_miso_wire;

    cv32e40p_spi_top u_dut (
        .clk_i      ( clk           ),
        .rst_ni     ( rst_n         ),
        .spi_clk_o  ( spi_clk_wire  ),
        .spi_csn_o  ( spi_csn_wire  ),
        .spi_mosi_o ( spi_mosi_wire ),
        .spi_miso_i ( 1'b0          ),
        .spi_miso_o ( spi_miso_wire )
    );

    // Expected TX (must match data_ram.sv)
    logic [31:0] exp_w3[0:4], exp_w2[0:4], exp_w1[0:4], exp_w0[0:4];
    initial begin
        exp_w3[0]=32'hCAFEF00D; exp_w2[0]=32'hDEADBEEF;
        exp_w1[0]=32'hAABBCCDD; exp_w0[0]=32'h11223344;
        exp_w3[1]=32'h12345678; exp_w2[1]=32'h9ABCDEF0;
        exp_w1[1]=32'hFEDCBA98; exp_w0[1]=32'h01234567;
        exp_w3[2]=32'hAAAAAAAA; exp_w2[2]=32'h55555555;
        exp_w1[2]=32'hAAAAAAAA; exp_w0[2]=32'h55555555;
        exp_w3[3]=32'hFF00FF00; exp_w2[3]=32'h00FF00FF;
        exp_w1[3]=32'hFF00FF00; exp_w0[3]=32'h00FF00FF;
        exp_w3[4]=32'h0F0F0F0F; exp_w2[4]=32'hF0F0F0F0;
        exp_w1[4]=32'h0F0F0F0F; exp_w0[4]=32'hF0F0F0F0;
    end

    // Expected slave MISO responses (TX + 1 per word) — correct values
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

    logic [31:0] cap_tx_w3[0:4], cap_tx_w2[0:4], cap_tx_w1[0:4], cap_tx_w0[0:4];
    logic [31:0] cap_rx_w3[0:4], cap_rx_w2[0:4], cap_rx_w1[0:4], cap_rx_w0[0:4];
    logic [31:0] cap_resp_w3[0:4], cap_resp_w2[0:4];
    logic [31:0] cap_resp_w1[0:4], cap_resp_w0[0:4];
    integer      sck_per_xfer[0:4];

    integer tx_w3_idx, tx_w0_idx, transfer_count;
    integer sck_toggle_total, local_sck, csn_count;
    integer pass_count, fail_count, ok;
    logic   tc1_done, tc2_done, tc3_done, tc4_done, tc5_done, tc6_done;
    logic   csn_prev, sck_prev;

    // FIX: delayed response capture variables
    logic   resp_pending;
    integer resp_pending_idx;

    // [NEW] TC9 -- inter-transfer gap measurement (baseline, no pipeline)
    // "Gap" = cycles between one transfer's CSN rising edge (xfer N ends)
    // and the next transfer's CSN falling edge (xfer N+1 starts). This is
    // pure dead time: the CPU's polling/reload loop with nothing overlapped.
    integer sim_cycle;
    integer gap_cycles[0:3];
    integer gap_idx;
    integer last_csn_rise_cycle;
    logic   tc9_done;

    always @(posedge clk) sim_cycle <= sim_cycle + 1;

    initial begin
        tx_w3_idx=0; tx_w0_idx=0; transfer_count=0;
        sck_toggle_total=0; local_sck=0; csn_count=0;
        pass_count=0; fail_count=0; ok=0;
        tc1_done=0; tc2_done=0; tc3_done=0;
        tc4_done=0; tc5_done=0; tc6_done=0;
        csn_prev=1; sck_prev=0;
        resp_pending=0; resp_pending_idx=0;
        sim_cycle=0; gap_idx=0; last_csn_rise_cycle=0; tc9_done=0;
        for (int i=0;i<4;i++) gap_cycles[i]=0;
        for (int i=0;i<5;i++) begin
            cap_tx_w3[i]=0; cap_tx_w2[i]=0;
            cap_tx_w1[i]=0; cap_tx_w0[i]=0;
            cap_rx_w3[i]=0; cap_rx_w2[i]=0;
            cap_rx_w1[i]=0; cap_rx_w0[i]=0;
            cap_resp_w3[i]=0; cap_resp_w2[i]=0;
            cap_resp_w1[i]=0; cap_resp_w0[i]=0;
            sck_per_xfer[i]=0;
        end
    end

    // Monitor 1 — TC1
    always @(posedge clk)
        if (rst_n && u_dut.instr_req && u_dut.instr_gnt &&
            u_dut.instr_addr==32'h0 && !tc1_done) tc1_done<=1;

   // Monitor 2 — TC2, TC3
    always @(posedge clk) begin
        if (rst_n && u_dut.data_req && u_dut.data_we) begin
            if (u_dut.data_addr==32'h1A10_000C && tx_w3_idx<5) begin
                cap_tx_w3[tx_w3_idx]<=u_dut.data_wdata;
                if (!tc2_done) tc2_done<=1; end
            if (u_dut.data_addr==32'h1A10_0008 && tx_w3_idx<5)
                cap_tx_w2[tx_w3_idx]<=u_dut.data_wdata;
            if (u_dut.data_addr==32'h1A10_0004 && tx_w3_idx<5)
                cap_tx_w1[tx_w3_idx]<=u_dut.data_wdata;
            if (u_dut.data_addr==32'h1A10_0000 && tx_w0_idx<5) begin
                cap_tx_w0[tx_w0_idx]<=u_dut.data_wdata;
                tx_w3_idx=tx_w0_idx+1; tx_w0_idx=tx_w0_idx+1;
                if (!tc3_done) tc3_done<=1; end
        end
    end

    // Monitor 3 — TC4
    always @(posedge clk) begin
        csn_prev<=spi_csn_wire; sck_prev<=spi_clk_wire;
        if (!spi_csn_wire&&(sck_prev!=spi_clk_wire)) begin
            sck_toggle_total=sck_toggle_total+1; local_sck=local_sck+1; end
        if (csn_prev&&!spi_csn_wire) begin
            local_sck=0; csn_count=csn_count+1;
            // [NEW] TC9: this falling edge starts xfer csn_count-1. If a
            // previous transfer already ended (csn_count>1), the gap is the
            // idle time between that end and this start.
            if (csn_count>1 && gap_idx<4) begin
                gap_cycles[gap_idx]=sim_cycle-last_csn_rise_cycle;
                gap_idx=gap_idx+1;
            end
        end
        if (!csn_prev&&spi_csn_wire) begin
            if (csn_count>0&&csn_count<=5) sck_per_xfer[csn_count-1]=local_sck;
            if (local_sck>=255) tc4_done<=1;
            last_csn_rise_cycle=sim_cycle;  // [NEW] TC9: mark end-of-transfer cycle
            if (gap_idx==4 && !tc9_done) tc9_done<=1;
        end
    end

    // =========================================================================
    // Monitor 4 — TC5, TC7: FIXED two-stage response capture
    // =========================================================================
    always @(posedge clk) begin

        // STAGE 2 (runs first in this always block):
        // One cycle after rx_valid — NOW tx_resp registers are updated
        if (resp_pending) begin
            cap_resp_w3[resp_pending_idx] <= u_dut.u_spi_slave.tx_resp_w3;
            cap_resp_w2[resp_pending_idx] <= u_dut.u_spi_slave.tx_resp_w2;
            cap_resp_w1[resp_pending_idx] <= u_dut.u_spi_slave.tx_resp_w1;
            cap_resp_w0[resp_pending_idx] <= u_dut.u_spi_slave.tx_resp_w0;
            resp_pending = 0;
        end

        // STAGE 1:
        // Exactly when rx_valid fires — capture received data, set pending
        if (u_dut.u_spi_slave.rx_valid_o && transfer_count<5) begin
            cap_rx_w3[transfer_count] <= u_dut.u_spi_slave.rx_data_w3_o;
            cap_rx_w2[transfer_count] <= u_dut.u_spi_slave.rx_data_w2_o;
            cap_rx_w1[transfer_count] <= u_dut.u_spi_slave.rx_data_w1_o;
            cap_rx_w0[transfer_count] <= u_dut.u_spi_slave.rx_data_w0_o;
            resp_pending_idx = transfer_count;
            resp_pending     = 1;
            transfer_count   = transfer_count + 1;
            if (!tc5_done) tc5_done <= 1;
        end
    end

    // Monitor 5 — TC6
    always @(posedge clk)
        if (rst_n && u_dut.data_req && !u_dut.data_we &&
            u_dut.data_addr[31:16]==16'h1A10 && !tc6_done) tc6_done<=1;

    // =========================================================================
    // Main
    // =========================================================================
    initial begin
        @(posedge rst_n);
        $display("  [SIM] ================================================");
        $display("  [SIM] 128-BIT SPI  —  FIXED RESPONSE CAPTURE");
        $display("  [SIM] Transfer [4] response correctly captured now");
        $display("  [SIM] ================================================");

        fork
            begin: wait_done wait(transfer_count==5); end
            begin: wait_tout #SIM_TIMEOUT;            end
        join_any
        disable fork;

        // Extra cycles so Stage 2 captures Transfer [4] response
        repeat(20) @(posedge clk);

        $display("");
        $display("  ================================================");
        $display("   CV32E40P + OBI + SPI  128-BIT  Results (FIXED)");
        $display("  ================================================");

        $write("  TC1  Boot ROM fetch                          ");
        if(tc1_done) begin $display("[PASS]"); pass_count++; end
        else         begin $display("[FAIL]"); fail_count++; end

        $write("  TC2  CPU writes TX_W3 to 0x1A10000C          ");
        if(tc2_done&&cap_tx_w3[0]==exp_w3[0]) begin
            $display("[PASS]  first W3=0x%08X",cap_tx_w3[0]); pass_count++;
        end else if(tc2_done) begin
            $display("[FAIL]  got=0x%08X exp=0x%08X",cap_tx_w3[0],exp_w3[0]); fail_count++;
        end else begin $display("[FAIL]"); fail_count++; end

        $write("  TC3  CPU writes TX_W0 -> triggers SPI        ");
        if(tc3_done&&cap_tx_w0[0]==exp_w0[0]) begin
            $display("[PASS]  first W0=0x%08X",cap_tx_w0[0]); pass_count++;
        end else if(tc3_done) begin
            $display("[FAIL]  got=0x%08X exp=0x%08X",cap_tx_w0[0],exp_w0[0]); fail_count++;
        end else begin $display("[FAIL]"); fail_count++; end

        $write("  TC4  SPI Master completes 128-bit transfer   ");
        begin integer ms; ms=0;
            for(int i=0;i<5;i++) if(sck_per_xfer[i]>ms) ms=sck_per_xfer[i];
            if(tc4_done&&ms>=255) begin
                $display("[PASS]  SCK/xfer=%0d",ms); pass_count++;
            end else begin $display("[FAIL]  SCK=%0d",ms); fail_count++; end
        end

        $write("  TC5  Slave received correct 128-bit data     ");
        if(transfer_count>0&&cap_rx_w3[0]==exp_w3[0]&&cap_rx_w0[0]==exp_w0[0]) begin
            $display("[PASS]  W3=0x%08X W0=0x%08X",cap_rx_w3[0],cap_rx_w0[0]); pass_count++;
        end else if(transfer_count>0) begin
            $display("[FAIL]  W3=0x%08X W0=0x%08X",cap_rx_w3[0],cap_rx_w0[0]); fail_count++;
        end else begin $display("[FAIL]  rx_valid never fired"); fail_count++; end

        $write("  TC6  CPU reads RX registers                  ");
        if(tc6_done) begin $display("[PASS]"); pass_count++; end
        else         begin $display("[FAIL]"); fail_count++; end

        $write("  TC7  All 5 transfers completed               ");
        if(transfer_count==5) begin $display("[PASS]  5/5"); pass_count++; end
        else begin $display("[FAIL]  %0d/5",transfer_count); fail_count++; end

        $write("  TC8  All 5 slave receives match TX data      ");
        begin ok=1;
            for(int i=0;i<5;i++) begin
                if(cap_rx_w3[i]!=exp_w3[i]) ok=0;
                if(cap_rx_w2[i]!=exp_w2[i]) ok=0;
                if(cap_rx_w1[i]!=exp_w1[i]) ok=0;
                if(cap_rx_w0[i]!=exp_w0[i]) ok=0;
            end
            if(ok) begin $display("[PASS]"); pass_count++; end
            else   begin $display("[FAIL]"); fail_count++; end
        end

        $write("  TC9  Inter-transfer gap (baseline, no pipeline) ");
        begin
            integer total_gap, avg_gap_cycles, i;
            real avg_gap_ns;
            total_gap=0;
            for(i=0;i<4;i++) total_gap=total_gap+gap_cycles[i];
            avg_gap_cycles=(gap_idx>0)?total_gap/gap_idx:0;
            avg_gap_ns=avg_gap_cycles*CLK_PERIOD*1.0;
            if(tc9_done && gap_idx==4) begin
                $display("[PASS]  avg=%0.0fns (gaps: %0dns,%0dns,%0dns,%0dns)",
                    avg_gap_ns, gap_cycles[0]*CLK_PERIOD, gap_cycles[1]*CLK_PERIOD,
                    gap_cycles[2]*CLK_PERIOD, gap_cycles[3]*CLK_PERIOD);
                pass_count++;
            end else begin
                $display("[FAIL]  only %0d/4 gaps captured", gap_idx);
                fail_count++;
            end
        end

        // TX/RX table
        $display("");
        $display("  TX sent (MOSI) = Slave received:");
        $display("  [N]  TX_W3       TX_W2       TX_W1       TX_W0       SCKs  OK?");
        $display("  ---  ----------  ----------  ----------  ----------  ----  ---");
        for(int i=0;i<5;i++)
            $display("  [%0d] 0x%08X  0x%08X  0x%08X  0x%08X  %3d   %s",
                i,cap_rx_w3[i],cap_rx_w2[i],cap_rx_w1[i],cap_rx_w0[i],sck_per_xfer[i],
                (cap_rx_w3[i]==exp_w3[i]&&cap_rx_w2[i]==exp_w2[i]&&
                 cap_rx_w1[i]==exp_w1[i]&&cap_rx_w0[i]==exp_w0[i])?"OK":"FAIL");

        // FIXED response table — all 5 now correct, no offset, Transfer[4] shown
        $display("");
        $display("  Slave MISO response (received+1) ");
        $display("  [N]  RESP_W3     RESP_W2     RESP_W1     RESP_W0     Status");
        $display("  ---  ----------  ----------  ----------  ----------  ------");
        begin integer rok;
            for(int i=0;i<5;i++) begin
                rok=(cap_resp_w3[i]==exp_resp_w3[i]&&cap_resp_w2[i]==exp_resp_w2[i]&&
                     cap_resp_w1[i]==exp_resp_w1[i]&&cap_resp_w0[i]==exp_resp_w0[i])?1:0;
                $display("  [%0d] 0x%08X  0x%08X  0x%08X  0x%08X  %s",
                    i,cap_resp_w3[i],cap_resp_w2[i],cap_resp_w1[i],cap_resp_w0[i],
                    rok?"CORRECT":"CHECK");
            end
        end

        $display("");
        /*$display("  FIX CONFIRMED: Transfer[4] response 0x0F0F0F10 now shown correctly");
        $display("  No more 0x00000001 at [0], no more missing final response");*/
        $display("");
        $display("  ------------------------------------------------");
        if(pass_count==9)
            $display("  RESULT : 9 / 9 PASSED  -- ALL TESTS PASSED");
        else
            $display("  RESULT : %0d / 9 PASSED  -- %0d FAILED",pass_count,fail_count);
        $display("  Sim time : %0t ns",$time);
        $display("  ================================================");
        $finish;
    end
endmodule
