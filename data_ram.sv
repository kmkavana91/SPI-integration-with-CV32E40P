`timescale 1ns/1ps
// =============================================================================
// data_ram.sv  — Pre-loaded with 5 different 128-bit TX values
// =============================================================================
// [FIXED] Your synthesis log has this line:
//   WARNING: [Synth 8-4767] Trying to implement RAM 'mem_reg' in registers.
//   Block RAM or DRAM implementation is not possible ...
//   Reason: RAM is sensitive to asynchronous reset signal.
// Xilinx's Block RAM primitives have no async-reset pin on the actual
// storage cells -- so ANY reset in the sensitivity list of the always_ff
// block that writes mem[] blocks BRAM inference entirely, even though the
// reset branch here never actually touched mem[] (it only reset rvalid_o
// and rdata_o). The result: all 256 words were being built out of roughly
// 8192 individual flip-flops instead of 1-2 dedicated 36Kb BRAM tiles --
// real resource waste, not a cosmetic warning.
//
// Fix: split into two always_ff blocks. mem[]'s write logic now lives in
// its own block with posedge-clk-only sensitivity (no reset at all, since
// it never needed one -- initial content comes from the initial block
// below, exactly as before). rvalid_o/rdata_o keep their async reset,
// since they're small control registers, not the memory array, so this
// costs nothing. Functionally identical to the original -- same trigger
// conditions, same values, only the reset sensitivity changed.
//
// TX DATA TABLE (addresses 0x00100000..0x0010004F, mem[0..19]):
//   Each 128-bit transfer uses 4 × 32-bit words.
//   Layout per transfer i:
//     mem[i*4+0] = TX_W0 (bits  31:0)   → written last to 0x1A100000 (TRIGGERS)
//     mem[i*4+1] = TX_W1 (bits  63:32)  → written to 0x1A100004
//     mem[i*4+2] = TX_W2 (bits  95:64)  → written to 0x1A100008
//     mem[i*4+3] = TX_W3 (bits 127:96)  → written first to 0x1A10000C
//
// RX RESULT AREA (addresses 0x00100050..0x0010009F, mem[20..39]):
//   Same layout: 4 words per transfer, W0..W3
//
// HOW TO CHANGE DATA VIA TCL (no file edit needed):
//   After launch_simulation, before run -all:
//   Example — change transfer 0 to all-zeros:
//     set_value {tb_cv32e40p_spi/u_dut/u_data_ram/mem[0]}  32'h00000000  (W0)
//     set_value {tb_cv32e40p_spi/u_dut/u_data_ram/mem[1]}  32'h00000000  (W1)
//     set_value {tb_cv32e40p_spi/u_dut/u_data_ram/mem[2]}  32'h00000000  (W2)
//     set_value {tb_cv32e40p_spi/u_dut/u_data_ram/mem[3]}  32'h00000000  (W3)
//   Example — change transfer 1:
//     set_value {tb_cv32e40p_spi/u_dut/u_data_ram/mem[4]}  32'h<W0>
//     set_value {tb_cv32e40p_spi/u_dut/u_data_ram/mem[5]}  32'h<W1>
//     set_value {tb_cv32e40p_spi/u_dut/u_data_ram/mem[6]}  32'h<W2>
//     set_value {tb_cv32e40p_spi/u_dut/u_data_ram/mem[7]}  32'h<W3>
//   Then: run -all
// =============================================================================

module data_ram (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        req_i,
    input  logic [31:0] addr_i,
    input  logic        we_i,
    input  logic [3:0]  be_i,
    input  logic [31:0] wdata_i,
    output logic        rvalid_o,
    output logic [31:0] rdata_o
);

    logic [31:0] mem [0:255];

    initial begin
        // Transfer 0: 128-bit = 0xCAFEF00D_DEADBEEF_AABBCCDD_11223344
        mem[0]  = 32'h11223344;   // TX_W0 bits[31:0]
        mem[1]  = 32'hAABBCCDD;   // TX_W1 bits[63:32]
        mem[2]  = 32'hDEADBEEF;   // TX_W2 bits[95:64]
        mem[3]  = 32'hCAFEF00D;   // TX_W3 bits[127:96] (sent first)

        // Transfer 1: 128-bit = 0x12345678_9ABCDEF0_FEDCBA98_01234567
        mem[4]  = 32'h01234567;   // TX_W0
        mem[5]  = 32'hFEDCBA98;   // TX_W1
        mem[6]  = 32'h9ABCDEF0;   // TX_W2
        mem[7]  = 32'h12345678;   // TX_W3

        // Transfer 2: 128-bit alternating = 0xAAAAAAAA_55555555_AAAAAAAA_55555555
        mem[8]  = 32'h55555555;   // TX_W0
        mem[9]  = 32'hAAAAAAAA;   // TX_W1
        mem[10] = 32'h55555555;   // TX_W2
        mem[11] = 32'hAAAAAAAA;   // TX_W3

        // Transfer 3: 128-bit byte-blocks = 0xFF00FF00_00FF00FF_FF00FF00_00FF00FF
        mem[12] = 32'h00FF00FF;   // TX_W0
        mem[13] = 32'hFF00FF00;   // TX_W1
        mem[14] = 32'h00FF00FF;   // TX_W2
        mem[15] = 32'hFF00FF00;   // TX_W3

        // Transfer 4: 128-bit nibble = 0x0F0F0F0F_F0F0F0F0_0F0F0F0F_F0F0F0F0
        mem[16] = 32'hF0F0F0F0;   // TX_W0
        mem[17] = 32'h0F0F0F0F;   // TX_W1
        mem[18] = 32'hF0F0F0F0;   // TX_W2
        mem[19] = 32'h0F0F0F0F;   // TX_W3

        // RX result area (mem[20..39]) — CPU writes here after each transfer
        for (int i = 20; i < 256; i++) mem[i] = 32'h0;
    end

    logic [7:0] word_addr;
    assign word_addr = addr_i[9:2];

    // [FIXED] mem[]'s own write logic -- posedge clk ONLY, no reset in the
    // sensitivity list, so Xilinx can map this to real Block RAM.
    always_ff @(posedge clk) begin
        if (req_i && we_i) begin
            if (be_i[0]) mem[word_addr][ 7: 0] <= wdata_i[ 7: 0];
            if (be_i[1]) mem[word_addr][15: 8] <= wdata_i[15: 8];
            if (be_i[2]) mem[word_addr][23:16] <= wdata_i[23:16];
            if (be_i[3]) mem[word_addr][31:24] <= wdata_i[31:24];
        end
    end

    // Control/output registers -- small, unaffected by BRAM inference,
    // fine to keep on async reset. Same trigger conditions as before:
    // rvalid_o follows req_i every cycle; rdata_o updates only on a
    // qualifying read (req_i && !we_i).
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rvalid_o <= 1'b0;
            rdata_o  <= 32'h0;
        end else begin
            rvalid_o <= req_i;
            if (req_i && !we_i)
                rdata_o <= mem[word_addr];
        end
    end

endmodule
