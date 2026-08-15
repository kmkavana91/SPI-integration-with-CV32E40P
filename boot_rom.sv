`timescale 1ns/1ps
// =============================================================================
// boot_rom.sv  — 5 × 128-BIT SPI TRANSFERS, TX DATA FROM DATA RAM
// =============================================================================
// The CPU loads TX data from data_ram (address 0x00100000).
// This allows you to change TX data via TCL console without editing any code.
//
// PROGRAM FLOW:
//   SETUP:  x2=SPI bridge(0x1A100000), x3=TX table(0x00100000)
//           x11=RX result area(0x00100050), x4=counter, x5=5
//
//   LOOP (5 iterations):
//     Load TX: lw x6,0(x3)=W0, lw x7,4(x3)=W1, lw x8,8(x3)=W2, lw x9,12(x3)=W3
//     Send:    sw x9,0xC(x2)=W3, sw x8,8(x2)=W2, sw x7,4(x2)=W1, sw x6,0(x2)=W0→TRIGGER
//     Poll:    lw x12,0x20(x2) → andi → bne
//     Readback: lw x6-x9 from bridge RX registers
//     Store:   sw x9-x6 to result area
//     Advance: x3+=16, x11+=16, x4++, bne back
//
//   DONE: jal x0,0 (infinite loop)
//
// HOW TO CHANGE DATA via TCL:
//   set_value {tb_cv32e40p_spi/u_dut/u_data_ram/mem[0]}  32'h<W0_for_xfer0>
//   set_value {tb_cv32e40p_spi/u_dut/u_data_ram/mem[1]}  32'h<W1_for_xfer0>
//   set_value {tb_cv32e40p_spi/u_dut/u_data_ram/mem[2]}  32'h<W2_for_xfer0>
//   set_value {tb_cv32e40p_spi/u_dut/u_data_ram/mem[3]}  32'h<W3_for_xfer0>
//   (mem[4..7] for xfer1, mem[8..11] for xfer2, mem[12..15] for xfer3, mem[16..19] for xfer4)
//   run -all
// =============================================================================

module boot_rom (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        instr_req_i,
    input  logic [31:0] instr_addr_i,
    output logic        instr_gnt_o,
    output logic        instr_rvalid_o,
    output logic [31:0] instr_rdata_o
);

    logic [31:0] rom [0:127];   // 128 words = 512 bytes

    initial begin
        // === SETUP ===
        rom[ 0] = 32'h1A100137; // lui  x2,  0x1A100     x2=0x1A100000 (SPI bridge)
        rom[ 1] = 32'h001001B7; // lui  x3,  0x100       x3=0x00100000 (TX data table)
        rom[ 2] = 32'h001005B7; // lui  x11, 0x100       x11=0x00100000
        rom[ 3] = 32'h05058593; // addi x11, x11, 0x50   x11=0x00100050 (RX results)
        rom[ 4] = 32'h00000213; // addi x4,  x0, 0       x4=0 (counter)
        rom[ 5] = 32'h00500293; // addi x5,  x0, 5       x5=5 (limit)

        // === LOOP BODY (starts at rom[6], addr 0x18) ===

        // Load 4 TX words from data RAM
        rom[ 6] = 32'h0001A303; // lw   x6,  0(x3)       TX_W0 = bits[31:0]
        rom[ 7] = 32'h0041A383; // lw   x7,  4(x3)       TX_W1 = bits[63:32]
        rom[ 8] = 32'h0081A403; // lw   x8,  8(x3)       TX_W2 = bits[95:64]
        rom[ 9] = 32'h00C1A483; // lw   x9,  12(x3)      TX_W3 = bits[127:96]

        // Write to SPI bridge (W3 first=MSB, W0 last=triggers transfer)
        rom[10] = 32'h00912623; // sw   x9,  0xC(x2)     TX_W3 to 0x1A10000C
        rom[11] = 32'h00812423; // sw   x8,  0x8(x2)     TX_W2 to 0x1A100008
        rom[12] = 32'h00712223; // sw   x7,  0x4(x2)     TX_W1 to 0x1A100004
        rom[13] = 32'h00612023; // sw   x6,  0x0(x2)     TX_W0 to 0x1A100000 TRIGGERS!

        // Poll STATUS register at 0x1A100020
        rom[14] = 32'h02012603; // lw   x12, 0x20(x2)    read STATUS
        rom[15] = 32'h00167613; // andi x12, x12, 1      busy bit
        rom[16] = 32'hFE061CE3; // bne  x12, x0, -8     poll if busy

        // Read RX from bridge (W3=highest received, W0=lowest)
        rom[17] = 32'h01C12303; // lw   x6,  0x1C(x2)   read RX_W3
        rom[18] = 32'h01812383; // lw   x7,  0x18(x2)   read RX_W2
        rom[19] = 32'h01412403; // lw   x8,  0x14(x2)   read RX_W1
        rom[20] = 32'h01012483; // lw   x9,  0x10(x2)   read RX_W0

        // Store RX results to data RAM result area
        rom[21] = 32'h0095A023; // sw   x9,   0(x11)    store RX_W0
        rom[22] = 32'h0085A223; // sw   x8,   4(x11)    store RX_W1
        rom[23] = 32'h0075A423; // sw   x7,   8(x11)    store RX_W2
        rom[24] = 32'h0065A623; // sw   x6,  12(x11)    store RX_W3

        // Advance pointers and loop
        rom[25] = 32'h01018193; // addi x3,  x3, 16     TX pointer += 16 (4 words)
        rom[26] = 32'h01058593; // addi x11, x11, 16    RX pointer += 16
        rom[27] = 32'h00120213; // addi x4,  x4, 1      counter++
        rom[28] = 32'hFA5214E3; // bne  x4,  x5, -88   loop back to rom[6]

        // === DONE ===
        rom[29] = 32'h0000006F; // jal  x0,  0           infinite loop

        // Safety fallback
        for (int i = 30; i < 128; i++) rom[i] = 32'h0000006F;
    end

    // 7-bit word address for 128-word ROM
    logic [6:0] word_addr;
    assign word_addr   = instr_addr_i[8:2];
    assign instr_gnt_o = instr_req_i;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            instr_rvalid_o <= 1'b0;
            instr_rdata_o  <= 32'h0000006F;
        end else begin
            instr_rvalid_o <= instr_req_i;
            if (instr_req_i)
                instr_rdata_o <= rom[word_addr];
        end
    end

endmodule
