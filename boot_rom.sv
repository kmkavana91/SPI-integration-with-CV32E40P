`timescale 1ns/1ps
// =============================================================================
// boot_rom.sv  — DOUBLE-BUFFERED VERSION, REBUILT WITHOUT COMPUTED ADDRESSES
// =============================================================================
// WHY THIS VERSION EXISTS: the previous version computed bank addresses at
// runtime (x17 = x2 + bank_offset, x18 = x2 + bank_offset) using ADD
// instructions and a toggled offset register. That version produced correct
// data for T0/T1 but corrupted data starting at T2 -- specifically on every
// transfer triggered INTO bank A. The exact mechanism was not conclusively
// isolated (the diagnostic waveform check was not available), so rather
// than patch one more thing on top of computed addressing, this version
// removes computed addresses ENTIRELY.
//
// NEW STRUCTURE: the ISR now branches once at the top on x15 (current bank)
// and runs one of two fully separate, straight-line paths -- one for "bank A
// just completed", one for "bank B just completed". Every load/store in
// both paths uses a FIXED immediate offset from x2, exactly like your
// original single-buffer ISR and prologue. No ADD-computed base register is
// used anywhere. This roughly doubles ISR code size but removes the entire
// class of risk the previous version had.
//
// WORD MAP:
//   word0-27   : setup, interrupt enable, bank/count init, prologue, main
//                wait loop -- BYTE-IDENTICAL to the previous version
//   word28-63  : padding
//   word64     : branch on x15 to select bank-A-path or bank-B-path
//   word65-88  : BANK-A-CURRENT path (bank A just completed; if more data
//                remains, triggers bank B; reads bank A's result)
//   word89-111 : BANK-B-CURRENT path (mirror image, bank A/B swapped)
//   word112-115: COMMON_TAIL -- set flag, force mepc, mret (shared by both)
//   word116-127: padding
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

    logic [31:0] rom [0:127];

    initial begin
        // === SETUP (word 0-5, unchanged) ===
        rom[ 0] = 32'h1A100137; // lui  x2,  0x1A100
        rom[ 1] = 32'h001001B7; // lui  x3,  0x100
        rom[ 2] = 32'h001005B7; // lui  x11, 0x100
        rom[ 3] = 32'h05058593; // addi x11, x11, 0x50
        rom[ 4] = 32'h00000213; // addi x4,  x0, 0      completed count
        rom[ 5] = 32'h00500293; // addi x5,  x0, 5      limit

        // === mtvec + interrupt enable (word 6-10, unchanged) ===
        rom[ 6] = 32'h10000393; // addi x7, x0, 0x100
        rom[ 7] = 32'h30539073; // csrrw x0, mtvec, x7
        rom[ 8] = 32'h00010337; // lui   x6, 0x10
        rom[ 9] = 32'h30432073; // csrrs x0, mie, x6
        rom[10] = 32'h30046073; // csrrsi x0, mstatus, 8

        // === bank/trigger bookkeeping init (word 11-12, unchanged) ===
        rom[11] = 32'h00000793; // addi x15, x0, 0      current bank = A
        rom[12] = 32'h00100993; // addi x19, x0, 1      1 transfer triggered so far

        // === PROLOGUE: trigger transfer 0 on bank A (word 13-21, unchanged) ===
        rom[13] = 32'h0001A303; // lw   x6,  0(x3)
        rom[14] = 32'h0041A383; // lw   x7,  4(x3)
        rom[15] = 32'h0081A403; // lw   x8,  8(x3)
        rom[16] = 32'h00C1A483; // lw   x9,  12(x3)
        rom[17] = 32'h00912623; // sw   x9,  0xC(x2)
        rom[18] = 32'h00812423; // sw   x8,  0x8(x2)
        rom[19] = 32'h00712223; // sw   x7,  0x4(x2)
        rom[20] = 32'h00612023; // sw   x6,  0x0(x2)   TRIGGER bank A
        rom[21] = 32'h01018193; // addi x3,  x3, 16

        // === MAIN WAIT LOOP (word 22-27, unchanged) ===
        rom[22] = 32'h00000513; // addi x10, x0, 0      clear flag
        rom[23] = 32'h10500073; // wfi
        rom[24] = 32'h00051463; // bne  x10, x0, +8
        rom[25] = 32'hFF9FF06F; // jal  x0,  -8
        rom[26] = 32'hFE5218E3; // bne x4, x5, -16      -> LOOP_TOP (word22)
        rom[27] = 32'h0000006F; // jal x0, 0             halt

        for (int i = 28; i < 64; i++) rom[i] = 32'h0000006F;

        // =====================================================================
        // ISR -- word64: branch on which bank just completed
        // =====================================================================
        // word64: bne x15,x0,+100 -> word89 (BANK_B_CURRENT path)
        //   (x15==0 falls through into the BANK_A_CURRENT path below)
        rom[64] = 32'h06079263;

        // ---------------------------------------------------------------
        // BANK_A_CURRENT path (word65-88): bank A just completed
        // ---------------------------------------------------------------
        // word65: bge x19,x5,+44 -> word76 (SKIP_A) if nothing left to send
        rom[65] = 32'h0259D663;

        // TRIGGER block: load next TX data, write it to BANK B (word66-75)
        rom[66] = 32'h0001A303; // lw x6,  0(x3)
        rom[67] = 32'h0041A383; // lw x7,  4(x3)
        rom[68] = 32'h0081A403; // lw x8,  8(x3)
        rom[69] = 32'h00C1A483; // lw x9,  12(x3)
        rom[70] = 32'h04912623; // sw x9, 0x4C(x2)  TX_W3 -> bank B
        rom[71] = 32'h04812423; // sw x8, 0x48(x2)  TX_W2 -> bank B
        rom[72] = 32'h04712223; // sw x7, 0x44(x2)  TX_W1 -> bank B
        rom[73] = 32'h04612023; // sw x6, 0x40(x2)  TX_W0 -> TRIGGER bank B
        rom[74] = 32'h01018193; // addi x3,  x3, 16
        rom[75] = 32'h00198993; // addi x19, x19, 1

        // SKIP_A = word76: read RX from BANK A (fixed addresses, same as
        // your original single-buffer ISR -- byte-identical reuse)
        rom[76] = 32'h01C12303; // lw x6, 0x1C(x2)  RX_W3 bank A
        rom[77] = 32'h01812383; // lw x7, 0x18(x2)  RX_W2 bank A
        rom[78] = 32'h01412403; // lw x8, 0x14(x2)  RX_W1 bank A
        rom[79] = 32'h01012483; // lw x9, 0x10(x2)  RX_W0 bank A
        rom[80] = 32'h0095A023; // sw x9,  0(x11)
        rom[81] = 32'h0085A223; // sw x8,  4(x11)
        rom[82] = 32'h0075A423; // sw x7,  8(x11)
        rom[83] = 32'h0065A623; // sw x6, 12(x11)
        rom[84] = 32'h01058593; // addi x11, x11, 16
        rom[85] = 32'h00120213; // addi x4,  x4, 1

        rom[86] = 32'h02012223; // sw x0, 0x24(x2)  IRQ_CLR
        rom[87] = 32'h04000793; // addi x15, x0, 0x40  next current bank = B
        // word88: jal x0,+96 -> word112 (COMMON_TAIL)
        rom[88] = 32'h0600006F;

        // ---------------------------------------------------------------
        // BANK_B_CURRENT path (word89-111): bank B just completed
        // (mirror image of the A path, A and B swapped)
        // ---------------------------------------------------------------
        // word89: bge x19,x5,+44 -> word100 (SKIP_B)
        rom[89] = 32'h0259D663;

        rom[90] = 32'h0001A303; // lw x6,  0(x3)
        rom[91] = 32'h0041A383; // lw x7,  4(x3)
        rom[92] = 32'h0081A403; // lw x8,  8(x3)
        rom[93] = 32'h00C1A483; // lw x9,  12(x3)
        rom[94] = 32'h00912623; // sw x9, 0x0C(x2)  TX_W3 -> bank A
        rom[95] = 32'h00812423; // sw x8, 0x08(x2)  TX_W2 -> bank A
        rom[96] = 32'h00712223; // sw x7, 0x04(x2)  TX_W1 -> bank A
        rom[97] = 32'h00612023; // sw x6, 0x00(x2)  TX_W0 -> TRIGGER bank A
        rom[98] = 32'h01018193; // addi x3,  x3, 16
        rom[99] = 32'h00198993; // addi x19, x19, 1

        // SKIP_B = word100: read RX from BANK B (fixed addresses)
        rom[100] = 32'h05C12303; // lw x6, 0x5C(x2)  RX_W3 bank B
        rom[101] = 32'h05812383; // lw x7, 0x58(x2)  RX_W2 bank B
        rom[102] = 32'h05412403; // lw x8, 0x54(x2)  RX_W1 bank B
        rom[103] = 32'h05012483; // lw x9, 0x50(x2)  RX_W0 bank B
        rom[104] = 32'h0095A023; // sw x9,  0(x11)
        rom[105] = 32'h0085A223; // sw x8,  4(x11)
        rom[106] = 32'h0075A423; // sw x7,  8(x11)
        rom[107] = 32'h0065A623; // sw x6, 12(x11)
        rom[108] = 32'h01058593; // addi x11, x11, 16
        rom[109] = 32'h00120213; // addi x4,  x4, 1

        rom[110] = 32'h02012223; // sw x0, 0x24(x2)  IRQ_CLR
        rom[111] = 32'h00000793; // addi x15, x0, 0     next current bank = A
        // (falls straight through into COMMON_TAIL, no jump needed)

        // ---------------------------------------------------------------
        // COMMON_TAIL (word112-115): shared by both paths
        
        // ---------------------------------------------------------------
        rom[112] = 32'h00100513; // addi x10, x0, 1      set software flag
        rom[113] = 32'h06000693; // addi x13, x0, 0x60   -> word24's address
        rom[114] = 32'h34169073; // csrrw x0, mepc, x13
        rom[115] = 32'h30200073; // mret

        for (int i = 116; i < 128; i++) rom[i] = 32'h0000006F;
    end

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
