`timescale 1ns/1ps
// =============================================================================
// boot_rom.sv  — Method C: configure SRC/DST/COUNT, GO, then a SECOND job
// =============================================================================
// CPU writes 4 registers to start job 1 (source address, destination
// address, transfer count, GO) -- same values as the old fixed
// SRC_BASE/DST_BASE/COUNT (0x00100000 / 0x00100050 / 5). Once job 1's GO
// is written, the CPU polls spi_dma's STATUS register (0x1A200010, bit1
// = done) until job 1 finishes, then reconfigures spi_dma with a
// DIFFERENT source (transfer 4's own real source words, 0x00100040),
// destination (0x001000A0 / mem[40]), and count (1), and writes GO again
// -- this is the actual reusability proof TC15 checks: same hardware,
// a second, genuinely different job, no RTL change.
//
//   word0:  lui  x5, 0x1A200      DMA register base
//   word1:  lui  x6, 0x00100      )
//   word2:  sw   x6, 0(x5)        ) write DMA_SRC = 0x00100000
//   word3:  lui  x7, 0x00100      )
//   word4:  addi x7, x7, 0x50     )
//   word5:  sw   x7, 4(x5)        ) write DMA_DST = 0x00100050
//   word6:  addi x8, x0, 5        )
//   word7:  sw   x8, 8(x5)        ) write DMA_COUNT = 5
//   word8:  addi x9, x0, 1        )
//   word9:  sw   x9, 12(x5)       ) write DMA_CTRL (GO) -- job 1
//   word10: lw   x10, 16(x5)      ) POLL: read DMA_STATUS
//   word11: andi x10, x10, 2      ) isolate done bit
//   word12: beq  x10, x0, -8      ) -> POLL while not done
//   word13: lui  x11, 0x00100     )
//   word14: addi x11, x11, 0x40   ) x11 = 0x00100040 (job 2 source)
//   word15: sw   x11, 0(x5)       ) DMA_SRC = 0x00100040
//   word16: lui  x12, 0x00100     )
//   word17: addi x12, x12, 0xA0   ) x12 = 0x001000A0 (job 2 dest, mem[40])
//   word18: sw   x12, 4(x5)       ) DMA_DST = 0x001000A0
//   word19: addi x13, x0, 1       )
//   word20: sw   x13, 8(x5)       ) DMA_COUNT = 1
//   word21: addi x14, x0, 1       )
//   word22: sw   x14, 12(x5)      ) DMA_CTRL (GO) -- job 2
//   word23: jal  x0, 0            halt
//   word24-127: padding (unreachable, same halt idiom)
//
// All 24 real instructions were generated with the same validated RV32I
// encoder used throughout this project, re-verified this turn against
// known-good LUI/SW/ADDI encodings already confirmed from this project's
// real files before being trusted for the new instructions.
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
        rom[ 0] = 32'h1A2002B7; // lui x5, 0x1A200
        rom[ 1] = 32'h00100337; // lui x6, 0x00100
        rom[ 2] = 32'h0062A023; // sw  x6, 0(x5)      -- DMA_SRC = 0x00100000
        rom[ 3] = 32'h001003B7; // lui x7, 0x00100
        rom[ 4] = 32'h05038393; // addi x7, x7, 0x50
        rom[ 5] = 32'h0072A223; // sw  x7, 4(x5)      -- DMA_DST = 0x00100050
        rom[ 6] = 32'h00500413; // addi x8, x0, 5
        rom[ 7] = 32'h0082A423; // sw  x8, 8(x5)      -- DMA_COUNT = 5
        rom[ 8] = 32'h00100493; // addi x9, x0, 1
        rom[ 9] = 32'h0092A623; // sw   x9,  12(x5)     -- DMA_CTRL (GO) -- job 1
        // ---- [NEW] job 2: poll job 1 done, reconfigure, GO again ----
        rom[10] = 32'h0102A503; // lw   x10, 16(x5)     POLL: read DMA_STATUS
        rom[11] = 32'h00257513; // andi x10, x10, 2      isolate done bit
        rom[12] = 32'hFE050CE3; // beq  x10, x0, -8      -> POLL (word10)
        rom[13] = 32'h001005B7; // lui  x11, 0x00100
        rom[14] = 32'h04058593; // addi x11, x11, 0x40   x11 = 0x00100040 (transfer 4's real source words)
        rom[15] = 32'h00B2A023; // sw   x11, 0(x5)       DMA_SRC = 0x00100040
        rom[16] = 32'h00100637; // lui  x12, 0x00100
        rom[17] = 32'h0A060613; // addi x12, x12, 0xA0   x12 = 0x001000A0 (mem[40] -- new destination)
        rom[18] = 32'h00C2A223; // sw   x12, 4(x5)       DMA_DST = 0x001000A0
        rom[19] = 32'h00100693; // addi x13, x0, 1
        rom[20] = 32'h00D2A423; // sw   x13, 8(x5)       DMA_COUNT = 1
        rom[21] = 32'h00100713; // addi x14, x0, 1
        rom[22] = 32'h00E2A623; // sw   x14, 12(x5)      DMA_CTRL (GO) -- job 2
        rom[23] = 32'h0000006F; // jal  x0, 0            halt

        for (int i = 24; i < 128; i++) rom[i] = 32'h0000006F;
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
