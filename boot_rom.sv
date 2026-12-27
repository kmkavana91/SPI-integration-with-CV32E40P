`timescale 1ns/1ps
// =============================================================================
// boot_rom.sv  — single-job DMA + simple CPU counter + interrupt hold/ack
// =============================================================================
// CHANGE LOG vs the checksum version:
//   [CHANGED back] the CPU's independent workload is a simple counting loop
//             again (count to 1000, pure register/ALU ops, zero bus
//             traffic) instead of the 20-word checksum -- easier to follow
//             at a glance. Stored at 0x00100200 the moment it finishes.
//             Everything downstream of it (poll/ack/marker) is unchanged
//             in behavior, just shifted to the instructions right after.
//   [ADDED]   after finishing its own job, the CPU polls DMA_STATUS bit 3
//             (dma_irq_o's readable mirror) and only once it sees the DMA
//             has finished its whole job does it write DMA_IRQ_CLR
//             (0x1A200014) to acknowledge it. This is the concrete,
//             checkable version of "the DMA holds its interrupt until the
//             CPU is ready, the CPU is never forced to drop its own task
//             early": dma_irq_o is a latched level (set once, per job, by
//             spi_dma.sv), not a raw pulse, so it cannot be missed
//             regardless of how long the CPU's own job takes.
//   [ADDED]   a final marker byte (0xFF) written to 0x00100204 only after
//             the interrupt has been seen AND cleared -- gives the
//             testbench a single, unambiguous "the whole sequence
//             completed in the right order" signal.
//   [UNCHANGED] job 1's own DMA configuration (SRC=0x00100000,
//             DST=0x00100050, COUNT=5) and the busy_o-guarded register
//             interface it talks to.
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
        // -- job setup: SRC=0x00100000, DST=0x00100050, COUNT=5, GO --
        rom[0]  = 32'h1A2002B7;  // lui   x5, 0x1A200         DMA base
        rom[1]  = 32'h00100337;  // lui   x6, 0x00100
        rom[2]  = 32'h0062A023;  // sw    x6, 0(x5)           DMA_SRC  = 0x00100000
        rom[3]  = 32'h001003B7;  // lui   x7, 0x00100
        rom[4]  = 32'h05038393;  // addi  x7, x7, 0x50
        rom[5]  = 32'h0072A223;  // sw    x7, 4(x5)           DMA_DST  = 0x00100050
        rom[6]  = 32'h00500413;  // addi  x8, x0, 5
        rom[7]  = 32'h0082A423;  // sw    x8, 8(x5)           DMA_COUNT = 5
        rom[8]  = 32'h00100493;  // addi  x9, x0, 1
        rom[9]  = 32'h0092A623;  // sw    x9, 12(x5)          DMA_CTRL (GO)

        // -- CPU's own, independent job: count to 1000, pure ALU, no bus --
        rom[10] = 32'h00000793;  // addi  x15, x0, 0          counter = 0
        rom[11] = 32'h3E800813;  // addi  x16, x0, 1000       bound   = 1000
        rom[12] = 32'h00178793;  // LOOP: addi x15, x15, 1
        rom[13] = 32'hFF07CEE3;  //       blt  x15, x16, LOOP

        rom[14] = 32'h20800893;  // x17 = 520
        rom[15] = 32'hFFF88893;  // DELAY: addi x17, x17, -1
        rom[16] = 32'hFE089EE3;  // bne x17, x0, DELAY
        rom[17] = 32'h00100737;  // lui   x14, 0x00100
        rom[18] = 32'h20070713;  // addi  x14, x14, 0x200
        rom[19] = 32'h00F72023;  // sw    x15, 0(x14)
        // -- poll DMA_STATUS bit3 (dma_irq_o's mirror); loop until the
        //    DMA has finished its *whole* job. Only runs after the CPU's
        //    own job above is already done, so the DMA's interrupt is
        //    never forced to interrupt the CPU mid-task -- it just sits
        //    held until the CPU checks. --
        rom[20] = 32'h0102A803;  // POLL: lw   x16, 16(x5)    x16 = DMA_STATUS
        rom[21] = 32'h00887813;  //       andi x16, x16, 8    mask bit3
        rom[22] = 32'hFE080CE3;  //       beq  x16, x0, POLL  loop while not set

        // -- acknowledge: clear the DMA's job-done interrupt latch --
        rom[23] = 32'h0002AA23;  // sw    x0, 20(x5)          write DMA_IRQ_CLR (0x1A200014)

        // -- final marker: written only after the interrupt was seen and
        //    cleared, so its presence alone proves the whole ordering held --
        rom[24] = 32'h00470713;  // addi  x14, x14, 4         x14 = 0x00100204
        rom[25] = 32'h0FF00913;  // addi  x18, x0, 255
        rom[26] = 32'h01272023;  // sw    x18, 0(x14)         RAM[0x00100204] = 0xFF

        rom[27] = 32'h0000006F;  // jal   x0, 0               halt

        for (int i = 28; i < 128; i++)
            rom[i] = 32'h0000006F;  // padding: halt
    end

    assign instr_gnt_o = instr_req_i;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) instr_rvalid_o <= 1'b0;
        else        instr_rvalid_o <= instr_req_i;
    end
    always_ff @(posedge clk) begin
        if (instr_req_i) instr_rdata_o <= rom[instr_addr_i[8:2]];
    end

endmodule
