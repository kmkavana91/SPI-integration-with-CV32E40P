`timescale 1ns/1ps
// =============================================================================
// bus_arbiter.sv  — DMA Step 1: CPU-priority bus arbiter
// =============================================================================
// Sits between (CPU, DMA) and the EXISTING address-decode logic in
// cv32e40p_spi_top.sv. Nothing downstream of this file changes -- the
// arbiter's shared_* outputs plug in exactly where u_cpu's data_* signals
// used to connect directly to sel_bridge/sel_ram.
//
// POLICY: CPU always wins if both request in the same cycle. Once a
// transaction is granted, the arbiter holds onto who it belongs to
// (last_grant) until that transaction's rvalid actually arrives -- this is
// what correctly routes a next-cycle response back to the right master
// even if the other master starts asking for the bus in the meantime.
//
// TIMING MATCHES YOUR EXISTING BUS EXACTLY:
//   - grant is combinational, same cycle as the request (mirrors how
//     data_gnt is computed combinationally from sel_bridge/sel_ram today)
//   - response (rvalid/rdata) can arrive later (data_ram.sv is 1 cycle
//     later; the bridge may differ) -- last_grant tracks this correctly
//     regardless of how many cycles the response takes
//
// THIS FILE IS ELECTRICALLY INERT ON ITS OWN: with dma_req_i permanently
// tied to 0 (until spi_dma.sv exists), current_master is always CPU, and
// the whole design behaves byte-for-byte identical to today. That's the
// first checkpoint -- confirm 12/12 still holds with this file wired in
// but DMA not yet using it.
// =============================================================================

module bus_arbiter (
    input  logic        clk,
    input  logic        rst_n,

    // Master 0: CPU
    input  logic        cpu_req_i,
    input  logic [31:0] cpu_addr_i,
    input  logic        cpu_we_i,
    input  logic [3:0]  cpu_be_i,
    input  logic [31:0] cpu_wdata_i,
    output logic        cpu_gnt_o,
    output logic        cpu_rvalid_o,
    output logic [31:0] cpu_rdata_o,

    // Master 1: DMA
    input  logic        dma_req_i,
    input  logic [31:0] dma_addr_i,
    input  logic        dma_we_i,
    input  logic [3:0]  dma_be_i,
    input  logic [31:0] dma_wdata_i,
    output logic        dma_gnt_o,
    output logic        dma_rvalid_o,
    output logic [31:0] dma_rdata_o,

    // Shared side -- feeds the existing sel_bridge/sel_ram decode logic
    output logic        shared_req_o,
    output logic [31:0] shared_addr_o,
    output logic        shared_we_o,
    output logic [3:0]  shared_be_o,
    output logic [31:0] shared_wdata_o,
    input  logic        shared_gnt_i,
    input  logic        shared_rvalid_i,
    input  logic [31:0] shared_rdata_i
);

    logic bus_busy;
    logic last_grant;   // 0 = CPU, 1 = DMA -- who the outstanding transaction belongs to

    wire new_grant      = cpu_req_i ? 1'b0 : 1'b1;      // CPU priority when the bus is free
    wire current_master = bus_busy ? last_grant : new_grant;

    assign shared_req_o   = current_master ? dma_req_i   : cpu_req_i;
    assign shared_addr_o  = current_master ? dma_addr_i  : cpu_addr_i;
    assign shared_we_o    = shared_req_o ?(current_master ? dma_we_i : cpu_we_i) : 1'b0;
    assign shared_be_o    = current_master ? dma_be_i    : cpu_be_i;
    assign shared_wdata_o = current_master ? dma_wdata_i : cpu_wdata_i;

    assign cpu_gnt_o = (current_master == 1'b0) ? shared_gnt_i : 1'b0;
    assign dma_gnt_o = (current_master == 1'b1) ? shared_gnt_i : 1'b0;

    assign cpu_rvalid_o = shared_rvalid_i && (last_grant == 1'b0);
    assign dma_rvalid_o = shared_rvalid_i && (last_grant == 1'b1);
    assign cpu_rdata_o  = shared_rdata_i;
    assign dma_rdata_o  = shared_rdata_i;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            bus_busy   <= 1'b0;
            last_grant <= 1'b0;
        end else begin
            if (!bus_busy) begin
                if (shared_req_o && shared_gnt_i) begin
                    // Granted this cycle -- latch who, hold until its rvalid
                    // arrives so a new request from the other master can't
                    // steal the response.
                    last_grant <= current_master;
                    bus_busy   <= 1'b1;
                end
            end else if (shared_rvalid_i) begin
                bus_busy <= 1'b0;
            end
        end
    end

endmodule
