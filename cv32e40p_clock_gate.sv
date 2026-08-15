// ============================================================
// FILE 1: cv32e40p_clock_gate.sv
// PURPOSE: FPGA replacement for the ASIC clock gate cell
//          that CV32E40P needs internally.
//          Original ASIC cell not available in Vivado.
//          This simple AND gate is the correct FPGA replacement.
//          Vivado automatically infers a BUFGCE from this.
// ============================================================

module cv32e40p_clock_gate (
    input  logic clk_i,
    input  logic en_i,
    input  logic scan_cg_en_i,
    output logic clk_o
);

    assign clk_o = clk_i & (en_i | scan_cg_en_i);

endmodule
