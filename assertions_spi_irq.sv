`timescale 1ns/1ps
// =============================================================================
// assertions_spi_irq.sv  — ABV additions for the interrupt-driven pipeline
// =============================================================================
// Bind this to cv32e40p_spi_top. Written in the same immediate/concurrent SVA
// style as your existing 36-assertion suite, targeting Cadence Incisive 2010
// syntax (no $sampled, no let, no default clocking blocks with 'iff' chaining
// beyond disable iff — kept plain for tool compatibility).
//
// Hierarchical signals used (all exist inside cv32e40p_spi_top after the
// interrupt-driven edit):
//   spi_irq                       - top-level irq wire
//   irq_vector                    - 32-bit vector fed to u_cpu.irq_i
//   u_spi_master.busy             - transfer in progress
//   u_spi_master.irq_pending      - irq flag inside master
//   u_spi_master.state            - FSM state (IDLE/LOAD/CSN_LOW/TRANSFER/CSN_HIGH)
//   spi_reg_addr / spi_reg_we / spi_reg_req - CPU->bridge->master register bus
// =============================================================================

module assertions_spi_irq (
    input logic        clk_i,
    input logic        rst_ni,
    input logic         spi_irq,
    input logic [31:0]  irq_vector,
    input logic         m_busy,
    input logic         m_irq_pending,
    input logic [2:0]   m_state,
    input logic [7:0]   reg_addr,
    input logic         reg_we,
    input logic         reg_req,
    input logic         irq_ack_o
);

    localparam ST_CSN_HIGH = 3'd4;

    // -------------------------------------------------------------------
    // A1: spi_irq must equal irq_pending at all times (pure wiring check)
    // -------------------------------------------------------------------
    property p_irq_wire_match;
        @(posedge clk_i) disable iff (!rst_ni)
        (spi_irq == m_irq_pending);
    endproperty
    A1_irq_wire: assert property (p_irq_wire_match)
        else $error("[ASSERT FAIL] A1: spi_irq_o does not match master irq_pending");

    // -------------------------------------------------------------------
    // A2: irq_pending must assert the same cycle the FSM is in CSN_HIGH
    //     (i.e. the cycle busy drops and RX registers latch)
    // -------------------------------------------------------------------
    property p_irq_on_csn_high;
        @(posedge clk_i) disable iff (!rst_ni)
        (m_state == ST_CSN_HIGH) |=> m_irq_pending;
    endproperty
    A2_irq_timing: assert property (p_irq_on_csn_high)
        else $error("[ASSERT FAIL] A2: irq_pending did not assert after CSN_HIGH");

    // -------------------------------------------------------------------
    // A3: once irq_pending is set, it must stay set until IRQ_CLR (0x24)
    //     is written — it may never self-clear or be cleared by anything else
    // -------------------------------------------------------------------
    wire irq_clr_write = reg_req && reg_we && (reg_addr == 8'h24);

    property p_irq_holds_until_clear;
        @(posedge clk_i) disable iff (!rst_ni)
        (m_irq_pending && !irq_clr_write) |=> m_irq_pending;
    endproperty
    A3_irq_hold: assert property (p_irq_holds_until_clear)
        else $error("[ASSERT FAIL] A3: irq_pending cleared without an IRQ_CLR write");

    // -------------------------------------------------------------------
    // A4: writing IRQ_CLR must clear irq_pending on the next cycle
    // -------------------------------------------------------------------
    property p_irq_clear_works;
        @(posedge clk_i) disable iff (!rst_ni)
        irq_clr_write |=> !m_irq_pending;
    endproperty
    A4_irq_clear: assert property (p_irq_clear_works)
        else $error("[ASSERT FAIL] A4: IRQ_CLR write did not clear irq_pending");

    // -------------------------------------------------------------------
    // A5: no new transfer (TX_W0 write) may start while irq_pending is
    //     still asserted and unacknowledged — protects against the CPU
    //     racing ahead before servicing the previous interrupt
    // -------------------------------------------------------------------
    wire tx_w0_write = reg_req && reg_we && (reg_addr == 8'h00);

    property p_no_new_xfer_while_pending;
        @(posedge clk_i) disable iff (!rst_ni)
        (m_irq_pending && !irq_clr_write) |-> !tx_w0_write;
    endproperty
    A5_no_race: assert property (p_no_new_xfer_while_pending)
        else $error("[ASSERT FAIL] A5: New transfer triggered while previous IRQ still pending");

    // -------------------------------------------------------------------
    // A6: irq_vector bit 16 must exactly mirror spi_irq (fast IRQ line wiring)
    // -------------------------------------------------------------------
    property p_irq_vector_bit16;
        @(posedge clk_i) disable iff (!rst_ni)
        (irq_vector[16] == spi_irq);
    endproperty
    A6_irq_bit: assert property (p_irq_vector_bit16)
        else $error("[ASSERT FAIL] A6: irq_vector[16] does not mirror spi_irq");

    // -------------------------------------------------------------------
    // A7: CPU must acknowledge the interrupt within a bounded window after
    //     it is asserted (sanity bound for ISR latency — tune cycle count
    //     to your mtvec/ISR length once boot_rom.sv is updated)
    // -------------------------------------------------------------------
    property p_irq_ack_bounded;
        @(posedge clk_i) disable iff (!rst_ni)
        $rose(spi_irq) |-> ##[1:200] irq_ack_o;
    endproperty
    A7_ack_latency: assert property (p_irq_ack_bounded)
        else $error("[ASSERT FAIL] A7: CPU did not acknowledge IRQ within 200 cycles");

    // -------------------------------------------------------------------
    // Coverage: confirm the interrupt path actually fires and clears in sim
    // -------------------------------------------------------------------
    cover property (@(posedge clk_i) disable iff (!rst_ni) $rose(spi_irq));
    cover property (@(posedge clk_i) disable iff (!rst_ni) irq_clr_write);
    cover property (@(posedge clk_i) disable iff (!rst_ni) $rose(irq_ack_o));

endmodule

// =============================================================================
// Bind statement — add this line to your testbench (tb_cv32e40p_spi.sv) or a
// separate bind file compiled alongside it:
// =============================================================================
// bind cv32e40p_spi_top assertions_spi_irq u_assert_irq (
//     .clk_i      (clk_i),
//     .rst_ni     (rst_ni),
//     .spi_irq    (spi_irq),
//     .irq_vector (irq_vector),
//     .m_busy     (u_spi_master.busy),
//     .m_irq_pending(u_spi_master.irq_pending),
//     .m_state    (u_spi_master.state),
//     .reg_addr   (spi_reg_addr),
//     .reg_we     (spi_reg_we),
//     .reg_req    (spi_reg_req),
//     .irq_ack_o  (irq_ack_o)
// );
