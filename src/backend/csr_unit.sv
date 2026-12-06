`default_nettype none
// Head-serialized machine-mode CSR bank with direct register state for writable CSRs.
module csr_unit (
  // clock and control
  input  wire        clk_i, rst_i, cancel_i,
  // retirement
  input  wire [1:0]  retire_count_i,
  // request
  input  wire               request_valid_i,
  input  core_pkg::decoded_t decoded_i,
  input  wire [31:0]        source_i, pc_i,
  input  wire               trap_i,
  input  wire [3:0]         cause_i,
  input  wire [31:0]        trap_value_i,
  // response
  input  wire        response_ready_i,

  // handshake
  output wire        request_ready_o,
  output wire        response_valid_o,
  output wire        accept_o, retired_o, trap_accept_o,
  // result
  output wire        legal_o,
  output wire [31:0] value_o, next_pc_o
);

  import platform_pkg::*;
  import core_pkg::*;

  // ============================================================================
  // STATE
  // ============================================================================
  // Direct register storage avoids synthesizing FFs for read-only CSRs and constant fields.
  logic        mstatus_mie_q, mstatus_mpie_q, mcountinhibit_cy_q, mcountinhibit_ir_q;
  logic [31:2] mtvec_q, mepc_q;
  logic [31:0] mscratch_q, mcause_q, mtval_q;
  logic [63:0] mcycle_q, minstret_q;

  logic        pending_q, legal_q, trap_q, op_is_mret_q, csr_write_q;
  logic [11:0] csr_addr_q;
  logic [3:0]  trap_cause_q;
  logic [31:2] trap_pc_q;
  logic [31:0] value_q, next_pc_q, csr_wdata_q, trap_value_q;

  logic        found, ro_csr, write_query, legal, read_query;
  logic [31:0] operand, old_value, new_value, next_pc;

  wire prepare      = request_valid_i && request_ready_o;
  wire commit_state = accept_o && legal_q;
  wire [1:0] increment = retired_o ? 2'd1 : retire_count_i;
  wire [31:0] mstatus_val = CSR_MSTATUS_FIXED | {24'd0, mstatus_mpie_q, 3'd0, mstatus_mie_q, 3'd0};

  // ============================================================================
  // HANDSHAKE AND HELD RESPONSE VIEW
  // ============================================================================
  wire unused_decoded = ^{decoded_i.rs2, decoded_i.immediate, decoded_i.alternate, decoded_i.immediate_alu};

  assign request_ready_o  = !rst_i && !cancel_i && !pending_q;
  assign response_valid_o = !rst_i && !cancel_i && pending_q;
  assign accept_o         = response_valid_o && response_ready_i;
  assign retired_o        = commit_state && !trap_q;
  assign trap_accept_o    = commit_state && trap_q;
  assign legal_o          = response_valid_o && legal_q;
  assign value_o          = response_valid_o ? value_q : 32'd0;
  assign next_pc_o        = response_valid_o ? next_pc_q : 32'd0;

  // ============================================================================
  // HEAD-RESULT PREPARATION AND CSR READ MUX
  // ============================================================================
  always_comb begin
    found     = 1'b1;
    ro_csr    = 1'b0;
    old_value = 32'd0;
    case (decoded_i.csr)
      CSR_MSTATUS:       old_value = mstatus_val;
      CSR_MTVEC:         old_value = {mtvec_q, 2'b00};
      CSR_MCOUNTINHIBIT: old_value = {29'd0, mcountinhibit_ir_q, 1'b0, mcountinhibit_cy_q};
      CSR_MSCRATCH:      old_value = mscratch_q;
      CSR_MEPC:          old_value = {mepc_q, 2'b00};
      CSR_MCAUSE:        old_value = mcause_q;
      CSR_MTVAL:         old_value = mtval_q;
      CSR_MCYCLE:        old_value = mcycle_q[31:0];
      CSR_MINSTRET:      old_value = minstret_q[31:0];
      CSR_MCYCLEH:       old_value = mcycle_q[63:32];
      CSR_MINSTRETH:     old_value = minstret_q[63:32];
      CSR_MISA:          begin old_value = CSR_MISA_VALUE; ro_csr = 1'b1; end
      CSR_MIE, CSR_MSTATUSH, CSR_MIP, CSR_MVENDORID, CSR_MARCHID, CSR_MIMPID, CSR_MHARTID, CSR_MCONFIGPTR:
                         ro_csr = 1'b1;
      default:           found = 1'b0;
    endcase

    operand = decoded_i.funct3[2] ? {27'd0, decoded_i.zimm}
      : (decoded_i.rs1 == 0 ? 32'd0 : source_i);
    write_query = decoded_i.funct3[1:0] == 1 || decoded_i.zimm != 0;
    legal = trap_i || decoded_i.op inside {OP_MRET, OP_WFI, OP_FENCE, OP_FENCE_I}
      || (decoded_i.op == OP_CSR && found && !(write_query && ro_csr));
    read_query = !trap_i && legal && decoded_i.op == OP_CSR
      && !(decoded_i.funct3[1:0] == 1 && decoded_i.rd == 0);

    case (decoded_i.funct3[1:0])
      2'd1: new_value = operand;
      2'd2: new_value = old_value | operand;
      2'd3: new_value = old_value & ~operand;
      default: new_value = old_value;
    endcase
    case (decoded_i.csr)
      CSR_MSTATUS:       new_value = CSR_MSTATUS_FIXED | {24'd0, new_value[7], 3'd0, new_value[3], 3'd0};
      CSR_MTVEC,
      CSR_MEPC:          new_value = {new_value[31:2], 2'b00};
      CSR_MCOUNTINHIBIT: new_value = {29'd0, new_value[2], 1'b0, new_value[0]};
      default: ;
    endcase

    if (trap_i) next_pc = {mtvec_q, 2'b00};
    else if (decoded_i.op == OP_MRET) next_pc = {mepc_q, 2'b00};
    else if (decoded_i.op inside {OP_WFI, OP_FENCE, OP_FENCE_I} || (decoded_i.op == OP_CSR && legal))
      next_pc = pc_i + 32'd4;
    else next_pc = pc_i;
  end

  // ============================================================================
  // RETIREMENT COUNTERS
  // ============================================================================
  // Precompute increments before the late retire count selects a sum.
  wire [63:0] instret_sum [4];
  for (genvar step = 0; step < 4; step++) begin : instret_step
    assign instret_sum[step] = minstret_q + 64'(step);
  end

  wire explicit_csr_write = commit_state && !trap_q && !op_is_mret_q && csr_write_q;
  wire cycle_write   = explicit_csr_write && (csr_addr_q == CSR_MCYCLE || csr_addr_q == CSR_MCYCLEH);
  wire instret_write = explicit_csr_write && (csr_addr_q == CSR_MINSTRET || csr_addr_q == CSR_MINSTRETH);

  // ============================================================================
  // STATE UPDATE
  // ============================================================================
  always_ff @(posedge clk_i) begin
    if (rst_i) begin
      pending_q          <= 1'b0;
      mstatus_mie_q      <= 1'b0;
      mstatus_mpie_q     <= 1'b0;
      mcountinhibit_cy_q <= 1'b0;
      mcountinhibit_ir_q <= 1'b0;
      mtvec_q            <= CSR_MTVEC_RESET[31:2];
      mepc_q             <= 30'd0;
      mscratch_q         <= 32'd0;
      mcause_q           <= 32'd0;
      mtval_q            <= 32'd0;
      mcycle_q           <= 64'd0;
      minstret_q         <= 64'd0;
    end else begin
      if (cancel_i || accept_o) pending_q <= 1'b0;
      if (prepare) begin
        pending_q    <= 1'b1;
        legal_q      <= legal;
        trap_q       <= trap_i;
        op_is_mret_q <= !trap_i && decoded_i.op == OP_MRET;
        csr_write_q  <= !trap_i && decoded_i.op == OP_CSR && legal && write_query;
        csr_addr_q   <= decoded_i.csr;
        csr_wdata_q  <= new_value;
        trap_pc_q    <= pc_i[31:2];
        trap_cause_q <= cause_i;
        trap_value_q <= trap_value_i;
        value_q      <= read_query ? old_value : 32'd0;
        next_pc_q    <= next_pc;
      end
      if (!mcountinhibit_cy_q && !cycle_write)   mcycle_q   <= mcycle_q + 64'd1;
      if (!mcountinhibit_ir_q && !instret_write) minstret_q <= instret_sum[increment];
      if (commit_state) begin
        if (trap_q) begin
          mstatus_mpie_q <= mstatus_mie_q;
          mstatus_mie_q  <= 1'b0;
          mepc_q         <= trap_pc_q;
          mcause_q       <= {28'd0, trap_cause_q};
          mtval_q        <= trap_value_q;
        end else if (op_is_mret_q) begin
          mstatus_mie_q  <= mstatus_mpie_q;
          mstatus_mpie_q <= 1'b1;
        end else if (csr_write_q) begin
          case (csr_addr_q)
            CSR_MSTATUS:       begin mstatus_mpie_q <= csr_wdata_q[7]; mstatus_mie_q <= csr_wdata_q[3]; end
            CSR_MTVEC:         mtvec_q <= csr_wdata_q[31:2];
            CSR_MCOUNTINHIBIT: begin mcountinhibit_ir_q <= csr_wdata_q[2]; mcountinhibit_cy_q <= csr_wdata_q[0]; end
            CSR_MSCRATCH:      mscratch_q <= csr_wdata_q;
            CSR_MEPC:          mepc_q <= csr_wdata_q[31:2];
            CSR_MCAUSE:        mcause_q <= csr_wdata_q;
            CSR_MTVAL:         mtval_q <= csr_wdata_q;
            CSR_MCYCLE:        mcycle_q[31:0] <= csr_wdata_q;
            CSR_MCYCLEH:       mcycle_q[63:32] <= csr_wdata_q;
            CSR_MINSTRET:      minstret_q[31:0] <= csr_wdata_q;
            CSR_MINSTRETH:     minstret_q[63:32] <= csr_wdata_q;
            default: ;
          endcase
        end
      end
    end
  end

  // ============================================================================
  // ASSERTIONS
  // ============================================================================
`ifndef SYNTHESIS
  always_ff @(posedge clk_i) begin
    if (!rst_i) begin
      assert (retire_count_i <= 2) else $fatal(1, "CSR2_RETIRE_COUNT");
      assert (!(pending_q || request_valid_i || cancel_i) || retire_count_i == 0)
        else $fatal(1, "CSR2_SERIALIZE");
    end
  end
`endif
endmodule
`default_nettype wire
