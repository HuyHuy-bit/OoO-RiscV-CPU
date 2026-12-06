`default_nettype none
// Port-one ALU producer with a one-entry completion holder.
module alu_pipeline (
  // clock and control
  input  wire        clk_i, rst_i, flush_i,
  // launch
  input  wire        launch_i,
  input  wire [5:0]  id_i,
  input  wire [31:0] instruction_i, pc_i, source1_i, source2_i,
  // completion take
  input  wire        take_i,

  // handshake
  output wire         ready_o, valid_o,
  // completion
  output logic [5:0]  id_o,
  output logic [31:0] rd_value_o,
  output wire  [31:0] result_o,   // this cycle's register result, before it is held
  output wire         held_o      // a result is held, before flush gating
);

  import core_pkg::*;

  // ============================================================================
  // DECODE AND ARITHMETIC EXECUTION
  // ============================================================================
  decoded_t decoded;
  wire [31:0] result;
  logic       pending_q;

  decoder decode (
    .instruction_i (instruction_i),
    .decoded_o     (decoded)
  );
  execute_unit execute (
    .op_i            (decoded.op),
    .funct3_i        (decoded.funct3),
    .alternate_i     (decoded.alternate),
    .immediate_alu_i (decoded.immediate_alu),
    .immediate_i     (decoded.immediate),
    .pc_i            (pc_i),
    .source1_i       (source1_i),
    .source2_i       (source2_i),
    .result_o        (result)
  );

  wire unused_decoded = ^{decoded.rs1, decoded.rs2, decoded.csr, decoded.zimm};

  assign result_o = decoded.rd != 0 ? result : 32'd0;
  assign held_o   = pending_q;

  // ============================================================================
  // HANDSHAKE AND RESULT HOLDING
  // ============================================================================
  // offers use registered occupancy; flush clears the holder and the ROB rejects killed results.
  assign valid_o = pending_q && !rst_i;
  assign ready_o = !rst_i && (!pending_q || take_i);

  always_ff @(posedge clk_i) begin
    if (rst_i || flush_i) pending_q <= 0;
    else begin
      if (take_i) pending_q <= 0;
      if (launch_i) begin
        pending_q  <= 1;
        id_o       <= id_i;
        rd_value_o <= result_o;
      end
    end
  end

  // ============================================================================
  // ASSERTIONS
  // ============================================================================
`ifndef SYNTHESIS
  always_ff @(posedge clk_i) begin
    if (!rst_i && !flush_i) begin
      assert (!launch_i || ready_o) else $fatal(1, "ALU_PIPE_CAPACITY");
      assert (!take_i || valid_o) else $fatal(1, "ALU_PIPE_TAKE");
      assert (!launch_i || (decoded.op inside {OP_ALU, OP_LUI, OP_AUIPC}))
        else $fatal(1, "ALU_PIPE_OPERATION");
    end
  end
`endif
endmodule
`default_nettype wire
