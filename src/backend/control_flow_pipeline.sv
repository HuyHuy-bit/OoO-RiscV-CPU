`default_nettype none
// Port-zero branch, jump, and ALU producer with independent resolution and completion handshakes.
module control_flow_pipeline (
  // clock and control
  input  wire        clk_i, rst_i, flush_i,
  // launch
  input  wire        launch_i,
  input  wire [5:0]  id_i,
  input  wire [31:0] instruction_i, pc_i, source1_i, source2_i,
  // prediction
  input  wire        predicted_taken_i,
  input  wire [31:0] predicted_pc_i,
  // acknowledgements
  input  wire        resolve_take_i,
  input  wire        take_i,

  // handshake
  output wire               ready_o, busy_o,
  // resolution
  output wire               resolve_valid_o,
  output logic              mispredict_o,
  output wire  [31:0]       next_pc_o,
  // completion
  output wire               valid_o,
  output logic [5:0]        id_o,
  output core_pkg::complete_t complete_o,
  output wire  [31:0]       result_o,          // this cycle's register result, before it is held
  output wire               held_o,            // a result is held, before flush gating
  output wire               recover_pending_o  // a mispredicted branch waits to resolve, before flush gating
);

  import core_pkg::*;
  import platform_pkg::*;

  // ============================================================================
  // DECODE AND EXECUTION DATAPATH
  // ============================================================================
  decoded_t decoded;
  wire [31:0] alu_result;
  logic [31:0] result, next_pc;
  logic        taken, execute_trap;
  wire cfi = decoded.op inside {OP_BRANCH, OP_JAL, OP_JALR};
  logic pending_q, cfi_q, resolved_q, done_q;
  complete_t built;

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
    .result_o        (alu_result)
  );

  wire unused_decoded = ^{decoded.rs2, decoded.csr, decoded.zimm};
  wire [31:0] pc_plus4 = pc_i + 32'd4;

  always_comb begin
    taken        = 1'b0;
    next_pc      = pc_plus4;
    result       = alu_result;
    execute_trap = 1'b0;
    case (decoded.op)
      OP_JAL, OP_JALR: begin
        result  = pc_plus4;
        taken   = 1'b1;
        next_pc = decoded.op == OP_JAL
          ? pc_i + decoded.immediate
          : (source1_i + decoded.immediate) & 32'hfffffffe;
      end
      OP_BRANCH: begin
        case (decoded.funct3)
          3'd0: taken = source1_i == source2_i;
          3'd1: taken = source1_i != source2_i;
          3'd4: taken = $signed(source1_i) < $signed(source2_i);
          3'd5: taken = $signed(source1_i) >= $signed(source2_i);
          3'd6: taken = source1_i < source2_i;
          3'd7: taken = source1_i >= source2_i;
          default: taken = 1'b0;
        endcase
        if (taken) next_pc = pc_i + decoded.immediate;
      end
      default: ;
    endcase
    if (next_pc[1:0] != 2'b00) execute_trap = 1'b1;
  end

  // ============================================================================
  // COMPLETION PAYLOAD CONSTRUCTION
  // ============================================================================
  always_comb begin
    built = '0;
    built.trap       = execute_trap;
    built.trap_cause = execute_trap ? CAUSE_INSTRUCTION_ADDRESS_MISALIGNED[3:0] : 4'd0;
    built.trap_value = execute_trap ? next_pc : 32'd0;
    built.next_pc    = next_pc;
    if (!execute_trap && decoded.rd != 0) built.rd_value = result;
    built.cfi_info.is_branch = decoded.op == OP_BRANCH;
    built.cfi_info.is_jalr   = decoded.op == OP_JALR;
    built.cfi_info.is_call   = is_call(decoded.op inside {OP_JAL, OP_JALR}, decoded.rd);
    built.cfi_info.is_return = is_return(decoded.op == OP_JALR, decoded.rd, decoded.rs1);
  end

  assign result_o = built.rd_value;

  // ============================================================================
  // RESOLUTION AND COMPLETION HANDSHAKES
  // ============================================================================
  // correct predictions may resolve and complete together; mispredicted branches resolve first.
  wire resolve_pending = cfi_q && !complete_o.trap && !resolved_q;
  wire free = (!resolve_pending || resolve_take_i) && (done_q || take_i);
  wire live = pending_q && !rst_i;

  assign busy_o            = pending_q && !rst_i && !flush_i;
  assign held_o            = pending_q;
  assign recover_pending_o = pending_q && resolve_pending && mispredict_o;
  assign ready_o           = !rst_i && (!pending_q || free);
  assign resolve_valid_o   = live && resolve_pending;
  assign valid_o           = live && !done_q && (!cfi_q || complete_o.trap || resolved_q || !mispredict_o);
  assign next_pc_o         = complete_o.next_pc;

  // ============================================================================
  // RESOLUTION AND COMPLETION STATE
  // ============================================================================
  always_ff @(posedge clk_i) begin
    if (rst_i || flush_i) begin
      pending_q  <= 0;
      cfi_q      <= 0;
      resolved_q <= 0;
      done_q     <= 0;
    end else begin
      if (resolve_take_i) resolved_q <= 1;
      if (take_i) done_q <= 1;
      if (pending_q && free) pending_q <= 0;
      if (launch_i) begin
        pending_q    <= 1;
        cfi_q        <= cfi;
        resolved_q   <= 0;
        done_q       <= 0;
        id_o         <= id_i;
        complete_o   <= built;
        mispredict_o <= cfi && (predicted_taken_i != taken || predicted_pc_i != next_pc);
      end
    end
  end

  // ============================================================================
  // ASSERTIONS
  // ============================================================================
`ifndef SYNTHESIS
  always_ff @(posedge clk_i) begin
    if (!rst_i && !flush_i) begin
      assert (!launch_i || ready_o) else $fatal(1, "CF_PIPE_CAPACITY");
      assert (!take_i || valid_o) else $fatal(1, "CF_PIPE_TAKE");
      assert (!resolve_take_i || resolve_valid_o) else $fatal(1, "CF_PIPE_RESOLVE");
      assert (!launch_i || decoded.op inside {OP_ALU, OP_LUI, OP_AUIPC, OP_BRANCH, OP_JAL, OP_JALR})
        else $fatal(1, "CF_PIPE_OPERATION");
    end
  end
`endif
endmodule
`default_nettype wire
