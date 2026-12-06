`default_nettype none
// Dispatch gate for serialized ops: holds the one system descriptor until it retires.
module head_dispatch (
  // clock and control
  input  wire        clk_i, rst_i, flush_i,
  input  wire        hold_i,            // no dispatch: covers every flush and recovery cycle, from registered state
  // dispatch candidates
  input  wire [1:0]  valid_i, system_i, memory_i,
  input  wire        cfi0_i,
  input  wire [31:0] instruction_i, pc_i,
  // allocation
  input  wire [1:0]  allocate_accept_i,
  input  wire [5:0]  allocate_id_i,
  input  wire [5:0]  source1_i,
  // reorder-buffer head
  input  wire        head_valid_i,
  input  wire [5:0]  head_id_i,
  input  wire [31:0] head_pc_i,
  // recovery
  input  wire        recover_i,
  input  wire [4:0]  recover_slot_i,
  // retirement
  input  wire        retire_accept_i,
  input  wire [5:0]  retire_id_i,

  // dispatch decisions
  output wire [1:0]  dispatch_valid_o, dispatch_solo_o,
  // held descriptor
  output wire        busy_o, owner_valid_o, killed_o,
  output wire [5:0]  owner_id_o,
  output wire [31:0] owner_instruction_o,
  output wire [5:0]  owner_source_o
);

  import core_pkg::is_younger;

  // ============================================================================
  // STATE
  // ============================================================================
  logic        valid_q;
  logic [5:0]  id_q;
  logic [31:0] instruction_q, pc_q;
  logic [5:0]  source_q;

  wire blocked       = rst_i || hold_i;
  wire younger       = is_younger(id_q[4:0], recover_slot_i, head_id_i[4:0]);
  wire kill          = recover_i && younger;
  wire capture       = allocate_accept_i[0] && system_i[0];
  wire release_owner = retire_accept_i && retire_id_i == id_q;

  // ============================================================================
  // DISPATCH GATING AND OWNER VIEW
  // ============================================================================
  // dispatch defers serial lane one; held systems block new work while memory may admit younger ordinary work.
  assign dispatch_valid_o[0] = valid_i[0] && !valid_q && !blocked;
  assign dispatch_valid_o[1] = dispatch_valid_o[0] && valid_i[1]
      && !cfi0_i && !system_i[0] && !system_i[1] && !memory_i[1];
  assign dispatch_solo_o     = dispatch_valid_o & (system_i | memory_i);

  assign busy_o              = valid_q;
  assign killed_o            = valid_q && (rst_i || flush_i || kill);
  assign owner_valid_o       = valid_q && !blocked && head_valid_i
      && head_id_i == id_q && head_pc_i == pc_q;
  assign owner_id_o          = valid_q ? id_q : 6'd0;
  assign owner_instruction_o = valid_q ? instruction_q : 32'd0;
  assign owner_source_o      = valid_q ? source_q : 6'd0;

  // ============================================================================
  // HELD DESCRIPTOR OWNERSHIP
  // ============================================================================
  always_ff @(posedge clk_i) begin
    if (rst_i || flush_i || kill) valid_q <= 0;
    else if (release_owner) valid_q <= 0;
    else if (capture) begin
      valid_q       <= 1;
      id_q          <= allocate_id_i;
      instruction_q <= instruction_i;
      pc_q          <= pc_i;
      source_q      <= source1_i;
    end
  end

  // ============================================================================
  // ASSERTIONS
  // ============================================================================
`ifndef SYNTHESIS
  wire fence_op  = instruction_i[6:0] == 7'h0f && instruction_i[14:13] == 0;
  wire system_op = instruction_i inside {32'h30200073, 32'h10500073} || fence_op
      || (instruction_i[6:0] == 7'h73
      && instruction_i[14:12] inside {3'd1, 3'd2, 3'd3, 3'd5, 3'd6, 3'd7});

  always_ff @(posedge clk_i) if (!rst_i) begin
    assert (valid_i != 2'b10) else $fatal(1, "HEAD_DISPATCH_PREFIX");
    assert (!(flush_i || recover_i) || hold_i) else $fatal(1, "HEAD_DISPATCH_HOLD");
    assert ((allocate_accept_i & ~dispatch_valid_o) == 0 && allocate_accept_i != 2'b10)
      else $fatal(1, "HEAD_DISPATCH_ALLOCATION");
    assert (!capture || (!cfi0_i && allocate_accept_i == 1 && system_op))
      else $fatal(1, "HEAD_DISPATCH_OPERATION");
    assert (!capture || (!(instruction_i == 32'h30200073 || instruction_i[14] || fence_op
        || instruction_i[19:15] == 0) || source1_i == 0))
      else $fatal(1, "HEAD_DISPATCH_SOURCE");
    assert (!retire_accept_i || (owner_valid_o && retire_id_i == id_q))
      else $fatal(1, "HEAD_DISPATCH_RETIRE");
    assert (!recover_i || head_valid_i) else $fatal(1, "HEAD_DISPATCH_RECOVERY");
  end
`endif
endmodule
`default_nettype wire
