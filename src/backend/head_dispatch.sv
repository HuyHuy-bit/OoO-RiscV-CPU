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
  wire unused_alloc1 = allocate_accept_i[1];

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
endmodule
`default_nettype wire
