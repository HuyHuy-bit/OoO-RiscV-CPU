`default_nettype none
// Two-wide RV32IM out-of-order core: fetch, TAGE prediction, execution, and L1 caches.
module cpu_top (
  // clock and reset
  input  wire clk_i, rst_i,
  // instruction memory
  input  wire                             request_ready_i,
  input  wire                             response_valid_i,
  input  memory_protocol_pkg::mem_response_t response_i,
  // data memory
  input  wire                             data_request_ready_i,
  input  wire                             data_response_valid_i,
  input  memory_protocol_pkg::mem_response_t data_response_i,

  // instruction memory
  output wire                             request_valid_o,
  output memory_protocol_pkg::mem_request_t request_o,
  output wire                             response_ready_o,
  // data memory
  output wire                             data_request_valid_o,
  output memory_protocol_pkg::mem_request_t data_request_o,
  output wire                             data_response_ready_o,
  // status
  output wire                             fatal_o
);

  import core_pkg::*;

  // ============================================================================
  // STATUS AND REDIRECT ROUTING
  // ============================================================================
  wire       fetch_fatal, memory_fatal, fetch_busy;
  wire [1:0] dispatch, retire_accept;
  wire       unused_fetch_busy = fetch_busy;

  assign fatal_o = fetch_fatal || memory_fatal;

  wire [1:0]       fetch_valid, predicted_taken;
  wire [1:0][31:0] fetch_pc, fetch_instruction, predicted_pc;
  wire [1:0][35:0] predicted_checkpoint;
  wire             fetch_fault;
  wire [3:0]       fetch_fault_cause;
  wire [35:0]      redirect_checkpoint;
  wire             system_redirect, icache_invalidate, fetch_hold;
  wire             resolve_accept, resolve_mispredict, trap_accept;
  wire             branch_redirect = resolve_accept && resolve_mispredict;
  wire [31:0]      system_pc, branch_pc;
  wire             running       = !rst_i && !fatal_o;
  wire             redirect      = running && (system_redirect || branch_redirect);
  wire [31:0]      redirect_pc   = system_redirect ? system_pc : branch_pc;
  wire [1:0]       backend_valid = fetch_valid & {2{running}};
  retire_info_t [1:0] retire_info;

  // ============================================================================
  // FETCH BUFFER
  // ============================================================================
  // fetch fills the buffer from registered occupancy; dispatch drains it independently.
  logic [31:0] buffer_instruction_q [4], buffer_pc_q [4], buffer_predicted_q [4];
  logic [3:0]  buffer_cause_q [4];
  logic [35:0] buffer_checkpoint_q [4];
  logic [3:0]  buffer_fault_q, buffer_taken_q;
  logic [1:0]  buffer_head_q;
  logic [2:0]  buffer_count_q;
  logic        redirect_q, repair_q;
  logic [31:0] redirect_pc_q;
  logic [35:0] repair_checkpoint_q;

  wire [1:0]       offered_valid, offered_taken;
  wire [1:0][31:0] offered_instruction, offered_pc, offered_predicted;
  wire [1:0][35:0] offered_checkpoint;
  wire             offered_fault;
  wire [3:0]       offered_cause;

  // parallel TAGE looks lane 1 up without lane 0's outcome, so a branch in lane 0 is taken alone.
  wire [1:0] buffer_take = {offered_valid[1] && buffer_count_q <= 3'd2 && offered_instruction[0][6:0] != 7'h63,
                            offered_valid[0] && buffer_count_q <= 3'd3};
  wire [1:0] second      = buffer_head_q + 2'd1;

  // a fetch fault is delivered alone in lane 0.
  assign fetch_valid          = {buffer_count_q >= 3'd2 && !buffer_fault_q[buffer_head_q] && !buffer_fault_q[second],
                                 buffer_count_q != 3'd0};
  assign fetch_pc             = {buffer_pc_q[second], buffer_pc_q[buffer_head_q]};
  assign fetch_instruction    = {buffer_instruction_q[second], buffer_instruction_q[buffer_head_q]};
  assign fetch_fault          = buffer_fault_q[buffer_head_q];
  assign fetch_fault_cause    = buffer_cause_q[buffer_head_q];
  assign predicted_taken      = {buffer_taken_q[second], buffer_taken_q[buffer_head_q]} & fetch_valid;
  assign predicted_pc         = {buffer_predicted_q[second], buffer_predicted_q[buffer_head_q]};
  assign predicted_checkpoint = {buffer_checkpoint_q[second], buffer_checkpoint_q[buffer_head_q]};

  always_ff @(posedge clk_i) begin
    redirect_q          <= !rst_i && redirect;
    redirect_pc_q       <= redirect_pc;
    repair_q            <= running && branch_redirect && !system_redirect;
    repair_checkpoint_q <= redirect_checkpoint;
    if (rst_i || redirect) begin
      buffer_head_q  <= 0;
      buffer_count_q <= 0;
    end else begin
      for (int lane = 0; lane < 2; lane++) if (buffer_take[lane]) begin
        automatic logic [1:0] slot = buffer_head_q + buffer_count_q[1:0] + 2'(lane);
        buffer_instruction_q[slot] <= offered_instruction[lane];
        buffer_pc_q[slot]          <= offered_pc[lane];
        buffer_cause_q[slot]       <= offered_cause;
        buffer_predicted_q[slot]   <= offered_predicted[lane];
        buffer_checkpoint_q[slot]  <= offered_checkpoint[lane];
        buffer_fault_q[slot]       <= offered_fault;
        buffer_taken_q[slot]       <= offered_taken[lane];
      end
      buffer_head_q  <= buffer_head_q + 2'(dispatch[0]) + 2'(dispatch[1]);
      buffer_count_q <= buffer_count_q + 3'(buffer_take[0]) + 3'(buffer_take[1]) - 3'(dispatch[0]) - 3'(dispatch[1]);
    end
  end

  // ============================================================================
  // PREDICTOR TRAINING REGISTERS
  // ============================================================================
  logic [1:0]       train_q;
  cfi_info_t [1:0]  train_cfi_q;
  logic [1:0][31:0] train_pc_q, train_next_q;

  always_ff @(posedge clk_i) begin
    train_q      <= rst_i ? 2'b00 : retire_accept;
    train_cfi_q  <= {retire_info[1].cfi_info, retire_info[0].cfi_info};
    train_pc_q   <= {retire_info[1].pc, retire_info[0].pc};
    train_next_q <= {retire_info[1].next_pc, retire_info[0].next_pc};
  end

  // ============================================================================
  // INSTRUCTION FETCH AND EXECUTION BACKEND
  // ============================================================================
  fetch_unit frontend (
    .clk_i                (clk_i),
    .rst_i                (rst_i),
    .enable_i             (running),
    .redirect_i           (redirect_q),
    .redirect_pc_i        (redirect_pc_q),
    .invalidate_i         (icache_invalidate),
    .hold_i               (fetch_hold),
    .request_valid_o      (request_valid_o),
    .request_ready_i      (request_ready_i),
    .request_o            (request_o),
    .response_valid_i     (response_valid_i),
    .response_ready_o     (response_ready_o),
    .response_i           (response_i),
    .valid_o              (offered_valid),
    .take_i               (buffer_take),
    .pc_o                 (offered_pc),
    .instruction_o        (offered_instruction),
    .fault_o              (offered_fault),
    .fault_cause_o        (offered_cause),
    .busy_o               (fetch_busy),
    .fatal_o              (fetch_fatal),
    .predict_taken_o      (offered_taken),
    .predict_pc_o         (offered_predicted),
    .predict_checkpoint_o (offered_checkpoint),
    .repair_i             (repair_q),
    .repair_checkpoint_i  (repair_checkpoint_q),
    .retire_i             (train_q),
    .retire_cfi_i         (train_cfi_q),
    .retire_pc_i          (train_pc_q),
    .retire_next_i        (train_next_q)
  );

  execution_backend backend (
    .clk_i                  (clk_i),
    .rst_i                  (rst_i),
    .running_i              (running),
    .valid_i                (backend_valid),
    .instruction_i          (fetch_instruction),
    .pc_i                   (fetch_pc),
    .predicted_pc_i         (predicted_pc),
    .predicted_taken_i      (predicted_taken),
    .predicted_checkpoint_i (predicted_checkpoint),
    .fetch_fault_i          (fetch_fault),
    .fetch_cause_i          (fetch_fault_cause),
    .data_request_valid_o   (data_request_valid_o),
    .data_request_ready_i   (data_request_ready_i),
    .data_request_o         (data_request_o),
    .data_response_valid_i  (data_response_valid_i),
    .data_response_ready_o  (data_response_ready_o),
    .data_response_i        (data_response_i),
    .allocate_accept_o      (dispatch),
    .redirect_checkpoint_o  (redirect_checkpoint),
    .resolve_accept_o       (resolve_accept),
    .resolve_mispredict_o   (resolve_mispredict),
    .resolve_pc_o           (branch_pc),
    .system_redirect_o      (system_redirect),
    .system_redirect_pc_o   (system_pc),
    .icache_invalidate_o    (icache_invalidate),
    .fetch_hold_o           (fetch_hold),
    .trap_accept_o          (trap_accept),
    .retire_accept_o        (retire_accept),
    .retire_info_o          (retire_info),
    .memory_fatal_o         (memory_fatal)
  );

  // ============================================================================
  // ASSERTIONS
  // ============================================================================
`ifndef SYNTHESIS
  always_ff @(posedge clk_i) begin
    if (!rst_i) begin
      assert (!trap_accept || (redirect && !branch_redirect && retire_accept == 0))
        else $fatal(1, "FETCH_CORE_TRAP_RECOVERY");
      assert (!redirect || (dispatch == 0 && (retire_accept == 0
              || (system_redirect && !trap_accept && retire_accept == 1))))
        else $fatal(1, "FETCH_CORE_REDIRECT");
    end
  end
`endif
endmodule
`default_nettype wire
