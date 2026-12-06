`default_nettype none
// ROB-head system/trap service; FENCE.I drains stores, cleans D-cache, then invalidates I-cache.
module head_system_controller (
  // clock and control
  input  wire                   clk_i, rst_i, cancel_i,
  // retirement and reorder-buffer head
  input  wire [1:0]             retire_accept_i,
  input  wire                   head_valid_i,
  input  wire [5:0]             head_id_i,
  input  wire [31:0]            head_pc_i,
  // system instruction
  input  wire                   system_valid_i, source_ready_i, order_ready_i,
  input  wire [5:0]             system_id_i,
  input  wire [31:0]            instruction_i, source_i,
  // head fault
  input  wire                   fault_valid_i,
  input  core_pkg::trap_info_t  fault_i,
  // completion acceptance
  input  wire                   serial_accept_i,
  input  wire                   illegal_accept_i,
  input  wire                   trap_accept_i,
  // cache clean
  input  wire                   clean_done_i,

  // head service
  output wire        prepare_o, busy_o,
  // serial completion
  output wire        serial_offer_o,
  output wire [5:0]  serial_id_o,
  output wire [31:0] serial_rd_value_o, serial_next_pc_o,
  // illegal completion
  output wire        illegal_offer_o,
  output wire [5:0]  illegal_id_o,
  output wire [31:0] illegal_instruction_o,
  // trap
  output wire        trap_valid_o,
  // redirect
  output wire        redirect_o,
  output wire [31:0] redirect_pc_o,
  // cache maintenance
  output wire        clean_o,
  output wire        invalidate_o,
  output wire        fence_i_o
);

  import core_pkg::*;

  // ============================================================================
  // STATE
  // ============================================================================
  decoded_t    decoded;
  logic [5:0]  id_q;
  logic [31:0] saved_instruction_q, saved_pc_q;
  logic [4:0]  saved_rd_q;
  logic        trap_q, redirect_q, invalidate_q;
  wire request_ready, response_valid, legal, csr_accept, csr_retired, csr_trap;
  wire [31:0] value, next_pc;

  typedef enum logic [1:0] {CLEAN_IDLE, CLEAN_PULSE, CLEAN_WAIT, CLEAN_DONE} clean_e;
  clean_e clean_q;

  decoder decode (
    .instruction_i (instruction_i),
    .decoded_o     (decoded)
  );

  wire system_head    = system_valid_i && head_valid_i && system_id_i == head_id_i;
  wire fence_i_head   = system_head && decoded.op == OP_FENCE_I;
  wire cleaned        = decoded.op != OP_FENCE_I || clean_q == CLEAN_DONE;
  wire system_request = system_head && source_ready_i
      && (!(decoded.op inside {OP_FENCE, OP_FENCE_I}) || order_ready_i) && cleaned;
  wire request         = fault_valid_i || system_request;
  wire prepare         = request && request_ready;
  wire owner_live      = head_valid_i && head_id_i == id_q && head_pc_i == saved_pc_q;
  wire accepted_serial  = serial_offer_o && serial_accept_i;
  wire accepted_trap    = trap_valid_o && trap_accept_i;
  wire accepted_illegal = illegal_offer_o && illegal_accept_i;

  // ============================================================================
  // HEAD-SERVICE HANDSHAKES
  // ============================================================================
  assign prepare_o             = prepare && !fault_valid_i;
  assign busy_o                = response_valid;
  assign serial_offer_o        = response_valid && owner_live && !trap_q && legal;
  assign illegal_offer_o       = response_valid && owner_live && !trap_q && !legal;
  assign trap_valid_o          = response_valid && owner_live && trap_q && fault_valid_i;
  assign serial_id_o           = id_q;
  assign illegal_id_o          = id_q;
  assign serial_rd_value_o     = saved_rd_q == 0 ? 32'd0 : value;
  assign serial_next_pc_o      = next_pc;
  assign illegal_instruction_o = saved_instruction_q;
  assign redirect_o            = accepted_trap || (accepted_serial && redirect_q);
  assign redirect_pc_o         = redirect_o ? next_pc : 32'd0;

  // ----------------------------------------------------------------------------
  // cache clean sequencing
  // Start cleaning only after stores drain; cancellation leaves an active clean running to completion.
  assign clean_o      = clean_q == CLEAN_PULSE;
  assign invalidate_o = invalidate_q;
  assign fence_i_o    = fence_i_head && clean_q != CLEAN_DONE;

  always_ff @(posedge clk_i) begin
    if (rst_i || cancel_i) clean_q <= CLEAN_IDLE;
    else case (clean_q)
      CLEAN_IDLE:  if (fence_i_head && order_ready_i) clean_q <= CLEAN_PULSE;
      CLEAN_PULSE: clean_q <= CLEAN_WAIT;
      CLEAN_WAIT:  if (clean_done_i) clean_q <= CLEAN_DONE;
      default:     if (!fence_i_head) clean_q <= CLEAN_IDLE;
    endcase
    invalidate_q <= !rst_i && !cancel_i && clean_q == CLEAN_WAIT && clean_done_i;
  end

  // ============================================================================
  // INSTRUCTION OWNERSHIP AND REDIRECT CAPTURE
  // ============================================================================
  always_ff @(posedge clk_i) begin
    if (prepare) begin
      saved_instruction_q <= instruction_i;
      saved_pc_q          <= fault_valid_i ? fault_i.pc : head_pc_i;
      saved_rd_q          <= decoded.rd;
      id_q                <= head_id_i;
      trap_q              <= fault_valid_i;
      // fence.i refetches pc+4 so no fetched byte older than its barrier survives.
      redirect_q          <= !fault_valid_i && decoded.op inside {OP_MRET, OP_FENCE_I};
    end
  end

  // ============================================================================
  // MACHINE-MODE CSR STATE
  // ============================================================================
  csr_unit state_bank (
    .clk_i            (clk_i),
    .rst_i            (rst_i),
    .cancel_i         (cancel_i),
    .retire_count_i   (2'($countones(retire_accept_i & ~{1'b0, serial_accept_i}))),
    .request_valid_i  (request),
    .request_ready_o  (request_ready),
    .decoded_i        (decoded),
    .source_i         (source_i),
    .pc_i             (fault_valid_i ? fault_i.pc : head_pc_i),
    .trap_i           (fault_valid_i),
    .cause_i          (fault_i.cause),
    .trap_value_i     (fault_i.value),
    .response_valid_o (response_valid),
    .response_ready_i (accepted_serial || accepted_illegal || accepted_trap),
    .accept_o         (csr_accept),
    .retired_o        (csr_retired),
    .trap_accept_o    (csr_trap),
    .legal_o          (legal),
    .value_o          (value),
    .next_pc_o        (next_pc)
  );

  // ============================================================================
  // ASSERTIONS
  // ============================================================================
`ifndef SYNTHESIS
  trap_info_t saved_fault_q;
  always_ff @(posedge clk_i) if (prepare && fault_valid_i) saved_fault_q <= fault_i;

  always_ff @(posedge clk_i) begin
    if (!rst_i && !cancel_i) begin
      assert (!prepare_o || decoded.op inside {OP_CSR, OP_MRET, OP_WFI, OP_FENCE, OP_FENCE_I})
        else $fatal(1, "HEAD_SYSTEM_OPERATION");
      assert (!fault_valid_i || (head_valid_i && fault_i.pc == head_pc_i))
        else $fatal(1, "HEAD_SYSTEM_FAULT");
      assert (!response_valid || owner_live) else $fatal(1, "HEAD_SYSTEM_OWNER");
      assert (!trap_valid_o || fault_i == saved_fault_q) else $fatal(1, "HEAD_SYSTEM_HELD_FAULT");
      assert ((!serial_accept_i || serial_offer_o) && (!illegal_accept_i || illegal_offer_o)
              && (!trap_accept_i || trap_valid_o)) else $fatal(1, "HEAD_SYSTEM_ACCEPT");
      assert (csr_retired == accepted_serial && csr_trap == accepted_trap
              && csr_accept == (accepted_serial || accepted_trap || accepted_illegal))
        else $fatal(1, "HEAD_SYSTEM_ATOMIC");
      assert (!serial_accept_i || retire_accept_i == 1) else $fatal(1, "HEAD_SYSTEM_RETIRE");
    end
  end
`endif
endmodule
`default_nettype wire
