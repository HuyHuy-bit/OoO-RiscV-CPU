`default_nettype none
// Execution backend: decode, issue queue, ALU/branch/MULDIV producers, ROB-head system/memory service, and early loads.
module execution_backend (
  // clock and control
  input  wire        clk_i, rst_i, running_i,
  // frontend instruction lanes
  input  wire [1:0]        valid_i,
  input  wire [1:0][31:0]  instruction_i, pc_i, predicted_pc_i,
  input  wire [1:0]        predicted_taken_i,
  input  wire [1:0][35:0]  predicted_checkpoint_i,
  input  wire              fetch_fault_i,
  input  wire [3:0]        fetch_cause_i,
  // data memory port
  input  wire                             data_request_ready_i,
  input  wire                             data_response_valid_i,
  input  memory_protocol_pkg::mem_response_t data_response_i,

  // dispatch and branch resolution
  output wire [1:0]                allocate_accept_o,
  output wire                      resolve_accept_o, resolve_mispredict_o,
  output wire [31:0]               resolve_pc_o,
  output wire [35:0]               redirect_checkpoint_o,
  // system service
  output wire                      system_redirect_o,
  output wire [31:0]               system_redirect_pc_o,
  output wire                      icache_invalidate_o, fetch_hold_o,
  // retirement and traps
  output wire                      trap_accept_o,
  output wire [1:0]                retire_accept_o,
  output core_pkg::retire_info_t [1:0] retire_info_o,
  // status
  output wire                      memory_fatal_o,
  // data memory port
  output wire                             data_request_valid_o,
  output memory_protocol_pkg::mem_request_t data_request_o,
  output wire                             data_response_ready_o
);

  import core_pkg::*;
  import platform_pkg::*;

  // ============================================================================
  // DECODE AND DISPATCH SIGNALS
  // ============================================================================
  decoded_t [1:0]  decoded;
  wire [1:0][4:0]  rs1, rs2, rd;
  wire [1:0]       cfi, selected, producer_ready, system_op, memory_op, serial_op, admitted, dispatch_solo, muldiv_op;
  wire [1:0]       supported, lane_fault;
  wire [1:0][3:0]  lane_cause;
  wire [1:0][31:0] lane_value;
  wire [5:0]       rename_source1, rename_source2;
  wire [1:0][5:0]  allocate_id;
  wire [5:0]       head_id;
  wire [31:0]      head_pc;

  // head operands are registered after the read; readiness requires an unchanged source address.
  wire [1:0]  head_ready_now;
  wire [63:0] head_data_now;
  logic [1:0]  head_ready_q;
  logic [63:0] head_data_q;
  logic [11:0] head_source_q;
  wire [1:0]  read_ready;
  wire        head_valid, fault_pending, serial_offer, serial_accept, illegal_offer, illegal_accept;
  wire        system_prepare, system_busy, memory_busy, memory_irrevocable;
  wire [5:0]  serial_id, illegal_id;
  wire [31:0] serial_rd_value, serial_next_pc, illegal_instruction;
  trap_info_t fault_info;

  // ----------------------------------------------------------------------------
  // head-service completion routing
  wire [1:0]  backend_complete_accept, completion_valid, completion_accept;
  wire [1:0][5:0]  completion_id;
  wire        memory_serial_owner, memory_serial_offer, memory_fault_offer, memory_trap_ready, memory_read;
  wire [5:0]  memory_serial_id, memory_fault_id;
  wire [31:0] memory_serial_rd_value, memory_serial_next_pc, memory_fault_value;
  wire [3:0]  memory_fault_cause;
  wire        raw_offer = illegal_offer || memory_fault_offer;
  wire [5:0]  raw_id    = memory_fault_offer ? memory_fault_id : illegal_id;

  // head faults reserve completion lanes one cycle after their first offer.
  logic      raw_q;
  complete_t raw_complete;
  complete_t [1:0] complete_payload, backend_complete;

  always_comb begin
    raw_complete            = '0;
    raw_complete.trap       = 1'b1;
    raw_complete.trap_cause = memory_fault_offer ? memory_fault_cause : CAUSE_ILLEGAL_INSTRUCTION[3:0];
    raw_complete.trap_value = memory_fault_offer ? memory_fault_value : illegal_instruction;
  end

  assign serial_op = system_op | memory_op;
  wire [1:0]      backend_complete_offer = (raw_q ? {1'b0, raw_offer} : completion_valid) & {2{running_i}};
  wire [1:0][5:0] backend_complete_id    = raw_q ? {6'd0, head_id} : completion_id;
  wire [1:0]      backend_complete_solo  = {1'b0, raw_q};
  wire [11:0]     system_sources;

  assign read_ready = head_ready_q
    & {head_source_q[11:6] == system_sources[11:6], head_source_q[5:0] == system_sources[5:0]}
    & {2{!fault_pending}};

  always_ff @(posedge clk_i) begin
    head_ready_q  <= rst_i ? 2'b00 : head_ready_now;
    raw_q         <= !rst_i && raw_offer && !(raw_q && backend_complete_accept[0]);
    head_data_q   <= head_data_now;
    head_source_q <= system_sources;
  end

  assign backend_complete  = raw_q ? {complete_t'('0), raw_complete} : complete_payload;
  assign completion_accept = raw_q ? 2'b00 : backend_complete_accept;
  assign illegal_accept    = raw_q && illegal_offer && backend_complete_accept[0];

  // ----------------------------------------------------------------------------
  // issue payloads and saved branch predictions
  wire [1:0][1:0]      eligible;
  wire [1:0][63:0]     issue_payload;
  wire [1:0][1:0][31:0] read_data;
  wire [2:0]  allocate_checkpoint, issue_checkpoint, resolve_checkpoint;
  logic [31:0] prediction_pc_q [8];
  logic [7:0]  prediction_taken_q;
  logic [35:0] prediction_checkpoint_q [8];
  assign redirect_checkpoint_o = prediction_checkpoint_q[resolve_checkpoint];

  wire [1:0][63:0] payload;
  wire [1:0][31:0] executable_instruction;
  complete_t [1:0] producer_complete;
  wire alu1_valid, lsu_issue, lsu_complete, lsu_allocate_ready, lsu_head_memory;
  wire alu1_ready, memory_issue, memory_complete, muldiv_issue, muldiv_valid, muldiv_ready;
  wire [5:0]  alu1_id, lsu_complete_id, muldiv_id;
  wire [5:0]  lsu_complete_destination;
  wire [31:0] alu1_rd_value, muldiv_rd_value, lsu_rd_value;

  // ----------------------------------------------------------------------------
  // execute-stage and waiting-packet storage
  logic [1:0]  stage_valid_q, stage_early_q, wait_valid_q, wait_early_q;
  logic [5:0]  stage_id_q [2], wait_id_q [2];
  logic [63:0] stage_payload_q [2], stage_data_q [2], wait_payload_q [2], wait_data_q [2];
  logic [2:0]  stage_checkpoint_q, wait_checkpoint_q;
  logic [5:0]  stage_destination_q [2], wait_destination_q [2];
  wire [1:0]   stage_keep, wait_keep, issue_early, issue;
  wire [1:0][5:0]     issue_id;
  wire [1:0][5:0]     issue_destination;
  wire [1:0][1:0][5:0] issue_source;
  wire [31:0]  early_result [2];
  wire [1:0]   early_valid = stage_valid_q & stage_early_q;
  logic [5:0]  issued_destination_q [32];
  wire [3:0]   held;
  wire [5:0]   held_id [4];
  wire [5:0]   held_destination [4];
  wire [31:0]  early_data [6];
  wire [5:0]   early_valid_all;
  wire [5:0][5:0] early_destination;

  assign held_id[0] = completion_id[0];
  assign held_id[1] = alu1_id;
  assign held_id[2] = muldiv_id;
  assign held_id[3] = lsu_complete_id;

  wire held0, recover_pending, resolve_valid, branch_recover;
  wire [5:0] resolve_id = completion_id[0];
  wire head_owned   = system_busy || fault_pending || memory_irrevocable;
  wire recover_hold = (recover_pending && !head_owned) || branch_recover;

  assign held[0]       = held0 && !producer_complete[0].trap;
  assign held[3]       = memory_complete;
  assign early_data[0] = early_result[0];
  assign early_data[1] = early_result[1];
  assign early_data[2] = producer_complete[0].rd_value;
  assign early_data[3] = alu1_rd_value;
  assign early_data[4] = muldiv_rd_value;
  assign early_data[5] = lsu_rd_value;
  assign early_valid_all[1:0]   = early_valid;
  assign early_destination[1:0] = {stage_destination_q[1], stage_destination_q[0]};

  for (genvar holder = 0; holder < 4; holder++) begin : done
    assign held_destination[holder]    = holder == 3 ? lsu_complete_destination : issued_destination_q[held_id[holder][4:0]];
    assign early_valid_all[2 + holder] = held[holder] && held_destination[holder] != 0;
    assign early_destination[2 + holder] = held_destination[holder];
  end

  // ----------------------------------------------------------------------------
  // launch admission and recovery membership
  logic [3:0]           read_early;
  logic [1:0][1:0][31:0] operand;
  wire [1:0] launch = stage_valid_q & producer_ready & {2{running_i && !(recover_hold || fault_pending)}};

  for (genvar port_id = 0; port_id < 2; port_id++) begin : stage_control
    assign stage_keep[port_id] = stage_valid_q[port_id] && !launch[port_id]
        && !(branch_recover && is_younger(stage_id_q[port_id][4:0], resolve_id[4:0], head_id[4:0]));
    assign wait_keep[port_id]  = wait_valid_q[port_id]
        && !(branch_recover && is_younger(wait_id_q[port_id][4:0], resolve_id[4:0], head_id[4:0]));
    assign issue_early[port_id] = issue_destination[port_id] != 0 && (port_id == 0
        || !(issue_payload[1][6:0] inside {7'h03, 7'h23} || (issue_payload[1][6:0] == 7'h33 && issue_payload[1][31:25] == 7'h01)));
  end

  assign memory_issue        = launch[1] && stage_payload_q[1][6:0] inside {7'h03, 7'h23};
  assign muldiv_issue        = launch[1] && stage_payload_q[1][6:0] == 7'h33 && stage_payload_q[1][31:25] == 7'h01;
  assign lsu_issue           = memory_issue || muldiv_issue;
  assign lsu_complete        = memory_complete || muldiv_valid;
  assign completion_valid[1] = alu1_valid || lsu_complete;
  assign completion_id[1]    = memory_complete ? lsu_complete_id : muldiv_valid ? muldiv_id : alu1_id;
  assign producer_complete[1] = '{
    rd_value: memory_complete ? lsu_rd_value : muldiv_valid ? muldiv_rd_value : alu1_rd_value,
    default: '0
  };
  assign producer_ready[1] = alu1_ready && muldiv_ready;

  // ----------------------------------------------------------------------------
  // frontend fault metadata
  logic [31:0] fault_q;
  logic [31:0] fault_value_q [32];
  logic [3:0]  fault_cause_q [32];
  wire producer_flush = trap_accept_o;

  // ============================================================================
  // EXECUTE INPUT STORAGE AND OPERAND BYPASS
  // ============================================================================
  always_ff @(posedge clk_i) begin
    if (rst_i || producer_flush) begin
      stage_valid_q <= 0;
      wait_valid_q  <= 0;
    end else for (int port_id = 0; port_id < 2; port_id++) begin
      if (issue[port_id]) issued_destination_q[issue_id[port_id][4:0]] <= issue_destination[port_id];
      if (stage_keep[port_id]) begin
        if (issue[port_id]) begin
          wait_valid_q[port_id]       <= 1;
          wait_id_q[port_id]          <= issue_id[port_id];
          wait_payload_q[port_id]     <= issue_payload[port_id];
          wait_data_q[port_id]        <= operand[port_id];
          wait_destination_q[port_id] <= issue_destination[port_id];
          wait_early_q[port_id]       <= issue_early[port_id];
        end else wait_valid_q[port_id] <= wait_keep[port_id];
      end else begin
        wait_valid_q[port_id]  <= 0;
        stage_valid_q[port_id] <= wait_keep[port_id] || issue[port_id];
        if (wait_keep[port_id]) begin
          stage_id_q[port_id]          <= wait_id_q[port_id];
          stage_payload_q[port_id]     <= wait_payload_q[port_id];
          stage_data_q[port_id]        <= wait_data_q[port_id];
          stage_destination_q[port_id] <= wait_destination_q[port_id];
          stage_early_q[port_id]       <= wait_early_q[port_id];
        end else if (issue[port_id]) begin
          stage_id_q[port_id]          <= issue_id[port_id];
          stage_payload_q[port_id]     <= issue_payload[port_id];
          stage_data_q[port_id]        <= operand[port_id];
          stage_destination_q[port_id] <= issue_destination[port_id];
          stage_early_q[port_id]       <= issue_early[port_id];
        end
      end
    end
    if (stage_keep[0]) begin
      if (issue[0]) wait_checkpoint_q <= issue_checkpoint;
    end else if (wait_keep[0]) stage_checkpoint_q <= wait_checkpoint_q;
    else if (issue[0]) stage_checkpoint_q <= issue_checkpoint;
  end

  always_comb begin
    operand    = read_data;
    read_early = 0;
    for (int port_id = 0; port_id < 2; port_id++)
      for (int source = 0; source < 2; source++)
        for (int producer = 0; producer < 6; producer++)
          if (early_valid_all[producer] && issue_source[port_id][source] == early_destination[producer]) begin
            operand[port_id][source]       = early_data[producer];
            read_early[port_id*2 + source] = 1;
          end
  end

  wire cancel_alu1 = branch_recover && is_younger(alu1_id[4:0], resolve_id[4:0], head_id[4:0]);

  assign selected = {valid_i[1] && !cfi[0] && !lane_fault[0], valid_i[0]};

  // ============================================================================
  // INSTRUCTION DECODE, FAULT CLASSIFICATION, AND DISPATCH
  // ============================================================================
  localparam decoded_t NOP_DECODED = '{op: OP_ALU, immediate_alu: 1'b1, default: '0};

  for (genvar lane = 0; lane < 2; lane++) begin : lanes
    decoded_t raw_decoded;
    decoder decode (
      .instruction_i (instruction_i[lane]),
      .decoded_o     (raw_decoded)
    );
    wire unused_decoded = ^{raw_decoded.immediate, raw_decoded.funct3, raw_decoded.alternate,
                            raw_decoded.immediate_alu, raw_decoded.csr, raw_decoded.zimm};

    wire lane_fetch_fault = lane == 0 && fetch_fault_i;
    wire pc_misaligned    = pc_i[lane][1:0] != 2'b00;
    wire is_ecall         = raw_decoded.op == OP_ECALL;
    wire is_ebreak        = raw_decoded.op == OP_EBREAK;
    wire is_illegal       = raw_decoded.op == OP_ILLEGAL;

    assign lane_fault[lane] = lane_fetch_fault || pc_misaligned || is_illegal || is_ecall || is_ebreak;
    assign lane_cause[lane] = lane_fetch_fault ? fetch_cause_i
      : pc_misaligned ? CAUSE_INSTRUCTION_ADDRESS_MISALIGNED[3:0]
      : is_illegal    ? CAUSE_ILLEGAL_INSTRUCTION[3:0]
      : is_ecall      ? CAUSE_ENVIRONMENT_CALL_FROM_M_MODE[3:0]
      : CAUSE_BREAKPOINT[3:0];
    assign lane_value[lane] = (lane_fetch_fault || pc_misaligned || is_ebreak) ? pc_i[lane]
      : is_illegal ? instruction_i[lane] : 32'd0;

    assign executable_instruction[lane] = lane_fault[lane] ? 32'h00000013 : instruction_i[lane];
    assign payload[lane]                = {lane_fault[lane] ? 32'd0 : pc_i[lane], executable_instruction[lane]};
    assign decoded[lane]                = lane_fault[lane] ? NOP_DECODED : raw_decoded;
    assign system_op[lane]              = !lane_fault[lane]
      && (decoded[lane].op inside {OP_CSR, OP_MRET, OP_WFI, OP_FENCE, OP_FENCE_I});
    assign memory_op[lane]              = !lane_fault[lane] && decoded[lane].op inside {OP_LOAD, OP_STORE};
    assign cfi[lane]                    = decoded[lane].op inside {OP_BRANCH, OP_JAL, OP_JALR};
    assign muldiv_op[lane]              = !lane_fault[lane] && decoded[lane].op == OP_MULDIV;
    assign supported[lane]              = lane_fault[lane]
      || ((cfi[lane] || serial_op[lane] || muldiv_op[lane] || decoded[lane].op inside {OP_ALU, OP_LUI, OP_AUIPC})
          && pc_i[lane][1:0] == 2'b00);
    assign rs1[lane]      = decoded[lane].rs1;
    assign rs2[lane]      = decoded[lane].rs2;
    assign rd[lane]       = decoded[lane].rd;
    assign eligible[lane] = cfi[lane] ? 2'b01 : (memory_op[lane] || muldiv_op[lane]) ? 2'b10 : 2'b11;
  end

  // ============================================================================
  // FAULT METADATA AND BRANCH PREDICTION TABLES
  // ============================================================================
  always_ff @(posedge clk_i) begin
    for (int lane = 0; lane < 2; lane++) begin
      automatic logic [4:0] slot = allocate_id[lane][4:0];
      if (allocate_accept_o[lane]) begin
        fault_q[slot] <= lane_fault[lane];
        if (lane_fault[lane]) begin
          fault_cause_q[slot] <= lane_cause[lane];
          fault_value_q[slot] <= lane_value[lane];
        end
      end
      if (allocate_accept_o[lane] && cfi[lane]) begin
        prediction_pc_q[allocate_checkpoint]         <= predicted_pc_i[lane];
        prediction_taken_q[allocate_checkpoint]      <= predicted_taken_i[lane];
        prediction_checkpoint_q[allocate_checkpoint] <= predicted_checkpoint_i[lane];
      end
    end
  end

  always_comb begin
    complete_payload = producer_complete;
    for (int lane = 0; lane < 2; lane++) begin
      automatic logic [4:0] slot = completion_id[lane][4:0];
      if (fault_q[slot]) begin
        complete_payload[lane]            = '0;
        complete_payload[lane].trap       = 1'b1;
        complete_payload[lane].trap_cause = fault_cause_q[slot];
        complete_payload[lane].trap_value = fault_value_q[slot];
      end
    end
  end

  // ============================================================================
  // EXECUTION PRODUCERS
  // ============================================================================
  wire producer0_busy;
  wire unused_producer0_busy = producer0_busy;

  control_flow_pipeline producer0 (
    .clk_i             (clk_i),
    .rst_i             (rst_i),
    .flush_i           (producer_flush),
    .launch_i          (launch[0]),
    .ready_o           (producer_ready[0]),
    .busy_o            (producer0_busy),
    .id_i              (stage_id_q[0]),
    .instruction_i     (stage_payload_q[0][31:0]),
    .pc_i              (stage_payload_q[0][63:32]),
    .source1_i         (stage_data_q[0][31:0]),
    .source2_i         (stage_data_q[0][63:32]),
    .predicted_taken_i (prediction_taken_q[stage_checkpoint_q]),
    .predicted_pc_i    (prediction_pc_q[stage_checkpoint_q]),
    .valid_o           (completion_valid[0]),
    .id_o              (completion_id[0]),
    .complete_o        (producer_complete[0]),
    .result_o          (early_result[0]),
    .held_o            (held0),
    .recover_pending_o (recover_pending),
    .take_i            (completion_accept[0]),
    .resolve_valid_o   (resolve_valid),
    .mispredict_o      (resolve_mispredict_o),
    .next_pc_o         (resolve_pc_o),
    .resolve_take_i    (resolve_accept_o)
  );

  alu_pipeline producer1 (
    .clk_i         (clk_i),
    .rst_i         (rst_i),
    .flush_i       (producer_flush || cancel_alu1),
    .launch_i      (launch[1] && !lsu_issue),
    .ready_o       (alu1_ready),
    .id_i          (stage_id_q[1]),
    .instruction_i (stage_payload_q[1][31:0]),
    .pc_i          (stage_payload_q[1][63:32]),
    .source1_i     (stage_data_q[1][31:0]),
    .source2_i     (stage_data_q[1][63:32]),
    .valid_o       (alu1_valid),
    .id_o          (alu1_id),
    .rd_value_o    (alu1_rd_value),
    .result_o      (early_result[1]),
    .held_o        (held[1]),
    .take_i        (completion_accept[1] && !lsu_complete)
  );

  muldiv_unit muldiv (
    .clk_i          (clk_i),
    .rst_i          (rst_i),
    .flush_i        (producer_flush),
    .recover_i      (branch_recover),
    .recover_slot_i (resolve_id[4:0]),
    .head_slot_i    (head_id[4:0]),
    .launch_i       (muldiv_issue),
    .id_i           (stage_id_q[1]),
    .instruction_i  (stage_payload_q[1][31:0]),
    .source1_i      (stage_data_q[1][31:0]),
    .source2_i      (stage_data_q[1][63:32]),
    .take_i         (completion_accept[1] && !memory_complete && muldiv_valid),
    .ready_o        (muldiv_ready),
    .valid_o        (muldiv_valid),
    .id_o           (muldiv_id),
    .rd_value_o     (muldiv_rd_value),
    .held_o         (held[2])
  );

  // ============================================================================
  // ROB-HEAD SYSTEM AND MEMORY SERVICE
  // ============================================================================
  wire descriptor_busy, killed, owner_valid, system_offer, system_trap_valid;
  wire clean_request, clean_done;
  wire [5:0]  system_serial_id, system_id;
  wire [31:0] system_serial_rd_value, system_serial_next_pc, system_instruction;
  wire [5:0]  dispatch_source;
  wire [11:0] lsu_head_sources;
  wire [31:0] lsu_head_instruction;

  wire memory_head = lsu_head_memory;
  assign system_sources  = memory_read ? lsu_head_sources : {6'd0, dispatch_source};
  assign serial_offer    = system_offer || memory_serial_offer;
  assign serial_id       = memory_serial_owner ? memory_serial_id : system_serial_id;
  assign serial_rd_value = memory_serial_owner ? memory_serial_rd_value : system_serial_rd_value;
  assign serial_next_pc  = memory_serial_owner ? memory_serial_next_pc : system_serial_next_pc;

  // registered trap offers follow head preparation by one cycle and persist until acceptance or cancel.
  logic trap_armed_q;
  wire trap_prepared          = system_trap_valid && (!memory_head || memory_trap_ready);
  wire system_trap_valid_live = trap_armed_q && running_i;
  wire backend_trap_ready     = system_trap_valid_live && running_i;
  always_ff @(posedge clk_i) trap_armed_q <= !rst_i && trap_prepared && !trap_accept_o;

  head_dispatch dispatch (
    .clk_i               (clk_i),
    .rst_i               (rst_i),
    .flush_i             (trap_accept_o || !running_i),
    .hold_i              (fault_pending || !running_i || recover_hold),
    .valid_i             (selected),
    .system_i            (system_op),
    .memory_i            (memory_op),
    .cfi0_i              (cfi[0]),
    .instruction_i       (instruction_i[0]),
    .pc_i                (pc_i[0]),
    .dispatch_valid_o    (admitted),
    .dispatch_solo_o     (dispatch_solo),
    .allocate_accept_i   (allocate_accept_o),
    .allocate_id_i       (allocate_id[0]),
    .source1_i           (rename_source1),
    .head_valid_i        (head_valid),
    .head_id_i           (head_id),
    .head_pc_i           (head_pc),
    .recover_i           (branch_recover),
    .recover_slot_i      (resolve_id[4:0]),
    .retire_accept_i     (serial_accept && !memory_serial_offer),
    .retire_id_i         (serial_id),
    .busy_o              (descriptor_busy),
    .owner_valid_o       (owner_valid),
    .killed_o            (killed),
    .owner_id_o          (system_id),
    .owner_instruction_o (system_instruction),
    .owner_source_o      (dispatch_source)
  );

  head_system_controller head (
    .clk_i                 (clk_i),
    .rst_i                 (rst_i),
    .cancel_i              (!running_i),
    .retire_accept_i       (retire_accept_o),
    .head_valid_i          (head_valid),
    .head_id_i             (head_id),
    .head_pc_i             (head_pc),
    .system_valid_i        (owner_valid),
    .system_id_i           (system_id),
    .instruction_i         (system_instruction),
    .source_ready_i        (read_ready[0]),
    .source_i              (head_data_q[31:0]),
    .order_ready_i         (!memory_busy),
    .prepare_o             (system_prepare),
    .busy_o                (system_busy),
    .fault_valid_i         (fault_pending),
    .fault_i               (fault_info),
    .serial_offer_o        (system_offer),
    .serial_id_o           (system_serial_id),
    .serial_rd_value_o     (system_serial_rd_value),
    .serial_next_pc_o      (system_serial_next_pc),
    .serial_accept_i       (serial_accept && system_offer),
    .illegal_offer_o       (illegal_offer),
    .illegal_id_o          (illegal_id),
    .illegal_instruction_o (illegal_instruction),
    .illegal_accept_i      (illegal_accept),
    .trap_valid_o          (system_trap_valid),
    .trap_accept_i         (trap_accept_o),
    .redirect_o            (system_redirect_o),
    .redirect_pc_o         (system_redirect_pc_o),
    .clean_done_i          (clean_done),
    .clean_o               (clean_request),
    .invalidate_o          (icache_invalidate_o),
    .fence_i_o             (fetch_hold_o)
  );

  wire head_busy, head_fatal, head_request_valid, head_request_ready, head_response_valid, head_response_ready;
  memory_protocol_pkg::mem_request_t head_request;
  wire lsu_busy, lsu_fatal, store_buffer_full, store_buffer_pending, head_committed;
  wire [31:0] head_committed_address, head_committed_data;
  wire [3:0]  head_committed_mask;

  head_memory_controller memory_head_controller (
    .clk_i                  (clk_i),
    .rst_i                  (rst_i),
    .recovery_i             (recover_hold || fault_pending),
    .cancel_i               (1'b0),
    .memory_valid_i         (lsu_head_memory && running_i),
    .memory_id_i            (head_id),
    .instruction_i          (lsu_head_instruction),
    .pc_i                   (head_pc),
    .head_valid_i           (head_valid),
    .head_id_i              (head_id),
    .head_pc_i              (head_pc),
    .source_ready_i         (read_ready),
    .source1_i              (head_data_q[31:0]),
    .source2_i              (head_data_q[63:32]),
    .read_request_o         (memory_read),
    .busy_o                 (head_busy),
    .serial_offer_o         (memory_serial_offer),
    .serial_owner_o         (memory_serial_owner),
    .serial_id_o            (memory_serial_id),
    .serial_rd_value_o      (memory_serial_rd_value),
    .serial_next_pc_o       (memory_serial_next_pc),
    .serial_accept_i        (serial_accept && memory_serial_offer),
    .fault_offer_o          (memory_fault_offer),
    .fault_id_o             (memory_fault_id),
    .fault_cause_o          (memory_fault_cause),
    .fault_value_o          (memory_fault_value),
    .fault_accept_i         (raw_q && memory_fault_offer && backend_complete_accept[0]),
    .trap_ready_o           (memory_trap_ready),
    .trap_accept_i          (trap_accept_o && memory_head),
    .store_buffer_full_i    (store_buffer_full),
    .store_buffer_pending_i (store_buffer_pending),
    .committed_o            (head_committed),
    .committed_address_o    (head_committed_address),
    .committed_data_o       (head_committed_data),
    .committed_mask_o       (head_committed_mask),
    .irrevocable_o          (memory_irrevocable),
    .fatal_o                (head_fatal),
    .request_valid_o        (head_request_valid),
    .request_ready_i        (head_request_ready),
    .request_o              (head_request),
    .response_valid_i       (head_response_valid),
    .response_ready_o       (head_response_ready),
    .response_i             (data_response_i)
  );

  assign memory_busy    = head_busy || lsu_busy;
  assign memory_fatal_o = head_fatal || lsu_fatal;

  load_store_unit lsu (
    .clk_i                  (clk_i),
    .rst_i                  (rst_i),
    .flush_i                (producer_flush),
    .recover_i              (branch_recover),
    .recover_slot_i         (resolve_id[4:0]),
    .head_valid_i           (head_valid),
    .head_id_i              (head_id),
    .head_step_i            (retire_accept_o),
    .allocate_valid_i       (admitted[0]),
    .allocate_memory_i      (memory_op[0]),
    .allocate_store_i       (decoded[0].op == OP_STORE),
    .allocate_ready_o       (lsu_allocate_ready),
    .allocate_i             (allocate_accept_o),
    .allocate_id_i          (allocate_id),
    .allocate_instruction_i (instruction_i[0]),
    .allocate_sources_i     ({rename_source2, rename_source1}),
    .issue_i                (memory_issue),
    .issue_id_i             (stage_id_q[1]),
    .issue_destination_i    (stage_destination_q[1]),
    .issue_instruction_i    (stage_payload_q[1][31:0]),
    .source1_i              (stage_data_q[1][31:0]),
    .source2_i              (stage_data_q[1][63:32]),
    .retire_i               (retire_accept_o[0]),
    .clean_i                (clean_request),
    .clean_done_o           (clean_done),
    .store_buffer_full_o    (store_buffer_full),
    .store_buffer_pending_o (store_buffer_pending),
    .head_memory_o          (lsu_head_memory),
    .head_instruction_o     (lsu_head_instruction),
    .head_sources_o         (lsu_head_sources),
    .committed_valid_i      (head_committed),
    .committed_address_i    (head_committed_address),
    .committed_data_i       (head_committed_data),
    .committed_mask_i       (head_committed_mask),
    .complete_valid_o       (memory_complete),
    .complete_id_o          (lsu_complete_id),
    .complete_destination_o (lsu_complete_destination),
    .complete_rd_value_o    (lsu_rd_value),
    .complete_take_i        (completion_accept[1] && memory_complete),
    .busy_o                 (lsu_busy),
    .fatal_o                (lsu_fatal),
    .head_request_valid_i   (head_request_valid),
    .head_request_ready_o   (head_request_ready),
    .head_request_i         (head_request),
    .head_response_valid_o  (head_response_valid),
    .head_response_ready_i  (head_response_ready),
    .request_valid_o        (data_request_valid_o),
    .request_ready_i        (data_request_ready_i),
    .request_o              (data_request_o),
    .response_valid_i       (data_response_valid_i),
    .response_ready_o       (data_response_ready_o),
    .response_i             (data_response_i)
  );

  wire unused_descriptor_busy = descriptor_busy;

  // ============================================================================
  // RENAME, ISSUE, AND RETIREMENT
  // ============================================================================
  rename_issue_rob backend (
    .queue_skip_i         (system_op),
    .head_source_i        (system_sources),
    .serial_offer_i       (serial_offer),
    .serial_id_i          (serial_id),
    .serial_rd_value_i    (serial_rd_value),
    .serial_next_pc_i     (serial_next_pc),
    .serial_accept_o      (serial_accept),
    .clk_i                (clk_i),
    .rst_i                (rst_i),
    .running_i            (running_i),
    .resources_ready_i    ((admitted & ~supported) == 0 && lsu_allocate_ready),
    .valid_i              (admitted),
    .cfi_i                (cfi),
    .solo_i               (dispatch_solo),
    .rs1_i                (rs1),
    .rs2_i                (rs2),
    .rd_i                 (rd),
    .pc_i                 (pc_i),
    .eligible_i           (eligible),
    .payload_i            (payload),
    .allocate_accept_o    (allocate_accept_o),
    .allocate_id_o        (allocate_id),
    .source1_o            (rename_source1),
    .source2_o            (rename_source2),
    .complete_offer_i     (backend_complete_offer),
    .complete_solo_i      (backend_complete_solo),
    .complete_id_i        (backend_complete_id),
    .complete_i           (backend_complete),
    .complete_accept_o    (backend_complete_accept),
    .resolve_offer_i      (resolve_valid),
    .resolve_grant_i      (running_i && !head_owned),
    .recover_hold_i       (recover_hold),
    .mispredict_i         (resolve_mispredict_o),
    .resolve_id_i         (resolve_id),
    .resolve_accept_o     (resolve_accept_o),
    .branch_recover_o     (branch_recover),
    .retire_accept_o      (retire_accept_o),
    .retire_info_o        (retire_info_o),
    .trap_ready_i         (backend_trap_ready),
    .trap_valid_o         (fault_pending),
    .trap_accept_o        (trap_accept_o),
    .trap_info_o          (fault_info),
    .port_ready_i         (~wait_valid_q),
    .issue_o              (issue),
    .issue_id_o           (issue_id),
    .issue_destination_o  (issue_destination),
    .early_valid_i        (early_valid_all),
    .early_destination_i  (early_destination),
    .read_early_i         (read_early),
    .issue_source_o       (issue_source),
    .issue_payload_o      (issue_payload),
    .read_data_o          (read_data),
    .head_data_o          (head_data_now),
    .head_ready_o         (head_ready_now),
    .head_valid_o         (head_valid),
    .head_id_o            (head_id),
    .head_pc_o            (head_pc),
    .checkpoint_id_o      (allocate_checkpoint),
    .issue_checkpoint_o   (issue_checkpoint),
    .resolve_checkpoint_o (resolve_checkpoint)
  );

  // ============================================================================
  // ASSERTIONS
  // ============================================================================
`ifndef SYNTHESIS
  always_ff @(posedge clk_i) begin
    if (!rst_i) begin
      assert (valid_i != 2'b10) else $fatal(1, "CF_BACKEND_PREFIX");
      for (int lane = 0; lane < 2; lane++)
        assert (!(admitted[lane] && !supported[lane])) else $fatal(1, "CF_UNSUPPORTED");
      assert (!resolve_accept_o || (resolve_valid && running_i)) else $fatal(1, "CF_BACKEND_RESOLVE");
      assert (!branch_recover || (allocate_accept_o == 0 && issue == 0 && retire_accept_o == 0))
        else $fatal(1, "CF_BACKEND_RECOVERY");
      assert ((issue & wait_valid_q) == 0) else $fatal(1, "CF_STAGE_CAPACITY");
      assert (!held[3] || lsu_complete_destination == issued_destination_q[lsu_complete_id[4:0]])
        else $fatal(1, "CF_HELD_DESTINATION");
      assert (!raw_offer || raw_id == head_id) else $fatal(1, "CF_HEAD_FAULT_IDENTITY");
      assert (!(system_busy && branch_recover)) else $fatal(1, "CF_SYSTEM_RECOVERY");
      assert (!system_trap_valid_live || trap_prepared) else $fatal(1, "CF_TRAP_ARMED");
      assert (!(system_offer && memory_serial_offer) && !(illegal_offer && memory_fault_offer))
        else $fatal(1, "CF_HEAD_EXCLUSIVE");
      assert (!memory_irrevocable || !branch_recover) else $fatal(1, "CF_MEMORY_RECOVERY");
      assert (!killed || !system_prepare) else $fatal(1, "CF_SYSTEM_CANCEL");
      assert (trap_accept_o == (system_trap_valid_live && running_i))
        else $fatal(1, "CF_TRAP_ATOMIC");
      assert (!(system_offer && memory_serial_offer)
          && (!memory_serial_offer || memory_serial_owner) && (!system_offer || !memory_serial_owner))
        else $fatal(1, "SERIAL_PAYLOAD_OWNER");
      assert ((!memory_serial_offer || (serial_id == memory_serial_id
          && serial_rd_value == memory_serial_rd_value && serial_next_pc == memory_serial_next_pc))
          && (!system_offer || (serial_id == system_serial_id
          && serial_rd_value == system_serial_rd_value && serial_next_pc == system_serial_next_pc)))
        else $fatal(1, "SERIAL_PAYLOAD_ROUTE");
    end
  end
`endif
endmodule
`default_nettype wire
