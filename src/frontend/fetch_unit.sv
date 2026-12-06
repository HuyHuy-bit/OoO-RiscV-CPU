`default_nettype none
// Two-wide predicted fetch with retained lines, next-line prefetch, and L1 instruction cache.
module fetch_unit (
  // clock and control
  input  wire                             clk_i, rst_i, enable_i,
  // redirect
  input  wire                             redirect_i,
  input  wire [31:0]                      redirect_pc_i,
  // fence.i
  input  wire                             invalidate_i,
  input  wire                             hold_i,
  // instruction memory port
  input  wire                             request_ready_i,
  input  wire                             response_valid_i,
  input  memory_protocol_pkg::mem_response_t response_i,
  // consumer
  input  wire [1:0]                       take_i,
  // mispredict repair
  input  wire                             repair_i,
  input  wire [35:0]                      repair_checkpoint_i,
  // retirement
  input  wire [1:0]                       retire_i,
  input  core_pkg::cfi_info_t [1:0]       retire_cfi_i,
  input  wire [1:0][31:0]                 retire_pc_i, retire_next_i,

  // instruction memory port
  output wire                             request_valid_o,
  output memory_protocol_pkg::mem_request_t request_o,
  output wire                             response_ready_o,
  // delivered lanes
  output logic [1:0]                      valid_o,
  output logic [1:0][31:0]                pc_o,
  output wire  [1:0][31:0]                instruction_o,
  // frontend fault
  output wire                             fault_o,
  output wire  [3:0]                      fault_cause_o,
  // status
  output wire                             busy_o,
  output logic                            fatal_o,
  // prediction
  output wire  [1:0]                      predict_taken_o,
  output wire  [1:0][31:0]                predict_pc_o,
  output wire  [1:0][35:0]                predict_checkpoint_o
);

  import memory_protocol_pkg::*;
  import platform_pkg::*;
  import core_pkg::executable;

  // ============================================================================
  // CONFIGURATION AND STATE
  // ============================================================================
  localparam int L0_LINES = 4;
  localparam int LINES    = L0_LINES + 2;
  localparam int PTR_BITS = $clog2(LINES);

  typedef enum logic [2:0] {RUN, REQUEST, RESPONSE, FAULT, STOP} state_e;

  state_e state_q;
  logic [31:0] pc_q;
  logic        misaligned_q;
  logic [26:0] request_line_q;
  wire active = !rst_i && !fatal_o;
  // compute PC+4 and PC+8 before late lane selection; the sliced +8 preserves separate adders.
  wire [31:0] fall_through = take_i[1] ? {pc_q[31:3] + 29'd1, pc_q[2:0]} : pc_q + 32'd4;
  wire [1:0]       taken;
  wire [1:0][31:0] target;
  wire deliver, faulted;
  wire [255:0]     line;
  wire [1:0][31:0] ahead_target;
  wire targets_ready;
  wire [2:0]       next_word = pc_q[4:2] + 3'd1;
  wire [1:0][31:0] words     = {line[32*next_word +: 32], line[32*pc_q[4:2] +: 32]};

  // ----------------------------------------------------------------------------
  // demand PC check
  task automatic check_pc(output logic fault);
    misaligned_q <= pc_q[1:0] != 0;
    fault = pc_q[1:0] != 0 || !executable(pc_q);
    if (!fault) request_line_q <= pc_q[31:5];
  endtask

  // ============================================================================
  // BRANCH PREDICTION
  // ============================================================================
  branch_predictor predictor (
    .clk_i               (clk_i),
    .rst_i               (rst_i),
    .pc_i                (pc_o),
    .instruction_i       (words),
    .target_i            (ahead_target),
    .taken_o             (taken),
    .target_o            (target),
    .take_i              (take_i & {2{deliver}}),
    .checkpoint_o        (predict_checkpoint_o),
    .redirect_i          (redirect_i),
    .repair_i            (repair_i),
    .repair_checkpoint_i (repair_checkpoint_i),
    .retire_i            (retire_i),
    .retire_cfi_i        (retire_cfi_i),
    .retire_pc_i         (retire_pc_i),
    .retire_next_i       (retire_next_i)
  );

  // fetch delivery ends at the first predicted-taken lane.
  assign predict_taken_o = taken & valid_o & {2{deliver}};
  assign predict_pc_o[0] = predict_taken_o[0] ? target[0] : pc_o[0] + 32'd4;
  assign predict_pc_o[1] = predict_taken_o[1] ? target[1] : pc_o[1] + 32'd4;
  wire last = take_i[1];
  wire jump = predict_taken_o[last];
  wire [31:0] jump_pc = target[last];

  // suppress next-line prefetch when a remaining backward branch or jump may reuse this line.
  logic loop_back;
  always_comb begin
    loop_back = 0;
    for (int w = 0; w < 8; w++)
      if (3'(w) >= pc_q[4:2] && line[32*w+31] && line[32*w +: 7] inside {7'h63, 7'h6f}) loop_back = 1;
  end

  // ============================================================================
  // INSTRUCTION DELIVERY AND FRONTEND FAULTS
  // ============================================================================
  assign fault_o       = faulted;
  assign fault_cause_o = misaligned_q ? CAUSE_INSTRUCTION_ADDRESS_MISALIGNED[3:0]
                                      : CAUSE_INSTRUCTION_ACCESS_FAULT[3:0];
  assign instruction_o = deliver ? words : '0;

  always_comb begin
    valid_o = '0;
    pc_o[0] = pc_q;
    pc_o[1] = pc_q + 32'd4;
    if (active && !redirect_i) begin
      if (deliver) begin
        valid_o = pc_q[4:2] == 3'd7 ? 2'b01 : 2'b11;
        if (taken[0]) valid_o = 2'b01;
        if (!targets_ready) begin
          if (words[0][6:0] inside {7'h63, 7'h6f}) valid_o = 2'b00;
          else if (words[1][6:0] inside {7'h63, 7'h6f}) valid_o = 2'b01;
        end
      end else if (faulted) valid_o = 2'b01;
    end
  end

  // ============================================================================
  // L0 RETAINED LINES AND L1 INSTRUCTION CACHE
  // ============================================================================
  logic [LINES-1:0]       valid_q, decoded_q;
  logic [26:0]            line_q [LINES];
  logic [255:0]           data_q [LINES];
  // register per-word branch/JAL targets after installation to keep adders before word selection.
  logic [7:0][31:1]       target_q [LINES];
  logic                   fresh_q;
  logic [PTR_BITS-1:0]    fresh_slot_q;
  logic [7:0][31:1]       fresh_target;

  always_comb for (int w = 0; w < 8; w++) begin
    automatic logic [31:0] ins = data_q[fresh_slot_q][32*w +: 32];
    fresh_target[w] = {line_q[fresh_slot_q], 3'(w), 1'b0}
      + (ins[6:0] == 7'h6f ? {{12{ins[31]}}, ins[19:12], ins[20], ins[30:21]}
                           : {{20{ins[31]}}, ins[7], ins[30:25], ins[11:8]});
  end

  logic [PTR_BITS-1:0] ptr_q;
  logic [26:0]         check_line_q;
  logic                check_q, hold_q, offered_q, redirect_q;
  wire ic_hit, ic_miss, ic_fill, ic_fill_fault, ic_prefetch_ready, ic_prefetch_hit, ic_busy, ic_fatal;
  wire cache_request_valid, ic_response_ready;
  wire [255:0] ic_hit_data, ic_fill_data;
  wire [26:0]  ic_fill_line;
  wire [26:0]  next_line = pc_q[31:5] + 27'd1;
  logic [LINES-1:0] here, next_held, check_held;
  logic [255:0]     here_data;
  logic [7:0][31:1] here_target;

  always_comb begin
    here_data   = '0;
    here_target = '0;
    for (int n = 0; n < LINES; n++) begin
      here[n]       = valid_q[n] && line_q[n] == pc_q[31:5];
      next_held[n]  = valid_q[n] && line_q[n] == next_line;
      check_held[n] = valid_q[n] && line_q[n] == check_line_q;
      if (here[n]) here_data   |= data_q[n];
      if (here[n]) here_target |= target_q[n];
    end
  end

  assign line            = here_data;
  assign ahead_target[0] = {here_target[pc_q[4:2]], 1'b0};
  assign ahead_target[1] = {here_target[next_word], 1'b0};
  assign deliver         = state_q == RUN && here != 0 && pc_q[1:0] == 0;
  assign targets_ready   = (here & decoded_q) != 0;
  assign faulted         = state_q == FAULT;

  wire lookup = state_q == RUN && here == 0 && enable_i && !redirect_i && pc_q[1:0] == 0 && executable(pc_q);
  wire offer  = deliver && !check_q && enable_i && !loop_back && next_held == 0
    && executable({next_line, 5'd0}) && ic_prefetch_ready;
  wire fill = state_q == RESPONSE && here == 0 && (ic_fill || ic_fill_fault) && ic_fill_line == request_line_q;
  wire demand_install = (state_q == REQUEST && here == 0 && ic_hit) || (fill && !ic_fill_fault);
  wire check_install  = check_q && ic_prefetch_hit && check_held == 0 && !demand_install;
  // the oldest line goes, but never the one pc_q is in.
  wire [PTR_BITS-1:0] after = ptr_q == PTR_BITS'(LINES - 1) ? '0 : ptr_q + 1'b1;
  wire [PTR_BITS-1:0] slot  = here[ptr_q] ? after : ptr_q;
  // fence.i holds back a new request; one already offered stays offered.
  wire hold = hold_q && !offered_q;

  l1_icache cache (
    .clk_i                (clk_i),
    .rst_i                (rst_i),
    .invalidate_i         (invalidate_i),
    .lookup_valid_i       (lookup),
    .lookup_line_i        (pc_q[31:5]),
    .prefetch_valid_i     (offer),
    .prefetch_line_i      (next_line),
    .prefetch_cancel_i    (redirect_q),
    .mem_request_ready_i  (request_ready_i && !hold),
    .mem_response_valid_i (response_valid_i),
    .mem_response_i       (response_i),
    .hit_valid_o          (ic_hit),
    .hit_data_o           (ic_hit_data),
    .miss_o               (ic_miss),
    .fill_valid_o         (ic_fill),
    .fill_data_o          (ic_fill_data),
    .fill_fault_o         (ic_fill_fault),
    .fill_line_o          (ic_fill_line),
    .prefetch_ready_o     (ic_prefetch_ready),
    .prefetch_hit_o       (ic_prefetch_hit),
    .busy_o               (ic_busy),
    .fatal_o              (ic_fatal),
    .mem_request_valid_o  (cache_request_valid),
    .mem_request_o        (request_o),
    .mem_response_ready_o (ic_response_ready)
  );

  assign request_valid_o  = active && cache_request_valid && !hold;
  assign response_ready_o = active && ic_response_ready;
  assign busy_o           = active && ic_busy;

  // ----------------------------------------------------------------------------
  // fence.i request hold
  always_ff @(posedge clk_i) begin
    if (rst_i) {hold_q, offered_q, redirect_q} <= '0;
    else begin
      hold_q     <= hold_i;
      redirect_q <= redirect_i;
      offered_q  <= request_valid_o && !request_ready_i;
    end
  end

  // ----------------------------------------------------------------------------
  // state, line installation, and redirect handling
  always_ff @(posedge clk_i) begin
    if (rst_i) begin
      state_q      <= RUN;
      pc_q         <= RESET_PC;
      valid_q      <= '0;
      ptr_q        <= '0;
      check_q      <= 0;
      fresh_q      <= 0;
      misaligned_q <= 0;
      fatal_o      <= 0;
    end else if (!fatal_o) begin
      if (ic_fatal) fatal_o <= 1;
      case (state_q)
        RUN: if (deliver) begin
          if (take_i[0] && !redirect_i) pc_q <= jump ? jump_pc : fall_through;
        end else if (enable_i && !redirect_i) begin
          automatic logic fault;
          check_pc(fault);
          state_q <= fault ? FAULT : REQUEST;
        end
        REQUEST: state_q <= here == 0 && !ic_hit && ic_miss ? RESPONSE : RUN;
        RESPONSE: if (here != 0) state_q <= RUN;
        else if (fill) begin
          misaligned_q <= 0;
          state_q      <= ic_fill_fault ? FAULT : RUN;
        end
        FAULT: if (take_i[0] && !redirect_i) state_q <= STOP;
        default: ;
      endcase
      if (offer && !redirect_i) begin
        check_line_q <= next_line;
        check_q      <= 1;
      end else if (check_q && (ic_prefetch_hit || ic_prefetch_ready)) check_q <= 0;
      fresh_q      <= demand_install || check_install;
      fresh_slot_q <= slot;
      if (fresh_q) begin
        target_q[fresh_slot_q]  <= fresh_target;
        decoded_q[fresh_slot_q] <= 1;
      end
      if (demand_install || check_install) begin
        valid_q[slot]   <= 1;
        decoded_q[slot] <= 0;
        line_q[slot]    <= check_install ? check_line_q : request_line_q;
        data_q[slot]    <= fill ? ic_fill_data : ic_hit_data;
        ptr_q           <= slot == PTR_BITS'(LINES - 1) ? '0 : slot + 1'b1;
      end
      // every redirect but a mispredict repair drops the held lines.
      if (redirect_i) begin
        if (!repair_i) valid_q <= '0;
        pc_q    <= redirect_pc_i;
        check_q <= 0;
        state_q <= RUN;
      end
    end
  end

  // ============================================================================
  // ASSERTIONS
  // ============================================================================
`ifndef SYNTHESIS
  logic reset_seen_q;
  initial reset_seen_q = 1'b0;
  always_ff @(posedge clk_i) if (rst_i) reset_seen_q <= 1'b1;

  always_ff @(posedge clk_i) begin
    if (!rst_i)
      assert (!(take_i[1] && !take_i[0]) && (take_i & ~valid_o) == 0) else $fatal(1, "FETCH_PREFIX");
    if (!rst_i && reset_seen_q)
      for (int a = 0; a < LINES; a++) for (int b = a + 1; b < LINES; b++)
        assert (!(valid_q[a] && valid_q[b] && line_q[a] == line_q[b])) else $fatal(1, "FETCH_LINE_DUPLICATE");
    if (!rst_i) for (int lane = 0; lane < 2; lane++) begin
      automatic logic [31:0] ins = words[lane];
      if (valid_o[lane] && deliver && ins[6:0] inside {7'h63, 7'h6f})
        assert (ahead_target[lane] == pc_o[lane]
            + (ins[6:0] == 7'h6f ? {{12{ins[31]}}, ins[19:12], ins[20], ins[30:21], 1'b0}
                                 : {{20{ins[31]}}, ins[7], ins[30:25], ins[11:8], 1'b0}))
          else $fatal(1, "FETCH_TARGET_STALE");
    end
  end
`endif
endmodule
`default_nettype wire
