`default_nettype none
// TAGE direction, eight-entry return stack, and retired JALR targets.
module branch_predictor (
  // clock and reset
  input  wire                      clk_i, rst_i,
  // fetched lanes
  input  wire [1:0][31:0]          pc_i, instruction_i, target_i,
  // delivery and recovery
  input  wire [1:0]                take_i,
  input  wire                      redirect_i, repair_i,
  input  wire [35:0]               repair_checkpoint_i,
  // retirement
  input  wire [1:0]                retire_i,
  input  core_pkg::cfi_info_t [1:0] retire_cfi_i,
  input  wire [1:0][31:0]          retire_pc_i, retire_next_i,

  // prediction
  output logic [1:0]               taken_o,
  output logic [1:0][31:0]         target_o,
  output logic [1:0][35:0]         checkpoint_o
);

  import core_pkg::cfi_info_t;
  import core_pkg::is_call;
  import core_pkg::is_return;

  // ============================================================================
  // STATE
  // ============================================================================
  localparam int HISTORY_BITS    = 32;
  localparam int CHECKPOINT_BITS = HISTORY_BITS + 4;

  logic [HISTORY_BITS-1:0] ghr_q, commit_ghr_q;
  logic [2:0]              ras_ptr_q, commit_ptr_q;
  logic [7:0][31:0]        ras_q;
  logic [63:0][31:2]       jalr_target_q;
  logic [63:0]             jalr_valid_q;

  // ============================================================================
  // DIRECTION PREDICTION
  // ============================================================================
  wire [1:0] tage_taken, update, outcome;
  logic [1:0][HISTORY_BITS-1:0] train_history;

  for (genvar lane = 0; lane < 2; lane++) begin : ports
    assign update[lane]  = retire_i[lane] && retire_cfi_i[lane].is_branch;
    assign outcome[lane] = retire_next_i[lane] != retire_pc_i[lane] + 32'd4;
  end

  tage_predictor direction (
    .clk_i            (clk_i),
    .rst_i            (rst_i),
    .lookup_pc_i      ({pc_i[1][17:2], pc_i[0][17:2]}),
    .lookup_history_i (ghr_q),
    .lookup_taken_o   (tage_taken),
    .update_valid_i   (update),
    .update_taken_i   (outcome),
    .update_pc_i      ({retire_pc_i[1][17:2], retire_pc_i[0][17:2]}),
    .update_history_i (train_history)
  );

  // ============================================================================
  // LANE-ORDERED PREDICTION
  // ============================================================================
  // lane-ordered prediction and speculative history; at most one stack operation per cycle.
  logic [HISTORY_BITS-1:0] ghr_next;
  logic [2:0]              ptr_next, push_slot;
  logic                    push;
  logic [31:0]             push_value;

  always_comb begin
    automatic logic [HISTORY_BITS-1:0] g = ghr_q;
    automatic logic [2:0] p = ras_ptr_q;
    automatic logic stack_used = 0;
    push       = 0;
    push_slot  = 0;
    push_value = 0;
    ghr_next   = ghr_q;
    ptr_next   = ras_ptr_q;
    for (int lane = 0; lane < 2; lane++) begin
      automatic logic [31:0] pc = pc_i[lane];
      automatic logic [31:0] branch = {{20{instruction_i[lane][31]}}, instruction_i[lane][7],
                                       instruction_i[lane][30:25], instruction_i[lane][11:8], 1'b0};
      automatic logic [6:0]  op        = instruction_i[lane][6:0];
      automatic logic [4:0]  rd        = instruction_i[lane][11:7];
      automatic logic [4:0]  rs1       = instruction_i[lane][19:15];
      automatic logic        is_branch = op == 7'h63;
      automatic logic        is_jalr   = op == 7'h67;
      automatic logic        ret_op    = is_return(is_jalr, rd, rs1);
      automatic logic        call_op   = is_call(op == 7'h6f || is_jalr, rd);
      target_o[lane] = is_jalr
        ? (ret_op ? ras_q[p - 3'd1] : {jalr_target_q[pc[7:2]], 2'b00})
        : target_i[lane];
      taken_o[lane] = (op == 7'h6f || (is_branch && tage_taken[lane])
          || (is_jalr && (ret_op || jalr_valid_q[pc[7:2]])))
        && target_o[lane][1:0] == 2'b00;
      // history records departure from fall-through; a branch to pc+4 counts as not taken.
      if (is_branch) g = {g[HISTORY_BITS-2:0], taken_o[lane] && branch != 32'd4};
      if (!stack_used && ret_op) begin
        p = p - 3'd1;
        stack_used = 1;
      end else if (!stack_used && call_op) begin
        if (take_i[lane]) begin
          push       = 1;
          push_slot  = p;
          push_value = pc + 32'd4;
        end
        p = p + 3'd1;
        stack_used = 1;
      end
      checkpoint_o[lane] = {is_branch && branch != 32'd4, p, g};
      if (take_i[lane]) begin
        ghr_next = g;
        ptr_next = p;
      end
    end
  end

  // ============================================================================
  // RETIREMENT TRAINING
  // ============================================================================
  logic [HISTORY_BITS-1:0] commit_ghr;
  logic [2:0]              commit_ptr;

  always_comb begin
    commit_ghr = commit_ghr_q;
    commit_ptr = commit_ptr_q;
    for (int lane = 0; lane < 2; lane++) begin
      train_history[lane] = commit_ghr;
      if (retire_i[lane]) begin
        if (retire_cfi_i[lane].is_branch)
          commit_ghr = {commit_ghr[HISTORY_BITS-2:0], retire_next_i[lane] != retire_pc_i[lane] + 32'd4};
        if (retire_cfi_i[lane].is_return) commit_ptr = commit_ptr - 3'd1;
        else if (retire_cfi_i[lane].is_call) commit_ptr = commit_ptr + 3'd1;
      end
    end
  end

  wire unused = ^{instruction_i[0][24:20], instruction_i[0][14:12],
                  instruction_i[1][24:20], instruction_i[1][14:12],
                  pc_i[0][1:0], pc_i[1][1:0],
                  retire_pc_i[0][31:18], retire_pc_i[1][31:18]};

  // ============================================================================
  // STATE UPDATE
  // ============================================================================
  // recovery restores history and the RAS pointer, not overwritten RAS entries.
  always_ff @(posedge clk_i) begin
    if (rst_i) begin
      jalr_valid_q <= 0;
      ghr_q        <= 0;
      commit_ghr_q <= 0;
      ras_ptr_q    <= 0;
      commit_ptr_q <= 0;
      ras_q        <= '0;
    end else begin
      commit_ghr_q <= commit_ghr;
      commit_ptr_q <= commit_ptr;
      if (repair_i) begin
        ghr_q     <= repair_checkpoint_i[HISTORY_BITS-1:0] ^ HISTORY_BITS'(repair_checkpoint_i[CHECKPOINT_BITS-1]);
        ras_ptr_q <= repair_checkpoint_i[HISTORY_BITS +: 3];
      end else if (redirect_i) begin
        ghr_q     <= commit_ghr;
        ras_ptr_q <= commit_ptr;
      end else begin
        ghr_q     <= ghr_next;
        ras_ptr_q <= ptr_next;
        if (push) ras_q[push_slot] <= push_value;
      end
      for (int lane = 0; lane < 2; lane++) if (retire_i[lane]) begin
        if (retire_cfi_i[lane].is_jalr && !retire_cfi_i[lane].is_return) begin
          automatic logic [5:0] slot = retire_pc_i[lane][7:2];
          jalr_target_q[slot] <= retire_next_i[lane][31:2];
          jalr_valid_q[slot]  <= 1;
        end
      end
    end
  end

  // ============================================================================
  // ASSERTIONS
  // ============================================================================
`ifndef SYNTHESIS
  always_ff @(posedge clk_i) if (!rst_i)
    assert (!take_i[1] || (take_i[0] && instruction_i[0][6:0] != 7'h63))
      else $fatal(1, "PREDICTOR_PARALLEL_PREFIX");
`endif
endmodule
`default_nettype wire
