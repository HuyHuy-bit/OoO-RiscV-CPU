`default_nettype none
// Two-wide 32-entry ROB with 6-bit {wrap, slot} IDs: allocation, completion, resolution, retirement, and traps.
module reorder_buffer (
  // clock and control
  input  wire                      clk_i, rst_i,
  // allocation
  input  wire [1:0]                allocate_i, allocate_cfi_i, allocate_solo_i,
  input  wire [9:0]                allocate_rd_i,
  input  wire [63:0]               allocate_pc_i,
  input  wire [11:0]               allocate_destination_i, allocate_stale_i,
  // completion
  input  wire [1:0]                complete_offer_i, complete_take_i, complete_solo_i,
  input  wire [11:0]               complete_id_i,
  input  core_pkg::complete_t [1:0] complete_i,
  // resolution
  input  wire                      resolve_offer_i, resolve_take_i, mispredict_i,
  input  wire [5:0]                resolve_id_i,
  // retirement and serial
  input  wire [1:0]                retire_take_i,
  input  wire                      serial_offer_i,
  input  wire [5:0]                serial_id_i,
  input  wire [31:0]               serial_next_pc_i,
  // trap and recovery hold
  input  wire                      trap_take_i,
  input  wire                      recover_hold_i,

  // allocation status
  output logic [1:0]               allocate_ready_o, allocate_accept_o,
  output logic [11:0]              allocate_id_o,
  // completion status
  output logic [1:0]               complete_ready_o, complete_accept_o,
  output logic [11:0]              complete_destination_o,
  // resolution status
  output logic                     resolve_ready_o, resolve_accept_o, branch_recover_o,
  // retirement
  output logic [1:0]               retire_valid_o, retire_accept_o,
  output logic [9:0]               retire_rd_o,
  output logic [11:0]              retire_destination_o, retire_stale_o,
  output core_pkg::retire_info_t [1:0] retire_info_o,
  // serial and trap
  output wire                      serial_ready_o, serial_accept_o,
  output logic                     trap_valid_o, trap_accept_o,
  output core_pkg::trap_info_t     trap_info_o,
  // head status
  output logic                     head_valid_o,
  output logic [5:0]               head_id_o,
  output logic [31:0]              head_pc_o
);

  import core_pkg::*;

  // ============================================================================
  // ROB ENTRIES AND WRAP BIT OWNERSHIP
  // ============================================================================
  logic [31:0] valid_q, done_q, cfi_q, resolved_q, solo_q, trap_q;
  logic [31:0] gen_q, next_gen_q;
  logic [4:0]  rd_q [32];
  logic [31:0] pc_q [32], aux_q [32];
  logic [5:0]  destination_q [32], stale_q [32];
  logic [3:0]  info_q [32];
  logic [4:0]  head_q, tail_q, second_head, second_tail, resolve_slot, resolve_age;
  logic [5:0]  count_q;
  logic        clear_window;

  wire unused_rd_value = ^{complete_i[0].rd_value, complete_i[1].rd_value};

  // ============================================================================
  // HEAD, TAIL, AND RECOVERY VIEWS
  // ============================================================================
  assign second_head  = head_q + 5'd1;
  assign second_tail  = tail_q + 5'd1;
  assign resolve_slot = resolve_id_i[4:0];
  assign resolve_age  = resolve_slot - head_q;
  assign head_valid_o = count_q != 0 && !rst_i;
  assign head_pc_o    = pc_q[head_q];
  assign head_id_o    = {gen_q[head_q], head_q};
  assign clear_window = trap_accept_o;

  wire hold            = trap_valid_o;
  wire serial_selected = serial_offer_i && serial_ready_o;

  // ============================================================================
  // SERIALIZED HEAD RETIREMENT AND PRECISE TRAP DELIVERY
  // ============================================================================
  assign serial_ready_o = head_valid_o && !recover_hold_i
      && !done_q[head_q] && solo_q[head_q] && !cfi_q[head_q] && serial_id_i == head_id_o
      // lane-zero completion has priority over serial register writes.
      && !(complete_offer_i[0] && destination_q[head_q] != 0);
  assign serial_accept_o = serial_selected && retire_accept_o[0];

  assign trap_valid_o  = head_valid_o && done_q[head_q] && trap_q[head_q];
  assign trap_accept_o = trap_valid_o && trap_take_i;
  always_comb begin
    trap_info_o       = '0;
    trap_info_o.pc    = trap_valid_o ? pc_q[head_q] : 32'd0;
    trap_info_o.cause = trap_valid_o ? info_q[head_q] : 4'd0;
    trap_info_o.value = trap_valid_o ? aux_q[head_q] : 32'd0;
  end

  // ============================================================================
  // BRANCH RESOLUTION
  // ============================================================================
  assign resolve_ready_o = !rst_i && !hold && valid_q[resolve_slot]
      && gen_q[resolve_slot] == resolve_id_i[5]
      && cfi_q[resolve_slot] && !resolved_q[resolve_slot];
  assign resolve_accept_o = resolve_offer_i && resolve_take_i && resolve_ready_o;

  // mispredict recovery follows acceptance by one cycle; resolve_id_i stays held until then.
  logic recover_q;
  always_ff @(posedge clk_i) recover_q <= !rst_i && !clear_window && resolve_accept_o && mispredict_i;
  assign branch_recover_o = recover_q;

  // ============================================================================
  // ALLOCATION AND COMPLETION
  // ============================================================================
  assign allocate_id_o = {{next_gen_q[second_tail], second_tail}, {next_gen_q[tail_q], tail_q}};
  always_comb begin
    allocate_ready_o = 0;
    if (!rst_i && !hold && !recover_hold_i && !serial_offer_i) begin
      allocate_ready_o[0] = count_q < 32;
      allocate_ready_o[1] = count_q < 31;
    end
  end
  assign allocate_accept_o = allocate_i & allocate_ready_o;

  always_comb begin
    complete_ready_o       = 0;
    complete_destination_o = 0;
    for (int lane = 0; lane < 2; lane++) begin
      automatic logic [4:0] slot = complete_id_i[lane*6 +: 5];
      complete_destination_o[lane*6 +: 6] = destination_q[slot];
      complete_ready_o[lane] = !rst_i && !hold && valid_q[slot]
        && gen_q[slot] == complete_id_i[lane*6 + 5] && !done_q[slot]
        && (!recover_hold_i || !is_younger(slot, resolve_slot, head_q));
    end
    if (complete_offer_i[0] && complete_id_i[5:0] == complete_id_i[11:6])
      complete_ready_o[1] = 0;
  end
  assign complete_accept_o = complete_offer_i & complete_take_i & complete_ready_o;

  // ============================================================================
  // IN-ORDER RETIREMENT
  // ============================================================================
  always_comb begin
    retire_valid_o = 0;
    if (!rst_i && !recover_hold_i) begin
      retire_valid_o[0] = serial_selected || (count_q != 0 && done_q[head_q] && !trap_q[head_q]
        && (!cfi_q[head_q] || resolved_q[head_q]));
      // serial service retires alone; a completed early load at the head may pair.
      retire_valid_o[1] = retire_valid_o[0] && count_q > 1 && done_q[second_head]
        && !trap_q[second_head] && (!cfi_q[second_head] || resolved_q[second_head])
        && done_q[head_q] && !solo_q[second_head];
    end
  end
  assign retire_accept_o = retire_take_i & retire_valid_o;

  always_comb begin
    retire_rd_o          = {rd_q[second_head], rd_q[head_q]};
    retire_destination_o = {destination_q[second_head], destination_q[head_q]};
    retire_stale_o       = {stale_q[second_head], stale_q[head_q]};

    retire_info_o[0].pc       = pc_q[head_q];
    retire_info_o[0].next_pc  = serial_selected ? serial_next_pc_i
      : (cfi_q[head_q] ? aux_q[head_q] : pc_q[head_q] + 32'd4);
    retire_info_o[0].cfi_info = serial_selected ? '0 : cfi_info_t'(info_q[head_q]);

    retire_info_o[1].pc       = pc_q[second_head];
    retire_info_o[1].next_pc  = cfi_q[second_head] ? aux_q[second_head] : pc_q[second_head] + 32'd4;
    retire_info_o[1].cfi_info = cfi_info_t'(info_q[second_head]);
  end

  // ============================================================================
  // ENTRY STATE AND RECOVERY
  // ============================================================================
  always_ff @(posedge clk_i) begin
    if (rst_i) begin
      valid_q    <= 0;
      done_q     <= 0;
      cfi_q      <= 0;
      resolved_q <= 0;
      solo_q     <= 0;
      gen_q      <= 0;
      next_gen_q <= 0;
      head_q     <= 0;
      tail_q     <= 0;
      count_q    <= 0;
    end else begin
      if (clear_window) begin
        valid_q <= 0;
        done_q  <= 0;
        head_q  <= 0;
        tail_q  <= 0;
        count_q <= 0;
      end else begin
        if (resolve_accept_o) resolved_q[resolve_slot] <= 1;
        if (branch_recover_o) begin
          for (int slot = 0; slot < 32; slot++)
            if (is_younger(5'(slot), resolve_slot, head_q)) begin
              valid_q[slot] <= 0;
              done_q[slot]  <= 0;
            end
          tail_q  <= resolve_slot + 5'd1;
          count_q <= {1'b0, resolve_age} + 6'd1;
        end else begin
          head_q  <= head_q + 5'($countones(retire_accept_o));
          tail_q  <= tail_q + 5'($countones(allocate_accept_o));
          count_q <= count_q + 6'($countones(allocate_accept_o)) - 6'($countones(retire_accept_o));
          for (int lane = 0; lane < 2; lane++) begin
            automatic logic [4:0] retired   = head_q + 5'(lane);
            automatic logic [4:0] allocated = tail_q + 5'(lane);
            if (retire_accept_o[lane]) begin
              valid_q[retired] <= 0;
              done_q[retired]  <= 0;
            end
            if (allocate_accept_o[lane]) begin
              valid_q[allocated]       <= 1;
              done_q[allocated]        <= 0;
              cfi_q[allocated]         <= allocate_cfi_i[lane];
              resolved_q[allocated]    <= 0;
              solo_q[allocated]        <= allocate_solo_i[lane];
              pc_q[allocated]          <= allocate_pc_i[lane*32 +: 32];
              rd_q[allocated]          <= allocate_rd_i[lane*5 +: 5];
              destination_q[allocated] <= allocate_destination_i[lane*6 +: 6];
              stale_q[allocated]       <= allocate_stale_i[lane*6 +: 6];
              gen_q[allocated]         <= next_gen_q[allocated];
              next_gen_q[allocated]    <= ~next_gen_q[allocated];
            end
          end
        end
        for (int lane = 0; lane < 2; lane++)
          if (complete_accept_o[lane]) begin
            automatic logic [4:0] slot = complete_id_i[lane*6 +: 5];
            done_q[slot] <= 1;
            trap_q[slot] <= complete_i[lane].trap;
            info_q[slot] <= complete_i[lane].trap ? complete_i[lane].trap_cause : complete_i[lane].cfi_info;
            aux_q[slot]  <= complete_i[lane].trap ? complete_i[lane].trap_value : complete_i[lane].next_pc;
            solo_q[slot] <= solo_q[slot] || complete_solo_i[lane];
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
      assert (!serial_accept_o || (retire_accept_o == 1 && allocate_accept_o == 0))
        else $fatal(1, "ROB2_SERIAL_ATOMIC");
      assert (count_q <= 32 && $countones(valid_q) == int'(count_q)) else $fatal(1, "ROB2_COUNT");
      assert (!(branch_recover_o || (resolve_accept_o && mispredict_i)) || recover_hold_i)
        else $fatal(1, "ROB2_RECOVER_HOLD");
      for (int slot = 0; slot < 32; slot++)
        assert (valid_q[slot] == (6'(5'(5'(slot) - head_q)) < count_q)) else $fatal(1, "ROB2_WINDOW");
      if (!clear_window && !branch_recover_o) begin
        assert (allocate_i != 2'b10 && (allocate_i & ~allocate_ready_o) == 0) else $fatal(1, "ROB2_ALLOCATE");
        assert (retire_take_i != 2'b10 && (retire_take_i & ~retire_valid_o) == 0) else $fatal(1, "ROB2_RETIRE");
      end
      if (!clear_window) begin
        assert ((complete_take_i & ~(complete_offer_i & complete_ready_o)) == 0) else $fatal(1, "ROB2_COMPLETE");
        assert (!resolve_take_i || (resolve_offer_i && resolve_ready_o)) else $fatal(1, "ROB2_RESOLVE");
        assert (!trap_take_i || trap_valid_o) else $fatal(1, "ROB2_TRAP");
      end
    end
  end
`endif
endmodule
`default_nettype wire
