`default_nettype none
// 16-entry unified issue queue: wakeup on accepted writebacks, oldest-first select for two ports.
module issue_queue (
  // clock and control
  input  wire             clk_i, rst_i, flush_i,
  input  wire             recover_i,
  input  wire             hold_i,
  input  wire [4:0]       head_slot_i, recover_slot_i,
  // dispatch from rename
  input  wire [1:0]             dispatch_i,
  input  wire [1:0][5:0]        dispatch_id_i,
  input  wire [1:0][1:0][5:0]   dispatch_source_i,
  input  wire [1:0][1:0]        dispatch_ready_i, dispatch_eligible_i,
  input  wire [1:0][5:0]        dispatch_destination_i,
  input  wire [1:0][63:0]       dispatch_payload_i,
  // writeback wakeup
  input  wire [1:0]       wb_accept_i,
  input  wire [1:0][5:0]  wb_destination_i,
  // issue ports
  input  wire [1:0]       port_ready_i,
  // early results
  input  wire [5:0]       early_valid_i,
  input  wire [5:0][5:0]  early_destination_i,

  // dispatch status
  output logic [1:0]            dispatch_ready_o,
  // issue to register read and execute
  output logic [1:0]            issue_o,
  output logic [1:0][5:0]       issue_id_o,
  output logic [1:0][1:0][5:0]  read_address_o,
  output logic [1:0][5:0]       issue_destination_o,
  output logic [1:0][63:0]      issue_payload_o
);

  import core_pkg::is_younger;

  // ============================================================================
  // QUEUE STATE
  // ============================================================================
  logic [15:0]       valid_q;
  logic [5:0]        id_q [16];
  logic [1:0][5:0]   source_q [16];
  logic [1:0]        ready_q [16], eligible_q [16];
  logic [5:0]        destination_q [16];
  logic [63:0]       payload_q [16];
  logic [1:0]        awake [16], early [16];
  logic [15:0]       chosen [2], candidate [2], older [16];
  logic [15:0]       first0, first1, second1, select1, wrapped;
  logic              launch0, found_free;
  logic [3:0]        free_slot [2];
  logic [4:0]        occupancy;
  wire stop = rst_i || hold_i;

  // ============================================================================
  // DISPATCH CAPACITY AND FREE SLOTS
  // ============================================================================
  always_comb begin
    occupancy    = 0;
    free_slot[0] = 0;
    free_slot[1] = 0;
    found_free   = 0;
    for (int slot = 0; slot < 16; slot++) begin
      occupancy = occupancy + 5'(valid_q[slot]);
      if (!valid_q[slot]) begin
        if (!found_free) free_slot[0] = 4'(slot);
        else free_slot[1] = 4'(slot);
        found_free = 1;
      end
    end
    dispatch_ready_o[0] = !stop && occupancy < 16;
    dispatch_ready_o[1] = !stop && occupancy < 15;
  end

  // ============================================================================
  // OPERAND WAKEUP
  // ============================================================================
  always_comb begin
    for (int slot = 0; slot < 16; slot++) begin
      awake[slot] = ready_q[slot];
      early[slot] = 0;
      for (int operand = 0; operand < 2; operand++) begin
        for (int port_id = 0; port_id < 6; port_id++)
          if (early_valid_i[port_id] && early_destination_i[port_id] == source_q[slot][operand])
            early[slot][operand] = 1;
        awake[slot][operand] = awake[slot][operand] || source_q[slot][operand] == 0;
        for (int lane = 0; lane < 2; lane++)
          if (wb_accept_i[lane] && wb_destination_i[lane] != 0
              && wb_destination_i[lane] == source_q[slot][operand])
            awake[slot][operand] = 1;
      end
    end
  end

  // ============================================================================
  // OLDEST-READY SELECTION
  // ============================================================================
  function automatic logic exactly_one(input logic [15:0] m);
    return m != 16'd0 && (m & (m - 16'd1)) == 16'd0;
  endfunction

  always_comb begin
    issue_o             = 0;
    issue_id_o          = 0;
    read_address_o      = 0;
    issue_destination_o = 0;
    issue_payload_o     = 0;
    for (int slot = 0; slot < 16; slot++) begin
      wrapped[slot] = id_q[slot][4:0] < head_slot_i;
      for (int port_id = 0; port_id < 2; port_id++)
        candidate[port_id][slot] = valid_q[slot] && (&(awake[slot] | early[slot])) && eligible_q[slot][port_id];
    end
    for (int slot = 0; slot < 16; slot++) older[slot] = 0;
    for (int slot = 0; slot < 16; slot++)
      for (int other = 0; other < slot; other++) begin
        older[slot][other] = wrapped[other] == wrapped[slot]
            ? id_q[other][4:0] <= id_q[slot][4:0] : !wrapped[other];
        older[other][slot] = !older[slot][other];
      end
    for (int slot = 0; slot < 16; slot++) begin
      first0[slot]  = candidate[0][slot] && !(|(candidate[0] & older[slot]));
      first1[slot]  = candidate[1][slot] && !(|(candidate[1] & older[slot]));
      second1[slot] = candidate[1][slot] && exactly_one(candidate[1] & older[slot]);
    end
    launch0 = !stop && port_ready_i[0] && (|first0);
    select1 = launch0 && (|(first0 & first1)) ? second1 : first1;
    for (int port_id = 0; port_id < 2; port_id++) begin
      chosen[port_id]  = !stop && port_ready_i[port_id] ? (port_id == 0 ? first0 : select1) : 16'd0;
      issue_o[port_id] = |chosen[port_id];
      for (int slot = 0; slot < 16; slot++) begin
        issue_id_o[port_id]          |= {6{chosen[port_id][slot]}} & id_q[slot];
        read_address_o[port_id]      |= {12{chosen[port_id][slot]}} & source_q[slot];
        issue_destination_o[port_id] |= {6{chosen[port_id][slot]}} & destination_q[slot];
        issue_payload_o[port_id]     |= {64{chosen[port_id][slot]}} & payload_q[slot];
      end
    end
  end

  // ============================================================================
  // QUEUE ALLOCATION, ISSUE, AND RECOVERY
  // ============================================================================
  always_ff @(posedge clk_i) begin
    if (rst_i || flush_i) valid_q <= 0;
    else begin
      for (int slot = 0; slot < 16; slot++) begin
        if (valid_q[slot]) ready_q[slot] <= awake[slot];
        if (recover_i && is_younger(id_q[slot][4:0], recover_slot_i, head_slot_i))
          valid_q[slot] <= 0;
        if (chosen[0][slot] || chosen[1][slot]) valid_q[slot] <= 0;
      end
      for (int lane = 0; lane < 2; lane++) begin
        if (!stop && dispatch_i[lane]) begin
          valid_q[free_slot[lane]]       <= 1;
          id_q[free_slot[lane]]          <= dispatch_id_i[lane];
          source_q[free_slot[lane]]      <= dispatch_source_i[lane];
          ready_q[free_slot[lane]]       <= dispatch_ready_i[lane];
          eligible_q[free_slot[lane]]    <= dispatch_eligible_i[lane];
          destination_q[free_slot[lane]] <= dispatch_destination_i[lane];
          payload_q[free_slot[lane]]     <= dispatch_payload_i[lane];
        end
      end
    end
  end

  // ============================================================================
  // ASSERTIONS
  // ============================================================================
`ifndef SYNTHESIS
  always_ff @(posedge clk_i) begin
    assert (!(flush_i || recover_i) || hold_i) else $fatal(1, "IQ_HOLD");
    if (!stop) begin
      assert (dispatch_i != 2'b10 && (dispatch_i & ~dispatch_ready_o) == 0) else $fatal(1, "IQ_DISPATCH");
      for (int lane = 0; lane < 2; lane++) begin
        if (dispatch_i[lane]) begin
          assert (dispatch_eligible_i[lane] != 0) else $fatal(1, "IQ_ELIGIBILITY");
          for (int slot = 0; slot < 16; slot++)
            assert (!valid_q[slot] || id_q[slot][4:0] != dispatch_id_i[lane][4:0])
              else $fatal(1, "IQ_IDENTITY");
        end
      end
      assert (dispatch_i != 2'b11 || dispatch_id_i[0][4:0] != dispatch_id_i[1][4:0])
        else $fatal(1, "IQ_IDENTITY");
      assert ((chosen[0] & chosen[1]) == 0) else $fatal(1, "IQ_DUPLICATE_ISSUE");
    end
  end
`endif
endmodule
`default_nettype wire
