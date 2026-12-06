`default_nettype none
// Register rename, bit-hack free list, ready scoreboard, 8-entry checkpoints, and trap/branch recovery.
module rename_unit (
  // clock and control
  input  wire        clk_i, rst_i,
  // allocation
  input  wire [1:0]            allocate_i, cfi_i,
  input  wire [1:0][4:0]       allocate_slot_i,
  input  wire [1:0][4:0]       rs1_i, rs2_i, rd_i,
  // writeback wakeup
  input  wire [1:0]            wb_accept_i,
  input  wire [1:0][5:0]       wb_destination_i,
  // branch resolution and recovery
  input  wire                  resolve_free_i, recover_i,
  input  wire [4:0]            recover_slot_i, head_slot_i, issue_slot_i,
  // retirement and trap
  input  wire [1:0]            retire_accept_i,
  input  wire [1:0][4:0]       retire_rd_i,
  input  wire [1:0][5:0]       retire_destination_i, retire_stale_i,
  input  wire                  trap_accept_i,
  // head source scoreboarding
  input  wire [1:0][5:0]       head_source_i,

  // allocate handshake and renamed tags
  output wire [1:0]            ready_o,
  output wire [1:0][1:0][5:0]  source_o,
  output wire [1:0][1:0]       source_ready_o,
  output wire [1:0][5:0]       destination_o, stale_o,
  output wire [1:0]            head_source_ready_o,
  // branch checkpoints
  output logic [2:0]           checkpoint_id_o,
  output wire [2:0]            issue_checkpoint_o, resolve_checkpoint_o
);

  import core_pkg::is_younger;

  // ============================================================================
  // STATE: RENAME MAPS, FREE MASKS, SCOREBOARD, AND CHECKPOINTS
  // ============================================================================
  logic [31:0][5:0] spec_map_q, commit_map_q;
  logic [63:0]      spec_free_q, commit_free_q, ready_q;

  logic [7:0]             cp_valid_q;
  logic [4:0]             cp_slot_q [8];
  logic [31:0][5:0]       cp_map_q [8];
  logic [63:0]            cp_free_q [8];
  logic [2:0]             slot_checkpoint_q [32];

  // ============================================================================
  // BIT-HACK FREE TAG AND CHECKPOINT SELECTION
  // ============================================================================
  function automatic logic [5:0] encode64(input logic [63:0] oh);
    logic [5:0] idx = 6'd0;
    for (int i = 0; i < 64; i++) if (oh[i]) idx |= 6'(i);
    return idx;
  endfunction

  wire [1:0] need_dest = {rd_i[1] != 5'd0, rd_i[0] != 5'd0};
  wire [1:0] need_cp   = allocate_i & cfi_i;

  wire [63:0] free_oh0 = spec_free_q & (~spec_free_q + 64'd1);
  wire [63:0] rem_free = spec_free_q & ~free_oh0;
  wire [63:0] free_oh1 = rem_free & (~rem_free + 64'd1);

  wire [63:0] alloc_oh0 = need_dest[0] ? free_oh0 : 64'd0;
  wire [63:0] alloc_oh1 = need_dest[1] ? (need_dest[0] ? free_oh1 : free_oh0) : 64'd0;
  wire [5:0]  dest0     = need_dest[0] ? encode64(alloc_oh0) : 6'd0;
  wire [5:0]  dest1     = need_dest[1] ? encode64(alloc_oh1) : 6'd0;

  wire [7:0] cp_free_mask = ~cp_valid_q & (~(~cp_valid_q) + 8'd1);
  wire       cp_available = |cp_free_mask;
  always_comb begin
    checkpoint_id_o = 3'd0;
    for (int s = 0; s < 8; s++) if (cp_free_mask[s]) checkpoint_id_o |= 3'(s);
  end

  assign ready_o[0] = !rst_i && (!need_dest[0] || (|free_oh0)) && (!cfi_i[0] || cp_available);
  assign ready_o[1] = ready_o[0] && (!need_dest[1] || (|(need_dest[0] ? free_oh1 : free_oh0)))
                      && (!cfi_i[1] || (!cfi_i[0] && cp_available));

  // ============================================================================
  // COMBINATIONAL RENAME, BYPASS, AND SOURCE READINESS
  // ============================================================================
  function automatic logic wb_wakeup(input logic [5:0] tag);
    return (wb_accept_i[0] && wb_destination_i[0] == tag)
        || (wb_accept_i[1] && wb_destination_i[1] == tag);
  endfunction

  assign destination_o = {dest1, dest0};

  assign source_o[0][0] = spec_map_q[rs1_i[0]];
  assign source_o[0][1] = spec_map_q[rs2_i[0]];
  assign stale_o[0]     = need_dest[0] ? spec_map_q[rd_i[0]] : 6'd0;

  // Lane 1 sees lane 0's speculative rename within the same cycle.
  assign source_o[1][0] = (need_dest[0] && rs1_i[1] == rd_i[0]) ? dest0 : spec_map_q[rs1_i[1]];
  assign source_o[1][1] = (need_dest[0] && rs2_i[1] == rd_i[0]) ? dest0 : spec_map_q[rs2_i[1]];
  assign stale_o[1]     = !need_dest[1] ? 6'd0
                        : (need_dest[0] && rd_i[1] == rd_i[0]) ? dest0 : spec_map_q[rd_i[1]];

  for (genvar lane = 0; lane < 2; lane++) begin : src_rdy
    for (genvar op = 0; op < 2; op++) begin : operands
      wire [5:0] tag = source_o[lane][op];
      wire newly_allocated = lane == 1 && need_dest[0] && tag == dest0;
      assign source_ready_o[lane][op] = tag == 6'd0
        || (!newly_allocated && (ready_q[tag] || wb_wakeup(tag)));
    end
    assign head_source_ready_o[lane] = head_source_i[lane] == 6'd0
      || ready_q[head_source_i[lane]] || wb_wakeup(head_source_i[lane]);
  end

  wire [2:0] resolve_cp = slot_checkpoint_q[recover_slot_i];
  assign issue_checkpoint_o   = slot_checkpoint_q[issue_slot_i];
  assign resolve_checkpoint_o = resolve_cp;

  // Next speculative map and free mask (also captured for any CFI checkpoint).
  logic [31:0][5:0] next_map, post0_map;
  logic [63:0]      alloc_mask, retire_free_mask, post0_free;

  always_comb begin
    post0_map = spec_map_q;
    if (allocate_i[0] && need_dest[0]) post0_map[rd_i[0]] = dest0;
    next_map = post0_map;
    if (allocate_i[1] && need_dest[1]) next_map[rd_i[1]] = dest1;

    alloc_mask = ({64{allocate_i[0]}} & alloc_oh0) | ({64{allocate_i[1]}} & alloc_oh1);
    retire_free_mask = 64'd0;
    for (int lane = 0; lane < 2; lane++)
      if (retire_accept_i[lane] && retire_stale_i[lane] != 6'd0)
        retire_free_mask[retire_stale_i[lane]] = 1'b1;
    post0_free = (spec_free_q & ~({64{allocate_i[0]}} & alloc_oh0)) | retire_free_mask;
  end

  // ============================================================================
  // SEQUENTIAL MAP, FREE MASK, SCOREBOARD, AND CHECKPOINT UPDATES
  // ============================================================================
  always_ff @(posedge clk_i) begin
    if (rst_i) begin
      for (int r = 0; r < 32; r++) begin
        spec_map_q[r]   <= 6'(r);
        commit_map_q[r] <= 6'(r);
      end
      spec_free_q   <= 64'hffffffff_00000000;
      commit_free_q <= 64'hffffffff_00000000;
      ready_q       <= 64'hffffffff_ffffffff;
      cp_valid_q    <= 8'd0;
    end else begin
      // Committed state update on retirement
      for (int lane = 0; lane < 2; lane++) begin
        if (retire_accept_i[lane] && retire_rd_i[lane] != 5'd0) begin
          commit_map_q[retire_rd_i[lane]] <= retire_destination_i[lane];
          if (retire_destination_i[lane] != 6'd0) commit_free_q[retire_destination_i[lane]] <= 1'b0;
          if (retire_stale_i[lane] != 6'd0)       commit_free_q[retire_stale_i[lane]]       <= 1'b1;
        end
      end

      // Scoreboard wakeup and allocation clears
      for (int lane = 0; lane < 2; lane++) begin
        if (wb_accept_i[lane] && wb_destination_i[lane] != 6'd0)
          ready_q[wb_destination_i[lane]] <= 1'b1;
        if (allocate_i[lane] && need_dest[lane])
          ready_q[lane == 0 ? dest0 : dest1] <= 1'b0;
      end

      if (trap_accept_i) begin
        spec_map_q  <= commit_map_q;
        spec_free_q <= commit_free_q;
        ready_q     <= 64'hffffffff_ffffffff;
        cp_valid_q  <= 8'd0;
      end else if (recover_i) begin
        spec_map_q  <= cp_map_q[resolve_cp];
        spec_free_q <= cp_free_q[resolve_cp] | retire_free_mask;
        for (int s = 0; s < 8; s++) begin
          if (3'(s) == resolve_cp || is_younger(cp_slot_q[s], recover_slot_i, head_slot_i))
            cp_valid_q[s] <= 1'b0;
          cp_free_q[s] <= cp_free_q[s] | retire_free_mask;
        end
      end else begin
        spec_map_q  <= next_map;
        spec_free_q <= (spec_free_q & ~alloc_mask) | retire_free_mask;

        for (int s = 0; s < 8; s++) begin
          cp_free_q[s] <= cp_free_q[s] | retire_free_mask;
          if ((resolve_free_i && 3'(s) == resolve_cp)
              || (retire_accept_i[0] && cp_slot_q[s] == head_slot_i)
              || (retire_accept_i[1] && cp_slot_q[s] == (head_slot_i + 5'd1)))
            cp_valid_q[s] <= 1'b0;
        end
        if (|need_cp) begin
          cp_valid_q[checkpoint_id_o] <= 1'b1;
          cp_slot_q[checkpoint_id_o]  <= need_cp[0] ? allocate_slot_i[0] : allocate_slot_i[1];
          cp_map_q[checkpoint_id_o]   <= need_cp[0] ? post0_map : next_map;
          cp_free_q[checkpoint_id_o]  <= need_cp[0] ? post0_free : ((spec_free_q & ~alloc_mask) | retire_free_mask);
          slot_checkpoint_q[need_cp[0] ? allocate_slot_i[0] : allocate_slot_i[1]] <= checkpoint_id_o;
        end
      end
    end
  end

  // ============================================================================
  // ASSERTIONS
  // ============================================================================
`ifndef SYNTHESIS
  always_ff @(posedge clk_i) if (!rst_i) begin
    assert (allocate_i != 2'b10 && (allocate_i & ~ready_o) == 0) else $fatal(1, "RENAME_ALLOCATE");
    assert ((allocate_i & cfi_i) != 2'b11) else $fatal(1, "RENAME_DUAL_CFI");
    assert (!(trap_accept_i && (recover_i || |allocate_i || |retire_accept_i))) else $fatal(1, "RENAME_TRAP");
    assert (!(recover_i && (|allocate_i || |retire_accept_i))) else $fatal(1, "RENAME_RECOVER");
    assert ((spec_free_q & 64'd1) == 64'd0 && (commit_free_q & 64'd1) == 64'd0) else $fatal(1, "RENAME_P0_FREE");
    assert (spec_map_q[0] == 6'd0 && commit_map_q[0] == 6'd0) else $fatal(1, "RENAME_X0_MAP");
    for (int lane = 0; lane < 2; lane++)
      assert (!retire_accept_i[lane] || retire_rd_i[lane] == 5'd0 || !spec_free_q[retire_destination_i[lane]])
        else $fatal(1, "RENAME_RETIRE_FREE");
    if (recover_i) assert (cp_valid_q[resolve_cp]) else $fatal(1, "RENAME_CP_MISSING");
  end
`endif
endmodule
`default_nettype wire
