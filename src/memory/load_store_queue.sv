`default_nettype none
// Ordered load/store queues with address/data updates, forwarding, and registered oldest-load selection.
module load_store_queue (
  // clock and control
  input  wire               clk_i, rst_i, flush_i,
  // rob head
  input  wire [4:0]         head_slot_i,
  // slot requests
  input  wire               allocate_load_i, allocate_store_i, allocate_i,
  input  wire [5:0]         allocate_id_i,
  // retire
  input  wire               retire_i,
  input  wire [5:0]         retire_id_i,
  // recovery
  input  wire               recover_i,
  input  wire [4:0]         recover_slot_i,
  // address update
  input  wire               address_i,
  input  wire [5:0]         address_id_i,
  input  wire [31:0]        address_value_i,
  input  wire [3:0]         address_mask_i,
  input  wire [1:0]         address_size_i,
  input  wire               address_unsigned_i, address_early_i,
  // store data update
  input  wire               data_i,
  input  wire [5:0]         data_id_i,
  input  wire [31:0]        data_value_i,
  // retired stores (committed entry k is k-th oldest retired store awaiting cache landing)
  input  wire [3:0]         committed_valid_i,
  input  wire [3:0][31:0]   committed_address_i, committed_data_i,
  input  wire [3:0][3:0]    committed_mask_i,
  // load issue take
  input  wire               load_take_i,

  // slot status
  output wire               allocate_ready_o,
  // selected load
  output wire               load_valid_o,
  output wire [5:0]         load_id_o,
  output wire [31:0]        load_address_o,
  output wire [1:0]         load_size_o,
  output wire               load_unsigned_o,
  // forwarding result
  output wire [3:0]         forward_mask_o, memory_mask_o,
  output wire [31:0]        result_o
);

  import core_pkg::is_younger;

  // ============================================================================
  // QUEUE STATE
  // ============================================================================
  localparam int LQ_N = 8, SQ_N = 8, ROB_W = 5, ID_W = 6, SB_N = 4;
  localparam int LW = $clog2(LQ_N), SW = $clog2(SQ_N);

  logic [LW-1:0]             lq_head_q, lq_tail_q;
  logic [SW-1:0]             sq_head_q, sq_tail_q;
  logic [LW:0]               lq_count_q;
  logic [SW:0]               sq_count_q;
  logic [LQ_N-1:0][ID_W-1:0] lq_id_q;
  logic [SQ_N-1:0][ID_W-1:0] sq_id_q;
  logic [LQ_N-1:0][31:0]     lq_address_q;
  logic [SQ_N-1:0][31:0]     sq_address_q, sq_data_q;
  logic [LQ_N-1:0][1:0]      lq_size_q;
  logic [SQ_N-1:0][3:0]      sq_mask_q;
  logic [LQ_N-1:0]           lq_ready_q, lq_early_q, lq_unsigned_q, lq_issued_q, lq_live, lq_killed;
  logic [SQ_N-1:0]           sq_ready_q, sq_data_ready_q, sq_live, sq_killed;
  logic [LW-1:0]             pick_q;
  logic [LQ_N-1:0]           pick_hot_q;
  logic                      pick_found_q;
  wire blocked = rst_i || flush_i || recover_i;

  // ============================================================================
  // LIVE ENTRIES
  // ============================================================================
  for (genvar i = 0; i < LQ_N; i++) begin : loads
    assign lq_live[i]   = (LW+1)'(LW'(LW'(i) - lq_head_q)) < lq_count_q;
    assign lq_killed[i] = is_younger(lq_id_q[i][ROB_W-1:0], recover_slot_i, head_slot_i);
  end
  for (genvar s = 0; s < SQ_N; s++) begin : stores
    assign sq_live[s]   = (SW+1)'(SW'(SW'(s) - sq_head_q)) < sq_count_q;
    assign sq_killed[s] = is_younger(sq_id_q[s][ROB_W-1:0], recover_slot_i, head_slot_i);
  end

  // ============================================================================
  // ALLOCATE READY AND RETIREMENT POPS
  // ============================================================================
  assign allocate_ready_o = !blocked
    && int'(lq_count_q) + int'(allocate_load_i) <= LQ_N
    && int'(sq_count_q) + int'(allocate_store_i) <= SQ_N;

  wire lq_pop  = retire_i && lq_count_q != 0 && lq_id_q[lq_head_q] == retire_id_i;
  wire sq_pop  = retire_i && sq_count_q != 0 && sq_id_q[sq_head_q] == retire_id_i;
  wire [LW-1:0] lq_second = lq_head_q + LW'(1);
  wire [SW-1:0] sq_second = sq_head_q + SW'(1);
  wire lq_push = allocate_i && allocate_load_i;
  wire sq_push = allocate_i && allocate_store_i;
  wire [LW:0] lq_grown = lq_count_q + (LW+1)'(lq_push);
  wire [SW:0] sq_grown = sq_count_q + (SW+1)'(sq_push);

  // ============================================================================
  // OLDEST-LOAD SELECTION
  // ============================================================================
  function automatic logic [LQ_N-1:0] oldest(input logic [LQ_N-1:0] v, after_head);
    logic [LQ_N-1:0] m = |(v & after_head) ? (v & after_head) : v;
    return m & -m;
  endfunction

  logic [LQ_N-1:0]      after_head, soon;
  logic [1:0][LQ_N-1:0] next_hot;

  always_comb begin
    for (int i = 0; i < LQ_N; i++) begin
      after_head[i] = LW'(i) >= lq_head_q;
      soon[i] = lq_live[i] && !lq_issued_q[i] && !(recover_i && lq_killed[i])
        && (address_i && lq_id_q[i] == address_id_i ? address_early_i : lq_ready_q[i] && lq_early_q[i]);
    end
    if (lq_pop) soon[lq_head_q] = 0;
    next_hot[0] = oldest(soon, after_head);
    next_hot[1] = oldest(soon & ~pick_hot_q, after_head);
  end

  wire [LQ_N-1:0] pick_hot_n = load_take_i && load_valid_o ? next_hot[1] : next_hot[0];

  always_ff @(posedge clk_i) begin
    pick_hot_q   <= rst_i || flush_i ? '0 : pick_hot_n;
    pick_found_q <= !rst_i && !flush_i && |pick_hot_n;
    for (int i = 0; i < LQ_N; i++) if (pick_hot_n[i]) pick_q <= LW'(i);
  end

  // ============================================================================
  // FORWARDING SELECTOR
  // ============================================================================
  logic [SQ_N-1:0][ROB_W-1:0] sq_slot;
  always_comb for (int s = 0; s < SQ_N; s++) sq_slot[s] = sq_id_q[s][ROB_W-1:0];

  wire stall;
  store_forward #(.SB_N(SB_N), .SQ_N(SQ_N)) selector (
    .head_slot_i        (head_slot_i),
    .sq_head_i          (sq_head_q),
    .load_valid_i       (pick_found_q),
    .load_slot_i        (lq_id_q[pick_q][ROB_W-1:0]),
    .load_address_i     (lq_address_q[pick_q]),
    .load_size_i        (lq_size_q[pick_q]),
    .load_unsigned_i    (lq_unsigned_q[pick_q]),
    .sb_valid_i         (committed_valid_i),
    .sb_address_i       (committed_address_i),
    .sb_data_i          (committed_data_i),
    .sb_mask_i          (committed_mask_i),
    .sq_valid_i         (sq_live),
    .sq_address_ready_i (sq_ready_q),
    .sq_data_ready_i    (sq_data_ready_q),
    .sq_slot_i          (sq_slot),
    .sq_address_i       (sq_address_q),
    .sq_data_i          (sq_data_q),
    .sq_mask_i          (sq_mask_q),
    .stall_o            (stall),
    .forward_mask_o     (forward_mask_o),
    .memory_mask_o      (memory_mask_o),
    .result_o           (result_o)
  );

  assign load_valid_o    = !blocked && pick_found_q && !stall;
  assign load_id_o       = lq_id_q[pick_q];
  assign load_address_o  = lq_address_q[pick_q];
  assign load_size_o     = lq_size_q[pick_q];
  assign load_unsigned_o = lq_unsigned_q[pick_q];

  // ============================================================================
  // QUEUE STORAGE AND RECOVERY
  // ============================================================================
  always_ff @(posedge clk_i) begin
    if (rst_i || flush_i) begin
      lq_head_q  <= 0;
      lq_tail_q  <= 0;
      lq_count_q <= 0;
      sq_head_q  <= 0;
      sq_tail_q  <= 0;
      sq_count_q <= 0;
    end else if (recover_i) begin
      lq_count_q <= (LW+1)'($countones(lq_live & ~lq_killed));
      lq_tail_q  <= lq_head_q + LW'($countones(lq_live & ~lq_killed));
      sq_count_q <= (SW+1)'($countones(sq_live & ~sq_killed));
      sq_tail_q  <= sq_head_q + SW'($countones(sq_live & ~sq_killed));
    end else begin
      lq_head_q  <= lq_pop ? lq_second : lq_head_q;
      sq_head_q  <= sq_pop ? sq_second : sq_head_q;
      lq_tail_q  <= lq_tail_q + LW'(lq_push);
      sq_tail_q  <= sq_tail_q + SW'(sq_push);
      lq_count_q <= lq_pop ? lq_grown - (LW+1)'(1) : lq_grown;
      sq_count_q <= sq_pop ? sq_grown - (SW+1)'(1) : sq_grown;
      if (lq_push) begin
        lq_id_q[lq_tail_q]     <= allocate_id_i;
        lq_ready_q[lq_tail_q]  <= 0;
        lq_issued_q[lq_tail_q] <= 0;
      end
      if (sq_push) begin
        sq_id_q[sq_tail_q]         <= allocate_id_i;
        sq_ready_q[sq_tail_q]      <= 0;
        sq_data_ready_q[sq_tail_q] <= 0;
      end
    end
    if (!rst_i && !flush_i) begin
      for (int i = 0; i < LQ_N; i++)
        if (address_i && lq_live[i] && lq_id_q[i] == address_id_i) begin
          lq_ready_q[i]    <= 1;
          lq_address_q[i]  <= address_value_i;
          lq_size_q[i]     <= address_size_i;
          lq_unsigned_q[i] <= address_unsigned_i;
          lq_early_q[i]    <= address_early_i;
        end
      for (int s = 0; s < SQ_N; s++) begin
        if (address_i && sq_live[s] && sq_id_q[s] == address_id_i) begin
          sq_ready_q[s]   <= 1;
          sq_address_q[s] <= address_value_i;
          sq_mask_q[s]    <= address_mask_i;
        end
        if (data_i && sq_live[s] && sq_id_q[s] == data_id_i) begin
          sq_data_ready_q[s] <= 1;
          sq_data_q[s]       <= data_value_i;
        end
      end
      if (load_take_i && load_valid_o) lq_issued_q[pick_q] <= 1;
    end
  end

  // ============================================================================
  // ASSERTIONS
  // ============================================================================
`ifndef SYNTHESIS
  always_ff @(posedge clk_i) if (!rst_i) begin
    assert (!allocate_i || allocate_ready_o) else $fatal(1, "LSQ_ALLOCATE");
    assert (!(allocate_load_i && allocate_store_i)) else $fatal(1, "LSQ_KIND");
    assert (!(flush_i || recover_i) || (!allocate_i && !retire_i)) else $fatal(1, "LSQ_RECOVERY");
    assert (!sq_pop || (sq_ready_q[sq_head_q] && sq_data_ready_q[sq_head_q])) else $fatal(1, "LSQ_STORE_READY");
    assert (!load_take_i || load_valid_o) else $fatal(1, "LSQ_TAKE");
    assert (int'(lq_count_q) <= LQ_N && LW'(lq_head_q + LW'(lq_count_q)) == lq_tail_q) else $fatal(1, "LSQ_LOAD_SHAPE");
    assert (int'(sq_count_q) <= SQ_N && SW'(sq_head_q + SW'(sq_count_q)) == sq_tail_q) else $fatal(1, "LSQ_STORE_SHAPE");
    for (int k = 1; k < LQ_N; k++)
      if (k < int'(lq_count_q)) assert (is_younger(lq_id_q[LW'(lq_head_q + LW'(k))][ROB_W-1:0],
        lq_id_q[LW'(lq_head_q + LW'(k - 1))][ROB_W-1:0], head_slot_i)) else $fatal(1, "LSQ_LOAD_ORDER");
    for (int k = 1; k < SQ_N; k++)
      if (k < int'(sq_count_q)) assert (is_younger(sq_id_q[SW'(sq_head_q + SW'(k))][ROB_W-1:0],
        sq_id_q[SW'(sq_head_q + SW'(k - 1))][ROB_W-1:0], head_slot_i)) else $fatal(1, "LSQ_STORE_ORDER");
    assert ((lq_live & lq_issued_q & ~lq_ready_q) == 0) else $fatal(1, "LSQ_ISSUED_READY");
    assert (pick_hot_q == oldest(lq_live & lq_ready_q & lq_early_q & ~lq_issued_q, after_head)
            && pick_found_q == |pick_hot_q && (!pick_found_q || pick_hot_q[pick_q])) else $fatal(1, "LSQ_PICK_AHEAD");
  end
`endif
endmodule
`default_nettype wire
