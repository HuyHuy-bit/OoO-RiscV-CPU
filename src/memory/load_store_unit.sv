`default_nettype none
// Port-one address generation and cached early loads; stores, uncached accesses, and faults use ROB-head service.
module load_store_unit (
  // clock, reset, and recovery
  input  wire        clk_i, rst_i, flush_i,
  input  wire        recover_i,
  input  wire [4:0]  recover_slot_i,
  input  wire        head_valid_i,
  input  wire [5:0]  head_id_i,
  input  wire [1:0]  head_step_i,
  // allocation
  input  wire        allocate_valid_i, allocate_memory_i, allocate_store_i,
  input  wire [1:0]  allocate_i,
  input  wire [1:0][5:0] allocate_id_i,
  input  wire [31:0] allocate_instruction_i,
  input  wire [11:0] allocate_sources_i,
  // issue
  input  wire        issue_i,
  input  wire [5:0]  issue_id_i,
  input  wire [5:0]  issue_destination_i,
  input  wire [31:0] issue_instruction_i, source1_i, source2_i,
  // retirement and store buffer
  input  wire        retire_i,
  input  wire        clean_i,
  input  wire        committed_valid_i,
  input  wire [31:0] committed_address_i, committed_data_i,
  input  wire [3:0]  committed_mask_i,
  // completion and head path
  input  wire                             complete_take_i,
  input  wire                             head_request_valid_i,
  input  memory_protocol_pkg::mem_request_t head_request_i,
  input  wire                             head_response_ready_i,
  // data port
  input  wire                             request_ready_i,
  input  wire                             response_valid_i,
  input  memory_protocol_pkg::mem_response_t response_i,

  // allocation and head view
  output wire        allocate_ready_o,
  output wire        head_memory_o,
  output wire [31:0] head_instruction_o,
  output wire [11:0] head_sources_o,
  // completion
  output wire        complete_valid_o,
  output wire [5:0]  complete_id_o,
  output wire [5:0]  complete_destination_o,
  output wire [31:0] complete_rd_value_o,
  // status and store buffer
  output wire        busy_o, fatal_o,
  output wire        store_buffer_full_o, store_buffer_pending_o,
  output wire        clean_done_o,
  // data port
  output wire                             head_request_ready_o,
  output wire                             head_response_valid_o,
  output wire                             request_valid_o,
  output memory_protocol_pkg::mem_request_t request_o,
  output wire                             response_ready_o
);

  import core_pkg::*;
  import memory_protocol_pkg::*;

  // ============================================================================
  // ROB-SLOT DESCRIPTORS
  // ============================================================================
  logic [31:0] memory_q, done_q, head_path_q;
  logic [31:0] instruction_q [32];
  logic [11:0] sources_q [32];
  logic [5:0]  destination_q [32], forward_destination_q;

  wire [4:0] head = head_id_i[4:0];
  assign head_memory_o = head_valid_i && memory_q[head] && done_q[head] && head_path_q[head];

  // read ahead the three possible next heads; allocation metadata settles before a descriptor becomes done.
  logic [31:0] head_instruction_q;
  logic [11:0] head_sources_q;
  wire [4:0] head1 = head + 5'd1, head2 = head + 5'd2;

  always_ff @(posedge clk_i) begin
    {head_sources_q, head_instruction_q} <=
        &head_step_i ? {sources_q[head2], instruction_q[head2]}
      : |head_step_i ? {sources_q[head1], instruction_q[head1]}
                     : {sources_q[head],  instruction_q[head]};
  end

  assign head_instruction_o = head_instruction_q;
  assign head_sources_o     = head_sources_q;

  // ============================================================================
  // ADDRESS GENERATION AND DESCRIPTOR UPDATE
  // ============================================================================
  wire      generated, unused_ready;
  ls_desc_t agu_desc;

  load_store_prepare agu (
    .clk_i         (clk_i),
    .rst_i         (rst_i),
    .flush_i       (flush_i),
    .launch_i      (issue_i),
    .ready_o       (unused_ready),
    .id_i          (issue_id_i),
    .instruction_i (issue_instruction_i),
    .source1_i     (source1_i),
    .source2_i     (source2_i),
    .valid_o       (generated),
    .take_i        (generated),
    .desc_o        (agu_desc)
  );
  wire unused_agu = ^{unused_ready, agu_desc.uncached, agu_desc.fault, agu_desc.cause};

  always_ff @(posedge clk_i) begin
    if (allocate_i[0]) begin
      memory_q[allocate_id_i[0][4:0]] <= allocate_memory_i;
      done_q[allocate_id_i[0][4:0]]   <= 0;
    end
    if (allocate_i[1]) begin
      memory_q[allocate_id_i[1][4:0]] <= 0;
      done_q[allocate_id_i[1][4:0]]   <= 0;
    end
    if (allocate_i[0]) begin
      instruction_q[allocate_id_i[0][4:0]] <= allocate_instruction_i;
      sources_q[allocate_id_i[0][4:0]]     <= allocate_sources_i;
    end
    if (issue_i) destination_q[issue_id_i[4:0]] <= issue_destination_i;
    if (generated) begin
      done_q[agu_desc.id[4:0]]      <= 1;
      head_path_q[agu_desc.id[4:0]] <= agu_desc.store || agu_desc.head_only;
    end
  end

  // ============================================================================
  // DATA PORT ARBITRATION
  // ============================================================================
  typedef enum logic [1:0] {IDLE, HEAD, EARLY} owner_e;
  owner_e owner_q;
  logic head_offered_q, early_offered_q;
  wire early_request_valid, early_response_ready;
  mem_request_t early_request;

  wire select_head = owner_q == IDLE && head_request_valid_i && (head_offered_q || !early_offered_q);
  wire select_early = owner_q == IDLE && early_request_valid && !select_head;

  assign request_valid_o       = select_head || select_early;
  assign request_o             = select_head ? head_request_i : select_early ? early_request : '0;
  assign head_request_ready_o  = select_head && request_ready_i;
  wire early_request_ready     = select_early && request_ready_i;
  // a stray response goes to the head path, whose engines flag it fatal.
  assign head_response_valid_o = response_valid_i && owner_q != EARLY;
  wire early_response_valid    = response_valid_i && owner_q == EARLY;
  assign response_ready_o      = owner_q == EARLY ? early_response_ready : head_response_ready_i;

  always_ff @(posedge clk_i) begin
    if (rst_i) begin
      owner_q         <= IDLE;
      head_offered_q  <= 0;
      early_offered_q <= 0;
    end else begin
      head_offered_q  <= select_head && !request_ready_i;
      early_offered_q <= select_early && !request_ready_i;
      if (head_request_ready_o) owner_q <= HEAD;
      if (early_request_ready) owner_q <= EARLY;
      if (response_valid_i && response_ready_o && owner_q != IDLE) owner_q <= IDLE;
    end
  end

  // ============================================================================
  // LOAD SELECTION AND QUEUES
  // ============================================================================
  localparam int SB_N = 4;

  wire        lsq_valid, lsq_unsigned;
  wire [5:0]  lsq_id;
  wire [31:0] lsq_address, forward_result;
  wire [1:0]  lsq_size;
  wire [3:0]  forward_mask, memory_mask;
  wire engine_ready, engine_valid, engine_busy, engine_take;
  wire [5:0]  engine_id;
  wire [5:0]  engine_destination;
  wire [31:0] engine_data;

  logic        forward_valid_q;
  logic [5:0]  forward_id_q;
  logic [31:0] forward_data_q;

  wire start_ready    = lsq_valid && engine_ready && !forward_valid_q;
  wire launch_memory  = start_ready && forward_mask == 0;
  wire launch_forward = start_ready && memory_mask == 0;
  wire launch         = launch_memory || launch_forward;

  wire [SB_N-1:0]       sb_valid;
  wire [SB_N-1:0][31:0] sb_address, sb_data;
  wire [SB_N-1:0][3:0]  sb_mask;

  load_store_queue queues (
    .clk_i               (clk_i),
    .rst_i               (rst_i),
    .flush_i             (flush_i),
    .head_slot_i         (head),
    .allocate_load_i     (allocate_valid_i && allocate_memory_i && !allocate_store_i),
    .allocate_store_i    (allocate_valid_i && allocate_memory_i && allocate_store_i),
    .allocate_i          (allocate_i[0] && allocate_memory_i),
    .allocate_id_i       (allocate_id_i[0]),
    .allocate_ready_o    (allocate_ready_o),
    .retire_i            (retire_i),
    .retire_id_i         (head_id_i),
    .recover_i           (recover_i),
    .recover_slot_i      (recover_slot_i),
    .address_i           (generated),
    .address_id_i        (agu_desc.id),
    .address_value_i     (agu_desc.address),
    .address_mask_i      (agu_desc.byte_mask),
    .address_size_i      (agu_desc.size),
    .address_unsigned_i  (agu_desc.load_unsigned),
    .address_early_i     (!agu_desc.head_only),
    .data_i              (generated && agu_desc.store),
    .data_id_i           (agu_desc.id),
    .data_value_i        (agu_desc.write_data),
    .committed_valid_i   (sb_valid),
    .committed_address_i (sb_address),
    .committed_data_i    (sb_data),
    .committed_mask_i    (sb_mask),
    .load_valid_o        (lsq_valid),
    .load_id_o           (lsq_id),
    .load_address_o      (lsq_address),
    .load_size_o         (lsq_size),
    .load_unsigned_o     (lsq_unsigned),
    .forward_mask_o      (forward_mask),
    .memory_mask_o       (memory_mask),
    .result_o            (forward_result),
    .load_take_i         (launch)
  );

  // ============================================================================
  // CACHED EARLY-LOAD AND STORE-BUFFER EXECUTION
  // ============================================================================
  function automatic logic killed(input logic [4:0] slot);
    return flush_i || (recover_i && is_younger(slot, recover_slot_i, head));
  endfunction

  assign engine_take = complete_take_i && engine_valid && !forward_valid_q;

  logic        kill_q;
  logic [1:0]  entry_valid_q, entry_done_q;
  logic [5:0]  entry_id_q [2];
  logic [5:0]  entry_destination_q [2];
  logic [3:0]  dc_tag_q, entry_tag_q [2];
  logic [31:0] entry_data_q [2];

  wire dc_ready, dc_response, dc_busy, stores_drained, sb_ready, sb_drain;
  wire sb_write_done;
  wire [31:0] sb_write_address, sb_write_data;
  wire [3:0]  sb_write_mask, dc_tag;
  wire [31:0] dc_data;
  wire free = entry_valid_q[0];
  wire pick = !(entry_valid_q[0] && entry_done_q[0]);

  assign engine_ready           = dc_ready && !kill_q && !(&entry_valid_q);
  assign engine_valid           = |(entry_valid_q & entry_done_q);
  assign engine_id              = entry_id_q[pick];
  assign engine_destination     = entry_destination_q[pick];
  assign engine_data            = entry_data_q[pick];
  assign engine_busy            = dc_busy || !stores_drained || (|entry_valid_q);
  assign store_buffer_full_o    = !sb_ready;
  assign store_buffer_pending_o = !stores_drained;

  store_buffer #(.DEPTH(SB_N)) buffer (
    .clk_i           (clk_i),
    .rst_i           (rst_i),
    .push_i          (committed_valid_i),
    .push_address_i  (committed_address_i),
    .push_data_i     (committed_data_i),
    .push_mask_i     (committed_mask_i),
    .drain_done_i    (sb_write_done),
    .push_ready_o    (sb_ready),
    .drain_valid_o   (sb_drain),
    .drain_address_o (sb_write_address),
    .drain_data_o    (sb_write_data),
    .drain_mask_o    (sb_write_mask),
    .empty_o         (stores_drained),
    .entry_valid_o   (sb_valid),
    .entry_address_o (sb_address),
    .entry_data_o    (sb_data),
    .entry_mask_o    (sb_mask)
  );

  l1_dcache dcache (
    .clk_i                (clk_i),
    .rst_i                (rst_i),
    .kill_i               (kill_q),
    .load_valid_i         (launch_memory),
    .load_id_i            (dc_tag_q),
    .load_address_i       (lsq_address),
    .load_size_i          (lsq_size),
    .load_unsigned_i      (lsq_unsigned),
    .write_valid_i        (sb_drain),
    .write_address_i      (sb_write_address),
    .write_data_i         (sb_write_data),
    .write_mask_i         (sb_write_mask),
    .clean_i              (clean_i),
    .mem_request_ready_i  (early_request_ready),
    .mem_response_valid_i (early_response_valid),
    .mem_response_i       (response_i),
    .load_ready_o         (dc_ready),
    .response_valid_o     (dc_response),
    .response_id_o        (dc_tag),
    .response_data_o      (dc_data),
    .write_done_o         (sb_write_done),
    .clean_done_o         (clean_done_o),
    .busy_o               (dc_busy),
    .fatal_o              (fatal_o),
    .mem_request_valid_o  (early_request_valid),
    .mem_request_o        (early_request),
    .mem_response_ready_o (early_response_ready)
  );

  always_ff @(posedge clk_i) begin
    kill_q <= !rst_i && flush_i;
    if (rst_i) dc_tag_q <= 4'd0;
    else if (launch_memory) dc_tag_q <= dc_tag_q + 4'd1;
    for (int e = 0; e < 2; e++)
      if (rst_i) entry_valid_q[e] <= 0;
      else if (launch_memory && free == 1'(e)) begin
        entry_valid_q[e]       <= !killed(lsq_id[4:0]);
        entry_done_q[e]        <= 0;
        entry_id_q[e]          <= lsq_id;
        entry_tag_q[e]         <= dc_tag_q;
        entry_destination_q[e] <= destination_q[lsq_id[4:0]];
      end else if (entry_valid_q[e] && (killed(entry_id_q[e][4:0]) || (engine_take && pick == 1'(e))))
        entry_valid_q[e] <= 0;
      else if (dc_response && entry_valid_q[e] && !entry_done_q[e] && dc_tag == entry_tag_q[e]) begin
        entry_done_q[e] <= 1;
        entry_data_q[e] <= dc_data;
      end
  end

  // ============================================================================
  // FORWARDED-LOAD RESULT AND COMPLETION
  // ============================================================================
  always_ff @(posedge clk_i) begin
    if (rst_i || (forward_valid_q && (killed(forward_id_q[4:0]) || complete_take_i))) forward_valid_q <= 0;
    else if (launch_forward) begin
      forward_valid_q       <= 1;
      forward_id_q          <= lsq_id;
      forward_destination_q <= destination_q[lsq_id[4:0]];
      forward_data_q        <= forward_result;
    end
  end

  assign busy_o                 = !rst_i && (engine_busy || forward_valid_q || owner_q != IDLE || generated);
  assign complete_valid_o       = engine_valid || forward_valid_q;
  assign complete_id_o          = forward_valid_q ? forward_id_q : engine_id;
  assign complete_destination_o = forward_valid_q ? forward_destination_q : engine_destination;
  wire [31:0] complete_data     = forward_valid_q ? forward_data_q : engine_data;
  assign complete_rd_value_o    = (complete_valid_o && complete_destination_o != 0) ? complete_data : 32'd0;

  // ============================================================================
  // ASSERTIONS
  // ============================================================================
`ifndef SYNTHESIS
  logic [4:0] head_slot_q;
  always_ff @(posedge clk_i) begin
    head_slot_q <= &head_step_i ? head2 : |head_step_i ? head1 : head;
    if (!rst_i) begin
      assert (!head_request_valid_i || head_request_i.uncached) else $fatal(1, "LSU_HEAD_CACHED");
      assert (!(select_head && select_early)) else $fatal(1, "LSU_PORT_SELECT");
      assert (!(owner_q != IDLE && request_valid_o)) else $fatal(1, "LSU_PORT_OUTSTANDING");
      assert (!complete_take_i || complete_valid_o) else $fatal(1, "LSU_TAKE");
      assert (!issue_i || issue_instruction_i[6:0] inside {7'h03, 7'h23}) else $fatal(1, "LSU_ISSUE");
      if (generated) assert (memory_q[agu_desc.id[4:0]]) else $fatal(1, "LSU_GENERATED_SLOT");
      if (head_memory_o) assert (head_slot_q == head && head_instruction_q == instruction_q[head]
                                 && head_sources_q == sources_q[head]) else $fatal(1, "LSU_HEAD_VIEW");
      if (launch) assert (memory_q[lsq_id[4:0]] && done_q[lsq_id[4:0]] && !head_path_q[lsq_id[4:0]])
        else $fatal(1, "LSU_EARLY_KIND");
    end
  end
`endif
endmodule
`default_nettype wire
