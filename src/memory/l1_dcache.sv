`default_nettype none
// Two-way write-back L1 data cache with one miss slot and word-serial SRAM refill.
module l1_dcache #(parameter bit DATA_MACRO = 1'b1) (
  // clock, reset, and control
  input  wire        clk_i, rst_i,
  input  wire        kill_i,              // cancel loads, including new arrivals; stores and fills continue
  // load request
  input  wire        load_valid_i,
  input  wire [3:0]  load_id_i,
  input  wire [31:0] load_address_i,
  input  wire [1:0]  load_size_i,
  input  wire        load_unsigned_i,
  // store-buffer write port
  input  wire        write_valid_i,       // store-buffer head, held with its fields until write_done_o
  input  wire [31:0] write_address_i,
  input  wire [31:0] write_data_i,
  input  wire [3:0]  write_mask_i,
  // clean request
  input  wire        clean_i,
  // memory port
  input  wire                             mem_request_ready_i,
  input  wire                             mem_response_valid_i,
  input  memory_protocol_pkg::mem_response_t mem_response_i,

  // load result
  output wire                             load_ready_o,
  output wire                             response_valid_o,
  output wire [3:0]                       response_id_o,
  output logic [31:0]                     response_data_o,
  // write, clean, and fault status
  output wire                             write_done_o,
  output wire                             clean_done_o,
  output wire                             busy_o,
  output wire                             fatal_o,
  // memory port
  output wire                             mem_request_valid_o,
  output memory_protocol_pkg::mem_request_t mem_request_o,
  output wire                             mem_response_ready_o
);

  import memory_protocol_pkg::*;

  // ============================================================================
  // CONFIGURATION AND STATE
  // ============================================================================
  localparam int SETS             = 16;
  localparam int WAYS             = 2;
  localparam int INDEX_BITS       = $clog2(SETS);
  localparam int TAG_BITS         = 27 - INDEX_BITS;
  localparam int WRITE_WAIT_LIMIT = 4;

  typedef struct packed {
    logic       write;
    logic [3:0] id;
    logic [31:0] address;
    logic [1:0]  size;
    logic        unsigned_load;
  } access_t;

  typedef enum logic [2:0] {
    IDLE, CLEAN_SCAN, CLEAN_READ, WB_REQUEST, WB_RESPONSE, FILL_REQUEST, FILL_RESPONSE, INSTALL
  } state_e;

  state_e state_q;
  logic [SETS-1:0][WAYS-1:0]               valid_q, dirty_q;
  logic [SETS-1:0][WAYS-1:0][TAG_BITS-1:0] tag_q;
  logic [SETS-1:0]                         lru_q;
  access_t stage_q, slot_q, target_q;
  logic stage_valid_q, stage_slot_q, slot_full_q, slot_miss_q, target_live_q, replay_pending_q, install_last_q;
  logic miss_way_q;
  logic write_busy_q, land_valid_q, land_way_q;
  logic [26:0]  writeback_line_q;
  logic [255:0] line_q, victim_q;
  logic copy_pending_q, copy_after_victim_q, writeback_pending_q, victim_capture_q, drain_way_q;
  logic [INDEX_BITS-1:0]                 drain_set_q;
  logic [2:0]                            copy_word_q, victim_count_q;
  logic [1:0]                            victim_pair_q;
  logic [$clog2(WRITE_WAIT_LIMIT+1)-1:0] wait_q;
  logic cleaning_q, walk_q, clean_done_q, fatal_q;
  logic [INDEX_BITS:0]                   clean_index_q;
  logic [3:0]                            transaction_q;
  logic [WAYS-1:0][TAG_BITS-1:0]         read_tag;
  wire [31:0] sram_dout0, sram_dout1;

  // ============================================================================
  // ADMISSION AND REPLAY
  // ============================================================================
  wire miss_busy  = state_q != IDLE;
  // Hits can proceed during the post-refill writeback.
  wire admit_busy = miss_busy && !(writeback_pending_q && (state_q == WB_REQUEST || state_q == WB_RESPONSE));
  wire drain_busy = copy_pending_q || writeback_pending_q;
  wire write_force = wait_q == $bits(wait_q)'(WRITE_WAIT_LIMIT);
  wire base = !slot_full_q && !(stage_valid_q && (admit_busy || stage_slot_q)) && !replay_pending_q && !cleaning_q
    && !fatal_q;
  wire write_enter = write_valid_i && !write_busy_q && base;
  wire slot_go     = slot_full_q && !replay_pending_q && !admit_busy && (slot_miss_q || !write_force);
  assign load_ready_o = base && !write_enter && !write_force;

  access_t next_access;
  always_comb begin
    if (replay_pending_q) next_access = target_q;
    else if (slot_full_q) next_access = slot_q;
    else if (write_valid_i && !write_busy_q)
      next_access = '{write: 1'b1, id: 4'd0, address: write_address_i, size: 2'd2, unsigned_load: 1'b0};
    else
      next_access = '{write: 1'b0, id: load_id_i, address: load_address_i, size: load_size_i,
                      unsigned_load: load_unsigned_i};
  end

  wire enter      = !(kill_i && !next_access.write)
    && (replay_pending_q || slot_go || write_enter || (load_valid_i && load_ready_o));
  wire load_enter = enter && !next_access.write && !(slot_go && slot_miss_q);
  wire [INDEX_BITS-1:0] clean_set = clean_index_q[INDEX_BITS:1];
  wire clean_way                  = clean_index_q[0];
  wire [INDEX_BITS-1:0] read_set  = walk_q ? clean_set : next_access.address[5 +: INDEX_BITS];

  // ============================================================================
  // LOOKUP
  // ============================================================================
  wire [INDEX_BITS-1:0] stage_set  = stage_q.address[5 +: INDEX_BITS];
  wire [INDEX_BITS-1:0] target_set = target_q.address[5 +: INDEX_BITS];
  wire [INDEX_BITS-1:0] write_set  = write_address_i[5 +: INDEX_BITS];
  wire [WAYS-1:0] way_valid = valid_q[stage_set];
  wire [WAYS-1:0] hit_way;
  for (genvar w = 0; w < WAYS; w++) begin : g_hit
    assign hit_way[w] = way_valid[w] && read_tag[w] == stage_q.address[31 -: TAG_BITS];
  end

  wire hit          = |hit_way;
  wire victim_way   = !way_valid[0] ? 1'b0 : !way_valid[1] ? 1'b1 : lru_q[stage_set];
  wire stage_live   = stage_valid_q && !(kill_i && !stage_q.write);
  // A same-set lookup at installation sees the old tags.
  wire install_race = install_last_q && target_set == stage_set;
  // Delay eviction until the pending store lands.
  wire landing_race = land_valid_q && write_set == stage_set && land_way_q == victim_way;
  wire decide_hit   = stage_live && hit && !install_race;
  wire park         = stage_live && (install_race || (!hit && (miss_busy || landing_race)));
  wire start_miss   = stage_live && !hit && !install_race && !miss_busy && !landing_race;

  // ----------------------------------------------------------------------------
  // hit data
  wire line_answer = copy_pending_q && stage_set == drain_set_q && hit_way[drain_way_q];
  wire [31:0] hit_word = line_answer ? line_q[32*stage_q.address[4:2] +: 32]
    : ({32{hit_way[0]}} & sram_dout0) | ({32{hit_way[1]}} & sram_dout1);
  wire [31:0] shifted = hit_word >> {stage_q.address[1:0], 3'b000};

  assign response_valid_o = decide_hit && !stage_q.write && !fatal_q;
  assign response_id_o    = stage_q.id;
  always_comb case (stage_q.size)
    2'd0:    response_data_o = {{24{!stage_q.unsigned_load && shifted[7]}}, shifted[7:0]};
    2'd1:    response_data_o = {{16{!stage_q.unsigned_load && shifted[15]}}, shifted[15:0]};
    default: response_data_o = shifted;
  endcase

  // ============================================================================
  // SRAM PORT SEQUENCING
  // ============================================================================
  wire victim_need     = (writeback_pending_q || state_q == CLEAN_READ) && victim_count_q != 3'd4;
  wire victim_full     = victim_count_q == 3'd4 && !victim_capture_q;
  wire copy_ready      = copy_pending_q && (!copy_after_victim_q || victim_count_q > {1'b0, copy_word_q[2:1]});
  wire port0_free      = !load_enter && !fatal_q;
  wire land_go         = land_valid_q && port0_free;
  wire land_on_drain   = copy_pending_q && write_set == drain_set_q && land_way_q == drain_way_q;
  wire land_merge_only = land_on_drain && write_address_i[4:2] >= copy_word_q;
  wire copy_go         = copy_ready && !land_valid_q && port0_free;
  wire victim_go       = victim_need && !land_valid_q && !copy_ready && port0_free;
  wire write_wait      = (land_valid_q || copy_pending_q) && load_enter;
  wire install_go      = state_q == INSTALL && !land_valid_q && !fatal_q;
  assign write_done_o  = land_go;

  wire [INDEX_BITS-1:0] victim_set = walk_q ? clean_set : target_set;
  wire [7:0] victim_word = {walk_q ? clean_way : miss_way_q, victim_set, victim_count_q[1:0], 1'b0};
  logic       sram_csb0, sram_web0, sram_csb1;
  logic [7:0] sram_addr0, sram_addr1;

  always_comb begin
    {sram_csb0, sram_web0, sram_csb1} = 3'b111;
    sram_addr0 = {1'b0, next_access.address[5 +: INDEX_BITS], next_access.address[4:2]};
    sram_addr1 = {1'b1, next_access.address[5 +: INDEX_BITS], next_access.address[4:2]};
    if (load_enter) {sram_csb0, sram_csb1} = 2'b00;
    else if (land_go) begin
      {sram_csb0, sram_web0} = {2{land_merge_only}};
      sram_addr0 = {land_way_q, write_set, write_address_i[4:2]};
    end else if (copy_go) begin
      {sram_csb0, sram_web0} = 2'b00;
      sram_addr0 = {drain_way_q, drain_set_q, copy_word_q};
    end else if (victim_go) begin
      {sram_csb0, sram_csb1} = 2'b00;
      {sram_addr0, sram_addr1} = {victim_word, victim_word | 8'd1};
    end
  end

  l1_dcache_sram #(.USE_MACRO(DATA_MACRO)) u_data (
    .clk_i    (clk_i),
    .csb0_i   (sram_csb0),
    .web0_i   (sram_web0),
    .wmask0_i (land_valid_q ? write_mask_i : 4'hf),
    .addr0_i  (sram_addr0),
    .din0_i   (land_valid_q ? write_data_i : line_q[32*copy_word_q +: 32]),
    .dout0_o  (sram_dout0),
    .csb1_i   (sram_csb1),
    .addr1_i  (sram_addr1),
    .dout1_o  (sram_dout1)
  );

  // ============================================================================
  // EXTERNAL MEMORY TRANSACTION
  // ============================================================================
  wire waiting = state_q == WB_RESPONSE || state_q == FILL_RESPONSE;
  assign mem_request_valid_o  = ((state_q == WB_REQUEST && victim_full) || (state_q == FILL_REQUEST && !copy_pending_q))
    && !fatal_q;
  assign mem_response_ready_o = waiting && !fatal_q;
  wire malformed = mem_response_valid_i && (!waiting || mem_response_i.transaction_id != transaction_q
    || !(mem_response_i.status inside {MEM_STATUS_OK, MEM_STATUS_ACCESS_FAULT})
    || mem_response_i.uncached_read_data != 0
    || ((state_q == WB_RESPONSE || mem_response_i.status != MEM_STATUS_OK) && mem_response_i.line_read_data != 0));
  wire responded    = mem_response_valid_i && waiting && !malformed;
  wire access_fault = responded && mem_response_i.status == MEM_STATUS_ACCESS_FAULT;
  wire response_ok  = responded && !access_fault;

  always_comb begin
    mem_request_o = '0;
    if (mem_request_valid_o) begin
      mem_request_o.transaction_id = transaction_q;
      mem_request_o.write          = state_q == WB_REQUEST;
      mem_request_o.address        = {state_q == WB_REQUEST ? writeback_line_q : target_q.address[31:5], 5'd0};
      if (state_q == WB_REQUEST) begin
        mem_request_o.line_write_data = victim_q;
        mem_request_o.line_write_mask = '1;
      end
    end
  end

  // ============================================================================
  // CLEAN WALK AND STATUS
  // ============================================================================
  wire clean_start = cleaning_q && !walk_q && !stage_valid_q && !slot_full_q && !replay_pending_q && !write_busy_q
    && !drain_busy;
  wire walk_step   = (state_q == CLEAN_SCAN && !dirty_q[clean_set][clean_way])
    || (state_q == WB_RESPONSE && walk_q && response_ok);

  assign clean_done_o = clean_done_q && !fatal_q;
  assign busy_o       = fatal_q || stage_valid_q || slot_full_q || miss_busy || replay_pending_q || write_busy_q
    || cleaning_q || drain_busy;
  assign fatal_o      = fatal_q;

  // ============================================================================
  // SEQUENTIAL STATE
  // ============================================================================
  always_ff @(posedge clk_i) begin
    if (install_go) tag_q[target_set][miss_way_q] <= target_q.address[31 -: TAG_BITS];
    read_tag <= tag_q[read_set];
  end

  always_ff @(posedge clk_i) begin
    if (rst_i) begin
      state_q <= IDLE;
      {valid_q, dirty_q, lru_q} <= '0;
      {stage_valid_q, slot_full_q, target_live_q, replay_pending_q, install_last_q} <= '0;
      {write_busy_q, land_valid_q, cleaning_q, walk_q, clean_done_q, fatal_q} <= '0;
      {copy_pending_q, copy_after_victim_q, writeback_pending_q, victim_capture_q, victim_count_q, wait_q} <= '0;
      transaction_q <= '0;
    end else begin
      stage_valid_q <= enter;
      stage_slot_q  <= slot_go;
      stage_q       <= next_access;
      if (!slot_full_q || slot_go) begin
        slot_q      <= stage_q;
        slot_miss_q <= !hit && !install_race && !install_go;
      end else if (install_go) slot_miss_q <= 0;
      slot_full_q      <= park || (slot_full_q && !slot_go && !(kill_i && !slot_q.write));
      replay_pending_q <= install_go && target_live_q && !(kill_i && !target_q.write);
      install_last_q   <= install_go;
      if (state_q == IDLE) begin
        target_q         <= stage_q;
        target_live_q    <= start_miss;
        miss_way_q       <= victim_way;
        writeback_line_q <= {read_tag[victim_way], stage_set};
      end else if (kill_i && !target_q.write) target_live_q <= 0;

      if (write_enter) write_busy_q <= 1;
      else if (land_go) write_busy_q <= 0;
      if (decide_hit && stage_q.write) begin
        land_valid_q <= 1;
        land_way_q   <= hit_way[1];
      end else if (land_go) land_valid_q <= 0;
      if (land_go && land_on_drain)
        for (int b = 0; b < 4; b++)
          if (write_mask_i[b]) line_q[32*write_address_i[4:2] + 8*b +: 8] <= write_data_i[8*b +: 8];

      if (install_go) {copy_pending_q, copy_word_q, drain_set_q, drain_way_q} <= {1'b1, 3'd0, target_set, miss_way_q};
      else if (copy_go) begin
        copy_word_q <= copy_word_q + 1'b1;
        if (&copy_word_q) copy_pending_q <= 0;
      end
      if (state_q == IDLE || state_q == CLEAN_SCAN) victim_count_q <= '0;
      else if (victim_go) victim_count_q <= victim_count_q + 1'b1;
      victim_capture_q <= victim_go;
      victim_pair_q    <= victim_count_q[1:0];
      if (victim_capture_q) victim_q[64*victim_pair_q +: 64] <= {sram_dout1, sram_dout0};
      if (install_go) copy_after_victim_q <= writeback_pending_q && victim_count_q != 3'd4;
      else if (victim_count_q == 3'd4) copy_after_victim_q <= 0;
      if (write_wait || (victim_need && load_enter)) begin
        if (!write_force) wait_q <= wait_q + 1'b1;
      end else wait_q <= '0;

      if (decide_hit) lru_q[stage_set] <= !hit_way[1];
      if (start_miss) {valid_q[stage_set][victim_way], dirty_q[stage_set][victim_way]} <= 2'b00;
      if (land_go) dirty_q[write_set][land_way_q] <= 1;
      if (install_go) begin
        {valid_q[target_set][miss_way_q], dirty_q[target_set][miss_way_q]} <= 2'b10;
        lru_q[target_set] <= !miss_way_q;
      end

      if (responded) transaction_q <= transaction_q + 1'b1;
      if (malformed || access_fault) fatal_q <= 1;
      clean_done_q <= 0;
      case (state_q)
        IDLE:
          if (start_miss) begin
            writeback_pending_q <= dirty_q[stage_set][victim_way];
            state_q <= FILL_REQUEST;
          end else if (clean_start) begin
            walk_q        <= 1;
            clean_index_q <= '0;
            state_q       <= CLEAN_SCAN;
          end
        CLEAN_SCAN: if (dirty_q[clean_set][clean_way]) state_q <= CLEAN_READ;
        CLEAN_READ: if (victim_full) begin
          writeback_line_q             <= {read_tag[clean_way], clean_set};
          dirty_q[clean_set][clean_way] <= 0;
          state_q                      <= WB_REQUEST;
        end
        WB_REQUEST: if (victim_full && mem_request_ready_i) state_q <= WB_RESPONSE;
        WB_RESPONSE: if (response_ok && !walk_q) begin
          writeback_pending_q <= 0;
          state_q             <= IDLE;
        end
        FILL_REQUEST: if (mem_request_ready_i && !copy_pending_q) state_q <= FILL_RESPONSE;
        FILL_RESPONSE: if (response_ok) begin
          line_q  <= mem_response_i.line_read_data;
          state_q <= INSTALL;
        end
        INSTALL: if (install_go) state_q <= writeback_pending_q ? WB_REQUEST : IDLE;
        default: state_q <= IDLE;
      endcase
      if (walk_step) begin
        if (&clean_index_q) begin
          {walk_q, cleaning_q, clean_done_q} <= 3'b001;
          state_q <= IDLE;
        end else begin
          clean_index_q <= clean_index_q + 1'b1;
          state_q       <= CLEAN_SCAN;
        end
      end
      if (clean_i) cleaning_q <= 1;
    end
  end

  // ============================================================================
  // ASSERTIONS
  // ============================================================================
`ifndef SYNTHESIS
  logic        held_q, replayed_q, read_q, sure_miss_q;
  logic [67:0] held_fields_q;
  always_ff @(posedge clk_i) begin
    held_q        <= !rst_i && write_valid_i && !write_done_o;
    held_fields_q <= {write_address_i, write_data_i, write_mask_i};
    replayed_q    <= replay_pending_q && enter;
    read_q        <= load_enter;
    sure_miss_q   <= slot_go && slot_miss_q;
    if (!rst_i && !fatal_q) begin
      assert (!held_q || (write_valid_i && {write_address_i, write_data_i, write_mask_i} == held_fields_q))
        else $fatal(1, "DC_WRITE_HELD");
      assert (!clean_i || !(write_valid_i || write_busy_q)) else $fatal(1, "DC_CLEAN_WITH_WRITE");
      assert (!clean_i || !cleaning_q) else $fatal(1, "DC_CLEAN_TWICE");
      assert (!park || !slot_full_q || slot_go) else $fatal(1, "DC_SLOT_OVERFLOW");
      assert (!land_go || valid_q[write_set][land_way_q]) else $fatal(1, "DC_LAND_INVALID");
      assert ((dirty_q & ~valid_q) == '0) else $fatal(1, "DC_DIRTY_INVALID");
      assert (!(replayed_q && stage_live) || decide_hit) else $fatal(1, "DC_REPLAY_MISS");
      assert (!response_valid_o || line_answer || read_q) else $fatal(1, "DC_SRAM_STALE");
      assert (!(stage_valid_q && sure_miss_q && hit)) else $fatal(1, "DC_SURE_MISS");
      if (load_valid_i && load_ready_o)
        assert (load_size_i <= 2 && !(load_size_i == 2 && load_unsigned_i) && (load_size_i != 1 || !load_address_i[0])
          && (load_size_i != 2 || load_address_i[1:0] == 0)) else $fatal(1, "DC_LOAD_ACCESS");
      if (write_enter) assert (write_mask_i != 0) else $fatal(1, "DC_WRITE_MASK");
    end
    if (!rst_i) begin
      if (!fatal_q && malformed) $display("DC_PROTOCOL status=%0d id=%0d", mem_response_i.status,
                                          mem_response_i.transaction_id);
      else if (!fatal_q && access_fault && state_q == FILL_RESPONSE) $display("DC_REFILL_FAULT");
      else if (!fatal_q && access_fault) $display("DC_WRITEBACK_FAULT");
    end
  end
`endif
endmodule
`default_nettype wire
