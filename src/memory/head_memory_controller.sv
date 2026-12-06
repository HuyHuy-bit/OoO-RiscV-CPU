`default_nettype none
// ROB-head memory owner: prepares a load/store, handles cached stores, faults, and single-word uncached MMIO.
module head_memory_controller (
  // clock, reset, and control
  input  wire        clk_i, rst_i, recovery_i, cancel_i,
  // memory-stage operation
  input  wire        memory_valid_i,
  input  wire [5:0]  memory_id_i,
  input  wire [31:0] instruction_i, pc_i,
  // rob head
  input  wire        head_valid_i,
  input  wire [5:0]  head_id_i,
  input  wire [31:0] head_pc_i,
  // operands
  input  wire [1:0]  source_ready_i,
  input  wire [31:0] source1_i, source2_i,
  // accept handshakes
  input  wire        serial_accept_i,
  input  wire        fault_accept_i,
  input  wire        trap_accept_i,
  // store buffer status
  input  wire        store_buffer_full_i, store_buffer_pending_i,
  // data port
  input  wire                             request_ready_i,
  input  wire                             response_valid_i,
  input  memory_protocol_pkg::mem_response_t response_i,

  // head preparation and status
  output wire        read_request_o, busy_o,
  // offer handshakes
  output wire        serial_offer_o, serial_owner_o,
  output wire [5:0]  serial_id_o,
  output wire [31:0] serial_rd_value_o, serial_next_pc_o,
  output wire        fault_offer_o,
  output wire [5:0]  fault_id_o,
  output wire [3:0]  fault_cause_o,
  output wire [31:0] fault_value_o,
  output wire        trap_ready_o,
  // store view and fatal status
  output wire        committed_o, irrevocable_o, fatal_o,
  output wire [31:0] committed_address_o, committed_data_o,
  output wire [3:0]  committed_mask_o,
  // data port
  output wire                             request_valid_o,
  output memory_protocol_pkg::mem_request_t request_o,
  output wire                             response_ready_o
);

  import core_pkg::*;
  import platform_pkg::*;
  import memory_protocol_pkg::*;

  // ============================================================================
  // FSM STATE AND CONTROL
  // ============================================================================
  typedef enum logic [2:0] {IDLE, PREP, REQUEST, RESPONSE, RESULT} state_e;

  state_e      state_q;
  logic        offered_q, fault_q, fault_sent_q, rd_nonzero_q, fatal_q;
  logic [31:0] pc_q, data_q, trap_value_q;
  logic [3:0]  cause_q;

  wire      prepared, prepare_ready;
  ls_desc_t prep_desc;

  wire active          = !rst_i && !fatal_q;
  wire owner           = state_q != IDLE;
  wire owner_live      = owner && head_valid_i && head_id_i == prep_desc.id && head_pc_i == pc_q;
  wire cached_store    = state_q == PREP && prepared && prep_desc.store && !prep_desc.uncached && !prep_desc.fault;
  wire uncached_ready  = state_q == PREP && prepared && !cached_store && owner_live
                         && !recovery_i && !cancel_i && !response_valid_i && !store_buffer_pending_i;
  wire accepted_serial = serial_offer_o && serial_accept_i;
  wire accepted_fault  = fault_offer_o && fault_accept_i;
  wire accepted_trap   = trap_ready_o && trap_accept_i;
  wire release_owner   = accepted_serial || accepted_trap;
  wire cancel          = active && cancel_i && !irrevocable_o;
  wire prepare         = read_request_o && (&source_ready_i) && prepare_ready;

  wire status_valid    = response_i.status inside {MEM_STATUS_OK, MEM_STATUS_ACCESS_FAULT};
  wire malformed_rsp   = response_valid_i
                         && (state_q != RESPONSE || response_i.transaction_id != 4'd0 || !status_valid);
  wire [31:0] shifted  = response_i.uncached_read_data >> {prep_desc.address[1:0], 3'b000};
  logic [31:0] loaded_word;
  always_comb begin
    case (prep_desc.size)
      2'd0:    loaded_word = {{24{!prep_desc.load_unsigned && shifted[7]}}, shifted[7:0]};
      2'd1:    loaded_word = {{16{!prep_desc.load_unsigned && shifted[15]}}, shifted[15:0]};
      default: loaded_word = shifted;
    endcase
  end

  // ============================================================================
  // HANDSHAKE AND DATA-PORT OUTPUTS
  // ============================================================================
  assign read_request_o = active && state_q == IDLE && !recovery_i && !cancel_i && !response_valid_i
                          && memory_valid_i && head_valid_i && memory_id_i == head_id_i && pc_i == head_pc_i;
  assign busy_o         = !rst_i && owner;
  assign irrevocable_o  = active && (state_q == REQUEST || state_q == RESPONSE);
  assign fatal_o        = !rst_i && fatal_q;

  assign serial_offer_o    = active && owner_live && !cancel_i
    && ((cached_store && !store_buffer_full_i && !response_valid_i) || (state_q == RESULT && !fault_q));
  assign serial_owner_o    = owner;
  assign serial_id_o       = prep_desc.id;
  assign serial_rd_value_o = (!prep_desc.store && rd_nonzero_q) ? data_q : 32'd0;
  assign serial_next_pc_o  = pc_q + 32'd4;
  assign committed_o       = accepted_serial && cached_store;
  assign committed_address_o = {prep_desc.address[31:2], 2'b00};
  assign committed_data_o    = prep_desc.write_data;
  assign committed_mask_o    = prep_desc.byte_mask;

  assign fault_offer_o  = active && owner_live && state_q == RESULT && !cancel_i && fault_q && !fault_sent_q;
  // Retain fault ownership until accepted trap entry.
  assign trap_ready_o   = active && owner_live && state_q == RESULT && !cancel_i && fault_q && fault_sent_q;
  assign fault_id_o     = fault_offer_o ? prep_desc.id : 6'd0;
  assign fault_cause_o  = fault_offer_o ? cause_q : 4'd0;
  assign fault_value_o  = fault_offer_o ? trap_value_q : 32'd0;

  assign request_valid_o  = active && state_q == REQUEST && (!cancel_i || offered_q);
  assign response_ready_o = active && state_q == RESPONSE;
  always_comb begin
    request_o = '0;
    if (request_valid_o) begin
      request_o.write                 = prep_desc.store;
      request_o.uncached              = 1'b1;
      request_o.address               = {prep_desc.address[31:2], 2'b00};
      request_o.uncached_size         = mem_uncached_size_e'(prep_desc.size);
      request_o.uncached_write_data   = prep_desc.store ? prep_desc.write_data : 32'd0;
      request_o.uncached_write_strobe = prep_desc.store ? prep_desc.byte_mask : 4'd0;
    end
  end

  wire unused_prep = ^{prep_desc.head_only, response_i.line_read_data};

  // ============================================================================
  // FSM TRANSITIONS
  // ============================================================================
  always_ff @(posedge clk_i) begin
    if (rst_i) begin
      state_q      <= IDLE;
      offered_q    <= 1'b0;
      fault_q      <= 1'b0;
      fault_sent_q <= 1'b0;
      rd_nonzero_q <= 1'b0;
      fatal_q      <= 1'b0;
      pc_q         <= 32'd0;
      data_q       <= 32'd0;
      trap_value_q <= 32'd0;
      cause_q      <= 4'd0;
    end else if (!fatal_q) begin
      if (malformed_rsp) begin
        fatal_q <= 1'b1;
        state_q <= IDLE;
      end else if (cancel || release_owner) begin
        state_q      <= IDLE;
        offered_q    <= 1'b0;
        fault_q      <= 1'b0;
        fault_sent_q <= 1'b0;
      end else begin
        case (state_q)
          IDLE: if (prepare) begin
            state_q      <= PREP;
            pc_q         <= pc_i;
            rd_nonzero_q <= instruction_i[11:7] != 5'd0;
            offered_q    <= 1'b0;
            fault_q      <= 1'b0;
            fault_sent_q <= 1'b0;
            data_q       <= 32'd0;
          end
          PREP: if (uncached_ready) begin
            if (prep_desc.fault) begin
              state_q      <= RESULT;
              fault_q      <= 1'b1;
              cause_q      <= prep_desc.cause;
              trap_value_q <= prep_desc.address;
            end else begin
              state_q   <= REQUEST;
              offered_q <= 1'b0;
            end
          end
          REQUEST: begin
            if (request_valid_o && request_ready_i) begin
              state_q   <= RESPONSE;
              offered_q <= 1'b0;
            end else if (request_valid_o) begin
              offered_q <= 1'b1;
            end
          end
          RESPONSE: if (response_valid_i) begin
            state_q <= RESULT;
            if (response_i.status == MEM_STATUS_ACCESS_FAULT) begin
              fault_q      <= 1'b1;
              cause_q      <= prep_desc.store ? CAUSE_STORE_ACCESS_FAULT[3:0] : CAUSE_LOAD_ACCESS_FAULT[3:0];
              trap_value_q <= prep_desc.address;
            end else begin
              fault_q <= 1'b0;
              data_q  <= prep_desc.store ? 32'd0 : loaded_word;
            end
          end
          RESULT: if (accepted_fault) fault_sent_q <= 1'b1;
          default: state_q <= IDLE;
        endcase
      end
    end
  end

  // ============================================================================
  // ADDRESS PREPARATION SUBMODULE
  // ============================================================================
  load_store_prepare preparation (
    .clk_i         (clk_i),
    .rst_i         (rst_i),
    .flush_i       (cancel),
    .launch_i      (prepare),
    .ready_o       (prepare_ready),
    .id_i          (memory_id_i),
    .instruction_i (instruction_i),
    .source1_i     (source1_i),
    .source2_i     (source2_i),
    .valid_o       (prepared),
    .take_i        (release_owner),
    .desc_o        (prep_desc)
  );

  // ============================================================================
  // ASSERTIONS
  // ============================================================================
`ifndef SYNTHESIS
  logic        released_q;
  logic [5:0]  released_id_q;
  logic [31:0] released_pc_q;

  always_ff @(posedge clk_i) begin
    if (rst_i) released_q <= 1'b0;
    else begin
      released_q <= release_owner;
      if (release_owner) begin
        released_id_q <= prep_desc.id;
        released_pc_q <= pc_q;
      end
      assert (!cancel_i || !irrevocable_o) else $fatal(1, "HEAD_MEMORY_MMIO_CANCEL");
      assert (!cancel_i || !(serial_accept_i || fault_accept_i || trap_accept_i))
        else $fatal(1, "HEAD_MEMORY_CANCEL_ACCEPT");
      assert ((!serial_accept_i || serial_offer_o) && (!fault_accept_i || fault_offer_o)
        && (!trap_accept_i || trap_ready_o)) else $fatal(1, "HEAD_MEMORY_ACCEPT");
      assert (!prepare || (state_q == IDLE && prepare_ready)) else $fatal(1, "HEAD_MEMORY_PREPARE");
      if (active && !cancel_i) begin
        assert (!released_q || !(memory_valid_i && memory_id_i == released_id_q && pc_i == released_pc_q))
          else $fatal(1, "HEAD_MEMORY_RELEASE");
      end
    end
  end
`endif
endmodule
`default_nettype wire
