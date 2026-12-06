`default_nettype none
// Combined rename, issue queue, reorder buffer, and 6R2W physical register file.
module rename_issue_rob (
  // clock and control
  input  wire clk_i, rst_i, running_i,
  input  wire resources_ready_i,
  // dispatch candidates
  input  wire [1:0]             valid_i, cfi_i, solo_i, queue_skip_i,
  input  wire [1:0][4:0]        rs1_i, rs2_i, rd_i,
  input  wire [1:0][31:0]       pc_i,
  input  wire [1:0][1:0]        eligible_i,
  input  wire [1:0][63:0]       payload_i,
  // completion offers
  input  wire [1:0]             complete_offer_i, complete_solo_i,
  input  wire [1:0][5:0]        complete_id_i,
  input  core_pkg::complete_t [1:0] complete_i,
  // branch resolution
  input  wire                   resolve_offer_i, resolve_grant_i, recover_hold_i, mispredict_i,
  input  wire [5:0]             resolve_id_i,
  // serial head retirement and trap
  input  wire                   serial_offer_i,
  input  wire [5:0]             serial_id_i,
  input  wire [31:0]            serial_rd_value_i, serial_next_pc_i,
  input  wire                   trap_ready_i,
  input  wire [11:0]            head_source_i,
  // issue ports and early forwarding
  input  wire [1:0]             port_ready_i,
  input  wire [5:0]             early_valid_i,
  input  wire [5:0][5:0]        early_destination_i,
  input  wire [3:0]             read_early_i,

  // dispatch results
  output wire [1:0]             allocate_accept_o,
  output wire [1:0][5:0]        allocate_id_o,
  output wire [5:0]             source1_o, source2_o,
  // completion, resolution, retirement, and traps
  output wire [1:0]             complete_accept_o,
  output wire                   resolve_accept_o, branch_recover_o,
  output wire [1:0]             retire_accept_o,
  output core_pkg::retire_info_t [1:0] retire_info_o,
  output wire                   trap_valid_o, trap_accept_o,
  output core_pkg::trap_info_t  trap_info_o,
  output wire                   serial_accept_o,
  // issue outputs and operand read data
  output wire [1:0]             issue_o,
  output wire [1:0][5:0]        issue_id_o, issue_destination_o,
  output wire [1:0][1:0][5:0]   issue_source_o,
  output wire [1:0][63:0]       issue_payload_o,
  output wire [1:0][1:0][31:0]  read_data_o,
  output wire [63:0]            head_data_o,
  output wire [1:0]             head_ready_o,
  // head and checkpoints
  output wire                   head_valid_o,
  output wire [5:0]             head_id_o,
  output wire [31:0]            head_pc_o,
  output wire [2:0]             checkpoint_id_o, issue_checkpoint_o, resolve_checkpoint_o
);

  import core_pkg::*;

  // ============================================================================
  // DISPATCH QUALIFICATION AND WRITEBACK ARBITRATION
  // ============================================================================
  wire [1:0]       rob_alloc_ready, rob_alloc_accept, rename_ready, iq_ready, dispatch_ok;
  wire [1:0]       complete_ready, complete_accept;
  wire [1:0][5:0]  complete_dest, alloc_dest, alloc_stale;
  wire [1:0][1:0][5:0] renamed_source;
  wire [1:0][1:0]  renamed_ready;
  wire [1:0]       retire_valid, rob_retire_accept;
  wire [1:0][4:0]  retire_rd;
  wire [1:0][5:0]  retire_dest, retire_stale;
  wire             serial_ready, serial_accept, resolve_ready, resolve_accept, branch_recover;
  wire             trap_valid, trap_accept;

  wire [1:0]       wb_accept;
  wire [1:0][5:0]  wb_dest;
  wire [1:0][31:0] wb_data;

  assign dispatch_ok[0] = valid_i[0] && running_i && resources_ready_i
                        && rob_alloc_ready[0] && rename_ready[0] && (queue_skip_i[0] || iq_ready[0]);
  assign dispatch_ok[1] = dispatch_ok[0] && valid_i[1]
                        && rob_alloc_ready[1] && rename_ready[1]
                        && (queue_skip_i[1] || (queue_skip_i[0] ? iq_ready[0] : iq_ready[1]));

  assign allocate_accept_o = rob_alloc_accept;
  assign source1_o         = renamed_source[0][0];
  assign source2_o         = renamed_source[0][1];
  assign complete_accept_o = complete_accept;
  assign resolve_accept_o  = resolve_accept;
  assign branch_recover_o  = branch_recover;
  assign retire_accept_o   = rob_retire_accept;
  assign trap_valid_o      = trap_valid;
  assign trap_accept_o     = trap_accept;
  assign serial_accept_o   = serial_accept;

  wire serial_wb = serial_accept && retire_dest[0] != 6'd0;
  assign wb_accept[0] = serial_wb
                      || (complete_accept[0] && !complete_i[0].trap && complete_dest[0] != 6'd0);
  assign wb_dest[0]   = serial_wb ? retire_dest[0] : complete_dest[0];
  assign wb_data[0]   = serial_wb ? serial_rd_value_i : complete_i[0].rd_value;

  assign wb_accept[1] = complete_accept[1] && !complete_i[1].trap && complete_dest[1] != 6'd0;
  assign wb_dest[1]   = complete_dest[1];
  assign wb_data[1]   = complete_i[1].rd_value;

  // ============================================================================
  // RENAME, ISSUE QUEUE, ROB, AND PRF INSTANCES
  // ============================================================================
  rename_unit rename (
    .clk_i                (clk_i),
    .rst_i                (rst_i),
    .allocate_i           (dispatch_ok),
    .cfi_i                (cfi_i),
    .allocate_slot_i      ({allocate_id_o[1][4:0], allocate_id_o[0][4:0]}),
    .rs1_i                (rs1_i),
    .rs2_i                (rs2_i),
    .rd_i                 (rd_i),
    .wb_accept_i          (wb_accept),
    .wb_destination_i     (wb_dest),
    .resolve_free_i       (resolve_accept && !mispredict_i),
    .recover_i            (branch_recover),
    .recover_slot_i       (resolve_id_i[4:0]),
    .head_slot_i          (head_id_o[4:0]),
    .issue_slot_i         (issue_id_o[0][4:0]),
    .retire_accept_i      (rob_retire_accept),
    .retire_rd_i          (retire_rd),
    .retire_destination_i (retire_dest),
    .retire_stale_i       (retire_stale),
    .trap_accept_i        (trap_accept),
    .head_source_i        ({head_source_i[11:6], head_source_i[5:0]}),
    .ready_o              (rename_ready),
    .source_o             (renamed_source),
    .source_ready_o       (renamed_ready),
    .destination_o        (alloc_dest),
    .stale_o              (alloc_stale),
    .head_source_ready_o  (head_ready_o),
    .checkpoint_id_o      (checkpoint_id_o),
    .issue_checkpoint_o   (issue_checkpoint_o),
    .resolve_checkpoint_o (resolve_checkpoint_o)
  );

  reorder_buffer rob (
    .clk_i                  (clk_i),
    .rst_i                  (rst_i),
    .allocate_i             (dispatch_ok),
    .allocate_cfi_i         (cfi_i),
    .allocate_solo_i        (solo_i),
    .allocate_rd_i          ({rd_i[1], rd_i[0]}),
    .allocate_pc_i          ({pc_i[1], pc_i[0]}),
    .allocate_destination_i ({alloc_dest[1], alloc_dest[0]}),
    .allocate_stale_i       ({alloc_stale[1], alloc_stale[0]}),
    .complete_offer_i       (complete_offer_i),
    .complete_take_i        (complete_offer_i & complete_ready),
    .complete_solo_i        (complete_solo_i),
    .complete_id_i          ({complete_id_i[1], complete_id_i[0]}),
    .complete_i             (complete_i),
    .resolve_offer_i        (resolve_offer_i),
    .resolve_take_i         (resolve_offer_i && resolve_grant_i && resolve_ready),
    .mispredict_i           (mispredict_i),
    .resolve_id_i           (resolve_id_i),
    .retire_take_i          (retire_valid & {2{running_i}}),
    .serial_offer_i         (serial_offer_i),
    .serial_id_i            (serial_id_i),
    .serial_next_pc_i       (serial_next_pc_i),
    .trap_take_i            (trap_ready_i && running_i),
    .recover_hold_i         (recover_hold_i),
    .allocate_ready_o       (rob_alloc_ready),
    .allocate_accept_o      (rob_alloc_accept),
    .allocate_id_o          (allocate_id_o),
    .complete_ready_o       (complete_ready),
    .complete_accept_o      (complete_accept),
    .complete_destination_o ({complete_dest[1], complete_dest[0]}),
    .resolve_ready_o        (resolve_ready),
    .resolve_accept_o       (resolve_accept),
    .branch_recover_o       (branch_recover),
    .retire_valid_o         (retire_valid),
    .retire_accept_o        (rob_retire_accept),
    .retire_rd_o            ({retire_rd[1], retire_rd[0]}),
    .retire_destination_o   ({retire_dest[1], retire_dest[0]}),
    .retire_stale_o         ({retire_stale[1], retire_stale[0]}),
    .retire_info_o          (retire_info_o),
    .serial_ready_o         (serial_ready),
    .serial_accept_o        (serial_accept),
    .trap_valid_o           (trap_valid),
    .trap_accept_o          (trap_accept),
    .trap_info_o            (trap_info_o),
    .head_valid_o           (head_valid_o),
    .head_id_o              (head_id_o),
    .head_pc_o              (head_pc_o)
  );

  issue_queue iq (
    .clk_i                  (clk_i),
    .rst_i                  (rst_i),
    .flush_i                (trap_accept),
    .recover_i              (branch_recover),
    .hold_i                 (trap_valid || recover_hold_i || !running_i),
    .head_slot_i            (head_id_o[4:0]),
    .recover_slot_i         (resolve_id_i[4:0]),
    .dispatch_i             (dispatch_ok & ~queue_skip_i),
    .dispatch_id_i          (allocate_id_o),
    .dispatch_source_i      (renamed_source),
    .dispatch_ready_i       (renamed_ready),
    .dispatch_eligible_i    (eligible_i),
    .dispatch_destination_i (alloc_dest),
    .dispatch_payload_i     (payload_i),
    .wb_accept_i            (wb_accept),
    .wb_destination_i       (wb_dest),
    .port_ready_i           (port_ready_i),
    .early_valid_i          (early_valid_i),
    .early_destination_i    (early_destination_i),
    .dispatch_ready_o       (iq_ready),
    .issue_o                (issue_o),
    .issue_id_o             (issue_id_o),
    .read_address_o         (issue_source_o),
    .issue_destination_o    (issue_destination_o),
    .issue_payload_o        (issue_payload_o)
  );

  wire [191:0] prf_rdata;
  prf_4r2w prf (
    .clk_i       (clk_i),
    .rst_i       (rst_i),
    .raddr_i     ({head_source_i, issue_source_o[1][1], issue_source_o[1][0], issue_source_o[0][1], issue_source_o[0][0]}),
    .wb_accept_i (wb_accept),
    .waddr_i     ({wb_dest[1], wb_dest[0]}),
    .wdata_i     ({wb_data[1], wb_data[0]}),
    .rdata_o     (prf_rdata)
  );

  assign read_data_o = prf_rdata[127:0];
  assign head_data_o = prf_rdata[191:128];

  wire unused_misc = ^{serial_ready, early_valid_i, early_destination_i, read_early_i};

  // ============================================================================
  // ASSERTIONS
  // ============================================================================
`ifndef SYNTHESIS
  always_ff @(posedge clk_i) if (!rst_i) begin
    assert (rob_alloc_accept == dispatch_ok) else $fatal(1, "RIR_ALLOC_SYNC");
    assert (serial_accept == (serial_offer_i && serial_ready && rob_retire_accept[0]))
      else $fatal(1, "RIR_SERIAL_ACCEPT");
    assert (!serial_wb || !(complete_accept[0] && !complete_i[0].trap && complete_dest[0] != 6'd0))
      else $fatal(1, "RIR_WB0_CONFLICT");
    for (int port_id = 0; port_id < 2; port_id++)
      for (int op = 0; op < 2; op++)
        assert (!issue_o[port_id] || issue_source_o[port_id][op] == 6'd0
                || read_early_i[port_id*2 + op] || rename.ready_q[issue_source_o[port_id][op]]
                || (wb_accept[0] && wb_dest[0] == issue_source_o[port_id][op])
                || (wb_accept[1] && wb_dest[1] == issue_source_o[port_id][op]))
          else $fatal(1, "RIR_ISSUE_READY");
  end
`endif
endmodule
`default_nettype wire
