`default_nettype none
// Standalone self-checking subsystem TB for rename_issue_rob: bypass, bypass-on-serial, checkpoints, traps, and wrap.
module tb_rename_rob;

  import core_pkg::*;

  // ============================================================================
  // CLOCK, TEST ENCODING, AND DUT SIGNALS
  // ============================================================================
  typedef enum logic [1:0] {
    MOCK_ALU    = 2'd0,
    MOCK_BRANCH = 2'd1,
    MOCK_TRAP   = 2'd2
  } mock_op_e;

  logic clk;
  logic rst_i, running_i, resources_ready_i;

  logic [1:0]             valid_i, cfi_i, solo_i, queue_skip_i;
  logic [1:0][4:0]        rs1_i, rs2_i, rd_i;
  logic [1:0][31:0]       pc_i;
  logic [1:0][1:0]        eligible_i;
  logic [1:0][63:0]       payload_i;

  logic [1:0]             complete_offer_i, complete_solo_i;
  logic [1:0][5:0]        complete_id_i;
  complete_t [1:0]        complete_i;

  logic                   resolve_offer_i, resolve_grant_i, recover_hold_i, mispredict_i;
  logic [5:0]             resolve_id_i;

  logic                   serial_offer_i;
  logic [5:0]             serial_id_i;
  logic [31:0]            serial_rd_value_i, serial_next_pc_i;
  logic                   trap_ready_i;
  logic [11:0]            head_source_i;

  logic [1:0]             port_ready_i;
  logic [5:0]             early_valid_i;
  logic [5:0][5:0]        early_destination_i;
  logic [3:0]             read_early_i;

  wire [1:0]              allocate_accept_o;
  wire [1:0][5:0]         allocate_id_o;
  wire [5:0]              source1_o, source2_o;
  wire [1:0]              complete_accept_o;
  wire                    resolve_accept_o, branch_recover_o;
  wire [1:0]              retire_accept_o;
  retire_info_t [1:0]     retire_info_o;
  wire                    trap_valid_o, trap_accept_o;
  trap_info_t             trap_info_o;
  wire                    serial_accept_o;
  wire [1:0]              issue_o;
  wire [1:0][5:0]         issue_id_o, issue_destination_o;
  wire [1:0][1:0][5:0]    issue_source_o;
  wire [1:0][63:0]        issue_payload_o;
  wire [1:0][1:0][31:0]   read_data_o;
  wire [63:0]             head_data_o;
  wire [1:0]              head_ready_o;
  wire                    head_valid_o;
  wire [5:0]              head_id_o;
  wire [31:0]             head_pc_o;
  wire [2:0]              checkpoint_id_o, issue_checkpoint_o, resolve_checkpoint_o;

  initial begin
    clk = 1'b0;
    forever #5 clk = ~clk;
  end

  rename_issue_rob dut (
    .clk_i                  (clk),
    .rst_i                  (rst_i),
    .running_i              (running_i),
    .resources_ready_i      (resources_ready_i),
    .valid_i                (valid_i),
    .cfi_i                  (cfi_i),
    .solo_i                 (solo_i),
    .queue_skip_i           (queue_skip_i),
    .rs1_i                  (rs1_i),
    .rs2_i                  (rs2_i),
    .rd_i                   (rd_i),
    .pc_i                   (pc_i),
    .eligible_i             (eligible_i),
    .payload_i              (payload_i),
    .complete_offer_i       (complete_offer_i),
    .complete_solo_i        (complete_solo_i),
    .complete_id_i          (complete_id_i),
    .complete_i             (complete_i),
    .resolve_offer_i        (resolve_offer_i),
    .resolve_grant_i        (resolve_grant_i),
    .recover_hold_i         (recover_hold_i),
    .mispredict_i           (mispredict_i),
    .resolve_id_i           (resolve_id_i),
    .serial_offer_i         (serial_offer_i),
    .serial_id_i            (serial_id_i),
    .serial_rd_value_i      (serial_rd_value_i),
    .serial_next_pc_i       (serial_next_pc_i),
    .trap_ready_i           (trap_ready_i),
    .head_source_i          (head_source_i),
    .port_ready_i           (port_ready_i),
    .early_valid_i          (early_valid_i),
    .early_destination_i    (early_destination_i),
    .read_early_i           (read_early_i),
    .allocate_accept_o      (allocate_accept_o),
    .allocate_id_o          (allocate_id_o),
    .source1_o              (source1_o),
    .source2_o              (source2_o),
    .complete_accept_o      (complete_accept_o),
    .resolve_accept_o       (resolve_accept_o),
    .branch_recover_o       (branch_recover_o),
    .retire_accept_o        (retire_accept_o),
    .retire_info_o          (retire_info_o),
    .trap_valid_o           (trap_valid_o),
    .trap_accept_o          (trap_accept_o),
    .trap_info_o            (trap_info_o),
    .serial_accept_o        (serial_accept_o),
    .issue_o                (issue_o),
    .issue_id_o             (issue_id_o),
    .issue_destination_o    (issue_destination_o),
    .issue_source_o         (issue_source_o),
    .issue_payload_o        (issue_payload_o),
    .read_data_o            (read_data_o),
    .head_data_o            (head_data_o),
    .head_ready_o           (head_ready_o),
    .head_valid_o           (head_valid_o),
    .head_id_o              (head_id_o),
    .head_pc_o              (head_pc_o),
    .checkpoint_id_o        (checkpoint_id_o),
    .issue_checkpoint_o     (issue_checkpoint_o),
    .resolve_checkpoint_o   (resolve_checkpoint_o)
  );

  // ============================================================================
  // MOCK EXECUTION PORTS, SHADOW ROB, AND ARCHITECTURAL REFERENCE STATE
  // ============================================================================
  typedef struct packed {
    mock_op_e    kind;
    logic [31:0] pc;
    logic [29:0] imm;
  } tb_payload_t;

  // 2-port execution holder & branch resolution state
  logic [1:0]        exec_valid_q;
  logic [1:0][5:0]   exec_id_q;
  complete_t [1:0]   exec_comp_q;
  logic              exec_is_branch_q, exec_mispredict_q, exec_resolved_q;
  logic              br_recover_hold_q;
  logic [5:0]        br_recover_id_q;

  // Single serial ROB-head op queue (matches head_dispatch serial rule)
  logic              serial_pend_q;
  logic [5:0]        serial_pend_id_q;
  logic [31:0]       serial_pend_val_q, serial_pend_pc_q;

  // Shadow ROB & architectural registers updated strictly on retirement
  logic [31:0]       arch_reg [32];
  logic [31:0]       shadow_pc [32], shadow_val [32], shadow_imm [32], shadow_trap_val [32];
  logic [4:0]        shadow_rs1 [32], shadow_rs2 [32], shadow_rd [32];
  mock_op_e          shadow_kind [32];
  logic [31:0]       shadow_trap, shadow_serial;
  logic [3:0]        shadow_cause [32];
  logic [5:0]        shadow_id [32];
  logic [31:0]       next_pc;

  // Counters and observation wires
  int                pass_count, retired_count, misp_count, trap_count;
  logic [31:0]       last_trap_pc, last_trap_val;
  logic [3:0]        last_trap_cause;
  wire unused_tb_wires = ^{source1_o, source2_o, head_ready_o, checkpoint_id_o, issue_checkpoint_o,
                           resolve_checkpoint_o, retire_info_o[1].cfi_info, retire_info_o[0].cfi_info,
                           head_pc_o, issue_source_o, head_data_o[63:32]};

  function automatic logic [63:0] pack_payload(
    input mock_op_e    kind,
    input logic [31:0] pc,
    input logic [29:0] imm
  );
    tb_payload_t p;
    p.kind = kind;
    p.pc   = pc;
    p.imm  = imm;
    return p;
  endfunction

  // Combinational mock outputs driven by registered execution/serial/trap state
  always_comb begin
    port_ready_i[0] = !exec_valid_q[0] && !branch_recover_o && !trap_accept_o;
    port_ready_i[1] = !exec_valid_q[1] && !branch_recover_o && !trap_accept_o;

    complete_offer_i[0] = exec_valid_q[0] && (!exec_is_branch_q || exec_resolved_q || !exec_mispredict_q);
    complete_offer_i[1] = exec_valid_q[1];
    complete_solo_i     = 2'b00;
    complete_id_i[0]    = exec_id_q[0];
    complete_id_i[1]    = exec_id_q[1];
    complete_i          = exec_comp_q;

    // Resolve port-0 branches; hold resolve_id_i stable into branch_recover_o cycle.
    if (branch_recover_o) begin
      resolve_offer_i = 1'b0;
      resolve_id_i    = br_recover_id_q;
      mispredict_i    = 1'b1;
    end else begin
      resolve_offer_i = exec_valid_q[0] && exec_is_branch_q && !exec_resolved_q;
      resolve_id_i    = exec_id_q[0];
      mispredict_i    = exec_mispredict_q;
    end
    resolve_grant_i = 1'b1;
    recover_hold_i  = (resolve_offer_i && mispredict_i) || br_recover_hold_q || branch_recover_o;

    serial_offer_i    = serial_pend_q && head_valid_o && head_id_o == serial_pend_id_q && !recover_hold_i;
    serial_id_i       = serial_pend_id_q;
    serial_rd_value_i = serial_pend_val_q;
    serial_next_pc_i  = serial_pend_pc_q + 32'd4;

    trap_ready_i = trap_valid_o;
  end

  // Sequential capture of issues, completions, retirements, and recovery/traps
  always @(posedge clk) begin
    if (rst_i) begin
      exec_valid_q      <= 2'b00;
      exec_is_branch_q  <= 1'b0;
      exec_mispredict_q <= 1'b0;
      exec_resolved_q   <= 1'b0;
      exec_id_q         <= '0;
      exec_comp_q       <= '0;
      br_recover_hold_q <= 1'b0;
      br_recover_id_q   <= 6'd0;
      serial_pend_q     <= 1'b0;
      serial_pend_id_q  <= 6'd0;
      serial_pend_val_q <= 32'd0;
      serial_pend_pc_q  <= 32'd0;
      shadow_trap       <= 32'd0;
      shadow_serial     <= 32'd0;
      for (int i = 0; i < 32; i++) begin
        arch_reg[i]        <= 32'd0;
        shadow_pc[i]       <= 32'd0;
        shadow_val[i]      <= 32'd0;
        shadow_imm[i]      <= 32'd0;
        shadow_trap_val[i] <= 32'd0;
        shadow_rs1[i]      <= 5'd0;
        shadow_rs2[i]      <= 5'd0;
        shadow_rd[i]       <= 5'd0;
        shadow_kind[i]     <= MOCK_ALU;
        shadow_cause[i]    <= 4'd0;
        shadow_id[i]       <= 6'd0;
      end
      retired_count   <= 0;
      misp_count      <= 0;
      trap_count      <= 0;
      last_trap_pc    <= 32'd0;
      last_trap_val   <= 32'd0;
      last_trap_cause <= 4'd0;
    end else begin
      br_recover_hold_q <= !trap_accept_o && resolve_accept_o && mispredict_i;
      if (resolve_accept_o && mispredict_i) br_recover_id_q <= resolve_id_i;

      // Record dispatched shadow expectations
      for (int lane = 0; lane < 2; lane++) begin
        if (allocate_accept_o[lane]) begin
          logic [4:0]  slot;
          tb_payload_t p;
          slot = allocate_id_o[lane][4:0];
          p    = tb_payload_t'(payload_i[lane]);
          if (p.pc !== pc_i[lane]) $fatal(1, "FAIL: payload pc mismatch");
          shadow_id[slot]     <= allocate_id_o[lane];
          shadow_pc[slot]     <= pc_i[lane];
          shadow_rs1[slot]    <= rs1_i[lane];
          shadow_rs2[slot]    <= rs2_i[lane];
          shadow_rd[slot]     <= rd_i[lane];
          shadow_imm[slot]    <= {{2{p.imm[29]}}, p.imm};
          shadow_kind[slot]   <= p.kind;
          shadow_serial[slot] <= queue_skip_i[lane];
          shadow_trap[slot]   <= (p.kind == MOCK_TRAP);
          if (p.kind == MOCK_TRAP) begin
            shadow_cause[slot]    <= p.imm[19:16];
            shadow_trap_val[slot] <= {16'hdead, p.imm[15:0]};
          end
          if (queue_skip_i[lane]) begin
            serial_pend_q     <= 1'b1;
            serial_pend_id_q  <= allocate_id_o[lane];
            serial_pend_val_q <= {{2{p.imm[29]}}, p.imm};
            serial_pend_pc_q  <= pc_i[lane];
            shadow_val[slot]  <= rd_i[lane] != 5'd0 ? {{2{p.imm[29]}}, p.imm} : 32'd0;
          end
        end
      end

      if (serial_accept_o) serial_pend_q <= 1'b0;

      // Update mock execution buffers (trap / recover / complete / issue)
      if (trap_accept_o) begin
        exec_valid_q  <= 2'b00;
        serial_pend_q <= 1'b0;
        last_trap_pc    <= trap_info_o.pc;
        last_trap_cause <= trap_info_o.cause;
        last_trap_val   <= trap_info_o.value;
        trap_count      <= trap_count + 1;
        begin
          logic [4:0] hslot;
          hslot = head_id_o[4:0];
          if (!shadow_trap[hslot] || trap_info_o.pc !== shadow_pc[hslot]
              || trap_info_o.cause !== shadow_cause[hslot]
              || trap_info_o.value !== shadow_trap_val[hslot])
            $fatal(1, "FAIL: trap_info mismatch pc=0x%08x/%08x cause=%0d/%0d val=0x%08x/%08x",
                   trap_info_o.pc, shadow_pc[hslot], trap_info_o.cause, shadow_cause[hslot],
                   trap_info_o.value, shadow_trap_val[hslot]);
        end
      end else begin
        if (branch_recover_o) misp_count <= misp_count + 1;

        for (int p = 0; p < 2; p++) begin
          if (complete_accept_o[p]) exec_valid_q[p] <= 1'b0;
          if (p == 0 && resolve_accept_o) exec_resolved_q <= 1'b1;
          if (branch_recover_o && exec_valid_q[p]
              && is_younger(exec_id_q[p][4:0], resolve_id_i[4:0], head_id_o[4:0]))
            exec_valid_q[p] <= 1'b0;
        end

        for (int p = 0; p < 2; p++) begin
          if (issue_o[p]) begin
            tb_payload_t pay;
            logic [31:0] res;
            complete_t   c;
            logic [4:0]  slot;
            pay  = tb_payload_t'(issue_payload_o[p]);
            slot = issue_id_o[p][4:0];
            c    = '0;
            res  = 32'd0;
            if (pay.kind == MOCK_ALU) begin
              res        = read_data_o[p][0] + read_data_o[p][1] + {{2{pay.imm[29]}}, pay.imm};
              c.rd_value = issue_destination_o[p] != 6'd0 ? res : 32'd0;
              c.next_pc  = pay.pc + 32'd4;
              shadow_val[slot] <= c.rd_value;
            end else if (pay.kind == MOCK_BRANCH) begin
              c.next_pc            = pay.pc + 32'd4;
              c.cfi_info.is_branch = 1'b1;
              shadow_val[slot]     <= 32'd0;
            end else begin
              c.trap       = 1'b1;
              c.trap_cause = pay.imm[19:16];
              c.trap_value = {16'hdead, pay.imm[15:0]};
            end
            exec_valid_q[p] <= 1'b1;
            exec_id_q[p]    <= issue_id_o[p];
            exec_comp_q[p]  <= c;
            if (p == 0) begin
              exec_is_branch_q  <= (pay.kind == MOCK_BRANCH);
              exec_mispredict_q <= (pay.kind == MOCK_BRANCH) && pay.imm[0];
              exec_resolved_q   <= 1'b0;
            end
          end
        end
      end

      // Verify retirement PCs, check DUT values vs independent arch_reg model, and update arch_reg.
      if (|retire_accept_o) begin
        logic [31:0] next_arch [32];
        next_arch = arch_reg;
        retired_count <= retired_count + int'($countones(retire_accept_o));
        for (int lane = 0; lane < 2; lane++) begin
          if (retire_accept_o[lane]) begin
            logic [4:0]  slot;
            logic [31:0] exp_val;
            slot = head_id_o[4:0] + 5'(lane);
            if (shadow_id[slot][4:0] !== slot) $fatal(1, "FAIL: shadow_id slot mismatch");
            if (retire_info_o[lane].pc !== shadow_pc[slot]
                || retire_info_o[lane].next_pc !== shadow_pc[slot] + 32'd4)
              $fatal(1, "FAIL: retire_info pc mismatch lane=%0d got=(0x%08x,0x%08x) exp=(0x%08x,0x%08x)",
                     lane, retire_info_o[lane].pc, retire_info_o[lane].next_pc,
                     shadow_pc[slot], shadow_pc[slot] + 32'd4);
            if (shadow_kind[slot] == MOCK_ALU) begin
              exp_val = shadow_serial[slot]
                ? shadow_imm[slot]
                : (next_arch[shadow_rs1[slot]] + next_arch[shadow_rs2[slot]] + shadow_imm[slot]);
              if (shadow_rd[slot] != 5'd0 && shadow_val[slot] !== exp_val)
                $fatal(1, "FAIL: value mismatch pc=0x%08x rd=x%0d got=0x%08x exp=0x%08x",
                       shadow_pc[slot], shadow_rd[slot], shadow_val[slot], exp_val);
              if (shadow_rd[slot] != 5'd0) next_arch[shadow_rd[slot]] = exp_val;
            end
          end
        end
        arch_reg <= next_arch;
      end
    end
  end

  // ============================================================================
  // DRIVE AND INVARIANT CHECK TASKS
  // ============================================================================
  task automatic clear_dispatch();
    valid_i      = 2'b00;
    cfi_i        = 2'b00;
    solo_i       = 2'b00;
    queue_skip_i = 2'b00;
    rs1_i        = '0;
    rs2_i        = '0;
    rd_i         = '0;
    pc_i         = '0;
    eligible_i   = '0;
    payload_i    = '0;
  endtask

  task automatic reset_dut();
    rst_i             = 1'b1;
    running_i         = 1'b1;
    resources_ready_i = 1'b1;
    head_source_i     = 12'd0;
    early_valid_i     = 6'd0;
    early_destination_i = '0;
    read_early_i      = 4'd0;
    next_pc           = 32'h00001000;
    clear_dispatch();
    repeat (4) @(negedge clk);
    rst_i = 1'b0;
    @(negedge clk);
  endtask

  task automatic dispatch_2(
    input mock_op_e    k0,
    input logic [4:0]  s1_0, s2_0, d_0,
    input logic [29:0] imm0,
    input logic        serial0,
    input bit          has_second,
    input mock_op_e    k1,
    input logic [4:0]  s1_1, s2_1, d_1,
    input logic [29:0] imm1
  );
    bit rem0, rem1;
    mock_op_e    cur_k0;
    logic [4:0]  cur_s1_0, cur_s2_0, cur_d_0;
    logic [29:0] cur_imm0;
    logic        cur_ser0;
    logic [31:0] cur_pc0, cur_pc1;
    int          wait_cyc;

    cur_k0   = k0;   cur_s1_0 = s1_0; cur_s2_0 = s2_0; cur_d_0 = d_0; cur_imm0 = imm0; cur_ser0 = serial0;
    cur_pc0  = next_pc;
    cur_pc1  = next_pc + 32'd4;
    next_pc  = next_pc + (has_second ? 32'd8 : 32'd4);
    rem0     = 1'b1;
    rem1     = has_second;
    wait_cyc = 0;

    while (rem0) begin
      clear_dispatch();
      valid_i[0]      = 1'b1;
      cfi_i[0]        = (cur_k0 == MOCK_BRANCH);
      solo_i[0]       = cur_ser0;
      queue_skip_i[0] = cur_ser0;
      rs1_i[0]        = cur_s1_0;
      rs2_i[0]        = cur_s2_0;
      rd_i[0]         = cur_d_0;
      pc_i[0]         = cur_pc0;
      eligible_i[0]   = (cur_k0 == MOCK_BRANCH) ? 2'b01 : 2'b11;
      payload_i[0]    = pack_payload(cur_k0, cur_pc0, cur_imm0);

      if (rem1) begin
        valid_i[1]      = 1'b1;
        cfi_i[1]        = (k1 == MOCK_BRANCH);
        solo_i[1]       = 1'b0;
        queue_skip_i[1] = 1'b0;
        rs1_i[1]        = s1_1;
        rs2_i[1]        = s2_1;
        rd_i[1]         = d_1;
        pc_i[1]         = cur_pc1;
        eligible_i[1]   = (k1 == MOCK_BRANCH) ? 2'b01 : 2'b11;
        payload_i[1]    = pack_payload(k1, cur_pc1, imm1);
      end

      // Wait until just before posedge or sample accepted lanes after posedge
      @(posedge clk);
      if (allocate_accept_o == 2'b11) begin
        rem0 = 1'b0;
        rem1 = 1'b0;
      end else if (allocate_accept_o == 2'b01) begin
        if (rem1) begin
          cur_k0   = k1;
          cur_s1_0 = s1_1;
          cur_s2_0 = s2_1;
          cur_d_0  = d_1;
          cur_imm0 = imm1;
          cur_ser0 = 1'b0;
          cur_pc0  = cur_pc1;
          rem1     = 1'b0;
        end else begin
          rem0 = 1'b0;
        end
      end else begin
        wait_cyc++;
        if (wait_cyc > 200) $fatal(1, "FAIL: dispatch timeout");
      end
      @(negedge clk);
    end
    clear_dispatch();
  endtask

  task automatic dispatch_alu(input logic [4:0] d, s1, s2, input logic [29:0] imm);
    dispatch_2(MOCK_ALU, s1, s2, d, imm, 1'b0, 1'b0, MOCK_ALU, 5'd0, 5'd0, 5'd0, 30'd0);
  endtask

  task automatic dispatch_branch(input bit misp);
    dispatch_2(MOCK_BRANCH, 5'd0, 5'd0, 5'd0, {29'd0, misp}, 1'b0, 1'b0, MOCK_ALU, 5'd0, 5'd0, 5'd0, 30'd0);
  endtask

  task automatic dispatch_trap(input logic [3:0] cause, input logic [15:0] val16);
    dispatch_2(MOCK_TRAP, 5'd0, 5'd0, 5'd0, {10'd0, cause, val16}, 1'b0, 1'b0,
               MOCK_ALU, 5'd0, 5'd0, 5'd0, 30'd0);
  endtask

  task automatic drain_and_verify(input string label);
    int wait_cyc;
    wait_cyc = 0;
    while (head_valid_o || |exec_valid_q || serial_pend_q || branch_recover_o) begin
      if (wait_cyc > 400)
        $fatal(1, "FAIL [%s]: drain timeout head=%b exec=%b ser=%b rec=%b",
               label, head_valid_o, exec_valid_q, serial_pend_q, branch_recover_o);
      @(negedge clk);
      wait_cyc++;
    end

    // Free-list & checkpoint leak invariants
    if ($countones(dut.rename.spec_free_q) != 32 || $countones(dut.rename.commit_free_q) != 32)
      $fatal(1, "FAIL [%s]: physical reg leak spec=%0d commit=%0d",
             label, $countones(dut.rename.spec_free_q), $countones(dut.rename.commit_free_q));
    if (dut.rename.spec_free_q !== dut.rename.commit_free_q)
      $fatal(1, "FAIL [%s]: spec_free != commit_free after drain", label);
    if (dut.rename.cp_valid_q !== 8'd0)
      $fatal(1, "FAIL [%s]: checkpoint leak cp_valid_q=%b", label, dut.rename.cp_valid_q);

    // Architectural register file equality via physical register lookup + head_source_i port
    for (int r = 1; r < 32; r++) begin
      logic [5:0] phys;
      phys = dut.rename.commit_map_q[r];
      if (dut.prf.payload_q[phys] !== arch_reg[r])
        $fatal(1, "FAIL [%s]: x%0d (p%0d) got=0x%08x exp=0x%08x",
               label, r, phys, dut.prf.payload_q[phys], arch_reg[r]);
      head_source_i = {6'd0, phys};
      #1;
      if (head_data_o[31:0] !== arch_reg[r])
        $fatal(1, "FAIL [%s]: head_data_o mismatch x%0d got=0x%08x exp=0x%08x",
               label, r, head_data_o[31:0], arch_reg[r]);
    end
    head_source_i = 12'd0;
    pass_count++;
  endtask

  // ============================================================================
  // TEST SCENARIOS
  // ============================================================================
  initial begin
    int prev_misp, prev_traps, prev_ret;
    pass_count = 0;
    void'($urandom(32'h51a7c0de));
    reset_dut();

    // Initialize x1..x31 = 0 explicitly so unreset PRF storage works under --x-initial unique.
    for (int r = 1; r < 32; r += 2) begin
      if (r + 1 < 32)
        dispatch_2(MOCK_ALU, 5'd0, 5'd0, 5'(r), 30'd0, 1'b0,
                   1'b1, MOCK_ALU, 5'd0, 5'd0, 5'(r + 1), 30'd0);
      else
        dispatch_alu(5'(r), 5'd0, 5'd0, 30'd0);
    end
    drain_and_verify("init_regs");

    // --------------------------------------------------------------------------
    // 1. 2-wide RAW (rs1 & rs2) + WAW intra-bundle bypass + x0 write suppression
    dispatch_2(MOCK_ALU, 5'd0, 5'd0, 5'd1, 30'd10, 1'b0,
               1'b1, MOCK_ALU, 5'd1, 5'd0, 5'd2, 30'd5);    // RAW rs1: x1=10, x2=x1+5=15
    dispatch_2(MOCK_ALU, 5'd0, 5'd0, 5'd11, 30'd20, 1'b0,
               1'b1, MOCK_ALU, 5'd0, 5'd11, 5'd12, 30'd7);  // RAW rs2: x11=20, x12=x0+x11+7=27
    dispatch_2(MOCK_ALU, 5'd0, 5'd0, 5'd3, 30'd20, 1'b0,
               1'b1, MOCK_ALU, 5'd0, 5'd0, 5'd3, 30'd30);   // WAW: x3=20 then x3=30
    dispatch_2(MOCK_ALU, 5'd0, 5'd0, 5'd0, 30'd99, 1'b0,
               1'b1, MOCK_ALU, 5'd0, 5'd3, 5'd4, 30'd1);    // x0=99 ignored; x4=x0+x3+1=31
    drain_and_verify("raw_waw_x0");
    if (arch_reg[1] !== 32'd10 || arch_reg[2] !== 32'd15
        || arch_reg[11] !== 32'd20 || arch_reg[12] !== 32'd27
        || arch_reg[3] !== 32'd30 || arch_reg[4] !== 32'd31)
      $fatal(1, "FAIL [raw_waw_x0]: wrong arch values");

    // --------------------------------------------------------------------------
    // 2. Serial head retirement + prf_4r2w same-cycle writeback bypass
    dispatch_2(MOCK_ALU, 5'd0, 5'd0, 5'd5, 30'd100, 1'b1,
               1'b0, MOCK_ALU, 5'd0, 5'd0, 5'd0, 30'd0);    // serial solo x5=100
    dispatch_alu(5'd6, 5'd5, 5'd1, 30'd2);                  // depends on serial x5 + x1(10) -> 112
    drain_and_verify("serial_prf_bypass");
    if (arch_reg[5] !== 32'd100 || arch_reg[6] !== 32'd112)
      $fatal(1, "FAIL [serial_prf_bypass]: got x5=%0d x6=%0d", arch_reg[5], arch_reg[6]);

    // --------------------------------------------------------------------------
    // 3. Branch mispredict recovery with younger speculative writes & nested branch
    prev_misp = misp_count;
    dispatch_alu(5'd7, 5'd0, 5'd0, 30'd77);
    dispatch_branch(1'b1);                                  // mispredicting branch B0
    dispatch_alu(5'd7, 5'd0, 5'd0, 30'd999);                // younger clobber x7 (must revert)
    dispatch_alu(5'd8, 5'd0, 5'd0, 30'd888);                // younger x8 (must revert)
    dispatch_branch(1'b0);                                  // younger nested B1 (must discard cp)
    drain_and_verify("branch_recovery");
    if (misp_count != prev_misp + 1 || arch_reg[7] !== 32'd77 || arch_reg[8] !== 32'd0)
      $fatal(1, "FAIL [branch_recovery]: misp=%0d x7=%0d x8=%0d",
             misp_count, arch_reg[7], arch_reg[8]);

    // --------------------------------------------------------------------------
    // 4. Precise trap rollback preserving older writes and flushing younger writes
    prev_traps = trap_count;
    dispatch_alu(5'd9, 5'd0, 5'd0, 30'd42);
    dispatch_trap(4'd5, 16'h5a55);
    dispatch_alu(5'd9,  5'd0, 5'd0, 30'd999);
    dispatch_alu(5'd10, 5'd0, 5'd0, 30'd123);
    drain_and_verify("trap_rollback");
    if (trap_count != prev_traps + 1 || arch_reg[9] !== 32'd42 || arch_reg[10] !== 32'd0
        || last_trap_cause !== 4'd5 || last_trap_val !== 32'hdead5a55)
      $fatal(1, "FAIL [trap_rollback]: traps=%0d x9=%0d x10=%0d cause=%0d val=0x%08x",
             trap_count, arch_reg[9], arch_reg[10], last_trap_cause, last_trap_val);
    if (last_trap_pc === 32'd0) $fatal(1, "FAIL: zero trap_pc");

    // --------------------------------------------------------------------------
    // 5. Randomized ROB wraparound stress (>200 bundles -> >5x 32-entry ROB wraps)
    prev_ret = retired_count;
    for (int iter = 0; iter < 200; iter++) begin
      int kind_roll;
      kind_roll = int'($urandom() % 40);
      if (kind_roll == 0) begin
        dispatch_branch(1'b1);
      end else if (kind_roll <= 4) begin
        dispatch_branch(1'b0);
      end else if (kind_roll == 5) begin
        dispatch_trap(4'd11, 16'(iter));
      end else begin
        logic [4:0] d0, s1_0, s2_0, d1, s1_1, s2_1;
        bit dual;
        d0   = ($urandom() % 12 == 0) ? 5'd0 : 5'(1 + ($urandom() % 15));
        s1_0 = 5'($urandom() % 16);
        s2_0 = 5'($urandom() % 16);
        d1   = ($urandom() % 12 == 0) ? 5'd0 : 5'(1 + ($urandom() % 15));
        s1_1 = ($urandom() % 3 == 0 && d0 != 5'd0) ? d0 : 5'($urandom() % 16);
        s2_1 = ($urandom() % 3 == 0 && d0 != 5'd0) ? d0 : 5'($urandom() % 16);
        dual = ($urandom() % 3 != 0);
        dispatch_2(MOCK_ALU, s1_0, s2_0, d0, 30'($urandom() & 30'hff), 1'b0,
                   dual, MOCK_ALU, s1_1, s2_1, d1, 30'($urandom() & 30'hff));
      end
      if (iter % 25 == 24) drain_and_verify("random_mid");
    end
    drain_and_verify("random_final");
    if (retired_count - prev_ret < 120)
      $fatal(1, "FAIL: expected >= 120 retired ops in wrap stress, got %0d", retired_count - prev_ret);

    $display("PASS: tb_rename_rob verified %0d drain invariants (%0d retired, %0d mispredicts, %0d traps).",
             pass_count, retired_count, misp_count, trap_count);
    $finish;
  end
endmodule
`default_nettype wire
