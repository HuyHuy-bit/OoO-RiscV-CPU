`default_nettype none
// Standalone self-checking testbench for store_forward: wrapped SQ age priority, SB fallback, and stalls.
module tb_store_forward;

  // ============================================================================
  // PARAMETERS, DUT SIGNALS, AND COUNTERS
  // ============================================================================
  localparam int SB_N = 4;
  localparam int SQ_N = 8;

  logic [4:0]        head_slot_i, load_slot_i;
  logic [2:0]        sq_head_i;
  logic              load_valid_i, load_unsigned_i;
  logic [31:0]       load_address_i;
  logic [1:0]        load_size_i;
  logic [SB_N-1:0]   sb_valid_i;
  logic [SB_N-1:0][31:0] sb_address_i, sb_data_i;
  logic [SB_N-1:0][3:0]  sb_mask_i;
  logic [SQ_N-1:0]   sq_valid_i, sq_address_ready_i, sq_data_ready_i;
  logic [SQ_N-1:0][4:0]  sq_slot_i;
  logic [SQ_N-1:0][31:0] sq_address_i, sq_data_i;
  logic [SQ_N-1:0][3:0]  sq_mask_i;

  wire        stall_o;
  wire [3:0]  forward_mask_o, memory_mask_o;
  wire [31:0] result_o;

  int pass_count;

  store_forward #(
    .SB_N(SB_N),
    .SQ_N(SQ_N)
  ) dut (
    .head_slot_i        (head_slot_i),
    .sq_head_i          (sq_head_i),
    .load_valid_i       (load_valid_i),
    .load_slot_i        (load_slot_i),
    .load_address_i     (load_address_i),
    .load_size_i        (load_size_i),
    .load_unsigned_i    (load_unsigned_i),
    .sb_valid_i         (sb_valid_i),
    .sb_address_i       (sb_address_i),
    .sb_data_i          (sb_data_i),
    .sb_mask_i          (sb_mask_i),
    .sq_valid_i         (sq_valid_i),
    .sq_address_ready_i (sq_address_ready_i),
    .sq_data_ready_i    (sq_data_ready_i),
    .sq_slot_i          (sq_slot_i),
    .sq_address_i       (sq_address_i),
    .sq_data_i          (sq_data_i),
    .sq_mask_i          (sq_mask_i),
    .stall_o            (stall_o),
    .forward_mask_o     (forward_mask_o),
    .memory_mask_o      (memory_mask_o),
    .result_o           (result_o)
  );

  // ============================================================================
  // INDEPENDENT GOLDEN MODEL (ROB-RELATIVE AGE, NO SQ_HEAD DEPENDENCY)
  // ============================================================================
  task automatic ref_forward(
    output logic        exp_stall,
    output logic [3:0]  exp_fwd_mask, exp_mem_mask,
    output logic [31:0] exp_result
  );
    logic        legal;
    logic [3:0]  requested;
    logic [5:0]  load_age, cand_age;
    logic [31:0] merged, shifted;
    logic        unused_addr_lsb;

    unused_addr_lsb = ^{sb_address_i, sq_address_i};
    if (unused_addr_lsb ^ unused_addr_lsb) exp_stall = 1'b1;

    exp_stall    = 1'b0;
    exp_fwd_mask = 4'd0;
    exp_mem_mask = 4'd0;
    exp_result   = 32'd0;
    merged       = 32'd0;

    if (!load_valid_i) return;

    legal = load_size_i <= 2'd2
      && (load_size_i != 2'd1 || !load_address_i[0])
      && (load_size_i != 2'd2 || load_address_i[1:0] == 2'b00);
    if (!legal) begin
      exp_stall = 1'b1;
      return;
    end

    requested = (load_size_i == 2'd0 ? 4'b0001 : load_size_i == 2'd1 ? 4'b0011 : 4'b1111)
              << load_address_i[1:0];
    load_age  = 6'(SB_N) + 6'(5'(load_slot_i - head_slot_i));

    // Any older SQ entry with an unresolved address forces a stall.
    for (int s = 0; s < SQ_N; s++) begin
      if (sq_valid_i[s]) begin
        cand_age = 6'(SB_N) + 6'(5'(sq_slot_i[s] - head_slot_i));
        if (cand_age < load_age && !sq_address_ready_i[s]) exp_stall = 1'b1;
      end
    end

    // Pick the single strictly oldest-youngest winning store per requested byte.
    for (int b = 0; b < 4; b++) begin
      if (requested[b]) begin
        int         best_age;
        logic       best_ready;
        logic [7:0] best_byte;
        best_age   = -1;
        best_ready = 1'b0;
        best_byte  = 8'd0;

        for (int k = 0; k < SB_N; k++) begin
          if (sb_valid_i[k] && sb_address_i[k][31:2] == load_address_i[31:2] && sb_mask_i[k][b]) begin
            if (k > best_age) begin
              best_age   = k;
              best_ready = 1'b1;
              best_byte  = sb_data_i[k][b*8 +: 8];
            end
          end
        end

        for (int s = 0; s < SQ_N; s++) begin
          if (sq_valid_i[s]) begin
            cand_age = 6'(SB_N) + 6'(5'(sq_slot_i[s] - head_slot_i));
            if (cand_age < load_age && sq_address_ready_i[s]
                && sq_address_i[s][31:2] == load_address_i[31:2] && sq_mask_i[s][b]) begin
              if (int'(cand_age) > best_age) begin
                best_age   = int'(cand_age);
                best_ready = sq_data_ready_i[s];
                best_byte  = sq_data_i[s][b*8 +: 8];
              end
            end
          end
        end

        if (best_age >= 0) begin
          exp_fwd_mask[b] = 1'b1;
          if (!best_ready) exp_stall = 1'b1;
          merged[b*8 +: 8] = best_byte;
        end
      end
    end

    if (exp_stall) begin
      exp_fwd_mask = 4'd0;
      exp_mem_mask = 4'd0;
      exp_result   = 32'd0;
    end else begin
      exp_mem_mask = requested & ~exp_fwd_mask;
      shifted      = merged >> {load_address_i[1:0], 3'b000};
      case (load_size_i)
        2'd0:    exp_result = {{24{!load_unsigned_i && shifted[7]}}, shifted[7:0]};
        2'd1:    exp_result = {{16{!load_unsigned_i && shifted[15]}}, shifted[15:0]};
        default: exp_result = shifted;
      endcase
    end
  endtask

  // ============================================================================
  // DRIVE AND CHECK HELPERS
  // ============================================================================
  task automatic clear_inputs();
    head_slot_i        = 5'd0;
    sq_head_i          = 3'd0;
    load_valid_i       = 1'b0;
    load_slot_i        = 5'd0;
    load_address_i     = 32'd0;
    load_size_i        = 2'd2;
    load_unsigned_i    = 1'b0;
    sb_valid_i         = '0;
    sb_address_i       = '0;
    sb_data_i          = '0;
    sb_mask_i          = '0;
    sq_valid_i         = '0;
    sq_address_ready_i = '0;
    sq_data_ready_i    = '0;
    sq_slot_i          = '0;
    sq_address_i       = '0;
    sq_data_i          = '0;
    sq_mask_i          = '0;
  endtask

  task automatic check_case(input string label);
    logic        exp_stall;
    logic [3:0]  exp_fwd_mask, exp_mem_mask;
    logic [31:0] exp_result;
    #1;
    ref_forward(exp_stall, exp_fwd_mask, exp_mem_mask, exp_result);
    if (stall_o !== exp_stall || forward_mask_o !== exp_fwd_mask
        || memory_mask_o !== exp_mem_mask || result_o !== exp_result) begin
      $fatal(1, "FAIL [%s]: got stall=%b fwd=%b mem=%b res=0x%08x | exp stall=%b fwd=%b mem=%b res=0x%08x",
             label, stall_o, forward_mask_o, memory_mask_o, result_o,
             exp_stall, exp_fwd_mask, exp_mem_mask, exp_result);
    end
    pass_count++;
  endtask

  // ============================================================================
  // DIRECTED CORNER TESTS AND CONSTRAINED RANDOM FIFO STRESS
  // ============================================================================
  initial begin
    int sb_cnt, sq_cnt, age_off, idx;
    logic [4:0]  cur_slot;
    logic [31:0] addr_pool [4];

    pass_count = 0;
    void'($urandom(32'h2468ace1));
    addr_pool = '{32'h00001000, 32'h00001004, 32'h00001080, 32'h00002000};

    // --------------------------------------------------------------------------
    // 1. Idle and illegal/misaligned load handling
    clear_inputs();
    check_case("idle");

    load_valid_i   = 1'b1;
    load_address_i = 32'h00001001;
    load_size_i    = 2'd1;
    check_case("misaligned_half");

    load_address_i = 32'h00001002;
    load_size_i    = 2'd2;
    check_case("misaligned_word");

    load_address_i = 32'h00001000;
    load_size_i    = 2'd3;
    check_case("illegal_size3");

    // --------------------------------------------------------------------------
    // 2. Wrapped sq_head=5 + wrapped ROB head_slot=29, SB+SQ partial mix & sizes
    clear_inputs();
    head_slot_i = 5'd29;
    sq_head_i   = 3'd5;

    // SB: sb[0] writes 0x11223344, sb[2] overwrites byte 0 with 0xaa -> byte 0 = 0xaa
    sb_valid_i   = 4'b0101;
    sb_address_i[0] = 32'h00003000; sb_data_i[0] = 32'h11223344; sb_mask_i[0] = 4'b1111;
    sb_address_i[2] = 32'h00003000; sb_data_i[2] = 32'h000000aa; sb_mask_i[2] = 4'b0001;

    // SQ FIFO order from sq_head=5: 5 -> 6 -> 7 -> 0 -> 1 -> 2 (ROB slots 30, 31, 0, 1, 2, 3)
    sq_valid_i         = 8'b1110_0111;
    sq_address_ready_i = 8'b1110_0111;
    sq_data_ready_i    = 8'b1110_0111;

    sq_slot_i[5] = 5'd30; sq_address_i[5] = 32'h00003000; sq_data_i[5] = 32'h0000bb00; sq_mask_i[5] = 4'b0010;
    sq_slot_i[6] = 5'd31; sq_address_i[6] = 32'h00003000; sq_data_i[6] = 32'h00cc0000; sq_mask_i[6] = 4'b0100;
    sq_slot_i[7] = 5'd0;  sq_address_i[7] = 32'h00003004; sq_data_i[7] = 32'hdeadbeef; sq_mask_i[7] = 4'b1111; // diff addr
    sq_slot_i[0] = 5'd1;  sq_address_i[0] = 32'h00003000; sq_data_i[0] = 32'h00dd0000; sq_mask_i[0] = 4'b0100; // wrapped > 6
    sq_slot_i[1] = 5'd2;  sq_address_i[1] = 32'h00003000; sq_data_i[1] = 32'h00000099; sq_mask_i[1] = 4'b0001; // wrapped beats sb
    sq_slot_i[2] = 5'd3;  sq_address_i[2] = 32'h00003000; sq_data_i[2] = 32'h80000000; sq_mask_i[2] = 4'b1000; // younger than load=2? see below

    // Load at ROB slot 2 (younger than sq[0]=1 and older sq, older than sq[1]=2 no wait use slot 4 > all SQ except test younger!)
    load_valid_i    = 1'b1;
    load_slot_i     = 5'd2; // slot 2 ignores sq[2](slot 3), keeps sq[5,6,7,0,1] (actually slot 2 == sq[1]=2? move load to slot 4, add younger sq[3]=6)
    load_slot_i     = 5'd4;
    sq_valid_i[3]         = 1'b1;
    sq_address_ready_i[3] = 1'b0; // younger unknown addr at ROB slot 6 must NOT stall load at slot 4
    sq_data_ready_i[3]    = 1'b0;
    sq_slot_i[3]          = 5'd6;
    sq_address_i[3]       = 32'h00003000;
    sq_data_i[3]          = 32'hffffffff;
    sq_mask_i[3]          = 4'b1111;

    // Word load: expects 0x80_dd_bb_99
    load_address_i = 32'h00003000; load_size_i = 2'd2; load_unsigned_i = 1'b0;
    check_case("wrapped_sq_word");

    // Sign- and zero-extension checks across half/byte offsets
    load_address_i = 32'h00003002; load_size_i = 2'd1; load_unsigned_i = 1'b0;
    check_case("wrapped_sq_lh_neg");
    load_unsigned_i = 1'b1;
    check_case("wrapped_sq_lhu");
    load_address_i = 32'h00003001; load_size_i = 2'd0; load_unsigned_i = 1'b0;
    check_case("wrapped_sq_lb_neg");
    load_unsigned_i = 1'b1;
    check_case("wrapped_sq_lbu");

    // --------------------------------------------------------------------------
    // 3. Partial memory fallback (bytes missing from all stores) + stall/override rules
    sq_mask_i[0] = 4'b0000; sq_mask_i[6] = 4'b0000; sb_mask_i[0] = 4'b0000; // byte 2 uncovered
    load_address_i = 32'h00003000; load_size_i = 2'd2; load_unsigned_i = 1'b0;
    check_case("partial_forward_mem_mask");

    // Older store has unready data, but a YOUNGER older-than-load store covers the byte cleanly -> no stall!
    sq_data_ready_i[5] = 1'b0; // sq[5] covers byte 1, not ready
    sq_slot_i[2] = 5'd3; sq_address_i[2] = 32'h00003000; sq_mask_i[2] = 4'b1010;
    sq_data_i[2] = 32'h80005500; sq_data_ready_i[2] = 1'b1; // sq[2] is younger & ready on byte 1!
    check_case("younger_ready_overrides_older_unready");

    // Now make sq[2] unready on data -> must stall!
    sq_data_ready_i[2] = 1'b0;
    check_case("youngest_covering_unready_stalls");

    // Restore data ready, make an older SQ entry address-unready -> must stall!
    sq_data_ready_i[2]    = 1'b1;
    sq_address_ready_i[7] = 1'b0;
    check_case("older_unknown_addr_stalls");

    // --------------------------------------------------------------------------
    // 4. Constrained-random stress (2000 legal circular SQ + SB configurations)
    for (int iter = 0; iter < 2000; iter++) begin
      clear_inputs();
      head_slot_i     = 5'($urandom() % 32);
      sq_head_i       = 3'($urandom() % SQ_N);
      sb_cnt          = int'($urandom() % (SB_N + 1));
      sq_cnt          = int'($urandom() % (SQ_N + 1));
      load_valid_i    = ($urandom() % 16 != 0);
      load_unsigned_i = 1'($urandom() & 1);
      load_size_i     = ($urandom() % 10 == 0) ? 2'd3 : 2'($urandom() % 3);
      load_address_i  = addr_pool[$urandom() % 4] | 32'($urandom() & 3);
      // Force aligned half/word most of the time so forwarding actually triggers.
      if ($urandom() % 4 != 0) begin
        if (load_size_i == 2'd1) load_address_i[0]   = 1'b0;
        if (load_size_i == 2'd2) load_address_i[1:0] = 2'b00;
      end

      for (int k = 0; k < sb_cnt; k++) begin
        sb_valid_i[k]   = 1'b1;
        sb_address_i[k] = addr_pool[$urandom() % 4];
        sb_data_i[k]    = $urandom();
        sb_mask_i[k]    = 4'($urandom() % 16);
      end

      // Assign strictly increasing ROB ages (gap 1..3 within 31-entry window) to sq_head .. sq_tail.
      cur_slot = head_slot_i;
      age_off  = 0;
      for (int k = 0; k < sq_cnt; k++) begin
        idx      = (int'(sq_head_i) + k) % SQ_N;
        age_off += 1 + int'($urandom() % 3);
        if (age_off > 30) age_off = 30 - (sq_cnt - 1 - k);
        if (age_off <= int'(5'(cur_slot - head_slot_i)) && k > 0)
          age_off = int'(5'(cur_slot - head_slot_i)) + 1;
        cur_slot                  = head_slot_i + 5'(age_off);
        sq_valid_i[idx]           = 1'b1;
        sq_slot_i[idx]            = cur_slot;
        sq_address_ready_i[idx]   = ($urandom() % 5 != 0);
        sq_data_ready_i[idx]      = ($urandom() % 4 != 0);
        sq_address_i[idx]         = addr_pool[$urandom() % 4];
        sq_data_i[idx]            = $urandom();
        sq_mask_i[idx]            = 4'($urandom() % 16);
      end

      // Choose a load slot that is not equal to any active SQ slot.
      begin
        int l_age;
        l_age = int'($urandom() % 31);
        for (int tries = 0; tries < 32; tries++) begin
          logic conflict;
          conflict = 1'b0;
          for (int s = 0; s < SQ_N; s++)
            if (sq_valid_i[s] && sq_slot_i[s] == (head_slot_i + 5'(l_age))) conflict = 1'b1;
          if (!conflict) break;
          l_age = (l_age + 1) % 31;
        end
        load_slot_i = head_slot_i + 5'(l_age);
      end

      check_case("random");
    end

    $display("PASS: tb_store_forward verified %0d checks (directed, wrapped sq_head, 2000 random).", pass_count);
    $finish;
  end
endmodule
`default_nettype wire
