`default_nettype none
// Standalone self-checking testbench for muldiv_unit: directed corner cases, recovery/flush, and random stress.
module tb_muldiv;

  // ============================================================================
  // CLOCK, DUT SIGNALS, AND SCOREBOARD COUNTERS
  // ============================================================================
  logic        clk;
  logic        rst_i, flush_i, recover_i, launch_i, take_i;
  logic [4:0]  recover_slot_i, head_slot_i;
  logic [5:0]  id_i;
  logic [31:0] instruction_i, source1_i, source2_i;

  wire        ready_o, valid_o, held_o;
  wire [5:0]  id_o;
  wire [31:0] rd_value_o;

  int pass_count;

  initial begin
    clk = 1'b0;
    forever #5 clk = ~clk;
  end

  muldiv_unit dut (
    .clk_i          (clk),
    .rst_i          (rst_i),
    .flush_i        (flush_i),
    .recover_i      (recover_i),
    .recover_slot_i (recover_slot_i),
    .head_slot_i    (head_slot_i),
    .launch_i       (launch_i),
    .id_i           (id_i),
    .instruction_i  (instruction_i),
    .source1_i      (source1_i),
    .source2_i      (source2_i),
    .take_i         (take_i),
    .ready_o        (ready_o),
    .valid_o        (valid_o),
    .id_o           (id_o),
    .rd_value_o     (rd_value_o),
    .held_o         (held_o)
  );

  // ============================================================================
  // REFERENCE MODEL AND ENCODING HELPERS
  // ============================================================================
  function automatic logic [31:0] encode_muldiv(input logic [2:0] funct3, input logic [4:0] rd);
    return {7'h01, 5'd2, 5'd1, funct3, rd, 7'h33};
  endfunction

  function automatic logic [31:0] ref_muldiv(
    input logic [2:0]  funct3,
    input logic [4:0]  rd,
    input logic [31:0] a, b
  );
    logic signed [65:0] a_ext, b_ext, prod;
    logic               unused_bits;
    if (rd == 5'd0) return 32'd0;
    case (funct3)
      3'd0, 3'd1, 3'd2, 3'd3: begin
        a_ext       = (funct3 == 3'd1 || funct3 == 3'd2) ? {{34{a[31]}}, a} : {34'd0, a};
        b_ext       = (funct3 == 3'd1)                   ? {{34{b[31]}}, b} : {34'd0, b};
        prod        = a_ext * b_ext;
        unused_bits = ^prod[65:64];
        return unused_bits ^ unused_bits ? 32'd0 : (funct3 == 3'd0) ? prod[31:0] : prod[63:32];
      end
      3'd4: begin
        if (b == 32'd0) return 32'hffffffff;
        if (a == 32'h80000000 && b == 32'hffffffff) return 32'h80000000;
        return 32'($signed(a) / $signed(b));
      end
      3'd5: return (b == 32'd0) ? 32'hffffffff : 32'($unsigned(a) / $unsigned(b));
      3'd6: begin
        if (b == 32'd0) return a;
        if (a == 32'h80000000 && b == 32'hffffffff) return 32'd0;
        return 32'($signed(a) % $signed(b));
      end
      3'd7: return (b == 32'd0) ? a : 32'($unsigned(a) % $unsigned(b));
    endcase
  endfunction

  // ============================================================================
  // STIMULUS TASKS
  // ============================================================================
  // Drive inputs on negedge clk so posedge DUT sampling and SVA see clean setups.
  task automatic reset_dut();
    rst_i          = 1'b1;
    flush_i        = 1'b0;
    recover_i      = 1'b0;
    recover_slot_i = 5'd0;
    head_slot_i    = 5'd0;
    launch_i       = 1'b0;
    take_i         = 1'b0;
    id_i           = 6'd0;
    instruction_i  = encode_muldiv(3'd0, 5'd1);
    source1_i      = 32'd0;
    source2_i      = 32'd0;
    repeat (4) @(negedge clk);
    rst_i = 1'b0;
    @(negedge clk);
    if (!ready_o || valid_o || held_o)
      $fatal(1, "FAIL: unexpected post-reset state ready=%b valid=%b held=%b", ready_o, valid_o, held_o);
  endtask

  task automatic check_op(
    input logic [5:0]  id,
    input logic [2:0]  funct3,
    input logic [4:0]  rd,
    input logic [31:0] a, b,
    input int          take_delay,
    output int         latency_cycles
  );
    logic [31:0] expected;
    int wait_cycles;
    expected = ref_muldiv(funct3, rd, a, b);

    while (!ready_o) @(negedge clk);
    launch_i      = 1'b1;
    id_i          = id;
    instruction_i = encode_muldiv(funct3, rd);
    source1_i     = a;
    source2_i     = b;
    @(negedge clk);
    launch_i = 1'b0;

    wait_cycles = 1;
    while (!valid_o) begin
      if (wait_cycles > 40)
        $fatal(1, "FAIL: timeout waiting for valid_o (f3=%0d a=0x%08x b=0x%08x)", funct3, a, b);
      @(negedge clk);
      wait_cycles++;
    end
    latency_cycles = wait_cycles;

    for (int d = 0; d < take_delay; d++) begin
      if (!valid_o || !held_o || id_o !== id || rd_value_o !== expected)
        $fatal(1, "FAIL: hold stability error (f3=%0d id=%0d/%0d val=0x%08x exp=0x%08x)",
               funct3, id_o, id, rd_value_o, expected);
      @(negedge clk);
    end

    if (!valid_o || !held_o || id_o !== id || rd_value_o !== expected)
      $fatal(1, "FAIL: mismatch f3=%0d rd=%0d a=0x%08x b=0x%08x -> got id=%0d val=0x%08x exp=0x%08x",
             funct3, rd, a, b, id_o, rd_value_o, expected);

    take_i = 1'b1;
    @(negedge clk);
    take_i = 1'b0;
    if (valid_o || held_o)
      $fatal(1, "FAIL: valid_o/held_o remained asserted after take_i");
    pass_count++;
  endtask

  // ============================================================================
  // TEST SCENARIOS: DIRECTED, CONTROL-HAZARD, AND CONSTRAINED RANDOM
  // ============================================================================
  initial begin
    int lat, lat_small, lat_large, wait_cycles, del;
    logic [31:0] exp_survive, a, b;
    logic [2:0]  f3;
    logic [4:0]  rd;
    logic [5:0]  tid;
    localparam int NUM_CORNERS = 8;
    static logic [31:0] corners [NUM_CORNERS] = '{
      32'h00000000, 32'h00000001, 32'hffffffff, 32'h00000007,
      32'h80000000, 32'h7fffffff, 32'h00abcdef, 32'h80000001
    };

    pass_count = 0;
    void'($urandom(32'h13572468));
    reset_dut();

    // --------------------------------------------------------------------------
    // 1. Exhaustive corner cross-product across all 8 RV32M ops + rd == 0 check
    for (int f = 0; f < 8; f++) begin
      for (int i = 0; i < NUM_CORNERS; i++) begin
        for (int j = 0; j < NUM_CORNERS; j++) begin
          check_op(6'((f * 7 + i + j) & 6'h3f), 3'(f), 5'd3, corners[i], corners[j], 0, lat);
        end
      end
      check_op(6'(f), 3'(f), 5'd0, 32'h12345678, 32'h87654321, 1, lat);
    end

    // --------------------------------------------------------------------------
    // 2. Leading-zero skip latency check: small magnitude finishes faster than full 32-bit
    check_op(6'd1, 3'd5, 5'd4, 32'd250,        32'd7, 0, lat_small);
    check_op(6'd2, 3'd5, 5'd4, 32'h80000001,   32'd3, 0, lat_large);
    if (!(lat_small < lat_large))
      $fatal(1, "FAIL: early-skip did not shorten divider latency (%0d vs %0d)", lat_small, lat_large);
    pass_count++;

    // --------------------------------------------------------------------------
    // 3. Branch recovery: kill younger slot, preserve older slot
    head_slot_i = 5'd4;
    launch_i      = 1'b1;
    id_i          = 6'd10; // younger than recover_slot 6 relative to head 4
    instruction_i = encode_muldiv(3'd5, 5'd5);
    source1_i     = 32'h80000001;
    source2_i     = 32'd3;
    @(negedge clk);
    launch_i = 1'b0;
    repeat (2) @(negedge clk);
    recover_i      = 1'b1;
    recover_slot_i = 5'd6;
    @(negedge clk);
    recover_i = 1'b0;
    repeat (36) begin
      if (valid_o || held_o) $fatal(1, "FAIL: killed younger muldiv produced a result");
      @(negedge clk);
    end
    pass_count++;

    // Launch older slot 5 relative to head 4, recover at slot 6 -> must survive
    launch_i      = 1'b1;
    id_i          = 6'd5;
    instruction_i = encode_muldiv(3'd4, 5'd6);
    source1_i     = 32'h80000001;
    source2_i     = 32'd3;
    @(negedge clk);
    launch_i = 1'b0;
    repeat (2) @(negedge clk);
    recover_i      = 1'b1;
    recover_slot_i = 5'd6;
    @(negedge clk);
    recover_i = 1'b0;
    wait_cycles = 1;
    exp_survive = ref_muldiv(3'd4, 5'd6, 32'h80000001, 32'd3);
    while (!valid_o) begin
      if (wait_cycles > 40) $fatal(1, "FAIL: older surviving divide timed out");
      @(negedge clk);
      wait_cycles++;
    end
    if (id_o !== 6'd5 || rd_value_o !== exp_survive)
      $fatal(1, "FAIL: older surviving divide wrong result got=0x%08x exp=0x%08x", rd_value_o, exp_survive);
    take_i = 1'b1;
    @(negedge clk);
    take_i = 1'b0;
    pass_count++;

    // --------------------------------------------------------------------------
    // 4. Flush mid-flight and flush while result held
    launch_i      = 1'b1;
    id_i          = 6'd12;
    instruction_i = encode_muldiv(3'd5, 5'd7);
    source1_i     = 32'hdeadbeef;
    source2_i     = 32'd5;
    @(negedge clk);
    launch_i = 1'b0;
    repeat (3) @(negedge clk);
    flush_i = 1'b1;
    @(negedge clk);
    flush_i = 1'b0;
    repeat (36) begin
      if (valid_o || held_o) $fatal(1, "FAIL: flushed muldiv produced a result");
      @(negedge clk);
    end

    // Flush while MUL result is held waiting for take_i
    launch_i      = 1'b1;
    id_i          = 6'd14;
    instruction_i = encode_muldiv(3'd0, 5'd8);
    source1_i     = 32'd11;
    source2_i     = 32'd13;
    @(negedge clk);
    launch_i = 1'b0;
    while (!valid_o) @(negedge clk);
    flush_i = 1'b1;
    @(negedge clk);
    flush_i = 1'b0;
    if (valid_o || held_o) $fatal(1, "FAIL: held result survived flush_i");
    check_op(6'd15, 3'd0, 5'd9, 32'd6, 32'd7, 0, lat);
    pass_count++;

    // --------------------------------------------------------------------------
    // 5. Constrained-random stress (200 operations)
    for (int iter = 0; iter < 200; iter++) begin
      f3  = 3'($urandom() % 8);
      rd  = ($urandom() % 10 == 0) ? 5'd0 : 5'(1 + ($urandom() % 31));
      tid = 6'($urandom() % 64);
      del = int'($urandom() % 4);
      a   = ($urandom() % 5 == 0) ? corners[$urandom() % NUM_CORNERS] : $urandom();
      b   = ($urandom() % 5 == 0) ? corners[$urandom() % NUM_CORNERS] : $urandom();
      // Mix small dividends/divisors to exercise early-skip frequently.
      if ($urandom() % 4 == 0) a = a & 32'h00000fff;
      if ($urandom() % 4 == 0) b = b & 32'h000000ff;
      check_op(tid, f3, rd, a, b, del, lat);
      if (lat < 1) $fatal(1, "FAIL: non-positive latency");
    end

    $display("PASS: tb_muldiv verified %0d checks (corners, early-skip, recover, flush, 200 random).", pass_count);
    $finish;
  end
endmodule
`default_nettype wire
