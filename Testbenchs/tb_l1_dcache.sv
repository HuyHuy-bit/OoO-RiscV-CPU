`default_nettype none
// Standalone self-checking testbench for l1_dcache: hits, dirty evictions, partial stores, clean, kill, random bus stalls, and fault.
module tb_l1_dcache;

  import memory_protocol_pkg::*;

  // ============================================================================
  // PARAMETERS, DUT SIGNALS, AND MEMORY ARRAYS
  // ============================================================================
  localparam int MEM_BYTES = 4096;

  logic        clk;
  logic        rst_i, kill_i;
  logic        load_valid_i, load_unsigned_i;
  logic [3:0]  load_id_i;
  logic [31:0] load_address_i;
  logic [1:0]  load_size_i;
  logic        write_valid_i;
  logic [31:0] write_address_i, write_data_i;
  logic [3:0]  write_mask_i;
  logic        clean_i;
  logic        mem_request_ready_i, mem_response_valid_i;
  mem_response_t mem_response_i;

  wire         load_ready_o, response_valid_o, response_fault_o, write_done_o, clean_done_o, busy_o, fatal_o;
  wire [3:0]   response_id_o;
  wire [31:0]  response_data_o;
  wire         mem_request_valid_o, mem_response_ready_o;
  mem_request_t mem_request_o;

  logic [7:0] backing_mem [MEM_BYTES];
  logic [7:0] golden_mem  [MEM_BYTES];

  // Responder control & scoreboard state
  bit          rand_stall_en, inject_fault_en;
  int          fixed_resp_delay;
  bit          mem_pending;
  int          mem_delay;
  mem_response_t pending_resp;
  bit          prev_req_valid, prev_req_ready;
  mem_request_t prev_req;
  int          pass_count, req_count;

  initial begin
    clk = 1'b0;
    forever #5 clk = ~clk;
  end

  l1_dcache #(
    .DATA_MACRO(1'b0)
  ) dut (
    .clk_i                (clk),
    .rst_i                (rst_i),
    .kill_i               (kill_i),
    .load_valid_i         (load_valid_i),
    .load_id_i            (load_id_i),
    .load_address_i       (load_address_i),
    .load_size_i          (load_size_i),
    .load_unsigned_i      (load_unsigned_i),
    .write_valid_i        (write_valid_i),
    .write_address_i      (write_address_i),
    .write_data_i         (write_data_i),
    .write_mask_i         (write_mask_i),
    .clean_i              (clean_i),
    .mem_request_ready_i  (mem_request_ready_i),
    .mem_response_valid_i (mem_response_valid_i),
    .mem_response_i       (mem_response_i),
    .load_ready_o         (load_ready_o),
    .response_valid_o     (response_valid_o),
    .response_fault_o     (response_fault_o),
    .response_id_o        (response_id_o),
    .response_data_o      (response_data_o),
    .write_done_o         (write_done_o),
    .clean_done_o         (clean_done_o),
    .busy_o               (busy_o),
    .fatal_o              (fatal_o),
    .mem_request_valid_o  (mem_request_valid_o),
    .mem_request_o        (mem_request_o),
    .mem_response_ready_o (mem_response_ready_o)
  );

  // ============================================================================
  // REACTIVE MEMORY RESPONDER AND BUS PROTOCOL MONITOR
  // ============================================================================
  always @(posedge clk) begin
    if (rst_i) begin
      mem_pending    <= 1'b0;
      mem_delay      <= 0;
      pending_resp   <= '0;
      prev_req_valid <= 1'b0;
      prev_req_ready <= 1'b0;
      prev_req       <= '0;
      req_count      <= 0;
    end else begin
      if (prev_req_valid && !prev_req_ready && !fatal_o) begin
        if (!mem_request_valid_o || mem_request_o !== prev_req)
          $fatal(1, "FAIL: mem_request_o dropped or changed while stalled");
      end
      prev_req_valid <= mem_request_valid_o;
      prev_req_ready <= mem_request_ready_i;
      prev_req       <= mem_request_o;

      if (mem_response_valid_i && mem_response_ready_o) mem_pending <= 1'b0;
      else if (mem_pending && mem_delay > 0) mem_delay <= mem_delay - 1;

      if (mem_request_valid_o && mem_request_ready_i) begin
        mem_response_t resp;
        logic [31:0]   base;
        if (mem_request_o.uncached || mem_request_o.address[4:0] != 5'd0
            || mem_request_o.address >= MEM_BYTES)
          $fatal(1, "FAIL: invalid cache bus request uncached=%b addr=0x%08x",
                 mem_request_o.uncached, mem_request_o.address);

        resp = '0;
        resp.transaction_id = mem_request_o.transaction_id;
        base = mem_request_o.address;
        if (inject_fault_en) begin
          resp.status = MEM_STATUS_ACCESS_FAULT;
        end else begin
          resp.status = MEM_STATUS_OK;
          if (mem_request_o.write) begin
            for (int b = 0; b < 32; b++) begin
              if (mem_request_o.line_write_mask[b])
                backing_mem[base + b] <= mem_request_o.line_write_data[8*b +: 8];
            end
          end else begin
            for (int b = 0; b < 32; b++)
              resp.line_read_data[8*b +: 8] = backing_mem[base + b];
          end
        end

        mem_pending  <= 1'b1;
        mem_delay    <= rand_stall_en ? int'($urandom() % 5) : fixed_resp_delay;
        pending_resp <= resp;
        req_count    <= req_count + 1;
      end
    end
  end

  always @(negedge clk) begin
    if (rst_i) begin
      mem_request_ready_i  <= 1'b0;
      mem_response_valid_i <= 1'b0;
      mem_response_i       <= '0;
    end else begin
      mem_request_ready_i  <= !mem_pending && (!rand_stall_en || ($urandom() % 3 != 0));
      mem_response_valid_i <= mem_pending && (mem_delay == 0);
      mem_response_i       <= (mem_pending && (mem_delay == 0)) ? pending_resp : '0;
    end
  end

  // ============================================================================
  // GOLDEN MODEL AND DRIVER TASKS
  // ============================================================================
  function automatic logic [31:0] ref_load(
    input logic [31:0] addr,
    input logic [1:0]  size,
    input logic        unsig
  );
    logic [31:0] w;
    logic [7:0]  b0, b1;
    logic [15:0] h;
    w = {golden_mem[{addr[11:2], 2'b11}], golden_mem[{addr[11:2], 2'b10}],
         golden_mem[{addr[11:2], 2'b01}], golden_mem[{addr[11:2], 2'b00}]};
    b0 = golden_mem[addr[11:0]];
    b1 = golden_mem[addr[11:0] + 12'd1];
    h  = {b1, b0};
    case (size)
      2'd0:    return (|addr[31:12]) ? 32'hdeadbeef : (unsig ? {24'd0, b0} : {{24{b0[7]}}, b0});
      2'd1:    return (|addr[31:12]) ? 32'hdeadbeef : (unsig ? {16'd0, h}  : {{16{h[15]}}, h});
      default: return (|addr[31:12]) ? 32'hdeadbeef : w;
    endcase
  endfunction

  task automatic reset_dut();
    rst_i           = 1'b1;
    kill_i          = 1'b0;
    load_valid_i    = 1'b0;
    load_id_i       = 4'd0;
    load_address_i  = 32'd0;
    load_size_i     = 2'd2;
    load_unsigned_i = 1'b0;
    write_valid_i   = 1'b0;
    write_address_i = 32'd0;
    write_data_i    = 32'd0;
    write_mask_i    = 4'd0;
    clean_i         = 1'b0;
    rand_stall_en   = 1'b0;
    inject_fault_en = 1'b0;
    fixed_resp_delay = 1;

    for (int i = 0; i < MEM_BYTES; i++) begin
      logic [7:0] v;
      v = 8'((i * 13 + 7) ^ (i >> 5));
      backing_mem[i] = v;
      golden_mem[i]  = v;
    end

    repeat (4) @(negedge clk);
    rst_i = 1'b0;
    @(negedge clk);
    if (busy_o || fatal_o || !load_ready_o)
      $fatal(1, "FAIL: unexpected post-reset dcache state busy=%b fatal=%b ready=%b",
             busy_o, fatal_o, load_ready_o);
  endtask

  task automatic do_load(
    input logic [3:0]  id,
    input logic [31:0] addr,
    input logic [1:0]  size,
    input logic        unsig
  );
    logic [31:0] expected;
    int          wait_cyc;
    bit          seen_resp;
    expected  = ref_load(addr, size, unsig);
    seen_resp = 1'b0;

    while (!load_ready_o) begin
      if (response_valid_o)
        $fatal(1, "FAIL: unexpected stray response while waiting to launch load");
      @(negedge clk);
    end

    load_valid_i    = 1'b1;
    load_id_i       = id;
    load_address_i  = addr;
    load_size_i     = size;
    load_unsigned_i = unsig;
    @(negedge clk);
    load_valid_i = 1'b0;

    wait_cyc = 0;
    while (!seen_resp) begin
      if (response_valid_o) begin
        if (response_fault_o || response_id_o !== id || response_data_o !== expected)
          $fatal(1, "FAIL: load mismatch addr=0x%08x sz=%0d u=%b id=%0d/%0d got=0x%08x exp=0x%08x",
                 addr, size, unsig, response_id_o, id, response_data_o, expected);
        seen_resp = 1'b1;
        @(negedge clk);
      end else begin
        if (wait_cyc > 120 || fatal_o)
          $fatal(1, "FAIL: load timeout/fatal addr=0x%08x fatal=%b", addr, fatal_o);
        @(negedge clk);
        wait_cyc++;
      end
    end
    pass_count++;
  endtask

  task automatic do_write(
    input logic [31:0] word_addr,
    input logic [31:0] data,
    input logic [3:0]  mask
  );
    int wait_cyc;
    write_valid_i   = 1'b1;
    write_address_i = {word_addr[31:2], 2'b00};
    write_data_i    = data;
    write_mask_i    = mask;

    // Wait for write_done_o before posedge clk, then advance past posedge before dropping write_valid_i.
    wait_cyc = 0;
    @(negedge clk);
    while (!write_done_o) begin
      if (wait_cyc > 120 || fatal_o)
        $fatal(1, "FAIL: write timeout/fatal addr=0x%08x fatal=%b", word_addr, fatal_o);
      @(negedge clk);
      wait_cyc++;
    end
    @(negedge clk);
    write_valid_i = 1'b0;

    for (int b = 0; b < 4; b++) begin
      if (mask[b]) golden_mem[{word_addr[11:2], 2'(b)}] = data[8*b +: 8];
    end
    pass_count++;
  endtask

  task automatic do_clean();
    int wait_cyc;
    wait_cyc = 0;
    while (busy_o) begin
      if (wait_cyc > 200 || fatal_o)
        $fatal(1, "FAIL: timeout draining before clean_i fatal=%b", fatal_o);
      @(negedge clk);
      wait_cyc++;
    end

    clean_i = 1'b1;
    @(negedge clk);
    clean_i = 1'b0;

    wait_cyc = 0;
    while (!clean_done_o) begin
      if (wait_cyc > 400 || fatal_o)
        $fatal(1, "FAIL: clean_done_o timeout/fatal fatal=%b", fatal_o);
      @(negedge clk);
      wait_cyc++;
    end

    for (int i = 0; i < MEM_BYTES; i++) begin
      if (backing_mem[i] !== golden_mem[i])
        $fatal(1, "FAIL: backing_mem[%0d]=0x%02x != golden_mem=0x%02x after clean",
               i, backing_mem[i], golden_mem[i]);
    end
    pass_count++;
  endtask

  // ============================================================================
  // TEST SCENARIOS
  // ============================================================================
  initial begin
    int prev_reqs;
    pass_count = 0;
    void'($urandom(32'h98765432));

    // --------------------------------------------------------------------------
    // 1. Cold miss, warm hit, and all load sizes/offsets (LB/LBU/LH/LHU/LW)
    reset_dut();
    // Seed 0x0080 with MSB=1 bytes (0x81, 0x92, 0xa3, 0xb4) for sign-extension tests.
    backing_mem[12'h080] = 8'h81; golden_mem[12'h080] = 8'h81;
    backing_mem[12'h081] = 8'h92; golden_mem[12'h081] = 8'h92;
    backing_mem[12'h082] = 8'ha3; golden_mem[12'h082] = 8'ha3;
    backing_mem[12'h083] = 8'hb4; golden_mem[12'h083] = 8'hb4;

    prev_reqs = req_count;
    do_load(4'd1, 32'h00000080, 2'd2, 1'b0); // miss
    if (req_count != prev_reqs + 1) $fatal(1, "FAIL: expected 1 refill on cold miss");
    prev_reqs = req_count;
    do_load(4'd2, 32'h00000080, 2'd0, 1'b0); // warm hit LB
    do_load(4'd3, 32'h00000081, 2'd0, 1'b1); // warm hit LBU
    do_load(4'd4, 32'h00000082, 2'd1, 1'b0); // warm hit LH
    do_load(4'd5, 32'h00000082, 2'd1, 1'b1); // warm hit LHU
    if (req_count != prev_reqs) $fatal(1, "FAIL: unexpected refill on warm cache hits");
    pass_count++;

    // --------------------------------------------------------------------------
    // 2. Write miss allocate + partial-mask stores + readback
    do_write(32'h00000100, 32'h11223344, 4'b1111);
    do_write(32'h00000100, 32'h00aa0055, 4'b0101); // overwrite byte 0 and byte 2 -> 0x11aa3355
    do_load(4'd6, 32'h00000100, 2'd2, 1'b0);

    // --------------------------------------------------------------------------
    // 3. Two-way conflict eviction + dirty writeback on Set 0 (0x000, 0x200, 0x400)
    do_write(32'h00000004, 32'hdeadbeef, 4'b1111); // Set 0, Way A (dirty)
    do_write(32'h00000204, 32'hcafebabe, 4'b1111); // Set 0, Way B (dirty)
    do_write(32'h00000404, 32'h12345678, 4'b1111); // Evicts Way A with dirty writeback!
    do_load(4'd7, 32'h00000004, 2'd2, 1'b0);       // Reloads evicted 0x004 from backing_mem
    do_load(4'd8, 32'h00000204, 2'd2, 1'b0);
    do_load(4'd9, 32'h00000404, 2'd2, 1'b0);

    // --------------------------------------------------------------------------
    // 4. Clean flush (FENCE.I path) across dirty sets/ways
    do_write(32'h00000628, 32'h55667788, 4'b1100);
    do_write(32'h0000084c, 32'h99aabbcc, 4'b0011);
    do_clean();

    // --------------------------------------------------------------------------
    // 5. Mid-miss kill_i: refill still finishes cleanly without returning response_valid_o
    fixed_resp_delay = 5;
    while (!load_ready_o) @(negedge clk);
    load_valid_i    = 1'b1;
    load_id_i       = 4'd10;
    load_address_i  = 32'h00000a00;
    load_size_i     = 2'd2;
    load_unsigned_i = 1'b0;
    @(negedge clk);
    load_valid_i = 1'b0;
    repeat (2) @(negedge clk);
    kill_i = 1'b1;
    @(negedge clk);
    kill_i = 1'b0;
    repeat (12) begin
      if (response_valid_o) $fatal(1, "FAIL: killed miss asserted response_valid_o");
      @(negedge clk);
    end
    fixed_resp_delay = 1;
    do_load(4'd11, 32'h00000a00, 2'd2, 1'b0); // now present in cache or refills cleanly
    pass_count++;

    // --------------------------------------------------------------------------
    // 6. Constrained-random stress (150 mixed ops) with random stalls and latencies
    rand_stall_en = 1'b1;
    for (int iter = 0; iter < 150; iter++) begin
      logic [31:0] raddr;
      logic [1:0]  rsz;
      logic        runsig;
      logic [3:0]  rmask;
      // Keep addresses across 4 sets (0,1,2,3) and 4 tags (0..3) to force frequent evictions.
      raddr  = (32'($urandom() % 4) << 9) | (32'($urandom() % 4) << 5) | (32'($urandom() % 4) << 2);
      if ($urandom() % 2 == 0) begin
        rsz    = 2'($urandom() % 3);
        runsig = (rsz == 2'd2) ? 1'b0 : 1'($urandom() & 1);
        if (rsz == 2'd0) raddr = raddr | 32'($urandom() & 3);
        else if (rsz == 2'd1) raddr = raddr | (32'($urandom() & 1) << 1);
        do_load(4'(iter & 4'hf), raddr, rsz, runsig);
      end else begin
        rmask = 4'(1 + ($urandom() % 15)); // non-zero mask per DC_WRITE_MASK
        do_write(raddr, $urandom(), rmask);
      end
      if (iter % 40 == 39) do_clean();
    end
    rand_stall_en = 1'b0;
    do_clean();

    // --------------------------------------------------------------------------
    // 6B. Concurrent load + store-buffer write overlap & write-starvation guard
    // Test A: Simultaneous load + write arrival (both on warm cache and with write miss).
    begin
      logic [3:0]  q_id [64];
      logic [31:0] q_exp [64];
      int q_head, q_tail, cyc;
      bit w_done_seen;

      for (int mode = 0; mode < 2; mode++) begin
        do_load(4'd1, 32'h00000080, 2'd2, 1'b0); // warm Set 4 (load line)
        if (mode == 0) do_write(32'h000000a0, 32'h13572468, 4'b1111); // warm Set 5
        while (busy_o) @(negedge clk);

        q_head = 0; q_tail = 0; w_done_seen = 1'b0; cyc = 0;
        write_valid_i   = 1'b1;
        write_address_i = (mode == 0) ? 32'h000000a0 : 32'h000000c0;
        write_data_i    = (mode == 0) ? 32'h01020304 : 32'h55aa66bb;
        write_mask_i    = 4'b1111;

        for (int s = 0; s < 16 || !w_done_seen || q_head < q_tail; s++) begin
          load_valid_i    = (s < 12);
          load_id_i       = 4'(s & 4'hf);
          load_address_i  = 32'h00000080 + (32'(s & 3) << 2);
          load_size_i     = 2'd2;
          load_unsigned_i = 1'b0;
          @(posedge clk);
          if (load_valid_i && load_ready_o) begin
            q_id[q_tail]  = load_id_i;
            q_exp[q_tail] = ref_load(load_address_i, load_size_i, load_unsigned_i);
            q_tail++;
          end
          if (write_valid_i && write_done_o) begin
            for (int b = 0; b < 4; b++)
              if (write_mask_i[b]) golden_mem[{write_address_i[11:2], 2'(b)}] = write_data_i[8*b +: 8];
            w_done_seen = 1'b1;
          end
          if (response_valid_o) begin
            if (q_head >= q_tail) $fatal(1, "FAIL [conc_sim]: unexpected response_valid_o");
            if (response_id_o !== q_id[q_head] || response_data_o !== q_exp[q_head])
              $fatal(1, "FAIL [conc_sim]: id=%0d/%0d data=0x%08x/0x%08x",
                     response_id_o, q_id[q_head], response_data_o, q_exp[q_head]);
            q_head++;
          end
          @(negedge clk);
          if (w_done_seen) write_valid_i = 1'b0;
          load_valid_i = 1'b0;
          cyc++;
          if (cyc > 200) $fatal(1, "FAIL [conc_sim]: timeout mode=%0d", mode);
        end
        do_load(4'd2, (mode == 0) ? 32'h000000a0 : 32'h000000c0, 2'd2, 1'b0);
        pass_count++;
      end

      // Test B: Continuous load-hit stream cannot starve a pending store-buffer write.
      do_load(4'd3, 32'h00000080, 2'd2, 1'b0);
      do_load(4'd4, 32'h000000a4, 2'd2, 1'b0);
      while (busy_o) @(negedge clk);
      q_head = 0; q_tail = 0; w_done_seen = 1'b0; cyc = 0;
      write_valid_i   = 1'b1;
      write_address_i = 32'h000000a4;
      write_data_i    = 32'hfeedface;
      write_mask_i    = 4'b1111;
      while (!w_done_seen || q_head < q_tail) begin
        load_valid_i    = !w_done_seen;
        load_id_i       = 4'(cyc & 4'hf);
        load_address_i  = 32'h00000080;
        load_size_i     = 2'd2;
        load_unsigned_i = 1'b0;
        @(posedge clk);
        if (load_valid_i && load_ready_o) begin
          q_id[q_tail]  = load_id_i;
          q_exp[q_tail] = ref_load(load_address_i, load_size_i, load_unsigned_i);
          q_tail++;
        end
        if (write_valid_i && write_done_o) begin
          golden_mem[12'h0a4] = 8'hce; golden_mem[12'h0a5] = 8'hfa;
          golden_mem[12'h0a6] = 8'hed; golden_mem[12'h0a7] = 8'hfe;
          w_done_seen = 1'b1;
        end
        if (response_valid_o) begin
          if (q_head >= q_tail || response_id_o !== q_id[q_head] || response_data_o !== q_exp[q_head])
            $fatal(1, "FAIL [starve]: response mismatch");
          q_head++;
        end
        @(negedge clk);
        if (w_done_seen) write_valid_i = 1'b0;
        load_valid_i = 1'b0;
        cyc++;
        if (!w_done_seen && cyc > 25) $fatal(1, "FAIL [starve]: pending write starved by load stream");
        if (cyc > 100) $fatal(1, "FAIL [starve]: drain timeout");
      end
      do_load(4'd5, 32'h000000a4, 2'd2, 1'b0);
      pass_count++;

      // Test C: Concurrent random overlapping loads (Set 4/6) + writes (Set 5/7) under bus stalls.
      rand_stall_en = 1'b1;
      q_head = 0; q_tail = 0; cyc = 0;
      for (int iter = 0; iter < 50 || write_valid_i || q_head < q_tail; iter++) begin
        if (iter < 50) begin
          if (!write_valid_i && ($urandom() % 2 == 0)) begin
            write_valid_i   = 1'b1;
            write_address_i = 32'h000000a0 | (32'($urandom() & 1) << 6) | (32'($urandom() & 3) << 2);
            write_data_i    = $urandom();
            write_mask_i    = 4'(1 + ($urandom() % 15));
          end
          if ($urandom() % 4 != 0 && (q_tail - q_head) < 48) begin
            load_valid_i    = 1'b1;
            load_id_i       = 4'(iter & 4'hf);
            load_address_i  = 32'h00000080 | (32'($urandom() & 1) << 6) | (32'($urandom() & 3) << 2);
            load_size_i     = 2'd2;
            load_unsigned_i = 1'b0;
          end else begin
            load_valid_i = 1'b0;
          end
        end else begin
          load_valid_i = 1'b0;
        end
        @(posedge clk);
        if (load_valid_i && load_ready_o) begin
          q_id[q_tail & 63]  = load_id_i;
          q_exp[q_tail & 63] = ref_load(load_address_i, load_size_i, load_unsigned_i);
          q_tail++;
        end
        w_done_seen = write_valid_i && write_done_o;
        if (w_done_seen) begin
          for (int b = 0; b < 4; b++)
            if (write_mask_i[b]) golden_mem[{write_address_i[11:2], 2'(b)}] = write_data_i[8*b +: 8];
        end
        if (response_valid_o) begin
          if (q_head >= q_tail
              || response_id_o !== q_id[q_head & 63]
              || response_data_o !== q_exp[q_head & 63])
            $fatal(1, "FAIL [conc_rand]: response mismatch id=%0d/%0d",
                   response_id_o, q_id[q_head & 63]);
          q_head++;
        end
        @(negedge clk);
        if (w_done_seen) write_valid_i = 1'b0;
        load_valid_i = 1'b0;
        cyc++;
        if (cyc > 600) $fatal(1, "FAIL [conc_rand]: timeout");
      end
      rand_stall_en = 1'b0;
      do_clean();
      pass_count++;
    end

    // --------------------------------------------------------------------------
    // 7. A failed load returns its byte address and can retry without reset.
    inject_fault_en = 1'b1;
    while (!load_ready_o) @(negedge clk);
    load_valid_i    = 1'b1;
    load_id_i       = 4'd12;
    load_address_i  = 32'h00000c04;
    load_size_i     = 2'd2;
    load_unsigned_i = 1'b0;
    @(negedge clk);
    load_valid_i = 1'b0;
    repeat (40) begin
      if (response_valid_o || fatal_o) break;
      @(negedge clk);
    end
    if (fatal_o || !response_valid_o || !response_fault_o ||
        response_id_o !== load_id_i || response_data_o !== load_address_i)
      $fatal(1, "FAIL: missing or incorrect load access fault");
    @(negedge clk);
    inject_fault_en = 1'b0;
    do_load(4'd12, 32'h00000c04, 2'd2, 1'b0);

    // A committed store has no ROB entry left to trap.
    inject_fault_en = 1'b1;
    write_valid_i   = 1'b1;
    write_address_i = 32'h00000e00;
    write_mask_i    = 4'hf;
    begin
      int wait_cyc;
      wait_cyc = 0;
      while (!fatal_o) begin
        if (wait_cyc > 40) $fatal(1, "FAIL: committed store refill fault did not assert fatal_o");
        @(negedge clk);
        wait_cyc++;
      end
    end
    reset_dut();
    do_load(4'd13, 32'h00000080, 2'd2, 1'b0);
    pass_count++;

    $display("PASS: tb_l1_dcache verified %0d checks (hits, dirty evictions, clean, kill, 150 random, fault).",
             pass_count);
    $finish;
  end
endmodule
`default_nettype wire
