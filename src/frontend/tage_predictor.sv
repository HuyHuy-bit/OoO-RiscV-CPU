`default_nettype none
// Two-lane parallel TAGE512 direction predictor with queued retirement training.
module tage_predictor (
  // clock and reset
  input  wire             clk_i, rst_i,
  // speculative lookup
  input  wire [1:0][17:2] lookup_pc_i,
  input  wire [31:0]      lookup_history_i,
  // retirement update
  input  wire [1:0]       update_valid_i, update_taken_i,
  input  wire [1:0][17:2] update_pc_i,
  input  wire [1:0][31:0] update_history_i,

  // lookup result
  output logic [1:0]      lookup_taken_o
);

  // ============================================================================
  // TYPES AND STATE
  // ============================================================================
  localparam int AGE_BITS = 18;
  localparam int DEPTH    = 4;

  typedef struct packed {
    logic       valid;
    logic [7:0] tag;
    logic [2:0] counter;  // signed, >= 0 predicts taken
    logic [1:0] useful;
  } entry_t;

  typedef struct packed {
    logic [7:0]      base_index;
    logic [3:0][5:0] index;
    logic [3:0][7:0] tag;
  } hash_t;

  typedef struct packed {
    logic        taken;
    logic [17:2] pc;
    logic [31:0] history;
  } train_t;

  typedef struct packed {
    logic       provider_hit, alternate_hit;
    logic [1:0] provider, alternate;
    logic       provider_prediction, alternate_prediction, weak_new, prediction;
    logic [1:0] useful;
  } lookup_t;

  logic [255:0][1:0]   base_q;
  entry_t [3:0][63:0]  table_q;
  logic [3:0]          chooser_q, chooser_n;  // signed, >= 0 selects the alternate for weak/new providers
  logic [AGE_BITS-1:0] age_q, age_n;
  logic [7:0]          train_base_index;
  logic [3:0][5:0]     train_index;
  logic [1:0]          base_next;
  entry_t [3:0]        entry_next;
  logic                aging_pulse;

  // ============================================================================
  // HASHING AND LOOKUP FUNCTIONS
  // ============================================================================
  // xor of consecutive width-bit chunks
  function automatic logic [7:0] fold(input logic [31:0] h, input int width);
    logic [7:0] r = 0;
    logic [39:0] x = {8'd0, h};
    for (int i = 0; i < 32; i += width) r ^= x[i +: 8] & 8'((1 << width) - 1);
    return r;
  endfunction

  function automatic int saturate(input int value, input logic up, input int low, high);
    return up ? (value < high ? value + 1 : high) : (value > low ? value - 1 : low);
  endfunction

  function automatic hash_t hash_of(input logic [17:2] pc, input logic [31:0] history);
    hash_t r;
    r.base_index = pc[9:2];
    for (int b = 0; b < 4; b++) begin
      automatic logic [31:0] h = history & (32'hffffffff >> (32 - (4 << b)));
      r.index[b] = pc[7:2] ^ pc[13:8] ^ fold(h, 6)[5:0];
      r.tag[b]   = pc[9:2] ^ pc[17:10] ^ fold(h, 8) ^ {fold(h, 7)[6:0], 1'b0};
    end
    return r;
  endfunction

  // provider selection uses the longest tag hit, with the next longest hit or base as alternate.
  function automatic lookup_t probe(input logic [3:0][7:0] tag, input logic base_taken, input entry_t [3:0] e,
                                    input logic alternate_weak);
    lookup_t r = '0;
    for (int b = 0; b < 4; b++) begin
      if (e[b].valid && e[b].tag == tag[b]) begin
        r.alternate_hit = r.provider_hit;
        r.alternate     = r.provider;
        r.provider_hit  = 1;
        r.provider      = 2'(b);
      end
    end
    r.alternate_prediction = r.alternate_hit ? !e[r.alternate].counter[2] : base_taken;
    r.provider_prediction  = r.alternate_prediction;
    r.prediction           = r.alternate_prediction;
    if (r.provider_hit) begin
      automatic logic [2:0] counter = e[r.provider].counter;
      r.provider_prediction = !counter[2];
      r.useful              = e[r.provider].useful;
      r.weak_new            = r.useful == 0 && (counter == 3'b111 || counter == 3'b000);
      r.prediction          = r.weak_new && alternate_weak ? r.alternate_prediction : r.provider_prediction;
    end
    return r;
  endfunction

  function automatic lookup_t lookup(input logic [17:2] pc, input logic [31:0] history,
      input logic [255:0][1:0] base, input entry_t [3:0][63:0] banks, input logic alternate_weak);
    automatic hash_t k = hash_of(pc, history);
    automatic entry_t [3:0] e;
    for (int b = 0; b < 4; b++) e[b] = banks[b][k.index[b]];
    return probe(k.tag, base[k.base_index][1], e, alternate_weak);
  endfunction

  // ============================================================================
  // SPECULATIVE LOOKUP
  // ============================================================================
  always_comb begin
    for (int lane = 0; lane < 2; lane++)
      lookup_taken_o[lane] = lookup(lookup_pc_i[lane], lookup_history_i, base_q, table_q, !chooser_q[3]).prediction;
  end

  // ============================================================================
  // RETIREMENT TRAINING QUEUE AND TABLE UPDATE
  // ============================================================================
  // retirement training queue drains one entry per cycle and drops youngest overflow arrivals.
  train_t queue_q [DEPTH], queue_n [DEPTH], incoming [2];
  logic [2:0] count_q, base, room, arrivals, accepted;
  wire pop = count_q != 0;
  wire train_t head = queue_q[0];

  always_comb begin
    automatic int n = 0;
    for (int k = 0; k < 2; k++) incoming[k] = '0;
    for (int lane = 0; lane < 2; lane++) begin
      if (update_valid_i[lane]) begin
        incoming[n] = '{taken: update_taken_i[lane], pc: update_pc_i[lane], history: update_history_i[lane]};
        n++;
      end
    end
    arrivals = 3'(n);
    base     = count_q - 3'(pop);
    room     = 3'(DEPTH) - base;
    accepted = arrivals <= room ? arrivals : room;
    for (int i = 0; i < DEPTH; i++)
      queue_n[i] = pop ? (i + 1 < DEPTH ? queue_q[(i + 1) % DEPTH] : '0) : queue_q[i];
    for (int k = 0; k < 2; k++)
      if (3'(k) < accepted) queue_n[(base + 3'(k)) % 4] = incoming[k];
  end

  always_ff @(posedge clk_i) begin
    queue_q <= queue_n;
    count_q <= rst_i ? 3'd0 : base + accepted;
  end

  // ----------------------------------------------------------------------------
  // single-entry table update and aging
  always_comb begin
    automatic hash_t k = hash_of(head.pc, head.history);
    automatic logic taken = head.taken;
    automatic logic [1:0] base_cnt = base_q[k.base_index];
    automatic entry_t [3:0] e;
    automatic lookup_t r;
    for (int b = 0; b < 4; b++) e[b] = table_q[b][k.index[b]];
    r = probe(k.tag, base_cnt[1], e, !chooser_q[3]);
    train_base_index = k.base_index;
    train_index      = k.index;
    chooser_n        = chooser_q;
    age_n       = age_q;
    aging_pulse = 1'b0;

    if (pop) begin
      age_n = age_q + 1'b1;
      if (!r.provider_hit) begin
        base_cnt = 2'(saturate(int'(base_cnt), taken, 0, 3));
      end else begin
        if (r.weak_new && r.provider_prediction != r.alternate_prediction)
          chooser_n = 4'(saturate(int'($signed(chooser_q)), r.alternate_prediction == taken, -8, 7));
        e[r.provider].counter = 3'(saturate(int'($signed(e[r.provider].counter)), taken, -4, 3));
        if (r.provider_prediction != r.alternate_prediction)
          e[r.provider].useful = 2'(saturate(int'(e[r.provider].useful), r.provider_prediction == taken, 0, 3));
        if (r.useful == 0) begin
          if (!r.alternate_hit) base_cnt = 2'(saturate(int'(base_cnt), taken, 0, 3));
          else e[r.alternate].counter = 3'(saturate(int'($signed(e[r.alternate].counter)), taken, -4, 3));
        end
      end
      // a correct new provider should mature instead of causing another allocation.
      if (r.prediction != taken && !(r.weak_new && r.provider_prediction == taken)) begin
        automatic logic found = 0;
        for (int b = 0; b < 4; b++) begin
          if ((!r.provider_hit || b > int'(r.provider)) && !found && (!e[b].valid || e[b].useful == 0)) begin
            e[b] = '{valid: 1, tag: k.tag[b], counter: taken ? 3'b000 : 3'b111, useful: 0};
            found = 1;
          end
        end
        // every longer candidate is useful: wear them down and defer allocation.
        if (!found) for (int b = 0; b < 4; b++) if (!r.provider_hit || b > int'(r.provider))
          e[b].useful = e[b].useful - 2'(e[b].useful != 0);
      end
      aging_pulse = age_n == 0;
      if (aging_pulse) for (int b = 0; b < 4; b++) e[b].useful = e[b].useful >> 1;
    end
    base_next  = base_cnt;
    entry_next = e;
  end

  // ============================================================================
  // STORAGE UPDATE
  // ============================================================================
  always_ff @(posedge clk_i) begin
    if (rst_i) begin
      base_q    <= {256{2'b01}};
      table_q   <= {256{entry_t'{valid: 0, tag: 0, counter: 3'b111, useful: 0}}};
      chooser_q <= 0;
      age_q     <= 0;
    end else if (pop) begin
      base_q[train_base_index] <= base_next;
      for (int b = 0; b < 4; b++) begin
        if (aging_pulse) begin
          for (int i = 0; i < 64; i++) begin
            if (6'(i) != train_index[b]) table_q[b][i].useful <= table_q[b][i].useful >> 1;
          end
        end
        table_q[b][train_index[b]] <= entry_next[b];
      end
      chooser_q <= chooser_n;
      age_q     <= age_n;
    end
  end
endmodule
`default_nettype wire
