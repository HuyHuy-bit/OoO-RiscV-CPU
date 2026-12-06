`default_nettype none
// RV32M producer with gated 17x17 multipliers and leading-zero-skip divider.
module muldiv_unit (
  // clock and control
  input  wire        clk_i, rst_i, flush_i,
  // recovery
  input  wire        recover_i,
  input  wire [4:0]  recover_slot_i, head_slot_i,
  // launch
  input  wire        launch_i,
  input  wire [5:0]  id_i,
  input  wire [31:0] instruction_i, source1_i, source2_i,
  // completion take
  input  wire        take_i,

  // handshake
  output wire        ready_o, valid_o,
  // completion
  output logic [5:0]  id_o,
  output logic [31:0] rd_value_o,
  output wire         held_o  // a result is held, before recovery gating
);

  import core_pkg::is_younger;

  // ============================================================================
  // STATE
  // ============================================================================
  logic op_q, start_q, hold_q, partial_q, rd_nonzero_q;
  logic [5:0]  op_id_q;
  logic [2:0]  funct3_q;
  logic [31:0] a_q, b_q, remainder_q, quotient_q, divisor_q, result;
  logic [5:0]  count_q;
  logic signed [63:0] product;
  // multiply pipeline: four registered 17x17 partial products, then their sum.
  logic signed [33:0] ll_q, lh_q, hl_q, hh_q;

  // ============================================================================
  // KILL AND PROGRESS
  // ============================================================================
  // recovery keeps older work; flush or a younger slot kills it.
  function automatic logic killed(input logic [4:0] slot);
    return flush_i || (recover_i && is_younger(slot, recover_slot_i, head_slot_i));
  endfunction

  function automatic logic [5:0] clz32(input logic [31:0] v);
    logic [5:0] n = 6'd32;
    for (int i = 0; i < 32; i++) if (v[i]) n = 6'(31 - i);
    return n;
  endfunction

  wire divide    = funct3_q[2];
  wire done      = divide ? start_q && count_q == 0 : partial_q;
  wire hold_free = !hold_q || take_i;
  wire advance   = op_q && done && hold_free;

  assign ready_o = !rst_i && (!op_q || advance);
  assign valid_o = hold_q && !rst_i;
  assign held_o  = hold_q;

  // ============================================================================
  // ARITHMETIC
  // ============================================================================
  wire a_signed   = funct3_q inside {3'd1, 3'd2, 3'd4, 3'd6};
  wire b_signed   = funct3_q inside {3'd1, 3'd4, 3'd6};
  wire a_negative = a_signed && a_q[31];
  wire b_negative = b_signed && b_q[31];
  wire [32:0] trial = {remainder_q, quotient_q[31]} - {1'b0, divisor_q};
  wire signed [16:0] a_high = {a_signed && a_q[31], a_q[31:16]}, a_low = {1'b0, a_q[15:0]};
  wire signed [16:0] b_high = {b_signed && b_q[31], b_q[31:16]}, b_low = {1'b0, b_q[15:0]};
  wire signed [63:0] partial_sum = (64'(hh_q) <<< 32) + (64'(lh_q) <<< 16) + (64'(hl_q) <<< 16) + 64'(ll_q);

  always_ff @(posedge clk_i) begin
    if (op_q && !divide && !partial_q) begin
      ll_q <= a_low * b_low;
      lh_q <= a_low * b_high;
      hl_q <= a_high * b_low;
      hh_q <= a_high * b_high;
    end
    // partial products belong to the operands held for the preceding cycle.
    partial_q <= !rst_i && op_q && !advance;
  end

  always_comb begin
    product = partial_sum;
    if (!divide) result = funct3_q == 0 ? product[31:0] : product[63:32];
    else if (!funct3_q[1]) result = a_negative != b_negative && b_q != 0 ? -quotient_q : quotient_q;
    else result = a_negative ? -remainder_q : remainder_q;
  end

  wire unused_instruction = ^{instruction_i[31:25], instruction_i[24:15], instruction_i[6:0]};

  // ============================================================================
  // OPERATION, DIVIDER, AND RESULT STATE
  // ============================================================================
  always_ff @(posedge clk_i) begin
    if (rst_i) begin
      op_q    <= 0;
      start_q <= 0;
      hold_q  <= 0;
    end else begin
      if (killed(id_o[4:0]) || take_i) hold_q <= 0;
      if (advance) begin
        hold_q     <= !killed(op_id_q[4:0]);
        id_o       <= op_id_q;
        rd_value_o <= rd_nonzero_q ? result : 32'd0;
      end

      // divider: skip leading zeros on magnitude, and fast-path b == 0 or a < b.
      if (op_q && divide && !start_q) begin
        automatic logic [31:0] a_mag = a_negative ? -a_q : a_q;
        automatic logic [31:0] b_mag = b_negative ? -b_q : b_q;
        automatic logic [5:0]  lz_a  = clz32(a_mag);
        divisor_q <= b_mag;
        start_q   <= 1;
        if (b_mag == 32'd0) begin
          quotient_q  <= 32'hffffffff;
          remainder_q <= a_mag;
          count_q     <= 6'd0;
        end else if (a_mag < b_mag) begin
          quotient_q  <= 32'd0;
          remainder_q <= a_mag;
          count_q     <= 6'd0;
        end else begin
          quotient_q  <= a_mag << lz_a;
          remainder_q <= 32'd0;
          count_q     <= 6'd32 - lz_a;
        end
      end else if (start_q && count_q != 0) begin
        remainder_q <= trial[32] ? {remainder_q[30:0], quotient_q[31]} : trial[31:0];
        quotient_q  <= {quotient_q[30:0], !trial[32]};
        count_q     <= count_q - 6'd1;
      end

      if (advance || killed(op_id_q[4:0])) begin
        op_q    <= 0;
        start_q <= 0;
      end
      if (launch_i && ready_o && !killed(id_i[4:0])) begin
        op_q         <= 1;
        start_q      <= 0;
        op_id_q      <= id_i;
        funct3_q     <= instruction_i[14:12];
        rd_nonzero_q <= instruction_i[11:7] != 0;
        a_q          <= source1_i;
        b_q          <= source2_i;
      end
    end
  end

  // ============================================================================
  // ASSERTIONS
  // ============================================================================
`ifndef SYNTHESIS
  always_ff @(posedge clk_i) begin
    if (!rst_i && !flush_i) begin
      assert (!launch_i || ready_o) else $fatal(1, "MULDIV_CAPACITY");
      assert (!take_i || valid_o) else $fatal(1, "MULDIV_TAKE");
      assert (!launch_i || (instruction_i[6:0] == 7'h33 && instruction_i[31:25] == 7'd1))
        else $fatal(1, "MULDIV_OPERATION");
    end
  end
`endif
endmodule
`default_nettype wire
