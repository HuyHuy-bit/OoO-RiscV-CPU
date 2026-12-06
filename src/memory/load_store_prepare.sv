`default_nettype none
// Address generation for one load/store: address, mask, data, fault, and path class, held until taken.
module load_store_prepare (
  // clock and reset
  input  wire        clk_i, rst_i, flush_i,
  // launch
  input  wire        launch_i,
  input  wire [5:0]  id_i,
  input  wire [31:0] instruction_i, source1_i, source2_i,
  // consumer
  input  wire        take_i,

  // handshake
  output wire              ready_o,
  output wire              valid_o,
  // descriptor
  output core_pkg::ls_desc_t desc_o
);

  import core_pkg::*;
  import platform_pkg::*;

  // ============================================================================
  // ADDRESS GENERATION AND ACCESS CLASSIFICATION
  // ============================================================================
  ls_desc_t built, saved_q;
  logic     pending_q;

  wire [31:0] base      = instruction_i[19:15] == 0 ? 32'd0 : source1_i;
  wire [31:0] immediate = {{20{instruction_i[31]}}, instruction_i[31:25],
                           instruction_i[5] ? instruction_i[11:7] : instruction_i[24:20]};
  wire [31:0] address   = base + immediate;

  wire       store      = instruction_i[5];
  wire [2:0] funct3     = instruction_i[14:12];
  wire [31:0] data      = instruction_i[24:20] == 0 ? 32'd0 : source2_i;
  wire       misaligned = (funct3[1:0] == 2'd1 && address[0])
      || (funct3[1:0] == 2'd2 && address[1:0] != 2'b00);
  wire       fault      = misaligned || !accessible(address, store);
  wire       unused_op  = ^{instruction_i[11:7], instruction_i[6], instruction_i[4:0]};

  always_comb begin
    built = '0;
    built.id            = id_i;
    built.address       = address;
    built.store         = store;
    built.size          = funct3[1:0];
    built.load_unsigned = !store && funct3[2];
    built.fault         = fault;
    built.head_only     = fault || store || !cached(address) || !idempotent(address);
    if (fault) begin
      built.cause = misaligned
        ? (store ? CAUSE_STORE_ADDRESS_MISALIGNED[3:0] : CAUSE_LOAD_ADDRESS_MISALIGNED[3:0])
        : (store ? CAUSE_STORE_ACCESS_FAULT[3:0] : CAUSE_LOAD_ACCESS_FAULT[3:0]);
    end else begin
      built.uncached = !cached(address);
      case (built.size)
        2'd0:    built.byte_mask = 4'b0001 << address[1:0];
        2'd1:    built.byte_mask = 4'b0011 << address[1:0];
        default: built.byte_mask = 4'b1111;
      endcase
      if (store) built.write_data = (data << {address[1:0], 3'b000}) & byte_mask(built.byte_mask);
    end
  end

  // ============================================================================
  // DESCRIPTOR STORAGE
  // ============================================================================
  always_ff @(posedge clk_i) begin
    if (rst_i || flush_i) pending_q <= 0;
    else begin
      if (take_i) pending_q <= 0;
      if (launch_i) begin
        pending_q <= 1;
        saved_q   <= built;
      end
    end
  end

  assign valid_o = pending_q && !rst_i && !flush_i;
  assign ready_o = !rst_i && !flush_i && (!pending_q || take_i);
  assign desc_o  = valid_o ? saved_q : '0;

  // ============================================================================
  // ASSERTIONS
  // ============================================================================
`ifndef SYNTHESIS
  wire legal_fields = (instruction_i[6:0] == 7'h03 && instruction_i[14:12] inside {3'd0, 3'd1, 3'd2, 3'd4, 3'd5})
      || (instruction_i[6:0] == 7'h23 && instruction_i[14:12] <= 2);

  always_ff @(posedge clk_i) if (!rst_i && !flush_i) begin
    assert (!launch_i || ready_o) else $fatal(1, "LS_PREP_CAPACITY");
    assert (!take_i || valid_o) else $fatal(1, "LS_PREP_TAKE");
    assert (!launch_i || legal_fields) else $fatal(1, "LS_PREP_OPERATION");
  end
`endif
endmodule
`default_nettype wire
