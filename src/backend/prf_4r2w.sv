`default_nettype none
// 64 x 32-bit physical register file with six read ports and two write ports; p0 reads zero.
module prf_4r2w (
  // clock and reset
  input  wire        clk_i, rst_i,
  // read addresses
  input  wire [35:0] raddr_i,
  // write ports
  input  wire [1:0]  wb_accept_i,
  input  wire [11:0] waddr_i,
  input  wire [63:0] wdata_i,

  // read data
  output wire [191:0] rdata_o
);

  // ============================================================================
  // WRITE PORTS AND STORAGE
  // ============================================================================
  wire [1:0]   write_en = wb_accept_i & {2{!rst_i}};
  logic [31:0] payload_q [1:63];

  // accepted register writes; payloads are unreset and p0 has no storage.
  for (genvar entry = 1; entry < 64; entry++) begin : g_entry
    always_ff @(posedge clk_i) begin
      if (write_en[0] && waddr_i[0 +: 6] == 6'(entry))
        payload_q[entry] <= wdata_i[0 +: 32];
      else if (write_en[1] && waddr_i[6 +: 6] == 6'(entry))
        payload_q[entry] <= wdata_i[32 +: 32];
    end
  end

  // ============================================================================
  // OPERAND READS (WITH WRITEBACK BYPASS)
  // ============================================================================
  for (genvar port = 0; port < 6; port++) begin : g_read
    wire [5:0] address = raddr_i[port*6 +: 6];
    assign rdata_o[port*32 +: 32] = address == 6'd0 ? 32'd0
      : (write_en[1] && waddr_i[6 +: 6] == address) ? wdata_i[32 +: 32]
      : (write_en[0] && waddr_i[0 +: 6] == address) ? wdata_i[0 +: 32]
      : payload_q[address];
  end

  // ============================================================================
  // ASSERTIONS
  // ============================================================================
`ifndef SYNTHESIS
  always_ff @(posedge clk_i) begin
    assert (!(write_en == 2'b11 && waddr_i[0 +: 6] != 6'd0 && waddr_i[0 +: 6] == waddr_i[6 +: 6]))
      else $fatal(1, "PRF_DUPLICATE_WRITE");
  end
`endif
endmodule
`default_nettype wire
