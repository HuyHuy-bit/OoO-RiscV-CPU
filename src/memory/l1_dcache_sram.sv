`default_nettype none
// Synchronous 256-word data array with byte writes on port 0 and reads on both ports.
`ifdef SYNTHESIS
`ifndef VERILATOR
`define L1_DCACHE_SRAM_MACRO
`endif
`endif

// ============================================================================
// MACRO BLACKBOX
// ============================================================================
`ifdef L1_DCACHE_SRAM_MACRO
(* blackbox *) module sky130_sram_1kbyte_1rw1r_32x256_8 (
  input  wire        clk0, csb0, web0,
  input  wire [3:0]  wmask0,
  input  wire [7:0]  addr0,
  input  wire [31:0] din0,
  output wire [31:0] dout0,
  input  wire        clk1, csb1,
  input  wire [7:0]  addr1,
  output wire [31:0] dout1
);
endmodule
`endif

// ============================================================================
// SRAM MODEL
// ============================================================================
module l1_dcache_sram #(
  parameter bit USE_MACRO = 1'b1
) (
  // clock
  input  wire        clk_i,
  // port 0: read and byte write
  input  wire        csb0_i, web0_i,
  input  wire [3:0]  wmask0_i,
  input  wire [7:0]  addr0_i,
  input  wire [31:0] din0_i,
  output wire [31:0] dout0_o,
  // port 1: read
  input  wire        csb1_i,
  input  wire [7:0]  addr1_i,
  output wire [31:0] dout1_o
);

`ifdef L1_DCACHE_SRAM_MACRO
  localparam bit SYNTH_MACRO = 1'b1;
`else
  localparam bit SYNTH_MACRO = 1'b0;
`endif

  // ============================================================================
  // STORAGE
  // ============================================================================
  if (USE_MACRO && SYNTH_MACRO) begin : g_macro
`ifdef L1_DCACHE_SRAM_MACRO
    sky130_sram_1kbyte_1rw1r_32x256_8 u_macro (
      .clk0   (clk_i),
      .csb0   (csb0_i),
      .web0   (web0_i),
      .wmask0 (wmask0_i),
      .addr0  (addr0_i),
      .din0   (din0_i),
      .dout0  (dout0_o),
      .clk1   (clk_i),
      .csb1   (csb1_i),
      .addr1  (addr1_i),
      .dout1  (dout1_o)
    );
`endif
  end else begin : g_model
    // Poison exposes reads outside the macro's valid output cycle.
    localparam logic [31:0] POISON = 32'hBAD0_BAD0;
    logic [31:0] mem [256];
    logic [31:0] dout0_q, dout1_q;

    always_ff @(posedge clk_i) begin
      if (!csb0_i && !web0_i)
        for (int b = 0; b < 4; b++) if (wmask0_i[b]) mem[addr0_i][8*b +: 8] <= din0_i[8*b +: 8];
      dout0_q <= !csb0_i && web0_i ? mem[addr0_i] : POISON;
      dout1_q <= !csb1_i ? mem[addr1_i] : POISON;
    end
    assign dout0_o = dout0_q;
    assign dout1_o = dout1_q;
  end

  // ============================================================================
  // ASSERTIONS
  // ============================================================================
`ifndef SYNTHESIS
  // Simultaneous read and write of the same word is undefined.
  always_ff @(posedge clk_i)
    if (!csb0_i && !web0_i && !csb1_i && addr0_i == addr1_i) $fatal(1, "SRAM_RW_COLLISION addr=%h", addr0_i);
`endif
endmodule
`default_nettype wire
