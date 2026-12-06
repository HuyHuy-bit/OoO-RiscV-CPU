`default_nettype none
// Shared clock-gated L1 tag and line array with registered reads and whole-line writes.

// ============================================================================
// GATE CELL SELECTION
// ============================================================================
`ifdef SYNTHESIS
`ifndef VERILATOR
`define L1_CACHE_GATE_CELL
`endif
`endif

`ifdef L1_CACHE_GATE_CELL
`ifdef SCL_sky130_fd_sc_hs
`define L1_CACHE_GATE sky130_fd_sc_hs__dlclkp_1
`else
`define L1_CACHE_GATE sky130_fd_sc_hd__dlclkp_1
`endif
(* blackbox *) module `L1_CACHE_GATE (input wire CLK, input wire GATE, output wire GCLK);
endmodule
`endif

// ============================================================================
// CLOCK GATE
// ============================================================================
/* verilator lint_off DECLFILENAME */
module l1_cache_array_gate (
  input  wire clk_i,
  input  wire enable_i,

  output wire gclk_o
);
`ifdef L1_CACHE_GATE_CELL
  `L1_CACHE_GATE u_gate (
    .CLK  (clk_i),
    .GATE (enable_i),
    .GCLK (gclk_o)
  );
`else
  // latch the enable while the clock is low to prevent gated-clock glitches.
  logic enable_q;
  always_latch if (!clk_i) enable_q = enable_i;
  assign gclk_o = clk_i & enable_q;
`endif
endmodule
/* verilator lint_on DECLFILENAME */

// ============================================================================
// TAG AND DATA ARRAY
// ============================================================================
// unreset tag/data array; the cache controller owns validity and reads have no same-cycle bypass.
module l1_cache_array #(
  parameter int SETS     = 16,
  parameter int WAYS     = 2,
  parameter int TAG_BITS = 23
) (
  // clock
  input  wire clk_i,
  // read port
  input  wire [$clog2(SETS)-1:0] read_set_i,
  // write port
  input  wire write_i,
  input  wire [$clog2(SETS)-1:0] write_set_i,
  input  wire [$clog2(WAYS)-1:0] write_way_i,
  input  wire [TAG_BITS-1:0]     write_tag_value_i,
  input  wire [255:0]            write_data_i,

  // read data
  output logic [WAYS-1:0][TAG_BITS-1:0] read_tag_o,
  output logic [WAYS-1:0][255:0]        read_data_o
);

  // ============================================================================
  // STORAGE AND CLOCK-GATED WRITES
  // ============================================================================
  wire [SETS-1:0][WAYS-1:0][TAG_BITS-1:0] tag_q;
  wire [SETS-1:0][WAYS-1:0][255:0]        data_q;

  for (genvar s = 0; s < SETS; s++) begin : g_set
    for (genvar w = 0; w < WAYS; w++) begin : g_way
      wire entry_write = write_i && write_set_i == $clog2(SETS)'(s) && write_way_i == $clog2(WAYS)'(w);
      wire entry_gclk;
      logic [TAG_BITS-1:0] entry_tag_q;
      logic [255:0]        entry_line_q;

      l1_cache_array_gate u_gate (
        .clk_i    (clk_i),
        .enable_i (entry_write),
        .gclk_o   (entry_gclk)
      );
      always_ff @(posedge entry_gclk) begin
        entry_tag_q  <= write_tag_value_i;
        entry_line_q <= write_data_i;
      end
      assign tag_q[s][w]  = entry_tag_q;
      assign data_q[s][w] = entry_line_q;
    end
  end

  // ============================================================================
  // REGISTERED READ
  // ============================================================================
  always_ff @(posedge clk_i) begin
    read_tag_o  <= tag_q[read_set_i];
    read_data_o <= data_q[read_set_i];
  end
endmodule
`default_nettype wire
