`default_nettype none
// Store-to-load forwarding selector: per byte, youngest matching SQ entry wins, else youngest matching SB entry.
module store_forward #(parameter int SB_N = 4, parameter int SQ_N = 8) (
  // rob head and sq head for circular age resolution
  input  wire [4:0]                head_slot_i,
  input  wire [$clog2(SQ_N)-1:0]   sq_head_i,
  // load request
  input  wire                      load_valid_i,
  input  wire [4:0]                load_slot_i,
  input  wire [31:0]               load_address_i,
  input  wire [1:0]                load_size_i,
  input  wire                      load_unsigned_i,
  // committed store buffer (index 0 = oldest, SB_N-1 = youngest; always older than SQ)
  input  wire [SB_N-1:0]           sb_valid_i,
  input  wire [SB_N-1:0][31:0]     sb_address_i, sb_data_i,
  input  wire [SB_N-1:0][3:0]      sb_mask_i,
  // speculative store queue (circular FIFO from sq_head_i)
  input  wire [SQ_N-1:0]           sq_valid_i, sq_address_ready_i, sq_data_ready_i,
  input  wire [SQ_N-1:0][4:0]      sq_slot_i,
  input  wire [SQ_N-1:0][31:0]     sq_address_i, sq_data_i,
  input  wire [SQ_N-1:0][3:0]      sq_mask_i,

  // forwarding result
  output logic        stall_o,
  output logic [3:0]  forward_mask_o, memory_mask_o,
  output logic [31:0] result_o
);

  import core_pkg::is_younger;

  localparam int SW = $clog2(SQ_N);

  // ============================================================================
  // LOAD REQUEST AND STORE MATCH
  // ============================================================================
  wire legal_load = load_size_i <= 2
    && (load_size_i != 1 || !load_address_i[0])
    && (load_size_i != 2 || load_address_i[1:0] == 0);
  wire [3:0] requested = (load_size_i == 0 ? 4'b0001 : load_size_i == 1 ? 4'b0011 : 4'b1111)
    << load_address_i[1:0];

  wire [SB_N-1:0] sb_hit;
  wire [SQ_N-1:0] sq_older, sq_hit, sq_wrapped;

  for (genvar k = 0; k < SB_N; k++) begin : committed
    assign sb_hit[k] = sb_valid_i[k] && sb_address_i[k][31:2] == load_address_i[31:2];
  end
  for (genvar s = 0; s < SQ_N; s++) begin : speculative
    assign sq_older[s]   = sq_valid_i[s] && is_younger(load_slot_i, sq_slot_i[s], head_slot_i);
    assign sq_hit[s]     = sq_older[s] && sq_address_ready_i[s] && sq_address_i[s][31:2] == load_address_i[31:2];
    assign sq_wrapped[s] = (s == SQ_N - 1) ? 1'b0 : (SW'(s) < sq_head_i);
  end

  // ============================================================================
  // BYTE SELECT AND MERGE
  // ============================================================================
  logic [31:0]     merged, shifted;
  logic [SB_N-1:0] covers_sb;
  logic [SQ_N-1:0] covers_sq, pick_sq;

  always_comb begin
    stall_o        = load_valid_i && !legal_load;
    forward_mask_o = 0;
    memory_mask_o  = 0;
    result_o       = 0;
    merged         = 0;
    shifted        = 0;
    covers_sb      = 0;
    covers_sq      = 0;
    pick_sq        = 0;
    if (load_valid_i && legal_load) begin
      if (|(sq_older & ~sq_address_ready_i)) stall_o = 1;
      for (int b = 0; b < 4; b++) begin
        automatic logic       byte_found = 1'b0;
        automatic logic       byte_ready = 1'b0;
        automatic logic [7:0] byte_val   = 8'd0;
        for (int k = 0; k < SB_N; k++) covers_sb[k] = requested[b] && sb_hit[k] && sb_mask_i[k][b];
        for (int s = 0; s < SQ_N; s++) covers_sq[s] = requested[b] && sq_hit[s] && sq_mask_i[s][b];
        if (|covers_sq) begin
          byte_found = 1'b1;
          // Entries below sq_head_i wrapped around and are younger than entries >= sq_head_i.
          pick_sq    = |(covers_sq & sq_wrapped) ? (covers_sq & sq_wrapped) : covers_sq;
          for (int s = 0; s < SQ_N; s++) if (pick_sq[s]) begin
            byte_ready = sq_data_ready_i[s];
            byte_val   = sq_data_i[s][b*8 +: 8];
          end
        end else if (|covers_sb) begin
          byte_found = 1'b1;
          byte_ready = 1'b1;
          for (int k = 0; k < SB_N; k++) if (covers_sb[k]) byte_val = sb_data_i[k][b*8 +: 8];
        end
        forward_mask_o[b] = byte_found;
        if (byte_found && !byte_ready) stall_o = 1;
        if (byte_found) merged[b*8 +: 8] = byte_val;
      end
      memory_mask_o = requested & ~forward_mask_o;
      shifted       = merged >> {load_address_i[1:0], 3'b000};
      case (load_size_i)
        2'd0:    result_o = {{24{!load_unsigned_i && shifted[7]}}, shifted[7:0]};
        2'd1:    result_o = {{16{!load_unsigned_i && shifted[15]}}, shifted[15:0]};
        default: result_o = shifted;
      endcase
    end
    if (stall_o) begin
      forward_mask_o = 0;
      memory_mask_o  = 0;
      result_o       = 0;
    end
  end
endmodule
`default_nettype wire
