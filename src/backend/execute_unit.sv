`default_nettype none
// RV32I arithmetic and upper-immediate ALU.
module execute_unit (
  // operation and operands
  input  core_pkg::operation_e op_i,
  input  wire [2:0]            funct3_i,
  input  wire                  alternate_i,
  input  wire                  immediate_alu_i,
  input  wire [31:0]           immediate_i, pc_i, source1_i, source2_i,

  // result
  output logic [31:0]          result_o
);

  import core_pkg::*;

  // ============================================================================
  // OPERAND SELECTION AND ARITHMETIC
  // ============================================================================
  logic [31:0] operand2;

  always_comb begin
    result_o = 32'd0;
    operand2 = immediate_alu_i ? immediate_i : source2_i;
    case (op_i)
      OP_ALU: case (funct3_i)
        3'd0: result_o = !immediate_alu_i && alternate_i ? source1_i - operand2 : source1_i + operand2;
        3'd1: result_o = source1_i << operand2[4:0];
        3'd2: result_o = {31'd0, $signed(source1_i) < $signed(operand2)};
        3'd3: result_o = {31'd0, source1_i < operand2};
        3'd4: result_o = source1_i ^ operand2;
        3'd5: result_o = alternate_i ? 32'($signed(source1_i) >>> operand2[4:0]) : source1_i >> operand2[4:0];
        3'd6: result_o = source1_i | operand2;
        3'd7: result_o = source1_i & operand2;
      endcase
      OP_LUI:   result_o = immediate_i;
      OP_AUIPC: result_o = pc_i + immediate_i;
      default:  result_o = 32'd0;
    endcase
  end
endmodule
`default_nettype wire
