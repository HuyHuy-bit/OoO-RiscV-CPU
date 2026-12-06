`default_nettype none
// Core decoded instruction, completion, retirement, trap, and memory types.
package core_pkg;
  import platform_pkg::*;

  // ============================================================================
  // DECODED INSTRUCTION AND PIPELINE PAYLOAD TYPES
  // ============================================================================
  typedef enum logic [4:0] {
    OP_ILLEGAL, OP_ALU, OP_LUI, OP_AUIPC, OP_JAL, OP_JALR, OP_BRANCH,
    OP_LOAD, OP_STORE, OP_CSR, OP_ECALL, OP_EBREAK, OP_MRET, OP_FENCE, OP_WFI, OP_FENCE_I, OP_MULDIV
  } operation_e;

  typedef struct packed {
    operation_e  op;
    logic [4:0]  rs1, rs2, rd;
    logic [31:0] immediate;
    logic [2:0]  funct3;
    logic        alternate;
    logic        immediate_alu;
    logic [11:0] csr;
    logic [4:0]  zimm;
  } decoded_t;

  typedef struct packed {
    logic is_branch;
    logic is_jalr;
    logic is_call;
    logic is_return;
  } cfi_info_t;

  typedef struct packed {
    logic        trap;
    logic [3:0]  trap_cause;
    logic [31:0] trap_value;
    logic [31:0] rd_value;
    logic [31:0] next_pc;
    cfi_info_t   cfi_info;
  } complete_t;

  typedef struct packed {
    logic [31:0] pc;
    logic [31:0] next_pc;
    cfi_info_t   cfi_info;
  } retire_info_t;

  typedef struct packed {
    logic [31:0] pc;
    logic [3:0]  cause;
    logic [31:0] value;
  } trap_info_t;

  typedef struct packed {
    logic [5:0]  id;
    logic [31:0] address;
    logic [31:0] write_data;
    logic [3:0]  byte_mask;
    logic [1:0]  size;
    logic        store;
    logic        load_unsigned;
    logic        uncached;
    logic        head_only;
    logic        fault;
    logic [3:0]  cause;
  } ls_desc_t;

  // ============================================================================
  // MEMORY-REGION PERMISSIONS
  // ============================================================================
  function automatic logic in_region(input logic [31:0] address, base, size);
    return address >= base && address - base < size;
  endfunction

  function automatic logic executable(input logic [31:0] address);
    return in_region(address, BRAM_BASE, BRAM_SIZE) && BRAM_EXECUTE;
  endfunction

  function automatic logic accessible(input logic [31:0] address, input logic write_access);
    return (in_region(address, BRAM_BASE, BRAM_SIZE) && (write_access ? BRAM_WRITE : BRAM_READ))
      || (in_region(address, UART_BASE, UART_SIZE) && (write_access ? UART_WRITE : UART_READ))
      || (in_region(address, GPIO_BASE, GPIO_SIZE) && (write_access ? GPIO_WRITE : GPIO_READ));
  endfunction

  function automatic logic cached(input logic [31:0] address);
    return in_region(address, BRAM_BASE, BRAM_SIZE) && BRAM_CACHEABLE;
  endfunction

  function automatic logic idempotent(input logic [31:0] address);
    return (in_region(address, BRAM_BASE, BRAM_SIZE) && BRAM_IDEMPOTENT)
      || (in_region(address, UART_BASE, UART_SIZE) && UART_IDEMPOTENT)
      || (in_region(address, GPIO_BASE, GPIO_SIZE) && GPIO_IDEMPOTENT);
  endfunction

  // ============================================================================
  // SHARED SCHEDULER AND BRANCH HELPERS
  // ============================================================================
  function automatic logic [31:0] byte_mask(input logic [3:0] mask);
    return {{8{mask[3]}}, {8{mask[2]}}, {8{mask[1]}}, {8{mask[0]}}};
  endfunction

  function automatic logic is_younger(input logic [4:0] slot, ref_slot, head);
    return 5'(slot - head) > 5'(ref_slot - head);
  endfunction

  function automatic logic is_link(input logic [4:0] reg_idx);
    return reg_idx == 5'd1 || reg_idx == 5'd5;
  endfunction

  function automatic logic is_call(input logic is_jump, input logic [4:0] rd);
    return is_jump && is_link(rd);
  endfunction

  function automatic logic is_return(input logic is_jalr, input logic [4:0] rd, rs1);
    return is_jalr && is_link(rs1) && !is_link(rd);
  endfunction
endpackage
`default_nettype wire
`default_nettype wire
