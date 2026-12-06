`default_nettype none
// Platform memory map, machine CSR definitions, and trap cause codes.
package platform_pkg;
  // ============================================================================
  // RESET AND MEMORY MAP
  // ============================================================================
  localparam logic [31:0] RESET_PC = 32'h00000000;

  localparam logic [31:0] BRAM_BASE       = 32'h00000000;
  localparam logic [31:0] BRAM_SIZE       = 32'h00010000;
  localparam bit          BRAM_READ       = 1;
  localparam bit          BRAM_WRITE      = 1;
  localparam bit          BRAM_EXECUTE    = 1;
  localparam bit          BRAM_CACHEABLE  = 1;
  localparam bit          BRAM_IDEMPOTENT = 1;

  localparam logic [31:0] UART_BASE       = 32'h10000000;
  localparam logic [31:0] UART_SIZE       = 32'h00000010;
  localparam bit          UART_READ       = 1;
  localparam bit          UART_WRITE      = 1;
  localparam bit          UART_IDEMPOTENT = 0;

  localparam logic [31:0] GPIO_BASE       = 32'h10001000;
  localparam logic [31:0] GPIO_SIZE       = 32'h00000020;
  localparam bit          GPIO_READ       = 1;
  localparam bit          GPIO_WRITE      = 1;
  localparam bit          GPIO_IDEMPOTENT = 0;

  // ============================================================================
  // MACHINE CSR ADDRESSES AND RESET CONSTANTS
  // ============================================================================
  localparam logic [11:0] CSR_MSTATUS       = 12'h300;
  localparam logic [11:0] CSR_MISA          = 12'h301;
  localparam logic [11:0] CSR_MIE           = 12'h304;
  localparam logic [11:0] CSR_MTVEC         = 12'h305;
  localparam logic [11:0] CSR_MSTATUSH      = 12'h310;
  localparam logic [11:0] CSR_MCOUNTINHIBIT = 12'h320;
  localparam logic [11:0] CSR_MSCRATCH      = 12'h340;
  localparam logic [11:0] CSR_MEPC          = 12'h341;
  localparam logic [11:0] CSR_MCAUSE        = 12'h342;
  localparam logic [11:0] CSR_MTVAL         = 12'h343;
  localparam logic [11:0] CSR_MIP           = 12'h344;
  localparam logic [11:0] CSR_MCYCLE        = 12'hb00;
  localparam logic [11:0] CSR_MINSTRET      = 12'hb02;
  localparam logic [11:0] CSR_MCYCLEH       = 12'hb80;
  localparam logic [11:0] CSR_MINSTRETH     = 12'hb82;
  localparam logic [11:0] CSR_MVENDORID     = 12'hf11;
  localparam logic [11:0] CSR_MARCHID       = 12'hf12;
  localparam logic [11:0] CSR_MIMPID        = 12'hf13;
  localparam logic [11:0] CSR_MHARTID       = 12'hf14;
  localparam logic [11:0] CSR_MCONFIGPTR    = 12'hf15;

  localparam logic [31:0] CSR_MSTATUS_FIXED = 32'h00001800; // MPP = 2'b11
  localparam logic [31:0] CSR_MISA_VALUE    = 32'h40001100; // RV32IM
  localparam logic [31:0] CSR_MTVEC_RESET   = 32'h00000100;

  // ============================================================================
  // EXCEPTION CAUSES
  // ============================================================================
  localparam logic [31:0] CAUSE_INSTRUCTION_ADDRESS_MISALIGNED = 32'd0;
  localparam logic [31:0] CAUSE_INSTRUCTION_ACCESS_FAULT       = 32'd1;
  localparam logic [31:0] CAUSE_ILLEGAL_INSTRUCTION            = 32'd2;
  localparam logic [31:0] CAUSE_BREAKPOINT                     = 32'd3;
  localparam logic [31:0] CAUSE_LOAD_ADDRESS_MISALIGNED        = 32'd4;
  localparam logic [31:0] CAUSE_LOAD_ACCESS_FAULT              = 32'd5;
  localparam logic [31:0] CAUSE_STORE_ADDRESS_MISALIGNED       = 32'd6;
  localparam logic [31:0] CAUSE_STORE_ACCESS_FAULT             = 32'd7;
  localparam logic [31:0] CAUSE_ENVIRONMENT_CALL_FROM_M_MODE   = 32'd11;
endpackage
`default_nettype wire
