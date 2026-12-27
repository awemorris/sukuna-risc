// ============================================================================
// Multi-Port Integer Register File (GPR) (Verilog 2005)
// Complies with design-rule.md:
//   - Array registers strictly instantiated using am_regfile_ff
//   - Dual-bank replication for 4 concurrent asynchronous read ports
//   - Multi-write-port support (Port 0: Lane 0 INT, Port 1: Lane 1 MA, Port 2: Shared EU)
// ============================================================================

`include "sukuna_defines.vh"

module sukuna_regfile #(
  parameter XLEN = `XLEN
)(
  input  wire             clk_i,
  input  wire             rst_ni,

  // Slot 0 Read Ports (Asynchronous)
  input  wire [4:0]       raddr_s0_rs1_i,
  output wire [XLEN-1:0]  rdata_s0_rs1_o,
  input  wire [4:0]       raddr_s0_rs2_i,
  output wire [XLEN-1:0]  rdata_s0_rs2_o,

  // Slot 1 Read Ports (Asynchronous)
  input  wire [4:0]       raddr_s1_rs1_i,
  output wire [XLEN-1:0]  rdata_s1_rs1_o,
  input  wire [4:0]       raddr_s1_rs2_i,
  output wire [XLEN-1:0]  rdata_s1_rs2_o,

  // Write Port 0 (Slot 0 INT WB)
  input  wire             wen_p0_i,
  input  wire [4:0]       waddr_p0_i,
  input  wire [XLEN-1:0]  wdata_p0_i,

  // Write Port 1 (Slot 1 MA Load WB)
  input  wire             wen_p1_i,
  input  wire [4:0]       waddr_p1_i,
  input  wire [XLEN-1:0]  wdata_p1_i,

  // Write Port 2 (Shared EU WB)
  input  wire             wen_p2_i,
  input  wire [4:0]       waddr_p2_i,
  input  wire [XLEN-1:0]  wdata_p2_i
);

  // Bank 0: Serves Slot 0 reads (rs1, rs2)
  am_regfile_ff #(
    .W        (XLEN),
    .AW       (5),
    .DEPTH    (32),
    .ZERO_REG0(1)
  ) u_bank0 (
    .clk    (clk_i),
    .rst_n  (rst_ni),
    .we0    (wen_p0_i),
    .waddr0 (waddr_p0_i),
    .wdata0 (wdata_p0_i),
    .we1    (wen_p1_i),
    .waddr1 (waddr_p1_i),
    .wdata1 (wdata_p1_i),
    .we2    (wen_p2_i),
    .waddr2 (waddr_p2_i),
    .wdata2 (wdata_p2_i),
    .raddr_a(raddr_s0_rs1_i),
    .rdata_a(rdata_s0_rs1_o),
    .raddr_b(raddr_s0_rs2_i),
    .rdata_b(rdata_s0_rs2_o)
  );

  // Bank 1: Serves Slot 1 reads (rs1, rs2)
  am_regfile_ff #(
    .W        (XLEN),
    .AW       (5),
    .DEPTH    (32),
    .ZERO_REG0(1)
  ) u_bank1 (
    .clk    (clk_i),
    .rst_n  (rst_ni),
    .we0    (wen_p0_i),
    .waddr0 (waddr_p0_i),
    .wdata0 (wdata_p0_i),
    .we1    (wen_p1_i),
    .waddr1 (waddr_p1_i),
    .wdata1 (wdata_p1_i),
    .we2    (wen_p2_i),
    .waddr2 (waddr_p2_i),
    .wdata2 (wdata_p2_i),
    .raddr_a(raddr_s1_rs1_i),
    .rdata_a(rdata_s1_rs1_o),
    .raddr_b(raddr_s1_rs2_i),
    .rdata_b(rdata_s1_rs2_o)
  );

endmodule
