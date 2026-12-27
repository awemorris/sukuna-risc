// ============================================================================
// Multi-Port Floating-Point Register File (FPR f0-f31) (Verilog 2005)
// Complies with design-rule.md:
//   - Array registers strictly instantiated using am_regfile_ff
//   - ZERO_REG0 = 0 (f0 is a general FP register, not hardwired to zero)
// ============================================================================

`include "sukuna_defines.vh"

module sukuna_fregfile #(
  parameter XLEN = `XLEN
)(
  input  wire            clk_i,
  input  wire            rst_ni,

  // Read Port 1 (rs1)
  input  wire [4:0]      raddr_rs1_i,
  output wire [XLEN-1:0] rdata_rs1_o,

  // Read Port 2 (rs2)
  input  wire [4:0]      raddr_rs2_i,
  output wire [XLEN-1:0] rdata_rs2_o,

  // Write Port
  input  wire            wen_i,
  input  wire [4:0]      waddr_i,
  input  wire [XLEN-1:0] wdata_i
);

  am_regfile_ff #(
    .W        (XLEN),
    .AW       (5),
    .DEPTH    (32),
    .ZERO_REG0(0)
  ) u_fpr_bank (
    .clk    (clk_i),
    .rst_n  (rst_ni),
    .we0    (wen_i),
    .waddr0 (waddr_i),
    .wdata0 (wdata_i),
    .we1    (1'b0),
    .waddr1 (5'd0),
    .wdata1 ({XLEN{1'b0}}),
    .we2    (1'b0),
    .waddr2 (5'd0),
    .wdata2 ({XLEN{1'b0}}),
    .raddr_a(raddr_rs1_i),
    .rdata_a(rdata_rs1_o),
    .raddr_b(raddr_rs2_i),
    .rdata_b(rdata_rs2_o)
  );

endmodule
