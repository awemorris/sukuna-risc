// ============================================================================
// Multi-Port Floating-Point Register File (FPR f0-f31) (Verilog 2005)
// 1W4R Distributed RAM (2R per slot via am_ram_dist)
// ============================================================================

`include "sukuna_defines.vh"

module sukuna_fregfile #(
  parameter XLEN = `XLEN
)(
  input  wire            clk_i,
  input  wire            rst_ni,

  // Slot 0 Read Ports (rs1, rs2)
  input  wire [4:0]      raddr_s0_rs1_i,
  output wire [XLEN-1:0] rdata_s0_rs1_o,
  input  wire [4:0]      raddr_s0_rs2_i,
  output wire [XLEN-1:0] rdata_s0_rs2_o,

  // Slot 1 Read Ports (rs1, rs2)
  input  wire [4:0]      raddr_s1_rs1_i,
  output wire [XLEN-1:0] rdata_s1_rs1_o,
  input  wire [4:0]      raddr_s1_rs2_i,
  output wire [XLEN-1:0] rdata_s1_rs2_o,

  // Write Port
  input  wire            wen_i,
  input  wire [4:0]      waddr_i,
  input  wire [XLEN-1:0] wdata_i
);

  am_ram_dist #(
    .W        (XLEN),
    .ADDR_W   (5),
    .DEPTH    (32),
    .PIPE     (0),
    .FWD_WRITE(0),
    .INIT_ZERO(1)
  ) u_fpr_s0_rs1 (
    .clk  (clk_i),
    .rst_n(rst_ni),
    .we   (wen_i),
    .waddr(waddr_i),
    .wdata(wdata_i),
    .re   (1'b1),
    .raddr(raddr_s0_rs1_i),
    .rdata(rdata_s0_rs1_o)
  );

  am_ram_dist #(
    .W        (XLEN),
    .ADDR_W   (5),
    .DEPTH    (32),
    .PIPE     (0),
    .FWD_WRITE(0),
    .INIT_ZERO(1)
  ) u_fpr_s0_rs2 (
    .clk  (clk_i),
    .rst_n(rst_ni),
    .we   (wen_i),
    .waddr(waddr_i),
    .wdata(wdata_i),
    .re   (1'b1),
    .raddr(raddr_s0_rs2_i),
    .rdata(rdata_s0_rs2_o)
  );

  am_ram_dist #(
    .W        (XLEN),
    .ADDR_W   (5),
    .DEPTH    (32),
    .PIPE     (0),
    .FWD_WRITE(0),
    .INIT_ZERO(1)
  ) u_fpr_s1_rs1 (
    .clk  (clk_i),
    .rst_n(rst_ni),
    .we   (wen_i),
    .waddr(waddr_i),
    .wdata(wdata_i),
    .re   (1'b1),
    .raddr(raddr_s1_rs1_i),
    .rdata(rdata_s1_rs1_o)
  );

  am_ram_dist #(
    .W        (XLEN),
    .ADDR_W   (5),
    .DEPTH    (32),
    .PIPE     (0),
    .FWD_WRITE(0),
    .INIT_ZERO(1)
  ) u_fpr_s1_rs2 (
    .clk  (clk_i),
    .rst_n(rst_ni),
    .we   (wen_i),
    .waddr(waddr_i),
    .wdata(wdata_i),
    .re   (1'b1),
    .raddr(raddr_s1_rs2_i),
    .rdata(rdata_s1_rs2_o)
  );

endmodule
