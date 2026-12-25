// ============================================================================
// Multi-Port Floating-Point Register File (FPR f0-f31) (Verilog 2005)
// UltraScale+ Optimized: 1W3R Distributed RAM (RAM32M16 LUTRAM via am_ram_dist)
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

  // Read Port 3 (rs3, for R4-type FMA)
  input  wire [4:0]      raddr_rs3_i,
  output wire [XLEN-1:0] rdata_rs3_o,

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
  ) u_fpr_rs1 (
    .clk  (clk_i),
    .rst_n(rst_ni),
    .we   (wen_i),
    .waddr(waddr_i),
    .wdata(wdata_i),
    .re   (1'b1),
    .raddr(raddr_rs1_i),
    .rdata(rdata_rs1_o)
  );

  am_ram_dist #(
    .W        (XLEN),
    .ADDR_W   (5),
    .DEPTH    (32),
    .PIPE     (0),
    .FWD_WRITE(0),
    .INIT_ZERO(1)
  ) u_fpr_rs2 (
    .clk  (clk_i),
    .rst_n(rst_ni),
    .we   (wen_i),
    .waddr(waddr_i),
    .wdata(wdata_i),
    .re   (1'b1),
    .raddr(raddr_rs2_i),
    .rdata(rdata_rs2_o)
  );

  am_ram_dist #(
    .W        (XLEN),
    .ADDR_W   (5),
    .DEPTH    (32),
    .PIPE     (0),
    .FWD_WRITE(0),
    .INIT_ZERO(1)
  ) u_fpr_rs3 (
    .clk  (clk_i),
    .rst_n(rst_ni),
    .we   (wen_i),
    .waddr(waddr_i),
    .wdata(wdata_i),
    .re   (1'b1),
    .raddr(raddr_rs3_i),
    .rdata(rdata_rs3_o)
  );

endmodule
