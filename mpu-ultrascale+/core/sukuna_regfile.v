// ============================================================================
// Multi-Port Integer Register File (GPR x0-x31) (Verilog 2005)
// UltraScale+ Optimized: 2W4R Live-Value-Table (LVT) Distributed RAM (LUTRAM)
//   - Write Port 0 (Slot 0 INT/CSR/FP WB) writes Bank 0 and clears lvt_q[rd]
//   - Write Port 1 (Slot 1 MA Load WB)    writes Bank 1 and sets   lvt_q[rd]
//   - Priority on same-cycle same-rd write: Port 1 > Port 0 (matches original)
//   - x0 is hardwired to zero on all read ports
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

  // Write Port 0 (Slot 0 INT/CSR/FP WB)
  input  wire             wen_p0_i,
  input  wire [4:0]       waddr_p0_i,
  input  wire [XLEN-1:0]  wdata_p0_i,

  // Write Port 1 (Slot 1 MA Load WB)
  input  wire             wen_p1_i,
  input  wire [4:0]       waddr_p1_i,
  input  wire [XLEN-1:0]  wdata_p1_i
);

  wire we0_eff = wen_p0_i && (waddr_p0_i != 5'd0);
  wire we1_eff = wen_p1_i && (waddr_p1_i != 5'd0);

  // 32-bit Live Value Table (0: Bank 0 / Port 0, 1: Bank 1 / Port 1)
  reg [31:0] lvt_q;
  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      lvt_q <= 32'd0;
    end else begin
      if (we0_eff) lvt_q[waddr_p0_i] <= 1'b0;
      if (we1_eff) lvt_q[waddr_p1_i] <= 1'b1;
    end
  end

  wire [4:0] raddr_vec [0:3];
  assign raddr_vec[0] = raddr_s0_rs1_i;
  assign raddr_vec[1] = raddr_s0_rs2_i;
  assign raddr_vec[2] = raddr_s1_rs1_i;
  assign raddr_vec[3] = raddr_s1_rs2_i;

  wire [XLEN-1:0] rdata_out [0:3];
  genvar rp;
  generate
    for (rp = 0; rp < 4; rp = rp + 1) begin : gen_rport
      // Per-read-port replicated write-enables bound LUTRAM WE fan-out.
      (* keep = "true" *) wire we0_rp = wen_p0_i && (waddr_p0_i != 5'd0);
      (* keep = "true" *) wire we1_rp = wen_p1_i && (waddr_p1_i != 5'd0);
      wire [XLEN-1:0] b0_rdata;
      wire [XLEN-1:0] b1_rdata;

      am_ram_dist #(
        .W        (XLEN),
        .ADDR_W   (5),
        .DEPTH    (32),
        .PIPE     (0),
        .FWD_WRITE(0),
        .INIT_ZERO(1)
      ) u_bank0 (
        .clk  (clk_i),
        .rst_n(rst_ni),
        .we   (we0_rp),
        .waddr(waddr_p0_i),
        .wdata(wdata_p0_i),
        .re   (1'b1),
        .raddr(raddr_vec[rp]),
        .rdata(b0_rdata)
      );

      am_ram_dist #(
        .W        (XLEN),
        .ADDR_W   (5),
        .DEPTH    (32),
        .PIPE     (0),
        .FWD_WRITE(0),
        .INIT_ZERO(1)
      ) u_bank1 (
        .clk  (clk_i),
        .rst_n(rst_ni),
        .we   (we1_rp),
        .waddr(waddr_p1_i),
        .wdata(wdata_p1_i),
        .re   (1'b1),
        .raddr(raddr_vec[rp]),
        .rdata(b1_rdata)
      );

      (* max_fanout = 16 *) wire lvt_sel = lvt_q[raddr_vec[rp]];
      (* max_fanout = 16 *) wire is_x0   = (raddr_vec[rp] == 5'd0);
      assign rdata_out[rp] = is_x0 ? {XLEN{1'b0}} : (lvt_sel ? b1_rdata : b0_rdata);
    end
  endgenerate

  assign rdata_s0_rs1_o = rdata_out[0];
  assign rdata_s0_rs2_o = rdata_out[1];
  assign rdata_s1_rs1_o = rdata_out[2];
  assign rdata_s1_rs2_o = rdata_out[3];

endmodule
