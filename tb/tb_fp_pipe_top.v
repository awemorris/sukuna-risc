`timescale 1ns / 1ps
`default_nettype none

// ============================================================================
// Test wrapper of the pipelined floating-point unit: the length decoder of
// each hart in front of sukuna_fp_pipe, with a tag wide enough to number every
// instruction.
// ============================================================================

`include "sukuna_defines.vh"

module tb_fp_pipe_top (
  input  wire         clk_i,
  input  wire         rst_ni,

  input  wire [1:0]   req_valid_i,
  output wire [1:0]   req_ready_o,
  input  wire [1:0]   req_block_i,
  output wire [15:0]  len_o,
  input  wire [9:0]   req_rd_i,
  input  wire [63:0]  req_tag_i,
  input  wire [13:0]  req_funct7_i,
  input  wire [5:0]   req_funct3_i,
  input  wire [9:0]   req_rs2_i,
  input  wire [127:0] req_fpr1_i,
  input  wire [127:0] req_fpr2_i,
  input  wire [127:0] req_fpr3_i,
  input  wire [127:0] req_gpr1_i,

  output wire [1:0]   resp_valid_o,
  output wire [63:0]  resp_data_o,
  output wire [4:0]   resp_fflags_o,
  output wire [4:0]   resp_rd_o,
  output wire [31:0]  resp_tag_o,
  output wire         resp_wfpr_o,
  output wire         resp_wgpr_o,
  output wire [1:0]   next_valid_o,
  output wire [4:0]   next_rd_o,
  output wire         next_wfpr_o,
  output wire [11:0]  fpr_slot_o,
  output wire         div_busy_o
);

  genvar h;
  generate
    for (h = 0; h < 2; h = h + 1) begin : g_len
      sukuna_fp_len u_len (
        .funct7_i (req_funct7_i[h*7 +: 7]),
        .len_o    (len_o[h*8 +: 8])
      );
    end
  endgenerate

  sukuna_fp_pipe #(
    .NUM_HARTS(2),
    .TAG_W    (32)
  ) u_pipe (
    .clk_i         (clk_i),
    .rst_ni        (rst_ni),
    .req_valid_i   (req_valid_i),
    .req_ready_o   (req_ready_o),
    .req_block_i   (req_block_i),
    .req_len_i     (len_o),
    .req_rd_i      (req_rd_i),
    .req_tag_i     (req_tag_i),
    .req_funct7_i  (req_funct7_i),
    .req_funct3_i  (req_funct3_i),
    .req_rs2_i     (req_rs2_i),
    .req_fpr1_i    (req_fpr1_i),
    .req_fpr2_i    (req_fpr2_i),
    .req_fpr3_i    (req_fpr3_i),
    .req_gpr1_i    (req_gpr1_i),
    .resp_valid_o  (resp_valid_o),
    .resp_data_o   (resp_data_o),
    .resp_fflags_o (resp_fflags_o),
    .resp_rd_o     (resp_rd_o),
    .resp_tag_o    (resp_tag_o),
    .resp_wfpr_o   (resp_wfpr_o),
    .resp_wgpr_o   (resp_wgpr_o),
    .next_valid_o  (next_valid_o),
    .next_rd_o     (next_rd_o),
    .next_wfpr_o   (next_wfpr_o),
    .fpr_slot_o    (fpr_slot_o),
    .div_busy_o    (div_busy_o)
  );

endmodule

`default_nettype wire
