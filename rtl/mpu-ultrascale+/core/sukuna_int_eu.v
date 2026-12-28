// ============================================================================
// Sukuna-RISC: Dedicated Integer Execution Unit (INT-EU) (Verilog 2005)
// Complies with design-rule.md
// ============================================================================
// Features:
//   - Resource sharing:
//     * Single am_addsub for ADD, SUB, SLT, SLTU, Branch Compares
//     * Single am_shift for SLL, SRL, SRA (both 64-bit and 32-bit Word shifts)
//     * Single am_mul (parameterizable LAT) for all MUL instructions
//     * Single am_div_signed for DIV, REM
//   - 32-bit Word operations (RV64I OP-32/OP-IMM-32): 64-bit sign-extension
//   - Multi-cycle busy generation for Hazard Unit backpressure (stall_o)
// ============================================================================

`include "sukuna_defines.vh"

module sukuna_int_eu #(
  parameter XLEN    = `XLEN,
  parameter MUL_LAT = 4
)(
  input  wire            clk_i,
  input  wire            rst_ni,
  input  wire            flush_i,
  input  wire            stall_i,

  input  wire            valid_i,
  input  wire [4:0]      alu_op_i,
  input  wire            is_sub_i,
  input  wire            is_word_i,
  input  wire [XLEN-1:0] src1_i,        // add / sub / compare / logic operands
  input  wire [XLEN-1:0] src2_i,
  input  wire [XLEN-1:0] src1_b_i,      // shift / divide operand
  input  wire [XLEN-1:0] src2_b_i,      // multiply / divide operand
  input  wire [XLEN-1:0] src1_mul_i,    // dedicated multiplier rs1 operand
  input  wire [3:0]      src1_mul_b31_i,// replicated rs1[31] for word multiply sign extension
  input  wire [3:0]      src2_mul_b31_i,// replicated rs2[31] for word multiply sign extension
  input  wire            src1_sh_b31_i, // shifter sign-extension bit (src1_b_i[31])
  input  wire [2:0]      src2_sh_lo_i,  // shifter fine amount (src2_b_i[2:0])
  input  wire [23:0]     src2_sh_hi_i,  // eight copies of effective coarse amount {!is_word && src2_b[5], src2_b[4:3]}
  input  wire [4:0]      rd_i,

  // Unified Lane-0 external writeback injection (CSR / JAL / Shared FPU -> single result_o FF)
  input  wire            ext_wb_valid_i,
  input  wire            ext_wb_stat_i,
  input  wire            fp_in_ex_i,
  input  wire            addsub_lo_stat_i,
  input  wire            addsub_hi_stat_i,
  input  wire            addw_hi_stat_i,
  input  wire [4:0]      ext_wb_rd_i,
  input  wire [XLEN-1:0] ext_wb_data_i,

  // Multi-cycle stall request to EX stage / Hazard Unit
  output wire            busy_o,

  // Result outputs
  output reg             valid_o,   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  output reg  [4:0]      rd_o,      /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  output wire [4:0]      rd_next_o, // value rd_o takes when stall_i is 0
  output reg  [XLEN-1:0] result_o,  /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  // Combinational result for zero-cycle EX bypass to ID3
  output wire            comb_valid_o,
  output wire [4:0]      comb_rd_o,
  output wire [XLEN-1:0] comb_result_o,

  // Comparison flags for branch resolution
  output wire            cmp_eq_o,
  output wire            cmp_lt_o,
  output wire            cmp_ltu_o
);

  // --------------------------------------------------------------------------
  // 1. Unified Shared Adder/Subtractor (ADD, SUB, SLT, SLTU, Branch Compares)
  // --------------------------------------------------------------------------
  wire is_sub = is_sub_i;

  wire [XLEN-1:0] addsub_res;
  wire            addsub_cb;

  am_addsub #(
    .W      (XLEN),
    .USE_DSP(0)
  ) u_shared_addsub (
    .a  (src1_i),
    .b  (src2_i),
    .sub(is_sub),
    .s  (addsub_res),
    .co (addsub_cb)
  );

  // Signed & unsigned comparison evaluation
  wire sign1 = src1_i[XLEN-1];
  wire sign2 = src2_i[XLEN-1];
  wire sltu_val = ~addsub_cb; // No carry = borrow in subtraction
  wire slt_val  = (sign1 != sign2) ? sign1 : sltu_val;

  assign cmp_eq_o  = (src1_i == src2_i);
  assign cmp_lt_o  = slt_val;
  assign cmp_ltu_o = sltu_val;

  // --------------------------------------------------------------------------
  // 2. Two-Stage Split Barrel Shifter (SLL, SRL, SRA)
  //    Stage 1 (Cycle 1): Coarse byte shift amt[5:3] (0..56 by 8) -> sh_mid_q
  //    Stage 2 (Cycle 2): Fine bit shift amt[2:0] (0..7)
  // --------------------------------------------------------------------------
  wire is_shift_op  = (alu_op_i == `ALU_SLL) || (alu_op_i == `ALU_SRL) || (alu_op_i == `ALU_SRA);
  wire shift_left   = (alu_op_i == `ALU_SLL);
  wire shift_arith  = (alu_op_i == `ALU_SRA);
  wire sh_fill_en_w = shift_arith &&  is_word_i;
  wire sh_fill_en_d = shift_arith && !is_word_i;

  // Independent fill bit per 8-bit byte slice; amt[5] is pre-gated with !is_word_i
  wire [7:0] sh_fill_s1_g;
  wire [7:0] sh_amt5_g = {
    src2_sh_hi_i[23], src2_sh_hi_i[20], src2_sh_hi_i[17], src2_sh_hi_i[14],
    src2_sh_hi_i[11], src2_sh_hi_i[8],  src2_sh_hi_i[5],  src2_sh_hi_i[2]
  };
  genvar sg;
  generate
    for (sg = 0; sg < 8; sg = sg + 1) begin : gen_sh_ctrl
      sukuna_int_sh_fill_lut u_sh_fill (
        .en_w_i(sh_fill_en_w),
        .en_d_i(sh_fill_en_d),
        .b31_i (src1_sh_b31_i),
        .b63_i (src1_b_i[XLEN-1]),
        .y_o   (sh_fill_s1_g[sg])
      );
    end
  endgenerate

  // Eight 8-bit coarse shifter byte slices, each with its own fill bit and amt[5:3] copy
  wire [1:0] sh_a34 [0:7];
  assign sh_a34[0] = src2_sh_hi_i[1:0];
  assign sh_a34[1] = src2_sh_hi_i[4:3];
  assign sh_a34[2] = src2_sh_hi_i[7:6];
  assign sh_a34[3] = src2_sh_hi_i[10:9];
  assign sh_a34[4] = src2_sh_hi_i[13:12];
  assign sh_a34[5] = src2_sh_hi_i[16:15];
  assign sh_a34[6] = src2_sh_hi_i[19:18];
  assign sh_a34[7] = src2_sh_hi_i[22:21];

  reg [7:0] sh_l_lo_0, sh_l_lo_1, sh_l_lo_2, sh_l_lo_3, sh_l_lo_4, sh_l_lo_5, sh_l_lo_6, sh_l_lo_7;
  reg [7:0] sh_l_hi_4, sh_l_hi_5, sh_l_hi_6, sh_l_hi_7;
  reg [7:0] sh_r_lo_0, sh_r_lo_1, sh_r_lo_2, sh_r_lo_3, sh_r_lo_4, sh_r_lo_5, sh_r_lo_6, sh_r_lo_7;
  reg [7:0] sh_r_hi_0, sh_r_hi_1, sh_r_hi_2, sh_r_hi_3;

  always @(*) begin
    case (sh_a34[0])
      2'd0: begin sh_l_lo_0 = src1_b_i[7:0];   sh_r_lo_0 = src1_b_i[7:0];   sh_r_hi_0 = src1_b_i[39:32];          end
      2'd1: begin sh_l_lo_0 = 8'd0;            sh_r_lo_0 = src1_b_i[15:8];  sh_r_hi_0 = src1_b_i[47:40];          end
      2'd2: begin sh_l_lo_0 = 8'd0;            sh_r_lo_0 = src1_b_i[23:16]; sh_r_hi_0 = src1_b_i[55:48];          end
      2'd3: begin sh_l_lo_0 = 8'd0;            sh_r_lo_0 = src1_b_i[31:24]; sh_r_hi_0 = src1_b_i[63:56];          end
    endcase
    case (sh_a34[1])
      2'd0: begin sh_l_lo_1 = src1_b_i[15:8];  sh_r_lo_1 = src1_b_i[15:8];  sh_r_hi_1 = src1_b_i[47:40];          end
      2'd1: begin sh_l_lo_1 = src1_b_i[7:0];   sh_r_lo_1 = src1_b_i[23:16]; sh_r_hi_1 = src1_b_i[55:48];          end
      2'd2: begin sh_l_lo_1 = 8'd0;            sh_r_lo_1 = src1_b_i[31:24]; sh_r_hi_1 = src1_b_i[63:56];          end
      2'd3: begin sh_l_lo_1 = 8'd0;            sh_r_lo_1 = src1_b_i[39:32]; sh_r_hi_1 = {8{sh_fill_s1_g[1]}};     end
    endcase
    case (sh_a34[2])
      2'd0: begin sh_l_lo_2 = src1_b_i[23:16]; sh_r_lo_2 = src1_b_i[23:16]; sh_r_hi_2 = src1_b_i[55:48];          end
      2'd1: begin sh_l_lo_2 = src1_b_i[15:8];  sh_r_lo_2 = src1_b_i[31:24]; sh_r_hi_2 = src1_b_i[63:56];          end
      2'd2: begin sh_l_lo_2 = src1_b_i[7:0];   sh_r_lo_2 = src1_b_i[39:32]; sh_r_hi_2 = {8{sh_fill_s1_g[2]}};     end
      2'd3: begin sh_l_lo_2 = 8'd0;            sh_r_lo_2 = src1_b_i[47:40]; sh_r_hi_2 = {8{sh_fill_s1_g[2]}};     end
    endcase
    case (sh_a34[3])
      2'd0: begin sh_l_lo_3 = src1_b_i[31:24]; sh_r_lo_3 = src1_b_i[31:24]; sh_r_hi_3 = src1_b_i[63:56];          end
      2'd1: begin sh_l_lo_3 = src1_b_i[23:16]; sh_r_lo_3 = src1_b_i[39:32]; sh_r_hi_3 = {8{sh_fill_s1_g[3]}};     end
      2'd2: begin sh_l_lo_3 = src1_b_i[15:8];  sh_r_lo_3 = src1_b_i[47:40]; sh_r_hi_3 = {8{sh_fill_s1_g[3]}};     end
      2'd3: begin sh_l_lo_3 = src1_b_i[7:0];   sh_r_lo_3 = src1_b_i[55:48]; sh_r_hi_3 = {8{sh_fill_s1_g[3]}};     end
    endcase
    case (sh_a34[4])
      2'd0: begin sh_l_lo_4 = src1_b_i[39:32]; sh_l_hi_4 = src1_b_i[7:0];   sh_r_lo_4 = src1_b_i[39:32];          end
      2'd1: begin sh_l_lo_4 = src1_b_i[31:24]; sh_l_hi_4 = 8'd0;            sh_r_lo_4 = src1_b_i[47:40];          end
      2'd2: begin sh_l_lo_4 = src1_b_i[23:16]; sh_l_hi_4 = 8'd0;            sh_r_lo_4 = src1_b_i[55:48];          end
      2'd3: begin sh_l_lo_4 = src1_b_i[15:8];  sh_l_hi_4 = 8'd0;            sh_r_lo_4 = src1_b_i[63:56];          end
    endcase
    case (sh_a34[5])
      2'd0: begin sh_l_lo_5 = src1_b_i[47:40]; sh_l_hi_5 = src1_b_i[15:8];  sh_r_lo_5 = src1_b_i[47:40];          end
      2'd1: begin sh_l_lo_5 = src1_b_i[39:32]; sh_l_hi_5 = src1_b_i[7:0];   sh_r_lo_5 = src1_b_i[55:48];          end
      2'd2: begin sh_l_lo_5 = src1_b_i[31:24]; sh_l_hi_5 = 8'd0;            sh_r_lo_5 = src1_b_i[63:56];          end
      2'd3: begin sh_l_lo_5 = src1_b_i[23:16]; sh_l_hi_5 = 8'd0;            sh_r_lo_5 = {8{sh_fill_s1_g[5]}};     end
    endcase
    case (sh_a34[6])
      2'd0: begin sh_l_lo_6 = src1_b_i[55:48]; sh_l_hi_6 = src1_b_i[23:16]; sh_r_lo_6 = src1_b_i[55:48];          end
      2'd1: begin sh_l_lo_6 = src1_b_i[47:40]; sh_l_hi_6 = src1_b_i[15:8];  sh_r_lo_6 = src1_b_i[63:56];          end
      2'd2: begin sh_l_lo_6 = src1_b_i[39:32]; sh_l_hi_6 = src1_b_i[7:0];   sh_r_lo_6 = {8{sh_fill_s1_g[6]}};     end
      2'd3: begin sh_l_lo_6 = src1_b_i[31:24]; sh_l_hi_6 = 8'd0;            sh_r_lo_6 = {8{sh_fill_s1_g[6]}};     end
    endcase
    case (sh_a34[7])
      2'd0: begin sh_l_lo_7 = src1_b_i[63:56]; sh_l_hi_7 = src1_b_i[31:24]; sh_r_lo_7 = src1_b_i[63:56];          end
      2'd1: begin sh_l_lo_7 = src1_b_i[55:48]; sh_l_hi_7 = src1_b_i[23:16]; sh_r_lo_7 = {8{sh_fill_s1_g[7]}};     end
      2'd2: begin sh_l_lo_7 = src1_b_i[47:40]; sh_l_hi_7 = src1_b_i[15:8];  sh_r_lo_7 = {8{sh_fill_s1_g[7]}};     end
      2'd3: begin sh_l_lo_7 = src1_b_i[39:32]; sh_l_hi_7 = src1_b_i[7:0];   sh_r_lo_7 = {8{sh_fill_s1_g[7]}};     end
    endcase
  end

  wire [7:0] sh_r_lo_w1 = (is_word_i && (sh_a34[1] == 2'd3)) ? {8{sh_fill_s1_g[1]}} : sh_r_lo_1;
  wire [7:0] sh_r_lo_w2 = (is_word_i &&  sh_a34[2][1])       ? {8{sh_fill_s1_g[2]}} : sh_r_lo_2;
  wire [7:0] sh_r_lo_w3 = (is_word_i && (sh_a34[3] != 2'd0)) ? {8{sh_fill_s1_g[3]}} : sh_r_lo_3;
  wire [7:0] sh_l_lo_w4 = (is_word_i && (sh_a34[4] == 2'd0)) ? 8'd0                 : sh_l_lo_4;
  wire [7:0] sh_l_lo_w5 = (is_word_i && !sh_a34[5][1])       ? 8'd0                 : sh_l_lo_5;
  wire [7:0] sh_l_lo_w6 = (is_word_i && (sh_a34[6] != 2'd3)) ? 8'd0                 : sh_l_lo_6;
  wire [7:0] sh_l_lo_w7 =  is_word_i                         ? 8'd0                 : sh_l_lo_7;
  wire [7:0] sh_r_lo_w4 =  is_word_i                         ? {8{sh_fill_s1_g[4]}} : sh_r_lo_4;
  wire [7:0] sh_r_lo_w5 =  is_word_i                         ? {8{sh_fill_s1_g[5]}} : sh_r_lo_5;
  wire [7:0] sh_r_lo_w6 =  is_word_i                         ? {8{sh_fill_s1_g[6]}} : sh_r_lo_6;
  wire [7:0] sh_r_lo_w7 =  is_word_i                         ? {8{sh_fill_s1_g[7]}} : sh_r_lo_7;

  wire [XLEN-1:0] sh_coarse_s1 = {
    shift_left ? (sh_amt5_g[7] ? sh_l_hi_7 : sh_l_lo_w7) : (sh_amt5_g[7] ? {8{sh_fill_s1_g[7]}} : sh_r_lo_w7),
    shift_left ? (sh_amt5_g[6] ? sh_l_hi_6 : sh_l_lo_w6) : (sh_amt5_g[6] ? {8{sh_fill_s1_g[6]}} : sh_r_lo_w6),
    shift_left ? (sh_amt5_g[5] ? sh_l_hi_5 : sh_l_lo_w5) : (sh_amt5_g[5] ? {8{sh_fill_s1_g[5]}} : sh_r_lo_w5),
    shift_left ? (sh_amt5_g[4] ? sh_l_hi_4 : sh_l_lo_w4) : (sh_amt5_g[4] ? {8{sh_fill_s1_g[4]}} : sh_r_lo_w4),
    shift_left ? (sh_amt5_g[3] ? 8'd0      : sh_l_lo_3)  : (sh_amt5_g[3] ? sh_r_hi_3            : sh_r_lo_w3),
    shift_left ? (sh_amt5_g[2] ? 8'd0      : sh_l_lo_2)  : (sh_amt5_g[2] ? sh_r_hi_2            : sh_r_lo_w2),
    shift_left ? (sh_amt5_g[1] ? 8'd0      : sh_l_lo_1)  : (sh_amt5_g[1] ? sh_r_hi_1            : sh_r_lo_w1),
    shift_left ? (sh_amt5_g[0] ? 8'd0      : sh_l_lo_0)  : (sh_amt5_g[0] ? sh_r_hi_0            : sh_r_lo_0)
  };

  reg                        sh_busy_q;
  (* max_fanout = 16 *) reg  sh_left_q;
  reg                        sh_arith_q;
  (* max_fanout = 16 *) reg  sh_word_q;
  reg [4:0]                  sh_rd_q;
  (* max_fanout = 16 *) reg [2:0] sh_amt_lo_q;
  reg [XLEN-1:0]             sh_mid_q;

  wire sh_fill_s2 = sh_arith_q ? sh_mid_q[XLEN-1] : 1'b0;
  reg [XLEN-1:0] shift_res;
  always @(*) begin
    if (sh_left_q) begin
      case (sh_amt_lo_q)
        3'd0: shift_res = sh_mid_q;
        3'd1: shift_res = {sh_mid_q[62:0], 1'd0};
        3'd2: shift_res = {sh_mid_q[61:0], 2'd0};
        3'd3: shift_res = {sh_mid_q[60:0], 3'd0};
        3'd4: shift_res = {sh_mid_q[59:0], 4'd0};
        3'd5: shift_res = {sh_mid_q[58:0], 5'd0};
        3'd6: shift_res = {sh_mid_q[57:0], 6'd0};
        3'd7: shift_res = {sh_mid_q[56:0], 7'd0};
      endcase
    end else begin
      case (sh_amt_lo_q)
        3'd0: shift_res = sh_mid_q;
        3'd1: shift_res = {{1{sh_fill_s2}}, sh_mid_q[63:1]};
        3'd2: shift_res = {{2{sh_fill_s2}}, sh_mid_q[63:2]};
        3'd3: shift_res = {{3{sh_fill_s2}}, sh_mid_q[63:3]};
        3'd4: shift_res = {{4{sh_fill_s2}}, sh_mid_q[63:4]};
        3'd5: shift_res = {{5{sh_fill_s2}}, sh_mid_q[63:5]};
        3'd6: shift_res = {{6{sh_fill_s2}}, sh_mid_q[63:6]};
        3'd7: shift_res = {{7{sh_fill_s2}}, sh_mid_q[63:7]};
      endcase
    end
  end

  // --------------------------------------------------------------------------
  // 3. Unified Shared Multiplier (4x 33x33 DSP tiles + 1-stage sum @ 400 MHz)
  //    Uses 16 DSP48E2 (identical to 65x65) with 4-term tile sums instead of 16!
  // --------------------------------------------------------------------------
  wire is_mul_any = (alu_op_i == `ALU_MUL) ||
                    (alu_op_i == `ALU_MULH) ||
                    (alu_op_i == `ALU_MULHSU) ||
                    (alu_op_i == `ALU_MULHU);
  wire [127:0] mul_full_prod;

  wire mul_a_signed = (alu_op_i != `ALU_MULHU);
  wire mul_b_signed = (alu_op_i == `ALU_MUL) || (alu_op_i == `ALU_MULH);

  wire [32:0] mul_a_hi33 = {
    mul_a_signed ? (is_word_i ? {9{src1_mul_b31_i[3]}} : {src1_mul_i[XLEN-1], src1_mul_i[63:56]}) : (is_word_i ? 9'd0 : {1'b0, src1_mul_i[63:56]}),
    mul_a_signed ? (is_word_i ? {8{src1_mul_b31_i[2]}} : src1_mul_i[55:48])                       : (is_word_i ? 8'd0 : src1_mul_i[55:48]),
    mul_a_signed ? (is_word_i ? {8{src1_mul_b31_i[1]}} : src1_mul_i[47:40])                       : (is_word_i ? 8'd0 : src1_mul_i[47:40]),
    mul_a_signed ? (is_word_i ? {8{src1_mul_b31_i[0]}} : src1_mul_i[39:32])                       : (is_word_i ? 8'd0 : src1_mul_i[39:32])
  };
  wire [32:0] mul_b_hi33 = {
    mul_b_signed ? (is_word_i ? {9{src2_mul_b31_i[3]}} : {src2_b_i[XLEN-1], src2_b_i[63:56]}) : (is_word_i ? 9'd0 : {1'b0, src2_b_i[63:56]}),
    mul_b_signed ? (is_word_i ? {8{src2_mul_b31_i[2]}} : src2_b_i[55:48])                     : (is_word_i ? 8'd0 : src2_b_i[55:48]),
    mul_b_signed ? (is_word_i ? {8{src2_mul_b31_i[1]}} : src2_b_i[47:40])                     : (is_word_i ? 8'd0 : src2_b_i[47:40]),
    mul_b_signed ? (is_word_i ? {8{src2_mul_b31_i[0]}} : src2_b_i[39:32])                     : (is_word_i ? 8'd0 : src2_b_i[39:32])
  };
  wire [64:0] mul_a = {mul_a_hi33, src1_mul_i[31:0]};
  wire [64:0] mul_b = {mul_b_hi33, src2_b_i[31:0]};

  generate
    if (MUL_LAT >= 5) begin : gen_mul_split5
      wire [32:0] mul_a_lo = {1'b0, mul_a[31:0]};
      wire [32:0] mul_a_hi = mul_a[64:32];
      wire [32:0] mul_b_lo = {1'b0, mul_b[31:0]};
      wire [32:0] mul_b_hi = mul_b[64:32];

      wire [65:0] p_ll, p_lh, p_hl, p_hh;

      am_mul #(.AW(33), .BW(33), .SIGNED(1), .LAT(MUL_LAT - 2)) u_mul_ll (
        .clk(clk_i), .en(1'b1), .a(mul_a_lo), .b(mul_b_lo), .p(p_ll)
      );
      am_mul #(.AW(33), .BW(33), .SIGNED(1), .LAT(MUL_LAT - 2)) u_mul_lh (
        .clk(clk_i), .en(1'b1), .a(mul_a_lo), .b(mul_b_hi), .p(p_lh)
      );
      am_mul #(.AW(33), .BW(33), .SIGNED(1), .LAT(MUL_LAT - 2)) u_mul_hl (
        .clk(clk_i), .en(1'b1), .a(mul_a_hi), .b(mul_b_lo), .p(p_hl)
      );
      am_mul #(.AW(33), .BW(33), .SIGNED(1), .LAT(MUL_LAT - 2)) u_mul_hh (
        .clk(clk_i), .en(1'b1), .a(mul_a_hi), .b(mul_b_hi), .p(p_hh)
      );

      // Stage N-2: mid partial-product sum + capture lo/hi
      reg [66:0]  mul_mid_q;
      reg [127:0] mul_hilo_q;

      // Stage N-1: 48+48 carry-select partial sums registered before final mux
      wire [95:0] mul_a96 = mul_hilo_q[127:32];
      wire [95:0] mul_b96 = {{29{mul_mid_q[66]}}, mul_mid_q};
      reg [48:0]  mul_lo49_q;
      reg [47:0]  mul_hi48_c0_q;
      reg [47:0]  mul_hi48_c1_q;
      reg [31:0]  mul_lo32_q;

      always @(posedge clk_i) begin
        mul_mid_q     <= {p_lh[65], p_lh} + {p_hl[65], p_hl};
        mul_hilo_q    <= {p_hh[63:0], p_ll[63:0]};
        mul_lo49_q    <= {1'b0, mul_a96[47:0]} + {1'b0, mul_b96[47:0]};
        mul_hi48_c0_q <= mul_a96[95:48] + mul_b96[95:48];
        mul_hi48_c1_q <= mul_a96[95:48] + mul_b96[95:48] + 48'd1;
        mul_lo32_q    <= mul_hilo_q[31:0];
      end

      wire [95:0] mul_hi96 = {mul_lo49_q[48] ? mul_hi48_c1_q : mul_hi48_c0_q, mul_lo49_q[47:0]};
      assign mul_full_prod = {mul_hi96, mul_lo32_q};
      wire _unused_p = &{1'b0, p_ll[65:64], p_hh[65:64], 1'b0};
    end else if (MUL_LAT >= 4) begin : gen_mul_split
      wire [32:0] mul_a_lo = {1'b0, mul_a[31:0]};
      wire [32:0] mul_a_hi = mul_a[64:32];
      wire [32:0] mul_b_lo = {1'b0, mul_b[31:0]};
      wire [32:0] mul_b_hi = mul_b[64:32];

      wire [65:0] p_ll, p_lh, p_hl, p_hh;

      // Free-running DSP pipeline (stall_i==0 whenever mul_busy_q==1 -> removes load_hazard from all 16 DSP CEs!)
      am_mul #(.AW(33), .BW(33), .SIGNED(1), .LAT(MUL_LAT - 1)) u_mul_ll (
        .clk(clk_i), .en(1'b1), .a(mul_a_lo), .b(mul_b_lo), .p(p_ll)
      );
      am_mul #(.AW(33), .BW(33), .SIGNED(1), .LAT(MUL_LAT - 1)) u_mul_lh (
        .clk(clk_i), .en(1'b1), .a(mul_a_lo), .b(mul_b_hi), .p(p_lh)
      );
      am_mul #(.AW(33), .BW(33), .SIGNED(1), .LAT(MUL_LAT - 1)) u_mul_hl (
        .clk(clk_i), .en(1'b1), .a(mul_a_hi), .b(mul_b_lo), .p(p_hl)
      );
      am_mul #(.AW(33), .BW(33), .SIGNED(1), .LAT(MUL_LAT - 1)) u_mul_hh (
        .clk(clk_i), .en(1'b1), .a(mul_a_hi), .b(mul_b_hi), .p(p_hh)
      );

      reg [66:0]  mul_mid_q;
      reg [127:0] mul_hilo_q;

      always @(posedge clk_i) begin
        mul_mid_q  <= {p_lh[65], p_lh} + {p_hl[65], p_hl};
        mul_hilo_q <= {p_hh[63:0], p_ll[63:0]};
      end

      // Split 96-bit sum into 48+48 carry-select to halve CARRY8 chain depth
      wire [95:0] mul_a96     = mul_hilo_q[127:32];
      wire [95:0] mul_b96     = {{29{mul_mid_q[66]}}, mul_mid_q};
      wire [48:0] mul_lo49    = {1'b0, mul_a96[47:0]} + {1'b0, mul_b96[47:0]};
      wire [47:0] mul_hi48_c0 = mul_a96[95:48] + mul_b96[95:48];
      wire [47:0] mul_hi48_c1 = mul_a96[95:48] + mul_b96[95:48] + 48'd1;
      wire [95:0] mul_hi96    = {mul_lo49[48] ? mul_hi48_c1 : mul_hi48_c0, mul_lo49[47:0]};
      assign mul_full_prod = {mul_hi96, mul_hilo_q[31:0]};
      wire _unused_p = &{1'b0, p_ll[65:64], p_hh[65:64], 1'b0};
    end else begin : gen_mul_mono
      wire [129:0] mul_raw_130;
      am_mul #(
        .AW    (65),
        .BW    (65),
        .SIGNED(1),
        .LAT   (MUL_LAT)
      ) u_shared_mul (
        .clk(clk_i),
        .en (!stall_i),
        .a  (mul_a),
        .b  (mul_b),
        .p  (mul_raw_130)
      );
      assign mul_full_prod = mul_raw_130[127:0];
      wire _unused_p = &{1'b0, mul_raw_130[129:128], 1'b0};
    end
  endgenerate

  // Multiplier pipeline tracking registers
  reg [MUL_LAT:0] mul_pipe_vld_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [4:0]       mul_rd_q;       /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg             mul_busy_q;     /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg             mul_word_q;     /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg             mul_high_q;     /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg             div_busy_q;     /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  wire accept_new = valid_i && !mul_busy_q && !div_busy_q && !sh_busy_q;

  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      sh_busy_q   <= 1'b0;
      sh_left_q   <= 1'b0;
      sh_arith_q  <= 1'b0;
      sh_word_q   <= 1'b0;
      sh_rd_q     <= 5'd0;
      sh_amt_lo_q <= 3'd0;
      sh_mid_q    <= {XLEN{1'b0}};
    end else begin
      // Decouple 75-bit shifter Stage-1 capture CE from flush_i / stall_i
      if (!sh_busy_q) begin
        sh_left_q   <= shift_left;
        sh_arith_q  <= shift_arith;
        sh_word_q   <= is_word_i;
        sh_rd_q     <= rd_i;
        sh_amt_lo_q <= src2_sh_lo_i;
        sh_mid_q    <= sh_coarse_s1;
      end
      if (flush_i) begin
        sh_busy_q <= 1'b0;
      end else if (!stall_i) begin
        if (accept_new && is_shift_op) begin
          sh_busy_q <= 1'b1;
        end else if (sh_busy_q) begin
          sh_busy_q <= 1'b0;
        end
      end
    end
  end

  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      mul_pipe_vld_q <= {(MUL_LAT+1){1'b0}};
      mul_rd_q       <= 5'd0;
      mul_busy_q     <= 1'b0;
      mul_word_q     <= 1'b0;
      mul_high_q     <= 1'b0;
    end else if (flush_i) begin
      mul_pipe_vld_q <= {(MUL_LAT+1){1'b0}};
      mul_busy_q     <= 1'b0;
    end else if (!stall_i) begin
      mul_pipe_vld_q <= {mul_pipe_vld_q[MUL_LAT-1:0], (accept_new && is_mul_any)};
      if (!mul_busy_q) begin
        mul_word_q <= is_word_i;
        mul_high_q <= (alu_op_i == `ALU_MULH) || (alu_op_i == `ALU_MULHSU) || (alu_op_i == `ALU_MULHU);
        mul_rd_q   <= rd_i;
      end
      if (accept_new && is_mul_any && (MUL_LAT > 1)) begin
        mul_busy_q <= 1'b1;
      end else if (mul_pipe_vld_q[MUL_LAT-1]) begin
        mul_busy_q <= 1'b0;
      end
    end
  end

  // --------------------------------------------------------------------------
  // 4. Unified Shared Divider (DIV, REM, DIVU, REMU)
  // --------------------------------------------------------------------------
  wire is_div_signed = (alu_op_i == `ALU_DIV)  || (alu_op_i == `ALU_REM);
  wire is_rem_op     = (alu_op_i == `ALU_REM)  || (alu_op_i == `ALU_REMU);
  wire is_div_op     = (alu_op_i == `ALU_DIV)  || (alu_op_i == `ALU_REM) ||
                       (alu_op_i == `ALU_DIVU) || (alu_op_i == `ALU_REMU);
  wire div_start = accept_new && is_div_op && !stall_i;
  wire div_busy;
  wire div_done;
  wire [XLEN-1:0] div_quotient;
  wire [XLEN-1:0] div_remainder;
  reg  div_is_rem_q;  /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg  div_word_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [4:0] div_rd_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  wire [XLEN-1:0] div_src1 = is_word_i ? (is_div_signed ? {{32{src1_b_i[31]}}, src1_b_i[31:0]} : {{32{1'b0}}, src1_b_i[31:0]}) : src1_b_i;
  wire [XLEN-1:0] div_src2 = is_word_i ? (is_div_signed ? {{32{src2_b_i[31]}}, src2_b_i[31:0]} : {{32{1'b0}}, src2_b_i[31:0]}) : src2_b_i;

  // 1-cycle input pipeline register + registered flush to am_div_signed (breaks WB->flush->rem_reg/CE!)
  reg            div_start_q;
  reg            div_flush_q;
  reg            div_signed_q;
  reg [XLEN-1:0] div_a_q;
  reg [XLEN-1:0] div_b_q;

  am_div_signed #(
    .W(XLEN)
  ) u_shared_div (
    .clk        (clk_i),
    .rst_n      (rst_ni),
    .flush      (div_flush_q),
    .start      (div_start_q),
    .signed_mode(div_signed_q),
    .a          (div_a_q),
    .b          (div_b_q),
    .busy       (div_busy),
    .done       (div_done),
    .q          (div_quotient),
    .r          (div_remainder),
    .div_by_zero()
  );

  wire div_done_eff = div_done && div_busy_q;

  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      div_busy_q   <= 1'b0;
      div_start_q  <= 1'b0;
      div_flush_q  <= 1'b0;
      div_signed_q <= 1'b0;
      div_a_q      <= {XLEN{1'b0}};
      div_b_q      <= {XLEN{1'b0}};
      div_is_rem_q <= 1'b0;
      div_word_q   <= 1'b0;
      div_rd_q     <= 5'd0;
    end else begin
      div_flush_q <= flush_i;
      // Decouple 129-bit divider operand CE from flush_i / stall_i / div_start
      if (!div_busy_q) begin
        div_signed_q <= is_div_signed;
        div_a_q      <= div_src1;
        div_b_q      <= div_src2;
        div_is_rem_q <= is_rem_op;
        div_word_q   <= is_word_i;
        div_rd_q     <= rd_i;
      end
      if (flush_i) begin
        div_busy_q   <= 1'b0;
        div_start_q  <= 1'b0;
      end else begin
        div_start_q <= div_start;
        if (div_start) begin
          div_busy_q <= 1'b1;
        end else if (div_done_eff) begin
          div_busy_q <= 1'b0;
        end
      end
    end
  end

  // Stall output to EX outer box
  assign busy_o = mul_busy_q || div_busy_q || sh_busy_q;

  // --------------------------------------------------------------------------
  // 5. Result Selection & Output Latching
  // --------------------------------------------------------------------------
  wire [XLEN-1:0] logic_and = src1_i & src2_i;
  wire [XLEN-1:0] logic_or  = src1_i | src2_i;
  wire [XLEN-1:0] logic_xor = src1_i ^ src2_i;

  wire is_slt_op = (alu_op_i == `ALU_SLT) || (alu_op_i == `ALU_SLTU);
  wire slt_bit0  = (alu_op_i == `ALU_SLT) ? slt_val : sltu_val;

  // Pre-mux non-addsub results (slow_wb vs logic/slt-zero) in parallel with 64-bit CARRY8
  // so addsub_res enters only a single final 2:1 mux before result_o/D.
  wire [XLEN-1:0] logic_res =
    (alu_op_i == `ALU_XOR) ? logic_xor :
    (alu_op_i == `ALU_OR)  ? logic_or  :
    (alu_op_i == `ALU_AND) ? logic_and :
                             {XLEN{1'b0}};
  wire is_logic_or_slt = (alu_op_i == `ALU_XOR) || (alu_op_i == `ALU_OR) ||
                         (alu_op_i == `ALU_AND) || is_slt_op;
  wire is_addsub_op    = !is_logic_or_slt;

  // RV64I 1-cycle word ops are strictly ADDW/ADDIW/SUBW -> sign bit is addsub_res[31] directly!
  (* max_fanout = 16 *) wire addw_sign = addsub_res[31];
  (* max_fanout = 16 *) wire sh_sign   = shift_res[31];

  wire [XLEN-1:0] alu_raw_no_slt = is_addsub_op ? addsub_res : logic_res;
  wire [XLEN-1:0] final_alu_res = {is_word_i ? {32{addw_sign}} : alu_raw_no_slt[XLEN-1:32],
                                   alu_raw_no_slt[31:1],
                                   is_slt_op ? slt_bit0 : alu_raw_no_slt[0]};
  wire [XLEN-1:0] sh_final_res  = sh_word_q ? {{32{sh_sign}}, shift_res[31:0]} : shift_res;
  wire [XLEN-1:0] div_res_raw   = div_is_rem_q ? div_remainder : div_quotient;
  wire [XLEN-1:0] div_final_res = div_word_q ? {{32{div_res_raw[31]}}, div_res_raw[31:0]} : div_res_raw;
  wire [XLEN-1:0] mul_raw_res   = mul_high_q ? mul_full_prod[127:64] : mul_full_prod[63:0];
  wire [XLEN-1:0] mul_final_res = mul_word_q ? {{32{mul_raw_res[31]}}, mul_raw_res[31:0]} : mul_raw_res;

  assign comb_valid_o  = valid_i && !is_mul_any && !is_div_op && !is_shift_op;
  assign comb_rd_o     = rd_i;
  assign comb_result_o = final_alu_res;

  wire mul_done_now = (MUL_LAT > 0) && mul_pipe_vld_q[MUL_LAT-1];
  wire alu_done_now = accept_new && !is_mul_any && !is_div_op && !is_shift_op;
  // Result-mux select split into dynamic EX flags and ID-registered static flags
  wire ext_wb_sel  = ext_wb_stat_i || fp_in_ex_i;
  wire dyn_slow_wb = sh_busy_q || div_done_eff || mul_done_now || fp_in_ex_i;
  (* max_fanout = 16 *) wire use_slow_wb = dyn_slow_wb || ext_wb_stat_i;

  // Priority: multi-cycle INT (sh/div/mul) > ext_wb (ext_wb_valid_i is always 0 while int_busy==1!)
  wire [XLEN-1:0] slow_wb_res =
    sh_busy_q    ? sh_final_res  :
    div_done_eff ? div_final_res :
    mul_done_now ? mul_final_res :
                   ext_wb_data_i;

  wire [XLEN-1:0] non_add_res = use_slow_wb ? slow_wb_res : logic_res;
  (* max_fanout = 16 *) wire use_addsub_hi = !dyn_slow_wb && addsub_hi_stat_i;
  (* max_fanout = 16 *) wire use_addw_hi   = !dyn_slow_wb && addw_hi_stat_i;
  (* max_fanout = 16 *) wire use_addsub_lo = !dyn_slow_wb && addsub_lo_stat_i;

  wire [4:0] next_rd =
    sh_busy_q    ? sh_rd_q  :
    div_done_eff ? div_rd_q :
    mul_done_now ? ((MUL_LAT > 1) ? mul_rd_q : rd_i) :
    ext_wb_sel   ? ext_wb_rd_i :
                   rd_i;

  wire res_wb_en = ext_wb_valid_i || (!stall_i && (sh_busy_q || div_done_eff || mul_done_now || alu_done_now));
  // Pure !stall_i CE for 69-bit result_o/rd_o (holds WB forwarding whenever stalled, 0 extra LUTs!)
  (* max_fanout = 16 *) wire res_data_en = !stall_i;

  assign rd_next_o = next_rd;

  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      valid_o  <= 1'b0;
      rd_o     <= 5'd0;
      result_o <= {XLEN{1'b0}};
    end else begin
      valid_o <= !flush_i && res_wb_en;
      if (res_data_en) begin
        rd_o                <= next_rd;
        result_o[XLEN-1:32] <= use_addsub_hi ? addsub_res[XLEN-1:32] :
                               use_addw_hi   ? {32{addw_sign}}       :
                                               non_add_res[XLEN-1:32];
        result_o[31:1]      <= use_addsub_lo ? addsub_res[31:1]      :
                                               non_add_res[31:1];
        result_o[0]         <= use_addsub_lo ? addsub_res[0]         :
                               (!use_slow_wb && is_slt_op) ? slt_bit0 :
                                               non_add_res[0];
      end
    end
  end

`ifndef SYNTHESIS
  wire orig_use_slow_wb   = sh_busy_q || div_done_eff || mul_done_now || ext_wb_sel;
  wire orig_use_addsub_hi = !orig_use_slow_wb && is_addsub_op && !is_word_i;
  wire orig_use_addw_hi   = !orig_use_slow_wb && is_addsub_op &&  is_word_i;
  wire orig_use_addsub_lo = !orig_use_slow_wb && is_addsub_op;

  wire [5:0]      orig_effective_shamt = is_word_i ? {1'b0, src2_b_i[4:0]} : src2_b_i[5:0];
  wire [XLEN-1:0] orig_shift_operand   = is_word_i ?
                                         ((alu_op_i == `ALU_SRA) ? {{32{src1_b_i[31]}}, src1_b_i[31:0]} :
                                                                   {32'd0, src1_b_i[31:0]}) : src1_b_i;
  wire            orig_sh_fill_s1      = shift_arith ? orig_shift_operand[XLEN-1] : 1'b0;
  reg  [XLEN-1:0] orig_sh_coarse_s1;
  always @(*) begin
    if (shift_left) begin
      case (orig_effective_shamt[5:3])
        3'd0: orig_sh_coarse_s1 = orig_shift_operand;
        3'd1: orig_sh_coarse_s1 = {orig_shift_operand[55:0], 8'd0};
        3'd2: orig_sh_coarse_s1 = {orig_shift_operand[47:0], 16'd0};
        3'd3: orig_sh_coarse_s1 = {orig_shift_operand[39:0], 24'd0};
        3'd4: orig_sh_coarse_s1 = {orig_shift_operand[31:0], 32'd0};
        3'd5: orig_sh_coarse_s1 = {orig_shift_operand[23:0], 40'd0};
        3'd6: orig_sh_coarse_s1 = {orig_shift_operand[15:0], 48'd0};
        3'd7: orig_sh_coarse_s1 = {orig_shift_operand[7:0],  56'd0};
      endcase
    end else begin
      case (orig_effective_shamt[5:3])
        3'd0: orig_sh_coarse_s1 = orig_shift_operand;
        3'd1: orig_sh_coarse_s1 = {{8{orig_sh_fill_s1}},  orig_shift_operand[63:8]};
        3'd2: orig_sh_coarse_s1 = {{16{orig_sh_fill_s1}}, orig_shift_operand[63:16]};
        3'd3: orig_sh_coarse_s1 = {{24{orig_sh_fill_s1}}, orig_shift_operand[63:24]};
        3'd4: orig_sh_coarse_s1 = {{32{orig_sh_fill_s1}}, orig_shift_operand[63:32]};
        3'd5: orig_sh_coarse_s1 = {{40{orig_sh_fill_s1}}, orig_shift_operand[63:40]};
        3'd6: orig_sh_coarse_s1 = {{48{orig_sh_fill_s1}}, orig_shift_operand[63:48]};
        3'd7: orig_sh_coarse_s1 = {{56{orig_sh_fill_s1}}, orig_shift_operand[63:56]};
      endcase
    end
  end

  wire [64:0] orig_mul_a = mul_a_signed ? (is_word_i ? {{33{src1_b_i[31]}}, src1_b_i[31:0]} : {src1_b_i[XLEN-1], src1_b_i})
                                        : (is_word_i ? {{33{1'b0}}, src1_b_i[31:0]} : {1'b0, src1_b_i});
  wire [64:0] orig_mul_b = mul_b_signed ? (is_word_i ? {{33{src2_b_i[31]}}, src2_b_i[31:0]} : {src2_b_i[XLEN-1], src2_b_i})
                                        : (is_word_i ? {{33{1'b0}}, src2_b_i[31:0]} : {1'b0, src2_b_i});

  always @(posedge clk_i) begin
    if (rst_ni) begin
      if ((use_slow_wb !== orig_use_slow_wb) || (use_addsub_hi !== orig_use_addsub_hi) ||
          (use_addw_hi !== orig_use_addw_hi) || (use_addsub_lo !== orig_use_addsub_lo)) begin
        $display("ERROR [int_eu]: result mux select mismatch slow=%b/%b hi=%b/%b w=%b/%b lo=%b/%b",
                 use_slow_wb, orig_use_slow_wb, use_addsub_hi, orig_use_addsub_hi,
                 use_addw_hi, orig_use_addw_hi, use_addsub_lo, orig_use_addsub_lo);
        $fatal(1, "int_eu result mux select equivalence failed");
      end
      if ((src1_mul_i !== src1_b_i) || (src1_mul_b31_i !== {4{src1_b_i[31]}}) ||
          (src2_mul_b31_i !== {4{src2_b_i[31]}}) || (mul_a !== orig_mul_a) || (mul_b !== orig_mul_b)) begin
        $display("ERROR [int_eu]: multiplier operand copy mismatch");
        $fatal(1, "int_eu multiplier operand equivalence failed");
      end
      if ((src1_sh_b31_i !== src1_b_i[31]) || (src2_sh_lo_i !== src2_b_i[2:0]) ||
          (src2_sh_hi_i !== {8{orig_effective_shamt[5:3]}})) begin
        $display("ERROR [int_eu]: shifter control input mismatch b31=%b/%b lo=%b/%b hi=%b/%b",
                 src1_sh_b31_i, src1_b_i[31], src2_sh_lo_i, src2_b_i[2:0],
                 src2_sh_hi_i, {8{orig_effective_shamt[5:3]}});
        $fatal(1, "int_eu shifter control input equivalence failed");
      end
      if ((sh_fill_s1_g !== {8{orig_sh_fill_s1}}) || (sh_amt5_g !== {8{orig_effective_shamt[5]}}) ||
          (sh_coarse_s1 !== orig_sh_coarse_s1)) begin
        $display("ERROR [int_eu]: shifter coarse mismatch fill=%b/%b amt5=%b/%b res=%016h exp=%016h",
                 sh_fill_s1_g, {8{orig_sh_fill_s1}}, sh_amt5_g, {8{orig_effective_shamt[5]}},
                 sh_coarse_s1, orig_sh_coarse_s1);
        $fatal(1, "int_eu shifter coarse equivalence failed");
      end
    end
  end
`endif

  // Avoid unused variable warnings
  wire _unused = &{1'b0, div_busy, 1'b0};

endmodule

(* dont_touch = "true" *)
module sukuna_int_sh_fill_lut (
  input  wire en_w_i,
  input  wire en_d_i,
  input  wire b31_i,
  input  wire b63_i,
  output wire y_o
);
  assign y_o = (en_w_i && b31_i) || (en_d_i && b63_i);
endmodule
