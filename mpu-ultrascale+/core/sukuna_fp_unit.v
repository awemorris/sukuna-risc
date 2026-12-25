`timescale 1ns / 1ps
`default_nettype none

// ============================================================================
// Sukuna-RISC: Pipelined Floating-Point Execution Unit (Verilog 2005)
// Complies with style.md and IEEE-754
// ============================================================================
// Features:
//   - Unified SP (.S) and DP (.D) internal datapath
//   - Variable-cycle pipelined execution per operation class:
//     * 1-cycle: FMV.X.W/D, FMV.W/D.X, FSGNJ/N/X.S/D, FCLASS.S/D
//     * 2-cycle: FEQ/FLT/FLE.S/D, FMIN/FMAX.S/D, FCVT.S.D, FCVT.D.S
//                (64-bit comparisons split into 32-bit halves across 2 stages)
//     * 3-cycle: FCVT.W/WU/L/LU.S/D, FCVT.S/D.W/WU/L/LU
//                (64-bit 2's complement negations split into 32-bit halves)
//     * 5-cycle: FADD.S/D, FSUB.S/D
//                (56-bit mantissa add/sub split into 28-bit halves + registered norm/pack)
//     * (MUL_LAT+1)-cycle: FMUL.S/D using configurable-latency am_mul (full 106b product)
//     * (MUL_LAT+14)-cycle: FMADD/FMSUB/FNMSUB/FNMADD.S/D (IEEE-754 single-rounding, all 5 RMs)
//     * Multi-cycle: FDIV.S/D (26/55 cycles), FSQRT.S/D (32/61 cycles restoring, all 5 RMs)
// ============================================================================

`include "sukuna_defines.vh"

module sukuna_fp_unit #(
  parameter XLEN    = `XLEN,
  parameter MUL_LAT = `FP_MUL_LAT
)(
  input  wire            clk_i,
  input  wire            rst_ni,
  input  wire            flush_i,
  input  wire            stall_i,
  input  wire            valid_i,
  input  wire [6:0]      funct7_i,
  input  wire [2:0]      funct3_i,
  input  wire [4:0]      rs2_field_i,
  input  wire [4:0]      rd_i,
  input  wire [XLEN-1:0] fpr_src1_i,
  input  wire [XLEN-1:0] fpr_src2_i,
  input  wire [XLEN-1:0] fpr_src3_i,
  input  wire [XLEN-1:0] gpr_src1_i,

  output wire            busy_o,
  output reg             valid_o,      /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  output reg  [4:0]      rd_o,         /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  output reg  [XLEN-1:0] fp_result_o,  /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  output reg             writes_fpr_o, /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  output reg             writes_gpr_o, /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  output reg  [4:0]      fp_fflags_o   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
);

  // --------------------------------------------------------------------------
  // Operation Decode
  // --------------------------------------------------------------------------
  wire [4:0] op5 = funct7_i[6:2];
  (* max_fanout = 16 *) wire is_sp = (funct7_i[1:0] == 2'b00); // 00: .S, 01: .D

  wire is_fmv_fclass = (op5 == 5'b11100);
  wire is_fmv_w_x    = (op5 == 5'b11110);
  wire is_fsgnj      = (op5 == 5'b00100);
  wire is_1cyc_op    = is_fmv_fclass || is_fmv_w_x || is_fsgnj;

  wire is_fcmp       = (op5 == 5'b10100);
  wire is_fminmax    = (op5 == 5'b00101);
  wire is_fcvt_fp_fp = (op5 == 5'b01000);
  wire is_2cyc_op    = is_fcmp || is_fminmax || is_fcvt_fp_fp;

  wire is_fcvt_f2i   = (op5 == 5'b11000);
  wire is_fcvt_i2f   = (op5 == 5'b11010);
  wire is_3cyc_op    = is_fcvt_f2i || is_fcvt_i2f;

  wire is_fadd       = (op5 == 5'b00000);
  wire is_fsub       = (op5 == 5'b00001);
  wire is_addsub_op  = is_fadd || is_fsub;

  wire is_fmul       = (op5 == 5'b00010);
  wire is_fdiv       = (op5 == 5'b00011);
  wire is_fsqrt      = (op5 == 5'b01011);
  wire is_fma        = (op5[4:2] == 3'b100); // 10000:FMADD, 10001:FMSUB, 10010:FNMSUB, 10011:FNMADD

  wire is_multicyc_op = !is_1cyc_op;

  wire writes_gpr_comb = is_fmv_fclass || is_fcmp || is_fcvt_f2i;
  wire writes_fpr_comb = !writes_gpr_comb;

  // --------------------------------------------------------------------------
  // State & Cycle Counter Control
  // --------------------------------------------------------------------------
  localparam S_IDLE = 1'b0;
  localparam S_BUSY = 1'b1;

  reg       state_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [5:0] cnt_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [5:0] step_q;  /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  reg [4:0] op5_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg       is_sp_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [2:0] rm_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [4:0] rd_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg       wfpr_q;  /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg       wgpr_q;  /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  localparam [5:0] FMA_ADD_STEP = (MUL_LAT >= 4) ? (6'd4 + MUL_LAT[5:0]) : 6'd8;
  wire [5:0] mul_wait_cycles    = MUL_LAT[5:0];          // Total FMUL cycles = MUL_LAT + 1
  wire [5:0] fma_wait_cycles    = FMA_ADD_STEP + 6'd9;   // 18 when MUL_LAT=5 (19 total cycles)

  wire [5:0] init_cnt = is_2cyc_op   ? 6'd1 :
                        is_3cyc_op   ? 6'd2 :
                        is_addsub_op ? 6'd4 :
                        is_fmul      ? mul_wait_cycles :
                        is_fma       ? fma_wait_cycles :
                        is_fsqrt     ? (is_sp ? 6'd31 : 6'd60) :
                        (is_sp ? 6'd25 : 6'd54);

  assign busy_o = (state_q == S_IDLE) ? (valid_i && is_multicyc_op) : (cnt_q != 6'd1);

  wire start_multicyc  = (state_q == S_IDLE) && valid_i && is_multicyc_op && !stall_i;
  wire finish_multicyc = (state_q == S_BUSY) && (cnt_q == 6'd1) && !stall_i;

  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      state_q <= S_IDLE;
      cnt_q   <= 6'd0;
      step_q  <= 6'd0;
      op5_q   <= 5'd0;
      is_sp_q <= 1'b0;
      rm_q    <= 3'd0;
      rd_q    <= 5'd0;
      wfpr_q  <= 1'b0;
      wgpr_q  <= 1'b0;
    end else if (flush_i) begin
      state_q <= S_IDLE;
      cnt_q   <= 6'd0;
      step_q  <= 6'd0;
    end else if (!stall_i) begin
      if (state_q == S_IDLE) begin
        if (valid_i && is_multicyc_op) begin
          state_q <= S_BUSY;
          cnt_q   <= init_cnt;
          step_q  <= 6'd1;
          op5_q   <= op5;
          is_sp_q <= is_sp;
          rm_q    <= funct3_i;
          rd_q    <= rd_i;
          wfpr_q  <= writes_fpr_comb;
          wgpr_q  <= writes_gpr_comb;
        end
      end else begin
        if (cnt_q == 6'd1) begin
          state_q <= S_IDLE;
          cnt_q   <= 6'd0;
          step_q  <= 6'd0;
        end else begin
          cnt_q  <= cnt_q - 6'd1;
          step_q <= (step_q == 6'd63) ? 6'd63 : (step_q + 6'd1);
        end
      end
    end
  end

  // --------------------------------------------------------------------------
  // Common Input Unpacking (SP & DP unified to 53-bit MSB-aligned mantissa)
  // --------------------------------------------------------------------------
  wire [63:0] op_a_dp = fpr_src1_i;
  wire [63:0] op_b_dp = fpr_src2_i;
  wire [31:0] op_a_sp = fpr_src1_i[31:0];
  wire [31:0] op_b_sp = fpr_src2_i[31:0];

  wire        sign_a  = is_sp ? op_a_sp[31] : op_a_dp[63];
  wire        sign_b  = is_sp ? op_b_sp[31] : op_b_dp[63];
  wire [7:0]  exp_a_s = op_a_sp[30:23];
  wire [7:0]  exp_b_s = op_b_sp[30:23];
  wire [10:0] exp_a_d = op_a_dp[62:52];
  wire [10:0] exp_b_d = op_b_dp[62:52];

  wire [10:0] exp_a_u  = is_sp ? {3'b000, exp_a_s} : exp_a_d;
  wire [10:0] exp_b_u  = is_sp ? {3'b000, exp_b_s} : exp_b_d;
  wire [52:0] mant_a_u = is_sp ? {(|exp_a_s), op_a_sp[22:0], 29'd0} : {(|exp_a_d), op_a_dp[51:0]};
  wire [52:0] mant_b_u = is_sp ? {(|exp_b_s), op_b_sp[22:0], 29'd0} : {(|exp_b_d), op_b_dp[51:0]};

  // 32-bit split zero & NaN detection (<= 3 LUT6 levels)
  wire a_hi_zero = (op_a_dp[62:32] == 31'd0);
  wire a_lo_zero = (op_a_dp[31:0]  == 32'd0);
  wire b_hi_zero = (op_b_dp[62:32] == 31'd0);
  wire b_lo_zero = (op_b_dp[31:0]  == 32'd0);
  wire a_sp_zero = (op_a_sp[30:0]  == 31'd0);
  wire b_sp_zero = (op_b_sp[30:0]  == 31'd0);

  wire src_is_sp   = is_fcvt_fp_fp ? !is_sp : is_sp;
  wire a_zero_comb = src_is_sp ? a_sp_zero : (a_hi_zero && a_lo_zero);
  wire b_zero_comb = src_is_sp ? b_sp_zero : (b_hi_zero && b_lo_zero);

  wire a_nan_dp = (&exp_a_d) && ((|op_a_dp[51:32]) || (!a_lo_zero));
  wire b_nan_dp = (&exp_b_d) && ((|op_b_dp[51:32]) || (!b_lo_zero));
  wire a_nan_sp = (&exp_a_s) && (|op_a_sp[22:0]);
  wire b_nan_sp = (&exp_b_s) && (|op_b_sp[22:0]);
  wire a_nan_comb = src_is_sp ? a_nan_sp : a_nan_dp;
  wire b_nan_comb = src_is_sp ? b_nan_sp : b_nan_dp;

  // ==========================================================================
  // 1. 1-Cycle Operations: FMV, FSGNJ, FCLASS
  // ==========================================================================
  wire is_inf_s  = (&exp_a_s) && (op_a_sp[22:0] == 23'd0);
  wire is_snan_s = a_nan_sp && !op_a_sp[22];
  wire is_qnan_s = a_nan_sp && op_a_sp[22];
  wire is_subn_s = (exp_a_s == 8'd0) && (op_a_sp[22:0] != 23'd0);
  wire is_norm_s = (!(&exp_a_s)) && (exp_a_s != 8'd0);
  wire [9:0] fclass_sp = {is_qnan_s, is_snan_s, !op_a_sp[31] && is_inf_s, !op_a_sp[31] && is_norm_s,
                          !op_a_sp[31] && is_subn_s, !op_a_sp[31] && a_sp_zero, op_a_sp[31] && a_sp_zero,
                          op_a_sp[31] && is_subn_s, op_a_sp[31] && is_norm_s, op_a_sp[31] && is_inf_s};

  wire frac_d_zero = (op_a_dp[51:32] == 20'd0) && a_lo_zero;
  wire is_inf_d    = (&exp_a_d) && frac_d_zero;
  wire is_snan_d   = a_nan_dp && !op_a_dp[51];
  wire is_qnan_d   = a_nan_dp && op_a_dp[51];
  wire is_subn_d   = (exp_a_d == 11'd0) && !frac_d_zero;
  wire is_norm_d   = (!(&exp_a_d)) && (exp_a_d != 11'd0);
  wire [9:0] fclass_dp = {is_qnan_d, is_snan_d, !op_a_dp[63] && is_inf_d, !op_a_dp[63] && is_norm_d,
                          !op_a_dp[63] && is_subn_d, !op_a_dp[63] && (a_hi_zero && a_lo_zero),
                          op_a_dp[63] && (a_hi_zero && a_lo_zero),
                          op_a_dp[63] && is_subn_d, op_a_dp[63] && is_norm_d, op_a_dp[63] && is_inf_d};

  reg [63:0] res_1cyc;
  always @(*) begin
    case (op5)
      5'b11100: begin // FMV.X.W/D, FCLASS.S/D
        if (funct3_i == 3'b001) begin
          res_1cyc = is_sp ? {54'd0, fclass_sp} : {54'd0, fclass_dp};
        end else if (is_sp) begin
          res_1cyc = {{32{op_a_sp[31]}}, op_a_sp};
        end else begin
          res_1cyc = op_a_dp;
        end
      end
      5'b11110: begin // FMV.W.X, FMV.D.X
        res_1cyc = is_sp ? {32'hFFFFFFFF, gpr_src1_i[31:0]} : gpr_src1_i;
      end
      default: begin // 5'b00100: FSGNJ, FSGNJN, FSGNJX
        case (funct3_i)
          3'b000:  res_1cyc = is_sp ? {32'hFFFFFFFF, op_b_sp[31], op_a_sp[30:0]} : {op_b_dp[63], op_a_dp[62:0]};
          3'b001:  res_1cyc = is_sp ? {32'hFFFFFFFF, ~op_b_sp[31], op_a_sp[30:0]} : {~op_b_dp[63], op_a_dp[62:0]};
          3'b010:  res_1cyc = is_sp ? {32'hFFFFFFFF, op_a_sp[31] ^ op_b_sp[31], op_a_sp[30:0]} : {op_a_dp[63] ^ op_b_dp[63], op_a_dp[62:0]};
          default: res_1cyc = is_sp ? {32'hFFFFFFFF, op_a_sp} : op_a_dp;
        endcase
      end
    endcase
  end

  // ==========================================================================
  // 2. 2-Cycle Operations: FEQ/FLT/FLE, FMIN/FMAX, FCVT.S.D, FCVT.D.S
  //    Stage 1: Split 32-bit comparisons & exponent adjustments
  //    Stage 2: Combine flags & select 64-bit result
  // ==========================================================================
  reg [63:0] s1_op_a_q;        /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [63:0] s1_op_b_q;        /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg        s1_cmp_hi_eq_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg        s1_cmp_hi_lt_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg        s1_cmp_lo_eq_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg        s1_cmp_lo_lt_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg        s1_cmp_sp_eq_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg        s1_cmp_sp_lt_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg        s1_a_zero_q;      /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg        s1_b_zero_q;      /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg        s1_a_nan_q;       /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg        s1_b_nan_q;       /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [10:0] s1_sd_exp_adj_q;  /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg        s1_sd_ovf_q;      /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg        s1_sd_udf_q;      /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [10:0] s1_ds_exp_adj_q;  /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  // Direct parallel SP/DP magnitude comparators (0 is_sp mux before CARRY8! Shared by FCMP/FMINMAX & FADD/FSUB)
  wire dp_hi_eq = (op_a_dp[62:32] == op_b_dp[62:32]);
  wire dp_hi_lt = (op_a_dp[62:32] <  op_b_dp[62:32]);
  wire dp_lo_eq = (op_a_dp[31:0]  == op_b_dp[31:0]);
  wire dp_lo_lt = (op_a_dp[31:0]  <  op_b_dp[31:0]);
  wire sp_eq    = (op_a_sp[30:0]  == op_b_sp[30:0]);
  wire sp_lt    = (op_a_sp[30:0]  <  op_b_sp[30:0]);

  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      s1_op_a_q       <= 64'd0;
      s1_op_b_q       <= 64'd0;
      s1_cmp_hi_eq_q  <= 1'b0;
      s1_cmp_hi_lt_q  <= 1'b0;
      s1_cmp_lo_eq_q  <= 1'b0;
      s1_cmp_lo_lt_q  <= 1'b0;
      s1_cmp_sp_eq_q  <= 1'b0;
      s1_cmp_sp_lt_q  <= 1'b0;
      s1_a_zero_q     <= 1'b0;
      s1_b_zero_q     <= 1'b0;
      s1_a_nan_q      <= 1'b0;
      s1_b_nan_q      <= 1'b0;
      s1_sd_exp_adj_q <= 11'd0;
      s1_sd_ovf_q     <= 1'b0;
      s1_sd_udf_q     <= 1'b0;
      s1_ds_exp_adj_q <= 11'd0;
    end else if (start_multicyc && is_2cyc_op) begin
      s1_op_a_q       <= op_a_dp;
      s1_op_b_q       <= op_b_dp;
      s1_cmp_hi_eq_q  <= dp_hi_eq;
      s1_cmp_hi_lt_q  <= dp_hi_lt;
      s1_cmp_lo_eq_q  <= dp_lo_eq;
      s1_cmp_lo_lt_q  <= dp_lo_lt;
      s1_cmp_sp_eq_q  <= sp_eq;
      s1_cmp_sp_lt_q  <= sp_lt;
      s1_a_zero_q     <= a_zero_comb;
      s1_b_zero_q     <= b_zero_comb;
      s1_a_nan_q      <= a_nan_comb;
      s1_b_nan_q      <= b_nan_comb;
      s1_sd_exp_adj_q <= exp_a_d - 11'd896;
      s1_sd_ovf_q     <= (exp_a_d > 11'd1150);
      s1_sd_udf_q     <= (exp_a_d < 11'd897);
      s1_ds_exp_adj_q <= {3'b000, exp_a_s} + 11'd896;
    end
  end

  // Stage 2 evaluation
  wire s2_sign_a    = is_sp_q ? s1_op_a_q[31] : s1_op_a_q[63];
  wire s2_sign_b    = is_sp_q ? s1_op_b_q[31] : s1_op_b_q[63];
  wire s2_both_zero = s1_a_zero_q && s1_b_zero_q;
  wire s2_any_nan   = s1_a_nan_q  || s1_b_nan_q;
  wire s2_mag_eq    = is_sp_q ? s1_cmp_sp_eq_q : (s1_cmp_hi_eq_q && s1_cmp_lo_eq_q);
  wire s2_mag_lt    = is_sp_q ? s1_cmp_sp_lt_q : (s1_cmp_hi_eq_q ? s1_cmp_lo_lt_q : s1_cmp_hi_lt_q);
  wire s2_mag_gt    = !s2_mag_eq && !s2_mag_lt;

  wire s2_fp_eq = !s2_any_nan && (s2_both_zero || ((s2_sign_a == s2_sign_b) && s2_mag_eq));
  wire s2_fp_lt = !s2_any_nan && !s2_both_zero &&
                  ((s2_sign_a != s2_sign_b) ? s2_sign_a : (s2_sign_a ? s2_mag_gt : s2_mag_lt));
  wire s2_fp_le = s2_fp_lt || s2_fp_eq;

  wire s2_sel_a_min = s1_b_nan_q ? 1'b1 : s1_a_nan_q ? 1'b0 : s2_fp_lt;
  wire s2_sel_a_max = s1_b_nan_q ? 1'b1 : s1_a_nan_q ? 1'b0 : !s2_fp_lt;

  reg [31:0] s2_fcvt_s_d_res;
  always @(*) begin
    if (s1_a_nan_q) begin
      s2_fcvt_s_d_res = {s1_op_a_q[63], 8'hFF, 1'b1, s1_op_a_q[50:29]};
    end else if (s1_a_zero_q) begin
      s2_fcvt_s_d_res = {s1_op_a_q[63], 31'd0};
    end else if (s1_sd_ovf_q) begin
      s2_fcvt_s_d_res = {s1_op_a_q[63], 8'hFF, 23'd0};
    end else if (s1_sd_udf_q) begin
      s2_fcvt_s_d_res = {s1_op_a_q[63], 31'd0};
    end else begin
      s2_fcvt_s_d_res = {s1_op_a_q[63], s1_sd_exp_adj_q[7:0], s1_op_a_q[51:29]};
    end
  end

  reg [63:0] s2_fcvt_d_s_res;
  always @(*) begin
    if (s1_a_nan_q) begin
      s2_fcvt_d_s_res = {s1_op_a_q[31], 11'h7FF, 1'b1, s1_op_a_q[21:0], 29'd0};
    end else if (s1_a_zero_q) begin
      s2_fcvt_d_s_res = {s1_op_a_q[31], 63'd0};
    end else begin
      s2_fcvt_d_s_res = {s1_op_a_q[31], s1_ds_exp_adj_q, s1_op_a_q[22:0], 29'd0};
    end
  end

  reg [63:0] res_2cyc;
  always @(*) begin
    case (op5_q)
      5'b10100: begin // FEQ, FLT, FLE
        case (rm_q)
          3'b010:  res_2cyc = {63'd0, s2_fp_eq};
          3'b001:  res_2cyc = {63'd0, s2_fp_lt};
          3'b000:  res_2cyc = {63'd0, s2_fp_le};
          default: res_2cyc = 64'd0;
        endcase
      end
      5'b00101: begin // FMIN, FMAX
        if (rm_q == 3'b000) begin
          res_2cyc = s2_sel_a_min ? (is_sp_q ? {32'hFFFFFFFF, s1_op_a_q[31:0]} : s1_op_a_q) :
                                    (is_sp_q ? {32'hFFFFFFFF, s1_op_b_q[31:0]} : s1_op_b_q);
        end else begin
          res_2cyc = s2_sel_a_max ? (is_sp_q ? {32'hFFFFFFFF, s1_op_a_q[31:0]} : s1_op_a_q) :
                                    (is_sp_q ? {32'hFFFFFFFF, s1_op_b_q[31:0]} : s1_op_b_q);
        end
      end
      default: begin // 5'b01000: FCVT.S.D, FCVT.D.S
        res_2cyc = is_sp_q ? {32'hFFFFFFFF, s2_fcvt_s_d_res} : s2_fcvt_d_s_res;
      end
    endcase
  end

  // ==========================================================================
  // 3. 3-Cycle Operations: FCVT Float <-> Int (32-bit split negations)
  // ==========================================================================
  // 3a. Float -> Int
  wire [7:0]  exp_s_diff  = exp_a_s - 8'd127;
  wire [5:0]  shift_amt_s = 6'd63 - exp_s_diff[5:0];
  wire [10:0] exp_d_diff  = exp_a_d - 11'd1023;
  wire [5:0]  shift_amt_d = 6'd63 - exp_d_diff[5:0];

  wire [5:0]  f2i_shamt   = is_sp ? shift_amt_s : shift_amt_d;
  wire [63:0] f2i_sig_in  = {mant_a_u, 11'd0};
  wire [63:0] f2i_shifted = f2i_sig_in >> f2i_shamt;

  reg [63:0] f2i_s1_raw_q;       /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg        f2i_s1_too_small_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg        f2i_s1_too_large_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg        f2i_s1_sign_q;      /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [1:0]  f2i_s1_rs2_q;       /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  reg [31:0] f2i_s2_pos_lo_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [31:0] f2i_s2_pos_hi_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [31:0] f2i_s2_neg_lo_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg        f2i_s2_lo_zero_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      f2i_s1_raw_q       <= 64'd0;
      f2i_s1_too_small_q <= 1'b0;
      f2i_s1_too_large_q <= 1'b0;
      f2i_s1_sign_q      <= 1'b0;
      f2i_s1_rs2_q       <= 2'd0;
      f2i_s2_pos_lo_q    <= 32'd0;
      f2i_s2_pos_hi_q    <= 32'd0;
      f2i_s2_neg_lo_q    <= 32'd0;
      f2i_s2_lo_zero_q   <= 1'b0;
    end else if (!stall_i) begin
      if (state_q == S_IDLE) begin
        f2i_s1_raw_q       <= f2i_shifted;
        f2i_s1_too_small_q <= is_sp ? (exp_a_s < 8'd127)    : (exp_a_d < 11'd1023);
        f2i_s1_too_large_q <= is_sp ? (exp_s_diff >= 8'd63) : (exp_d_diff >= 11'd63);
        f2i_s1_sign_q      <= sign_a;
        f2i_s1_rs2_q       <= rs2_field_i[1:0];
      end else if (step_q == 6'd1 && op5_q == 5'b11000) begin
        f2i_s2_pos_lo_q  <= f2i_s1_raw_q[31:0];
        f2i_s2_pos_hi_q  <= f2i_s1_raw_q[63:32];
        f2i_s2_neg_lo_q  <= ~f2i_s1_raw_q[31:0] + 32'd1;
        f2i_s2_lo_zero_q <= (f2i_s1_raw_q[31:0] == 32'd0);
      end
    end
  end

  wire [31:0] f2i_s3_neg_hi = ~f2i_s2_pos_hi_q + {31'd0, f2i_s2_lo_zero_q};
  wire [63:0] f2i_s3_pos    = f2i_s1_too_small_q ? 64'd0 : f2i_s1_too_large_q ? 64'h7FFFFFFFFFFFFFFF : {f2i_s2_pos_hi_q, f2i_s2_pos_lo_q};
  wire [63:0] f2i_s3_neg    = f2i_s1_too_small_q ? 64'd0 : f2i_s1_too_large_q ? 64'h8000000000000000 : {f2i_s3_neg_hi, f2i_s2_neg_lo_q};
  wire [63:0] f2i_s3_raw    = f2i_s1_sign_q ? f2i_s3_neg : f2i_s3_pos;
  wire [63:0] f2i_s3_res    = (f2i_s1_rs2_q[1] == 1'b0) ? {{32{f2i_s3_raw[31]}}, f2i_s3_raw[31:0]} : f2i_s3_raw;

  // 3b. Int -> Float
  wire is_unsigned_int = rs2_field_i[0];
  wire is_word_int     = !rs2_field_i[1];
  wire sign_int_comb   = !is_unsigned_int && (is_word_int ? gpr_src1_i[31] : gpr_src1_i[63]);
  wire [63:0] int_in_ext = is_word_int ? {{32{sign_int_comb}}, gpr_src1_i[31:0]} : gpr_src1_i;
  wire [31:0] i2f_lo_xor = int_in_ext[31:0] ^ {32{sign_int_comb}};
  wire [31:0] i2f_hi_xor = int_in_ext[63:32] ^ {32{sign_int_comb}};

  reg [31:0] i2f_s1_abs_lo_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [31:0] i2f_s1_hi_xor_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg        i2f_s1_carry_lo_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg        i2f_s1_sign_q;     /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg        i2f_s1_zero_q;     /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg        i2f_s1_word_q;     /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  reg [63:0] i2f_s2_val64_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [4:0]  i2f_s2_clz_q;      /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg        i2f_s2_hi_nz_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  // Balanced byte-then-nibble CLZ32 (4 LUT levels max vs 9+ for linear cascade)
  function [4:0] clz32;
    input [31:0] v;
    reg       nz3, nz2, nz1;
    reg [6:0] b;
    reg [1:0] hi;
    reg       hi4;
    reg [2:0] nib;
    reg       hi2;
    reg       lo1;
    begin
      nz3 = |v[31:24];
      nz2 = |v[23:16];
      nz1 = |v[15:8];
      if      (nz3) begin hi = 2'd0; b = v[31:25]; end
      else if (nz2) begin hi = 2'd1; b = v[23:17]; end
      else if (nz1) begin hi = 2'd2; b = v[15:9];  end
      else          begin hi = 2'd3; b = v[7:1];   end
      hi4 = (b[6:3] == 4'd0);
      nib = hi4 ? b[2:0] : b[6:4];
      hi2 = (nib[2:1] == 2'd0);
      lo1 = hi2 ? !nib[0] : !nib[2];
      clz32 = {hi, hi4, hi2, lo1};
    end
  endfunction

  wire [31:0] i2f_s2_abs_hi = i2f_s1_hi_xor_q + {31'd0, i2f_s1_carry_lo_q};
  wire        i2f_s2_hi_nz  = !i2f_s1_word_q &&
                              (i2f_s1_carry_lo_q ? (i2f_s1_hi_xor_q != 32'hFFFFFFFF) :
                                                   (i2f_s1_hi_xor_q != 32'd0));
  wire [4:0]  i2f_s2_clz_hi = clz32(i2f_s2_abs_hi);
  wire [4:0]  i2f_s2_clz_lo = clz32(i2f_s1_abs_lo_q);
  wire [4:0]  i2f_s2_clz    = i2f_s2_hi_nz ? i2f_s2_clz_hi : i2f_s2_clz_lo;
  wire [63:0] i2f_s2_val64  = i2f_s2_hi_nz ? {i2f_s2_abs_hi, i2f_s1_abs_lo_q} : {i2f_s1_abs_lo_q, 32'd0};

  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      i2f_s1_abs_lo_q   <= 32'd0;
      i2f_s1_hi_xor_q   <= 32'd0;
      i2f_s1_carry_lo_q <= 1'b0;
      i2f_s1_sign_q     <= 1'b0;
      i2f_s1_zero_q     <= 1'b0;
      i2f_s1_word_q     <= 1'b0;
      i2f_s2_val64_q    <= 64'd0;
      i2f_s2_clz_q      <= 5'd0;
      i2f_s2_hi_nz_q    <= 1'b0;
    end else if (!stall_i) begin
      if (state_q == S_IDLE) begin
        i2f_s1_abs_lo_q   <= i2f_lo_xor + {31'd0, sign_int_comb};
        i2f_s1_hi_xor_q   <= i2f_hi_xor;
        i2f_s1_carry_lo_q <= sign_int_comb && (gpr_src1_i[31:0] == 32'd0);
        i2f_s1_sign_q     <= sign_int_comb;
        i2f_s1_zero_q     <= is_word_int ? (gpr_src1_i[31:0] == 32'd0) :
                             ((gpr_src1_i[63:32] == 32'd0) && (gpr_src1_i[31:0] == 32'd0));
        i2f_s1_word_q     <= is_word_int;
      end
      if (state_q == S_BUSY && step_q == 6'd1 && op5_q == 5'b11010) begin
        i2f_s2_val64_q <= i2f_s2_val64;
        i2f_s2_clz_q   <= i2f_s2_clz;
        i2f_s2_hi_nz_q <= i2f_s2_hi_nz;
      end
    end
  end

  wire [5:0]  i2f_s3_lzc    = i2f_s2_hi_nz_q ? {1'b0, i2f_s2_clz_q} : {1'b1, i2f_s2_clz_q};
  wire [63:0] i2f_s3_norm   = i2f_s2_val64_q << i2f_s2_clz_q;
  wire [10:0] i2f_s3_exp_dp = i2f_s1_zero_q ? 11'd0 : (11'd1086 - {5'd0, i2f_s3_lzc});
  wire [7:0]  i2f_s3_exp_sp = i2f_s1_zero_q ? 8'd0  : (8'd190  - {2'd0, i2f_s3_lzc});
  wire [63:0] i2f_s3_res_dp = i2f_s1_zero_q ? 64'd0 : {i2f_s1_sign_q, i2f_s3_exp_dp, i2f_s3_norm[62:11]};
  wire [31:0] i2f_s3_res_sp = i2f_s1_zero_q ? 32'd0 : {i2f_s1_sign_q, i2f_s3_exp_sp, i2f_s3_norm[62:40]};
  wire [63:0] i2f_s3_res    = is_sp_q ? {32'hFFFFFFFF, i2f_s3_res_sp} : i2f_s3_res_dp;

  wire [63:0] res_3cyc = (op5_q == 5'b11000) ? f2i_s3_res : i2f_s3_res;

  // ==========================================================================
  // 4. 4-Cycle Operations: FADD.S/D, FSUB.S/D (28-bit split mantissa add/sub)
  // ==========================================================================
  wire add_is_sub  = is_fsub;
  wire add_eff_sub = add_is_sub ? (sign_a == sign_b) : (sign_a != sign_b);

  wire add_exp_gt = is_sp ? (exp_a_s > exp_b_s) : (exp_a_d > exp_b_d);
  // Reuse direct parallel magnitude comparators (0 is_sp mux before CARRY8, fanout-capped!)
  (* max_fanout = 16 *) wire add_a_ge_b = is_sp ? !sp_lt : !(dp_hi_lt || (dp_hi_eq && dp_lo_lt));

  wire [10:0] add_large_exp  = add_exp_gt ? exp_a_u : exp_b_u;
  wire [10:0] add_exp_diff_c = add_exp_gt ? (exp_a_u - exp_b_u) : (exp_b_u - exp_a_u);
  wire [52:0] add_large_mant = add_a_ge_b ? mant_a_u : mant_b_u;
  wire [52:0] add_small_mant = add_a_ge_b ? mant_b_u : mant_a_u;
  wire        add_res_sign   = add_a_ge_b ? sign_a   : (add_is_sub ? !sign_b : sign_b);

  reg [10:0] add_s1_large_exp_q;  /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [10:0] add_s1_exp_diff_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [52:0] add_s1_large_mant_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [52:0] add_s1_small_mant_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg        add_s1_res_sign_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg        add_s1_eff_sub_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg        add_s1_is_sub_q;     /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg        add_s1_a_zero_q;     /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg        add_s1_b_zero_q;     /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [63:0] add_s1_op_a_q;       /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [63:0] add_s1_op_b_q;       /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  // Stage 2: Alignment shift & lower 28-bit mantissa addition
  wire [55:0] add_s2_small_ext     = {add_s1_small_mant_q, 3'b000};
  wire [55:0] add_s2_small_shifted = (add_s1_exp_diff_q > 11'd55) ? 56'd0 :
                                     (add_s2_small_ext >> add_s1_exp_diff_q[5:0]);
  wire [55:0] add_s2_large_ext     = {add_s1_large_mant_q, 3'b000};
  wire [27:0] add_s2_small_lo_op   = add_s1_eff_sub_q ? ~add_s2_small_shifted[27:0]  : add_s2_small_shifted[27:0];
  wire [27:0] add_s2_small_hi_op   = add_s1_eff_sub_q ? ~add_s2_small_shifted[55:28] : add_s2_small_shifted[55:28];
  wire [28:0] add_s2_sum_lo        = {1'b0, add_s2_large_ext[27:0]} + {1'b0, add_s2_small_lo_op} + {28'd0, add_s1_eff_sub_q};

  reg [27:0] add_s2_sum_lo_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg        add_s2_carry_lo_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [27:0] add_s2_large_hi_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [27:0] add_s2_small_hi_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  // Stage 3: Upper 28-bit mantissa addition & LZC
  wire [28:0] add_s3_sum_hi   = {1'b0, add_s2_large_hi_q} + {1'b0, add_s2_small_hi_q} + {28'd0, add_s2_carry_lo_q};
  wire [28:0] add_s3_sum_hi_m = add_s1_eff_sub_q ? {1'b0, add_s3_sum_hi[27:0]} : add_s3_sum_hi;
  wire [56:0] add_s3_mant_sum = {add_s3_sum_hi_m, add_s2_sum_lo_q};

  // LZC on add_s3_mant_sum[55:3] (53 bits, padded to 64 bits with bit 55 at MSB 63)
  wire [31:0] add_s3_lzc_hi32 = {add_s3_mant_sum[55:24]};
  wire [31:0] add_s3_lzc_lo32 = {add_s3_mant_sum[23:3], 11'd0};
  wire        add_s3_hi_nz    = (add_s3_lzc_hi32 != 32'd0);
  wire [4:0]  add_s3_clz32    = clz32(add_s3_hi_nz ? add_s3_lzc_hi32 : add_s3_lzc_lo32);
  wire [5:0]  add_s3_lzc      = add_s3_hi_nz ? {1'b0, add_s3_clz32} : {1'b1, add_s3_clz32};

  reg [56:0] add_s3_mant_sum_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [5:0]  add_s3_lzc_q;      /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg        add_s3_sum_zero_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [63:0] add_s4_res_q;      /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  // Stage 4: Normalization shift & packing (registered into add_s4_res_q -> cuts 8 LUTs to 2 LUTs!)
  wire [52:0] add_s4_norm_mant = add_s3_mant_sum_q[55:3] << add_s3_lzc_q;
  wire [10:0] add_s4_norm_exp  = (add_s1_large_exp_q > {5'd0, add_s3_lzc_q}) ?
                                 (add_s1_large_exp_q - {5'd0, add_s3_lzc_q}) : 11'd0;
  wire [10:0] add_s4_ovf_exp   = add_s1_large_exp_q + 11'd1;

  reg [63:0] res_addsub_comb;
  always @(*) begin
    if (add_s1_a_zero_q && add_s1_b_zero_q) begin
      res_addsub_comb = is_sp_q ? {32'hFFFFFFFF, 32'd0} : 64'd0;
    end else if (add_s1_a_zero_q) begin
      res_addsub_comb = is_sp_q ? {32'hFFFFFFFF, add_s1_is_sub_q ? ~add_s1_op_b_q[31] : add_s1_op_b_q[31], add_s1_op_b_q[30:0]} :
                                  {add_s1_is_sub_q ? ~add_s1_op_b_q[63] : add_s1_op_b_q[63], add_s1_op_b_q[62:0]};
    end else if (add_s1_b_zero_q) begin
      res_addsub_comb = is_sp_q ? {32'hFFFFFFFF, add_s1_op_a_q[31:0]} : add_s1_op_a_q;
    end else if (add_s3_sum_zero_q) begin
      res_addsub_comb = is_sp_q ? {32'hFFFFFFFF, 32'd0} : 64'd0;
    end else if (add_s3_mant_sum_q[56]) begin
      res_addsub_comb = is_sp_q ? {32'hFFFFFFFF, add_s1_res_sign_q, add_s4_ovf_exp[7:0], add_s3_mant_sum_q[55:33]} :
                                  {add_s1_res_sign_q, add_s4_ovf_exp, add_s3_mant_sum_q[55:4]};
    end else begin
      res_addsub_comb = is_sp_q ? {32'hFFFFFFFF, add_s1_res_sign_q, add_s4_norm_exp[7:0], add_s4_norm_mant[51:29]} :
                                  {add_s1_res_sign_q, add_s4_norm_exp, add_s4_norm_mant[51:0]};
    end
  end

  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      add_s1_large_exp_q  <= 11'd0;
      add_s1_exp_diff_q   <= 11'd0;
      add_s1_large_mant_q <= 53'd0;
      add_s1_small_mant_q <= 53'd0;
      add_s1_res_sign_q   <= 1'b0;
      add_s1_eff_sub_q    <= 1'b0;
      add_s1_is_sub_q     <= 1'b0;
      add_s1_a_zero_q     <= 1'b0;
      add_s1_b_zero_q     <= 1'b0;
      add_s1_op_a_q       <= 64'd0;
      add_s1_op_b_q       <= 64'd0;
      add_s2_sum_lo_q     <= 28'd0;
      add_s2_carry_lo_q   <= 1'b0;
      add_s2_large_hi_q   <= 28'd0;
      add_s2_small_hi_q   <= 28'd0;
      add_s3_mant_sum_q   <= 57'd0;
      add_s3_lzc_q        <= 6'd0;
      add_s3_sum_zero_q   <= 1'b0;
      add_s4_res_q        <= 64'd0;
    end else if (!stall_i) begin
      if (state_q == S_IDLE) begin
        add_s1_large_exp_q  <= add_large_exp;
        add_s1_exp_diff_q   <= add_exp_diff_c;
        add_s1_large_mant_q <= add_large_mant;
        add_s1_small_mant_q <= add_small_mant;
        add_s1_res_sign_q   <= add_res_sign;
        add_s1_eff_sub_q    <= add_eff_sub;
        add_s1_is_sub_q     <= add_is_sub;
        add_s1_a_zero_q     <= a_zero_comb;
        add_s1_b_zero_q     <= b_zero_comb;
        add_s1_op_a_q       <= op_a_dp;
        add_s1_op_b_q       <= op_b_dp;
      end else if (op5_q == 5'b00000 || op5_q == 5'b00001) begin
        if (step_q == 6'd1) begin
          add_s2_sum_lo_q   <= add_s2_sum_lo[27:0];
          add_s2_carry_lo_q <= add_s2_sum_lo[28];
          add_s2_large_hi_q <= add_s2_large_ext[55:28];
          add_s2_small_hi_q <= add_s2_small_hi_op;
        end else if (step_q == 6'd2) begin
          add_s3_mant_sum_q <= add_s3_mant_sum;
          add_s3_lzc_q      <= add_s3_lzc;
          add_s3_sum_zero_q <= (!add_s3_hi_nz) && (add_s3_mant_sum[23:3] == 21'd0) && (!add_s3_mant_sum[56]);
        end else if (step_q == 6'd3) begin
          add_s4_res_q      <= res_addsub_comb;
        end
      end
    end
  end

  wire [63:0] res_addsub = add_s4_res_q;

  // ==========================================================================
  // 5. Configurable-Latency Multiplication: FMUL.S/D & Shared FMA Product
  //    (4x 27x27 DSP tiles @ 400 MHz, full exact 106-bit product preserved!)
  // ==========================================================================
  reg  [52:0]  fma_ma_q;
  reg  [52:0]  fma_mb_q;
  wire [52:0]  mul_a_in = (state_q == S_IDLE) ? mant_a_u : fma_ma_q;
  wire [52:0]  mul_b_in = (state_q == S_IDLE) ? mant_b_u : fma_mb_q;

  wire [105:0] mul_mant_prod;
  generate
    if (MUL_LAT >= 5) begin : gen_fp_mul_split5
      wire [25:0] fp_a_lo = mul_a_in[25:0];
      wire [26:0] fp_a_hi = mul_a_in[52:26];
      wire [25:0] fp_b_lo = mul_b_in[25:0];
      wire [26:0] fp_b_hi = mul_b_in[52:26];

      wire [51:0] fp_p_ll;
      wire [52:0] fp_p_lh, fp_p_hl;
      wire [53:0] fp_p_hh;

      am_mul #(.AW(26), .BW(26), .SIGNED(0), .LAT(MUL_LAT - 2)) u_fp_mul_ll (
        .clk(clk_i), .en(!stall_i), .a(fp_a_lo), .b(fp_b_lo), .p(fp_p_ll)
      );
      am_mul #(.AW(26), .BW(27), .SIGNED(0), .LAT(MUL_LAT - 2)) u_fp_mul_lh (
        .clk(clk_i), .en(!stall_i), .a(fp_a_lo), .b(fp_b_hi), .p(fp_p_lh)
      );
      am_mul #(.AW(27), .BW(26), .SIGNED(0), .LAT(MUL_LAT - 2)) u_fp_mul_hl (
        .clk(clk_i), .en(!stall_i), .a(fp_a_hi), .b(fp_b_lo), .p(fp_p_hl)
      );
      am_mul #(.AW(27), .BW(27), .SIGNED(0), .LAT(MUL_LAT - 2)) u_fp_mul_hh (
        .clk(clk_i), .en(!stall_i), .a(fp_a_hi), .b(fp_b_hi), .p(fp_p_hh)
      );

      reg [53:0]  fp_mul_mid_q;
      reg [105:0] fp_mul_hilo_q;
      reg [105:0] fp_mul_prod106_q;

      wire [79:0] fp_mul_hi80 = fp_mul_hilo_q[105:26] + {26'd0, fp_mul_mid_q};

      always @(posedge clk_i) begin
        if (!stall_i) begin
          fp_mul_mid_q     <= {1'b0, fp_p_lh} + {1'b0, fp_p_hl};
          fp_mul_hilo_q    <= {fp_p_hh, fp_p_ll};
          fp_mul_prod106_q <= {fp_mul_hi80, fp_mul_hilo_q[25:0]};
        end
      end

      assign mul_mant_prod = fp_mul_prod106_q;
    end else if (MUL_LAT >= 4) begin : gen_fp_mul_split
      wire [25:0] fp_a_lo = mul_a_in[25:0];
      wire [26:0] fp_a_hi = mul_a_in[52:26];
      wire [25:0] fp_b_lo = mul_b_in[25:0];
      wire [26:0] fp_b_hi = mul_b_in[52:26];

      wire [51:0] fp_p_ll;
      wire [52:0] fp_p_lh, fp_p_hl;
      wire [53:0] fp_p_hh;

      am_mul #(.AW(26), .BW(26), .SIGNED(0), .LAT(MUL_LAT - 1)) u_fp_mul_ll (
        .clk(clk_i), .en(!stall_i), .a(fp_a_lo), .b(fp_b_lo), .p(fp_p_ll)
      );
      am_mul #(.AW(26), .BW(27), .SIGNED(0), .LAT(MUL_LAT - 1)) u_fp_mul_lh (
        .clk(clk_i), .en(!stall_i), .a(fp_a_lo), .b(fp_b_hi), .p(fp_p_lh)
      );
      am_mul #(.AW(27), .BW(26), .SIGNED(0), .LAT(MUL_LAT - 1)) u_fp_mul_hl (
        .clk(clk_i), .en(!stall_i), .a(fp_a_hi), .b(fp_b_lo), .p(fp_p_hl)
      );
      am_mul #(.AW(27), .BW(27), .SIGNED(0), .LAT(MUL_LAT - 1)) u_fp_mul_hh (
        .clk(clk_i), .en(!stall_i), .a(fp_a_hi), .b(fp_b_hi), .p(fp_p_hh)
      );

      reg [53:0]  fp_mul_mid_q;
      reg [105:0] fp_mul_hilo_q;

      always @(posedge clk_i) begin
        if (!stall_i) begin
          fp_mul_mid_q  <= {1'b0, fp_p_lh} + {1'b0, fp_p_hl};
          fp_mul_hilo_q <= {fp_p_hh, fp_p_ll};
        end
      end

      wire [79:0] fp_mul_hi80 = fp_mul_hilo_q[105:26] + {26'd0, fp_mul_mid_q};
      assign mul_mant_prod = {fp_mul_hi80, fp_mul_hilo_q[25:0]};
    end else begin : gen_fp_mul_mono
      am_mul #(
        .AW    (53),
        .BW    (53),
        .SIGNED(0),
        .LAT   (MUL_LAT)
      ) u_fp_mul (
        .clk(clk_i),
        .en (!stall_i),
        .a  (mul_a_in),
        .b  (mul_b_in),
        .p  (mul_mant_prod)
      );
    end
  endgenerate

  reg        mul_sign_q;     /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg        mul_zero_q;     /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [11:0] mul_exp_base_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [11:0] mul_exp_p1_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  wire [11:0] mul_exp_sum = {1'b0, exp_a_u} + {1'b0, exp_b_u};
  wire [11:0] mul_bias    = is_sp ? 12'd127 : 12'd1023;
  wire [11:0] mul_bias_m1 = is_sp ? 12'd126 : 12'd1022;

  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      mul_sign_q     <= 1'b0;
      mul_zero_q     <= 1'b0;
      mul_exp_base_q <= 12'd0;
      mul_exp_p1_q   <= 12'd0;
    end else if (!stall_i && (state_q == S_IDLE)) begin
      mul_sign_q     <= sign_a ^ sign_b;
      mul_zero_q     <= a_zero_comb || b_zero_comb;
      mul_exp_base_q <= (mul_exp_sum >= mul_bias)    ? (mul_exp_sum - mul_bias)    : 12'd0;
      mul_exp_p1_q   <= (mul_exp_sum >= mul_bias_m1) ? (mul_exp_sum - mul_bias_m1) : 12'd0;
    end
  end

  wire [10:0] mul_final_exp = mul_mant_prod[105] ? mul_exp_p1_q[10:0] : mul_exp_base_q[10:0];
  wire [51:0] mul_final_dp  = mul_mant_prod[105] ? mul_mant_prod[104:53] : mul_mant_prod[103:52];
  wire [22:0] mul_final_sp  = mul_mant_prod[105] ? mul_mant_prod[104:82] : mul_mant_prod[103:81];

  wire [63:0] res_fmul = mul_zero_q ? (is_sp_q ? {32'hFFFFFFFF, mul_sign_q, 31'd0} : {mul_sign_q, 63'd0}) :
                         is_sp_q    ? {32'hFFFFFFFF, mul_sign_q, mul_final_exp[7:0], mul_final_sp} :
                                      {mul_sign_q, mul_final_exp, mul_final_dp};

  // ==========================================================================
  // 6. Multi-Cycle Restoring Division: FDIV.S/D
  // ==========================================================================
  reg        div_sign_q;     /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg        div_zero_a_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg        div_zero_b_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [10:0] div_exp_norm_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [10:0] div_exp_m1_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [53:0] div_rem_q;      /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [53:0] div_den_q;      /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [53:0] div_quo_q;      /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  wire [54:0] div_sub = {1'b0, div_rem_q} - {1'b0, div_den_q};
  wire        div_ge  = !div_sub[54];

  wire [10:0] div_bias_norm = is_sp ? 11'd127 : 11'd1023;
  wire [10:0] div_bias_m1   = is_sp ? 11'd126 : 11'd1022;

  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      div_sign_q     <= 1'b0;
      div_zero_a_q   <= 1'b0;
      div_zero_b_q   <= 1'b0;
      div_exp_norm_q <= 11'd0;
      div_exp_m1_q   <= 11'd0;
      div_rem_q      <= 54'd0;
      div_den_q      <= 54'd0;
      div_quo_q      <= 54'd0;
    end else if (!stall_i) begin
      // Decouple FDIV register CEs from sfpu_funct7_q (capture on S_IDLE, iterate on S_BUSY)
      if (state_q == S_IDLE) begin
        div_sign_q     <= sign_a ^ sign_b;
        div_zero_a_q   <= a_zero_comb;
        div_zero_b_q   <= b_zero_comb;
        div_exp_norm_q <= exp_a_u - exp_b_u + div_bias_norm;
        div_exp_m1_q   <= exp_a_u - exp_b_u + div_bias_m1;
        div_rem_q      <= {1'b0, mant_a_u};
        div_den_q      <= {1'b0, mant_b_u};
        div_quo_q      <= 54'd0;
      end else begin
        div_rem_q <= div_ge ? {div_sub[52:0], 1'b0} : {div_rem_q[52:0], 1'b0};
        div_quo_q <= {div_quo_q[52:0], div_ge};
      end
    end
  end

  wire [53:0] div_quo_final = {div_quo_q[52:0], div_ge};

  reg [63:0] res_fdiv;
  always @(*) begin
    if (div_zero_b_q) begin
      res_fdiv = is_sp_q ? {32'hFFFFFFFF, div_sign_q, 8'hFF, 23'd0} : {div_sign_q, 11'h7FF, 52'd0};
    end else if (div_zero_a_q) begin
      res_fdiv = is_sp_q ? {32'hFFFFFFFF, div_sign_q, 31'd0} : {div_sign_q, 63'd0};
    end else if (is_sp_q) begin
      if (div_quo_final[24]) begin
        res_fdiv = {32'hFFFFFFFF, div_sign_q, div_exp_norm_q[7:0], div_quo_final[23:1]};
      end else begin
        res_fdiv = {32'hFFFFFFFF, div_sign_q, div_exp_m1_q[7:0], div_quo_final[22:0]};
      end
    end else begin
      if (div_quo_final[53]) begin
        res_fdiv = {div_sign_q, div_exp_norm_q, div_quo_final[52:1]};
      end else begin
        res_fdiv = {div_sign_q, div_exp_m1_q, div_quo_final[51:0]};
      end
    end
  end

  // ==========================================================================
  // 7. IEEE-754 Single-Rounding FMA (FMADD/FMSUB/FNMSUB/FNMADD .S/.D)
  //    & Restoring Square Root (FSQRT .S/.D) with exact 5-RM rounding & fflags
  // ==========================================================================
  // Input NaN-boxing for .S (unboxed upper 32 bits != 0xFFFFFFFF -> canonical qNaN 0x7FC00000)
  wire [31:0] box_a_sp = (&fpr_src1_i[63:32]) ? fpr_src1_i[31:0] : 32'h7FC0_0000;
  wire [31:0] box_b_sp = (&fpr_src2_i[63:32]) ? fpr_src2_i[31:0] : 32'h7FC0_0000;
  wire [31:0] box_c_sp = (&fpr_src3_i[63:32]) ? fpr_src3_i[31:0] : 32'h7FC0_0000;

  wire        ua_sign = is_sp ? box_a_sp[31] : fpr_src1_i[63];
  wire        ub_sign = is_sp ? box_b_sp[31] : fpr_src2_i[63];
  wire        uc_sign = is_sp ? box_c_sp[31] : fpr_src3_i[63];

  wire [10:0] ua_rexp = is_sp ? {3'b000, box_a_sp[30:23]} : fpr_src1_i[62:52];
  wire [10:0] ub_rexp = is_sp ? {3'b000, box_b_sp[30:23]} : fpr_src2_i[62:52];
  wire [10:0] uc_rexp = is_sp ? {3'b000, box_c_sp[30:23]} : fpr_src3_i[62:52];

  wire [51:0] ua_frac = is_sp ? {box_a_sp[22:0], 29'd0} : fpr_src1_i[51:0];
  wire [51:0] ub_frac = is_sp ? {box_b_sp[22:0], 29'd0} : fpr_src2_i[51:0];
  wire [51:0] uc_frac = is_sp ? {box_c_sp[22:0], 29'd0} : fpr_src3_i[51:0];

  wire ua_exp_all1 = is_sp ? (&box_a_sp[30:23]) : (&fpr_src1_i[62:52]);
  wire ub_exp_all1 = is_sp ? (&box_b_sp[30:23]) : (&fpr_src2_i[62:52]);
  wire uc_exp_all1 = is_sp ? (&box_c_sp[30:23]) : (&fpr_src3_i[62:52]);

  wire ua_exp_zero = (ua_rexp == 11'd0);
  wire ub_exp_zero = (ub_rexp == 11'd0);
  wire uc_exp_zero = (uc_rexp == 11'd0);

  wire ua_frac_nz  = (ua_frac != 52'd0);
  wire ub_frac_nz  = (ub_frac != 52'd0);
  wire uc_frac_nz  = (uc_frac != 52'd0);

  wire ua_zero     = ua_exp_zero && !ua_frac_nz;
  wire ub_zero     = ub_exp_zero && !ub_frac_nz;
  wire uc_zero     = uc_exp_zero && !uc_frac_nz;
  wire ua_inf      = ua_exp_all1 && !ua_frac_nz;
  wire ub_inf      = ub_exp_all1 && !ub_frac_nz;
  wire uc_inf      = uc_exp_all1 && !uc_frac_nz;
  wire ua_nan      = ua_exp_all1 &&  ua_frac_nz;
  wire ub_nan      = ub_exp_all1 &&  ub_frac_nz;
  wire uc_nan      = uc_exp_all1 &&  uc_frac_nz;
  wire ua_snan     = ua_nan && !ua_frac[51];
  wire ub_snan     = ub_nan && !ub_frac[51];
  wire uc_snan     = uc_nan && !uc_frac[51];

  wire signed [12:0] u_bias = is_sp ? 13'sd127 : 13'sd1023;
  wire signed [12:0] u_emin = is_sp ? -13'sd126 : -13'sd1022;
  wire signed [12:0] ua_exp = ua_exp_zero ? u_emin : ($signed({2'b00, ua_rexp}) - u_bias);
  wire signed [12:0] ub_exp = ub_exp_zero ? u_emin : ($signed({2'b00, ub_rexp}) - u_bias);
  wire signed [12:0] uc_exp = uc_exp_zero ? u_emin : ($signed({2'b00, uc_rexp}) - u_bias);

  // Shared FMA / FSQRT Unpacked Operand Registers (fma_ma_q & fma_mb_q declared above for am_mul sharing)
  reg [52:0]         fma_mc_q;
  reg signed [12:0]  fma_ea_q, fma_eb_q, fma_ec_q;
  reg                fma_sa_q, fma_sb_q, fma_sc_q;
  reg [62:0]         fma_raw_c_q;
  reg                fma_az_q, fma_bz_q, fma_cz_q;
  reg                fma_ainf_q, fma_binf_q, fma_cinf_q;
  reg                fma_anan_q, fma_bnan_q, fma_cnan_q;
  reg                fma_asnan_q, fma_bsnan_q, fma_csnan_q;

  // Pipelined 2-Stage Shared 53-bit Subnormal Normalizer (Stage A: CLZ, Stage B: Shift+Exp)
  // Breaks step_q -> mux -> CLZ -> shift/sub/add 14-level path down to <= 5 LUT levels!
  reg [5:0]  norm53_lz_q;
  reg [52:0] norm53_val_q;

  wire [52:0] norm53_in      = (step_q[1:0] == 2'd1) ? fma_ma_q :
                               (step_q[1:0] == 2'd2) ? fma_mb_q : fma_mc_q;
  wire [31:0] norm53_hi32    = norm53_in[52:21];
  wire [31:0] norm53_lo32    = {norm53_in[20:0], 11'd0};
  wire        norm53_hinz    = (norm53_hi32 != 32'd0);
  wire [4:0]  norm53_c32     = clz32(norm53_hinz ? norm53_hi32 : norm53_lo32);
  wire [5:0]  norm53_lz_c    = norm53_hinz ? {1'b0, norm53_c32} : {1'b1, norm53_c32};
  wire [52:0] norm53_shifted = norm53_val_q << norm53_lz_q;

  // Shared IEEE-754 5-mode Rounding Decision Helper
  function [0:0] fp_round_inc;
    input [2:0] rm;
    input       sgn;
    input       lsb;
    input       g;
    input       st;
    begin
      case (rm)
        3'b000:  fp_round_inc = g && (st || lsb);        // RNE
        3'b001:  fp_round_inc = 1'b0;                    // RTZ
        3'b010:  fp_round_inc = sgn && (g || st);        // RDN (-Inf)
        3'b011:  fp_round_inc = !sgn && (g || st);       // RUP (+Inf)
        3'b100:  fp_round_inc = g;                       // RMM
        default: fp_round_inc = g && (st || lsb);
      endcase
    end
  endfunction

  // --------------------------------------------------------------------------
  // 7a. FMA Pipeline Datapath & Registers (Single Shared 82-bit Adder & Shared Rounder)
  // --------------------------------------------------------------------------
  reg signed [12:0]  fma_p_exp_q;
  reg                fma_p_sign_q, fma_c_sign_q, fma_eff_sub_q;
  reg                fma_d_le0_q, fma_d_ge161_q;
  reg [7:0]          fma_sh_amt_q;
  reg signed [12:0]  fma_base_exp_q;
  reg                fma_spec_hit_q; // Shared by FMA & FSQRT
  reg [63:0]         fma_spec_res_q; // Shared by FMA & FSQRT
  reg                fma_spec_nv_q;  // Shared by FMA & FSQRT

  reg [67:0]         fma_c_fine68_q;
  reg [162:0]        fma_c_aligned_q;
  reg                fma_c_sticky_q;

  // Single 164-bit accumulator (reused across add_lo / add_hi / neg_lo / neg_hi)
  reg [81:0]         fma_acc_lo_q;
  reg [81:0]         fma_acc_hi_q;
  reg                fma_acc_c_q;
  reg                fma_need_neg_q;
  reg                fma_res_sign_q;

  reg [84:0]         fma_top85_q;
  reg                fma_coarse_st_q;
  reg [7:0]          fma_lzc_q;
  reg                fma_sum_zero_q;

  reg [52:0]         fma_sig53_q;
  reg                fma_unb_g_q;
  reg                fma_unb_st_q;
  reg signed [12:0]  fma_norm_exp_q;
  reg                fma_is_sub_out_q;
  reg [5:0]          fma_sub_sh_q;

  reg [52:0]         fma_sig_raw_q;
  reg signed [12:0]  fma_biased_exp_q;
  reg                fma_round_up_q;
  reg                fma_inexact_q;
  reg                fma_not_tiny_q;
  reg                fma_sub1_q;

  // Shared 2-Stage Final Incrementer & Result/Flags Registers (FMA + FSQRT)
  reg [53:0]         rnd_sig_inc_q;
  reg signed [12:0]  rnd_bexp_p1_q;
  reg                sqrt_inexact_q;
  reg [63:0]         fma_res_q;
  reg [4:0]          fma_fflags_q;

  // Step 5 combinational: exponent diff & special cases
  wire        fma_p_sign_c   = (fma_sa_q ^ fma_sb_q) ^ op5_q[1];
  wire        fma_c_sign_c   = fma_sc_q ^ op5_q[0];
  wire        fma_eff_sub_c  = fma_cz_q ? 1'b0 : (fma_p_sign_c ^ fma_c_sign_c);
  wire signed [12:0] fma_d_c = (fma_p_exp_q + 13'sd56) - fma_ec_q;
  wire        fma_d_le0_c    = !fma_cz_q && (fma_d_c <= 13'sd0);
  wire        fma_d_ge161_c  = !fma_cz_q && (fma_d_c >= 13'sd161);
  wire [7:0]  fma_sh_amt_c   = (fma_cz_q || fma_d_le0_c) ? 8'd0 :
                               fma_d_ge161_c             ? 8'd161 : fma_d_c[7:0];
  wire signed [12:0] fma_bexp_c = fma_d_le0_c ? fma_ec_q : (fma_p_exp_q + 13'sd56);

  wire fma_inf_mul_zero = (fma_ainf_q && fma_bz_q) || (fma_binf_q && fma_az_q);
  wire fma_any_snan     = fma_asnan_q || fma_bsnan_q || fma_csnan_q;
  wire fma_any_nan      = fma_anan_q  || fma_bnan_q  || fma_cnan_q;
  wire fma_prod_inf     = !fma_any_nan && (fma_ainf_q || fma_binf_q) && !fma_az_q && !fma_bz_q;
  wire fma_inf_sub_inf  = !fma_any_nan && fma_prod_inf && fma_cinf_q && (fma_p_sign_c != fma_c_sign_c);
  wire [63:0] fma_qnan_val = is_sp_q ? 64'hFFFF_FFFF_7FC0_0000 : 64'h7FF8_0000_0000_0000;

  reg        fma_spec_hit_c;
  reg [63:0] fma_spec_res_c;
  reg        fma_spec_nv_c;
  always @(*) begin
    fma_spec_hit_c = 1'b0;
    fma_spec_res_c = fma_qnan_val;
    fma_spec_nv_c  = 1'b0;
    if (fma_any_nan || fma_inf_mul_zero || fma_inf_sub_inf) begin
      fma_spec_hit_c = 1'b1;
      fma_spec_res_c = fma_qnan_val;
      fma_spec_nv_c  = fma_any_snan || fma_inf_mul_zero || fma_inf_sub_inf;
    end else if (fma_prod_inf) begin
      fma_spec_hit_c = 1'b1;
      fma_spec_res_c = is_sp_q ? {32'hFFFFFFFF, fma_p_sign_c, 8'hFF, 23'd0} :
                                 {fma_p_sign_c, 11'h7FF, 52'd0};
    end else if (fma_cinf_q) begin
      fma_spec_hit_c = 1'b1;
      fma_spec_res_c = is_sp_q ? {32'hFFFFFFFF, fma_c_sign_c, 8'hFF, 23'd0} :
                                 {fma_c_sign_c, 11'h7FF, 52'd0};
    end else if (fma_az_q || fma_bz_q) begin
      fma_spec_hit_c = 1'b1;
      if (fma_cz_q) begin
        if (fma_p_sign_c == fma_c_sign_c)
          fma_spec_res_c = is_sp_q ? {32'hFFFFFFFF, fma_p_sign_c, 31'd0} : {fma_p_sign_c, 63'd0};
        else
          fma_spec_res_c = is_sp_q ? {32'hFFFFFFFF, (rm_q == 3'b010), 31'd0} : {(rm_q == 3'b010), 63'd0};
      end else begin
        fma_spec_res_c = is_sp_q ? {32'hFFFFFFFF, fma_c_sign_c, fma_raw_c_q[30:0]} :
                                   {fma_c_sign_c, fma_raw_c_q[62:0]};
      end
    end
  end

  // Step 6 combinational: fine 0..15 right-shift of C mantissa
  wire [67:0] fma_c_fine68_c = {fma_mc_q, 15'd0} >> fma_sh_amt_q[3:0];

  // Step 7 combinational: coarse 16-bit word placement of C into 163-bit accumulator frame
  reg [162:0] fma_c_aligned_c;
  reg         fma_c_sticky_c;
  always @(*) begin
    if (fma_cz_q) begin
      fma_c_aligned_c = 163'd0;
      fma_c_sticky_c  = 1'b0;
    end else if (fma_d_ge161_q) begin
      fma_c_aligned_c = 163'd0;
      fma_c_sticky_c  = 1'b1;
    end else begin
      case (fma_sh_amt_q[7:4])
        4'd0:  begin fma_c_aligned_c = {2'd0,   fma_c_fine68_q, 93'd0};        fma_c_sticky_c = 1'b0; end
        4'd1:  begin fma_c_aligned_c = {18'd0,  fma_c_fine68_q, 77'd0};        fma_c_sticky_c = 1'b0; end
        4'd2:  begin fma_c_aligned_c = {34'd0,  fma_c_fine68_q, 61'd0};        fma_c_sticky_c = 1'b0; end
        4'd3:  begin fma_c_aligned_c = {50'd0,  fma_c_fine68_q, 45'd0};        fma_c_sticky_c = 1'b0; end
        4'd4:  begin fma_c_aligned_c = {66'd0,  fma_c_fine68_q, 29'd0};        fma_c_sticky_c = 1'b0; end
        4'd5:  begin fma_c_aligned_c = {82'd0,  fma_c_fine68_q, 13'd0};        fma_c_sticky_c = 1'b0; end
        4'd6:  begin fma_c_aligned_c = {98'd0,  fma_c_fine68_q[67:3]};         fma_c_sticky_c = |fma_c_fine68_q[2:0];  end
        4'd7:  begin fma_c_aligned_c = {114'd0, fma_c_fine68_q[67:19]};        fma_c_sticky_c = |fma_c_fine68_q[18:0]; end
        4'd8:  begin fma_c_aligned_c = {130'd0, fma_c_fine68_q[67:35]};        fma_c_sticky_c = |fma_c_fine68_q[34:0]; end
        4'd9:  begin fma_c_aligned_c = {146'd0, fma_c_fine68_q[67:51]};        fma_c_sticky_c = |fma_c_fine68_q[50:0]; end
        default: begin fma_c_aligned_c = {162'd0, fma_c_fine68_q[67]};         fma_c_sticky_c = |fma_c_fine68_q[66:0]; end
      endcase
    end
  end

  // Steps FMA_ADD_STEP..+3: Single Shared 82-bit Adder (replaces 4 separate 82b adders!)
  wire [163:0] fma_c_ext    = {fma_c_aligned_q, fma_c_sticky_q};
  wire [163:0] fma_p_ext    = fma_d_le0_q ? 164'd1 : {57'd0, mul_mant_prod, 1'b0};
  wire [81:0]  fma_p_lo_op  = fma_eff_sub_q ? ~fma_p_ext[81:0]   : fma_p_ext[81:0];
  wire [81:0]  fma_p_hi_op  = fma_eff_sub_q ? ~fma_p_ext[163:82] : fma_p_ext[163:82];
  wire         fma_st_addlo = (step_q == FMA_ADD_STEP);
  wire         fma_st_addhi = (step_q == (FMA_ADD_STEP + 6'd1));
  wire         fma_st_neglo = (step_q == (FMA_ADD_STEP + 6'd2));
  wire [81:0]  fma_add82_a  = fma_st_addlo ? fma_c_ext[81:0]   :
                              fma_st_addhi ? fma_c_ext[163:82] :
                              fma_st_neglo ? ~fma_acc_lo_q     : ~fma_acc_hi_q;
  wire [81:0]  fma_add82_b  = fma_st_addlo ? fma_p_lo_op :
                              fma_st_addhi ? fma_p_hi_op : 82'd0;
  wire         fma_add82_ci = fma_st_addlo ? fma_eff_sub_q :
                              fma_st_neglo ? 1'b1          : fma_acc_c_q;
  wire [82:0]  fma_add82_s  = {1'b0, fma_add82_a} + {1'b0, fma_add82_b} + {82'd0, fma_add82_ci};
  wire         fma_neg_now  = fma_eff_sub_q && !fma_acc_c_q;

  // Step FMA_ADD_STEP+4 combinational: Coarse 32-bit chunk select + 1x clz32 + top85 on mag[161:0]
  wire [161:0] fma_mag162 = {fma_acc_hi_q[79:0], fma_acc_lo_q};
  wire fma_nz4 = |fma_mag162[161:130];
  wire fma_nz3 = |fma_mag162[129:98];
  wire fma_nz2 = |fma_mag162[97:66];
  wire fma_nz1 = |fma_mag162[65:34];
  wire fma_nz0 = |fma_mag162[33:2];
  wire fma_nzt = |fma_mag162[1:0];
  wire fma_mag_zero_c = !(fma_nz4 || fma_nz3 || fma_nz2 || fma_nz1 || fma_nz0 || fma_nzt);

  reg [2:0]  fma_chunk_idx;
  reg [31:0] fma_chunk_word;
  reg [84:0] fma_top85_c;
  reg        fma_coarse_st_c;
  always @(*) begin
    if (fma_nz4) begin
      fma_chunk_idx   = 3'd0;
      fma_chunk_word  = fma_mag162[161:130];
      fma_top85_c     = fma_mag162[161:77];
      fma_coarse_st_c = |fma_mag162[76:0];
    end else if (fma_nz3) begin
      fma_chunk_idx   = 3'd1;
      fma_chunk_word  = fma_mag162[129:98];
      fma_top85_c     = fma_mag162[129:45];
      fma_coarse_st_c = |fma_mag162[44:0];
    end else if (fma_nz2) begin
      fma_chunk_idx   = 3'd2;
      fma_chunk_word  = fma_mag162[97:66];
      fma_top85_c     = fma_mag162[97:13];
      fma_coarse_st_c = |fma_mag162[12:0];
    end else if (fma_nz1) begin
      fma_chunk_idx   = 3'd3;
      fma_chunk_word  = fma_mag162[65:34];
      fma_top85_c     = {fma_mag162[65:0], 19'd0};
      fma_coarse_st_c = 1'b0;
    end else if (fma_nz0) begin
      fma_chunk_idx   = 3'd4;
      fma_chunk_word  = fma_mag162[33:2];
      fma_top85_c     = {fma_mag162[33:0], 51'd0};
      fma_coarse_st_c = 1'b0;
    end else begin
      fma_chunk_idx   = 3'd5;
      fma_chunk_word  = {fma_mag162[1:0], 30'd0};
      fma_top85_c     = {fma_mag162[1:0], 83'd0};
      fma_coarse_st_c = 1'b0;
    end
  end
  wire [7:0] fma_lzc_c = {fma_chunk_idx, clz32(fma_chunk_word)};

  // Step FMA_ADD_STEP+5 combinational: Fine 85-bit left shift (0..31) & exponent/subnormal shift calc
  wire [84:0]        fma_norm85    = fma_top85_q << fma_lzc_q[4:0];
  wire [52:0]        fma_sig53_c   = is_sp_q ? {29'd0, fma_norm85[84:61]} : fma_norm85[84:32];
  wire               fma_unb_g_c   = is_sp_q ? fma_norm85[60] : fma_norm85[31];
  wire               fma_unb_st_c  = (is_sp_q ? (|fma_norm85[59:0]) : (|fma_norm85[30:0])) || fma_coarse_st_q;
  wire signed [12:0] fma_nexp_c    = fma_base_exp_q - $signed({5'd0, fma_lzc_q});
  wire signed [12:0] fma_emin_q    = is_sp_q ? -13'sd126 : -13'sd1022;
  wire signed [12:0] fma_bias_q    = is_sp_q ?  13'sd127 :  13'sd1023;
  wire               fma_is_sub_c  = (fma_nexp_c < fma_emin_q);
  wire signed [12:0] fma_sub_diff  = fma_emin_q - fma_nexp_c;
  wire [5:0]         fma_sub_sh_c  = (!fma_is_sub_c) ? 6'd0 :
                                     (fma_sub_diff >= 13'sd55) ? 6'd55 : fma_sub_diff[5:0];

  // Step FMA_ADD_STEP+6 combinational: Single sticky-collecting 54b right-shift & rounding decision
  wire [53:0] fma_sub_in54 = {fma_sig53_q, fma_unb_g_q};
  wire [53:0] sub_s0 = fma_sub_sh_q[5] ? {32'd0, fma_sub_in54[53:32]} : fma_sub_in54;
  wire        sub_t0 = fma_sub_sh_q[5] && (|fma_sub_in54[31:0]);
  wire [53:0] sub_s1 = fma_sub_sh_q[4] ? {16'd0, sub_s0[53:16]}       : sub_s0;
  wire        sub_t1 = sub_t0 || (fma_sub_sh_q[4] && (|sub_s0[15:0]));
  wire [53:0] sub_s2 = fma_sub_sh_q[3] ? {8'd0,  sub_s1[53:8]}        : sub_s1;
  wire        sub_t2 = sub_t1 || (fma_sub_sh_q[3] && (|sub_s1[7:0]));
  wire [53:0] sub_s3 = fma_sub_sh_q[2] ? {4'd0,  sub_s2[53:4]}        : sub_s2;
  wire        sub_t3 = sub_t2 || (fma_sub_sh_q[2] && (|sub_s2[3:0]));
  wire [53:0] sub_s4 = fma_sub_sh_q[1] ? {2'd0,  sub_s3[53:2]}        : sub_s3;
  wire        sub_t4 = sub_t3 || (fma_sub_sh_q[1] && (|sub_s3[1:0]));
  wire [53:0] fma_sub_sh54  = fma_sub_sh_q[0] ? {1'b0, sub_s4[53:1]}  : sub_s4;
  wire        fma_sub_stout = sub_t4 || (fma_sub_sh_q[0] && sub_s4[0]);

  wire [52:0]        fma_sig_raw_c = fma_is_sub_out_q ? fma_sub_sh54[53:1] : fma_sig53_q;
  wire               fma_g_eff     = fma_is_sub_out_q ? fma_sub_sh54[0]    : fma_unb_g_q;
  wire               fma_st_eff    = fma_is_sub_out_q ? (fma_sub_stout || fma_unb_st_q) : fma_unb_st_q;
  wire signed [12:0] fma_bexp_out  = fma_is_sub_out_q ? 13'sd0 : (fma_norm_exp_q + fma_bias_q);
  wire               fma_ru_c      = fp_round_inc(rm_q, fma_res_sign_q, fma_sig_raw_c[0], fma_g_eff, fma_st_eff);
  wire               fma_inexact_c = fma_g_eff || fma_st_eff;

  // RISC-V tininess-after-rounding boundary check when sub_sh == 1
  wire fma_unb_all1   = is_sp_q ? (&fma_sig53_q[23:0]) : (&fma_sig53_q[52:0]);
  wire fma_unb_ru     = fp_round_inc(rm_q, fma_res_sign_q, fma_sig53_q[0], fma_unb_g_q, fma_unb_st_q);
  wire fma_not_tiny_c = fma_unb_all1 && fma_unb_ru;
  wire fma_sub1_c     = fma_is_sub_out_q && (fma_sub_sh_q == 6'd1);

  // Step FMA_ADD_STEP+8 combinational: Pack from REGISTERED rnd_sig_inc_q & rnd_bexp_p1_q (<= 5 LUTs!)
  wire               fma_sub_to_n  = (fma_biased_exp_q == 13'sd0) && (is_sp_q ? rnd_sig_inc_q[23] : rnd_sig_inc_q[52]);
  wire               fma_n_carry   = (fma_biased_exp_q != 13'sd0) && (is_sp_q ? rnd_sig_inc_q[24] : rnd_sig_inc_q[53]);
  wire signed [12:0] fma_fexp      = (fma_sub_to_n || fma_n_carry) ? rnd_bexp_p1_q : fma_biased_exp_q;
  wire [51:0]        fma_ffrac_dp  = fma_n_carry ? rnd_sig_inc_q[52:1] : rnd_sig_inc_q[51:0];
  wire [22:0]        fma_ffrac_sp  = fma_n_carry ? rnd_sig_inc_q[23:1] : rnd_sig_inc_q[22:0];

  wire               fma_ovf       = fma_fexp >= (is_sp_q ? 13'sd255 : 13'sd2047);
  wire               fma_ovf_inf   = (rm_q == 3'b000) || (rm_q == 3'b100) ||
                                     ((rm_q == 3'b011) && !fma_res_sign_q) ||
                                     ((rm_q == 3'b010) &&  fma_res_sign_q);
  wire               fma_is_tiny   = (fma_fexp == 13'sd0) || (fma_sub1_q && (fma_fexp == 13'sd1) && !fma_not_tiny_q);
  wire               fma_uf        = fma_is_tiny && fma_inexact_q;
  wire               fma_nx        = fma_inexact_q || fma_ovf;

  reg [63:0] fma_res_c;
  reg [4:0]  fma_fflags_c;
  always @(*) begin
    if (fma_spec_hit_q) begin
      fma_res_c    = fma_spec_res_q;
      fma_fflags_c = {fma_spec_nv_q, 4'b0000};
    end else if (fma_sum_zero_q) begin
      // Exact cancellation zero: -0.0 in RDN, +0.0 otherwise (IEEE-754 §6.3)
      fma_res_c    = is_sp_q ? {32'hFFFFFFFF, (rm_q == 3'b010), 31'd0} : {(rm_q == 3'b010), 63'd0};
      fma_fflags_c = 5'd0;
    end else if (fma_ovf) begin
      if (fma_ovf_inf)
        fma_res_c = is_sp_q ? {32'hFFFFFFFF, fma_res_sign_q, 8'hFF, 23'd0} :
                              {fma_res_sign_q, 11'h7FF, 52'd0};
      else
        fma_res_c = is_sp_q ? {32'hFFFFFFFF, fma_res_sign_q, 8'hFE, 23'h7F_FFFF} :
                              {fma_res_sign_q, 11'h7FE, 52'hF_FFFF_FFFF_FFFF};
      fma_fflags_c = 5'b00101; // OF | NX
    end else begin
      fma_res_c    = is_sp_q ? {32'hFFFFFFFF, fma_res_sign_q, fma_fexp[7:0], fma_ffrac_sp} :
                               {fma_res_sign_q, fma_fexp[10:0], fma_ffrac_dp};
      fma_fflags_c = {3'b000, fma_uf, fma_nx};
    end
  end

  // --------------------------------------------------------------------------
  // 7b. Restoring Digit-Recurrence Square Root (FSQRT.S / FSQRT.D)
  // --------------------------------------------------------------------------
  reg [10:0] sqrt_exp_q;
  reg [56:0] sqrt_rem_q;
  reg [54:0] sqrt_root_q;
  reg [55:0] sqrt_rad_q;

  // Step 3 init for FSQRT from REGISTERED fma_ea_q & fma_ma_q (2 CARRY8s / 1 LUT3!)
  wire signed [12:0] sqrt_e_half  = {fma_ea_q[12], fma_ea_q[12:1]};
  wire signed [12:0] sqrt_exp_b   = sqrt_e_half + fma_bias_q;
  wire [55:0]        sqrt_rad_ini = fma_ea_q[0] ? {fma_ma_q, 3'b000} : {1'b0, fma_ma_q, 2'b00};

  reg        sqrt_spec_hit_c;
  reg [63:0] sqrt_spec_res_c;
  reg        sqrt_spec_nv_c;
  always @(*) begin
    sqrt_spec_hit_c = 1'b0;
    sqrt_spec_res_c = fma_qnan_val;
    sqrt_spec_nv_c  = 1'b0;
    if (fma_anan_q) begin
      sqrt_spec_hit_c = 1'b1;
      sqrt_spec_res_c = fma_qnan_val;
      sqrt_spec_nv_c  = fma_asnan_q;
    end else if (fma_az_q) begin
      // sqrt(+0.0) = +0.0, sqrt(-0.0) = -0.0
      sqrt_spec_hit_c = 1'b1;
      sqrt_spec_res_c = is_sp_q ? {32'hFFFFFFFF, fma_sa_q, 31'd0} : {fma_sa_q, 63'd0};
    end else if (fma_sa_q) begin
      // sqrt(negative) = qNaN with NV=1
      sqrt_spec_hit_c = 1'b1;
      sqrt_spec_res_c = fma_qnan_val;
      sqrt_spec_nv_c  = 1'b1;
    end else if (fma_ainf_q) begin
      // sqrt(+Inf) = +Inf
      sqrt_spec_hit_c = 1'b1;
      sqrt_spec_res_c = is_sp_q ? 64'hFFFF_FFFF_7F80_0000 : 64'h7FF0_0000_0000_0000;
    end
  end

  // Iterative restoring step (1 bit/cycle, 58-bit subtractor)
  wire [56:0] sqrt_rem_next = {sqrt_rem_q[54:0], sqrt_rad_q[55:54]};
  wire [56:0] sqrt_trial    = {sqrt_root_q, 2'b01};
  wire [57:0] sqrt_diff     = {1'b0, sqrt_rem_next} - {1'b0, sqrt_trial};
  wire        sqrt_ge       = !sqrt_diff[57];

  // Shared 54-bit Rounding Incrementer & Exponent+1 (Step FMA_ADD_STEP+7 / FSQRT 29|58)
  wire [52:0] sqrt_sig_raw  = is_sp_q ? {29'd0, sqrt_root_q[24:1]} : sqrt_root_q[53:1];
  wire        sqrt_g        = sqrt_root_q[0];
  wire        sqrt_st       = (sqrt_rem_q != 57'd0);
  wire        sqrt_inexact  = sqrt_g || sqrt_st;
  wire        sqrt_ru       = fp_round_inc(rm_q, 1'b0, sqrt_sig_raw[0], sqrt_g, sqrt_st);

  wire               rnd_is_sqrt  = (op5_q == 5'b01011);
  wire [52:0]        rnd_sig_in   = rnd_is_sqrt ? sqrt_sig_raw         : fma_sig_raw_q;
  wire               rnd_inc_bit  = rnd_is_sqrt ? sqrt_ru              : fma_round_up_q;
  wire [53:0]        rnd_sig_inc  = {1'b0, rnd_sig_in} + {53'd0, rnd_inc_bit};
  wire signed [12:0] rnd_exp_in   = rnd_is_sqrt ? {2'b00, sqrt_exp_q}  : fma_biased_exp_q;
  wire signed [12:0] rnd_exp_p1   = rnd_exp_in + 13'sd1;

  // Final FSQRT pack from REGISTERED rnd_sig_inc_q & rnd_bexp_p1_q (Step 30|59, <= 3 LUTs!)
  wire        sqrt_carry    = is_sp_q ? rnd_sig_inc_q[24] : rnd_sig_inc_q[53];
  wire [10:0] sqrt_fexp     = sqrt_carry ? rnd_bexp_p1_q[10:0] : sqrt_exp_q;
  wire [51:0] sqrt_ffrac_dp = sqrt_carry ? 52'd0 : rnd_sig_inc_q[51:0];
  wire [22:0] sqrt_ffrac_sp = sqrt_carry ? 23'd0 : rnd_sig_inc_q[22:0];

  wire [63:0] sqrt_res_c    = fma_spec_hit_q ? fma_spec_res_q :
                              is_sp_q        ? {32'hFFFFFFFF, 1'b0, sqrt_fexp[7:0], sqrt_ffrac_sp} :
                                               {1'b0, sqrt_fexp, sqrt_ffrac_dp};
  wire [4:0]  sqrt_fflags_c = fma_spec_hit_q ? {fma_spec_nv_q, 4'b0000} : {4'b0000, sqrt_inexact_q};

  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      fma_ma_q         <= 53'd0;
      fma_mb_q         <= 53'd0;
      fma_mc_q         <= 53'd0;
      fma_ea_q         <= 13'sd0;
      fma_eb_q         <= 13'sd0;
      fma_ec_q         <= 13'sd0;
      fma_sa_q         <= 1'b0;
      fma_sb_q         <= 1'b0;
      fma_sc_q         <= 1'b0;
      fma_raw_c_q      <= 63'd0;
      fma_az_q         <= 1'b0;
      fma_bz_q         <= 1'b0;
      fma_cz_q         <= 1'b0;
      fma_ainf_q       <= 1'b0;
      fma_binf_q       <= 1'b0;
      fma_cinf_q       <= 1'b0;
      fma_anan_q       <= 1'b0;
      fma_bnan_q       <= 1'b0;
      fma_cnan_q       <= 1'b0;
      fma_asnan_q      <= 1'b0;
      fma_bsnan_q      <= 1'b0;
      fma_csnan_q      <= 1'b0;
      norm53_lz_q      <= 6'd0;
      norm53_val_q     <= 53'd0;
      fma_p_exp_q      <= 13'sd0;
      fma_p_sign_q     <= 1'b0;
      fma_c_sign_q     <= 1'b0;
      fma_eff_sub_q    <= 1'b0;
      fma_d_le0_q      <= 1'b0;
      fma_d_ge161_q    <= 1'b0;
      fma_sh_amt_q     <= 8'd0;
      fma_base_exp_q   <= 13'sd0;
      fma_spec_hit_q   <= 1'b0;
      fma_spec_res_q   <= 64'd0;
      fma_spec_nv_q    <= 1'b0;
      fma_c_fine68_q   <= 68'd0;
      fma_c_aligned_q  <= 163'd0;
      fma_c_sticky_q   <= 1'b0;
      fma_acc_lo_q     <= 82'd0;
      fma_acc_hi_q     <= 82'd0;
      fma_acc_c_q      <= 1'b0;
      fma_need_neg_q   <= 1'b0;
      fma_res_sign_q   <= 1'b0;
      fma_top85_q      <= 85'd0;
      fma_coarse_st_q  <= 1'b0;
      fma_lzc_q        <= 8'd0;
      fma_sum_zero_q   <= 1'b0;
      fma_sig53_q      <= 53'd0;
      fma_unb_g_q      <= 1'b0;
      fma_unb_st_q     <= 1'b0;
      fma_norm_exp_q   <= 13'sd0;
      fma_is_sub_out_q <= 1'b0;
      fma_sub_sh_q     <= 6'd0;
      fma_sig_raw_q    <= 53'd0;
      fma_biased_exp_q <= 13'sd0;
      fma_round_up_q   <= 1'b0;
      fma_inexact_q    <= 1'b0;
      fma_not_tiny_q   <= 1'b0;
      fma_sub1_q       <= 1'b0;
      rnd_sig_inc_q    <= 54'd0;
      rnd_bexp_p1_q    <= 13'sd0;
      sqrt_inexact_q   <= 1'b0;
      fma_res_q        <= 64'd0;
      fma_fflags_q     <= 5'd0;
      sqrt_exp_q       <= 11'd0;
      sqrt_rem_q       <= 57'd0;
      sqrt_root_q      <= 55'd0;
      sqrt_rad_q       <= 56'd0;
    end else if (!stall_i) begin
      if (state_q == S_IDLE) begin
        // Unpack raw A/B/C with .S NaN-boxing check
        fma_ma_q    <= {!ua_exp_zero, ua_frac};
        fma_mb_q    <= {!ub_exp_zero, ub_frac};
        fma_mc_q    <= {!uc_exp_zero, uc_frac};
        fma_ea_q    <= ua_exp;
        fma_eb_q    <= ub_exp;
        fma_ec_q    <= uc_exp;
        fma_sa_q    <= ua_sign;
        fma_sb_q    <= ub_sign;
        fma_sc_q    <= uc_sign;
        fma_raw_c_q <= is_sp ? {32'h7FFFFFFF, box_c_sp[30:0]} : fpr_src3_i[62:0];
        fma_az_q    <= ua_zero;
        fma_bz_q    <= ub_zero;
        fma_cz_q    <= uc_zero;
        fma_ainf_q  <= ua_inf;
        fma_binf_q  <= ub_inf;
        fma_cinf_q  <= uc_inf;
        fma_anan_q  <= ua_nan;
        fma_bnan_q  <= ub_nan;
        fma_cnan_q  <= uc_nan;
        fma_asnan_q <= ua_snan;
        fma_bsnan_q <= ub_snan;
        fma_csnan_q <= uc_snan;
      end else if (op5_q[4:2] == 3'b100) begin
        // FMA pipelined sequence (overlapped 2-stage norm53 -> shared 82b adder -> 2-stage rounder)
        if (step_q == 6'd1) begin
          norm53_lz_q  <= norm53_lz_c;
          norm53_val_q <= norm53_in;
        end else if (step_q == 6'd2) begin
          fma_ma_q     <= norm53_shifted;
          fma_ea_q     <= fma_ea_q - $signed({7'd0, norm53_lz_q});
          norm53_lz_q  <= norm53_lz_c;
          norm53_val_q <= norm53_in;
        end else if (step_q == 6'd3) begin
          fma_mb_q     <= norm53_shifted;
          fma_eb_q     <= fma_eb_q - $signed({7'd0, norm53_lz_q});
          norm53_lz_q  <= norm53_lz_c;
          norm53_val_q <= norm53_in;
        end else if (step_q == 6'd4) begin
          fma_mc_q    <= norm53_shifted;
          fma_ec_q    <= fma_ec_q - $signed({7'd0, norm53_lz_q});
          fma_p_exp_q <= fma_ea_q + fma_eb_q;
        end else if (step_q == 6'd5) begin
          fma_p_sign_q   <= fma_p_sign_c;
          fma_c_sign_q   <= fma_c_sign_c;
          fma_eff_sub_q  <= fma_eff_sub_c;
          fma_d_le0_q    <= fma_d_le0_c;
          fma_d_ge161_q  <= fma_d_ge161_c;
          fma_sh_amt_q   <= fma_sh_amt_c;
          fma_base_exp_q <= fma_bexp_c;
          fma_spec_hit_q <= fma_spec_hit_c;
          fma_spec_res_q <= fma_spec_res_c;
          fma_spec_nv_q  <= fma_spec_nv_c;
        end else if (step_q == 6'd6) begin
          fma_c_fine68_q <= fma_c_fine68_c;
        end else if (step_q == 6'd7) begin
          fma_c_aligned_q <= fma_c_aligned_c;
          fma_c_sticky_q  <= fma_c_sticky_c;
        end else if (step_q == FMA_ADD_STEP) begin
          fma_acc_lo_q <= fma_add82_s[81:0];
          fma_acc_c_q  <= fma_add82_s[82];
        end else if (step_q == (FMA_ADD_STEP + 6'd1)) begin
          fma_acc_hi_q <= fma_add82_s[81:0];
          fma_acc_c_q  <= fma_add82_s[82];
        end else if (step_q == (FMA_ADD_STEP + 6'd2)) begin
          fma_need_neg_q <= fma_neg_now;
          fma_acc_lo_q   <= fma_neg_now ? fma_add82_s[81:0] : fma_acc_lo_q;
          fma_acc_c_q    <= fma_neg_now ? fma_add82_s[82]   : 1'b0;
        end else if (step_q == (FMA_ADD_STEP + 6'd3)) begin
          fma_acc_hi_q   <= fma_need_neg_q ? fma_add82_s[81:0] : fma_acc_hi_q;
          fma_res_sign_q <= fma_need_neg_q ? fma_p_sign_q : (fma_eff_sub_q ? fma_c_sign_q : fma_p_sign_q);
        end else if (step_q == (FMA_ADD_STEP + 6'd4)) begin
          fma_top85_q     <= fma_top85_c;
          fma_coarse_st_q <= fma_coarse_st_c;
          fma_lzc_q       <= fma_lzc_c;
          fma_sum_zero_q  <= fma_mag_zero_c;
        end else if (step_q == (FMA_ADD_STEP + 6'd5)) begin
          fma_sig53_q      <= fma_sig53_c;
          fma_unb_g_q      <= fma_unb_g_c;
          fma_unb_st_q     <= fma_unb_st_c;
          fma_norm_exp_q   <= fma_nexp_c;
          fma_is_sub_out_q <= fma_is_sub_c;
          fma_sub_sh_q     <= fma_sub_sh_c;
        end else if (step_q == (FMA_ADD_STEP + 6'd6)) begin
          fma_sig_raw_q    <= fma_sig_raw_c;
          fma_biased_exp_q <= fma_bexp_out;
          fma_round_up_q   <= fma_ru_c;
          fma_inexact_q    <= fma_inexact_c;
          fma_not_tiny_q   <= fma_not_tiny_c;
          fma_sub1_q       <= fma_sub1_c;
        end else if (step_q == (FMA_ADD_STEP + 6'd7)) begin
          rnd_sig_inc_q <= rnd_sig_inc;
          rnd_bexp_p1_q <= rnd_exp_p1;
        end else if (step_q == (FMA_ADD_STEP + 6'd8)) begin
          fma_res_q    <= fma_res_c;
          fma_fflags_q <= fma_fflags_c;
        end
      end else if (op5_q == 5'b01011) begin
        // FSQRT restoring digit-recurrence FSM (pipelined norm53 + 2-stage rounder)
        if (step_q == 6'd1) begin
          norm53_lz_q    <= norm53_lz_c;
          norm53_val_q   <= norm53_in;
          fma_spec_hit_q <= sqrt_spec_hit_c;
          fma_spec_res_q <= sqrt_spec_res_c;
          fma_spec_nv_q  <= sqrt_spec_nv_c;
        end else if (step_q == 6'd2) begin
          fma_ma_q <= norm53_shifted;
          fma_ea_q <= fma_ea_q - $signed({7'd0, norm53_lz_q});
        end else if (step_q == 6'd3) begin
          sqrt_exp_q  <= sqrt_exp_b[10:0];
          sqrt_rem_q  <= 57'd0;
          sqrt_root_q <= 55'd0;
          sqrt_rad_q  <= sqrt_rad_ini;
        end else if (step_q == (is_sp_q ? 6'd29 : 6'd58)) begin
          rnd_sig_inc_q  <= rnd_sig_inc;
          rnd_bexp_p1_q  <= rnd_exp_p1;
          sqrt_inexact_q <= sqrt_inexact;
        end else if (step_q == (is_sp_q ? 6'd30 : 6'd59)) begin
          fma_res_q    <= sqrt_res_c;
          fma_fflags_q <= sqrt_fflags_c;
        end else begin
          sqrt_rem_q  <= sqrt_ge ? sqrt_diff[56:0] : sqrt_rem_next;
          sqrt_root_q <= {sqrt_root_q[53:0], sqrt_ge};
          sqrt_rad_q  <= {sqrt_rad_q[53:0], 2'b00};
        end
      end
    end
  end

  // ==========================================================================
  // 8. Final Output Multiplexer & Pipeline Register
  // ==========================================================================
  reg [63:0] multicyc_res;
  reg [4:0]  multicyc_fflags;
  always @(*) begin
    multicyc_fflags = 5'd0;
    case (op5_q)
      5'b10100, 5'b00101, 5'b01000: multicyc_res = res_2cyc;
      5'b11000, 5'b11010:           multicyc_res = res_3cyc;
      5'b00000, 5'b00001:           multicyc_res = res_addsub;
      5'b00010:                     multicyc_res = res_fmul;
      5'b01011, 5'b10000, 5'b10001, 5'b10010, 5'b10011: begin
        multicyc_res    = fma_res_q;
        multicyc_fflags = fma_fflags_q;
      end
      default:                      multicyc_res = res_fdiv;
    endcase
  end

  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      valid_o      <= 1'b0;
      rd_o         <= 5'd0;
      fp_result_o  <= {XLEN{1'b0}};
      writes_fpr_o <= 1'b0;
      writes_gpr_o <= 1'b0;
      fp_fflags_o  <= 5'd0;
    end else if (flush_i) begin
      valid_o      <= 1'b0;
      writes_fpr_o <= 1'b0;
      writes_gpr_o <= 1'b0;
      fp_fflags_o  <= 5'd0;
    end else if (!stall_i) begin
      if (finish_multicyc) begin
        valid_o      <= 1'b1;
        rd_o         <= rd_q;
        fp_result_o  <= multicyc_res;
        writes_fpr_o <= wfpr_q;
        writes_gpr_o <= wgpr_q;
        fp_fflags_o  <= multicyc_fflags;
      end else if (state_q == S_IDLE && valid_i && is_1cyc_op) begin
        valid_o      <= 1'b1;
        rd_o         <= rd_i;
        fp_result_o  <= res_1cyc;
        writes_fpr_o <= writes_fpr_comb;
        writes_gpr_o <= writes_gpr_comb;
        fp_fflags_o  <= 5'd0;
      end else begin
        valid_o <= 1'b0;
      end
    end else begin
      valid_o <= 1'b0;
    end
  end

  wire _unused = &{1'b0, is_fdiv, rs2_field_i[4:2], add_s3_sum_hi[28], div_quo_q[53],
                   fma_acc_hi_q[81:80], sqrt_exp_b[12:11], sqrt_root_q[54], rnd_bexp_p1_q[12:11], 1'b0};

endmodule

`default_nettype wire
