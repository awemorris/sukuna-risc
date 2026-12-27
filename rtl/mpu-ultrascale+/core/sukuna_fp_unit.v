`timescale 1ns / 1ps
`default_nettype none

// ============================================================================
// Sukuna-RISC: Pipelined Floating-Point Execution Unit (Verilog 2005)
// Complies with style.md and IEEE-754-2008 / RISC-V RV64FD
// ============================================================================
// Features:
//   - Unified SP (.S) and DP (.D) internal datapath with strict .S NaN-boxing
//   - Full IEEE-754 rounding (all 5 RMs: RNE/RTZ/RDN/RUP/RMM) & 5 fflags
//     (NV/DZ/OF/UF/NX) across ALL RV64FD operations
//   - Variable-cycle pipelined execution per operation class:
//     * 1-cycle: FMV.X.W/D, FMV.W/D.X, FSGNJ/N/X.S/D, FCLASS.S/D
//     * 2-cycle: FEQ/FLT/FLE.S/D, FMIN/FMAX.S/D, FCVT.D.S
//     * 6-cycle: FCVT.S.D, FCVT.W/WU/L/LU.S/D
//     * 7-cycle: FCVT.S/D.W/WU/L/LU
//     * (MUL_LAT+14)-cycle: FADD/FSUB/FMUL/FMADD/FMSUB/FNMSUB/FNMADD.S/D
//       (shared IEEE-754 single-rounding FMA datapath, 19 cycles @ MUL_LAT=5)
//     * Multi-cycle: FSQRT.S/D (32/61 cycles), FDIV.S/D (36/65 cycles)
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
  input  wire            a_sp_boxed_i,
  input  wire            b_sp_boxed_i,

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
  wire is_fcvt_d_s   = is_fcvt_fp_fp && !is_sp;
  wire is_fcvt_s_d   = is_fcvt_fp_fp &&  is_sp;
  wire is_2cyc_op    = is_fcmp || is_fminmax || is_fcvt_d_s;

  wire is_fcvt_f2i   = (op5 == 5'b11000);
  wire is_fcvt_i2f   = (op5 == 5'b11010);

  wire is_fadd       = (op5 == 5'b00000);
  wire is_fsub       = (op5 == 5'b00001);
  wire is_addsub_op  = is_fadd || is_fsub;
  wire is_fmul       = (op5 == 5'b00010);
  wire is_fdiv       = (op5 == 5'b00011);
  wire is_fsqrt      = (op5 == 5'b01011);
  wire is_fma        = (op5[4:2] == 3'b100); // 10000:FMADD, 10001:FMSUB, 10010:FNMSUB, 10011:FNMADD
  wire is_fma_path   = is_fma || is_addsub_op || is_fmul;

  wire is_multicyc_op = !is_1cyc_op;

  wire writes_gpr_comb = is_fmv_fclass || is_fcmp || is_fcvt_f2i;
  wire writes_fpr_comb = !writes_gpr_comb;

  // --------------------------------------------------------------------------
  // State & Cycle Counter Control (7-bit for DP FDIV = 65 cycles)
  // --------------------------------------------------------------------------
  localparam S_IDLE = 1'b0;
  localparam S_BUSY = 1'b1;

  reg       state_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [6:0] cnt_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [6:0] step_q;  /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  reg [4:0] op5_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg       is_sp_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [2:0] rm_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [4:0] rd_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg       wfpr_q;  /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg       wgpr_q;  /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  localparam [6:0] FMA_ADD_STEP = (MUL_LAT >= 4) ? (7'd4 + MUL_LAT[6:0]) : 7'd8;
  wire [6:0] fma_wait_cycles    = FMA_ADD_STEP + 7'd10;  // 19 when MUL_LAT=5 (20 total cycles)

  wire [6:0] init_cnt = is_2cyc_op  ? 7'd1 :
                        is_fcvt_s_d ? 7'd5 :
                        is_fcvt_f2i ? 7'd5 :
                        is_fcvt_i2f ? 7'd6 :
                        is_fma_path ? fma_wait_cycles :
                        is_fsqrt    ? (is_sp ? 7'd31 : 7'd60) :
                        (is_sp ? 7'd35 : 7'd64); // FDIV.S (36 cyc) / FDIV.D (65 cyc)

  assign busy_o = (state_q == S_IDLE) ? (valid_i && is_multicyc_op) : (cnt_q != 7'd1);

  wire start_multicyc  = (state_q == S_IDLE) && valid_i && is_multicyc_op && !stall_i;
  wire finish_multicyc = (state_q == S_BUSY) && (cnt_q == 7'd1) && !stall_i;

  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      state_q <= S_IDLE;
      cnt_q   <= 7'd0;
      step_q  <= 7'd0;
      op5_q   <= 5'd0;
      is_sp_q <= 1'b0;
      rm_q    <= 3'd0;
      rd_q    <= 5'd0;
      wfpr_q  <= 1'b0;
      wgpr_q  <= 1'b0;
    end else if (flush_i) begin
      state_q <= S_IDLE;
      cnt_q   <= 7'd0;
      step_q  <= 7'd0;
    end else if (!stall_i) begin
      if (state_q == S_IDLE) begin
        if (valid_i && is_multicyc_op) begin
          state_q <= S_BUSY;
          cnt_q   <= init_cnt;
          step_q  <= 7'd1;
          op5_q   <= op5;
          is_sp_q <= is_sp;
          rm_q    <= funct3_i;
          rd_q    <= rd_i;
          wfpr_q  <= writes_fpr_comb;
          wgpr_q  <= writes_gpr_comb;
        end
      end else begin
        if (cnt_q == 7'd1) begin
          state_q <= S_IDLE;
          cnt_q   <= 7'd0;
          step_q  <= 7'd0;
        end else begin
          cnt_q  <= cnt_q - 7'd1;
          step_q <= (step_q == 7'd127) ? 7'd127 : (step_q + 7'd1);
        end
      end
    end
  end

  // --------------------------------------------------------------------------
  // Balanced byte-then-nibble CLZ32 (4 LUT levels max vs 9+ for linear cascade)
  // --------------------------------------------------------------------------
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
      lo1 = hi2 ? !(nib[0] || (1'b0 && v[0])) : !nib[2];
      clz32 = {hi, hi4, hi2, lo1};
    end
  endfunction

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
  // Common Input Unpacking with Strict .S NaN-Boxing
  // --------------------------------------------------------------------------
  wire [63:0] op_a_dp  = fpr_src1_i;
  wire [63:0] op_b_dp  = fpr_src2_i;
  wire [31:0] raw_a_sp = fpr_src1_i[31:0];

  // Unboxed upper 32 bits != 0xFFFFFFFF -> canonical SP qNaN 0x7FC00000
  wire [31:0] box_a_sp = (&fpr_src1_i[63:32]) ? fpr_src1_i[31:0] : 32'h7FC0_0000;
  wire [31:0] box_b_sp = (&fpr_src2_i[63:32]) ? fpr_src2_i[31:0] : 32'h7FC0_0000;
  wire [31:0] box_c_sp = (&fpr_src3_i[63:32]) ? fpr_src3_i[31:0] : 32'h7FC0_0000;

  wire [7:0]  exp_a_s = box_a_sp[30:23];
  wire [7:0]  exp_b_s = box_b_sp[30:23];
  wire [10:0] exp_a_d = op_a_dp[62:52];
  wire [10:0] exp_b_d = op_b_dp[62:52];

  // 32-bit split zero & NaN detection
  wire a_hi_zero = (op_a_dp[62:32] == 31'd0);
  wire a_lo_zero = (op_a_dp[31:0]  == 32'd0);
  wire b_hi_zero = (op_b_dp[62:32] == 31'd0);
  wire b_lo_zero = (op_b_dp[31:0]  == 32'd0);
  wire a_sp_zero = (box_a_sp[30:0] == 31'd0);
  wire b_sp_zero = (box_b_sp[30:0] == 31'd0);

  wire src_is_sp   = is_fcvt_fp_fp ? !is_sp : is_sp;
  wire a_zero_comb = src_is_sp ? a_sp_zero : (a_hi_zero && a_lo_zero);
  wire b_zero_comb = src_is_sp ? b_sp_zero : (b_hi_zero && b_lo_zero);

  wire a_nan_dp  = (&exp_a_d) && ((|op_a_dp[51:32]) || (!a_lo_zero));
  wire b_nan_dp  = (&exp_b_d) && ((|op_b_dp[51:32]) || (!b_lo_zero));
  wire a_nan_sp  = (&exp_a_s) && (|box_a_sp[22:0]);
  wire b_nan_sp  = (&exp_b_s) && (|box_b_sp[22:0]);
  wire a_snan_dp = a_nan_dp && !op_a_dp[51];
  wire b_snan_dp = b_nan_dp && !op_b_dp[51];
  wire a_snan_sp = a_nan_sp && !box_a_sp[22];
  wire b_snan_sp = b_nan_sp && !box_b_sp[22];

  wire a_nan_comb  = src_is_sp ? a_nan_sp  : a_nan_dp;
  wire b_nan_comb  = src_is_sp ? b_nan_sp  : b_nan_dp;
  wire a_snan_comb = src_is_sp ? a_snan_sp : a_snan_dp;
  wire b_snan_comb = src_is_sp ? b_snan_sp : b_snan_dp;

  // ==========================================================================
  // 1. 1-Cycle Operations: FMV, FSGNJ, FCLASS
  //    Pre-registered NaN-box flags from arbiter cut 4 LUT6 levels off 1-cycle path!
  // ==========================================================================
  wire a_sp_boxed_1c = a_sp_boxed_i;
  wire b_sp_boxed_1c = b_sp_boxed_i;
  wire [31:0] box_a_1c   = a_sp_boxed_1c ? fpr_src1_i[31:0] : 32'h7FC0_0000;
  wire [31:0] box_b_1c   = b_sp_boxed_1c ? fpr_src2_i[31:0] : 32'h7FC0_0000;
  wire [7:0]  exp_a_1c   = box_a_1c[30:23];
  wire        a_zero_1c  = (box_a_1c[30:0] == 31'd0);
  wire        a_nan_1c   = (&exp_a_1c) && (|box_a_1c[22:0]);
  wire        a_snan_1c  = a_nan_1c && !box_a_1c[22];
  wire        is_inf_s   = (&exp_a_1c) && (box_a_1c[22:0] == 23'd0);
  wire        is_qnan_s  = a_nan_1c && box_a_1c[22];
  wire        is_subn_s  = (exp_a_1c == 8'd0) && (box_a_1c[22:0] != 23'd0);
  wire        is_norm_s  = (!(&exp_a_1c)) && (exp_a_1c != 8'd0);
  wire [9:0] fclass_sp = {is_qnan_s, a_snan_1c, !box_a_1c[31] && is_inf_s, !box_a_1c[31] && is_norm_s,
                          !box_a_1c[31] && is_subn_s, !box_a_1c[31] && a_zero_1c, box_a_1c[31] && a_zero_1c,
                          box_a_1c[31] && is_subn_s, box_a_1c[31] && is_norm_s, box_a_1c[31] && is_inf_s};

  wire frac_d_zero = (op_a_dp[51:32] == 20'd0) && a_lo_zero;
  wire is_inf_d    = (&exp_a_d) && frac_d_zero;
  wire is_qnan_d   = a_nan_dp && op_a_dp[51];
  wire is_subn_d   = (exp_a_d == 11'd0) && !frac_d_zero;
  wire is_norm_d   = (!(&exp_a_d)) && (exp_a_d != 11'd0);
  wire [9:0] fclass_dp = {is_qnan_d, a_snan_dp, !op_a_dp[63] && is_inf_d, !op_a_dp[63] && is_norm_d,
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
          // FMV.X.W transfers raw lower 32 bits sign-extended (no NaN-boxing check per RV64F)
          res_1cyc = {{32{raw_a_sp[31]}}, raw_a_sp};
        end else begin
          res_1cyc = op_a_dp;
        end
      end
      5'b11110: begin // FMV.W.X, FMV.D.X
        res_1cyc = is_sp ? {32'hFFFFFFFF, gpr_src1_i[31:0]} : gpr_src1_i;
      end
      default: begin // 5'b00100: FSGNJ, FSGNJN, FSGNJX (uses NaN-boxed .S operands)
        case (funct3_i)
          3'b000:  res_1cyc = is_sp ? {32'hFFFFFFFF, box_b_1c[31], box_a_1c[30:0]} : {op_b_dp[63], op_a_dp[62:0]};
          3'b001:  res_1cyc = is_sp ? {32'hFFFFFFFF, ~box_b_1c[31], box_a_1c[30:0]} : {~op_b_dp[63], op_a_dp[62:0]};
          3'b010:  res_1cyc = is_sp ? {32'hFFFFFFFF, box_a_1c[31] ^ box_b_1c[31], box_a_1c[30:0]} : {op_a_dp[63] ^ op_b_dp[63], op_a_dp[62:0]};
          default: res_1cyc = is_sp ? {32'hFFFFFFFF, box_a_1c} : op_a_dp;
        endcase
      end
    endcase
  end

  // ==========================================================================
  // 2. 2-Cycle Operations: FEQ/FLT/FLE, FMIN/FMAX, FCVT.D.S
  //    Stage 1: Split 32-bit comparisons, NaN/sNaN/Inf flags, SP subnormal CLZ
  //    Stage 2: Combine flags, canonical NaN / -0.0<+0.0 / fflags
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
  reg        s1_a_snan_q;      /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg        s1_b_snan_q;      /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg        s1_a_inf_s_q;     /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg        s1_ds_subn_q;     /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [4:0]  s1_ds_lz_q;       /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [10:0] s1_ds_exp_adj_q;  /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  // Direct parallel SP/DP magnitude comparators (on NaN-boxed SP!)
  wire dp_hi_eq = (op_a_dp[62:32] == op_b_dp[62:32]);
  wire dp_hi_lt = (op_a_dp[62:32] <  op_b_dp[62:32]);
  wire dp_lo_eq = (op_a_dp[31:0]  == op_b_dp[31:0]);
  wire dp_lo_lt = (op_a_dp[31:0]  <  op_b_dp[31:0]);
  wire sp_eq    = (box_a_sp[30:0] == box_b_sp[30:0]);
  wire sp_lt    = (box_a_sp[30:0] <  box_b_sp[30:0]);
  wire [4:0] ds_lz_comb = clz32({box_a_sp[22:0], 9'd0});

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
      s1_a_snan_q     <= 1'b0;
      s1_b_snan_q     <= 1'b0;
      s1_a_inf_s_q    <= 1'b0;
      s1_ds_subn_q    <= 1'b0;
      s1_ds_lz_q      <= 5'd0;
      s1_ds_exp_adj_q <= 11'd0;
    end else if (start_multicyc && is_2cyc_op) begin
      s1_op_a_q       <= src_is_sp ? {32'hFFFFFFFF, box_a_sp} : op_a_dp;
      s1_op_b_q       <= src_is_sp ? {32'hFFFFFFFF, box_b_sp} : op_b_dp;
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
      s1_a_snan_q     <= a_snan_comb;
      s1_b_snan_q     <= b_snan_comb;
      s1_a_inf_s_q    <= is_inf_s;
      s1_ds_subn_q    <= is_subn_s;
      s1_ds_lz_q      <= ds_lz_comb;
      s1_ds_exp_adj_q <= {3'b000, exp_a_s} + 11'd896;
    end
  end

  // Stage 2 evaluation
  wire s2_sign_a    = is_sp_q ? s1_op_a_q[31] : s1_op_a_q[63];
  wire s2_sign_b    = is_sp_q ? s1_op_b_q[31] : s1_op_b_q[63];
  wire s2_both_zero = s1_a_zero_q && s1_b_zero_q;
  wire s2_any_nan   = s1_a_nan_q  || s1_b_nan_q;
  wire s2_both_nan  = s1_a_nan_q  && s1_b_nan_q;
  wire s2_any_snan  = s1_a_snan_q || s1_b_snan_q;
  wire s2_mag_eq    = is_sp_q ? s1_cmp_sp_eq_q : (s1_cmp_hi_eq_q && s1_cmp_lo_eq_q);
  wire s2_mag_lt    = is_sp_q ? s1_cmp_sp_lt_q : (s1_cmp_hi_eq_q ? s1_cmp_lo_lt_q : s1_cmp_hi_lt_q);
  wire s2_mag_gt    = !s2_mag_eq && !s2_mag_lt;

  wire s2_fp_eq = !s2_any_nan && (s2_both_zero || ((s2_sign_a == s2_sign_b) && s2_mag_eq));
  wire s2_fp_lt = !s2_any_nan && !s2_both_zero &&
                  ((s2_sign_a != s2_sign_b) ? s2_sign_a : (s2_sign_a ? s2_mag_gt : s2_mag_lt));
  wire s2_fp_le = s2_fp_lt || s2_fp_eq;

  // FMIN/FMAX per RISC-V §11.6: -0.0 < +0.0, canonical qNaN if both NaN, NV only on sNaN
  wire s2_sel_a_min = s1_b_nan_q ? 1'b1 : s1_a_nan_q ? 1'b0 : (s2_both_zero ? s2_sign_a  : s2_fp_lt);
  wire s2_sel_a_max = s1_b_nan_q ? 1'b1 : s1_a_nan_q ? 1'b0 : (s2_both_zero ? !s2_sign_a : !s2_fp_lt);
  wire [63:0] s2_qnan_val = is_sp_q ? 64'hFFFF_FFFF_7FC0_0000 : 64'h7FF8_0000_0000_0000;

  // FCVT.D.S (SP -> DP, exact for all finite SP including subnormals)
  wire [23:0] s2_ds_subn_sh  = {s1_op_a_q[22:0], 1'b0} << s1_ds_lz_q;
  wire [10:0] s2_ds_subn_exp = 11'd896 - {6'd0, s1_ds_lz_q};
  reg  [63:0] s2_fcvt_d_s_res;
  always @(*) begin
    if (s1_a_nan_q) begin
      s2_fcvt_d_s_res = 64'h7FF8_0000_0000_0000;
    end else if (s1_a_inf_s_q) begin
      s2_fcvt_d_s_res = {s1_op_a_q[31], 11'h7FF, 52'd0};
    end else if (s1_a_zero_q) begin
      s2_fcvt_d_s_res = {s1_op_a_q[31], 63'd0};
    end else if (s1_ds_subn_q) begin
      s2_fcvt_d_s_res = {s1_op_a_q[31], s2_ds_subn_exp, s2_ds_subn_sh[22:0], 29'd0};
    end else begin
      s2_fcvt_d_s_res = {s1_op_a_q[31], s1_ds_exp_adj_q, s1_op_a_q[22:0], 29'd0};
    end
  end

  reg [63:0] res_2cyc;
  reg [4:0]  fflags_2cyc;
  always @(*) begin
    fflags_2cyc = 5'd0;
    case (op5_q)
      5'b10100: begin // FEQ, FLT, FLE
        case (rm_q)
          3'b010:  begin res_2cyc = {63'd0, s2_fp_eq}; fflags_2cyc = {s2_any_snan, 4'b0000}; end
          3'b001:  begin res_2cyc = {63'd0, s2_fp_lt}; fflags_2cyc = {s2_any_nan,  4'b0000}; end
          3'b000:  begin res_2cyc = {63'd0, s2_fp_le}; fflags_2cyc = {s2_any_nan,  4'b0000}; end
          default: begin res_2cyc = 64'd0;             fflags_2cyc = 5'd0; end
        endcase
      end
      5'b00101: begin // FMIN, FMAX
        fflags_2cyc = {s2_any_snan, 4'b0000};
        if (s2_both_nan) begin
          res_2cyc = s2_qnan_val;
        end else if (rm_q == 3'b000) begin
          res_2cyc = s2_sel_a_min ? s1_op_a_q : s1_op_b_q;
        end else begin
          res_2cyc = s2_sel_a_max ? s1_op_a_q : s1_op_b_q;
        end
      end
      default: begin // 5'b01000 && !is_sp_q: FCVT.D.S
        res_2cyc    = s2_fcvt_d_s_res;
        fflags_2cyc = {s1_a_snan_q, 4'b0000};
      end
    endcase
  end

  // ==========================================================================
  // 3. Int -> Float Front-End (FCVT.S/D.W/WU/L/LU -> feeds Shared FMA Rounder)
  // ==========================================================================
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
      if (state_q == S_BUSY && step_q == 7'd1 && op5_q == 5'b11010) begin
        i2f_s2_val64_q <= i2f_s2_val64;
        i2f_s2_clz_q   <= i2f_s2_clz;
        i2f_s2_hi_nz_q <= i2f_s2_hi_nz;
      end
    end
  end

  wire [5:0]         i2f_s3_lzc  = i2f_s2_hi_nz_q ? {1'b0, i2f_s2_clz_q} : {1'b1, i2f_s2_clz_q};
  wire [63:0]        i2f_s3_norm = i2f_s2_val64_q << i2f_s2_clz_q;
  wire [52:0]        i2f_sig53_c = is_sp_q ? {29'd0, i2f_s3_norm[63:40]} : i2f_s3_norm[63:11];
  wire               i2f_g_c     = is_sp_q ? i2f_s3_norm[39]             : i2f_s3_norm[10];
  wire               i2f_st_c    = is_sp_q ? (|i2f_s3_norm[38:0])        : (|i2f_s3_norm[9:0]);
  wire signed [12:0] i2f_nexp_c  = 13'sd63 - $signed({7'd0, i2f_s3_lzc});

  // ==========================================================================
  // 4. Shared 53x53 Multiplier (4x 27x27 DSP tiles @ 400 MHz, 106-bit exact)
  // ==========================================================================
  reg [52:0] fma_ma_q;
  reg [52:0] fma_mb_q;

  wire [105:0] mul_mant_prod;
  generate
    if (MUL_LAT >= 5) begin : gen_fp_mul_split5
      wire [25:0] fp_a_lo = fma_ma_q[25:0];
      wire [26:0] fp_a_hi = fma_ma_q[52:26];
      wire [25:0] fp_b_lo = fma_mb_q[25:0];
      wire [26:0] fp_b_hi = fma_mb_q[52:26];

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
      wire [25:0] fp_a_lo = fma_ma_q[25:0];
      wire [26:0] fp_a_hi = fma_ma_q[52:26];
      wire [25:0] fp_b_lo = fma_mb_q[25:0];
      wire [26:0] fp_b_hi = fma_mb_q[52:26];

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
        .a  (fma_ma_q),
        .b  (fma_mb_q),
        .p  (mul_mant_prod)
      );
    end
  endgenerate

  // ==========================================================================
  // 5. Unified IEEE-754 Engine:
  //    - FMA / FADD / FSUB / FMUL (19 cycles, single-rounding, all 5 RMs)
  //    - FDIV (36/65 cycles restoring, shared norm53 & shared rounder)
  //    - FSQRT (32/61 cycles restoring, shared norm53 & shared rounder)
  //    - FCVT.S.D (6 cycles, shared rounder)
  //    - FCVT.S/D.W/WU/L/LU (7 cycles, shared rounder)
  //    - FCVT.W/WU/L/LU.S/D (6 cycles, 65-bit sticky shift & exact clamping)
  // ==========================================================================
  wire        ua_sign = src_is_sp ? box_a_sp[31] : fpr_src1_i[63];
  wire        ub_sign = is_sp     ? box_b_sp[31] : fpr_src2_i[63];
  wire        uc_sign = is_sp     ? box_c_sp[31] : fpr_src3_i[63];

  wire [10:0] ua_rexp = src_is_sp ? {3'b000, box_a_sp[30:23]} : fpr_src1_i[62:52];
  wire [10:0] ub_rexp = is_sp     ? {3'b000, box_b_sp[30:23]} : fpr_src2_i[62:52];
  wire [10:0] uc_rexp = is_sp     ? {3'b000, box_c_sp[30:23]} : fpr_src3_i[62:52];

  wire [51:0] ua_frac = src_is_sp ? {box_a_sp[22:0], 29'd0} : fpr_src1_i[51:0];
  wire [51:0] ub_frac = is_sp     ? {box_b_sp[22:0], 29'd0} : fpr_src2_i[51:0];
  wire [51:0] uc_frac = is_sp     ? {box_c_sp[22:0], 29'd0} : fpr_src3_i[51:0];

  wire ua_exp_all1 = src_is_sp ? (&box_a_sp[30:23]) : (&fpr_src1_i[62:52]);
  wire ub_exp_all1 = is_sp     ? (&box_b_sp[30:23]) : (&fpr_src2_i[62:52]);
  wire uc_exp_all1 = is_sp     ? (&box_c_sp[30:23]) : (&fpr_src3_i[62:52]);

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

  wire signed [12:0] u_bias_a = src_is_sp ? 13'sd127  : 13'sd1023;
  wire signed [12:0] u_emin_a = src_is_sp ? -13'sd126 : -13'sd1022;
  wire signed [12:0] u_bias   = is_sp     ? 13'sd127  : 13'sd1023;
  wire signed [12:0] ua_exp   = ua_exp_zero ? u_emin_a : ($signed({2'b00, ua_rexp}) - u_bias_a);
  wire signed [12:0] ub_rexp_eff = ub_exp_zero ? 13'sd1 : $signed({2'b00, ub_rexp});
  wire signed [12:0] uc_rexp_eff = uc_exp_zero ? 13'sd1 : $signed({2'b00, uc_rexp});

  // Shared Unpacked Operand Registers (fma_ma_q & fma_mb_q declared above for am_mul)
  reg [52:0]         fma_mc_q;
  reg signed [12:0]  fma_ea_q, fma_eb_q, fma_ec_q;
  reg                fma_sa_q, fma_sb_q, fma_sc_q;
  reg [62:0]         fma_raw_c_q;
  reg                fma_az_q, fma_bz_q, fma_cz_q;
  reg                fma_ainf_q, fma_binf_q, fma_cinf_q;
  reg                fma_anan_q, fma_bnan_q, fma_cnan_q;
  reg                fma_asnan_q, fma_bsnan_q, fma_csnan_q;

  // Pipelined 2-Stage Shared 53-bit Subnormal Normalizer (Stage A: CLZ, Stage B: Shift+Exp)
  reg [5:0]  norm53_lz_q;
  reg [52:0] norm53_val_q;

  wire [52:0] norm53_in      = (step_q[1:0] == 2'd1) ? fma_ma_q :
                               (step_q[1:0] == 2'd2) ? fma_mb_q : fma_mc_q;
  wire [31:0] norm53_hi32    = norm53_in[52:21];
  wire [31:0] norm53_lo32    = {norm53_in[20:0], 11'd0};
  wire        norm53_hinz    = (norm53_hi32 != 32'd0);
  wire [4:0]  norm53_c32_hi  = clz32(norm53_hi32);
  wire [4:0]  norm53_c32_lo  = clz32(norm53_lo32);
  wire [5:0]  norm53_lz_c    = norm53_hinz ? {1'b0, norm53_c32_hi} : {1'b1, norm53_c32_lo};
  wire [52:0] norm53_shifted = norm53_val_q << norm53_lz_q;

  // --------------------------------------------------------------------------
  // 5a. FMA / FADD / FSUB / FMUL Pipeline Datapath & Shared Rounder Registers
  // --------------------------------------------------------------------------
  reg signed [12:0]  fma_p_exp_q;
  reg                fma_p_sign_q, fma_c_sign_q, fma_eff_sub_q;
  reg                fma_d_le0_q, fma_d_ge161_q;
  reg [7:0]          fma_sh_amt_q;
  reg signed [12:0]  fma_base_exp_q;
  reg                fma_spec_hit_q; // Shared by FMA/FADD/FSUB/FMUL/FDIV/FSQRT/FCVT
  reg [63:0]         fma_spec_res_q;
  reg                fma_spec_nv_q;
  reg                fma_spec_dz_q;

  reg [67:0]         fma_c_fine68_q;
  reg [162:0]        fma_c_aligned_q;
  reg                fma_c_sticky_q;

  // Single 164-bit accumulator (reused across add_lo / add_hi / neg_lo / neg_hi)
  reg [81:0]         fma_acc_lo_q;
  reg [81:0]         fma_acc_hi_q;
  reg                fma_acc_c_q;
  reg                fma_need_neg_q;
  reg                fma_res_sign_q;

  reg [2:0]          fma_chunk_idx_q;
  reg [31:0]         fma_chunk_word_q;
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

  // Shared 2-Stage Final Incrementer & Result/Flags Registers
  reg [53:0]         rnd_sig_inc_q;
  reg signed [12:0]  rnd_bexp_p1_q;
  reg                sqrt_inexact_q;
  reg [63:0]         fma_res_q;
  reg [4:0]          fma_fflags_q;

  // Step 5 combinational: exponent diff & special cases for FMA/FADD/FSUB/FMUL
  wire        fma_neg_prod   = op5_q[4] && op5_q[1]; // FNMSUB (10010), FNMADD (10011) only
  wire        fma_neg_c      = op5_q[0];             // FSUB (00001), FMSUB (10001), FNMADD (10011)
  wire        fma_p_sign_c   = (fma_sa_q ^ fma_sb_q) ^ fma_neg_prod;
  wire        fma_c_sign_c   = fma_sc_q ^ fma_neg_c;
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

  // Steps FMA_ADD_STEP..+3: Single Shared 82-bit Adder
  wire [163:0] fma_c_ext    = {fma_c_aligned_q, fma_c_sticky_q};
  wire [163:0] fma_p_ext    = fma_d_le0_q ? 164'd1 : {57'd0, mul_mant_prod, 1'b0};
  wire [81:0]  fma_p_lo_op  = fma_eff_sub_q ? ~fma_p_ext[81:0]   : fma_p_ext[81:0];
  wire [81:0]  fma_p_hi_op  = fma_eff_sub_q ? ~fma_p_ext[163:82] : fma_p_ext[163:82];
  wire         fma_st_addlo = (step_q == FMA_ADD_STEP);
  wire         fma_st_addhi = (step_q == (FMA_ADD_STEP + 7'd1));
  wire         fma_st_neglo = (step_q == (FMA_ADD_STEP + 7'd2));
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
  // Step FMA_ADD_STEP+5 combinational: 4-LUT balanced CLZ32 on REGISTERED fma_chunk_word_q
  wire [7:0] fma_lzc_c = {fma_chunk_idx_q, clz32(fma_chunk_word_q)};

  // Step FMA_ADD_STEP+6 combinational: Fine 85-bit left shift (0..31) & exponent/subnormal shift calc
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

  // Shared Rounder Stage 1 combinational: Single sticky-collecting 54b right-shift & rounding decision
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

  // Shared Rounder Stage 3 combinational: Pack from REGISTERED rnd_sig_inc_q & rnd_bexp_p1_q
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
      fma_fflags_c = {fma_spec_nv_q, fma_spec_dz_q, 3'b000};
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
  // 5b. Restoring Division (FDIV.S / FDIV.D -> feeds Shared Rounder)
  // --------------------------------------------------------------------------
  reg [53:0] div_rem_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [53:0] div_den_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [54:0] div_quo_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  wire [54:0] div_sub = {1'b0, div_rem_q} - {1'b0, div_den_q};
  wire        div_ge  = !div_sub[54];

  wire div_sign_c = fma_sa_q ^ fma_sb_q;
  reg        div_spec_hit_c;
  reg [63:0] div_spec_res_c;
  reg        div_spec_nv_c;
  reg        div_spec_dz_c;
  always @(*) begin
    div_spec_hit_c = 1'b0;
    div_spec_res_c = fma_qnan_val;
    div_spec_nv_c  = 1'b0;
    div_spec_dz_c  = 1'b0;
    if (fma_anan_q || fma_bnan_q) begin
      div_spec_hit_c = 1'b1;
      div_spec_res_c = fma_qnan_val;
      div_spec_nv_c  = fma_asnan_q || fma_bsnan_q;
    end else if ((fma_ainf_q && fma_binf_q) || (fma_az_q && fma_bz_q)) begin
      div_spec_hit_c = 1'b1;
      div_spec_res_c = fma_qnan_val;
      div_spec_nv_c  = 1'b1;
    end else if (fma_ainf_q) begin
      div_spec_hit_c = 1'b1;
      div_spec_res_c = is_sp_q ? {32'hFFFFFFFF, div_sign_c, 8'hFF, 23'd0} :
                                 {div_sign_c, 11'h7FF, 52'd0};
    end else if (fma_bz_q) begin
      div_spec_hit_c = 1'b1;
      div_spec_res_c = is_sp_q ? {32'hFFFFFFFF, div_sign_c, 8'hFF, 23'd0} :
                                 {div_sign_c, 11'h7FF, 52'd0};
      div_spec_dz_c  = 1'b1;
    end else if (fma_binf_q || fma_az_q) begin
      div_spec_hit_c = 1'b1;
      div_spec_res_c = is_sp_q ? {32'hFFFFFFFF, div_sign_c, 31'd0} : {div_sign_c, 63'd0};
    end
  end

  // FDIV quotient normalization into Shared Rounder (step 31 SP / step 60 DP)
  wire               div_rem_nz   = (div_rem_q != 54'd0);
  wire               div_msb      = is_sp_q ? div_quo_q[25] : div_quo_q[54];
  wire [52:0]        div_sig53_c  = is_sp_q ? (div_msb ? {29'd0, div_quo_q[25:2]} : {29'd0, div_quo_q[24:1]}) :
                                              (div_msb ? div_quo_q[54:2] : div_quo_q[53:1]);
  wire               div_g_c      = div_msb ? div_quo_q[1] : div_quo_q[0];
  wire               div_st_c     = div_msb ? (div_quo_q[0] || div_rem_nz) : div_rem_nz;
  wire signed [12:0] div_nexp_c   = div_msb ? fma_p_exp_q : (fma_p_exp_q - 13'sd1);
  wire               div_is_sub_c = (div_nexp_c < fma_emin_q);
  wire signed [12:0] div_sub_diff = fma_emin_q - div_nexp_c;
  wire [5:0]         div_sub_sh_c = (!div_is_sub_c) ? 6'd0 :
                                    (div_sub_diff >= 13'sd55) ? 6'd55 : div_sub_diff[5:0];

  // --------------------------------------------------------------------------
  // 5c. FCVT.S.D (DP -> SP -> feeds Shared Rounder at step 1)
  // --------------------------------------------------------------------------
  reg        sd_spec_hit_c;
  reg [63:0] sd_spec_res_c;
  reg        sd_spec_nv_c;
  always @(*) begin
    sd_spec_hit_c = 1'b0;
    sd_spec_res_c = 64'hFFFF_FFFF_7FC0_0000;
    sd_spec_nv_c  = 1'b0;
    if (fma_anan_q) begin
      sd_spec_hit_c = 1'b1;
      sd_spec_res_c = 64'hFFFF_FFFF_7FC0_0000;
      sd_spec_nv_c  = fma_asnan_q;
    end else if (fma_ainf_q) begin
      sd_spec_hit_c = 1'b1;
      sd_spec_res_c = {32'hFFFFFFFF, fma_sa_q, 8'hFF, 23'd0};
    end else if (fma_az_q) begin
      sd_spec_hit_c = 1'b1;
      sd_spec_res_c = {32'hFFFFFFFF, fma_sa_q, 31'd0};
    end
  end

  wire               sd_dp_subn  = !fma_ma_q[52] && !fma_az_q;
  wire [52:0]        sd_sig53_c  = sd_dp_subn ? 53'd0 : {29'd0, fma_ma_q[52:29]};
  wire               sd_g_c      = sd_dp_subn ? 1'b0  : fma_ma_q[28];
  wire               sd_st_c     = sd_dp_subn ? 1'b1  : (|fma_ma_q[27:0]);
  wire signed [12:0] sd_nexp_c   = fma_ea_q;
  wire               sd_is_sub_c = sd_dp_subn || (sd_nexp_c < -13'sd126);
  wire signed [12:0] sd_sub_diff = -13'sd126 - sd_nexp_c;
  wire [5:0]         sd_sub_sh_c = (!sd_is_sub_c) ? 6'd0 :
                                   (sd_dp_subn || (sd_sub_diff >= 13'sd55)) ? 6'd55 : sd_sub_diff[5:0];

  // --------------------------------------------------------------------------
  // 5d. Float -> Int (FCVT.W/WU/L/LU.S/D, 65-bit sticky right-shift & clamping)
  // --------------------------------------------------------------------------
  reg [1:0]  f2i_rs2_q;     /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [63:0] f2i_mag_q;     /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg        f2i_g_q;       /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg        f2i_st_q;      /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg        f2i_exp_ovf_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [64:0] f2i_rmag_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg        f2i_inexact_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [31:0] f2i_neg_lo_q;  /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg        f2i_lo_zero_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg        f2i_valid_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  // Step 1: 65-bit sticky-collecting right-shift of {fma_ma_q, 12'd0} by (63 - fma_ea_q)
  wire [5:0]  f2i_sh   = 6'd63 - fma_ea_q[5:0];
  wire [64:0] f2i_in65 = {fma_ma_q, 12'd0};
  wire [64:0] f2i_p0   = f2i_sh[5] ? {32'd0, f2i_in65[64:32]} : f2i_in65;
  wire        f2i_t0   = f2i_sh[5] && (|f2i_in65[31:0]);
  wire [64:0] f2i_p1   = f2i_sh[4] ? {16'd0, f2i_p0[64:16]}   : f2i_p0;
  wire        f2i_t1   = f2i_t0 || (f2i_sh[4] && (|f2i_p0[15:0]));
  wire [64:0] f2i_p2   = f2i_sh[3] ? {8'd0,  f2i_p1[64:8]}    : f2i_p1;
  wire        f2i_t2   = f2i_t1 || (f2i_sh[3] && (|f2i_p1[7:0]));
  wire [64:0] f2i_p3   = f2i_sh[2] ? {4'd0,  f2i_p2[64:4]}    : f2i_p2;
  wire        f2i_t3   = f2i_t2 || (f2i_sh[2] && (|f2i_p2[3:0]));
  wire [64:0] f2i_p4   = f2i_sh[1] ? {2'd0,  f2i_p3[64:2]}    : f2i_p3;
  wire        f2i_t4   = f2i_t3 || (f2i_sh[1] && (|f2i_p3[1:0]));
  wire [64:0] f2i_sh65 = f2i_sh[0] ? {1'b0,  f2i_p4[64:1]}    : f2i_p4;
  wire        f2i_st_s = f2i_t4 || (f2i_sh[0] && f2i_p4[0]);

  wire        f2i_lt_half = (fma_ea_q < -13'sd1);
  wire        f2i_eq_half = (fma_ea_q == -13'sd1);
  wire        f2i_exp_ovf = (fma_ea_q >= 13'sd64) || fma_ainf_q || fma_anan_q;
  wire [63:0] f2i_mag_c   = (fma_az_q || f2i_lt_half || f2i_eq_half) ? 64'd0 : f2i_sh65[64:1];
  wire        f2i_g_c     = fma_az_q    ? 1'b0 :
                            f2i_lt_half ? 1'b0 :
                            f2i_eq_half ? fma_ma_q[52] : f2i_sh65[0];
  wire        f2i_st_c    = fma_az_q    ? 1'b0 :
                            f2i_lt_half ? 1'b1 :
                            f2i_eq_half ? (|fma_ma_q[51:0]) : f2i_st_s;

  // Step 2: Rounding increment (65-bit)
  wire        f2i_ru_c   = fp_round_inc(rm_q, fma_sa_q, f2i_mag_q[0], f2i_g_q, f2i_st_q);
  wire [64:0] f2i_rmag_c = {1'b0, f2i_mag_q} + {64'd0, f2i_ru_c};

  // Step 3: Range validity check & lower 32-bit negate
  wire f2i_rmag_zero = (f2i_rmag_q == 65'd0);
  wire f2i_hi33_zero = (f2i_rmag_q[64:32] == 33'd0);
  wire f2i_lo31_zero = (f2i_rmag_q[30:0] == 31'd0);
  wire f2i_lo63_zero = (f2i_rmag_q[62:0] == 63'd0);

  reg f2i_valid_c;
  always @(*) begin
    if (f2i_exp_ovf_q) begin
      f2i_valid_c = 1'b0;
    end else begin
      case (f2i_rs2_q)
        2'b00: // .W (signed 32-bit: [-2^31, 2^31-1])
          f2i_valid_c = fma_sa_q ? (f2i_hi33_zero && (!f2i_rmag_q[31] || f2i_lo31_zero))
                                 : (f2i_hi33_zero && !f2i_rmag_q[31]);
        2'b01: // .WU (unsigned 32-bit: [0, 2^32-1]; negative rounding to -0 is valid!)
          f2i_valid_c = fma_sa_q ? f2i_rmag_zero : f2i_hi33_zero;
        2'b10: // .L (signed 64-bit: [-2^63, 2^63-1])
          f2i_valid_c = fma_sa_q ? (!f2i_rmag_q[64] && (!f2i_rmag_q[63] || f2i_lo63_zero))
                                 : (!f2i_rmag_q[64] && !f2i_rmag_q[63]);
        default: // 2'b11: .LU (unsigned 64-bit: [0, 2^64-1]; negative rounding to -0 is valid!)
          f2i_valid_c = fma_sa_q ? f2i_rmag_zero : !f2i_rmag_q[64];
      endcase
    end
  end

  // Step 4: Upper 32-bit negate & final result/fflags pack
  wire [31:0] f2i_neg_hi = ~f2i_rmag_q[63:32] + {31'd0, f2i_lo_zero_q};
  wire [63:0] f2i_signed_val = fma_sa_q ? {f2i_neg_hi, f2i_neg_lo_q} : f2i_rmag_q[63:0];

  reg [63:0] f2i_res_c;
  reg [4:0]  f2i_fflags_c;
  always @(*) begin
    if (f2i_valid_q) begin
      f2i_fflags_c = {4'b0000, f2i_inexact_q};
      case (f2i_rs2_q)
        2'b00:   f2i_res_c = {{32{f2i_signed_val[31]}}, f2i_signed_val[31:0]};
        2'b01:   f2i_res_c = {{32{f2i_rmag_q[31]}},     f2i_rmag_q[31:0]};
        2'b10:   f2i_res_c = f2i_signed_val;
        default: f2i_res_c = f2i_rmag_q[63:0];
      endcase
    end else begin
      f2i_fflags_c = 5'b10000; // NV only (NX=0 on invalid FCVT)
      case (f2i_rs2_q)
        2'b00:   f2i_res_c = (fma_anan_q || !fma_sa_q) ? 64'h0000_0000_7FFF_FFFF : 64'hFFFF_FFFF_8000_0000;
        2'b01:   f2i_res_c = (fma_anan_q || !fma_sa_q) ? 64'hFFFF_FFFF_FFFF_FFFF : 64'h0000_0000_0000_0000;
        2'b10:   f2i_res_c = (fma_anan_q || !fma_sa_q) ? 64'h7FFF_FFFF_FFFF_FFFF : 64'h8000_0000_0000_0000;
        default: f2i_res_c = (fma_anan_q || !fma_sa_q) ? 64'hFFFF_FFFF_FFFF_FFFF : 64'h0000_0000_0000_0000;
      endcase
    end
  end

  // --------------------------------------------------------------------------
  // 5e. Restoring Digit-Recurrence Square Root (FSQRT.S / FSQRT.D)
  // --------------------------------------------------------------------------
  reg [10:0] sqrt_exp_q;
  reg [56:0] sqrt_rem_q;
  reg [54:0] sqrt_root_q;
  reg [55:0] sqrt_rad_q;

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
      sqrt_spec_hit_c = 1'b1;
      sqrt_spec_res_c = is_sp_q ? {32'hFFFFFFFF, fma_sa_q, 31'd0} : {fma_sa_q, 63'd0};
    end else if (fma_sa_q) begin
      sqrt_spec_hit_c = 1'b1;
      sqrt_spec_res_c = fma_qnan_val;
      sqrt_spec_nv_c  = 1'b1;
    end else if (fma_ainf_q) begin
      sqrt_spec_hit_c = 1'b1;
      sqrt_spec_res_c = is_sp_q ? 64'hFFFF_FFFF_7F80_0000 : 64'h7FF0_0000_0000_0000;
    end
  end

  wire [56:0] sqrt_rem_next = {sqrt_rem_q[54:0], sqrt_rad_q[55:54]};
  wire [56:0] sqrt_trial    = {sqrt_root_q, 2'b01};
  wire [57:0] sqrt_diff     = {1'b0, sqrt_rem_next} - {1'b0, sqrt_trial};
  wire        sqrt_ge       = !sqrt_diff[57];

  // Shared 54-bit Rounding Incrementer & Exponent+1 (FMA/FADD/FSUB/FMUL/FDIV/FCVT + FSQRT)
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

  wire        sqrt_carry    = is_sp_q ? rnd_sig_inc_q[24] : rnd_sig_inc_q[53];
  wire [10:0] sqrt_fexp     = sqrt_carry ? rnd_bexp_p1_q[10:0] : sqrt_exp_q;
  wire [51:0] sqrt_ffrac_dp = sqrt_carry ? 52'd0 : rnd_sig_inc_q[51:0];
  wire [22:0] sqrt_ffrac_sp = sqrt_carry ? 23'd0 : rnd_sig_inc_q[22:0];

  wire [63:0] sqrt_res_c    = fma_spec_hit_q ? fma_spec_res_q :
                              is_sp_q        ? {32'hFFFFFFFF, 1'b0, sqrt_fexp[7:0], sqrt_ffrac_sp} :
                                               {1'b0, sqrt_fexp, sqrt_ffrac_dp};
  wire [4:0]  sqrt_fflags_c = fma_spec_hit_q ? {fma_spec_nv_q, 4'b0000} : {4'b0000, sqrt_inexact_q};

  // Helper decode for active multi-cycle op in FSM
  wire op_q_fma_path = (op5_q[4:2] == 3'b100) || (op5_q == 5'b00000) || (op5_q == 5'b00001) || (op5_q == 5'b00010);
  wire op_q_fdiv     = (op5_q == 5'b00011);
  wire op_q_fsqrt    = (op5_q == 5'b01011);
  wire op_q_fcvt_sd  = (op5_q == 5'b01000) && is_sp_q;
  wire op_q_i2f      = (op5_q == 5'b11010);
  wire op_q_f2i      = (op5_q == 5'b11000);

  // Shared 3-stage rounder trigger strobes
  wire [6:0] div_load_step = is_sp_q ? 7'd31 : 7'd60;
  wire st_rnd1 = (op_q_fma_path && (step_q == (FMA_ADD_STEP + 7'd7))) ||
                 (op_q_fdiv     && (step_q == (div_load_step + 7'd1))) ||
                 (op_q_fcvt_sd  && (step_q == 7'd2)) ||
                 (op_q_i2f      && (step_q == 7'd3));
  wire st_rnd2 = (op_q_fma_path && (step_q == (FMA_ADD_STEP + 7'd8))) ||
                 (op_q_fdiv     && (step_q == (div_load_step + 7'd2))) ||
                 (op_q_fcvt_sd  && (step_q == 7'd3)) ||
                 (op_q_i2f      && (step_q == 7'd4));
  wire st_rnd3 = (op_q_fma_path && (step_q == (FMA_ADD_STEP + 7'd9))) ||
                 (op_q_fdiv     && (step_q == (div_load_step + 7'd3))) ||
                 (op_q_fcvt_sd  && (step_q == 7'd4)) ||
                 (op_q_i2f      && (step_q == 7'd5));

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
      fma_spec_dz_q    <= 1'b0;
      fma_c_fine68_q   <= 68'd0;
      fma_c_aligned_q  <= 163'd0;
      fma_c_sticky_q   <= 1'b0;
      fma_acc_lo_q     <= 82'd0;
      fma_acc_hi_q     <= 82'd0;
      fma_acc_c_q      <= 1'b0;
      fma_need_neg_q   <= 1'b0;
      fma_res_sign_q   <= 1'b0;
      fma_chunk_idx_q  <= 3'd0;
      fma_chunk_word_q <= 32'd0;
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
      div_rem_q        <= 54'd0;
      div_den_q        <= 54'd0;
      div_quo_q        <= 55'd0;
      f2i_rs2_q        <= 2'd0;
      f2i_mag_q        <= 64'd0;
      f2i_g_q          <= 1'b0;
      f2i_st_q         <= 1'b0;
      f2i_exp_ovf_q    <= 1'b0;
      f2i_rmag_q       <= 65'd0;
      f2i_inexact_q    <= 1'b0;
      f2i_neg_lo_q     <= 32'd0;
      f2i_lo_zero_q    <= 1'b0;
      f2i_valid_q      <= 1'b0;
      sqrt_exp_q       <= 11'd0;
      sqrt_rem_q       <= 57'd0;
      sqrt_root_q      <= 55'd0;
      sqrt_rad_q       <= 56'd0;
    end else if (!stall_i) begin
      if (state_q == S_IDLE) begin
        // Unpack raw A/B/C with .S NaN-boxing and FADD/FSUB/FMUL -> FMA mapping
        fma_ma_q    <= {!ua_exp_zero, ua_frac};
        fma_ea_q    <= ua_exp;
        fma_sa_q    <= ua_sign;
        fma_az_q    <= ua_zero;
        fma_ainf_q  <= ua_inf;
        fma_anan_q  <= ua_nan;
        fma_asnan_q <= ua_snan;
        f2i_rs2_q   <= rs2_field_i[1:0];

        if (is_addsub_op) begin
          // FADD(a, b) = a * (+1.0) + b; FSUB(a, b) = a * (+1.0) - b
          fma_mb_q    <= {1'b1, 52'd0};
          fma_eb_q    <= u_bias;
          fma_sb_q    <= 1'b0;
          fma_bz_q    <= 1'b0;
          fma_binf_q  <= 1'b0;
          fma_bnan_q  <= 1'b0;
          fma_bsnan_q <= 1'b0;
          fma_mc_q    <= {!ub_exp_zero, ub_frac};
          fma_ec_q    <= ub_rexp_eff;
          fma_sc_q    <= ub_sign;
          fma_raw_c_q <= is_sp ? {32'h7FFFFFFF, box_b_sp[30:0]} : fpr_src2_i[62:0];
          fma_cz_q    <= ub_zero;
          fma_cinf_q  <= ub_inf;
          fma_cnan_q  <= ub_nan;
          fma_csnan_q <= ub_snan;
        end else if (is_fmul) begin
          // FMUL(a, b) = a * b + (sign(a)^sign(b))*0.0 (preserves exact signed zero in all RMs!)
          fma_mb_q    <= {!ub_exp_zero, ub_frac};
          fma_eb_q    <= ub_rexp_eff;
          fma_sb_q    <= ub_sign;
          fma_bz_q    <= ub_zero;
          fma_binf_q  <= ub_inf;
          fma_bnan_q  <= ub_nan;
          fma_bsnan_q <= ub_snan;
          fma_mc_q    <= 53'd0;
          fma_ec_q    <= 13'sd1;
          fma_sc_q    <= ua_sign ^ ub_sign;
          fma_raw_c_q <= 63'd0;
          fma_cz_q    <= 1'b1;
          fma_cinf_q  <= 1'b0;
          fma_cnan_q  <= 1'b0;
          fma_csnan_q <= 1'b0;
        end else begin
          fma_mb_q    <= {!ub_exp_zero, ub_frac};
          fma_eb_q    <= ub_rexp_eff;
          fma_sb_q    <= ub_sign;
          fma_bz_q    <= ub_zero;
          fma_binf_q  <= ub_inf;
          fma_bnan_q  <= ub_nan;
          fma_bsnan_q <= ub_snan;
          fma_mc_q    <= {!uc_exp_zero, uc_frac};
          fma_ec_q    <= uc_rexp_eff;
          fma_sc_q    <= uc_sign;
          fma_raw_c_q <= is_sp ? {32'h7FFFFFFF, box_c_sp[30:0]} : fpr_src3_i[62:0];
          fma_cz_q    <= uc_zero;
          fma_cinf_q  <= uc_inf;
          fma_cnan_q  <= uc_nan;
          fma_csnan_q <= uc_snan;
        end
      end else begin
        // Shared 3-stage Rounder (FMA/FADD/FSUB/FMUL, FDIV, FCVT.S.D, FCVT.fp.int)
        if (st_rnd1) begin
          fma_sig_raw_q    <= fma_sig_raw_c;
          fma_biased_exp_q <= fma_bexp_out;
          fma_round_up_q   <= fma_ru_c;
          fma_inexact_q    <= fma_inexact_c;
          fma_not_tiny_q   <= fma_not_tiny_c;
          fma_sub1_q       <= fma_sub1_c;
        end else if (st_rnd2) begin
          rnd_sig_inc_q <= rnd_sig_inc;
          rnd_bexp_p1_q <= rnd_exp_p1;
        end else if (st_rnd3) begin
          fma_res_q    <= fma_res_c;
          fma_fflags_q <= fma_fflags_c;
        end

        // Operation-specific datapath progression
        if (op_q_fma_path) begin
          if (step_q == 7'd1) begin
            norm53_lz_q  <= norm53_lz_c;
            norm53_val_q <= norm53_in;
          end else if (step_q == 7'd2) begin
            fma_ma_q     <= norm53_shifted;
            fma_ea_q     <= fma_ea_q - $signed({7'd0, norm53_lz_q});
            norm53_lz_q  <= norm53_lz_c;
            norm53_val_q <= norm53_in;
          end else if (step_q == 7'd3) begin
            fma_mb_q     <= norm53_shifted;
            fma_eb_q     <= fma_eb_q - fma_bias_q - $signed({7'd0, norm53_lz_q});
            norm53_lz_q  <= norm53_lz_c;
            norm53_val_q <= norm53_in;
          end else if (step_q == 7'd4) begin
            fma_mc_q    <= norm53_shifted;
            fma_ec_q    <= fma_ec_q - fma_bias_q - $signed({7'd0, norm53_lz_q});
            fma_p_exp_q <= fma_ea_q + fma_eb_q;
          end else if (step_q == 7'd5) begin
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
            fma_spec_dz_q  <= 1'b0;
          end else if (step_q == 7'd6) begin
            fma_c_fine68_q <= fma_c_fine68_c;
          end else if (step_q == 7'd7) begin
            fma_c_aligned_q <= fma_c_aligned_c;
            fma_c_sticky_q  <= fma_c_sticky_c;
          end else if (step_q == FMA_ADD_STEP) begin
            fma_acc_lo_q <= fma_add82_s[81:0];
            fma_acc_c_q  <= fma_add82_s[82];
          end else if (step_q == (FMA_ADD_STEP + 7'd1)) begin
            fma_acc_hi_q <= fma_add82_s[81:0];
            fma_acc_c_q  <= fma_add82_s[82];
          end else if (step_q == (FMA_ADD_STEP + 7'd2)) begin
            fma_need_neg_q <= fma_neg_now;
            fma_acc_lo_q   <= fma_neg_now ? fma_add82_s[81:0] : fma_acc_lo_q;
            fma_acc_c_q    <= fma_neg_now ? fma_add82_s[82]   : 1'b0;
          end else if (step_q == (FMA_ADD_STEP + 7'd3)) begin
            fma_acc_hi_q   <= fma_need_neg_q ? fma_add82_s[81:0] : fma_acc_hi_q;
            fma_res_sign_q <= fma_need_neg_q ? fma_p_sign_q : (fma_eff_sub_q ? fma_c_sign_q : fma_p_sign_q);
          end else if (step_q == (FMA_ADD_STEP + 7'd4)) begin
            fma_chunk_idx_q  <= fma_chunk_idx;
            fma_chunk_word_q <= fma_chunk_word;
            fma_top85_q      <= fma_top85_c;
            fma_coarse_st_q  <= fma_coarse_st_c;
            fma_sum_zero_q   <= fma_mag_zero_c;
          end else if (step_q == (FMA_ADD_STEP + 7'd5)) begin
            fma_lzc_q        <= fma_lzc_c;
          end else if (step_q == (FMA_ADD_STEP + 7'd6)) begin
            fma_sig53_q      <= fma_sig53_c;
            fma_unb_g_q      <= fma_unb_g_c;
            fma_unb_st_q     <= fma_unb_st_c;
            fma_norm_exp_q   <= fma_nexp_c;
            fma_is_sub_out_q <= fma_is_sub_c;
            fma_sub_sh_q     <= fma_sub_sh_c;
          end
        end else if (op_q_fdiv) begin
          if (step_q == 7'd1) begin
            norm53_lz_q    <= norm53_lz_c;
            norm53_val_q   <= norm53_in;
            fma_spec_hit_q <= div_spec_hit_c;
            fma_spec_res_q <= div_spec_res_c;
            fma_spec_nv_q  <= div_spec_nv_c;
            fma_spec_dz_q  <= div_spec_dz_c;
          end else if (step_q == 7'd2) begin
            fma_ma_q     <= norm53_shifted;
            fma_ea_q     <= fma_ea_q - $signed({7'd0, norm53_lz_q});
            norm53_lz_q  <= norm53_lz_c;
            norm53_val_q <= norm53_in;
          end else if (step_q == 7'd3) begin
            fma_mb_q <= norm53_shifted;
            fma_eb_q <= fma_eb_q - fma_bias_q - $signed({7'd0, norm53_lz_q});
          end else if (step_q == 7'd4) begin
            div_rem_q      <= {1'b0, fma_ma_q};
            div_den_q      <= {1'b0, fma_mb_q};
            div_quo_q      <= 55'd0;
            fma_p_exp_q    <= fma_ea_q - fma_eb_q;
            fma_res_sign_q <= fma_sa_q ^ fma_sb_q;
            fma_sum_zero_q <= 1'b0;
          end else if (step_q == div_load_step) begin
            fma_sig53_q      <= div_sig53_c;
            fma_unb_g_q      <= div_g_c;
            fma_unb_st_q     <= div_st_c;
            fma_norm_exp_q   <= div_nexp_c;
            fma_is_sub_out_q <= div_is_sub_c;
            fma_sub_sh_q     <= div_sub_sh_c;
          end else if (step_q < div_load_step) begin
            div_rem_q <= div_ge ? {div_sub[52:0], 1'b0} : {div_rem_q[52:0], 1'b0};
            div_quo_q <= {div_quo_q[53:0], div_ge};
          end
        end else if (op_q_fcvt_sd) begin
          if (step_q == 7'd1) begin
            fma_sig53_q      <= sd_sig53_c;
            fma_unb_g_q      <= sd_g_c;
            fma_unb_st_q     <= sd_st_c;
            fma_norm_exp_q   <= sd_nexp_c;
            fma_is_sub_out_q <= sd_is_sub_c;
            fma_sub_sh_q     <= sd_sub_sh_c;
            fma_res_sign_q   <= fma_sa_q;
            fma_sum_zero_q   <= 1'b0;
            fma_spec_hit_q   <= sd_spec_hit_c;
            fma_spec_res_q   <= sd_spec_res_c;
            fma_spec_nv_q    <= sd_spec_nv_c;
            fma_spec_dz_q    <= 1'b0;
          end
        end else if (op_q_i2f) begin
          if (step_q == 7'd2) begin
            fma_sig53_q      <= i2f_sig53_c;
            fma_unb_g_q      <= i2f_g_c;
            fma_unb_st_q     <= i2f_st_c;
            fma_norm_exp_q   <= i2f_nexp_c;
            fma_is_sub_out_q <= 1'b0;
            fma_sub_sh_q     <= 6'd0;
            fma_res_sign_q   <= i2f_s1_sign_q;
            fma_sum_zero_q   <= 1'b0;
            fma_spec_hit_q   <= i2f_s1_zero_q;
            fma_spec_res_q   <= is_sp_q ? 64'hFFFF_FFFF_0000_0000 : 64'd0;
            fma_spec_nv_q    <= 1'b0;
            fma_spec_dz_q    <= 1'b0;
          end
        end else if (op_q_f2i) begin
          if (step_q == 7'd1) begin
            f2i_mag_q     <= f2i_mag_c;
            f2i_g_q       <= f2i_g_c;
            f2i_st_q      <= f2i_st_c;
            f2i_exp_ovf_q <= f2i_exp_ovf;
          end else if (step_q == 7'd2) begin
            f2i_rmag_q    <= f2i_rmag_c;
            f2i_inexact_q <= f2i_g_q || f2i_st_q;
          end else if (step_q == 7'd3) begin
            f2i_neg_lo_q  <= ~f2i_rmag_q[31:0] + 32'd1;
            f2i_lo_zero_q <= (f2i_rmag_q[31:0] == 32'd0);
            f2i_valid_q   <= f2i_valid_c;
          end else if (step_q == 7'd4) begin
            fma_res_q    <= f2i_res_c;
            fma_fflags_q <= f2i_fflags_c;
          end
        end else if (op_q_fsqrt) begin
          if (step_q == 7'd1) begin
            norm53_lz_q    <= norm53_lz_c;
            norm53_val_q   <= norm53_in;
            fma_spec_hit_q <= sqrt_spec_hit_c;
            fma_spec_res_q <= sqrt_spec_res_c;
            fma_spec_nv_q  <= sqrt_spec_nv_c;
            fma_spec_dz_q  <= 1'b0;
          end else if (step_q == 7'd2) begin
            fma_ma_q <= norm53_shifted;
            fma_ea_q <= fma_ea_q - $signed({7'd0, norm53_lz_q});
          end else if (step_q == 7'd3) begin
            sqrt_exp_q  <= sqrt_exp_b[10:0];
            sqrt_rem_q  <= 57'd0;
            sqrt_root_q <= 55'd0;
            sqrt_rad_q  <= sqrt_rad_ini;
          end else if (step_q == (is_sp_q ? 7'd29 : 7'd58)) begin
            rnd_sig_inc_q  <= rnd_sig_inc;
            rnd_bexp_p1_q  <= rnd_exp_p1;
            sqrt_inexact_q <= sqrt_inexact;
          end else if (step_q == (is_sp_q ? 7'd30 : 7'd59)) begin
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
  end

  // ==========================================================================
  // 6. Final Output Multiplexer & Pipeline Register (2-way mux!)
  // ==========================================================================
  wire op_q_is_2cyc = (op5_q == 5'b10100) || (op5_q == 5'b00101) || ((op5_q == 5'b01000) && !is_sp_q);
  wire [63:0] multicyc_res    = op_q_is_2cyc ? res_2cyc    : fma_res_q;
  wire [4:0]  multicyc_fflags = op_q_is_2cyc ? fflags_2cyc : fma_fflags_q;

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

  wire _unused = &{1'b0, is_fdiv, rs2_field_i[4:2], s2_ds_subn_sh[23], div_sub[53],
                   fma_acc_hi_q[81:80], sqrt_exp_b[12:11], sqrt_root_q[54], rnd_bexp_p1_q[12:11], 1'b0};

endmodule

`default_nettype wire
