`timescale 1ns / 1ps
`default_nettype none

// ============================================================================
// Sukuna-RISC: pipelined floating-point unit shared by the harts (RV64FD)
// ============================================================================
// Takes one instruction per cycle from the harts, in round robin.  There is no
// flush and no stall: an accepted instruction leaves the unit after a fixed
// number of cycles (see sukuna_fp_len), except that divisions and square roots
// run one at a time beside the pipeline.
//
// req_block_i refuses the request of a hart in this cycle through req_ready_o
// only: the turn order still counts it, so it also holds back the harts behind.
//
// Cycle counting.  The accepting cycle is 0; an instruction of length L has
// resp_valid_o in cycle L.  The result, flags and tag are given without a
// further register: the hart takes them into its own flip-flop.
//
// Exit slots.  One table holds, for each of the next 16 cycles, whether an
// instruction leaves in that cycle, for which hart, and what it writes.  An
// instruction is accepted only if the slot of its length is free, so that no
// two instructions leave in the same cycle.  A division claims the slot of an
// instruction of length 17 when 17 cycles remain; no fused operation is taken
// in that cycle.  As every user of the shared rounder uses it in the cycles
// L-3, L-2 and L-1, free exit slots also mean a free rounder.
//
// Pipeline (name of the flip-flops written at the end of the stage):
//   E          arbitration, NaN-boxing and field split, operand assignment
//   s0 - s1    leading zeros, normalization of the three mantissas
//   s2 - s6    53x53 multiplier, exponent difference, alignment of the addend
//   s7 - s9    164-bit sum in both carry cases, selection by the sign
//   s10 - s12  coarse word select, leading zeros, fine shift
//   r1 - r3    rounding shared by every operation that rounds
// The other operations run beside it from E and reach the rounder through one
// input register (FCVT.S.D, integer to FP) or go to the exit on their own
// (moves, sign injection and FCLASS; compare, FMIN/FMAX, FCVT.D.S; FP to
// integer).
//
// The data flip-flops of the pipeline have no reset and no enable; only valid
// bits, the arbiter's turn and the division counter are reset.  The registers
// of the divider hold their operands and destination with an enable.  The main
// control bits that drive a wide word have copies, each used by its own slice
// of the word.
// ============================================================================

`include "sukuna_defines.vh"

module sukuna_fp_pipe #(
  parameter NUM_HARTS = `NUM_HARTS,
  parameter XLEN      = `XLEN,
  parameter TAG_W     = 3,
  parameter MUL_LAT   = `FP_MUL_LAT
)(
  input  wire                      clk_i,
  input  wire                      rst_ni,

  // Requests, one set per hart.  A request is taken in a cycle where valid and
  // ready are both set; the requester holds the values until then.
  input  wire [NUM_HARTS-1:0]      req_valid_i,
  output wire [NUM_HARTS-1:0]      req_ready_o,
  input  wire [NUM_HARTS-1:0]      req_block_i,   // refuse, see above
  input  wire [NUM_HARTS*8-1:0]    req_len_i,     // from sukuna_fp_len
  input  wire [NUM_HARTS*5-1:0]    req_rd_i,
  input  wire [NUM_HARTS*TAG_W-1:0] req_tag_i,
  input  wire [NUM_HARTS*7-1:0]    req_funct7_i,
  input  wire [NUM_HARTS*3-1:0]    req_funct3_i,  // rounding mode resolved
  input  wire [NUM_HARTS*5-1:0]    req_rs2_i,
  input  wire [NUM_HARTS*XLEN-1:0] req_fpr1_i,
  input  wire [NUM_HARTS*XLEN-1:0] req_fpr2_i,
  input  wire [NUM_HARTS*XLEN-1:0] req_fpr3_i,
  input  wire [NUM_HARTS*XLEN-1:0] req_gpr1_i,

  // Response of this cycle; resp_valid_o has one bit per hart.
  output wire [NUM_HARTS-1:0]      resp_valid_o,
  output wire [XLEN-1:0]           resp_data_o,
  output wire [4:0]                resp_fflags_o,
  output wire [4:0]                resp_rd_o,
  output wire [TAG_W-1:0]          resp_tag_o,
  output wire                      resp_wfpr_o,
  output wire                      resp_wgpr_o,

  // The response of the next cycle.
  output wire [NUM_HARTS-1:0]      next_valid_o,
  output wire [4:0]                next_rd_o,
  output wire                      next_wfpr_o,

  // Bit n of hart h: the response n cycles from now writes the FP registers.
  output wire [NUM_HARTS*6-1:0]    fpr_slot_o,

  output wire                      div_busy_o
);

  generate
    if (MUL_LAT != 5) begin : g_unsupported_mul_lat
      // The stage plan is built for a five-stage multiplier.
      sukuna_fp_pipe_needs_mul_lat_5 u_error ();
    end
  endgenerate

  // Length classes, the bits of req_len_i.
  localparam C_1C  = 0;
  localparam C_CMP = 1;
  localparam C_2C  = 2;
  localparam C_SD  = 3;
  localparam C_F2I = 4;
  localparam C_I2F = 5;
  localparam C_FMA = 6;
  localparam C_DIV = 7;

  // Sources of the exit multiplexer.
  localparam X_RND = 0;
  localparam X_1C  = 1;
  localparam X_CMP = 2;
  localparam X_2C  = 3;
  localparam X_F2I = 4;

  localparam NS = 17;  // exit slots 0..16

  // --------------------------------------------------------------------------
  // Arbitration
  // --------------------------------------------------------------------------
  reg [1:0] rr_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  reg [NUM_HARTS-1:0] win_c;      // one-hot: the first requester in turn order
  reg [NUM_HARTS-1:0] blocked_c;  // another requester is ahead of this hart
  reg                 win_found;
  reg                 ahead;
  reg                 seen;
  integer             h, i, k;
  always @(*) begin
    win_c     = {NUM_HARTS{1'b0}};
    win_found = 1'b0;
    for (i = 0; i < NUM_HARTS; i = i + 1) begin
      k = {30'd0, rr_q} + i;
      if (k >= NUM_HARTS) k = k - NUM_HARTS;
      if (!win_found && req_valid_i[k]) begin
        win_found = 1'b1;
        win_c[k]  = 1'b1;
      end
    end
    for (h = 0; h < NUM_HARTS; h = h + 1) begin
      ahead = 1'b0;
      seen  = 1'b0;
      for (i = 0; i < NUM_HARTS; i = i + 1) begin
        k = {30'd0, rr_q} + i;
        if (k >= NUM_HARTS) k = k - NUM_HARTS;
        if (k == h) seen = 1'b1;
        if (!seen && req_valid_i[k]) ahead = 1'b1;
      end
      blocked_c[h] = ahead;
    end
  end

  // Exit slots already taken, for the lengths of the classes below 17.
  wire [NUM_HARTS*NS-1:0] v_bus;
  wire [NUM_HARTS*NS-1:0] fw_bus;
  reg busy2_c, busy3_c, busy5_c, busy6_c, busy7_c;
  integer hb;
  always @(*) begin
    busy2_c = 1'b0;
    busy3_c = 1'b0;
    busy5_c = 1'b0;
    busy6_c = 1'b0;
    busy7_c = 1'b0;
    for (hb = 0; hb < NUM_HARTS; hb = hb + 1) begin
      busy2_c = busy2_c | v_bus[hb*NS + 2];
      busy3_c = busy3_c | v_bus[hb*NS + 3];
      busy5_c = busy5_c | v_bus[hb*NS + 5];
      busy6_c = busy6_c | v_bus[hb*NS + 6];
      busy7_c = busy7_c | v_bus[hb*NS + 7];
    end
  end

  reg div_busy_q;  /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg div_claim_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  // Bit order of the classes: {div, fma, i2f, f2i, sd, 2c, cmp, 1c}.
  wire [7:0] free_c = {!div_busy_q, !div_claim_q, !busy7_c, !busy6_c,
                       !busy6_c, !busy5_c, !busy3_c, !busy2_c};

  wire [NUM_HARTS-1:0] fire_c;
  genvar gh;
  generate
    for (gh = 0; gh < NUM_HARTS; gh = gh + 1) begin : g_hs
      assign req_ready_o[gh] = (|(req_len_i[gh*8 +: 8] & free_c)) && !blocked_c[gh] &&
                               !req_block_i[gh];
      assign fire_c[gh]      = req_valid_i[gh] && req_ready_o[gh];
    end
  endgenerate

  wire any_fire = |fire_c;

  integer hr;
  reg [1:0] rr_next_c;
  always @(*) begin
    rr_next_c = rr_q;
    for (hr = 0; hr < NUM_HARTS; hr = hr + 1) begin
      if (fire_c[hr]) rr_next_c = (hr == NUM_HARTS - 1) ? 2'd0 : (hr[1:0] + 2'd1);
    end
  end

  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) rr_q <= 2'd0;
    else         rr_q <= rr_next_c;
  end

  // --------------------------------------------------------------------------
  // E: the winning request, NaN-boxing, field split, operand assignment
  // --------------------------------------------------------------------------
  // Per hart, before the selection: the NaN-box of each operand and whether the
  // first operand is read as single precision (FCVT.S.D and FCVT.D.S read the
  // other format than they write), and the operations that place the operands.
  wire [NUM_HARTS-1:0] box_a_h, box_b_h, box_c_h, src_sp_h, fmul_h, addsub_h;
  generate
    for (gh = 0; gh < NUM_HARTS; gh = gh + 1) begin : g_box
      wire [4:0] op5_h = req_funct7_i[gh*7 + 2 +: 5];
      wire       sp_h  = (req_funct7_i[gh*7 +: 2] == 2'b00);
      assign box_a_h[gh]  = &req_fpr1_i[gh*XLEN + 32 +: 32];
      assign box_b_h[gh]  = &req_fpr2_i[gh*XLEN + 32 +: 32];
      assign box_c_h[gh]  = &req_fpr3_i[gh*XLEN + 32 +: 32];
      assign src_sp_h[gh] = (op5_h == 5'b01000) ? !sp_h : sp_h;
      assign fmul_h[gh]   = (op5_h == 5'b00010);
      assign addsub_h[gh] = (op5_h[4:1] == 4'b0000);
    end
  endgenerate

  reg [6:0]       w_funct7;
  reg [2:0]       w_funct3;
  reg [4:0]       w_rs2;
  reg [XLEN-1:0]  w_fpr1, w_fpr2, w_fpr3, w_gpr1;
  reg [7:0]       w_len;
  reg [4:0]       w_rd;
  reg [TAG_W-1:0] w_tag;
  reg [1:0]       w_hart;
  integer hw;
  always @(*) begin
    w_funct7 = 7'd0;
    w_funct3 = 3'd0;
    w_rs2    = 5'd0;
    w_fpr1   = {XLEN{1'b0}};
    w_fpr2   = {XLEN{1'b0}};
    w_fpr3   = {XLEN{1'b0}};
    w_gpr1   = {XLEN{1'b0}};
    w_len    = 8'd0;
    w_rd     = 5'd0;
    w_tag    = {TAG_W{1'b0}};
    w_hart   = 2'd0;
    for (hw = 0; hw < NUM_HARTS; hw = hw + 1) begin
      w_funct7 = w_funct7 | ({7{win_c[hw]}} & req_funct7_i[hw*7 +: 7]);
      w_funct3 = w_funct3 | ({3{win_c[hw]}} & req_funct3_i[hw*3 +: 3]);
      w_rs2    = w_rs2    | ({5{win_c[hw]}} & req_rs2_i[hw*5 +: 5]);
      w_fpr1   = w_fpr1   | ({XLEN{win_c[hw]}} & req_fpr1_i[hw*XLEN +: XLEN]);
      w_fpr2   = w_fpr2   | ({XLEN{win_c[hw]}} & req_fpr2_i[hw*XLEN +: XLEN]);
      w_fpr3   = w_fpr3   | ({XLEN{win_c[hw]}} & req_fpr3_i[hw*XLEN +: XLEN]);
      w_gpr1   = w_gpr1   | ({XLEN{win_c[hw]}} & req_gpr1_i[hw*XLEN +: XLEN]);
      w_len    = w_len    | ({8{win_c[hw]}} & req_len_i[hw*8 +: 8]);
      w_rd     = w_rd     | ({5{win_c[hw]}} & req_rd_i[hw*5 +: 5]);
      w_tag    = w_tag    | ({TAG_W{win_c[hw]}} & req_tag_i[hw*TAG_W +: TAG_W]);
      w_hart   = w_hart   | ({2{win_c[hw]}} & hw[1:0]);
    end
  end

  wire [4:0] op5   = w_funct7[6:2];
  wire       is_sp = (w_funct7[1:0] == 2'b00); // 00: .S, 01: .D

  wire is_fmul       = |(win_c & fmul_h);
  wire is_addsub_op  = |(win_c & addsub_h);
  wire src_is_sp     = |(win_c & src_sp_h);
  wire a_boxed       = |(win_c & box_a_h);
  wire b_boxed       = |(win_c & box_b_h);
  wire c_boxed       = |(win_c & box_c_h);

  wire [63:0] op_a_dp = w_fpr1;
  wire [63:0] op_b_dp = w_fpr2;

  // Unboxed upper 32 bits != 0xFFFFFFFF -> canonical SP qNaN 0x7FC00000
  wire [31:0] box_a_sp = a_boxed ? w_fpr1[31:0] : 32'h7FC0_0000;
  wire [31:0] box_b_sp = b_boxed ? w_fpr2[31:0] : 32'h7FC0_0000;
  wire [31:0] box_c_sp = c_boxed ? w_fpr3[31:0] : 32'h7FC0_0000;

  wire        ua_sign = src_is_sp ? box_a_sp[31] : op_a_dp[63];
  wire        ub_sign = is_sp     ? box_b_sp[31] : op_b_dp[63];
  wire        uc_sign = is_sp     ? box_c_sp[31] : w_fpr3[63];

  wire [10:0] ua_rexp = src_is_sp ? {3'b000, box_a_sp[30:23]} : op_a_dp[62:52];
  wire [10:0] ub_rexp = is_sp     ? {3'b000, box_b_sp[30:23]} : op_b_dp[62:52];
  wire [10:0] uc_rexp = is_sp     ? {3'b000, box_c_sp[30:23]} : w_fpr3[62:52];

  wire [51:0] ua_frac = src_is_sp ? {box_a_sp[22:0], 29'd0} : op_a_dp[51:0];
  wire [51:0] ub_frac = is_sp     ? {box_b_sp[22:0], 29'd0} : op_b_dp[51:0];
  wire [51:0] uc_frac = is_sp     ? {box_c_sp[22:0], 29'd0} : w_fpr3[51:0];

  wire ua_exp_all1 = src_is_sp ? (&box_a_sp[30:23]) : (&op_a_dp[62:52]);
  wire ub_exp_all1 = is_sp     ? (&box_b_sp[30:23]) : (&op_b_dp[62:52]);
  wire uc_exp_all1 = is_sp     ? (&box_c_sp[30:23]) : (&w_fpr3[62:52]);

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

  wire signed [12:0] u_bias_a    = src_is_sp ? 13'sd127  : 13'sd1023;
  wire signed [12:0] u_emin_a    = src_is_sp ? -13'sd126 : -13'sd1022;
  wire signed [12:0] u_bias      = is_sp     ? 13'sd127  : 13'sd1023;
  wire signed [12:0] ua_exp      = ua_exp_zero ? u_emin_a : ($signed({2'b00, ua_rexp}) - u_bias_a);
  wire signed [12:0] ub_rexp_eff = ub_exp_zero ? 13'sd1 : $signed({2'b00, ub_rexp});
  wire signed [12:0] uc_rexp_eff = uc_exp_zero ? 13'sd1 : $signed({2'b00, uc_rexp});

  // E flip-flops.  Only the valid bits are reset.
  reg [4:0]          e_op5_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg                e_is_sp_q;  /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg                e_src_sp_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [2:0]          e_rm_q;     /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [1:0]          e_rs2_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [52:0]         e_ma_q;     /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [52:0]         e_mb_q;     /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [52:0]         e_mc_q;     /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg signed [12:0]  e_ea_q;     /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg signed [12:0]  e_eb_q;     /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg signed [12:0]  e_ec_q;     /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg                e_sa_q, e_sb_q, e_sc_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg                e_az_q, e_bz_q, e_cz_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg                e_ainf_q, e_binf_q, e_cinf_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg                e_anan_q, e_bnan_q, e_cnan_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg                e_asnan_q, e_bsnan_q, e_csnan_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  (* shreg_extract = "no" *) reg [62:0] e_raw_c_q;  /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [XLEN-1:0]     e_fpr1_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [XLEN-1:0]     e_fpr2_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [XLEN-1:0]     e_gpr1_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg                e_box_a_q;  /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg                e_box_b_q;  /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  always @(posedge clk_i) begin
    e_op5_q    <= op5;
    e_is_sp_q  <= is_sp;
    e_src_sp_q <= src_is_sp;
    e_rm_q     <= w_funct3;
    e_rs2_q    <= w_rs2[1:0];
    e_fpr1_q   <= w_fpr1;
    e_fpr2_q   <= w_fpr2;
    e_gpr1_q   <= w_gpr1;
    e_box_a_q  <= a_boxed;
    e_box_b_q  <= b_boxed;

    // Unpack raw A/B/C with .S NaN-boxing and FADD/FSUB/FMUL -> FMA mapping
    e_ma_q    <= {!ua_exp_zero, ua_frac};
    e_ea_q    <= ua_exp;
    e_sa_q    <= ua_sign;
    e_az_q    <= ua_zero;
    e_ainf_q  <= ua_inf;
    e_anan_q  <= ua_nan;
    e_asnan_q <= ua_snan;

    if (is_addsub_op) begin
      // FADD(a, b) = a * (+1.0) + b; FSUB(a, b) = a * (+1.0) - b
      e_mb_q    <= {1'b1, 52'd0};
      e_eb_q    <= u_bias;
      e_sb_q    <= 1'b0;
      e_bz_q    <= 1'b0;
      e_binf_q  <= 1'b0;
      e_bnan_q  <= 1'b0;
      e_bsnan_q <= 1'b0;
      e_mc_q    <= {!ub_exp_zero, ub_frac};
      e_ec_q    <= ub_rexp_eff;
      e_sc_q    <= ub_sign;
      e_raw_c_q <= is_sp ? {32'h7FFFFFFF, box_b_sp[30:0]} : w_fpr2[62:0];
      e_cz_q    <= ub_zero;
      e_cinf_q  <= ub_inf;
      e_cnan_q  <= ub_nan;
      e_csnan_q <= ub_snan;
    end else if (is_fmul) begin
      // FMUL(a, b) = a * b + (sign(a)^sign(b))*0.0 (preserves exact signed zero in all RMs!)
      e_mb_q    <= {!ub_exp_zero, ub_frac};
      e_eb_q    <= ub_rexp_eff;
      e_sb_q    <= ub_sign;
      e_bz_q    <= ub_zero;
      e_binf_q  <= ub_inf;
      e_bnan_q  <= ub_nan;
      e_bsnan_q <= ub_snan;
      e_mc_q    <= 53'd0;
      e_ec_q    <= 13'sd1;
      e_sc_q    <= ua_sign ^ ub_sign;
      e_raw_c_q <= 63'd0;
      e_cz_q    <= 1'b1;
      e_cinf_q  <= 1'b0;
      e_cnan_q  <= 1'b0;
      e_csnan_q <= 1'b0;
    end else begin
      e_mb_q    <= {!ub_exp_zero, ub_frac};
      e_eb_q    <= ub_rexp_eff;
      e_sb_q    <= ub_sign;
      e_bz_q    <= ub_zero;
      e_binf_q  <= ub_inf;
      e_bnan_q  <= ub_nan;
      e_bsnan_q <= ub_snan;
      e_mc_q    <= {!uc_exp_zero, uc_frac};
      e_ec_q    <= uc_rexp_eff;
      e_sc_q    <= uc_sign;
      e_raw_c_q <= is_sp ? {32'h7FFFFFFF, box_c_sp[30:0]} : w_fpr3[62:0];
      e_cz_q    <= uc_zero;
      e_cinf_q  <= uc_inf;
      e_cnan_q  <= uc_nan;
      e_csnan_q <= uc_snan;
    end
  end

  // --------------------------------------------------------------------------
  // Division and square root: count of the remaining cycles
  // --------------------------------------------------------------------------
  wire div_fire  = any_fire && w_len[C_DIV];
  wire is_fsqrt  = (op5 == 5'b01011);
  wire [6:0] div_len = is_fsqrt ? (is_sp ? 7'd33 : 7'd62) : (is_sp ? 7'd34 : 7'd63);

  // Cycles from the current one to the response; 0 when the divider is free.
  // div_fin_q marks the cycle, four before the response, in which the quotient
  // or the root is complete and is written to the rounder's input register.
  reg [6:0] div_cnt_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg       div_fin_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  wire [6:0] div_cnt_d = div_fire ? (div_len - 7'd1) :
                         (div_cnt_q != 7'd0) ? (div_cnt_q - 7'd1) : 7'd0;
  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      div_cnt_q   <= 7'd0;
      div_busy_q  <= 1'b0;
      div_claim_q <= 1'b0;
      div_fin_q   <= 1'b0;
    end else begin
      div_cnt_q   <= div_cnt_d;
      div_busy_q  <= (div_cnt_d != 7'd0);
      div_claim_q <= (div_cnt_d == 7'd17);
      div_fin_q   <= (div_cnt_d == 7'd4);
    end
  end

  // Where the response of the division goes, and which operation it is.
  reg             d_sqrt_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [1:0]       d_hart_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [4:0]       d_rd_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [TAG_W-1:0] d_tag_q;  /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  always @(posedge clk_i) begin
    if (div_fire) begin
      d_sqrt_q <= is_fsqrt;
      d_hart_q <= w_hart;
      d_rd_q   <= w_rd;
      d_tag_q  <= w_tag;
    end
  end

  assign div_busy_o = div_busy_q;

  // --------------------------------------------------------------------------
  // Exit slot table.  Slot n of cycle t: an instruction leaves in cycle t+n.
  // --------------------------------------------------------------------------
  // An accepted instruction of length L is put into slot L-1 of the next cycle.
  wire [NS-1:0] pos_w;
  assign pos_w[0]     = 1'b0;
  assign pos_w[1]     = w_len[C_1C];
  assign pos_w[2]     = w_len[C_CMP];
  assign pos_w[3]     = 1'b0;
  assign pos_w[4]     = w_len[C_2C];
  assign pos_w[5]     = w_len[C_SD] || w_len[C_F2I];
  assign pos_w[6]     = w_len[C_I2F];
  assign pos_w[15:7]  = 9'd0;
  assign pos_w[16]    = w_len[C_FMA];

  wire w_wgpr = w_len[C_CMP] || w_len[C_F2I] || (w_len[C_1C] && (op5 == 5'b11100));

  wire [4:0] w_src;
  assign w_src[X_RND] = w_len[C_SD] || w_len[C_I2F] || w_len[C_FMA];
  assign w_src[X_1C]  = w_len[C_1C];
  assign w_src[X_CMP] = w_len[C_CMP];
  assign w_src[X_2C]  = w_len[C_2C];
  assign w_src[X_F2I] = w_len[C_F2I];

  // The valid bits, per hart, and the bits of them that write the FP registers.
  generate
    for (gh = 0; gh < NUM_HARTS; gh = gh + 1) begin : g_slot_v
      reg [NS-1:0] v_q;  /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
      reg [NS-1:0] fw_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

      wire claim_h = div_claim_q && (d_hart_q == gh[1:0]);
      wire [NS-1:0] ins = {NS{fire_c[gh]}} & pos_w;
      wire [NS-1:0] clm = {claim_h, 16'd0};

      always @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni) begin
          v_q  <= {NS{1'b0}};
          fw_q <= {NS{1'b0}};
        end else begin
          v_q  <= {1'b0, v_q[NS-1:1]} | ins | clm;
          fw_q <= {1'b0, fw_q[NS-1:1]} | (ins & {NS{!w_wgpr}}) | clm;
        end
      end

      assign v_bus[gh*NS +: NS]  = v_q;
      assign fw_bus[gh*NS +: NS] = fw_q;

      assign resp_valid_o[gh]     = v_q[0];
      assign next_valid_o[gh]     = v_q[1];
      assign fpr_slot_o[gh*6 +: 6] = fw_q[5:0];
    end
  endgenerate

  // Register number, tag and source of each slot.
  wire [NS*5-1:0]     m_rd_bus;
  wire [NS*TAG_W-1:0] m_tag_bus;
  wire [NS*5-1:0]     m_src_bus;
  genvar gn;
  generate
    for (gn = 0; gn < NS; gn = gn + 1) begin : g_slot_m
      reg [4:0]       rd_q;  /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
      reg [TAG_W-1:0] tag_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
      reg [4:0]       src_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

      wire ins_n = (|fire_c) && pos_w[gn];
      wire clm_n = (gn == NS - 1) && div_claim_q;

      wire [4:0]       rd_shift;
      wire [TAG_W-1:0] tag_shift;
      wire [4:0]       src_shift;
      if (gn < NS - 1) begin : g_shift
        assign rd_shift  = m_rd_bus[(gn+1)*5 +: 5];
        assign tag_shift = m_tag_bus[(gn+1)*TAG_W +: TAG_W];
        assign src_shift = m_src_bus[(gn+1)*5 +: 5];
      end else begin : g_top
        assign rd_shift  = 5'd0;
        assign tag_shift = {TAG_W{1'b0}};
        assign src_shift = 5'd0;
      end

      always @(posedge clk_i) begin
        rd_q  <= ins_n ? w_rd  : clm_n ? d_rd_q  : rd_shift;
        tag_q <= ins_n ? w_tag : clm_n ? d_tag_q : tag_shift;
        src_q <= ins_n ? w_src : clm_n ? (5'd1 << X_RND) : src_shift;
      end

      assign m_rd_bus[gn*5 +: 5]           = rd_q;
      assign m_tag_bus[gn*TAG_W +: TAG_W]  = tag_q;
      assign m_src_bus[gn*5 +: 5]          = src_q;
    end
  endgenerate

  reg [NUM_HARTS-1:0] v0_c, fw0_c, fw1_c;
  integer ho;
  always @(*) begin
    for (ho = 0; ho < NUM_HARTS; ho = ho + 1) begin
      v0_c[ho]  = v_bus[ho*NS];
      fw0_c[ho] = fw_bus[ho*NS];
      fw1_c[ho] = fw_bus[ho*NS + 1];
    end
  end

  assign resp_rd_o   = m_rd_bus[0 +: 5];
  assign resp_tag_o  = m_tag_bus[0 +: TAG_W];
  assign resp_wfpr_o = |fw0_c;
  assign resp_wgpr_o = (|v0_c) && !(|fw0_c);
  assign next_rd_o   = m_rd_bus[5 +: 5];
  assign next_wfpr_o = |fw1_c;

  // --------------------------------------------------------------------------
  // Shared functions
  // --------------------------------------------------------------------------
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

  // Leading zeros of a 53-bit mantissa (63 for zero).
  function [5:0] lz53;
    input [52:0] m;
    reg [31:0] hi32, lo32;
    begin
      hi32 = m[52:21];
      lo32 = {m[20:0], 11'd0};
      lz53 = (hi32 != 32'd0) ? {1'b0, clz32(hi32)} : {1'b1, clz32(lo32)};
    end
  endfunction

  // --------------------------------------------------------------------------
  // s0: leading zeros of the three mantissas
  // --------------------------------------------------------------------------
  // The operand flags that the exponent stage (s3) needs, carried down.
  localparam FL_SA = 0,  FL_SB = 1,  FL_SC = 2;
  localparam FL_AZ = 3,  FL_BZ = 4,  FL_CZ = 5;
  localparam FL_AINF = 6,  FL_BINF = 7,  FL_CINF = 8;
  localparam FL_ANAN = 9,  FL_BNAN = 10, FL_CNAN = 11;
  localparam FL_ASNAN = 12, FL_BSNAN = 13, FL_CSNAN = 14;
  localparam FL_NEG_P = 15, FL_NEG_C = 16;

  wire e_neg_prod = e_op5_q[4] && e_op5_q[1]; // FNMSUB (10010), FNMADD (10011) only
  wire e_neg_c    = e_op5_q[0];               // FSUB (00001), FMSUB (10001), FNMADD (10011)

  wire [16:0] e_flags = {e_neg_c, e_neg_prod, e_csnan_q, e_bsnan_q, e_asnan_q,
                         e_cnan_q, e_bnan_q, e_anan_q, e_cinf_q, e_binf_q, e_ainf_q,
                         e_cz_q, e_bz_q, e_az_q, e_sc_q, e_sb_q, e_sa_q};

  wire [5:0] lz_a_c = lz53(e_ma_q);
  wire [5:0] lz_b_c = lz53(e_mb_q);
  wire [5:0] lz_c_c = lz53(e_mc_q);

  reg [52:0]        s0_ma_q, s0_mb_q, s0_mc_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  (* dont_touch = "true" *) reg [5:0] s0_lza0_q, s0_lza1_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  (* dont_touch = "true" *) reg [5:0] s0_lzb0_q, s0_lzb1_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  (* dont_touch = "true" *) reg [5:0] s0_lzc0_q, s0_lzc1_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg signed [12:0] s0_ea_q, s0_eb_q, s0_ec_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [16:0]        s0_fl_q;                      /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg               s0_is_sp_q;                   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [2:0]         s0_rm_q;                      /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  always @(posedge clk_i) begin
    s0_ma_q    <= e_ma_q;
    s0_mb_q    <= e_mb_q;
    s0_mc_q    <= e_mc_q;
    s0_lza0_q  <= lz_a_c;
    s0_lza1_q  <= lz_a_c;
    s0_lzb0_q  <= lz_b_c;
    s0_lzb1_q  <= lz_b_c;
    s0_lzc0_q  <= lz_c_c;
    s0_lzc1_q  <= lz_c_c;
    s0_ea_q    <= e_ea_q;
    s0_eb_q    <= e_eb_q;
    s0_ec_q    <= e_ec_q;
    s0_fl_q    <= e_flags;
    s0_is_sp_q <= e_is_sp_q;
    s0_rm_q    <= e_rm_q;
  end

  // --------------------------------------------------------------------------
  // s1: normalization shift and exponent correction
  // --------------------------------------------------------------------------
  wire [52:0] s1_ma_lo = s0_ma_q << s0_lza0_q;
  wire [52:0] s1_ma_hi = s0_ma_q << s0_lza1_q;
  wire [52:0] s1_mb_lo = s0_mb_q << s0_lzb0_q;
  wire [52:0] s1_mb_hi = s0_mb_q << s0_lzb1_q;
  wire [52:0] s1_mc_lo = s0_mc_q << s0_lzc0_q;
  wire [52:0] s1_mc_hi = s0_mc_q << s0_lzc1_q;

  wire signed [12:0] s0_bias = s0_is_sp_q ? 13'sd127 : 13'sd1023;

  reg [52:0]        s1_ma_q, s1_mb_q, s1_mc_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg signed [12:0] s1_ea_q, s1_eb_q, s1_ec_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [16:0]        s1_fl_q;                      /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg               s1_is_sp_q;                   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [2:0]         s1_rm_q;                      /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  always @(posedge clk_i) begin
    s1_ma_q    <= {s1_ma_hi[52:27], s1_ma_lo[26:0]};
    s1_mb_q    <= {s1_mb_hi[52:27], s1_mb_lo[26:0]};
    s1_mc_q    <= {s1_mc_hi[52:27], s1_mc_lo[26:0]};
    s1_ea_q    <= s0_ea_q - $signed({7'd0, s0_lza0_q});
    s1_eb_q    <= s0_eb_q - s0_bias - $signed({7'd0, s0_lzb0_q});
    s1_ec_q    <= s0_ec_q - s0_bias - $signed({7'd0, s0_lzc0_q});
    s1_fl_q    <= s0_fl_q;
    s1_is_sp_q <= s0_is_sp_q;
    s1_rm_q    <= s0_rm_q;
  end

  // --------------------------------------------------------------------------
  // s2 - s6: 53x53 multiplier (4x 27x27 DSP tiles, 106-bit exact)
  // --------------------------------------------------------------------------
  wire [25:0] fp_a_lo = s1_ma_q[25:0];
  wire [26:0] fp_a_hi = s1_ma_q[52:26];
  wire [25:0] fp_b_lo = s1_mb_q[25:0];
  wire [26:0] fp_b_hi = s1_mb_q[52:26];

  wire [51:0] fp_p_ll;
  wire [52:0] fp_p_lh, fp_p_hl;
  wire [53:0] fp_p_hh;

  am_mul #(.AW(26), .BW(26), .SIGNED(0), .LAT(MUL_LAT - 2)) u_fp_mul_ll (
    .clk(clk_i), .en(1'b1), .a(fp_a_lo), .b(fp_b_lo), .p(fp_p_ll)
  );
  am_mul #(.AW(26), .BW(27), .SIGNED(0), .LAT(MUL_LAT - 2)) u_fp_mul_lh (
    .clk(clk_i), .en(1'b1), .a(fp_a_lo), .b(fp_b_hi), .p(fp_p_lh)
  );
  am_mul #(.AW(27), .BW(26), .SIGNED(0), .LAT(MUL_LAT - 2)) u_fp_mul_hl (
    .clk(clk_i), .en(1'b1), .a(fp_a_hi), .b(fp_b_lo), .p(fp_p_hl)
  );
  am_mul #(.AW(27), .BW(27), .SIGNED(0), .LAT(MUL_LAT - 2)) u_fp_mul_hh (
    .clk(clk_i), .en(1'b1), .a(fp_a_hi), .b(fp_b_hi), .p(fp_p_hh)
  );

  reg [53:0]  fp_mul_mid_q;     /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [105:0] fp_mul_hilo_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [105:0] fp_mul_prod106_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  wire [79:0] fp_mul_hi80 = fp_mul_hilo_q[105:26] + {26'd0, fp_mul_mid_q};

  always @(posedge clk_i) begin
    fp_mul_mid_q     <= {1'b0, fp_p_lh} + {1'b0, fp_p_hl};
    fp_mul_hilo_q    <= {fp_p_hh, fp_p_ll};
    fp_mul_prod106_q <= {fp_mul_hi80, fp_mul_hilo_q[25:0]};
  end

  wire [105:0] mul_mant_prod = fp_mul_prod106_q;

  // --------------------------------------------------------------------------
  // s2: exponent of the product
  // --------------------------------------------------------------------------
  reg signed [12:0] s2_p_exp_q, s2_ec_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [52:0]        s2_mc_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [16:0]        s2_fl_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg               s2_is_sp_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [2:0]         s2_rm_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  always @(posedge clk_i) begin
    s2_p_exp_q <= s1_ea_q + s1_eb_q;
    s2_ec_q    <= s1_ec_q;
    s2_mc_q    <= s1_mc_q;
    s2_fl_q    <= s1_fl_q;
    s2_is_sp_q <= s1_is_sp_q;
    s2_rm_q    <= s1_rm_q;
  end

  // --------------------------------------------------------------------------
  // s3: exponent difference, signs and special values
  // --------------------------------------------------------------------------
  // A special result is carried as its kind, its sign and NV, and packed by
  // the last rounding stage.  The addend that passes through is carried on the
  // side as it came in.
  localparam [2:0] K_NONE = 3'd0, K_QNAN = 3'd1, K_INF = 3'd2, K_ZERO = 3'd3, K_C = 3'd4;

  wire        s2_cz     = s2_fl_q[FL_CZ];
  wire        p_sign_c  = (s2_fl_q[FL_SA] ^ s2_fl_q[FL_SB]) ^ s2_fl_q[FL_NEG_P];
  wire        c_sign_c  = s2_fl_q[FL_SC] ^ s2_fl_q[FL_NEG_C];
  wire        eff_sub_c = s2_cz ? 1'b0 : (p_sign_c ^ c_sign_c);
  wire signed [12:0] d_c = (s2_p_exp_q + 13'sd56) - s2_ec_q;
  wire        d_le0_c    = !s2_cz && (d_c <= 13'sd0);
  wire        d_ge161_c  = !s2_cz && (d_c >= 13'sd161);
  wire [7:0]  sh_amt_c   = (s2_cz || d_le0_c) ? 8'd0 :
                           d_ge161_c          ? 8'd161 : d_c[7:0];
  wire signed [12:0] bexp_c = d_le0_c ? s2_ec_q : (s2_p_exp_q + 13'sd56);

  wire inf_mul_zero = (s2_fl_q[FL_AINF] && s2_fl_q[FL_BZ]) || (s2_fl_q[FL_BINF] && s2_fl_q[FL_AZ]);
  wire any_snan     = s2_fl_q[FL_ASNAN] || s2_fl_q[FL_BSNAN] || s2_fl_q[FL_CSNAN];
  wire any_nan      = s2_fl_q[FL_ANAN]  || s2_fl_q[FL_BNAN]  || s2_fl_q[FL_CNAN];
  wire prod_inf     = !any_nan && (s2_fl_q[FL_AINF] || s2_fl_q[FL_BINF]) && !s2_fl_q[FL_AZ] && !s2_fl_q[FL_BZ];
  wire inf_sub_inf  = !any_nan && prod_inf && s2_fl_q[FL_CINF] && (p_sign_c != c_sign_c);

  reg [2:0] kind_c;
  reg       ksign_c;
  reg       nv_c;
  always @(*) begin
    kind_c  = K_NONE;
    ksign_c = 1'b0;
    nv_c    = 1'b0;
    if (any_nan || inf_mul_zero || inf_sub_inf) begin
      kind_c = K_QNAN;
      nv_c   = any_snan || inf_mul_zero || inf_sub_inf;
    end else if (prod_inf) begin
      kind_c  = K_INF;
      ksign_c = p_sign_c;
    end else if (s2_fl_q[FL_CINF]) begin
      kind_c  = K_INF;
      ksign_c = c_sign_c;
    end else if (s2_fl_q[FL_AZ] || s2_fl_q[FL_BZ]) begin
      if (s2_cz) begin
        kind_c  = K_ZERO;
        ksign_c = (p_sign_c == c_sign_c) ? p_sign_c : (s2_rm_q == 3'b010);
      end else begin
        kind_c  = K_C;
        ksign_c = c_sign_c;
      end
    end
  end

  reg [52:0]        s3_mc_q;      /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  (* dont_touch = "true" *) reg [3:0] s3_sh0_q, s3_sh1_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [3:0]         s3_sh_hi_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg               s3_cz_q, s3_d_le0_q, s3_d_ge161_q, s3_eff_sub_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg               s3_p_sign_q, s3_c_sign_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg signed [12:0] s3_base_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [2:0]         s3_kind_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg               s3_ksign_q, s3_nv_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg               s3_is_sp_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [2:0]         s3_rm_q;      /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  always @(posedge clk_i) begin
    s3_mc_q      <= s2_mc_q;
    s3_sh0_q     <= sh_amt_c[3:0];
    s3_sh1_q     <= sh_amt_c[3:0];
    s3_sh_hi_q   <= sh_amt_c[7:4];
    s3_cz_q      <= s2_cz;
    s3_d_le0_q   <= d_le0_c;
    s3_d_ge161_q <= d_ge161_c;
    s3_eff_sub_q <= eff_sub_c;
    s3_p_sign_q  <= p_sign_c;
    s3_c_sign_q  <= c_sign_c;
    s3_base_q    <= bexp_c;
    s3_kind_q    <= kind_c;
    s3_ksign_q   <= ksign_c;
    s3_nv_q      <= nv_c;
    s3_is_sp_q   <= s2_is_sp_q;
    s3_rm_q      <= s2_rm_q;
  end

  // --------------------------------------------------------------------------
  // s4: fine 0..15 right shift of the addend mantissa
  // --------------------------------------------------------------------------
  wire [67:0] fine_lo = {s3_mc_q, 15'd0} >> s3_sh0_q;
  wire [67:0] fine_hi = {s3_mc_q, 15'd0} >> s3_sh1_q;

  reg [67:0]        s4_fine_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  (* dont_touch = "true" *) reg [5:0] s4_place0_q, s4_place1_q, s4_place2_q, s4_place3_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg               s4_d_le0_q, s4_eff_sub_q, s4_p_sign_q, s4_c_sign_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg signed [12:0] s4_base_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [2:0]         s4_kind_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg               s4_ksign_q, s4_nv_q, s4_is_sp_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [2:0]         s4_rm_q;      /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  // {cz, d >= 161, coarse 16-bit word of the shift}
  wire [5:0] s3_place = {s3_cz_q, s3_d_ge161_q, s3_sh_hi_q};

  always @(posedge clk_i) begin
    s4_fine_q    <= {fine_hi[67:34], fine_lo[33:0]};
    s4_place0_q  <= s3_place;
    s4_place1_q  <= s3_place;
    s4_place2_q  <= s3_place;
    s4_place3_q  <= s3_place;
    s4_d_le0_q   <= s3_d_le0_q;
    s4_eff_sub_q <= s3_eff_sub_q;
    s4_p_sign_q  <= s3_p_sign_q;
    s4_c_sign_q  <= s3_c_sign_q;
    s4_base_q    <= s3_base_q;
    s4_kind_q    <= s3_kind_q;
    s4_ksign_q   <= s3_ksign_q;
    s4_nv_q      <= s3_nv_q;
    s4_is_sp_q   <= s3_is_sp_q;
    s4_rm_q      <= s3_rm_q;
  end

  // --------------------------------------------------------------------------
  // s5: coarse 16-bit word placement of the addend into the 163-bit frame
  // --------------------------------------------------------------------------
  // Returns {aligned addend[162:0], sticky}.
  function [163:0] align_c;
    input [5:0]  place;
    input [67:0] fine;
    reg [162:0] a;
    reg         st;
    begin
      if (place[5]) begin
        a  = 163'd0;
        st = 1'b0;
      end else if (place[4]) begin
        a  = 163'd0;
        st = 1'b1;
      end else begin
        case (place[3:0])
          4'd0:  begin a = {2'd0,   fine, 93'd0};        st = 1'b0; end
          4'd1:  begin a = {18'd0,  fine, 77'd0};        st = 1'b0; end
          4'd2:  begin a = {34'd0,  fine, 61'd0};        st = 1'b0; end
          4'd3:  begin a = {50'd0,  fine, 45'd0};        st = 1'b0; end
          4'd4:  begin a = {66'd0,  fine, 29'd0};        st = 1'b0; end
          4'd5:  begin a = {82'd0,  fine, 13'd0};        st = 1'b0; end
          4'd6:  begin a = {98'd0,  fine[67:3]};         st = |fine[2:0];  end
          4'd7:  begin a = {114'd0, fine[67:19]};        st = |fine[18:0]; end
          4'd8:  begin a = {130'd0, fine[67:35]};        st = |fine[34:0]; end
          4'd9:  begin a = {146'd0, fine[67:51]};        st = |fine[50:0]; end
          default: begin a = {162'd0, fine[67]};         st = |fine[66:0]; end
        endcase
      end
      align_c = {a, st};
    end
  endfunction

  wire [163:0] align0 = align_c(s4_place0_q, s4_fine_q);
  wire [163:0] align1 = align_c(s4_place1_q, s4_fine_q);
  wire [163:0] align2 = align_c(s4_place2_q, s4_fine_q);
  wire [163:0] align3 = align_c(s4_place3_q, s4_fine_q);

  reg [81:0]        s5_c_lo_q, s5_c_hi_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg               s5_d_le0_q, s5_eff_sub_q, s5_p_sign_q, s5_c_sign_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg signed [12:0] s5_base_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [2:0]         s5_kind_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg               s5_ksign_q, s5_nv_q, s5_is_sp_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [2:0]         s5_rm_q;      /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  always @(posedge clk_i) begin
    s5_c_lo_q    <= {align1[81:41], align0[40:0]};
    s5_c_hi_q    <= {align3[163:123], align2[122:82]};
    s5_d_le0_q   <= s4_d_le0_q;
    s5_eff_sub_q <= s4_eff_sub_q;
    s5_p_sign_q  <= s4_p_sign_q;
    s5_c_sign_q  <= s4_c_sign_q;
    s5_base_q    <= s4_base_q;
    s5_kind_q    <= s4_kind_q;
    s5_ksign_q   <= s4_ksign_q;
    s5_nv_q      <= s4_nv_q;
    s5_is_sp_q   <= s4_is_sp_q;
    s5_rm_q      <= s4_rm_q;
  end

  // --------------------------------------------------------------------------
  // s6: the addend waits for the product
  // --------------------------------------------------------------------------
  reg [81:0]        s6_c_lo_q, s6_c_hi_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  (* dont_touch = "true" *) reg s6_eff_sub0_q, s6_eff_sub1_q, s6_eff_sub2_q, s6_eff_sub3_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  (* dont_touch = "true" *) reg s6_d_le0_0_q, s6_d_le0_1_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg               s6_p_sign_q, s6_c_sign_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg signed [12:0] s6_base_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [2:0]         s6_kind_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg               s6_ksign_q, s6_nv_q, s6_is_sp_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [2:0]         s6_rm_q;      /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  always @(posedge clk_i) begin
    s6_c_lo_q     <= s5_c_lo_q;
    s6_c_hi_q     <= s5_c_hi_q;
    s6_eff_sub0_q <= s5_eff_sub_q;
    s6_eff_sub1_q <= s5_eff_sub_q;
    s6_eff_sub2_q <= s5_eff_sub_q;
    s6_eff_sub3_q <= s5_eff_sub_q;
    s6_d_le0_0_q  <= s5_d_le0_q;
    s6_d_le0_1_q  <= s5_d_le0_q;
    s6_p_sign_q   <= s5_p_sign_q;
    s6_c_sign_q   <= s5_c_sign_q;
    s6_base_q     <= s5_base_q;
    s6_kind_q     <= s5_kind_q;
    s6_ksign_q    <= s5_ksign_q;
    s6_nv_q       <= s5_nv_q;
    s6_is_sp_q    <= s5_is_sp_q;
    s6_rm_q       <= s5_rm_q;
  end

  // --------------------------------------------------------------------------
  // s7: lower 82 bits of the sum, for both carry-in values
  // --------------------------------------------------------------------------
  // X = C + (+-P) + eff_sub is the sum; for a subtraction Y = C + ~P = X - 1,
  // so that a negative X is turned positive by taking ~Y.
  wire [163:0] p_ext0 = s6_d_le0_0_q ? 164'd1 : {57'd0, mul_mant_prod, 1'b0};
  wire [163:0] p_ext1 = s6_d_le0_1_q ? 164'd1 : {57'd0, mul_mant_prod, 1'b0};
  wire [81:0]  p_lo_op = {s6_eff_sub1_q ? ~p_ext0[81:41] : p_ext0[81:41],
                          s6_eff_sub0_q ? ~p_ext0[40:0]  : p_ext0[40:0]};
  wire [81:0]  p_hi_op = {s6_eff_sub3_q ? ~p_ext1[163:123] : p_ext1[163:123],
                          s6_eff_sub2_q ? ~p_ext1[122:82]  : p_ext1[122:82]};

  wire [81:0] x_lo_s, y_lo_s;
  wire        x_lo_co, y_lo_co;
  am_add #(.W(82)) u_add_x_lo (
    .a(s6_c_lo_q), .b(p_lo_op), .ci(s6_eff_sub0_q), .s(x_lo_s), .co(x_lo_co)
  );
  am_add #(.W(82)) u_add_y_lo (
    .a(s6_c_lo_q), .b(p_lo_op), .ci(1'b0), .s(y_lo_s), .co(y_lo_co)
  );

  reg [81:0]        s7_x_lo_q, s7_y_lo_q, s7_c_hi_q, s7_p_hi_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg               s7_x_co_q, s7_y_co_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg               s7_eff_sub_q, s7_p_sign_q, s7_c_sign_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg signed [12:0] s7_base_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [2:0]         s7_kind_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg               s7_ksign_q, s7_nv_q, s7_is_sp_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [2:0]         s7_rm_q;      /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  always @(posedge clk_i) begin
    s7_x_lo_q    <= x_lo_s;
    s7_x_co_q    <= x_lo_co;
    s7_y_lo_q    <= y_lo_s;
    s7_y_co_q    <= y_lo_co;
    s7_c_hi_q    <= s6_c_hi_q;
    s7_p_hi_q    <= p_hi_op;
    s7_eff_sub_q <= s6_eff_sub0_q;
    s7_p_sign_q  <= s6_p_sign_q;
    s7_c_sign_q  <= s6_c_sign_q;
    s7_base_q    <= s6_base_q;
    s7_kind_q    <= s6_kind_q;
    s7_ksign_q   <= s6_ksign_q;
    s7_nv_q      <= s6_nv_q;
    s7_is_sp_q   <= s6_is_sp_q;
    s7_rm_q      <= s6_rm_q;
  end

  // --------------------------------------------------------------------------
  // s8: upper 82 bits of both sums
  // --------------------------------------------------------------------------
  wire [81:0] x_hi_s, y_hi_s;
  wire        x_hi_co, y_hi_co;
  am_add #(.W(82)) u_add_x_hi (
    .a(s7_c_hi_q), .b(s7_p_hi_q), .ci(s7_x_co_q), .s(x_hi_s), .co(x_hi_co)
  );
  am_add #(.W(82)) u_add_y_hi (
    .a(s7_c_hi_q), .b(s7_p_hi_q), .ci(s7_y_co_q), .s(y_hi_s), .co(y_hi_co)
  );

  reg [81:0]        s8_x_lo_q, s8_y_lo_q, s8_x_hi_q, s8_y_hi_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  (* dont_touch = "true" *) reg s8_eff_sub0_q, s8_eff_sub1_q, s8_eff_sub2_q, s8_eff_sub3_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  (* dont_touch = "true" *) reg s8_co0_q, s8_co1_q, s8_co2_q, s8_co3_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg               s8_p_sign_q, s8_c_sign_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg signed [12:0] s8_base_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [2:0]         s8_kind_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg               s8_ksign_q, s8_nv_q, s8_is_sp_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [2:0]         s8_rm_q;      /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  always @(posedge clk_i) begin
    s8_x_lo_q     <= s7_x_lo_q;
    s8_y_lo_q     <= s7_y_lo_q;
    s8_x_hi_q     <= x_hi_s;
    s8_y_hi_q     <= y_hi_s;
    s8_eff_sub0_q <= s7_eff_sub_q;
    s8_eff_sub1_q <= s7_eff_sub_q;
    s8_eff_sub2_q <= s7_eff_sub_q;
    s8_eff_sub3_q <= s7_eff_sub_q;
    s8_co0_q      <= x_hi_co;
    s8_co1_q      <= x_hi_co;
    s8_co2_q      <= x_hi_co;
    s8_co3_q      <= x_hi_co;
    s8_p_sign_q   <= s7_p_sign_q;
    s8_c_sign_q   <= s7_c_sign_q;
    s8_base_q     <= s7_base_q;
    s8_kind_q     <= s7_kind_q;
    s8_ksign_q    <= s7_ksign_q;
    s8_nv_q       <= s7_nv_q;
    s8_is_sp_q    <= s7_is_sp_q;
    s8_rm_q       <= s7_rm_q;
  end

  // --------------------------------------------------------------------------
  // s9: the magnitude of the sum and its sign
  // --------------------------------------------------------------------------
  // Negative: a subtraction whose X has no carry out of bit 163.
  wire neg0 = s8_eff_sub0_q && !s8_co0_q;
  wire neg1 = s8_eff_sub1_q && !s8_co1_q;
  wire neg2 = s8_eff_sub2_q && !s8_co2_q;
  wire neg3 = s8_eff_sub3_q && !s8_co3_q;

  reg [81:0]        s9_lo_q, s9_hi_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg               s9_sign_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg signed [12:0] s9_base_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [2:0]         s9_kind_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg               s9_ksign_q, s9_nv_q, s9_is_sp_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [2:0]         s9_rm_q;      /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  always @(posedge clk_i) begin
    s9_lo_q    <= {neg1 ? ~s8_y_lo_q[81:41] : s8_x_lo_q[81:41],
                   neg0 ? ~s8_y_lo_q[40:0]  : s8_x_lo_q[40:0]};
    s9_hi_q    <= {neg3 ? ~s8_y_hi_q[81:41] : s8_x_hi_q[81:41],
                   neg2 ? ~s8_y_hi_q[40:0]  : s8_x_hi_q[40:0]};
    s9_sign_q  <= neg0 ? s8_p_sign_q : (s8_eff_sub0_q ? s8_c_sign_q : s8_p_sign_q);
    s9_base_q  <= s8_base_q;
    s9_kind_q  <= s8_kind_q;
    s9_ksign_q <= s8_ksign_q;
    s9_nv_q    <= s8_nv_q;
    s9_is_sp_q <= s8_is_sp_q;
    s9_rm_q    <= s8_rm_q;
  end

  // --------------------------------------------------------------------------
  // s10: coarse 32-bit chunk select and the 85 bits from it
  // --------------------------------------------------------------------------
  wire [161:0] fma_mag162 = {s9_hi_q[79:0], s9_lo_q};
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

  reg [2:0]         s10_idx_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [31:0]        s10_word_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [84:0]        s10_top85_q;  /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg               s10_coarse_st_q, s10_sum_zero_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg               s10_sign_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg signed [12:0] s10_base_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [2:0]         s10_kind_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg               s10_ksign_q, s10_nv_q, s10_is_sp_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [2:0]         s10_rm_q;     /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  always @(posedge clk_i) begin
    s10_idx_q       <= fma_chunk_idx;
    s10_word_q      <= fma_chunk_word;
    s10_top85_q     <= fma_top85_c;
    s10_coarse_st_q <= fma_coarse_st_c;
    s10_sum_zero_q  <= fma_mag_zero_c;
    s10_sign_q      <= s9_sign_q;
    s10_base_q      <= s9_base_q;
    s10_kind_q      <= s9_kind_q;
    s10_ksign_q     <= s9_ksign_q;
    s10_nv_q        <= s9_nv_q;
    s10_is_sp_q     <= s9_is_sp_q;
    s10_rm_q        <= s9_rm_q;
  end

  // --------------------------------------------------------------------------
  // s11: leading zeros
  // --------------------------------------------------------------------------
  wire [7:0] fma_lzc_c = {s10_idx_q, clz32(s10_word_q)};

  (* dont_touch = "true" *) reg [4:0] s11_sh0_q, s11_sh1_q, s11_sh2_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [7:0]         s11_lzc_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [84:0]        s11_top85_q;  /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg               s11_coarse_st_q, s11_sum_zero_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg               s11_sign_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg signed [12:0] s11_base_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [2:0]         s11_kind_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg               s11_ksign_q, s11_nv_q, s11_is_sp_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [2:0]         s11_rm_q;     /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  always @(posedge clk_i) begin
    s11_sh0_q       <= fma_lzc_c[4:0];
    s11_sh1_q       <= fma_lzc_c[4:0];
    s11_sh2_q       <= fma_lzc_c[4:0];
    s11_lzc_q       <= fma_lzc_c;
    s11_top85_q     <= s10_top85_q;
    s11_coarse_st_q <= s10_coarse_st_q;
    s11_sum_zero_q  <= s10_sum_zero_q;
    s11_sign_q      <= s10_sign_q;
    s11_base_q      <= s10_base_q;
    s11_kind_q      <= s10_kind_q;
    s11_ksign_q     <= s10_ksign_q;
    s11_nv_q        <= s10_nv_q;
    s11_is_sp_q     <= s10_is_sp_q;
    s11_rm_q        <= s10_rm_q;
  end

  // --------------------------------------------------------------------------
  // s12: fine 0..31 left shift and the denormal shift amount
  // --------------------------------------------------------------------------
  wire [84:0] norm85_0 = s11_top85_q << s11_sh0_q;
  wire [84:0] norm85_1 = s11_top85_q << s11_sh1_q;
  wire [84:0] norm85_2 = s11_top85_q << s11_sh2_q;
  wire [84:0] fma_norm85 = {norm85_2[84:58], norm85_1[57:29], norm85_0[28:0]};

  wire [52:0]        fma_sig53_c   = s11_is_sp_q ? {29'd0, fma_norm85[84:61]} : fma_norm85[84:32];
  wire               fma_unb_g_c   = s11_is_sp_q ? fma_norm85[60] : fma_norm85[31];
  wire               fma_unb_st_c  = (s11_is_sp_q ? (|fma_norm85[59:0]) : (|fma_norm85[30:0])) || s11_coarse_st_q;
  wire signed [12:0] fma_nexp_c    = s11_base_q - $signed({5'd0, s11_lzc_q});
  wire signed [12:0] s11_emin      = s11_is_sp_q ? -13'sd126 : -13'sd1022;
  wire               fma_is_sub_c  = (fma_nexp_c < s11_emin);
  wire signed [12:0] fma_sub_diff  = s11_emin - fma_nexp_c;
  wire [5:0]         fma_sub_sh_c  = (!fma_is_sub_c) ? 6'd0 :
                                     (fma_sub_diff >= 13'sd55) ? 6'd55 : fma_sub_diff[5:0];

  reg [52:0]        s12_sig53_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg               s12_g_q, s12_st_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg signed [12:0] s12_nexp_q;     /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg               s12_is_sub_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [5:0]         s12_sub_sh_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg               s12_sign_q, s12_sum_zero_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [2:0]         s12_kind_q;     /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg               s12_ksign_q, s12_nv_q, s12_is_sp_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [2:0]         s12_rm_q;       /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  always @(posedge clk_i) begin
    s12_sig53_q    <= fma_sig53_c;
    s12_g_q        <= fma_unb_g_c;
    s12_st_q       <= fma_unb_st_c;
    s12_nexp_q     <= fma_nexp_c;
    s12_is_sub_q   <= fma_is_sub_c;
    s12_sub_sh_q   <= fma_sub_sh_c;
    s12_sign_q     <= s11_sign_q;
    s12_sum_zero_q <= s11_sum_zero_q;
    s12_kind_q     <= s11_kind_q;
    s12_ksign_q    <= s11_ksign_q;
    s12_nv_q       <= s11_nv_q;
    s12_is_sp_q    <= s11_is_sp_q;
    s12_rm_q       <= s11_rm_q;
  end

  // --------------------------------------------------------------------------
  // The addend that passes through, from E to the last rounding stage.  No
  // reset, no enable and no register style: it may go into shift registers.  The
  // E stage itself stays out of them, its input comes late.
  // --------------------------------------------------------------------------
  localparam CD = 15;
  wire [(CD+1)*63-1:0] cd_bus;
  assign cd_bus[62:0] = e_raw_c_q;
  genvar gc;
  generate
    for (gc = 0; gc < CD; gc = gc + 1) begin : g_cd
      reg [62:0] c_q;
      always @(posedge clk_i) c_q <= cd_bus[gc*63 +: 63];
      assign cd_bus[(gc+1)*63 +: 63] = c_q;
    end
  endgenerate
  wire [62:0] r2_raw_c = cd_bus[CD*63 +: 63]; // in step with the r2 flip-flops

  // --------------------------------------------------------------------------
  // Valid bits of the paths that write the rounder's input register
  // --------------------------------------------------------------------------
  reg e_sd_q, sd_v_q;               /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg e_i2f_q, i2f0_v_q, i2f1_v_q;  /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      e_sd_q   <= 1'b0;
      sd_v_q   <= 1'b0;
      e_i2f_q  <= 1'b0;
      i2f0_v_q <= 1'b0;
      i2f1_v_q <= 1'b0;
    end else begin
      e_sd_q   <= any_fire && w_len[C_SD];
      sd_v_q   <= e_sd_q;
      e_i2f_q  <= any_fire && w_len[C_I2F];
      i2f0_v_q <= e_i2f_q;
      i2f1_v_q <= i2f0_v_q;
    end
  end

  wire [31:0] e_a_sp = e_box_a_q ? e_fpr1_q[31:0] : 32'h7FC0_0000;
  wire [31:0] e_b_sp = e_box_b_q ? e_fpr2_q[31:0] : 32'h7FC0_0000;

  // --------------------------------------------------------------------------
  // FCVT.S.D (DP -> SP): the operand in the form of the rounder
  // --------------------------------------------------------------------------
  reg [2:0] sd_kind_c;
  reg       sd_ksign_c;
  reg       sd_nv_c;
  always @(*) begin
    sd_kind_c  = K_NONE;
    sd_ksign_c = 1'b0;
    sd_nv_c    = 1'b0;
    if (e_anan_q) begin
      sd_kind_c = K_QNAN;
      sd_nv_c   = e_asnan_q;
    end else if (e_ainf_q) begin
      sd_kind_c  = K_INF;
      sd_ksign_c = e_sa_q;
    end else if (e_az_q) begin
      sd_kind_c  = K_ZERO;
      sd_ksign_c = e_sa_q;
    end
  end

  wire               sd_dp_subn  = !e_ma_q[52] && !e_az_q;
  wire [52:0]        sd_sig53_c  = sd_dp_subn ? 53'd0 : {29'd0, e_ma_q[52:29]};
  wire               sd_g_c      = sd_dp_subn ? 1'b0  : e_ma_q[28];
  wire               sd_st_c     = sd_dp_subn ? 1'b1  : (|e_ma_q[27:0]);
  wire signed [12:0] sd_nexp_c   = e_ea_q;
  wire               sd_is_sub_c = sd_dp_subn || (sd_nexp_c < -13'sd126);
  wire signed [12:0] sd_sub_diff = -13'sd126 - sd_nexp_c;
  wire [5:0]         sd_sub_sh_c = (!sd_is_sub_c) ? 6'd0 :
                                   (sd_dp_subn || (sd_sub_diff >= 13'sd55)) ? 6'd55 : sd_sub_diff[5:0];

  reg [52:0]        sd_sig_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg               sd_g_q, sd_st_q, sd_is_sub_q, sd_sign_q, sd_is_sp_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg signed [12:0] sd_nexp_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [5:0]         sd_sub_sh_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [2:0]         sd_kind_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg               sd_ksign_q, sd_nv_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [2:0]         sd_rm_q;     /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  always @(posedge clk_i) begin
    sd_sig_q    <= sd_sig53_c;
    sd_g_q      <= sd_g_c;
    sd_st_q     <= sd_st_c;
    sd_nexp_q   <= sd_nexp_c;
    sd_is_sub_q <= sd_is_sub_c;
    sd_sub_sh_q <= sd_sub_sh_c;
    sd_sign_q   <= e_sa_q;
    sd_kind_q   <= sd_kind_c;
    sd_ksign_q  <= sd_ksign_c;
    sd_nv_q     <= sd_nv_c;
    sd_is_sp_q  <= e_is_sp_q;
    sd_rm_q     <= e_rm_q;
  end

  // --------------------------------------------------------------------------
  // FCVT.S/D.W/WU/L/LU: invert, absolute value and leading zeros, normalize
  // --------------------------------------------------------------------------
  wire is_unsigned_int = e_rs2_q[0];
  wire is_word_int     = !e_rs2_q[1];
  wire sign_int_comb   = !is_unsigned_int && (is_word_int ? e_gpr1_q[31] : e_gpr1_q[63]);
  wire [63:0] int_in_ext = is_word_int ? {{32{sign_int_comb}}, e_gpr1_q[31:0]} : e_gpr1_q;
  wire [31:0] i2f_lo_xor = int_in_ext[31:0] ^ {32{sign_int_comb}};
  wire [31:0] i2f_hi_xor = int_in_ext[63:32] ^ {32{sign_int_comb}};

  reg [31:0] i2f_abs_lo_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [31:0] i2f_hi_xor_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg        i2f_carry_lo_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg        i2f_sign0_q, i2f_zero0_q, i2f_word_q, i2f_is_sp0_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [2:0]  i2f_rm0_q;      /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  always @(posedge clk_i) begin
    i2f_abs_lo_q   <= i2f_lo_xor + {31'd0, sign_int_comb};
    i2f_hi_xor_q   <= i2f_hi_xor;
    i2f_carry_lo_q <= sign_int_comb && (e_gpr1_q[31:0] == 32'd0);
    i2f_sign0_q    <= sign_int_comb;
    i2f_zero0_q    <= is_word_int ? (e_gpr1_q[31:0] == 32'd0) :
                      ((e_gpr1_q[63:32] == 32'd0) && (e_gpr1_q[31:0] == 32'd0));
    i2f_word_q     <= is_word_int;
    i2f_is_sp0_q   <= e_is_sp_q;
    i2f_rm0_q      <= e_rm_q;
  end

  wire [31:0] i2f_abs_hi = i2f_hi_xor_q + {31'd0, i2f_carry_lo_q};
  wire        i2f_hi_nz  = !i2f_word_q &&
                           (i2f_carry_lo_q ? (i2f_hi_xor_q != 32'hFFFFFFFF) :
                                             (i2f_hi_xor_q != 32'd0));
  wire [4:0]  i2f_clz_hi = clz32(i2f_abs_hi);
  wire [4:0]  i2f_clz_lo = clz32(i2f_abs_lo_q);
  wire [4:0]  i2f_clz    = i2f_hi_nz ? i2f_clz_hi : i2f_clz_lo;
  wire [63:0] i2f_val64  = i2f_hi_nz ? {i2f_abs_hi, i2f_abs_lo_q} : {i2f_abs_lo_q, 32'd0};

  reg [63:0] i2f_val64_q;  /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  (* dont_touch = "true" *) reg [4:0] i2f_clz0_q, i2f_clz1_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg        i2f_hi_nz_q;  /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg        i2f_sign1_q, i2f_zero1_q, i2f_is_sp1_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [2:0]  i2f_rm1_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  always @(posedge clk_i) begin
    i2f_val64_q  <= i2f_val64;
    i2f_clz0_q   <= i2f_clz;
    i2f_clz1_q   <= i2f_clz;
    i2f_hi_nz_q  <= i2f_hi_nz;
    i2f_sign1_q  <= i2f_sign0_q;
    i2f_zero1_q  <= i2f_zero0_q;
    i2f_is_sp1_q <= i2f_is_sp0_q;
    i2f_rm1_q    <= i2f_rm0_q;
  end

  wire [5:0]         i2f_lzc    = i2f_hi_nz_q ? {1'b0, i2f_clz0_q} : {1'b1, i2f_clz0_q};
  wire [63:0]        i2f_norm0  = i2f_val64_q << i2f_clz0_q;
  wire [63:0]        i2f_norm1  = i2f_val64_q << i2f_clz1_q;
  wire [63:0]        i2f_norm   = {i2f_norm1[63:32], i2f_norm0[31:0]};
  wire [52:0]        i2f_sig53_c = i2f_is_sp1_q ? {29'd0, i2f_norm[63:40]} : i2f_norm[63:11];
  wire               i2f_g_c     = i2f_is_sp1_q ? i2f_norm[39]             : i2f_norm[10];
  wire               i2f_st_c    = i2f_is_sp1_q ? (|i2f_norm[38:0])        : (|i2f_norm[9:0]);
  wire signed [12:0] i2f_nexp_c  = 13'sd63 - $signed({7'd0, i2f_lzc});

  // --------------------------------------------------------------------------
  // Division and square root: restoring iterations beside the pipeline
  // --------------------------------------------------------------------------
  // The operands go through E, s0 and s1 (normalization) and are loaded here at
  // the end of the third cycle.  The registers then iterate in every cycle; the
  // result is read in the one cycle marked by div_fin_q: after 26 (.S) or 55
  // (.D) quotient bits, or 25 (.S) or 54 (.D) root bits.
  reg e_dv_q, s0_dv_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  (* dont_touch = "true" *) reg s1_dv0_q, s1_dv1_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      e_dv_q   <= 1'b0;
      s0_dv_q  <= 1'b0;
      s1_dv0_q <= 1'b0;
      s1_dv1_q <= 1'b0;
    end else begin
      e_dv_q   <= div_fire;
      s0_dv_q  <= e_dv_q;
      s1_dv0_q <= s0_dv_q;
      s1_dv1_q <= s0_dv_q;
    end
  end

  // Special cases, decided from the operand flags while the operands are loaded.
  wire s1_sa = s1_fl_q[FL_SA];
  wire s1_sb = s1_fl_q[FL_SB];
  reg [2:0] dv_kind_c;
  reg       dv_ksign_c, dv_nv_c, dv_dz_c;
  always @(*) begin
    dv_kind_c  = K_NONE;
    dv_ksign_c = 1'b0;
    dv_nv_c    = 1'b0;
    dv_dz_c    = 1'b0;
    if (d_sqrt_q) begin
      if (s1_fl_q[FL_ANAN]) begin
        dv_kind_c = K_QNAN;
        dv_nv_c   = s1_fl_q[FL_ASNAN];
      end else if (s1_fl_q[FL_AZ]) begin
        dv_kind_c  = K_ZERO;
        dv_ksign_c = s1_sa;
      end else if (s1_sa) begin
        dv_kind_c = K_QNAN;
        dv_nv_c   = 1'b1;
      end else if (s1_fl_q[FL_AINF]) begin
        dv_kind_c = K_INF;
      end
    end else begin
      dv_ksign_c = s1_sa ^ s1_sb;
      if (s1_fl_q[FL_ANAN] || s1_fl_q[FL_BNAN]) begin
        dv_kind_c = K_QNAN;
        dv_nv_c   = s1_fl_q[FL_ASNAN] || s1_fl_q[FL_BSNAN];
      end else if ((s1_fl_q[FL_AINF] && s1_fl_q[FL_BINF]) || (s1_fl_q[FL_AZ] && s1_fl_q[FL_BZ])) begin
        dv_kind_c = K_QNAN;
        dv_nv_c   = 1'b1;
      end else if (s1_fl_q[FL_AINF]) begin
        dv_kind_c = K_INF;
      end else if (s1_fl_q[FL_BZ]) begin
        dv_kind_c = K_INF;
        dv_dz_c   = 1'b1;
      end else if (s1_fl_q[FL_BINF] || s1_fl_q[FL_AZ]) begin
        dv_kind_c = K_ZERO;
      end
    end
  end

  // Exponent of the quotient, or of the root (half that of the operand).
  wire signed [12:0] dv_exp_ini = d_sqrt_q ? $signed({s1_ea_q[12], s1_ea_q[12:1]}) : (s1_ea_q - s1_eb_q);

  reg signed [12:0] dv_exp_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg               dv_sign_q, dv_is_sp_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [2:0]         dv_kind_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg               dv_ksign_q, dv_nv_q, dv_dz_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [2:0]         dv_rm_q;     /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  always @(posedge clk_i) begin
    if (s1_dv0_q) begin
      dv_exp_q   <= dv_exp_ini;
      dv_sign_q  <= !d_sqrt_q && (s1_sa ^ s1_sb);
      dv_is_sp_q <= s1_is_sp_q;
      dv_kind_q  <= dv_kind_c;
      dv_ksign_q <= dv_ksign_c;
      dv_nv_q    <= dv_nv_c;
      dv_dz_q    <= dv_dz_c;
      dv_rm_q    <= s1_rm_q;
    end
  end

  // Division: one quotient bit per cycle.
  reg [53:0] div_rem_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [53:0] div_den_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [54:0] div_quo_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  wire [54:0] div_sub = {1'b0, div_rem_q} - {1'b0, div_den_q};
  wire        div_ge  = !div_sub[54];

  always @(posedge clk_i) begin
    if (s1_dv0_q) begin
      div_rem_q <= {1'b0, s1_ma_q};
      div_den_q <= {1'b0, s1_mb_q};
      div_quo_q <= 55'd0;
    end else begin
      div_rem_q <= div_ge ? {div_sub[52:0], 1'b0} : {div_rem_q[52:0], 1'b0};
      div_quo_q <= {div_quo_q[53:0], div_ge};
    end
  end

  // Square root: one root bit per cycle.
  reg [56:0] sqrt_rem_q;  /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [54:0] sqrt_root_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [55:0] sqrt_rad_q;  /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  wire [56:0] sqrt_rem_next = {sqrt_rem_q[54:0], sqrt_rad_q[55:54]};
  wire [56:0] sqrt_trial    = {sqrt_root_q, 2'b01};
  wire [57:0] sqrt_diff     = {1'b0, sqrt_rem_next} - {1'b0, sqrt_trial};
  wire        sqrt_ge       = !sqrt_diff[57];

  always @(posedge clk_i) begin
    if (s1_dv1_q) begin
      sqrt_rem_q  <= 57'd0;
      sqrt_root_q <= 55'd0;
      sqrt_rad_q  <= s1_ea_q[0] ? {s1_ma_q, 3'b000} : {1'b0, s1_ma_q, 2'b00};
    end else begin
      sqrt_rem_q  <= sqrt_ge ? sqrt_diff[56:0] : sqrt_rem_next;
      sqrt_root_q <= {sqrt_root_q[53:0], sqrt_ge};
      sqrt_rad_q  <= {sqrt_rad_q[53:0], 2'b00};
    end
  end

  // The result in the form of the rounder.
  wire               div_rem_nz = (div_rem_q != 54'd0);
  wire               div_msb    = dv_is_sp_q ? div_quo_q[25] : div_quo_q[54];
  wire signed [12:0] dv_emin    = dv_is_sp_q ? -13'sd126 : -13'sd1022;
  wire signed [12:0] div_nexp   = div_msb ? dv_exp_q : (dv_exp_q - 13'sd1);
  wire               div_is_sub = (div_nexp < dv_emin);
  wire signed [12:0] div_sub_diff = dv_emin - div_nexp;
  wire [5:0]         div_sub_sh = (!div_is_sub) ? 6'd0 :
                                  (div_sub_diff >= 13'sd55) ? 6'd55 : div_sub_diff[5:0];

  wire [52:0] div_sig = dv_is_sp_q ? (div_msb ? {29'd0, div_quo_q[25:2]} : {29'd0, div_quo_q[24:1]}) :
                                     (div_msb ? div_quo_q[54:2] : div_quo_q[53:1]);
  wire        div_g   = div_msb ? div_quo_q[1] : div_quo_q[0];
  wire        div_st  = div_msb ? (div_quo_q[0] || div_rem_nz) : div_rem_nz;

  wire [52:0] sqrt_sig = dv_is_sp_q ? {29'd0, sqrt_root_q[24:1]} : sqrt_root_q[53:1];
  wire        sqrt_st  = (sqrt_rem_q != 57'd0);

  wire [52:0]        dvr_sig    = d_sqrt_q ? sqrt_sig : div_sig;
  wire               dvr_g      = d_sqrt_q ? sqrt_root_q[0] : div_g;
  wire               dvr_st     = d_sqrt_q ? sqrt_st : div_st;
  wire signed [12:0] dvr_nexp   = d_sqrt_q ? dv_exp_q : div_nexp;
  wire               dvr_is_sub = !d_sqrt_q && div_is_sub;
  wire [5:0]         dvr_sub_sh = d_sqrt_q ? 6'd0 : div_sub_sh;

  // --------------------------------------------------------------------------
  // The rounder's input register of the paths beside the pipeline
  // --------------------------------------------------------------------------
  // Written at the end of cycle L-4; no two instructions use it in one cycle.
  (* dont_touch = "true" *) reg rin_sel0_q, rin_sel1_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [52:0]        rin_sig_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg               rin_g_q, rin_st_q, rin_is_sub_q, rin_sign_q, rin_is_sp_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg signed [12:0] rin_nexp_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [5:0]         rin_sub_sh_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [2:0]         rin_kind_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg               rin_ksign_q, rin_nv_q, rin_dz_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [2:0]         rin_rm_q;     /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  always @(posedge clk_i) begin
    if (sd_v_q) begin
      rin_sig_q    <= sd_sig_q;
      rin_g_q      <= sd_g_q;
      rin_st_q     <= sd_st_q;
      rin_nexp_q   <= sd_nexp_q;
      rin_is_sub_q <= sd_is_sub_q;
      rin_sub_sh_q <= sd_sub_sh_q;
      rin_sign_q   <= sd_sign_q;
      rin_kind_q   <= sd_kind_q;
      rin_ksign_q  <= sd_ksign_q;
      rin_nv_q     <= sd_nv_q;
      rin_dz_q     <= 1'b0;
      rin_is_sp_q  <= sd_is_sp_q;
      rin_rm_q     <= sd_rm_q;
    end else if (div_fin_q) begin
      rin_sig_q    <= dvr_sig;
      rin_g_q      <= dvr_g;
      rin_st_q     <= dvr_st;
      rin_nexp_q   <= dvr_nexp;
      rin_is_sub_q <= dvr_is_sub;
      rin_sub_sh_q <= dvr_sub_sh;
      rin_sign_q   <= dv_sign_q;
      rin_kind_q   <= dv_kind_q;
      rin_ksign_q  <= dv_ksign_q;
      rin_nv_q     <= dv_nv_q;
      rin_dz_q     <= dv_dz_q;
      rin_is_sp_q  <= dv_is_sp_q;
      rin_rm_q     <= dv_rm_q;
    end else begin
      rin_sig_q    <= i2f_sig53_c;
      rin_g_q      <= i2f_g_c;
      rin_st_q     <= i2f_st_c;
      rin_nexp_q   <= i2f_nexp_c;
      rin_is_sub_q <= 1'b0;
      rin_sub_sh_q <= 6'd0;
      rin_sign_q   <= i2f_sign1_q;
      rin_kind_q   <= i2f_zero1_q ? K_ZERO : K_NONE;
      rin_ksign_q  <= 1'b0;
      rin_nv_q     <= 1'b0;
      rin_dz_q     <= 1'b0;
      rin_is_sp_q  <= i2f_is_sp1_q;
      rin_rm_q     <= i2f_rm1_q;
    end
  end

  wire rin_wr = sd_v_q || i2f1_v_q || div_fin_q;
  always @(posedge clk_i) begin
    rin_sel0_q <= rin_wr;
    rin_sel1_q <= rin_wr;
  end

  // --------------------------------------------------------------------------
  // FMV, FSGNJ, FCLASS (length 2)
  // --------------------------------------------------------------------------
  wire [63:0] op1_a_dp  = e_fpr1_q;
  wire [63:0] op1_b_dp  = e_fpr2_q;
  wire [31:0] raw_a_sp  = e_fpr1_q[31:0];

  wire [31:0] box_a_1c   = e_a_sp;
  wire [31:0] box_b_1c   = e_b_sp;
  wire [7:0]  exp_a_1c   = box_a_1c[30:23];
  wire [10:0] exp_a_d    = op1_a_dp[62:52];
  wire        a_zero_1c  = (box_a_1c[30:0] == 31'd0);
  wire        a_nan_1c   = (&exp_a_1c) && (|box_a_1c[22:0]);
  wire        a_snan_1c  = a_nan_1c && !box_a_1c[22];
  wire        is_inf_1c  = (&exp_a_1c) && (box_a_1c[22:0] == 23'd0);
  wire        is_qnan_s  = a_nan_1c && box_a_1c[22];
  wire        is_subn_1c = (exp_a_1c == 8'd0) && (box_a_1c[22:0] != 23'd0);
  wire        is_norm_s  = (!(&exp_a_1c)) && (exp_a_1c != 8'd0);
  wire [9:0] fclass_sp = {is_qnan_s, a_snan_1c, !box_a_1c[31] && is_inf_1c, !box_a_1c[31] && is_norm_s,
                          !box_a_1c[31] && is_subn_1c, !box_a_1c[31] && a_zero_1c, box_a_1c[31] && a_zero_1c,
                          box_a_1c[31] && is_subn_1c, box_a_1c[31] && is_norm_s, box_a_1c[31] && is_inf_1c};

  wire a_hi_zero   = (op1_a_dp[62:32] == 31'd0);
  wire a_lo_zero   = (op1_a_dp[31:0]  == 32'd0);
  wire a_nan_dp    = (&exp_a_d) && ((|op1_a_dp[51:32]) || (!a_lo_zero));
  wire a_snan_dp   = a_nan_dp && !op1_a_dp[51];
  wire frac_d_zero = (op1_a_dp[51:32] == 20'd0) && a_lo_zero;
  wire is_inf_d    = (&exp_a_d) && frac_d_zero;
  wire is_qnan_d   = a_nan_dp && op1_a_dp[51];
  wire is_subn_d   = (exp_a_d == 11'd0) && !frac_d_zero;
  wire is_norm_d   = (!(&exp_a_d)) && (exp_a_d != 11'd0);
  wire [9:0] fclass_dp = {is_qnan_d, a_snan_dp, !op1_a_dp[63] && is_inf_d, !op1_a_dp[63] && is_norm_d,
                          !op1_a_dp[63] && is_subn_d, !op1_a_dp[63] && (a_hi_zero && a_lo_zero),
                          op1_a_dp[63] && (a_hi_zero && a_lo_zero),
                          op1_a_dp[63] && is_subn_d, op1_a_dp[63] && is_norm_d, op1_a_dp[63] && is_inf_d};

  reg [63:0] res_1cyc;
  always @(*) begin
    case (e_op5_q)
      5'b11100: begin // FMV.X.W/D, FCLASS.S/D
        if (e_rm_q == 3'b001) begin
          res_1cyc = e_is_sp_q ? {54'd0, fclass_sp} : {54'd0, fclass_dp};
        end else if (e_is_sp_q) begin
          // FMV.X.W transfers raw lower 32 bits sign-extended (no NaN-boxing check per RV64F)
          res_1cyc = {{32{raw_a_sp[31]}}, raw_a_sp};
        end else begin
          res_1cyc = op1_a_dp;
        end
      end
      5'b11110: begin // FMV.W.X, FMV.D.X
        res_1cyc = e_is_sp_q ? {32'hFFFFFFFF, e_gpr1_q[31:0]} : e_gpr1_q;
      end
      default: begin // 5'b00100: FSGNJ, FSGNJN, FSGNJX (uses NaN-boxed .S operands)
        case (e_rm_q)
          3'b000:  res_1cyc = e_is_sp_q ? {32'hFFFFFFFF, box_b_1c[31], box_a_1c[30:0]} : {op1_b_dp[63], op1_a_dp[62:0]};
          3'b001:  res_1cyc = e_is_sp_q ? {32'hFFFFFFFF, ~box_b_1c[31], box_a_1c[30:0]} : {~op1_b_dp[63], op1_a_dp[62:0]};
          3'b010:  res_1cyc = e_is_sp_q ? {32'hFFFFFFFF, box_a_1c[31] ^ box_b_1c[31], box_a_1c[30:0]} : {op1_a_dp[63] ^ op1_b_dp[63], op1_a_dp[62:0]};
          default: res_1cyc = e_is_sp_q ? {32'hFFFFFFFF, box_a_1c} : op1_a_dp;
        endcase
      end
    endcase
  end

  reg [63:0] one_res_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  always @(posedge clk_i) begin
    one_res_q <= res_1cyc;
  end

  // --------------------------------------------------------------------------
  // Compare, FMIN/FMAX, FCVT.D.S
  //    Stage 1: Split 32-bit comparisons, SP subnormal CLZ
  //    Stage 2: Combine flags, canonical NaN / -0.0<+0.0 / fflags
  // --------------------------------------------------------------------------
  wire [7:0]  exp_a_s  = e_a_sp[30:23];
  wire        is_inf_s  = (&exp_a_s) && (e_a_sp[22:0] == 23'd0);
  wire        is_subn_s = (exp_a_s == 8'd0) && (e_a_sp[22:0] != 23'd0);

  // Direct parallel SP/DP magnitude comparators (on NaN-boxed SP!)
  wire dp_hi_eq = (e_fpr1_q[62:32] == e_fpr2_q[62:32]);
  wire dp_hi_lt = (e_fpr1_q[62:32] <  e_fpr2_q[62:32]);
  wire dp_lo_eq = (e_fpr1_q[31:0]  == e_fpr2_q[31:0]);
  wire dp_lo_lt = (e_fpr1_q[31:0]  <  e_fpr2_q[31:0]);
  wire sp_eq    = (e_a_sp[30:0] == e_b_sp[30:0]);
  wire sp_lt    = (e_a_sp[30:0] <  e_b_sp[30:0]);
  wire [4:0] ds_lz_comb = clz32({e_a_sp[22:0], 9'd0});

  reg [63:0] c_op_a_q, c_op_b_q;  /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg        c_hi_eq_q, c_hi_lt_q, c_lo_eq_q, c_lo_lt_q, c_sp_eq_q, c_sp_lt_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg        c_a_zero_q, c_b_zero_q, c_a_nan_q, c_b_nan_q, c_a_snan_q, c_b_snan_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg        c_a_inf_s_q, c_ds_subn_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [4:0]  c_ds_lz_q;        /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [10:0] c_ds_exp_adj_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [4:0]  c_op5_q;          /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [2:0]  c_rm_q;           /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg        c_is_sp_q;        /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  always @(posedge clk_i) begin
    c_op_a_q       <= e_src_sp_q ? {32'hFFFFFFFF, e_a_sp} : e_fpr1_q;
    c_op_b_q       <= e_src_sp_q ? {32'hFFFFFFFF, e_b_sp} : e_fpr2_q;
    c_hi_eq_q      <= dp_hi_eq;
    c_hi_lt_q      <= dp_hi_lt;
    c_lo_eq_q      <= dp_lo_eq;
    c_lo_lt_q      <= dp_lo_lt;
    c_sp_eq_q      <= sp_eq;
    c_sp_lt_q      <= sp_lt;
    // The operand flags of E are of the source format of the compare.
    c_a_zero_q     <= e_az_q;
    c_b_zero_q     <= e_bz_q;
    c_a_nan_q      <= e_anan_q;
    c_b_nan_q      <= e_bnan_q;
    c_a_snan_q     <= e_asnan_q;
    c_b_snan_q     <= e_bsnan_q;
    c_a_inf_s_q    <= is_inf_s;
    c_ds_subn_q    <= is_subn_s;
    c_ds_lz_q      <= ds_lz_comb;
    c_ds_exp_adj_q <= {3'b000, exp_a_s} + 11'd896;
    c_op5_q        <= e_op5_q;
    c_rm_q         <= e_rm_q;
    c_is_sp_q      <= e_is_sp_q;
  end

  // Stage 2 evaluation
  wire s2_sign_a    = c_is_sp_q ? c_op_a_q[31] : c_op_a_q[63];
  wire s2_sign_b    = c_is_sp_q ? c_op_b_q[31] : c_op_b_q[63];
  wire s2_both_zero = c_a_zero_q && c_b_zero_q;
  wire s2_any_nan   = c_a_nan_q  || c_b_nan_q;
  wire s2_both_nan  = c_a_nan_q  && c_b_nan_q;
  wire s2_any_snan  = c_a_snan_q || c_b_snan_q;
  wire s2_mag_eq    = c_is_sp_q ? c_sp_eq_q : (c_hi_eq_q && c_lo_eq_q);
  wire s2_mag_lt    = c_is_sp_q ? c_sp_lt_q : (c_hi_eq_q ? c_lo_lt_q : c_hi_lt_q);
  wire s2_mag_gt    = !s2_mag_eq && !s2_mag_lt;

  wire s2_fp_eq = !s2_any_nan && (s2_both_zero || ((s2_sign_a == s2_sign_b) && s2_mag_eq));
  wire s2_fp_lt = !s2_any_nan && !s2_both_zero &&
                  ((s2_sign_a != s2_sign_b) ? s2_sign_a : (s2_sign_a ? s2_mag_gt : s2_mag_lt));
  wire s2_fp_le = s2_fp_lt || s2_fp_eq;

  // FMIN/FMAX per RISC-V §11.6: -0.0 < +0.0, canonical qNaN if both NaN, NV only on sNaN
  wire s2_sel_a_min = c_b_nan_q ? 1'b1 : c_a_nan_q ? 1'b0 : (s2_both_zero ? s2_sign_a  : s2_fp_lt);
  wire s2_sel_a_max = c_b_nan_q ? 1'b1 : c_a_nan_q ? 1'b0 : (s2_both_zero ? !s2_sign_a : !s2_fp_lt);
  wire [63:0] s2_qnan_val = c_is_sp_q ? 64'hFFFF_FFFF_7FC0_0000 : 64'h7FF8_0000_0000_0000;

  // FCVT.D.S (SP -> DP, exact for all finite SP including subnormals)
  wire [23:0] s2_ds_subn_sh  = {c_op_a_q[22:0], 1'b0} << c_ds_lz_q;
  wire [10:0] s2_ds_subn_exp = 11'd896 - {6'd0, c_ds_lz_q};
  reg  [63:0] s2_fcvt_d_s_res;
  always @(*) begin
    if (c_a_nan_q) begin
      s2_fcvt_d_s_res = 64'h7FF8_0000_0000_0000;
    end else if (c_a_inf_s_q) begin
      s2_fcvt_d_s_res = {c_op_a_q[31], 11'h7FF, 52'd0};
    end else if (c_a_zero_q) begin
      s2_fcvt_d_s_res = {c_op_a_q[31], 63'd0};
    end else if (c_ds_subn_q) begin
      s2_fcvt_d_s_res = {c_op_a_q[31], s2_ds_subn_exp, s2_ds_subn_sh[22:0], 29'd0};
    end else begin
      s2_fcvt_d_s_res = {c_op_a_q[31], c_ds_exp_adj_q, c_op_a_q[22:0], 29'd0};
    end
  end

  reg [63:0] res_2cyc;
  reg [4:0]  fflags_2cyc;
  always @(*) begin
    fflags_2cyc = 5'd0;
    case (c_op5_q)
      5'b10100: begin // FEQ, FLT, FLE
        case (c_rm_q)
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
        end else if (c_rm_q == 3'b000) begin
          res_2cyc = s2_sel_a_min ? c_op_a_q : c_op_b_q;
        end else begin
          res_2cyc = s2_sel_a_max ? c_op_a_q : c_op_b_q;
        end
      end
      default: begin // FCVT.D.S
        res_2cyc    = s2_fcvt_d_s_res;
        fflags_2cyc = {c_a_snan_q, 4'b0000};
      end
    endcase
  end

  // Compare leaves here (length 3); FMIN/FMAX and FCVT.D.S wait two stages.
  reg [63:0] cmp_res_q, c3_res_q, c2_res_q;       /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [4:0]  cmp_fflags_q, c3_fflags_q, c2_fflags_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  always @(posedge clk_i) begin
    cmp_res_q    <= res_2cyc;
    cmp_fflags_q <= fflags_2cyc;
    c3_res_q     <= cmp_res_q;
    c3_fflags_q  <= cmp_fflags_q;
    c2_res_q     <= c3_res_q;
    c2_fflags_q  <= c3_fflags_q;
  end

  // --------------------------------------------------------------------------
  // FCVT.W/WU/L/LU.S/D: 65-bit sticky right shift, round, check, pack
  // --------------------------------------------------------------------------
  // Stage 1: 65-bit sticky-collecting right-shift of {ma, 12'd0} by (63 - ea)
  wire [5:0]  f2i_sh   = 6'd63 - e_ea_q[5:0];
  wire [64:0] f2i_in65 = {e_ma_q, 12'd0};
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

  wire        f2i_lt_half = (e_ea_q < -13'sd1);
  wire        f2i_eq_half = (e_ea_q == -13'sd1);
  wire        f2i_exp_ovf = (e_ea_q >= 13'sd64) || e_ainf_q || e_anan_q;
  wire [63:0] f2i_mag_c   = (e_az_q || f2i_lt_half || f2i_eq_half) ? 64'd0 : f2i_sh65[64:1];
  wire        f2i_g_c     = e_az_q      ? 1'b0 :
                            f2i_lt_half ? 1'b0 :
                            f2i_eq_half ? e_ma_q[52] : f2i_sh65[0];
  wire        f2i_st_c    = e_az_q      ? 1'b0 :
                            f2i_lt_half ? 1'b1 :
                            f2i_eq_half ? (|e_ma_q[51:0]) : f2i_st_s;

  reg [63:0] fi0_mag_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg        fi0_g_q, fi0_st_q, fi0_exp_ovf_q, fi0_sa_q, fi0_anan_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [1:0]  fi0_rs2_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [2:0]  fi0_rm_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  always @(posedge clk_i) begin
    fi0_mag_q     <= f2i_mag_c;
    fi0_g_q       <= f2i_g_c;
    fi0_st_q      <= f2i_st_c;
    fi0_exp_ovf_q <= f2i_exp_ovf;
    fi0_sa_q      <= e_sa_q;
    fi0_anan_q    <= e_anan_q;
    fi0_rs2_q     <= e_rs2_q;
    fi0_rm_q      <= e_rm_q;
  end

  // Stage 2: Rounding increment (65-bit)
  wire        f2i_ru_c   = fp_round_inc(fi0_rm_q, fi0_sa_q, fi0_mag_q[0], fi0_g_q, fi0_st_q);
  wire [64:0] f2i_rmag_c = {1'b0, fi0_mag_q} + {64'd0, f2i_ru_c};

  reg [64:0] fi1_rmag_q;  /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg        fi1_inexact_q, fi1_exp_ovf_q, fi1_sa_q, fi1_anan_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [1:0]  fi1_rs2_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  always @(posedge clk_i) begin
    fi1_rmag_q    <= f2i_rmag_c;
    fi1_inexact_q <= fi0_g_q || fi0_st_q;
    fi1_exp_ovf_q <= fi0_exp_ovf_q;
    fi1_sa_q      <= fi0_sa_q;
    fi1_anan_q    <= fi0_anan_q;
    fi1_rs2_q     <= fi0_rs2_q;
  end

  // Stage 3: Range validity check & lower 32-bit negate
  wire f2i_rmag_zero = (fi1_rmag_q == 65'd0);
  wire f2i_hi33_zero = (fi1_rmag_q[64:32] == 33'd0);
  wire f2i_lo31_zero = (fi1_rmag_q[30:0] == 31'd0);
  wire f2i_lo63_zero = (fi1_rmag_q[62:0] == 63'd0);

  reg f2i_valid_c;
  always @(*) begin
    if (fi1_exp_ovf_q) begin
      f2i_valid_c = 1'b0;
    end else begin
      case (fi1_rs2_q)
        2'b00: // .W (signed 32-bit: [-2^31, 2^31-1])
          f2i_valid_c = fi1_sa_q ? (f2i_hi33_zero && (!fi1_rmag_q[31] || f2i_lo31_zero))
                                 : (f2i_hi33_zero && !fi1_rmag_q[31]);
        2'b01: // .WU (unsigned 32-bit: [0, 2^32-1]; negative rounding to -0 is valid!)
          f2i_valid_c = fi1_sa_q ? f2i_rmag_zero : f2i_hi33_zero;
        2'b10: // .L (signed 64-bit: [-2^63, 2^63-1])
          f2i_valid_c = fi1_sa_q ? (!fi1_rmag_q[64] && (!fi1_rmag_q[63] || f2i_lo63_zero))
                                 : (!fi1_rmag_q[64] && !fi1_rmag_q[63]);
        default: // 2'b11: .LU (unsigned 64-bit: [0, 2^64-1]; negative rounding to -0 is valid!)
          f2i_valid_c = fi1_sa_q ? f2i_rmag_zero : !fi1_rmag_q[64];
      endcase
    end
  end

  reg [63:0] fi2_rmag_q;  /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [31:0] fi2_neg_lo_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg        fi2_lo_zero_q, fi2_valid_q, fi2_inexact_q, fi2_sa_q, fi2_anan_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [1:0]  fi2_rs2_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  always @(posedge clk_i) begin
    fi2_rmag_q    <= fi1_rmag_q[63:0];
    fi2_neg_lo_q  <= ~fi1_rmag_q[31:0] + 32'd1;
    fi2_lo_zero_q <= (fi1_rmag_q[31:0] == 32'd0);
    fi2_valid_q   <= f2i_valid_c;
    fi2_inexact_q <= fi1_inexact_q;
    fi2_sa_q      <= fi1_sa_q;
    fi2_anan_q    <= fi1_anan_q;
    fi2_rs2_q     <= fi1_rs2_q;
  end

  // Stage 4: Upper 32-bit negate & final result/fflags pack
  wire [31:0] f2i_neg_hi = ~fi2_rmag_q[63:32] + {31'd0, fi2_lo_zero_q};
  wire [63:0] f2i_signed_val = fi2_sa_q ? {f2i_neg_hi, fi2_neg_lo_q} : fi2_rmag_q[63:0];

  reg [63:0] f2i_res_c;
  reg [4:0]  f2i_fflags_c;
  always @(*) begin
    if (fi2_valid_q) begin
      f2i_fflags_c = {4'b0000, fi2_inexact_q};
      case (fi2_rs2_q)
        2'b00:   f2i_res_c = {{32{f2i_signed_val[31]}}, f2i_signed_val[31:0]};
        2'b01:   f2i_res_c = {{32{fi2_rmag_q[31]}},     fi2_rmag_q[31:0]};
        2'b10:   f2i_res_c = f2i_signed_val;
        default: f2i_res_c = fi2_rmag_q[63:0];
      endcase
    end else begin
      f2i_fflags_c = 5'b10000; // NV only (NX=0 on invalid FCVT)
      case (fi2_rs2_q)
        2'b00:   f2i_res_c = (fi2_anan_q || !fi2_sa_q) ? 64'h0000_0000_7FFF_FFFF : 64'hFFFF_FFFF_8000_0000;
        2'b01:   f2i_res_c = (fi2_anan_q || !fi2_sa_q) ? 64'hFFFF_FFFF_FFFF_FFFF : 64'h0000_0000_0000_0000;
        2'b10:   f2i_res_c = (fi2_anan_q || !fi2_sa_q) ? 64'h7FFF_FFFF_FFFF_FFFF : 64'h8000_0000_0000_0000;
        default: f2i_res_c = (fi2_anan_q || !fi2_sa_q) ? 64'hFFFF_FFFF_FFFF_FFFF : 64'h0000_0000_0000_0000;
      endcase
    end
  end

  // The pack and one stage of waiting (length 6).
  reg [63:0] fi3_res_q, f2i_res_q;       /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [4:0]  fi3_fflags_q, f2i_fflags_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  always @(posedge clk_i) begin
    fi3_res_q    <= f2i_res_c;
    fi3_fflags_q <= f2i_fflags_c;
    f2i_res_q    <= fi3_res_q;
    f2i_fflags_q <= fi3_fflags_q;
  end

  // --------------------------------------------------------------------------
  // r1: denormal shift and rounding decision
  // --------------------------------------------------------------------------
  wire [52:0]        r_sig53    = rin_sel0_q ? rin_sig_q    : s12_sig53_q;
  wire               r_g        = rin_sel0_q ? rin_g_q      : s12_g_q;
  wire               r_st       = rin_sel0_q ? rin_st_q     : s12_st_q;
  wire signed [12:0] r_nexp     = rin_sel1_q ? rin_nexp_q   : s12_nexp_q;
  wire               r_is_sub   = rin_sel1_q ? rin_is_sub_q : s12_is_sub_q;
  wire [5:0]         r_sub_sh   = rin_sel1_q ? rin_sub_sh_q : s12_sub_sh_q;
  wire               r_sign     = rin_sel1_q ? rin_sign_q   : s12_sign_q;
  wire               r_sum_zero = !rin_sel1_q && s12_sum_zero_q;
  wire [2:0]         r_kind     = rin_sel1_q ? rin_kind_q   : s12_kind_q;
  wire               r_ksign    = rin_sel1_q ? rin_ksign_q  : s12_ksign_q;
  wire               r_nv       = rin_sel1_q ? rin_nv_q     : s12_nv_q;
  wire               r_dz       = rin_sel1_q && rin_dz_q;
  wire               r_is_sp    = rin_sel1_q ? rin_is_sp_q  : s12_is_sp_q;
  wire [2:0]         r_rm       = rin_sel1_q ? rin_rm_q     : s12_rm_q;

  wire signed [12:0] r_bias = r_is_sp ? 13'sd127 : 13'sd1023;

  // Single sticky-collecting 54b right shift.
  wire [53:0] fma_sub_in54 = {r_sig53, r_g};
  wire [53:0] sub_s0 = r_sub_sh[5] ? {32'd0, fma_sub_in54[53:32]} : fma_sub_in54;
  wire        sub_t0 = r_sub_sh[5] && (|fma_sub_in54[31:0]);
  wire [53:0] sub_s1 = r_sub_sh[4] ? {16'd0, sub_s0[53:16]}       : sub_s0;
  wire        sub_t1 = sub_t0 || (r_sub_sh[4] && (|sub_s0[15:0]));
  wire [53:0] sub_s2 = r_sub_sh[3] ? {8'd0,  sub_s1[53:8]}        : sub_s1;
  wire        sub_t2 = sub_t1 || (r_sub_sh[3] && (|sub_s1[7:0]));
  wire [53:0] sub_s3 = r_sub_sh[2] ? {4'd0,  sub_s2[53:4]}        : sub_s2;
  wire        sub_t3 = sub_t2 || (r_sub_sh[2] && (|sub_s2[3:0]));
  wire [53:0] sub_s4 = r_sub_sh[1] ? {2'd0,  sub_s3[53:2]}        : sub_s3;
  wire        sub_t4 = sub_t3 || (r_sub_sh[1] && (|sub_s3[1:0]));
  wire [53:0] fma_sub_sh54  = r_sub_sh[0] ? {1'b0, sub_s4[53:1]}  : sub_s4;
  wire        fma_sub_stout = sub_t4 || (r_sub_sh[0] && sub_s4[0]);

  wire [52:0]        fma_sig_raw_c = r_is_sub ? fma_sub_sh54[53:1] : r_sig53;
  wire               fma_g_eff     = r_is_sub ? fma_sub_sh54[0]    : r_g;
  wire               fma_st_eff    = r_is_sub ? (fma_sub_stout || r_st) : r_st;
  wire signed [12:0] fma_bexp_out  = r_is_sub ? 13'sd0 : (r_nexp + r_bias);
  wire               fma_ru_c      = fp_round_inc(r_rm, r_sign, fma_sig_raw_c[0], fma_g_eff, fma_st_eff);
  wire               fma_inexact_c = fma_g_eff || fma_st_eff;

  // RISC-V tininess-after-rounding boundary check when sub_sh == 1
  wire fma_unb_all1   = r_is_sp ? (&r_sig53[23:0]) : (&r_sig53[52:0]);
  wire fma_unb_ru     = fp_round_inc(r_rm, r_sign, r_sig53[0], r_g, r_st);
  wire fma_not_tiny_c = fma_unb_all1 && fma_unb_ru;
  wire fma_sub1_c     = r_is_sub && (r_sub_sh == 6'd1);

  reg [52:0]        r1_sig_q;       /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg signed [12:0] r1_bexp_q;      /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg               r1_ru_q, r1_inexact_q, r1_not_tiny_q, r1_sub1_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg               r1_sign_q, r1_sum_zero_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [2:0]         r1_kind_q;      /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg               r1_ksign_q, r1_nv_q, r1_dz_q, r1_is_sp_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [2:0]         r1_rm_q;        /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  always @(posedge clk_i) begin
    r1_sig_q      <= fma_sig_raw_c;
    r1_bexp_q     <= fma_bexp_out;
    r1_ru_q       <= fma_ru_c;
    r1_inexact_q  <= fma_inexact_c;
    r1_not_tiny_q <= fma_not_tiny_c;
    r1_sub1_q     <= fma_sub1_c;
    r1_sign_q     <= r_sign;
    r1_sum_zero_q <= r_sum_zero;
    r1_kind_q     <= r_kind;
    r1_ksign_q    <= r_ksign;
    r1_nv_q       <= r_nv;
    r1_dz_q       <= r_dz;
    r1_is_sp_q    <= r_is_sp;
    r1_rm_q       <= r_rm;
  end

  // --------------------------------------------------------------------------
  // r2: increment
  // --------------------------------------------------------------------------
  wire [53:0]        r1_sig_inc = {1'b0, r1_sig_q} + {53'd0, r1_ru_q};
  wire signed [12:0] r1_bexp_p1 = r1_bexp_q + 13'sd1;

  reg [53:0]        r2_sig_inc_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg signed [12:0] r2_bexp_q, r2_bexp_p1_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg               r2_inexact_q, r2_not_tiny_q, r2_sub1_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg               r2_sign_q, r2_sum_zero_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [2:0]         r2_kind_q;      /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg               r2_ksign_q, r2_nv_q, r2_dz_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  (* dont_touch = "true" *) reg r2_is_sp0_q, r2_is_sp1_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [2:0]         r2_rm_q;        /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  always @(posedge clk_i) begin
    r2_sig_inc_q  <= r1_sig_inc;
    r2_bexp_p1_q  <= r1_bexp_p1;
    r2_bexp_q     <= r1_bexp_q;
    r2_inexact_q  <= r1_inexact_q;
    r2_not_tiny_q <= r1_not_tiny_q;
    r2_sub1_q     <= r1_sub1_q;
    r2_sign_q     <= r1_sign_q;
    r2_sum_zero_q <= r1_sum_zero_q;
    r2_kind_q     <= r1_kind_q;
    r2_ksign_q    <= r1_ksign_q;
    r2_nv_q       <= r1_nv_q;
    r2_dz_q       <= r1_dz_q;
    r2_is_sp0_q   <= r1_is_sp_q;
    r2_is_sp1_q   <= r1_is_sp_q;
    r2_rm_q       <= r1_rm_q;
  end

  // --------------------------------------------------------------------------
  // r3: pack
  // --------------------------------------------------------------------------
  wire               fma_sub_to_n  = (r2_bexp_q == 13'sd0) && (r2_is_sp0_q ? r2_sig_inc_q[23] : r2_sig_inc_q[52]);
  wire               fma_n_carry   = (r2_bexp_q != 13'sd0) && (r2_is_sp0_q ? r2_sig_inc_q[24] : r2_sig_inc_q[53]);
  wire signed [12:0] fma_fexp      = (fma_sub_to_n || fma_n_carry) ? r2_bexp_p1_q : r2_bexp_q;
  wire [51:0]        fma_ffrac_dp  = fma_n_carry ? r2_sig_inc_q[52:1] : r2_sig_inc_q[51:0];
  wire [22:0]        fma_ffrac_sp  = fma_n_carry ? r2_sig_inc_q[23:1] : r2_sig_inc_q[22:0];

  wire               fma_ovf       = fma_fexp >= (r2_is_sp0_q ? 13'sd255 : 13'sd2047);
  wire               fma_ovf_inf   = (r2_rm_q == 3'b000) || (r2_rm_q == 3'b100) ||
                                     ((r2_rm_q == 3'b011) && !r2_sign_q) ||
                                     ((r2_rm_q == 3'b010) &&  r2_sign_q);
  wire               fma_is_tiny   = (fma_fexp == 13'sd0) || (r2_sub1_q && (fma_fexp == 13'sd1) && !r2_not_tiny_q);
  wire               fma_uf        = fma_is_tiny && r2_inexact_q;
  wire               fma_nx        = r2_inexact_q || fma_ovf;

  // The special result of kind r2_kind_q in the format sp.
  function [63:0] special;
    input [2:0]  kind;
    input        sgn;
    input        sp;
    input [62:0] c;
    begin
      case (kind)
        K_QNAN:  special = sp ? 64'hFFFF_FFFF_7FC0_0000 : 64'h7FF8_0000_0000_0000;
        K_INF:   special = sp ? {32'hFFFFFFFF, sgn, 8'hFF, 23'd0} : {sgn, 11'h7FF, 52'd0};
        K_ZERO:  special = sp ? {32'hFFFFFFFF, sgn, 31'd0} : {sgn, 63'd0};
        default: special = sp ? {32'hFFFFFFFF, sgn, c[30:0]} : {sgn, c[62:0]};
      endcase
    end
  endfunction

  wire [63:0] r2_special = special(r2_kind_q, r2_ksign_q, r2_is_sp1_q, r2_raw_c);

  reg [63:0] fma_res_c;
  reg [4:0]  fma_fflags_c;
  always @(*) begin
    fma_fflags_c = 5'd0;
    if (r2_kind_q != K_NONE) begin
      fma_res_c    = r2_special;
      fma_fflags_c = {r2_nv_q, r2_dz_q, 3'b000};
    end else if (r2_sum_zero_q) begin
      // Exact cancellation zero: -0.0 in RDN, +0.0 otherwise (IEEE-754 §6.3)
      fma_res_c    = r2_is_sp1_q ? {32'hFFFFFFFF, (r2_rm_q == 3'b010), 31'd0} : {(r2_rm_q == 3'b010), 63'd0};
      fma_fflags_c = 5'd0;
    end else if (fma_ovf) begin
      if (fma_ovf_inf)
        fma_res_c = r2_is_sp1_q ? {32'hFFFFFFFF, r2_sign_q, 8'hFF, 23'd0} :
                                  {r2_sign_q, 11'h7FF, 52'd0};
      else
        fma_res_c = r2_is_sp1_q ? {32'hFFFFFFFF, r2_sign_q, 8'hFE, 23'h7F_FFFF} :
                                  {r2_sign_q, 11'h7FE, 52'hF_FFFF_FFFF_FFFF};
      fma_fflags_c = 5'b00101; // OF | NX
    end else begin
      fma_res_c    = r2_is_sp1_q ? {32'hFFFFFFFF, r2_sign_q, fma_fexp[7:0], fma_ffrac_sp} :
                                   {r2_sign_q, fma_fexp[10:0], fma_ffrac_dp};
      fma_fflags_c = {3'b000, fma_uf, fma_nx};
    end
  end

  reg [63:0] r3_res_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [4:0]  r3_fflags_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  always @(posedge clk_i) begin
    r3_res_q    <= fma_res_c;
    r3_fflags_q <= fma_fflags_c;
  end

  // --------------------------------------------------------------------------
  // Exit multiplexer
  // --------------------------------------------------------------------------
  // The one-hot source of slot 0, a copy for each half of the word.
  (* dont_touch = "true" *) reg [4:0] x_src0_q, x_src1_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  always @(posedge clk_i) begin
    x_src0_q <= m_src_bus[5 +: 5];
    x_src1_q <= m_src_bus[5 +: 5];
  end

  assign resp_data_o[31:0]  = ({32{x_src0_q[X_RND]}} & r3_res_q[31:0]) |
                              ({32{x_src0_q[X_1C]}}  & one_res_q[31:0]) |
                              ({32{x_src0_q[X_CMP]}} & cmp_res_q[31:0]) |
                              ({32{x_src0_q[X_2C]}}  & c2_res_q[31:0]) |
                              ({32{x_src0_q[X_F2I]}} & f2i_res_q[31:0]);
  assign resp_data_o[63:32] = ({32{x_src1_q[X_RND]}} & r3_res_q[63:32]) |
                              ({32{x_src1_q[X_1C]}}  & one_res_q[63:32]) |
                              ({32{x_src1_q[X_CMP]}} & cmp_res_q[63:32]) |
                              ({32{x_src1_q[X_2C]}}  & c2_res_q[63:32]) |
                              ({32{x_src1_q[X_F2I]}} & f2i_res_q[63:32]);
  assign resp_fflags_o      = ({5{x_src0_q[X_RND]}} & r3_fflags_q) |
                              ({5{x_src0_q[X_CMP]}} & cmp_fflags_q) |
                              ({5{x_src0_q[X_2C]}}  & c2_fflags_q) |
                              ({5{x_src0_q[X_F2I]}} & f2i_fflags_q);

  // Bits of the two copies of a shifter, or of a word, that no one takes.
  wire _unused = &{1'b0, m_src_bus[4:0], s1_ma_lo[52:27], s1_ma_hi[26:0], s1_mb_lo[52:27], s1_mb_hi[26:0],
                   s1_mc_lo[52:27], s1_mc_hi[26:0], fine_lo[67:34], fine_hi[33:0],
                   align0[163:41], align1[163:82], align1[40:0], align2[163:123], align2[81:0], align3[122:0],
                   p_ext0[163:82], p_ext1[81:0], y_hi_co, s9_hi_q[81:80],
                   norm85_0[84:29], norm85_1[84:58], norm85_1[28:0], norm85_2[57:0],
                   i2f_norm0[63:32], i2f_norm1[31:0], div_sub[53], op1_b_dp[62:0], box_b_1c[30:0],
                   s2_ds_subn_sh[23], 1'b0};

endmodule

`default_nettype wire
