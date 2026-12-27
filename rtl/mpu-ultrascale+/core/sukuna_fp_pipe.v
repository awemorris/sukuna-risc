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
      assign req_ready_o[gh] = (|(req_len_i[gh*8 +: 8] & free_c)) && !blocked_c[gh];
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
  // other format than they write).
  wire [NUM_HARTS-1:0] box_a_h, box_b_h, box_c_h, src_sp_h;
  generate
    for (gh = 0; gh < NUM_HARTS; gh = gh + 1) begin : g_box
      wire [4:0] op5_h = req_funct7_i[gh*7 + 2 +: 5];
      wire       sp_h  = (req_funct7_i[gh*7 +: 2] == 2'b00);
      assign box_a_h[gh]  = &req_fpr1_i[gh*XLEN + 32 +: 32];
      assign box_b_h[gh]  = &req_fpr2_i[gh*XLEN + 32 +: 32];
      assign box_c_h[gh]  = &req_fpr3_i[gh*XLEN + 32 +: 32];
      assign src_sp_h[gh] = (op5_h == 5'b01000) ? !sp_h : sp_h;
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

  wire is_fmul       = (op5 == 5'b00010);
  wire is_addsub_op  = (op5 == 5'b00000) || (op5 == 5'b00001);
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
  reg [62:0]         e_raw_c_q;  /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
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
  reg [6:0] div_cnt_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  wire [6:0] div_cnt_d = div_fire ? (div_len - 7'd1) :
                         (div_cnt_q != 7'd0) ? (div_cnt_q - 7'd1) : 7'd0;
  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      div_cnt_q   <= 7'd0;
      div_busy_q  <= 1'b0;
      div_claim_q <= 1'b0;
    end else begin
      div_cnt_q   <= div_cnt_d;
      div_busy_q  <= (div_cnt_d != 7'd0);
      div_claim_q <= (div_cnt_d == 7'd17);
    end
  end

  // Where the response of the division goes.
  reg [1:0]       d_hart_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [4:0]       d_rd_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [TAG_W-1:0] d_tag_q;  /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  always @(posedge clk_i) begin
    if (div_fire) begin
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
      reg [4:0]       rd_q;
      reg [TAG_W-1:0] tag_q;
      reg [4:0]       src_q;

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
  // Result
  // --------------------------------------------------------------------------
  assign resp_data_o   = {XLEN{1'b0}};
  assign resp_fflags_o = 5'd0;

endmodule

`default_nettype wire
