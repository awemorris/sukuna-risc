// ============================================================================
// Pipeline Stage: ID (Straight-Through Dual-Lane Decode + RF Read + WB Bypass)
//   - Slot 0 decodes straight into ex_l0_*_o; Slot 1 decodes straight into ex_l1_*_o
//   - Zero cross-lane operand swap MUXes in ID; EX selects active lane via FFs
// ============================================================================

`include "sukuna_defines.vh"

module sukuna_stage_id #(
  parameter XLEN = `XLEN
)(
  input  wire             clk_i,
  input  wire             rst_ni,

  // Pipeline flow controls
  input  wire             stall_i,
  input  wire             stall_n_i,
  input  wire             flush_i,
  output wire             id_can_pair_inv_o,
  output wire [6:0]       id_wait_entry_o,

  // Inputs from IF2
  input  wire             if2_valid0_i,
  input  wire [XLEN-1:0]  if2_pc0_i,
  input  wire [31:0]      if2_inst0_i,
  input  wire             if2_fault0_i,
  input  wire             if2_acc_fault0_i,
  input  wire             if2_s0_miss_i,

  input  wire             if2_valid1_i,
  input  wire [XLEN-1:0]  if2_pc1_i,
  input  wire [31:0]      if2_inst1_i,
  input  wire             if2_fault1_i,
  input  wire             if2_acc_fault1_i,
  input  wire             if2_s1_miss_i,
  input  wire             if2_slot1_is_older_i,
  input  wire             if2_can_pair_even_i,
  input  wire             if2_s0_is_fma_i,
  input  wire             if2_s1_is_fma_i,
  input  wire             if2_s0_ugpr1_i,
  input  wire             if2_s0_ugpr2_i,
  input  wire             if2_s1_ugpr1_i,
  input  wire             if2_s1_ugpr2_i,
  input  wire             if2_s0_ufpr1_i,
  input  wire             if2_s0_ufpr2_i,
  input  wire             if2_s1_ufpr1_i,
  input  wire             if2_s1_ufpr2_i,

  // GPR and FPR Read Addresses
  output wire [4:0]       rf_raddr_l0_rs1_o,
  output wire [4:0]       rf_raddr_l0_rs2_o,
  output wire [4:0]       rf_raddr_l1_rs1_o,
  output wire [4:0]       rf_raddr_l1_rs2_o,
  output wire [4:0]       fpr_raddr_s0_rs1_o,
  output wire [4:0]       fpr_raddr_s0_rs2_o,
  output wire [4:0]       fpr_raddr_s1_rs1_o,
  output wire [4:0]       fpr_raddr_s1_rs2_o,

  // RegFile Read Data Inputs (asynchronous LUTRAM)
  input  wire [XLEN-1:0]  rf_rdata_l0_rs1_i,
  input  wire [XLEN-1:0]  rf_rdata_l0_rs2_i,
  input  wire [XLEN-1:0]  rf_rdata_l1_rs1_i,
  input  wire [XLEN-1:0]  rf_rdata_l1_rs2_i,

  // Floating-Point Register File Read Data (2R per slot) & WB Forwarding
  input  wire [XLEN-1:0]  fpr_rdata_s0_rs1_i,
  input  wire [XLEN-1:0]  fpr_rdata_s0_rs2_i,
  input  wire [XLEN-1:0]  fpr_rdata_s1_rs1_i,
  input  wire [XLEN-1:0]  fpr_rdata_s1_rs2_i,
  input  wire             fwd_ex_fpr_val_i,
  input  wire [4:0]       fwd_ex_fpr_rd_i,
  input  wire [XLEN-1:0]  fwd_ex_fpr_data_i,

  // Forwarding destination specifiers and data from WB stage
  input  wire             fwd_wb_l0_val_i,
  input  wire [4:0]       fwd_wb_l0_rd_i,
  input  wire [XLEN-1:0]  fwd_wb_l0_data_i,
  input  wire             fwd_wb_l1_val_i,
  input  wire [4:0]       fwd_wb_l1_rd_i,
  input  wire [XLEN-1:0]  fwd_wb_l1_data_i,
  input  wire             ex_wb_slot1_older_i,

  // In-flight MA0 / MA1 / MA2A / MA2B destination specifiers from MA-EU
  input  wire             ma_s0_valid_i,
  input  wire [4:0]       ma_s0_rd_i,
  input  wire             ma_s0_is_fp_i,
  input  wire             ma_s0_has_gpr_rd_i,
  input  wire             ma_s1_valid_i,
  input  wire [4:0]       ma_s1_rd_i,
  input  wire             ma_s1_is_fp_i,
  input  wire             ma_s1_has_gpr_rd_i,
  input  wire             ma_s2a_valid_i,
  input  wire [4:0]       ma_s2a_rd_i,
  input  wire             ma_s2a_is_fp_i,
  input  wire             ma_s2a_has_gpr_rd_i,
  input  wire             ma_s2b_valid_i,
  input  wire [4:0]       ma_s2b_rd_i,
  input  wire             ma_s2b_is_fp_i,
  input  wire             ma_s2b_has_gpr_rd_i,
  input  wire             ma_s2b_resp_ok_i,

  // Straight-through Outputs to EX Stage: Lane 0
  output reg              ex_l0_valid_o,
  output reg  [XLEN-1:0]  ex_l0_pc_o,
  output reg  [31:0]      ex_l0_inst_o,
  output reg              ex_l0_fetch_fault_o,
  output reg              ex_l0_acc_fault_o,
  output reg              ex_l0_illegal_o,
  output reg              ex_l0_is_fp_mem_o,
  output reg  [4:0]       ex_l0_rd_o,
  output reg  [XLEN-1:0]  ex_l0_src1_o,
  output reg  [XLEN-1:0]  ex_l0_src2_o,
  output reg  [XLEN-1:0]  ex_l0_imm_o,
  output reg  [4:0]       ex_l0_alu_op_o,
  output reg  [7:0]       ex_l0_mem_op_o,
  output reg  [2:0]       ex_l0_sys_op_o,
  output reg  [2:0]       ex_l0_priv_op_o,
  (* max_fanout = 16 *) output reg [11:0] ex_l0_csr_addr_o,
  output reg              ex_l0_csr_is_imm_o,
  output reg  [2:0]       ex_l0_br_type_o,
  output reg  [1:0]       ex_l0_jump_type_o,
  output reg              ex_l0_is_word_o,
  output reg              ex_l0_use_imm_o,
  output reg              ex_l0_use_pc_o,
  output reg  [XLEN-1:0]  ex_l0_fpr_src1_o,
  output reg  [XLEN-1:0]  ex_l0_fpr_src2_o,
  output reg  [XLEN-1:0]  ex_l0_fpr_src3_o,
  output reg              ex_l0_fp_uses_rm_o,

  // Straight-through Outputs to EX Stage: Lane 1 (symmetric full decode)
  output reg              ex_l1_valid_o,
  output reg  [XLEN-1:0]  ex_l1_pc_o,
  output reg  [31:0]      ex_l1_inst_o,
  output reg              ex_l1_fetch_fault_o,
  output reg              ex_l1_acc_fault_o,
  output reg              ex_l1_illegal_o,
  output reg              ex_l1_is_fp_mem_o,
  output reg  [4:0]       ex_l1_rd_o,
  output reg  [XLEN-1:0]  ex_l1_src1_o,
  output reg  [XLEN-1:0]  ex_l1_src2_o,
  output reg  [XLEN-1:0]  ex_l1_imm_o,
  output reg  [4:0]       ex_l1_alu_op_o,
  output reg  [7:0]       ex_l1_mem_op_o,
  output reg  [2:0]       ex_l1_sys_op_o,
  output reg  [2:0]       ex_l1_priv_op_o,
  (* max_fanout = 16 *) output reg [11:0] ex_l1_csr_addr_o,
  output reg              ex_l1_csr_is_imm_o,
  output reg  [2:0]       ex_l1_br_type_o,
  output reg  [1:0]       ex_l1_jump_type_o,
  output reg              ex_l1_is_word_o,
  output reg              ex_l1_fp_uses_rm_o,

  // Control Enable Bits & Slot Order to EX
  (* max_fanout = 16 *) output reg ex_slot1_is_older_o,
  (* keep = "true", max_fanout = 8 *) output reg ex_s1_older_s1_lo_o,
  (* keep = "true", max_fanout = 8 *) output reg ex_s1_older_s1_hi_o,
  (* keep = "true", max_fanout = 8 *) output reg ex_s1_older_s2_lo_o,
  (* keep = "true", max_fanout = 8 *) output reg ex_s1_older_s2_hi_o,
  output reg              ex_int_en_l0_o,
  output reg              ex_int_en_l1_o,
  output reg              ex_ma_en_l0_o,
  output reg              ex_ma_en_l1_o,
  output reg              ex_l0_is_fp_o,
  output reg              ex_l0_is_sys_o,
  output reg              ex_l1_is_fp_o,
  output reg              ex_l1_is_sys_o,
  output reg              ex_l0_uses_gpr_rs2_o,
  output reg              ex_l0_writes_gpr_o,

  // Source Register Specifiers
  output reg  [4:0]       ex_l0_rs1_o,
  output reg  [4:0]       ex_l0_rs2_o,
  output reg  [4:0]       ex_l1_rs1_o,
  output reg  [4:0]       ex_l1_rs2_o,
  output reg  [4:0]       ex_fpr_rs1_o,
  output reg  [4:0]       ex_fpr_rs2_o,
  output reg  [4:0]       ex_fpr_rs3_o,

  // Pre-decoded Forwarding Select Signals to EX MUXes
  output reg  [1:0]       ex_fwd_sel_l0_rs1_o,
  output reg  [1:0]       ex_fwd_sel_l0_rs2_o,
  output reg  [1:0]       ex_fwd_sel_l1_rs1_o,
  output reg  [1:0]       ex_fwd_sel_l1_rs2_o,
  output reg  [1:0]       ex_fwd_sel_fpr_rs1_o,
  output reg  [1:0]       ex_fwd_sel_fpr_rs2_o,
  output reg  [1:0]       ex_fwd_sel_fpr_rs3_o,
  output reg  [4:0]       ex_l0_seq_o,
  output reg  [4:0]       ex_l1_seq_o,
  output reg              ex_valid_o,
  output reg              ex_has_ma_o,
  output reg              ex_is_serial_ma_o,
  output reg              ex_is_csr_o,
  output reg              ex_sys_or_id_exc_o,
  output reg              ex_waits_ma_o,
  output reg              ex_br_or_jal_imm1_o,
  output reg              ex_is_jalr_o
);

  // GPR Read Addresses (straight from IF2 FFs)
  assign rf_raddr_l0_rs1_o  = if2_inst0_i[19:15];
  assign rf_raddr_l0_rs2_o  = if2_inst0_i[24:20];
  assign rf_raddr_l1_rs1_o  = if2_inst1_i[19:15];
  assign rf_raddr_l1_rs2_o  = if2_inst1_i[24:20];

  // FPR Read Addresses (2R per slot; FMA reads rs3 on opposite slot's rs1 port)
  assign fpr_raddr_s0_rs1_o = (if2_slot1_is_older_i && if2_s1_is_fma_i) ? if2_inst1_i[31:27] : if2_inst0_i[19:15];
  assign fpr_raddr_s0_rs2_o = if2_inst0_i[24:20];
  assign fpr_raddr_s1_rs1_o = (!if2_slot1_is_older_i && if2_s0_is_fma_i) ? if2_inst0_i[31:27] : if2_inst1_i[19:15];
  assign fpr_raddr_s1_rs2_o = if2_inst1_i[24:20];

  wire eff_s0_valid = if2_valid0_i && !if2_s0_miss_i;
  wire eff_s1_valid = if2_valid1_i && !if2_s1_miss_i;

  // Dual symmetric instruction decoders (straight-through Slot 0 and Slot 1)
  wire            d0_illegal, d0_has_exc, d0_is_ma, d0_is_int, d0_is_fp, d0_is_fp_mem, d0_is_sys;
  wire            d0_is_auipc, d0_src2_imm, d0_writes_rd, d0_writes_gpr, d0_uses_rs2, d0_no_rs1, d0_no_rs2;
  wire [4:0]      d0_eff_rs1, d0_eff_rs2;
  wire            d0_ufpr1, d0_ufpr2, d0_ufpr3, d0_fp_rm;
  wire [XLEN-1:0] d0_imm;
  wire [4:0]      d0_alu_op;
  wire [7:0]      d0_mem_op;
  wire [2:0]      d0_sys_op, d0_priv_op, d0_br_type;
  wire [11:0]     d0_csr_addr;
  wire            d0_csr_imm, d0_is_word, d0_use_imm, d0_use_pc, d0_int_en, d0_dual_alu, d0_dual_ma, d0_ld_int, d0_st_int;
  wire [1:0]      d0_jump_type;

  sukuna_id_dec #(.XLEN(XLEN)) u_dec0 (
    .inst_i(if2_inst0_i), .fault_i(if2_fault0_i), .acc_fault_i(if2_acc_fault0_i),
    .illegal_o(d0_illegal), .has_id_exc_o(d0_has_exc), .is_ma_o(d0_is_ma), .is_int_o(d0_is_int),
    .is_fp_o(d0_is_fp), .is_fp_mem_o(d0_is_fp_mem), .is_sys_o(d0_is_sys),
    .is_auipc_o(d0_is_auipc), .src2_is_imm_o(d0_src2_imm), .writes_rd_o(d0_writes_rd),
    .writes_gpr_o(d0_writes_gpr), .uses_gpr_rs2_o(d0_uses_rs2), .no_rs1_o(d0_no_rs1), .no_rs2_o(d0_no_rs2),
    .eff_rs1_o(d0_eff_rs1), .eff_rs2_o(d0_eff_rs2),
    .uses_fpr1_o(d0_ufpr1), .uses_fpr2_o(d0_ufpr2), .uses_fpr3_o(d0_ufpr3), .fp_uses_rm_dyn_o(d0_fp_rm),
    .imm_o(d0_imm), .alu_op_o(d0_alu_op), .mem_op_o(d0_mem_op),
    .sys_op_o(d0_sys_op), .priv_op_o(d0_priv_op), .csr_addr_o(d0_csr_addr), .csr_is_imm_o(d0_csr_imm),
    .br_type_o(d0_br_type), .jump_type_o(d0_jump_type), .is_word_o(d0_is_word),
    .use_imm_o(d0_use_imm), .use_pc_o(d0_use_pc), .int_en_elig_o(d0_int_en),
    .dual_alu_elig_o(d0_dual_alu), .dual_ma_elig_o(d0_dual_ma),
    .is_load_int_o(d0_ld_int), .is_store_int_o(d0_st_int)
  );

  wire            d1_illegal, d1_has_exc, d1_is_ma, d1_is_int, d1_is_fp, d1_is_fp_mem, d1_is_sys;
  wire            d1_is_auipc, d1_src2_imm, d1_writes_rd, d1_writes_gpr, d1_uses_rs2, d1_no_rs1, d1_no_rs2;
  wire [4:0]      d1_eff_rs1, d1_eff_rs2;
  wire            d1_ufpr1, d1_ufpr2, d1_ufpr3, d1_fp_rm;
  wire [XLEN-1:0] d1_imm;
  wire [4:0]      d1_alu_op;
  wire [7:0]      d1_mem_op;
  wire [2:0]      d1_sys_op, d1_priv_op, d1_br_type;
  wire [11:0]     d1_csr_addr;
  wire            d1_csr_imm, d1_is_word, d1_use_imm, d1_use_pc, d1_int_en, d1_dual_alu, d1_dual_ma, d1_ld_int, d1_st_int;
  wire [1:0]      d1_jump_type;

  sukuna_id_dec #(.XLEN(XLEN)) u_dec1 (
    .inst_i(if2_inst1_i), .fault_i(if2_fault1_i), .acc_fault_i(if2_acc_fault1_i),
    .illegal_o(d1_illegal), .has_id_exc_o(d1_has_exc), .is_ma_o(d1_is_ma), .is_int_o(d1_is_int),
    .is_fp_o(d1_is_fp), .is_fp_mem_o(d1_is_fp_mem), .is_sys_o(d1_is_sys),
    .is_auipc_o(d1_is_auipc), .src2_is_imm_o(d1_src2_imm), .writes_rd_o(d1_writes_rd),
    .writes_gpr_o(d1_writes_gpr), .uses_gpr_rs2_o(d1_uses_rs2), .no_rs1_o(d1_no_rs1), .no_rs2_o(d1_no_rs2),
    .eff_rs1_o(d1_eff_rs1), .eff_rs2_o(d1_eff_rs2),
    .uses_fpr1_o(d1_ufpr1), .uses_fpr2_o(d1_ufpr2), .uses_fpr3_o(d1_ufpr3), .fp_uses_rm_dyn_o(d1_fp_rm),
    .imm_o(d1_imm), .alu_op_o(d1_alu_op), .mem_op_o(d1_mem_op),
    .sys_op_o(d1_sys_op), .priv_op_o(d1_priv_op), .csr_addr_o(d1_csr_addr), .csr_is_imm_o(d1_csr_imm),
    .br_type_o(d1_br_type), .jump_type_o(d1_jump_type), .is_word_o(d1_is_word),
    .use_imm_o(d1_use_imm), .use_pc_o(d1_use_pc), .int_en_elig_o(d1_int_en),
    .dual_alu_elig_o(d1_dual_alu), .dual_ma_elig_o(d1_dual_ma),
    .is_load_int_o(d1_ld_int), .is_store_int_o(d1_st_int)
  );

  // Pairing evaluation: Cyc 1 uses pre-computed BRAM parity bit; Cyc 2 checks inverted Slot 1 -> Slot 0
  wire raw_inv = (if2_inst1_i[11:7] != 5'd0) &&
                 ((if2_inst0_i[19:15] == if2_inst1_i[11:7]) ||
                  (d0_st_int && (if2_inst0_i[24:20] == if2_inst1_i[11:7])));
  wire waw_inv = d0_ld_int && (if2_inst1_i[11:7] != 5'd0) &&
                 (if2_inst1_i[11:7] == if2_inst0_i[11:7]);
  wire can_pair_inv = eff_s0_valid && eff_s1_valid &&
                      d1_dual_alu && d0_dual_ma && !raw_inv && !waw_inv;

  wire can_dual = if2_slot1_is_older_i ? can_pair_inv :
                  (eff_s0_valid && eff_s1_valid && if2_can_pair_even_i);
  assign id_can_pair_inv_o = if2_slot1_is_older_i && can_pair_inv;

  wire issue_s0 = if2_slot1_is_older_i ? can_pair_inv : eff_s0_valid;
  wire issue_s1 = if2_slot1_is_older_i ? eff_s1_valid : can_dual;

  // ==========================================================================
  // Forwarding Evaluation & WB Bypass (Straight-Through Lane 0 & Lane 1)
  // ==========================================================================
  localparam FWD_NONE   = 2'd0;
  localparam FWD_INT_WB = 2'd1;
  localparam FWD_MA_WB  = 2'd2;

  // Active EX Main-Pipe destination (selected by FF ex_slot1_is_older_o)
  wire        ex_m_valid   = ex_slot1_is_older_o ? ex_l1_valid_o   : ex_l0_valid_o;
  wire        ex_m_ma_en   = ex_slot1_is_older_o ? ex_ma_en_l1_o   : ex_ma_en_l0_o;
  wire [4:0]  ex_m_rd      = ex_slot1_is_older_o ? ex_l1_rd_o      : ex_l0_rd_o;
  wire [4:0]  ex_m_alu_op  = ex_slot1_is_older_o ? ex_l1_alu_op_o  : ex_l0_alu_op_o;
  wire [11:0] ex_m_csr     = ex_slot1_is_older_o ? ex_l1_csr_addr_o: ex_l0_csr_addr_o;
  wire        ex_m_fp_wgpr = (ex_m_csr[11:7] == 5'b11100) ||
                             (ex_m_csr[11:7] == 5'b10100) ||
                             (ex_m_csr[11:7] == 5'b11000);

  wire ex_int_is_gpr = ex_m_valid && !ex_m_ma_en && (ex_m_rd != 5'd0) &&
                       ((ex_m_alu_op != `ALU_FP) || ex_m_fp_wgpr);
  wire ex_int_is_fpr = ex_m_valid && !ex_m_ma_en && (ex_m_alu_op == `ALU_FP) && !ex_m_fp_wgpr;

  wire ex_l0_is_ma_gpr = ex_l0_valid_o && ex_ma_en_l0_o && (ex_l0_rd_o != 5'd0) && (ex_l0_mem_op_o[7:4] != `AMO_FP);
  wire ex_l1_is_ma_gpr = ex_l1_valid_o && ex_ma_en_l1_o && (ex_l1_rd_o != 5'd0) && (ex_l1_mem_op_o[7:4] != `AMO_FP);
  wire ex_l0_is_ma_fpr = ex_l0_valid_o && ex_ma_en_l0_o && (ex_l0_mem_op_o[7:4] == `AMO_FP) && !ex_l0_mem_op_o[3];
  wire ex_l1_is_ma_fpr = ex_l1_valid_o && ex_ma_en_l1_o && (ex_l1_mem_op_o[7:4] == `AMO_FP) && !ex_l1_mem_op_o[3];

  wire [4:0] raw_rs1_0 = if2_inst0_i[19:15];
  wire [4:0] raw_rs2_0 = if2_inst0_i[24:20];
  wire [4:0] raw_rs1_1 = if2_inst1_i[19:15];
  wire [4:0] raw_rs2_1 = if2_inst1_i[24:20];

  // Slot 0 RS1
  wire l0_rs1_hit_int   = ex_int_is_gpr && (ex_m_rd == d0_eff_rs1);
  wire l0_rs1_hit_nos2b = (d0_eff_rs1 != 5'd0) && (
                          (ex_l0_is_ma_gpr   && (ex_l0_rd_o == d0_eff_rs1)) ||
                          (ex_l1_is_ma_gpr   && (ex_l1_rd_o == d0_eff_rs1)) ||
                          (ma_s0_has_gpr_rd_i  && (ma_s0_rd_i  == d0_eff_rs1)) ||
                          (ma_s1_has_gpr_rd_i  && (ma_s1_rd_i  == d0_eff_rs1)) ||
                          (ma_s2a_has_gpr_rd_i && (ma_s2a_rd_i == d0_eff_rs1)));
  wire l0_rs1_hit_s2b   = !l0_rs1_hit_int && !l0_rs1_hit_nos2b &&
                          (d0_eff_rs1 != 5'd0) && ma_s2b_has_gpr_rd_i && (ma_s2b_rd_i == d0_eff_rs1);
  wire l0_rs1_lu_nos2b  = !l0_rs1_hit_int && l0_rs1_hit_nos2b;
  wire l0_rs1_hit_ma_ok = l0_rs1_hit_s2b && ma_s2b_resp_ok_i;
  (* max_fanout = 16 *) wire l0_rs1_wb_l0 = fwd_wb_l0_val_i && (fwd_wb_l0_rd_i != 5'd0) && (fwd_wb_l0_rd_i == raw_rs1_0);
  (* max_fanout = 16 *) wire l0_rs1_wb_l1 = fwd_wb_l1_val_i && (fwd_wb_l1_rd_i != 5'd0) && (fwd_wb_l1_rd_i == raw_rs1_0);
  wire [6:0] wait_entry;
  wire [1:0] sel_l0_rs1_comb = l0_rs1_hit_int ? FWD_INT_WB : (wait_entry[0] || l0_rs1_hit_ma_ok) ? FWD_MA_WB : FWD_NONE;
  wire [XLEN-1:0] l0_rs1_wb_mux =
    d0_no_rs1                       ? {XLEN{1'b0}} :
    (l0_rs1_wb_l0 && l0_rs1_wb_l1)  ? (ex_wb_slot1_older_i ? fwd_wb_l0_data_i : fwd_wb_l1_data_i) :
    l0_rs1_wb_l1                    ? fwd_wb_l1_data_i :
    l0_rs1_wb_l0                    ? fwd_wb_l0_data_i :
                                      rf_rdata_l0_rs1_i;

  // Slot 0 RS2
  wire l0_rs2_hit_int   = ex_int_is_gpr && (ex_m_rd == d0_eff_rs2);
  wire l0_rs2_hit_nos2b = (d0_eff_rs2 != 5'd0) && (
                          (ex_l0_is_ma_gpr   && (ex_l0_rd_o == d0_eff_rs2)) ||
                          (ex_l1_is_ma_gpr   && (ex_l1_rd_o == d0_eff_rs2)) ||
                          (ma_s0_has_gpr_rd_i  && (ma_s0_rd_i  == d0_eff_rs2)) ||
                          (ma_s1_has_gpr_rd_i  && (ma_s1_rd_i  == d0_eff_rs2)) ||
                          (ma_s2a_has_gpr_rd_i && (ma_s2a_rd_i == d0_eff_rs2)));
  wire l0_rs2_hit_s2b   = !l0_rs2_hit_int && !l0_rs2_hit_nos2b &&
                          (d0_eff_rs2 != 5'd0) && ma_s2b_has_gpr_rd_i && (ma_s2b_rd_i == d0_eff_rs2);
  wire l0_rs2_lu_nos2b  = !l0_rs2_hit_int && l0_rs2_hit_nos2b;
  wire l0_rs2_hit_ma_ok = l0_rs2_hit_s2b && ma_s2b_resp_ok_i;
  (* max_fanout = 16 *) wire l0_rs2_wb_l0 = fwd_wb_l0_val_i && (fwd_wb_l0_rd_i != 5'd0) && (fwd_wb_l0_rd_i == raw_rs2_0);
  (* max_fanout = 16 *) wire l0_rs2_wb_l1 = fwd_wb_l1_val_i && (fwd_wb_l1_rd_i != 5'd0) && (fwd_wb_l1_rd_i == raw_rs2_0);
  wire [1:0] sel_l0_rs2_comb = l0_rs2_hit_int ? FWD_INT_WB : (wait_entry[1] || l0_rs2_hit_ma_ok) ? FWD_MA_WB : FWD_NONE;
  wire [XLEN-1:0] l0_rs2_wb_mux =
    d0_no_rs2                       ? {XLEN{1'b0}} :
    (l0_rs2_wb_l0 && l0_rs2_wb_l1)  ? (ex_wb_slot1_older_i ? fwd_wb_l0_data_i : fwd_wb_l1_data_i) :
    l0_rs2_wb_l1                    ? fwd_wb_l1_data_i :
    l0_rs2_wb_l0                    ? fwd_wb_l0_data_i :
                                      rf_rdata_l0_rs2_i;

  // Slot 1 RS1
  wire l1_rs1_hit_int   = ex_int_is_gpr && (ex_m_rd == d1_eff_rs1);
  wire l1_rs1_hit_nos2b = (d1_eff_rs1 != 5'd0) && (
                          (ex_l0_is_ma_gpr   && (ex_l0_rd_o == d1_eff_rs1)) ||
                          (ex_l1_is_ma_gpr   && (ex_l1_rd_o == d1_eff_rs1)) ||
                          (ma_s0_has_gpr_rd_i  && (ma_s0_rd_i  == d1_eff_rs1)) ||
                          (ma_s1_has_gpr_rd_i  && (ma_s1_rd_i  == d1_eff_rs1)) ||
                          (ma_s2a_has_gpr_rd_i && (ma_s2a_rd_i == d1_eff_rs1)));
  wire l1_rs1_hit_s2b   = !l1_rs1_hit_int && !l1_rs1_hit_nos2b &&
                          (d1_eff_rs1 != 5'd0) && ma_s2b_has_gpr_rd_i && (ma_s2b_rd_i == d1_eff_rs1);
  wire l1_rs1_lu_nos2b  = !l1_rs1_hit_int && l1_rs1_hit_nos2b;
  wire l1_rs1_hit_ma_ok = l1_rs1_hit_s2b && ma_s2b_resp_ok_i;
  (* max_fanout = 16 *) wire l1_rs1_wb_l0 = fwd_wb_l0_val_i && (fwd_wb_l0_rd_i != 5'd0) && (fwd_wb_l0_rd_i == raw_rs1_1);
  (* max_fanout = 16 *) wire l1_rs1_wb_l1 = fwd_wb_l1_val_i && (fwd_wb_l1_rd_i != 5'd0) && (fwd_wb_l1_rd_i == raw_rs1_1);
  wire [1:0] sel_l1_rs1_comb = l1_rs1_hit_int ? FWD_INT_WB : (wait_entry[2] || l1_rs1_hit_ma_ok) ? FWD_MA_WB : FWD_NONE;
  wire [XLEN-1:0] l1_rs1_wb_mux =
    d1_no_rs1                       ? {XLEN{1'b0}} :
    (l1_rs1_wb_l0 && l1_rs1_wb_l1)  ? (ex_wb_slot1_older_i ? fwd_wb_l0_data_i : fwd_wb_l1_data_i) :
    l1_rs1_wb_l1                    ? fwd_wb_l1_data_i :
    l1_rs1_wb_l0                    ? fwd_wb_l0_data_i :
                                      rf_rdata_l1_rs1_i;

  // Slot 1 RS2
  wire l1_rs2_hit_int   = ex_int_is_gpr && (ex_m_rd == d1_eff_rs2);
  wire l1_rs2_hit_nos2b = (d1_eff_rs2 != 5'd0) && (
                          (ex_l0_is_ma_gpr   && (ex_l0_rd_o == d1_eff_rs2)) ||
                          (ex_l1_is_ma_gpr   && (ex_l1_rd_o == d1_eff_rs2)) ||
                          (ma_s0_has_gpr_rd_i  && (ma_s0_rd_i  == d1_eff_rs2)) ||
                          (ma_s1_has_gpr_rd_i  && (ma_s1_rd_i  == d1_eff_rs2)) ||
                          (ma_s2a_has_gpr_rd_i && (ma_s2a_rd_i == d1_eff_rs2)));
  wire l1_rs2_hit_s2b   = !l1_rs2_hit_int && !l1_rs2_hit_nos2b &&
                          (d1_eff_rs2 != 5'd0) && ma_s2b_has_gpr_rd_i && (ma_s2b_rd_i == d1_eff_rs2);
  wire l1_rs2_lu_nos2b  = !l1_rs2_hit_int && l1_rs2_hit_nos2b;
  wire l1_rs2_hit_ma_ok = l1_rs2_hit_s2b && ma_s2b_resp_ok_i;
  (* max_fanout = 16 *) wire l1_rs2_wb_l0 = fwd_wb_l0_val_i && (fwd_wb_l0_rd_i != 5'd0) && (fwd_wb_l0_rd_i == raw_rs2_1);
  (* max_fanout = 16 *) wire l1_rs2_wb_l1 = fwd_wb_l1_val_i && (fwd_wb_l1_rd_i != 5'd0) && (fwd_wb_l1_rd_i == raw_rs2_1);
  wire [1:0] sel_l1_rs2_comb = l1_rs2_hit_int ? FWD_INT_WB : (wait_entry[3] || l1_rs2_hit_ma_ok) ? FWD_MA_WB : FWD_NONE;
  wire [XLEN-1:0] l1_rs2_wb_mux =
    d1_no_rs2                       ? {XLEN{1'b0}} :
    (l1_rs2_wb_l0 && l1_rs2_wb_l1)  ? (ex_wb_slot1_older_i ? fwd_wb_l0_data_i : fwd_wb_l1_data_i) :
    l1_rs2_wb_l1                    ? fwd_wb_l1_data_i :
    l1_rs2_wb_l0                    ? fwd_wb_l0_data_i :
                                      rf_rdata_l1_rs2_i;

  // FPR Forwarding & Load-Use Stall (2R per slot; FMA rs3 comes from opposite slot's rs1 port)
  wire [4:0] fpr_rs1_idx = if2_slot1_is_older_i ? if2_inst1_i[19:15] : if2_inst0_i[19:15];
  wire [4:0] fpr_rs2_idx = if2_slot1_is_older_i ? if2_inst1_i[24:20] : if2_inst0_i[24:20];
  wire [4:0] fpr_rs3_idx = if2_slot1_is_older_i ? if2_inst1_i[31:27] : if2_inst0_i[31:27];
  wire [XLEN-1:0] fpr_raw_rs1 = if2_slot1_is_older_i ? fpr_rdata_s1_rs1_i : fpr_rdata_s0_rs1_i;
  wire [XLEN-1:0] fpr_raw_rs2 = if2_slot1_is_older_i ? fpr_rdata_s1_rs2_i : fpr_rdata_s0_rs2_i;
  wire [XLEN-1:0] fpr_raw_rs3 = if2_slot1_is_older_i ? fpr_rdata_s0_rs1_i : fpr_rdata_s1_rs1_i;
  wire       uses_fpr1   = if2_slot1_is_older_i ? d1_ufpr1 : d0_ufpr1;
  wire       uses_fpr2   = if2_slot1_is_older_i ? d1_ufpr2 : d0_ufpr2;
  wire       uses_fpr3   = if2_slot1_is_older_i ? d1_ufpr3 : d0_ufpr3;

  wire fpr1_hit_int   = ex_int_is_fpr && (ex_m_rd == fpr_rs1_idx);
  wire fpr1_hit_nos2b = (ex_l0_is_ma_fpr && (ex_l0_rd_o == fpr_rs1_idx)) ||
                        (ex_l1_is_ma_fpr && (ex_l1_rd_o == fpr_rs1_idx)) ||
                        (ma_s0_is_fp_i   && (ma_s0_rd_i == fpr_rs1_idx)) ||
                        (ma_s1_is_fp_i   && (ma_s1_rd_i == fpr_rs1_idx)) ||
                        (ma_s2a_is_fp_i  && (ma_s2a_rd_i == fpr_rs1_idx));
  wire fpr1_hit_s2b   = !fpr1_hit_int && !fpr1_hit_nos2b && ma_s2b_is_fp_i && (ma_s2b_rd_i == fpr_rs1_idx);
  wire fpr1_lu_nos2b  = uses_fpr1 && !fpr1_hit_int && fpr1_hit_nos2b;
  wire fpr1_hit_ma_ok = fpr1_hit_s2b && ma_s2b_resp_ok_i;

  wire fpr2_hit_int   = ex_int_is_fpr && (ex_m_rd == fpr_rs2_idx);
  wire fpr2_hit_nos2b = (ex_l0_is_ma_fpr && (ex_l0_rd_o == fpr_rs2_idx)) ||
                        (ex_l1_is_ma_fpr && (ex_l1_rd_o == fpr_rs2_idx)) ||
                        (ma_s0_is_fp_i   && (ma_s0_rd_i == fpr_rs2_idx)) ||
                        (ma_s1_is_fp_i   && (ma_s1_rd_i == fpr_rs2_idx)) ||
                        (ma_s2a_is_fp_i  && (ma_s2a_rd_i == fpr_rs2_idx));
  wire fpr2_hit_s2b   = !fpr2_hit_int && !fpr2_hit_nos2b && ma_s2b_is_fp_i && (ma_s2b_rd_i == fpr_rs2_idx);
  wire fpr2_lu_nos2b  = uses_fpr2 && !fpr2_hit_int && fpr2_hit_nos2b;
  wire fpr2_hit_ma_ok = fpr2_hit_s2b && ma_s2b_resp_ok_i;

  wire fpr3_hit_int   = ex_int_is_fpr && (ex_m_rd == fpr_rs3_idx);
  wire fpr3_hit_nos2b = (ex_l0_is_ma_fpr && (ex_l0_rd_o == fpr_rs3_idx)) ||
                        (ex_l1_is_ma_fpr && (ex_l1_rd_o == fpr_rs3_idx)) ||
                        (ma_s0_is_fp_i   && (ma_s0_rd_i == fpr_rs3_idx)) ||
                        (ma_s1_is_fp_i   && (ma_s1_rd_i == fpr_rs3_idx)) ||
                        (ma_s2a_is_fp_i  && (ma_s2a_rd_i == fpr_rs3_idx));
  wire fpr3_hit_s2b   = !fpr3_hit_int && !fpr3_hit_nos2b && ma_s2b_is_fp_i && (ma_s2b_rd_i == fpr_rs3_idx);
  wire fpr3_lu_nos2b  = uses_fpr3 && !fpr3_hit_int && fpr3_hit_nos2b;
  wire fpr3_hit_ma_ok = fpr3_hit_s2b && ma_s2b_resp_ok_i;

  wire [1:0] sel_fpr_rs1_comb = fpr1_hit_int ? FWD_INT_WB : (wait_entry[4] || fpr1_hit_ma_ok) ? FWD_MA_WB : FWD_NONE;
  wire [1:0] sel_fpr_rs2_comb = fpr2_hit_int ? FWD_INT_WB : (wait_entry[5] || fpr2_hit_ma_ok) ? FWD_MA_WB : FWD_NONE;
  wire [1:0] sel_fpr_rs3_comb = fpr3_hit_int ? FWD_INT_WB : (wait_entry[6] || fpr3_hit_ma_ok) ? FWD_MA_WB : FWD_NONE;

  // Pre-registered EX MA load-use producer flags
  reg ex_l0_lu_gpr_q, ex_l1_lu_gpr_q, ex_l0_lu_fpr_q, ex_l1_lu_fpr_q;

  // Shared GPR/FPR parallel load-use stall detection from raw IF2 FFs and producer FFs
  wire [4:0] raw_rs3_0 = if2_inst0_i[31:27];
  wire [4:0] raw_rs3_1 = if2_inst1_i[31:27];

  wire lu_en_s0    = eff_s0_valid;
  wire lu_en_s1    = if2_slot1_is_older_i ? eff_s1_valid : (eff_s0_valid && eff_s1_valid && if2_can_pair_even_i);
  wire lu_s0_r1_en = lu_en_s0 && if2_s0_ugpr1_i;
  wire lu_s0_r2_en = lu_en_s0 && if2_s0_ugpr2_i;
  wire lu_s1_r1_en = lu_en_s1 && if2_s1_ugpr1_i;
  wire lu_s1_r2_en = lu_en_s1 && if2_s1_ugpr2_i;

  wire lu_s0_f1_en = !if2_slot1_is_older_i && eff_s0_valid && if2_s0_ufpr1_i;
  wire lu_s0_f2_en = !if2_slot1_is_older_i && eff_s0_valid && if2_s0_ufpr2_i;
  wire lu_s0_f3_en = !if2_slot1_is_older_i && eff_s0_valid && if2_s0_is_fma_i && !if2_fault0_i && !if2_acc_fault0_i;
  wire lu_s1_f1_en =  if2_slot1_is_older_i && eff_s1_valid && if2_s1_ufpr1_i;
  wire lu_s1_f2_en =  if2_slot1_is_older_i && eff_s1_valid && if2_s1_ufpr2_i;
  wire lu_s1_f3_en =  if2_slot1_is_older_i && eff_s1_valid && if2_s1_is_fma_i && !if2_fault1_i && !if2_acc_fault1_i;

  wire lu_v_e0 = ex_l0_lu_gpr_q || ex_l0_lu_fpr_q;
  wire lu_v_e1 = ex_l1_lu_gpr_q || ex_l1_lu_fpr_q;
  wire lu_v_m0 = ma_s0_has_gpr_rd_i || ma_s0_is_fp_i;
  wire lu_v_m1 = ma_s1_has_gpr_rd_i || ma_s1_is_fp_i;
  wire lu_v_ma = ma_s2a_has_gpr_rd_i || ma_s2a_is_fp_i;
  wire lu_v_mb = ma_s2b_has_gpr_rd_i || ma_s2b_is_fp_i;

  wire [5:0] lu_k_e0 = {ex_l0_lu_fpr_q, ex_l0_rd_o};
  wire [5:0] lu_k_e1 = {ex_l1_lu_fpr_q, ex_l1_rd_o};
  wire [5:0] lu_k_m0 = {ma_s0_is_fp_i,  ma_s0_rd_i};
  wire [5:0] lu_k_m1 = {ma_s1_is_fp_i,  ma_s1_rd_i};
  wire [5:0] lu_k_ma = {ma_s2a_is_fp_i, ma_s2a_rd_i};
  wire [5:0] lu_k_mb = {ma_s2b_is_fp_i, ma_s2b_rd_i};

  wire       lu_e_s0_r1 = lu_s0_r1_en || lu_s0_f1_en;
  wire       lu_e_s0_r2 = lu_s0_r2_en || lu_s0_f2_en;
  wire       lu_e_s1_r1 = lu_s1_r1_en || lu_s1_f1_en;
  wire       lu_e_s1_r2 = lu_s1_r2_en || lu_s1_f2_en;
  wire [5:0] lu_src_s0_r1 = {if2_s0_ufpr1_i, raw_rs1_0};
  wire [5:0] lu_src_s0_r2 = {if2_s0_ufpr2_i, raw_rs2_0};
  wire [5:0] lu_src_s1_r1 = {if2_s1_ufpr1_i, raw_rs1_1};
  wire [5:0] lu_src_s1_r2 = {if2_s1_ufpr2_i, raw_rs2_1};

  wire lu_s0_r1_raw = (lu_v_e0 && (lu_k_e0 == lu_src_s0_r1)) ||
                      (lu_v_e1 && (lu_k_e1 == lu_src_s0_r1)) ||
                      (lu_v_m0 && (lu_k_m0 == lu_src_s0_r1)) ||
                      (lu_v_m1 && (lu_k_m1 == lu_src_s0_r1)) ||
                      (lu_v_ma && (lu_k_ma == lu_src_s0_r1)) ||
                      (lu_v_mb && (lu_k_mb == lu_src_s0_r1) && !ma_s2b_resp_ok_i);

  wire lu_s0_r2_raw = (lu_v_e0 && (lu_k_e0 == lu_src_s0_r2)) ||
                      (lu_v_e1 && (lu_k_e1 == lu_src_s0_r2)) ||
                      (lu_v_m0 && (lu_k_m0 == lu_src_s0_r2)) ||
                      (lu_v_m1 && (lu_k_m1 == lu_src_s0_r2)) ||
                      (lu_v_ma && (lu_k_ma == lu_src_s0_r2)) ||
                      (lu_v_mb && (lu_k_mb == lu_src_s0_r2) && !ma_s2b_resp_ok_i);

  wire lu_s1_r1_raw = (lu_v_e0 && (lu_k_e0 == lu_src_s1_r1)) ||
                      (lu_v_e1 && (lu_k_e1 == lu_src_s1_r1)) ||
                      (lu_v_m0 && (lu_k_m0 == lu_src_s1_r1)) ||
                      (lu_v_m1 && (lu_k_m1 == lu_src_s1_r1)) ||
                      (lu_v_ma && (lu_k_ma == lu_src_s1_r1)) ||
                      (lu_v_mb && (lu_k_mb == lu_src_s1_r1) && !ma_s2b_resp_ok_i);

  wire lu_s1_r2_raw = (lu_v_e0 && (lu_k_e0 == lu_src_s1_r2)) ||
                      (lu_v_e1 && (lu_k_e1 == lu_src_s1_r2)) ||
                      (lu_v_m0 && (lu_k_m0 == lu_src_s1_r2)) ||
                      (lu_v_m1 && (lu_k_m1 == lu_src_s1_r2)) ||
                      (lu_v_ma && (lu_k_ma == lu_src_s1_r2)) ||
                      (lu_v_mb && (lu_k_mb == lu_src_s1_r2) && !ma_s2b_resp_ok_i);

  wire lu_s0_f3_hit = lu_s0_f3_en && (
                      (ex_l0_lu_fpr_q && (ex_l0_rd_o  == raw_rs3_0)) ||
                      (ex_l1_lu_fpr_q && (ex_l1_rd_o  == raw_rs3_0)) ||
                      (ma_s0_is_fp_i  && (ma_s0_rd_i  == raw_rs3_0)) ||
                      (ma_s1_is_fp_i  && (ma_s1_rd_i  == raw_rs3_0)) ||
                      (ma_s2a_is_fp_i && (ma_s2a_rd_i == raw_rs3_0)) ||
                      (ma_s2b_is_fp_i && (ma_s2b_rd_i == raw_rs3_0) && !ma_s2b_resp_ok_i));

  wire lu_s1_f3_hit = lu_s1_f3_en && (
                      (ex_l0_lu_fpr_q && (ex_l0_rd_o  == raw_rs3_1)) ||
                      (ex_l1_lu_fpr_q && (ex_l1_rd_o  == raw_rs3_1)) ||
                      (ma_s0_is_fp_i  && (ma_s0_rd_i  == raw_rs3_1)) ||
                      (ma_s1_is_fp_i  && (ma_s1_rd_i  == raw_rs3_1)) ||
                      (ma_s2a_is_fp_i && (ma_s2a_rd_i == raw_rs3_1)) ||
                      (ma_s2b_is_fp_i && (ma_s2b_rd_i == raw_rs3_1) && !ma_s2b_resp_ok_i));

  wire lu_l0_rs1_hit_int = ex_int_is_gpr && (ex_m_rd == raw_rs1_0);
  wire lu_l0_rs2_hit_int = ex_int_is_gpr && (ex_m_rd == raw_rs2_0);
  wire lu_l1_rs1_hit_int = ex_int_is_gpr && (ex_m_rd == raw_rs1_1);
  wire lu_l1_rs2_hit_int = ex_int_is_gpr && (ex_m_rd == raw_rs2_1);

  assign wait_entry[0] = lu_s0_r1_en && lu_s0_r1_raw && !lu_l0_rs1_hit_int;
  assign wait_entry[1] = lu_s0_r2_en && lu_s0_r2_raw && !lu_l0_rs2_hit_int;
  assign wait_entry[2] = lu_s1_r1_en && lu_s1_r1_raw && !lu_l1_rs1_hit_int;
  assign wait_entry[3] = lu_s1_r2_en && lu_s1_r2_raw && !lu_l1_rs2_hit_int;
  assign wait_entry[4] = (if2_slot1_is_older_i ? (lu_s1_f1_en && lu_s1_r1_raw) : (lu_s0_f1_en && lu_s0_r1_raw)) && !fpr1_hit_int;
  assign wait_entry[5] = (if2_slot1_is_older_i ? (lu_s1_f2_en && lu_s1_r2_raw) : (lu_s0_f2_en && lu_s0_r2_raw)) && !fpr2_hit_int;
  assign wait_entry[6] = (if2_slot1_is_older_i ? lu_s1_f3_hit : lu_s0_f3_hit) && !fpr3_hit_int;
  assign id_wait_entry_o = wait_entry;

  wire older_valid = if2_slot1_is_older_i ? eff_s1_valid : eff_s0_valid;

  wire _unused_id = &{1'b0, ma_s0_valid_i, ma_s1_valid_i, ma_s2a_valid_i, ma_s2b_valid_i,
                      d0_is_int, d1_is_int, d0_dual_alu, d0_ld_int, d1_dual_ma, d1_ld_int, d1_st_int,
                      d1_writes_gpr, d1_uses_rs2, d1_use_imm, d1_use_pc,
                      lu_e_s0_r1, lu_e_s0_r2, lu_e_s1_r1, lu_e_s1_r2,
                      l0_rs1_lu_nos2b, l0_rs2_lu_nos2b, l1_rs1_lu_nos2b, l1_rs2_lu_nos2b,
                      fpr1_lu_nos2b, fpr2_lu_nos2b, fpr3_lu_nos2b, 1'b0};

  wire [XLEN-1:0] l0_fpr_src1_mux = (fwd_ex_fpr_val_i && (fwd_ex_fpr_rd_i == fpr_rs1_idx)) ? fwd_ex_fpr_data_i : fpr_raw_rs1;
  wire [XLEN-1:0] l0_fpr_src2_mux = (fwd_ex_fpr_val_i && (fwd_ex_fpr_rd_i == fpr_rs2_idx)) ? fwd_ex_fpr_data_i : fpr_raw_rs2;
  wire [XLEN-1:0] l0_fpr_src3_mux = (fwd_ex_fpr_val_i && (fwd_ex_fpr_rd_i == fpr_rs3_idx)) ? fwd_ex_fpr_data_i : fpr_raw_rs3;

  wire next_int_en_l0 = issue_s0 && d0_int_en;
  wire next_int_en_l1 = issue_s1 && d1_int_en;
  wire next_ma_en_l0  = issue_s0 && d0_is_ma;
  wire next_ma_en_l1  = issue_s1 && d1_is_ma;
  wire next_l0_lu_gpr = next_ma_en_l0 && !d0_has_exc && d0_writes_rd && (if2_inst0_i[11:7] != 5'd0) && (d0_mem_op[7:4] != `AMO_FP);
  wire next_l1_lu_gpr = next_ma_en_l1 && !d1_has_exc && d1_writes_rd && (if2_inst1_i[11:7] != 5'd0) && (d1_mem_op[7:4] != `AMO_FP);
  wire next_l0_lu_fpr = next_ma_en_l0 && (d0_mem_op[7:4] == `AMO_FP) && !d0_mem_op[3];
  wire next_l1_lu_fpr = next_ma_en_l1 && (d1_mem_op[7:4] == `AMO_FP) && !d1_mem_op[3];

  // Static EX stall-class flags (instruction bits + valid only)
  wire       d0_slow_int  = (d0_alu_op >= `ALU_MUL && d0_alu_op <= `ALU_REMU) ||
                            (d0_alu_op == `ALU_SLL) || (d0_alu_op == `ALU_SRL) || (d0_alu_op == `ALU_SRA);
  wire       d1_slow_int  = (d1_alu_op >= `ALU_MUL && d1_alu_op <= `ALU_REMU) ||
                            (d1_alu_op == `ALU_SLL) || (d1_alu_op == `ALU_SRL) || (d1_alu_op == `ALU_SRA);
  wire       d0_amo_cbo   = (d0_mem_op[7:4] != `AMO_NONE) && (d0_mem_op[7:4] != `AMO_FP);
  wire       d1_amo_cbo   = (d1_mem_op[7:4] != `AMO_NONE) && (d1_mem_op[7:4] != `AMO_FP);
  wire       d0_is_csr    = !d0_has_exc && (d0_sys_op == `SYS_CSRRW || d0_sys_op == `SYS_CSRRS || d0_sys_op == `SYS_CSRRC);
  wire       d1_is_csr    = !d1_has_exc && (d1_sys_op == `SYS_CSRRW || d1_sys_op == `SYS_CSRRS || d1_sys_op == `SYS_CSRRC);
  wire       d0_br_or_jal_imm1 = !d0_has_exc && ((d0_br_type != `BR_NONE) || (d0_jump_type == `JUMP_JAL)) && d0_imm[1];
  wire       d1_br_or_jal_imm1 = !d1_has_exc && ((d1_br_type != `BR_NONE) || (d1_jump_type == `JUMP_JAL)) && d1_imm[1];
  wire       d0_is_jalr        = !d0_has_exc && (d0_jump_type == `JUMP_JALR);
  wire       d1_is_jalr        = !d1_has_exc && (d1_jump_type == `JUMP_JALR);
  wire       d0_ma_only   = issue_s0 && d0_is_ma && !issue_s1 && !d0_is_sys && !d0_is_fp;
  wire       d1_ma_only   = issue_s1 && d1_is_ma && !issue_s0 && !d1_is_sys && !d1_is_fp;
  wire       d0_ovl_stat  = issue_s0 && d0_int_en && !d0_is_fp && !d0_is_sys && !d0_has_exc && !d0_slow_int;
  wire       d1_ovl_stat  = issue_s1 && d1_int_en && !d1_is_fp && !d1_is_sys && !d1_has_exc && !d1_slow_int;

  wire next_ex_valid         = if2_slot1_is_older_i ? issue_s1 : issue_s0;
  wire next_ex_has_ma        = next_ma_en_l0 || next_ma_en_l1;
  wire next_ex_is_serial_ma  = (next_ma_en_l0 && d0_amo_cbo) || (next_ma_en_l1 && d1_amo_cbo);
  wire next_ex_is_csr        = next_ex_valid && (if2_slot1_is_older_i ? d1_is_csr : d0_is_csr);
  wire next_ex_sys_or_id_exc = next_ex_valid && (if2_slot1_is_older_i ? (d1_is_sys || d1_has_exc) : (d0_is_sys || d0_has_exc));
  wire next_ex_waits_ma        = next_ex_valid && (if2_slot1_is_older_i ? (!d1_ma_only && !d1_ovl_stat) : (!d0_ma_only && !d0_ovl_stat));
  wire next_ex_br_or_jal_imm1  = next_ex_valid && (if2_slot1_is_older_i ? d1_br_or_jal_imm1 : d0_br_or_jal_imm1);
  wire next_ex_is_jalr         = next_ex_valid && (if2_slot1_is_older_i ? d1_is_jalr : d0_is_jalr);

  reg [4:0] issue_seq_q;
  wire [4:0] seq_p1 = issue_seq_q + 5'd1;
  wire [4:0] seq_p2 = issue_seq_q + 5'd2;
  wire       fire_s0 = !flush_i && !stall_i && issue_s0;
  wire       fire_s1 = !flush_i && !stall_i && issue_s1;

  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      ex_l0_valid_o        <= 1'b0;
      ex_l0_pc_o           <= {XLEN{1'b0}};
      ex_l0_inst_o         <= 32'h00000013;
      ex_l0_fetch_fault_o  <= 1'b0;
      ex_l0_acc_fault_o    <= 1'b0;
      ex_l0_illegal_o      <= 1'b0;
      ex_l0_is_fp_mem_o    <= 1'b0;
      ex_l0_rd_o           <= 5'd0;
      ex_l0_src1_o         <= {XLEN{1'b0}};
      ex_l0_src2_o         <= {XLEN{1'b0}};
      ex_l0_imm_o          <= {XLEN{1'b0}};
      ex_l0_alu_op_o       <= 5'd0;
      ex_l0_mem_op_o       <= 8'd0;
      ex_l0_sys_op_o       <= `SYS_NONE;
      ex_l0_priv_op_o      <= `PRIV_NONE;
      ex_l0_csr_addr_o     <= 12'd0;
      ex_l0_csr_is_imm_o   <= 1'b0;
      ex_l0_br_type_o      <= `BR_NONE;
      ex_l0_jump_type_o    <= `JUMP_NONE;
      ex_l0_is_word_o      <= 1'b0;
      ex_l0_use_imm_o      <= 1'b0;
      ex_l0_use_pc_o       <= 1'b0;
      ex_l0_fpr_src1_o     <= {XLEN{1'b0}};
      ex_l0_fpr_src2_o     <= {XLEN{1'b0}};
      ex_l0_fpr_src3_o     <= {XLEN{1'b0}};
      ex_l0_fp_uses_rm_o   <= 1'b0;

      ex_l1_valid_o        <= 1'b0;
      ex_l1_pc_o           <= {XLEN{1'b0}};
      ex_l1_inst_o         <= 32'h00000013;
      ex_l1_fetch_fault_o  <= 1'b0;
      ex_l1_acc_fault_o    <= 1'b0;
      ex_l1_illegal_o      <= 1'b0;
      ex_l1_is_fp_mem_o    <= 1'b0;
      ex_l1_rd_o           <= 5'd0;
      ex_l1_src1_o         <= {XLEN{1'b0}};
      ex_l1_src2_o         <= {XLEN{1'b0}};
      ex_l1_imm_o          <= {XLEN{1'b0}};
      ex_l1_alu_op_o       <= 5'd0;
      ex_l1_mem_op_o       <= 8'd0;
      ex_l1_sys_op_o       <= `SYS_NONE;
      ex_l1_priv_op_o      <= `PRIV_NONE;
      ex_l1_csr_addr_o     <= 12'd0;
      ex_l1_csr_is_imm_o   <= 1'b0;
      ex_l1_br_type_o      <= `BR_NONE;
      ex_l1_jump_type_o    <= `JUMP_NONE;
      ex_l1_is_word_o      <= 1'b0;
      ex_l1_fp_uses_rm_o   <= 1'b0;

      ex_slot1_is_older_o  <= 1'b0;
      ex_s1_older_s1_lo_o  <= 1'b0;
      ex_s1_older_s1_hi_o  <= 1'b0;
      ex_s1_older_s2_lo_o  <= 1'b0;
      ex_s1_older_s2_hi_o  <= 1'b0;
      ex_int_en_l0_o       <= 1'b0;
      ex_int_en_l1_o       <= 1'b0;
      ex_ma_en_l0_o        <= 1'b0;
      ex_ma_en_l1_o        <= 1'b0;
      ex_l0_is_fp_o        <= 1'b0;
      ex_l0_is_sys_o       <= 1'b0;
      ex_l1_is_fp_o        <= 1'b0;
      ex_l1_is_sys_o       <= 1'b0;
      ex_l0_uses_gpr_rs2_o <= 1'b0;
      ex_l0_writes_gpr_o   <= 1'b0;
      ex_l0_rs1_o          <= 5'd0;
      ex_l0_rs2_o          <= 5'd0;
      ex_l1_rs1_o          <= 5'd0;
      ex_l1_rs2_o          <= 5'd0;
      ex_fpr_rs1_o         <= 5'd0;
      ex_fpr_rs2_o         <= 5'd0;
      ex_fpr_rs3_o         <= 5'd0;

      ex_fwd_sel_l0_rs1_o  <= FWD_NONE;
      ex_fwd_sel_l0_rs2_o  <= FWD_NONE;
      ex_fwd_sel_l1_rs1_o  <= FWD_NONE;
      ex_fwd_sel_l1_rs2_o  <= FWD_NONE;
      ex_fwd_sel_fpr_rs1_o <= FWD_NONE;
      ex_fwd_sel_fpr_rs2_o <= FWD_NONE;
      ex_fwd_sel_fpr_rs3_o <= FWD_NONE;
      ex_l0_seq_o          <= 5'd0;
      ex_l1_seq_o          <= 5'd0;
      issue_seq_q          <= 5'd0;
      ex_l0_lu_gpr_q       <= 1'b0;
      ex_l1_lu_gpr_q       <= 1'b0;
      ex_l0_lu_fpr_q       <= 1'b0;
      ex_l1_lu_fpr_q       <= 1'b0;
      ex_valid_o           <= 1'b0;
      ex_has_ma_o          <= 1'b0;
      ex_is_serial_ma_o    <= 1'b0;
      ex_is_csr_o          <= 1'b0;
      ex_sys_or_id_exc_o   <= 1'b0;
      ex_waits_ma_o        <= 1'b0;
      ex_br_or_jal_imm1_o  <= 1'b0;
      ex_is_jalr_o         <= 1'b0;
    end else begin
      ex_l0_lu_gpr_q      <= !flush_i && (stall_i ? ex_l0_lu_gpr_q      : next_l0_lu_gpr);
      ex_l1_lu_gpr_q      <= !flush_i && (stall_i ? ex_l1_lu_gpr_q      : next_l1_lu_gpr);
      ex_l0_lu_fpr_q      <= !flush_i && (stall_i ? ex_l0_lu_fpr_q      : next_l0_lu_fpr);
      ex_l1_lu_fpr_q      <= !flush_i && (stall_i ? ex_l1_lu_fpr_q      : next_l1_lu_fpr);
      ex_valid_o          <= !flush_i && (stall_i ? ex_valid_o          : next_ex_valid);
      ex_has_ma_o         <= !flush_i && (stall_i ? ex_has_ma_o         : next_ex_has_ma);
      ex_is_serial_ma_o   <= !flush_i && (stall_i ? ex_is_serial_ma_o   : next_ex_is_serial_ma);
      ex_is_csr_o         <= !flush_i && (stall_i ? ex_is_csr_o         : next_ex_is_csr);
      ex_sys_or_id_exc_o  <= !flush_i && (stall_i ? ex_sys_or_id_exc_o  : next_ex_sys_or_id_exc);
      ex_waits_ma_o       <= !flush_i && (stall_i ? ex_waits_ma_o       : next_ex_waits_ma);
      ex_br_or_jal_imm1_o <= !flush_i && (stall_i ? ex_br_or_jal_imm1_o : next_ex_br_or_jal_imm1);
      ex_is_jalr_o        <= !flush_i && (stall_i ? ex_is_jalr_o        : next_ex_is_jalr);
      if (fire_s0 && fire_s1) begin
        issue_seq_q <= seq_p2;
      end else if (fire_s0 || fire_s1) begin
        issue_seq_q <= seq_p1;
      end
      ex_l0_valid_o  <= !flush_i && (stall_i ? ex_l0_valid_o  : issue_s0);
      ex_l1_valid_o  <= !flush_i && (stall_i ? ex_l1_valid_o  : issue_s1);
      ex_int_en_l0_o <= !flush_i && (stall_i ? ex_int_en_l0_o : next_int_en_l0);
      ex_int_en_l1_o <= !flush_i && (stall_i ? ex_int_en_l1_o : next_int_en_l1);
      ex_ma_en_l0_o  <= !flush_i && (stall_i ? ex_ma_en_l0_o  : next_ma_en_l0);
      ex_ma_en_l1_o  <= !flush_i && (stall_i ? ex_ma_en_l1_o  : next_ma_en_l1);

      if (stall_n_i) begin
        ex_slot1_is_older_o  <= if2_slot1_is_older_i;
        ex_s1_older_s1_lo_o  <= if2_slot1_is_older_i;
        ex_s1_older_s1_hi_o  <= if2_slot1_is_older_i;
        ex_s1_older_s2_lo_o  <= if2_slot1_is_older_i;
        ex_s1_older_s2_hi_o  <= if2_slot1_is_older_i;

        // Straight-through Lane 0
        ex_l0_pc_o           <= if2_pc0_i;
        ex_l0_inst_o         <= if2_inst0_i;
        ex_l0_fetch_fault_o  <= if2_fault0_i;
        ex_l0_acc_fault_o    <= if2_acc_fault0_i;
        ex_l0_illegal_o      <= d0_illegal;
        ex_l0_is_fp_mem_o    <= d0_is_fp_mem;
        ex_l0_rd_o           <= (!d0_has_exc && d0_writes_rd) ? if2_inst0_i[11:7] : 5'd0;
        ex_l0_rs1_o          <= d0_eff_rs1;
        ex_l0_rs2_o          <= d0_eff_rs2;
        ex_l0_src1_o         <= d0_is_auipc ? if2_pc0_i : l0_rs1_wb_mux;
        ex_l0_src2_o         <= d0_src2_imm ? d0_imm    : l0_rs2_wb_mux;
        ex_l0_fpr_src1_o     <= l0_fpr_src1_mux;
        ex_l0_fpr_src2_o     <= l0_fpr_src2_mux;
        ex_l0_fpr_src3_o     <= l0_fpr_src3_mux;
        ex_l0_fp_uses_rm_o   <= d0_fp_rm;
        ex_l0_imm_o          <= d0_imm;
        ex_l0_alu_op_o       <= d0_alu_op;
        ex_l0_mem_op_o       <= d0_mem_op;
        ex_l0_sys_op_o       <= d0_sys_op;
        ex_l0_priv_op_o      <= d0_priv_op;
        ex_l0_csr_addr_o     <= d0_csr_addr;
        ex_l0_csr_is_imm_o   <= d0_csr_imm;
        ex_l0_br_type_o      <= d0_br_type;
        ex_l0_jump_type_o    <= d0_jump_type;
        ex_l0_is_word_o      <= d0_is_word;
        ex_l0_use_imm_o      <= d0_use_imm;
        ex_l0_use_pc_o       <= d0_use_pc;
        ex_l0_is_fp_o        <= d0_is_fp;
        ex_l0_is_sys_o       <= d0_is_sys;
        ex_l0_uses_gpr_rs2_o <= d0_uses_rs2;
        ex_l0_writes_gpr_o   <= d0_writes_gpr;

        // Straight-through Lane 1
        ex_l1_pc_o           <= if2_pc1_i;
        ex_l1_inst_o         <= if2_inst1_i;
        ex_l1_fetch_fault_o  <= if2_fault1_i;
        ex_l1_acc_fault_o    <= if2_acc_fault1_i;
        ex_l1_illegal_o      <= d1_illegal;
        ex_l1_is_fp_mem_o    <= d1_is_fp_mem;
        ex_l1_rd_o           <= (!d1_has_exc && d1_writes_rd) ? if2_inst1_i[11:7] : 5'd0;
        ex_l1_rs1_o          <= d1_eff_rs1;
        ex_l1_rs2_o          <= d1_eff_rs2;
        ex_l1_src1_o         <= d1_is_auipc ? if2_pc1_i : l1_rs1_wb_mux;
        ex_l1_src2_o         <= d1_src2_imm ? d1_imm    : l1_rs2_wb_mux;
        ex_l1_fp_uses_rm_o   <= d1_fp_rm;
        ex_l1_imm_o          <= d1_imm;
        ex_l1_alu_op_o       <= d1_alu_op;
        ex_l1_mem_op_o       <= d1_mem_op;
        ex_l1_sys_op_o       <= d1_sys_op;
        ex_l1_priv_op_o      <= d1_priv_op;
        ex_l1_csr_addr_o     <= d1_csr_addr;
        ex_l1_csr_is_imm_o   <= d1_csr_imm;
        ex_l1_br_type_o      <= d1_br_type;
        ex_l1_jump_type_o    <= d1_jump_type;
        ex_l1_is_word_o      <= d1_is_word;
        ex_l1_is_fp_o        <= d1_is_fp;
        ex_l1_is_sys_o       <= d1_is_sys;

        // Pre-decoded EX Forwarding Selects
        ex_fwd_sel_l0_rs1_o  <= sel_l0_rs1_comb;
        ex_fwd_sel_l0_rs2_o  <= sel_l0_rs2_comb;
        ex_fwd_sel_l1_rs1_o  <= sel_l1_rs1_comb;
        ex_fwd_sel_l1_rs2_o  <= sel_l1_rs2_comb;
        ex_fwd_sel_fpr_rs1_o <= sel_fpr_rs1_comb;
        ex_fwd_sel_fpr_rs2_o <= sel_fpr_rs2_comb;
        ex_fwd_sel_fpr_rs3_o <= sel_fpr_rs3_comb;
        ex_fpr_rs1_o         <= fpr_rs1_idx;
        ex_fpr_rs2_o         <= fpr_rs2_idx;
        ex_fpr_rs3_o         <= fpr_rs3_idx;
        ex_l0_seq_o          <= (issue_s0 && issue_s1 && if2_slot1_is_older_i) ? seq_p1 : issue_seq_q;
        ex_l1_seq_o          <= (issue_s0 && issue_s1 && !if2_slot1_is_older_i) ? seq_p1 : issue_seq_q;
      end
    end
  end

`ifndef SYNTHESIS
  wire ref_lu_fpr1_en = older_valid && (if2_slot1_is_older_i ? if2_s1_ufpr1_i : if2_s0_ufpr1_i);
  wire ref_lu_fpr2_en = older_valid && (if2_slot1_is_older_i ? if2_s1_ufpr2_i : if2_s0_ufpr2_i);
  wire ref_lu_fpr3_en = older_valid && (if2_slot1_is_older_i ? (if2_s1_is_fma_i && !if2_fault1_i && !if2_acc_fault1_i)
                                                             : (if2_s0_is_fma_i && !if2_fault0_i && !if2_acc_fault0_i));
  wire ref_s0_r1_ns = lu_s0_r1_en && ((ex_l0_lu_gpr_q && (ex_l0_rd_o == raw_rs1_0)) || (ex_l1_lu_gpr_q && (ex_l1_rd_o == raw_rs1_0)) || (ma_s0_has_gpr_rd_i && (ma_s0_rd_i == raw_rs1_0)) || (ma_s1_has_gpr_rd_i && (ma_s1_rd_i == raw_rs1_0)) || (ma_s2a_has_gpr_rd_i && (ma_s2a_rd_i == raw_rs1_0)));
  wire ref_s0_r2_ns = lu_s0_r2_en && ((ex_l0_lu_gpr_q && (ex_l0_rd_o == raw_rs2_0)) || (ex_l1_lu_gpr_q && (ex_l1_rd_o == raw_rs2_0)) || (ma_s0_has_gpr_rd_i && (ma_s0_rd_i == raw_rs2_0)) || (ma_s1_has_gpr_rd_i && (ma_s1_rd_i == raw_rs2_0)) || (ma_s2a_has_gpr_rd_i && (ma_s2a_rd_i == raw_rs2_0)));
  wire ref_s1_r1_ns = lu_s1_r1_en && ((ex_l0_lu_gpr_q && (ex_l0_rd_o == raw_rs1_1)) || (ex_l1_lu_gpr_q && (ex_l1_rd_o == raw_rs1_1)) || (ma_s0_has_gpr_rd_i && (ma_s0_rd_i == raw_rs1_1)) || (ma_s1_has_gpr_rd_i && (ma_s1_rd_i == raw_rs1_1)) || (ma_s2a_has_gpr_rd_i && (ma_s2a_rd_i == raw_rs1_1)));
  wire ref_s1_r2_ns = lu_s1_r2_en && ((ex_l0_lu_gpr_q && (ex_l0_rd_o == raw_rs2_1)) || (ex_l1_lu_gpr_q && (ex_l1_rd_o == raw_rs2_1)) || (ma_s0_has_gpr_rd_i && (ma_s0_rd_i == raw_rs2_1)) || (ma_s1_has_gpr_rd_i && (ma_s1_rd_i == raw_rs2_1)) || (ma_s2a_has_gpr_rd_i && (ma_s2a_rd_i == raw_rs2_1)));
  wire ref_f1_ns    = ref_lu_fpr1_en && ((ex_l0_lu_fpr_q && (ex_l0_rd_o == fpr_rs1_idx)) || (ex_l1_lu_fpr_q && (ex_l1_rd_o == fpr_rs1_idx)) || (ma_s0_is_fp_i && (ma_s0_rd_i == fpr_rs1_idx)) || (ma_s1_is_fp_i && (ma_s1_rd_i == fpr_rs1_idx)) || (ma_s2a_is_fp_i && (ma_s2a_rd_i == fpr_rs1_idx)));
  wire ref_f2_ns    = ref_lu_fpr2_en && ((ex_l0_lu_fpr_q && (ex_l0_rd_o == fpr_rs2_idx)) || (ex_l1_lu_fpr_q && (ex_l1_rd_o == fpr_rs2_idx)) || (ma_s0_is_fp_i && (ma_s0_rd_i == fpr_rs2_idx)) || (ma_s1_is_fp_i && (ma_s1_rd_i == fpr_rs2_idx)) || (ma_s2a_is_fp_i && (ma_s2a_rd_i == fpr_rs2_idx)));
  wire ref_f3_ns    = ref_lu_fpr3_en && ((ex_l0_lu_fpr_q && (ex_l0_rd_o == fpr_rs3_idx)) || (ex_l1_lu_fpr_q && (ex_l1_rd_o == fpr_rs3_idx)) || (ma_s0_is_fp_i && (ma_s0_rd_i == fpr_rs3_idx)) || (ma_s1_is_fp_i && (ma_s1_rd_i == fpr_rs3_idx)) || (ma_s2a_is_fp_i && (ma_s2a_rd_i == fpr_rs3_idx)));
  wire ref_s0_r1_2b = lu_s0_r1_en && ma_s2b_has_gpr_rd_i && (ma_s2b_rd_i == raw_rs1_0);
  wire ref_s0_r2_2b = lu_s0_r2_en && ma_s2b_has_gpr_rd_i && (ma_s2b_rd_i == raw_rs2_0);
  wire ref_s1_r1_2b = lu_s1_r1_en && ma_s2b_has_gpr_rd_i && (ma_s2b_rd_i == raw_rs1_1);
  wire ref_s1_r2_2b = lu_s1_r2_en && ma_s2b_has_gpr_rd_i && (ma_s2b_rd_i == raw_rs2_1);
  wire ref_f1_2b    = ref_lu_fpr1_en && ma_s2b_is_fp_i && (ma_s2b_rd_i == fpr_rs1_idx);
  wire ref_f2_2b    = ref_lu_fpr2_en && ma_s2b_is_fp_i && (ma_s2b_rd_i == fpr_rs2_idx);
  wire ref_f3_2b    = ref_lu_fpr3_en && ma_s2b_is_fp_i && (ma_s2b_rd_i == fpr_rs3_idx);
  wire ref_14_stall = (ref_s0_r1_ns || ref_s0_r2_ns || ref_s1_r1_ns || ref_s1_r2_ns || ref_f1_ns || ref_f2_ns || ref_f3_ns) ||
                      ((ref_s0_r1_2b || ref_s0_r2_2b || ref_s1_r1_2b || ref_s1_r2_2b || ref_f1_2b || ref_f2_2b || ref_f3_2b) && !ma_s2b_resp_ok_i);

  wire orig_lu_nos2b = (issue_s0 && !if2_fault0_i && !if2_acc_fault0_i && (l0_rs1_lu_nos2b || l0_rs2_lu_nos2b)) ||
                       (issue_s1 && !if2_fault1_i && !if2_acc_fault1_i && (l1_rs1_lu_nos2b || l1_rs2_lu_nos2b)) ||
                       (older_valid && (fpr1_lu_nos2b || fpr2_lu_nos2b || fpr3_lu_nos2b));
  wire orig_lu_s2b   = (issue_s0 && !if2_fault0_i && !if2_acc_fault0_i && (l0_rs1_hit_s2b || l0_rs2_hit_s2b)) ||
                       (issue_s1 && !if2_fault1_i && !if2_acc_fault1_i && (l1_rs1_hit_s2b || l1_rs2_hit_s2b)) ||
                       (older_valid && ((uses_fpr1 && fpr1_hit_s2b) || (uses_fpr2 && fpr2_hit_s2b) || (uses_fpr3 && fpr3_hit_s2b)));
  wire orig_lu_stall = orig_lu_nos2b || (orig_lu_s2b && !ma_s2b_resp_ok_i);

  wire [6:0] chk_op0 = if2_inst0_i[6:0], chk_op1 = if2_inst1_i[6:0];
  wire [2:0] chk_f3_0 = if2_inst0_i[14:12], chk_f3_1 = if2_inst1_i[14:12];
  wire [4:0] chk_f5_0 = if2_inst0_i[31:27], chk_f5_1 = if2_inst1_i[31:27];
  wire chk_no_flt0 = !if2_fault0_i && !if2_acc_fault0_i;
  wire chk_no_flt1 = !if2_fault1_i && !if2_acc_fault1_i;
  wire chk_old_ug1_0 = chk_no_flt0 && (raw_rs1_0 != 5'd0) && !((chk_op0 == 7'b0110111) || (chk_op0 == 7'b0010111) || (chk_op0 == 7'b1101111) || ((chk_op0 == 7'b0001111) && (chk_f3_0 != 3'b010)) || ((chk_op0[6:4] == 3'b100) && (chk_op0[1:0] == 2'b11)) || ((chk_op0 == 7'b1110011) && ((chk_f3_0 == 3'b000) || chk_f3_0[2])));
  wire chk_old_ug2_0 = chk_no_flt0 && (raw_rs2_0 != 5'd0) && !((chk_op0 == 7'b0110111) || (chk_op0 == 7'b0010111) || (chk_op0 == 7'b1101111) || (chk_op0 == 7'b1100111) || (chk_op0 == 7'b0000011) || (chk_op0 == 7'b0000111) || (chk_op0 == 7'b0010011) || (chk_op0 == 7'b0011011) || (chk_op0 == 7'b1110011) || (chk_op0 == 7'b0001111) || ((chk_op0[6:4] == 3'b100) && (chk_op0[1:0] == 2'b11)) || ((chk_op0 == 7'b0101111) && (chk_f5_0 == 5'b00010)));
  wire chk_old_ug1_1 = chk_no_flt1 && (raw_rs1_1 != 5'd0) && !((chk_op1 == 7'b0110111) || (chk_op1 == 7'b0010111) || (chk_op1 == 7'b1101111) || ((chk_op1 == 7'b0001111) && (chk_f3_1 != 3'b010)) || ((chk_op1[6:4] == 3'b100) && (chk_op1[1:0] == 2'b11)) || ((chk_op1 == 7'b1110011) && ((chk_f3_1 == 3'b000) || chk_f3_1[2])));
  wire chk_old_ug2_1 = chk_no_flt1 && (raw_rs2_1 != 5'd0) && !((chk_op1 == 7'b0110111) || (chk_op1 == 7'b0010111) || (chk_op1 == 7'b1101111) || (chk_op1 == 7'b1100111) || (chk_op1 == 7'b0000011) || (chk_op1 == 7'b0000111) || (chk_op1 == 7'b0010011) || (chk_op1 == 7'b0011011) || (chk_op1 == 7'b1110011) || (chk_op1 == 7'b0001111) || ((chk_op1[6:4] == 3'b100) && (chk_op1[1:0] == 2'b11)) || ((chk_op1 == 7'b0101111) && (chk_f5_1 == 5'b00010)));
  wire chk_old_s0_r1_ns = (lu_en_s0 && chk_old_ug1_0) && ((ex_l0_lu_gpr_q && (ex_l0_rd_o == raw_rs1_0)) || (ex_l1_lu_gpr_q && (ex_l1_rd_o == raw_rs1_0)) || (ma_s0_has_gpr_rd_i && (ma_s0_rd_i == raw_rs1_0)) || (ma_s1_has_gpr_rd_i && (ma_s1_rd_i == raw_rs1_0)) || (ma_s2a_has_gpr_rd_i && (ma_s2a_rd_i == raw_rs1_0)));
  wire chk_old_s0_r2_ns = (lu_en_s0 && chk_old_ug2_0) && ((ex_l0_lu_gpr_q && (ex_l0_rd_o == raw_rs2_0)) || (ex_l1_lu_gpr_q && (ex_l1_rd_o == raw_rs2_0)) || (ma_s0_has_gpr_rd_i && (ma_s0_rd_i == raw_rs2_0)) || (ma_s1_has_gpr_rd_i && (ma_s1_rd_i == raw_rs2_0)) || (ma_s2a_has_gpr_rd_i && (ma_s2a_rd_i == raw_rs2_0)));
  wire chk_old_s1_r1_ns = (lu_en_s1 && chk_old_ug1_1) && ((ex_l0_lu_gpr_q && (ex_l0_rd_o == raw_rs1_1)) || (ex_l1_lu_gpr_q && (ex_l1_rd_o == raw_rs1_1)) || (ma_s0_has_gpr_rd_i && (ma_s0_rd_i == raw_rs1_1)) || (ma_s1_has_gpr_rd_i && (ma_s1_rd_i == raw_rs1_1)) || (ma_s2a_has_gpr_rd_i && (ma_s2a_rd_i == raw_rs1_1)));
  wire chk_old_s1_r2_ns = (lu_en_s1 && chk_old_ug2_1) && ((ex_l0_lu_gpr_q && (ex_l0_rd_o == raw_rs2_1)) || (ex_l1_lu_gpr_q && (ex_l1_rd_o == raw_rs2_1)) || (ma_s0_has_gpr_rd_i && (ma_s0_rd_i == raw_rs2_1)) || (ma_s1_has_gpr_rd_i && (ma_s1_rd_i == raw_rs2_1)) || (ma_s2a_has_gpr_rd_i && (ma_s2a_rd_i == raw_rs2_1)));
  wire chk_old_s0_r1_2b = (lu_en_s0 && chk_old_ug1_0) && ma_s2b_has_gpr_rd_i && (ma_s2b_rd_i == raw_rs1_0);
  wire chk_old_s0_r2_2b = (lu_en_s0 && chk_old_ug2_0) && ma_s2b_has_gpr_rd_i && (ma_s2b_rd_i == raw_rs2_0);
  wire chk_old_s1_r1_2b = (lu_en_s1 && chk_old_ug1_1) && ma_s2b_has_gpr_rd_i && (ma_s2b_rd_i == raw_rs1_1);
  wire chk_old_s1_r2_2b = (lu_en_s1 && chk_old_ug2_1) && ma_s2b_has_gpr_rd_i && (ma_s2b_rd_i == raw_rs2_1);
  wire old_ugpr_stall = (chk_old_s0_r1_ns || chk_old_s0_r2_ns || chk_old_s1_r1_ns || chk_old_s1_r2_ns || ref_f1_ns || ref_f2_ns || ref_f3_ns) ||
                        ((chk_old_s0_r1_2b || chk_old_s0_r2_2b || chk_old_s1_r1_2b || chk_old_s1_r2_2b || ref_f1_2b || ref_f2_2b || ref_f3_2b) && !ma_s2b_resp_ok_i);

  reg [63:0] eq_lu_checks_q;
  reg [63:0] eq_lu_extra_q;
  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      eq_lu_checks_q <= 64'd0;
      eq_lu_extra_q  <= 64'd0;
    end else begin
      if ((if2_s0_ugpr1_i && if2_s0_ufpr1_i) || (if2_s0_ugpr2_i && if2_s0_ufpr2_i) ||
          (if2_s1_ugpr1_i && if2_s1_ufpr1_i) || (if2_s1_ugpr2_i && if2_s1_ufpr2_i)) begin
        $fatal(1, "stage_id: source ugpr and ufpr both asserted");
      end
      if ((ex_l0_lu_gpr_q && ex_l0_lu_fpr_q) || (ex_l1_lu_gpr_q && ex_l1_lu_fpr_q) ||
          (ma_s0_has_gpr_rd_i && ma_s0_is_fp_i) || (ma_s1_has_gpr_rd_i && ma_s1_is_fp_i) ||
          (ma_s2a_has_gpr_rd_i && ma_s2a_is_fp_i) || (ma_s2b_has_gpr_rd_i && ma_s2b_is_fp_i)) begin
        $fatal(1, "stage_id: producer gpr and fpr load both asserted");
      end
      if (!flush_i && !stall_i) begin
        eq_lu_checks_q <= eq_lu_checks_q + 64'd1;
        if ((|wait_entry) && !ref_14_stall) begin
          $fatal(1, "stage_id: wait_entry asserted where ref_14_stall was 0");
        end
        if (orig_lu_stall && !(|wait_entry)) begin
          $display("ERROR [stage_id]: missed load-use wait_entry (orig=1 wait_entry=0)");
          $fatal(1, "stage_id load-use wait_entry equivalence failed");
        end
        if ((|wait_entry) && !old_ugpr_stall) begin
          $fatal(1, "stage_id: wait_entry asserted where old ugpr stall was 0");
        end
        if ((|wait_entry) && !orig_lu_stall) begin
          eq_lu_extra_q <= eq_lu_extra_q + 64'd1;
        end
      end
    end
  end
  final begin
    if (eq_lu_checks_q != 64'd0) begin
      $display("EQ_MON [lu_stall]: checks=%0d extra=%0d", eq_lu_checks_q, eq_lu_extra_q);
    end
  end
`endif

endmodule
