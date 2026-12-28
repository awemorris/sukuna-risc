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
  input  wire             fwd_wb_l0_hold_i,
  input  wire [4:0]       fwd_wb_l0_rd_i,
  input  wire [XLEN-1:0]  fwd_wb_l0_data_i,
  input  wire             fwd_wb_l1_val_i,
  input  wire [4:0]       fwd_wb_l1_rd_i,
  input  wire [XLEN-1:0]  fwd_wb_l1_data_i,
  input  wire             ex_wb_slot1_older_i,

  // In-flight MA1 / MA2 / ALN destination specifiers from MA-EU
  input  wire             ma_s1_valid_i,
  input  wire [4:0]       ma_s1_rd_i,
  input  wire             ma_s1_is_fp_i,
  input  wire             ma_s1_has_gpr_rd_i,
  input  wire             ma_s2_valid_i,
  input  wire [4:0]       ma_s2_rd_i,
  input  wire             ma_s2_is_fp_i,
  input  wire             ma_s2_has_gpr_rd_i,
  input  wire             ma_al_valid_i,
  input  wire [4:0]       ma_al_rd_i,
  input  wire             ma_al_is_fp_i,
  input  wire             ma_al_has_gpr_rd_i,

  // FP registers with an FPU result on the way, and the result of this cycle
  // that writes an FP register
  input  wire [31:0]      fpr_pend_i,
  input  wire             fp_m_i,
  input  wire [4:0]       fp_m_rd_i,
  // FPU waits {rd, rs3, rs2, rs1} of the instructions that enter EX next, and
  // whether one of them or one in EX is an FP load
  output wire [3:0]       id_fp_wait_o,
  output wire             id_fp_load_o,
  output wire             ex_fp_load_o,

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
  output reg  [XLEN-1:0]  ex_m_pc4_o,      // PC + 4 of the main-pipe (older) instruction
  (* dont_touch = "true" *) output reg [3:0] ex_s1_older_s1_o,
  (* dont_touch = "true" *) output reg [3:0] ex_s1_older_s2_o,
  output reg              ex_int_en_l0_o,
  output reg              ex_int_en_l1_o,
  output reg              ex_ma_en_l0_o,
  (* dont_touch = "true" *) output reg [3:0] ex_ma_en_l0_base_o,
  (* dont_touch = "true" *) output reg [3:0] ex_ma_en_l0_wdata_o,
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

  // Pre-decoded pipe-keyed forwarding selects to EX MUXes (replicated per 16-bit slice)
  (* dont_touch = "true" *) output reg [7:0] ex_fwd_sel_m_rs1_a_o,
  (* dont_touch = "true" *) output reg [7:0] ex_fwd_sel_m_rs2_a_o,
  (* dont_touch = "true" *) output reg [7:0] ex_fwd_sel_m_rs1_br_o,
  (* dont_touch = "true" *) output reg [7:0] ex_fwd_sel_m_rs2_br_o,
  (* dont_touch = "true" *) output reg [7:0] ex_fwd_sel_m_rs1_b_o,
  (* dont_touch = "true" *) output reg [7:0] ex_fwd_sel_m_rs2_b_o,
  (* dont_touch = "true" *) output reg [7:0] ex_fwd_sel_m_rs1_mul_o,
  (* dont_touch = "true" *) output reg [1:0] ex_fwd_sel_m_rs1_sh_o,
  (* dont_touch = "true" *) output reg [3:0] ex_fwd_sel_m_rs2_sh_o,
  (* dont_touch = "true" *) output reg [7:0] ex_fwd_sel_ma_rs1_o,
  (* dont_touch = "true" *) output reg [7:0] ex_fwd_sel_ma_rs2_o,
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
  output reg              ex_is_jalr_o,
  output reg              ex_m_is_jalr_raw_o,
  (* dont_touch = "true" *) output reg ex_is_jump_o,
  (* dont_touch = "true" *) output reg ex_is_jump_lo_o,
  (* dont_touch = "true" *) output reg ex_is_jump_hi_o,
  output reg              ex_ext_wb_stat_o,
  output reg              ex_addsub_lo_stat_o,
  output reg              ex_addsub_hi_stat_o,
  output reg              ex_addw_hi_stat_o,
  output reg              ex_fp_int_o,        // main-pipe FP operation that writes a GPR
  output reg              ex_fflags_csr_o,    // main-pipe CSR instruction on fflags or fcsr
  output reg              ex_instret_csr_o    // main-pipe CSR instruction on minstret or instret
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
  // The FP operation in EX that writes an FP register, decided in ID from the
  // opcode (one that traps in ID counts too, and is flushed)
  reg  ex_fp_f_q;
  wire ex_int_is_fpr = ex_fp_f_q;

  wire [4:0] raw_rs1_0 = if2_inst0_i[19:15];
  wire [4:0] raw_rs2_0 = if2_inst0_i[24:20];
  wire [4:0] raw_rs1_1 = if2_inst1_i[19:15];
  wire [4:0] raw_rs2_1 = if2_inst1_i[24:20];

  // The destinations are compared with the raw register numbers, and whether
  // the instruction reads the register comes from the flags decoded when the
  // L1I line was filled. A destination that matters is never x0. Only an
  // instruction with a fetch fault, which never uses its operands, can select
  // differently from a compare with the decoded numbers
  wire lu_l0_rs1_hit_int = ex_int_is_gpr && (ex_m_rd == raw_rs1_0);
  wire lu_l0_rs2_hit_int = ex_int_is_gpr && (ex_m_rd == raw_rs2_0);
  wire lu_l1_rs1_hit_int = ex_int_is_gpr && (ex_m_rd == raw_rs1_1);
  wire lu_l1_rs2_hit_int = ex_int_is_gpr && (ex_m_rd == raw_rs2_1);
  wire al_gpr_rd_nz      = ma_al_has_gpr_rd_i && (ma_al_rd_i != 5'd0);

  wire [6:0] wait_entry;

  // Slot 0 RS1
  wire l0_rs1_hit_int    = lu_l0_rs1_hit_int && if2_s0_ugpr1_i;
  wire l0_rs1_hit_al     = al_gpr_rd_nz && (ma_al_rd_i == raw_rs1_0) && if2_s0_ugpr1_i;
  wire l0_rs1_wb_l0_pre  = fwd_wb_l0_val_i && (fwd_wb_l0_rd_i != 5'd0) && (fwd_wb_l0_rd_i == raw_rs1_0);
  wire l0_rs1_wb_l1      = fwd_wb_l1_val_i && (fwd_wb_l1_rd_i != 5'd0) && (fwd_wb_l1_rd_i == raw_rs1_0);
  wire [1:0] sel_l0_rs1_comb = l0_rs1_hit_int ? FWD_INT_WB : (wait_entry[0] || l0_rs1_hit_al) ? FWD_MA_WB : FWD_NONE;

  // Slot 0 RS2
  wire l0_rs2_hit_int    = lu_l0_rs2_hit_int && if2_s0_ugpr2_i;
  wire l0_rs2_hit_al     = al_gpr_rd_nz && (ma_al_rd_i == raw_rs2_0) && if2_s0_ugpr2_i;
  wire l0_rs2_wb_l0_pre  = fwd_wb_l0_val_i && (fwd_wb_l0_rd_i != 5'd0) && (fwd_wb_l0_rd_i == raw_rs2_0);
  wire l0_rs2_wb_l1      = fwd_wb_l1_val_i && (fwd_wb_l1_rd_i != 5'd0) && (fwd_wb_l1_rd_i == raw_rs2_0);
  wire [1:0] sel_l0_rs2_comb = l0_rs2_hit_int ? FWD_INT_WB : (wait_entry[1] || l0_rs2_hit_al) ? FWD_MA_WB : FWD_NONE;

  // Slot 1 RS1
  wire l1_rs1_hit_int    = lu_l1_rs1_hit_int && if2_s1_ugpr1_i;
  wire l1_rs1_hit_al     = al_gpr_rd_nz && (ma_al_rd_i == raw_rs1_1) && if2_s1_ugpr1_i;
  wire l1_rs1_wb_l0_pre  = fwd_wb_l0_val_i && (fwd_wb_l0_rd_i != 5'd0) && (fwd_wb_l0_rd_i == raw_rs1_1);
  wire l1_rs1_wb_l1      = fwd_wb_l1_val_i && (fwd_wb_l1_rd_i != 5'd0) && (fwd_wb_l1_rd_i == raw_rs1_1);
  wire [1:0] sel_l1_rs1_comb = l1_rs1_hit_int ? FWD_INT_WB : (wait_entry[2] || l1_rs1_hit_al) ? FWD_MA_WB : FWD_NONE;

  // Slot 1 RS2
  wire l1_rs2_hit_int    = lu_l1_rs2_hit_int && if2_s1_ugpr2_i;
  wire l1_rs2_hit_al     = al_gpr_rd_nz && (ma_al_rd_i == raw_rs2_1) && if2_s1_ugpr2_i;
  wire l1_rs2_wb_l0_pre  = fwd_wb_l0_val_i && (fwd_wb_l0_rd_i != 5'd0) && (fwd_wb_l0_rd_i == raw_rs2_1);
  wire l1_rs2_wb_l1      = fwd_wb_l1_val_i && (fwd_wb_l1_rd_i != 5'd0) && (fwd_wb_l1_rd_i == raw_rs2_1);
  wire [1:0] sel_l1_rs2_comb = l1_rs2_hit_int ? FWD_INT_WB : (wait_entry[3] || l1_rs2_hit_al) ? FWD_MA_WB : FWD_NONE;

  // Per-16-bit-slice WB bypass selects feeding single-LUT6 4:1 operand muxes
  wire [XLEN-1:0] l0_src1_base = d0_is_auipc ? if2_pc0_i : {XLEN{1'b0}};
  wire [XLEN-1:0] l0_src2_base = d0_src2_imm ? d0_imm    : {XLEN{1'b0}};
  wire [XLEN-1:0] l1_src1_base = d1_is_auipc ? if2_pc1_i : {XLEN{1'b0}};
  wire [XLEN-1:0] l1_src2_base = d1_src2_imm ? d1_imm    : {XLEN{1'b0}};

  wire [3:0] l0_s1_sel1, l0_s1_sel0;
  wire [3:0] l0_s2_sel1, l0_s2_sel0;
  wire [3:0] l1_s1_sel1, l1_s1_sel0;
  wire [3:0] l1_s2_sel1, l1_s2_sel0;
  wire [XLEN-1:0] ex_l0_src1_d, ex_l0_src2_d, ex_l1_src1_d, ex_l1_src2_d;

  genvar wsl, wb_i;
  generate
    for (wsl = 0; wsl < 4; wsl = wsl + 1) begin : gen_wb_sel_slice
      (* dont_touch = "true" *) sukuna_id_wb_sel1_lut u_l0_s1_sel1 (
        .ub_i(d0_no_rs1), .h_i(fwd_wb_l0_hold_i), .m0_i(l0_rs1_wb_l0_pre), .m1_i(l0_rs1_wb_l1), .o(l0_s1_sel1[wsl])
      );
      (* dont_touch = "true" *) sukuna_id_wb_sel0_lut u_l0_s1_sel0 (
        .ub_i(d0_no_rs1), .h_i(fwd_wb_l0_hold_i), .m0_i(l0_rs1_wb_l0_pre), .m1_i(l0_rs1_wb_l1),
        .s1o_i(ex_wb_slot1_older_i), .o(l0_s1_sel0[wsl])
      );
      (* dont_touch = "true" *) sukuna_id_wb_sel1_lut u_l0_s2_sel1 (
        .ub_i(d0_no_rs2), .h_i(fwd_wb_l0_hold_i), .m0_i(l0_rs2_wb_l0_pre), .m1_i(l0_rs2_wb_l1), .o(l0_s2_sel1[wsl])
      );
      (* dont_touch = "true" *) sukuna_id_wb_sel0_lut u_l0_s2_sel0 (
        .ub_i(d0_no_rs2), .h_i(fwd_wb_l0_hold_i), .m0_i(l0_rs2_wb_l0_pre), .m1_i(l0_rs2_wb_l1),
        .s1o_i(ex_wb_slot1_older_i), .o(l0_s2_sel0[wsl])
      );
      (* dont_touch = "true" *) sukuna_id_wb_sel1_lut u_l1_s1_sel1 (
        .ub_i(d1_no_rs1), .h_i(fwd_wb_l0_hold_i), .m0_i(l1_rs1_wb_l0_pre), .m1_i(l1_rs1_wb_l1), .o(l1_s1_sel1[wsl])
      );
      (* dont_touch = "true" *) sukuna_id_wb_sel0_lut u_l1_s1_sel0 (
        .ub_i(d1_no_rs1), .h_i(fwd_wb_l0_hold_i), .m0_i(l1_rs1_wb_l0_pre), .m1_i(l1_rs1_wb_l1),
        .s1o_i(ex_wb_slot1_older_i), .o(l1_s1_sel0[wsl])
      );
      (* dont_touch = "true" *) sukuna_id_wb_sel1_lut u_l1_s2_sel1 (
        .ub_i(d1_no_rs2), .h_i(fwd_wb_l0_hold_i), .m0_i(l1_rs2_wb_l0_pre), .m1_i(l1_rs2_wb_l1), .o(l1_s2_sel1[wsl])
      );
      (* dont_touch = "true" *) sukuna_id_wb_sel0_lut u_l1_s2_sel0 (
        .ub_i(d1_no_rs2), .h_i(fwd_wb_l0_hold_i), .m0_i(l1_rs2_wb_l0_pre), .m1_i(l1_rs2_wb_l1),
        .s1o_i(ex_wb_slot1_older_i), .o(l1_s2_sel0[wsl])
      );
    end
    for (wb_i = 0; wb_i < XLEN; wb_i = wb_i + 1) begin : gen_wb_mux
      localparam integer WBS = wb_i / 16;
      (* dont_touch = "true" *) sukuna_id_mux4_lut u_l0_s1_mux (
        .s1_i(l0_s1_sel1[WBS]), .s0_i(l0_s1_sel0[WBS]),
        .d0_i(l0_src1_base[wb_i]), .d1_i(rf_rdata_l0_rs1_i[wb_i]),
        .d2_i(fwd_wb_l0_data_i[wb_i]), .d3_i(fwd_wb_l1_data_i[wb_i]),
        .o(ex_l0_src1_d[wb_i])
      );
      (* dont_touch = "true" *) sukuna_id_mux4_lut u_l0_s2_mux (
        .s1_i(l0_s2_sel1[WBS]), .s0_i(l0_s2_sel0[WBS]),
        .d0_i(l0_src2_base[wb_i]), .d1_i(rf_rdata_l0_rs2_i[wb_i]),
        .d2_i(fwd_wb_l0_data_i[wb_i]), .d3_i(fwd_wb_l1_data_i[wb_i]),
        .o(ex_l0_src2_d[wb_i])
      );
      (* dont_touch = "true" *) sukuna_id_mux4_lut u_l1_s1_mux (
        .s1_i(l1_s1_sel1[WBS]), .s0_i(l1_s1_sel0[WBS]),
        .d0_i(l1_src1_base[wb_i]), .d1_i(rf_rdata_l1_rs1_i[wb_i]),
        .d2_i(fwd_wb_l0_data_i[wb_i]), .d3_i(fwd_wb_l1_data_i[wb_i]),
        .o(ex_l1_src1_d[wb_i])
      );
      (* dont_touch = "true" *) sukuna_id_mux4_lut u_l1_s2_mux (
        .s1_i(l1_s2_sel1[WBS]), .s0_i(l1_s2_sel0[WBS]),
        .d0_i(l1_src2_base[wb_i]), .d1_i(rf_rdata_l1_rs2_i[wb_i]),
        .d2_i(fwd_wb_l0_data_i[wb_i]), .d3_i(fwd_wb_l1_data_i[wb_i]),
        .o(ex_l1_src2_d[wb_i])
      );
    end
  endgenerate

  // FPR Forwarding & Load-Use Stall (2R per slot; FMA rs3 comes from opposite slot's rs1 port)
  wire [4:0] fpr_rs1_idx = if2_slot1_is_older_i ? if2_inst1_i[19:15] : if2_inst0_i[19:15];
  wire [4:0] fpr_rs2_idx = if2_slot1_is_older_i ? if2_inst1_i[24:20] : if2_inst0_i[24:20];
  wire [4:0] fpr_rs3_idx = if2_slot1_is_older_i ? if2_inst1_i[31:27] : if2_inst0_i[31:27];
  wire [XLEN-1:0] fpr_raw_rs1 = if2_slot1_is_older_i ? fpr_rdata_s1_rs1_i : fpr_rdata_s0_rs1_i;
  wire [XLEN-1:0] fpr_raw_rs2 = if2_slot1_is_older_i ? fpr_rdata_s1_rs2_i : fpr_rdata_s0_rs2_i;
  wire [XLEN-1:0] fpr_raw_rs3 = if2_slot1_is_older_i ? fpr_rdata_s0_rs1_i : fpr_rdata_s1_rs1_i;

  (* keep = "true" *) wire fpr1_hit_int = ex_int_is_fpr && (ex_m_rd == fpr_rs1_idx);
  wire fpr1_hit_al    = ma_al_is_fp_i && (ma_al_rd_i == fpr_rs1_idx);

  (* keep = "true" *) wire fpr2_hit_int = ex_int_is_fpr && (ex_m_rd == fpr_rs2_idx);
  wire fpr2_hit_al    = ma_al_is_fp_i && (ma_al_rd_i == fpr_rs2_idx);

  (* keep = "true" *) wire fpr3_hit_int = ex_int_is_fpr && (ex_m_rd == fpr_rs3_idx);
  wire fpr3_hit_al    = ma_al_is_fp_i && (ma_al_rd_i == fpr_rs3_idx);

  // Pre-registered EX MA load-use producer flags
  reg ex_l0_lu_gpr_q, ex_l1_lu_gpr_q, ex_l0_lu_fpr_q, ex_l1_lu_fpr_q;

  // Shared GPR/FPR parallel load-use stall detection from raw IF2 FFs and producer FFs
  wire [4:0] raw_rs3_0 = if2_inst0_i[31:27];
  wire [4:0] raw_rs3_1 = if2_inst1_i[31:27];

  // Slot 0 behind an older slot 1 that can never pair (a branch, for one) is not
  // issued in this cycle: a wait of its sources would only hold the older one in EX
  wire lu_en_s0    = eff_s0_valid && (!if2_slot1_is_older_i || d1_dual_alu);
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
  wire lu_v_m1 = ma_s1_has_gpr_rd_i || ma_s1_is_fp_i;
  wire lu_v_m2 = ma_s2_has_gpr_rd_i || ma_s2_is_fp_i;

  wire [5:0] lu_k_e0 = {ex_l0_lu_fpr_q, ex_l0_rd_o};
  wire [5:0] lu_k_e1 = {ex_l1_lu_fpr_q, ex_l1_rd_o};
  wire [5:0] lu_k_m1 = {ma_s1_is_fp_i,  ma_s1_rd_i};
  wire [5:0] lu_k_m2 = {ma_s2_is_fp_i,  ma_s2_rd_i};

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
                      (lu_v_m1 && (lu_k_m1 == lu_src_s0_r1)) ||
                      (lu_v_m2 && (lu_k_m2 == lu_src_s0_r1));

  wire lu_s0_r2_raw = (lu_v_e0 && (lu_k_e0 == lu_src_s0_r2)) ||
                      (lu_v_e1 && (lu_k_e1 == lu_src_s0_r2)) ||
                      (lu_v_m1 && (lu_k_m1 == lu_src_s0_r2)) ||
                      (lu_v_m2 && (lu_k_m2 == lu_src_s0_r2));

  wire lu_s1_r1_raw = (lu_v_e0 && (lu_k_e0 == lu_src_s1_r1)) ||
                      (lu_v_e1 && (lu_k_e1 == lu_src_s1_r1)) ||
                      (lu_v_m1 && (lu_k_m1 == lu_src_s1_r1)) ||
                      (lu_v_m2 && (lu_k_m2 == lu_src_s1_r1));

  wire lu_s1_r2_raw = (lu_v_e0 && (lu_k_e0 == lu_src_s1_r2)) ||
                      (lu_v_e1 && (lu_k_e1 == lu_src_s1_r2)) ||
                      (lu_v_m1 && (lu_k_m1 == lu_src_s1_r2)) ||
                      (lu_v_m2 && (lu_k_m2 == lu_src_s1_r2));

  wire lu_s0_f3_hit = lu_s0_f3_en && (
                      (ex_l0_lu_fpr_q && (ex_l0_rd_o == raw_rs3_0)) ||
                      (ex_l1_lu_fpr_q && (ex_l1_rd_o == raw_rs3_0)) ||
                      (ma_s1_is_fp_i  && (ma_s1_rd_i == raw_rs3_0)) ||
                      (ma_s2_is_fp_i  && (ma_s2_rd_i == raw_rs3_0)));

  wire lu_s1_f3_hit = lu_s1_f3_en && (
                      (ex_l0_lu_fpr_q && (ex_l0_rd_o == raw_rs3_1)) ||
                      (ex_l1_lu_fpr_q && (ex_l1_rd_o == raw_rs3_1)) ||
                      (ma_s1_is_fp_i  && (ma_s1_rd_i == raw_rs3_1)) ||
                      (ma_s2_is_fp_i  && (ma_s2_rd_i == raw_rs3_1)));

  assign wait_entry[0] = lu_s0_r1_en && lu_s0_r1_raw && !lu_l0_rs1_hit_int;
  assign wait_entry[1] = lu_s0_r2_en && lu_s0_r2_raw && !lu_l0_rs2_hit_int;
  assign wait_entry[2] = lu_s1_r1_en && lu_s1_r1_raw && !lu_l1_rs1_hit_int;
  assign wait_entry[3] = lu_s1_r2_en && lu_s1_r2_raw && !lu_l1_rs2_hit_int;
  assign wait_entry[4] = (if2_slot1_is_older_i ? (lu_s1_f1_en && lu_s1_r1_raw) : (lu_s0_f1_en && lu_s0_r1_raw)) &&
                         !fpr1_hit_int && !fpr1_pend;
  assign wait_entry[5] = (if2_slot1_is_older_i ? (lu_s1_f2_en && lu_s1_r2_raw) : (lu_s0_f2_en && lu_s0_r2_raw)) &&
                         !fpr2_hit_int && !fpr2_pend;
  assign wait_entry[6] = (if2_slot1_is_older_i ? lu_s1_f3_hit : lu_s0_f3_hit) && !fpr3_hit_int && !fpr3_pend;
  assign id_wait_entry_o = wait_entry;

  wire _unused_id = &{1'b0, ma_s1_valid_i, ma_s2_valid_i, ma_al_valid_i,
                      d0_is_int, d1_is_int, d0_dual_alu, d0_ld_int, d1_dual_ma, d1_ld_int, d1_st_int,
                      d1_writes_gpr, d1_uses_rs2, d1_use_imm, d1_use_pc,
                      lu_e_s0_r1, lu_e_s0_r2, lu_e_s1_r1, lu_e_s1_r2,
                      1'b0};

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

  // A source whose newest writer is in the FPU (in EX or pending) takes the FPU
  // result register.  It waits in EX until that result reaches the register
  wire fpr1_use = if2_slot1_is_older_i ? lu_s1_f1_en : lu_s0_f1_en;
  wire fpr2_use = if2_slot1_is_older_i ? lu_s1_f2_en : lu_s0_f2_en;
  wire fpr3_use = if2_slot1_is_older_i ? lu_s1_f3_en : lu_s0_f3_en;
  wire fpr1_pend = fpr_pend_i[fpr_rs1_idx];
  wire fpr2_pend = fpr_pend_i[fpr_rs2_idx];
  wire fpr3_pend = fpr_pend_i[fpr_rs3_idx];
  wire fpr1_fpu = fpr1_use && (fpr1_hit_int || fpr1_pend);
  wire fpr2_fpu = fpr2_use && (fpr2_hit_int || fpr2_pend);
  wire fpr3_fpu = fpr3_use && (fpr3_hit_int || fpr3_pend);

  wire [1:0] sel_fpr_rs1_comb = fpr1_fpu ? FWD_INT_WB : (wait_entry[4] || fpr1_hit_al) ? FWD_MA_WB : FWD_NONE;
  wire [1:0] sel_fpr_rs2_comb = fpr2_fpu ? FWD_INT_WB : (wait_entry[5] || fpr2_hit_al) ? FWD_MA_WB : FWD_NONE;
  wire [1:0] sel_fpr_rs3_comb = fpr3_fpu ? FWD_INT_WB : (wait_entry[6] || fpr3_hit_al) ? FWD_MA_WB : FWD_NONE;

  // FPU waits.  A source waits while its writer is in EX or pending, except in
  // the cycle of the result, which is in the result register next cycle.  An
  // instruction that writes an FP register also waits for the older writer of
  // its destination, so that the writes stay in program order.  The main-pipe
  // instruction is in the older slot
  wire        d0_fp_wgpr = (d0_csr_addr[11:7] == 5'b11100) || (d0_csr_addr[11:7] == 5'b10100) ||
                           (d0_csr_addr[11:7] == 5'b11000);
  wire        d1_fp_wgpr = (d1_csr_addr[11:7] == 5'b11100) || (d1_csr_addr[11:7] == 5'b10100) ||
                           (d1_csr_addr[11:7] == 5'b11000);
  wire        next_m_valid = if2_slot1_is_older_i ? issue_s1 : issue_s0;
  wire        next_m_is_fp = if2_slot1_is_older_i ? d1_is_fp : d0_is_fp;
  wire        next_m_fp_int = next_m_is_fp && (if2_slot1_is_older_i ? d1_fp_wgpr : d0_fp_wgpr);
  wire        next_m_fp_f   = next_m_valid && next_m_is_fp && !next_m_fp_int;
  wire [4:0]  next_m_rd     = if2_slot1_is_older_i ? if2_inst1_i[11:7] : if2_inst0_i[11:7];
  wire        next_fp_load  = next_l0_lu_fpr || next_l1_lu_fpr;
  // The destination wait and the FP load use the opcode of the older slot
  // alone, without the decode of exceptions: an FP instruction is never
  // paired, so it is always there, and the wait of one that traps ends with
  // the result or the flush
  wire [31:0] old_inst      = if2_slot1_is_older_i ? if2_inst1_i : if2_inst0_i;
  wire        old_valid     = if2_slot1_is_older_i ? eff_s1_valid : eff_s0_valid;
  wire        wide_fp_load  = old_valid && (old_inst[6:0] == 7'b0000111) && (old_inst[14:13] == 2'b01);
  wire        wide_fp_fma   = (old_inst[6:4] == 3'b100) && (old_inst[1:0] == 2'b11);
  wire        wide_fp_opfpr = (old_inst[6:0] == 7'b1010011) && (old_inst[31:27] != 5'b11100) &&
                              (old_inst[31:27] != 5'b10100) && (old_inst[31:27] != 5'b11000);
  wire        wide_fp_op    = wide_fp_fma || wide_fp_opfpr;
  wire        wide_fp_f     = old_valid && wide_fp_op;
  (* keep = "true" *) wire rd_hit_int = ex_int_is_fpr && (ex_m_rd == next_m_rd);
  wire        rd_hit_m      = fp_m_i && (fp_m_rd_i == next_m_rd);
  wire        rd_pend       = fpr_pend_i[next_m_rd];

  (* keep = "true" *) wire fpr1_pend_wait = fpr1_pend && !(fp_m_i && (fp_m_rd_i == fpr_rs1_idx));
  (* keep = "true" *) wire fpr2_pend_wait = fpr2_pend && !(fp_m_i && (fp_m_rd_i == fpr_rs2_idx));
  (* keep = "true" *) wire fpr3_pend_wait = fpr3_pend && !(fp_m_i && (fp_m_rd_i == fpr_rs3_idx));
  (* keep = "true" *) wire rd_pend_wait   = rd_pend && !rd_hit_m;

  (* keep = "true" *) wire id_fp_wait_0 = fpr1_use && (fpr1_hit_int || fpr1_pend_wait);
  (* keep = "true" *) wire id_fp_wait_1 = fpr2_use && (fpr2_hit_int || fpr2_pend_wait);
  (* keep = "true" *) wire id_fp_wait_2 = fpr3_use && (fpr3_hit_int || fpr3_pend_wait);
  (* keep = "true" *) wire id_fp_wait_3 = (wide_fp_f || wide_fp_load) && (rd_hit_int || rd_pend_wait);
  assign id_fp_wait_o = {id_fp_wait_3, id_fp_wait_2, id_fp_wait_1, id_fp_wait_0};
  assign id_fp_load_o    = wide_fp_load;
  assign ex_fp_load_o    = ex_l0_lu_fpr_q || ex_l1_lu_fpr_q;

  // Pipe-keyed GPR forwarding selects (main-pipe older slot and MA-pipe slot)
  // Compared against GPR load producers only
  wire [4:0] m_raw_rs1  = if2_slot1_is_older_i ? raw_rs1_1      : raw_rs1_0;
  wire [4:0] m_raw_rs2  = if2_slot1_is_older_i ? raw_rs2_1      : raw_rs2_0;
  wire       m_ugpr1    = if2_slot1_is_older_i ? if2_s1_ugpr1_i : if2_s0_ugpr1_i;
  wire       m_ugpr2    = if2_slot1_is_older_i ? if2_s1_ugpr2_i : if2_s0_ugpr2_i;
  wire       m_lu_en    = if2_slot1_is_older_i ? eff_s1_valid   : eff_s0_valid;
  wire       m_rs1_int  = ex_int_is_gpr && (ex_m_rd == m_raw_rs1) && m_ugpr1;
  wire       m_rs2_int  = ex_int_is_gpr && (ex_m_rd == m_raw_rs2) && m_ugpr2;
  wire       m_rs1_al   = al_gpr_rd_nz  && (ma_al_rd_i == m_raw_rs1) && m_ugpr1;
  wire       m_rs2_al   = al_gpr_rd_nz  && (ma_al_rd_i == m_raw_rs2) && m_ugpr2;
  wire       m_rs1_lu   = (ex_l0_lu_gpr_q    && (ex_l0_rd_o == m_raw_rs1)) ||
                          (ex_l1_lu_gpr_q    && (ex_l1_rd_o == m_raw_rs1)) ||
                          (ma_s1_has_gpr_rd_i && (ma_s1_rd_i == m_raw_rs1)) ||
                          (ma_s2_has_gpr_rd_i && (ma_s2_rd_i == m_raw_rs1));
  wire       m_rs2_lu   = (ex_l0_lu_gpr_q    && (ex_l0_rd_o == m_raw_rs2)) ||
                          (ex_l1_lu_gpr_q    && (ex_l1_rd_o == m_raw_rs2)) ||
                          (ma_s1_has_gpr_rd_i && (ma_s1_rd_i == m_raw_rs2)) ||
                          (ma_s2_has_gpr_rd_i && (ma_s2_rd_i == m_raw_rs2));
  wire [1:0] sel_m_rs1_comb = m_rs1_int ? FWD_INT_WB :
                              ((m_lu_en && m_ugpr1 && m_rs1_lu) || m_rs1_al) ? FWD_MA_WB : FWD_NONE;
  wire [1:0] sel_m_rs2_comb = m_rs2_int ? FWD_INT_WB :
                              ((m_lu_en && m_ugpr2 && m_rs2_lu) || m_rs2_al) ? FWD_MA_WB : FWD_NONE;

  wire       ma_from_s0 = if2_slot1_is_older_i ? if2_inst1_i[4] : !if2_inst0_i[4];
  wire [4:0] ma_raw_rs1 = ma_from_s0 ? raw_rs1_0      : raw_rs1_1;
  wire [4:0] ma_raw_rs2 = ma_from_s0 ? raw_rs2_0      : raw_rs2_1;
  wire       ma_ugpr1   = ma_from_s0 ? if2_s0_ugpr1_i : if2_s1_ugpr1_i;
  wire       ma_ugpr2   = ma_from_s0 ? if2_s0_ugpr2_i : if2_s1_ugpr2_i;
  wire       ma_rs1_int = ex_int_is_gpr && (ex_m_rd == ma_raw_rs1) && ma_ugpr1;
  wire       ma_rs2_int = ex_int_is_gpr && (ex_m_rd == ma_raw_rs2) && ma_ugpr2;
  wire       ma_rs1_al  = al_gpr_rd_nz  && (ma_al_rd_i == ma_raw_rs1) && ma_ugpr1;
  wire       ma_rs2_al  = al_gpr_rd_nz  && (ma_al_rd_i == ma_raw_rs2) && ma_ugpr2;
  wire       ma_rs1_lu  = (ex_l0_lu_gpr_q    && (ex_l0_rd_o == ma_raw_rs1)) ||
                          (ex_l1_lu_gpr_q    && (ex_l1_rd_o == ma_raw_rs1)) ||
                          (ma_s1_has_gpr_rd_i && (ma_s1_rd_i == ma_raw_rs1)) ||
                          (ma_s2_has_gpr_rd_i && (ma_s2_rd_i == ma_raw_rs1));
  wire       ma_rs2_lu  = (ex_l0_lu_gpr_q    && (ex_l0_rd_o == ma_raw_rs2)) ||
                          (ex_l1_lu_gpr_q    && (ex_l1_rd_o == ma_raw_rs2)) ||
                          (ma_s1_has_gpr_rd_i && (ma_s1_rd_i == ma_raw_rs2)) ||
                          (ma_s2_has_gpr_rd_i && (ma_s2_rd_i == ma_raw_rs2));
  wire [1:0] sel_ma_rs1_comb = ma_rs1_int ? FWD_INT_WB :
                               ((ma_ugpr1 && ma_rs1_lu) || ma_rs1_al) ? FWD_MA_WB : FWD_NONE;
  wire [1:0] sel_ma_rs2_comb = ma_rs2_int ? FWD_INT_WB :
                               ((ma_ugpr2 && ma_rs2_lu) || ma_rs2_al) ? FWD_MA_WB : FWD_NONE;

  wire old_has_flt        = if2_slot1_is_older_i ? (if2_fault1_i || if2_acc_fault1_i)
                                                 : (if2_fault0_i || if2_acc_fault0_i);
  wire next_m_is_jalr_raw = !old_has_flt && (old_inst[6:0] == 7'b1100111) && (old_inst[14:12] == 3'b000);

  // Static EX stall-class flags (instruction bits + valid only)
  wire       d0_slow_int  = (d0_alu_op >= `ALU_MUL && d0_alu_op <= `ALU_REMU) ||
                            (d0_alu_op == `ALU_SLL) || (d0_alu_op == `ALU_SRL) || (d0_alu_op == `ALU_SRA);
  wire       d1_slow_int  = (d1_alu_op >= `ALU_MUL && d1_alu_op <= `ALU_REMU) ||
                            (d1_alu_op == `ALU_SLL) || (d1_alu_op == `ALU_SRL) || (d1_alu_op == `ALU_SRA);
  wire       d0_amo_cbo   = (d0_mem_op[7:4] != `AMO_NONE) && (d0_mem_op[7:4] != `AMO_FP);
  wire       d1_amo_cbo   = (d1_mem_op[7:4] != `AMO_NONE) && (d1_mem_op[7:4] != `AMO_FP);
  wire       d0_no_flt    = !if2_fault0_i && !if2_acc_fault0_i;
  wire       d1_no_flt    = !if2_fault1_i && !if2_acc_fault1_i;
  wire       d0_is_csr    = d0_no_flt && (if2_inst0_i[6:0] == 7'b1110011) && (if2_inst0_i[13:12] != 2'b00);
  wire       d1_is_csr    = d1_no_flt && (if2_inst1_i[6:0] == 7'b1110011) && (if2_inst1_i[13:12] != 2'b00);
  wire       d0_br_or_jal_imm1 = !d0_has_exc && ((d0_br_type != `BR_NONE) || (d0_jump_type == `JUMP_JAL)) && d0_imm[1];
  wire       d1_br_or_jal_imm1 = !d1_has_exc && ((d1_br_type != `BR_NONE) || (d1_jump_type == `JUMP_JAL)) && d1_imm[1];
  wire       d0_is_jalr        = d0_no_flt && (if2_inst0_i[6:0] == 7'b1100111) && (if2_inst0_i[14:12] == 3'b000);
  wire       d1_is_jalr        = d1_no_flt && (if2_inst1_i[6:0] == 7'b1100111) && (if2_inst1_i[14:12] == 3'b000);
  wire       d0_is_jump        = d0_is_jalr || (d0_no_flt && (if2_inst0_i[6:0] == 7'b1101111));
  wire       d1_is_jump        = d1_is_jalr || (d1_no_flt && (if2_inst1_i[6:0] == 7'b1101111));
  wire       d0_serial_ma      = d0_no_flt && d0_amo_cbo &&
                                 ((if2_inst0_i[6:0] != 7'b0101111) || (if2_inst0_i[14:12] == 3'b010) || (if2_inst0_i[14:12] == 3'b011));
  wire       d1_serial_ma      = d1_no_flt && d1_amo_cbo &&
                                 ((if2_inst1_i[6:0] != 7'b0101111) || (if2_inst1_i[14:12] == 3'b010) || (if2_inst1_i[14:12] == 3'b011));
  wire       d0_sys_op_raw     = (if2_inst0_i[6:0] == 7'b1110011) ||
                                 ((if2_inst0_i[6:0] == 7'b0001111) && (if2_inst0_i[14:12] != 3'b010));
  wire       d1_sys_op_raw     = (if2_inst1_i[6:0] == 7'b1110011) ||
                                 ((if2_inst1_i[6:0] == 7'b0001111) && (if2_inst1_i[14:12] != 3'b010));
  wire       d0_ma_only   = issue_s0 && d0_is_ma && !issue_s1;
  wire       d1_ma_only   = issue_s1 && d1_is_ma && !issue_s0;
  wire       d0_ovl_stat  = issue_s0 && d0_int_en && !d0_is_fp && !d0_slow_int;
  wire       d1_ovl_stat  = issue_s1 && d1_int_en && !d1_is_fp && !d1_slow_int;

  // Kept: the EX stall arrives later than these and selects them in the last LUT
  (* keep = "true" *) wire next_ex_valid         = if2_slot1_is_older_i ? issue_s1 : issue_s0;
  (* keep = "true" *) wire next_ex_has_ma        = next_ma_en_l0 || next_ma_en_l1;
  (* keep = "true" *) wire next_ex_is_serial_ma  = next_ex_valid && (if2_slot1_is_older_i ? d1_serial_ma : d0_serial_ma);
  (* keep = "true" *) wire next_ex_is_csr        = next_ex_valid && (if2_slot1_is_older_i ? d1_is_csr : d0_is_csr);
  (* keep = "true" *) wire next_ex_sys_or_id_exc = next_ex_valid && (if2_slot1_is_older_i ? (d1_sys_op_raw || d1_has_exc) : (d0_sys_op_raw || d0_has_exc));
  // An FP operation that writes an FP register does not wait for MA: it is
  // queued and confirmed when the older accesses cannot fault any more.  One
  // that traps in ID waits with the other traps (next_ex_sys_or_id_exc)
  (* keep = "true" *) wire next_ex_waits_ma        = next_ex_valid && !wide_fp_op &&
                                 (if2_slot1_is_older_i ? (!d1_ma_only && !d1_ovl_stat) : (!d0_ma_only && !d0_ovl_stat));
  (* keep = "true" *) wire next_ex_fp_int          = next_ex_valid && next_m_fp_int;
  wire [11:0] next_m_csr       = if2_slot1_is_older_i ? d1_csr_addr : d0_csr_addr;
  (* keep = "true" *) wire next_ex_fflags_csr      = next_ex_is_csr && ((next_m_csr == 12'h001) || (next_m_csr == 12'h003));
  // Decoded per slot, so that it does not load next_ex_is_csr
  wire d0_is_instret           = d0_is_csr && ((d0_csr_addr == 12'hB02) || (d0_csr_addr == 12'hC02));
  wire d1_is_instret           = d1_is_csr && ((d1_csr_addr == 12'hB02) || (d1_csr_addr == 12'hC02));
  wire next_ex_instret_csr     = next_ex_valid && (if2_slot1_is_older_i ? d1_is_instret : d0_is_instret);
  (* keep = "true" *) wire next_ex_br_or_jal_imm1  = next_ex_valid && (if2_slot1_is_older_i ? d1_br_or_jal_imm1 : d0_br_or_jal_imm1);
  (* keep = "true" *) wire next_ex_is_jalr         = next_ex_valid && (if2_slot1_is_older_i ? d1_is_jalr : d0_is_jalr);
  (* keep = "true" *) wire next_ex_is_jump         = next_ex_valid && (if2_slot1_is_older_i ? d1_is_jump : d0_is_jump);
  (* keep = "true" *) wire next_ex_ext_wb          = next_ex_valid && (if2_slot1_is_older_i ? (d1_is_csr || d1_is_jump)
                                                                                             : (d0_is_csr || d0_is_jump));

  // Main-pipe ALU result-mux select bits decoded before the EX boundary
  wire [4:0] next_m_alu_op     = if2_slot1_is_older_i ? d1_alu_op  : d0_alu_op;
  wire       next_m_is_word    = if2_slot1_is_older_i ? d1_is_word : d0_is_word;
  wire       next_m_is_addsub  = !((next_m_alu_op == `ALU_XOR) || (next_m_alu_op == `ALU_OR) ||
                                   (next_m_alu_op == `ALU_AND) || (next_m_alu_op == `ALU_SLT) ||
                                   (next_m_alu_op == `ALU_SLTU));
  wire       next_m_addsub_hi  = next_m_is_addsub && !next_m_is_word;
  wire       next_m_addw_hi    = next_m_is_addsub &&  next_m_is_word;
  reg        ex_m_is_addsub_q;
  reg        ex_m_is_word_q;

  reg [4:0] issue_seq_q;
  wire [4:0] seq_p1 = issue_seq_q + 5'd1;
  wire [4:0] seq_p2 = issue_seq_q + 5'd2;
  wire       fire_s0 = !flush_i && !stall_i && issue_s0;
  wire       fire_s1 = !flush_i && !stall_i && issue_s1;

  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      ex_fp_f_q            <= 1'b0;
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
      ex_m_pc4_o           <= 64'd4;
      ex_s1_older_s1_o     <= 4'd0;
      ex_s1_older_s2_o     <= 4'd0;
      ex_int_en_l0_o       <= 1'b0;
      ex_int_en_l1_o       <= 1'b0;
      ex_ma_en_l0_o        <= 1'b0;
      ex_ma_en_l0_base_o   <= 4'd0;
      ex_ma_en_l0_wdata_o  <= 4'd0;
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

      ex_fwd_sel_m_rs1_a_o   <= {4{FWD_NONE}};
      ex_fwd_sel_m_rs2_a_o   <= {4{FWD_NONE}};
      ex_fwd_sel_m_rs1_br_o  <= {4{FWD_NONE}};
      ex_fwd_sel_m_rs2_br_o  <= {4{FWD_NONE}};
      ex_fwd_sel_m_rs1_b_o   <= {4{FWD_NONE}};
      ex_fwd_sel_m_rs2_b_o   <= {4{FWD_NONE}};
      ex_fwd_sel_m_rs1_mul_o <= {4{FWD_NONE}};
      ex_fwd_sel_m_rs1_sh_o  <= FWD_NONE;
      ex_fwd_sel_m_rs2_sh_o  <= {2{FWD_NONE}};
      ex_fwd_sel_ma_rs1_o    <= {4{FWD_NONE}};
      ex_fwd_sel_ma_rs2_o    <= {4{FWD_NONE}};
      ex_fwd_sel_fpr_rs1_o   <= FWD_NONE;
      ex_fwd_sel_fpr_rs2_o   <= FWD_NONE;
      ex_fwd_sel_fpr_rs3_o   <= FWD_NONE;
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
      ex_m_is_jalr_raw_o   <= 1'b0;
      ex_is_jump_o         <= 1'b0;
      ex_is_jump_lo_o      <= 1'b0;
      ex_is_jump_hi_o      <= 1'b0;
      ex_ext_wb_stat_o     <= 1'b0;
      ex_m_is_addsub_q     <= 1'b1;
      ex_m_is_word_q       <= 1'b0;
      ex_addsub_lo_stat_o  <= 1'b1;
      ex_addsub_hi_stat_o  <= 1'b1;
      ex_addw_hi_stat_o    <= 1'b0;
      ex_fp_int_o          <= 1'b0;
      ex_fflags_csr_o      <= 1'b0;
      ex_instret_csr_o     <= 1'b0;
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
      ex_fp_int_o         <= !flush_i && (stall_i ? ex_fp_int_o         : next_ex_fp_int);
      ex_fflags_csr_o     <= !flush_i && (stall_i ? ex_fflags_csr_o     : next_ex_fflags_csr);
      ex_instret_csr_o    <= !flush_i && (stall_i ? ex_instret_csr_o    : next_ex_instret_csr);
      ex_br_or_jal_imm1_o <= !flush_i && (stall_i ? ex_br_or_jal_imm1_o : next_ex_br_or_jal_imm1);
      ex_is_jalr_o        <= !flush_i && (stall_i ? ex_is_jalr_o        : next_ex_is_jalr);
      ex_is_jump_o        <= !flush_i && (stall_i ? ex_is_jump_o        : next_ex_is_jump);
      ex_is_jump_lo_o     <= !flush_i && (stall_i ? ex_is_jump_lo_o     : next_ex_is_jump);
      ex_is_jump_hi_o     <= !flush_i && (stall_i ? ex_is_jump_hi_o     : next_ex_is_jump);
      ex_ext_wb_stat_o    <= !flush_i && (stall_i ? ex_ext_wb_stat_o    : next_ex_ext_wb);
      ex_addsub_lo_stat_o <= stall_i ? (flush_i ? ex_m_is_addsub_q                      : ex_addsub_lo_stat_o)
                                     : ((flush_i || !next_ex_ext_wb) && next_m_is_addsub);
      ex_addsub_hi_stat_o <= stall_i ? (flush_i ? (ex_m_is_addsub_q && !ex_m_is_word_q) : ex_addsub_hi_stat_o)
                                     : ((flush_i || !next_ex_ext_wb) && next_m_addsub_hi);
      ex_addw_hi_stat_o   <= stall_i ? (flush_i ? (ex_m_is_addsub_q &&  ex_m_is_word_q) : ex_addw_hi_stat_o)
                                     : ((flush_i || !next_ex_ext_wb) && next_m_addw_hi);
      if (fire_s0 && fire_s1) begin
        issue_seq_q <= seq_p2;
      end else if (fire_s0 || fire_s1) begin
        issue_seq_q <= seq_p1;
      end
      ex_fp_f_q      <= !flush_i && (stall_i ? ex_fp_f_q      : (next_ex_valid && wide_fp_op));
      ex_l0_valid_o  <= !flush_i && (stall_i ? ex_l0_valid_o  : issue_s0);
      ex_l1_valid_o  <= !flush_i && (stall_i ? ex_l1_valid_o  : issue_s1);
      ex_int_en_l0_o <= !flush_i && (stall_i ? ex_int_en_l0_o : next_int_en_l0);
      ex_int_en_l1_o <= !flush_i && (stall_i ? ex_int_en_l1_o : next_int_en_l1);
      ex_ma_en_l0_o       <= !flush_i && (stall_i ? ex_ma_en_l0_o : next_ma_en_l0);
      ex_ma_en_l1_o       <= !flush_i && (stall_i ? ex_ma_en_l1_o : next_ma_en_l1);

      if (stall_n_i) begin
        ex_slot1_is_older_o  <= if2_slot1_is_older_i;
        ex_m_is_addsub_q     <= next_m_is_addsub;
        ex_m_is_word_q       <= next_m_is_word;
        ex_m_pc4_o           <= (if2_slot1_is_older_i ? if2_pc1_i : if2_pc0_i) + 64'd4;
        ex_m_is_jalr_raw_o   <= next_m_is_jalr_raw;
        ex_s1_older_s1_o     <= {4{if2_slot1_is_older_i}};
        ex_s1_older_s2_o     <= {4{if2_slot1_is_older_i}};
        ex_ma_en_l0_base_o   <= {4{ma_from_s0}};
        ex_ma_en_l0_wdata_o  <= {4{ma_from_s0}};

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
        ex_l0_src1_o         <= ex_l0_src1_d;
        ex_l0_src2_o         <= ex_l0_src2_d;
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
        ex_l1_src1_o         <= ex_l1_src1_d;
        ex_l1_src2_o         <= ex_l1_src2_d;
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

        // Pre-decoded EX Forwarding Selects (replicated per 16-bit slice and consumer group)
        ex_fwd_sel_m_rs1_a_o   <= {4{sel_m_rs1_comb}};
        ex_fwd_sel_m_rs2_a_o   <= {4{sel_m_rs2_comb}};
        ex_fwd_sel_m_rs1_br_o  <= {4{sel_m_rs1_comb}};
        ex_fwd_sel_m_rs2_br_o  <= {4{sel_m_rs2_comb}};
        ex_fwd_sel_m_rs1_b_o   <= {4{sel_m_rs1_comb}};
        ex_fwd_sel_m_rs2_b_o   <= {4{sel_m_rs2_comb}};
        ex_fwd_sel_m_rs1_mul_o <= {4{sel_m_rs1_comb}};
        ex_fwd_sel_m_rs1_sh_o  <= sel_m_rs1_comb;
        ex_fwd_sel_m_rs2_sh_o  <= {2{sel_m_rs2_comb}};
        ex_fwd_sel_ma_rs1_o    <= {4{sel_ma_rs1_comb}};
        ex_fwd_sel_ma_rs2_o    <= {4{sel_ma_rs2_comb}};
        ex_fwd_sel_fpr_rs1_o   <= sel_fpr_rs1_comb;
        ex_fwd_sel_fpr_rs2_o   <= sel_fpr_rs2_comb;
        ex_fwd_sel_fpr_rs3_o   <= sel_fpr_rs3_comb;
        ex_fpr_rs1_o         <= fpr_rs1_idx;
        ex_fpr_rs2_o         <= fpr_rs2_idx;
        ex_fpr_rs3_o         <= fpr_rs3_idx;
        ex_l0_seq_o          <= (issue_s0 && issue_s1 && if2_slot1_is_older_i) ? seq_p1 : issue_seq_q;
        ex_l1_seq_o          <= (issue_s0 && issue_s1 && !if2_slot1_is_older_i) ? seq_p1 : issue_seq_q;
      end
    end
  end

`ifndef SYNTHESIS
  wire orig_wb_l0_vld   = fwd_wb_l0_val_i && !fwd_wb_l0_hold_i;
  wire orig_l0_r1_wb_l0 = orig_wb_l0_vld && (fwd_wb_l0_rd_i != 5'd0) && (fwd_wb_l0_rd_i == raw_rs1_0);
  wire orig_l0_r2_wb_l0 = orig_wb_l0_vld && (fwd_wb_l0_rd_i != 5'd0) && (fwd_wb_l0_rd_i == raw_rs2_0);
  wire orig_l1_r1_wb_l0 = orig_wb_l0_vld && (fwd_wb_l0_rd_i != 5'd0) && (fwd_wb_l0_rd_i == raw_rs1_1);
  wire orig_l1_r2_wb_l0 = orig_wb_l0_vld && (fwd_wb_l0_rd_i != 5'd0) && (fwd_wb_l0_rd_i == raw_rs2_1);
  wire [XLEN-1:0] orig_l0_r1_wb =
    d0_no_rs1                           ? {XLEN{1'b0}} :
    (orig_l0_r1_wb_l0 && l0_rs1_wb_l1)  ? (ex_wb_slot1_older_i ? fwd_wb_l0_data_i : fwd_wb_l1_data_i) :
    l0_rs1_wb_l1                        ? fwd_wb_l1_data_i :
    orig_l0_r1_wb_l0                    ? fwd_wb_l0_data_i : rf_rdata_l0_rs1_i;
  wire [XLEN-1:0] orig_l0_r2_wb =
    d0_no_rs2                           ? {XLEN{1'b0}} :
    (orig_l0_r2_wb_l0 && l0_rs2_wb_l1)  ? (ex_wb_slot1_older_i ? fwd_wb_l0_data_i : fwd_wb_l1_data_i) :
    l0_rs2_wb_l1                        ? fwd_wb_l1_data_i :
    orig_l0_r2_wb_l0                    ? fwd_wb_l0_data_i : rf_rdata_l0_rs2_i;
  wire [XLEN-1:0] orig_l1_r1_wb =
    d1_no_rs1                           ? {XLEN{1'b0}} :
    (orig_l1_r1_wb_l0 && l1_rs1_wb_l1)  ? (ex_wb_slot1_older_i ? fwd_wb_l0_data_i : fwd_wb_l1_data_i) :
    l1_rs1_wb_l1                        ? fwd_wb_l1_data_i :
    orig_l1_r1_wb_l0                    ? fwd_wb_l0_data_i : rf_rdata_l1_rs1_i;
  wire [XLEN-1:0] orig_l1_r2_wb =
    d1_no_rs2                           ? {XLEN{1'b0}} :
    (orig_l1_r2_wb_l0 && l1_rs2_wb_l1)  ? (ex_wb_slot1_older_i ? fwd_wb_l0_data_i : fwd_wb_l1_data_i) :
    l1_rs2_wb_l1                        ? fwd_wb_l1_data_i :
    orig_l1_r2_wb_l0                    ? fwd_wb_l0_data_i : rf_rdata_l1_rs2_i;
  wire [XLEN-1:0] orig_ex_l0_src1_d = d0_is_auipc ? if2_pc0_i : orig_l0_r1_wb;
  wire [XLEN-1:0] orig_ex_l0_src2_d = d0_src2_imm ? d0_imm    : orig_l0_r2_wb;
  wire [XLEN-1:0] orig_ex_l1_src1_d = d1_is_auipc ? if2_pc1_i : orig_l1_r1_wb;
  wire [XLEN-1:0] orig_ex_l1_src2_d = d1_src2_imm ? d1_imm    : orig_l1_r2_wb;

  // Each awaited source on its own, built from the decoded source numbers and
  // the EX bypass matches rather than from the raw-instruction comparators
  wire [6:0] orig_src;
  wire ex_l0_is_ma_gpr = ex_l0_valid_o && ex_ma_en_l0_o && (ex_l0_rd_o != 5'd0) && (ex_l0_mem_op_o[7:4] != `AMO_FP);
  wire ex_l1_is_ma_gpr = ex_l1_valid_o && ex_ma_en_l1_o && (ex_l1_rd_o != 5'd0) && (ex_l1_mem_op_o[7:4] != `AMO_FP);
  wire ex_l0_is_ma_fpr = ex_l0_valid_o && ex_ma_en_l0_o && (ex_l0_mem_op_o[7:4] == `AMO_FP) && !ex_l0_mem_op_o[3];
  wire ex_l1_is_ma_fpr = ex_l1_valid_o && ex_ma_en_l1_o && (ex_l1_mem_op_o[7:4] == `AMO_FP) && !ex_l1_mem_op_o[3];
  wire older_valid = if2_slot1_is_older_i ? eff_s1_valid : eff_s0_valid;
  // Loads in EX, S1 or S2 that each source depends on
  wire l0_rs1_hit_ma    = (d0_eff_rs1 != 5'd0) && (
                          (ex_l0_is_ma_gpr   && (ex_l0_rd_o == d0_eff_rs1)) ||
                          (ex_l1_is_ma_gpr   && (ex_l1_rd_o == d0_eff_rs1)) ||
                          (ma_s1_has_gpr_rd_i && (ma_s1_rd_i == d0_eff_rs1)) ||
                          (ma_s2_has_gpr_rd_i && (ma_s2_rd_i == d0_eff_rs1)));
  wire l0_rs2_hit_ma    = (d0_eff_rs2 != 5'd0) && (
                          (ex_l0_is_ma_gpr   && (ex_l0_rd_o == d0_eff_rs2)) ||
                          (ex_l1_is_ma_gpr   && (ex_l1_rd_o == d0_eff_rs2)) ||
                          (ma_s1_has_gpr_rd_i && (ma_s1_rd_i == d0_eff_rs2)) ||
                          (ma_s2_has_gpr_rd_i && (ma_s2_rd_i == d0_eff_rs2)));
  wire l1_rs1_hit_ma    = (d1_eff_rs1 != 5'd0) && (
                          (ex_l0_is_ma_gpr   && (ex_l0_rd_o == d1_eff_rs1)) ||
                          (ex_l1_is_ma_gpr   && (ex_l1_rd_o == d1_eff_rs1)) ||
                          (ma_s1_has_gpr_rd_i && (ma_s1_rd_i == d1_eff_rs1)) ||
                          (ma_s2_has_gpr_rd_i && (ma_s2_rd_i == d1_eff_rs1)));
  wire l1_rs2_hit_ma    = (d1_eff_rs2 != 5'd0) && (
                          (ex_l0_is_ma_gpr   && (ex_l0_rd_o == d1_eff_rs2)) ||
                          (ex_l1_is_ma_gpr   && (ex_l1_rd_o == d1_eff_rs2)) ||
                          (ma_s1_has_gpr_rd_i && (ma_s1_rd_i == d1_eff_rs2)) ||
                          (ma_s2_has_gpr_rd_i && (ma_s2_rd_i == d1_eff_rs2)));
  wire fpr1_hit_ma    = (ex_l0_is_ma_fpr && (ex_l0_rd_o == fpr_rs1_idx)) ||
                        (ex_l1_is_ma_fpr && (ex_l1_rd_o == fpr_rs1_idx)) ||
                        (ma_s1_is_fp_i   && (ma_s1_rd_i == fpr_rs1_idx)) ||
                        (ma_s2_is_fp_i   && (ma_s2_rd_i == fpr_rs1_idx));
  wire fpr2_hit_ma    = (ex_l0_is_ma_fpr && (ex_l0_rd_o == fpr_rs2_idx)) ||
                        (ex_l1_is_ma_fpr && (ex_l1_rd_o == fpr_rs2_idx)) ||
                        (ma_s1_is_fp_i   && (ma_s1_rd_i == fpr_rs2_idx)) ||
                        (ma_s2_is_fp_i   && (ma_s2_rd_i == fpr_rs2_idx));
  wire fpr3_hit_ma    = (ex_l0_is_ma_fpr && (ex_l0_rd_o == fpr_rs3_idx)) ||
                        (ex_l1_is_ma_fpr && (ex_l1_rd_o == fpr_rs3_idx)) ||
                        (ma_s1_is_fp_i   && (ma_s1_rd_i == fpr_rs3_idx)) ||
                        (ma_s2_is_fp_i   && (ma_s2_rd_i == fpr_rs3_idx));
  wire       uses_fpr1   = if2_slot1_is_older_i ? d1_ufpr1 : d0_ufpr1;
  wire       uses_fpr2   = if2_slot1_is_older_i ? d1_ufpr2 : d0_ufpr2;
  wire       uses_fpr3   = if2_slot1_is_older_i ? d1_ufpr3 : d0_ufpr3;
  wire       orig_s0_ok = lu_en_s0 && !if2_fault0_i && !if2_acc_fault0_i;
  wire       orig_s1_ok = lu_en_s1 && !if2_fault1_i && !if2_acc_fault1_i;
  assign orig_src[0] = orig_s0_ok && l0_rs1_hit_ma && !l0_rs1_hit_int;
  assign orig_src[1] = orig_s0_ok && l0_rs2_hit_ma && !l0_rs2_hit_int;
  assign orig_src[2] = orig_s1_ok && l1_rs1_hit_ma && !l1_rs1_hit_int;
  assign orig_src[3] = orig_s1_ok && l1_rs2_hit_ma && !l1_rs2_hit_int;
  assign orig_src[4] = older_valid && uses_fpr1 && fpr1_hit_ma && !fpr1_hit_int && !fpr1_pend;
  assign orig_src[5] = older_valid && uses_fpr2 && fpr2_hit_ma && !fpr2_hit_int && !fpr2_pend;
  assign orig_src[6] = older_valid && uses_fpr3 && fpr3_hit_ma && !fpr3_hit_int && !fpr3_pend;
  // A source whose load is aligning must select MA_WB
  wire [6:0] orig_al;
  assign orig_al[0] = orig_s0_ok && ma_al_has_gpr_rd_i && (d0_eff_rs1 != 5'd0) && (ma_al_rd_i == d0_eff_rs1) && !l0_rs1_hit_int;
  assign orig_al[1] = orig_s0_ok && ma_al_has_gpr_rd_i && (d0_eff_rs2 != 5'd0) && (ma_al_rd_i == d0_eff_rs2) && !l0_rs2_hit_int;
  assign orig_al[2] = orig_s1_ok && ma_al_has_gpr_rd_i && (d1_eff_rs1 != 5'd0) && (ma_al_rd_i == d1_eff_rs1) && !l1_rs1_hit_int;
  assign orig_al[3] = orig_s1_ok && ma_al_has_gpr_rd_i && (d1_eff_rs2 != 5'd0) && (ma_al_rd_i == d1_eff_rs2) && !l1_rs2_hit_int;
  assign orig_al[4] = older_valid && uses_fpr1 && ma_al_is_fp_i && (ma_al_rd_i == fpr_rs1_idx) && !fpr1_hit_int && !fpr1_pend;
  assign orig_al[5] = older_valid && uses_fpr2 && ma_al_is_fp_i && (ma_al_rd_i == fpr_rs2_idx) && !fpr2_hit_int && !fpr2_pend;
  assign orig_al[6] = older_valid && uses_fpr3 && ma_al_is_fp_i && (ma_al_rd_i == fpr_rs3_idx) && !fpr3_hit_int && !fpr3_pend;
  wire [6:0] sel_is_ma = {sel_fpr_rs3_comb == FWD_MA_WB, sel_fpr_rs2_comb == FWD_MA_WB,
                          sel_fpr_rs1_comb == FWD_MA_WB, sel_l1_rs2_comb  == FWD_MA_WB,
                          sel_l1_rs1_comb  == FWD_MA_WB, sel_l0_rs2_comb  == FWD_MA_WB,
                          sel_l0_rs1_comb  == FWD_MA_WB};

  // The EX bypass matches against compares of the decoded source numbers. A
  // slot whose instruction has a fetch fault never uses its operands and has
  // no source flags, so it must select no bypass
  wire [3:0] src_int = {l1_rs2_hit_int, l1_rs1_hit_int, l0_rs2_hit_int, l0_rs1_hit_int};
  wire [3:0] src_al  = {l1_rs2_hit_al,  l1_rs1_hit_al,  l0_rs2_hit_al,  l0_rs1_hit_al};
  wire [4:0] chk_rs [0:3];
  assign chk_rs[0] = d0_eff_rs1;
  assign chk_rs[1] = d0_eff_rs2;
  assign chk_rs[2] = d1_eff_rs1;
  assign chk_rs[3] = d1_eff_rs2;
  wire [3:0] chk_int, chk_al;
  genvar cs;
  generate
    for (cs = 0; cs < 4; cs = cs + 1) begin : gen_chk_src
      assign chk_int[cs] = ex_int_is_gpr && (ex_m_rd == chk_rs[cs]);
      assign chk_al[cs]  = (chk_rs[cs] != 5'd0) && ma_al_has_gpr_rd_i && (ma_al_rd_i == chk_rs[cs]);
    end
  endgenerate
  wire [3:0] chk_flt  = {{2{(if2_fault1_i || if2_acc_fault1_i) && eff_s1_valid}},
                        {2{(if2_fault0_i || if2_acc_fault0_i) && eff_s0_valid}}};
  wire [3:0] chk_skip = {{2{!eff_s1_valid}}, {2{!eff_s0_valid}}} | chk_flt;
  wire [3:0] src_sel  = {sel_l1_rs2_comb != FWD_NONE, sel_l1_rs1_comb != FWD_NONE,
                         sel_l0_rs2_comb != FWD_NONE, sel_l0_rs1_comb != FWD_NONE};

  reg [63:0] eq_lu_checks_q;
  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      eq_lu_checks_q <= 64'd0;
    end else begin
      if ((ex_l0_src1_d !== orig_ex_l0_src1_d) || (ex_l0_src2_d !== orig_ex_l0_src2_d) ||
          (ex_l1_src1_d !== orig_ex_l1_src1_d) || (ex_l1_src2_d !== orig_ex_l1_src2_d) ||
          (d0_is_auipc && !d0_no_rs1) || (d0_src2_imm && !d0_no_rs2) ||
          (d1_is_auipc && !d1_no_rs1) || (d1_src2_imm && !d1_no_rs2)) begin
        $fatal(1, "stage_id: WB bypass mux equivalence failed");
      end
      if ((if2_s0_ugpr1_i && if2_s0_ufpr1_i) || (if2_s0_ugpr2_i && if2_s0_ufpr2_i) ||
          (if2_s1_ugpr1_i && if2_s1_ufpr1_i) || (if2_s1_ugpr2_i && if2_s1_ufpr2_i)) begin
        $fatal(1, "stage_id: source ugpr and ufpr both asserted");
      end
      if ((ex_l0_lu_gpr_q && ex_l0_lu_fpr_q) || (ex_l1_lu_gpr_q && ex_l1_lu_fpr_q) ||
          (ma_s1_has_gpr_rd_i && ma_s1_is_fp_i) || (ma_s2_has_gpr_rd_i && ma_s2_is_fp_i)) begin
        $fatal(1, "stage_id: producer gpr and fpr load both asserted");
      end
      if ((ex_fwd_sel_m_rs1_a_o   !== {4{ex_fwd_sel_m_rs1_a_o[1:0]}}) ||
          (ex_fwd_sel_m_rs1_br_o  !== ex_fwd_sel_m_rs1_a_o)           ||
          (ex_fwd_sel_m_rs1_b_o   !== ex_fwd_sel_m_rs1_a_o)           ||
          (ex_fwd_sel_m_rs1_mul_o !== ex_fwd_sel_m_rs1_a_o)           ||
          (ex_fwd_sel_m_rs1_sh_o  !== ex_fwd_sel_m_rs1_a_o[1:0])      ||
          (ex_fwd_sel_m_rs2_a_o   !== {4{ex_fwd_sel_m_rs2_a_o[1:0]}}) ||
          (ex_fwd_sel_m_rs2_br_o  !== ex_fwd_sel_m_rs2_a_o)           ||
          (ex_fwd_sel_m_rs2_b_o   !== ex_fwd_sel_m_rs2_a_o)           ||
          (ex_fwd_sel_m_rs2_sh_o  !== {2{ex_fwd_sel_m_rs2_a_o[1:0]}}) ||
          (ex_fwd_sel_ma_rs1_o    !== {4{ex_fwd_sel_ma_rs1_o[1:0]}})  ||
          (ex_fwd_sel_ma_rs2_o    !== {4{ex_fwd_sel_ma_rs2_o[1:0]}})) begin
        $fatal(1, "stage_id: replicated ex_fwd_sel mismatch");
      end
      if ((ex_s1_older_s1_o !== {4{ex_slot1_is_older_o}}) ||
          (ex_s1_older_s2_o !== {4{ex_slot1_is_older_o}}) ||
          (ex_ma_en_l0_base_o !== {4{ex_ma_en_l0_base_o[0]}}) ||
          (ex_ma_en_l0_wdata_o !== ex_ma_en_l0_base_o) ||
          ((ex_ma_en_l0_o || ex_ma_en_l1_o) && (ex_ma_en_l0_base_o !== {4{ex_ma_en_l0_o}}))) begin
        $fatal(1, "stage_id: replicated slot select mismatch");
      end
      if (ex_m_is_jalr_raw_o !== ((ex_slot1_is_older_o ? ex_l1_jump_type_o : ex_l0_jump_type_o) == `JUMP_JALR)) begin
        $fatal(1, "stage_id: ex_m_is_jalr_raw_o mismatch");
      end
      if ((d0_is_csr !== (d0_no_flt && (d0_sys_op == `SYS_CSRRW || d0_sys_op == `SYS_CSRRS || d0_sys_op == `SYS_CSRRC))) ||
          (d1_is_csr !== (d1_no_flt && (d1_sys_op == `SYS_CSRRW || d1_sys_op == `SYS_CSRRS || d1_sys_op == `SYS_CSRRC))) ||
          (d0_is_jalr !== (!d0_has_exc && (d0_jump_type == `JUMP_JALR))) ||
          (d1_is_jalr !== (!d1_has_exc && (d1_jump_type == `JUMP_JALR))) ||
          (d0_is_jump !== (d0_jump_type != `JUMP_NONE)) ||
          (d1_is_jump !== (d1_jump_type != `JUMP_NONE)) ||
          (next_ex_is_serial_ma !== ((next_ma_en_l0 && d0_amo_cbo) || (next_ma_en_l1 && d1_amo_cbo))) ||
          (next_ex_sys_or_id_exc !== (next_ex_valid && (if2_slot1_is_older_i ? (d1_is_sys || d1_has_exc) : (d0_is_sys || d0_has_exc)))) ||
          (d0_ma_only !== (issue_s0 && d0_is_ma && !issue_s1 && !d0_is_sys && !d0_is_fp)) ||
          (d1_ma_only !== (issue_s1 && d1_is_ma && !issue_s0 && !d1_is_sys && !d1_is_fp)) ||
          (d0_ovl_stat !== (issue_s0 && d0_int_en && !d0_is_fp && !d0_is_sys && !d0_has_exc && !d0_slow_int)) ||
          (d1_ovl_stat !== (issue_s1 && d1_int_en && !d1_is_fp && !d1_is_sys && !d1_has_exc && !d1_slow_int))) begin
        $fatal(1, "stage_id: direct decode equivalence failed");
      end
      if ((sel_m_rs1_comb !== (if2_slot1_is_older_i ? sel_l1_rs1_comb : sel_l0_rs1_comb)) ||
          (sel_m_rs2_comb !== (if2_slot1_is_older_i ? sel_l1_rs2_comb : sel_l0_rs2_comb))) begin
        $display("ERROR [stage_id]: pipe m fwd sel mismatch got=%b/%b exp=%b/%b",
                 sel_m_rs1_comb, sel_m_rs2_comb,
                 if2_slot1_is_older_i ? sel_l1_rs1_comb : sel_l0_rs1_comb,
                 if2_slot1_is_older_i ? sel_l1_rs2_comb : sel_l0_rs2_comb);
        $fatal(1, "stage_id: pipe m fwd sel equivalence failed");
      end
      if (next_ex_has_ma &&
          ((ma_from_s0 !== next_ma_en_l0) ||
           (sel_ma_rs1_comb !== (next_ma_en_l0 ? sel_l0_rs1_comb : sel_l1_rs1_comb)) ||
           (sel_ma_rs2_comb !== (next_ma_en_l0 ? sel_l0_rs2_comb : sel_l1_rs2_comb)))) begin
        $display("ERROR [stage_id]: pipe ma fwd sel mismatch ma_s0=%b/%b got=%b/%b exp=%b/%b",
                 ma_from_s0, next_ma_en_l0, sel_ma_rs1_comb, sel_ma_rs2_comb,
                 next_ma_en_l0 ? sel_l0_rs1_comb : sel_l1_rs1_comb,
                 next_ma_en_l0 ? sel_l0_rs2_comb : sel_l1_rs2_comb);
        $fatal(1, "stage_id: pipe ma fwd sel equivalence failed");
      end
      if (issue_s0 && !lu_en_s0) begin
        $fatal(1, "stage_id: slot 0 issued without its load-use wait");
      end
      if ((next_m_fp_f && !wide_fp_f) || (next_fp_load && !wide_fp_load)) begin
        $display("ERROR [stage_id]: fp f=%b wide=%b load=%b wide=%b", next_m_fp_f, wide_fp_f,
                 next_fp_load, wide_fp_load);
        $fatal(1, "stage_id: FP instruction missed by the wide decode");
      end
      if (next_ex_valid && wide_fp_f && !next_m_fp_f && !next_ex_sys_or_id_exc) begin
        $fatal(1, "stage_id: wide FP decode took an instruction without a trap");
      end
      if (ex_fp_f_q !== (ex_m_valid && !ex_m_ma_en && (ex_m_alu_op == `ALU_FP) && !ex_m_fp_wgpr)) begin
        $display("ERROR [stage_id]: ex_fp_f=%b valid=%b ma=%b op=%0d csr=%h", ex_fp_f_q, ex_m_valid,
                 ex_m_ma_en, ex_m_alu_op, ex_m_csr);
        $fatal(1, "stage_id: FP register writer in EX differs");
      end
      if ((((src_int ^ chk_int) | (src_al ^ chk_al)) & ~chk_skip) != 4'd0) begin
        $display("ERROR [stage_id]: bypass match int=%b exp=%b al=%b exp=%b valid=%b%b miss=%b%b",
                 src_int, chk_int, src_al, chk_al, if2_valid1_i, if2_valid0_i, if2_s1_miss_i, if2_s0_miss_i);
        $fatal(1, "stage_id bypass match equivalence failed");
      end
      if ((src_sel & chk_flt) != 4'd0) begin
        $display("ERROR [stage_id]: bypass selected for a fetch fault slot sel=%b flt=%b", src_sel, chk_flt);
        $fatal(1, "stage_id bypass selected for a faulted instruction");
      end
      if (!flush_i && !stall_i) begin
        eq_lu_checks_q <= eq_lu_checks_q + 64'd1;
        if (orig_src !== id_wait_entry_o) begin
          $display("ERROR [stage_id]: load-use wait mismatch expected=%b got=%b", orig_src, id_wait_entry_o);
          $fatal(1, "stage_id load-use wait_entry per-source check failed");
        end
        if ((orig_al & ~sel_is_ma) != 7'd0) begin
          $display("ERROR [stage_id]: aligning load not selected al=%b sel=%b", orig_al, sel_is_ma);
          $fatal(1, "stage_id MA_WB select of an aligning load missing");
        end
      end
    end
  end
  final begin
    if (eq_lu_checks_q != 64'd0) begin
      $display("EQ_MON [lu_stall]: checks=%0d", eq_lu_checks_q);
    end
  end
`endif

endmodule

// Per-slice MSB select cell for 4:1 WB bypass operand mux
module sukuna_id_wb_sel1_lut (
  input  wire ub_i,
  input  wire h_i,
  input  wire m0_i,
  input  wire m1_i,
  output wire o
);
  /* verilator inline_module */
  assign o = !ub_i && ((m0_i && !h_i) || m1_i);
endmodule

// Per-slice LSB select cell for 4:1 WB bypass operand mux
module sukuna_id_wb_sel0_lut (
  input  wire ub_i,
  input  wire h_i,
  input  wire m0_i,
  input  wire m1_i,
  input  wire s1o_i,
  output wire o
);
  /* verilator inline_module */
  wire l0 = m0_i && !h_i;
  assign o = !ub_i && (!l0 || (m1_i && !s1o_i));
endmodule

// Single-LUT6 4:1 operand mux cell for ID stage WB bypass
module sukuna_id_mux4_lut (
  input  wire s1_i,
  input  wire s0_i,
  input  wire d0_i,
  input  wire d1_i,
  input  wire d2_i,
  input  wire d3_i,
  output wire o
);
  /* verilator inline_module */
  assign o = s1_i ? (s0_i ? d3_i : d2_i) : (s0_i ? d1_i : d0_i);
endmodule
