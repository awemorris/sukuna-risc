// ============================================================================
// Single-Hart Core Pipeline Wrapper (Verilog 2005)
// UltraScale+ 5-Stage Pipeline: IF1 -> IF2 -> ID -> EX -> WB
// Features:
//   - In-order Dual-Lane architecture (Lane 0: INT/BR/SYS/FP/MA, Lane 1: MA)
//   - Shared core-level FP64/FP32 FPU client handshake
//   - UltraScale+ LUTRAM GPR (2W4R LVT) & FPR (1W2R)
//   - Complete RV64G + Sv39 + Privileged M/S-mode
// ============================================================================

`include "sukuna_defines.vh"

module sukuna_thread_pipe #(
  parameter HART_ID     = 0,
  parameter XLEN        = `XLEN,
  parameter VADDR_WIDTH = `VADDR_WIDTH,
  parameter PADDR_WIDTH = `PADDR_WIDTH,
  parameter L1I_WAYS    = `L1I_WAYS,
  parameter RESET_PC    = 64'h0000_0000_8000_0000
)(
  input  wire                       clk_i,
  input  wire                       rst_ni,

  // Interrupt & CSR Inputs
  input  wire                       meip_i,
  input  wire                       seip_i,
  input  wire                       mtip_i,
  input  wire                       msip_i,
  input  wire [63:0]                mtime_i,
  output wire [XLEN-1:0]            satp_o,
  output wire [19:0]                satp_itlb_ma_o,
  output wire [19:0]                satp_dtlb_ma_o,
  output wire [1:0]                 itlb_priv_o,
  output wire [1:0]                 dtlb_priv_o,
  output wire                       mstatus_sum_o,
  output wire                       mstatus_mxr_o,
  output wire                       sfence_flush_o,

  // L1-ITLB Interface
  output wire                       itlb_req_valid_o,
  output wire                       itlb_req_valid_nostall_o,
  output wire [VADDR_WIDTH-1:2]     itlb_vaddr_w_o,
  input  wire                       itlb_hit_i,
  input  wire                       itlb_fetch_ok_i,
  input  wire [PADDR_WIDTH-1:2]     itlb_paddr_w_i,
  input  wire                       itlb_fault_i,
  input  wire                       itlb_acc_fault_i,

  // L1I Cache Interface
  output wire                       l1i_req_valid_o,
  output wire                       l1i_adv_en_o,
  output wire [L1I_WAYS-1:0]        l1i_ram_en_o,
  output wire [L1I_WAYS-1:0]        l1i_tag_en_o,
  output wire                       l1i_flush_o,
  output wire [PADDR_WIDTH-1:2]     l1i_paddr_w_o,
  input  wire                       l1i_resp_valid_i,
  input  wire [63:0]                l1i_inst_i,
  input  wire [6:0]                 l1i_meta_i,
  input  wire                       l1i_err_i,
  input  wire                       l1i_miss_i,
  input  wire                       l1i_is_miss_i,
  output wire                       fence_i_flush_o,

  // L1-DTLB Interface
  output wire                       dtlb_lookup_valid_o,
  output wire                       dtlb_is_store_o,
  output wire [VADDR_WIDTH-1:2]     dtlb_vaddr_w_o,
  input  wire                       dtlb_hit_i,
  input  wire [PADDR_WIDTH-1:2]     dtlb_paddr_w_i,
  input  wire                       dtlb_is_uncached_i,
  input  wire                       dtlb_cached_ok_i,
  input  wire                       dtlb_fault_i,
  input  wire                       dtlb_acc_fault_i,

  // L1D Cache Interface
  output wire                       l1d_req_valid_o,
  output wire                       l1d_req_write_o,
  output wire [3:0]                 l1d_req_op_o,
  output wire [7:0]                 l1d_req_byte_en_o,
  output wire [PADDR_WIDTH-1:2]     l1d_paddr_w_o,
  output wire [XLEN-1:0]            l1d_wdata_o,
  output wire                       l1d_cancel_req_o,
  input  wire                       l1d_req_ready_i,
  input  wire                       l1d_resp_valid_i,
  input  wire [XLEN-1:0]            l1d_rdata_i,
  input  wire                       l1d_resp_err_i,
  input  wire                       l1d_done_i,
  input  wire                       l1d_err_next_i,
  input  wire                       l1d_sbuf_empty_i,
  input  wire                       snoop_inv_valid_i,
  input  wire [PADDR_WIDTH-1:2]     snoop_inv_paddr_w_i,

  // Dedicated Uncached / MMIO Port
  output wire                       uncached_req_valid_o,
  output wire                       uncached_req_write_o,
  output wire [3:0]                 uncached_req_op_o,
  output wire [7:0]                 uncached_req_byte_en_o,
  output wire [PADDR_WIDTH-1:2]     uncached_req_paddr_w_o,
  output wire [XLEN-1:0]            uncached_req_wdata_o,
  input  wire                       uncached_req_ready_i,
  input  wire                       uncached_resp_valid_i,
  input  wire [XLEN-1:0]            uncached_resp_rdata_i,
  input  wire                       uncached_resp_err_i,

  // Zicbom Cache-Block Management Port
  output wire                       cbo_req_valid_o,
  output wire [1:0]                 cbo_req_op_o,
  output wire [PADDR_WIDTH-1:2]     cbo_paddr_w_o,
  input  wire                       cbo_req_ready_i,
  input  wire                       cbo_resp_valid_i,

  // Shared FPU Client Interface
  output wire                       fp_req_valid_o,
  output wire                       fp_req_block_o,
  output wire [7:0]                 fp_req_len_o,
  output wire [4:0]                 fp_req_rd_o,
  output wire [6:0]                 fp_req_funct7_o,
  output wire [2:0]                 fp_req_funct3_o,
  output wire [4:0]                 fp_req_rs2_o,
  output wire [XLEN-1:0]            fp_req_fpr1_o,
  output wire [XLEN-1:0]            fp_req_fpr2_o,
  output wire [XLEN-1:0]            fp_req_fpr3_o,
  output wire [XLEN-1:0]            fp_req_gpr1_o,
  input  wire                       fp_req_ready_i,
  input  wire                       fp_resp_valid_i,
  input  wire [XLEN-1:0]            fp_resp_data_i,
  input  wire                       fp_resp_wfpr_i,
  input  wire                       fp_resp_wgpr_i,
  input  wire [4:0]                 fp_resp_fflags_i,
  input  wire [4:0]                 fp_resp_rd_i,
  input  wire [5:0]                 fp_fpr_slot_i      // see sukuna_fp_pipe fpr_slot_o
);

  wire wb_fence_i_valid;
  assign fence_i_flush_o = wb_fence_i_valid;

  // --------------------------------------------------------------------------
  // Hazard & Stall Wires
  // --------------------------------------------------------------------------
  wire l1i_adv_en, stall_if1_n, stall_if2_n, stall_if1, stall_if2, stall_id, stall_ex;
  wire [L1I_WAYS-1:0] l1i_ram_en, l1i_tag_en;
  wire flush_if1, flush_if2, flush_id, flush_ex;
  wire ex_stall, ex_stall_n;
  wire l1i_stall_early, l1i_stall_ma_pipe, l1i_ma_busy, l1i_stall_on_busy, l1i_stall_dyn;
  wire [6:0] id_wait_entry;

  // FPU bookkeeping between ID, EX, WB and the CSR unit
  wire [31:0]     fpr_pend;
  wire            fp_r_we, fp_r_fflags_wen;
  wire [4:0]      fp_r_rd, fp_r_fflags;
  wire [XLEN-1:0] fp_r_data;
  wire [1:0]      fp_retire;
  wire [3:0]      id_fp_wait;
  wire            id_fp_load, ex_fp_load, ex_fp_int, ex_fflags_csr, ex_instret_csr;
  wire id_can_pair_inv;

  // Trap and redirection wires
  wire            trap_valid;
  wire            trap_is_irq;
  wire            trap_irq_deleg;
  wire [3:0]      trap_irq_cause;
  wire [3:0]      trap_exc_code;
  wire [5:0]      trap_cause;
  wire [XLEN-1:0] trap_pc;
  wire [XLEN-1:0] trap_tval;
  wire [XLEN-1:0] trap_target_pc;
  wire            trap_flush;
  wire            wfi_sleep;
  wire            interrupt_pending;
  wire [5:0]      interrupt_cause;
  wire            interrupt_deleg;

  // Branch & Mispredict Redirection wires from EX
  wire            branch_mispredict;
  wire            br_redirect_valid;
  wire            br_flush_pipe;
  wire [XLEN-1:0] branch_target;

  // Synchronous Redirection Pipeline Registers
  reg            redirect_valid_q;
  reg [XLEN-1:0] redirect_pc_q;

  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      redirect_valid_q <= 1'b0;
      redirect_pc_q    <= {XLEN{1'b0}};
    end else begin
      redirect_valid_q <= br_redirect_valid;
      redirect_pc_q    <= trap_flush ? trap_target_pc : branch_target;
    end
  end

  wire [XLEN-1:0] if1_redirect_pc    = redirect_pc_q;
  wire            sync_flush_if1     = redirect_valid_q;
  wire            flush_if2_combined = flush_if2 || redirect_valid_q;

  assign l1i_adv_en_o = l1i_adv_en;
  assign l1i_ram_en_o = l1i_ram_en;
  assign l1i_tag_en_o = l1i_tag_en;
  assign l1i_flush_o = sync_flush_if1;

  // --------------------------------------------------------------------------
  // Stage Interconnects
  // --------------------------------------------------------------------------
  // IF1 -> IF2
  wire            if1_valid;
  wire [XLEN-1:0] if1_pc;
  wire            if1_odd;
  wire            if1_fault;
  wire            if1_acc_fault;
  wire            if2_stall_req;

  // IF2 -> ID
  wire            if2_valid0, if2_valid1;
  wire [XLEN-1:0] if2_pc0, if2_pc1;
  wire [31:0]     if2_inst0, if2_inst1;
  wire            if2_fault0, if2_fault1;
  wire            if2_acc_fault0, if2_acc_fault1;
  wire            if2_s0_miss, if2_s1_miss;
  wire            if2_slot1_is_older;
  wire            if2_can_pair_even;
  wire            if2_s0_is_fma, if2_s1_is_fma;
  wire            if2_s0_ugpr1, if2_s0_ugpr2, if2_s1_ugpr1, if2_s1_ugpr2;
  wire            if2_s0_ufpr1, if2_s0_ufpr2, if2_s1_ufpr1, if2_s1_ufpr2;

  // ID -> RegFiles
  wire [4:0]      rf_raddr_l0_rs1, rf_raddr_l0_rs2;
  wire [4:0]      rf_raddr_l1_rs1, rf_raddr_l1_rs2;
  wire [4:0]      fpr_raddr_s0_rs1, fpr_raddr_s0_rs2;
  wire [4:0]      fpr_raddr_s1_rs1, fpr_raddr_s1_rs2;
  wire [XLEN-1:0] rf_rdata_l0_rs1, rf_rdata_l0_rs2;
  wire [XLEN-1:0] rf_rdata_l1_rs1, rf_rdata_l1_rs2;
  wire [XLEN-1:0] fpr_rdata_s0_rs1, fpr_rdata_s0_rs2;
  wire [XLEN-1:0] fpr_rdata_s1_rs1, fpr_rdata_s1_rs2;

  // ID -> EX
  wire            ex_l0_valid, ex_l1_valid;
  wire [XLEN-1:0] ex_l0_pc, ex_l1_pc;
  wire [31:0]     ex_l0_inst, ex_l1_inst;
  wire            ex_l0_fetch_fault, ex_l0_acc_fault, ex_l0_illegal, ex_l0_is_fp_mem;
  wire            ex_l1_fetch_fault, ex_l1_acc_fault, ex_l1_illegal, ex_l1_is_fp_mem;
  wire [4:0]      ex_l0_rd, ex_l1_rd;
  wire [XLEN-1:0] ex_l0_src1, ex_l1_src1;
  wire [XLEN-1:0] ex_l0_src2, ex_l1_src2;
  wire [XLEN-1:0] ex_l0_imm, ex_l1_imm;
  wire [4:0]      ex_l0_alu_op, ex_l1_alu_op;
  wire [7:0]      ex_l0_mem_op, ex_l1_mem_op;
  wire [2:0]      ex_l0_sys_op, ex_l1_sys_op;
  wire [2:0]      ex_l0_priv_op, ex_l1_priv_op;
  wire [11:0]     ex_l0_csr_addr, ex_l1_csr_addr;
  wire            ex_l0_csr_is_imm, ex_l1_csr_is_imm;
  wire [2:0]      ex_l0_br_type, ex_l1_br_type;
  wire [1:0]      ex_l0_jump_type, ex_l1_jump_type;
  wire            ex_l0_is_word, ex_l1_is_word;
  wire            ex_l0_use_imm;
  wire            ex_l0_use_pc;
  wire [XLEN-1:0] ex_l0_fpr_src1, ex_l0_fpr_src2, ex_l0_fpr_src3;
  wire            ex_l0_fp_uses_rm, ex_l1_fp_uses_rm;
  wire            ex_slot1_is_older;
  wire [XLEN-1:0] ex_m_pc4;
  wire [3:0]      ex_s1_older_s1, ex_s1_older_s2;
  wire            ex_int_en_l0, ex_int_en_l1, ex_ma_en_l0, ex_ma_en_l1;
  wire [3:0]      ex_ma_en_l0_base, ex_ma_en_l0_wdata;
  wire            ex_l0_is_fp, ex_l0_is_sys, ex_l1_is_fp, ex_l1_is_sys, ex_l0_uses_gpr_rs2, ex_l0_writes_gpr;
  wire [4:0]      ex_l0_rs1, ex_l0_rs2, ex_l1_rs1, ex_l1_rs2;
  wire [4:0]      ex_fpr_rs1, ex_fpr_rs2, ex_fpr_rs3;
  wire [4:0]      ex_l0_seq, ex_l1_seq;
  wire            ex_valid, ex_has_ma, ex_is_serial_ma, ex_is_csr, ex_sys_or_id_exc, ex_waits_ma, ex_br_or_jal_imm1, ex_is_jalr, ex_m_is_jalr_raw;
  wire            ex_is_jump, ex_is_jump_lo, ex_is_jump_hi, ex_ext_wb_stat;
  wire            ex_addsub_lo_stat, ex_addsub_hi_stat, ex_addw_hi_stat;

  // Forwarding Selects (ID -> EX) & MA0/MA1/MA2A/MA2B Status (EX -> ID)
  wire [7:0]      fwd_sel_m_rs1_a,  fwd_sel_m_rs2_a;
  wire [7:0]      fwd_sel_m_rs1_br, fwd_sel_m_rs2_br;
  wire [7:0]      fwd_sel_m_rs1_b,  fwd_sel_m_rs2_b;
  wire [7:0]      fwd_sel_m_rs1_mul;
  wire [1:0]      fwd_sel_m_rs1_sh;
  wire [3:0]      fwd_sel_m_rs2_sh;
  wire [7:0]      fwd_sel_ma_rs1,   fwd_sel_ma_rs2;
  wire [1:0]      fwd_sel_fpr_rs1, fwd_sel_fpr_rs2, fwd_sel_fpr_rs3;
  wire            ma_s1_valid, ma_s1_is_fp, ma_s1_has_gpr_rd;
  wire [4:0]      ma_s1_rd;
  wire            ma_s2_valid, ma_s2_is_fp, ma_s2_has_gpr_rd;
  wire [4:0]      ma_s2_rd;
  wire            ma_al_valid, ma_al_is_fp, ma_al_has_gpr_rd;
  wire [4:0]      ma_al_rd;

  // EX <-> CSR Unit
  wire            csr_req_valid;
  wire [11:0]     csr_raddr;
  wire            csr_rwen;
  wire [XLEN-1:0] csr_rdata;
  wire            csr_illegal;
  wire [1:0]      priv_mode;
  wire            mstatus_mprv;
  wire [1:0]      mstatus_mpp;
  wire [1:0]      mstatus_fs;
  wire            mstatus_tvm;
  wire            mstatus_tsr;
  wire            mip_seip_sw;
  wire [2:0]      fcsr_frm;
  wire [1:0]      menvcfg_cbie;
  wire            menvcfg_cbcfe;
  wire [1:0]      senvcfg_cbie;
  wire            senvcfg_cbcfe;
  wire            cbo_inval_ill, cbo_cf_ill, fp_off, frm_bad;

  // Effective privilege modes for ITLB (always priv_mode) and DTLB (MPRV ? MPP : priv_mode in M-mode)
  assign itlb_priv_o = priv_mode;
  assign dtlb_priv_o = ((priv_mode == 2'b11) && mstatus_mprv) ? mstatus_mpp : priv_mode;

  // EX -> WB
  wire            ex_wb_l0_valid, ex_wb_l0_hold, ex_wb_l1_valid;
  wire [XLEN-1:0] ex_wb_l0_pc, ex_wb_l0_pc_plus4, ex_wb_l1_pc;
  wire [4:0]      ex_wb_l0_rd, ex_wb_l1_rd;
  wire [4:0]      ex_wb_l0_rd_id;
  wire            ex_wb_l0_hold_cap;
  wire [4:0]      ex_wb_l0_rd_hold, ex_wb_l0_rd_nonhold;
  wire [XLEN-1:0] ex_wb_l0_data, ex_wb_l1_data;
  wire            ex_wb_l0_exc, ex_wb_l1_exc;
  wire [5:0]      ex_wb_l0_cause, ex_wb_l1_cause;
  wire [XLEN-1:0] ex_wb_l0_tval, ex_wb_l1_tval;
  wire            ex_wb_l0_csr_wen;
  wire            ex_wb_l0_csr_flushes;
  wire [11:0]     ex_wb_l0_csr_addr;
  wire [XLEN-1:0] ex_wb_l0_csr_wdata;
  wire            ex_wb_l0_mret, ex_wb_l0_sret, ex_wb_l0_wfi;
  wire            ex_wb_l0_sfence, ex_wb_l0_fence_i;
  wire            ex_wb_l0_fp_fflags_wen;
  wire [4:0]      ex_wb_l0_fp_fflags;
  wire            ex_wb_l0_force_irq;
  wire [5:0]      ex_wb_l0_force_irq_cause;
  wire            ex_wb_l0_force_irq_deleg;
  wire            ex_ma_busy;
  wire            ex_wb_l1_writes_fpr;
  wire            ex_wb_slot1_older;

  // WB -> RegFile Commit
  wire            rf_wen_p0, rf_wen_p1;
  wire [4:0]      rf_waddr_p0, rf_waddr_p1;
  wire [XLEN-1:0] rf_wdata_p0, rf_wdata_p1;
  wire            wb_fpr_load_wen;
  wire            wb_fpr_wen;
  wire [4:0]      wb_fpr_waddr;
  wire [XLEN-1:0] wb_fpr_wdata;
  wire            wb_fp_fflags_wen;
  wire [4:0]      wb_fp_fflags;

  // WB -> CSR Unit Commit
  wire            wb_csr_commit_wen;
  wire            wb_csr_commit_flushes;
  wire [11:0]     wb_csr_commit_addr;
  wire [XLEN-1:0] wb_csr_commit_wdata;
  wire [1:0]      wb_retired_cnt;
  wire            wb_mret_valid, wb_sret_valid, wb_wfi_valid, wb_sfence_valid;

  // --------------------------------------------------------------------------
  // Stage 1: IF1
  // --------------------------------------------------------------------------
  sukuna_stage_if1 #(
    .HART_ID    (HART_ID),
    .XLEN       (XLEN),
    .VADDR_WIDTH(VADDR_WIDTH),
    .PADDR_WIDTH(PADDR_WIDTH),
    .RESET_PC   (RESET_PC)
  ) u_if1 (
    .clk_i            (clk_i),
    .rst_ni           (rst_ni),
    .stall_i          (stall_if1),
    .stall_n_i        (stall_if1_n),
    .l1i_miss_i       (l1i_miss_i),
    .if2_stall_req_i  (if2_stall_req),
    .flush_i          (sync_flush_if1),
    .redirect_pc_i    (if1_redirect_pc),
    .wfi_sleep_i      (wfi_sleep),
    .itlb_req_valid_o (itlb_req_valid_o),
    .itlb_req_valid_nostall_o(itlb_req_valid_nostall_o),
    .itlb_vaddr_w_o   (itlb_vaddr_w_o),
    .itlb_hit_i       (itlb_hit_i),
    .itlb_fetch_ok_i  (itlb_fetch_ok_i),
    .itlb_paddr_w_i   (itlb_paddr_w_i),
    .itlb_fault_i     (itlb_fault_i),
    .itlb_acc_fault_i (itlb_acc_fault_i),
    .l1i_req_valid_o  (l1i_req_valid_o),
    .l1i_paddr_w_o    (l1i_paddr_w_o),
    .if1_valid_o      (if1_valid),
    .if1_pc_o         (if1_pc),
    .if1_odd_o        (if1_odd),
    .if1_fault_o      (if1_fault),
    .if1_acc_fault_o  (if1_acc_fault)
  );

  // --------------------------------------------------------------------------
  // Stage 2: IF2
  // --------------------------------------------------------------------------
  sukuna_stage_if2 #(
    .HART_ID (HART_ID),
    .XLEN    (XLEN),
    .RESET_PC(RESET_PC)
  ) u_if2 (
    .clk_i               (clk_i),
    .rst_ni              (rst_ni),
    .stall_i             (stall_if2),
    .stall_n_i           (stall_if2_n),
    .ex_stall_n_i        (ex_stall_n),
    .flush_i             (flush_if2_combined),
    .id_can_pair_inv_i   (id_can_pair_inv),
    .if1_valid_i         (if1_valid),
    .if1_pc_i            (if1_pc),
    .if1_odd_i           (if1_odd),
    .if1_fault_i         (if1_fault),
    .if1_acc_fault_i     (if1_acc_fault),
    .l1i_resp_valid_i    (l1i_resp_valid_i),
    .l1i_inst_i          (l1i_inst_i),
    .l1i_meta_i          (l1i_meta_i),
    .l1i_err_i           (l1i_err_i),
    .l1i_miss_i          (l1i_miss_i),
    .l1i_is_miss_i       (l1i_is_miss_i),
    .if2_stall_req_o     (if2_stall_req),
    .if2_valid0_o        (if2_valid0),
    .if2_pc0_o           (if2_pc0),
    .if2_inst0_o         (if2_inst0),
    .if2_fault0_o        (if2_fault0),
    .if2_acc_fault0_o    (if2_acc_fault0),
    .if2_s0_miss_o       (if2_s0_miss),
    .if2_valid1_o        (if2_valid1),
    .if2_pc1_o           (if2_pc1),
    .if2_inst1_o         (if2_inst1),
    .if2_fault1_o        (if2_fault1),
    .if2_acc_fault1_o    (if2_acc_fault1),
    .if2_s1_miss_o       (if2_s1_miss),
    .if2_slot1_is_older_o(if2_slot1_is_older),
    .if2_can_pair_even_o (if2_can_pair_even),
    .if2_s0_is_fma_o     (if2_s0_is_fma),
    .if2_s1_is_fma_o     (if2_s1_is_fma),
    .if2_s0_ugpr1_o      (if2_s0_ugpr1),
    .if2_s0_ugpr2_o      (if2_s0_ugpr2),
    .if2_s1_ugpr1_o      (if2_s1_ugpr1),
    .if2_s1_ugpr2_o      (if2_s1_ugpr2),
    .if2_s0_ufpr1_o      (if2_s0_ufpr1),
    .if2_s0_ufpr2_o      (if2_s0_ufpr2),
    .if2_s1_ufpr1_o      (if2_s1_ufpr1),
    .if2_s1_ufpr2_o      (if2_s1_ufpr2)
  );

  // --------------------------------------------------------------------------
  // Register Files (GPR 2W4R LVT LUTRAM & FPR 1W2R LUTRAM)
  // --------------------------------------------------------------------------
  sukuna_regfile #(
    .XLEN(XLEN)
  ) u_regfile (
    .clk_i          (clk_i),
    .rst_ni         (rst_ni),
    .raddr_s0_rs1_i (rf_raddr_l0_rs1),
    .rdata_s0_rs1_o (rf_rdata_l0_rs1),
    .raddr_s0_rs2_i (rf_raddr_l0_rs2),
    .rdata_s0_rs2_o (rf_rdata_l0_rs2),
    .raddr_s1_rs1_i (rf_raddr_l1_rs1),
    .rdata_s1_rs1_o (rf_rdata_l1_rs1),
    .raddr_s1_rs2_i (rf_raddr_l1_rs2),
    .rdata_s1_rs2_o (rf_rdata_l1_rs2),
    .wen_p0_i       (rf_wen_p0),
    .waddr_p0_i     (rf_waddr_p0),
    .wdata_p0_i     (rf_wdata_p0),
    .wen_p1_i       (rf_wen_p1),
    .waddr_p1_i     (rf_waddr_p1),
    .wdata_p1_i     (rf_wdata_p1)
  );

  sukuna_fregfile #(
    .XLEN(XLEN)
  ) u_fregfile (
    .clk_i         (clk_i),
    .rst_ni        (rst_ni),
    .raddr_s0_rs1_i(fpr_raddr_s0_rs1),
    .rdata_s0_rs1_o(fpr_rdata_s0_rs1),
    .raddr_s0_rs2_i(fpr_raddr_s0_rs2),
    .rdata_s0_rs2_o(fpr_rdata_s0_rs2),
    .raddr_s1_rs1_i(fpr_raddr_s1_rs1),
    .rdata_s1_rs1_o(fpr_rdata_s1_rs1),
    .raddr_s1_rs2_i(fpr_raddr_s1_rs2),
    .rdata_s1_rs2_o(fpr_rdata_s1_rs2),
    .wen_i         (wb_fpr_wen),
    .waddr_i       (wb_fpr_waddr),
    .wdata_i       (wb_fpr_wdata)
  );

  // --------------------------------------------------------------------------
  // Stage 3: ID (Unified Decode + RF Read + WB Bypass + FWD Pre-Decode)
  // --------------------------------------------------------------------------
  sukuna_stage_id #(
    .XLEN(XLEN)
  ) u_id (
    .clk_i                (clk_i),
    .rst_ni               (rst_ni),
    .stall_i              (stall_id),
    .stall_n_i            (ex_stall_n),
    .flush_i              (flush_id),
    .id_can_pair_inv_o    (id_can_pair_inv),
    .id_wait_entry_o      (id_wait_entry),
    .if2_valid0_i         (if2_valid0),
    .if2_pc0_i            (if2_pc0),
    .if2_inst0_i          (if2_inst0),
    .if2_fault0_i         (if2_fault0),
    .if2_acc_fault0_i     (if2_acc_fault0),
    .if2_s0_miss_i        (if2_s0_miss),
    .if2_valid1_i         (if2_valid1),
    .if2_pc1_i            (if2_pc1),
    .if2_inst1_i          (if2_inst1),
    .if2_fault1_i         (if2_fault1),
    .if2_acc_fault1_i     (if2_acc_fault1),
    .if2_s1_miss_i        (if2_s1_miss),
    .if2_slot1_is_older_i (if2_slot1_is_older),
    .if2_can_pair_even_i  (if2_can_pair_even),
    .if2_s0_is_fma_i      (if2_s0_is_fma),
    .if2_s1_is_fma_i      (if2_s1_is_fma),
    .if2_s0_ugpr1_i       (if2_s0_ugpr1),
    .if2_s0_ugpr2_i       (if2_s0_ugpr2),
    .if2_s1_ugpr1_i       (if2_s1_ugpr1),
    .if2_s1_ugpr2_i       (if2_s1_ugpr2),
    .if2_s0_ufpr1_i       (if2_s0_ufpr1),
    .if2_s0_ufpr2_i       (if2_s0_ufpr2),
    .if2_s1_ufpr1_i       (if2_s1_ufpr1),
    .if2_s1_ufpr2_i       (if2_s1_ufpr2),
    .rf_raddr_l0_rs1_o    (rf_raddr_l0_rs1),
    .rf_raddr_l0_rs2_o    (rf_raddr_l0_rs2),
    .rf_raddr_l1_rs1_o    (rf_raddr_l1_rs1),
    .rf_raddr_l1_rs2_o    (rf_raddr_l1_rs2),
    .fpr_raddr_s0_rs1_o   (fpr_raddr_s0_rs1),
    .fpr_raddr_s0_rs2_o   (fpr_raddr_s0_rs2),
    .fpr_raddr_s1_rs1_o   (fpr_raddr_s1_rs1),
    .fpr_raddr_s1_rs2_o   (fpr_raddr_s1_rs2),
    .rf_rdata_l0_rs1_i    (rf_rdata_l0_rs1),
    .rf_rdata_l0_rs2_i    (rf_rdata_l0_rs2),
    .rf_rdata_l1_rs1_i    (rf_rdata_l1_rs1),
    .rf_rdata_l1_rs2_i    (rf_rdata_l1_rs2),
    .fpr_rdata_s0_rs1_i   (fpr_rdata_s0_rs1),
    .fpr_rdata_s0_rs2_i   (fpr_rdata_s0_rs2),
    .fpr_rdata_s1_rs1_i   (fpr_rdata_s1_rs1),
    .fpr_rdata_s1_rs2_i   (fpr_rdata_s1_rs2),
    .fwd_ex_fpr_val_i     (fp_r_we || (ex_wb_l1_valid && ex_wb_l1_writes_fpr)),
    .fwd_ex_fpr_rd_i      (fp_r_we ? fp_r_rd   : ex_wb_l1_rd),
    .fwd_ex_fpr_data_i    (fp_r_we ? fp_r_data : ex_wb_l1_data),
    .fwd_wb_l0_val_i      (ex_wb_l0_valid),
    .fwd_wb_l0_hold_i     (ex_wb_l0_hold),
    .fwd_wb_l0_rd_i       (ex_wb_l0_rd_id),
    .fwd_wb_l0_data_i     (ex_wb_l0_data),
    .fwd_wb_l1_val_i      (ex_wb_l1_valid && !ex_wb_l1_writes_fpr),
    .fwd_wb_l1_rd_i       (ex_wb_l1_rd),
    .fwd_wb_l1_data_i     (ex_wb_l1_data),
    .ex_wb_slot1_older_i  (ex_wb_slot1_older),
    .ma_s1_valid_i        (ma_s1_valid),
    .ma_s1_rd_i           (ma_s1_rd),
    .ma_s1_is_fp_i        (ma_s1_is_fp),
    .ma_s1_has_gpr_rd_i   (ma_s1_has_gpr_rd),
    .ma_s2_valid_i        (ma_s2_valid),
    .ma_s2_rd_i           (ma_s2_rd),
    .ma_s2_is_fp_i        (ma_s2_is_fp),
    .ma_s2_has_gpr_rd_i   (ma_s2_has_gpr_rd),
    .ma_al_valid_i        (ma_al_valid),
    .ma_al_rd_i           (ma_al_rd),
    .ma_al_is_fp_i        (ma_al_is_fp),
    .ma_al_has_gpr_rd_i   (ma_al_has_gpr_rd),
    .fpr_pend_i           (fpr_pend),
    .fp_m_i               (fp_fpr_slot_i[0]),
    .fp_m_rd_i            (fp_resp_rd_i),
    .id_fp_wait_o         (id_fp_wait),
    .id_fp_load_o         (id_fp_load),
    .ex_fp_load_o         (ex_fp_load),
    .ex_l0_valid_o        (ex_l0_valid),
    .ex_l0_pc_o           (ex_l0_pc),
    .ex_l0_inst_o         (ex_l0_inst),
    .ex_l0_fetch_fault_o  (ex_l0_fetch_fault),
    .ex_l0_acc_fault_o    (ex_l0_acc_fault),
    .ex_l0_illegal_o      (ex_l0_illegal),
    .ex_l0_is_fp_mem_o    (ex_l0_is_fp_mem),
    .ex_l0_rd_o           (ex_l0_rd),
    .ex_l0_src1_o         (ex_l0_src1),
    .ex_l0_src2_o         (ex_l0_src2),
    .ex_l0_imm_o          (ex_l0_imm),
    .ex_l0_alu_op_o       (ex_l0_alu_op),
    .ex_l0_mem_op_o       (ex_l0_mem_op),
    .ex_l0_sys_op_o       (ex_l0_sys_op),
    .ex_l0_priv_op_o      (ex_l0_priv_op),
    .ex_l0_csr_addr_o     (ex_l0_csr_addr),
    .ex_l0_csr_is_imm_o   (ex_l0_csr_is_imm),
    .ex_l0_br_type_o      (ex_l0_br_type),
    .ex_l0_jump_type_o    (ex_l0_jump_type),
    .ex_l0_is_word_o      (ex_l0_is_word),
    .ex_l0_use_imm_o      (ex_l0_use_imm),
    .ex_l0_use_pc_o       (ex_l0_use_pc),
    .ex_l0_fpr_src1_o     (ex_l0_fpr_src1),
    .ex_l0_fpr_src2_o     (ex_l0_fpr_src2),
    .ex_l0_fpr_src3_o     (ex_l0_fpr_src3),
    .ex_l0_fp_uses_rm_o   (ex_l0_fp_uses_rm),
    .ex_l1_valid_o        (ex_l1_valid),
    .ex_l1_pc_o           (ex_l1_pc),
    .ex_l1_inst_o         (ex_l1_inst),
    .ex_l1_fetch_fault_o  (ex_l1_fetch_fault),
    .ex_l1_acc_fault_o    (ex_l1_acc_fault),
    .ex_l1_illegal_o      (ex_l1_illegal),
    .ex_l1_is_fp_mem_o    (ex_l1_is_fp_mem),
    .ex_l1_rd_o           (ex_l1_rd),
    .ex_l1_src1_o         (ex_l1_src1),
    .ex_l1_src2_o         (ex_l1_src2),
    .ex_l1_imm_o          (ex_l1_imm),
    .ex_l1_alu_op_o       (ex_l1_alu_op),
    .ex_l1_mem_op_o       (ex_l1_mem_op),
    .ex_l1_sys_op_o       (ex_l1_sys_op),
    .ex_l1_priv_op_o      (ex_l1_priv_op),
    .ex_l1_csr_addr_o     (ex_l1_csr_addr),
    .ex_l1_csr_is_imm_o   (ex_l1_csr_is_imm),
    .ex_l1_br_type_o      (ex_l1_br_type),
    .ex_l1_jump_type_o    (ex_l1_jump_type),
    .ex_l1_is_word_o      (ex_l1_is_word),
    .ex_l1_fp_uses_rm_o   (ex_l1_fp_uses_rm),
    .ex_slot1_is_older_o  (ex_slot1_is_older),
    .ex_m_pc4_o           (ex_m_pc4),
    .ex_s1_older_s1_o     (ex_s1_older_s1),
    .ex_s1_older_s2_o     (ex_s1_older_s2),
    .ex_int_en_l0_o       (ex_int_en_l0),
    .ex_int_en_l1_o       (ex_int_en_l1),
    .ex_ma_en_l0_o        (ex_ma_en_l0),
    .ex_ma_en_l0_base_o   (ex_ma_en_l0_base),
    .ex_ma_en_l0_wdata_o  (ex_ma_en_l0_wdata),
    .ex_ma_en_l1_o        (ex_ma_en_l1),
    .ex_l0_is_fp_o        (ex_l0_is_fp),
    .ex_l0_is_sys_o       (ex_l0_is_sys),
    .ex_l1_is_fp_o        (ex_l1_is_fp),
    .ex_l1_is_sys_o       (ex_l1_is_sys),
    .ex_l0_uses_gpr_rs2_o (ex_l0_uses_gpr_rs2),
    .ex_l0_writes_gpr_o   (ex_l0_writes_gpr),
    .ex_l0_rs1_o          (ex_l0_rs1),
    .ex_l0_rs2_o          (ex_l0_rs2),
    .ex_l1_rs1_o          (ex_l1_rs1),
    .ex_l1_rs2_o          (ex_l1_rs2),
    .ex_fpr_rs1_o         (ex_fpr_rs1),
    .ex_fpr_rs2_o         (ex_fpr_rs2),
    .ex_fpr_rs3_o         (ex_fpr_rs3),
    .ex_fwd_sel_m_rs1_a_o  (fwd_sel_m_rs1_a),
    .ex_fwd_sel_m_rs2_a_o  (fwd_sel_m_rs2_a),
    .ex_fwd_sel_m_rs1_br_o (fwd_sel_m_rs1_br),
    .ex_fwd_sel_m_rs2_br_o (fwd_sel_m_rs2_br),
    .ex_fwd_sel_m_rs1_b_o  (fwd_sel_m_rs1_b),
    .ex_fwd_sel_m_rs2_b_o  (fwd_sel_m_rs2_b),
    .ex_fwd_sel_m_rs1_mul_o(fwd_sel_m_rs1_mul),
    .ex_fwd_sel_m_rs1_sh_o (fwd_sel_m_rs1_sh),
    .ex_fwd_sel_m_rs2_sh_o (fwd_sel_m_rs2_sh),
    .ex_fwd_sel_ma_rs1_o   (fwd_sel_ma_rs1),
    .ex_fwd_sel_ma_rs2_o   (fwd_sel_ma_rs2),
    .ex_fwd_sel_fpr_rs1_o  (fwd_sel_fpr_rs1),
    .ex_fwd_sel_fpr_rs2_o  (fwd_sel_fpr_rs2),
    .ex_fwd_sel_fpr_rs3_o  (fwd_sel_fpr_rs3),
    .ex_l0_seq_o          (ex_l0_seq),
    .ex_l1_seq_o          (ex_l1_seq),
    .ex_valid_o           (ex_valid),
    .ex_has_ma_o          (ex_has_ma),
    .ex_is_serial_ma_o    (ex_is_serial_ma),
    .ex_is_csr_o          (ex_is_csr),
    .ex_sys_or_id_exc_o   (ex_sys_or_id_exc),
    .ex_waits_ma_o        (ex_waits_ma),
    .ex_br_or_jal_imm1_o  (ex_br_or_jal_imm1),
    .ex_is_jalr_o         (ex_is_jalr),
    .ex_m_is_jalr_raw_o   (ex_m_is_jalr_raw),
    .ex_is_jump_o         (ex_is_jump),
    .ex_is_jump_lo_o      (ex_is_jump_lo),
    .ex_is_jump_hi_o      (ex_is_jump_hi),
    .ex_ext_wb_stat_o     (ex_ext_wb_stat),
    .ex_addsub_lo_stat_o  (ex_addsub_lo_stat),
    .ex_addsub_hi_stat_o  (ex_addsub_hi_stat),
    .ex_addw_hi_stat_o    (ex_addw_hi_stat),
    .ex_fp_int_o          (ex_fp_int),
    .ex_fflags_csr_o      (ex_fflags_csr),
    .ex_instret_csr_o     (ex_instret_csr)
  );

  // --------------------------------------------------------------------------
  // Stage 4: EX (Execution Stage)
  // --------------------------------------------------------------------------
  sukuna_stage_ex #(
    .XLEN       (XLEN),
    .VADDR_WIDTH(VADDR_WIDTH),
    .PADDR_WIDTH(PADDR_WIDTH)
  ) u_stage_ex (
    .clk_i                 (clk_i),
    .rst_ni                (rst_ni),
    .stall_i               (stall_ex),
    .flush_i               (flush_ex),
    .flush_pipe_i          (flush_id),
    .trap_flush_i          (trap_flush),
    .l0_valid_i            (ex_l0_valid),
    .l0_pc_i               (ex_l0_pc),
    .l0_inst_i             (ex_l0_inst),
    .l0_fetch_fault_i      (ex_l0_fetch_fault),
    .l0_acc_fault_i        (ex_l0_acc_fault),
    .l0_illegal_i          (ex_l0_illegal),
    .l0_is_fp_mem_i        (ex_l0_is_fp_mem),
    .l0_rd_i               (ex_l0_rd),
    .l0_src1_i             (ex_l0_src1),
    .l0_src2_i             (ex_l0_src2),
    .l0_imm_i              (ex_l0_imm),
    .l0_alu_op_i           (ex_l0_alu_op),
    .l0_mem_op_i           (ex_l0_mem_op),
    .l0_sys_op_i           (ex_l0_sys_op),
    .l0_priv_op_i          (ex_l0_priv_op),
    .l0_csr_addr_i         (ex_l0_csr_addr),
    .l0_csr_is_imm_i       (ex_l0_csr_is_imm),
    .l0_br_type_i          (ex_l0_br_type),
    .l0_jump_type_i        (ex_l0_jump_type),
    .l0_is_word_i          (ex_l0_is_word),
    .l0_use_imm_i          (ex_l0_use_imm),
    .l0_use_pc_i           (ex_l0_use_pc),
    .l1_valid_i            (ex_l1_valid),
    .l1_pc_i               (ex_l1_pc),
    .l1_inst_i             (ex_l1_inst),
    .l1_fetch_fault_i      (ex_l1_fetch_fault),
    .l1_acc_fault_i        (ex_l1_acc_fault),
    .l1_illegal_i          (ex_l1_illegal),
    .l1_is_fp_mem_i        (ex_l1_is_fp_mem),
    .l1_rd_i               (ex_l1_rd),
    .l1_src1_i             (ex_l1_src1),
    .l1_src2_i             (ex_l1_src2),
    .l1_imm_i              (ex_l1_imm),
    .l1_alu_op_i           (ex_l1_alu_op),
    .l1_mem_op_i           (ex_l1_mem_op),
    .l1_sys_op_i           (ex_l1_sys_op),
    .l1_priv_op_i          (ex_l1_priv_op),
    .l1_csr_addr_i         (ex_l1_csr_addr),
    .l1_csr_is_imm_i       (ex_l1_csr_is_imm),
    .l1_br_type_i          (ex_l1_br_type),
    .l1_jump_type_i        (ex_l1_jump_type),
    .l1_is_word_i          (ex_l1_is_word),
    .l1_fp_uses_rm_i       (ex_l1_fp_uses_rm),
    .l0_rs1_i              (ex_l0_rs1),
    .l0_rs2_i              (ex_l0_rs2),
    .l1_rs1_i              (ex_l1_rs1),
    .l1_rs2_i              (ex_l1_rs2),
    .fpr_rs1_i             (ex_fpr_rs1),
    .fpr_rs2_i             (ex_fpr_rs2),
    .fpr_rs3_i             (ex_fpr_rs3),
    .id_wait_entry_i       (id_wait_entry),
    .ex_fp_int_i           (ex_fp_int),
    .ex_fflags_csr_i       (ex_fflags_csr),
    .ex_instret_csr_i      (ex_instret_csr),
    .id_fp_wait_i          (id_fp_wait),
    .id_fp_load_i          (id_fp_load),
    .ex_fp_load_i          (ex_fp_load),
    .slot1_is_older_i      (ex_slot1_is_older),
    .ex_m_pc4_i            (ex_m_pc4),
    .redirect_pc_i         (redirect_pc_q),
    .s1_older_s1_i         (ex_s1_older_s1),
    .s1_older_s2_i         (ex_s1_older_s2),
    .int_en_l0_i           (ex_int_en_l0),
    .int_en_l1_i           (ex_int_en_l1),
    .ma_en_l0_i            (ex_ma_en_l0),
    .ma_en_l0_base_i       (ex_ma_en_l0_base),
    .ma_en_l0_wdata_i      (ex_ma_en_l0_wdata),
    .ma_en_l1_i            (ex_ma_en_l1),
    .l0_is_fp_i            (ex_l0_is_fp),
    .l0_is_sys_i           (ex_l0_is_sys),
    .l1_is_fp_i            (ex_l1_is_fp),
    .l1_is_sys_i           (ex_l1_is_sys),
    .l0_uses_gpr_rs2_i     (ex_l0_uses_gpr_rs2),
    .l0_writes_gpr_i       (ex_l0_writes_gpr),
    .l0_seq_i              (ex_l0_seq),
    .l1_seq_i              (ex_l1_seq),
    .ex_valid_i            (ex_valid),
    .ex_has_ma_i           (ex_has_ma),
    .ex_is_serial_ma_i     (ex_is_serial_ma),
    .ex_is_csr_i           (ex_is_csr),
    .ex_sys_or_id_exc_i    (ex_sys_or_id_exc),
    .ex_waits_ma_i         (ex_waits_ma),
    .ex_br_or_jal_imm1_i   (ex_br_or_jal_imm1),
    .ex_is_jalr_i          (ex_is_jalr),
    .ex_m_is_jalr_raw_i    (ex_m_is_jalr_raw),
    .ex_is_jump_i          (ex_is_jump),
    .ex_is_jump_lo_i       (ex_is_jump_lo),
    .ex_is_jump_hi_i       (ex_is_jump_hi),
    .ex_ext_wb_stat_i      (ex_ext_wb_stat),
    .ex_addsub_lo_stat_i   (ex_addsub_lo_stat),
    .ex_addsub_hi_stat_i   (ex_addsub_hi_stat),
    .ex_addw_hi_stat_i     (ex_addw_hi_stat),
    .fpr_src1_i            (ex_l0_fpr_src1),
    .fpr_src2_i            (ex_l0_fpr_src2),
    .fpr_src3_i            (ex_l0_fpr_src3),
    .l0_fp_uses_rm_i       (ex_l0_fp_uses_rm),
    .fp_req_valid_o        (fp_req_valid_o),
    .fp_req_block_o        (fp_req_block_o),
    .fp_req_len_o          (fp_req_len_o),
    .fp_req_rd_o           (fp_req_rd_o),
    .fp_req_funct7_o       (fp_req_funct7_o),
    .fp_req_funct3_o       (fp_req_funct3_o),
    .fp_req_rs2_o          (fp_req_rs2_o),
    .fp_req_fpr1_o         (fp_req_fpr1_o),
    .fp_req_fpr2_o         (fp_req_fpr2_o),
    .fp_req_fpr3_o         (fp_req_fpr3_o),
    .fp_req_gpr1_o         (fp_req_gpr1_o),
    .fp_req_ready_i        (fp_req_ready_i),
    .fp_resp_valid_i       (fp_resp_valid_i),
    .fp_resp_data_i        (fp_resp_data_i),
    .fp_resp_wfpr_i        (fp_resp_wfpr_i),
    .fp_resp_wgpr_i        (fp_resp_wgpr_i),
    .fp_resp_fflags_i      (fp_resp_fflags_i),
    .fp_resp_rd_i          (fp_resp_rd_i),
    .fp_fpr_slot_i         (fp_fpr_slot_i),
    .fpr_pend_o            (fpr_pend),
    .fp_r_we_o             (fp_r_we),
    .fp_r_rd_o             (fp_r_rd),
    .fp_r_data_o           (fp_r_data),
    .fp_r_fflags_wen_o     (fp_r_fflags_wen),
    .fp_r_fflags_o         (fp_r_fflags),
    .fp_retire_o           (fp_retire),
    .csr_req_valid_o       (csr_req_valid),
    .csr_raddr_o           (csr_raddr),
    .csr_rwen_o            (csr_rwen),
    .csr_rdata_i           (csr_rdata),
    .csr_illegal_i         (csr_illegal),
    .priv_mode_i           (priv_mode),
    .mstatus_fs_i          (mstatus_fs),
    .mstatus_tvm_i         (mstatus_tvm),
    .mstatus_tsr_i         (mstatus_tsr),
    .mip_seip_sw_i         (mip_seip_sw),
    .fcsr_frm_i            (fcsr_frm),
    .menvcfg_cbie_i        (menvcfg_cbie),
    .menvcfg_cbcfe_i       (menvcfg_cbcfe),
    .senvcfg_cbie_i        (senvcfg_cbie),
    .senvcfg_cbcfe_i       (senvcfg_cbcfe),
    .cbo_inval_ill_i       (cbo_inval_ill),
    .cbo_cf_ill_i          (cbo_cf_ill),
    .fp_off_i              (fp_off),
    .frm_bad_i             (frm_bad),
    .interrupt_pending_i   (interrupt_pending),
    .interrupt_cause_i     (interrupt_cause),
    .interrupt_deleg_i     (interrupt_deleg),
    .branch_mispredict_o   (branch_mispredict),
    .br_redirect_valid_o   (br_redirect_valid),
    .br_flush_pipe_o       (br_flush_pipe),
    .branch_target_o       (branch_target),
    .ex_stall_o            (ex_stall),
    .ex_stall_n_o          (ex_stall_n),
    .l1i_stall_early_o     (l1i_stall_early),
    .l1i_stall_ma_pipe_o   (l1i_stall_ma_pipe),
    .l1i_ma_busy_o         (l1i_ma_busy),
    .l1i_stall_on_busy_o   (l1i_stall_on_busy),
    .l1i_stall_dyn_o       (l1i_stall_dyn),
    .dtlb_lookup_valid_o   (dtlb_lookup_valid_o),
    .dtlb_is_store_o       (dtlb_is_store_o),
    .dtlb_vaddr_w_o        (dtlb_vaddr_w_o),
    .dtlb_hit_i            (dtlb_hit_i),
    .dtlb_paddr_w_i        (dtlb_paddr_w_i),
    .dtlb_is_uncached_i    (dtlb_is_uncached_i),
    .dtlb_cached_ok_i      (dtlb_cached_ok_i),
    .dtlb_fault_i          (dtlb_fault_i),
    .dtlb_acc_fault_i      (dtlb_acc_fault_i),
    .l1d_req_valid_o       (l1d_req_valid_o),
    .l1d_req_write_o       (l1d_req_write_o),
    .l1d_req_op_o          (l1d_req_op_o),
    .l1d_req_byte_en_o     (l1d_req_byte_en_o),
    .l1d_paddr_w_o         (l1d_paddr_w_o),
    .l1d_wdata_o           (l1d_wdata_o),
    .l1d_cancel_req_o      (l1d_cancel_req_o),
    .l1d_req_ready_i       (l1d_req_ready_i),
    .l1d_resp_valid_i      (l1d_resp_valid_i),
    .l1d_rdata_i           (l1d_rdata_i),
    .l1d_resp_err_i        (l1d_resp_err_i),
    .l1d_done_i            (l1d_done_i),
    .l1d_err_next_i        (l1d_err_next_i),
    .l1d_sbuf_empty_i      (l1d_sbuf_empty_i),
    .snoop_inv_valid_i     (snoop_inv_valid_i),
    .snoop_inv_paddr_w_i   (snoop_inv_paddr_w_i),
    .uncached_req_valid_o  (uncached_req_valid_o),
    .uncached_req_write_o  (uncached_req_write_o),
    .uncached_req_op_o     (uncached_req_op_o),
    .uncached_req_byte_en_o(uncached_req_byte_en_o),
    .uncached_req_paddr_w_o(uncached_req_paddr_w_o),
    .uncached_req_wdata_o  (uncached_req_wdata_o),
    .uncached_req_ready_i  (uncached_req_ready_i),
    .uncached_resp_valid_i (uncached_resp_valid_i),
    .uncached_resp_rdata_i (uncached_resp_rdata_i),
    .uncached_resp_err_i   (uncached_resp_err_i),
    .cbo_req_valid_o       (cbo_req_valid_o),
    .cbo_req_op_o          (cbo_req_op_o),
    .cbo_paddr_w_o         (cbo_paddr_w_o),
    .cbo_req_ready_i       (cbo_req_ready_i),
    .cbo_resp_valid_i      (cbo_resp_valid_i),
    .ex_wb_l0_valid_o      (ex_wb_l0_valid),
    .ex_wb_l0_hold_o       (ex_wb_l0_hold),
    .ex_wb_l0_pc_o         (ex_wb_l0_pc),
    .ex_wb_l0_pc_plus4_o   (ex_wb_l0_pc_plus4),
    .ex_wb_l0_rd_o         (ex_wb_l0_rd),
    .ex_wb_l0_rd_id_o      (ex_wb_l0_rd_id),
    .ex_wb_l0_hold_cap_o   (ex_wb_l0_hold_cap),
    .ex_wb_l0_rd_hold_o    (ex_wb_l0_rd_hold),
    .ex_wb_l0_rd_nonhold_o (ex_wb_l0_rd_nonhold),
    .ex_wb_l0_data_o       (ex_wb_l0_data),
    .ex_wb_l0_exc_o        (ex_wb_l0_exc),
    .ex_wb_l0_cause_o      (ex_wb_l0_cause),
    .ex_wb_l0_tval_o       (ex_wb_l0_tval),
    .ex_wb_l0_csr_wen_o    (ex_wb_l0_csr_wen),
    .ex_wb_l0_csr_flushes_o(ex_wb_l0_csr_flushes),
    .ex_wb_l0_csr_addr_o   (ex_wb_l0_csr_addr),
    .ex_wb_l0_csr_wdata_o  (ex_wb_l0_csr_wdata),
    .ex_wb_l0_mret_o       (ex_wb_l0_mret),
    .ex_wb_l0_sret_o       (ex_wb_l0_sret),
    .ex_wb_l0_wfi_o        (ex_wb_l0_wfi),
    .ex_wb_l0_sfence_o     (ex_wb_l0_sfence),
    .ex_wb_l0_fence_i_o    (ex_wb_l0_fence_i),
    .ex_wb_l0_fp_fflags_wen_o(ex_wb_l0_fp_fflags_wen),
    .ex_wb_l0_fp_fflags_o  (ex_wb_l0_fp_fflags),
    .ex_wb_l0_force_irq_o  (ex_wb_l0_force_irq),
    .ex_wb_l0_force_irq_cause_o(ex_wb_l0_force_irq_cause),
    .ex_wb_l0_force_irq_deleg_o(ex_wb_l0_force_irq_deleg),
    .ma_busy_o             (ex_ma_busy),
    .ex_wb_l1_valid_o      (ex_wb_l1_valid),
    .ex_wb_l1_pc_o         (ex_wb_l1_pc),
    .ex_wb_l1_rd_o         (ex_wb_l1_rd),
    .ex_wb_l1_data_o       (ex_wb_l1_data),
    .ex_wb_l1_exc_o        (ex_wb_l1_exc),
    .ex_wb_l1_cause_o      (ex_wb_l1_cause),
    .ex_wb_l1_tval_o       (ex_wb_l1_tval),
    .ex_wb_l1_writes_fpr_o (ex_wb_l1_writes_fpr),
    .ex_wb_slot1_older_o   (ex_wb_slot1_older),
    .fwd_sel_m_rs1_a_i     (fwd_sel_m_rs1_a),
    .fwd_sel_m_rs2_a_i     (fwd_sel_m_rs2_a),
    .fwd_sel_m_rs1_br_i    (fwd_sel_m_rs1_br),
    .fwd_sel_m_rs2_br_i    (fwd_sel_m_rs2_br),
    .fwd_sel_m_rs1_b_i     (fwd_sel_m_rs1_b),
    .fwd_sel_m_rs2_b_i     (fwd_sel_m_rs2_b),
    .fwd_sel_m_rs1_mul_i   (fwd_sel_m_rs1_mul),
    .fwd_sel_m_rs1_sh_i    (fwd_sel_m_rs1_sh),
    .fwd_sel_m_rs2_sh_i    (fwd_sel_m_rs2_sh),
    .fwd_sel_ma_rs1_i      (fwd_sel_ma_rs1),
    .fwd_sel_ma_rs2_i      (fwd_sel_ma_rs2),
    .fwd_sel_fpr_rs1_i     (fwd_sel_fpr_rs1),
    .fwd_sel_fpr_rs2_i     (fwd_sel_fpr_rs2),
    .fwd_sel_fpr_rs3_i     (fwd_sel_fpr_rs3),
    .ma_s1_valid_o         (ma_s1_valid),
    .ma_s1_rd_o            (ma_s1_rd),
    .ma_s1_is_fp_o         (ma_s1_is_fp),
    .ma_s1_has_gpr_rd_o    (ma_s1_has_gpr_rd),
    .ma_s2_valid_o         (ma_s2_valid),
    .ma_s2_rd_o            (ma_s2_rd),
    .ma_s2_is_fp_o         (ma_s2_is_fp),
    .ma_s2_has_gpr_rd_o    (ma_s2_has_gpr_rd),
    .ma_al_valid_o         (ma_al_valid),
    .ma_al_rd_o            (ma_al_rd),
    .ma_al_is_fp_o         (ma_al_is_fp),
    .ma_al_has_gpr_rd_o    (ma_al_has_gpr_rd)
  );

  // --------------------------------------------------------------------------
  // Stage 5: WB (Writeback / Commit Stage)
  // --------------------------------------------------------------------------
  sukuna_stage_wb #(
    .XLEN(XLEN)
  ) u_wb (
    .clk_i              (clk_i),
    .rst_ni             (rst_ni),
    .l0_valid_i         (ex_wb_l0_valid),
    .l0_hold_i          (ex_wb_l0_hold),
    .l0_pc_i            (ex_wb_l0_pc),
    .l0_rd_i            (ex_wb_l0_rd),
    .l0_hold_cap_i      (ex_wb_l0_hold_cap),
    .l0_rd_hold_i       (ex_wb_l0_rd_hold),
    .l0_rd_nonhold_i    (ex_wb_l0_rd_nonhold),
    .l0_data_i          (ex_wb_l0_data),
    .l0_exc_i           (ex_wb_l0_exc),
    .l0_cause_i         (ex_wb_l0_cause),
    .l0_tval_i          (ex_wb_l0_tval),
    .l0_csr_wen_i       (ex_wb_l0_csr_wen),
    .l0_csr_flushes_i   (ex_wb_l0_csr_flushes),
    .l0_csr_addr_i      (ex_wb_l0_csr_addr),
    .l0_csr_wdata_i     (ex_wb_l0_csr_wdata),
    .l0_mret_i          (ex_wb_l0_mret),
    .l0_sret_i          (ex_wb_l0_sret),
    .l0_wfi_i           (ex_wb_l0_wfi),
    .l0_sfence_i        (ex_wb_l0_sfence),
    .l0_fence_i_i       (ex_wb_l0_fence_i),
    .l0_fp_fflags_wen_i (ex_wb_l0_fp_fflags_wen),
    .l0_fp_fflags_i     (ex_wb_l0_fp_fflags),
    .l0_force_irq_i     (ex_wb_l0_force_irq),
    .l0_force_irq_cause_i(ex_wb_l0_force_irq_cause),
    .l0_force_irq_deleg_i(ex_wb_l0_force_irq_deleg),
    .l1_valid_i         (ex_wb_l1_valid),
    .l1_pc_i            (ex_wb_l1_pc),
    .l1_rd_i            (ex_wb_l1_rd),
    .l1_data_i          (ex_wb_l1_data),
    .l1_exc_i           (ex_wb_l1_exc),
    .l1_cause_i         (ex_wb_l1_cause),
    .l1_tval_i          (ex_wb_l1_tval),
    .l1_writes_fpr_i    (ex_wb_l1_writes_fpr),
    .fp_r_we_i          (fp_r_we),
    .fp_r_rd_i          (fp_r_rd),
    .fp_r_data_i        (fp_r_data),
    .slot1_older_i      (ex_wb_slot1_older),
    .ma_busy_i          (ex_ma_busy),
    .interrupt_pending_i(interrupt_pending),
    .interrupt_cause_i  (interrupt_cause),
    .interrupt_deleg_i  (interrupt_deleg),
    .rf_wen_p0_o        (rf_wen_p0),
    .rf_waddr_p0_o      (rf_waddr_p0),
    .rf_wdata_p0_o      (rf_wdata_p0),
    .rf_wen_p1_o        (rf_wen_p1),
    .rf_waddr_p1_o      (rf_waddr_p1),
    .rf_wdata_p1_o      (rf_wdata_p1),
    .csr_commit_wen_o   (wb_csr_commit_wen),
    .csr_commit_flushes_o(wb_csr_commit_flushes),
    .csr_commit_addr_o  (wb_csr_commit_addr),
    .csr_commit_wdata_o (wb_csr_commit_wdata),
    .retired_cnt_o      (wb_retired_cnt),
    .trap_valid_o       (trap_valid),
    .trap_is_irq_o      (trap_is_irq),
    .trap_irq_deleg_o   (trap_irq_deleg),
    .trap_irq_cause_o   (trap_irq_cause),
    .trap_exc_code_o    (trap_exc_code),
    .trap_cause_o       (trap_cause),
    .trap_pc_o          (trap_pc),
    .trap_tval_o        (trap_tval),
    .mret_valid_o       (wb_mret_valid),
    .sret_valid_o       (wb_sret_valid),
    .wfi_valid_o        (wb_wfi_valid),
    .sfence_valid_o     (wb_sfence_valid),
    .fence_i_valid_o    (wb_fence_i_valid),
    .fpr_load_wen_o     (wb_fpr_load_wen),
    .fpr_wen_o          (wb_fpr_wen),
    .fpr_waddr_o        (wb_fpr_waddr),
    .fpr_wdata_o        (wb_fpr_wdata),
    .fp_fflags_wen_o    (wb_fp_fflags_wen),
    .fp_fflags_o        (wb_fp_fflags)
  );

  // --------------------------------------------------------------------------
  // Pipeline Hazard Unit
  // --------------------------------------------------------------------------
  sukuna_hazard_unit #(
    .L1I_WAYS           (L1I_WAYS)
  ) u_hazard (
    .clk_i              (clk_i),
    .rst_ni             (rst_ni),
    .ex_stall_i         (ex_stall),
    .ex_stall_n_i       (ex_stall_n),
    .l1i_stall_early_i  (l1i_stall_early),
    .l1i_stall_ma_pipe_i(l1i_stall_ma_pipe),
    .l1i_ma_busy_i      (l1i_ma_busy),
    .l1i_stall_on_busy_i(l1i_stall_on_busy),
    .l1i_stall_dyn_i    (l1i_stall_dyn),
    .l1i_miss_i         (l1i_miss_i),
    .if2_stall_req_i    (if2_stall_req),
    .branch_mispredict_i(branch_mispredict),
    .br_flush_pipe_i    (br_flush_pipe),
    .trap_flush_i       (trap_flush),
    .l1i_adv_en_o       (l1i_adv_en),
    .l1i_ram_en_o       (l1i_ram_en),
    .l1i_tag_en_o       (l1i_tag_en),
    .stall_if1_n_o      (stall_if1_n),
    .stall_if2_n_o      (stall_if2_n),
    .stall_if1_o        (stall_if1),
    .stall_if2_o        (stall_if2),
    .stall_id_o         (stall_id),
    .stall_ex_o         (stall_ex),
    .flush_if1_o        (flush_if1),
    .flush_if2_o        (flush_if2),
    .flush_id_o         (flush_id),
    .flush_ex_o         (flush_ex)
  );

  // --------------------------------------------------------------------------
  // CSR & Trap Unit
  // --------------------------------------------------------------------------
  sukuna_csr_unit #(
    .HART_ID(HART_ID),
    .XLEN   (XLEN)
  ) u_csr (
    .clk_i              (clk_i),
    .rst_ni             (rst_ni),
    .csr_req_valid_i    (csr_req_valid),
    .csr_raddr_i        (csr_raddr),
    .csr_rwen_i         (csr_rwen),
    .csr_rdata_o        (csr_rdata),
    .csr_illegal_o      (csr_illegal),
    .csr_commit_wen_i   (wb_csr_commit_wen),
    .csr_commit_flushes_i(wb_csr_commit_flushes),
    .csr_commit_addr_i  (wb_csr_commit_addr),
    .csr_commit_wdata_i (wb_csr_commit_wdata),
    .mtime_i            (mtime_i),
    .retired_cnt_i      (wb_retired_cnt),
    .fp_retire_i        (fp_retire),
    .fpr_load_wen_i     (wb_fpr_load_wen),
    .fp_commit_flags_i  (wb_fp_fflags_wen && (|wb_fp_fflags)),
    .fp_fflags_wen_i    (fp_r_fflags_wen),
    .fp_fflags_i        (fp_r_fflags),
    .meip_i             (meip_i),
    .seip_i             (seip_i),
    .mtip_i             (mtip_i),
    .msip_i             (msip_i),
    .exception_valid_i  (trap_valid),
    .exception_is_irq_i (trap_is_irq),
    .exception_irq_deleg_i(trap_irq_deleg),
    .exception_irq_cause_i(trap_irq_cause),
    .exception_exc_code_i(trap_exc_code),
    .exception_cause_i  (trap_cause),
    .exception_pc_i     (trap_pc),
    .flush_next_pc_i    (ex_wb_l0_pc_plus4),
    .exception_tval_i   (trap_tval),
    .mret_valid_i       (wb_mret_valid),
    .sret_valid_i       (wb_sret_valid),
    .wfi_valid_i        (wb_wfi_valid),
    .sfence_valid_i     (wb_sfence_valid),
    .fence_i_valid_i    (wb_fence_i_valid),
    .trap_flush_o       (trap_flush),
    .trap_target_pc_o   (trap_target_pc),
    .satp_o             (satp_o),
    .satp_itlb_ma_o     (satp_itlb_ma_o),
    .satp_dtlb_ma_o     (satp_dtlb_ma_o),
    .priv_mode_o        (priv_mode),
    .mstatus_mprv_o     (mstatus_mprv),
    .mstatus_mpp_o      (mstatus_mpp),
    .mstatus_sum_o      (mstatus_sum_o),
    .mstatus_mxr_o      (mstatus_mxr_o),
    .mstatus_fs_o       (mstatus_fs),
    .mstatus_tvm_o      (mstatus_tvm),
    .mstatus_tsr_o      (mstatus_tsr),
    .mip_seip_sw_o      (mip_seip_sw),
    .fcsr_frm_o         (fcsr_frm),
    .menvcfg_cbie_o     (menvcfg_cbie),
    .menvcfg_cbcfe_o    (menvcfg_cbcfe),
    .senvcfg_cbie_o     (senvcfg_cbie),
    .senvcfg_cbcfe_o    (senvcfg_cbcfe),
    .cbo_inval_ill_o    (cbo_inval_ill),
    .cbo_cf_ill_o       (cbo_cf_ill),
    .fp_off_o           (fp_off),
    .frm_bad_o          (frm_bad),
    .sfence_flush_o     (sfence_flush_o),
    .wfi_sleep_o        (wfi_sleep),
    .interrupt_pending_o(interrupt_pending),
    .interrupt_cause_o  (interrupt_cause),
    .interrupt_deleg_o  (interrupt_deleg)
  );

`ifndef SYNTHESIS
  always @(posedge clk_i) begin
    if (rst_ni) begin
      if (br_redirect_valid !== (trap_flush || branch_mispredict)) begin
        $fatal(1, "thread_pipe: br_redirect_valid mismatch");
      end
    end
  end
`endif

  wire _unused_tp = &{1'b0, flush_if1, 1'b0};

endmodule
