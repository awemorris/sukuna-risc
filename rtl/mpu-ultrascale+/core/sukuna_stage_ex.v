// ============================================================================
// Pipeline Stage: EX (Execution Stage Outer Box) (Verilog 2005)
// UltraScale+ Optimized:
//   - Client of the shared pipelined FPU (sukuna_fp_pipe, at core level):
//     FPR-writing operations leave EX through a two-entry queue and younger
//     instructions overtake them; GPR-writing ones wait for their result
//   - Removes dead Lane 1 INT path (Lane 1 is MA-only per dual-issue pairing)
//   - Keeps dedicated INT-EU, MA-EU (AGU), Branch/Jump, CSR/Priv evaluation
// ============================================================================

`include "sukuna_defines.vh"

module sukuna_stage_ex #(
  parameter XLEN        = `XLEN,
  parameter VADDR_WIDTH = `VADDR_WIDTH,
  parameter PADDR_WIDTH = `PADDR_WIDTH,
  parameter MUL_LAT     = `MUL_LAT
)(
  input  wire                   clk_i,
  input  wire                   rst_ni,

  // Pipeline flow controls
  input  wire                   stall_i,
  input  wire                   flush_i,
  input  wire                   flush_pipe_i,
  input  wire                   trap_flush_i,

  // Lane 0 Bus from ID (older)
  input  wire                   l0_valid_i,
  input  wire [XLEN-1:0]        l0_pc_i,
  input  wire [31:0]            l0_inst_i,
  input  wire                   l0_fetch_fault_i,
  input  wire                   l0_acc_fault_i,
  input  wire                   l0_illegal_i,
  input  wire                   l0_is_fp_mem_i,
  input  wire [4:0]             l0_rd_i,
  input  wire [XLEN-1:0]        l0_src1_i,
  input  wire [XLEN-1:0]        l0_src2_i,
  input  wire [XLEN-1:0]        l0_imm_i,
  input  wire [4:0]             l0_alu_op_i,
  input  wire [7:0]             l0_mem_op_i,
  input  wire [2:0]             l0_sys_op_i,
  input  wire [2:0]             l0_priv_op_i,
  input  wire [11:0]            l0_csr_addr_i,
  input  wire                   l0_csr_is_imm_i,
  input  wire [2:0]             l0_br_type_i,
  input  wire [1:0]             l0_jump_type_i,
  input  wire                   l0_is_word_i,
  input  wire                   l0_use_imm_i,
  input  wire                   l0_use_pc_i,

  // Lane 1 Bus from ID (straight-through symmetric)
  input  wire                   l1_valid_i,
  input  wire [XLEN-1:0]        l1_pc_i,
  input  wire [31:0]            l1_inst_i,
  input  wire                   l1_fetch_fault_i,
  input  wire                   l1_acc_fault_i,
  input  wire                   l1_illegal_i,
  input  wire                   l1_is_fp_mem_i,
  input  wire [4:0]             l1_rd_i,
  input  wire [XLEN-1:0]        l1_src1_i,
  input  wire [XLEN-1:0]        l1_src2_i,
  input  wire [XLEN-1:0]        l1_imm_i,
  input  wire [4:0]             l1_alu_op_i,
  input  wire [7:0]             l1_mem_op_i,
  input  wire [2:0]             l1_sys_op_i,
  input  wire [2:0]             l1_priv_op_i,
  input  wire [11:0]            l1_csr_addr_i,
  input  wire                   l1_csr_is_imm_i,
  input  wire [2:0]             l1_br_type_i,
  input  wire [1:0]             l1_jump_type_i,
  input  wire                   l1_is_word_i,
  input  wire                   l1_fp_uses_rm_i,

  // Source register numbers
  input  wire [4:0]             l0_rs1_i,
  input  wire [4:0]             l0_rs2_i,
  input  wire [4:0]             l1_rs1_i,
  input  wire [4:0]             l1_rs2_i,
  input  wire [4:0]             fpr_rs1_i,
  input  wire [4:0]             fpr_rs2_i,
  input  wire [4:0]             fpr_rs3_i,
  input  wire [6:0]             id_wait_entry_i,

  // Enable Bits & Slot Order from ID
  input  wire                   slot1_is_older_i,
  input  wire [XLEN-1:0]        ex_m_pc4_i,        // PC + 4 of the main-pipe instruction
  input  wire                   s1_older_s1_lo_i,
  input  wire                   s1_older_s1_hi_i,
  input  wire                   s1_older_s2_lo_i,
  input  wire                   s1_older_s2_hi_i,
  input  wire                   int_en_l0_i,
  input  wire                   int_en_l1_i,
  input  wire                   ma_en_l0_i,
  input  wire                   ma_en_l1_i,
  input  wire                   l0_is_fp_i,
  input  wire                   l0_is_sys_i,
  input  wire                   l1_is_fp_i,
  input  wire                   l1_is_sys_i,
  input  wire                   l0_uses_gpr_rs2_i,
  input  wire                   l0_writes_gpr_i,
  input  wire [4:0]             l0_seq_i,
  input  wire [4:0]             l1_seq_i,
  input  wire                   ex_valid_i,
  input  wire                   ex_has_ma_i,
  input  wire                   ex_is_serial_ma_i,
  input  wire                   ex_is_csr_i,
  input  wire                   ex_sys_or_id_exc_i,
  input  wire                   ex_waits_ma_i,
  input  wire                   ex_br_or_jal_imm1_i,
  input  wire                   ex_is_jalr_i,
  input  wire                   ex_is_jump_i,
  input  wire                   ex_is_jump_lo_i,
  input  wire                   ex_is_jump_hi_i,
  input  wire                   ex_ext_wb_stat_i,
  input  wire                   ex_addsub_lo_stat_i,
  input  wire                   ex_addsub_hi_stat_i,
  input  wire                   ex_addw_hi_stat_i,

  // Floating-Point Register File Inputs
  input  wire [XLEN-1:0]        fpr_src1_i,
  input  wire [XLEN-1:0]        fpr_src2_i,
  input  wire [XLEN-1:0]        fpr_src3_i,
  input  wire                   l0_fp_uses_rm_i,
  input  wire                   ex_fp_int_i,        // main-pipe FP operation that writes a GPR
  input  wire                   ex_fflags_csr_i,    // main-pipe CSR instruction on fflags or fcsr
  input  wire                   ex_instret_csr_i,   // main-pipe CSR instruction on minstret or instret
  input  wire [3:0]             id_fp_wait_i,
  input  wire                   id_fp_load_i,
  input  wire                   ex_fp_load_i,

  // Shared FPU Client Interface (FF to sukuna_fp_pipe in sukuna_core)
  output wire                   fp_req_valid_o,
  output wire                   fp_req_block_o,  // the FPR write port is taken
  output wire [7:0]             fp_req_len_o,
  output wire [4:0]             fp_req_rd_o,
  output wire [6:0]             fp_req_funct7_o,
  output wire [2:0]             fp_req_funct3_o,
  output wire [4:0]             fp_req_rs2_o,
  output wire [XLEN-1:0]        fp_req_fpr1_o,
  output wire [XLEN-1:0]        fp_req_fpr2_o,
  output wire [XLEN-1:0]        fp_req_fpr3_o,
  output wire [XLEN-1:0]        fp_req_gpr1_o,
  input  wire                   fp_req_ready_i,
  input  wire                   fp_resp_valid_i,
  input  wire [XLEN-1:0]        fp_resp_data_i,
  input  wire                   fp_resp_wfpr_i,
  input  wire                   fp_resp_wgpr_i,
  input  wire [4:0]             fp_resp_fflags_i,
  input  wire [4:0]             fp_resp_rd_i,
  input  wire [5:0]             fp_fpr_slot_i,

  // FPU results: registers with one on the way, the result register and the
  // instructions retired by the queue this cycle
  output wire [31:0]            fpr_pend_o,
  output wire                   fp_r_we_o,
  output wire [4:0]             fp_r_rd_o,
  output wire [XLEN-1:0]        fp_r_data_o,
  output wire                   fp_r_fflags_wen_o,
  output wire [4:0]             fp_r_fflags_o,
  output wire [1:0]             fp_retire_o,

  // CSR Unit Read / Legality Interface (Lane 0 EX stage)
  output wire                   csr_req_valid_o,
  output wire [11:0]            csr_raddr_o,
  output wire                   csr_rwen_o,
  input  wire [XLEN-1:0]        csr_rdata_i,
  input  wire                   csr_illegal_i,
  input  wire [1:0]             priv_mode_i,
  input  wire [1:0]             mstatus_fs_i,
  input  wire                   mstatus_tvm_i,
  input  wire                   mstatus_tsr_i,
  input  wire                   mip_seip_sw_i,
  input  wire [2:0]             fcsr_frm_i,
  input  wire [1:0]             menvcfg_cbie_i,
  input  wire                   menvcfg_cbcfe_i,
  input  wire [1:0]             senvcfg_cbie_i,
  input  wire                   senvcfg_cbcfe_i,
  input  wire                   cbo_inval_ill_i,   // CBO / FP legality flip-flops of the CSR unit
  input  wire                   cbo_cf_ill_i,
  input  wire                   fp_off_i,
  input  wire                   frm_bad_i,
  input  wire                   interrupt_pending_i,
  input  wire [5:0]             interrupt_cause_i,
  input  wire                   interrupt_deleg_i,

  // Branch / Mispredict Redirection to IF1 & Hazard Unit
  output wire                   branch_mispredict_o,
  output wire                   br_redirect_valid_o,
  output wire                   br_flush_pipe_o,
  output wire [XLEN-1:0]        branch_target_o,

  // Redirect target register (the target of the branch of the previous cycle)
  input  wire [XLEN-1:0]        redirect_pc_i,

  // Stall Output to Hazard Unit
  output wire                   ex_stall_o,
  output wire                   ex_stall_n_o,
  output wire                   l1i_stall_early_o,
  output wire                   l1i_stall_ma_pipe_o,
  output wire                   l1i_ma_busy_o,
  output wire                   l1i_stall_on_busy_o,
  output wire                   l1i_stall_dyn_o,

  // DTLB Interface
  output wire                   dtlb_lookup_valid_o,
  output wire                   dtlb_is_store_o,
  output wire [VADDR_WIDTH-1:2] dtlb_vaddr_w_o,
  input  wire                   dtlb_hit_i,
  input  wire [PADDR_WIDTH-1:2] dtlb_paddr_w_i,
  input  wire                   dtlb_is_uncached_i,
  input  wire                   dtlb_cached_ok_i,
  input  wire                   dtlb_fault_i,
  input  wire                   dtlb_acc_fault_i,

  // L1D Cache Interface
  output wire                   l1d_req_valid_o,
  output wire                   l1d_req_write_o,
  output wire [3:0]             l1d_req_op_o,
  output wire [7:0]             l1d_req_byte_en_o,
  output wire [PADDR_WIDTH-1:2] l1d_paddr_w_o,
  output wire [XLEN-1:0]        l1d_wdata_o,
  output wire                   l1d_cancel_req_o,
  input  wire                   l1d_req_ready_i,
  input  wire                   l1d_resp_valid_i,
  input  wire [XLEN-1:0]        l1d_rdata_i,
  input  wire                   l1d_resp_err_i,
  input  wire                   l1d_done_i,
  input  wire                   l1d_err_next_i,
  input  wire                   l1d_sbuf_empty_i,
  input  wire                   snoop_inv_valid_i,
  input  wire [PADDR_WIDTH-1:2] snoop_inv_paddr_w_i,

  // Dedicated Uncached / MMIO Port
  output wire                   uncached_req_valid_o,
  output wire                   uncached_req_write_o,
  output wire [3:0]             uncached_req_op_o,
  output wire [7:0]             uncached_req_byte_en_o,
  output wire [PADDR_WIDTH-1:2] uncached_req_paddr_w_o,
  output wire [XLEN-1:0]        uncached_req_wdata_o,
  input  wire                   uncached_req_ready_i,
  input  wire                   uncached_resp_valid_i,
  input  wire [XLEN-1:0]        uncached_resp_rdata_i,
  input  wire                   uncached_resp_err_i,

  // Zicbom Cache-Block Management Port
  output wire                   cbo_req_valid_o,
  output wire [1:0]             cbo_req_op_o,
  output wire [PADDR_WIDTH-1:2] cbo_paddr_w_o,
  input  wire                   cbo_req_ready_i,
  input  wire                   cbo_resp_valid_i,

  // Output to WB Stage: Lane 0
  output wire                   ex_wb_l0_valid_o,
  output wire                   ex_wb_l0_hold_o,
  output wire [XLEN-1:0]        ex_wb_l0_pc_o,
  output wire [XLEN-1:0]        ex_wb_l0_pc_plus4_o,
  output wire [4:0]             ex_wb_l0_rd_o,
  output wire [4:0]             ex_wb_l0_rd_id_o,  // copy of ex_wb_l0_rd_o for the ID bypass compares
  output wire                   ex_wb_l0_hold_cap_o,
  output wire [4:0]             ex_wb_l0_rd_hold_o,
  output wire [4:0]             ex_wb_l0_rd_nonhold_o,
  output wire [XLEN-1:0]        ex_wb_l0_data_o,
  output wire                   ex_wb_l0_exc_o,
  output wire [5:0]             ex_wb_l0_cause_o,
  output wire [XLEN-1:0]        ex_wb_l0_tval_o,
  output wire                   ex_wb_l0_csr_wen_o,
  output wire                   ex_wb_l0_csr_flushes_o,
  output wire [11:0]            ex_wb_l0_csr_addr_o,
  output wire [XLEN-1:0]        ex_wb_l0_csr_wdata_o,
  output wire                   ex_wb_l0_mret_o,
  output wire                   ex_wb_l0_sret_o,
  output wire                   ex_wb_l0_wfi_o,
  output wire                   ex_wb_l0_sfence_o,
  output wire                   ex_wb_l0_fence_i_o,
  output wire                   ex_wb_l0_fp_fflags_wen_o,
  output wire [4:0]             ex_wb_l0_fp_fflags_o,
  output wire                   ex_wb_l0_force_irq_o,
  output wire [5:0]             ex_wb_l0_force_irq_cause_o,
  output wire                   ex_wb_l0_force_irq_deleg_o,
  output wire                   ma_busy_o,

  // Output to WB Stage: Lane 1
  output wire                   ex_wb_l1_valid_o,
  output wire [XLEN-1:0]        ex_wb_l1_pc_o,
  output wire [4:0]             ex_wb_l1_rd_o,
  output wire [XLEN-1:0]        ex_wb_l1_data_o,
  output wire                   ex_wb_l1_exc_o,
  output wire [5:0]             ex_wb_l1_cause_o,
  output wire [XLEN-1:0]        ex_wb_l1_tval_o,
  output wire                   ex_wb_l1_writes_fpr_o,
  output wire                   ex_wb_slot1_older_o,

  // Pre-decoded Forwarding Select Inputs from ID (replicated per operand copy)
  input  wire [3:0]             fwd_sel_l0_rs1_a_i,
  input  wire [3:0]             fwd_sel_l0_rs2_a_i,
  input  wire [3:0]             fwd_sel_l1_rs1_a_i,
  input  wire [3:0]             fwd_sel_l1_rs2_a_i,
  input  wire [3:0]             fwd_sel_l0_rs1_b_i,
  input  wire [3:0]             fwd_sel_l0_rs2_b_i,
  input  wire [3:0]             fwd_sel_l1_rs1_b_i,
  input  wire [3:0]             fwd_sel_l1_rs2_b_i,
  input  wire [7:0]             fwd_sel_l0_rs1_br_i,
  input  wire [7:0]             fwd_sel_l0_rs2_br_i,
  input  wire [7:0]             fwd_sel_l1_rs1_br_i,
  input  wire [7:0]             fwd_sel_l1_rs2_br_i,
  input  wire [1:0]             fwd_sel_fpr_rs1_i,
  input  wire [1:0]             fwd_sel_fpr_rs2_i,
  input  wire [1:0]             fwd_sel_fpr_rs3_i,

  // In-flight MA1 / MA2 / ALN destination specifiers to ID
  output wire                   ma_s1_valid_o,
  output wire [4:0]             ma_s1_rd_o,
  output wire                   ma_s1_is_fp_o,
  output wire                   ma_s1_has_gpr_rd_o,
  output wire                   ma_s2_valid_o,
  output wire [4:0]             ma_s2_rd_o,
  output wire                   ma_s2_is_fp_o,
  output wire                   ma_s2_has_gpr_rd_o,
  output wire                   ma_al_valid_o,
  output wire [4:0]             ma_al_rd_o,
  output wire                   ma_al_is_fp_o,
  output wire                   ma_al_has_gpr_rd_o
);

  // --------------------------------------------------------------------------
  // Operand Forwarding / Bypass Network
  // --------------------------------------------------------------------------
  localparam FWD_NONE   = 2'd0;
  localparam FWD_INT_WB = 2'd1;
  localparam FWD_MA_WB  = 2'd2;

  wire [XLEN-1:0] int_wb_data;
  wire [XLEN-1:0] ma_wb_data;

  (* dont_touch = "true" *) reg [6:0] ma_cap_vld_q;
  reg [XLEN-1:0] ma_cap_data_q [0:6];
  // Copies of ma_cap_vld_q per 16-bit slice: s{0..3} feed copy A and FPR,
  // b_s{0..3} feed copy B, br_s{0..3} feed branch compares, and sh feeds shifter control
  (* dont_touch = "true" *) reg [6:0] ma_cap_vld_s0_q;
  (* dont_touch = "true" *) reg [6:0] ma_cap_vld_s1_q;
  (* dont_touch = "true" *) reg [6:0] ma_cap_vld_s2_q;
  (* dont_touch = "true" *) reg [6:0] ma_cap_vld_s3_q;
  (* dont_touch = "true" *) reg [3:0] ma_cap_vld_b_s0_q;
  (* dont_touch = "true" *) reg [3:0] ma_cap_vld_b_s1_q;
  (* dont_touch = "true" *) reg [3:0] ma_cap_vld_b_s2_q;
  (* dont_touch = "true" *) reg [3:0] ma_cap_vld_b_s3_q;
  (* dont_touch = "true" *) reg [3:0] ma_cap_vld_br_s0_q;
  (* dont_touch = "true" *) reg [3:0] ma_cap_vld_br_s1_q;
  (* dont_touch = "true" *) reg [3:0] ma_cap_vld_br_s2_q;
  (* dont_touch = "true" *) reg [3:0] ma_cap_vld_br_s3_q;
  (* dont_touch = "true" *) reg [3:0] ma_cap_vld_sh_q;
  // WB-hold capture flip-flops declared here for forwarding mux leaf cells
  reg            wb_hold_cap_q;
  (* dont_touch = "true" *) reg [3:0] wb_hold_cap_a_q;
  (* dont_touch = "true" *) reg [3:0] wb_hold_cap_b_q;
  (* dont_touch = "true" *) reg [3:0] wb_hold_cap_br_s0_q;
  (* dont_touch = "true" *) reg [3:0] wb_hold_cap_br_s1_q;
  (* dont_touch = "true" *) reg [3:0] wb_hold_cap_br_s2_q;
  (* dont_touch = "true" *) reg [3:0] wb_hold_cap_br_s3_q;
  (* dont_touch = "true" *) reg       wb_hold_cap_sh_q;
  reg [XLEN-1:0] wb_hold_data_q;
  wire [XLEN-1:0] int_out_result;

  wire [1:0] fwd_sel_l0_rs1_ctrl = fwd_sel_l0_rs1_a_i[1:0];
  wire [1:0] fwd_sel_l0_rs2_ctrl = fwd_sel_l0_rs2_a_i[1:0];
  wire [1:0] fwd_sel_l1_rs1_ctrl = fwd_sel_l1_rs1_a_i[1:0];
  wire [1:0] fwd_sel_l1_rs2_ctrl = fwd_sel_l1_rs2_a_i[1:0];

  wire [XLEN-1:0] eff_ma_wb [4:6];
  genvar ck;
  generate
    for (ck = 4; ck < 7; ck = ck + 1) begin : gen_eff_ma_wb
      assign eff_ma_wb[ck] = {ma_cap_vld_s3_q[ck] ? ma_cap_data_q[ck][63:48] : ma_wb_data[63:48],
                              ma_cap_vld_s2_q[ck] ? ma_cap_data_q[ck][47:32] : ma_wb_data[47:32],
                              ma_cap_vld_s1_q[ck] ? ma_cap_data_q[ck][31:16] : ma_wb_data[31:16],
                              ma_cap_vld_s0_q[ck] ? ma_cap_data_q[ck][15:0]  : ma_wb_data[15:0]};
    end
  endgenerate

  wire [3:0] ma_cap_a      [0:3];
  wire [3:0] ma_cap_b      [0:3];
  wire [3:0] ma_cap_br     [0:3];
  wire [3:0] wb_hold_cap_br[0:3];
  genvar mci;
  generate
    for (mci = 0; mci < 4; mci = mci + 1) begin : gen_ma_cap_vec
      assign ma_cap_a[mci]       = {ma_cap_vld_s3_q[mci],    ma_cap_vld_s2_q[mci],    ma_cap_vld_s1_q[mci],    ma_cap_vld_s0_q[mci]};
      assign ma_cap_b[mci]       = {ma_cap_vld_b_s3_q[mci],  ma_cap_vld_b_s2_q[mci],  ma_cap_vld_b_s1_q[mci],  ma_cap_vld_b_s0_q[mci]};
      assign ma_cap_br[mci]      = {ma_cap_vld_br_s3_q[mci], ma_cap_vld_br_s2_q[mci], ma_cap_vld_br_s1_q[mci], ma_cap_vld_br_s0_q[mci]};
      assign wb_hold_cap_br[mci] = {wb_hold_cap_br_s3_q[mci], wb_hold_cap_br_s2_q[mci], wb_hold_cap_br_s1_q[mci], wb_hold_cap_br_s0_q[mci]};
    end
  endgenerate

  // The GPR operands are selected independently by three copies of 2-LUT6 bit
  // mux cells with separate forwarding selects, capture-valid, and WB-hold FFs.
  // Copy A feeds addsub, logic ops, and branch target; copy B (_b) feeds shifter
  // data, multiplier, divider, CSR/FP requests, and AGU; copy BR (_br) feeds
  // dedicated per-slot branch comparators.
  wire [XLEN-1:0] fwd_l0_src1;
  wire [XLEN-1:0] fwd_l0_src2;
  wire [XLEN-1:0] fwd_l1_src1;
  wire [XLEN-1:0] fwd_l1_src2;
  wire [XLEN-1:0] fwd_l0_src1_b;
  wire [XLEN-1:0] fwd_l0_src2_b;
  wire [XLEN-1:0] fwd_l1_src1_b;
  wire [XLEN-1:0] fwd_l1_src2_b;
  wire [XLEN-1:0] fwd_l0_src1_br;
  wire [XLEN-1:0] fwd_l0_src2_br;
  wire [XLEN-1:0] fwd_l1_src1_br;
  wire [XLEN-1:0] fwd_l1_src2_br;
  wire [XLEN-1:0] fwd_l0_src1_ma,    fwd_l0_src2_ma,    fwd_l1_src1_ma,    fwd_l1_src2_ma;
  wire [XLEN-1:0] fwd_l0_src1_b_ma,  fwd_l0_src2_b_ma,  fwd_l1_src1_b_ma,  fwd_l1_src2_b_ma;
  wire [XLEN-1:0] fwd_l0_src1_br_ma, fwd_l0_src2_br_ma, fwd_l1_src1_br_ma, fwd_l1_src2_br_ma;

  genvar fb;
  generate
    for (fb = 0; fb < XLEN; fb = fb + 1) begin : gen_fwd_gpr
      localparam integer SL   = fb / 16;
      localparam integer HALF = fb / 32;

      // Copy A
      sukuna_ex_fwd_ma_lut u_l0s1_a_ma (
        .sel_i(fwd_sel_l0_rs1_a_i[HALF*2 +: 2]), .ma_cap_vld_i(ma_cap_a[0][SL]),
        .ma_cap_data_i(ma_cap_data_q[0][fb]), .ma_wb_data_i(ma_wb_data[fb]),
        .reg_src_i(l0_src1_i[fb]), .y_o(fwd_l0_src1_ma[fb])
      );
      sukuna_ex_fwd_int_lut u_l0s1_a_int (
        .sel_i(fwd_sel_l0_rs1_a_i[HALF*2 +: 2]), .wb_hold_cap_i(wb_hold_cap_a_q[SL]),
        .wb_hold_data_i(wb_hold_data_q[fb]), .int_res_i(int_out_result[fb]),
        .ma_or_reg_i(fwd_l0_src1_ma[fb]), .y_o(fwd_l0_src1[fb])
      );

      sukuna_ex_fwd_ma_lut u_l0s2_a_ma (
        .sel_i(fwd_sel_l0_rs2_a_i[HALF*2 +: 2]), .ma_cap_vld_i(ma_cap_a[1][SL]),
        .ma_cap_data_i(ma_cap_data_q[1][fb]), .ma_wb_data_i(ma_wb_data[fb]),
        .reg_src_i(l0_src2_i[fb]), .y_o(fwd_l0_src2_ma[fb])
      );
      sukuna_ex_fwd_int_lut u_l0s2_a_int (
        .sel_i(fwd_sel_l0_rs2_a_i[HALF*2 +: 2]), .wb_hold_cap_i(wb_hold_cap_a_q[SL]),
        .wb_hold_data_i(wb_hold_data_q[fb]), .int_res_i(int_out_result[fb]),
        .ma_or_reg_i(fwd_l0_src2_ma[fb]), .y_o(fwd_l0_src2[fb])
      );

      sukuna_ex_fwd_ma_lut u_l1s1_a_ma (
        .sel_i(fwd_sel_l1_rs1_a_i[HALF*2 +: 2]), .ma_cap_vld_i(ma_cap_a[2][SL]),
        .ma_cap_data_i(ma_cap_data_q[2][fb]), .ma_wb_data_i(ma_wb_data[fb]),
        .reg_src_i(l1_src1_i[fb]), .y_o(fwd_l1_src1_ma[fb])
      );
      sukuna_ex_fwd_int_lut u_l1s1_a_int (
        .sel_i(fwd_sel_l1_rs1_a_i[HALF*2 +: 2]), .wb_hold_cap_i(wb_hold_cap_a_q[SL]),
        .wb_hold_data_i(wb_hold_data_q[fb]), .int_res_i(int_out_result[fb]),
        .ma_or_reg_i(fwd_l1_src1_ma[fb]), .y_o(fwd_l1_src1[fb])
      );

      sukuna_ex_fwd_ma_lut u_l1s2_a_ma (
        .sel_i(fwd_sel_l1_rs2_a_i[HALF*2 +: 2]), .ma_cap_vld_i(ma_cap_a[3][SL]),
        .ma_cap_data_i(ma_cap_data_q[3][fb]), .ma_wb_data_i(ma_wb_data[fb]),
        .reg_src_i(l1_src2_i[fb]), .y_o(fwd_l1_src2_ma[fb])
      );
      sukuna_ex_fwd_int_lut u_l1s2_a_int (
        .sel_i(fwd_sel_l1_rs2_a_i[HALF*2 +: 2]), .wb_hold_cap_i(wb_hold_cap_a_q[SL]),
        .wb_hold_data_i(wb_hold_data_q[fb]), .int_res_i(int_out_result[fb]),
        .ma_or_reg_i(fwd_l1_src2_ma[fb]), .y_o(fwd_l1_src2[fb])
      );

      // Copy B
      sukuna_ex_fwd_ma_lut u_l0s1_b_ma (
        .sel_i(fwd_sel_l0_rs1_b_i[HALF*2 +: 2]), .ma_cap_vld_i(ma_cap_b[0][SL]),
        .ma_cap_data_i(ma_cap_data_q[0][fb]), .ma_wb_data_i(ma_wb_data[fb]),
        .reg_src_i(l0_src1_i[fb]), .y_o(fwd_l0_src1_b_ma[fb])
      );
      sukuna_ex_fwd_int_lut u_l0s1_b_int (
        .sel_i(fwd_sel_l0_rs1_b_i[HALF*2 +: 2]), .wb_hold_cap_i(wb_hold_cap_b_q[SL]),
        .wb_hold_data_i(wb_hold_data_q[fb]), .int_res_i(int_out_result[fb]),
        .ma_or_reg_i(fwd_l0_src1_b_ma[fb]), .y_o(fwd_l0_src1_b[fb])
      );

      sukuna_ex_fwd_ma_lut u_l0s2_b_ma (
        .sel_i(fwd_sel_l0_rs2_b_i[HALF*2 +: 2]), .ma_cap_vld_i(ma_cap_b[1][SL]),
        .ma_cap_data_i(ma_cap_data_q[1][fb]), .ma_wb_data_i(ma_wb_data[fb]),
        .reg_src_i(l0_src2_i[fb]), .y_o(fwd_l0_src2_b_ma[fb])
      );
      sukuna_ex_fwd_int_lut u_l0s2_b_int (
        .sel_i(fwd_sel_l0_rs2_b_i[HALF*2 +: 2]), .wb_hold_cap_i(wb_hold_cap_b_q[SL]),
        .wb_hold_data_i(wb_hold_data_q[fb]), .int_res_i(int_out_result[fb]),
        .ma_or_reg_i(fwd_l0_src2_b_ma[fb]), .y_o(fwd_l0_src2_b[fb])
      );

      sukuna_ex_fwd_ma_lut u_l1s1_b_ma (
        .sel_i(fwd_sel_l1_rs1_b_i[HALF*2 +: 2]), .ma_cap_vld_i(ma_cap_b[2][SL]),
        .ma_cap_data_i(ma_cap_data_q[2][fb]), .ma_wb_data_i(ma_wb_data[fb]),
        .reg_src_i(l1_src1_i[fb]), .y_o(fwd_l1_src1_b_ma[fb])
      );
      sukuna_ex_fwd_int_lut u_l1s1_b_int (
        .sel_i(fwd_sel_l1_rs1_b_i[HALF*2 +: 2]), .wb_hold_cap_i(wb_hold_cap_b_q[SL]),
        .wb_hold_data_i(wb_hold_data_q[fb]), .int_res_i(int_out_result[fb]),
        .ma_or_reg_i(fwd_l1_src1_b_ma[fb]), .y_o(fwd_l1_src1_b[fb])
      );

      sukuna_ex_fwd_ma_lut u_l1s2_b_ma (
        .sel_i(fwd_sel_l1_rs2_b_i[HALF*2 +: 2]), .ma_cap_vld_i(ma_cap_b[3][SL]),
        .ma_cap_data_i(ma_cap_data_q[3][fb]), .ma_wb_data_i(ma_wb_data[fb]),
        .reg_src_i(l1_src2_i[fb]), .y_o(fwd_l1_src2_b_ma[fb])
      );
      sukuna_ex_fwd_int_lut u_l1s2_b_int (
        .sel_i(fwd_sel_l1_rs2_b_i[HALF*2 +: 2]), .wb_hold_cap_i(wb_hold_cap_b_q[SL]),
        .wb_hold_data_i(wb_hold_data_q[fb]), .int_res_i(int_out_result[fb]),
        .ma_or_reg_i(fwd_l1_src2_b_ma[fb]), .y_o(fwd_l1_src2_b[fb])
      );

      // Copy BR (dedicated branch compare)
      sukuna_ex_fwd_ma_lut u_l0s1_br_ma (
        .sel_i(fwd_sel_l0_rs1_br_i[SL*2 +: 2]), .ma_cap_vld_i(ma_cap_br[0][SL]),
        .ma_cap_data_i(ma_cap_data_q[0][fb]), .ma_wb_data_i(ma_wb_data[fb]),
        .reg_src_i(l0_src1_i[fb]), .y_o(fwd_l0_src1_br_ma[fb])
      );
      sukuna_ex_fwd_int_lut u_l0s1_br_int (
        .sel_i(fwd_sel_l0_rs1_br_i[SL*2 +: 2]), .wb_hold_cap_i(wb_hold_cap_br[0][SL]),
        .wb_hold_data_i(wb_hold_data_q[fb]), .int_res_i(int_out_result[fb]),
        .ma_or_reg_i(fwd_l0_src1_br_ma[fb]), .y_o(fwd_l0_src1_br[fb])
      );

      sukuna_ex_fwd_ma_lut u_l0s2_br_ma (
        .sel_i(fwd_sel_l0_rs2_br_i[SL*2 +: 2]), .ma_cap_vld_i(ma_cap_br[1][SL]),
        .ma_cap_data_i(ma_cap_data_q[1][fb]), .ma_wb_data_i(ma_wb_data[fb]),
        .reg_src_i(l0_src2_i[fb]), .y_o(fwd_l0_src2_br_ma[fb])
      );
      sukuna_ex_fwd_int_lut u_l0s2_br_int (
        .sel_i(fwd_sel_l0_rs2_br_i[SL*2 +: 2]), .wb_hold_cap_i(wb_hold_cap_br[1][SL]),
        .wb_hold_data_i(wb_hold_data_q[fb]), .int_res_i(int_out_result[fb]),
        .ma_or_reg_i(fwd_l0_src2_br_ma[fb]), .y_o(fwd_l0_src2_br[fb])
      );

      sukuna_ex_fwd_ma_lut u_l1s1_br_ma (
        .sel_i(fwd_sel_l1_rs1_br_i[SL*2 +: 2]), .ma_cap_vld_i(ma_cap_br[2][SL]),
        .ma_cap_data_i(ma_cap_data_q[2][fb]), .ma_wb_data_i(ma_wb_data[fb]),
        .reg_src_i(l1_src1_i[fb]), .y_o(fwd_l1_src1_br_ma[fb])
      );
      sukuna_ex_fwd_int_lut u_l1s1_br_int (
        .sel_i(fwd_sel_l1_rs1_br_i[SL*2 +: 2]), .wb_hold_cap_i(wb_hold_cap_br[2][SL]),
        .wb_hold_data_i(wb_hold_data_q[fb]), .int_res_i(int_out_result[fb]),
        .ma_or_reg_i(fwd_l1_src1_br_ma[fb]), .y_o(fwd_l1_src1_br[fb])
      );

      sukuna_ex_fwd_ma_lut u_l1s2_br_ma (
        .sel_i(fwd_sel_l1_rs2_br_i[SL*2 +: 2]), .ma_cap_vld_i(ma_cap_br[3][SL]),
        .ma_cap_data_i(ma_cap_data_q[3][fb]), .ma_wb_data_i(ma_wb_data[fb]),
        .reg_src_i(l1_src2_i[fb]), .y_o(fwd_l1_src2_br_ma[fb])
      );
      sukuna_ex_fwd_int_lut u_l1s2_br_int (
        .sel_i(fwd_sel_l1_rs2_br_i[SL*2 +: 2]), .wb_hold_cap_i(wb_hold_cap_br[3][SL]),
        .wb_hold_data_i(wb_hold_data_q[fb]), .int_res_i(int_out_result[fb]),
        .ma_or_reg_i(fwd_l1_src2_br_ma[fb]), .y_o(fwd_l1_src2_br[fb])
      );
    end
  endgenerate

  // Dedicated forwarding copies for shifter control (src1 bit 31 and src2 bits 5:0)
  wire       fwd_sh_l0_src1_b31_ma, fwd_sh_l0_src1_b31;
  wire       fwd_sh_l1_src1_b31_ma, fwd_sh_l1_src1_b31;
  wire [5:0] fwd_sh_l0_src2_ma,     fwd_sh_l0_src2;
  wire [5:0] fwd_sh_l1_src2_ma,     fwd_sh_l1_src2;

  sukuna_ex_fwd_ma_lut u_sh_l0s1_b31_ma (
    .sel_i(fwd_sel_l0_rs1_b_i[1:0]), .ma_cap_vld_i(ma_cap_vld_sh_q[0]),
    .ma_cap_data_i(ma_cap_data_q[0][31]), .ma_wb_data_i(ma_wb_data[31]),
    .reg_src_i(l0_src1_i[31]), .y_o(fwd_sh_l0_src1_b31_ma)
  );
  sukuna_ex_fwd_int_lut u_sh_l0s1_b31_int (
    .sel_i(fwd_sel_l0_rs1_b_i[1:0]), .wb_hold_cap_i(wb_hold_cap_sh_q),
    .wb_hold_data_i(wb_hold_data_q[31]), .int_res_i(int_out_result[31]),
    .ma_or_reg_i(fwd_sh_l0_src1_b31_ma), .y_o(fwd_sh_l0_src1_b31)
  );

  sukuna_ex_fwd_ma_lut u_sh_l1s1_b31_ma (
    .sel_i(fwd_sel_l1_rs1_b_i[1:0]), .ma_cap_vld_i(ma_cap_vld_sh_q[2]),
    .ma_cap_data_i(ma_cap_data_q[2][31]), .ma_wb_data_i(ma_wb_data[31]),
    .reg_src_i(l1_src1_i[31]), .y_o(fwd_sh_l1_src1_b31_ma)
  );
  sukuna_ex_fwd_int_lut u_sh_l1s1_b31_int (
    .sel_i(fwd_sel_l1_rs1_b_i[1:0]), .wb_hold_cap_i(wb_hold_cap_sh_q),
    .wb_hold_data_i(wb_hold_data_q[31]), .int_res_i(int_out_result[31]),
    .ma_or_reg_i(fwd_sh_l1_src1_b31_ma), .y_o(fwd_sh_l1_src1_b31)
  );

  genvar sfb;
  generate
    for (sfb = 0; sfb < 6; sfb = sfb + 1) begin : gen_fwd_sh_s2
      sukuna_ex_fwd_ma_lut u_sh_l0s2_ma (
        .sel_i(fwd_sel_l0_rs2_b_i[1:0]), .ma_cap_vld_i(ma_cap_vld_sh_q[1]),
        .ma_cap_data_i(ma_cap_data_q[1][sfb]), .ma_wb_data_i(ma_wb_data[sfb]),
        .reg_src_i(l0_src2_i[sfb]), .y_o(fwd_sh_l0_src2_ma[sfb])
      );
      sukuna_ex_fwd_int_lut u_sh_l0s2_int (
        .sel_i(fwd_sel_l0_rs2_b_i[1:0]), .wb_hold_cap_i(wb_hold_cap_sh_q),
        .wb_hold_data_i(wb_hold_data_q[sfb]), .int_res_i(int_out_result[sfb]),
        .ma_or_reg_i(fwd_sh_l0_src2_ma[sfb]), .y_o(fwd_sh_l0_src2[sfb])
      );

      sukuna_ex_fwd_ma_lut u_sh_l1s2_ma (
        .sel_i(fwd_sel_l1_rs2_b_i[1:0]), .ma_cap_vld_i(ma_cap_vld_sh_q[3]),
        .ma_cap_data_i(ma_cap_data_q[3][sfb]), .ma_wb_data_i(ma_wb_data[sfb]),
        .reg_src_i(l1_src2_i[sfb]), .y_o(fwd_sh_l1_src2_ma[sfb])
      );
      sukuna_ex_fwd_int_lut u_sh_l1s2_int (
        .sel_i(fwd_sel_l1_rs2_b_i[1:0]), .wb_hold_cap_i(wb_hold_cap_sh_q),
        .wb_hold_data_i(wb_hold_data_q[sfb]), .int_res_i(int_out_result[sfb]),
        .ma_or_reg_i(fwd_sh_l1_src2_ma[sfb]), .y_o(fwd_sh_l1_src2[sfb])
      );
    end
  endgenerate

  // EX-entry main-pipe selection driven by FF slot1_is_older_i
  wire            m_valid       = slot1_is_older_i ? l1_valid_i       : l0_valid_i;
  wire            other_valid   = slot1_is_older_i ? l0_valid_i       : l1_valid_i;
  wire [XLEN-1:0] m_pc          = slot1_is_older_i ? l1_pc_i          : l0_pc_i;
  wire [31:0]     m_inst        = slot1_is_older_i ? l1_inst_i        : l0_inst_i;
  wire            m_fetch_fault = slot1_is_older_i ? l1_fetch_fault_i : l0_fetch_fault_i;
  wire            m_acc_fault   = slot1_is_older_i ? l1_acc_fault_i   : l0_acc_fault_i;
  wire            m_illegal     = slot1_is_older_i ? l1_illegal_i     : l0_illegal_i;
  wire            m_is_fp_mem   = slot1_is_older_i ? l1_is_fp_mem_i   : l0_is_fp_mem_i;
  wire [4:0]      m_rd          = slot1_is_older_i ? l1_rd_i          : l0_rd_i;
  wire [4:0]      m_rs1         = slot1_is_older_i ? l1_rs1_i         : l0_rs1_i;
  wire [4:0]      m_rs2         = slot1_is_older_i ? l1_rs2_i         : l0_rs2_i;
  (* keep = "true" *)
  wire [XLEN-1:0] m_src1        = {s1_older_s1_hi_i ? fwd_l1_src1[XLEN-1:32] : fwd_l0_src1[XLEN-1:32],
                                   s1_older_s1_lo_i ? fwd_l1_src1[31:0]      : fwd_l0_src1[31:0]};
  (* keep = "true" *)
  wire [XLEN-1:0] m_src2        = {s1_older_s2_hi_i ? fwd_l1_src2[XLEN-1:32] : fwd_l0_src2[XLEN-1:32],
                                   s1_older_s2_lo_i ? fwd_l1_src2[31:0]      : fwd_l0_src2[31:0]};
  (* keep = "true" *)
  wire [XLEN-1:0] m_src1_b      = {s1_older_s1_hi_i ? fwd_l1_src1_b[XLEN-1:32] : fwd_l0_src1_b[XLEN-1:32],
                                   s1_older_s1_lo_i ? fwd_l1_src1_b[31:0]      : fwd_l0_src1_b[31:0]};
  (* keep = "true" *)
  wire [XLEN-1:0] m_src2_b      = {s1_older_s2_hi_i ? fwd_l1_src2_b[XLEN-1:32] : fwd_l0_src2_b[XLEN-1:32],
                                   s1_older_s2_lo_i ? fwd_l1_src2_b[31:0]      : fwd_l0_src2_b[31:0]};
  wire [XLEN-1:0] m_imm         = slot1_is_older_i ? l1_imm_i         : l0_imm_i;
  wire [4:0]      m_alu_op      = slot1_is_older_i ? l1_alu_op_i      : l0_alu_op_i;
  wire [7:0]      m_mem_op      = slot1_is_older_i ? l1_mem_op_i      : l0_mem_op_i;
  wire [2:0]      m_sys_op      = slot1_is_older_i ? l1_sys_op_i      : l0_sys_op_i;
  wire [2:0]      m_priv_op     = slot1_is_older_i ? l1_priv_op_i     : l0_priv_op_i;
  wire [11:0]     m_csr_addr    = slot1_is_older_i ? l1_csr_addr_i    : l0_csr_addr_i;
  wire            m_csr_is_imm  = slot1_is_older_i ? l1_csr_is_imm_i  : l0_csr_is_imm_i;
  wire [2:0]      m_br_type     = slot1_is_older_i ? l1_br_type_i     : l0_br_type_i;
  wire [1:0]      m_jump_type   = slot1_is_older_i ? l1_jump_type_i   : l0_jump_type_i;
  wire            m_is_word     = slot1_is_older_i ? l1_is_word_i     : l0_is_word_i;
  // Shifter control selection: src1 bit 31, src2[2:0], and four copies of
  // {!m_is_word && src2[5], src2[4:3]}
  (* keep = "true" *) wire       m_src1_sh_b31 = s1_older_s1_lo_i ? fwd_sh_l1_src1_b31  : fwd_sh_l0_src1_b31;
  (* keep = "true" *) wire [2:0] m_src2_sh_lo  = s1_older_s2_lo_i ? fwd_sh_l1_src2[2:0] : fwd_sh_l0_src2[2:0];
  wire [2:0] m_src2_sh_hi [0:3];
  genvar shg, shb;
  generate
    for (shg = 0; shg < 4; shg = shg + 1) begin : gen_m_src2_sh_hi
      for (shb = 0; shb < 2; shb = shb + 1) begin : gen_bit
        sukuna_ex_mux2_lut u_mux (
          .s_i(s1_older_s2_lo_i),
          .a_i(fwd_sh_l0_src2[3 + shb]),
          .b_i(fwd_sh_l1_src2[3 + shb]),
          .y_o(m_src2_sh_hi[shg][shb])
        );
      end
      sukuna_ex_mux2_andn_lut u_amt5 (
        .s_i (s1_older_s2_lo_i),
        .a_i (fwd_sh_l0_src2[5]),
        .b_i (fwd_sh_l1_src2[5]),
        .en_ni(m_is_word),
        .y_o (m_src2_sh_hi[shg][2])
      );
    end
  endgenerate
  wire [11:0] m_src2_sh_hi_bus = {m_src2_sh_hi[3], m_src2_sh_hi[2], m_src2_sh_hi[1], m_src2_sh_hi[0]};
  wire            m_is_fp       = slot1_is_older_i ? l1_is_fp_i       : l0_is_fp_i;
  wire            m_is_sys      = slot1_is_older_i ? l1_is_sys_i      : l0_is_sys_i;
  wire            m_fp_uses_rm  = slot1_is_older_i ? l1_fp_uses_rm_i  : l0_fp_uses_rm_i;
  wire            m_int_en      = slot1_is_older_i ? int_en_l1_i      : int_en_l0_i;
  wire            m_ma_en       = slot1_is_older_i ? ma_en_l1_i       : ma_en_l0_i;

  // --------------------------------------------------------------------------
  // Shared FPU Client FSM & Operand Capture (FF-to-FF Core Boundary)
  // --------------------------------------------------------------------------
  wire fp_fs_off   = (mstatus_fs_i == 2'b00);
  wire fp_fs_exc   = m_valid && (m_is_fp || m_is_fp_mem) && fp_fs_off;
  wire [2:0] eff_fp_rm = m_fp_uses_rm ? fcsr_frm_i : m_mem_op[2:0];
  wire fp_rm_exc   = m_valid && m_fp_uses_rm && (fcsr_frm_i >= 3'd5);
  (* keep = "true" *) wire l0_fp_go = l0_valid_i && l0_is_fp_i && !fp_off_i && !(l0_fp_uses_rm_i && frm_bad_i);
  (* keep = "true" *) wire l1_fp_go = l1_valid_i && l1_is_fp_i && !fp_off_i && !(l1_fp_uses_rm_i && frm_bad_i);
  wire is_fp_op    = slot1_is_older_i ? l1_fp_go : l0_fp_go;

  // FPU requests wait in a two-entry queue, q0 first; q1 moves up when q0 is
  // taken.  An operation that writes an FP register (F) leaves EX when it is
  // queued; its destination is pending until the result is in the result
  // register.  It is confirmed, and retired, once every older access has
  // passed the point where it can fault; a trap flush drops unconfirmed
  // entries.  The request to the FPU follows the registered confirmation, so
  // that the access status does not reach the FPU in the same cycle.  An
  // operation that writes a GPR waits in EX for its result.
  reg            q0_valid_q, q1_valid_q;
  (* dont_touch = "true" *) reg q1_valid_stall_q;
  reg [7:0]      q0_len_q,    q1_len_q;
  reg [4:0]      q0_rd_q,     q1_rd_q;
  reg [6:0]      q0_funct7_q, q1_funct7_q;
  reg [2:0]      q0_funct3_q, q1_funct3_q;
  reg [4:0]      q0_rs2_q,    q1_rs2_q;
  reg [XLEN-1:0] q0_fpr1_q,   q1_fpr1_q;
  reg [XLEN-1:0] q0_fpr2_q,   q1_fpr2_q;
  reg [XLEN-1:0] q0_fpr3_q,   q1_fpr3_q;
  reg [XLEN-1:0] q0_gpr1_q,   q1_gpr1_q;
  reg            q0_int_q,    q1_int_q;     // writes a GPR
  reg            q0_conf_q,   q1_conf_q;    // no older access can fault
  reg            q0_cnt_q,    q1_cnt_q;     // retired
  reg [2:0]      q0_wseq_q,   q1_wseq_q;    // ma_safe_seq that confirms
  reg [31:0]     fpr_pend_q;

  reg            fp_sent_q;       // the GPR-writing operation in EX is queued
  reg            fp_int_done_q;   // its response is in fp_int_res_q
  reg [XLEN-1:0] fp_int_res_q;
  reg [4:0]      fp_int_fflags_q;

  // Result register: written every cycle, the value of the cycle after a
  // response that writes an FP register when r_we_q
  reg            r_we_q;
  reg [4:0]      r_rd_q;
  reg [XLEN-1:0] fp_unit_res_q;
  reg            r_fflags_wen_q;
  reg [4:0]      r_fflags_q;

  wire [7:0]     fp_len;
  sukuna_fp_len u_fp_len (
    .funct7_i(m_csr_addr[11:5]),
    .len_o   (fp_len)
  );

  // FPR operands: the FPU result register (FWD_INT_WB), the load data or the
  // value read in ID
  wire [XLEN-1:0] eff_fp_res [4:6];
  genvar fk;
  generate
    for (fk = 4; fk < 7; fk = fk + 1) begin : gen_eff_fp_res
      assign eff_fp_res[fk] = {ma_cap_vld_s3_q[fk] ? ma_cap_data_q[fk][63:48] : fp_unit_res_q[63:48],
                               ma_cap_vld_s2_q[fk] ? ma_cap_data_q[fk][47:32] : fp_unit_res_q[47:32],
                               ma_cap_vld_s1_q[fk] ? ma_cap_data_q[fk][31:16] : fp_unit_res_q[31:16],
                               ma_cap_vld_s0_q[fk] ? ma_cap_data_q[fk][15:0]  : fp_unit_res_q[15:0]};
    end
  endgenerate

  wire [XLEN-1:0] fwd_fpr_src1 = (fwd_sel_fpr_rs1_i == FWD_INT_WB) ? eff_fp_res[4] :
                                 (fwd_sel_fpr_rs1_i == FWD_MA_WB)  ? eff_ma_wb[4]  :
                                 fpr_src1_i;
  wire [XLEN-1:0] fwd_fpr_src2 = (fwd_sel_fpr_rs2_i == FWD_INT_WB) ? eff_fp_res[5] :
                                 (fwd_sel_fpr_rs2_i == FWD_MA_WB)  ? eff_ma_wb[5]  :
                                 fpr_src2_i;
  wire [XLEN-1:0] fwd_fpr_src3 = (fwd_sel_fpr_rs3_i == FWD_INT_WB) ? eff_fp_res[6] :
                                 (fwd_sel_fpr_rs3_i == FWD_MA_WB)  ? eff_ma_wb[6]  :
                                 fpr_src3_i;

  // Forward declarations for stall control
  wire int_busy;
  wire non_eu_stall;
  wire ex_freeze;
  wire int_freeze;

  wire fp_f          = is_fp_op && !ex_fp_int_i;
  wire fp_g          = is_fp_op &&  ex_fp_int_i;
  wire fp_commit_now = fp_int_done_q && !int_busy && !non_eu_stall;
  (* keep = "true" *) wire fp_wait_res = ex_fp_int_i ? !fp_int_done_q : q1_valid_stall_q;
  wire fp_busy       = is_fp_op && fp_wait_res;
  wire fp_push_f     = fp_f && !ex_freeze && !flush_i;
  wire fp_push_g     = fp_g && !fp_sent_q && !q1_valid_q && !flush_i && !int_busy && !non_eu_stall;
  wire fp_push       = fp_push_f || fp_push_g;

  // --------------------------------------------------------------------------
  // 2-Cycle Registered CSR Read & Privileged / Exception Evaluation (Lane 0)
  // Cycle 1: Register csr_rdata_i / csr_illegal_i (eliminates CSR->result_o path!)
  // Cycle 2: Commit csr_rdata_q to result_o & csr_calc_wdata to sys_csr_wdata_q
  // RISC-V Spec §9.1: CSRRS/CSRRC suppresses write iff rs1==x0 (or uimm==0), NOT runtime value!
  // --------------------------------------------------------------------------
  wire is_csr_op  = ex_is_csr_i;
  wire is_priv_op = m_valid && !m_fetch_fault && !m_acc_fault && !m_illegal && (m_sys_op == `SYS_PRIV);

  wire csr_w_is_zero     = m_csr_is_imm ? (m_imm[4:0] == 5'd0) : (m_rs1 == 5'd0);
  wire csr_intends_write = (m_sys_op == `SYS_CSRRW) || !csr_w_is_zero;

  assign csr_req_valid_o = is_csr_op;
  assign csr_raddr_o     = m_csr_addr;
  assign csr_rwen_o      = csr_intends_write;

  reg            csr_done_q;
  reg [1:0]      instret_wait_q;
  reg [XLEN-1:0] csr_rdata_q;
  reg            csr_illegal_q;
  reg            mip_seip_sw_q;
  wire           csr_stall = is_csr_op && !csr_done_q;

  // RISC-V Spec §3.1.9: For mip (0x344), rd gets (seip_i | seip_sw_q), while csrrs/csrrc
  // read-modify-write MUST use only seip_sw_q for bit 9 so external PLIC seip_i is never latched!
  wire [XLEN-1:0] csr_rmw_base   = (m_csr_addr == 12'h344) ?
                                   {csr_rdata_q[XLEN-1:10], mip_seip_sw_q, csr_rdata_q[8:0]} :
                                   csr_rdata_q;
  wire [XLEN-1:0] csr_in_wdata   = m_csr_is_imm ? {{(XLEN-5){1'b0}}, m_imm[4:0]} : m_src1_b;
  wire [XLEN-1:0] csr_calc_wdata = (m_sys_op == `SYS_CSRRW) ? csr_in_wdata :
                                   (m_sys_op == `SYS_CSRRS) ? (csr_rmw_base | csr_in_wdata) :
                                   (m_sys_op == `SYS_CSRRC) ? (csr_rmw_base & ~csr_in_wdata) :
                                   csr_in_wdata;

  // Pre-decode CSR addresses whose write must flush the pipeline for immediate visibility (Item C + Blocker B + Zicbom/frm)
  wire csr_addr_flushes = (m_csr_addr == 12'h002) || // frm
                          (m_csr_addr == 12'h003) || // fcsr
                          (m_csr_addr == 12'h180) || // satp
                          (m_csr_addr == 12'h300) || // mstatus
                          (m_csr_addr == 12'h100) || // sstatus
                          (m_csr_addr == 12'h303) || // mideleg
                          (m_csr_addr == 12'h304) || // mie
                          (m_csr_addr == 12'h104) || // sie
                          (m_csr_addr == 12'h344) || // mip
                          (m_csr_addr == 12'h144) || // sip
                          (m_csr_addr == 12'h30A) || // menvcfg
                          (m_csr_addr == 12'h10A);   // senvcfg

  // Zicbom privilege & menvcfg/senvcfg legality evaluation (RISC-V Zicbom §2.1)
  wire is_cbo_inval = m_valid && !m_fetch_fault && !m_illegal && (m_mem_op[7:4] == `AMO_CBO_INVAL);
  wire is_cbo_clean = m_valid && !m_fetch_fault && !m_illegal && (m_mem_op[7:4] == `AMO_CBO_CLEAN);
  wire is_cbo_flush = m_valid && !m_fetch_fault && !m_illegal && (m_mem_op[7:4] == `AMO_CBO_FLUSH);
  wire is_cbo_any   = is_cbo_inval || is_cbo_clean || is_cbo_flush;

  wire cbo_illegal_s = (is_cbo_inval && (menvcfg_cbie_i == 2'b00)) ||
                       ((is_cbo_clean || is_cbo_flush) && !menvcfg_cbcfe_i);
  wire cbo_illegal_u = (is_cbo_inval && ((menvcfg_cbie_i == 2'b00) || (senvcfg_cbie_i == 2'b00))) ||
                       ((is_cbo_clean || is_cbo_flush) && (!menvcfg_cbcfe_i || !senvcfg_cbcfe_i));
  wire cbo_illegal   = (priv_mode_i == 2'b11) ? 1'b0 :
                       (priv_mode_i == 2'b01) ? cbo_illegal_s : cbo_illegal_u;
  wire cbo_inval_as_flush = is_cbo_inval && (
                       ((priv_mode_i == 2'b01) && (menvcfg_cbie_i == 2'b01)) ||
                       ((priv_mode_i == 2'b00) && ((menvcfg_cbie_i == 2'b01) || (senvcfg_cbie_i == 2'b01))));

  wire is_ecall   = is_priv_op && (m_priv_op == `PRIV_ECALL);
  wire is_ebreak  = is_priv_op && (m_priv_op == `PRIV_EBREAK);
  wire is_mret    = is_priv_op && (m_priv_op == `PRIV_MRET);
  wire is_sret    = is_priv_op && (m_priv_op == `PRIV_SRET);
  wire is_wfi     = is_priv_op && (m_priv_op == `PRIV_WFI);
  wire is_sfence  = is_priv_op && (m_priv_op == `PRIV_SFENCE_VMA);
  wire is_fence_i = is_priv_op && (m_priv_op == `PRIV_FENCE_I);

  wire illegal_mret   = is_mret && (priv_mode_i < 2'b11);
  wire illegal_sret   = is_sret && ((priv_mode_i < 2'b01) || ((priv_mode_i == 2'b01) && mstatus_tsr_i));
  wire illegal_sfence = is_sfence && ((priv_mode_i == 2'b00) || ((priv_mode_i == 2'b01) && mstatus_tvm_i));
  wire illegal_priv   = illegal_mret || illegal_sret || illegal_sfence;
  wire csr_illegal    = is_csr_op && csr_done_q && csr_illegal_q;

  wire l0_acc_fault   = m_valid && m_acc_fault;
  wire l0_fetch_fault = m_valid && m_fetch_fault && !m_acc_fault;
  wire l0_illegal_exc = m_valid && !m_acc_fault && (m_illegal || fp_fs_exc || fp_rm_exc || cbo_illegal || illegal_priv || csr_illegal);

  // Forward declarations for branch/jump target misalignment (m-4: IALIGN=32)
  wire [XLEN-1:0] br_target_raw;

  wire [5:0] priv_cause = l0_acc_fault   ? `EXC_INST_ACCESS_FAULT :
                          l0_fetch_fault ? `EXC_INST_PAGE_FAULT :
                          l0_illegal_exc ? `EXC_ILLEGAL_INST :
                          is_ecall       ? ((priv_mode_i == 2'b11) ? `EXC_ECALL_M :
                                            (priv_mode_i == 2'b01) ? `EXC_ECALL_S : `EXC_ECALL_U) :
                          is_ebreak      ? `EXC_BREAKPOINT :
                                           `EXC_INST_ADDR_MISALIGNED;

  wire priv_has_exc = l0_acc_fault || l0_fetch_fault || l0_illegal_exc || is_ecall || is_ebreak;
  // PC or instruction trap value. The value of a misaligned branch target is
  // not captured here: WB takes it from the redirect register (br_misal_q)
  wire [XLEN-1:0] priv_tval = (l0_acc_fault || l0_fetch_fault || is_ebreak) ? m_pc :
                              l0_illegal_exc                                ? {32'd0, m_inst} :
                                                                              {XLEN{1'b0}};

  // --------------------------------------------------------------------------
  // Control Flow: Dedicated Per-Slot Branch Compares & Outcome Selection
  // --------------------------------------------------------------------------
  wire is_branch0 = m_valid && (m_br_type != `BR_NONE);
  wire is_jump0   = ex_is_jump_i;

  wire br_cmp_eq_s0 = (fwd_l0_src1_br == fwd_l0_src2_br);
  wire br_cmp_eq_s1 = (fwd_l1_src1_br == fwd_l1_src2_br);
  wire br_cmp_ltu_s0;
  wire br_cmp_ltu_s1;
  wire [XLEN-1:0] _unused_br_sub_s0_d;
  wire [XLEN-1:0] _unused_br_sub_s1_d;

  am_sub #(
    .W      (XLEN),
    .USE_DSP(0)
  ) u_br_sub_s0 (
    .a (fwd_l0_src1_br),
    .b (fwd_l0_src2_br),
    .bi(1'b0),
    .d (_unused_br_sub_s0_d),
    .bo(br_cmp_ltu_s0)
  );

  am_sub #(
    .W      (XLEN),
    .USE_DSP(0)
  ) u_br_sub_s1 (
    .a (fwd_l1_src1_br),
    .b (fwd_l1_src2_br),
    .bi(1'b0),
    .d (_unused_br_sub_s1_d),
    .bo(br_cmp_ltu_s1)
  );

  (* keep = "true" *) wire l0_is_jump_br = (l0_jump_type_i != `JUMP_NONE);
  (* keep = "true" *) wire l1_is_jump_br = (l1_jump_type_i != `JUMP_NONE);
  wire br_s1_s0 = fwd_l0_src1_br[XLEN-1];
  wire br_s2_s0 = fwd_l0_src2_br[XLEN-1];
  wire br_s1_s1 = fwd_l1_src1_br[XLEN-1];
  wire br_s2_s1 = fwd_l1_src2_br[XLEN-1];

  // Pre-computed branch outcomes indexed by {cmp_eq, cmp_ltu}
  (* keep = "true" *) wire br_s0_f00 = l0_is_jump_br || (l0_br_type_i == `BR_BNE) || (l0_br_type_i == `BR_BGEU) ||
                                       ((l0_br_type_i == `BR_BLT) &&  br_s1_s0 && !br_s2_s0) ||
                                       ((l0_br_type_i == `BR_BGE) && (!br_s1_s0 || br_s2_s0));
  (* keep = "true" *) wire br_s0_f01 = l0_is_jump_br || (l0_br_type_i == `BR_BNE) || (l0_br_type_i == `BR_BLTU) ||
                                       ((l0_br_type_i == `BR_BLT) && (br_s1_s0 || !br_s2_s0)) ||
                                       ((l0_br_type_i == `BR_BGE) && !br_s1_s0 &&  br_s2_s0);
  (* keep = "true" *) wire br_s0_f10 = l0_is_jump_br || (l0_br_type_i == `BR_BEQ) || (l0_br_type_i == `BR_BGEU) ||
                                       ((l0_br_type_i == `BR_BLT) &&  br_s1_s0 && !br_s2_s0) ||
                                       ((l0_br_type_i == `BR_BGE) && (!br_s1_s0 || br_s2_s0));
  (* keep = "true" *) wire br_s0_f11 = l0_is_jump_br || (l0_br_type_i == `BR_BEQ) || (l0_br_type_i == `BR_BLTU) ||
                                       ((l0_br_type_i == `BR_BLT) && (br_s1_s0 || !br_s2_s0)) ||
                                       ((l0_br_type_i == `BR_BGE) && !br_s1_s0 &&  br_s2_s0);

  (* keep = "true" *) wire br_s1_f00 = l1_is_jump_br || (l1_br_type_i == `BR_BNE) || (l1_br_type_i == `BR_BGEU) ||
                                       ((l1_br_type_i == `BR_BLT) &&  br_s1_s1 && !br_s2_s1) ||
                                       ((l1_br_type_i == `BR_BGE) && (!br_s1_s1 || br_s2_s1));
  (* keep = "true" *) wire br_s1_f01 = l1_is_jump_br || (l1_br_type_i == `BR_BNE) || (l1_br_type_i == `BR_BLTU) ||
                                       ((l1_br_type_i == `BR_BLT) && (br_s1_s1 || !br_s2_s1)) ||
                                       ((l1_br_type_i == `BR_BGE) && !br_s1_s1 &&  br_s2_s1);
  (* keep = "true" *) wire br_s1_f10 = l1_is_jump_br || (l1_br_type_i == `BR_BEQ) || (l1_br_type_i == `BR_BGEU) ||
                                       ((l1_br_type_i == `BR_BLT) &&  br_s1_s1 && !br_s2_s1) ||
                                       ((l1_br_type_i == `BR_BGE) && (!br_s1_s1 || br_s2_s1));
  (* keep = "true" *) wire br_s1_f11 = l1_is_jump_br || (l1_br_type_i == `BR_BEQ) || (l1_br_type_i == `BR_BLTU) ||
                                       ((l1_br_type_i == `BR_BLT) && (br_s1_s1 || !br_s2_s1)) ||
                                       ((l1_br_type_i == `BR_BGE) && !br_s1_s1 &&  br_s2_s1);

  wire br_take_s0;
  wire br_take_s1;
  sukuna_ex_mux4_lut u_br_take_s0 (
    .s0_i (br_cmp_ltu_s0),
    .s1_i (br_cmp_eq_s0),
    .d00_i(br_s0_f00),
    .d01_i(br_s0_f01),
    .d10_i(br_s0_f10),
    .d11_i(br_s0_f11),
    .y_o  (br_take_s0)
  );
  sukuna_ex_mux4_lut u_br_take_s1 (
    .s0_i (br_cmp_ltu_s1),
    .s1_i (br_cmp_eq_s1),
    .d00_i(br_s1_f00),
    .d01_i(br_s1_f01),
    .d10_i(br_s1_f10),
    .d11_i(br_s1_f11),
    .y_o  (br_take_s1)
  );

  (* keep = "true" *) wire br_go_no_stall = m_valid && !priv_has_exc && !flush_pipe_i && !interrupt_pending_i;

  // --------------------------------------------------------------------------
  // INT-EU Operand Routing (Lane 0 only — 0-MUX direct from m_src1/2!)
  // AUIPC PC & OP-IMM/LUI/AUIPC imm are pre-muxed in ID; JAL/JALR/CSR/FP
  // inject into u_int_eu/result_o via ext_wb_* so int_wb_data has 0 muxes!
  // --------------------------------------------------------------------------
  wire l0_op_is_fp  = m_is_fp;
  wire l0_op_is_sys = m_is_sys;
  wire ma_irq_preempt;
  wire int_valid    = !int_freeze && m_valid && m_int_en && !l0_op_is_fp && !l0_op_is_sys &&
                      !is_jump0 && !priv_has_exc && !interrupt_pending_i;

  wire [XLEN-1:0] int_src1    = m_src1;
  wire [XLEN-1:0] int_src2    = m_src2;
  wire [XLEN-1:0] int_src1_b  = m_src1_b;
  wire [XLEN-1:0] int_src2_b  = m_src2_b;
  wire            int_is_word = m_is_word;
  wire            int_is_sub  = (m_alu_op == `ALU_SUB) || (m_alu_op == `ALU_SLT) ||
                                (m_alu_op == `ALU_SLTU) || is_branch0;

  wire [XLEN-1:0] jump_link_pc = ex_m_pc4_i;
  // Decouple ext_wb_valid from cmp_ltu (is_jump0 is always taken -> only check fast 1-LUT4 br_target_bit1!)
  wire br_target_bit1;
  wire            ext_wb_valid = (!ex_freeze && ((is_csr_op && !csr_illegal) || (is_jump0 && !br_target_bit1 && !interrupt_pending_i))) || fp_commit_now;
  // Data-mux select decoupled from ex_freeze and fp_resp_valid_i
  wire            fp_in_ex     = fp_int_done_q;
  wire [4:0]      ext_wb_rd    = m_rd;
  wire [XLEN-1:0] ext_wb_data  = fp_in_ex ? fp_int_res_q :
                                 {ex_is_jump_hi_i ? jump_link_pc[XLEN-1:32] : csr_rdata_q[XLEN-1:32],
                                  ex_is_jump_lo_i ? jump_link_pc[31:0]      : csr_rdata_q[31:0]};

  wire            int_out_valid;
  wire [4:0]      int_out_rd;
  wire [4:0]      int_out_rd_next;
  wire            ma_busy;

  sukuna_int_eu #(
    .XLEN   (XLEN),
    .MUL_LAT(MUL_LAT)
  ) u_int_eu (
    .clk_i           (clk_i),
    .rst_ni          (rst_ni),
    .flush_i         (flush_i),
    .stall_i         (int_freeze),
    .valid_i         (int_valid),
    .alu_op_i        (m_alu_op),
    .is_sub_i        (int_is_sub),
    .is_word_i       (int_is_word),
    .src1_i          (int_src1),
    .src2_i          (int_src2),
    .src1_b_i        (int_src1_b),
    .src2_b_i        (int_src2_b),
    .src1_sh_b31_i   (m_src1_sh_b31),
    .src2_sh_lo_i    (m_src2_sh_lo),
    .src2_sh_hi_i    (m_src2_sh_hi_bus),
    .rd_i            (m_rd),
    .ext_wb_valid_i  (ext_wb_valid),
    .ext_wb_stat_i   (ex_ext_wb_stat_i),
    .fp_in_ex_i      (fp_in_ex),
    .addsub_lo_stat_i(ex_addsub_lo_stat_i),
    .addsub_hi_stat_i(ex_addsub_hi_stat_i),
    .addw_hi_stat_i  (ex_addw_hi_stat_i),
    .ext_wb_rd_i     (ext_wb_rd),
    .ext_wb_data_i   (ext_wb_data),
    .busy_o        (int_busy),
    .valid_o       (int_out_valid),
    .rd_o          (int_out_rd),
    .rd_next_o     (int_out_rd_next),
    .result_o      (int_out_result),
    .comb_valid_o  (),
    .comb_rd_o     (),
    .comb_result_o (),
    .cmp_eq_o      (),
    .cmp_lt_o      (),
    .cmp_ltu_o     ()
  );

  // Branch / Jump Redirection Target Generation
  wire [XLEN-1:0] branch_base = (m_jump_type == `JUMP_JALR) ? m_src1 : m_pc;
  wire [XLEN-1:0] calc_target_pc;

  am_add #(
    .W      (XLEN),
    .USE_DSP(0)
  ) u_branch_adder (
    .a (branch_base),
    .b (m_imm),
    .ci(1'b0),
    .s (calc_target_pc),
    .co()
  );

  // Target bit[1] alignment check for IALIGN=32 misaligned branch/jump trap
  assign br_target_bit1      = (branch_base[1] ^ m_imm[1]) ^ (branch_base[0] & m_imm[0]);
  assign br_target_raw       = (m_jump_type == `JUMP_JALR) ? {calc_target_pc[XLEN-1:1], 1'b0} : calc_target_pc;
  wire br_misal_pre          = m_valid && !m_fetch_fault && !m_acc_fault && !m_illegal &&
                               (is_branch0 || is_jump0) && br_target_bit1;

  wire ex_stall_n_br;
  (* keep = "true" *) wire br_misal_go_no_stall = !flush_i && !interrupt_pending_i && br_misal_pre;
  wire br_redirect_valid_int;
  wire br_flush_pipe_int;
  wire br_misal_d;

  sukuna_ex_br_flush_lut u_br_redirect_lut (
    .trap_flush_i(trap_flush_i),
    .stall_n_i   (ex_stall_n_br),
    .go_i        (br_go_no_stall),
    .s1_older_i  (slot1_is_older_i),
    .take_s0_i   (br_take_s0),
    .take_s1_i   (br_take_s1),
    .y_o         (br_redirect_valid_int)
  );
  sukuna_ex_br_flush_lut u_br_flush_lut (
    .trap_flush_i(trap_flush_i),
    .stall_n_i   (ex_stall_n_br),
    .go_i        (br_go_no_stall),
    .s1_older_i  (slot1_is_older_i),
    .take_s0_i   (br_take_s0),
    .take_s1_i   (br_take_s1),
    .y_o         (br_flush_pipe_int)
  );
  sukuna_ex_br_misal_lut u_br_misal_lut (
    .stall_n_i (ex_stall_n_br),
    .go_i      (br_misal_go_no_stall),
    .s1_older_i(slot1_is_older_i),
    .take_s0_i (br_take_s0),
    .take_s1_i (br_take_s1),
    .y_o       (br_misal_d)
  );

  assign branch_mispredict_o = ex_stall_n_br && br_go_no_stall && (slot1_is_older_i ? br_take_s1 : br_take_s0);
  assign br_redirect_valid_o = br_redirect_valid_int;
  assign br_flush_pipe_o     = br_flush_pipe_int;
  assign branch_target_o     = br_target_raw;

  // --------------------------------------------------------------------------
  // MA-EU Selection & In-Order Memory Commit (Blocker A + Blocker 2 Precise!)
  // --------------------------------------------------------------------------
  wire            ma_valid  = ((ma_en_l0_i && l0_valid_i && !priv_has_exc) || (ma_en_l1_i && l1_valid_i && !priv_has_exc));
  wire [XLEN-1:0] ma_pc     = ma_en_l0_i ? l0_pc_i     : l1_pc_i;
  wire [7:0]      ma_raw_op = ma_en_l0_i ? l0_mem_op_i : l1_mem_op_i;
  wire [7:0]      ma_op     = cbo_inval_as_flush ? {`AMO_CBO_FLUSH, ma_raw_op[3:0]} : ma_raw_op;
  wire [4:0]      ma_rd     = ma_en_l0_i ? l0_rd_i     : l1_rd_i;
  wire [XLEN-1:0] ma_base   = ma_en_l0_i ? fwd_l0_src1_b : fwd_l1_src1_b;
  wire [XLEN-1:0] ma_offset = ma_en_l0_i ? l0_imm_i    : l1_imm_i;
  wire            ma_is_fp_store = (ma_raw_op[7:4] == `AMO_FP) && ma_raw_op[3];
  wire [XLEN-1:0] ma_wdata  = ma_is_fp_store ? fwd_fpr_src2 : (ma_en_l0_i ? fwd_l0_src2_b : fwd_l1_src2_b);

  // Preempt eligible EX instructions when async IRQ is pending (drain in-flight MA & WB CSR/sys first!)
  // Moves IRQ acceptance to l0_force_irq_q so WB irq_taken is 1 FF (breaks ma_busy -> u_wb -> trap_flush!)
  wire ex_irq_elig        = m_valid && !priv_has_exc && !is_priv_op && !is_csr_op && !is_fp_op;
  reg  wb_sys_no_misal_q;
  wire wb_sys_in_flight   = wb_sys_no_misal_q || br_misal_q;
  wire ex_irq_wait        = ma_busy || ma_out_valid || wb_l0_pending_q || wb_sys_in_flight;
  wire irq_ma_drain_stall = interrupt_pending_i && ex_irq_elig && ex_irq_wait;
  assign ma_irq_preempt   = ex_irq_elig && !ex_freeze && !flush_i && interrupt_pending_i && !ex_irq_wait;
  // The flush and the stall arrive last
  (* keep = "true" *) wire ma_req_pre   = ma_valid && !interrupt_pending_i;
  (* keep = "true" *) wire ma_req_valid = ma_req_pre && !ex_freeze && !flush_i;

  wire            ma_busy_l1i;
  wire            ma_accept_rdy;
  wire            ma_accept_rdy_l1i;
  wire            ma_hold;
  wire            ma_hold_l1i;
  wire            al_safe;
  wire            ma_s1_valid, ma_s1_is_fp, ma_s1_has_gpr_rd;
  wire            ma_s1_is_fp_ex, ma_s1_has_gpr_rd_ex, ma_s1_is_fp_fp;
  wire [4:0]      ma_s1_rd;
  wire            ma_s2_valid, ma_s2_is_fp, ma_s2_has_gpr_rd;
  wire            ma_s2_is_fp_ex, ma_s2_has_gpr_rd_ex;
  wire [4:0]      ma_s2_rd;
  wire            ma_al_valid, ma_al_is_fp, ma_al_has_gpr_rd;
  wire            ma_al_is_fp_ex, ma_al_has_gpr_rd_ex;
  wire [4:0]      ma_al_rd;
  wire [2:0]      ma_safe_seq_l1i, ma_safe_seq_ex, ma_safe_seq_id;

  wire            ma_out_valid, ma_out_writes_fpr, ma_out_exc;
  wire [XLEN-1:0] ma_out_pc, ma_out_rdata, ma_out_tval;
  wire [4:0]      ma_out_rd;
  wire [5:0]      ma_out_cause;

  wire [4:0]      m_seq   = slot1_is_older_i ? l1_seq_i : l0_seq_i;
  wire [4:0]      ma_seq  = ma_en_l0_i ? l0_seq_i : l1_seq_i;
  wire [4:0]      ma_out_seq;
  wire [4:0]      ma_out_seq_next;

  sukuna_agu_eu #(
    .XLEN       (XLEN),
    .VADDR_WIDTH(VADDR_WIDTH),
    .PADDR_WIDTH(PADDR_WIDTH)
  ) u_agu_eu (
    .clk_i                 (clk_i),
    .rst_ni                (rst_ni),
    .trap_flush_i          (trap_flush_i),
    .req_valid_i           (ma_req_valid),
    .req_pc_i              (ma_pc),
    .req_seq_i             (ma_seq),
    .req_op_i              (ma_op),
    .req_rd_i              (ma_rd),
    .req_base_i            (ma_base),
    .req_offset_i          (ma_offset),
    .req_wdata_i           (ma_wdata),
    .busy_o                (ma_busy),
    .busy_l1i_o            (ma_busy_l1i),
    .ma_accept_rdy_o       (ma_accept_rdy),
    .ma_accept_rdy_l1i_o   (ma_accept_rdy_l1i),
    .l1d_cancel_req_o      (l1d_cancel_req_o),
    .ma_hold_o             (ma_hold),
    .ma_hold_l1i_o         (ma_hold_l1i),
    .s1_valid_o            (ma_s1_valid),
    .s1_rd_o               (ma_s1_rd),
    .s1_is_fp_o            (ma_s1_is_fp),
    .s1_has_gpr_rd_o       (ma_s1_has_gpr_rd),
    .s1_is_fp_ex_o         (ma_s1_is_fp_ex),
    .s1_has_gpr_rd_ex_o    (ma_s1_has_gpr_rd_ex),
    .s1_is_fp_fp_o         (ma_s1_is_fp_fp),
    .s2_valid_o            (ma_s2_valid),
    .s2_rd_o               (ma_s2_rd),
    .s2_is_fp_o            (ma_s2_is_fp),
    .s2_has_gpr_rd_o       (ma_s2_has_gpr_rd),
    .s2_is_fp_ex_o         (ma_s2_is_fp_ex),
    .s2_has_gpr_rd_ex_o    (ma_s2_has_gpr_rd_ex),
    .al_valid_o            (ma_al_valid),
    .al_rd_o               (ma_al_rd),
    .al_is_fp_o            (ma_al_is_fp),
    .al_has_gpr_rd_o       (ma_al_has_gpr_rd),
    .al_is_fp_ex_o         (ma_al_is_fp_ex),
    .al_has_gpr_rd_ex_o    (ma_al_has_gpr_rd_ex),
    .ma_issue_seq_o        (ma_issue_seq),
    .ma_safe_seq_o         (ma_safe_seq),
    .ma_safe_seq_l1i_o     (ma_safe_seq_l1i),
    .ma_safe_seq_ex_o      (ma_safe_seq_ex),
    .ma_safe_seq_id_o      (ma_safe_seq_id),
    .al_safe_o             (al_safe),
    .fpr_slot_i            (fp_fpr_slot_i),
    .snoop_inv_valid_i     (snoop_inv_valid_i),
    .snoop_inv_paddr_w_i   (snoop_inv_paddr_w_i),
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
    .l1d_req_ready_i       (l1d_req_ready_i),
    .l1d_resp_valid_i      (l1d_resp_valid_i),
    .l1d_rdata_i           (l1d_rdata_i),
    .l1d_resp_err_i        (l1d_resp_err_i),
    .l1d_done_i            (l1d_done_i),
    .l1d_err_next_i        (l1d_err_next_i),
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
    .resp_valid_o          (ma_out_valid),
    .resp_pc_o             (ma_out_pc),
    .resp_seq_o            (ma_out_seq),
    .resp_seq_next_o       (ma_out_seq_next),
    .resp_rd_o             (ma_out_rd),
    .resp_rdata_o          (ma_out_rdata),
    .resp_writes_fpr_o     (ma_out_writes_fpr),
    .resp_exc_o            (ma_out_exc),
    .resp_cause_o          (ma_out_cause),
    .resp_tval_o           (ma_out_tval)
  );

  assign ma_s1_valid_o       = ma_s1_valid;
  assign ma_s1_rd_o          = ma_s1_rd;
  assign ma_s1_is_fp_o       = ma_s1_is_fp;
  assign ma_s1_has_gpr_rd_o  = ma_s1_has_gpr_rd;
  assign ma_s2_valid_o       = ma_s2_valid;
  assign ma_s2_rd_o          = ma_s2_rd;
  assign ma_s2_is_fp_o       = ma_s2_is_fp;
  assign ma_s2_has_gpr_rd_o  = ma_s2_has_gpr_rd;
  assign ma_al_valid_o       = ma_al_valid;
  assign ma_al_rd_o          = ma_al_rd;
  assign ma_al_is_fp_o       = ma_al_is_fp;
  assign ma_al_has_gpr_rd_o  = ma_al_has_gpr_rd;
  assign ma_wb_data          = ma_out_rdata;
  assign ma_busy_o           = ma_busy;

  // --------------------------------------------------------------------------
  // FPU request queue: confirmation, issue and retirement
  // --------------------------------------------------------------------------
  wire [2:0] safe_next_seq = ma_safe_seq + 3'd1;
  wire q0_conf_now = q0_conf_q || (ma_safe_seq == q0_wseq_q) || (al_safe && (safe_next_seq == q0_wseq_q));
  wire q1_conf_now = q1_conf_q || (ma_safe_seq == q1_wseq_q) || (al_safe && (safe_next_seq == q1_wseq_q));

  // A one-cycle FPR writer (FMV, FSGNJ) writes three cycles after it is taken,
  // as the FP load in S1 does: it waits, and the next FP load gives way once
  wire q0_port_block = q0_len_q[0] && !q0_int_q && ma_s1_is_fp_fp;
  wire fp_port_refused = q0_valid_q && q0_conf_q && q0_port_block;

  assign fp_req_valid_o = q0_valid_q && q0_conf_q;
  // Kept apart from the request: the FPU uses it in its ready only
  assign fp_req_block_o = q0_port_block;
  wire fp_take = fp_req_valid_o && fp_req_ready_i;
  wire q0_drop = trap_flush_i && !q0_conf_now;
  wire q1_drop = trap_flush_i && !q1_conf_now;
  wire q0_load = !q0_valid_q || fp_take;
  wire q0_count = q0_valid_q && q0_conf_now && !q0_cnt_q;
  wire q1_count = q1_valid_q && q1_conf_now && !q1_cnt_q;
  assign fp_retire_o = {1'b0, q0_count} + {1'b0, q1_count};

  assign fp_req_len_o    = q0_len_q;
  assign fp_req_rd_o     = q0_rd_q;
  assign fp_req_funct7_o = q0_funct7_q;
  assign fp_req_funct3_o = q0_funct3_q;
  assign fp_req_rs2_o    = q0_rs2_q;
  assign fp_req_fpr1_o   = q0_fpr1_q;
  assign fp_req_fpr2_o   = q0_fpr2_q;
  assign fp_req_fpr3_o   = q0_fpr3_q;
  assign fp_req_gpr1_o   = q0_gpr1_q;

  // The rs2 field of FCVT selects the integer type (W/WU/L/LU).  m_rs2 is a GPR
  // index and reads as 0 for FP ops, so take the raw instruction field (0 for
  // FMA, which does not use it).  No stall or flush term reaches the enables of
  // the wide registers
  wire       new_conf = ex_fp_int_i || !ma_busy;

  // Next valid bits with fp_push, which follows the EX stall, left to the last step
  (* keep = "true" *) wire q0_stay = q0_load ? (q1_valid_q && !q1_drop) : !q0_drop;
  (* keep = "true" *) wire q0_open = q0_load && !q1_valid_q;
  (* keep = "true" *) wire q1_stay = !q0_load && q1_valid_q && !q1_drop;
  (* keep = "true" *) wire q1_open = !q0_load && !q1_valid_q;
  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      q0_len_q    <= 8'd0;          q1_len_q    <= 8'd0;
      q0_rd_q     <= 5'd0;          q1_rd_q     <= 5'd0;
      q0_funct7_q <= 7'd0;          q1_funct7_q <= 7'd0;
      q0_funct3_q <= 3'd0;          q1_funct3_q <= 3'd0;
      q0_rs2_q    <= 5'd0;          q1_rs2_q    <= 5'd0;
      q0_fpr1_q   <= {XLEN{1'b0}};  q1_fpr1_q   <= {XLEN{1'b0}};
      q0_fpr2_q   <= {XLEN{1'b0}};  q1_fpr2_q   <= {XLEN{1'b0}};
      q0_fpr3_q   <= {XLEN{1'b0}};  q1_fpr3_q   <= {XLEN{1'b0}};
      q0_gpr1_q   <= {XLEN{1'b0}};  q1_gpr1_q   <= {XLEN{1'b0}};
      q0_int_q    <= 1'b0;          q1_int_q    <= 1'b0;
      q0_wseq_q   <= 3'd0;          q1_wseq_q   <= 3'd0;
    end else begin
      if (q0_load) begin
        q0_len_q    <= q1_valid_q ? q1_len_q    : fp_len;
        q0_rd_q     <= q1_valid_q ? q1_rd_q     : m_rd;
        q0_funct7_q <= q1_valid_q ? q1_funct7_q : m_csr_addr[11:5];
        q0_funct3_q <= q1_valid_q ? q1_funct3_q : eff_fp_rm;
        q0_rs2_q    <= q1_valid_q ? q1_rs2_q    : m_csr_addr[4:0];
        q0_fpr1_q   <= q1_valid_q ? q1_fpr1_q   : fwd_fpr_src1;
        q0_fpr2_q   <= q1_valid_q ? q1_fpr2_q   : fwd_fpr_src2;
        q0_fpr3_q   <= q1_valid_q ? q1_fpr3_q   : fwd_fpr_src3;
        q0_gpr1_q   <= q1_valid_q ? q1_gpr1_q   : m_src1_b;
        q0_int_q    <= q1_valid_q ? q1_int_q    : ex_fp_int_i;
        q0_wseq_q   <= q1_valid_q ? q1_wseq_q   : ma_issue_seq;
      end
      if (!q1_valid_q) begin
        q1_len_q    <= fp_len;
        q1_rd_q     <= m_rd;
        q1_funct7_q <= m_csr_addr[11:5];
        q1_funct3_q <= eff_fp_rm;
        q1_rs2_q    <= m_csr_addr[4:0];
        q1_fpr1_q   <= fwd_fpr_src1;
        q1_fpr2_q   <= fwd_fpr_src2;
        q1_fpr3_q   <= fwd_fpr_src3;
        q1_gpr1_q   <= m_src1_b;
        q1_int_q    <= ex_fp_int_i;
        q1_wseq_q   <= ma_issue_seq;
      end
    end
  end

  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      q0_valid_q       <= 1'b0;
      q1_valid_q       <= 1'b0;
      q1_valid_stall_q <= 1'b0;
      q0_conf_q        <= 1'b0;
      q1_conf_q        <= 1'b0;
      q0_cnt_q         <= 1'b0;
      q1_cnt_q         <= 1'b0;
    end else begin
      // fp_push never meets a valid q1; q1 is valid only behind a valid q0
      q0_valid_q       <= q0_stay || (q0_open && fp_push);
      q1_valid_q       <= q1_stay || (q1_open && fp_push);
      q1_valid_stall_q <= q1_stay || (q1_open && fp_push);
      q0_conf_q  <= q0_load ? (q1_valid_q ? q1_conf_now : new_conf) : q0_conf_now;
      q1_conf_q  <= q1_valid_q ? q1_conf_now : new_conf;
      q0_cnt_q   <= q0_load ? (q1_valid_q ? (q1_cnt_q || q1_count) : ex_fp_int_i) : (q0_cnt_q || q0_count);
      q1_cnt_q   <= q1_valid_q ? (q1_cnt_q || q1_count) : ex_fp_int_i;
    end
  end

  // Pending destinations: set when an F is queued, cleared with its result or
  // when a trap flush drops it
  wire        fp_m = fp_fpr_slot_i[0];   // this response writes an FP register
  (* keep = "true" *) wire [31:0] m_rd_dec = 32'd1 << m_rd;   // decoded before the late push
  wire [31:0] pend_set  = {32{fp_push_f}} & m_rd_dec;
  wire [31:0] pend_done = fp_m ? (32'd1 << fp_resp_rd_i) : 32'd0;
  wire [31:0] pend_drop = ((q0_valid_q && q0_drop && !q0_int_q) ? (32'd1 << q0_rd_q) : 32'd0) |
                          ((q1_valid_q && q1_drop && !q1_int_q) ? (32'd1 << q1_rd_q) : 32'd0);
  assign fpr_pend_o = fpr_pend_q;

  assign fp_r_we_o         = r_we_q;
  assign fp_r_rd_o         = r_rd_q;
  assign fp_r_data_o       = fp_unit_res_q;
  assign fp_r_fflags_wen_o = r_fflags_wen_q;
  assign fp_r_fflags_o     = r_fflags_q;

  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      fpr_pend_q      <= 32'd0;
      r_we_q          <= 1'b0;
      r_rd_q          <= 5'd0;
      fp_unit_res_q   <= {XLEN{1'b0}};
      r_fflags_wen_q  <= 1'b0;
      r_fflags_q      <= 5'd0;
      fp_sent_q       <= 1'b0;
      fp_int_done_q   <= 1'b0;
      fp_int_res_q    <= {XLEN{1'b0}};
      fp_int_fflags_q <= 5'd0;
    end else begin
      fpr_pend_q     <= (fpr_pend_q & ~(pend_done | pend_drop)) | pend_set;
      r_we_q         <= fp_m;
      r_rd_q         <= fp_resp_rd_i;
      fp_unit_res_q  <= fp_resp_data_i;
      r_fflags_wen_q <= fp_resp_valid_i && (|fp_resp_fflags_i);
      r_fflags_q     <= fp_resp_fflags_i;
      if (flush_i || !ex_freeze) begin
        fp_sent_q     <= 1'b0;
        fp_int_done_q <= 1'b0;
      end else begin
        if (fp_push_g)                        fp_sent_q     <= 1'b1;
        if (fp_resp_valid_i && fp_resp_wgpr_i) fp_int_done_q <= 1'b1;
      end
      if (fp_resp_valid_i && fp_resp_wgpr_i) begin
        fp_int_res_q    <= fp_resp_data_i;
        fp_int_fflags_q <= fp_resp_fflags_i;
      end
    end
  end

  // EX waits for FPU results and, with an FP load, for the FPR write port.
  // They are part of lu_wait_any_q, so no stall term is added
  wire [3:0] fp_hit = {fp_m && (fp_resp_rd_i == m_rd),      fp_m && (fp_resp_rd_i == fpr_rs3_i),
                       fp_m && (fp_resp_rd_i == fpr_rs2_i), fp_m && (fp_resp_rd_i == fpr_rs1_i)};
  reg  [3:0] fp_wait_q;
  reg        fp_port_wait_q;
  // An instruction that traps in ID has no destination here, so its wait for it
  // is dropped: no result would match
  wire [3:0] fp_wait_next = flush_i ? 4'd0 :
                            (ex_freeze ? (fp_wait_q & ~fp_hit & {!ex_sys_or_id_exc_i, 3'b111}) : id_fp_wait_i);
  // An FP load in EX writes four cycles later: it gives way to an FPU write
  // known for that cycle, and once after a one-cycle operation was refused
  wire       fp_port_wait_next = !flush_i && (ex_freeze ? ex_fp_load_i : id_fp_load_i) &&
                                 (fp_fpr_slot_i[4] || fp_port_refused);
  wire       fp_wait_any_next = (|fp_wait_next) || fp_port_wait_next;

  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      fp_wait_q      <= 4'd0;
      fp_port_wait_q <= 1'b0;
    end else begin
      fp_wait_q      <= fp_wait_next;
      fp_port_wait_q <= fp_port_wait_next;
    end
  end

  // A CSR instruction that reads or writes the flags waits until every older
  // result has added its flags; any CSR instruction waits until every queued
  // F is retired (minstret, mstatus.FS)
  wire fp_csr_wait = (ex_fflags_csr_i && ((|fpr_pend_q) || r_fflags_wen_q)) ||
                     (q0_valid_q && !q0_cnt_q) || (q1_valid_q && !q1_cnt_q);

  // Every older instruction has left EX and MA.  The last one may commit in this
  // very cycle, and the counter holds it two cycles later: a read of minstret or
  // instret waits for those two cycles.  Once started, the wait runs to its end
  wire csr_drained = is_csr_op && !csr_done_q && !int_busy && !ma_busy && !sys_ma_stall && !lu_wait_any_q &&
                     !fp_csr_wait;

  // Single-cycle INT/Branch/Jump overlap with in-flight MA (1-entry WB Hold Buffer)
  reg            wb_l0_pending_q;
  reg [2:0]      wb_l0_wait_seq_q;
  reg [XLEN-1:0] wb_hold_pc_q;
  reg [4:0]      wb_hold_seq_q;
  reg [4:0]      wb_hold_rd_q;
  wire [2:0]     ma_issue_seq, ma_safe_seq;
  wire           wb_hold     = wb_l0_pending_q && (ma_safe_seq_ex  != wb_l0_wait_seq_q);
  wire           wb_hold_l1i = wb_l0_pending_q && (ma_safe_seq_l1i != wb_l0_wait_seq_q);
  wire           wb_hold_id  = wb_l0_pending_q && (ma_safe_seq_id  != wb_l0_wait_seq_q);

  wire is_slow_int   = (m_alu_op >= `ALU_MUL && m_alu_op <= `ALU_REMU) ||
                       (m_alu_op == `ALU_SLL) || (m_alu_op == `ALU_SRL) || (m_alu_op == `ALU_SRA);
  wire l0_overlap_ok = m_valid && m_int_en && !l0_op_is_fp && !l0_op_is_sys &&
                       !priv_has_exc && !br_misal_pre && !is_slow_int && !interrupt_pending_i;
  (* keep = "true" *) wire l0_overlap_pre = l0_overlap_ok && ma_busy;
  wire l0_overlap_fire = l0_overlap_pre && !ex_freeze && !flush_i;

  // Pre-computed static stall classes combined with dynamic EX state
  reg            is_fp_op_q;
  reg            sys_csr_wen_q;
  reg            jalr_chk_q;
  reg            jalr_mis_q;
  wire ma_drain_busy     = ma_busy || ma_out_valid || !l1d_sbuf_empty_i;
  wire sys_drain_busy    = ma_drain_busy || (is_fp_op_q && int_out_valid) || sys_csr_wen_q;
  wire br_misal_fast     = ex_br_or_jal_imm1_i || (ex_is_jalr_i && (!jalr_chk_q || jalr_mis_q));
  // Wait for older MA accesses before an FP or CBO instruction that traps.
  // Privileged and CSR instructions are system instructions, which already wait
  // through ex_waits_ma_i and ex_sys_or_id_exc_i
  wire dyn_fp_exc        = m_valid && (((m_is_fp || m_is_fp_mem) && fp_off_i) || (m_fp_uses_rm && frm_bad_i));
  wire dyn_cbo_exc       = (is_cbo_inval && cbo_inval_ill_i) || ((is_cbo_clean || is_cbo_flush) && cbo_cf_ill_i);
  wire dyn_exc_fast      = ex_valid_i && (dyn_fp_exc || dyn_cbo_exc);
  wire ma_pipe_stall_f   = ma_hold || (ex_has_ma_i && !ma_accept_rdy);
  wire ma_serial_stall_f = ex_is_serial_ma_i && ma_drain_busy;
  wire csr_stall_f       = ex_is_csr_i && !csr_done_q;
  wire non_ma_wait_f     = (ex_waits_ma_i || dyn_exc_fast || br_misal_fast || (ex_valid_i && interrupt_pending_i)) && ma_busy;
  wire sys_ma_stall_f    = (ex_sys_or_id_exc_i || dyn_exc_fast || br_misal_fast) && sys_drain_busy;
  wire irq_drain_stall_f = ex_valid_i && interrupt_pending_i && ex_irq_wait;

  reg [6:0]      lu_wait_q;
  reg            lu_wait_any_q;

  wire [6:0] lu_m_s1 = {
    ma_s1_is_fp_ex      && (ma_s1_rd  == fpr_rs3_i),
    ma_s1_is_fp_ex      && (ma_s1_rd  == fpr_rs2_i),
    ma_s1_is_fp_ex      && (ma_s1_rd  == fpr_rs1_i),
    ma_s1_has_gpr_rd_ex && (ma_s1_rd  == l1_rs2_i),
    ma_s1_has_gpr_rd_ex && (ma_s1_rd  == l1_rs1_i),
    ma_s1_has_gpr_rd_ex && (ma_s1_rd  == l0_rs2_i),
    ma_s1_has_gpr_rd_ex && (ma_s1_rd  == l0_rs1_i)
  };
  wire [6:0] lu_m_s2 = {
    ma_s2_is_fp_ex      && (ma_s2_rd  == fpr_rs3_i),
    ma_s2_is_fp_ex      && (ma_s2_rd  == fpr_rs2_i),
    ma_s2_is_fp_ex      && (ma_s2_rd  == fpr_rs1_i),
    ma_s2_has_gpr_rd_ex && (ma_s2_rd  == l1_rs2_i),
    ma_s2_has_gpr_rd_ex && (ma_s2_rd  == l1_rs1_i),
    ma_s2_has_gpr_rd_ex && (ma_s2_rd  == l0_rs2_i),
    ma_s2_has_gpr_rd_ex && (ma_s2_rd  == l0_rs1_i)
  };

  // Sources whose load is aligning now; it is in BUF in the next cycle
  wire [6:0] lu_m_al = {
    ma_al_is_fp_ex      && (ma_al_rd  == fpr_rs3_i),
    ma_al_is_fp_ex      && (ma_al_rd  == fpr_rs2_i),
    ma_al_is_fp_ex      && (ma_al_rd  == fpr_rs1_i),
    ma_al_has_gpr_rd_ex && (ma_al_rd  == l1_rs2_i),
    ma_al_has_gpr_rd_ex && (ma_al_rd  == l1_rs1_i),
    ma_al_has_gpr_rd_ex && (ma_al_rd  == l0_rs2_i),
    ma_al_has_gpr_rd_ex && (ma_al_rd  == l0_rs1_i)
  };

  // A waiting or replaying access keeps every wait bit set
  wire [6:0] lu_wait_next  = lu_wait_q & (lu_m_s1 | lu_m_s2 | {7{ma_hold}});
  wire       lu_wait_next_any = |lu_wait_next;
  wire       id_wait_entry_any = |id_wait_entry_i;

  wire sys_ma_stall      = sys_ma_stall_f;
  // dyn_exc_fast for the stall only, decided per lane before the older one is
  // selected.  A fetch fault whose bits look like a CBO may count here as well:
  // it stalls through ex_sys_or_id_exc_i in the same cycles
  (* keep = "true" *) wire l0_dyn_cbo = ((l0_mem_op_i[7:4] == `AMO_CBO_INVAL) && cbo_inval_ill_i) ||
      (((l0_mem_op_i[7:4] == `AMO_CBO_CLEAN) || (l0_mem_op_i[7:4] == `AMO_CBO_FLUSH)) && cbo_cf_ill_i);
  (* keep = "true" *) wire l1_dyn_cbo = ((l1_mem_op_i[7:4] == `AMO_CBO_INVAL) && cbo_inval_ill_i) ||
      (((l1_mem_op_i[7:4] == `AMO_CBO_CLEAN) || (l1_mem_op_i[7:4] == `AMO_CBO_FLUSH)) && cbo_cf_ill_i);
  (* keep = "true" *) wire l0_dyn_fp  = ((l0_is_fp_i || l0_is_fp_mem_i) && fp_off_i) || (l0_fp_uses_rm_i && frm_bad_i);
  (* keep = "true" *) wire l1_dyn_fp  = ((l1_is_fp_i || l1_is_fp_mem_i) && fp_off_i) || (l1_fp_uses_rm_i && frm_bad_i);
  (* keep = "true" *) wire stall_dyn  = ex_valid_i && (slot1_is_older_i ? (l1_dyn_cbo || l1_dyn_fp)
                                                                        : (l0_dyn_cbo || l0_dyn_fp));

  // The stall classes above with the state of the MA pipe taken out: ma_busy
  // comes last, so it meets the other terms in the last LUT only
  (* keep = "true" *) wire stall_on_busy = ex_waits_ma_i || br_misal_fast || ex_is_serial_ma_i ||
                                           ex_sys_or_id_exc_i || (ex_valid_i && interrupt_pending_i);
  (* keep = "true" *) wire stall_sys_drain = ma_out_valid || !l1d_sbuf_empty_i || (is_fp_op_q && int_out_valid) ||
                                             sys_csr_wen_q;
  (* keep = "true" *) wire stall_early =
      lu_wait_any_q || csr_stall_f ||
      (ex_is_serial_ma_i && (ma_out_valid || !l1d_sbuf_empty_i)) ||
      ((ex_sys_or_id_exc_i || br_misal_fast) && stall_sys_drain) ||
      (ex_valid_i && interrupt_pending_i && (ma_out_valid || wb_l0_pending_q || wb_sys_in_flight));
  // The same with the busy units, for the stall itself.  wb_hold is a compare: it
  // and stall_early join in one step, and the busy units are gathered apart from
  // the int_busy || wb_hold of the write-back enables
  (* keep = "true" *) wire stall_unit_busy = int_busy || ((slot1_is_older_i ? l1_fp_go : l0_fp_go) && fp_wait_res);
  (* keep = "true" *) wire stall_early_eu = stall_early || wb_hold || stall_unit_busy || (stall_dyn && stall_sys_drain);
  (* keep = "true" *) wire stall_ma_pipe = ma_pipe_stall_f;
  assign non_eu_stall    = stall_early || wb_hold || (stall_on_busy && ma_busy) ||
                           (stall_dyn && (ma_busy || stall_sys_drain)) || stall_ma_pipe;
  wire other_ex_stall    = fp_busy || non_eu_stall;

  wire ma_pipe_stall_l1i = ma_hold_l1i || (ex_has_ma_i && !ma_accept_rdy_l1i);
  (* keep = "true" *) wire stall_early_eu_l1i = stall_early || wb_hold_l1i || stall_unit_busy || (stall_dyn && stall_sys_drain);
  (* keep = "true" *) wire stall_ma_pipe_l1i  = ma_pipe_stall_l1i;
  (* keep = "true", max_fanout = 64 *) wire ex_stall_n_int =
      !(stall_early_eu_l1i || ((stall_on_busy || stall_dyn) && ma_busy_l1i) || stall_ma_pipe_l1i);

  // Isolated stall pre-terms for the L1I enable leaf LUTs
  wire l1i_stall_early_int;
  wire l1i_stall_ma_pipe_int;
  sukuna_ex_stall_early_lut u_l1i_stall_early (
    .a_i(stall_early),
    .b_i(wb_hold_l1i),
    .c_i(stall_unit_busy),
    .d_i(stall_dyn),
    .e_i(stall_sys_drain),
    .y_o(l1i_stall_early_int)
  );
  sukuna_ex_stall_mapipe_lut u_l1i_stall_mapipe (
    .hold_i  (ma_hold_l1i),
    .has_ma_i(ex_has_ma_i),
    .rdy_i   (ma_accept_rdy_l1i),
    .y_o     (l1i_stall_ma_pipe_int)
  );

  assign ex_stall_o          = stall_early_eu || ((stall_on_busy || stall_dyn) && ma_busy) || stall_ma_pipe;
  (* keep = "true" *) wire ex_stall_n_br_int =
      !(stall_early_eu || ((stall_on_busy || stall_dyn) && ma_busy) || stall_ma_pipe);
  assign ex_stall_n_br       = ex_stall_n_br_int;
  assign ex_stall_n_o        = ex_stall_n_int;
  assign l1i_stall_early_o   = l1i_stall_early_int;
  assign l1i_stall_ma_pipe_o = l1i_stall_ma_pipe_int;
  assign l1i_ma_busy_o       = ma_busy_l1i;
  assign l1i_stall_on_busy_o = stall_on_busy;
  assign l1i_stall_dyn_o     = stall_dyn;
  assign int_freeze   = !int_busy && other_ex_stall;
  assign ex_freeze    = ex_stall_o;

  // --------------------------------------------------------------------------
  // Pipeline Registers to WB Stage (Lane 0: INT/CSR/FP, Lane 1: MA)
  // --------------------------------------------------------------------------
  reg            sys_was_l0_q;
  reg            sys_valid_q;
  reg            br_misal_q;
  reg [4:0]      sys_rd_q;
  reg            sys_exc_q;
  reg [5:0]      sys_cause_q;
  reg            sys_csr_flushes_q;
  reg [11:0]     sys_csr_addr_q;
  reg [XLEN-1:0] sys_csr_wdata_q;
  reg            sys_mret_q;
  reg            sys_sret_q;
  reg            sys_wfi_q;
  reg            sys_sfence_q;
  reg            sys_fence_i_q;
  reg            l0_force_irq_q;
  reg [5:0]      l0_force_irq_cause_q;
  reg            l0_force_irq_deleg_q;
  reg [XLEN-1:0] int_pc_q;
  reg [4:0]      int_wb_seq_q;
  reg [XLEN-1:0] int_pc_plus4_q;
  reg [XLEN-1:0] l0_tval_q;

  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      wb_l0_pending_q      <= 1'b0;
      wb_l0_wait_seq_q     <= 3'd0;
      wb_hold_cap_q        <= 1'b0;
      wb_hold_cap_a_q      <= 4'd0;
      wb_hold_cap_b_q      <= 4'd0;
      wb_hold_cap_br_s0_q  <= 4'd0;
      wb_hold_cap_br_s1_q  <= 4'd0;
      wb_hold_cap_br_s2_q  <= 4'd0;
      wb_hold_cap_br_s3_q  <= 4'd0;
      wb_hold_cap_sh_q     <= 1'b0;
      wb_hold_pc_q         <= {XLEN{1'b0}};
      wb_hold_seq_q        <= 5'd0;
      wb_hold_rd_q         <= 5'd0;
      wb_hold_data_q       <= {XLEN{1'b0}};
      lu_wait_q            <= 7'd0;
      lu_wait_any_q        <= 1'b0;
      ma_cap_vld_q         <= 7'd0;
      ma_cap_vld_s0_q      <= 7'd0;
      ma_cap_vld_s1_q      <= 7'd0;
      ma_cap_vld_s2_q      <= 7'd0;
      ma_cap_vld_s3_q      <= 7'd0;
      ma_cap_vld_b_s0_q    <= 4'd0;
      ma_cap_vld_b_s1_q    <= 4'd0;
      ma_cap_vld_b_s2_q    <= 4'd0;
      ma_cap_vld_b_s3_q    <= 4'd0;
      ma_cap_vld_br_s0_q   <= 4'd0;
      ma_cap_vld_br_s1_q   <= 4'd0;
      ma_cap_vld_br_s2_q   <= 4'd0;
      ma_cap_vld_br_s3_q   <= 4'd0;
      ma_cap_vld_sh_q      <= 4'd0;
      ma_cap_data_q[0]     <= {XLEN{1'b0}};
      ma_cap_data_q[1]     <= {XLEN{1'b0}};
      ma_cap_data_q[2]     <= {XLEN{1'b0}};
      ma_cap_data_q[3]     <= {XLEN{1'b0}};
      ma_cap_data_q[4]     <= {XLEN{1'b0}};
      ma_cap_data_q[5]     <= {XLEN{1'b0}};
      ma_cap_data_q[6]     <= {XLEN{1'b0}};
      csr_done_q           <= 1'b0;
      instret_wait_q       <= 2'b00;
      csr_rdata_q          <= {XLEN{1'b0}};
      csr_illegal_q        <= 1'b0;
      mip_seip_sw_q        <= 1'b0;
      sys_was_l0_q         <= 1'b0;
      sys_valid_q          <= 1'b0;
      br_misal_q           <= 1'b0;
      sys_rd_q             <= 5'd0;
      sys_exc_q            <= 1'b0;
      sys_cause_q          <= 6'd0;
      sys_csr_wen_q        <= 1'b0;
      sys_csr_flushes_q    <= 1'b0;
      sys_csr_addr_q       <= 12'd0;
      sys_csr_wdata_q      <= {XLEN{1'b0}};
      sys_mret_q           <= 1'b0;
      sys_sret_q           <= 1'b0;
      sys_wfi_q            <= 1'b0;
      sys_sfence_q         <= 1'b0;
      sys_fence_i_q        <= 1'b0;
      wb_sys_no_misal_q    <= 1'b0;
      is_fp_op_q           <= 1'b0;
      jalr_chk_q           <= 1'b0;
      jalr_mis_q           <= 1'b0;
      l0_force_irq_q       <= 1'b0;
      l0_force_irq_cause_q <= 6'd0;
      l0_force_irq_deleg_q <= 1'b0;
      int_pc_q             <= {XLEN{1'b0}};
      int_wb_seq_q         <= 5'd0;
      int_pc_plus4_q       <= 64'd4;
      l0_tval_q            <= {XLEN{1'b0}};
    end else begin
      // 1-Entry WB Hold Buffer (cleared ONLY on trap_flush_i or commit; never on branch flush_pipe_q!)
      if (trap_flush_i) begin
        wb_l0_pending_q     <= 1'b0;
        wb_hold_cap_q       <= 1'b0;
        wb_hold_cap_a_q     <= 4'd0;
        wb_hold_cap_b_q     <= 4'd0;
        wb_hold_cap_br_s0_q <= 4'd0;
        wb_hold_cap_br_s1_q <= 4'd0;
        wb_hold_cap_br_s2_q <= 4'd0;
        wb_hold_cap_br_s3_q <= 4'd0;
        wb_hold_cap_sh_q    <= 1'b0;
      end else if (wb_hold) begin
        wb_l0_pending_q     <= 1'b1;
        wb_hold_cap_a_q     <= 4'hF;
        wb_hold_cap_b_q     <= 4'hF;
        wb_hold_cap_br_s0_q <= 4'hF;
        wb_hold_cap_br_s1_q <= 4'hF;
        wb_hold_cap_br_s2_q <= 4'hF;
        wb_hold_cap_br_s3_q <= 4'hF;
        wb_hold_cap_sh_q    <= 1'b1;
        if (!wb_hold_cap_q) begin
          wb_hold_cap_q  <= 1'b1;
          wb_hold_pc_q   <= int_pc_q;
          wb_hold_seq_q  <= int_wb_seq_q;
          wb_hold_rd_q   <= int_out_rd;
          wb_hold_data_q <= int_out_result;
        end
      end else begin
        wb_hold_cap_q       <= 1'b0;
        wb_hold_cap_a_q     <= 4'd0;
        wb_hold_cap_b_q     <= 4'd0;
        wb_hold_cap_br_s0_q <= 4'd0;
        wb_hold_cap_br_s1_q <= 4'd0;
        wb_hold_cap_br_s2_q <= 4'd0;
        wb_hold_cap_br_s3_q <= 4'd0;
        wb_hold_cap_sh_q    <= 1'b0;
        wb_l0_pending_q     <= l0_overlap_fire;
        if (l0_overlap_fire) begin
          wb_l0_wait_seq_q <= ma_issue_seq;
        end
      end

      lu_wait_q     <= flush_i ? 7'd0 : (ex_freeze ? lu_wait_next : id_wait_entry_i);
      lu_wait_any_q <= (!flush_i && (ex_freeze ? lu_wait_next_any : id_wait_entry_any)) || fp_wait_any_next;

      // ma_cap_vld_q[k] = 0: this cycle's BUF holds the newest value of source k.
      // A matching load in ALN is in BUF next cycle, so it is taken again
      if (flush_i || !ex_freeze) begin
        ma_cap_vld_q       <= 7'd0;
        ma_cap_vld_s0_q    <= 7'd0;
        ma_cap_vld_s1_q    <= 7'd0;
        ma_cap_vld_s2_q    <= 7'd0;
        ma_cap_vld_s3_q    <= 7'd0;
        ma_cap_vld_b_s0_q  <= 4'd0;
        ma_cap_vld_b_s1_q  <= 4'd0;
        ma_cap_vld_b_s2_q  <= 4'd0;
        ma_cap_vld_b_s3_q  <= 4'd0;
        ma_cap_vld_br_s0_q <= 4'd0;
        ma_cap_vld_br_s1_q <= 4'd0;
        ma_cap_vld_br_s2_q <= 4'd0;
        ma_cap_vld_br_s3_q <= 4'd0;
        ma_cap_vld_sh_q    <= 4'd0;
      end else begin
        ma_cap_vld_q       <= ~(lu_m_al | {fp_hit[2:0], 4'd0});
        ma_cap_vld_s0_q    <= ~(lu_m_al | {fp_hit[2:0], 4'd0});
        ma_cap_vld_s1_q    <= ~(lu_m_al | {fp_hit[2:0], 4'd0});
        ma_cap_vld_s2_q    <= ~(lu_m_al | {fp_hit[2:0], 4'd0});
        ma_cap_vld_s3_q    <= ~(lu_m_al | {fp_hit[2:0], 4'd0});
        ma_cap_vld_b_s0_q  <= ~lu_m_al[3:0];
        ma_cap_vld_b_s1_q  <= ~lu_m_al[3:0];
        ma_cap_vld_b_s2_q  <= ~lu_m_al[3:0];
        ma_cap_vld_b_s3_q  <= ~lu_m_al[3:0];
        ma_cap_vld_br_s0_q <= ~lu_m_al[3:0];
        ma_cap_vld_br_s1_q <= ~lu_m_al[3:0];
        ma_cap_vld_br_s2_q <= ~lu_m_al[3:0];
        ma_cap_vld_br_s3_q <= ~lu_m_al[3:0];
        ma_cap_vld_sh_q    <= ~lu_m_al[3:0];
      end
      if (!ma_cap_vld_q[0] && (fwd_sel_l0_rs1_ctrl == FWD_MA_WB)) ma_cap_data_q[0] <= ma_wb_data;
      if (!ma_cap_vld_q[1] && (fwd_sel_l0_rs2_ctrl == FWD_MA_WB)) ma_cap_data_q[1] <= ma_wb_data;
      if (!ma_cap_vld_q[2] && (fwd_sel_l1_rs1_ctrl == FWD_MA_WB)) ma_cap_data_q[2] <= ma_wb_data;
      if (!ma_cap_vld_q[3] && (fwd_sel_l1_rs2_ctrl == FWD_MA_WB)) ma_cap_data_q[3] <= ma_wb_data;
      if (!ma_cap_vld_q[4] && (fwd_sel_fpr_rs1_i != FWD_NONE))
        ma_cap_data_q[4] <= (fwd_sel_fpr_rs1_i == FWD_MA_WB) ? ma_wb_data : fp_unit_res_q;
      if (!ma_cap_vld_q[5] && (fwd_sel_fpr_rs2_i != FWD_NONE))
        ma_cap_data_q[5] <= (fwd_sel_fpr_rs2_i == FWD_MA_WB) ? ma_wb_data : fp_unit_res_q;
      if (!ma_cap_vld_q[6] && (fwd_sel_fpr_rs3_i != FWD_NONE))
        ma_cap_data_q[6] <= (fwd_sel_fpr_rs3_i == FWD_MA_WB) ? ma_wb_data : fp_unit_res_q;

      if (flush_i || !ex_freeze) begin
        jalr_chk_q <= 1'b0;
        jalr_mis_q <= 1'b0;
      end else if (ex_is_jalr_i && !lu_wait_any_q && !jalr_chk_q) begin
        jalr_chk_q <= 1'b1;
        jalr_mis_q <= br_target_bit1;
      end

      if (!csr_done_q) begin
        csr_rdata_q   <= csr_rdata_i;
        csr_illegal_q <= csr_illegal_i;
        mip_seip_sw_q <= mip_seip_sw_i;
      end
      instret_wait_q <= (!flush_i && !csr_done_q && ((csr_drained && ex_instret_csr_i) || instret_wait_q[0])) ?
                        {instret_wait_q[0], 1'b1} : 2'b00;
      if (flush_i) begin
        csr_done_q <= 1'b0;
      end else if ((csr_drained && !ex_instret_csr_i) || (!csr_done_q && instret_wait_q[1])) begin
        csr_done_q <= 1'b1;
      end else if (!ex_freeze) begin
        csr_done_q <= 1'b0;
      end

      // Unconditional datapath captures (removes 150+ FFs from ex_freeze CE!)
      sys_rd_q             <= m_rd;
      sys_cause_q          <= priv_cause;
      sys_csr_addr_q       <= m_csr_addr;
      sys_csr_flushes_q    <= csr_addr_flushes;
      sys_csr_wdata_q      <= csr_calc_wdata;
      l0_force_irq_cause_q <= interrupt_cause_i;
      l0_force_irq_deleg_q <= interrupt_deleg_i;
      if (!int_busy && !wb_hold) begin
        int_pc_q           <= m_pc;
        int_wb_seq_q       <= m_seq;
        int_pc_plus4_q     <= jump_link_pc;
      end
      l0_tval_q            <= priv_tval;

      br_misal_q <= br_misal_d;

      if (flush_i) begin
        sys_was_l0_q   <= 1'b0;
        sys_valid_q    <= 1'b0;
        sys_exc_q      <= 1'b0;
        sys_csr_wen_q  <= 1'b0;
        sys_mret_q     <= 1'b0;
        sys_sret_q     <= 1'b0;
        sys_wfi_q      <= 1'b0;
        sys_sfence_q      <= 1'b0;
        sys_fence_i_q     <= 1'b0;
        wb_sys_no_misal_q <= 1'b0;
        is_fp_op_q        <= 1'b0;
        l0_force_irq_q    <= 1'b0;
      end else if (!ex_freeze) begin
        sys_was_l0_q      <= is_csr_op || is_priv_op || priv_has_exc || br_misal_pre;
        sys_valid_q       <= m_valid && (is_csr_op || is_priv_op || priv_has_exc || ma_irq_preempt);
        sys_exc_q         <= priv_has_exc;
        sys_csr_wen_q     <= is_csr_op && csr_intends_write && !priv_has_exc;
        sys_mret_q        <= is_mret && !illegal_mret;
        sys_sret_q        <= is_sret && !illegal_sret;
        sys_wfi_q         <= is_wfi;
        sys_sfence_q      <= is_sfence && !illegal_sfence;
        sys_fence_i_q     <= is_fence_i;
        wb_sys_no_misal_q <= (is_csr_op && csr_intends_write) || is_mret || is_sret ||
                             is_wfi || is_sfence || is_fence_i || priv_has_exc || ma_irq_preempt;
        is_fp_op_q        <= is_fp_op;
        l0_force_irq_q    <= ma_irq_preempt;
      end else begin
        sys_valid_q       <= 1'b0;
        sys_exc_q         <= 1'b0;
        sys_csr_wen_q     <= 1'b0;
        sys_mret_q        <= 1'b0;
        sys_sret_q        <= 1'b0;
        sys_wfi_q         <= 1'b0;
        sys_sfence_q      <= 1'b0;
        sys_fence_i_q     <= 1'b0;
        wb_sys_no_misal_q <= 1'b0;
        l0_force_irq_q    <= 1'b0;
      end
    end
  end

  // Single unified Lane-0 WB data register (selects held WB buffer when captured)
  assign int_wb_data = wb_hold_cap_q ? wb_hold_data_q : int_out_result;

  // Decouple wb_hold from ex_wb_l0_valid_o so wb_hold never enters WB irq_ready -> trap_flush -> flush_ex!
  // (When !ma_busy_i, wb_hold is guaranteed 0; u_wb gates l0_can_commit with !l0_hold_i.)
  wire int_wb_valid = wb_hold_cap_q || sys_valid_q || br_misal_q || int_out_valid;

  // Pure FF-driven WB lane outputs (decouples ma_out_writes_fpr from Lane 0 & u_wb/u_csr!)
  assign ex_wb_l0_valid_o           = int_wb_valid;
  assign ex_wb_l0_hold_o            = wb_hold_id;
  assign ex_wb_l0_pc_o              = wb_hold_cap_q ? wb_hold_pc_q : int_pc_q;
  assign ex_wb_l0_pc_plus4_o        = int_pc_plus4_q;
  // WB lane-0 destination: the choice between the held, system or FP and integer
  // destinations is made from their next values, so that WB reads a flip-flop.
  // The stall and the trap flush arrive last, so all four cases are complete
  // before they select. A held result (wb_hold) is a stall, hence a frozen case
  wire       sys_was_l0_new   = is_csr_op || is_priv_op || priv_has_exc || br_misal_pre;
  wire       rd_go_m  = !flush_pipe_i && (int_busy ? (sys_was_l0_q || is_fp_op_q) : (sys_was_l0_new || is_fp_op));
  wire       rd_frz_m = !flush_pipe_i && (sys_was_l0_q || is_fp_op_q);
  (* keep = "true" *) wire [4:0] rd_int_frz  = int_busy ? int_out_rd_next : int_out_rd;
  (* keep = "true" *) wire [4:0] rd_next_go  = rd_go_m ? m_rd : int_out_rd_next;
  (* keep = "true" *) wire [4:0] rd_next_frz = wb_hold ? (wb_hold_cap_q ? wb_hold_rd_q : int_out_rd) :
                                               rd_frz_m ? m_rd : rd_int_frz;
  wire [4:0] wb_rd_next = trap_flush_i ? (other_ex_stall ? rd_int_frz  : int_out_rd_next) :
                                         (other_ex_stall ? rd_next_frz : rd_next_go);

  // Two copies: one addresses the register files, one feeds the ID compares
  (* dont_touch = "true" *) reg [4:0] wb_rd_q;
  (* dont_touch = "true" *) reg [4:0] wb_rd_id_q;
  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      wb_rd_q    <= 5'd0;
      wb_rd_id_q <= 5'd0;
    end else begin
      wb_rd_q    <= wb_rd_next;
      wb_rd_id_q <= wb_rd_next;
    end
  end

  assign ex_wb_l0_rd_o              = wb_rd_q;
  assign ex_wb_l0_rd_id_o           = wb_rd_id_q;
  assign ex_wb_l0_hold_cap_o        = wb_hold_cap_q;
  assign ex_wb_l0_rd_hold_o         = wb_rd_q;
  assign ex_wb_l0_rd_nonhold_o      = wb_rd_q;
  assign ex_wb_l0_data_o            = int_wb_data;
  assign ex_wb_l0_exc_o             = sys_exc_q || br_misal_q;
  assign ex_wb_l0_cause_o           = sys_cause_q;
  // br_misal_q is set only after a cycle without flush, so the redirect register
  // holds the branch target of that cycle
  assign ex_wb_l0_tval_o            = br_misal_q ? redirect_pc_i : l0_tval_q;

  assign ex_wb_l0_csr_wen_o         = sys_csr_wen_q;
  assign ex_wb_l0_csr_flushes_o     = sys_csr_flushes_q;
  assign ex_wb_l0_csr_addr_o        = sys_csr_addr_q;
  assign ex_wb_l0_csr_wdata_o       = sys_csr_wdata_q;
  assign ex_wb_l0_mret_o            = sys_mret_q;
  assign ex_wb_l0_sret_o            = sys_sret_q;
  assign ex_wb_l0_wfi_o             = sys_wfi_q;
  assign ex_wb_l0_sfence_o          = sys_sfence_q;
  assign ex_wb_l0_fence_i_o         = sys_fence_i_q;
  // The flags of a GPR-writing FP operation are added with its result; its
  // commit only marks the FP state dirty
  assign ex_wb_l0_fp_fflags_wen_o   = is_fp_op_q && (|fp_int_fflags_q);
  assign ex_wb_l0_fp_fflags_o       = fp_int_fflags_q;
  assign ex_wb_l0_force_irq_o       = l0_force_irq_q;
  assign ex_wb_l0_force_irq_cause_o = l0_force_irq_cause_q;
  assign ex_wb_l0_force_irq_deleg_o = l0_force_irq_deleg_q;

  // Valid while MA has a single output buffer whose safe sequence advances on the capture edge;
  // restore full sequence comparison if a lane-0 queue is added.
  // int_newer_q: the integer-side instruction is younger than the load in BUF.
  // Computed one cycle ahead from the next values of the two sequence numbers
  wire [4:0] seq_diff_adv  = m_seq - ma_out_seq_next;
  wire [4:0] seq_diff_kept = int_wb_seq_q - ma_out_seq_next;
  reg        int_newer_q;
  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      int_newer_q <= 1'b0;
    end else begin
      int_newer_q <= (!int_busy && !wb_hold) ? ((|seq_diff_adv)  && !seq_diff_adv[4]) :
                                               ((|seq_diff_kept) && !seq_diff_kept[4]);
    end
  end

  assign ex_wb_l1_valid_o      = ma_out_valid;
  assign ex_wb_l1_pc_o         = ma_out_pc;
  assign ex_wb_l1_rd_o         = ma_out_rd;
  assign ex_wb_l1_data_o       = ma_out_rdata;
  assign ex_wb_l1_exc_o        = ma_out_exc;
  assign ex_wb_l1_cause_o      = ma_out_cause;
  assign ex_wb_l1_tval_o       = ma_out_tval;
  assign ex_wb_l1_writes_fpr_o = ma_out_writes_fpr;
  assign ex_wb_slot1_older_o   = ma_out_valid && (!int_wb_valid || wb_hold_cap_q || int_newer_q);

`ifndef SYNTHESIS
  // The values that the flip-flops above replace, checked every cycle
  wire [4:0] l0_rd_nonhold = (sys_was_l0_q || is_fp_op_q) ? sys_rd_q : int_out_rd;
  wire [4:0] orig_l0_rd    = wb_hold_cap_q ? wb_hold_rd_q : l0_rd_nonhold;
  wire [4:0] wb_seq_diff_nohold = int_wb_seq_q - ma_out_seq;
  wire       orig_int_newer = (wb_seq_diff_nohold != 5'd0) && !wb_seq_diff_nohold[4];
  // Trap value with the branch target taken at capture time. The target of a
  // branch without an exception is never used
  reg [XLEN-1:0] orig_l0_tval_q;
  reg            orig_l0_tval_dc_q;
  wire           orig_tval_is_target = (is_branch0 || is_jump0) &&
                                       !(l0_acc_fault || l0_fetch_fault || is_ebreak || l0_illegal_exc);
  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      orig_l0_tval_q    <= {XLEN{1'b0}};
      orig_l0_tval_dc_q <= 1'b0;
    end else begin
      orig_l0_tval_q    <= orig_tval_is_target ? br_target_raw : priv_tval;
      orig_l0_tval_dc_q <= orig_tval_is_target;
    end
  end
  wire orig_is_csr_op = m_valid && !m_fetch_fault && !m_acc_fault && !m_illegal &&
                        (m_sys_op == `SYS_CSRRW || m_sys_op == `SYS_CSRRS || m_sys_op == `SYS_CSRRC);
  wire orig_is_jump0  = m_valid && (m_jump_type != `JUMP_NONE);
  wire orig_ext_wb_stat = orig_is_csr_op || orig_is_jump0;
  wire [XLEN-1:0] orig_ext_wb_data = fp_in_ex ? fp_int_res_q :
                                     orig_is_jump0 ? jump_link_pc : csr_rdata_q;

  always @(posedge clk_i) begin
    if (rst_ni) begin
      if (is_csr_op !== orig_is_csr_op) begin
        $display("ERROR [stage_ex]: is_csr_op=%b exp=%b", is_csr_op, orig_is_csr_op);
        $fatal(1, "stage_ex is_csr_op equivalence failed");
      end
      if ((is_jump0 !== orig_is_jump0) || (ex_is_jump_lo_i !== orig_is_jump0) ||
          (ex_is_jump_hi_i !== orig_is_jump0)) begin
        $display("ERROR [stage_ex]: is_jump=%b/%b/%b exp=%b",
                 is_jump0, ex_is_jump_lo_i, ex_is_jump_hi_i, orig_is_jump0);
        $fatal(1, "stage_ex is_jump equivalence failed");
      end
      if (ex_ext_wb_stat_i !== orig_ext_wb_stat) begin
        $display("ERROR [stage_ex]: ext_wb_stat=%b exp=%b", ex_ext_wb_stat_i, orig_ext_wb_stat);
        $fatal(1, "stage_ex ext_wb_stat equivalence failed");
      end
      if (ext_wb_data !== orig_ext_wb_data) begin
        $display("ERROR [stage_ex]: ext_wb_data=%016h exp=%016h", ext_wb_data, orig_ext_wb_data);
        $fatal(1, "stage_ex ext_wb_data equivalence failed");
      end
      if ((wb_rd_q !== orig_l0_rd) || (wb_rd_id_q !== orig_l0_rd)) begin
        $display("ERROR [stage_ex]: wb rd mismatch got=%0d/%0d exp=%0d", wb_rd_q, wb_rd_id_q, orig_l0_rd);
        $fatal(1, "stage_ex wb_rd_q equivalence failed");
      end
      if (int_newer_q !== orig_int_newer) begin
        $display("ERROR [stage_ex]: int_newer_q=%b exp=%b", int_newer_q, orig_int_newer);
        $fatal(1, "stage_ex int_newer_q equivalence failed");
      end
      if (jump_link_pc !== (m_pc + 64'd4)) begin
        $display("ERROR [stage_ex]: link pc=%016h exp=%016h", jump_link_pc, m_pc + 64'd4);
        $fatal(1, "stage_ex link pc equivalence failed");
      end
      if ((!orig_l0_tval_dc_q || br_misal_q || ex_wb_l0_exc_o) && (ex_wb_l0_tval_o !== orig_l0_tval_q)) begin
        $display("ERROR [stage_ex]: tval=%016h exp=%016h misal=%b exc=%b",
                 ex_wb_l0_tval_o, orig_l0_tval_q, br_misal_q, ex_wb_l0_exc_o);
        $fatal(1, "stage_ex trap value equivalence failed");
      end
    end
  end

  // Stall terms with the illegal-instruction conditions taken from the CSRs
  wire trapchk_dyn_exc     = ex_valid_i && (fp_fs_exc || fp_rm_exc || cbo_illegal || illegal_priv || csr_illegal);
  wire trapchk_non_ma_wait = (ex_waits_ma_i || trapchk_dyn_exc || br_misal_fast ||
                           (ex_valid_i && interrupt_pending_i)) && ma_busy;
  wire trapchk_sys_ma_wait = (ex_sys_or_id_exc_i || trapchk_dyn_exc || br_misal_fast) && sys_drain_busy;
  // The stall as the plain sum of its classes
  wire stallchk_other      = fp_busy || lu_wait_any_q || wb_hold || non_ma_wait_f || ma_pipe_stall_f ||
                             ma_serial_stall_f || irq_drain_stall_f || sys_ma_stall_f || csr_stall_f;

  wire [XLEN-1:0] orig_eff_ma_wb0 = ma_cap_vld_q[0] ? ma_cap_data_q[0] : ma_wb_data;
  wire [XLEN-1:0] orig_eff_ma_wb1 = ma_cap_vld_q[1] ? ma_cap_data_q[1] : ma_wb_data;
  wire [XLEN-1:0] orig_eff_ma_wb2 = ma_cap_vld_q[2] ? ma_cap_data_q[2] : ma_wb_data;
  wire [XLEN-1:0] orig_eff_ma_wb3 = ma_cap_vld_q[3] ? ma_cap_data_q[3] : ma_wb_data;
  wire [XLEN-1:0] orig_fwd_l0_src1 = (fwd_sel_l0_rs1_ctrl == FWD_INT_WB) ? int_wb_data     :
                                     (fwd_sel_l0_rs1_ctrl == FWD_MA_WB)  ? orig_eff_ma_wb0 : l0_src1_i;
  wire [XLEN-1:0] orig_fwd_l0_src2 = (fwd_sel_l0_rs2_ctrl == FWD_INT_WB) ? int_wb_data     :
                                     (fwd_sel_l0_rs2_ctrl == FWD_MA_WB)  ? orig_eff_ma_wb1 : l0_src2_i;
  wire [XLEN-1:0] orig_fwd_l1_src1 = (fwd_sel_l1_rs1_ctrl == FWD_INT_WB) ? int_wb_data     :
                                     (fwd_sel_l1_rs1_ctrl == FWD_MA_WB)  ? orig_eff_ma_wb2 : l1_src1_i;
  wire [XLEN-1:0] orig_fwd_l1_src2 = (fwd_sel_l1_rs2_ctrl == FWD_INT_WB) ? int_wb_data     :
                                     (fwd_sel_l1_rs2_ctrl == FWD_MA_WB)  ? orig_eff_ma_wb3 : l1_src2_i;
  wire            orig_cmp_eq      = (m_src1 == m_src2);
  wire            orig_cmp_ltu     = (m_src1 < m_src2);
  wire            orig_cmp_lt      = (m_src1[XLEN-1] != m_src2[XLEN-1]) ? m_src1[XLEN-1] : orig_cmp_ltu;
  reg             orig_br_taken;
  always @(*) begin
    if (is_jump0) begin
      orig_br_taken = 1'b1;
    end else begin
      case (m_br_type)
        `BR_BEQ:  orig_br_taken =  orig_cmp_eq;
        `BR_BNE:  orig_br_taken = !orig_cmp_eq;
        `BR_BLT:  orig_br_taken =  orig_cmp_lt;
        `BR_BGE:  orig_br_taken = !orig_cmp_lt;
        `BR_BLTU: orig_br_taken =  orig_cmp_ltu;
        `BR_BGEU: orig_br_taken = !orig_cmp_ltu;
        default:  orig_br_taken = 1'b0;
      endcase
    end
  end
  wire orig_br_go         = m_valid && !priv_has_exc && !ex_freeze && !flush_pipe_i && !interrupt_pending_i;
  wire orig_br_mispredict = orig_br_go && orig_br_taken;
  wire orig_br_redirect   = trap_flush_i || orig_br_mispredict;
  wire orig_br_misal_d    = !flush_i && !ex_freeze && !interrupt_pending_i && br_misal_pre && orig_br_taken;
  wire [2:0]      orig_sh_amt_hi   = {!m_is_word && m_src2[5], m_src2[4:3]};
  wire            orig_is_fp_op    = m_valid && m_is_fp && !fp_fs_off && !fp_rm_exc;
  wire            orig_fp_busy     = orig_is_fp_op && (ex_fp_int_i ? !fp_int_done_q : q1_valid_q);
  wire            orig_wb_sys_flt  = sys_csr_wen_q || sys_mret_q || sys_sret_q || sys_wfi_q ||
                                     sys_sfence_q || sys_fence_i_q || sys_exc_q || br_misal_q || l0_force_irq_q;

  always @(posedge clk_i) begin
    if (rst_ni) begin
      if (is_fp_op !== orig_is_fp_op) begin
        $display("ERROR [stage_ex]: is_fp_op=%b exp=%b", is_fp_op, orig_is_fp_op);
        $fatal(1, "stage_ex is_fp_op equivalence failed");
      end
      if ((q1_valid_stall_q !== q1_valid_q) || (fp_busy !== orig_fp_busy) ||
          (stall_unit_busy !== (int_busy || orig_fp_busy))) begin
        $display("ERROR [stage_ex]: fp_busy=%b/%b q1=%b/%b unit=%b",
                 fp_busy, orig_fp_busy, q1_valid_stall_q, q1_valid_q, stall_unit_busy);
        $fatal(1, "stage_ex fp_busy equivalence failed");
      end
      if (wb_sys_in_flight !== orig_wb_sys_flt) begin
        $display("ERROR [stage_ex]: wb_sys_in_flight=%b exp=%b", wb_sys_in_flight, orig_wb_sys_flt);
        $fatal(1, "stage_ex wb_sys_in_flight equivalence failed");
      end
      if ((l1i_stall_early_o !== stall_early_eu_l1i) || (l1i_stall_ma_pipe_o !== stall_ma_pipe_l1i)) begin
        $display("ERROR [stage_ex]: l1i stall pre-term mismatch early=%b/%b mapipe=%b/%b",
                 l1i_stall_early_o, stall_early_eu_l1i, l1i_stall_ma_pipe_o, stall_ma_pipe_l1i);
        $fatal(1, "stage_ex l1i stall pre-term equivalence failed");
      end
      if ((fwd_sel_l0_rs1_a_i[3:2] !== fwd_sel_l0_rs1_ctrl) || (fwd_sel_l0_rs1_b_i !== {2{fwd_sel_l0_rs1_ctrl}}) ||
          (fwd_sel_l0_rs1_br_i     !== {4{fwd_sel_l0_rs1_ctrl}}) ||
          (fwd_sel_l0_rs2_a_i[3:2] !== fwd_sel_l0_rs2_ctrl) || (fwd_sel_l0_rs2_b_i !== {2{fwd_sel_l0_rs2_ctrl}}) ||
          (fwd_sel_l0_rs2_br_i     !== {4{fwd_sel_l0_rs2_ctrl}}) ||
          (fwd_sel_l1_rs1_a_i[3:2] !== fwd_sel_l1_rs1_ctrl) || (fwd_sel_l1_rs1_b_i !== {2{fwd_sel_l1_rs1_ctrl}}) ||
          (fwd_sel_l1_rs1_br_i     !== {4{fwd_sel_l1_rs1_ctrl}}) ||
          (fwd_sel_l1_rs2_a_i[3:2] !== fwd_sel_l1_rs2_ctrl) || (fwd_sel_l1_rs2_b_i !== {2{fwd_sel_l1_rs2_ctrl}}) ||
          (fwd_sel_l1_rs2_br_i     !== {4{fwd_sel_l1_rs2_ctrl}})) begin
        $fatal(1, "stage_ex: fwd_sel copy mismatch");
      end
      if ((ma_cap_vld_s0_q !== ma_cap_vld_q) || (ma_cap_vld_s1_q !== ma_cap_vld_q) ||
          (ma_cap_vld_s2_q !== ma_cap_vld_q) || (ma_cap_vld_s3_q !== ma_cap_vld_q) ||
          (ma_cap_vld_b_s0_q  !== ma_cap_vld_q[3:0]) || (ma_cap_vld_b_s1_q  !== ma_cap_vld_q[3:0]) ||
          (ma_cap_vld_b_s2_q  !== ma_cap_vld_q[3:0]) || (ma_cap_vld_b_s3_q  !== ma_cap_vld_q[3:0]) ||
          (ma_cap_vld_br_s0_q !== ma_cap_vld_q[3:0]) || (ma_cap_vld_br_s1_q !== ma_cap_vld_q[3:0]) ||
          (ma_cap_vld_br_s2_q !== ma_cap_vld_q[3:0]) || (ma_cap_vld_br_s3_q !== ma_cap_vld_q[3:0]) ||
          (ma_cap_vld_sh_q    !== ma_cap_vld_q[3:0])) begin
        $fatal(1, "stage_ex: ma_cap_vld copy mismatch");
      end
      if ((wb_hold_cap_a_q     !== {4{wb_hold_cap_q}}) || (wb_hold_cap_b_q     !== {4{wb_hold_cap_q}}) ||
          (wb_hold_cap_br_s0_q !== {4{wb_hold_cap_q}}) || (wb_hold_cap_br_s1_q !== {4{wb_hold_cap_q}}) ||
          (wb_hold_cap_br_s2_q !== {4{wb_hold_cap_q}}) || (wb_hold_cap_br_s3_q !== {4{wb_hold_cap_q}}) ||
          (wb_hold_cap_sh_q    !== wb_hold_cap_q)) begin
        $fatal(1, "stage_ex: wb_hold_cap copy mismatch");
      end
      if ((m_src1_b !== m_src1) || (m_src2_b !== m_src2) ||
          (fwd_l0_src1 !== orig_fwd_l0_src1) || (fwd_l0_src2 !== orig_fwd_l0_src2) ||
          (fwd_l1_src1 !== orig_fwd_l1_src1) || (fwd_l1_src2 !== orig_fwd_l1_src2) ||
          (fwd_l0_src1_b  !== fwd_l0_src1) || (fwd_l0_src2_b  !== fwd_l0_src2) ||
          (fwd_l1_src1_b  !== fwd_l1_src1) || (fwd_l1_src2_b  !== fwd_l1_src2) ||
          (fwd_l0_src1_br !== fwd_l0_src1) || (fwd_l0_src2_br !== fwd_l0_src2) ||
          (fwd_l1_src1_br !== fwd_l1_src1) || (fwd_l1_src2_br !== fwd_l1_src2)) begin
        $fatal(1, "stage_ex: operand copy mismatch");
      end
      if ((br_cmp_eq_s0  !== (fwd_l0_src1 == fwd_l0_src2)) || (br_cmp_eq_s1  !== (fwd_l1_src1 == fwd_l1_src2)) ||
          (br_cmp_ltu_s0 !== (fwd_l0_src1 <  fwd_l0_src2)) || (br_cmp_ltu_s1 !== (fwd_l1_src1 <  fwd_l1_src2)) ||
          ((slot1_is_older_i ? br_cmp_eq_s1  : br_cmp_eq_s0)  !== orig_cmp_eq) ||
          ((slot1_is_older_i ? br_cmp_ltu_s1 : br_cmp_ltu_s0) !== orig_cmp_ltu) ||
          (m_valid && ((slot1_is_older_i ? br_take_s1 : br_take_s0) !== orig_br_taken)) ||
          (ex_stall_n_br       !== !ex_freeze) ||
          (branch_mispredict_o !== orig_br_mispredict) ||
          (br_redirect_valid_o !== orig_br_redirect) ||
          (br_flush_pipe_o     !== orig_br_redirect) ||
          (br_misal_d          !== orig_br_misal_d)) begin
        $display("ERROR [stage_ex]: branch eval mismatch misp=%b/%b redir=%b/%b fl=%b/%b misal=%b/%b",
                 branch_mispredict_o, orig_br_mispredict, br_redirect_valid_o, orig_br_redirect,
                 br_flush_pipe_o, orig_br_redirect, br_misal_d, orig_br_misal_d);
        $fatal(1, "stage_ex: branch evaluation equivalence failed");
      end
      if ((fwd_sh_l0_src1_b31 !== fwd_l0_src1[31]) || (fwd_sh_l1_src1_b31 !== fwd_l1_src1[31]) ||
          (fwd_sh_l0_src2 !== fwd_l0_src2[5:0]) || (fwd_sh_l1_src2 !== fwd_l1_src2[5:0]) ||
          (m_src1_sh_b31 !== m_src1[31]) || (m_src2_sh_lo !== m_src2[2:0]) ||
          (m_src2_sh_hi[0] !== orig_sh_amt_hi) || (m_src2_sh_hi[1] !== orig_sh_amt_hi) ||
          (m_src2_sh_hi[2] !== orig_sh_amt_hi) || (m_src2_sh_hi[3] !== orig_sh_amt_hi)) begin
        $fatal(1, "stage_ex: shifter control operand copy mismatch");
      end
      if ((non_ma_wait_f !== trapchk_non_ma_wait) || (sys_ma_stall_f !== trapchk_sys_ma_wait)) begin
        $display("ERROR [stage_ex]: stall terms %b%b exp=%b%b flush=%b pc=%016h",
                 non_ma_wait_f, sys_ma_stall_f, trapchk_non_ma_wait, trapchk_sys_ma_wait, flush_i, m_pc);
        $fatal(1, "stage_ex trap wait equivalence failed");
      end
      if ((ex_stall_o !== (int_busy || stallchk_other)) || (other_ex_stall !== stallchk_other)) begin
        $display("ERROR [stage_ex]: stall %b%b exp=%b%b pc=%016h",
                 ex_stall_o, other_ex_stall, int_busy || stallchk_other, stallchk_other, m_pc);
        $fatal(1, "stage_ex stall equivalence failed");
      end
      if ((s1_older_s1_lo_i !== slot1_is_older_i) || (s1_older_s1_hi_i !== slot1_is_older_i) ||
          (s1_older_s2_lo_i !== slot1_is_older_i) || (s1_older_s2_hi_i !== slot1_is_older_i)) begin
        $fatal(1, "stage_ex: replicated slot1_is_older mismatch");
      end
      if (lu_wait_any_q !== ((|lu_wait_q) || (|fp_wait_q) || fp_port_wait_q)) begin
        $fatal(1, "stage_ex: lu_wait_any_q mismatch");
      end
      if ((ex_freeze !== ex_stall_o) || (ex_stall_n_o !== !ex_stall_o) ||
          (int_freeze !== (!int_busy && (fp_busy || non_eu_stall)))) begin
        $fatal(1, "stage_ex: stall/freeze consistency mismatch");
      end
      if ((wb_hold !== (wb_l0_pending_q && (ma_safe_seq != wb_l0_wait_seq_q))) ||
          (wb_hold_l1i !== wb_hold) || (wb_hold_id !== wb_hold) ||
          (ma_busy_l1i !== ma_busy) || (ma_hold_l1i !== ma_hold) ||
          (ma_accept_rdy_l1i !== ma_accept_rdy) ||
          (ma_s1_is_fp_ex !== ma_s1_is_fp) || (ma_s1_has_gpr_rd_ex !== ma_s1_has_gpr_rd) ||
          (ma_s1_is_fp_fp !== ma_s1_is_fp) ||
          (ma_s2_is_fp_ex !== ma_s2_is_fp) || (ma_s2_has_gpr_rd_ex !== ma_s2_has_gpr_rd) ||
          (ma_al_is_fp_ex !== ma_al_is_fp) || (ma_al_has_gpr_rd_ex !== ma_al_has_gpr_rd) ||
          (ma_safe_seq_l1i !== ma_safe_seq) || (ma_safe_seq_ex !== ma_safe_seq) ||
          (ma_safe_seq_id !== ma_safe_seq) ||
          (stall_early_eu_l1i !== stall_early_eu) || (stall_ma_pipe_l1i !== stall_ma_pipe)) begin
        $fatal(1, "stage_ex: AGU state copy mismatch");
      end
      if ((lu_wait_q[0] && (fwd_sel_l0_rs1_ctrl != FWD_MA_WB)) ||
          (lu_wait_q[1] && (fwd_sel_l0_rs2_ctrl != FWD_MA_WB)) ||
          (lu_wait_q[2] && (fwd_sel_l1_rs1_ctrl != FWD_MA_WB)) ||
          (lu_wait_q[3] && (fwd_sel_l1_rs2_ctrl != FWD_MA_WB)) ||
          (lu_wait_q[4] && (fwd_sel_fpr_rs1_i   != FWD_MA_WB)) ||
          (lu_wait_q[5] && (fwd_sel_fpr_rs2_i   != FWD_MA_WB)) ||
          (lu_wait_q[6] && (fwd_sel_fpr_rs3_i   != FWD_MA_WB))) begin
        $fatal(1, "stage_ex: lu_wait_q active without FWD_MA_WB");
      end
      if (!ex_freeze && !flush_i && ((lu_wait_q != 7'd0) || (fp_wait_q != 4'd0) || fp_port_wait_q)) begin
        $fatal(1, "stage_ex: wait bit set on execute cycle");
      end
    end
  end
  // Every used MA_WB source reads the BUF cycle of its load, now or captured
  wire ma_gpr_out = ma_out_valid && !ma_out_writes_fpr;
  wire ma_fpr_out = ma_out_valid &&  ma_out_writes_fpr;
  wire [6:0] buf_m = {
    ma_fpr_out && (ma_out_rd == fpr_rs3_i),
    ma_fpr_out && (ma_out_rd == fpr_rs2_i),
    ma_fpr_out && (ma_out_rd == fpr_rs1_i),
    ma_gpr_out && (ma_out_rd == l1_rs2_i),
    ma_gpr_out && (ma_out_rd == l1_rs1_i),
    ma_gpr_out && (ma_out_rd == l0_rs2_i),
    ma_gpr_out && (ma_out_rd == l0_rs1_i)
  };
  wire [6:0] sel_ma_wb = {
    fwd_sel_fpr_rs3_i   == FWD_MA_WB,
    fwd_sel_fpr_rs2_i   == FWD_MA_WB,
    fwd_sel_fpr_rs1_i   == FWD_MA_WB,
    fwd_sel_l1_rs2_ctrl == FWD_MA_WB,
    fwd_sel_l1_rs1_ctrl == FWD_MA_WB,
    fwd_sel_l0_rs2_ctrl == FWD_MA_WB,
    fwd_sel_l0_rs1_ctrl == FWD_MA_WB
  };
  wire [6:0] src_live = {{3{m_valid}}, {2{l1_valid_i}}, {2{l0_valid_i}}};
  reg [6:0] cap_seen_q;
  wire [6:0] cap_seen = (ma_cap_vld_q & cap_seen_q) | (~ma_cap_vld_q & buf_m);
  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      cap_seen_q <= 7'd0;
    end else begin
      cap_seen_q <= (flush_i || !ex_freeze) ? 7'd0 : cap_seen;
      if (!flush_i && !ex_freeze && ((sel_ma_wb & src_live & ~cap_seen) != 7'd0)) begin
        $display("ERROR [stage_ex]: MA_WB operand used without the load value sel=%b live=%b seen=%b",
                 sel_ma_wb, src_live, cap_seen);
        $fatal(1, "stage_ex MA_WB operand not captured");
      end
      if (ma_hold && !ex_stall_o) begin
        $fatal(1, "stage_ex: MA holds but EX advances");
      end
    end
  end

  // FPU queue, pending bits and results
  wire u_chk_dec_uses1, u_chk_dec_uses2, u_chk_dec_uses3;
  integer    fp_k;
  reg [31:0] fp_in_unit_q;     // F taken by the FPU, result not yet in R
  reg [XLEN-1:0] fp_pc_q [0:31];   // PC of the F that writes each FP register
  reg [XLEN-1:0] fp_tbl_q [0:31];  // last FPU result of each FP register
  reg [31:0] fp_tbl_vld_q;
  reg [7:0]  fp_q0_age_q, fp_port_age_q;
  wire [31:0] fp_q_pend = ((q0_valid_q && !q0_int_q) ? (32'd1 << q0_rd_q) : 32'd0) |
                          ((q1_valid_q && !q1_int_q) ? (32'd1 << q1_rd_q) : 32'd0);
  wire [XLEN-1:0] fp_tbl_rs1 = (r_we_q && (r_rd_q == fpr_rs1_i)) ? fp_unit_res_q : fp_tbl_q[fpr_rs1_i];
  wire [XLEN-1:0] fp_tbl_rs2 = (r_we_q && (r_rd_q == fpr_rs2_i)) ? fp_unit_res_q : fp_tbl_q[fpr_rs2_i];
  wire [XLEN-1:0] fp_tbl_rs3 = (r_we_q && (r_rd_q == fpr_rs3_i)) ? fp_unit_res_q : fp_tbl_q[fpr_rs3_i];
  // A result in R is visible before the table takes it
  wire fp_tbl_ok1 = fp_tbl_vld_q[fpr_rs1_i] || (r_we_q && (r_rd_q == fpr_rs1_i));
  wire fp_tbl_ok2 = fp_tbl_vld_q[fpr_rs2_i] || (r_we_q && (r_rd_q == fpr_rs2_i));
  wire fp_tbl_ok3 = fp_tbl_vld_q[fpr_rs3_i] || (r_we_q && (r_rd_q == fpr_rs3_i));
  wire fp_src1_live = is_fp_op && u_chk_dec_uses1;
  wire fp_src2_live = (is_fp_op || (m_valid && m_is_fp_mem)) && u_chk_dec_uses2;
  wire fp_src3_live = is_fp_op && u_chk_dec_uses3;
  // EX waiting for a result that nothing will give: the register is not
  // pending and no result for it arrives.  One cycle is allowed, the entry of
  // an instruction that traps in ID
  wire [3:0] fp_wait_lost = fp_wait_q & ~fp_hit &
                            {!fpr_pend_q[m_rd], !fpr_pend_q[fpr_rs3_i],
                             !fpr_pend_q[fpr_rs2_i], !fpr_pend_q[fpr_rs1_i]} &
                            {4{ex_freeze && !flush_i}};
  reg  [3:0] fp_wait_lost_q;

  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      fp_in_unit_q  <= 32'd0;
      fp_tbl_vld_q  <= 32'd0;
      fp_q0_age_q   <= 8'd0;
      fp_port_age_q <= 8'd0;
      fp_wait_lost_q <= 4'd0;
    end else begin
      fp_wait_lost_q <= fp_wait_lost;
      if ((fp_wait_lost & fp_wait_lost_q) != 4'd0) begin
        $display("ERROR [stage_ex]: wait=%b pc=%h m_rd=%0d rs=%0d,%0d,%0d", fp_wait_lost, m_pc, m_rd,
                 fpr_rs1_i, fpr_rs2_i, fpr_rs3_i);
        $fatal(1, "stage_ex: waiting for an FP result that is not coming");
      end
      if (flush_i && fp_sent_q) begin
        $fatal(1, "stage_ex: flush of a sent FP instruction");
      end
      if (fp_resp_valid_i && fp_resp_wgpr_i && (!fp_sent_q || fp_int_done_q)) begin
        $fatal(1, "stage_ex: FP GPR response without a waiting instruction");
      end
      if (q1_valid_q && !q0_valid_q) begin
        $fatal(1, "stage_ex: FP queue entry behind an empty q0");
      end
      if (fp_push && q1_valid_q) begin
        $fatal(1, "stage_ex: FP queue overflow");
      end
      if (is_fp_op && priv_has_exc) begin
        $fatal(1, "stage_ex: FP operation with its own exception");
      end
      if (m_valid && (m_is_fp || m_is_fp_mem) && other_valid) begin
        $fatal(1, "stage_ex: paired FP instruction");
      end
      if (is_fp_op && (ex_fp_int_i !== ((m_csr_addr[11:7] == 5'b11100) || (m_csr_addr[11:7] == 5'b10100) ||
                                         (m_csr_addr[11:7] == 5'b11000)))) begin
        $fatal(1, "stage_ex: FP destination class mismatch");
      end
      if (fp_m && !fpr_pend_q[fp_resp_rd_i]) begin
        $fatal(1, "stage_ex: FPU write of a register that is not pending");
      end
      if (fp_m !== (fp_resp_valid_i && !fp_resp_wgpr_i)) begin
        $fatal(1, "stage_ex: FPU write slot and response disagree");
      end
      if (fp_push_f && fpr_pend_q[m_rd]) begin
        $fatal(1, "stage_ex: pending FP register written again");
      end
      if ((fp_q_pend & fp_in_unit_q) != 32'd0) begin
        $fatal(1, "stage_ex: FP register both queued and in the FPU");
      end
      if (fpr_pend_q !== (fp_q_pend | fp_in_unit_q)) begin
        $display("ERROR [stage_ex]: pend=%08h queue=%08h fpu=%08h", fpr_pend_q, fp_q_pend, fp_in_unit_q);
        $fatal(1, "stage_ex: pending bits differ from queued and FPU writers");
      end
      if ((q0_drop && q0_valid_q && (q0_conf_q || q0_cnt_q)) || (q1_drop && q1_valid_q && (q1_conf_q || q1_cnt_q))) begin
        $fatal(1, "stage_ex: confirmed FP entry dropped");
      end
      if (fp_take && !q0_conf_q) begin
        $fatal(1, "stage_ex: unconfirmed FP entry issued");
      end
      if (fp_take && q0_port_block) begin
        $fatal(1, "stage_ex: FP entry taken while the write port is taken");
      end
      if (!ex_freeze && !flush_i) begin
        if (fp_src1_live && (fwd_sel_fpr_rs1_i == FWD_INT_WB) &&
            (fpr_pend_q[fpr_rs1_i] || !fp_tbl_ok1 || (fwd_fpr_src1 !== fp_tbl_rs1))) begin
          $fatal(1, "stage_ex: FP source 1 does not have the newest FPU result");
        end
        if (fp_src2_live && (fwd_sel_fpr_rs2_i == FWD_INT_WB) &&
            (fpr_pend_q[fpr_rs2_i] || !fp_tbl_ok2 || (fwd_fpr_src2 !== fp_tbl_rs2))) begin
          $fatal(1, "stage_ex: FP source 2 does not have the newest FPU result");
        end
        if (fp_src3_live && (fwd_sel_fpr_rs3_i == FWD_INT_WB) &&
            (fpr_pend_q[fpr_rs3_i] || !fp_tbl_ok3 || (fwd_fpr_src3 !== fp_tbl_rs3))) begin
          $fatal(1, "stage_ex: FP source 3 does not have the newest FPU result");
        end
      end

      if (fp_push_f)            fp_pc_q[m_rd] <= m_pc;
      if (fp_take && !q0_int_q) fp_in_unit_q[q0_rd_q] <= 1'b1;
      if (fp_m)                 fp_in_unit_q[fp_resp_rd_i] <= 1'b0;
      if (r_we_q) begin
        fp_tbl_q[r_rd_q]     <= fp_unit_res_q;
        fp_tbl_vld_q[r_rd_q] <= 1'b1;
      end

      fp_q0_age_q <= (q0_valid_q && !fp_take) ? fp_q0_age_q + 8'd1 : 8'd0;
      fp_port_age_q <= fp_port_wait_q ? fp_port_age_q + 8'd1 : 8'd0;
      if ((fp_q0_age_q == 8'd200) || (fp_port_age_q == 8'd200)) begin
        $fatal(1, "stage_ex: FP queue head or FP load port wait stuck for 200 cycles");
      end
    end
  end

  // Every MA_WB source takes the value of the youngest older load of its
  // register, not of an earlier one. A load is accepted only when EX advances,
  // so the table holds the loads older than the instructions in EX
  reg [31:0] gpr_ld_q, fpr_ld_q;
  reg [4:0]  gpr_ld_seq_q [0:31];
  reg [4:0]  fpr_ld_seq_q [0:31];
  wire       ld_accept     = ma_req_valid && ma_accept_rdy;
  wire       ld_is_fpr     = (ma_op[7:4] == `AMO_FP) && !ma_op[3];
  wire [6:0] ld_exp_vld    = {fpr_ld_q[fpr_rs3_i], fpr_ld_q[fpr_rs2_i], fpr_ld_q[fpr_rs1_i],
                              gpr_ld_q[l1_rs2_i], gpr_ld_q[l1_rs1_i],
                              gpr_ld_q[l0_rs2_i], gpr_ld_q[l0_rs1_i]};
  wire [34:0] ld_exp_seq   = {fpr_ld_seq_q[fpr_rs3_i], fpr_ld_seq_q[fpr_rs2_i], fpr_ld_seq_q[fpr_rs1_i],
                              gpr_ld_seq_q[l1_rs2_i], gpr_ld_seq_q[l1_rs1_i],
                              gpr_ld_seq_q[l0_rs2_i], gpr_ld_seq_q[l0_rs1_i]};
  reg        cap_tag_vld_q [0:6];
  reg [4:0]  cap_tag_seq_q [0:6];
  integer    src_k;

  // Sources that each instruction in EX actually reads
  wire chk0_exc, chk0_no_rs1, chk0_no_rs2, chk0_fpr1, chk0_fpr2, chk0_fpr3;
  wire chk1_exc, chk1_no_rs1, chk1_no_rs2, chk1_fpr1, chk1_fpr2, chk1_fpr3;
  sukuna_id_dec #(.XLEN(XLEN)) u_chk_dec0 (
    .inst_i(l0_inst_i), .fault_i(l0_fetch_fault_i), .acc_fault_i(l0_acc_fault_i),
    .has_id_exc_o(chk0_exc), .no_rs1_o(chk0_no_rs1), .no_rs2_o(chk0_no_rs2),
    .uses_fpr1_o(chk0_fpr1), .uses_fpr2_o(chk0_fpr2), .uses_fpr3_o(chk0_fpr3)
  );
  sukuna_id_dec #(.XLEN(XLEN)) u_chk_dec1 (
    .inst_i(l1_inst_i), .fault_i(l1_fetch_fault_i), .acc_fault_i(l1_acc_fault_i),
    .has_id_exc_o(chk1_exc), .no_rs1_o(chk1_no_rs1), .no_rs2_o(chk1_no_rs2),
    .uses_fpr1_o(chk1_fpr1), .uses_fpr2_o(chk1_fpr2), .uses_fpr3_o(chk1_fpr3)
  );
  wire       chkm_fpr1 = slot1_is_older_i ? (chk1_fpr1 && !chk1_exc) : (chk0_fpr1 && !chk0_exc);
  wire       chkm_fpr2 = slot1_is_older_i ? (chk1_fpr2 && !chk1_exc) : (chk0_fpr2 && !chk0_exc);
  wire       chkm_fpr3 = slot1_is_older_i ? (chk1_fpr3 && !chk1_exc) : (chk0_fpr3 && !chk0_exc);
  assign u_chk_dec_uses1 = chkm_fpr1;
  assign u_chk_dec_uses2 = chkm_fpr2;
  assign u_chk_dec_uses3 = chkm_fpr3;
  wire [6:0] src_read  = {chkm_fpr3, chkm_fpr2, chkm_fpr1,
                          !chk1_exc && !chk1_no_rs2, !chk1_exc && !chk1_no_rs1,
                          !chk0_exc && !chk0_no_rs2, !chk0_exc && !chk0_no_rs1};
  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      gpr_ld_q <= 32'd0;
      fpr_ld_q <= 32'd0;
      for (src_k = 0; src_k < 7; src_k = src_k + 1) begin
        cap_tag_vld_q[src_k] <= 1'b0;
        cap_tag_seq_q[src_k] <= 5'd0;
      end
    end else begin
      for (src_k = 0; src_k < 7; src_k = src_k + 1) begin
        // Same enable as the data capture: the tag of the captured value
        if (!ma_cap_vld_q[src_k]) begin
          cap_tag_vld_q[src_k] <= buf_m[src_k];
          cap_tag_seq_q[src_k] <= ma_out_seq;
        end
        if (!ex_freeze && !flush_i && sel_ma_wb[src_k] && src_live[src_k] && src_read[src_k] &&
            ld_exp_vld[src_k] &&
            !((ma_cap_vld_q[src_k] ? cap_tag_vld_q[src_k] : buf_m[src_k]) &&
              ((ma_cap_vld_q[src_k] ? cap_tag_seq_q[src_k] : ma_out_seq) == ld_exp_seq[src_k*5 +: 5]))) begin
          $display("ERROR [stage_ex]: MA_WB source %0d takes load seq %0d, expected %0d", src_k,
                   ma_cap_vld_q[src_k] ? cap_tag_seq_q[src_k] : ma_out_seq, ld_exp_seq[src_k*5 +: 5]);
          $fatal(1, "stage_ex MA_WB operand from the wrong load");
        end
      end
      if (ld_accept) begin
        if (ld_is_fpr) begin
          fpr_ld_q[ma_rd]     <= 1'b1;
          fpr_ld_seq_q[ma_rd] <= ma_seq;
        end else if (u_agu_eu.req_rd_gpr_nz) begin
          gpr_ld_q[ma_rd]     <= 1'b1;
          gpr_ld_seq_q[ma_rd] <= ma_seq;
        end
      end
    end
  end

  wire any_gpr_fwd_int = (fwd_sel_l0_rs1_ctrl == FWD_INT_WB) || (fwd_sel_l0_rs2_ctrl == FWD_INT_WB) ||
                         (fwd_sel_l1_rs1_ctrl == FWD_INT_WB) || (fwd_sel_l1_rs2_ctrl == FWD_INT_WB);
  wire any_fpr_fwd_int = (fwd_sel_fpr_rs1_i == FWD_INT_WB) || (fwd_sel_fpr_rs2_i == FWD_INT_WB) ||
                         (fwd_sel_fpr_rs3_i == FWD_INT_WB);
  // The first FPR source that takes the FPU result
  wire [XLEN-1:0] fwd_int_fpr = (fwd_sel_fpr_rs1_i == FWD_INT_WB) ? fwd_fpr_src1 :
                                (fwd_sel_fpr_rs2_i == FWD_INT_WB) ? fwd_fpr_src2 : fwd_fpr_src3;
  reg            fwd_int_gpr_armed_q;
  reg            fwd_int_fpr_armed_q;
  reg [XLEN-1:0] fwd_int_gpr_snap_q;
  reg [XLEN-1:0] fwd_int_fpr_snap_q;
  reg [63:0]     eq_fwd_int_chk_q;
  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      fwd_int_gpr_armed_q <= 1'b0;
      fwd_int_fpr_armed_q <= 1'b0;
      fwd_int_gpr_snap_q  <= {XLEN{1'b0}};
      fwd_int_fpr_snap_q  <= {XLEN{1'b0}};
      eq_fwd_int_chk_q    <= 64'd0;
    end else begin
      if (!flush_i && fwd_int_gpr_armed_q && any_gpr_fwd_int && !int_busy && !fp_busy) begin
        eq_fwd_int_chk_q <= eq_fwd_int_chk_q + 64'd1;
        if (int_wb_data !== fwd_int_gpr_snap_q) begin
          $display("ERROR [stage_ex]: FWD_INT_WB GPR data changed during freeze got=%016h exp=%016h",
                   int_wb_data, fwd_int_gpr_snap_q);
          $fatal(1, "stage_ex: FWD_INT_WB GPR data changed during freeze");
        end
      end
      if (!flush_i && m_valid && fwd_int_fpr_armed_q && any_fpr_fwd_int && (fp_wait_q[2:0] == 3'd0)) begin
        eq_fwd_int_chk_q <= eq_fwd_int_chk_q + 64'd1;
        if (fwd_int_fpr !== fwd_int_fpr_snap_q) begin
          $display("ERROR [stage_ex]: FWD_INT_WB FPR data changed during freeze got=%016h exp=%016h",
                   fwd_int_fpr, fwd_int_fpr_snap_q);
          $fatal(1, "stage_ex: FWD_INT_WB FPR data changed during freeze");
        end
      end
      if (flush_i || !ex_freeze) begin
        fwd_int_gpr_armed_q <= 1'b0;
        fwd_int_fpr_armed_q <= 1'b0;
      end else begin
        if (!fwd_int_gpr_armed_q && any_gpr_fwd_int && !int_busy && !fp_busy) begin
          fwd_int_gpr_armed_q <= 1'b1;
          fwd_int_gpr_snap_q  <= int_wb_data;
        end
        if (!fwd_int_fpr_armed_q && m_valid && any_fpr_fwd_int && (fp_wait_q[2:0] == 3'd0)) begin
          fwd_int_fpr_armed_q <= 1'b1;
          fwd_int_fpr_snap_q  <= fwd_int_fpr;
        end
      end
    end
  end
  wire [4:0] int_wb_seq       = wb_hold_cap_q ? wb_hold_seq_q : int_wb_seq_q;
  wire [4:0] wb_seq_diff      = int_wb_seq - ma_out_seq;
  wire       orig_slot1_older = ma_out_valid && (!int_wb_valid || ((wb_seq_diff != 5'd0) && !wb_seq_diff[4]));
  wire [4:0] wb_seq_abs       = wb_seq_diff[4] ? (~wb_seq_diff + 5'd1) : wb_seq_diff;
  wire orig_ma_amo_cbo  = (ma_op[7:4] != `AMO_NONE) && (ma_op[7:4] != `AMO_FP);
  wire orig_ex_ma_only  = m_valid && m_ma_en && !other_valid && !priv_has_exc && !l0_op_is_sys && !l0_op_is_fp;
  // An FPR-writing FP operation is queued without waiting for MA
  wire orig_non_ma_wait = m_valid && !orig_ex_ma_only && !l0_overlap_ok &&
                          !(fp_f && !interrupt_pending_i) && ma_busy;
  wire orig_ma_pipe     = ma_hold || (ma_valid && !ma_accept_rdy);
  wire orig_ma_serial   = ma_valid && orig_ma_amo_cbo && (ma_busy || ma_out_valid || !l1d_sbuf_empty_i);
  wire orig_sys_ma      = m_valid && (l0_op_is_sys || priv_has_exc || br_misal_pre) &&
                          (ma_busy || ma_out_valid || !l1d_sbuf_empty_i || (is_fp_op_q && int_out_valid) || sys_csr_wen_q);
  wire orig_cbo_drain   = is_cbo_any && (ma_busy || ma_out_valid || !l1d_sbuf_empty_i);
  wire orig_ex_stall    = int_busy || fp_busy || lu_wait_any_q || wb_hold || orig_non_ma_wait || orig_ma_pipe ||
                          orig_ma_serial || irq_ma_drain_stall || orig_sys_ma || orig_cbo_drain || csr_stall;
  reg [63:0] eq_ex_stall_chk_q;
  reg [63:0] eq_ex_stall_ext_q;
  reg [63:0] eq_jalr_cnt_q;
  reg [63:0] eq_jalr_ext_q;
  reg [1:0]  jalr_ext_this_q;
  reg [31:0] cov_br_beq_q, cov_br_bne_q, cov_br_blt_q, cov_br_bge_q, cov_br_bltu_q, cov_br_bgeu_q;
  reg [31:0] cov_br_s0_q, cov_br_s1_q, cov_br_misal_q, cov_jalr_carry_q;
  reg [31:0] cov_br_fwd_int_q, cov_br_fwd_ma_q, cov_br_fwd_cap_q, cov_br_fwd_hold_q, cov_fence_i_q;
  wire [1:0] cov_m_sel1 = slot1_is_older_i ? fwd_sel_l1_rs1_ctrl : fwd_sel_l0_rs1_ctrl;
  wire [1:0] cov_m_sel2 = slot1_is_older_i ? fwd_sel_l1_rs2_ctrl : fwd_sel_l0_rs2_ctrl;
  wire       cov_m_cap1 = slot1_is_older_i ? ma_cap_vld_q[2]     : ma_cap_vld_q[0];
  wire       cov_m_cap2 = slot1_is_older_i ? ma_cap_vld_q[3]     : ma_cap_vld_q[1];
  wire       cov_br_fire = !ex_freeze && !flush_i && is_branch0 && !priv_has_exc && !interrupt_pending_i;
  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      eq_ex_stall_chk_q <= 64'd0;
      eq_ex_stall_ext_q <= 64'd0;
      eq_jalr_cnt_q     <= 64'd0;
      eq_jalr_ext_q     <= 64'd0;
      jalr_ext_this_q   <= 2'd0;
      cov_br_beq_q      <= 32'd0;
      cov_br_bne_q      <= 32'd0;
      cov_br_blt_q      <= 32'd0;
      cov_br_bge_q      <= 32'd0;
      cov_br_bltu_q     <= 32'd0;
      cov_br_bgeu_q     <= 32'd0;
      cov_br_s0_q       <= 32'd0;
      cov_br_s1_q       <= 32'd0;
      cov_br_misal_q    <= 32'd0;
      cov_jalr_carry_q  <= 32'd0;
      cov_br_fwd_int_q  <= 32'd0;
      cov_br_fwd_ma_q   <= 32'd0;
      cov_br_fwd_cap_q  <= 32'd0;
      cov_br_fwd_hold_q <= 32'd0;
      cov_fence_i_q     <= 32'd0;
    end else begin
      eq_ex_stall_chk_q <= eq_ex_stall_chk_q + 64'd1;
      if (cov_br_fire) begin
        if (m_br_type == `BR_BEQ)  cov_br_beq_q  <= cov_br_beq_q  + 32'd1;
        if (m_br_type == `BR_BNE)  cov_br_bne_q  <= cov_br_bne_q  + 32'd1;
        if (m_br_type == `BR_BLT)  cov_br_blt_q  <= cov_br_blt_q  + 32'd1;
        if (m_br_type == `BR_BGE)  cov_br_bge_q  <= cov_br_bge_q  + 32'd1;
        if (m_br_type == `BR_BLTU) cov_br_bltu_q <= cov_br_bltu_q + 32'd1;
        if (m_br_type == `BR_BGEU) cov_br_bgeu_q <= cov_br_bgeu_q + 32'd1;
        if (slot1_is_older_i) cov_br_s1_q <= cov_br_s1_q + 32'd1;
        else                  cov_br_s0_q <= cov_br_s0_q + 32'd1;
        if ((cov_m_sel1 == FWD_INT_WB) || (cov_m_sel2 == FWD_INT_WB)) cov_br_fwd_int_q <= cov_br_fwd_int_q + 32'd1;
        if ((cov_m_sel1 == FWD_MA_WB)  || (cov_m_sel2 == FWD_MA_WB))  cov_br_fwd_ma_q  <= cov_br_fwd_ma_q  + 32'd1;
        if (((cov_m_sel1 == FWD_MA_WB) && cov_m_cap1) || ((cov_m_sel2 == FWD_MA_WB) && cov_m_cap2))
          cov_br_fwd_cap_q <= cov_br_fwd_cap_q + 32'd1;
        if (((cov_m_sel1 == FWD_INT_WB) || (cov_m_sel2 == FWD_INT_WB)) && wb_hold_cap_q)
          cov_br_fwd_hold_q <= cov_br_fwd_hold_q + 32'd1;
      end
      if (br_misal_d) cov_br_misal_q <= cov_br_misal_q + 32'd1;
      if (!ex_freeze && !flush_i && ex_is_jalr_i && (branch_base[0] && m_imm[0]))
        cov_jalr_carry_q <= cov_jalr_carry_q + 32'd1;
      if (sys_fence_i_q) cov_fence_i_q <= cov_fence_i_q + 32'd1;
      if (m_valid && !m_fetch_fault && !m_acc_fault && !m_illegal &&
          (is_branch0 || (m_jump_type == `JUMP_JAL)) && (m_pc[1:0] != 2'b00)) begin
        $display("ERROR [stage_ex]: unaligned branch/JAL PC=%016h", m_pc);
        $fatal(1, "stage_ex branch/JAL PC alignment invariant violated");
      end
      if (ex_is_jalr_i && jalr_chk_q && (jalr_mis_q !== br_target_bit1)) begin
        $display("ERROR [stage_ex]: jalr_mis_q=%b mismatch br_target_bit1=%b",
                 jalr_mis_q, br_target_bit1);
        $fatal(1, "stage_ex jalr_mis_q capture mismatch");
      end
      if (orig_ex_stall && !ex_stall_o) begin
        $display("ERROR [stage_ex]: missed ex_stall_o (orig=1 new=0)");
        $fatal(1, "stage_ex ex_stall_o equivalence failed");
      end
      if (ex_stall_n_o !== !ex_stall_o) begin
        $fatal(1, "stage_ex: ex_stall_n_o mismatch with !ex_stall_o");
      end
      if (ex_stall_o && !orig_ex_stall) begin
        eq_ex_stall_ext_q <= eq_ex_stall_ext_q + 64'd1;
        if (ex_is_jalr_i) begin
          eq_jalr_ext_q <= eq_jalr_ext_q + 64'd1;
          if (jalr_ext_this_q >= 2'd1) begin
            $display("ERROR [stage_ex]: JALR exceeded 1 extra stall cycle");
            $fatal(1, "stage_ex JALR extra stall bound violated");
          end
        end
      end
      if (flush_i || !ex_freeze) begin
        jalr_ext_this_q <= 2'd0;
        if (!flush_i && !ex_freeze && ex_is_jalr_i) begin
          eq_jalr_cnt_q <= eq_jalr_cnt_q + 64'd1;
        end
      end else if (ex_is_jalr_i && ex_stall_o && !orig_ex_stall) begin
        jalr_ext_this_q <= jalr_ext_this_q + 2'd1;
      end
      if (wb_hold_cap_q && ma_out_valid) begin
        if (wb_seq_diff == 5'd0 || wb_seq_diff[4]) begin
          $display("ERROR [stage_ex]: wb_hold_cap_q=1 but MA not older (diff=%0d int=%0d ma=%0d)",
                   wb_seq_diff, int_wb_seq, ma_out_seq);
          $fatal(1, "stage_ex wb_hold_cap_q MA-older invariant violated");
        end
      end
      if (ex_wb_slot1_older_o !== orig_slot1_older) begin
        $display("ERROR [stage_ex]: ex_wb_slot1_older_o mismatch got=%b exp=%b",
                 ex_wb_slot1_older_o, orig_slot1_older);
        $fatal(1, "stage_ex ex_wb_slot1_older_o equivalence failed");
      end
      if (ma_out_valid && int_wb_valid && !wb_hold) begin
        if (wb_seq_diff == 5'd0 || wb_seq_abs >= 5'd16) begin
          $display("ERROR [stage_ex]: invalid 5-bit issue_seq diff=%0d (int=%0d ma=%0d)",
                   wb_seq_diff, int_wb_seq, ma_out_seq);
          $fatal(1, "stage_ex 5-bit issue_seq range violated");
        end
      end
    end
  end
  final begin
    if (eq_ex_stall_chk_q != 64'd0) begin
      $display("EQ_MON [ex_stall]: checks=%0d extra=%0d jalr=%0d jalr_extra=%0d fwd_int_chk=%0d",
               eq_ex_stall_chk_q, eq_ex_stall_ext_q, eq_jalr_cnt_q, eq_jalr_ext_q, eq_fwd_int_chk_q);
      $display("EQ_MON [br_cov]: beq=%0d bne=%0d blt=%0d bge=%0d bltu=%0d bgeu=%0d s0=%0d s1=%0d misal=%0d jalr_c0=%0d fwd_int=%0d fwd_ma=%0d fwd_cap=%0d fwd_hold=%0d fence_i=%0d",
               cov_br_beq_q, cov_br_bne_q, cov_br_blt_q, cov_br_bge_q, cov_br_bltu_q, cov_br_bgeu_q,
               cov_br_s0_q, cov_br_s1_q, cov_br_misal_q, cov_jalr_carry_q,
               cov_br_fwd_int_q, cov_br_fwd_ma_q, cov_br_fwd_cap_q, cov_br_fwd_hold_q, cov_fence_i_q);
    end
  end
`endif

  wire _unused = &{1'b0, stall_i, l0_use_imm_i, l0_use_pc_i,
                   _unused_br_sub_s0_d, _unused_br_sub_s1_d,
                   m_rs2, l1_rs1_i, l1_rs2_i, l0_uses_gpr_rs2_i, l0_writes_gpr_i,
                   1'b0};

endmodule

(* dont_touch = "true" *)
module sukuna_ex_fwd_ma_lut (
  input  wire [1:0] sel_i,
  input  wire       ma_cap_vld_i,
  input  wire       ma_cap_data_i,
  input  wire       ma_wb_data_i,
  input  wire       reg_src_i,
  output wire       y_o
);
  assign y_o = (sel_i == 2'd2) ? (ma_cap_vld_i ? ma_cap_data_i : ma_wb_data_i) : reg_src_i;
endmodule

(* dont_touch = "true" *)
module sukuna_ex_fwd_int_lut (
  input  wire [1:0] sel_i,
  input  wire       wb_hold_cap_i,
  input  wire       wb_hold_data_i,
  input  wire       int_res_i,
  input  wire       ma_or_reg_i,
  output wire       y_o
);
  assign y_o = (sel_i == 2'd1) ? (wb_hold_cap_i ? wb_hold_data_i : int_res_i) : ma_or_reg_i;
endmodule

(* dont_touch = "true" *)
module sukuna_ex_mux2_lut (
  input  wire s_i,
  input  wire a_i,
  input  wire b_i,
  output wire y_o
);
  assign y_o = s_i ? b_i : a_i;
endmodule

(* dont_touch = "true" *)
module sukuna_ex_mux2_andn_lut (
  input  wire s_i,
  input  wire a_i,
  input  wire b_i,
  input  wire en_ni,
  output wire y_o
);
  assign y_o = !en_ni && (s_i ? b_i : a_i);
endmodule

(* dont_touch = "true" *)
module sukuna_ex_stall_early_lut (
  input  wire a_i,
  input  wire b_i,
  input  wire c_i,
  input  wire d_i,
  input  wire e_i,
  output wire y_o
);
  assign y_o = a_i || b_i || c_i || (d_i && e_i);
endmodule

(* dont_touch = "true" *)
module sukuna_ex_stall_mapipe_lut (
  input  wire hold_i,
  input  wire has_ma_i,
  input  wire rdy_i,
  output wire y_o
);
  assign y_o = hold_i || (has_ma_i && !rdy_i);
endmodule

(* dont_touch = "true" *)
module sukuna_ex_mux4_lut (
  input  wire s0_i,
  input  wire s1_i,
  input  wire d00_i,
  input  wire d01_i,
  input  wire d10_i,
  input  wire d11_i,
  output wire y_o
);
  assign y_o = s1_i ? (s0_i ? d11_i : d10_i) : (s0_i ? d01_i : d00_i);
endmodule

(* dont_touch = "true" *)
module sukuna_ex_br_flush_lut (
  input  wire trap_flush_i,
  input  wire stall_n_i,
  input  wire go_i,
  input  wire s1_older_i,
  input  wire take_s0_i,
  input  wire take_s1_i,
  output wire y_o
);
  assign y_o = trap_flush_i || (stall_n_i && go_i && (s1_older_i ? take_s1_i : take_s0_i));
endmodule

(* dont_touch = "true" *)
module sukuna_ex_br_misal_lut (
  input  wire stall_n_i,
  input  wire go_i,
  input  wire s1_older_i,
  input  wire take_s0_i,
  input  wire take_s1_i,
  output wire y_o
);
  assign y_o = stall_n_i && go_i && (s1_older_i ? take_s1_i : take_s0_i);
endmodule
