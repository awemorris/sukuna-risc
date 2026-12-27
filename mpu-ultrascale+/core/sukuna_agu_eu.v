// ============================================================================
// Sukuna-RISC: Pipelined Memory Access Execution Unit (MA-EU) (Verilog 2005)
// Stage B Pipeline:
//   - S0_SKID (1 entry): FF-only EX backpressure, absorbs DTLB/L1D stalls
//   - S1 (MA1)         : DTLB translation & L1D S1 dispatch (1 req/cycle)
//   - S2A / S2B (MA2)  : 2-entry S2 FIFO tracking L1D S2/REP and L1D S3 resp
//   - s2a_exc_q        : 1-cycle registered S1 exception (cuts DTLB -> buf_valid)
//   - BUF (WB)         : Registered aligned load data / exception to WB stage
//   - Dedicated younger-than-fault kill (Condition 1) & 3-bit age tags (Cond 4)
//   - Full serialization of LR/SC/AMO/CBO/uncached
// ============================================================================

`timescale 1ns / 1ps
`default_nettype none

`include "sukuna_defines.vh"

module sukuna_agu_eu #(
  parameter XLEN                   = `XLEN,
  parameter VADDR_WIDTH            = `VADDR_WIDTH,
  parameter PADDR_WIDTH            = `PADDR_WIDTH,
  parameter [PADDR_WIDTH-1:0] DDR_BASE = `SUKUNA_DDR_BASE,
  parameter [PADDR_WIDTH-1:0] DDR_END  = `SUKUNA_DDR_END
)(
  input  wire                   clk_i,
  input  wire                   rst_ni,
  input  wire                   trap_flush_i,

  // Dispatched from ID/RF (Slot 0/1 MA)
  input  wire                   req_valid_i,
  input  wire [XLEN-1:0]        req_pc_i,
  input  wire [4:0]             req_seq_i,
  input  wire [7:0]             req_op_i,
  input  wire [4:0]             req_rd_i,
  input  wire [XLEN-1:0]        req_base_i,
  input  wire [XLEN-1:0]        req_offset_i,
  input  wire [XLEN-1:0]        req_wdata_i,
  output wire                   busy_o,
  output wire                   ma_accept_rdy_o,
  output wire                   agu_kill_younger_o,
  output wire                   l1d_cancel_req_o,
  output wire                   l1d_cancel_rep_o,

  // 4-Stage In-Flight Destination Specifiers to ID (S0, S1, S2A, S2B)
  output wire                   s0_valid_o,
  output wire [4:0]             s0_rd_o,
  output wire                   s0_is_fp_o,
  output wire                   s0_has_gpr_rd_o,
  output wire                   s1_valid_o,
  output wire [4:0]             s1_rd_o,
  output wire                   s1_is_fp_o,
  output wire                   s1_has_gpr_rd_o,
  output wire                   s2a_valid_o,
  output wire [4:0]             s2a_rd_o,
  output wire                   s2a_is_fp_o,
  output wire                   s2a_has_gpr_rd_o,
  output wire                   s2b_valid_o,
  output wire [4:0]             s2b_rd_o,
  output wire                   s2b_is_fp_o,
  output wire                   s2b_has_gpr_rd_o,
  output wire                   s2b_resp_ok_o,
  output wire                   s2_valid_o,
  output wire [4:0]             s2_rd_o,
  output wire                   s2_is_fp_o,
  output wire                   s2_has_gpr_rd_o,
  output wire                   miss_or_amo_stall_o,

  // 3-Bit Age Sequence Counters (Condition 4, ready for Stage C)
  output wire [2:0]             ma_issue_seq_o,
  output wire [2:0]             ma_safe_seq_o,

  // Snoop invalidation input (for multi-hart LR/SC reservation clearing)
  input  wire                   snoop_inv_valid_i,
  input  wire [PADDR_WIDTH-1:2] snoop_inv_paddr_w_i,

  // DTLB Address Translation (Word-aligned address)
  output wire                   dtlb_lookup_valid_o,
  output wire                   dtlb_is_store_o,
  output wire [VADDR_WIDTH-1:2] dtlb_vaddr_w_o,
  input  wire                   dtlb_hit_i,
  input  wire [PADDR_WIDTH-1:2] dtlb_paddr_w_i,
  input  wire                   dtlb_is_uncached_i,
  input  wire                   dtlb_cached_ok_i,
  input  wire                   dtlb_fault_i,
  input  wire                   dtlb_acc_fault_i,

  // Dedicated L1D Port (Word-aligned address & byte-enable)
  output wire                   l1d_req_valid_o,
  output wire                   l1d_req_write_o,
  output wire [3:0]             l1d_req_op_o,
  output wire [7:0]             l1d_req_byte_en_o,
  output wire [PADDR_WIDTH-1:2] l1d_paddr_w_o,
  output wire [XLEN-1:0]        l1d_wdata_o,
  input  wire                   l1d_req_ready_i,
  input  wire                   l1d_resp_valid_i,
  input  wire [XLEN-1:0]        l1d_rdata_i,
  input  wire                   l1d_resp_err_i,
  input  wire                   l1d_miss_stall_i,
  input  wire                   l1d_done_i,
  input  wire                   l1d_err_next_i,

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

  // Zicbom Cache-Block Management Port (to L2 Arbiter / Shared L2)
  output wire                   cbo_req_valid_o,
  output wire [1:0]             cbo_req_op_o,
  output wire [PADDR_WIDTH-1:2] cbo_paddr_w_o,
  input  wire                   cbo_req_ready_i,
  input  wire                   cbo_resp_valid_i,

  // Output to Writeback Stage
  output wire                   resp_valid_o,
  output wire [XLEN-1:0]        resp_pc_o,
  output wire [4:0]             resp_seq_o,
  output wire [4:0]             resp_rd_o,
  output wire [XLEN-1:0]        resp_rdata_o,
  output wire                   resp_writes_fpr_o,
  output wire                   resp_exc_o,
  output wire [5:0]             resp_cause_o,
  output wire [XLEN-1:0]        resp_tval_o
);

  // --------------------------------------------------------------------------
  // Stage 0 (EX): Address Calculation, Byte Enables & Alignment Check
  // --------------------------------------------------------------------------
  wire [VADDR_WIDTH-1:0] calc_vaddr;

  am_add #(
    .W      (VADDR_WIDTH),
    .USE_DSP(0)
  ) u_addr_add (
    .a (req_base_i[VADDR_WIDTH-1:0]),
    .b (req_offset_i[VADDR_WIDTH-1:0]),
    .ci(1'b0),
    .s (calc_vaddr),
    .co()
  );

  wire [2:0] addr_lsb = calc_vaddr[2:0];
  reg [7:0]  calc_byte_en;
  always @(*) begin
    case (req_op_i[1:0])
      2'b00: calc_byte_en = 8'b00000001 << addr_lsb;
      2'b01: calc_byte_en = 8'b00000011 << {addr_lsb[2:1], 1'b0};
      2'b10: calc_byte_en = addr_lsb[2] ? 8'b11110000 : 8'b00001111;
      2'b11: calc_byte_en = 8'b11111111;
    endcase
  end

  reg [XLEN-1:0] calc_aligned_wdata;
  always @(*) begin
    case (req_op_i[1:0])
      2'b00: calc_aligned_wdata = {8{req_wdata_i[7:0]}};
      2'b01: calc_aligned_wdata = {4{req_wdata_i[15:0]}};
      2'b10: calc_aligned_wdata = {2{req_wdata_i[31:0]}};
      2'b11: calc_aligned_wdata = req_wdata_i;
    endcase
  end

  wire req_is_cbo     = (req_op_i[7:4] == `AMO_CBO_INVAL) ||
                        (req_op_i[7:4] == `AMO_CBO_CLEAN) ||
                        (req_op_i[7:4] == `AMO_CBO_FLUSH);
  wire [1:0] req_cbo_op_enc = (req_op_i[7:4] == `AMO_CBO_CLEAN) ? `CBO_CLEAN :
                              (req_op_i[7:4] == `AMO_CBO_FLUSH) ? `CBO_FLUSH :
                              (req_op_i[7:4] == `AMO_CBO_INVAL) ? `CBO_INVAL : `CBO_NONE;
  wire req_is_amo_any = (req_op_i[7:4] >= `AMO_LR) && (req_op_i[7:4] <= `AMO_MAXU);
  wire req_is_st_amo  = req_op_i[3] || (req_op_i[7:4] >= `AMO_SC && req_op_i[7:4] <= `AMO_MAXU);
  wire req_strict_aln = req_op_i[3] || req_is_amo_any;
  wire req_is_serial  = req_is_amo_any || req_is_cbo;
  wire req_rd_gpr_nz  = (req_op_i[7:4] != `AMO_FP) && !req_is_cbo && (req_rd_i != 5'd0);

  reg calc_misaligned;
  always @(*) begin
    if (req_is_cbo) begin
      calc_misaligned = 1'b0;
    end else begin
      case (req_op_i[1:0])
        2'b00:   calc_misaligned = 1'b0;
        2'b01:   calc_misaligned = req_strict_aln ? addr_lsb[0] : (addr_lsb == 3'd7);
        2'b10:   calc_misaligned = req_strict_aln ? (addr_lsb[1:0] != 2'b00) : (addr_lsb >= 3'd5);
        default: calc_misaligned = (addr_lsb != 3'd0);
      endcase
    end
  end

  wire req_l1d_elig = (req_op_i[7:4] != `AMO_SC) && !req_is_cbo && !calc_misaligned;

  // --------------------------------------------------------------------------
  // S0_SKID Registers (1-entry skid buffer before S1; decouples EX stall!)
  // --------------------------------------------------------------------------
  reg                     s0_valid_q;
  reg                     s0_is_sc_q;
  reg                     s0_is_amo_any_q;
  reg                     s0_is_cbo_q;
  reg                     s0_is_serial_q;
  reg                     s0_l1d_elig_q;
  reg [1:0]               s0_cbo_op_q;
  reg                     s0_is_store_amo_q;
  reg                     s0_misaligned_q;
  reg [XLEN-1:0]          s0_pc_q;
  reg [4:0]               s0_seq_q;
  reg [7:0]               s0_op_q;
  reg [4:0]               s0_rd_q;
  reg                     s0_rd_gpr_nz_q;
  reg [VADDR_WIDTH-1:2]   s0_vaddr_w_q;
  reg [2:0]               s0_addr_lsb_q;
  reg [7:0]               s0_byte_en_q;
  reg [XLEN-1:0]          s0_wdata_q;
  reg [XLEN-1:0]          s0_orig_wdata_q;

  // --------------------------------------------------------------------------
  // Stage 1 Registers (MA1: DTLB lookup & L1D S1 dispatch)
  // --------------------------------------------------------------------------
  reg                     s1_valid_q;        /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg                     s1_is_sc_q;
  reg                     s1_is_amo_any_q;
  reg                     s1_is_cbo_q;
  reg                     s1_is_serial_q;
  reg                     s1_l1d_elig_q;
  reg [1:0]               s1_cbo_op_q;
  reg                     s1_is_store_amo_q;
  reg                     s1_misaligned_q;
  reg [XLEN-1:0]          s1_pc_q;           /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [4:0]               s1_seq_q;
  reg [7:0]               s1_op_q;           /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [4:0]               s1_rd_q;           /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg                     s1_rd_gpr_nz_q;
  (* max_fanout = 8 *) reg [VADDR_WIDTH-1:2] s1_vaddr_w_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [2:0]               s1_addr_lsb_q;     /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [7:0]               s1_byte_en_q;      /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [XLEN-1:0]          s1_wdata_q;        /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [XLEN-1:0]          s1_orig_wdata_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  // --------------------------------------------------------------------------
  // AMO / Reservation / CBO / Kill / Age / TLB-Replay State
  // --------------------------------------------------------------------------
  localparam [2:0] S_AGU_IDLE       = 3'd0;
  localparam [2:0] S_AGU_SC         = 3'd1;
  localparam [2:0] S_AGU_ALU        = 3'd2;
  localparam [2:0] S_AGU_STORE      = 3'd3;
  localparam [2:0] S_AGU_TLB_REPLAY = 3'd4;
  localparam [2:0] S_AGU_TLB_ISSUE  = 3'd5;

  reg [2:0]               agu_state_q;       /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  (* max_fanout = 16 *) reg agu_idle_q;      /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg                     agu_kill_hold_q;
  reg [2:0]               ma_issue_seq_q;
  reg [2:0]               ma_safe_seq_q;

  reg                     res_valid_q;       /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [PADDR_WIDTH-1:2]   res_paddr_w_q;     /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [PADDR_WIDTH-1:2]   store_paddr_w_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [XLEN-1:0]          amo_rdata_q;       /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [XLEN-1:0]          amo_wdata_q;       /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg                     amo_req_sent_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg                     s2b_snoop_hit_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg                     sc_failed_q;       /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg                     sc_success_q;      /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg                     sc_wait_q;         /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  // Zicbom active CBO transaction tracking
  reg                     cbo_active_q;
  reg                     cbo_check_q;
  reg                     cbo_req_sent_q;
  reg [1:0]               cbo_op_q;
  reg [PADDR_WIDTH-1:6]   cbo_line_q;
  reg [XLEN-1:0]          cbo_pc_q;

  // S1 Exception 1-cycle pipeline register (Condition 1)
  reg                     s2a_exc_q;
  reg [XLEN-1:0]          s2a_exc_pc_q;
  reg [5:0]               s2a_exc_cause_q;
  reg [XLEN-1:0]          s2a_exc_tval_q;

  // --------------------------------------------------------------------------
  // Stage 2A Registers (Normal cached load/store behind S2B in 2-entry S2 FIFO)
  // --------------------------------------------------------------------------
  reg                     s2a_valid_q;
  reg [XLEN-1:0]          s2a_pc_q;
  reg [4:0]               s2a_seq_q;
  reg [4:0]               s2a_exc_seq_q;
  reg [4:0]               cbo_seq_q;
  reg                     s2a_rd_gpr_nz_q;
  reg                     s2a_writes_fpr_q;
  reg [7:0]               s2a_op_q;
  reg [4:0]               s2a_rd_q;
  reg [2:0]               s2a_addr_lsb_q;
  reg [2:0]               s2a_sign_byte_idx_q;
  reg [1:0]               s2a_b0_sel_q;
  reg [1:0]               s2a_b1_sel_q;
  reg [1:0]               s2a_h1_sel_q;
  reg [1:0]               s2a_w1_sel_q;
  reg [1:0]               s2a_b1_hi_sel_q;
  reg [1:0]               s2a_h1_hi_sel_q;
  reg                     s2a_w1_one_q;
  reg [XLEN-1:0]          s2a_vaddr_q;
  reg                     s2a_is_store_amo_q;
  reg [7:0]               s2a_byte_en_q;
  reg [PADDR_WIDTH-1:2]   s2a_paddr_w_q;
  reg [XLEN-1:0]          s2a_wdata_q;
  reg                     s2a_tlb_hit_q;
  reg                     s2a_tlb_fault_q;
  reg                     s2a_tlb_acc_fault_q;
  reg                     s2a_tlb_unc_q;
  reg                     s2a_spec_l1d_q;

  // --------------------------------------------------------------------------
  // Stage 2B Registers (Head of S2 FIFO; receives L1D S3 resp / uncached resp)
  // --------------------------------------------------------------------------
  reg                     s2b_valid_q;             /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [XLEN-1:0]          s2b_pc_q;                /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [4:0]               s2b_seq_q;
  reg                     s2b_tlb_hit_q;
  reg                     s2b_tlb_fault_q;
  reg                     s2b_tlb_acc_fault_q;
  reg                     s2b_tlb_unc_q;
  reg                     s2b_tlb_exc_q;
  reg                     s2b_tlb_ok_q;
  reg                     s2b_is_uncached_q;
  reg                     s2b_spec_l1d_q;
  reg                     s2b_is_sc_q;
  reg                     s2b_is_cbo_q;
  reg [1:0]               s2b_cbo_op_q;
  reg                     s2b_is_amo_any_q;
  reg                     s2b_uncached_req_sent_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg                     s2b_is_lr_q;             /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg                     s2b_is_alu_amo_q;        /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg                     s2b_is_serial_q;
  (* max_fanout = 16 *) reg s2b_is_word_amo_q;     /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg                     s2b_rd_gpr_nz_q;
  reg                     s2b_writes_fpr_q;        /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [7:0]               s2b_op_q;                /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [7:0]               s2b_byte_en_q;           /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [4:0]               s2b_rd_q;                /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [2:0]               s2b_addr_lsb_q;          /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [2:0]               s2b_sign_byte_idx_q;     /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [1:0]               s2b_b0_sel_q;
  reg [1:0]               s2b_b1_sel_q;
  reg [1:0]               s2b_h1_sel_q;
  reg [1:0]               s2b_w1_sel_q;
  reg [1:0]               s2b_b1_hi_sel_q;
  reg [1:0]               s2b_h1_hi_sel_q;
  reg                     s2b_w1_one_q;
  reg [PADDR_WIDTH-1:2]   s2b_paddr_w_q;
  reg [XLEN-1:0]          s2b_vaddr_q;
  reg                     s2b_is_store_amo_q;
  reg [XLEN-1:0]          s2b_wdata_q;
  reg [XLEN-1:0]          s2b_orig_wdata_q;

  // --------------------------------------------------------------------------
  // Stage 1 Decode & FF-Only Stage 2 DTLB Evaluation (Zero DTLB CAM in S1 ctrl!)
  // --------------------------------------------------------------------------
  wire [3:0] s1_amo_type = s1_op_q[7:4];
  wire s1_is_lr          = (s1_amo_type == `AMO_LR);
  wire s1_is_sc          = s1_is_sc_q;
  wire s1_is_alu_amo     = (s1_amo_type >= `AMO_SWAP && s1_amo_type <= `AMO_MAXU);

  // FF-only S2B / S2A DTLB status (evaluated 1 cycle after speculative S1 dispatch)
  wire s2b_tlb_miss      = !s2b_tlb_hit_q;
  wire s2b_tlb_exc       = s2b_tlb_exc_q;
  wire s2b_tlb_ok        = s2b_tlb_ok_q;
  wire s2b_spec_invalid  = s2b_valid_q && s2b_spec_l1d_q && !s2b_tlb_ok;
  wire s2b_ff_exc        = agu_idle_q && s2b_valid_q && s2b_tlb_exc;
  wire s2b_tlb_miss_go   = agu_idle_q && s2b_valid_q && s2b_tlb_miss;
  wire s2b_sc_start      = agu_idle_q && s2b_valid_q && s2b_is_sc_q && s2b_tlb_ok;
  wire s2b_cbo_start     = agu_idle_q && s2b_valid_q && s2b_is_cbo_q && s2b_tlb_hit_q && !s2b_tlb_fault_q;
  wire s1_cbo_ready      = s2b_cbo_start; // alias for retire-trace observation

  wire s2a_tlb_ok        = s2a_tlb_hit_q && !s2a_tlb_fault_q && !s2a_tlb_unc_q;
  wire s2a_spec_invalid  = s2a_valid_q && s2a_spec_l1d_q && !s2a_tlb_ok;
  wire s2a_noncached     = s2a_valid_q && !s2a_tlb_ok;
  wire s2_has_noncached  = s2a_noncached ||
                           (s2b_valid_q && (s2b_tlb_miss || s2b_tlb_exc || s2b_is_sc_q || s2b_is_cbo_q || s2b_is_uncached_q));

  wire s2b_resp_valid   = s2b_is_uncached_q ? uncached_resp_valid_i :
                          (s2b_tlb_ok && !s2b_is_sc_q && !s2b_is_cbo_q && l1d_resp_valid_i);
  wire s2b_resp_err     = s2b_is_uncached_q ? uncached_resp_err_i : l1d_resp_err_i;
  wire s2b_fin_now      = agu_idle_q && s2b_valid_q && s2b_resp_valid;
  wire s2b_unc_err_kill = agu_idle_q && s2b_valid_q && s2b_is_uncached_q && uncached_resp_valid_i && uncached_resp_err_i;
  wire s2b_l1d_err_kill = agu_idle_q && s2b_valid_q && !s2b_is_uncached_q && s2b_tlb_ok &&
                          !s2b_is_sc_q && !s2b_is_cbo_q && l1d_resp_valid_i && l1d_resp_err_i;
  wire s2b_err_kill     = s2b_fin_now && s2b_resp_err;
  wire s2b_free         = !s2b_valid_q || s2b_fin_now;
  wire s2_empty         = !s2a_valid_q && !s2b_valid_q;

  wire s1_can_exit_base  = agu_idle_q && !cbo_active_q && !s2a_exc_q &&
                           !agu_kill_hold_q && !s2b_err_kill && !s2b_ff_exc;
  wire s1_can_exit_l1d   = agu_idle_q && !cbo_active_q && !s2a_exc_q &&
                           !agu_kill_hold_q && !s2b_unc_err_kill && !s2b_ff_exc;
  wire s1_has_exc        = s1_can_exit_base && s2_empty && s1_valid_q && s1_misaligned_q;

  wire [5:0] s1_exc_cause = s1_is_store_amo_q ? `EXC_STORE_ADDR_MISALIGNED : `EXC_LOAD_ADDR_MISALIGNED;
  wire [XLEN-1:0] s1_vaddr_full = {s1_vaddr_w_q, s1_addr_lsb_q[1:0]};

  wire agu_kill_now       = s2b_err_kill || s2b_ff_exc || s1_has_exc;
  wire agu_kill_active    = agu_kill_now || agu_kill_hold_q;
  wire agu_s2_kill        = s2b_err_kill || s2b_ff_exc || agu_kill_hold_q;
  wire agu_s2_kill_no_l1d = s2b_unc_err_kill || s2b_ff_exc || agu_kill_hold_q;
  assign agu_kill_younger_o = agu_s2_kill_no_l1d;
  assign l1d_cancel_req_o   = agu_idle_q && s2b_spec_invalid;
  assign l1d_cancel_rep_o   = agu_idle_q && s2a_spec_invalid;

  // DTLB lookup (S_AGU_TLB_REPLAY replays S2B vaddr; otherwise S1 vaddr)
  wire tlb_replay_active     = (agu_state_q == S_AGU_TLB_REPLAY);
  assign dtlb_lookup_valid_o = tlb_replay_active ? 1'b1 :
                               (s1_valid_q && !s1_misaligned_q && !agu_kill_hold_q && !s2b_err_kill && !s2b_ff_exc);
  assign dtlb_is_store_o     = tlb_replay_active ? s2b_is_store_amo_q         : s1_is_store_amo_q;
  assign dtlb_vaddr_w_o      = tlb_replay_active ? s2b_vaddr_q[VADDR_WIDTH-1:2] : s1_vaddr_w_q;

  // Zicbom CBO control
  wire [PADDR_WIDTH-1:0] cbo_line_paddr = {cbo_line_q, 6'b000000};
  wire cbo_line_is_ddr = (cbo_line_paddr >= DDR_BASE) && (cbo_line_paddr < DDR_END);
  wire cbo_noop_done   = cbo_active_q && cbo_check_q && !cbo_line_is_ddr;
  wire cbo_done        = cbo_noop_done || (cbo_active_q && !cbo_check_q && cbo_resp_valid_i);

  assign cbo_req_valid_o = cbo_active_q && !cbo_check_q && !cbo_req_sent_q;
  assign cbo_req_op_o    = cbo_op_q;
  assign cbo_paddr_w_o   = {cbo_line_q, 4'b0000};

  // Snoop & Reservation Match
  wire snoop_res_hit = snoop_inv_valid_i && (snoop_inv_paddr_w_i[PADDR_WIDTH-1:6] == res_paddr_w_q[PADDR_WIDTH-1:6]);
  wire snoop_s2b_hit = snoop_inv_valid_i && (snoop_inv_paddr_w_i[PADDR_WIDTH-1:6] == s2b_paddr_w_q[PADDR_WIDTH-1:6]);
  wire snoop_s1_hit  = snoop_inv_valid_i && (snoop_inv_paddr_w_i[11:6] == s1_vaddr_w_q[11:6]);
  wire sc_match      = res_valid_q && !snoop_res_hit && (res_paddr_w_q == store_paddr_w_q);

  // L1D Request Driving (speculative S1 issue without DTLB gate; S_AGU_TLB_ISSUE re-issues cached replay!)
  wire is_amo_or_sc_req    = (agu_state_q == S_AGU_STORE) || (agu_state_q == S_AGU_SC);
  wire is_tlb_reissue_req  = (agu_state_q == S_AGU_TLB_ISSUE) && s2b_tlb_ok && !s2b_is_sc_q && !s2b_is_cbo_q;
  assign l1d_paddr_w_o     = is_amo_or_sc_req   ? store_paddr_w_q :
                             is_tlb_reissue_req ? s2b_paddr_w_q   : dtlb_paddr_w_i;
  assign l1d_req_op_o      = (is_amo_or_sc_req || is_tlb_reissue_req) ? s2b_op_q[7:4] :
                             s1_valid_q                                ? s1_op_q[7:4]  : 4'd0;
  assign l1d_req_byte_en_o = (is_amo_or_sc_req || is_tlb_reissue_req) ? s2b_byte_en_q : s1_byte_en_q;
  assign l1d_wdata_o       = is_amo_or_sc_req   ? amo_wdata_q :
                             is_tlb_reissue_req ? s2b_wdata_q : s1_wdata_q;

  wire l1d_non_s1_req  = (agu_state_q == S_AGU_SC)    ? (sc_match && !sc_wait_q) :
                         (agu_state_q == S_AGU_STORE) ? !amo_req_sent_q :
                         is_tlb_reissue_req;
  wire s1_l1d_can_fire = s1_can_exit_l1d && !s2_has_noncached && !(s2b_valid_q && s2b_is_serial_q) &&
                         (!s1_is_amo_any_q || s2_empty) && s1_l1d_elig_q;
  assign l1d_req_valid_o = !agu_s2_kill_no_l1d && (l1d_non_s1_req || s1_l1d_can_fire);
  assign l1d_req_write_o = is_amo_or_sc_req   ? 1'b1 :
                           is_tlb_reissue_req ? (!s2b_is_alu_amo_q && !s2b_is_lr_q && s2b_op_q[3]) :
                           (s1_is_alu_amo || s1_is_sc) ? 1'b0 : s1_op_q[3];

  // S1 Exit Conditions (100% FF-driven — ZERO DTLB CAM outputs!)
  wire s1_launch_cached = s1_l1d_can_fire && l1d_req_ready_i;
  wire s1_launch_sc_cbo = s1_can_exit_base && s2_empty && s1_valid_q && (s1_is_sc_q || s1_is_cbo_q) && !s1_misaligned_q;
  wire s1_launch_s2     = s1_launch_cached || s1_launch_sc_cbo;
  wire s1_clear_now     = s1_has_exc || s1_launch_s2;
  (* max_fanout = 16 *) wire s1_data_load_en = !s1_valid_q || s1_launch_s2;

  // Stage 1 -> Stage 2 Pre-decoded Alignment Controls (ZERO DTLB is_uncached dependency!)
  wire [2:0] s1_sign_byte_idx = (s1_op_q[1:0] == 2'b00) ? s1_addr_lsb_q :
                                (s1_op_q[1:0] == 2'b01) ? (s1_addr_lsb_q + 3'd1) :
                                                          (s1_addr_lsb_q + 3'd3);

  wire       s1_is_flw     = (s1_op_q[7:4] == `AMO_FP) && !s1_op_q[3] && (s1_op_q[2:0] == 3'b010);
  wire       s1_writes_fpr = (s1_op_q[7:4] == `AMO_FP) && !s1_op_q[3];
  wire       s1_l1d_fast   = !s1_is_alu_amo && !s1_is_sc;
  wire       s1_b0_keep    = s1_l1d_fast;
  wire       s1_b1_keep    = s1_l1d_fast && (s1_op_q[1:0] != 2'b00);
  wire       s1_b1_sign    = s1_l1d_fast && (s1_op_q[1:0] == 2'b00) && !s1_op_q[2];
  wire       s1_h1_keep    = s1_l1d_fast && s1_op_q[1];
  wire       s1_h1_sign    = s1_l1d_fast && !s1_op_q[1] && !s1_op_q[2];
  wire       s1_w1_keep    = s1_l1d_fast && (s1_op_q[1:0] == 2'b11);
  wire       s1_w1_sign    = s1_l1d_fast && (s1_op_q[1:0] != 2'b11) && !s1_op_q[2] && !s1_is_flw;
  wire       s1_w1_one     = s1_is_flw && !s1_is_sc;

  wire [1:0] s1_b0_sel     = !s1_b0_keep                       ? 2'b00 :
                             !s1_addr_lsb_q[2]                 ? 2'b01 : 2'b10;
  wire [1:0] s1_b1_sel     = (s1_b1_keep && !s1_addr_lsb_q[2]) ? 2'b01 :
                             s1_b1_sign                        ? 2'b10 : 2'b00;
  wire [1:0] s1_h1_sel     = (s1_h1_keep && !s1_addr_lsb_q[2]) ? 2'b01 :
                             s1_h1_sign                        ? 2'b10 : 2'b00;
  wire [1:0] s1_w1_sel     = (s1_w1_keep && !s1_addr_lsb_q[2]) ? 2'b01 :
                             s1_w1_sign                        ? 2'b10 : 2'b00;
  wire [1:0] s1_b1_hi_sel  = (s1_b1_keep && s1_addr_lsb_q[2])  ? s1_addr_lsb_q[1:0] : 2'd3;
  wire [1:0] s1_h1_hi_sel  = (s1_h1_keep && s1_addr_lsb_q[2])  ? s1_addr_lsb_q[1:0] : 2'd3;

  // Dedicated Uncached Request Driving (1-shot post-FF: only when s2b_is_uncached_q=1 and IDLE!)
  assign uncached_req_valid_o   = agu_idle_q && s2b_valid_q && s2b_is_uncached_q && !s2b_uncached_req_sent_q && !agu_kill_hold_q;
  assign uncached_req_write_o   = s2b_op_q[3] && !s2b_is_alu_amo_q;
  assign uncached_req_op_o      = s2b_op_q[3:0];
  assign uncached_req_byte_en_o = s2b_byte_en_q;
  assign uncached_req_paddr_w_o = s2b_paddr_w_q;
  assign uncached_req_wdata_o   = s2b_wdata_q;

  // --------------------------------------------------------------------------
  // Stage 2B Alignment & Sign Extension -> BUF
  // --------------------------------------------------------------------------
  wire [1:0] s2_lsb_lo = s2b_addr_lsb_q[1:0];

  reg s2_sign_bit_r;
  always @(*) begin
    case (s2b_sign_byte_idx_q)
      3'd0: s2_sign_bit_r = l1d_rdata_i[7];
      3'd1: s2_sign_bit_r = l1d_rdata_i[15];
      3'd2: s2_sign_bit_r = l1d_rdata_i[23];
      3'd3: s2_sign_bit_r = l1d_rdata_i[31];
      3'd4: s2_sign_bit_r = l1d_rdata_i[39];
      3'd5: s2_sign_bit_r = l1d_rdata_i[47];
      3'd6: s2_sign_bit_r = l1d_rdata_i[55];
      3'd7: s2_sign_bit_r = l1d_rdata_i[63];
    endcase
  end
  (* max_fanout = 16 *) wire s2_sign_bit = s2_sign_bit_r;

  wire [7:0] s2_align_b0_lo =
    (s2_lsb_lo == 2'd0) ? l1d_rdata_i[7:0]   :
    (s2_lsb_lo == 2'd1) ? l1d_rdata_i[15:8]  :
    (s2_lsb_lo == 2'd2) ? l1d_rdata_i[23:16] : l1d_rdata_i[31:24];
  wire [7:0] s2_align_b0_hi =
    (s2_lsb_lo == 2'd0) ? l1d_rdata_i[39:32] :
    (s2_lsb_lo == 2'd1) ? l1d_rdata_i[47:40] :
    (s2_lsb_lo == 2'd2) ? l1d_rdata_i[55:48] : l1d_rdata_i[63:56];
  wire [7:0] s2_align_b1_lo =
    (s2_lsb_lo == 2'd0) ? l1d_rdata_i[15:8]  :
    (s2_lsb_lo == 2'd1) ? l1d_rdata_i[23:16] :
    (s2_lsb_lo == 2'd2) ? l1d_rdata_i[31:24] : l1d_rdata_i[39:32];
  wire [7:0] s2_align_b2_lo =
    (s2_lsb_lo == 2'd0) ? l1d_rdata_i[23:16] :
    (s2_lsb_lo == 2'd1) ? l1d_rdata_i[31:24] :
    (s2_lsb_lo == 2'd2) ? l1d_rdata_i[39:32] : l1d_rdata_i[47:40];
  wire [7:0] s2_align_b3_lo =
    (s2_lsb_lo == 2'd0) ? l1d_rdata_i[31:24] :
    (s2_lsb_lo == 2'd1) ? l1d_rdata_i[39:32] :
    (s2_lsb_lo == 2'd2) ? l1d_rdata_i[47:40] : l1d_rdata_i[55:48];
  wire [7:0] s2_align_b4_lo =
    (s2_lsb_lo == 2'd0) ? l1d_rdata_i[39:32] :
    (s2_lsb_lo == 2'd1) ? l1d_rdata_i[47:40] :
    (s2_lsb_lo == 2'd2) ? l1d_rdata_i[55:48] : l1d_rdata_i[63:56];
  wire [7:0] s2_align_b5_lo =
    (s2_lsb_lo == 2'd0) ? l1d_rdata_i[47:40] :
    (s2_lsb_lo == 2'd1) ? l1d_rdata_i[55:48] :
    (s2_lsb_lo == 2'd2) ? l1d_rdata_i[63:56] : 8'd0;
  wire [7:0] s2_align_b6_lo =
    (s2_lsb_lo == 2'd0) ? l1d_rdata_i[55:48] :
    (s2_lsb_lo == 2'd1) ? l1d_rdata_i[63:56] : 8'd0;
  wire [7:0] s2_align_b7_lo =
    (s2_lsb_lo == 2'd0) ? l1d_rdata_i[63:56] : 8'd0;

  reg s2_unc_raw_sign;
  always @(*) begin
    case (s2b_sign_byte_idx_q)
      3'd0: s2_unc_raw_sign = uncached_resp_rdata_i[7];
      3'd1: s2_unc_raw_sign = uncached_resp_rdata_i[15];
      3'd2: s2_unc_raw_sign = uncached_resp_rdata_i[23];
      3'd3: s2_unc_raw_sign = uncached_resp_rdata_i[31];
      3'd4: s2_unc_raw_sign = uncached_resp_rdata_i[39];
      3'd5: s2_unc_raw_sign = uncached_resp_rdata_i[47];
      3'd6: s2_unc_raw_sign = uncached_resp_rdata_i[55];
      3'd7: s2_unc_raw_sign = uncached_resp_rdata_i[63];
    endcase
  end

  wire s2_unc_sign_ext = s2_unc_raw_sign && !s2b_op_q[2];
  wire s2_unc_fill_hi  = s2b_w1_one_q ? 1'b1 : s2_unc_sign_ext;

  reg [63:0] s2_unc_aligned;
  always @(*) begin
    case (s2b_addr_lsb_q)
      3'd0: s2_unc_aligned = uncached_resp_rdata_i;
      3'd1: s2_unc_aligned = {8'd0,  uncached_resp_rdata_i[63:8]};
      3'd2: s2_unc_aligned = {16'd0, uncached_resp_rdata_i[63:16]};
      3'd3: s2_unc_aligned = {24'd0, uncached_resp_rdata_i[63:24]};
      3'd4: s2_unc_aligned = {32'd0, uncached_resp_rdata_i[63:32]};
      3'd5: s2_unc_aligned = {40'd0, uncached_resp_rdata_i[63:40]};
      3'd6: s2_unc_aligned = {48'd0, uncached_resp_rdata_i[63:48]};
      3'd7: s2_unc_aligned = {56'd0, uncached_resp_rdata_i[63:56]};
    endcase
  end

  reg [XLEN-1:0] s2_unc_formatted;
  always @(*) begin
    case (s2b_op_q[1:0])
      2'b00:   s2_unc_formatted = {{56{s2_unc_sign_ext}}, s2_unc_aligned[7:0]};
      2'b01:   s2_unc_formatted = {{48{s2_unc_sign_ext}}, s2_unc_aligned[15:0]};
      2'b10:   s2_unc_formatted = {{32{s2_unc_fill_hi}},  s2_unc_aligned[31:0]};
      default: s2_unc_formatted = s2_unc_aligned;
    endcase
  end

  // AMO ALU Operations
  wire [31:0] l1d_amo_word      = s2b_addr_lsb_q[2] ? l1d_rdata_i[63:32] : l1d_rdata_i[31:0];
  wire [XLEN-1:0] amo_cap_fmt   = s2b_is_word_amo_q ? {{32{l1d_amo_word[31]}}, l1d_amo_word} : l1d_rdata_i;
  wire [XLEN-1:0] amo_rdata_fmt = amo_rdata_q;

  wire [63:0] s2_l1d_const_fill = {{32{s2b_w1_one_q}}, 32'd0};
  wire [63:0] s2_non_l1d_data =
    (agu_state_q == S_AGU_SC)    ? 64'd1 :
    (agu_state_q == S_AGU_STORE) ? (sc_success_q ? 64'd0 : amo_rdata_fmt) :
    s2b_is_uncached_q            ? s2_unc_formatted :
                                   s2_l1d_const_fill;

  wire [7:0] s2_align_b1_hi =
    (s2b_b1_hi_sel_q == 2'd0) ? l1d_rdata_i[47:40] :
    (s2b_b1_hi_sel_q == 2'd1) ? l1d_rdata_i[55:48] :
    (s2b_b1_hi_sel_q == 2'd2) ? l1d_rdata_i[63:56] :
                                s2_non_l1d_data[15:8];
  wire [7:0] s2_align_b2_hi =
    (s2b_h1_hi_sel_q == 2'd0) ? l1d_rdata_i[55:48] :
    (s2b_h1_hi_sel_q == 2'd1) ? l1d_rdata_i[63:56] :
                                s2_non_l1d_data[23:16];
  wire [7:0] s2_align_b3_hi =
    (s2b_h1_hi_sel_q == 2'd0) ? l1d_rdata_i[63:56] :
                                s2_non_l1d_data[31:24];

  wire [63:0] s2_l1d_buf_data;
  assign s2_l1d_buf_data[7:0]   = (s2b_b0_sel_q == 2'b01) ? s2_align_b0_lo :
                                  (s2b_b0_sel_q == 2'b10) ? s2_align_b0_hi :
                                                            s2_non_l1d_data[7:0];
  assign s2_l1d_buf_data[15:8]  = (s2b_b1_sel_q == 2'b01) ? s2_align_b1_lo :
                                  (s2b_b1_sel_q == 2'b10) ? {8{s2_sign_bit}} :
                                                            s2_align_b1_hi;
  assign s2_l1d_buf_data[23:16] = (s2b_h1_sel_q == 2'b01) ? s2_align_b2_lo :
                                  (s2b_h1_sel_q == 2'b10) ? {8{s2_sign_bit}} :
                                                            s2_align_b2_hi;
  assign s2_l1d_buf_data[31:24] = (s2b_h1_sel_q == 2'b01) ? s2_align_b3_lo :
                                  (s2b_h1_sel_q == 2'b10) ? {8{s2_sign_bit}} :
                                                            s2_align_b3_hi;
  assign s2_l1d_buf_data[39:32] = (s2b_w1_sel_q == 2'b01) ? s2_align_b4_lo :
                                  (s2b_w1_sel_q == 2'b10) ? {8{s2_sign_bit}} :
                                                            s2_non_l1d_data[39:32];
  assign s2_l1d_buf_data[47:40] = (s2b_w1_sel_q == 2'b01) ? s2_align_b5_lo :
                                  (s2b_w1_sel_q == 2'b10) ? {8{s2_sign_bit}} :
                                                            s2_non_l1d_data[47:40];
  assign s2_l1d_buf_data[55:48] = (s2b_w1_sel_q == 2'b01) ? s2_align_b6_lo :
                                  (s2b_w1_sel_q == 2'b10) ? {8{s2_sign_bit}} :
                                                            s2_non_l1d_data[55:48];
  assign s2_l1d_buf_data[63:56] = (s2b_w1_sel_q == 2'b01) ? s2_align_b7_lo :
                                  (s2b_w1_sel_q == 2'b10) ? {8{s2_sign_bit}} :
                                                            s2_non_l1d_data[63:56];
  wire [63:0] s2_next_buf_data  = (agu_idle_q && s2b_is_uncached_q) ? s2_unc_formatted : s2_l1d_buf_data;

  // WB Output Holding Registers
  reg                     buf_valid_q;       /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [XLEN-1:0]          buf_pc_q;          /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [4:0]               buf_seq_q;
  (* max_fanout = 8 *) reg [63:0] buf_raw_data_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [4:0]               buf_rd_q;          /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg                     buf_writes_fpr_q;  /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg                     buf_exc_q;
  reg [5:0]               buf_cause_q;
  reg [XLEN-1:0]          buf_tval_q;

  wire [XLEN-1:0] amo_src1 = amo_rdata_q;
  wire [XLEN-1:0] amo_src2 = s2b_orig_wdata_q;
  wire [63:0] amo_sum = amo_src1 + amo_src2;

  wire signed [63:0] cmp_s1 = $signed(amo_src1);
  wire signed [63:0] cmp_s2 = s2b_is_word_amo_q ? $signed({{32{amo_src2[31]}}, amo_src2[31:0]}) : $signed(amo_src2);
  wire [63:0]        cmp_u1 = s2b_is_word_amo_q ? {32'd0, amo_src1[31:0]} : amo_src1;
  wire [63:0]        cmp_u2 = s2b_is_word_amo_q ? {32'd0, amo_src2[31:0]} : amo_src2;
  wire cmp_gt_s = (cmp_s1 > cmp_s2);
  wire cmp_gt_u = (cmp_u1 > cmp_u2);

  wire amo_is_minmax = (s2b_op_q[7:4] == `AMO_MAX)  || (s2b_op_q[7:4] == `AMO_MIN) ||
                       (s2b_op_q[7:4] == `AMO_MAXU) || (s2b_op_q[7:4] == `AMO_MINU);
  (* max_fanout = 16 *) wire amo_pick_src1 =
    (s2b_op_q[7:4] == `AMO_MAX)  ?  cmp_gt_s :
    (s2b_op_q[7:4] == `AMO_MIN)  ? !cmp_gt_s :
    (s2b_op_q[7:4] == `AMO_MAXU) ?  cmp_gt_u : !cmp_gt_u;

  reg [XLEN-1:0] calc_amo_non_mm;
  always @(*) begin
    case (s2b_op_q[7:4])
      `AMO_SWAP: calc_amo_non_mm = amo_src2;
      `AMO_ADD:  calc_amo_non_mm = amo_sum;
      `AMO_AND:  calc_amo_non_mm = amo_src1 & amo_src2;
      `AMO_OR:   calc_amo_non_mm = amo_src1 | amo_src2;
      `AMO_XOR:  calc_amo_non_mm = amo_src1 ^ amo_src2;
      default:   calc_amo_non_mm = amo_src2;
    endcase
  end

  wire [XLEN-1:0] calc_amo_result   = amo_is_minmax ? (amo_pick_src1 ? amo_src1 : amo_src2) : calc_amo_non_mm;
  wire [XLEN-1:0] amo_wdata_aligned = s2b_is_word_amo_q ? {2{calc_amo_result[31:0]}} : calc_amo_result;

  // Response Signals to WB (0 logic levels: direct flip-flop outputs)
  assign resp_valid_o      = buf_valid_q;
  assign resp_writes_fpr_o = buf_writes_fpr_q;
  assign resp_pc_o         = buf_pc_q;
  assign resp_seq_o        = buf_seq_q;
  assign resp_rd_o         = buf_rd_q;
  assign resp_rdata_o      = buf_raw_data_q;
  assign resp_exc_o        = buf_exc_q;
  assign resp_cause_o      = buf_cause_q;
  assign resp_tval_o       = buf_tval_q;

  wire [5:0] s2_exc_cause =
    s2b_tlb_exc ? ((s2b_tlb_acc_fault_q || (!s2b_tlb_fault_q && s2b_tlb_unc_q && s2b_is_amo_any_q))
                     ? ((s2b_is_store_amo_q || s2b_is_cbo_q) ? `EXC_STORE_ACCESS_FAULT : `EXC_LOAD_ACCESS_FAULT)
                     : ((s2b_is_store_amo_q || s2b_is_cbo_q) ? `EXC_STORE_PAGE_FAULT   : `EXC_LOAD_PAGE_FAULT))
                : (s2b_is_store_amo_q ? `EXC_STORE_ACCESS_FAULT : `EXC_LOAD_ACCESS_FAULT);

  // --------------------------------------------------------------------------
  // Status, Backpressure (FF-only), & 4-Stage Hazard Outputs to ID
  // --------------------------------------------------------------------------
  wire ma_serial_in_pipe = (s0_valid_q && s0_is_serial_q) || (s1_valid_q && s1_is_serial_q) ||
                           (s2b_valid_q && s2b_is_serial_q) || !agu_idle_q ||
                           sc_failed_q || cbo_active_q;

  // Condition 1: busy_o includes s2a_exc_q and agu_kill_hold_q!
  assign busy_o = s0_valid_q || s1_valid_q || s2a_valid_q || s2b_valid_q || s2a_exc_q ||
                  !agu_idle_q || sc_failed_q || cbo_active_q || agu_kill_hold_q;

  // FF-only EX acceptance ready (s1_accept_rdy name kept for retire-trace observation)
  wire s1_accept_rdy = !s0_valid_q && !ma_serial_in_pipe && !s2a_exc_q && !agu_kill_hold_q;
  assign ma_accept_rdy_o = s1_accept_rdy;

  // 4-stage ID dependency outputs (Condition 2: s2b_resp_ok_o only when valid THIS cycle with no error)
  assign s0_valid_o       = s0_valid_q;
  assign s0_rd_o          = s0_rd_q;
  assign s0_is_fp_o       = s0_valid_q && (s0_op_q[7:4] == `AMO_FP) && !s0_op_q[3];
  assign s0_has_gpr_rd_o  = s0_valid_q && s0_rd_gpr_nz_q;

  assign s1_valid_o       = s1_valid_q;
  assign s1_rd_o          = s1_rd_q;
  assign s1_is_fp_o       = s1_valid_q && (s1_op_q[7:4] == `AMO_FP) && !s1_op_q[3];
  assign s1_has_gpr_rd_o  = s1_valid_q && s1_rd_gpr_nz_q;

  assign s2a_valid_o      = s2a_valid_q;
  assign s2a_rd_o         = s2a_rd_q;
  assign s2a_is_fp_o      = s2a_valid_q && s2a_writes_fpr_q;
  assign s2a_has_gpr_rd_o = s2a_valid_q && s2a_rd_gpr_nz_q;

  assign s2b_valid_o      = s2b_valid_q || !agu_idle_q;
  assign s2b_rd_o         = s2b_rd_q;
  assign s2b_is_fp_o      = s2b_valid_q && s2b_writes_fpr_q;
  assign s2b_has_gpr_rd_o = (s2b_valid_q || !agu_idle_q) && s2b_rd_gpr_nz_q;
  // Cached-only S2B forward ready (1 LUT6 from FFs; cuts u_uncached_ctrl off ID/IF2!)
  assign s2b_resp_ok_o    = agu_idle_q && s2b_valid_q && s2b_tlb_ok &&
                            !s2b_is_sc_q && !s2b_is_cbo_q && !s2b_is_alu_amo_q &&
                            l1d_resp_valid_i && !l1d_resp_err_i;

  assign s2_valid_o       = s2a_valid_q || s2b_valid_q;
  assign s2_rd_o          = s2b_valid_q ? s2b_rd_q : s2a_rd_q;
  assign s2_is_fp_o       = s2b_valid_q ? s2b_writes_fpr_q : s2a_writes_fpr_q;
  assign s2_has_gpr_rd_o  = (s2b_valid_q && s2b_rd_gpr_nz_q) || (s2a_valid_q && s2a_rd_gpr_nz_q);
  assign miss_or_amo_stall_o = busy_o;

  assign ma_issue_seq_o   = ma_issue_seq_q;
  assign ma_safe_seq_o    = ma_safe_seq_q;

  // Completion & Datapath Enables
  wire buf_data_en  = agu_idle_q ? s2b_valid_q : (agu_state_q != S_AGU_ALU);
  wire amo_rdata_en = agu_idle_q && s2b_valid_q && s2b_is_alu_amo_q;
  wire res_paddr_en = agu_idle_q && s2b_valid_q && s2b_is_lr_q;

  wire buf_from_s2b = agu_idle_q && s2b_valid_q && s2b_resp_valid &&
                      (!s2b_is_alu_amo_q || s2b_resp_err);
  wire buf_from_sc  = (agu_state_q == S_AGU_SC) && !sc_match;
  wire buf_from_st  = (agu_state_q == S_AGU_STORE) && l1d_resp_valid_i;
  wire buf_next_val = s2a_exc_q || s2b_ff_exc || cbo_done || buf_from_s2b || buf_from_sc || buf_from_st;
  wire buf_next_exc = s2a_exc_q || s2b_ff_exc || (buf_from_s2b && s2b_resp_err);

  wire res_keep      = res_valid_q && !snoop_res_hit;
  wire res_on_s2_fin = s2b_is_lr_q ? !(s2b_snoop_hit_q || snoop_s2b_hit || s2b_resp_err) :
                       (s2b_op_q[3] && !s2b_is_alu_amo_q) ? 1'b0 : res_keep;

  wire ex_accept_now = req_valid_i && s1_accept_rdy && !agu_kill_active;

  // Exact count of younger in-flight MAs killed on agu_kill_now (for A5 conservation monitoring)
  wire [2:0] killed_younger_cnt =
    (s2b_err_kill || s2b_ff_exc) ? ({2'd0, s0_valid_q} + {2'd0, s1_valid_q} + {2'd0, s2a_valid_q}) :
    s1_has_exc                   ? {2'd0, s0_valid_q} : 3'd0;

  // --------------------------------------------------------------------------
  // Sequential Pipeline State Update
  // --------------------------------------------------------------------------
  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      s0_valid_q        <= 1'b0;
      s0_is_sc_q        <= 1'b0;
      s0_is_amo_any_q   <= 1'b0;
      s0_is_cbo_q       <= 1'b0;
      s0_is_serial_q    <= 1'b0;
      s0_l1d_elig_q     <= 1'b0;
      s0_cbo_op_q       <= `CBO_NONE;
      s0_is_store_amo_q <= 1'b0;
      s0_misaligned_q   <= 1'b0;
      s0_pc_q           <= {XLEN{1'b0}};
      s0_seq_q          <= 5'd0;
      s0_op_q           <= 8'd0;
      s0_rd_q           <= 5'd0;
      s0_rd_gpr_nz_q    <= 1'b0;
      s0_vaddr_w_q      <= {(VADDR_WIDTH-2){1'b0}};
      s0_addr_lsb_q     <= 3'd0;
      s0_byte_en_q      <= 8'd0;
      s0_wdata_q        <= {XLEN{1'b0}};
      s0_orig_wdata_q   <= {XLEN{1'b0}};

      s1_valid_q          <= 1'b0;
      s1_is_sc_q          <= 1'b0;
      s1_is_amo_any_q     <= 1'b0;
      s1_is_cbo_q         <= 1'b0;
      s1_is_serial_q      <= 1'b0;
      s1_l1d_elig_q       <= 1'b0;
      s1_cbo_op_q         <= `CBO_NONE;
      s1_is_store_amo_q   <= 1'b0;
      s1_misaligned_q     <= 1'b0;
      s1_pc_q             <= {XLEN{1'b0}};
      s1_seq_q            <= 5'd0;
      s1_op_q             <= 8'd0;
      s1_rd_q             <= 5'd0;
      s1_rd_gpr_nz_q      <= 1'b0;
      s1_vaddr_w_q        <= {(VADDR_WIDTH-2){1'b0}};
      s1_addr_lsb_q       <= 3'd0;
      s1_byte_en_q        <= 8'd0;
      s1_wdata_q          <= {XLEN{1'b0}};
      s1_orig_wdata_q     <= {XLEN{1'b0}};

      s2a_exc_q           <= 1'b0;
      s2a_exc_pc_q        <= {XLEN{1'b0}};
      s2a_exc_seq_q       <= 5'd0;
      cbo_seq_q           <= 5'd0;
      s2a_exc_cause_q     <= 6'd0;
      s2a_exc_tval_q      <= {XLEN{1'b0}};

      s2a_valid_q         <= 1'b0;
      s2a_pc_q            <= {XLEN{1'b0}};
      s2a_seq_q           <= 5'd0;
      s2a_rd_gpr_nz_q     <= 1'b0;
      s2a_writes_fpr_q    <= 1'b0;
      s2a_op_q            <= 8'd0;
      s2a_rd_q            <= 5'd0;
      s2a_addr_lsb_q      <= 3'd0;
      s2a_sign_byte_idx_q <= 3'd0;
      s2a_b0_sel_q        <= 2'd0;
      s2a_b1_sel_q        <= 2'd0;
      s2a_h1_sel_q        <= 2'd0;
      s2a_w1_sel_q        <= 2'd0;
      s2a_b1_hi_sel_q     <= 2'd0;
      s2a_h1_hi_sel_q     <= 2'd0;
      s2a_w1_one_q        <= 1'b0;
      s2a_vaddr_q         <= {XLEN{1'b0}};
      s2a_is_store_amo_q  <= 1'b0;
      s2a_byte_en_q       <= 8'd0;
      s2a_paddr_w_q       <= {(PADDR_WIDTH-2){1'b0}};
      s2a_wdata_q         <= {XLEN{1'b0}};
      s2a_tlb_hit_q       <= 1'b0;
      s2a_tlb_fault_q     <= 1'b0;
      s2a_tlb_acc_fault_q <= 1'b0;
      s2a_tlb_unc_q       <= 1'b0;
      s2a_spec_l1d_q      <= 1'b0;

      s2b_valid_q             <= 1'b0;
      s2b_pc_q                <= {XLEN{1'b0}};
      s2b_seq_q               <= 5'd0;
      s2b_tlb_hit_q           <= 1'b0;
      s2b_tlb_fault_q         <= 1'b0;
      s2b_tlb_acc_fault_q     <= 1'b0;
      s2b_tlb_unc_q           <= 1'b0;
      s2b_tlb_exc_q           <= 1'b0;
      s2b_tlb_ok_q            <= 1'b0;
      s2b_is_uncached_q       <= 1'b0;
      s2b_spec_l1d_q          <= 1'b0;
      s2b_is_sc_q             <= 1'b0;
      s2b_is_cbo_q            <= 1'b0;
      s2b_cbo_op_q            <= `CBO_NONE;
      s2b_is_amo_any_q        <= 1'b0;
      s2b_uncached_req_sent_q <= 1'b0;
      s2b_is_lr_q             <= 1'b0;
      s2b_is_alu_amo_q        <= 1'b0;
      s2b_is_serial_q         <= 1'b0;
      s2b_is_word_amo_q       <= 1'b0;
      s2b_rd_gpr_nz_q         <= 1'b0;
      s2b_writes_fpr_q        <= 1'b0;
      s2b_op_q                <= 8'd0;
      s2b_byte_en_q           <= 8'd0;
      s2b_rd_q                <= 5'd0;
      s2b_addr_lsb_q          <= 3'd0;
      s2b_sign_byte_idx_q     <= 3'd0;
      s2b_b0_sel_q            <= 2'd0;
      s2b_b1_sel_q            <= 2'd0;
      s2b_h1_sel_q            <= 2'd0;
      s2b_w1_sel_q            <= 2'd0;
      s2b_b1_hi_sel_q         <= 2'd0;
      s2b_h1_hi_sel_q         <= 2'd0;
      s2b_w1_one_q            <= 1'b0;
      s2b_paddr_w_q           <= {(PADDR_WIDTH-2){1'b0}};
      s2b_vaddr_q             <= {XLEN{1'b0}};
      s2b_is_store_amo_q      <= 1'b0;
      s2b_wdata_q             <= {XLEN{1'b0}};
      s2b_orig_wdata_q        <= {XLEN{1'b0}};

      buf_valid_q      <= 1'b0;
      buf_pc_q         <= {XLEN{1'b0}};
      buf_seq_q        <= 5'd0;
      buf_raw_data_q   <= 64'd0;
      buf_rd_q         <= 5'd0;
      buf_writes_fpr_q <= 1'b0;
      buf_exc_q        <= 1'b0;
      buf_cause_q      <= 6'd0;
      buf_tval_q       <= {XLEN{1'b0}};

      agu_state_q      <= S_AGU_IDLE;
      agu_idle_q       <= 1'b1;
      agu_kill_hold_q  <= 1'b0;
      ma_issue_seq_q   <= 3'd0;
      ma_safe_seq_q    <= 3'd0;

      res_valid_q      <= 1'b0;
      res_paddr_w_q    <= {(PADDR_WIDTH-2){1'b0}};
      store_paddr_w_q  <= {(PADDR_WIDTH-2){1'b0}};
      amo_rdata_q      <= {XLEN{1'b0}};
      amo_wdata_q      <= {XLEN{1'b0}};
      amo_req_sent_q   <= 1'b0;
      s2b_snoop_hit_q  <= 1'b0;
      sc_failed_q      <= 1'b0;
      sc_success_q     <= 1'b0;
      sc_wait_q        <= 1'b0;
      cbo_active_q     <= 1'b0;
      cbo_check_q      <= 1'b0;
      cbo_req_sent_q   <= 1'b0;
      cbo_op_q         <= `CBO_NONE;
      cbo_line_q       <= {(PADDR_WIDTH-6){1'b0}};
      cbo_pc_q         <= {XLEN{1'b0}};
    end else begin
      // Kill hold: set on agu_kill_now, released when WB trap_flush_i completes
      if (agu_kill_now) begin
        agu_kill_hold_q <= 1'b1;
      end else if (trap_flush_i) begin
        agu_kill_hold_q <= 1'b0;
      end

      // 3-bit Age Sequence Counters (Condition 4)
      if (trap_flush_i) begin
        ma_issue_seq_q <= ma_safe_seq_q;
      end else if (ex_accept_now) begin
        ma_issue_seq_q <= ma_issue_seq_q + 3'd1;
      end
      if (buf_next_val && !buf_next_exc) begin
        ma_safe_seq_q <= ma_safe_seq_q + 3'd1;
      end

      // BUF capture
      if (s2a_exc_q) begin
        buf_pc_q    <= s2a_exc_pc_q;
        buf_seq_q   <= s2a_exc_seq_q;
        buf_rd_q    <= 5'd0;
        buf_cause_q <= s2a_exc_cause_q;
        buf_tval_q  <= s2a_exc_tval_q;
      end else if (buf_data_en) begin
        buf_raw_data_q <= s2_next_buf_data;
        buf_pc_q       <= s2b_pc_q;
        buf_seq_q      <= s2b_seq_q;
        buf_rd_q       <= s2b_rd_q;
        buf_cause_q    <= s2_exc_cause;
        buf_tval_q     <= s2b_vaddr_q;
      end else if (cbo_active_q) begin
        buf_pc_q       <= cbo_pc_q;
        buf_seq_q      <= cbo_seq_q;
        buf_rd_q       <= 5'd0;
      end
      buf_valid_q      <= buf_next_val;
      buf_exc_q        <= buf_next_exc;
      buf_writes_fpr_q <= buf_from_s2b && !s2b_resp_err && s2b_writes_fpr_q;

      // S1 exception 1-cycle register
      s2a_exc_q <= s1_has_exc;
      if (s1_valid_q) begin
        s2a_exc_pc_q    <= s1_pc_q;
        s2a_exc_seq_q   <= s1_seq_q;
        s2a_exc_cause_q <= s1_exc_cause;
        s2a_exc_tval_q  <= s1_vaddr_full;
      end

      // Zicbom CBO datapath & handshake
      if (s2b_cbo_start) begin
        cbo_op_q       <= s2b_cbo_op_q;
        cbo_line_q     <= s2b_paddr_w_q[PADDR_WIDTH-1:6];
        cbo_pc_q       <= s2b_pc_q;
        cbo_seq_q      <= s2b_seq_q;
        cbo_active_q   <= 1'b1;
        cbo_check_q    <= 1'b1;
        cbo_req_sent_q <= 1'b0;
      end else if (cbo_active_q) begin
        if (cbo_check_q) begin
          cbo_check_q <= 1'b0;
          if (!cbo_line_is_ddr) begin
            cbo_active_q <= 1'b0;
          end
        end else begin
          if (!cbo_req_sent_q && cbo_req_ready_i) begin
            cbo_req_sent_q <= 1'b1;
          end
          if (cbo_resp_valid_i) begin
            cbo_active_q   <= 1'b0;
            cbo_req_sent_q <= 1'b0;
          end
        end
      end

      if (amo_rdata_en) begin
        amo_rdata_q <= amo_cap_fmt;
      end
      if (res_paddr_en) begin
        res_paddr_w_q <= s2b_paddr_w_q;
      end

      // Reservation state update
      case (agu_state_q)
        S_AGU_IDLE: begin
          res_valid_q <= s2b_fin_now ? res_on_s2_fin : res_keep;
        end
        S_AGU_SC: begin
          res_valid_q <= (sc_match && (sc_wait_q || !l1d_req_ready_i)) ? res_keep : 1'b0;
        end
        S_AGU_STORE: begin
          res_valid_q <= l1d_resp_valid_i ? 1'b0 : res_keep;
        end
        default: res_valid_q <= res_keep;
      endcase

      // S2B snoop tracking (for LR)
      if ((agu_state_q == S_AGU_TLB_ISSUE) && is_tlb_reissue_req && l1d_req_ready_i) begin
        s2b_snoop_hit_q <= snoop_s2b_hit;
      end else if (s2b_valid_q && snoop_s2b_hit) begin
        s2b_snoop_hit_q <= 1'b1;
      end else if (s1_launch_s2 && s2b_free && !s2a_valid_q) begin
        s2b_snoop_hit_q <= snoop_s1_hit;
      end

      // Uncached request sent tracking (s1_has_exc implies s2_empty=1 so agu_s2_kill suffices)
      if (agu_s2_kill || !agu_idle_q) begin
        s2b_uncached_req_sent_q <= 1'b0;
      end else if (s2b_valid_q && !s2b_fin_now) begin
        s2b_uncached_req_sent_q <= s2b_uncached_req_sent_q || (s2b_is_uncached_q && uncached_req_ready_i);
      end else begin
        s2b_uncached_req_sent_q <= 1'b0;
      end

      // S2A / S2B 2-entry FIFO valid/control update (100% FF-driven — ZERO DTLB CAM in S1 ctrl!)
      if (agu_s2_kill) begin
        s2a_valid_q     <= 1'b0;
        s2a_spec_l1d_q  <= 1'b0;
        s2b_valid_q     <= 1'b0;
        s2b_spec_l1d_q  <= 1'b0;
        s2b_is_sc_q     <= 1'b0;
        s2b_is_cbo_q    <= 1'b0;
        s2b_is_serial_q <= 1'b0;
      end else if (agu_state_q == S_AGU_TLB_REPLAY) begin
        s2b_spec_l1d_q <= 1'b0;
        if (dtlb_hit_i) begin
          s2b_tlb_hit_q       <= 1'b1;
          s2b_tlb_fault_q     <= dtlb_fault_i;
          s2b_tlb_acc_fault_q <= dtlb_acc_fault_i;
          s2b_tlb_unc_q       <= dtlb_is_uncached_i;
          s2b_tlb_exc_q       <= dtlb_fault_i || (dtlb_is_uncached_i && s2b_is_amo_any_q);
          s2b_tlb_ok_q        <= !dtlb_fault_i && !dtlb_is_uncached_i;
          s2b_is_uncached_q   <= !dtlb_fault_i && dtlb_is_uncached_i && !s2b_is_amo_any_q && !s2b_is_cbo_q;
          s2b_paddr_w_q       <= dtlb_paddr_w_i;
          store_paddr_w_q     <= dtlb_paddr_w_i;
        end
      end else if (agu_idle_q) begin
        if (s2b_sc_start || s2b_cbo_start) begin
          // SC / CBO passed FF DTLB check: hand off to S_AGU_SC or cbo_active_q
          s2a_valid_q        <= 1'b0;
          s2b_valid_q        <= 1'b0;
          s2b_spec_l1d_q     <= 1'b0;
          s2b_is_sc_q        <= 1'b0;
          s2b_is_cbo_q       <= 1'b0;
          s2b_is_serial_q    <= 1'b1;
          s2b_writes_fpr_q   <= 1'b0;
        end else if (s2b_free && s2a_valid_q) begin
          // Shift S2A -> S2B (may be cached, uncached, fault, or TLB miss!)
          s2b_valid_q        <= 1'b1;
          s2b_spec_l1d_q     <= 1'b0;
          s2b_is_lr_q        <= 1'b0;
          s2b_is_alu_amo_q   <= 1'b0;
          s2b_is_sc_q        <= 1'b0;
          s2b_is_cbo_q       <= 1'b0;
          s2b_is_amo_any_q   <= 1'b0;
          s2b_is_serial_q    <= !s2a_tlb_ok;
          s2b_writes_fpr_q   <= s2a_writes_fpr_q;
          s2b_tlb_hit_q      <= s2a_tlb_hit_q;
          s2b_tlb_fault_q    <= s2a_tlb_fault_q;
          s2b_tlb_acc_fault_q<= s2a_tlb_acc_fault_q;
          s2b_tlb_unc_q      <= s2a_tlb_unc_q;
          s2b_tlb_exc_q      <= s2a_tlb_hit_q && s2a_tlb_fault_q;
          s2b_tlb_ok_q       <= s2a_tlb_ok;
          s2b_is_uncached_q  <= s2a_tlb_hit_q && !s2a_tlb_fault_q && s2a_tlb_unc_q;
          s2a_valid_q        <= s1_launch_s2;
          s2a_spec_l1d_q     <= s1_launch_cached;
          if (s1_launch_s2) begin
            s2a_tlb_hit_q       <= dtlb_hit_i;
            s2a_tlb_fault_q     <= dtlb_fault_i;
            s2a_tlb_acc_fault_q <= dtlb_acc_fault_i;
            s2a_tlb_unc_q       <= dtlb_is_uncached_i;
          end
        end else if (s2b_free && !s2a_valid_q) begin
          s2a_valid_q    <= 1'b0;
          s2a_spec_l1d_q <= 1'b0;
          if (s1_launch_s2) begin
            s2b_valid_q         <= 1'b1;
            s2b_spec_l1d_q      <= s1_launch_cached;
            s2b_is_lr_q         <= s1_is_lr;
            s2b_is_alu_amo_q    <= s1_is_alu_amo;
            s2b_is_sc_q         <= s1_is_sc_q;
            s2b_is_cbo_q        <= s1_is_cbo_q;
            s2b_cbo_op_q        <= s1_cbo_op_q;
            s2b_is_amo_any_q    <= s1_is_amo_any_q;
            s2b_is_serial_q     <= s1_is_serial_q;
            s2b_writes_fpr_q    <= s1_writes_fpr;
            s2b_tlb_hit_q       <= dtlb_hit_i;
            s2b_tlb_fault_q     <= dtlb_fault_i;
            s2b_tlb_acc_fault_q <= dtlb_acc_fault_i;
            s2b_tlb_unc_q       <= dtlb_is_uncached_i;
            s2b_tlb_exc_q       <= dtlb_hit_i && (dtlb_fault_i || (dtlb_is_uncached_i && s1_is_amo_any_q));
            s2b_tlb_ok_q        <= dtlb_hit_i && !dtlb_fault_i && !dtlb_is_uncached_i;
            s2b_is_uncached_q   <= dtlb_hit_i && !dtlb_fault_i && dtlb_is_uncached_i && !s1_is_amo_any_q && !s1_is_cbo_q;
          end else begin
            s2b_valid_q     <= 1'b0;
            s2b_spec_l1d_q  <= 1'b0;
            s2b_is_sc_q     <= 1'b0;
            s2b_is_cbo_q    <= 1'b0;
            s2b_is_serial_q <= 1'b0;
          end
        end else begin
          // !s2b_free: S2B stays occupied, clear 1-cycle spec flags; S1 can still launch into S2A
          s2b_valid_q    <= 1'b1;
          s2b_spec_l1d_q <= 1'b0;
          if (s1_launch_s2) begin
            s2a_valid_q         <= 1'b1;
            s2a_spec_l1d_q      <= s1_launch_cached;
            s2a_tlb_hit_q       <= dtlb_hit_i;
            s2a_tlb_fault_q     <= dtlb_fault_i;
            s2a_tlb_acc_fault_q <= dtlb_acc_fault_i;
            s2a_tlb_unc_q       <= dtlb_is_uncached_i;
          end else begin
            s2a_spec_l1d_q <= 1'b0;
          end
        end
      end

      // Decoupled S2B datapath capture (free of DTLB hit/fault & s1_launch_s2)
      if (agu_idle_q && s2b_free && !(s2b_valid_q && s2b_is_serial_q) && !s2b_sc_start && !s2b_cbo_start) begin
        if (s2a_valid_q) begin
          s2b_pc_q            <= s2a_pc_q;
          s2b_seq_q           <= s2a_seq_q;
          s2b_is_word_amo_q   <= 1'b0;
          s2b_rd_gpr_nz_q     <= s2a_rd_gpr_nz_q;
          s2b_op_q            <= s2a_op_q;
          s2b_byte_en_q       <= s2a_byte_en_q;
          s2b_rd_q            <= s2a_rd_q;
          s2b_addr_lsb_q      <= s2a_addr_lsb_q;
          s2b_sign_byte_idx_q <= s2a_sign_byte_idx_q;
          s2b_b0_sel_q        <= s2a_b0_sel_q;
          s2b_b1_sel_q        <= s2a_b1_sel_q;
          s2b_h1_sel_q        <= s2a_h1_sel_q;
          s2b_w1_sel_q        <= s2a_w1_sel_q;
          s2b_b1_hi_sel_q     <= s2a_b1_hi_sel_q;
          s2b_h1_hi_sel_q     <= s2a_h1_hi_sel_q;
          s2b_w1_one_q        <= s2a_w1_one_q;
          s2b_paddr_w_q       <= s2a_paddr_w_q;
          store_paddr_w_q     <= s2a_paddr_w_q;
          s2b_vaddr_q         <= s2a_vaddr_q;
          s2b_is_store_amo_q  <= s2a_is_store_amo_q;
          s2b_wdata_q         <= s2a_wdata_q;
        end else begin
          store_paddr_w_q     <= dtlb_paddr_w_i;
          amo_wdata_q         <= s1_wdata_q;
          s2b_pc_q            <= s1_pc_q;
          s2b_seq_q           <= s1_seq_q;
          s2b_is_word_amo_q   <= (s1_op_q[1:0] == 2'b10);
          s2b_rd_gpr_nz_q     <= s1_rd_gpr_nz_q;
          s2b_op_q            <= s1_op_q;
          s2b_byte_en_q       <= s1_byte_en_q;
          s2b_rd_q            <= s1_rd_q;
          s2b_addr_lsb_q      <= s1_addr_lsb_q;
          s2b_sign_byte_idx_q <= s1_sign_byte_idx;
          s2b_b0_sel_q        <= s1_b0_sel;
          s2b_b1_sel_q        <= s1_b1_sel;
          s2b_h1_sel_q        <= s1_h1_sel;
          s2b_w1_sel_q        <= s1_w1_sel;
          s2b_b1_hi_sel_q     <= s1_b1_hi_sel;
          s2b_h1_hi_sel_q     <= s1_h1_hi_sel;
          s2b_w1_one_q        <= s1_w1_one;
          s2b_paddr_w_q       <= dtlb_paddr_w_i;
          s2b_vaddr_q         <= s1_vaddr_full;
          s2b_is_store_amo_q  <= s1_is_store_amo_q;
          s2b_wdata_q         <= s1_wdata_q;
          s2b_orig_wdata_q    <= s1_orig_wdata_q;
        end
      end

      // Decoupled S2A datapath capture (free of DTLB hit/fault & s1_launch_s2)
      if (agu_idle_q && (!s2a_valid_q || s2b_free)) begin
        s2a_pc_q            <= s1_pc_q;
        s2a_seq_q           <= s1_seq_q;
        s2a_rd_gpr_nz_q     <= s1_rd_gpr_nz_q;
        s2a_writes_fpr_q    <= s1_writes_fpr;
        s2a_op_q            <= s1_op_q;
        s2a_byte_en_q       <= s1_byte_en_q;
        s2a_rd_q            <= s1_rd_q;
        s2a_addr_lsb_q      <= s1_addr_lsb_q;
        s2a_sign_byte_idx_q <= s1_sign_byte_idx;
        s2a_b0_sel_q        <= s1_b0_sel;
        s2a_b1_sel_q        <= s1_b1_sel;
        s2a_h1_sel_q        <= s1_h1_sel;
        s2a_w1_sel_q        <= s1_w1_sel;
        s2a_b1_hi_sel_q     <= s1_b1_hi_sel;
        s2a_h1_hi_sel_q     <= s1_h1_hi_sel;
        s2a_w1_one_q        <= s1_w1_one;
        s2a_paddr_w_q       <= dtlb_paddr_w_i;
        s2a_vaddr_q         <= s1_vaddr_full;
        s2a_is_store_amo_q  <= s1_is_store_amo_q;
        s2a_wdata_q         <= s1_wdata_q;
      end

      // S0_SKID & S1 Valid Control Update (100% FF-driven — ZERO DTLB CAM!)
      if (agu_kill_active) begin
        s0_valid_q      <= 1'b0;
        s1_valid_q      <= 1'b0;
        s1_l1d_elig_q   <= 1'b0;
      end else begin
        if (s0_valid_q) begin
          if (!s1_valid_q || s1_clear_now) begin
            s0_valid_q    <= 1'b0;
            s1_valid_q    <= 1'b1;
            s1_l1d_elig_q <= s0_l1d_elig_q;
          end
        end else begin
          if (!s1_valid_q || s1_clear_now) begin
            if (ex_accept_now) begin
              s1_valid_q    <= 1'b1;
              s1_l1d_elig_q <= req_l1d_elig;
            end else begin
              s1_valid_q    <= 1'b0;
              s1_l1d_elig_q <= 1'b0;
            end
          end else if (ex_accept_now) begin
            s0_valid_q <= 1'b1;
          end
        end
      end

      // Decoupled S1 datapath capture (free of agu_kill_active, s1_has_exc, and ex_accept_now!)
      if (s1_data_load_en) begin
        s1_is_sc_q        <= s0_valid_q ? s0_is_sc_q        : (req_op_i[7:4] == `AMO_SC);
        s1_is_amo_any_q   <= s0_valid_q ? s0_is_amo_any_q   : req_is_amo_any;
        s1_is_cbo_q       <= s0_valid_q ? s0_is_cbo_q       : req_is_cbo;
        s1_is_serial_q    <= s0_valid_q ? s0_is_serial_q    : req_is_serial;
        s1_cbo_op_q       <= s0_valid_q ? s0_cbo_op_q       : req_cbo_op_enc;
        s1_is_store_amo_q <= s0_valid_q ? s0_is_store_amo_q : (req_is_cbo ? 1'b0 : req_is_st_amo);
        s1_misaligned_q   <= s0_valid_q ? s0_misaligned_q   : calc_misaligned;
        s1_pc_q           <= s0_valid_q ? s0_pc_q           : req_pc_i;
        s1_seq_q          <= s0_valid_q ? s0_seq_q          : req_seq_i;
        s1_op_q           <= s0_valid_q ? s0_op_q           : req_op_i;
        s1_rd_q           <= s0_valid_q ? s0_rd_q           : req_rd_i;
        s1_rd_gpr_nz_q    <= s0_valid_q ? s0_rd_gpr_nz_q    : req_rd_gpr_nz;
        s1_vaddr_w_q      <= s0_valid_q ? s0_vaddr_w_q      : calc_vaddr[VADDR_WIDTH-1:2];
        s1_addr_lsb_q     <= s0_valid_q ? s0_addr_lsb_q     : calc_vaddr[2:0];
        s1_byte_en_q      <= s0_valid_q ? s0_byte_en_q      : calc_byte_en;
        s1_wdata_q        <= s0_valid_q ? s0_wdata_q        : calc_aligned_wdata;
        s1_orig_wdata_q   <= s0_valid_q ? s0_orig_wdata_q   : req_wdata_i;
      end

      // Decoupled S0_SKID datapath capture (pure !s0_valid_q CE, zero agu_kill / s1_clear dependency!)
      if (!s0_valid_q) begin
        s0_is_sc_q        <= (req_op_i[7:4] == `AMO_SC);
        s0_is_amo_any_q   <= req_is_amo_any;
        s0_is_cbo_q       <= req_is_cbo;
        s0_is_serial_q    <= req_is_serial;
        s0_l1d_elig_q     <= req_l1d_elig;
        s0_cbo_op_q       <= req_cbo_op_enc;
        s0_is_store_amo_q <= req_is_cbo ? 1'b0 : req_is_st_amo;
        s0_misaligned_q   <= calc_misaligned;
        s0_pc_q           <= req_pc_i;
        s0_seq_q          <= req_seq_i;
        s0_op_q           <= req_op_i;
        s0_rd_q           <= req_rd_i;
        s0_rd_gpr_nz_q    <= req_rd_gpr_nz;
        s0_vaddr_w_q      <= calc_vaddr[VADDR_WIDTH-1:2];
        s0_addr_lsb_q     <= calc_vaddr[2:0];
        s0_byte_en_q      <= calc_byte_en;
        s0_wdata_q        <= calc_aligned_wdata;
        s0_orig_wdata_q   <= req_wdata_i;
      end

      // AMO / SC / TLB-Replay FSM
      case (agu_state_q)
        S_AGU_IDLE: begin
          if (sc_failed_q) begin
            sc_failed_q <= 1'b0;
          end
          if (s2b_fin_now && s2b_is_alu_amo_q && !s2b_resp_err) begin
            agu_state_q <= S_AGU_ALU;
            agu_idle_q  <= 1'b0;
          end else if (s2b_sc_start) begin
            agu_state_q <= S_AGU_SC;
            agu_idle_q  <= 1'b0;
            sc_wait_q   <= 1'b1;
          end else if (s2b_tlb_miss_go) begin
            agu_state_q <= S_AGU_TLB_REPLAY;
            agu_idle_q  <= 1'b0;
          end
        end

        S_AGU_SC: begin
          if (!sc_match) begin
            sc_failed_q <= 1'b1;
            sc_wait_q   <= 1'b0;
            agu_state_q <= S_AGU_IDLE;
            agu_idle_q  <= 1'b1;
          end else if (sc_wait_q) begin
            sc_wait_q <= 1'b0;
          end else if (l1d_req_ready_i) begin
            sc_success_q   <= 1'b1;
            amo_req_sent_q <= 1'b1;
            agu_state_q    <= S_AGU_STORE;
            agu_idle_q     <= 1'b0;
          end
        end

        S_AGU_ALU: begin
          amo_wdata_q    <= amo_wdata_aligned;
          amo_req_sent_q <= 1'b0;
          agu_state_q    <= S_AGU_STORE;
          agu_idle_q     <= 1'b0;
        end

        S_AGU_STORE: begin
          if (l1d_resp_valid_i) begin
            amo_req_sent_q <= 1'b0;
            sc_success_q   <= 1'b0;
            agu_state_q    <= S_AGU_IDLE;
            agu_idle_q     <= 1'b1;
          end else if (!amo_req_sent_q && l1d_req_ready_i) begin
            amo_req_sent_q <= 1'b1;
          end
        end

        S_AGU_TLB_REPLAY: begin
          if (agu_s2_kill) begin
            agu_state_q <= S_AGU_IDLE;
            agu_idle_q  <= 1'b1;
          end else if (dtlb_hit_i) begin
            agu_state_q <= S_AGU_TLB_ISSUE;
            agu_idle_q  <= 1'b0;
          end
        end

        S_AGU_TLB_ISSUE: begin
          if (agu_s2_kill || !is_tlb_reissue_req || l1d_req_ready_i) begin
            agu_state_q <= S_AGU_IDLE;
            agu_idle_q  <= 1'b1;
          end
        end

        default: begin
          agu_state_q <= S_AGU_IDLE;
          agu_idle_q  <= 1'b1;
        end
      endcase
    end
  end

  wire _unused = &{1'b0, dtlb_cached_ok_i, l1d_miss_stall_i, l1d_done_i, l1d_err_next_i, killed_younger_cnt, 1'b0};

`ifndef SYNTHESIS
`ifndef DISABLE_EQ_MON
  // Condition 4 assertion: in-flight MAs in AGU <= 5, plus 3-bit age diff & S1/S2 invariants
  wire [2:0] ma_inflight_cnt = {2'd0, s0_valid_q} + {2'd0, s1_valid_q} + {2'd0, s2a_valid_q} +
                               {2'd0, s2b_valid_q} + {2'd0, s2a_exc_q} + {2'd0, buf_valid_q};
  wire [2:0] ma_seq_diff     = ma_issue_seq_q - ma_safe_seq_q;
  reg [63:0] eq_agu_checks_q;
  reg [63:0] eq_agu_mismatches_q;
  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      eq_agu_checks_q     <= 64'd0;
      eq_agu_mismatches_q <= 64'd0;
    end else begin
      eq_agu_checks_q <= eq_agu_checks_q + 64'd1;
      if (agu_idle_q !== (agu_state_q == S_AGU_IDLE)) begin
        eq_agu_mismatches_q <= eq_agu_mismatches_q + 64'd1;
        $fatal(1, "agu_eu: agu_idle_q mismatch with agu_state_q == S_AGU_IDLE");
      end
      if (s2b_tlb_exc_q !== (s2b_tlb_hit_q && (s2b_tlb_fault_q || (s2b_tlb_unc_q && s2b_is_amo_any_q)))) begin
        eq_agu_mismatches_q <= eq_agu_mismatches_q + 64'd1;
        $fatal(1, "agu_eu: s2b_tlb_exc_q mismatch");
      end
      if (s2b_tlb_ok_q !== (s2b_tlb_hit_q && !s2b_tlb_fault_q && !s2b_tlb_unc_q)) begin
        eq_agu_mismatches_q <= eq_agu_mismatches_q + 64'd1;
        $fatal(1, "agu_eu: s2b_tlb_ok_q mismatch");
      end
      if (s2b_valid_q && (s2b_is_uncached_q !== (s2b_tlb_hit_q && !s2b_tlb_fault_q && s2b_tlb_unc_q && !s2b_is_amo_any_q && !s2b_is_cbo_q))) begin
        eq_agu_mismatches_q <= eq_agu_mismatches_q + 64'd1;
        $fatal(1, "agu_eu: s2b_is_uncached_q mismatch");
      end
      if (ma_inflight_cnt > 3'd5) begin
        eq_agu_mismatches_q <= eq_agu_mismatches_q + 64'd1;
        $display("ERROR [agu_eu] Condition 4 violated: ma_inflight_cnt=%0d > 5 (s0=%b s1=%b s2a=%b s2b=%b exc=%b buf=%b)",
                 ma_inflight_cnt, s0_valid_q, s1_valid_q, s2a_valid_q, s2b_valid_q, s2a_exc_q, buf_valid_q);
        $fatal(1, "agu_eu ma_inflight_cnt > 5");
      end
      if (!agu_kill_hold_q && (ma_seq_diff > 3'd5)) begin
        eq_agu_mismatches_q <= eq_agu_mismatches_q + 64'd1;
        $display("ERROR [agu_eu] Condition 4 violated: ma_seq_diff=%0d > 5 (issue=%0d safe=%0d)",
                 ma_seq_diff, ma_issue_seq_q, ma_safe_seq_q);
        $fatal(1, "agu_eu ma_seq_diff > 5");
      end
      if (s1_l1d_elig_q && !s1_valid_q) begin
        eq_agu_mismatches_q <= eq_agu_mismatches_q + 64'd1;
        $display("ERROR [agu_eu] invariant violated: s1_l1d_elig_q=1 with s1_valid_q=0");
        $fatal(1, "agu_eu s1_l1d_elig_q invariant failed");
      end
      if (s2a_valid_q && s2b_valid_q && !s2b_fin_now && s1_launch_s2) begin
        eq_agu_mismatches_q <= eq_agu_mismatches_q + 64'd1;
        $display("ERROR [agu_eu] S2 FIFO overflow: s2a=1 s2b=1 s2b_fin=0 s1_launch_s2=1");
        $fatal(1, "agu_eu S2 FIFO overflow");
      end
      if (s2b_err_kill !== (s2b_unc_err_kill || s2b_l1d_err_kill)) begin
        eq_agu_mismatches_q <= eq_agu_mismatches_q + 64'd1;
        $fatal(1, "agu_eu s2b_err_kill split mismatch");
      end
      if (s2b_l1d_err_kill !== (l1d_resp_valid_i && l1d_resp_err_i)) begin
        eq_agu_mismatches_q <= eq_agu_mismatches_q + 64'd1;
        $fatal(1, "agu_eu s2b_l1d_err_kill != l1d_resp_valid && l1d_resp_err");
      end
      if (uncached_req_valid_o && (!s2b_tlb_hit_q || s2b_tlb_fault_q || !s2b_tlb_unc_q || s2b_is_amo_any_q || s2b_is_cbo_q || s2b_err_kill)) begin
        eq_agu_mismatches_q <= eq_agu_mismatches_q + 64'd1;
        $display("ERROR [agu_eu] uncached_req_valid_o active on invalid/non-uncached S2B: hit=%0b flt=%0b unc=%0b amo=%0b cbo=%0b",
                 s2b_tlb_hit_q, s2b_tlb_fault_q, s2b_tlb_unc_q, s2b_is_amo_any_q, s2b_is_cbo_q);
        $fatal(1, "agu_eu uncached_req_valid_o post-FF check failed");
      end
      if (s1_has_exc && l1d_req_valid_o) begin
        eq_agu_mismatches_q <= eq_agu_mismatches_q + 64'd1;
        $display("ERROR [agu_eu] s1_has_exc (misaligned) active with l1d_req_valid_o=1");
        $fatal(1, "agu_eu s1_has_exc l1d_req_valid_o equivalence failed");
      end
    end
  end
  final begin
    if (eq_agu_checks_q != 64'd0 || eq_agu_mismatches_q != 64'd0) begin
      $display("EQ_MON [agu_eu]: checks=%0d mismatches=%0d", eq_agu_checks_q, eq_agu_mismatches_q);
    end
  end
`endif
`endif

endmodule

`default_nettype wire
