// ============================================================================
// Sukuna-RISC: Pipelined Memory Access Execution Unit (MA-EU) (Verilog 2005)
// One instruction per stage and cycle:
//   - EX (ADDR)  : address, byte enables, store data alignment, misalignment
//   - S1 (MA1)   : DTLB lookup and speculative L1D request
//   - S2 (MA2)   : DTLB result: exception, completion, replay or wait
//   - ALN        : alignment and sign extension
//   - BUF (WB)   : registered result or exception to the writeback stage
// S1 and S2 are written every cycle. An access that misses the DTLB or that
// the L1D does not take goes to a two-entry ring and starts again at S1. A
// waiting access (L1D miss, uncached, SC, AMO, CBO) stays in the ALN registers.
// An exception or error drops the younger accesses; LR/SC/AMO/CBO go one at a
// time, and each access completes in program order.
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
  output wire                   busy_l1i_o,
  output wire                   ma_accept_rdy_o,
  output wire                   ma_accept_rdy_l1i_o,
  output wire                   ma_hold_o,
  output wire                   ma_hold_l1i_o,
  output wire                   l1d_cancel_req_o,

  // In-Flight Destination Specifiers to ID (S1, S2 and ALN)
  output wire                   s1_valid_o,
  output wire [4:0]             s1_rd_o,
  output wire                   s1_is_fp_o,
  output wire                   s1_has_gpr_rd_o,
  output wire                   s1_is_fp_ex_o,
  output wire                   s1_has_gpr_rd_ex_o,
  output wire                   s1_is_fp_fp_o,
  output wire                   s2_valid_o,
  output wire [4:0]             s2_rd_o,
  output wire                   s2_is_fp_o,
  output wire                   s2_has_gpr_rd_o,
  output wire                   s2_is_fp_ex_o,
  output wire                   s2_has_gpr_rd_ex_o,
  output wire                   al_valid_o,
  output wire [4:0]             al_rd_o,
  output wire                   al_is_fp_o,
  output wire                   al_has_gpr_rd_o,
  output wire                   al_is_fp_ex_o,
  output wire                   al_has_gpr_rd_ex_o,

  // 3-bit program-order sequence numbers: next issued and completed
  output wire [2:0]             ma_issue_seq_o,
  output wire [2:0]             ma_safe_seq_o,
  output wire [2:0]             ma_safe_seq_l1i_o,
  output wire [2:0]             ma_safe_seq_ex_o,
  output wire [2:0]             ma_safe_seq_id_o,
  // The access in the ALN registers completes without an exception this cycle
  output wire                   al_safe_o,

  // Bit n: an FPU result is written to the FP register file n+1 cycles from
  // now.  An FP load writes the same port and gives way to it
  input  wire [5:0]             fpr_slot_i,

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
  output wire [4:0]             resp_seq_next_o,   // resp_seq_o of the next cycle
  output wire [4:0]             resp_rd_o,
  output wire [XLEN-1:0]        resp_rdata_o,
  output wire [XLEN-1:0]        resp_rdata_agu_o,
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
  // Stage payload: one bundle per instruction, carried through S1, S2 and the
  // replay ring. Every concatenation below lists the fields in this order.
  // --------------------------------------------------------------------------
  localparam PL_W = 5 + 2 + 2 + XLEN + 5 + 8 + 5 + 1 + (VADDR_WIDTH-2) + 3 + 8 + XLEN;

  // Stage 1 (MA1: DTLB lookup and speculative L1D request). Written every cycle.
  (* dont_touch = "true" *) reg s1_valid_q;
  (* dont_touch = "true" *) reg s1_valid_l1i_q;
  (* dont_touch = "true" *) reg s1_valid_ex_q;
  (* dont_touch = "true" *) reg s1_valid_l1d_q;
  (* dont_touch = "true" *) reg s1_is_fp_id_q;
  (* dont_touch = "true" *) reg s1_is_fp_ex_q;
  (* dont_touch = "true" *) reg s1_is_fp_fp_q;
  (* dont_touch = "true" *) reg s1_has_gpr_id_q;
  (* dont_touch = "true" *) reg s1_has_gpr_ex_q;
  reg                     s1_rep_q;          // came from the replay ring
  reg                     s1_is_sc_q;
  reg                     s1_is_amo_any_q;
  reg                     s1_is_cbo_q;
  reg                     s1_is_serial_q;
  reg                     s1_l1d_elig_q;
  reg [1:0]               s1_cbo_op_q;
  reg                     s1_is_store_amo_q;
  reg                     s1_misaligned_q;
  reg [XLEN-1:0]          s1_pc_q;
  reg [4:0]               s1_seq_q;
  reg [7:0]               s1_op_q;
  reg [4:0]               s1_rd_q;
  reg                     s1_rd_gpr_nz_q;
  (* max_fanout = 8 *) reg [VADDR_WIDTH-1:2] s1_vaddr_w_q;
  reg [2:0]               s1_addr_lsb_q;
  reg [7:0]               s1_byte_en_q;
  reg [XLEN-1:0]          s1_wdata_q;

  // Stage 2 (MA2: resolve hit, exception or miss). Written every cycle.
  (* dont_touch = "true" *) reg s2_valid_q;
  (* dont_touch = "true" *) reg s2_valid_l1i_q;
  (* dont_touch = "true" *) reg s2_valid_ex_q;
  (* dont_touch = "true" *) reg s2_valid_l1d_q;
  (* dont_touch = "true" *) reg s2_is_fp_id_q;
  (* dont_touch = "true" *) reg s2_is_fp_ex_q;
  (* dont_touch = "true" *) reg s2_has_gpr_id_q;
  (* dont_touch = "true" *) reg s2_has_gpr_ex_q;
  reg                     s2_rep_q;
  reg                     s2_void_q;         // discarded in S1; goes to the ring
  reg                     s2_acc_q;          // the L1D accepted the S1 request
  reg                     s2_is_sc_q;
  reg                     s2_is_amo_any_q;
  reg                     s2_is_cbo_q;
  reg                     s2_is_serial_q;
  reg                     s2_l1d_elig_q;
  reg [1:0]               s2_cbo_op_q;
  reg                     s2_is_store_amo_q;
  reg                     s2_misaligned_q;
  reg [XLEN-1:0]          s2_pc_q;
  reg [4:0]               s2_seq_q;
  reg [7:0]               s2_op_q;
  reg [4:0]               s2_rd_q;
  reg                     s2_rd_gpr_nz_q;
  reg [VADDR_WIDTH-1:2]   s2_vaddr_w_q;
  reg [2:0]               s2_addr_lsb_q;
  reg [7:0]               s2_byte_en_q;
  reg [XLEN-1:0]          s2_wdata_q;
  reg                     s2_is_lr_q;
  reg                     s2_is_alu_amo_q;
  reg                     s2_writes_fpr_q;
  reg [PADDR_WIDTH-1:2]   s2_paddr_w_q;
  reg                     s2_tlb_hit_q;
  reg                     s2_tlb_fault_q;
  reg                     s2_tlb_acc_fault_q;
  reg                     s2_tlb_unc_q;
  reg                     s2_tlb_exc_q;
  reg                     s2_tlb_ok_q;
  reg                     s2_is_uncached_q;

  // Replay order, waiting stage (M) and two-entry replay ring
  reg                     rnew_q;            // an older replayed access was replayed again
  (* dont_touch = "true" *) reg hold_q;      // M: the instruction in the ALN registers is waiting
  (* dont_touch = "true" *) reg hold_l1i_q;
  (* dont_touch = "true" *) reg hold_ex_q;
  (* dont_touch = "true" *) reg hold_id_q;
  (* dont_touch = "true" *) reg hold_l1d_q;
  reg                     hold_resp_q;       // M: the response of an FP load waits for the write port
  reg                     s1_port_q;         // replayed FP load that would collide with an FPU write
  reg [1:0]               wq_valid_q;
  // The same value as wq_valid_q, for the hold, busy and accept outputs: their
  // cones reach the enables of the instruction cache
  (* dont_touch = "true" *) reg [1:0] wq_hold_q;
  (* dont_touch = "true" *) reg [1:0] wq_hold_l1i_q;
  wire [1:0]              wq_valid_next;
  reg                     wq_wptr_q;
  reg                     wq_rptr_q;
  reg [PL_W-1:0]          wq_pl_q [0:1];

  // MA2/ALN information registers, shared with the waiting stage
  reg [XLEN-1:0]          al_pc_q;
  reg [4:0]               al_seq_q;
  reg [4:0]               al_rd_q;
  reg                     al_rd_gpr_nz_q;
  reg                     al_writes_fpr_q;
  reg [5:0]               al_cause_q;
  reg [XLEN-1:0]          al_tval_q;
  reg [2:0]               al_sign_byte_idx_q;
  reg [1:0]               al_lsb_lo_q;
  reg [1:0]               al_b0_sel_q;
  reg [1:0]               al_b1_sel_q;
  reg [1:0]               al_h1_sel_q;
  reg [1:0]               al_w1_sel_q;
  reg [1:0]               al_b1_hi_sel_q;
  reg [1:0]               al_h1_hi_sel_q;
  reg                     al_w1_one_q;
  reg                     al_alt_q;          // result comes from amo_rdata_q
  reg [7:0]               hd_op_q;
  reg [7:0]               hd_byte_en_q;
  reg [1:0]               hd_cbo_op_q;
  reg                     hd_amo_hi_q;
  (* max_fanout = 16 *) reg hd_is_word_q;
  reg                     hd_is_uncached_q;
  reg                     hd_is_sc_q;
  reg                     hd_is_alu_amo_q;
  reg                     hd_is_lr_q;
  reg                     hd_is_store_q;
  reg                     hd_is_cbo_q;
  reg                     al_valid_q;        // the access is waiting or aligning
  reg                     al_exc_q;
  reg                     unc_sent_q;

  // ALN/WB registers (BUF): the aligned result or exception, written every cycle
  reg                     buf_valid_q;       /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [XLEN-1:0]          buf_pc_q;          /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [4:0]               buf_seq_q;
  (* max_fanout = 8 *) reg [63:0] buf_raw_data_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  (* dont_touch = "true" *) reg [63:0] buf_raw_data_agu_q;
  reg [4:0]               buf_rd_q;          /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg                     buf_writes_fpr_q;  /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg                     buf_exc_q;
  reg [5:0]               buf_cause_q;
  reg [XLEN-1:0]          buf_tval_q;

  // --------------------------------------------------------------------------
  // AMO / Reservation / CBO / Kill / Age State
  // --------------------------------------------------------------------------
  localparam [1:0] S_AGU_IDLE  = 2'd0;
  localparam [1:0] S_AGU_SC    = 2'd1;
  localparam [1:0] S_AGU_ALU   = 2'd2;
  localparam [1:0] S_AGU_STORE = 2'd3;

  reg [1:0]               agu_state_q;
  (* max_fanout = 16 *) reg agu_idle_q;
  reg                     agu_kill_hold_q;
  reg [2:0]               ma_issue_seq_q;
  (* dont_touch = "true" *) reg [2:0] ma_safe_seq_q;
  (* dont_touch = "true" *) reg [2:0] ma_safe_seq_l1i_q;
  (* dont_touch = "true" *) reg [2:0] ma_safe_seq_ex_q;
  (* dont_touch = "true" *) reg [2:0] ma_safe_seq_id_q;

  reg                     res_valid_q;
  reg [PADDR_WIDTH-1:2]   res_paddr_w_q;
  reg                     lr_snoop_q;
  // Snoop of the previous cycle, compared with the S2 line of an LR
  reg                     snoop_d_valid_q;
  reg [PADDR_WIDTH-1:6]   snoop_d_line_q;
  reg [PADDR_WIDTH-1:2]   store_paddr_w_q;
  reg [XLEN-1:0]          amo_rdata_q;
  reg [XLEN-1:0]          amo_wdata_q;
  reg                     amo_req_sent_q;
  reg                     sc_wait_q;

  // Zicbom active CBO transaction tracking
  reg                     cbo_active_q;
  reg                     cbo_check_q;
  reg                     cbo_req_sent_q;

  // --------------------------------------------------------------------------
  // Payload from EX and from the replay ring
  // --------------------------------------------------------------------------
  wire [PL_W-1:0] ex_pl = {(req_op_i[7:4] == `AMO_SC), req_is_amo_any, req_is_cbo, req_is_serial,
                           req_l1d_elig, req_cbo_op_enc, (req_is_cbo ? 1'b0 : req_is_st_amo),
                           calc_misaligned, req_pc_i, req_seq_i, req_op_i, req_rd_i,
                           req_rd_gpr_nz, calc_vaddr[VADDR_WIDTH-1:2], calc_vaddr[2:0],
                           calc_byte_en, calc_aligned_wdata};
  wire [PL_W-1:0] s1_pl = {s1_is_sc_q, s1_is_amo_any_q, s1_is_cbo_q, s1_is_serial_q,
                           s1_l1d_elig_q, s1_cbo_op_q, s1_is_store_amo_q,
                           s1_misaligned_q, s1_pc_q, s1_seq_q, s1_op_q, s1_rd_q,
                           s1_rd_gpr_nz_q, s1_vaddr_w_q, s1_addr_lsb_q,
                           s1_byte_en_q, s1_wdata_q};
  wire [PL_W-1:0] s2_pl = {s2_is_sc_q, s2_is_amo_any_q, s2_is_cbo_q, s2_is_serial_q,
                           s2_l1d_elig_q, s2_cbo_op_q, s2_is_store_amo_q,
                           s2_misaligned_q, s2_pc_q, s2_seq_q, s2_op_q, s2_rd_q,
                           s2_rd_gpr_nz_q, s2_vaddr_w_q, s2_addr_lsb_q,
                           s2_byte_en_q, s2_wdata_q};
  wire            rp_go = (|wq_valid_q) && !hold_q;
  wire [PL_W-1:0] rp_pl = wq_rptr_q ? wq_pl_q[1] : wq_pl_q[0];

  // A replayed FP load writes the FP register file four cycles after the cycle
  // of rp_go.  If the FPU writes in that cycle, its S1 makes no L1D request and
  // S2 sees an access the L1D did not take, which goes round the ring again
  localparam PL_RD_GPR_NZ_BIT = XLEN + 8 + 3 + (VADDR_WIDTH-2);
  localparam PL_OP_LSB        = XLEN + 8 + 3 + (VADDR_WIDTH-2) + 1 + 5;
  wire            rp_rd_gpr_nz = rp_pl[PL_RD_GPR_NZ_BIT];
  wire [7:0]      rp_op        = rp_pl[PL_OP_LSB +: 8];
  wire            rp_fp_load   = (rp_op[7:4] == `AMO_FP) && !rp_op[3];
  wire            req_fp_load  = (req_op_i[7:4] == `AMO_FP) && !req_op_i[3];

  // --------------------------------------------------------------------------
  // Stage 2 (MA2) resolution: flip-flop inputs only
  // --------------------------------------------------------------------------
  wire s2_void   = s2_void_q || hold_q || (s2_rep_q ? rnew_q : (|wq_valid_q));
  wire s2_act    = s2_valid_q && !s2_void;
  wire s2_exc    = s2_act && (s2_misaligned_q || s2_tlb_exc_q);
  wire s2_replay = s2_act && !s2_misaligned_q &&
                   (!s2_tlb_hit_q || (s2_tlb_ok_q && s2_l1d_elig_q && !s2_acc_q));
  wire s2_block  = s2_act && (s2_misaligned_q || !s2_tlb_ok_q || (s2_l1d_elig_q && !s2_acc_q));

  // --------------------------------------------------------------------------
  // Stage 1 (MA1)
  // --------------------------------------------------------------------------
  wire [3:0] s1_amo_type = s1_op_q[7:4];
  wire s1_is_lr          = (s1_amo_type == `AMO_LR);
  wire s1_is_alu_amo     = (s1_amo_type >= `AMO_SWAP && s1_amo_type <= `AMO_MAXU);
  wire s1_writes_fpr     = (s1_op_q[7:4] == `AMO_FP) && !s1_op_q[3];

  wire s1_void   = hold_q || (s1_rep_q ? rnew_q : (|wq_valid_q));
  wire s1_go     = s1_valid_q && !s1_void && !s2_block;
  wire s1_l1d_go = s1_go && s1_l1d_elig_q && !s1_port_q;

  // Dedicated L1D/DTLB copies of S1/S2 gating
  wire s2_void_l1d   = s2_void_q || hold_l1d_q || (s2_rep_q ? rnew_q : (|wq_valid_q));
  wire s2_act_l1d    = s2_valid_l1d_q && !s2_void_l1d;
  wire s2_block_l1d  = s2_act_l1d && (s2_misaligned_q || !s2_tlb_ok_q || (s2_l1d_elig_q && !s2_acc_q));
  wire s1_void_l1d   = hold_l1d_q || (s1_rep_q ? rnew_q : (|wq_valid_q));
  wire s1_go_l1d     = s1_valid_l1d_q && !s1_void_l1d && !s2_block_l1d;
  wire s1_l1d_go_l1d = s1_go_l1d && s1_l1d_elig_q && !s1_port_q;

  assign dtlb_lookup_valid_o = s1_go_l1d && !s1_misaligned_q;
  assign dtlb_is_store_o     = s1_is_store_amo_q;
  assign dtlb_vaddr_w_o      = s1_vaddr_w_q;

  // Snoop & Reservation Match
  wire snoop_res_hit = snoop_inv_valid_i && (snoop_inv_paddr_w_i[PADDR_WIDTH-1:6] == res_paddr_w_q[PADDR_WIDTH-1:6]);
  wire snoop_s2_hit  = snoop_inv_valid_i && (snoop_inv_paddr_w_i[PADDR_WIDTH-1:6] == s2_paddr_w_q[PADDR_WIDTH-1:6]);
  wire snoop_s2_d_hit = snoop_d_valid_q && (snoop_d_line_q == s2_paddr_w_q[PADDR_WIDTH-1:6]);
  wire sc_match      = res_valid_q && !snoop_res_hit && (res_paddr_w_q == store_paddr_w_q);

  // Zicbom CBO control (the line is that of the waiting instruction)
  wire [PADDR_WIDTH-1:0] cbo_line_paddr = {store_paddr_w_q[PADDR_WIDTH-1:6], 6'b000000};
  wire cbo_line_is_ddr = (cbo_line_paddr >= DDR_BASE) && (cbo_line_paddr < DDR_END);
  wire cbo_noop_done   = cbo_active_q && cbo_check_q && !cbo_line_is_ddr;
  wire cbo_done        = cbo_noop_done || (cbo_active_q && !cbo_check_q && cbo_resp_valid_i);

  assign cbo_req_valid_o = cbo_active_q && !cbo_check_q && !cbo_req_sent_q;
  assign cbo_req_op_o    = hd_cbo_op_q;
  assign cbo_paddr_w_o   = {store_paddr_w_q[PADDR_WIDTH-1:6], 4'b0000};

  // --------------------------------------------------------------------------
  // Waiting stage (M) and kill
  // --------------------------------------------------------------------------
  wire s2_l1d_wait = s2_act && s2_tlb_ok_q && s2_l1d_elig_q && s2_acc_q && !s2_is_alu_amo_q;
  wire s2_hold_ff  = s2_act && (s2_is_uncached_q ||
                                (s2_tlb_ok_q && (s2_is_sc_q || (s2_is_alu_amo_q && s2_acc_q))) ||
                                (s2_is_cbo_q && s2_tlb_hit_q && !s2_tlb_fault_q));
  wire unc_fin      = hold_q && hd_is_uncached_q && uncached_resp_valid_i;
  wire unc_err_now  = unc_fin && uncached_resp_err_i;
  wire sc_fail      = (agu_state_q == S_AGU_SC) && !sc_match;
  // The completion of an AMO's read does not finish it
  wire hold_l1d_fin = hold_q && l1d_done_i && !(hd_is_alu_amo_q && agu_idle_q);
  wire hold_fin     = hold_l1d_fin || unc_fin || sc_fail || cbo_done;
  wire kill_next    = s2_exc || l1d_err_next_i || unc_err_now;
  wire al_go        = al_valid_q && !hold_q;  // the alignment cycle

  // An FP load whose response arrives while the FPU writes two cycles later
  // stays in M.  The response is remembered in hold_resp_q and the value stays
  // in the L1D output register (uncached: amo_rdata_q)
  wire fp_port_busy = al_writes_fpr_q && fpr_slot_i[1];

  // The next value of hold_q for both values of the late l1d_done_i, which only
  // selects between them
  wire hold_fin_other = unc_fin || sc_fail || cbo_done;
  (* keep = "true" *) wire hold_next_done = s2_hold_ff ||
                      (hold_q && ((hd_is_alu_amo_q && agu_idle_q && !hold_fin_other) || fp_port_busy));
  (* keep = "true" *) wire hold_next_wait = s2_hold_ff || s2_l1d_wait ||
                      (hold_q && ((!hold_fin_other && !(hold_resp_q && !fpr_slot_i[1])) ||
                                  (unc_fin && fp_port_busy)));
  wire hold_next = !kill_next && (l1d_done_i ? hold_next_done : hold_next_wait);

  wire wq_push = s2_valid_q && (s2_void || s2_replay);
  assign wq_valid_next[0] = !kill_next && ((wq_push && (wq_wptr_q == 1'b0)) ||
                                           (wq_valid_q[0] && !(rp_go && (wq_rptr_q == 1'b0))));
  assign wq_valid_next[1] = !kill_next && ((wq_push && (wq_wptr_q == 1'b1)) ||
                                           (wq_valid_q[1] && !(rp_go && (wq_rptr_q == 1'b1))));

  // --------------------------------------------------------------------------
  // EX acceptance (flip-flops only)
  // --------------------------------------------------------------------------
  (* dont_touch = "true" *) reg s1_serial_blk_q;  // S1 holds a serial access
  (* dont_touch = "true" *) reg s2_blk_q;         // S2 holds a discarded or serial access
  wire accept_rdy     = !hold_q     && !(|wq_hold_q)     && !agu_kill_hold_q && !s1_serial_blk_q && !s2_blk_q;
  wire accept_rdy_ex  = !hold_ex_q  && !(|wq_hold_q)     && !agu_kill_hold_q && !s1_serial_blk_q && !s2_blk_q;
  wire accept_rdy_l1i = !hold_l1i_q && !(|wq_hold_l1i_q) && !agu_kill_hold_q && !s1_serial_blk_q && !s2_blk_q;
  wire ex_accept_now = req_valid_i && accept_rdy && !kill_next;

  // Combine internal accept and replay terms before the late req_valid_i arrives
  wire rp_is_serial = rp_pl[PL_W-4];   // the serial flag of the replayed access
  (* keep = "true" *) wire accept_rdy_nk   = accept_rdy && !kill_next;
  (* keep = "true" *) wire rp_go_nk        = rp_go && !kill_next;
  (* keep = "true" *) wire s1_serial_rp_nk = rp_go_nk && rp_is_serial;
  (* keep = "true" *) wire s1_serial_ex_ok = !rp_go && accept_rdy_nk && req_is_serial;
  (* keep = "true" *) wire s1_fp_rp_nk     = rp_go_nk && rp_fp_load;
  (* keep = "true" *) wire s1_fp_ex_ok     = !rp_go && accept_rdy_nk && req_fp_load;
  (* keep = "true" *) wire s1_gpr_rp_nk    = rp_go_nk && rp_rd_gpr_nz;
  (* keep = "true" *) wire s1_gpr_ex_ok    = !rp_go && accept_rdy_nk && req_rd_gpr_nz;
  wire s1_valid_next      = rp_go_nk || (req_valid_i && accept_rdy_nk);
  wire s1_serial_blk_next = s1_serial_rp_nk || (req_valid_i && s1_serial_ex_ok);
  wire s1_is_fp_next      = s1_fp_rp_nk  || (req_valid_i && s1_fp_ex_ok);
  wire s1_has_gpr_next    = s1_gpr_rp_nk || (req_valid_i && s1_gpr_ex_ok);

  wire [2:0] ma_issue_seq_inc = ma_issue_seq_q + 3'd1;
  wire [2:0] ma_issue_seq_d;
  genvar sb;
  generate
    for (sb = 0; sb < 3; sb = sb + 1) begin : gen_issue_seq_d
      sukuna_agu_seq_d_lut u_issue_seq_d (
        .trap_flush_i(trap_flush_i),
        .safe_b_i    (ma_safe_seq_q[sb]),
        .req_valid_i (req_valid_i),
        .accept_nk_i (accept_rdy_nk),
        .inc_b_i     (ma_issue_seq_inc[sb]),
        .cur_b_i     (ma_issue_seq_q[sb]),
        .d_o         (ma_issue_seq_d[sb])
      );
    end
  endgenerate

  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      s1_serial_blk_q <= 1'b0;
      s2_blk_q        <= 1'b0;
    end else begin
      s1_serial_blk_q <= s1_serial_blk_next;
      s2_blk_q        <= !kill_next && s1_valid_q && (s1_void || s1_is_serial_q);
    end
  end
  assign ma_accept_rdy_o     = accept_rdy_ex;
  assign ma_accept_rdy_l1i_o = accept_rdy_l1i;
  assign ma_hold_o           = hold_ex_q  || (|wq_hold_q);
  assign ma_hold_l1i_o       = hold_l1i_q || (|wq_hold_l1i_q);
  // An access still aligning has not advanced ma_safe_seq yet; BUF is seen
  // through resp_valid_o
  assign busy_o              = s1_valid_ex_q  || s2_valid_ex_q  || al_valid_q || (|wq_hold_q)     || agu_kill_hold_q;
  assign busy_l1i_o          = s1_valid_l1i_q || s2_valid_l1i_q || al_valid_q || (|wq_hold_l1i_q) || agu_kill_hold_q;

  // --------------------------------------------------------------------------
  // L1D Request Driving (S1 issues without a DTLB gate)
  // --------------------------------------------------------------------------
  wire non_s1 = (agu_state_q == S_AGU_SC) || (agu_state_q == S_AGU_STORE);
  assign l1d_req_valid_o   = s1_l1d_go_l1d || ((agu_state_q == S_AGU_SC) && sc_match && !sc_wait_q) ||
                             ((agu_state_q == S_AGU_STORE) && !amo_req_sent_q);
  assign l1d_req_write_o   = non_s1 || (!s1_is_alu_amo && !s1_is_sc_q && s1_op_q[3]);
  assign l1d_req_op_o      = non_s1 ? hd_op_q[7:4] : s1_valid_l1d_q ? s1_op_q[7:4] : 4'd0;
  assign l1d_paddr_w_o     = non_s1 ? store_paddr_w_q : dtlb_paddr_w_i;
  assign l1d_req_byte_en_o = non_s1 ? hd_byte_en_q : s1_byte_en_q;
  assign l1d_wdata_o       = non_s1 ? amo_wdata_q : s1_wdata_q;
  assign l1d_cancel_req_o  = s2_act_l1d && s2_acc_q && !s2_tlb_ok_q;

  // Dedicated Uncached Request Driving (from the waiting stage, once)
  assign uncached_req_valid_o   = hold_q && hd_is_uncached_q && !unc_sent_q;
  assign uncached_req_write_o   = hd_op_q[3] && !hd_is_alu_amo_q;
  assign uncached_req_op_o      = hd_op_q[3:0];
  assign uncached_req_byte_en_o = hd_byte_en_q;
  assign uncached_req_paddr_w_o = store_paddr_w_q;
  assign uncached_req_wdata_o   = amo_wdata_q;

  // --------------------------------------------------------------------------
  // Alignment controls: computed from S2, applied in ALN
  // --------------------------------------------------------------------------
  // SC results and AMO old values are already formatted: pass all 64 bits
  wire        s2_full    = s2_is_sc_q || s2_is_alu_amo_q;
  wire [1:0]  s2_aln_sz  = s2_full ? 2'b11 : s2_op_q[1:0];
  wire [2:0]  s2_aln_lsb = s2_full ? 3'd0  : s2_addr_lsb_q;

  wire [2:0] s2_sign_byte_idx = (s2_aln_sz == 2'b00) ? s2_aln_lsb :
                                (s2_aln_sz == 2'b01) ? (s2_aln_lsb + 3'd1) :
                                                       (s2_aln_lsb + 3'd3);

  wire       s2_is_flw     = (s2_op_q[7:4] == `AMO_FP) && !s2_op_q[3] && (s2_op_q[2:0] == 3'b010);
  wire       s2_b1_keep    = (s2_aln_sz != 2'b00);
  wire       s2_b1_sign    = (s2_aln_sz == 2'b00) && !s2_op_q[2];
  wire       s2_h1_keep    = s2_aln_sz[1];
  wire       s2_h1_sign    = !s2_aln_sz[1] && !s2_op_q[2];
  wire       s2_w1_keep    = (s2_aln_sz == 2'b11);
  wire       s2_w1_sign    = (s2_aln_sz != 2'b11) && !s2_op_q[2] && !s2_is_flw;
  wire       s2_w1_one     = s2_is_flw && !s2_is_sc_q;

  wire [1:0] s2_b0_sel     = !s2_aln_lsb[2] ? 2'b01 : 2'b10;
  wire [1:0] s2_b1_sel     = (s2_b1_keep && !s2_aln_lsb[2]) ? 2'b01 :
                             s2_b1_sign                     ? 2'b10 : 2'b00;
  wire [1:0] s2_h1_sel     = (s2_h1_keep && !s2_aln_lsb[2]) ? 2'b01 :
                             s2_h1_sign                     ? 2'b10 : 2'b00;
  wire [1:0] s2_w1_sel     = (s2_w1_keep && !s2_aln_lsb[2]) ? 2'b01 :
                             s2_w1_sign                     ? 2'b10 : 2'b00;
  wire [1:0] s2_b1_hi_sel  = (s2_b1_keep && s2_aln_lsb[2])  ? s2_aln_lsb[1:0] : 2'd3;
  wire [1:0] s2_h1_hi_sel  = (s2_h1_keep && s2_aln_lsb[2])  ? s2_aln_lsb[1:0] : 2'd3;

  // --------------------------------------------------------------------------
  // ALN: Alignment & Sign Extension
  // --------------------------------------------------------------------------
  wire [63:0] al_raw = al_alt_q ? amo_rdata_q : l1d_rdata_i;

  reg al_sign_bit_r;
  always @(*) begin
    case (al_sign_byte_idx_q)
      3'd0: al_sign_bit_r = al_raw[7];
      3'd1: al_sign_bit_r = al_raw[15];
      3'd2: al_sign_bit_r = al_raw[23];
      3'd3: al_sign_bit_r = al_raw[31];
      3'd4: al_sign_bit_r = al_raw[39];
      3'd5: al_sign_bit_r = al_raw[47];
      3'd6: al_sign_bit_r = al_raw[55];
      3'd7: al_sign_bit_r = al_raw[63];
    endcase
  end
  (* max_fanout = 16 *) wire al_sign_bit = al_sign_bit_r;

  wire [7:0] al_align_b0_lo =
    (al_lsb_lo_q == 2'd0) ? al_raw[7:0]   :
    (al_lsb_lo_q == 2'd1) ? al_raw[15:8]  :
    (al_lsb_lo_q == 2'd2) ? al_raw[23:16] : al_raw[31:24];
  wire [7:0] al_align_b0_hi =
    (al_lsb_lo_q == 2'd0) ? al_raw[39:32] :
    (al_lsb_lo_q == 2'd1) ? al_raw[47:40] :
    (al_lsb_lo_q == 2'd2) ? al_raw[55:48] : al_raw[63:56];
  wire [7:0] al_align_b1_lo =
    (al_lsb_lo_q == 2'd0) ? al_raw[15:8]  :
    (al_lsb_lo_q == 2'd1) ? al_raw[23:16] :
    (al_lsb_lo_q == 2'd2) ? al_raw[31:24] : al_raw[39:32];
  wire [7:0] al_align_b2_lo =
    (al_lsb_lo_q == 2'd0) ? al_raw[23:16] :
    (al_lsb_lo_q == 2'd1) ? al_raw[31:24] :
    (al_lsb_lo_q == 2'd2) ? al_raw[39:32] : al_raw[47:40];
  wire [7:0] al_align_b3_lo =
    (al_lsb_lo_q == 2'd0) ? al_raw[31:24] :
    (al_lsb_lo_q == 2'd1) ? al_raw[39:32] :
    (al_lsb_lo_q == 2'd2) ? al_raw[47:40] : al_raw[55:48];
  wire [7:0] al_align_b4_lo =
    (al_lsb_lo_q == 2'd0) ? al_raw[39:32] :
    (al_lsb_lo_q == 2'd1) ? al_raw[47:40] :
    (al_lsb_lo_q == 2'd2) ? al_raw[55:48] : al_raw[63:56];
  wire [7:0] al_align_b5_lo =
    (al_lsb_lo_q == 2'd0) ? al_raw[47:40] :
    (al_lsb_lo_q == 2'd1) ? al_raw[55:48] :
    (al_lsb_lo_q == 2'd2) ? al_raw[63:56] : 8'd0;
  wire [7:0] al_align_b6_lo =
    (al_lsb_lo_q == 2'd0) ? al_raw[55:48] :
    (al_lsb_lo_q == 2'd1) ? al_raw[63:56] : 8'd0;
  wire [7:0] al_align_b7_lo =
    (al_lsb_lo_q == 2'd0) ? al_raw[63:56] : 8'd0;

  // Bytes not taken from al_raw: ones above an FLW result, zero otherwise
  wire [63:0] al_const_fill = {{32{al_w1_one_q}}, 32'd0};

  wire [7:0] al_align_b1_hi =
    (al_b1_hi_sel_q == 2'd0) ? al_raw[47:40] :
    (al_b1_hi_sel_q == 2'd1) ? al_raw[55:48] :
    (al_b1_hi_sel_q == 2'd2) ? al_raw[63:56] :
                               al_const_fill[15:8];
  wire [7:0] al_align_b2_hi =
    (al_h1_hi_sel_q == 2'd0) ? al_raw[55:48] :
    (al_h1_hi_sel_q == 2'd1) ? al_raw[63:56] :
                               al_const_fill[23:16];
  wire [7:0] al_align_b3_hi =
    (al_h1_hi_sel_q == 2'd0) ? al_raw[63:56] :
                               al_const_fill[31:24];

  wire [63:0] aln_data;
  assign aln_data[7:0]   = (al_b0_sel_q == 2'b01) ? al_align_b0_lo :
                          (al_b0_sel_q == 2'b10) ? al_align_b0_hi :
                                                   al_const_fill[7:0];
  assign aln_data[15:8]  = (al_b1_sel_q == 2'b01) ? al_align_b1_lo :
                          (al_b1_sel_q == 2'b10) ? {8{al_sign_bit}} :
                                                   al_align_b1_hi;
  assign aln_data[23:16] = (al_h1_sel_q == 2'b01) ? al_align_b2_lo :
                          (al_h1_sel_q == 2'b10) ? {8{al_sign_bit}} :
                                                   al_align_b2_hi;
  assign aln_data[31:24] = (al_h1_sel_q == 2'b01) ? al_align_b3_lo :
                          (al_h1_sel_q == 2'b10) ? {8{al_sign_bit}} :
                                                   al_align_b3_hi;
  assign aln_data[39:32] = (al_w1_sel_q == 2'b01) ? al_align_b4_lo :
                          (al_w1_sel_q == 2'b10) ? {8{al_sign_bit}} :
                                                   al_const_fill[39:32];
  assign aln_data[47:40] = (al_w1_sel_q == 2'b01) ? al_align_b5_lo :
                          (al_w1_sel_q == 2'b10) ? {8{al_sign_bit}} :
                                                   al_const_fill[47:40];
  assign aln_data[55:48] = (al_w1_sel_q == 2'b01) ? al_align_b6_lo :
                          (al_w1_sel_q == 2'b10) ? {8{al_sign_bit}} :
                                                   al_const_fill[55:48];
  assign aln_data[63:56] = (al_w1_sel_q == 2'b01) ? al_align_b7_lo :
                          (al_w1_sel_q == 2'b10) ? {8{al_sign_bit}} :
                                                   al_const_fill[63:56];

  // --------------------------------------------------------------------------
  // AMO ALU
  // --------------------------------------------------------------------------
  wire [31:0] l1d_amo_word      = hd_amo_hi_q ? l1d_rdata_i[63:32] : l1d_rdata_i[31:0];
  wire [XLEN-1:0] amo_cap_fmt   = hd_is_word_q ? {{32{l1d_amo_word[31]}}, l1d_amo_word} : l1d_rdata_i;

  wire [XLEN-1:0] amo_src1 = amo_rdata_q;
  wire [XLEN-1:0] amo_src2 = amo_wdata_q;
  wire [63:0] amo_sum = amo_src1 + amo_src2;

  wire signed [63:0] cmp_s1 = $signed(amo_src1);
  wire signed [63:0] cmp_s2 = hd_is_word_q ? $signed({{32{amo_src2[31]}}, amo_src2[31:0]}) : $signed(amo_src2);
  wire [63:0]        cmp_u1 = hd_is_word_q ? {32'd0, amo_src1[31:0]} : amo_src1;
  wire [63:0]        cmp_u2 = hd_is_word_q ? {32'd0, amo_src2[31:0]} : amo_src2;
  wire cmp_gt_s = (cmp_s1 > cmp_s2);
  wire cmp_gt_u = (cmp_u1 > cmp_u2);

  wire amo_is_minmax = (hd_op_q[7:4] == `AMO_MAX)  || (hd_op_q[7:4] == `AMO_MIN) ||
                       (hd_op_q[7:4] == `AMO_MAXU) || (hd_op_q[7:4] == `AMO_MINU);
  (* max_fanout = 16 *) wire amo_pick_src1 =
    (hd_op_q[7:4] == `AMO_MAX)  ?  cmp_gt_s :
    (hd_op_q[7:4] == `AMO_MIN)  ? !cmp_gt_s :
    (hd_op_q[7:4] == `AMO_MAXU) ?  cmp_gt_u : !cmp_gt_u;

  reg [XLEN-1:0] calc_amo_non_mm;
  always @(*) begin
    case (hd_op_q[7:4])
      `AMO_SWAP: calc_amo_non_mm = amo_src2;
      `AMO_ADD:  calc_amo_non_mm = amo_sum;
      `AMO_AND:  calc_amo_non_mm = amo_src1 & amo_src2;
      `AMO_OR:   calc_amo_non_mm = amo_src1 | amo_src2;
      `AMO_XOR:  calc_amo_non_mm = amo_src1 ^ amo_src2;
      default:   calc_amo_non_mm = amo_src2;
    endcase
  end

  wire [XLEN-1:0] calc_amo_result   = amo_is_minmax ? (amo_pick_src1 ? amo_src1 : amo_src2) : calc_amo_non_mm;
  wire [XLEN-1:0] amo_wdata_aligned = hd_is_word_q ? {2{calc_amo_result[31:0]}} : calc_amo_result;

  // --------------------------------------------------------------------------
  // Response Signals to WB
  // --------------------------------------------------------------------------
  assign resp_valid_o      = buf_valid_q;
  assign resp_writes_fpr_o = buf_writes_fpr_q;
  assign resp_pc_o         = buf_pc_q;
  assign resp_seq_o        = buf_seq_q;
  assign resp_seq_next_o   = al_seq_q;
  assign resp_rd_o         = buf_rd_q;
  assign resp_rdata_o      = buf_raw_data_q;
  assign resp_rdata_agu_o  = buf_raw_data_agu_q;
  assign resp_exc_o        = buf_exc_q;
  assign resp_cause_o      = buf_cause_q;
  assign resp_tval_o       = buf_tval_q;

  wire [5:0] s2_exc_cause =
    s2_tlb_exc_q ? ((s2_tlb_acc_fault_q || (!s2_tlb_fault_q && s2_tlb_unc_q && s2_is_amo_any_q))
                     ? ((s2_is_store_amo_q || s2_is_cbo_q) ? `EXC_STORE_ACCESS_FAULT : `EXC_LOAD_ACCESS_FAULT)
                     : ((s2_is_store_amo_q || s2_is_cbo_q) ? `EXC_STORE_PAGE_FAULT   : `EXC_LOAD_PAGE_FAULT))
                 : (s2_is_store_amo_q ? `EXC_STORE_ACCESS_FAULT : `EXC_LOAD_ACCESS_FAULT);
  wire [5:0] s2_wb_cause =
    s2_misaligned_q ? (s2_is_store_amo_q ? `EXC_STORE_ADDR_MISALIGNED : `EXC_LOAD_ADDR_MISALIGNED)
                    : s2_exc_cause;

  // --------------------------------------------------------------------------
  // Status Outputs to ID and EX
  // --------------------------------------------------------------------------
  wire al_go_id = al_valid_q && !hold_id_q;
  wire al_go_ex = al_valid_q && !hold_ex_q;

  assign s1_valid_o         = s1_valid_q;
  assign s1_rd_o            = s1_rd_q;
  assign s1_is_fp_o         = s1_is_fp_id_q;
  assign s1_has_gpr_rd_o    = s1_has_gpr_id_q;
  assign s1_is_fp_ex_o      = s1_is_fp_ex_q;
  assign s1_has_gpr_rd_ex_o = s1_has_gpr_ex_q;
  assign s1_is_fp_fp_o      = s1_is_fp_fp_q;

  assign s2_valid_o         = s2_valid_q;
  assign s2_rd_o            = s2_rd_q;
  assign s2_is_fp_o         = s2_is_fp_id_q;
  assign s2_has_gpr_rd_o    = s2_has_gpr_id_q;
  assign s2_is_fp_ex_o      = s2_is_fp_ex_q;
  assign s2_has_gpr_rd_ex_o = s2_has_gpr_ex_q;

  assign al_valid_o         = al_go_id;
  assign al_rd_o            = al_rd_q;
  assign al_is_fp_o         = al_go_id && al_writes_fpr_q;
  assign al_has_gpr_rd_o    = al_go_id && al_rd_gpr_nz_q;
  assign al_is_fp_ex_o      = al_go_ex && al_writes_fpr_q;
  assign al_has_gpr_rd_ex_o = al_go_ex && al_rd_gpr_nz_q;

  assign ma_issue_seq_o     = ma_issue_seq_q;
  assign ma_safe_seq_o      = ma_safe_seq_q;
  assign ma_safe_seq_l1i_o  = ma_safe_seq_l1i_q;
  assign ma_safe_seq_ex_o   = ma_safe_seq_ex_q;
  assign ma_safe_seq_id_o   = ma_safe_seq_id_q;
  assign al_safe_o          = al_go && !al_exc_q;

  // Reservation update terms
  wire res_keep = res_valid_q && !snoop_res_hit;
  wire lr_at_al = al_go && !al_exc_q && hd_is_lr_q;
  wire st_at_al = al_go && !al_exc_q && (hd_is_store_q || hd_is_alu_amo_q);

  wire amo_wdata_en = !hold_q || (agu_state_q == S_AGU_ALU);
  // Uncached data is taken in the response cycle only: the response may wait in M
  wire amo_rdata_en = hold_q && (hd_is_uncached_q ? uncached_resp_valid_i :
                                 ((agu_state_q == S_AGU_SC) || agu_idle_q));

`ifndef SYNTHESIS
  // Younger accesses dropped by a kill (for conservation monitoring)
  wire [2:0] killed_younger_cnt =
    kill_next ? ({2'd0, s1_valid_q} + {2'd0, s2_valid_q && !s2_exc} +
                 {2'd0, wq_valid_q[0]} + {2'd0, wq_valid_q[1]}) : 3'd0;
`endif

  // --------------------------------------------------------------------------
  // Sequential Pipeline State Update
  // --------------------------------------------------------------------------
  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      s1_valid_q          <= 1'b0;
      s1_valid_l1i_q      <= 1'b0;
      s1_valid_ex_q       <= 1'b0;
      s1_valid_l1d_q      <= 1'b0;
      s1_is_fp_id_q       <= 1'b0;
      s1_is_fp_ex_q       <= 1'b0;
      s1_is_fp_fp_q       <= 1'b0;
      s1_has_gpr_id_q     <= 1'b0;
      s1_has_gpr_ex_q     <= 1'b0;
      s1_rep_q            <= 1'b0;
      {s1_is_sc_q, s1_is_amo_any_q, s1_is_cbo_q, s1_is_serial_q,
       s1_l1d_elig_q, s1_cbo_op_q, s1_is_store_amo_q,
       s1_misaligned_q, s1_pc_q, s1_seq_q, s1_op_q, s1_rd_q,
       s1_rd_gpr_nz_q, s1_vaddr_w_q, s1_addr_lsb_q,
       s1_byte_en_q, s1_wdata_q} <= {PL_W{1'b0}};

      s2_valid_q          <= 1'b0;
      s2_valid_l1i_q      <= 1'b0;
      s2_valid_ex_q       <= 1'b0;
      s2_valid_l1d_q      <= 1'b0;
      s2_is_fp_id_q       <= 1'b0;
      s2_is_fp_ex_q       <= 1'b0;
      s2_has_gpr_id_q     <= 1'b0;
      s2_has_gpr_ex_q     <= 1'b0;
      s1_port_q           <= 1'b0;
      s2_rep_q            <= 1'b0;
      s2_void_q           <= 1'b0;
      s2_acc_q            <= 1'b0;
      {s2_is_sc_q, s2_is_amo_any_q, s2_is_cbo_q, s2_is_serial_q,
       s2_l1d_elig_q, s2_cbo_op_q, s2_is_store_amo_q,
       s2_misaligned_q, s2_pc_q, s2_seq_q, s2_op_q, s2_rd_q,
       s2_rd_gpr_nz_q, s2_vaddr_w_q, s2_addr_lsb_q,
       s2_byte_en_q, s2_wdata_q} <= {PL_W{1'b0}};
      s2_is_lr_q          <= 1'b0;
      s2_is_alu_amo_q     <= 1'b0;
      s2_writes_fpr_q     <= 1'b0;
      s2_paddr_w_q        <= {(PADDR_WIDTH-2){1'b0}};
      s2_tlb_hit_q        <= 1'b0;
      s2_tlb_fault_q      <= 1'b0;
      s2_tlb_acc_fault_q  <= 1'b0;
      s2_tlb_unc_q        <= 1'b0;
      s2_tlb_exc_q        <= 1'b0;
      s2_tlb_ok_q         <= 1'b0;
      s2_is_uncached_q    <= 1'b0;

      rnew_q              <= 1'b0;
      hold_q              <= 1'b0;
      hold_l1i_q          <= 1'b0;
      hold_ex_q           <= 1'b0;
      hold_id_q           <= 1'b0;
      hold_l1d_q          <= 1'b0;
      hold_resp_q         <= 1'b0;
      wq_valid_q          <= 2'b00;
      wq_hold_q           <= 2'b00;
      wq_hold_l1i_q       <= 2'b00;
      wq_wptr_q           <= 1'b0;
      wq_rptr_q           <= 1'b0;
      wq_pl_q[0]          <= {PL_W{1'b0}};
      wq_pl_q[1]          <= {PL_W{1'b0}};

      al_pc_q             <= {XLEN{1'b0}};
      al_seq_q            <= 5'd0;
      al_rd_q             <= 5'd0;
      al_rd_gpr_nz_q      <= 1'b0;
      al_writes_fpr_q     <= 1'b0;
      al_cause_q          <= 6'd0;
      al_tval_q           <= {XLEN{1'b0}};
      al_sign_byte_idx_q  <= 3'd0;
      al_lsb_lo_q         <= 2'd0;
      al_b0_sel_q         <= 2'd0;
      al_b1_sel_q         <= 2'd0;
      al_h1_sel_q         <= 2'd0;
      al_w1_sel_q         <= 2'd0;
      al_b1_hi_sel_q      <= 2'd0;
      al_h1_hi_sel_q      <= 2'd0;
      al_w1_one_q         <= 1'b0;
      al_alt_q            <= 1'b0;
      hd_op_q             <= 8'd0;
      hd_byte_en_q        <= 8'd0;
      hd_cbo_op_q         <= `CBO_NONE;
      hd_amo_hi_q         <= 1'b0;
      hd_is_word_q        <= 1'b0;
      hd_is_uncached_q    <= 1'b0;
      hd_is_sc_q          <= 1'b0;
      hd_is_alu_amo_q     <= 1'b0;
      hd_is_lr_q          <= 1'b0;
      hd_is_store_q       <= 1'b0;
      hd_is_cbo_q         <= 1'b0;
      al_valid_q          <= 1'b0;
      al_exc_q            <= 1'b0;
      buf_valid_q         <= 1'b0;
      buf_pc_q            <= {XLEN{1'b0}};
      buf_seq_q           <= 5'd0;
      buf_raw_data_q      <= {XLEN{1'b0}};
      buf_raw_data_agu_q  <= {XLEN{1'b0}};
      buf_rd_q            <= 5'd0;
      buf_writes_fpr_q    <= 1'b0;
      buf_exc_q           <= 1'b0;
      buf_cause_q         <= 6'd0;
      buf_tval_q          <= {XLEN{1'b0}};
      unc_sent_q          <= 1'b0;

      agu_state_q         <= S_AGU_IDLE;
      agu_idle_q          <= 1'b1;
      agu_kill_hold_q     <= 1'b0;
      ma_issue_seq_q      <= 3'd0;
      ma_safe_seq_q       <= 3'd0;
      ma_safe_seq_l1i_q   <= 3'd0;
      ma_safe_seq_ex_q    <= 3'd0;
      ma_safe_seq_id_q    <= 3'd0;

      res_valid_q         <= 1'b0;
      res_paddr_w_q       <= {(PADDR_WIDTH-2){1'b0}};
      lr_snoop_q          <= 1'b0;
      snoop_d_valid_q     <= 1'b0;
      snoop_d_line_q      <= {(PADDR_WIDTH-6){1'b0}};
      store_paddr_w_q     <= {(PADDR_WIDTH-2){1'b0}};
      amo_rdata_q         <= {XLEN{1'b0}};
      amo_wdata_q         <= {XLEN{1'b0}};
      amo_req_sent_q      <= 1'b0;
      sc_wait_q           <= 1'b0;
      cbo_active_q        <= 1'b0;
      cbo_check_q         <= 1'b0;
      cbo_req_sent_q      <= 1'b0;
    end else begin
      // Kill hold: set on a kill, released when WB trap_flush_i completes
      if (kill_next) begin
        agu_kill_hold_q <= 1'b1;
      end else if (trap_flush_i) begin
        agu_kill_hold_q <= 1'b0;
      end

      // 3-bit Age Sequence Counters
      ma_issue_seq_q <= ma_issue_seq_d;
      if (al_go && !al_exc_q) begin
        ma_safe_seq_q     <= ma_safe_seq_q + 3'd1;
        ma_safe_seq_l1i_q <= ma_safe_seq_q + 3'd1;
        ma_safe_seq_ex_q  <= ma_safe_seq_q + 3'd1;
        ma_safe_seq_id_q  <= ma_safe_seq_q + 3'd1;
      end

      // S1: from the replay ring or from EX
      {s1_is_sc_q, s1_is_amo_any_q, s1_is_cbo_q, s1_is_serial_q,
       s1_l1d_elig_q, s1_cbo_op_q, s1_is_store_amo_q,
       s1_misaligned_q, s1_pc_q, s1_seq_q, s1_op_q, s1_rd_q,
       s1_rd_gpr_nz_q, s1_vaddr_w_q, s1_addr_lsb_q,
       s1_byte_en_q, s1_wdata_q} <= rp_go ? rp_pl : ex_pl;
      s1_valid_q      <= s1_valid_next;
      s1_valid_l1i_q  <= s1_valid_next;
      s1_valid_ex_q   <= s1_valid_next;
      s1_valid_l1d_q  <= s1_valid_next;
      s1_is_fp_id_q   <= s1_is_fp_next;
      s1_is_fp_ex_q   <= s1_is_fp_next;
      s1_is_fp_fp_q   <= s1_is_fp_next;
      s1_has_gpr_id_q <= s1_has_gpr_next;
      s1_has_gpr_ex_q <= s1_has_gpr_next;
      s1_rep_q        <= rp_go && !kill_next;
      s1_port_q       <= rp_go && !kill_next && rp_fp_load && fpr_slot_i[3];

      // S2
      {s2_is_sc_q, s2_is_amo_any_q, s2_is_cbo_q, s2_is_serial_q,
       s2_l1d_elig_q, s2_cbo_op_q, s2_is_store_amo_q,
       s2_misaligned_q, s2_pc_q, s2_seq_q, s2_op_q, s2_rd_q,
       s2_rd_gpr_nz_q, s2_vaddr_w_q, s2_addr_lsb_q,
       s2_byte_en_q, s2_wdata_q} <= s1_pl;
      s2_valid_q         <= !kill_next && s1_valid_q;
      s2_valid_l1i_q     <= !kill_next && s1_valid_q;
      s2_valid_ex_q      <= !kill_next && s1_valid_q;
      s2_valid_l1d_q     <= !kill_next && s1_valid_q;
      s2_is_fp_id_q      <= !kill_next && s1_is_fp_ex_q;
      s2_is_fp_ex_q      <= !kill_next && s1_is_fp_ex_q;
      s2_has_gpr_id_q    <= !kill_next && s1_has_gpr_ex_q;
      s2_has_gpr_ex_q    <= !kill_next && s1_has_gpr_ex_q;
      s2_rep_q           <= s1_rep_q;
      s2_void_q          <= s1_valid_q && s1_void;
      s2_acc_q           <= s1_l1d_go && l1d_req_ready_i;
      s2_is_lr_q         <= s1_is_lr;
      s2_is_alu_amo_q    <= s1_is_alu_amo;
      s2_writes_fpr_q    <= s1_writes_fpr;
      s2_paddr_w_q       <= dtlb_paddr_w_i;
      s2_tlb_hit_q       <= dtlb_hit_i;
      s2_tlb_fault_q     <= dtlb_fault_i;
      s2_tlb_acc_fault_q <= dtlb_acc_fault_i;
      s2_tlb_unc_q       <= dtlb_is_uncached_i;
      s2_tlb_exc_q       <= dtlb_hit_i && (dtlb_fault_i || (dtlb_is_uncached_i && s1_is_amo_any_q));
      s2_tlb_ok_q        <= dtlb_hit_i && !dtlb_fault_i && !dtlb_is_uncached_i;
      s2_is_uncached_q   <= dtlb_hit_i && !dtlb_fault_i && dtlb_is_uncached_i && !s1_is_amo_any_q && !s1_is_cbo_q;

      // Replay order and ring
      rnew_q        <= !kill_next && s2_rep_q && s2_replay;
      wq_valid_q    <= wq_valid_next;
      wq_hold_q     <= wq_valid_next;
      wq_hold_l1i_q <= wq_valid_next;
      if (!wq_valid_q[0]) begin
        wq_pl_q[0] <= s2_pl;
      end
      if (!wq_valid_q[1]) begin
        wq_pl_q[1] <= s2_pl;
      end
      wq_wptr_q <= kill_next ? 1'b0 : (wq_wptr_q ^ wq_push);
      wq_rptr_q <= kill_next ? 1'b0 : (wq_rptr_q ^ rp_go);

      // Waiting stage
      hold_q      <= hold_next;
      hold_l1i_q  <= hold_next;
      hold_ex_q   <= hold_next;
      hold_id_q   <= hold_next;
      hold_l1d_q  <= hold_next;
      hold_resp_q <= !kill_next && hold_q && fp_port_busy && (hold_resp_q || l1d_done_i || unc_fin);

      // MA2/ALN information
      if (!hold_q) begin
        al_pc_q            <= s2_pc_q;
        al_seq_q           <= s2_seq_q;
        al_rd_q            <= s2_is_cbo_q ? 5'd0 : s2_rd_q;
        al_rd_gpr_nz_q     <= s2_rd_gpr_nz_q;
        al_writes_fpr_q    <= s2_writes_fpr_q;
        al_cause_q         <= s2_wb_cause;
        al_tval_q          <= {s2_vaddr_w_q, s2_addr_lsb_q[1:0]};
        al_sign_byte_idx_q <= s2_sign_byte_idx;
        al_lsb_lo_q        <= s2_aln_lsb[1:0];
        al_b0_sel_q        <= s2_b0_sel;
        al_b1_sel_q        <= s2_b1_sel;
        al_h1_sel_q        <= s2_h1_sel;
        al_w1_sel_q        <= s2_w1_sel;
        al_b1_hi_sel_q     <= s2_b1_hi_sel;
        al_h1_hi_sel_q     <= s2_h1_hi_sel;
        al_w1_one_q        <= s2_w1_one;
        al_alt_q           <= s2_is_sc_q || s2_is_alu_amo_q || (s2_tlb_hit_q && s2_tlb_unc_q);
        hd_op_q            <= s2_op_q;
        hd_byte_en_q       <= s2_byte_en_q;
        hd_cbo_op_q        <= s2_cbo_op_q;
        hd_amo_hi_q        <= s2_addr_lsb_q[2];
        hd_is_word_q       <= (s2_op_q[1:0] == 2'b10);
        hd_is_uncached_q   <= s2_is_uncached_q;
        hd_is_sc_q         <= s2_is_sc_q;
        hd_is_alu_amo_q    <= s2_is_alu_amo_q;
        hd_is_lr_q         <= s2_is_lr_q;
        hd_is_store_q      <= s2_op_q[3] && !s2_is_alu_amo_q && !s2_is_sc_q && !s2_is_cbo_q;
        hd_is_cbo_q        <= s2_is_cbo_q;
        store_paddr_w_q    <= s2_paddr_w_q;
      end
      if (amo_wdata_en) begin
        amo_wdata_q <= hold_q ? amo_wdata_aligned : s2_wdata_q;
      end
      if (amo_rdata_en) begin
        amo_rdata_q <= hd_is_uncached_q ? uncached_resp_rdata_i :
                       (agu_state_q == S_AGU_SC) ? {{(XLEN-1){1'b0}}, !sc_match} : amo_cap_fmt;
      end

      // The access of the ALN registers: waiting or aligning next cycle. The
      // one that caused a kill is kept and reports the exception
      al_valid_q <= hold_q || (s2_act && !s2_replay);
      al_exc_q   <= kill_next;

      // ALN/WB: nothing behind holds it
      buf_valid_q      <= al_go;
      buf_exc_q        <= al_exc_q;
      buf_writes_fpr_q <= al_go && !al_exc_q && al_writes_fpr_q;
      buf_raw_data_q     <= aln_data;
      buf_raw_data_agu_q <= aln_data;
      buf_pc_q           <= al_pc_q;
      buf_seq_q        <= al_seq_q;
      buf_rd_q         <= al_rd_q;
      buf_cause_q      <= al_cause_q;
      buf_tval_q       <= al_tval_q;

      // Kept while the access stays, also after its response if M holds it
      // for the FP write port, so the request is not sent again
      unc_sent_q <= hold_q && hold_next &&
                    (unc_sent_q || (uncached_req_valid_o && uncached_req_ready_i));

      // Zicbom CBO handshake
      if (s2_act && s2_is_cbo_q && s2_tlb_hit_q && !s2_tlb_fault_q) begin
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

      // Reservation
      // An LR in S2 sees the snoop of its S1 cycle (delayed) and of this cycle;
      // afterwards res_paddr_w_q holds its line
      snoop_d_valid_q <= snoop_inv_valid_i;
      snoop_d_line_q  <= snoop_inv_paddr_w_i[PADDR_WIDTH-1:6];
      lr_snoop_q <= s1_valid_q ? 1'b0 :
                    (lr_snoop_q || (s2_valid_q ? (snoop_s2_hit || snoop_s2_d_hit) : snoop_res_hit));
      if (s2_act && s2_is_lr_q) begin
        res_paddr_w_q <= s2_paddr_w_q;
      end
      if (agu_state_q == S_AGU_SC) begin
        res_valid_q <= (sc_match && (sc_wait_q || !l1d_req_ready_i)) ? res_keep : 1'b0;
      end else if (s2_act && s2_is_lr_q) begin
        res_valid_q <= 1'b0;
      end else if (lr_at_al) begin
        res_valid_q <= !(lr_snoop_q || snoop_res_hit);
      end else if (st_at_al) begin
        res_valid_q <= 1'b0;
      end else begin
        res_valid_q <= res_keep;
      end

      // AMO / SC FSM
      case (agu_state_q)
        S_AGU_IDLE: begin
          if (s2_act && s2_is_sc_q && s2_tlb_ok_q) begin
            agu_state_q <= S_AGU_SC;
            agu_idle_q  <= 1'b0;
            sc_wait_q   <= 1'b1;
          end else if (hold_q && hd_is_alu_amo_q && l1d_resp_valid_i && !l1d_resp_err_i) begin
            agu_state_q <= S_AGU_ALU;
            agu_idle_q  <= 1'b0;
          end
        end

        S_AGU_SC: begin
          if (!sc_match) begin
            sc_wait_q   <= 1'b0;
            agu_state_q <= S_AGU_IDLE;
            agu_idle_q  <= 1'b1;
          end else if (sc_wait_q) begin
            sc_wait_q <= 1'b0;
          end else if (l1d_req_ready_i) begin
            amo_req_sent_q <= 1'b1;
            agu_state_q    <= S_AGU_STORE;
            agu_idle_q     <= 1'b0;
          end
        end

        S_AGU_ALU: begin
          amo_req_sent_q <= 1'b0;
          agu_state_q    <= S_AGU_STORE;
          agu_idle_q     <= 1'b0;
        end

        S_AGU_STORE: begin
          if (l1d_done_i) begin
            amo_req_sent_q <= 1'b0;
            agu_state_q    <= S_AGU_IDLE;
            agu_idle_q     <= 1'b1;
          end else if (!amo_req_sent_q && l1d_req_ready_i) begin
            amo_req_sent_q <= 1'b1;
          end
        end

        default: begin
          agu_state_q <= S_AGU_IDLE;
          agu_idle_q  <= 1'b1;
        end
      endcase
    end
  end

  wire _unused = &{1'b0, dtlb_cached_ok_i, hd_is_sc_q, hd_is_cbo_q, 1'b0};

`ifndef SYNTHESIS
`ifndef DISABLE_EQ_MON
  // Pipeline invariants: one cycle per stage, at most three in flight, program
  // order, one side effect per access, one access per cycle on a hit stream
  localparam PL_SEQ_LSB = XLEN + 8 + 3 + (VADDR_WIDTH-2) + 1 + 5 + 8;

  wire [2:0] ma_inflight_cnt = {2'd0, s1_valid_q} + {2'd0, s2_valid_q} + {2'd0, al_valid_q} +
                               {2'd0, wq_valid_q[0]} + {2'd0, wq_valid_q[1]};
  wire [2:0] ma_seq_diff     = ma_issue_seq_q - ma_safe_seq_q;
  wire [4:0] age_s1_s2       = s1_seq_q - s2_seq_q;   // negative: S1 is not younger than S2
  wire       side_effect     = (uncached_req_valid_o && uncached_req_ready_i) ||
                               (non_s1 && l1d_req_valid_o && l1d_req_ready_i);

  reg        mon_s1_v_q;
  reg [4:0]  mon_s1_seq_q;
  reg        mon_s2_v_q;
  reg [4:0]  mon_s2_seq_q;
  reg        mon_al_v_q;
  reg [4:0]  mon_al_seq_q;
  reg        mon_al_ev_q;     // previous cycle: an exception or a non-L1D completion
  reg        mon_held_d_q;    // previous cycle: a cached response began to wait
  reg        mon_held_q;
  reg [XLEN-1:0] mon_held_data_q;
  reg [7:0]  mon_held_cnt_q;
  reg [31:0] mon_port_cnt_q;  // replays turned back for the write port
  reg [31:0] mon_unc_cnt_q;   // uncached responses held for the write port
  reg        mon_hit_q;       // previous cycle: a hit completed while S1 advanced

  // Accepted accesses in program order, with a "side effect taken" bit each
  reg [4:0]  ord_seq_q [0:7];
  reg [7:0]  ord_done_q;
  reg [2:0]  ord_head_q;
  reg [2:0]  ord_tail_q;
  reg [3:0]  ord_cnt_q;

  wire [2:0] mon_s2_places =
    {2'd0, wq_valid_q[0] && (wq_pl_q[0][PL_SEQ_LSB +: 5] == mon_s2_seq_q)} +
    {2'd0, wq_valid_q[1] && (wq_pl_q[1][PL_SEQ_LSB +: 5] == mon_s2_seq_q)} +
    {2'd0, al_valid_q && (al_seq_q == mon_s2_seq_q)};

  // The entry of the waiting or aligning access (the one before it may be in BUF)
  wire [2:0] mon_al_idx = ord_head_q + {2'd0, resp_valid_o};

  reg [63:0] eq_agu_checks_q;

  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      eq_agu_checks_q <= 64'd0;
      mon_s1_v_q      <= 1'b0;
      mon_s1_seq_q    <= 5'd0;
      mon_s2_v_q      <= 1'b0;
      mon_s2_seq_q    <= 5'd0;
      mon_al_v_q      <= 1'b0;
      mon_al_seq_q    <= 5'd0;
      mon_al_ev_q     <= 1'b0;
      mon_held_d_q    <= 1'b0;
      mon_held_q      <= 1'b0;
      mon_held_data_q <= {XLEN{1'b0}};
      mon_held_cnt_q  <= 8'd0;
      mon_port_cnt_q  <= 32'd0;
      mon_unc_cnt_q   <= 32'd0;
      mon_hit_q       <= 1'b0;
      ord_done_q      <= 8'd0;
      ord_head_q      <= 3'd0;
      ord_tail_q      <= 3'd0;
      ord_cnt_q       <= 4'd0;
    end else begin
      eq_agu_checks_q <= eq_agu_checks_q + 64'd1;
      if (s1_port_q && s1_go) mon_port_cnt_q <= mon_port_cnt_q + 32'd1;
      if (!kill_next && unc_fin && fp_port_busy) mon_unc_cnt_q <= mon_unc_cnt_q + 32'd1;

      if (accept_rdy !== (!hold_q && !(|wq_valid_q) && !(s2_valid_q && s2_void_q) && !agu_kill_hold_q &&
                          !(s1_valid_q && s1_is_serial_q) && !(s2_valid_q && s2_is_serial_q)))
        $fatal(1, "agu_eu: accept_rdy mismatch");
      if (wq_hold_q !== wq_valid_q || wq_hold_l1i_q !== wq_valid_q)
        $fatal(1, "agu_eu: wq_hold copy differs from wq_valid_q");
      if ((hold_l1i_q !== hold_q) || (hold_ex_q !== hold_q) ||
          (hold_id_q !== hold_q)  || (hold_l1d_q !== hold_q))
        $fatal(1, "agu_eu: hold_q copy mismatch");
      if ((s1_valid_l1i_q !== s1_valid_q) || (s1_valid_ex_q !== s1_valid_q) ||
          (s1_valid_l1d_q !== s1_valid_q))
        $fatal(1, "agu_eu: s1_valid_q copy mismatch");
      if ((s2_valid_l1i_q !== s2_valid_q) || (s2_valid_ex_q !== s2_valid_q) ||
          (s2_valid_l1d_q !== s2_valid_q))
        $fatal(1, "agu_eu: s2_valid_q copy mismatch");
      if ((s1_is_fp_id_q !== (s1_valid_q && s1_writes_fpr)) ||
          (s1_is_fp_ex_q !== (s1_valid_q && s1_writes_fpr)) ||
          (s1_is_fp_fp_q !== (s1_valid_q && s1_writes_fpr)))
        $fatal(1, "agu_eu: s1_is_fp_q mismatch");
      if ((s1_has_gpr_id_q !== (s1_valid_q && s1_rd_gpr_nz_q)) ||
          (s1_has_gpr_ex_q !== (s1_valid_q && s1_rd_gpr_nz_q)))
        $fatal(1, "agu_eu: s1_has_gpr_q mismatch");
      if ((s2_is_fp_id_q !== (s2_valid_q && s2_writes_fpr_q)) ||
          (s2_is_fp_ex_q !== (s2_valid_q && s2_writes_fpr_q)))
        $fatal(1, "agu_eu: s2_is_fp_q mismatch");
      if ((s2_has_gpr_id_q !== (s2_valid_q && s2_rd_gpr_nz_q)) ||
          (s2_has_gpr_ex_q !== (s2_valid_q && s2_rd_gpr_nz_q)))
        $fatal(1, "agu_eu: s2_has_gpr_q mismatch");
      if (buf_raw_data_agu_q !== buf_raw_data_q)
        $fatal(1, "agu_eu: buf_raw_data_agu_q mismatch");
      if (s1_is_fp_next !== (!kill_next && (rp_go ? rp_fp_load : (ex_accept_now && req_fp_load))))
        $fatal(1, "agu_eu: s1_is_fp_next mismatch");
      if (s1_has_gpr_next !== (!kill_next && (rp_go ? rp_rd_gpr_nz : (ex_accept_now && req_rd_gpr_nz))))
        $fatal(1, "agu_eu: s1_has_gpr_next mismatch");
      if ((ma_safe_seq_l1i_q !== ma_safe_seq_q) || (ma_safe_seq_ex_q !== ma_safe_seq_q) ||
          (ma_safe_seq_id_q !== ma_safe_seq_q))
        $fatal(1, "agu_eu: ma_safe_seq_q copy mismatch");
      if ((s1_go_l1d !== s1_go) || (s1_l1d_go_l1d !== s1_l1d_go) || (s2_act_l1d !== s2_act) ||
          (accept_rdy_ex !== accept_rdy) || (accept_rdy_l1i !== accept_rdy) ||
          (ma_hold_l1i_o !== ma_hold_o) || (busy_l1i_o !== busy_o))
        $fatal(1, "agu_eu: replicated control output mismatch");
      if (s1_valid_next !== (!kill_next && (rp_go || ex_accept_now)))
        $fatal(1, "agu_eu: s1_valid_next mismatch");
      if (s1_serial_blk_next !== (!kill_next && (rp_go ? rp_is_serial : (ex_accept_now && req_is_serial))))
        $fatal(1, "agu_eu: s1_serial_blk_next mismatch");
      if (ma_issue_seq_d !== (trap_flush_i ? ma_safe_seq_q : (ex_accept_now ? (ma_issue_seq_q + 3'd1) : ma_issue_seq_q)))
        $fatal(1, "agu_eu: ma_issue_seq_d mismatch");
      if (hold_next !== (!kill_next && (s2_hold_ff || (s2_l1d_wait && !l1d_done_i) ||
                                        (hold_q && !((hold_fin || hold_resp_q) && !fp_port_busy)))))
        $fatal(1, "agu_eu: hold_next mismatch");
      if (s1_port_q && !(s1_valid_q && s1_rep_q && s1_writes_fpr))
        $fatal(1, "agu_eu: port conflict mark without a replayed FP load in S1");
      if (hold_resp_q && !(hold_q && al_writes_fpr_q))
        $fatal(1, "agu_eu: held response without a waiting FP load");
      if (agu_idle_q !== (agu_state_q == S_AGU_IDLE))
        $fatal(1, "agu_eu: agu_idle_q mismatch with agu_state_q == S_AGU_IDLE");
      if (s2_tlb_exc_q !== (s2_tlb_hit_q && (s2_tlb_fault_q || (s2_tlb_unc_q && s2_is_amo_any_q))))
        $fatal(1, "agu_eu: s2_tlb_exc_q mismatch");
      if (s2_tlb_ok_q !== (s2_tlb_hit_q && !s2_tlb_fault_q && !s2_tlb_unc_q))
        $fatal(1, "agu_eu: s2_tlb_ok_q mismatch");
      if (s2_valid_q && (s2_is_uncached_q !== (s2_tlb_hit_q && !s2_tlb_fault_q && s2_tlb_unc_q && !s2_is_amo_any_q && !s2_is_cbo_q)))
        $fatal(1, "agu_eu: s2_is_uncached_q mismatch");
      if (s2_exc && l1d_req_valid_o)
        $fatal(1, "agu_eu: L1D request while S2 takes an exception");
      if ((agu_state_q == S_AGU_SC) && !(hold_q && hd_is_sc_q))
        $fatal(1, "agu_eu: SC state without a waiting SC");
      if (cbo_active_q && !(hold_q && hd_is_cbo_q))
        $fatal(1, "agu_eu: CBO active without a waiting CBO");
      if (s2_valid_q && s2_is_lr_q && s1_valid_q)
        $fatal(1, "agu_eu: access in S1 behind an LR in S2 (its delayed snoop would be lost)");

      // One cycle per stage
      mon_s1_v_q   <= s1_valid_q && !kill_next;
      mon_s1_seq_q <= s1_seq_q;
      mon_s2_v_q   <= s2_valid_q && (!kill_next || s2_exc);
      mon_s2_seq_q <= s2_seq_q;
      if (mon_s1_v_q && !(s2_valid_q && (s2_seq_q == mon_s1_seq_q)))
        $fatal(1, "agu_eu: an access did not move from S1 to S2 in one cycle");
      if (mon_s2_v_q && (mon_s2_places != 3'd1))
        $fatal(1, "agu_eu: an access leaving S2 is in %0d places (seq=%0d)", mon_s2_places, mon_s2_seq_q);

      // The aligned access is in BUF in the next cycle
      mon_al_v_q   <= al_go;
      mon_al_seq_q <= al_seq_q;
      if (mon_al_v_q && !(buf_valid_q && (buf_seq_q == mon_al_seq_q)))
        $fatal(1, "agu_eu: an aligned access did not reach BUF");

      // At most three in flight
      if (ma_inflight_cnt > 3'd3) begin
        $display("ERROR [agu_eu] in-flight=%0d > 3 (s1=%b s2=%b hold=%b ring=%b)",
                 ma_inflight_cnt, s1_valid_q, s2_valid_q, hold_q, wq_valid_q);
        $fatal(1, "agu_eu ma_inflight_cnt > 3");
      end
      if (hold_q && !al_valid_q)
        $fatal(1, "agu_eu: waiting stage without an access");
      if (!agu_kill_hold_q && (ma_seq_diff != ma_inflight_cnt)) begin
        $display("ERROR [agu_eu] ma_seq_diff=%0d != %0d (issue=%0d safe=%0d)",
                 ma_seq_diff, ma_inflight_cnt, ma_issue_seq_q, ma_safe_seq_q);
        $fatal(1, "agu_eu ma_seq_diff mismatch");
      end

      // Ring, acceptance and waiting stage
      if (wq_push && !kill_next && wq_valid_q[wq_wptr_q])
        $fatal(1, "agu_eu: replay ring overflow");
      if (rp_go && !wq_valid_q[wq_rptr_q])
        $fatal(1, "agu_eu: replay ring read while empty");
      if (rp_go && ex_accept_now)
        $fatal(1, "agu_eu: S1 loaded from the ring and from EX");
      if (hold_q && (s2_hold_ff || s2_l1d_wait))
        $fatal(1, "agu_eu: two accesses in the waiting stage");

      // Program order, each access completed or killed exactly once
      if (ord_cnt_q != ({1'b0, ma_inflight_cnt} + {3'd0, resp_valid_o}))
        $fatal(1, "agu_eu: %0d accesses outstanding, %0d in the pipeline", ord_cnt_q,
               {1'b0, ma_inflight_cnt} + {3'd0, resp_valid_o});
      if (resp_valid_o && (ord_seq_q[ord_head_q] != resp_seq_o))
        $fatal(1, "agu_eu: completion out of order (seq=%0d expected=%0d)",
               resp_seq_o, ord_seq_q[ord_head_q]);
      if (side_effect) begin
        if (ord_done_q[mon_al_idx])
          $fatal(1, "agu_eu: second side effect for one access");
        ord_done_q[mon_al_idx] <= 1'b1;
      end
      if (al_go && hd_is_uncached_q && !ord_done_q[mon_al_idx])
        $fatal(1, "agu_eu: uncached access completed without a request");
      if (ex_accept_now) begin
        ord_seq_q[ord_tail_q]  <= req_seq_i;
        ord_done_q[ord_tail_q] <= 1'b0;
      end
      if (trap_flush_i) begin
        ord_head_q <= 3'd0;
        ord_tail_q <= 3'd0;
        ord_cnt_q  <= 4'd0;
      end else begin
        ord_head_q <= ord_head_q + {2'd0, resp_valid_o};
        ord_tail_q <= ord_tail_q - killed_younger_cnt + {2'd0, ex_accept_now};
        ord_cnt_q  <= ord_cnt_q - {1'b0, killed_younger_cnt} - {3'd0, resp_valid_o} +
                      {3'd0, ex_accept_now};
      end

      // S1 is younger than an acting S2
      if (s1_valid_q && !s1_void && s2_act && ((age_s1_s2 == 5'd0) || age_s1_s2[4]))
        $fatal(1, "agu_eu: S1 (seq=%0d) is not younger than S2 (seq=%0d)", s1_seq_q, s2_seq_q);

      // Completion: an L1D response or another end of the access, exactly once
      mon_al_ev_q <= s2_exc || (unc_fin && (uncached_resp_err_i || !fp_port_busy)) || sc_fail || cbo_done ||
                     (hold_resp_q && !fpr_slot_i[1]);

      // A held cached response keeps the value the L1D returned
      mon_held_d_q <= !kill_next && hold_q && fp_port_busy && !hold_resp_q && l1d_done_i && !hd_is_uncached_q;
      if (mon_held_d_q) begin
        mon_held_data_q <= l1d_rdata_i;
        mon_held_q      <= 1'b1;
      end else if (al_go || trap_flush_i) begin
        mon_held_q      <= 1'b0;
      end
      if (al_go && !al_exc_q && mon_held_q && (l1d_rdata_i !== mon_held_data_q))
        $fatal(1, "agu_eu: the L1D output of a held FP load changed got=%016h exp=%016h",
               l1d_rdata_i, mon_held_data_q);
      mon_held_cnt_q <= hold_resp_q ? mon_held_cnt_q + 8'd1 : 8'd0;
      if (mon_held_cnt_q == 8'd200)
        $fatal(1, "agu_eu: an FP load response waits 200 cycles for the write port");
      if (al_go !== (mon_al_ev_q || (l1d_resp_valid_i && !hold_q)))
        $fatal(1, "agu_eu: completion and L1D response disagree");
      if (mon_al_ev_q && l1d_resp_valid_i && !hold_q)
        $fatal(1, "agu_eu: two completions in one cycle");
      if (al_exc_q && !al_go)
        $fatal(1, "agu_eu: exception without an aligning access");
      if (resp_exc_o && !resp_valid_o)
        $fatal(1, "agu_eu: exception without a response");
      if (resp_writes_fpr_o && !resp_valid_o)
        $fatal(1, "agu_eu: FPR write flag without a response");
      if (l1d_resp_err_i && !(al_exc_q && !hold_q))
        $fatal(1, "agu_eu: L1D error without an exception");
      if (resp_exc_o && (s1_valid_q || s2_valid_q || al_valid_q || (|wq_valid_q)))
        $fatal(1, "agu_eu: an access survived an exception");

      // Accepted L1D requests of discarded accesses, and the AMO write
      if (s2_valid_q && s2_void && s2_acc_q && !hold_q)
        $fatal(1, "agu_eu: discarded access with an accepted L1D request and no waiting access");
      if ((agu_state_q == S_AGU_STORE) && !amo_req_sent_q && l1d_done_i)
        $fatal(1, "agu_eu: L1D completion before the AMO write was sent");

      // A hit stream completes one access per cycle
      mon_hit_q <= s2_l1d_wait && l1d_done_i && s1_go;
      if (mon_hit_q && !(al_go && s2_act))
        $fatal(1, "agu_eu: bubble in a hit stream");
    end
  end
  final begin
    if (eq_agu_checks_q != 64'd0) begin
      $display("EQ_MON [agu_eu]: checks=%0d mismatches=0", eq_agu_checks_q);
    end
  end
`endif
`endif

endmodule

// Single-LUT6 next-state selector for ma_issue_seq_q with no clock enable
(* dont_touch = "true" *)
module sukuna_agu_seq_d_lut (
  input  wire trap_flush_i,
  input  wire safe_b_i,
  input  wire req_valid_i,
  input  wire accept_nk_i,
  input  wire inc_b_i,
  input  wire cur_b_i,
  output wire d_o
);
  assign d_o = trap_flush_i ? safe_b_i :
               (req_valid_i && accept_nk_i) ? inc_b_i : cur_b_i;
endmodule

`default_nettype wire
