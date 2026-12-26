// ============================================================================
// Sukuna-RISC: Dedicated 3-Stage Memory Access Execution Unit (MA-EU) (Verilog 2005)
// Complies with style.md (ASIC 5nm 1.5GHz & Kintex-7)
// ============================================================================
// Pipeline Stages:
//   Stage 1 (ADDR): Dedicated 64-bit address calculation (am_add) & byte enables
//   Stage 2 (MA1) : DTLB translation & L1D cache read/write request dispatch
//   Stage 3 (MA2) : L1D BRAM read latency; registers raw data into holding buffer
//   WB Stage (WB) : Direct alignment rotator and sign-extension driving WB stage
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

  // Dispatched from ID/RF (Slot 1 MA)
  input  wire                   req_valid_i,
  input  wire [XLEN-1:0]        req_pc_i,
  input  wire [7:0]             req_op_i,
  input  wire [4:0]             req_rd_i,
  input  wire [XLEN-1:0]        req_base_i,
  input  wire [XLEN-1:0]        req_offset_i,
  input  wire [XLEN-1:0]        req_wdata_i,
  output wire                   busy_o,
  output wire                   s1_valid_o,
  output wire [4:0]             s1_rd_o,
  output wire                   s1_is_fp_o,
  output wire                   s1_has_gpr_rd_o,
  output wire                   s2_valid_o,
  output wire [4:0]             s2_rd_o,
  output wire                   s2_is_fp_o,
  output wire                   s2_has_gpr_rd_o,
  output wire                   miss_or_amo_stall_o,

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
  output wire [4:0]             resp_rd_o,
  output wire [XLEN-1:0]        resp_rdata_o,
  output wire                   resp_writes_fpr_o,
  output wire                   resp_exc_o,
  output wire [5:0]             resp_cause_o,
  output wire [XLEN-1:0]        resp_tval_o
);

  // --------------------------------------------------------------------------
  // Stage 1: ADDR (Address Calculation & Byte Enables)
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

  // Misaligned address check:
  //   - CBO: never traps misaligned (64B block containing rs1)
  //   - Stores/AMOs/LR/SC: trap on natural misalignment (never corrupt adjacent bytes!)
  //   - Loads: allow non-8B-crossing unaligned (e.g. lw +2), trap on 8-byte boundary crossing!
  wire req_is_cbo     = (req_op_i[7:4] == `AMO_CBO_INVAL) ||
                        (req_op_i[7:4] == `AMO_CBO_CLEAN) ||
                        (req_op_i[7:4] == `AMO_CBO_FLUSH);
  wire [1:0] req_cbo_op_enc = (req_op_i[7:4] == `AMO_CBO_CLEAN) ? `CBO_CLEAN :
                              (req_op_i[7:4] == `AMO_CBO_FLUSH) ? `CBO_FLUSH :
                              (req_op_i[7:4] == `AMO_CBO_INVAL) ? `CBO_INVAL : `CBO_NONE;
  wire req_is_amo_any = (req_op_i[7:4] >= `AMO_LR) && (req_op_i[7:4] <= `AMO_MAXU);
  wire req_is_st_amo  = req_op_i[3] || (req_op_i[7:4] >= `AMO_SC && req_op_i[7:4] <= `AMO_MAXU);
  wire req_strict_aln = req_op_i[3] || req_is_amo_any;
  reg  calc_misaligned;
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

  // Stage 1 Registers (ADDR -> MA1)
  reg                     s1_valid_q;        /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg                     s1_is_sc_q;
  reg                     s1_is_amo_any_q;
  reg                     s1_is_cbo_q;
  reg                     s1_l1d_elig_q;
  reg [1:0]               s1_cbo_op_q;
  reg                     s1_is_store_amo_q;
  reg                     s1_misaligned_q;
  reg [XLEN-1:0]          s1_pc_q;           /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [7:0]               s1_op_q;           /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [4:0]               s1_rd_q;           /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  (* max_fanout = 8 *) reg [VADDR_WIDTH-1:2] s1_vaddr_w_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [2:0]               s1_addr_lsb_q;     /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [7:0]               s1_byte_en_q;      /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [XLEN-1:0]          s1_wdata_q;        /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [XLEN-1:0]          s1_orig_wdata_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg                     s1_wait_q;         /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  // --------------------------------------------------------------------------
  // Stage 2: MA1 (DTLB Translation & L1D Request Setup)
  // --------------------------------------------------------------------------
  wire [3:0] s1_amo_type = s1_op_q[7:4];
  wire s1_is_lr          = (s1_amo_type == `AMO_LR);
  wire s1_is_sc          = s1_is_sc_q;
  wire s1_is_alu_amo     = (s1_amo_type >= `AMO_SWAP && s1_amo_type <= `AMO_MAXU);

  // DTLB Address Translation lookup (suppressed on misaligned exception)
  assign dtlb_lookup_valid_o = s1_valid_q && !s1_misaligned_q;
  assign dtlb_is_store_o     = s1_is_store_amo_q;
  assign dtlb_vaddr_w_o      = s1_vaddr_w_q;

  // AMO State Machine and Reservation Registers
  localparam S_AGU_IDLE  = 2'd0;
  localparam S_AGU_SC    = 2'd1;
  localparam S_AGU_ALU   = 2'd2;
  localparam S_AGU_STORE = 2'd3;

  reg [1:0]               agu_state_q;       /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg                     res_valid_q;       /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [PADDR_WIDTH-1:2]   res_paddr_w_q;     /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [PADDR_WIDTH-1:2]   store_paddr_w_q;   /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [XLEN-1:0]          amo_rdata_q;       /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [XLEN-1:0]          amo_wdata_q;       /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg                     amo_req_sent_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg                     s2_snoop_hit_q;    /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg                     sc_failed_q;       /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg                     sc_success_q;      /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  // Zicbom active CBO transaction tracking (cbo_check_q registers PA before DDR range check!)
  reg                     cbo_active_q;
  reg                     cbo_check_q;
  reg                     cbo_req_sent_q;
  reg [1:0]               cbo_op_q;
  reg [PADDR_WIDTH-1:6]   cbo_line_q;
  reg [XLEN-1:0]          cbo_pc_q;

  assign cbo_req_valid_o = cbo_active_q && !cbo_check_q && !cbo_req_sent_q;
  assign cbo_req_op_o    = cbo_op_q;
  assign cbo_paddr_w_o   = {cbo_line_q, 4'b0000};

  // Stage 2 Registers (declared ahead of L1D/snoop references)
  reg                     s2_valid_q;             /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [XLEN-1:0]          s2_pc_q;                /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg                     s2_is_uncached_q;       /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg                     s2_uncached_req_sent_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg                     s2_is_lr_q;             /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg                     s2_is_alu_amo_q;        /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  (* max_fanout = 16 *) reg s2_is_word_amo_q;     /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg                     s1_rd_gpr_nz_q;
  reg                     s2_rd_gpr_nz_q;
  reg                     s2_writes_fpr_q;        /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [7:0]               s2_op_q;                /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [7:0]               s2_byte_en_q;           /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [4:0]               s2_rd_q;                /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [2:0]               s2_addr_lsb_q;          /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [2:0]               s2_sign_byte_idx_q;     /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [1:0]               s2_b0_sel_q;
  reg [1:0]               s2_b1_sel_q;
  reg [1:0]               s2_h1_sel_q;
  reg [1:0]               s2_w1_sel_q;
  reg [1:0]               s2_b1_hi_sel_q;
  reg [1:0]               s2_h1_hi_sel_q;
  reg                     s2_w1_one_q;
  reg [PADDR_WIDTH-1:2]   s2_paddr_w_q;
  reg [XLEN-1:0]          s2_vaddr_q;
  reg                     s2_is_store_amo_q;
  reg [XLEN-1:0]          s2_wdata_q;
  reg [XLEN-1:0]          s2_orig_wdata_q;
  reg                     s2_wait_q;

  wire snoop_res_hit = snoop_inv_valid_i && (snoop_inv_paddr_w_i[PADDR_WIDTH-1:6] == res_paddr_w_q[PADDR_WIDTH-1:6]);
  wire snoop_s2_hit  = snoop_inv_valid_i && (snoop_inv_paddr_w_i[PADDR_WIDTH-1:6] == s2_paddr_w_q[PADDR_WIDTH-1:6]);
  // Conservative VIPT index match for S1 LR snoop check (0 DTLB dependency, 0 false negatives)
  wire snoop_s1_hit  = snoop_inv_valid_i && (snoop_inv_paddr_w_i[11:6] == s1_vaddr_w_q[11:6]);
  wire sc_match      = res_valid_q && !snoop_res_hit && (res_paddr_w_q == store_paddr_w_q);

  // Physical Memory Attribute (PMA): Pre-computed in DTLB against [DDR_BASE, DDR_END) for 400 MHz closure
  wire is_uncached = dtlb_is_uncached_i;

  // L1D Request Driving (driven during MA1, SC check, or AMO STORE)
  wire is_amo_or_sc_req      = (agu_state_q == S_AGU_STORE) || (agu_state_q == S_AGU_SC);
  assign l1d_paddr_w_o       = is_amo_or_sc_req ? store_paddr_w_q : dtlb_paddr_w_i;
  assign l1d_req_op_o        = is_amo_or_sc_req ? s2_op_q[7:4] : s1_op_q[7:4];
  assign l1d_req_byte_en_o   = is_amo_or_sc_req ? s2_byte_en_q : s1_byte_en_q;
  assign l1d_wdata_o         = is_amo_or_sc_req ? amo_wdata_q : s1_wdata_q;

  // s1_l1d_elig_q is only asserted when s1_valid_q && !s1_misaligned_q, so
  // dtlb_lookup_valid_o is 1 and dtlb_cached_ok_i equals (dtlb_hit_i && !dtlb_fault_i && !is_uncached).
  wire l1d_non_s1_req = (agu_state_q == S_AGU_SC)    ? sc_match :
                        (agu_state_q == S_AGU_STORE) ? !amo_req_sent_q : 1'b0;
  assign l1d_req_valid_o = l1d_non_s1_req || (s1_l1d_elig_q && dtlb_cached_ok_i);
  assign l1d_req_write_o     = is_amo_or_sc_req             ? 1'b1 :
                               (s1_is_alu_amo || s1_is_sc)  ? 1'b0 : s1_op_q[3];

  // Stage 2 Registers (MA1 -> MA2)
  wire [2:0] s1_sign_byte_idx = (s1_op_q[1:0] == 2'b00) ? s1_addr_lsb_q :
                                (s1_op_q[1:0] == 2'b01) ? (s1_addr_lsb_q + 3'd1) :
                                                          (s1_addr_lsb_q + 3'd3);

  wire       s1_is_flw     = (s1_op_q[7:4] == `AMO_FP) && !s1_op_q[3] && (s1_op_q[2:0] == 3'b010);
  wire       s1_writes_fpr = (s1_op_q[7:4] == `AMO_FP) && !s1_op_q[3];
  wire       s1_l1d_fast   = !is_uncached && !s1_is_alu_amo && !s1_is_sc;
  wire       s1_b0_keep    = s1_l1d_fast;
  wire       s1_b1_keep    = s1_l1d_fast && (s1_op_q[1:0] != 2'b00);
  wire       s1_b1_sign    = s1_l1d_fast && (s1_op_q[1:0] == 2'b00) && !s1_op_q[2];
  wire       s1_h1_keep    = s1_l1d_fast && s1_op_q[1];
  wire       s1_h1_sign    = s1_l1d_fast && !s1_op_q[1] && !s1_op_q[2];
  wire       s1_w1_keep    = s1_l1d_fast && (s1_op_q[1:0] == 2'b11);
  wire       s1_w1_sign    = s1_l1d_fast && (s1_op_q[1:0] != 2'b11) && !s1_op_q[2] && !s1_is_flw;
  wire       s1_w1_one     = s1_is_flw && !s1_is_sc;

  // Pre-encoded 2-bit MUX selects for MA2 (00=hi/non_l1d, 01=lo, 10=sign_bit)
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

  // Dedicated Uncached Request Driving (driven cleanly from MA2 registers)
  assign uncached_req_valid_o   = s2_valid_q && s2_is_uncached_q && !s2_uncached_req_sent_q;
  assign uncached_req_write_o   = s2_op_q[3] && !s2_is_alu_amo_q;
  assign uncached_req_op_o      = s2_op_q[3:0];
  assign uncached_req_byte_en_o = s2_byte_en_q;
  assign uncached_req_paddr_w_o = s2_paddr_w_q;
  assign uncached_req_wdata_o   = s2_wdata_q;

  // --------------------------------------------------------------------------
  // Stage 3: MA2 (L1D Read Latency, Parallel Byte Alignment & Sign Extension)
  // --------------------------------------------------------------------------
  wire resp_valid_in = s2_is_uncached_q ? uncached_resp_valid_i : l1d_resp_valid_i;

  wire [1:0] s2_lsb_lo = s2_addr_lsb_q[1:0];

  // Single-slice 8:1 sign bit mux (LUT6 + MUXF7) with fanout cap for 400 MHz
  reg s2_sign_bit_r;
  always @(*) begin
    case (s2_sign_byte_idx_q)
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

  // Non-critical Uncached / AMO / SC / constant-fill path (decoupled from l1d_rdata_i)
  reg s2_unc_raw_sign;
  always @(*) begin
    case (s2_sign_byte_idx_q)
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

  wire s2_unc_sign_ext = s2_unc_raw_sign && !s2_op_q[2];
  wire s2_unc_fill_hi  = s2_w1_one_q ? 1'b1 : s2_unc_sign_ext;

  reg [63:0] s2_unc_aligned;
  always @(*) begin
    case (s2_addr_lsb_q)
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
    case (s2_op_q[1:0])
      2'b00:   s2_unc_formatted = {{56{s2_unc_sign_ext}}, s2_unc_aligned[7:0]};
      2'b01:   s2_unc_formatted = {{48{s2_unc_sign_ext}}, s2_unc_aligned[15:0]};
      2'b10:   s2_unc_formatted = {{32{s2_unc_fill_hi}},  s2_unc_aligned[31:0]};
      default: s2_unc_formatted = s2_unc_aligned;
    endcase
  end

  // AMO ALU Operations (amo_rdata_q is pre-formatted & sign-extended on capture!)
  wire [31:0] l1d_amo_word      = s2_addr_lsb_q[2] ? l1d_rdata_i[63:32] : l1d_rdata_i[31:0];
  wire [XLEN-1:0] amo_cap_fmt   = s2_is_word_amo_q ? {{32{l1d_amo_word[31]}}, l1d_amo_word} : l1d_rdata_i;
  wire [XLEN-1:0] amo_rdata_fmt = amo_rdata_q;

  wire [63:0] s2_l1d_const_fill = {{32{s2_w1_one_q}}, 32'd0};
  wire [63:0] s2_non_l1d_data =
    (agu_state_q == S_AGU_SC)    ? 64'd1 :
    (agu_state_q == S_AGU_STORE) ? (sc_success_q ? 64'd0 : amo_rdata_fmt) :
    s2_is_uncached_q             ? s2_unc_formatted :
                                   s2_l1d_const_fill;

  wire [7:0] s2_align_b1_hi =
    (s2_b1_hi_sel_q == 2'd0) ? l1d_rdata_i[47:40] :
    (s2_b1_hi_sel_q == 2'd1) ? l1d_rdata_i[55:48] :
    (s2_b1_hi_sel_q == 2'd2) ? l1d_rdata_i[63:56] :
                               s2_non_l1d_data[15:8];
  wire [7:0] s2_align_b2_hi =
    (s2_h1_hi_sel_q == 2'd0) ? l1d_rdata_i[55:48] :
    (s2_h1_hi_sel_q == 2'd1) ? l1d_rdata_i[63:56] :
                               s2_non_l1d_data[23:16];
  wire [7:0] s2_align_b3_hi =
    (s2_h1_hi_sel_q == 2'd0) ? l1d_rdata_i[63:56] :
                               s2_non_l1d_data[31:24];

  wire [63:0] s2_next_buf_data;
  assign s2_next_buf_data[7:0]   = (s2_b0_sel_q == 2'b01) ? s2_align_b0_lo :
                                   (s2_b0_sel_q == 2'b10) ? s2_align_b0_hi :
                                                            s2_non_l1d_data[7:0];
  assign s2_next_buf_data[15:8]  = (s2_b1_sel_q == 2'b01) ? s2_align_b1_lo :
                                   (s2_b1_sel_q == 2'b10) ? {8{s2_sign_bit}} :
                                                            s2_align_b1_hi;
  assign s2_next_buf_data[23:16] = (s2_h1_sel_q == 2'b01) ? s2_align_b2_lo :
                                   (s2_h1_sel_q == 2'b10) ? {8{s2_sign_bit}} :
                                                            s2_align_b2_hi;
  assign s2_next_buf_data[31:24] = (s2_h1_sel_q == 2'b01) ? s2_align_b3_lo :
                                   (s2_h1_sel_q == 2'b10) ? {8{s2_sign_bit}} :
                                                            s2_align_b3_hi;
  assign s2_next_buf_data[39:32] = (s2_w1_sel_q == 2'b01) ? s2_align_b4_lo :
                                   (s2_w1_sel_q == 2'b10) ? {8{s2_sign_bit}} :
                                                            s2_non_l1d_data[39:32];
  assign s2_next_buf_data[47:40] = (s2_w1_sel_q == 2'b01) ? s2_align_b5_lo :
                                   (s2_w1_sel_q == 2'b10) ? {8{s2_sign_bit}} :
                                                            s2_non_l1d_data[47:40];
  assign s2_next_buf_data[55:48] = (s2_w1_sel_q == 2'b01) ? s2_align_b6_lo :
                                   (s2_w1_sel_q == 2'b10) ? {8{s2_sign_bit}} :
                                                            s2_non_l1d_data[55:48];
  assign s2_next_buf_data[63:56] = (s2_w1_sel_q == 2'b01) ? s2_align_b7_lo :
                                   (s2_w1_sel_q == 2'b10) ? {8{s2_sign_bit}} :
                                                            s2_non_l1d_data[63:56];

  // WB Output Holding Registers (Pure FF outputs to WB / EX forwarding, fanout-capped for EX bypass)
  reg                     buf_valid_q;       /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [XLEN-1:0]          buf_pc_q;          /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  (* max_fanout = 8 *) reg [63:0] buf_raw_data_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [4:0]               buf_rd_q;          /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg                     buf_writes_fpr_q;  /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg                     buf_exc_q;
  reg [5:0]               buf_cause_q;
  reg [XLEN-1:0]          buf_tval_q;

  wire [XLEN-1:0] amo_src1 = amo_rdata_q;
  wire [XLEN-1:0] amo_src2 = s2_orig_wdata_q;

  wire [63:0] amo_sum = amo_src1 + amo_src2;

  wire signed [63:0] cmp_s1 = $signed(amo_src1);
  wire signed [63:0] cmp_s2 = s2_is_word_amo_q ? $signed({{32{amo_src2[31]}}, amo_src2[31:0]}) : $signed(amo_src2);
  wire [63:0]        cmp_u1 = s2_is_word_amo_q ? {32'd0, amo_src1[31:0]} : amo_src1;
  wire [63:0]        cmp_u2 = s2_is_word_amo_q ? {32'd0, amo_src2[31:0]} : amo_src2;

  wire cmp_gt_s = (cmp_s1 > cmp_s2);
  wire cmp_gt_u = (cmp_u1 > cmp_u2);

  wire amo_is_minmax = (s2_op_q[7:4] == `AMO_MAX)  || (s2_op_q[7:4] == `AMO_MIN) ||
                       (s2_op_q[7:4] == `AMO_MAXU) || (s2_op_q[7:4] == `AMO_MINU);
  (* max_fanout = 16 *) wire amo_pick_src1 =
    (s2_op_q[7:4] == `AMO_MAX)  ?  cmp_gt_s :
    (s2_op_q[7:4] == `AMO_MIN)  ? !cmp_gt_s :
    (s2_op_q[7:4] == `AMO_MAXU) ?  cmp_gt_u : !cmp_gt_u;

  reg [XLEN-1:0] calc_amo_non_mm;
  always @(*) begin
    case (s2_op_q[7:4])
      `AMO_SWAP: calc_amo_non_mm = amo_src2;
      `AMO_ADD:  calc_amo_non_mm = amo_sum;
      `AMO_AND:  calc_amo_non_mm = amo_src1 & amo_src2;
      `AMO_OR:   calc_amo_non_mm = amo_src1 | amo_src2;
      `AMO_XOR:  calc_amo_non_mm = amo_src1 ^ amo_src2;
      default:   calc_amo_non_mm = amo_src2;
    endcase
  end

  wire [XLEN-1:0] calc_amo_result   = amo_is_minmax ? (amo_pick_src1 ? amo_src1 : amo_src2) : calc_amo_non_mm;
  wire [XLEN-1:0] amo_wdata_aligned = s2_is_word_amo_q ? {2{calc_amo_result[31:0]}} : calc_amo_result;

  // Response Signals to WB (0 logic levels: direct flip-flop outputs)
  assign resp_valid_o      = buf_valid_q;
  assign resp_writes_fpr_o = buf_writes_fpr_q;
  assign resp_pc_o         = buf_pc_q;
  assign resp_rd_o         = buf_rd_q;
  assign resp_rdata_o      = buf_raw_data_q;
  assign resp_exc_o        = buf_exc_q;
  assign resp_cause_o      = buf_cause_q;
  assign resp_tval_o       = buf_tval_q;

  // Stage-1 Exception Detection (Misaligned 4/6, DTLB Page/PTW Fault 13/15/5/7, OR Uncached AMO/LR/SC Access Fault 5/7 — suppresses L1D/MMIO!)
  // Per RISC-V Zicbom §2.3, all cbo.* page faults report Store/AMO Page Fault (cause 15) with tval = rs1.
  // All uncached regions (outside [DDR_BASE, DDR_END), incl. CLINT/PLIC/MMIO/OCM/BootROM) are AMONone/RsrvNone:
  //   lr.{w,d} -> Load Access Fault (5); sc.{w,d} (regardless of reservation) & amo* -> Store/AMO Access Fault (7).
  wire unc_ok           = dtlb_hit_i && !dtlb_fault_i && is_uncached;
  wire s1_dtlb_fault    = s1_valid_q && !s1_misaligned_q && dtlb_hit_i && dtlb_fault_i;
  wire s1_unc_amo_fault = s1_valid_q && !s1_misaligned_q && unc_ok && s1_is_amo_any_q;
  wire s1_has_exc    = (agu_state_q == S_AGU_IDLE) && !s2_valid_q && !cbo_active_q && s1_valid_q &&
                       (s1_misaligned_q || s1_dtlb_fault || s1_unc_amo_fault);
  wire [5:0]      s1_exc_cause = s1_misaligned_q  ? (s1_is_store_amo_q ? `EXC_STORE_ADDR_MISALIGNED : `EXC_LOAD_ADDR_MISALIGNED) :
                                 (dtlb_acc_fault_i || s1_unc_amo_fault)
                                                  ? ((s1_is_store_amo_q || s1_is_cbo_q) ? `EXC_STORE_ACCESS_FAULT : `EXC_LOAD_ACCESS_FAULT) :
                                                    ((s1_is_store_amo_q || s1_is_cbo_q) ? `EXC_STORE_PAGE_FAULT : `EXC_LOAD_PAGE_FAULT);
  wire [XLEN-1:0] s1_vaddr_full = {s1_vaddr_w_q, s1_addr_lsb_q[1:0]};

  // Zicbom Stage-1 capture & registered PA window check (0 DTLB PA bits on buf_* or cbo_active!)
  // Cacheable DDR window: [DDR_BASE, DDR_END)
  wire s1_cbo_ready    = (agu_state_q == S_AGU_IDLE) && !s2_valid_q && !cbo_active_q &&
                         s1_valid_q && s1_is_cbo_q && dtlb_hit_i && !dtlb_fault_i;
  wire [PADDR_WIDTH-1:0] cbo_line_paddr = {cbo_line_q, 6'b000000};
  wire cbo_line_is_ddr = (cbo_line_paddr >= DDR_BASE) && (cbo_line_paddr < DDR_END);
  wire cbo_noop_done   = cbo_active_q && cbo_check_q && !cbo_line_is_ddr;
  wire cbo_done        = cbo_noop_done || (cbo_active_q && !cbo_check_q && cbo_resp_valid_i);

  // Stage-2 Uncached & Cached AXI4 Access Fault Detection (SLVERR/DECERR -> causes 5/7, m-10)
  wire s2_unc_err    = (agu_state_q == S_AGU_IDLE) && s2_valid_q &&
                       (s2_is_uncached_q ? (uncached_resp_valid_i && uncached_resp_err_i) :
                                           (l1d_resp_valid_i && l1d_resp_err_i));
  wire [5:0] s2_exc_cause = s2_is_store_amo_q ? `EXC_STORE_ACCESS_FAULT : `EXC_LOAD_ACCESS_FAULT;

  // Unit Busy Signal: High while any stage holds valid operations or waiting for cache/amo/cbo
  // Driven strictly by registered state flags to prevent combinational feedthrough
  assign busy_o              = s1_valid_q || s2_valid_q || (agu_state_q != S_AGU_IDLE) || sc_failed_q || cbo_active_q;
  assign s1_valid_o          = s1_valid_q;
  assign s1_rd_o             = s1_rd_q;
  assign s1_is_fp_o          = (s1_op_q[7:4] == `AMO_FP);
  assign s1_has_gpr_rd_o     = s1_valid_q && s1_rd_gpr_nz_q;
  assign s2_valid_o          = s2_valid_q;
  assign s2_rd_o             = s2_rd_q;
  assign s2_is_fp_o          = (s2_op_q[7:4] == `AMO_FP);
  assign s2_has_gpr_rd_o     = s2_valid_q && s2_rd_gpr_nz_q;
  assign miss_or_amo_stall_o = s1_wait_q || s2_wait_q || (agu_state_q != S_AGU_IDLE) || sc_failed_q || cbo_active_q ||
                               (s1_valid_q && (s1_op_q[7:4] == `AMO_FP) && !s1_op_q[3]) ||
                               (s2_valid_q && s2_writes_fpr_q);

  // Pre-computed datapath clock enables (0 logic levels from l1d_resp_valid_i / snoop / req_valid_i)
  wire s1_accept_rdy = (agu_state_q == S_AGU_IDLE) && !s1_valid_q && !s2_valid_q && !sc_failed_q && !cbo_active_q;
  wire s2_load_en    = (agu_state_q == S_AGU_IDLE) && s1_valid_q && !s2_valid_q && !s1_is_cbo_q;
  wire buf_data_en   = (agu_state_q == S_AGU_IDLE) ? s2_valid_q :
                                                     (agu_state_q != S_AGU_ALU);
  wire amo_rdata_en  = (agu_state_q == S_AGU_IDLE) && s2_valid_q && s2_is_alu_amo_q;
  wire res_paddr_en  = (agu_state_q == S_AGU_IDLE) && s2_valid_q && s2_is_lr_q;
  // Launch S2 on a cacheable hit when L1D is ready, or on a non-AMO uncached hit.
  // s1_l1d_elig_q implies dtlb_lookup_valid_o == 1, so dtlb_cached_ok_i and unc_ok are disjoint.
  wire s1_launch_s2  = (agu_state_q == S_AGU_IDLE) && !s2_valid_q && !cbo_active_q && s1_l1d_elig_q &&
                       ((dtlb_cached_ok_i && l1d_req_ready_i) || (unc_ok && !s1_is_amo_any_q));
  // Clear S1 on misaligned access, on non-cached DTLB hit/fault, or on cached hit when not L1D-eligible or L1D is ready.
  // dtlb_lookup_valid_o gates dtlb_cached_ok_i because dtlb_cached_ok_i does not include lookup_valid.
  wire s1_clear_now  = !s2_valid_q && !cbo_active_q &&
                       (s1_misaligned_q || ((dtlb_cached_ok_i && dtlb_lookup_valid_o) ? (!s1_l1d_elig_q || l1d_req_ready_i) : dtlb_hit_i));

  // Pre-computed single-LUT3 branches on l1d_resp_valid_i for control flip-flops
  wire s2_resp_err   = s2_is_uncached_q ? uncached_resp_err_i : l1d_resp_err_i;
  wire res_keep      = res_valid_q && !snoop_res_hit;
  wire res_on_s2_fin = s2_is_lr_q ? !(s2_snoop_hit_q || snoop_s2_hit || s2_resp_err) :
                       (s2_op_q[3] && !s2_is_alu_amo_q) ? 1'b0 : res_keep;
  wire res_val_if_l1d_resp = (agu_state_q == S_AGU_IDLE) ?
    (s2_valid_q ? ((!s2_is_uncached_q || uncached_resp_valid_i) ? res_on_s2_fin : res_keep) : res_keep) :
    (agu_state_q == S_AGU_SC) ? ((sc_match && !l1d_req_ready_i) ? res_keep : 1'b0) :
    (agu_state_q == S_AGU_STORE) ? 1'b0 : res_keep;
  wire res_val_if_no_l1d_resp = (agu_state_q == S_AGU_IDLE) ?
    ((s2_valid_q && s2_is_uncached_q && uncached_resp_valid_i) ? res_on_s2_fin : res_keep) :
    (agu_state_q == S_AGU_SC) ? ((sc_match && !l1d_req_ready_i) ? res_keep : 1'b0) :
    res_keep;

  wire buf_val_if_l1d_resp = s1_has_exc || cbo_done || (
    (agu_state_q == S_AGU_IDLE) ?
    (s2_valid_q && (!s2_is_alu_amo_q || s2_resp_err) && (!s2_is_uncached_q || uncached_resp_valid_i)) :
    (agu_state_q == S_AGU_SC) ? !sc_match : (agu_state_q == S_AGU_STORE));
  wire buf_val_if_no_l1d_resp = s1_has_exc || cbo_done || (
    (agu_state_q == S_AGU_IDLE) ?
    (s2_valid_q && (!s2_is_alu_amo_q || uncached_resp_err_i) && s2_is_uncached_q && uncached_resp_valid_i) :
    (agu_state_q == S_AGU_SC) ? !sc_match : 1'b0);

  wire fpr_wb_en = (agu_state_q == S_AGU_IDLE) && s2_valid_q && s2_writes_fpr_q;

  wire [1:0] state_idle_no_s2 = (s1_valid_q && s1_is_sc && !s1_misaligned_q && dtlb_cached_ok_i) ? S_AGU_SC : S_AGU_IDLE;
  wire [1:0] state_if_l1d_resp = (agu_state_q == S_AGU_IDLE) ?
    (s2_valid_q ? ((s2_is_alu_amo_q && !s2_resp_err && (!s2_is_uncached_q || uncached_resp_valid_i)) ? S_AGU_ALU : S_AGU_IDLE) : state_idle_no_s2) :
    (agu_state_q == S_AGU_SC) ? (!sc_match ? S_AGU_IDLE : (l1d_req_ready_i ? S_AGU_STORE : S_AGU_SC)) :
    (agu_state_q == S_AGU_ALU) ? S_AGU_STORE : S_AGU_IDLE;
  wire [1:0] state_if_no_l1d_resp = (agu_state_q == S_AGU_IDLE) ?
    (s2_valid_q ? ((s2_is_alu_amo_q && !uncached_resp_err_i && s2_is_uncached_q && uncached_resp_valid_i) ? S_AGU_ALU : S_AGU_IDLE) : state_idle_no_s2) :
    (agu_state_q == S_AGU_SC) ? (!sc_match ? S_AGU_IDLE : (l1d_req_ready_i ? S_AGU_STORE : S_AGU_SC)) :
    (agu_state_q == S_AGU_ALU) ? S_AGU_STORE : S_AGU_STORE;

  // --------------------------------------------------------------------------
  // Sequential Pipeline State Update
  // --------------------------------------------------------------------------
  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      s1_valid_q        <= 1'b0;
      s1_is_sc_q        <= 1'b0;
      s1_is_amo_any_q   <= 1'b0;
      s1_is_cbo_q       <= 1'b0;
      s1_l1d_elig_q     <= 1'b0;
      s1_cbo_op_q       <= `CBO_NONE;
      s1_is_store_amo_q <= 1'b0;
      s1_misaligned_q   <= 1'b0;
      s1_pc_q           <= {XLEN{1'b0}};
      s1_op_q          <= 8'd0;
      s1_byte_en_q     <= 8'd0;
      s1_rd_q          <= 5'd0;
      s1_vaddr_w_q     <= {(VADDR_WIDTH-2){1'b0}};
      s1_addr_lsb_q    <= 3'd0;
      s1_wdata_q       <= {XLEN{1'b0}};
      s1_orig_wdata_q  <= {XLEN{1'b0}};
      s1_wait_q        <= 1'b0;

      s2_valid_q             <= 1'b0;
      s2_pc_q                <= {XLEN{1'b0}};
      s2_is_uncached_q       <= 1'b0;
      s2_uncached_req_sent_q <= 1'b0;
      s2_is_lr_q             <= 1'b0;
      s2_is_alu_amo_q        <= 1'b0;
      s2_is_word_amo_q       <= 1'b0;
      s1_rd_gpr_nz_q         <= 1'b0;
      s2_rd_gpr_nz_q         <= 1'b0;
      s2_writes_fpr_q        <= 1'b0;
      s2_op_q                <= 8'd0;
      s2_byte_en_q           <= 8'd0;
      s2_rd_q                <= 5'd0;
      s2_addr_lsb_q          <= 3'd0;
      s2_sign_byte_idx_q     <= 3'd0;
      s2_b0_sel_q            <= 2'd0;
      s2_b1_sel_q            <= 2'd0;
      s2_h1_sel_q            <= 2'd0;
      s2_w1_sel_q            <= 2'd0;
      s2_b1_hi_sel_q         <= 2'd0;
      s2_h1_hi_sel_q         <= 2'd0;
      s2_w1_one_q            <= 1'b0;
      s2_paddr_w_q           <= {(PADDR_WIDTH-2){1'b0}};
      s2_vaddr_q             <= {XLEN{1'b0}};
      s2_is_store_amo_q      <= 1'b0;
      s2_wdata_q             <= {XLEN{1'b0}};
      s2_orig_wdata_q        <= {XLEN{1'b0}};
      s2_wait_q              <= 1'b0;

      buf_valid_q      <= 1'b0;
      buf_pc_q         <= {XLEN{1'b0}};
      buf_raw_data_q   <= 64'd0;
      buf_rd_q         <= 5'd0;
      buf_writes_fpr_q <= 1'b0;
      buf_exc_q        <= 1'b0;
      buf_cause_q      <= 6'd0;
      buf_tval_q       <= {XLEN{1'b0}};

      agu_state_q      <= S_AGU_IDLE;
      res_valid_q      <= 1'b0;
      res_paddr_w_q    <= {(PADDR_WIDTH-2){1'b0}};
      store_paddr_w_q  <= {(PADDR_WIDTH-2){1'b0}};
      amo_rdata_q      <= {XLEN{1'b0}};
      amo_wdata_q      <= {XLEN{1'b0}};
      amo_req_sent_q   <= 1'b0;
      s2_snoop_hit_q   <= 1'b0;
      sc_failed_q      <= 1'b0;
      sc_success_q     <= 1'b0;
      cbo_active_q     <= 1'b0;
      cbo_check_q      <= 1'b0;
      cbo_req_sent_q   <= 1'b0;
      cbo_op_q         <= `CBO_NONE;
      cbo_line_q       <= {(PADDR_WIDTH-6){1'b0}};
      cbo_pc_q         <= {XLEN{1'b0}};
    end else begin
      // Datapath captures with 100% FF-only clock enables (ZERO DTLB / L1D / EX bits on wide CEs!)
      if (buf_data_en) begin
        buf_raw_data_q <= s2_next_buf_data;
        buf_pc_q       <= s2_pc_q;
        buf_rd_q       <= s2_rd_q;
        buf_cause_q    <= s2_exc_cause;
        buf_tval_q     <= s2_vaddr_q;
      end else if (cbo_active_q) begin
        buf_pc_q       <= cbo_pc_q;
        buf_rd_q       <= 5'd0;
      end else if (s1_valid_q) begin
        buf_pc_q       <= s1_pc_q;
        buf_rd_q       <= 5'd0;
        buf_cause_q    <= s1_exc_cause;
        buf_tval_q     <= s1_vaddr_full;
      end
      buf_exc_q <= s1_has_exc || (!cbo_active_q && buf_data_en && s2_unc_err);

      // Zicbom CBO datapath capture (100% FF-only CE, decoupled from dtlb_hit_i / dtlb_fault_i!)
      if (s1_valid_q && s1_is_cbo_q) begin
        cbo_op_q   <= s1_cbo_op_q;
        cbo_line_q <= dtlb_paddr_w_i[PADDR_WIDTH-1:6];
        cbo_pc_q   <= s1_pc_q;
      end

      // Zicbom CBO control handshake (1-cycle registered PA DDR check -> L2 CBO or no-op)
      if (s1_cbo_ready) begin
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
        amo_rdata_q    <= amo_cap_fmt;
      end
      if (res_paddr_en) begin
        res_paddr_w_q  <= s2_paddr_w_q;
      end
      if (s2_load_en) begin
        store_paddr_w_q    <= dtlb_paddr_w_i;
        s2_pc_q            <= s1_pc_q;
        s2_is_uncached_q   <= is_uncached;
        s2_is_lr_q         <= s1_is_lr;
        s2_is_alu_amo_q    <= s1_is_alu_amo;
        s2_is_word_amo_q   <= (s1_op_q[1:0] == 2'b10);
        s2_rd_gpr_nz_q     <= s1_rd_gpr_nz_q;
        s2_writes_fpr_q    <= s1_writes_fpr;
        s2_op_q            <= s1_op_q;
        s2_byte_en_q       <= s1_byte_en_q;
        s2_rd_q            <= s1_rd_q;
        s2_addr_lsb_q      <= s1_addr_lsb_q;
        s2_sign_byte_idx_q <= s1_sign_byte_idx;
        s2_b0_sel_q        <= s1_b0_sel;
        s2_b1_sel_q        <= s1_b1_sel;
        s2_h1_sel_q        <= s1_h1_sel;
        s2_w1_sel_q        <= s1_w1_sel;
        s2_b1_hi_sel_q     <= s1_b1_hi_sel;
        s2_h1_hi_sel_q     <= s1_h1_hi_sel;
        s2_w1_one_q        <= s1_w1_one;
        s2_paddr_w_q       <= dtlb_paddr_w_i;
        s2_vaddr_q         <= s1_vaddr_full;
        s2_is_store_amo_q  <= s1_is_store_amo_q;
        s2_wdata_q         <= s1_wdata_q;
        s2_orig_wdata_q    <= s1_orig_wdata_q;
      end
      if (s1_accept_rdy) begin
        s1_is_sc_q        <= (req_op_i[7:4] == `AMO_SC);
        s1_is_amo_any_q   <= req_is_amo_any;
        s1_is_cbo_q       <= req_is_cbo;
        s1_cbo_op_q       <= req_cbo_op_enc;
        s1_is_store_amo_q <= req_is_cbo ? 1'b0 : req_is_st_amo;
        s1_misaligned_q   <= calc_misaligned;
        s1_pc_q           <= req_pc_i;
        s1_op_q           <= req_op_i;
        s1_byte_en_q      <= calc_byte_en;
        s1_rd_q           <= req_rd_i;
        s1_rd_gpr_nz_q    <= (req_op_i[7:4] != `AMO_FP) && !req_is_cbo && (req_rd_i != 5'd0);
        s1_vaddr_w_q      <= calc_vaddr[VADDR_WIDTH-1:2];
        s1_addr_lsb_q     <= calc_vaddr[2:0];
        s1_wdata_q        <= calc_aligned_wdata;
        s1_orig_wdata_q   <= req_wdata_i;
      end

      // Single-LUT3 control flip-flops on l1d_resp_valid_i
      res_valid_q      <= l1d_resp_valid_i ? res_val_if_l1d_resp  : res_val_if_no_l1d_resp;
      buf_valid_q      <= l1d_resp_valid_i ? buf_val_if_l1d_resp  : buf_val_if_no_l1d_resp;
      buf_writes_fpr_q <= !s1_has_exc && !s2_unc_err && fpr_wb_en &&
                          (s2_is_uncached_q ? uncached_resp_valid_i : l1d_resp_valid_i);
      agu_state_q      <= l1d_resp_valid_i ? state_if_l1d_resp    : state_if_no_l1d_resp;

      if (s2_valid_q && snoop_s2_hit) begin
        s2_snoop_hit_q <= 1'b1;
      end else if (s2_load_en) begin
        s2_snoop_hit_q <= snoop_s1_hit;
      end

      // Unconditional D-input updates for s2 control FFs (avoids late dtlb_hit_i -> CE setup penalty)
      s2_valid_q             <= ((agu_state_q == S_AGU_IDLE) && s2_valid_q) ? !resp_valid_in : s1_launch_s2;
      s2_wait_q              <= ((agu_state_q == S_AGU_IDLE) && s2_valid_q) ? !resp_valid_in :
                                (s1_launch_s2 && (is_uncached || s1_is_alu_amo));
      s2_uncached_req_sent_q <= ((agu_state_q == S_AGU_IDLE) && s2_valid_q && !resp_valid_in) ?
                                (s2_uncached_req_sent_q || (s2_is_uncached_q && uncached_req_ready_i)) : 1'b0;

      case (agu_state_q)
        S_AGU_IDLE: begin
          if (sc_failed_q) begin
            sc_failed_q <= 1'b0;
          end

          if (s2_load_en) begin
            amo_wdata_q <= s1_wdata_q;
          end

          if (s1_valid_q) begin
            if (s1_clear_now) begin
              s1_valid_q    <= 1'b0;
              s1_l1d_elig_q <= 1'b0;
              s1_wait_q     <= 1'b0;
            end else begin
              s1_wait_q <= 1'b1;
            end
          end else if (s1_accept_rdy && req_valid_i) begin
            s1_valid_q    <= 1'b1;
            s1_l1d_elig_q <= (req_op_i[7:4] != `AMO_SC) && !req_is_cbo && !calc_misaligned;
            s1_wait_q     <= (req_op_i[7:4] != `AMO_NONE && req_op_i[7:4] != `AMO_LR && req_op_i[7:4] != `AMO_FP);
          end else begin
            s1_l1d_elig_q <= 1'b0;
            s1_wait_q     <= 1'b0;
          end
        end

        S_AGU_SC: begin
          if (!sc_match) begin
            sc_failed_q    <= 1'b1;
          end else if (l1d_req_ready_i) begin
            sc_success_q   <= 1'b1;
            amo_req_sent_q <= 1'b1;
          end
        end

        S_AGU_ALU: begin
          amo_wdata_q    <= amo_wdata_aligned;
          amo_req_sent_q <= 1'b0;
        end

        S_AGU_STORE: begin
          if (l1d_resp_valid_i) begin
            amo_req_sent_q <= 1'b0;
            sc_success_q   <= 1'b0;
          end else if (!amo_req_sent_q && l1d_req_ready_i) begin
            amo_req_sent_q <= 1'b1;
          end
        end
      endcase
    end
  end

  // Avoid unused warnings
  wire _unused = &{1'b0, dtlb_fault_i, l1d_miss_stall_i, 1'b0};

`ifndef SYNTHESIS
`ifndef DISABLE_EQ_MON
  wire eq_l1d_req_valid_ref = l1d_non_s1_req || (s1_l1d_elig_q && dtlb_hit_i && !dtlb_fault_i && !is_uncached);
  wire eq_s1_launch_s2_ref  = (agu_state_q == S_AGU_IDLE) && !s2_valid_q && !cbo_active_q && s1_l1d_elig_q &&
                              dtlb_hit_i && !dtlb_fault_i && !s1_unc_amo_fault && (is_uncached || l1d_req_ready_i);
  wire eq_s1_clear_now_ref  = !s2_valid_q && !cbo_active_q &&
                              (s1_misaligned_q || (dtlb_hit_i && (dtlb_fault_i || !s1_l1d_elig_q || is_uncached || l1d_req_ready_i)));
  wire [1:0] eq_state_idle_no_s2_ref = (s1_valid_q && s1_is_sc && !s1_misaligned_q && dtlb_hit_i && !dtlb_fault_i && !is_uncached)
                                       ? S_AGU_SC : S_AGU_IDLE;
  reg [63:0] eq_agu_checks_q;
  reg [63:0] eq_agu_mismatches_q;
  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      eq_agu_checks_q     <= 64'd0;
      eq_agu_mismatches_q <= 64'd0;
    end else begin
      eq_agu_checks_q <= eq_agu_checks_q + 64'd1;
      if (s1_l1d_elig_q && !dtlb_lookup_valid_o) begin
        eq_agu_mismatches_q <= eq_agu_mismatches_q + 64'd1;
        $display("ERROR [agu_eu] invariant violated: s1_l1d_elig_q=1 with dtlb_lookup_valid_o=0");
        $fatal(1, "agu_eu s1_l1d_elig_q invariant failed");
      end
      if (l1d_req_valid_o !== eq_l1d_req_valid_ref) begin
        eq_agu_mismatches_q <= eq_agu_mismatches_q + 64'd1;
        $display("ERROR [agu_eu] l1d_req_valid_o mismatch: got=%b ref=%b", l1d_req_valid_o, eq_l1d_req_valid_ref);
        $fatal(1, "agu_eu l1d_req_valid_o equivalence monitor failed");
      end
      if (s1_launch_s2 !== eq_s1_launch_s2_ref) begin
        eq_agu_mismatches_q <= eq_agu_mismatches_q + 64'd1;
        $display("ERROR [agu_eu] s1_launch_s2 mismatch: got=%b ref=%b", s1_launch_s2, eq_s1_launch_s2_ref);
        $fatal(1, "agu_eu s1_launch_s2 equivalence monitor failed");
      end
      if (s1_clear_now !== eq_s1_clear_now_ref) begin
        eq_agu_mismatches_q <= eq_agu_mismatches_q + 64'd1;
        $display("ERROR [agu_eu] s1_clear_now mismatch: got=%b ref=%b", s1_clear_now, eq_s1_clear_now_ref);
        $fatal(1, "agu_eu s1_clear_now equivalence monitor failed");
      end
      if (state_idle_no_s2 !== eq_state_idle_no_s2_ref) begin
        eq_agu_mismatches_q <= eq_agu_mismatches_q + 64'd1;
        $display("ERROR [agu_eu] state_idle_no_s2 mismatch: got=%b ref=%b", state_idle_no_s2, eq_state_idle_no_s2_ref);
        $fatal(1, "agu_eu state_idle_no_s2 equivalence monitor failed");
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
