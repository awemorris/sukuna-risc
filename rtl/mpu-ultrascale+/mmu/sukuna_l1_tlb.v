// ============================================================================
// Micro L1-TLB (8 Entries, Fully Associative CAM) (Verilog 2005)
// Complies with design-rule.md
// 1-cycle latency virtual-to-physical address translation per hart
// Word-aligned interface (bits [1:0] omitted)
// Supports Bare Mode and RISC-V Sv39 Paging with 4KB, 2MB, and 1GB pages
// ============================================================================

`include "sukuna_defines.vh"

module sukuna_l1_tlb #(
  parameter NUM_ENTRIES = `L1_TLB_ENTRIES,
  parameter VADDR_WIDTH = `VADDR_WIDTH,
  parameter PADDR_WIDTH = `PADDR_WIDTH,
  parameter IS_ITLB     = 0,
  parameter [PADDR_WIDTH-1:0] DDR_BASE = `SUKUNA_DDR_BASE,
  parameter [PADDR_WIDTH-1:0] DDR_END  = `SUKUNA_DDR_END
)(
  input  wire                   clk_i,
  input  wire                   rst_ni,

  // SATP & Effective Privilege / Status
  input  wire [3:0]             satp_mode_i,      // 0: Bare, 8: Sv39
  input  wire [15:0]            satp_asid_i,      // Current ASID
  input  wire [1:0]             priv_mode_i,      // Effective priv (ITLB: priv, DTLB: MPRV?MPP:priv)
  input  wire                   mstatus_sum_i,    // S-mode can access U-mode data pages
  input  wire                   mstatus_mxr_i,    // Execute-only pages are readable

  // Pipeline Translation Interface (Word-aligned: bits [1:0] omitted)
  input  wire                   lookup_valid_i,
  input  wire                   lookup_valid_nostall_i,
  input  wire                   is_store_i,       // DTLB: 1 for Store/AMO/SC, 0 for Load/LR
  input  wire [VADDR_WIDTH-1:2] vaddr_w_i,
  output wire                   hit_o,
  output wire [PADDR_WIDTH-1:2] paddr_w_o,
  output wire                   is_uncached_o,
  output wire                   cached_ok_o,
  output wire                   fetch_ok_o,
  output wire                   page_fault_o,
  output wire                   acc_fault_o,

  // L2-TLB Refill Interface (on L1 miss)
  output wire                   refill_req_o,
  output wire [1:0]             refill_req_id_o,
  output wire [VADDR_WIDTH-1:2] refill_vaddr_w_o,
  input  wire                   refill_resp_valid_i,
  input  wire [1:0]             refill_resp_id_i,
  input  wire [3:0]             refill_resp_satp_mode_i,
  input  wire [15:0]            refill_resp_asid_i,
  input  wire [PADDR_WIDTH-1:2] refill_paddr_w_i,
  input  wire [6:0]             refill_perm_i,    // {D, A, G, U, X, W, R}
  input  wire                   refill_fault_i,
  input  wire                   refill_acc_fault_i,

  // Flush Interface (SFENCE.VMA)
  input  wire                   flush_i
);

  // --------------------------------------------------------------------------
  // CAM Entry Storage (4 Entries; faults are NEVER cached in CAM!)
  // --------------------------------------------------------------------------
  reg [NUM_ENTRIES-1:0]      entry_valid_q;     /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  // Pre-registered per-entry valid-and-ASID/Global match & DDR PMA attribute
  reg [NUM_ENTRIES-1:0]      entry_asid_match_q;
  reg [NUM_ENTRIES-1:0]      entry_is_ddr_q;

  wire [PADDR_WIDTH-1:0]     refill_pa_full = {refill_paddr_w_i, 2'b00};
  wire                       refill_is_ddr  = (refill_pa_full >= DDR_BASE) && (refill_pa_full < DDR_END);

  localparam CAM_ENTRY_WIDTH = 27 + (PADDR_WIDTH-12) + 16 + 7;
  localparam CAM_S0_W = CAM_ENTRY_WIDTH / 4;
  localparam CAM_S1_W = (CAM_ENTRY_WIDTH - CAM_S0_W) / 3;
  localparam CAM_S2_W = (CAM_ENTRY_WIDTH - CAM_S0_W - CAM_S1_W) / 2;
  localparam CAM_S3_W = CAM_ENTRY_WIDTH - CAM_S0_W - CAM_S1_W - CAM_S2_W;
  wire [CAM_ENTRY_WIDTH-1:0] cam_entry_rdata [0:NUM_ENTRIES-1];
  wire [NUM_ENTRIES-1:0]     cam_entry_wen;
  wire [NUM_ENTRIES-1:0]     cam_entry_wen_s0;
  wire [NUM_ENTRIES-1:0]     cam_entry_wen_s1;
  wire [NUM_ENTRIES-1:0]     cam_entry_wen_s2;
  wire [NUM_ENTRIES-1:0]     cam_entry_wen_s3;
  wire                       refill_resp_mode_ok = (refill_resp_satp_mode_i != 4'd0) &&
                                                   (refill_resp_satp_mode_i == satp_mode_i);
  // A translation is installed even if satp.ASID has changed since the walk:
  // the entry keeps the walk's ASID and only its ASID match flag is clear. This
  // keeps the 16-bit ASID compare out of the entry write enables. A fault is
  // only held for the ASID that walked
  wire                       refill_resp_asid_cur = (refill_resp_asid_i == satp_asid_i);
  wire                       refill_resp_satp_ok = refill_resp_mode_ok && refill_resp_asid_cur;
  wire [CAM_ENTRY_WIDTH-1:0] cam_entry_wdata = {pending_vaddr_w_q[38:12], refill_paddr_w_i[PADDR_WIDTH-1:12],
                                                refill_resp_asid_i, refill_perm_i};

  wire [26:0]                 entry_vpn_q   [0:NUM_ENTRIES-1];
  wire [PADDR_WIDTH-13:0]     entry_ppn_q   [0:NUM_ENTRIES-1];
  wire [15:0]                 entry_asid_q  [0:NUM_ENTRIES-1];
  wire [6:0]                  entry_perm_q  [0:NUM_ENTRIES-1];

  localparam PTR_BITS = (NUM_ENTRIES <= 2) ? 1 :
                        (NUM_ENTRIES <= 4) ? 2 : 3;

  // Latch refill request address, tag ID, & transient uncached fault hold
  reg [PTR_BITS-1:0]         repl_ptr_q;
  reg [VADDR_WIDTH-1:2]      pending_vaddr_w_q;
  reg                        refill_busy_q;
  reg [1:0]                  refill_id_q;
  reg [VADDR_WIDTH-1:2]      refill_vaddr_w_q;
  reg                        refill_fault_hold_q;
  reg                        refill_acc_fault_hold_q;
  reg [3:0]                  refill_fault_mode_q;
  reg [15:0]                 refill_fault_asid_q;
  wire                       refill_id_ok = (refill_resp_id_i == refill_id_q);
  (* keep = "true" *) wire   cam_install_pre_k = refill_busy_q && refill_id_ok && !refill_fault_i && refill_resp_mode_ok;

  genvar ge;
  generate
    for (ge = 0; ge < NUM_ENTRIES; ge = ge + 1) begin : gen_cam_entries
      wire [CAM_S0_W-1:0] cam_q_s0;
      wire [CAM_S1_W-1:0] cam_q_s1;
      wire [CAM_S2_W-1:0] cam_q_s2;
      wire [CAM_S3_W-1:0] cam_q_s3;

      // Only install NON-FAULTING Sv39 translations matching the active request ID & grant-captured MODE
      assign cam_entry_wen[ge] = refill_resp_valid_i && cam_install_pre_k &&
                                 (repl_ptr_q == ge[PTR_BITS-1:0]);

      (* dont_touch = "true" *) sukuna_l1_tlb_cam_ce_lut #(
        .PTR_BITS(PTR_BITS),
        .ENTRY_ID(ge[PTR_BITS-1:0])
      ) u_cam_ce_s0 (
        .resp_vld_i(refill_resp_valid_i),
        .pre_i     (cam_install_pre_k),
        .ptr_i     (repl_ptr_q),
        .o         (cam_entry_wen_s0[ge])
      );
      (* dont_touch = "true" *) sukuna_l1_tlb_cam_ce_lut #(
        .PTR_BITS(PTR_BITS),
        .ENTRY_ID(ge[PTR_BITS-1:0])
      ) u_cam_ce_s1 (
        .resp_vld_i(refill_resp_valid_i),
        .pre_i     (cam_install_pre_k),
        .ptr_i     (repl_ptr_q),
        .o         (cam_entry_wen_s1[ge])
      );
      (* dont_touch = "true" *) sukuna_l1_tlb_cam_ce_lut #(
        .PTR_BITS(PTR_BITS),
        .ENTRY_ID(ge[PTR_BITS-1:0])
      ) u_cam_ce_s2 (
        .resp_vld_i(refill_resp_valid_i),
        .pre_i     (cam_install_pre_k),
        .ptr_i     (repl_ptr_q),
        .o         (cam_entry_wen_s2[ge])
      );
      (* dont_touch = "true" *) sukuna_l1_tlb_cam_ce_lut #(
        .PTR_BITS(PTR_BITS),
        .ENTRY_ID(ge[PTR_BITS-1:0])
      ) u_cam_ce_s3 (
        .resp_vld_i(refill_resp_valid_i),
        .pre_i     (cam_install_pre_k),
        .ptr_i     (repl_ptr_q),
        .o         (cam_entry_wen_s3[ge])
      );

      am_reg_wide #(
        .W       (CAM_S0_W),
        .RST_DATA(1)
      ) u_cam_entry_s0 (
        .clk  (clk_i),
        .rst_n(rst_ni),
        .en   (cam_entry_wen_s0[ge]),
        .d    (cam_entry_wdata[0 +: CAM_S0_W]),
        .q    (cam_q_s0)
      );
      am_reg_wide #(
        .W       (CAM_S1_W),
        .RST_DATA(1)
      ) u_cam_entry_s1 (
        .clk  (clk_i),
        .rst_n(rst_ni),
        .en   (cam_entry_wen_s1[ge]),
        .d    (cam_entry_wdata[CAM_S0_W +: CAM_S1_W]),
        .q    (cam_q_s1)
      );
      am_reg_wide #(
        .W       (CAM_S2_W),
        .RST_DATA(1)
      ) u_cam_entry_s2 (
        .clk  (clk_i),
        .rst_n(rst_ni),
        .en   (cam_entry_wen_s2[ge]),
        .d    (cam_entry_wdata[CAM_S0_W+CAM_S1_W +: CAM_S2_W]),
        .q    (cam_q_s2)
      );
      am_reg_wide #(
        .W       (CAM_S3_W),
        .RST_DATA(1)
      ) u_cam_entry_s3 (
        .clk  (clk_i),
        .rst_n(rst_ni),
        .en   (cam_entry_wen_s3[ge]),
        .d    (cam_entry_wdata[CAM_S0_W+CAM_S1_W+CAM_S2_W +: CAM_S3_W]),
        .q    (cam_q_s3)
      );

      assign cam_entry_rdata[ge] = {cam_q_s3, cam_q_s2, cam_q_s1, cam_q_s0};

      assign entry_vpn_q[ge]   = cam_entry_rdata[ge][CAM_ENTRY_WIDTH-1 : CAM_ENTRY_WIDTH-27];
      assign entry_ppn_q[ge]   = cam_entry_rdata[ge][CAM_ENTRY_WIDTH-28 : 23];
      assign entry_asid_q[ge]  = cam_entry_rdata[ge][22:7];
      assign entry_perm_q[ge]  = cam_entry_rdata[ge][6:0]; // {D, A, G, U, X, W, R}
    end
  endgenerate

  // --------------------------------------------------------------------------
  // Common Address & Mode Signals
  // --------------------------------------------------------------------------
  // Sv39 requires virtual address bits [63:38] to be sign-extended from bit 38
  wire [63:0] vaddr_full = {vaddr_w_i, 2'b00};
  wire        canonical_ok = (vaddr_full[63:38] == {26{vaddr_full[38]}});
  wire fh_asid_lo_eq = (satp_asid_i[7:0]  == refill_fault_asid_q[7:0]);
  wire fh_asid_hi_eq = (satp_asid_i[15:8] == refill_fault_asid_q[15:8]);
  wire fh_satp_eq    = (satp_mode_i == refill_fault_mode_q) && fh_asid_lo_eq && fh_asid_hi_eq;

  wire [PADDR_WIDTH-1:0] bare_pa_full = {vaddr_w_i[PADDR_WIDTH-1:2], 2'b00};
  wire                   bare_is_ddr  = (bare_pa_full >= DDR_BASE) && (bare_pa_full < DDR_END);

  wire                   is_bare;
  wire                   fault_hold_match;
  wire [NUM_ENTRIES-1:0] match_vec;
  wire [NUM_ENTRIES-1:0] match_fault_vec;
  wire [PADDR_WIDTH-13:0] entry_paddr_hi [0:NUM_ENTRIES-1];
  wire [PADDR_WIDTH-13:0] final_paddr_hi;
  wire                   hit_core;
  wire                   hit_w;
  wire                   cached_ok_w;
  wire                   fetch_ok_w;
  wire                   page_fault_w;
  wire                   dtlb_refill_id_en;
  wire                   dtlb_refill_busy_d;

  genvar i, s, pb;
  generate
    for (i = 0; i < NUM_ENTRIES; i = i + 1) begin : gen_entry_ppn
      assign entry_paddr_hi[i] = entry_ppn_q[i];
    end
  endgenerate

  // --------------------------------------------------------------------------
  // CAM Compare, PPN Mux, & Sequential Refill Control
  // ITLB keeps the compact 24+3 VPN compare; DTLB splits the 3-bit-group
  // compare per PPN slice and pre-reduces refill control into one LUT6.
  // --------------------------------------------------------------------------
  generate
    if (IS_ITLB != 0) begin : gen_itlb
      (* max_fanout = 16 *) wire is_bare_i = (satp_mode_i == 4'd0) || (priv_mode_i == 2'b11);
      assign is_bare = is_bare_i;

      wire fh_vpn_lo_eq = (vaddr_w_i[25:12] == pending_vaddr_w_q[25:12]);
      wire fh_vpn_hi_eq = (vaddr_w_i[38:26] == pending_vaddr_w_q[38:26]);
      assign fault_hold_match = refill_fault_hold_q && fh_vpn_lo_eq && fh_vpn_hi_eq && fh_satp_eq;

      (* max_fanout = 8 *) wire [NUM_ENTRIES-1:0] match_vec_i;
      wire [NUM_ENTRIES-1:0] vpn_lo_eq_vec;
      wire [NUM_ENTRIES-1:0] entry_base_ok_vec;
      wire [NUM_ENTRIES-1:0] entry_ddr_pre;
      wire [NUM_ENTRIES-1:0] entry_flt_pre;

      for (i = 0; i < NUM_ENTRIES; i = i + 1) begin : gen_cam
        wire vpn_lo_eq     = (entry_vpn_q[i][23:0]  == vaddr_full[35:12]);
        wire vpn_hi_eq     = (entry_vpn_q[i][26:24] == vaddr_full[38:36]);
        wire entry_base_ok = entry_asid_match_q[i] && vpn_hi_eq;

        // Parallel per-entry ITLB permission check: {D(6), A(5), G(4), U(3), X(2), W(1), R(0)}
        wire e_priv_bad   = (priv_mode_i == 2'b00) ? !entry_perm_q[i][3] : entry_perm_q[i][3];
        wire e_perm_fault = !entry_perm_q[i][5] || !entry_perm_q[i][2] || e_priv_bad;

        assign vpn_lo_eq_vec[i]     = vpn_lo_eq;
        assign entry_base_ok_vec[i] = entry_base_ok;
        assign entry_ddr_pre[i]     = entry_base_ok && entry_is_ddr_q[i];
        assign entry_flt_pre[i]     = entry_base_ok && e_perm_fault;
        assign match_vec_i[i]       = entry_base_ok && vpn_lo_eq;
        assign match_fault_vec[i]   = match_vec_i[i] && e_perm_fault;
      end

      assign match_vec = match_vec_i;
      wire tlb_hit_i;

      if (NUM_ENTRIES == 4) begin : gen_ppn_4e
        wire [PADDR_WIDTH-13:0] ppn_pair01 = ({(PADDR_WIDTH-12){match_vec_i[0]}} & entry_paddr_hi[0]) |
                                             ({(PADDR_WIDTH-12){match_vec_i[1]}} & entry_paddr_hi[1]);
        wire [PADDR_WIDTH-13:0] ppn_pair23 = ({(PADDR_WIDTH-12){match_vec_i[2]}} & entry_paddr_hi[2]) |
                                             ({(PADDR_WIDTH-12){match_vec_i[3]}} & entry_paddr_hi[3]);
        assign final_paddr_hi = is_bare_i ? vaddr_w_i[PADDR_WIDTH-1:12] : (ppn_pair01 | ppn_pair23);
      end else begin : gen_ppn_ne
        reg [PADDR_WIDTH-13:0] hit_paddr_hi_r;
        integer k;
        always @(*) begin
          hit_paddr_hi_r = {(PADDR_WIDTH-12){1'b0}};
          for (k = 0; k < NUM_ENTRIES; k = k + 1) begin
            if (match_vec_i[k]) begin
              hit_paddr_hi_r = hit_paddr_hi_r | entry_paddr_hi[k];
            end
          end
        end
        assign final_paddr_hi = is_bare_i ? vaddr_w_i[PADDR_WIDTH-1:12] : hit_paddr_hi_r;
      end

      wire bare_ok_i = is_bare_i && bare_is_ddr;
      wire sv39_en_i = !is_bare_i && canonical_ok && !fault_hold_match;
      if (NUM_ENTRIES == 4) begin : gen_itlb_4e
        wire c_hit_01;
        wire c_hit_23;
        wire c_flt_01;
        wire c_flt_23;
        (* dont_touch = "true" *) sukuna_l1_tlb_pair4_lut u_c_hit_01 (
          .p0(entry_base_ok_vec[0]),
          .v0(vpn_lo_eq_vec[0]),
          .p1(entry_base_ok_vec[1]),
          .v1(vpn_lo_eq_vec[1]),
          .o (c_hit_01)
        );
        (* dont_touch = "true" *) sukuna_l1_tlb_pair4_lut u_c_hit_23 (
          .p0(entry_base_ok_vec[2]),
          .v0(vpn_lo_eq_vec[2]),
          .p1(entry_base_ok_vec[3]),
          .v1(vpn_lo_eq_vec[3]),
          .o (c_hit_23)
        );
        (* dont_touch = "true" *) sukuna_l1_tlb_pair4_lut u_c_flt_01 (
          .p0(entry_flt_pre[0]),
          .v0(vpn_lo_eq_vec[0]),
          .p1(entry_flt_pre[1]),
          .v1(vpn_lo_eq_vec[1]),
          .o (c_flt_01)
        );
        (* dont_touch = "true" *) sukuna_l1_tlb_pair4_lut u_c_flt_23 (
          .p0(entry_flt_pre[2]),
          .v0(vpn_lo_eq_vec[2]),
          .p1(entry_flt_pre[3]),
          .v1(vpn_lo_eq_vec[3]),
          .o (c_flt_23)
        );

        assign tlb_hit_i = c_hit_01 || c_hit_23;

        (* keep = "true" *) wire hit_other_i   = is_bare_i || !canonical_ok || fault_hold_match;
        (* keep = "true" *) wire pf_en_i       = lookup_valid_nostall_i && !is_bare_i;
        (* keep = "true" *) wire pf_other_i    = !canonical_ok || fault_hold_match;
        (* keep = "true" *) wire early_ok_bare = lookup_valid_nostall_i && is_bare_i;
        (* keep = "true" *) wire early_ok_sv39 = lookup_valid_nostall_i && !is_bare_i &&
                                                 canonical_ok && !fault_hold_match;

        assign hit_core = hit_other_i || tlb_hit_i;

        (* dont_touch = "true" *) sukuna_l1_tlb_hit2_lut u_itlb_hit_o (
          .en_i   (lookup_valid_nostall_i),
          .other_i(hit_other_i),
          .m0     (c_hit_01),
          .m1     (c_hit_23),
          .o      (hit_w)
        );
        (* dont_touch = "true" *) sukuna_l1_tlb_hit2_lut u_itlb_pf_o (
          .en_i   (pf_en_i),
          .other_i(pf_other_i),
          .m0     (c_flt_01),
          .m1     (c_flt_23),
          .o      (page_fault_w)
        );
        (* dont_touch = "true" *) sukuna_l1_tlb_fok_lut u_itlb_fok_o (
          .bare_i(early_ok_bare),
          .sv39_i(early_ok_sv39),
          .h01_i (c_hit_01),
          .h23_i (c_hit_23),
          .f01_i (c_flt_01),
          .f23_i (c_flt_23),
          .o     (fetch_ok_w)
        );

        wire c_ddr_01 = (entry_ddr_pre[0] && vpn_lo_eq_vec[0]) || (entry_ddr_pre[1] && vpn_lo_eq_vec[1]);
        wire c_ddr_23 = (entry_ddr_pre[2] && vpn_lo_eq_vec[2]) || (entry_ddr_pre[3] && vpn_lo_eq_vec[3]);
        assign cached_ok_w = bare_ok_i || (sv39_en_i && (c_ddr_01 || c_ddr_23) && !(c_flt_01 || c_flt_23));
      end else begin : gen_itlb_ne
        assign tlb_hit_i    = |match_vec_i;
        assign hit_core     = is_bare_i || tlb_hit_i || !canonical_ok || fault_hold_match;
        assign hit_w        = lookup_valid_nostall_i && hit_core;
        assign page_fault_w = lookup_valid_nostall_i && !is_bare_i &&
                              (!canonical_ok || fault_hold_match || (|match_fault_vec));
        assign fetch_ok_w   = hit_w && !page_fault_w;
        wire c_ddr = |(entry_ddr_pre & vpn_lo_eq_vec);
        wire c_flt = |(entry_flt_pre & vpn_lo_eq_vec);
        assign cached_ok_w = bare_ok_i || (sv39_en_i && c_ddr && !c_flt);
      end

      assign dtlb_refill_id_en  = 1'b0;
      assign dtlb_refill_busy_d = 1'b0;

      integer ei_i;
      always @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni) begin
          entry_valid_q           <= {NUM_ENTRIES{1'b0}};
          entry_asid_match_q      <= {NUM_ENTRIES{1'b0}};
          entry_is_ddr_q          <= {NUM_ENTRIES{1'b0}};
          repl_ptr_q              <= {PTR_BITS{1'b0}};
          pending_vaddr_w_q       <= {(VADDR_WIDTH-2){1'b0}};
          refill_busy_q           <= 1'b0;
          refill_id_q             <= 2'd0;
          refill_vaddr_w_q        <= {(VADDR_WIDTH-2){1'b0}};
          refill_fault_hold_q     <= 1'b0;
          refill_acc_fault_hold_q <= 1'b0;
          refill_fault_mode_q     <= 4'd0;
          refill_fault_asid_q     <= 16'd0;
        end else begin
          for (ei_i = 0; ei_i < NUM_ENTRIES; ei_i = ei_i + 1) begin
            if (cam_entry_wen[ei_i]) begin
              entry_asid_match_q[ei_i] <= refill_perm_i[4] || refill_resp_asid_cur;
              entry_is_ddr_q[ei_i]     <= refill_is_ddr;
            end else begin
              entry_asid_match_q[ei_i] <= entry_valid_q[ei_i] && (entry_perm_q[ei_i][4] || (entry_asid_q[ei_i] == satp_asid_i));
            end
          end

          if (refill_busy_q) begin
            refill_acc_fault_hold_q <= refill_acc_fault_i;
            refill_fault_mode_q     <= refill_resp_satp_mode_i;
            refill_fault_asid_q     <= refill_resp_asid_i;
          end

          if (flush_i) begin
            entry_valid_q           <= {NUM_ENTRIES{1'b0}};
            entry_asid_match_q      <= {NUM_ENTRIES{1'b0}};
            refill_busy_q           <= 1'b0;
            refill_id_q             <= refill_id_q + 2'd1;
            refill_fault_hold_q     <= 1'b0;
          end else begin
            if (lookup_valid_i && refill_fault_hold_q) begin
              refill_fault_hold_q     <= 1'b0;
            end

            if (!refill_busy_q && !refill_fault_hold_q) begin
              pending_vaddr_w_q <= vaddr_w_i;
              refill_vaddr_w_q  <= vaddr_w_i;
            end

            if (lookup_valid_i && !is_bare_i && !tlb_hit_i && canonical_ok && !refill_fault_hold_q && !refill_busy_q) begin
              refill_busy_q       <= 1'b1;
              refill_id_q         <= refill_id_q + 2'd1;
              refill_fault_hold_q <= 1'b0;
            end

            if (refill_resp_valid_i && refill_busy_q && refill_id_ok) begin
              refill_busy_q <= 1'b0;
              if (refill_fault_i) begin
                if (refill_resp_satp_ok) begin
                  refill_fault_hold_q     <= 1'b1;
                end
              end else if (refill_resp_mode_ok) begin
                entry_valid_q[repl_ptr_q] <= 1'b1;
                repl_ptr_q                <= repl_ptr_q + 1'b1;
              end
            end
          end
        end
      end
    end else begin : gen_dtlb
      (* max_fanout = 8 *) wire is_bare_d = (satp_mode_i == 4'd0) || (priv_mode_i == 2'b11);
      assign is_bare = is_bare_d;

      // Uncached PTW fault delivery (3-level 3-bit-group VPN compare)
      (* keep = "true" *) wire fh_g0 = (vaddr_w_i[14:12] == pending_vaddr_w_q[14:12]);
      (* keep = "true" *) wire fh_g1 = (vaddr_w_i[17:15] == pending_vaddr_w_q[17:15]);
      (* keep = "true" *) wire fh_g2 = (vaddr_w_i[20:18] == pending_vaddr_w_q[20:18]);
      (* keep = "true" *) wire fh_g3 = (vaddr_w_i[23:21] == pending_vaddr_w_q[23:21]);
      (* keep = "true" *) wire fh_g4 = (vaddr_w_i[26:24] == pending_vaddr_w_q[26:24]);
      (* keep = "true" *) wire fh_g5 = (vaddr_w_i[29:27] == pending_vaddr_w_q[29:27]);
      (* keep = "true" *) wire fh_g6 = (vaddr_w_i[32:30] == pending_vaddr_w_q[32:30]);
      (* keep = "true" *) wire fh_g7 = (vaddr_w_i[35:33] == pending_vaddr_w_q[35:33]);
      (* keep = "true" *) wire fh_g8 = (vaddr_w_i[38:36] == pending_vaddr_w_q[38:36]);
      (* keep = "true" *) wire fh_vpn_a = fh_g0 && fh_g1 && fh_g2 && fh_g3 && fh_g4;
      (* keep = "true" *) wire fh_vpn_b = fh_g5 && fh_g6 && fh_g7 && fh_g8;
      assign fault_hold_match = refill_fault_hold_q && fh_vpn_a && fh_vpn_b && fh_satp_eq;

      localparam PPN_W  = PADDR_WIDTH - 12;
      localparam PPN_S0 = PPN_W / 4;
      localparam PPN_S1 = (PPN_W - PPN_S0) / 3;
      localparam PPN_S2 = (PPN_W - PPN_S0 - PPN_S1) / 2;

      wire [NUM_ENTRIES-1:0] vpn_a_s [0:3];
      wire [NUM_ENTRIES-1:0] vpn_b_s [0:3];
      wire [NUM_ENTRIES-1:0] vpn_a_ctrl;
      wire [NUM_ENTRIES-1:0] vpn_b_ctrl;
      (* keep = "true" *) wire [NUM_ENTRIES-1:0] match_vec_d;
      wire [NUM_ENTRIES-1:0] e_perm_fault_vec;

      for (i = 0; i < NUM_ENTRIES; i = i + 1) begin : gen_cam
        (* keep = "true" *) wire vpn_g0 = (entry_vpn_q[i][ 2: 0] == vaddr_full[14:12]);
        (* keep = "true" *) wire vpn_g1 = (entry_vpn_q[i][ 5: 3] == vaddr_full[17:15]);
        (* keep = "true" *) wire vpn_g2 = (entry_vpn_q[i][ 8: 6] == vaddr_full[20:18]);
        (* keep = "true" *) wire vpn_g3 = (entry_vpn_q[i][11: 9] == vaddr_full[23:21]);
        (* keep = "true" *) wire vpn_g4 = (entry_vpn_q[i][14:12] == vaddr_full[26:24]);
        (* keep = "true" *) wire vpn_g5 = (entry_vpn_q[i][17:15] == vaddr_full[29:27]);
        (* keep = "true" *) wire vpn_g6 = (entry_vpn_q[i][20:18] == vaddr_full[32:30]);
        (* keep = "true" *) wire vpn_g7 = (entry_vpn_q[i][23:21] == vaddr_full[35:33]);
        (* keep = "true" *) wire vpn_g8 = (entry_vpn_q[i][26:24] == vaddr_full[38:36]);

        for (s = 0; s < 4; s = s + 1) begin : gen_slice
          (* dont_touch = "true" *) sukuna_l1_tlb_and6_lut u_vpn_a (
            .i0(vpn_g0),
            .i1(vpn_g1),
            .i2(vpn_g2),
            .i3(vpn_g3),
            .i4(vpn_g4),
            .i5(entry_asid_match_q[i]),
            .o (vpn_a_s[s][i])
          );
          (* dont_touch = "true" *) sukuna_l1_tlb_and4_lut u_vpn_b (
            .i0(vpn_g5),
            .i1(vpn_g6),
            .i2(vpn_g7),
            .i3(vpn_g8),
            .o (vpn_b_s[s][i])
          );
        end

        (* dont_touch = "true" *) sukuna_l1_tlb_and6_lut u_vpn_a_ctrl (
          .i0(vpn_g0),
          .i1(vpn_g1),
          .i2(vpn_g2),
          .i3(vpn_g3),
          .i4(vpn_g4),
          .i5(entry_asid_match_q[i]),
          .o (vpn_a_ctrl[i])
        );
        (* dont_touch = "true" *) sukuna_l1_tlb_and4_lut u_vpn_b_ctrl (
          .i0(vpn_g5),
          .i1(vpn_g6),
          .i2(vpn_g7),
          .i3(vpn_g8),
          .o (vpn_b_ctrl[i])
        );
        assign match_vec_d[i] = vpn_a_ctrl[i] && vpn_b_ctrl[i];

        // Parallel per-entry DTLB permission check: {D(6), A(5), G(4), U(3), X(2), W(1), R(0)}
        wire e_priv_bad   = (priv_mode_i == 2'b00) ? !entry_perm_q[i][3] : (entry_perm_q[i][3] && !mstatus_sum_i);
        wire e_acc_bad    = is_store_i ? (!entry_perm_q[i][1] || !entry_perm_q[i][6])
                                       : !(entry_perm_q[i][0] || (mstatus_mxr_i && entry_perm_q[i][2]));
        wire e_perm_fault = !entry_perm_q[i][5] || e_priv_bad || e_acc_bad;

        assign e_perm_fault_vec[i] = e_perm_fault;
        assign match_fault_vec[i]  = match_vec_d[i] && e_perm_fault;
      end

      assign match_vec = match_vec_d;
      wire tlb_hit_d = |match_vec_d;

      // Direct 6-input PPN pair LUTs per slice + is_bare merge
      if (NUM_ENTRIES == 4) begin : gen_ppn_4e
        wire [PPN_W-1:0] ppn_pair01;
        wire [PPN_W-1:0] ppn_pair23;

        for (pb = 0; pb < PPN_W; pb = pb + 1) begin : gen_ppn_bit
          localparam integer S_IDX = (pb < PPN_S0) ? 0 :
                                     (pb < PPN_S0 + PPN_S1) ? 1 :
                                     (pb < PPN_S0 + PPN_S1 + PPN_S2) ? 2 : 3;
          (* dont_touch = "true" *) sukuna_l1_tlb_ppn_pair_lut u_pair01 (
            .a0_i(vpn_a_s[S_IDX][0]),
            .b0_i(vpn_b_s[S_IDX][0]),
            .d0_i(entry_paddr_hi[0][pb]),
            .a1_i(vpn_a_s[S_IDX][1]),
            .b1_i(vpn_b_s[S_IDX][1]),
            .d1_i(entry_paddr_hi[1][pb]),
            .o   (ppn_pair01[pb])
          );
          (* dont_touch = "true" *) sukuna_l1_tlb_ppn_pair_lut u_pair23 (
            .a0_i(vpn_a_s[S_IDX][2]),
            .b0_i(vpn_b_s[S_IDX][2]),
            .d0_i(entry_paddr_hi[2][pb]),
            .a1_i(vpn_a_s[S_IDX][3]),
            .b1_i(vpn_b_s[S_IDX][3]),
            .d1_i(entry_paddr_hi[3][pb]),
            .o   (ppn_pair23[pb])
          );
        end

        assign final_paddr_hi = is_bare_d ? vaddr_w_i[PADDR_WIDTH-1:12] : (ppn_pair01 | ppn_pair23);
      end else begin : gen_ppn_ne
        reg [PADDR_WIDTH-13:0] hit_paddr_hi_r;
        integer k;
        always @(*) begin
          hit_paddr_hi_r = {(PADDR_WIDTH-12){1'b0}};
          for (k = 0; k < NUM_ENTRIES; k = k + 1) begin
            if (match_vec_d[k]) begin
              hit_paddr_hi_r = hit_paddr_hi_r | entry_paddr_hi[k];
            end
          end
        end
        assign final_paddr_hi = is_bare_d ? vaddr_w_i[PADDR_WIDTH-1:12] : hit_paddr_hi_r;
      end

      (* keep = "true" *) wire hit_other_k = is_bare_d || !canonical_ok || fault_hold_match;
      assign hit_core = hit_other_k || tlb_hit_d;
      if (NUM_ENTRIES == 4) begin : gen_hit_4e
        (* dont_touch = "true" *) sukuna_l1_tlb_hit_lut u_hit_o (
          .en_i   (lookup_valid_nostall_i),
          .other_i(hit_other_k),
          .m0     (match_vec_d[0]),
          .m1     (match_vec_d[1]),
          .m2     (match_vec_d[2]),
          .m3     (match_vec_d[3]),
          .o      (hit_w)
        );
      end else begin : gen_hit_ne
        assign hit_w = lookup_valid_nostall_i && hit_core;
      end

      wire bare_ok_d = is_bare_d && bare_is_ddr;
      wire sv39_en_d = !is_bare_d && canonical_ok && !fault_hold_match;
      if (NUM_ENTRIES == 4) begin : gen_cached_ok_4e
        wire c_ddr_01 = (match_vec_d[0] && entry_is_ddr_q[0]) || (match_vec_d[1] && entry_is_ddr_q[1]);
        wire c_ddr_23 = (match_vec_d[2] && entry_is_ddr_q[2]) || (match_vec_d[3] && entry_is_ddr_q[3]);
        wire c_flt_01 = (match_vec_d[0] && e_perm_fault_vec[0]) || (match_vec_d[1] && e_perm_fault_vec[1]);
        wire c_flt_23 = (match_vec_d[2] && e_perm_fault_vec[2]) || (match_vec_d[3] && e_perm_fault_vec[3]);
        assign cached_ok_w = bare_ok_d || (sv39_en_d && (c_ddr_01 || c_ddr_23) && !(c_flt_01 || c_flt_23));
      end else begin : gen_cached_ok_ne
        wire c_ddr = |(match_vec_d & entry_is_ddr_q);
        wire c_flt = |match_fault_vec;
        assign cached_ok_w = bare_ok_d || (sv39_en_d && c_ddr && !c_flt);
      end

      // Pre-reduced refill trigger conditions combined with match_vec in one LUT6
      (* keep = "true" *) wire refill_pre_k       = lookup_valid_i && !is_bare_d && canonical_ok &&
                                                    !refill_fault_hold_q && !refill_busy_q;
      (* keep = "true" *) wire refill_start_pre_k = !flush_i && refill_pre_k;
      (* keep = "true" *) wire refill_busy_keep_k = !flush_i && refill_busy_q &&
                                                    !(refill_resp_valid_i && refill_id_ok);

      wire refill_id_en;
      wire refill_busy_d;
      if (NUM_ENTRIES == 4) begin : gen_refill_4e
        (* dont_touch = "true" *) sukuna_l1_tlb_or_nor4_lut u_refill_id_en (
          .or_i(flush_i),
          .en_i(refill_pre_k),
          .m0  (match_vec_d[0]),
          .m1  (match_vec_d[1]),
          .m2  (match_vec_d[2]),
          .m3  (match_vec_d[3]),
          .o   (refill_id_en)
        );
        (* dont_touch = "true" *) sukuna_l1_tlb_or_nor4_lut u_refill_busy_d (
          .or_i(refill_busy_keep_k),
          .en_i(refill_start_pre_k),
          .m0  (match_vec_d[0]),
          .m1  (match_vec_d[1]),
          .m2  (match_vec_d[2]),
          .m3  (match_vec_d[3]),
          .o   (refill_busy_d)
        );
      end else begin : gen_refill_ne
        assign refill_id_en  = flush_i || (refill_pre_k && !tlb_hit_d);
        assign refill_busy_d = refill_busy_keep_k || (refill_start_pre_k && !tlb_hit_d);
      end

      assign page_fault_w = lookup_valid_nostall_i && !is_bare_d &&
                            (!canonical_ok || fault_hold_match || (|match_fault_vec));
      assign fetch_ok_w   = 1'b0;

      assign dtlb_refill_id_en  = refill_id_en;
      assign dtlb_refill_busy_d = refill_busy_d;

      integer ei_d;
      always @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni) begin
          entry_valid_q           <= {NUM_ENTRIES{1'b0}};
          entry_asid_match_q      <= {NUM_ENTRIES{1'b0}};
          entry_is_ddr_q          <= {NUM_ENTRIES{1'b0}};
          repl_ptr_q              <= {PTR_BITS{1'b0}};
          pending_vaddr_w_q       <= {(VADDR_WIDTH-2){1'b0}};
          refill_busy_q           <= 1'b0;
          refill_id_q             <= 2'd0;
          refill_vaddr_w_q        <= {(VADDR_WIDTH-2){1'b0}};
          refill_fault_hold_q     <= 1'b0;
          refill_acc_fault_hold_q <= 1'b0;
          refill_fault_mode_q     <= 4'd0;
          refill_fault_asid_q     <= 16'd0;
        end else begin
          // Update pre-registered per-entry valid-and-ASID/Global match
          for (ei_d = 0; ei_d < NUM_ENTRIES; ei_d = ei_d + 1) begin
            if (cam_entry_wen[ei_d]) begin
              entry_asid_match_q[ei_d] <= refill_perm_i[4] || refill_resp_asid_cur;
              entry_is_ddr_q[ei_d]     <= refill_is_ddr;
            end else begin
              entry_asid_match_q[ei_d] <= entry_valid_q[ei_d] && (entry_perm_q[ei_d][4] || (entry_asid_q[ei_d] == satp_asid_i));
            end
          end

          if (refill_busy_q) begin
            refill_acc_fault_hold_q <= refill_acc_fault_i;
            refill_fault_mode_q     <= refill_resp_satp_mode_i;
            refill_fault_asid_q     <= refill_resp_asid_i;
          end

          refill_busy_q <= refill_busy_d;
          if (refill_id_en) begin
            refill_id_q <= refill_id_q + 2'd1;
          end

          if (flush_i) begin
            entry_valid_q           <= {NUM_ENTRIES{1'b0}};
            entry_asid_match_q      <= {NUM_ENTRIES{1'b0}};
            refill_fault_hold_q     <= 1'b0;
          end else begin
            if (lookup_valid_i && refill_fault_hold_q) begin
              refill_fault_hold_q     <= 1'b0;
            end

            if (!refill_busy_q && !refill_fault_hold_q) begin
              pending_vaddr_w_q <= vaddr_w_i;
              refill_vaddr_w_q  <= vaddr_w_i;
            end

            if (refill_resp_valid_i && refill_busy_q && refill_id_ok) begin
              if (refill_fault_i) begin
                if (refill_resp_satp_ok) begin
                  refill_fault_hold_q     <= 1'b1;
                end
              end else if (refill_resp_mode_ok) begin
                entry_valid_q[repl_ptr_q] <= 1'b1;
                repl_ptr_q                <= repl_ptr_q + 1'b1;
              end
            end
          end
        end
      end

      wire _unused_dtlb = &{1'b0, vpn_a_s[0], vpn_a_s[1], vpn_a_s[2], vpn_a_s[3],
                            vpn_b_s[0], vpn_b_s[1], vpn_b_s[2], vpn_b_s[3], 1'b0};
    end
  endgenerate

  // --------------------------------------------------------------------------
  // Output Assignments
  // --------------------------------------------------------------------------
  assign hit_o            = hit_w;
  assign paddr_w_o        = {final_paddr_hi, vaddr_w_i[11:2]};
  wire   cam_is_ddr       = |(match_vec & entry_is_ddr_q);
  assign is_uncached_o    = !(is_bare ? bare_is_ddr : cam_is_ddr);
  assign cached_ok_o      = cached_ok_w;
  assign fetch_ok_o       = fetch_ok_w;
  assign page_fault_o     = page_fault_w;
  assign acc_fault_o      = lookup_valid_nostall_i && !is_bare && fault_hold_match && refill_acc_fault_hold_q;
  assign refill_req_o     = refill_busy_q;
  assign refill_req_id_o  = refill_id_q;
  assign refill_vaddr_w_o = refill_vaddr_w_q;

  wire _unused_tlb = &{1'b0, mstatus_sum_i, mstatus_mxr_i, is_store_i, hit_core,
                       dtlb_refill_id_en, dtlb_refill_busy_d, 1'b0};

`ifndef SYNTHESIS
  // Software that follows the SFENCE.VMA rules never leaves two entries that
  // translate one page differently. A test that breaks the rules on purpose
  // turns this off with +tlb_alias
  integer ma, mb;
  always @(posedge clk_i) begin
    if (rst_ni && lookup_valid_nostall_i && !is_bare && !$test$plusargs("tlb_alias")) begin
      for (ma = 0; ma < NUM_ENTRIES; ma = ma + 1) begin
        for (mb = ma + 1; mb < NUM_ENTRIES; mb = mb + 1) begin
          if (match_vec[ma] && match_vec[mb] &&
              ((entry_ppn_q[ma] !== entry_ppn_q[mb]) || (entry_perm_q[ma] !== entry_perm_q[mb]))) begin
            $display("ERROR [l1_tlb IS_ITLB=%0d] entries %0d and %0d match vaddr %h: ppn %h/%h perm %b/%b",
                     IS_ITLB, ma, mb, vaddr_full, entry_ppn_q[ma], entry_ppn_q[mb],
                     entry_perm_q[ma], entry_perm_q[mb]);
            $fatal(1, "l1_tlb: entries of one page disagree");
          end
        end
      end
    end
  end

`ifndef DISABLE_EQ_MON
  reg [NUM_ENTRIES-1:0] eq_orig_asid_match_q;
  reg                   eq_orig_acc_fault_hold_q;
  reg [3:0]             eq_orig_fault_mode_q;
  reg [15:0]            eq_orig_fault_asid_q;
  integer eq_ei;
  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      eq_orig_asid_match_q     <= {NUM_ENTRIES{1'b0}};
      eq_orig_acc_fault_hold_q <= 1'b0;
      eq_orig_fault_mode_q     <= 4'd0;
      eq_orig_fault_asid_q     <= 16'd0;
    end else begin
      for (eq_ei = 0; eq_ei < NUM_ENTRIES; eq_ei = eq_ei + 1) begin
        if (cam_entry_wen[eq_ei]) begin
          eq_orig_asid_match_q[eq_ei] <= refill_perm_i[4] || refill_resp_asid_cur;
        end else begin
          eq_orig_asid_match_q[eq_ei] <= entry_perm_q[eq_ei][4] || (entry_asid_q[eq_ei] == satp_asid_i);
        end
      end
      if (flush_i) begin
        eq_orig_asid_match_q     <= {NUM_ENTRIES{1'b0}};
        eq_orig_acc_fault_hold_q <= 1'b0;
      end else begin
        if (lookup_valid_i && refill_fault_hold_q) begin
          eq_orig_acc_fault_hold_q <= 1'b0;
        end
        if (refill_resp_valid_i && refill_busy_q && refill_id_ok && refill_fault_i && refill_resp_satp_ok) begin
          eq_orig_acc_fault_hold_q <= refill_acc_fault_i;
          eq_orig_fault_mode_q     <= refill_resp_satp_mode_i;
          eq_orig_fault_asid_q     <= refill_resp_asid_i;
        end
      end
    end
  end

  wire eq_orig_fault_hold = refill_fault_hold_q && (vaddr_w_i[38:12] == pending_vaddr_w_q[38:12]) && fh_satp_eq;
  wire [NUM_ENTRIES-1:0] eq_orig_match_vec;
  genvar eq_g;
  generate
    for (eq_g = 0; eq_g < NUM_ENTRIES; eq_g = eq_g + 1) begin : gen_eq_cam
      assign eq_orig_match_vec[eq_g] = entry_valid_q[eq_g] && eq_orig_asid_match_q[eq_g] &&
                                       (entry_vpn_q[eq_g] == vaddr_full[38:12]);
    end
  endgenerate

  reg [PADDR_WIDTH-13:0] eq_orig_ppn_or;
  integer eq_k;
  always @(*) begin
    eq_orig_ppn_or = {(PADDR_WIDTH-12){1'b0}};
    for (eq_k = 0; eq_k < NUM_ENTRIES; eq_k = eq_k + 1) begin
      if (eq_orig_match_vec[eq_k]) begin
        eq_orig_ppn_or = eq_orig_ppn_or | entry_paddr_hi[eq_k];
      end
    end
  end
  wire [PADDR_WIDTH-13:0] eq_orig_paddr_hi = is_bare ? vaddr_w_i[PADDR_WIDTH-1:12] : eq_orig_ppn_or;
  wire eq_orig_tlb_hit      = |eq_orig_match_vec;
  wire eq_orig_refill_start = lookup_valid_i && !is_bare && !eq_orig_tlb_hit && canonical_ok &&
                              !refill_fault_hold_q && !refill_busy_q;
  wire eq_orig_refill_id_en = flush_i || eq_orig_refill_start;
  wire eq_orig_refill_busy_d = flush_i ? 1'b0 :
                               (refill_resp_valid_i && refill_busy_q && refill_id_ok) ? 1'b0 :
                               eq_orig_refill_start ? 1'b1 : refill_busy_q;
  wire eq_orig_hit_o        = lookup_valid_nostall_i && (is_bare || eq_orig_tlb_hit || !canonical_ok || eq_orig_fault_hold);
  wire eq_orig_page_fault_o = lookup_valid_nostall_i && !is_bare &&
                              (!canonical_ok || eq_orig_fault_hold || (|match_fault_vec));
  wire eq_orig_fetch_ok_o   = (IS_ITLB != 0) ? (eq_orig_hit_o && !eq_orig_page_fault_o) : 1'b0;

  wire eq_cached_ok_ref = is_bare ? bare_is_ddr
                                  : (canonical_ok && !eq_orig_fault_hold && cam_is_ddr && !(|match_fault_vec));
  wire eq_cached_ok_lkp = hit_o && !page_fault_o && !is_uncached_o;
  reg [63:0] eq_tlb_checks_q;
  reg [63:0] eq_tlb_lkp_checks_q;
  reg [63:0] eq_tlb_mismatches_q;
  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      eq_tlb_checks_q     <= 64'd0;
      eq_tlb_lkp_checks_q <= 64'd0;
      eq_tlb_mismatches_q <= 64'd0;
    end else begin
      eq_tlb_checks_q <= eq_tlb_checks_q + 64'd1;
      if (refill_busy_q && refill_fault_hold_q) begin
        eq_tlb_mismatches_q <= eq_tlb_mismatches_q + 64'd1;
        $fatal(1, "l1_tlb refill_busy_q and refill_fault_hold_q both set");
      end
      if ((cam_entry_wen_s0 !== cam_entry_wen) || (cam_entry_wen_s1 !== cam_entry_wen) ||
          (cam_entry_wen_s2 !== cam_entry_wen) || (cam_entry_wen_s3 !== cam_entry_wen)) begin
        eq_tlb_mismatches_q <= eq_tlb_mismatches_q + 64'd1;
        $fatal(1, "l1_tlb split cam_entry_wen mismatch");
      end
      if (refill_fault_hold_q &&
          ((refill_acc_fault_hold_q !== eq_orig_acc_fault_hold_q) ||
           (refill_fault_mode_q     !== eq_orig_fault_mode_q)     ||
           (refill_fault_asid_q     !== eq_orig_fault_asid_q))) begin
        eq_tlb_mismatches_q <= eq_tlb_mismatches_q + 64'd1;
        $fatal(1, "l1_tlb fault hold metadata mismatch");
      end
      if (entry_asid_match_q !== (entry_valid_q & eq_orig_asid_match_q)) begin
        eq_tlb_mismatches_q <= eq_tlb_mismatches_q + 64'd1;
        $fatal(1, "l1_tlb entry_asid_match_q equivalence monitor failed");
      end
      if (IS_ITLB == 0) begin
        if (dtlb_refill_id_en !== eq_orig_refill_id_en) begin
          eq_tlb_mismatches_q <= eq_tlb_mismatches_q + 64'd1;
          $fatal(1, "l1_tlb refill_id_en equivalence monitor failed");
        end
        if (dtlb_refill_busy_d !== eq_orig_refill_busy_d) begin
          eq_tlb_mismatches_q <= eq_tlb_mismatches_q + 64'd1;
          $fatal(1, "l1_tlb refill_busy_d equivalence monitor failed");
        end
      end
      if (page_fault_o !== eq_orig_page_fault_o) begin
        eq_tlb_mismatches_q <= eq_tlb_mismatches_q + 64'd1;
        $fatal(1, "l1_tlb page_fault_o equivalence monitor failed");
      end
      if (fetch_ok_o !== eq_orig_fetch_ok_o) begin
        eq_tlb_mismatches_q <= eq_tlb_mismatches_q + 64'd1;
        $fatal(1, "l1_tlb fetch_ok_o equivalence monitor failed");
      end
      if (fault_hold_match !== eq_orig_fault_hold) begin
        eq_tlb_mismatches_q <= eq_tlb_mismatches_q + 64'd1;
        $fatal(1, "l1_tlb fault_hold_match equivalence monitor failed");
      end
      if (match_vec !== eq_orig_match_vec) begin
        eq_tlb_mismatches_q <= eq_tlb_mismatches_q + 64'd1;
        $fatal(1, "l1_tlb match_vec equivalence monitor failed");
      end
      if (final_paddr_hi !== eq_orig_paddr_hi) begin
        eq_tlb_mismatches_q <= eq_tlb_mismatches_q + 64'd1;
        $fatal(1, "l1_tlb final_paddr_hi equivalence monitor failed");
      end
      if (hit_o !== eq_orig_hit_o) begin
        eq_tlb_mismatches_q <= eq_tlb_mismatches_q + 64'd1;
        $fatal(1, "l1_tlb hit_o equivalence monitor failed");
      end
      if (cached_ok_o !== eq_cached_ok_ref) begin
        eq_tlb_mismatches_q <= eq_tlb_mismatches_q + 64'd1;
        $display("ERROR [l1_tlb IS_ITLB=%0d] cached_ok_o mismatch: got=%b ref=%b",
                 IS_ITLB, cached_ok_o, eq_cached_ok_ref);
        $fatal(1, "l1_tlb cached_ok_o equivalence monitor failed");
      end
      if (lookup_valid_i) begin
        if (!lookup_valid_nostall_i) begin
          $fatal(1, "l1_tlb: lookup_valid_i without lookup_valid_nostall_i");
        end
        if (hit_o !== (lookup_valid_i && hit_core)) begin
          $fatal(1, "l1_tlb: hit_o mismatch on active lookup");
        end
        if (page_fault_o !== (lookup_valid_i && !is_bare && (!canonical_ok || fault_hold_match || (|match_fault_vec)))) begin
          $fatal(1, "l1_tlb: page_fault_o mismatch on active lookup");
        end
        if (acc_fault_o !== (lookup_valid_i && !is_bare && fault_hold_match && refill_acc_fault_hold_q)) begin
          $fatal(1, "l1_tlb: acc_fault_o mismatch on active lookup");
        end
        eq_tlb_lkp_checks_q <= eq_tlb_lkp_checks_q + 64'd1;
        if (cached_ok_o !== eq_cached_ok_lkp) begin
          eq_tlb_mismatches_q <= eq_tlb_mismatches_q + 64'd1;
          $display("ERROR [l1_tlb IS_ITLB=%0d] cached_ok_o lookup mismatch: got=%b ref=%b",
                   IS_ITLB, cached_ok_o, eq_cached_ok_lkp);
          $fatal(1, "l1_tlb cached_ok_o lookup equivalence monitor failed");
        end
      end
    end
  end
  final begin
    if (eq_tlb_checks_q != 64'd0 || eq_tlb_mismatches_q != 64'd0) begin
      $display("EQ_MON [l1_tlb IS_ITLB=%0d]: checks=%0d lkp_checks=%0d mismatches=%0d",
               IS_ITLB, eq_tlb_checks_q, eq_tlb_lkp_checks_q, eq_tlb_mismatches_q);
    end
  end
`endif
`endif

endmodule

// 4-input AND cell for per-slice upper VPN compare halves
module sukuna_l1_tlb_and4_lut (
  input  wire i0,
  input  wire i1,
  input  wire i2,
  input  wire i3,
  output wire o
);
  /* verilator inline_module */
  assign o = i0 && i1 && i2 && i3;
endmodule

// 6-input AND cell for per-slice lower VPN compare and valid/ASID match
module sukuna_l1_tlb_and6_lut (
  input  wire i0,
  input  wire i1,
  input  wire i2,
  input  wire i3,
  input  wire i4,
  input  wire i5,
  output wire o
);
  /* verilator inline_module */
  assign o = i0 && i1 && i2 && i3 && i4 && i5;
endmodule

// 6-input PPN pair selection cell from two split VPN match halves
module sukuna_l1_tlb_ppn_pair_lut (
  input  wire a0_i,
  input  wire b0_i,
  input  wire d0_i,
  input  wire a1_i,
  input  wire b1_i,
  input  wire d1_i,
  output wire o
);
  /* verilator inline_module */
  assign o = (a0_i && b0_i && d0_i) || (a1_i && b1_i && d1_i);
endmodule

// 6-input hit output reduction cell
module sukuna_l1_tlb_hit_lut (
  input  wire en_i,
  input  wire other_i,
  input  wire m0,
  input  wire m1,
  input  wire m2,
  input  wire m3,
  output wire o
);
  /* verilator inline_module */
  assign o = en_i && (other_i || m0 || m1 || m2 || m3);
endmodule

// 6-input refill enable/next-state reduction cell
module sukuna_l1_tlb_or_nor4_lut (
  input  wire or_i,
  input  wire en_i,
  input  wire m0,
  input  wire m1,
  input  wire m2,
  input  wire m3,
  output wire o
);
  /* verilator inline_module */
  assign o = or_i || (en_i && !m0 && !m1 && !m2 && !m3);
endmodule

// Per-slice CAM entry write-enable leaf cell
module sukuna_l1_tlb_cam_ce_lut #(
  parameter PTR_BITS = 2,
  parameter [PTR_BITS-1:0] ENTRY_ID = {PTR_BITS{1'b0}}
) (
  input  wire                resp_vld_i,
  input  wire                pre_i,
  input  wire [PTR_BITS-1:0] ptr_i,
  output wire                o
);
  /* verilator inline_module */
  assign o = resp_vld_i && pre_i && (ptr_i == ENTRY_ID);
endmodule

// 4-input pair OR-of-ANDs cell for ITLB entry hit and fault terms
module sukuna_l1_tlb_pair4_lut (
  input  wire p0,
  input  wire v0,
  input  wire p1,
  input  wire v1,
  output wire o
);
  /* verilator inline_module */
  assign o = (p0 && v0) || (p1 && v1);
endmodule

// 4-input ITLB hit or page-fault output cell
module sukuna_l1_tlb_hit2_lut (
  input  wire en_i,
  input  wire other_i,
  input  wire m0,
  input  wire m1,
  output wire o
);
  /* verilator inline_module */
  assign o = en_i && (other_i || m0 || m1);
endmodule

// 6-input ITLB non-faulting fetch-valid output cell
module sukuna_l1_tlb_fok_lut (
  input  wire bare_i,
  input  wire sv39_i,
  input  wire h01_i,
  input  wire h23_i,
  input  wire f01_i,
  input  wire f23_i,
  output wire o
);
  /* verilator inline_module */
  assign o = bare_i || (sv39_i && (h01_i || h23_i) && !f01_i && !f23_i);
endmodule
