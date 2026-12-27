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
  // Pre-registered per-entry ASID/Global match & DDR PMA attribute (cuts 3 LUT6 levels off DTLB->AGU @ 400 MHz!)
  reg [NUM_ENTRIES-1:0]      entry_asid_match_q;
  reg [NUM_ENTRIES-1:0]      entry_is_ddr_q;

  wire [PADDR_WIDTH-1:0]     refill_pa_full = {refill_paddr_w_i, 2'b00};
  wire                       refill_is_ddr  = (refill_pa_full >= DDR_BASE) && (refill_pa_full < DDR_END);

  localparam CAM_ENTRY_WIDTH = 27 + (PADDR_WIDTH-12) + 16 + 7;
  wire [CAM_ENTRY_WIDTH-1:0] cam_entry_rdata [0:NUM_ENTRIES-1];
  wire [NUM_ENTRIES-1:0]     cam_entry_wen;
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

  genvar ge;
  generate
    for (ge = 0; ge < NUM_ENTRIES; ge = ge + 1) begin : gen_cam_entries
      // Only install NON-FAULTING Sv39 translations matching the active request ID & grant-captured MODE
      assign cam_entry_wen[ge] = refill_resp_valid_i && refill_busy_q && refill_id_ok && !refill_fault_i && refill_resp_mode_ok &&
                                 (repl_ptr_q == ge[PTR_BITS-1:0]);
      am_reg_wide #(
        .W       (CAM_ENTRY_WIDTH),
        .RST_DATA(1)
      ) u_cam_entry_ram (
        .clk  (clk_i),
        .rst_n(rst_ni),
        .en   (cam_entry_wen[ge]),
        .d    (cam_entry_wdata),
        .q    (cam_entry_rdata[ge])
      );

      assign entry_vpn_q[ge]   = cam_entry_rdata[ge][CAM_ENTRY_WIDTH-1 : CAM_ENTRY_WIDTH-27];
      assign entry_ppn_q[ge]   = cam_entry_rdata[ge][CAM_ENTRY_WIDTH-28 : 23];
      assign entry_asid_q[ge]  = cam_entry_rdata[ge][22:7];
      assign entry_perm_q[ge]  = cam_entry_rdata[ge][6:0]; // {D, A, G, U, X, W, R}
    end
  endgenerate

  // --------------------------------------------------------------------------
  // Address & Mode Decode
  // --------------------------------------------------------------------------
  // Sv39 requires virtual address bits [63:38] to be sign-extended from bit 38
  wire [63:0] vaddr_full = {vaddr_w_i, 2'b00};
  wire        canonical_ok = (vaddr_full[63:38] == {26{vaddr_full[38]}});
  (* max_fanout = 16 *) wire is_bare = (satp_mode_i == 4'd0) || (priv_mode_i == 2'b11); // Bare or M-mode bypass

  // Uncached PTW fault delivery (consumed on matching VPN, MODE, and ASID)
  wire fh_vpn_lo_eq  = (vaddr_w_i[25:12] == pending_vaddr_w_q[25:12]);
  wire fh_vpn_hi_eq  = (vaddr_w_i[38:26] == pending_vaddr_w_q[38:26]);
  wire fh_asid_lo_eq = (satp_asid_i[7:0]  == refill_fault_asid_q[7:0]);
  wire fh_asid_hi_eq = (satp_asid_i[15:8] == refill_fault_asid_q[15:8]);
  wire fh_satp_eq    = (satp_mode_i == refill_fault_mode_q) && fh_asid_lo_eq && fh_asid_hi_eq;
  wire fault_hold_match = refill_fault_hold_q && fh_vpn_lo_eq && fh_vpn_hi_eq && fh_satp_eq;

  // --------------------------------------------------------------------------
  // Parallel Matching (CAM): 24-bit lower VPN compare + parallel 3-bit upper VPN
  // Per-entry Sv39 permission check runs in parallel with VPN compare.
  // --------------------------------------------------------------------------
  (* max_fanout = 8 *) wire [NUM_ENTRIES-1:0] match_vec;
  wire [NUM_ENTRIES-1:0]  match_fault_vec;
  wire [NUM_ENTRIES-1:0]  vpn_lo_eq_vec;
  wire [NUM_ENTRIES-1:0]  entry_ddr_pre;
  wire [NUM_ENTRIES-1:0]  entry_flt_pre;
  wire [PADDR_WIDTH-13:0] entry_paddr_hi [0:NUM_ENTRIES-1];
  genvar i;
  generate
    for (i = 0; i < NUM_ENTRIES; i = i + 1) begin : gen_cam
      wire vpn_lo_eq     = (entry_vpn_q[i][23:0]  == vaddr_full[35:12]);
      wire vpn_hi_eq     = (entry_vpn_q[i][26:24] == vaddr_full[38:36]);
      wire entry_base_ok = entry_valid_q[i] && entry_asid_match_q[i] && vpn_hi_eq;

      // Parallel per-entry permission check: entry_perm_q[i] = {D(6), A(5), G(4), U(3), X(2), W(1), R(0)}
      wire e_perm_fault;
      if (IS_ITLB != 0) begin : gen_e_itlb_perm
        wire e_priv_bad = (priv_mode_i == 2'b00) ? !entry_perm_q[i][3] : entry_perm_q[i][3];
        assign e_perm_fault = !entry_perm_q[i][5] || !entry_perm_q[i][2] || e_priv_bad;
      end else begin : gen_e_dtlb_perm
        wire e_priv_bad = (priv_mode_i == 2'b00) ? !entry_perm_q[i][3] : (entry_perm_q[i][3] && !mstatus_sum_i);
        wire e_acc_bad  = is_store_i ? (!entry_perm_q[i][1] || !entry_perm_q[i][6])
                                     : !(entry_perm_q[i][0] || (mstatus_mxr_i && entry_perm_q[i][2]));
        assign e_perm_fault = !entry_perm_q[i][5] || e_priv_bad || e_acc_bad;
      end

      assign vpn_lo_eq_vec[i]   = vpn_lo_eq;
      assign entry_ddr_pre[i]   = entry_base_ok && entry_is_ddr_q[i];
      assign entry_flt_pre[i]   = entry_base_ok && e_perm_fault;
      assign match_vec[i]       = entry_base_ok && vpn_lo_eq;
      assign match_fault_vec[i] = match_vec[i] && e_perm_fault;
      assign entry_paddr_hi[i]  = entry_ppn_q[i];
    end
  endgenerate

  wire tlb_hit = |match_vec;

  // Parallel 2-level tree + is_bare merge for 4-entry CAM
  wire [PADDR_WIDTH-13:0] final_paddr_hi;
  generate
    if (NUM_ENTRIES == 4) begin : gen_ppn_4e
      wire [PADDR_WIDTH-13:0] ppn_pair01  = ({(PADDR_WIDTH-12){match_vec[0]}} & entry_paddr_hi[0]) |
                                            ({(PADDR_WIDTH-12){match_vec[1]}} & entry_paddr_hi[1]);
      wire [PADDR_WIDTH-13:0] ppn_pair23  = ({(PADDR_WIDTH-12){match_vec[2]}} & entry_paddr_hi[2]) |
                                            ({(PADDR_WIDTH-12){match_vec[3]}} & entry_paddr_hi[3]);
      assign final_paddr_hi = is_bare ? vaddr_w_i[PADDR_WIDTH-1:12] : (ppn_pair01 | ppn_pair23);
    end else begin : gen_ppn_ne
      reg [PADDR_WIDTH-13:0] hit_paddr_hi_r;
      integer k;
      always @(*) begin
        hit_paddr_hi_r = {(PADDR_WIDTH-12){1'b0}};
        for (k = 0; k < NUM_ENTRIES; k = k + 1) begin
          if (match_vec[k]) begin
            hit_paddr_hi_r = hit_paddr_hi_r | entry_paddr_hi[k];
          end
        end
      end
      assign final_paddr_hi = is_bare ? vaddr_w_i[PADDR_WIDTH-1:12] : hit_paddr_hi_r;
    end
  endgenerate

  // --------------------------------------------------------------------------
  // Output Assignments
  // --------------------------------------------------------------------------
  // Hit: bare mode, CAM hit, canonical fault, or transient PTW fault hold
  wire hit_core = is_bare || tlb_hit || !canonical_ok || fault_hold_match;
  assign hit_o = lookup_valid_nostall_i && hit_core;

  // PADDR: Page offset [11:2] is always vaddr_w_i[11:2]
  assign paddr_w_o = {final_paddr_hi, vaddr_w_i[11:2]};

  // Pre-computed PMA is_uncached
  wire [PADDR_WIDTH-1:0] bare_pa_full = {vaddr_w_i[PADDR_WIDTH-1:2], 2'b00};
  wire bare_is_ddr  = (bare_pa_full >= DDR_BASE) && (bare_pa_full < DDR_END);
  wire cam_is_ddr   = |(match_vec & entry_is_ddr_q);
  assign is_uncached_o = !(is_bare ? bare_is_ddr : cam_is_ddr);

  // Combined cacheable-hit indicator (independent of lookup_valid_i).
  // Equivalent to (hit_o && !page_fault_o && !is_uncached_o) when lookup_valid_i is 1:
  // bare mode always hits without fault; in Sv39 mode, c_ddr implies a CAM hit and
  // c_ddr/c_flt are reduced separately to preserve behavior if multiple entries match.
  wire bare_ok = is_bare && bare_is_ddr;
  wire sv39_en = !is_bare && canonical_ok && !fault_hold_match;
  generate
    if (NUM_ENTRIES == 4) begin : gen_cached_ok_4e
      wire c_ddr_01 = (entry_ddr_pre[0] && vpn_lo_eq_vec[0]) || (entry_ddr_pre[1] && vpn_lo_eq_vec[1]);
      wire c_ddr_23 = (entry_ddr_pre[2] && vpn_lo_eq_vec[2]) || (entry_ddr_pre[3] && vpn_lo_eq_vec[3]);
      wire c_flt_01 = (entry_flt_pre[0] && vpn_lo_eq_vec[0]) || (entry_flt_pre[1] && vpn_lo_eq_vec[1]);
      wire c_flt_23 = (entry_flt_pre[2] && vpn_lo_eq_vec[2]) || (entry_flt_pre[3] && vpn_lo_eq_vec[3]);
      assign cached_ok_o = bare_ok || (sv39_en && (c_ddr_01 || c_ddr_23) && !(c_flt_01 || c_flt_23));
    end else begin : gen_cached_ok_ne
      wire c_ddr = |(entry_ddr_pre & vpn_lo_eq_vec);
      wire c_flt = |(entry_flt_pre & vpn_lo_eq_vec);
      assign cached_ok_o = bare_ok || (sv39_en && c_ddr && !c_flt);
    end
  endgenerate

  // Page Fault / PTW Access Fault (acc_fault_o is subset of page_fault_o when PTW bus error occurred)
  assign page_fault_o = lookup_valid_nostall_i && !is_bare &&
                        (!canonical_ok || fault_hold_match || (|match_fault_vec));
  assign acc_fault_o  = lookup_valid_nostall_i && !is_bare && fault_hold_match && refill_acc_fault_hold_q;

  // Refill request to L2-TLB on Sv39 miss (level-held while refill_busy_q=1 so concurrent multi-hart misses never drop!)
  assign refill_req_o     = refill_busy_q;
  assign refill_req_id_o  = refill_id_q;
  assign refill_vaddr_w_o = refill_vaddr_w_q;

  // --------------------------------------------------------------------------
  // Sequential State & Entry Refill / Flush Management
  // --------------------------------------------------------------------------
  integer ei;
  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      entry_valid_q       <= {NUM_ENTRIES{1'b0}};
      entry_asid_match_q  <= {NUM_ENTRIES{1'b0}};
      entry_is_ddr_q      <= {NUM_ENTRIES{1'b0}};
      repl_ptr_q          <= {PTR_BITS{1'b0}};
      pending_vaddr_w_q   <= {(VADDR_WIDTH-2){1'b0}};
      refill_busy_q       <= 1'b0;
      refill_id_q         <= 2'd0;
      refill_vaddr_w_q        <= {(VADDR_WIDTH-2){1'b0}};
      refill_fault_hold_q     <= 1'b0;
      refill_acc_fault_hold_q <= 1'b0;
      refill_fault_mode_q     <= 4'd0;
      refill_fault_asid_q     <= 16'd0;
    end else begin
      // Update pre-registered per-entry ASID/Global match (1 cycle after satp_asid_i changes)
      for (ei = 0; ei < NUM_ENTRIES; ei = ei + 1) begin
        if (cam_entry_wen[ei]) begin
          entry_asid_match_q[ei] <= refill_perm_i[4] || refill_resp_asid_cur;
          entry_is_ddr_q[ei]     <= refill_is_ddr;
        end else begin
          entry_asid_match_q[ei] <= entry_perm_q[ei][4] || (entry_asid_q[ei] == satp_asid_i);
        end
      end

      // SFENCE.VMA Flush
      if (flush_i) begin
        entry_valid_q       <= {NUM_ENTRIES{1'b0}};
        entry_asid_match_q  <= {NUM_ENTRIES{1'b0}};
        refill_busy_q           <= 1'b0;
        refill_id_q             <= refill_id_q + 2'd1;
        refill_fault_hold_q     <= 1'b0;
        refill_acc_fault_hold_q <= 1'b0;
      end else begin
        // Clear transient fault hold on any active lookup (consumed or redirected to new VPN)
        if (lookup_valid_i && refill_fault_hold_q) begin
          refill_fault_hold_q     <= 1'b0;
          refill_acc_fault_hold_q <= 1'b0;
        end

        // Capture vaddr whenever not busy and not holding a pending fault (decoupled CE!)
        if (!refill_busy_q && !refill_fault_hold_q) begin
          pending_vaddr_w_q <= vaddr_w_i;
          refill_vaddr_w_q  <= vaddr_w_i;
        end

        // Track outstanding refill (level-held via refill_busy_q until response or flush)
        if (lookup_valid_i && !is_bare && !tlb_hit && canonical_ok && !refill_fault_hold_q && !refill_busy_q) begin
          refill_busy_q       <= 1'b1;
          refill_id_q         <= refill_id_q + 2'd1;
          refill_fault_hold_q <= 1'b0;
        end

        // Refill Response Arrival (must match current outstanding request ID & grant-captured satp MODE;
        // a fault also the ASID)
        if (refill_resp_valid_i && refill_busy_q && refill_id_ok) begin
          refill_busy_q <= 1'b0;
          if (refill_fault_i) begin
            if (refill_resp_satp_ok) begin
              // NEVER cache faulting walk in CAM; hold transiently until consumed!
              refill_fault_hold_q     <= 1'b1;
              refill_acc_fault_hold_q <= refill_acc_fault_i;
              refill_fault_mode_q     <= refill_resp_satp_mode_i;
              refill_fault_asid_q     <= refill_resp_asid_i;
            end
          end else if (refill_resp_mode_ok) begin
            entry_valid_q[repl_ptr_q] <= 1'b1;
            repl_ptr_q                <= repl_ptr_q + 1'b1;
          end
        end
      end
    end
  end

  wire _unused_tlb = &{1'b0, mstatus_sum_i, mstatus_mxr_i, is_store_i, 1'b0};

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
  wire eq_cached_ok_ref = is_bare ? bare_is_ddr
                                  : (canonical_ok && !fault_hold_match && cam_is_ddr && !(|match_fault_vec));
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
